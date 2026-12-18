"""USB UVC camera (M5Stack AtomS3R-CAM) live stream for the Pi Zero web console.

Uses Linux V4L2 directly through stdlib (fcntl + ctypes + mmap) so the Pi needs
no extra Python packages when the camera outputs MJPEG (as AtomS3R-CAM's factory
UVC firmware does). Falls back to Pillow for uncompressed YUYV cameras if
installed, and renders an animated mono-eye SVG frame in `--sim` mode.

The capture loop sleeps until at least one browser opens `/api/camera/stream`
or `/api/camera/snapshot`, and closes `/dev/video*` a few seconds after the
last viewer disconnects so the Pi Zero 2W stays cool and idle when unwatched.
"""

from __future__ import annotations

import ctypes
import errno
import fcntl
import glob
import io
import math
import mmap
import os
import select
import threading
import time
from pathlib import Path

# -- Linux V4L2 constants & ABI structs (64-bit / 32-bit portable via ctypes) --
_IOC_NRBITS = 8
_IOC_TYPEBITS = 8
_IOC_SIZEBITS = 14
_IOC_NRSHIFT = 0
_IOC_TYPESHIFT = _IOC_NRSHIFT + _IOC_NRBITS
_IOC_SIZESHIFT = _IOC_TYPESHIFT + _IOC_TYPEBITS
_IOC_DIRSHIFT = _IOC_SIZESHIFT + _IOC_SIZEBITS
_IOC_WRITE = 1
_IOC_READ = 2


def _IOC(direction: int, itype: str, nr: int, size: int) -> int:
    return ((direction << _IOC_DIRSHIFT) | (ord(itype) << _IOC_TYPESHIFT)
            | (nr << _IOC_NRSHIFT) | (size << _IOC_SIZESHIFT))


def _IOR(itype: str, nr: int, ctype) -> int:
    return _IOC(_IOC_READ, itype, nr, ctypes.sizeof(ctype))


def _IOW(itype: str, nr: int, ctype) -> int:
    return _IOC(_IOC_WRITE, itype, nr, ctypes.sizeof(ctype))


def _IOWR(itype: str, nr: int, ctype) -> int:
    return _IOC(_IOC_READ | _IOC_WRITE, itype, nr, ctypes.sizeof(ctype))


def fourcc(code: str) -> int:
    b = code.encode("ascii")
    return b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)


def fourcc_str(val: int) -> str:
    return bytes((val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF, (val >> 24) & 0xFF)).decode("latin1")


V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_ANY = 0
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_STREAMING = 0x04000000
V4L2_CAP_DEVICE_CAPS = 0x80000000

PIXFMT_MJPG = fourcc("MJPG")
PIXFMT_JPEG = fourcc("JPEG")
PIXFMT_YUYV = fourcc("YUYV")


class _v4l2_capability(ctypes.Structure):
    _fields_ = [
        ("driver", ctypes.c_char * 16),
        ("card", ctypes.c_char * 32),
        ("bus_info", ctypes.c_char * 32),
        ("version", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("device_caps", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class _v4l2_fmtdesc(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("description", ctypes.c_char * 32),
        ("pixelformat", ctypes.c_uint32),
        ("mbus_code", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class _v4l2_pix_format(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
    ]


class _v4l2_format_union(ctypes.Union):
    _fields_ = [
        ("pix", _v4l2_pix_format),
        ("_align", ctypes.c_void_p),  # struct v4l2_window inside union has pointers -> 8-byte aligned on LP64
        ("raw_data", ctypes.c_uint8 * 200),
    ]


class _v4l2_format(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("fmt", _v4l2_format_union),
    ]


class _v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class _timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class _v4l2_timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class _v4l2_buffer_m(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("fd", ctypes.c_int32),
    ]


class _v4l2_buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp", _timeval),
        ("timecode", _v4l2_timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", _v4l2_buffer_m),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class _v4l2_fract(ctypes.Structure):
    _fields_ = [("numerator", ctypes.c_uint32), ("denominator", ctypes.c_uint32)]


class _v4l2_captureparm(ctypes.Structure):
    _fields_ = [
        ("capability", ctypes.c_uint32),
        ("capturemode", ctypes.c_uint32),
        ("timeperframe", _v4l2_fract),
        ("extendedmode", ctypes.c_uint32),
        ("readbuffers", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 4),
    ]


class _v4l2_streamparm_union(ctypes.Union):
    _fields_ = [("capture", _v4l2_captureparm), ("raw_data", ctypes.c_uint8 * 200)]


class _v4l2_streamparm(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("parm", _v4l2_streamparm_union)]


VIDIOC_QUERYCAP = _IOR("V", 0, _v4l2_capability)
VIDIOC_ENUM_FMT = _IOWR("V", 2, _v4l2_fmtdesc)
VIDIOC_G_FMT = _IOWR("V", 4, _v4l2_format)
VIDIOC_S_FMT = _IOWR("V", 5, _v4l2_format)
VIDIOC_REQBUFS = _IOWR("V", 8, _v4l2_requestbuffers)
VIDIOC_QUERYBUF = _IOWR("V", 9, _v4l2_buffer)
VIDIOC_QBUF = _IOWR("V", 15, _v4l2_buffer)
VIDIOC_DQBUF = _IOWR("V", 17, _v4l2_buffer)
VIDIOC_STREAMON = _IOW("V", 18, ctypes.c_int)
VIDIOC_STREAMOFF = _IOW("V", 19, ctypes.c_int)
VIDIOC_S_PARM = _IOWR("V", 22, _v4l2_streamparm)


def _xioctl(fd: int, req: int, arg) -> None:
    while True:
        try:
            fcntl.ioctl(fd, req, arg)
            return
        except OSError as e:
            if e.errno != errno.EINTR:
                raise


# Standard Huffman tables for UVC MJPEG cameras that omit the DHT marker.
_MJPG_DHT = bytes.fromhex(
    "FFC401A2"
    "0000010501010101010100000000000000000102030405060708090A0B"
    "0100030101010101010101010000000000000102030405060708090A0B"
    "100002010303020403050504040000017D01020300041105122131410613516107"
    "227114328191A1082342B1C11552D1F02433627282090A161718191A2526272829"
    "2A3435363738393A434445464748494A535455565758595A636465666768696A73"
    "7475767778797A838485868788898A92939495969798999AA2A3A4A5A6A7A8A9AA"
    "B2B3B4B5B6B7B8B9BAC2C3C4C5C6C7C8C9CAD2D3D4D5D6D7D8D9DAE1E2E3E4E5E6"
    "E7E8E9EAF1F2F3F4F5F6F7F8F9FA"
    "110002010204040304070504040001027700010203110405213106124151076171"
    "1322328108144291A1B1C109233352F0156272D10A162434E125F11718191A2627"
    "28292A35363738393A434445464748494A535455565758595A636465666768696A"
    "737475767778797A82838485868788898A92939495969798999AA2A3A4A5A6A7A8"
    "A9AAB2B3B4B5B6B7B8B9BAC2C3C4C5C6C7C8C9CAD2D3D4D5D6D7D8D9DAE2E3E4E5"
    "E6E7E8E9EAF2F3F4F5F6F7F8F9FA"
)


def normalize_jpeg(raw: bytes) -> bytes | None:
    """Trim trailing buffer padding and inject default DHT if the UVC frame omitted it."""
    soi = raw.find(b"\xff\xd8")
    if soi < 0:
        return None
    eoi = raw.rfind(b"\xff\xd9")
    frame = raw[soi:eoi + 2] if eoi > soi else raw[soi:]
    # Walk JPEG segments up to SOS (FF DA) to check if DHT (FF C4) is present.
    i, n = 2, len(frame)
    has_dht, sos_pos = False, -1
    while i + 3 < n:
        if frame[i] != 0xFF:
            i += 1
            continue
        while i < n and frame[i] == 0xFF:
            i += 1
        if i >= n:
            break
        marker = frame[i]
        i += 1
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            continue
        if marker == 0xC4:
            has_dht = True
        if marker == 0xDA:
            sos_pos = i - 2
            break
        if i + 1 >= n:
            break
        seg_len = (frame[i] << 8) | frame[i + 1]
        if seg_len < 2:
            break
        i += seg_len
    if not has_dht and sos_pos > 0:
        frame = frame[:sos_pos] + _MJPG_DHT + frame[sos_pos:]
    return frame


def yuyv_to_jpeg(raw: bytes, width: int, height: int, quality: int = 80) -> bytes | None:
    """Encode a YUYV 4:2:2 frame to JPEG if Pillow is available."""
    try:
        from PIL import Image
    except ImportError:
        return None
    need = width * height * 2
    if len(raw) < need:
        return None
    # Convert packed YUYV (Y0 U Y1 V) to RGB via integer BT.601 math.
    rgb = bytearray(width * height * 3)
    mv = memoryview(raw)
    out_i = 0
    for j in range(0, need, 4):
        y0 = mv[j]
        u = mv[j + 1] - 128
        y1 = mv[j + 2]
        v = mv[j + 3] - 128
        dr = (359 * v) >> 8
        dg = (88 * u + 183 * v) >> 8
        db = (454 * u) >> 8
        r0, g0, b0 = y0 + dr, y0 - dg, y0 + db
        r1, g1, b1 = y1 + dr, y1 - dg, y1 + db
        rgb[out_i] = 0 if r0 < 0 else (255 if r0 > 255 else r0)
        rgb[out_i + 1] = 0 if g0 < 0 else (255 if g0 > 255 else g0)
        rgb[out_i + 2] = 0 if b0 < 0 else (255 if b0 > 255 else b0)
        rgb[out_i + 3] = 0 if r1 < 0 else (255 if r1 > 255 else r1)
        rgb[out_i + 4] = 0 if g1 < 0 else (255 if g1 > 255 else g1)
        rgb[out_i + 5] = 0 if b1 < 0 else (255 if b1 > 255 else b1)
        out_i += 6
    buf = io.BytesIO()
    Image.frombytes("RGB", (width, height), bytes(rgb)).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


_SKIP_DRIVERS = {"bcm2835-codec", "bcm2835-isp", "rpivid", "pispbe", "unicam"}


def list_cameras() -> list[dict]:
    """Return capture-capable V4L2 video nodes, preferring USB UVC cameras first."""
    found: list[dict] = []
    paths = sorted(glob.glob("/dev/video*"),
                   key=lambda p: int(p[len("/dev/video"):]) if p[len("/dev/video"):].isdigit() else 999)
    for path in paths:
        fd = -1
        try:
            fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
            cap = _v4l2_capability()
            _xioctl(fd, VIDIOC_QUERYCAP, cap)
            caps = cap.device_caps if (cap.capabilities & V4L2_CAP_DEVICE_CAPS) else cap.capabilities
            if not (caps & V4L2_CAP_VIDEO_CAPTURE) or not (caps & V4L2_CAP_STREAMING):
                continue
            driver = cap.driver.decode("utf-8", "replace").strip("\x00 ")
            if driver in _SKIP_DRIVERS:
                continue
            card = cap.card.decode("utf-8", "replace").strip("\x00 ")
            bus = cap.bus_info.decode("utf-8", "replace").strip("\x00 ")
            formats: list[str] = []
            idx = 0
            while idx < 16:
                desc = _v4l2_fmtdesc(index=idx, type=V4L2_BUF_TYPE_VIDEO_CAPTURE)
                try:
                    _xioctl(fd, VIDIOC_ENUM_FMT, desc)
                except OSError:
                    break
                formats.append(fourcc_str(desc.pixelformat))
                idx += 1
            if not formats:
                continue
            found.append({
                "device": path,
                "name": card or Path(path).name,
                "driver": driver,
                "bus": bus,
                "usb": "usb" in bus.lower() or driver == "uvcvideo",
                "mjpeg": ("MJPG" in formats or "JPEG" in formats),
                "formats": formats,
            })
        except OSError:
            continue
        finally:
            if fd >= 0:
                os.close(fd)
    # Sort USB MJPEG cameras (AtomS3R-CAM) ahead of other devices.
    found.sort(key=lambda d: (not d["usb"], not d["mjpeg"], d["device"]))
    return found


def render_sim_frame(seq: int, t: float | None = None) -> tuple[bytes, str]:
    """Animated mono-eye camera frame for `--sim` mode (JPEG when Pillow is installed, else SVG)."""
    now = time.time() if t is None else t
    gx = round(18 * math.sin(now * 1.1), 1)
    gy = round(10 * math.cos(now * 0.8), 1)
    ts = time.strftime("%H:%M:%S", time.localtime(now))
    try:
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (640, 480), (16, 19, 26))
        drw = ImageDraw.Draw(img)
        drw.ellipse((163, 83, 477, 397), outline=(216, 52, 42), width=14)
        drw.ellipse((192, 112, 448, 368), fill=(24, 28, 38))
        cx, cy = 320 + gx, 240 + gy
        drw.ellipse((cx - 46, cy - 46, cx + 46, cy + 46), fill=(79, 195, 247))
        drw.ellipse((cx - 20, cy - 20, cx + 20, cy + 20), fill=(16, 19, 26))
        drw.ellipse((cx - 23, cy - 23, cx - 5, cy - 5), fill=(255, 255, 255))
        drw.text((20, 20), f"AtomS3R-CAM (SIM)  #{seq}  {ts}", fill=(154, 160, 172))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=82)
        return buf.getvalue(), "image/jpeg"
    except ImportError:
        svg = (
            '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 480" width="640" height="480">'
            '<rect width="640" height="480" fill="#10131a"/>'
            '<circle cx="320" cy="240" r="150" fill="none" stroke="#d8342a" stroke-width="14"/>'
            '<circle cx="320" cy="240" r="128" fill="#181c26"/>'
            f'<circle cx="{320 + gx}" cy="{240 + gy}" r="46" fill="#4fc3f7"/>'
            f'<circle cx="{320 + gx}" cy="{240 + gy}" r="20" fill="#10131a"/>'
            f'<circle cx="{306 + gx}" cy="{226 + gy}" r="9" fill="#ffffff" opacity="0.85"/>'
            '<text x="20" y="36" fill="#9aa0ac" font-family="system-ui,sans-serif" font-size="18">'
            f'AtomS3R-CAM (SIM)  #{seq}  {ts}</text></svg>'
        )
        return svg.encode("utf-8"), "image/svg+xml"


class _V4L2Session:
    """Opens a V4L2 device, maps capture buffers, and yields JPEG frames."""

    def __init__(self, device: str, width: int, height: int, fps: int):
        self.device = device
        self.fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        self.mmaps: list[mmap.mmap] = []
        self.streaming = False
        try:
            fmt = _v4l2_format(type=V4L2_BUF_TYPE_VIDEO_CAPTURE)
            fmt.fmt.pix.width = width
            fmt.fmt.pix.height = height
            fmt.fmt.pix.pixelformat = PIXFMT_MJPG
            fmt.fmt.pix.field = V4L2_FIELD_ANY
            try:
                _xioctl(self.fd, VIDIOC_S_FMT, fmt)
            except OSError:
                _xioctl(self.fd, VIDIOC_G_FMT, fmt)
            if fmt.fmt.pix.pixelformat not in (PIXFMT_MJPG, PIXFMT_JPEG, PIXFMT_YUYV):
                fmt.fmt.pix.pixelformat = PIXFMT_YUYV
                _xioctl(self.fd, VIDIOC_S_FMT, fmt)

            self.width = int(fmt.fmt.pix.width)
            self.height = int(fmt.fmt.pix.height)
            self.pixfmt = int(fmt.fmt.pix.pixelformat)

            if fps > 0:
                parm = _v4l2_streamparm(type=V4L2_BUF_TYPE_VIDEO_CAPTURE)
                parm.parm.capture.timeperframe.numerator = 1
                parm.parm.capture.timeperframe.denominator = fps
                try:
                    _xioctl(self.fd, VIDIOC_S_PARM, parm)
                except OSError:
                    pass

            req = _v4l2_requestbuffers(count=3, type=V4L2_BUF_TYPE_VIDEO_CAPTURE, memory=V4L2_MEMORY_MMAP)
            _xioctl(self.fd, VIDIOC_REQBUFS, req)
            if req.count < 1:
                raise OSError("カメラのバッファを確保できません")

            for i in range(req.count):
                buf = _v4l2_buffer(index=i, type=V4L2_BUF_TYPE_VIDEO_CAPTURE, memory=V4L2_MEMORY_MMAP)
                _xioctl(self.fd, VIDIOC_QUERYBUF, buf)
                mm = mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE,
                               offset=buf.m.offset)
                self.mmaps.append(mm)
                _xioctl(self.fd, VIDIOC_QBUF, buf)

            btype = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
            _xioctl(self.fd, VIDIOC_STREAMON, btype)
            self.streaming = True
        except Exception:
            self.close()
            raise

    def read_jpeg(self, timeout: float = 2.0) -> bytes | None:
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        buf = _v4l2_buffer(type=V4L2_BUF_TYPE_VIDEO_CAPTURE, memory=V4L2_MEMORY_MMAP)
        _xioctl(self.fd, VIDIOC_DQBUF, buf)
        try:
            raw = self.mmaps[buf.index][:buf.bytesused]
        finally:
            _xioctl(self.fd, VIDIOC_QBUF, buf)
        if self.pixfmt in (PIXFMT_MJPG, PIXFMT_JPEG):
            return normalize_jpeg(raw)
        if self.pixfmt == PIXFMT_YUYV:
            return yuyv_to_jpeg(raw, self.width, self.height)
        return None

    def close(self) -> None:
        if self.streaming and self.fd >= 0:
            try:
                _xioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            self.streaming = False
        for mm in self.mmaps:
            try:
                mm.close()
            except Exception:
                pass
        self.mmaps.clear()
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1


class CameraStreamer:
    """On-demand camera broadcaster shared by all open browser tabs."""

    IDLE_CLOSE_SEC = 4.0

    def __init__(self, settings, simulate: bool = False):
        self.settings = settings
        self.simulate = simulate
        self._cond = threading.Condition()
        self._viewers = 0
        self._touch_until = 0.0
        self._frame: bytes = b""
        self._ctype: str = "image/jpeg"
        self._seq = 0
        self._active_dev = ""
        self._resolution = ""
        self._error = ""
        self._running = False
        self._stop = False

    def status(self) -> dict:
        if self.simulate:
            devs = [{"device": "sim", "name": "AtomS3R-CAM (シミュレーター)",
                     "driver": "sim", "bus": "usb-sim", "usb": True, "mjpeg": True, "formats": ["MJPG"]}]
        else:
            devs = list_cameras()
        cfg_dev = self.settings.camera_device
        chosen = cfg_dev if cfg_dev and cfg_dev != "auto" else (devs[0]["device"] if devs else "")
        with self._cond:
            return {
                "enabled": self.settings.camera_enabled,
                "available": bool(devs),
                "devices": devs,
                "device": cfg_dev,
                "resolved_device": self._active_dev or chosen,
                "width": self.settings.camera_width,
                "height": self.settings.camera_height,
                "fps": self.settings.camera_fps,
                "rotate": self.settings.camera_rotate,
                "mirror": self.settings.camera_mirror,
                "streaming": self._running,
                "resolution": self._resolution,
                "viewers": self._viewers,
                "error": self._error,
            }

    def restart(self) -> None:
        """Force the capture loop to reopen with updated device/resolution/fps."""
        with self._cond:
            self._stop = True
            self._cond.notify_all()

    def _ensure_worker(self) -> None:
        if not self._running:
            self._running = True
            self._stop = False
            threading.Thread(target=self._loop, daemon=True).start()

    def snapshot(self, timeout: float = 3.0) -> tuple[bytes, str] | None:
        if not self.settings.camera_enabled:
            return None
        with self._cond:
            self._touch_until = time.monotonic() + self.IDLE_CLOSE_SEC
            self._ensure_worker()
            start_seq = self._seq
            if self._frame and start_seq > 0:
                return self._frame, self._ctype
            deadline = time.monotonic() + timeout
            while self._seq == start_seq and self._running:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                self._cond.wait(rem)
            return (self._frame, self._ctype) if self._frame else None

    def stream_frames(self):
        """Generator yielding `(frame_bytes, content_type)` for multipart MJPEG."""
        if not self.settings.camera_enabled:
            return
        with self._cond:
            self._viewers += 1
            self._ensure_worker()
            last_seq = 0
        try:
            while True:
                with self._cond:
                    while self._seq == last_seq and self._running:
                        self._cond.wait(timeout=2.0)
                        if not self._running:
                            return
                    if self._seq == last_seq or not self._frame:
                        continue
                    last_seq = self._seq
                    frame, ctype = self._frame, self._ctype
                yield frame, ctype
        finally:
            with self._cond:
                self._viewers = max(0, self._viewers - 1)
                self._touch_until = max(self._touch_until, time.monotonic() + self.IDLE_CLOSE_SEC)
                self._cond.notify_all()

    def _resolve_device(self) -> str:
        cfg = self.settings.camera_device
        if cfg and cfg != "auto":
            return cfg
        devs = list_cameras()
        return devs[0]["device"] if devs else ""

    def _publish(self, frame: bytes, ctype: str = "image/jpeg") -> None:
        with self._cond:
            self._frame = frame
            self._ctype = ctype
            self._seq += 1
            self._error = ""
            self._cond.notify_all()

    def _should_keep_open(self) -> bool:
        return (self.settings.camera_enabled and not self._stop
                and (self._viewers > 0 or time.monotonic() < self._touch_until))

    def _loop(self) -> None:
        session: _V4L2Session | None = None
        try:
            while True:
                with self._cond:
                    if not self._should_keep_open():
                        if self._stop and (self._viewers > 0 or time.monotonic() < self._touch_until):
                            self._stop = False
                            if session:
                                session.close()
                                session = None
                        else:
                            self._running = False
                            self._active_dev = ""
                            self._cond.notify_all()
                            return

                fps = max(1, min(30, int(self.settings.camera_fps or 15)))
                interval = 1.0 / fps

                if self.simulate:
                    self._active_dev = "sim"
                    self._resolution = "640x480 (SIM)"
                    frame, ctype = render_sim_frame(self._seq + 1)
                    self._publish(frame, ctype)
                    time.sleep(interval)
                    continue

                if session is None:
                    dev = self._resolve_device()
                    if not dev:
                        with self._cond:
                            self._error = "カメラが見つかりません（USB の接続を確認してください）"
                            self._active_dev = ""
                            self._cond.notify_all()
                        time.sleep(1.0)
                        continue
                    try:
                        session = _V4L2Session(
                            dev,
                            int(self.settings.camera_width or 640),
                            int(self.settings.camera_height or 480),
                            fps,
                        )
                        self._active_dev = dev
                        self._resolution = f"{session.width}x{session.height} ({fourcc_str(session.pixfmt)})"
                    except OSError as e:
                        with self._cond:
                            self._error = f"{dev} を開けません: {e.strerror or e}"
                            self._active_dev = ""
                            self._cond.notify_all()
                        session = None
                        time.sleep(1.0)
                        continue

                t0 = time.monotonic()
                try:
                    jpg = session.read_jpeg(timeout=2.0)
                except OSError as e:
                    with self._cond:
                        self._error = f"カメラの読み取りが切れました: {e.strerror or e}"
                        self._cond.notify_all()
                    session.close()
                    session = None
                    time.sleep(0.5)
                    continue

                if jpg:
                    self._publish(jpg, "image/jpeg")
                else:
                    with self._cond:
                        if session and session.pixfmt == PIXFMT_YUYV:
                            self._error = "YUYV 形式の変換には python3-pil が必要です"
                    time.sleep(0.1)

                elapsed = time.monotonic() - t0
                if elapsed < interval:
                    time.sleep(interval - elapsed)
        finally:
            if session:
                session.close()
            with self._cond:
                self._running = False
                self._cond.notify_all()
