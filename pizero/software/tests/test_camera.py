"""Camera V4L2 helpers, JPEG normalisation and HTTP camera endpoints."""

import http.client
import json
import sys
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from flashduck_pi.camera import (  # noqa: E402
    VIDIOC_DQBUF,
    VIDIOC_ENUM_FMT,
    VIDIOC_G_FMT,
    VIDIOC_QBUF,
    VIDIOC_QUERYBUF,
    VIDIOC_QUERYCAP,
    VIDIOC_REQBUFS,
    VIDIOC_S_FMT,
    VIDIOC_S_PARM,
    VIDIOC_STREAMOFF,
    VIDIOC_STREAMON,
    CameraStreamer,
    fourcc,
    fourcc_str,
    normalize_jpeg,
    render_sim_frame,
    yuyv_to_jpeg,
)
from flashduck_pi.config import Settings  # noqa: E402
from flashduck_pi.controller import Controller  # noqa: E402
from flashduck_pi.driver import SimDriver  # noqa: E402
from flashduck_pi.movements import Flashduck  # noqa: E402
from flashduck_pi.sound import Voice  # noqa: E402
from flashduck_pi.web import make_handler  # noqa: E402


class CameraUnitTests(unittest.TestCase):
    def test_fourcc_roundtrip(self):
        self.assertEqual(fourcc_str(fourcc("MJPG")), "MJPG")
        self.assertEqual(fourcc_str(fourcc("YUYV")), "YUYV")

    def test_v4l2_ioctl_numbers_64bit(self):
        if sys.maxsize > 2**32:
            self.assertEqual(VIDIOC_QUERYCAP, 0x80685600)
            self.assertEqual(VIDIOC_ENUM_FMT, 0xC0405602)
            self.assertEqual(VIDIOC_G_FMT, 0xC0D05604)
            self.assertEqual(VIDIOC_S_FMT, 0xC0D05605)
            self.assertEqual(VIDIOC_REQBUFS, 0xC0145608)
            self.assertEqual(VIDIOC_QUERYBUF, 0xC0585609)
            self.assertEqual(VIDIOC_QBUF, 0xC058560F)
            self.assertEqual(VIDIOC_DQBUF, 0xC0585611)
            self.assertEqual(VIDIOC_STREAMON, 0x40045612)
            self.assertEqual(VIDIOC_STREAMOFF, 0x40045613)
            self.assertEqual(VIDIOC_S_PARM, 0xC0CC5616)

    def test_normalize_jpeg_trims_and_injects_dht(self):
        # Minimal fake JPEG without DHT: SOI + APP0 + SOS + payload + EOI + padding
        no_dht = b"\x00\x00\xff\xd8\xff\xe0\x00\x04\x12\x34\xff\xda\x00\x08\x01\x01\x00\x00\x3f\x00\xaa\xff\xd9\x00\x00"
        out = normalize_jpeg(no_dht)
        self.assertIsNotNone(out)
        self.assertTrue(out.startswith(b"\xff\xd8"))
        self.assertTrue(out.endswith(b"\xff\xd9"))
        self.assertIn(b"\xff\xc4", out)

        # Already has DHT -> kept intact without duplicating DHT
        out2 = normalize_jpeg(out)
        self.assertEqual(out2, out)
        self.assertIsNone(normalize_jpeg(b"not a jpeg"))

    def test_yuyv_to_jpeg(self):
        raw = bytes([180, 128, 180, 128]) * (16 * 12 // 2)
        jpg = yuyv_to_jpeg(raw, 16, 12)
        if jpg is not None:  # Pillow installed
            self.assertTrue(jpg.startswith(b"\xff\xd8"))
            self.assertTrue(jpg.endswith(b"\xff\xd9"))

    def test_sim_frame_and_web_endpoints(self):
        frame, ctype = render_sim_frame(1, t=1700000000.0)
        self.assertGreater(len(frame), 100)
        self.assertIn(ctype, ("image/jpeg", "image/svg+xml"))

        with tempfile.TemporaryDirectory() as tmp:
            cfg_file = Path(tmp) / "config.json"
            settings = Settings()
            # Monkey-patch save path via a subclass wrapper or temporary FLASHDUCK_CONFIG
            orig_save = settings.save
            settings.save = lambda path=cfg_file: orig_save(cfg_file)

            duck = Flashduck(SimDriver(), settings)
            ctrl = Controller(duck, settings, Voice(settings, dry=True))
            cam = CameraStreamer(settings, simulate=True)
            cam.IDLE_CLOSE_SEC = 0.3
            srv = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(ctrl, simulate=True, camera=cam))
            port = srv.server_address[1]
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            try:
                # 1. GET /api/camera
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("GET", "/api/camera")
                res = conn.getresponse()
                self.assertEqual(res.status, 200)
                st = json.loads(res.read().decode("utf-8"))
                self.assertTrue(st["available"])
                self.assertTrue(st["enabled"])
                conn.close()

                # 2. GET /api/camera/snapshot
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("GET", "/api/camera/snapshot")
                res = conn.getresponse()
                self.assertEqual(res.status, 200)
                snap_body = res.read()
                self.assertGreater(len(snap_body), 100)
                conn.close()

                # 3. GET /api/camera/stream (read first multipart frame, then disconnect)
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("GET", "/api/camera/stream")
                res = conn.getresponse()
                self.assertEqual(res.status, 200)
                self.assertIn("multipart/x-mixed-replace", res.getheader("Content-Type", ""))
                chunk = res.fp.read(512)
                self.assertIn(b"--frame\r\nContent-Type:", chunk)
                conn.close()

                # 4. POST /api/camera updates rotation, mirror, fps and rejects bad device path
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("POST", "/api/camera",
                             body=json.dumps({"rotate": 180, "mirror": True, "fps": 10}),
                             headers={"Content-Type": "application/json"})
                res = conn.getresponse()
                self.assertEqual(res.status, 200)
                updated = json.loads(res.read().decode("utf-8"))["result"]
                self.assertEqual(updated["rotate"], 180)
                self.assertTrue(updated["mirror"])
                self.assertEqual(updated["fps"], 10)
                conn.close()

                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("POST", "/api/camera",
                             body=json.dumps({"device": "/etc/passwd"}),
                             headers={"Content-Type": "application/json"})
                res = conn.getresponse()
                self.assertEqual(res.status, 400)
                res.read()
                conn.close()
            finally:
                srv.shutdown()
                srv.server_close()
                ctrl.shutdown()


if __name__ == "__main__":
    unittest.main()
