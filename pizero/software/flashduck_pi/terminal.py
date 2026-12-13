"""Browser terminal: a minimal WebSocket server bridged to a pseudo-terminal.

The shell starts as `su -l <user>`, so the Pi asks for that account's
password before anything runs; the web console's own service account
cannot open a shell by itself. Standard library only.

Protocol: the browser sends JSON text frames, {"i": "<typed text>"} or
{"r": [cols, rows]}; the server sends raw terminal output as binary frames.
"""

from __future__ import annotations

import base64
import fcntl
import hashlib
import json
import os
import pwd
import re
import select
import signal
import socket
import struct
import termios

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SU = "/bin/su"


def accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()


def encode_frame(payload: bytes, opcode: int = 0x2) -> bytes:
    """Server-to-client frame (never masked)."""
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x80 | opcode, n)
    elif n < 1 << 16:
        head = struct.pack("!BBH", 0x80 | opcode, 126, n)
    else:
        head = struct.pack("!BBQ", 0x80 | opcode, 127, n)
    return head + payload


class FrameReader:
    """Incremental parser for client-to-server frames (always masked)."""

    MAX = 1 << 20

    def __init__(self) -> None:
        self.buf = b""

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf += data
        out = []
        while True:
            if len(self.buf) < 2:
                return out
            b0, b1 = self.buf[0], self.buf[1]
            n, pos = b1 & 0x7F, 2
            if n == 126:
                if len(self.buf) < 4:
                    return out
                n, pos = struct.unpack("!H", self.buf[2:4])[0], 4
            elif n == 127:
                if len(self.buf) < 10:
                    return out
                n, pos = struct.unpack("!Q", self.buf[2:10])[0], 10
            if n > self.MAX:
                raise ValueError("frame too large")
            masked = b1 & 0x80
            if len(self.buf) < pos + (4 if masked else 0) + n:
                return out
            if masked:
                mask = self.buf[pos:pos + 4]
                pos += 4
                payload = bytes(c ^ mask[i % 4] for i, c in enumerate(self.buf[pos:pos + n]))
            else:
                payload = self.buf[pos:pos + n]
            self.buf = self.buf[pos + n:]
            out.append((b0 & 0x0F, payload))


def login_user_ok(user: str) -> bool:
    """Only ordinary login accounts (uid >= 1000), never root or system users."""
    if not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", user):
        return False
    try:
        pw = pwd.getpwnam(user)
    except KeyError:
        return False
    return pw.pw_uid >= 1000 and not pw.pw_shell.endswith(("nologin", "false"))


def set_winsize(fd: int, cols: int, rows: int) -> None:
    cols, rows = max(10, min(int(cols), 500)), max(4, min(int(rows), 200))
    fcntl.ioctl(fd, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))


def serve_terminal(sock: socket.socket, user: str, argv: list[str] | None = None) -> None:
    """Run a shell on a pty and relay it over an already-upgraded WebSocket.

    `argv` overrides the command (used by tests and the simulator)."""
    argv = argv or [SU, "-l", user]
    pid, fd = os.forkpty()
    if pid == 0:  # child
        os.environ.update(TERM="xterm-256color", LANG=os.environ.get("LANG", "C.UTF-8"))
        try:
            os.execv(argv[0], argv)
        finally:
            os._exit(127)
    reader = FrameReader()
    try:
        set_winsize(fd, 80, 24)
        while True:
            r, _, _ = select.select([sock, fd], [], [], 30)
            if not r:
                sock.sendall(encode_frame(b"", 0x9))  # ping keeps proxies/phones from idling out
                continue
            if fd in r:
                try:
                    data = os.read(fd, 65536)
                except OSError:
                    data = b""
                if not data:
                    break
                sock.sendall(encode_frame(data))
            if sock in r:
                data = sock.recv(65536)
                if not data:
                    break
                for op, payload in reader.feed(data):
                    if op == 0x8:  # close
                        raise ConnectionAbortedError
                    if op == 0x9:
                        sock.sendall(encode_frame(payload, 0xA))
                    elif op in (0x1, 0x2):
                        msg = json.loads(payload)
                        if "i" in msg:
                            os.write(fd, str(msg["i"]).encode("utf-8"))
                        if "r" in msg:
                            set_winsize(fd, *msg["r"][:2])
    except (ConnectionError, OSError, ValueError):
        pass
    finally:
        try:
            sock.sendall(encode_frame(b"", 0x8))
        except OSError:
            pass
        try:
            os.kill(pid, signal.SIGHUP)
        except ProcessLookupError:
            pass
        os.close(fd)
        try:
            os.waitpid(pid, 0)
        except ChildProcessError:
            pass
