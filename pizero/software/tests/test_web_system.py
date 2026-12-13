"""Settings page helpers and the browser terminal, without real hardware."""

import json
import os
import socket
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from flashduck_pi.system import System, SystemError_, split_terse, valid_psk  # noqa: E402
from flashduck_pi.terminal import FrameReader, encode_frame, serve_terminal  # noqa: E402


def client_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    mask = os.urandom(4)
    n = len(payload)
    head = bytes([0x80 | opcode]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + n.to_bytes(2, "big"))
    return head + mask + bytes(c ^ mask[i % 4] for i, c in enumerate(payload))


class SystemTests(unittest.TestCase):
    def test_terse_split_keeps_escaped_colons(self):
        self.assertEqual(split_terse(r"my\:net:1234:802-11-wireless:yes"),
                         ["my:net", "1234", "802-11-wireless", "yes"])

    def test_psk_rules(self):
        self.assertTrue(valid_psk(""))
        self.assertTrue(valid_psk("12345678"))
        self.assertFalse(valid_psk("short"))
        self.assertTrue(valid_psk("0" * 64))

    def test_dry_add_delete(self):
        s = System(dry=True)
        s.add_network("office", "longenough")
        names = [n["name"] for n in s.saved_networks()]
        self.assertIn("office", names)
        uuid = next(n["uuid"] for n in s.saved_networks() if n["name"] == "office")
        s.delete_network(uuid)
        self.assertNotIn("office", [n["name"] for n in s.saved_networks()])
        with self.assertRaises(SystemError_):
            s.delete_network("; rm -rf /")
        with self.assertRaises(SystemError_):
            s.power("halt-and-catch-fire")


class TerminalTests(unittest.TestCase):
    def test_frame_roundtrip(self):
        r = FrameReader()
        data = client_frame(b"x" * 300) + client_frame(b"hi")
        out = r.feed(data[:5]) + r.feed(data[5:])
        self.assertEqual(out, [(1, b"x" * 300), (1, b"hi")])
        self.assertEqual(encode_frame(b"ab")[:2], bytes([0x82, 2]))

    def test_shell_over_websocket(self):
        a, b = socket.socketpair()
        t = threading.Thread(target=serve_terminal, args=(b, "nobody", ["/bin/sh", "-i"]), daemon=True)
        t.start()
        a.sendall(client_frame(json.dumps({"r": [90, 20]}).encode()))
        a.sendall(client_frame(json.dumps({"i": "echo ok-$((40+2)); stty size; exit\n"}).encode()))
        a.settimeout(5)
        got, reader = b"", FrameReader()
        deadline = time.time() + 5
        while time.time() < deadline and b"20 90" not in got:
            chunk = a.recv(65536)
            if not chunk:
                break
            # server frames are unmasked; FrameReader handles both
            for _, payload in reader.feed(chunk):
                got += payload
        self.assertIn(b"ok-42", got)
        self.assertIn(b"20 90", got)
        t.join(5)


if __name__ == "__main__":
    unittest.main()
