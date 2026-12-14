"""Unit tests for `dev/mp_e2e.py`'s screenshot copy (WI 3068).

Run: PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev -p test_mp_e2e.py
No test starts the app; the stub bus listens on 127.0.0.1 on an ephemeral port.
"""
import contextlib
import http.server
import io
import json
import os
import sys
import tempfile
import threading
import time
import unittest
import zlib
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mp_e2e  # noqa: E402


def chunk(kind, data):
    body = kind + data
    return len(data).to_bytes(4, "big") + body + zlib.crc32(body).to_bytes(4, "big")


def make_png(width=16, height=16):
    rows = b"".join(b"\x00" + bytes((x * 7 + y * 13) % 256 for x in range(width * 3))
                    for y in range(height))
    ihdr = width.to_bytes(4, "big") + height.to_bytes(4, "big") + bytes([8, 2, 0, 0, 0])
    return (mp_e2e.PNG_SIGNATURE + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(rows, 0))
            + chunk(b"IEND", b""))


def slow_writer(path, parts, delay):
    """Creates path empty at once, as `File::create` does, then appends each part after delay."""
    Path(path).write_bytes(b"")

    def run():
        for part in parts:
            time.sleep(delay)
            with open(path, "ab") as f:
                f.write(part)

    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t


class PngWhole(unittest.TestCase):
    def test_whole_png_and_every_prefix(self):
        data = make_png()
        self.assertTrue(mp_e2e.png_whole(data))
        partial = [n for n in range(len(data)) if mp_e2e.png_whole(data[:n])]
        self.assertEqual(partial, [], "a prefix of the PNG was judged whole")

    def test_bad_crc_and_trailing_bytes_are_not_whole(self):
        data = bytearray(make_png())
        data[-1] ^= 0xFF
        self.assertFalse(mp_e2e.png_whole(bytes(data)), "IEND with a bad CRC was judged whole")
        self.assertFalse(mp_e2e.png_whole(make_png() + b"\x00"), "bytes after IEND were judged whole")


class CopyWholePng(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = Path(self.tmp.name)
        self.src, self.dest = self.d / "shot.png", self.d / "out.png"

    def tearDown(self):
        self.tmp.cleanup()

    def test_waits_for_the_whole_file(self):
        data = make_png()
        half = len(data) // 2
        writer = slow_writer(self.src, [data[:half], data[half:]], 0.3)
        mp_e2e.copy_whole_png(self.src, self.dest, timeout=5, interval=0.05)
        writer.join(timeout=5)
        self.assertEqual(self.dest.read_bytes(), data, "the copy is not the whole image the app wrote")

    def test_never_whole_times_out_and_writes_nothing(self):
        data = make_png()
        self.src.write_bytes(data[:len(data) - 5])
        with self.assertRaises(TimeoutError):
            mp_e2e.copy_whole_png(self.src, self.dest, timeout=0.5, interval=0.05)
        self.assertFalse(self.dest.exists(), "a capture that never completed was copied")


class StubBus:
    """`GET /screenshot` answers with the capture path and starts writing it, as the app does."""

    def __init__(self, shot, parts, delay):
        bus = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != "/screenshot":
                    self.send_error(404)
                    return
                bus.writer = slow_writer(shot, parts, delay)
                body = json.dumps({"ok": True, "path": str(shot)}).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        self.writer = None
        self.server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)
        if self.writer:
            self.writer.join(timeout=5)


class HarnessScreenshot(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = Path(self.tmp.name)
        self.out = self.d / "evidence"
        self.out.mkdir()
        self.h = mp_e2e.Harness.__new__(mp_e2e.Harness)
        self.h.out = self.out

    def tearDown(self):
        self.tmp.cleanup()

    def shoot(self, parts, timeout):
        bus = StubBus(self.d / "sounding-screenshot-1.png", parts, 0.3)
        self.h.shot_timeout = timeout
        printed = io.StringIO()
        try:
            with contextlib.redirect_stdout(printed):
                self.h.screenshot("bravo-pad", bus.port)
        finally:
            bus.close()
        return printed.getvalue()

    def test_copies_the_whole_capture(self):
        data = make_png()
        half = len(data) // 2
        printed = self.shoot([data[:half], data[half:]], timeout=5)
        self.assertEqual((self.out / "bravo-pad.png").read_bytes(), data,
                         f"the evidence copy is not the whole capture; harness said {printed!r}")
        self.assertIn("screenshot -> bravo-pad.png", printed)

    def test_reports_a_capture_that_never_completes(self):
        data = make_png()
        printed = self.shoot([data[:len(data) // 2]], timeout=1)
        self.assertFalse((self.out / "bravo-pad.png").exists(), "a partial capture reached the evidence")
        self.assertIn("WARNING: bravo-pad screenshot not captured", printed)


if __name__ == "__main__":
    unittest.main()
