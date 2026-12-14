"""Unit tests for the bridge's `get_screenshot` wait (WI 3069).

Run: PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev/mcp -p test_screenshot.py
No test starts the app; the stub bus listens on 127.0.0.1 on an ephemeral port.
"""
import base64
import http.server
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
import sounding_mcp  # noqa: E402


def chunk(kind, data):
    body = kind + data
    return len(data).to_bytes(4, "big") + body + zlib.crc32(body).to_bytes(4, "big")


def make_png(width=16, height=16):
    rows = b"".join(b"\x00" + bytes((x * 7 + y * 13) % 256 for x in range(width * 3))
                    for y in range(height))
    ihdr = width.to_bytes(4, "big") + height.to_bytes(4, "big") + bytes([8, 2, 0, 0, 0])
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(rows, 0))
            + chunk(b"IEND", b""))


class StubBus:
    """`GET /screenshot` answers with the capture path and then writes it the way the app does:
    the file created empty at once, each part appended after `delay`. `parts=None` never creates
    it."""

    def __init__(self, shot, parts, delay):
        bus = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != "/screenshot":
                    self.send_error(404)
                    return
                if parts is not None:
                    bus.start_writer(shot, parts, delay)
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

    def start_writer(self, path, parts, delay):
        Path(path).write_bytes(b"")

        def run():
            for part in parts:
                time.sleep(delay)
                with open(path, "ab") as f:
                    f.write(part)

        self.writer = threading.Thread(target=run, daemon=True)
        self.writer.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)
        if self.writer:
            self.writer.join(timeout=5)


class GetScreenshot(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.shot = Path(self.tmp.name) / "sounding-screenshot.png"
        self.saved = (sounding_mcp.BUS_URL, sounding_mcp.SHOT_TIMEOUT)

    def tearDown(self):
        sounding_mcp.BUS_URL, sounding_mcp.SHOT_TIMEOUT = self.saved
        self.tmp.cleanup()

    def call(self, parts, timeout):
        """Calls the tool against a stub bus, in a daemon thread bounded at the wait plus 5 s, so a
        wait that never ends fails the case instead of hanging the suite."""
        bus = StubBus(self.shot, parts, 0.3)
        sounding_mcp.BUS_URL = f"http://127.0.0.1:{bus.port}"
        sounding_mcp.SHOT_TIMEOUT = timeout
        result = {}
        worker = threading.Thread(
            target=lambda: result.update(sounding_mcp._call_tool("get_screenshot", {})), daemon=True)
        try:
            worker.start()
            worker.join(timeout + 5)
            self.assertFalse(worker.is_alive(), "get_screenshot did not return within its wait")
        finally:
            bus.close()
        return result

    def test_returns_the_whole_capture(self):
        data = make_png()
        half = len(data) // 2
        result = self.call([data[:half], data[half:]], timeout=5)
        self.assertNotIn("isError", result, f"the capture was refused: {result}")
        block = result["content"][0]
        self.assertEqual(block["type"], "image")
        self.assertEqual(base64.b64decode(block["data"]), data,
                         "the image is not the whole PNG the app wrote")

    def test_a_capture_that_never_completes_is_an_error(self):
        data = make_png()
        result = self.call([data[:len(data) // 2]], timeout=1)
        self.assertNotIn("image", [b["type"] for b in result["content"]],
                         "a partial capture was returned as an image")
        self.assertTrue(result.get("isError"), f"no error reported: {result}")
        self.assertIn("was not a whole PNG", result["content"][0]["text"])

    def test_a_capture_that_never_appears_is_an_error(self):
        result = self.call(None, timeout=1)
        self.assertTrue(result.get("isError"), f"no error reported: {result}")
        self.assertIn("screenshot did not appear", result["content"][0]["text"])


if __name__ == "__main__":
    unittest.main()
