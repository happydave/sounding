"""Unit tests for `dev/check_assets.py`, over a small repository in a temporary folder.

Run: PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev -p test_check_assets.py
"""
import contextlib
import hashlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_assets  # noqa: E402

FILES = {"wheel.glb": b"round thing", "manifest.json": b"{}"}


def entry(name, data):
    return {"format": name, "content_hash": "sha256:" + hashlib.sha256(data).hexdigest(), "bytes": len(data)}


class CheckAssets(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.kit = self.root / check_assets.ASSETS / "kit"
        self.kit.mkdir(parents=True)
        (self.root / "dev/assets").mkdir(parents=True)
        for name, data in FILES.items():
            (self.kit / name).write_bytes(data)
        (self.kit / "ATTRIBUTION.md").write_text("ours")
        self.intent = {"game": "g", "lane": "standalone_redistributable", "entries": [{"id": "kit"}]}
        self.lock = {"game": "g", "resolved": [
            {"id": "kit", "version": "kit.1", "representations": [entry(n, d) for n, d in FILES.items()]}]}
        self.reps = self.lock["resolved"][0]["representations"]

    def run_check(self):
        """The exit status and the lines printed."""
        for path, doc in ((check_assets.INTENT, self.intent), (check_assets.LOCK, self.lock)):
            if doc is not None:
                (self.root / path).write_text(doc if isinstance(doc, str) else json.dumps(doc))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            status = check_assets.main(["check_assets.py", str(self.root)])
        return status, out.getvalue().splitlines()

    def refused(self, *faults):
        """The check fails with exactly these faults, each given by what its line holds."""
        status, lines = self.run_check()
        self.assertEqual(status, 1, lines)
        self.assertEqual(len(lines) - 1, len(faults), lines)
        for fault, line in zip(faults, lines):
            self.assertIn(fault, line)

    def test_a_clean_set_passes_and_says_how_many(self):
        self.assertEqual(self.run_check(), (0, ["2 files compared, 0 faults"]))

    def test_a_byte_changed_with_the_size_kept(self):
        (self.kit / "wheel.glb").write_bytes(b"round thinG")
        self.refused("kit/wheel.glb: its hash is not")

    def test_the_right_hash_with_a_wrong_size(self):
        self.reps[0]["bytes"] += 1
        self.refused("kit/wheel.glb: 11 bytes, the lockfile says 12")

    def test_a_missing_file(self):
        (self.kit / "wheel.glb").unlink()
        self.refused("kit/wheel.glb: missing")

    def test_no_folder_for_an_asset(self):
        self.kit.rename(self.root / "elsewhere")
        self.refused("kit/manifest.json: missing", "kit/wheel.glb: missing")

    def test_an_extra_file(self):
        (self.kit / "old.glb").write_bytes(b"left over")
        self.refused("kit/old.glb: not in the lockfile")

    def test_an_asset_only_in_the_intent(self):
        self.intent["entries"].append({"id": "more"})
        self.refused("more: in the intent and not in the lockfile")

    def test_an_asset_only_in_the_lockfile(self):
        self.intent["entries"] = []
        self.refused("kit: in the lockfile and not in the intent")

    def test_a_lane_that_is_not_for_giving_files_away(self):
        for lane in ("commercial_in_game", None):
            with self.subTest(lane=lane):
                self.intent["lane"] = lane
                self.refused(f"the lane is {lane!r}")
        del self.intent["lane"]
        self.refused("the lane is None")

    def test_no_lockfile(self):
        self.lock = None
        self.refused("cannot read")

    def test_a_lockfile_that_cannot_be_used(self):
        for text in ("{", "[]", "{}", '{"resolved": [{"id": "kit"}]}'):
            with self.subTest(text=text):
                self.lock = text
                self.refused("cannot read")

    def test_a_lockfile_with_no_asset(self):
        self.lock["resolved"] = []
        self.refused("names no asset", "kit: in the intent and not in the lockfile")

    def test_an_asset_locked_twice(self):
        first = {"id": "kit", "representations": [entry("wheel.glb", b"round thinG"), entry("gone.glb", b"")]}
        self.lock["resolved"].insert(0, first)
        self.refused("kit: in the lockfile more than once", "kit/manifest.json: not in the lockfile",
                     "kit/gone.glb: missing", "kit/wheel.glb: its hash is not")

    def test_a_file_locked_twice(self):
        self.reps.insert(0, entry("wheel.glb", b"round thinG"))
        self.refused("kit/wheel.glb: in the lockfile more than once", "kit/wheel.glb: its hash is not")

    def test_an_asset_with_no_file(self):
        self.reps.clear()
        for name in FILES:
            (self.kit / name).unlink()
        self.refused("kit: the lockfile names no file")

    def test_a_file_that_is_a_link(self):
        (self.kit / "wheel.glb").rename(self.root / "elsewhere")
        (self.kit / "wheel.glb").symlink_to(self.root / "elsewhere")
        self.refused("kit/wheel.glb: is a link")

    def test_a_folder_that_is_a_link(self):
        self.kit.rename(self.root / "elsewhere")
        self.kit.symlink_to(self.root / "elsewhere")
        self.refused("kit: is a link")

    def test_a_file_that_cannot_be_read(self):
        (self.kit / "wheel.glb").unlink()
        (self.kit / "wheel.glb").mkdir()
        self.refused("kit/wheel.glb: cannot be read")

    def test_a_name_that_is_not_text(self):
        self.lock["resolved"].append({"id": 7, "representations": []})
        self.refused("7 is not a plain name")
        self.lock["resolved"][1]["id"] = ["kit"]
        self.refused("['kit'] is not a plain name")
        del self.lock["resolved"][1]
        self.intent["entries"].append({"id": 7})
        self.refused("7 is not a plain name")

    def test_a_file_name_that_leaves_the_folder(self):
        outside = self.kit.parent / "out.glb"
        outside.write_bytes(b"outside")
        for name in ("../out.glb", str(outside), ".."):
            with self.subTest(name=name):
                self.reps[:] = [entry(name, b"outside")]
                self.refused("is not a plain name")

    def test_an_asset_that_leaves_the_folder(self):
        self.lock["resolved"][0]["id"] = "../models/kit"
        self.intent["entries"] = [{"id": "../models/kit"}]
        self.refused("is not a plain name")


if __name__ == "__main__":
    unittest.main()
