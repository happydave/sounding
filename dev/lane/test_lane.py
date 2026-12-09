"""Unit tests for the visual-test lane's pure parts and image checks (WI 2991).

Run: PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev/lane
No test starts the app, ssh, rsync or reeve, and no test hands a destructive step a path it did not
create: the predicates are called directly.
"""
import json
import os
import stat
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lanecore as core  # noqa: E402
import laneimg  # noqa: E402
import lane  # noqa: E402
from PIL import Image  # noqa: E402

HW = {"host": "ai3", "gpu": "NVIDIA GeForce RTX 5090", "driver": "615.71.09", "vbios": "98", "kernel": "7"}
POSE = {"id": "p@start", "args": ["p"], "golden": True, "shot_frame": 600, "ready_window": 300,
        "size": [8, 8]}


def write_json(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f)


def png(path, colour=(10, 20, 30), size=(8, 8), poke=None):
    im = Image.new("RGB", size, colour)
    if poke:
        im.putpixel(poke[0], poke[1])
    im.save(path)
    return path


class TreeHash(unittest.TestCase):
    def test_order_independent_and_content_sensitive(self):
        a = [("a.rs", "1"), ("b.rs", "2")]
        self.assertEqual(core.code_tree_hash(a), core.code_tree_hash(list(reversed(a))))
        self.assertNotEqual(core.code_tree_hash(a), core.code_tree_hash([("a.rs", "1"), ("b.rs", "3")]))
        self.assertNotEqual(core.code_tree_hash(a), core.code_tree_hash([("a.rs", "1"), ("c.rs", "2")]))

    def test_goldens_manifest_is_not_part_of_the_identity(self):
        a = [("a.rs", "1")]
        self.assertEqual(core.code_tree_hash(a), core.code_tree_hash(a + [(core.GOLDENS_REL, "x")]))
        self.assertNotEqual(core.code_tree_hash(a), core.code_tree_hash(a + [(core.POSES_REL, "x")]))

    def test_one_byte_moves_the_hash_through_file_digests(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "f"), "w") as f:
                f.write("abc")
            h1 = core.code_tree_hash(core.tree_pairs(d, core.walk_files(d)))
            with open(os.path.join(d, "f"), "w") as f:
                f.write("abd")
            self.assertNotEqual(h1, core.code_tree_hash(core.tree_pairs(d, core.walk_files(d))))


class Prune(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = os.path.join(self.tmp.name, "tree")
        os.makedirs(os.path.join(self.root, "sub"))
        for f in ("keep.rs", "stale.rs", "sub/old.rs"):
            with open(os.path.join(self.root, f), "w"):
                pass

    def tearDown(self):
        self.tmp.cleanup()

    def test_only_unlisted_files_inside_the_tree(self):
        got = core.prune_targets(self.root, self.root, ["keep.rs"], core.walk_files(self.root))
        self.assertEqual(sorted(os.path.relpath(g, self.root) for g in got), ["stale.rs", "sub/old.rs"])

    def test_refuses_a_root_that_is_not_the_lane_tree(self):
        for root in ("/", os.path.expanduser("~"), self.tmp.name, ""):
            with self.assertRaises(ValueError, msg=root):
                core.prune_targets(root, self.root, ["keep.rs"], ["x"])

    def test_refuses_home_and_slash_even_when_expected(self):
        for root in ("/", os.path.expanduser("~")):
            with self.assertRaises(ValueError, msg=root):
                core.prune_targets(root, root, ["keep.rs"], ["x"])

    def test_refuses_an_empty_keep_list(self):
        with self.assertRaises(ValueError):
            core.prune_targets(self.root, self.root, [], core.walk_files(self.root))

    def test_refuses_candidates_that_climb_out(self):
        for bad in ("../outside", "/etc/passwd", "sub/../../x"):
            with self.assertRaises(ValueError, msg=bad):
                core.prune_targets(self.root, self.root, ["keep.rs"], [bad])

    def test_refuses_a_candidate_under_a_symlink_out_of_the_tree(self):
        os.symlink(self.tmp.name, os.path.join(self.root, "link"))
        with self.assertRaises(ValueError):
            core.prune_targets(self.root, self.root, ["keep.rs"], ["link/tree"])


class RunRemoval(unittest.TestCase):
    def test_only_a_fully_verified_run_directly_under_runs(self):
        runs = "/home/x/sounding-lane/runs"
        files = {"a": "1", "b": "2"}
        self.assertEqual(core.may_remove_run(runs + "/r1", runs, dict(files), dict(files)), (True, ""))
        for path in (runs, "/home/x", runs + "/r1/deeper", "/", ""):
            self.assertFalse(core.may_remove_run(path, runs, files, files)[0], path)
        self.assertFalse(core.may_remove_run(runs + "/r1", runs, {"a": "1"}, files)[0])
        self.assertFalse(core.may_remove_run(runs + "/r1", runs, {"a": "1", "b": "x"}, files)[0])
        self.assertFalse(core.may_remove_run(runs + "/r1", runs, {}, {})[0])


def compare_with(status, repeats=2, hashes=("h", "h"), failures=()):
    return {"poses": {"p@start": {"status": status, "repeats": repeats, "hashes": list(hashes),
                                  "failures": list(failures)}}}


class Approval(unittest.TestCase):
    poses = {"p@start": POSE, "q@start": dict(POSE, id="q@start", golden=None, allowance={"wi": "9"})}

    def test_a_clean_moved_pose_is_approvable(self):
        self.assertEqual(core.approval_refusals("p@start", compare_with("moved"), self.poses, "t", "t"), [])

    def test_each_refusal(self):
        cases = [
            (compare_with("smoke-fail", failures=["exit 3"]), "t", "smoke"),
            (compare_with("new", repeats=1, hashes=("h",)), "t", "repeat"),
            (compare_with("unstable", hashes=("h", "k")), "t", "differ"),
            (compare_with("moved"), "other", "code tree"),
        ]
        for comp, run_hash, word in cases:
            refusals = core.approval_refusals("p@start", comp, self.poses, run_hash, "t")
            self.assertTrue(any(word in r for r in refusals), (word, refusals))
        comp = {"poses": {"q@start": compare_with("allowance")["poses"]["p@start"]}}
        self.assertTrue(any("allowance" in r for r in core.approval_refusals("q@start", comp, self.poses, "t", "t")))


LOG_OK = 'INFO AdapterInfo { name: "NVIDIA GeForce RTX 5090", vendor: 1, driver_info: "615.71.09", backend: Vulkan }\n'
SIDE_OK = {"ready": True, "errors": [], "sky": {"optics": {"atmosphere": True}}}


class Judge(unittest.TestCase):
    pose = dict(POSE, expect={"atmosphere": True})

    def j(self, exit_code=0, owner=7, log=LOG_OK, side=SIDE_OK, flat=False, allow=()):
        return core.judge(self.pose, exit_code, owner, 7, core.scan_log(log, list(allow)), side, flat, True)

    def test_a_clean_launch_passes(self):
        self.assertEqual(self.j(), [])

    def test_each_check_fails_alone(self):
        cases = {
            "exit": dict(exit_code=3),
            "bus not ours": dict(owner=8),
            "Path not found": dict(log=LOG_OK + "WARN Path not found: x\n"),
            "panicked": dict(log=LOG_OK + "thread 'main' panicked at x\n"),
            "ERROR": dict(log=LOG_OK + "2026 ERROR bevy: boom\n"),
            "adapter": dict(log='AdapterInfo { name: "llvmpipe", driver_info: "x" }\n'),
            "not ready": dict(side=dict(SIDE_OK, ready=False, not_ready=[{"source": "s", "last_pending_frame": 5}])),
            "load error": dict(side=dict(SIDE_OK, errors=["asset load failed"])),
            "atmosphere": dict(side=dict(SIDE_OK, sky={"optics": {"atmosphere": False}})),
            "flat": dict(flat=True),
            "no sidecar": dict(side=None),
        }
        for word, kw in cases.items():
            got = self.j(**kw)
            self.assertEqual(len(got), 1, (word, got))
            self.assertIn(word, got[0])

    def test_an_allowlisted_error_line_passes(self):
        self.assertEqual(self.j(log=LOG_OK + "x ERROR gilrs: no device\n",
                                allow=[{"pattern": "gilrs", "reason": "r"}]), [])

    def test_ansi_colour_does_not_hide_an_error(self):
        self.assertTrue(self.j(log=LOG_OK + "\x1b[2mt\x1b[0m \x1b[31mERROR\x1b[0m boom\n"))


def launch(h, failures=()):
    return {"hash": h, "failures": list(failures)}


class Classify(unittest.TestCase):
    golden = dict(HW, pixel_sha256="g")

    def test_every_status(self):
        c = lambda pose, ls, g=self.golden: core.classify(pose, ls, g, HW)["status"]  # noqa: E731
        self.assertEqual(c(POSE, [launch("g"), launch("g")]), "pass")
        self.assertEqual(c(POSE, [launch("x"), launch("x")]), "moved")
        self.assertEqual(c(POSE, [launch("x"), launch("x")], None), "new")
        self.assertEqual(c(POSE, [launch("g"), launch("x")]), "unstable")
        self.assertEqual(c(POSE, [launch("x"), launch("g")]), "unstable")
        self.assertEqual(c(POSE, [launch("g", ["exit 3"]), launch("g")]), "smoke-fail")
        self.assertEqual(c(POSE, []), "smoke-fail")
        allowed = dict(POSE, golden=None, allowance={"wi": "1"})
        self.assertEqual(c(allowed, [launch("a"), launch("b")]), "allowance")
        self.assertEqual(c(allowed, [launch("a", ["panicked"])]), "smoke-fail")

    def test_other_hardware_is_a_rebaseline_even_when_pixels_match(self):
        for key in ("host", "gpu", "driver"):
            g = dict(self.golden, **{key: "other"})
            self.assertEqual(core.classify(POSE, [launch("g"), launch("g")], g, HW)["status"], "rebaseline")
        g = dict(self.golden, vbios="other", kernel="other")
        self.assertEqual(core.classify(POSE, [launch("g"), launch("g")], g, HW)["status"], "pass")

    def test_a_run_needs_a_pass_and_nothing_failing(self):
        mk = lambda *s: {"poses": {str(i): {"status": x} for i, x in enumerate(s)}}  # noqa: E731
        self.assertTrue(core.run_passes(mk("pass", "allowance")))
        self.assertFalse(core.run_passes(mk("allowance")))
        self.assertFalse(core.run_passes(mk()))
        for bad in core.FAILING:
            self.assertFalse(core.run_passes(mk("pass", bad)), bad)


class Images(unittest.TestCase):
    def test_one_pixel_one_channel_is_exactly_one_changed_pixel(self):
        with tempfile.TemporaryDirectory() as d:
            a = png(os.path.join(d, "a.png"))
            b = png(os.path.join(d, "b.png"), poke=((3, 4), (11, 20, 30)))
            self.assertEqual(laneimg.diff_stats(a, b), {"n_gt0": 1, "n_gt16": 0, "max": 1})
            self.assertNotEqual(laneimg.pixel_hash(a)[0], laneimg.pixel_hash(b)[0])
            self.assertEqual(laneimg.pixel_hash(a)[0], laneimg.pixel_hash(png(os.path.join(d, "c.png")))[0])
            self.assertEqual(laneimg.diff_stats(a, a), {"n_gt0": 0, "n_gt16": 0, "max": 0})

    def test_flat_frames(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertTrue(laneimg.is_flat(png(os.path.join(d, "a.png"), (0, 0, 0))))
            self.assertFalse(laneimg.is_flat(png(os.path.join(d, "b.png"), (0, 0, 0), poke=((0, 0), (0, 0, 1)))))

    def test_the_size_is_part_of_the_pixel_hash(self):
        with tempfile.TemporaryDirectory() as d:
            a = png(os.path.join(d, "a.png"), size=(4, 2))
            b = png(os.path.join(d, "b.png"), size=(2, 4))
            self.assertNotEqual(laneimg.pixel_hash(a)[0], laneimg.pixel_hash(b)[0])


class Poses(unittest.TestCase):
    def test_the_shipped_pose_list_loads_and_each_pose_holds_one_kind(self):
        doc = core.load_poses(core.read_text(os.path.join(lane.REPO, core.POSES_REL)))
        for p in doc["poses"]:
            self.assertNotEqual(bool(p.get("golden")), bool(p.get("allowance")), p["id"])

    def test_refusals(self):
        base = {"defaults": {}, "poses": [dict(POSE)]}
        bad = [
            {"poses": [dict(POSE), dict(POSE)]},
            {"poses": [dict(POSE, allowance={"wi": "1"})]},
            {"poses": [dict(POSE, golden=None)]},
            {"poses": [dict(POSE, golden=None, allowance={"wi": " "})]},
            {"poses": [dict(POSE, disabled={"reason": "x"})]},
        ]
        core.load_poses(json.dumps(base))
        for doc in bad:
            with self.assertRaises(ValueError, msg=doc):
                core.load_poses(json.dumps(doc))

    def test_the_plan_carries_actions_and_extra_shots(self):
        pose = dict(POSE, actions=[{"frame": 1, "debug": {"named_pose": "x"}}])
        plan = core.capture_plan(pose, "/o", [600, 1200])
        self.assertEqual(plan["shots"], [{"frame": 600, "name": "main"}, {"frame": 1200, "name": "f1200"}])
        self.assertEqual(plan["actions"], [{"frame": 1, "debug": {"named_pose": "x"}}])
        self.assertEqual(core.launch_deadline_s(plan), 1200 / 60 * 3 + 60)


class BusOwner(unittest.TestCase):
    def test_verdicts(self):
        self.assertEqual(lane.bus_owner([None, 0, 7], 7), 7)
        self.assertEqual(lane.bus_owner([7, 8], 7), 8)
        self.assertEqual(lane.bus_owner([0, None], 7), 0)
        self.assertEqual(lane.bus_owner([], 7), 0)


class Goldens(unittest.TestCase):
    MANIFEST = {"hardware": HW, "commit": "c", "dirty": False, "code_tree_sha256": "t", "bevy": "0.19.1",
                "run_id": "r1", "launches": [{"pose": "p@start", "repeat": 0, "dir": "p@start/r0",
                                              "hash": "h", "png_sha256": "s", "size": [8, 8]}]}

    def test_the_entry_records_the_hardware_and_tree(self):
        e = core.golden_entry(self.MANIFEST, self.MANIFEST["launches"][0])
        for k in ("host", "gpu", "driver", "vbios", "kernel", "commit", "tree_dirty", "code_tree_sha256",
                  "bevy", "resolution", "run_id", "pixel_sha256", "png_sha256"):
            self.assertIn(k, e)
        self.assertEqual(e["resolution"], "8x8")

    def _approve(self, compare, current_hash="t"):
        d = tempfile.mkdtemp()
        run = os.path.join(d, "run")
        os.makedirs(os.path.join(run, "p@start", "r0", "out"))
        png(os.path.join(run, "p@start", "r0", "out", "main.png"))
        write_json(os.path.join(run, "manifest.json"), self.MANIFEST)
        write_json(os.path.join(run, "compare.json"), compare)
        repo = os.path.join(d, "repo")
        os.makedirs(os.path.join(repo, "dev", "lane"))
        write_json(os.path.join(repo, core.POSES_REL), {"poses": [POSE]})
        gold = os.path.join(repo, core.GOLDENS_REL)
        before = core.dump_goldens({"version": 1, "goldens": {"other@start": {"x": 1}}})
        with open(gold, "w") as f:
            f.write(before)
        saved = lane.REPO, lane.STORE, lane.local_tree
        lane.REPO, lane.STORE, lane.local_tree = repo, os.path.join(d, "store"), lambda: ([], current_hash)
        try:
            code = 0
            try:
                lane.main(["approve", run])
            except SystemExit as e:
                code = e.code
        finally:
            lane.REPO, lane.STORE, lane.local_tree = saved
        return code, before, core.read_text(gold), d

    def test_approval_writes_only_the_named_entry_and_the_store(self):
        code, before, after, d = self._approve(compare_with("moved"))
        self.assertIn(code, (0, None))
        doc = json.loads(after)
        self.assertEqual(sorted(doc["goldens"]), ["other@start", "p@start"])
        self.assertEqual(doc["goldens"]["other@start"], {"x": 1})
        self.assertEqual(doc["goldens"]["p@start"]["pixel_sha256"], "h")
        self.assertTrue(os.path.exists(os.path.join(d, "store", "h.png")))
        self.assertEqual(after, core.dump_goldens(doc))

    def test_a_refused_approval_leaves_the_manifest_byte_identical(self):
        code, before, after, d = self._approve(compare_with("moved"), current_hash="changed")
        self.assertEqual(code, 1)
        self.assertEqual(before, after)
        self.assertFalse(os.path.exists(os.path.join(d, "store")))

    def test_compare_and_report_never_write_the_manifest(self):
        with tempfile.TemporaryDirectory() as d:
            tree = os.path.join(d, "tree")
            os.makedirs(os.path.join(tree, "dev", "lane"))
            gold = os.path.join(tree, core.GOLDENS_REL)
            with open(gold, "w") as f:
                f.write(core.dump_goldens({"version": 1, "goldens": {}}))
            os.chmod(gold, stat.S_IRUSR)
            manifest = dict(self.MANIFEST, launches=[dict(self.MANIFEST["launches"][0], failures=[])])
            result = lane.compare_run(manifest, [POSE], tree, d, laneimg)
            self.assertEqual(result["poses"]["p@start"]["status"], "new")
            saved = lane.REPO
            lane.REPO = tree
            try:
                os.makedirs(os.path.join(d, "run", "p@start", "r0", "out"))
                png(os.path.join(d, "run", "p@start", "r0", "out", "main.png"))
                lane.make_report(os.path.join(d, "run"), dict(result, run_id="r1"))
            finally:
                lane.REPO = saved
            os.chmod(gold, stat.S_IRUSR | stat.S_IWUSR)


if __name__ == "__main__":
    unittest.main()
