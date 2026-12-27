"""Unit tests for the visual-test lane's pure parts and image checks (WI 2991).

Run: PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev/lane
No test starts the app, ssh, rsync or a configured guard, and no test hands a destructive step a path it did not
create: the predicates are called directly.
"""
import json
import os
import shutil
import stat
import sys
import tempfile
import types
import unittest

# A path that does not exist, so no test reads the machine's own configuration.
os.environ["SOUNDING_LANE_CONFIG"] = os.path.join(tempfile.gettempdir(), "no-such-dir", "sounding-lane.json")
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lanecore as core  # noqa: E402
import laneimg  # noqa: E402
import lane  # noqa: E402
from PIL import Image  # noqa: E402

HW = {"host": "gpuhost", "gpu": "NVIDIA GeForce RTX 5090", "driver": "615.71.09", "vbios": "98", "kernel": "7"}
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


class Config(unittest.TestCase):
    GOOD = {"host": "gpuhost", "guard": ["claims", "{host}", "--for={wi}", "x"]}

    def test_a_good_file_and_its_guard(self):
        c = core.parse_config(json.dumps(self.GOOD))
        self.assertEqual(c, self.GOOD)
        self.assertEqual(core.guard_argv(c, 3001), ["claims", "gpuhost", "--for=3001", "x"])
        for blank in ("", " "):
            with self.subTest(wi=blank), self.assertRaisesRegex(ValueError, "--wi is blank"):
                core.guard_argv(c, blank)

    def test_each_unusable_file_is_refused_by_the_part_at_fault(self):
        bad = [("not JSON", "{"), ("not JSON", ""), ("object", "[]"),
               ("`host`", {"guard": ["true"]}), ("`host`", {"host": " ", "guard": ["true"]}),
               ("`host`", {"host": 3, "guard": ["true"]}),
               ("`guard`", {"host": "h"}), ("`guard`", {"host": "h", "guard": None}),
               ("`guard`", {"host": "h", "guard": []}), ("`guard`", {"host": "h", "guard": "true"}),
               ("`guard`", {"host": "h", "guard": ["true", 1]}), ("`guard`", {"host": "h", "guard": ["true", ""]})]
        for part, doc in bad:
            with self.subTest(doc=doc), self.assertRaisesRegex(ValueError, part):
                core.parse_config(doc if isinstance(doc, str) else json.dumps(doc))

    def test_the_guard_permits_only_on_exit_zero(self):
        def exits(rc):
            return lambda argv: types.SimpleNamespace(returncode=rc)

        def absent(argv):
            raise FileNotFoundError(2, "No such file or directory")

        self.assertIsNone(lane.guard_refusal(["g", "h"], run=exits(0)))
        self.assertIn("`g h` exited 1", lane.guard_refusal(["g", "h"], run=exits(1)))
        self.assertIn("`g h` exited -9", lane.guard_refusal(["g", "h"], run=exits(-9)))
        self.assertIn("`g h` did not run", lane.guard_refusal(["g", "h"], run=absent))


class RunGuard(unittest.TestCase):
    """`run` up to its guard. `lane.out` is replaced, so nothing past the guard could start either."""

    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d)
        self.calls = []
        self.rc = 1

        def out(cmd, **_):
            self.calls.append(cmd)
            if cmd[0] != "claims":
                raise AssertionError(f"started {cmd}")
            return types.SimpleNamespace(returncode=self.rc, stdout="", stderr="")

        for name, value in (("CONFIG", os.path.join(self.d, "lane.json")), ("out", out),
                            ("REPO", os.path.join(self.d, "repo"))):
            self.addCleanup(setattr, lane, name, getattr(lane, name))
            setattr(lane, name, value)

    def run_exit(self, wi="3001"):
        with self.assertRaises(SystemExit) as cm:
            lane.main(["run", "--wi", wi])
        self.assertFalse(os.path.exists(lane.REPO))
        return cm.exception.code

    def test_no_configuration_refuses_before_anything_starts(self):
        self.assertEqual((self.run_exit(), self.calls), (2, []))

    def test_a_guard_that_fails_refuses_before_anything_else_starts(self):
        write_json(lane.CONFIG, {"host": "gpuhost", "guard": ["claims", "{host}", "{wi}"]})
        self.assertEqual((self.run_exit(), self.calls), (2, [["claims", "gpuhost", "3001"]]))

    def test_a_blank_work_item_refuses_before_the_guard(self):
        self.rc = 0
        write_json(lane.CONFIG, {"host": "gpuhost", "guard": ["claims", "{host}", "{wi}"]})
        self.assertEqual((self.run_exit(wi=""), self.calls), (2, []))


class RunHost(unittest.TestCase):
    """`run` from the guard to the build, every process it would start replaced by a recorder."""

    def test_every_step_names_the_configured_host_and_a_lapsed_guard_stops_the_build(self):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d)
        write_json(os.path.join(d, "lane.json"), {"host": "gpuhost", "guard": ["claims", "{wi}"]})
        calls, guards = [], [0, 1]
        empty_tree = core.code_tree_hash([])

        def run(cmd, **kw):
            calls.append((cmd, kw.get("input") or ""))
            if cmd[0] == "claims":
                return types.SimpleNamespace(returncode=guards.pop(0), stdout="", stderr="")
            text = "http=200" if "/free" in calls[-1][1] else empty_tree if "treehash" in calls[-1][1] else ""
            return types.SimpleNamespace(returncode=0, stdout=text, stderr="")

        fake = types.SimpleNamespace(run=run, STDOUT=None)
        for name, value in (("CONFIG", os.path.join(d, "lane.json")), ("REPO", d), ("subprocess", fake)):
            self.addCleanup(setattr, lane, name, getattr(lane, name))
            setattr(lane, name, value)
        with self.assertRaises(SystemExit) as cm:
            lane.main(["run", "--wi", "3001"])
        self.assertEqual((cm.exception.code, guards), (2, []))
        self.assertFalse([c for c in calls if "cargo build" in c[1]])
        remote = [c[0] for c in calls if c[0][0] in ("ssh", "rsync")]
        self.assertEqual([c[0] for c in remote], ["ssh", "rsync", "ssh", "ssh"])
        for cmd in remote:
            self.assertTrue("gpuhost" in cmd or "gpuhost:sounding-lane/tree/" in cmd, cmd)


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
        runs = "/srv/x/sounding-lane/runs"
        files = {"a": "1", "b": "2"}
        self.assertEqual(core.may_remove_run(runs + "/r1", runs, dict(files), dict(files)), (True, ""))
        for path in (runs, "/srv/x", runs + "/r1/deeper", "/", ""):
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
SIDE_OK = {"ready": True, "errors": [], "sky": {"optics": {"atmosphere": True, "altitude_m": 2000.0}}}


class Judge(unittest.TestCase):
    pose = dict(POSE, expect={"atmosphere": True, "atmosphere_altitude_m": [1990, 2010]})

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
            "atmosphere False": dict(side=dict(SIDE_OK, sky={"optics": {"atmosphere": False, "altitude_m": 2000.0}})),
            "altitude -7971160.5 m": dict(side=dict(SIDE_OK, sky={"optics": {"atmosphere": True,
                                                                          "altitude_m": -7971160.5}})),
            "altitude None m": dict(side=dict(SIDE_OK, sky={"optics": {"atmosphere": True}})),
            "flat": dict(flat=True),
            "no sidecar": dict(side=None),
        }
        for word, kw in cases.items():
            got = self.j(**kw)
            self.assertEqual(len(got), 1, (word, got))
            self.assertIn(word, got[0])

    def test_a_pose_without_an_altitude_range_ignores_the_altitude(self):
        side = dict(SIDE_OK, sky={"optics": {"atmosphere": True, "altitude_m": -1.0}})
        self.assertEqual(core.judge(dict(POSE, expect={"atmosphere": True}), 0, 7, 7,
                                    core.scan_log(LOG_OK, []), side, False, True), [])

    def test_an_allowlisted_error_line_passes(self):
        self.assertEqual(self.j(log=LOG_OK + "x ERROR gilrs: no device\n",
                                allow=[{"pattern": "gilrs", "reason": "r"}]), [])

    def test_ansi_colour_does_not_hide_an_error(self):
        self.assertTrue(self.j(log=LOG_OK + "\x1b[2mt\x1b[0m \x1b[31mERROR\x1b[0m boom\n"))


GILRS_RAW = ('\x1b[2m2026-12-19T08:48:56.834006Z\x1b[0m \x1b[31mERROR\x1b[0m '
             '\x1b[2mgilrs_core::platform::platform::gamepad\x1b[0m\x1b[2m:\x1b[0m Failed to open "/dev/input/event8"')
TS = "2026-12-19T08:48:56.834006Z"
G = TS + " ERROR gilrs_core::platform::platform::gamepad:"


class ShippedAllowlist(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        doc = core.load_poses(core.read_text(os.path.join(lane.REPO, core.POSES_REL)))
        cls.allow = doc["error_allowlist"]

    def scan(self, *extra):
        return core.scan_log(LOG_OK + "".join(l + "\n" for l in extra), self.allow)

    def test_each_entry_gives_its_reason_and_work_item(self):
        self.assertTrue(self.allow)
        for a in self.allow:
            self.assertTrue(str(a.get("reason", "")).strip(), a)
            self.assertTrue(str(a.get("wi", "")).strip(), a)

    def test_the_line_as_logged_passes_smoke(self):
        got = self.scan(GILRS_RAW)
        self.assertEqual((got["errors"], got["allowed_errors"]), ([], 1))
        self.assertEqual(core.judge(Judge.pose, 0, 7, 7, got, SIDE_OK, False, True), [])

    def test_any_event_node_number_passes(self):
        for n in ("0", "12"):
            got = self.scan(f'{G} Failed to open "/dev/input/event{n}"')
            self.assertEqual((got["errors"], got["allowed_errors"]), ([], 1), n)

    def test_other_error_lines_still_fail(self):
        lines = [
            f'{G} Failed to get id of device "/dev/input/event8"',
            f'{G} Failed to get name of device "/dev/input/event8"',
            f'{TS} ERROR some_crate::input: Failed to open "/dev/input/event8"',
            f'{G} Failed to open "/dev/sda"',
            f'{G} Failed to open "/dev/input/mouse0"',
            f'{G} Failed to open "/dev/input/event"',
            f'{G} Failed to open "/dev/input/event8" and the swapchain was lost',
            f'{TS} ERROR wgpu: device lost; ERROR gilrs_core::platform::platform::gamepad: '
            'Failed to open "/dev/input/event8"',
        ]
        passed = []
        for line in lines:
            got = self.scan(line)
            if (got["errors"], got["allowed_errors"]) != ([line], 0):
                passed.append(line)
        self.assertEqual(passed, [])

    def test_another_error_beside_the_allowed_line_still_fails(self):
        other = f"{TS} ERROR bevy_render: boom"
        got = self.scan(GILRS_RAW, other)
        self.assertEqual((got["errors"], got["allowed_errors"]), ([other], 1))
        self.assertEqual(core.judge(Judge.pose, 0, 7, 7, got, SIDE_OK, False, True), ["1 ERROR line(s)"])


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

    def _approve(self, compare, current_hash="t", against_files=False):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d)
        run = os.path.join(d, "run")
        os.makedirs(os.path.join(run, "p@start", "r0", "out"))
        png(os.path.join(run, "p@start", "r0", "out", "main.png"))
        write_json(os.path.join(run, "manifest.json"), self.MANIFEST)
        write_json(os.path.join(run, "compare.json"), compare)
        if against_files:
            write_json(os.path.join(run, "against-r0.json"), {"poses": {"p@start": {"status": "moved"}}})
            png(os.path.join(run, "against-r0.jpg"))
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

    def test_approval_ignores_a_comparison_against_an_earlier_run(self):
        code, before, after, d = self._approve(compare_with("moved"), against_files=True)
        self.assertIn(code, (0, None))
        doc = json.loads(after)
        self.assertEqual(sorted(doc["goldens"]), ["other@start", "p@start"])
        self.assertEqual(doc["goldens"]["p@start"]["pixel_sha256"], "h")
        self.assertEqual(sorted(os.listdir(os.path.join(d, "store"))), ["h.png"])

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



def entry(status, hashes=("h", "h"), failures=()):
    return {"status": status, "repeats": len(hashes), "hashes": list(hashes), "failures": list(failures)}


class ClassifyAgainst(unittest.TestCase):
    def s(self, e, ref, same=True):
        return core.classify_against(e, ref, same)

    def test_each_rule_in_order(self):
        self.assertEqual(self.s(entry("smoke-fail", failures=["exit 3"]), entry("pass"))["status"], "smoke-fail")
        self.assertEqual(self.s(entry("allowance", ("a", "b")), entry("pass"))["status"], "allowance")
        self.assertEqual(self.s(entry("moved", ("x", "y")), entry("pass", ("x", "x")))["status"], "unstable")
        for ref, why in ((None, "absent"), (entry("smoke-fail", ("x", "x"), ["exit 3"]), "smoke-fail"),
                         (entry("unstable", ("x", "y")), "unstable"), (entry("new", ()), "no frame"),
                         (entry("smoke-fail", (None,), ["no image"]), "smoke-fail"),
                         (entry("new", (None, None)), "no frame")):
            got = self.s(entry("pass", ("x", "x")), ref)
            self.assertEqual((got["status"], got["reference"]), ("new", why), ref)
        self.assertEqual(self.s(entry("pass", ("x", "x")), entry("pass", ("x", "x")), False)["status"], "rebaseline")
        got = self.s(entry("moved", ("x", "x")), entry("pass", ("x", "x")))
        self.assertEqual((got["status"], got["reference"]), ("unchanged", "ok"))
        self.assertEqual(self.s(entry("pass", ("x", "x")), entry("pass", ("y", "y")))["status"], "moved")

    def test_the_reference_status_does_not_matter_only_its_frames(self):
        for st in ("pass", "moved", "new", "rebaseline", "allowance"):
            self.assertEqual(self.s(entry("pass", ("x", "x")), entry(st, ("x", "x")))["status"], "unchanged", st)

    def test_against_passes(self):
        mk = lambda *s: {"poses": {str(i): {"status": x} for i, x in enumerate(s)}}  # noqa: E731
        self.assertTrue(core.against_passes(mk("unchanged", "allowance")))
        self.assertFalse(core.against_passes(mk("allowance")))
        self.assertFalse(core.against_passes(mk()))
        for bad in ("moved", "new", "rebaseline", "unstable", "smoke-fail"):
            self.assertFalse(core.against_passes(mk("unchanged", bad)), bad)


class Regions(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name

    def tearDown(self):
        self.tmp.cleanup()

    def pair(self, pokes, size=(64, 64)):
        a = png(os.path.join(self.d, "a.png"), size=size)
        im = Image.open(a).convert("RGB")
        for xy, colour in pokes:
            im.putpixel(xy, colour)
        b = os.path.join(self.d, "b.png")
        im.save(b)
        return a, b

    def test_identical_frames_have_no_region(self):
        self.assertEqual(laneimg.changed_regions(*self.pair([])), [])

    def test_one_level_in_one_channel_is_a_region(self):
        self.assertEqual(laneimg.changed_regions(*self.pair([((3, 4), (11, 20, 30))])), [[0, 0, 16, 16]])

    def test_cells_two_apart_are_two_regions_and_adjacent_cells_one(self):
        two = laneimg.changed_regions(*self.pair([((3, 4), (0, 0, 0)), ((20, 20), (0, 0, 0))]))
        self.assertEqual(two, [[0, 0, 16, 16], [8, 8, 32, 32]])
        one = laneimg.changed_regions(*self.pair([((3, 4), (0, 0, 0)), ((12, 12), (0, 0, 0))]))
        self.assertEqual(one, [[0, 0, 24, 24]])

    def test_a_partial_last_cell_is_clipped_to_the_frame(self):
        self.assertEqual(laneimg.changed_regions(*self.pair([((60, 60), (0, 0, 0))], size=(61, 61))),
                         [[48, 48, 61, 61]])

    def test_sizes_differ(self):
        a = png(os.path.join(self.d, "a.png"), size=(8, 8))
        b = png(os.path.join(self.d, "b.png"), size=(8, 9))
        self.assertIsNone(laneimg.changed_regions(a, b))


class AgainstSheet(unittest.TestCase):
    def test_crops_are_drawn_and_capped(self):
        with tempfile.TemporaryDirectory() as d:
            a = png(os.path.join(d, "a.png"), size=(64, 64))
            b = png(os.path.join(d, "b.png"), size=(64, 64), poke=((3, 4), (0, 0, 0)))
            cols = ("earlier", "this", "diff")
            plain = os.path.join(d, "plain.jpg")
            self.assertEqual(laneimg.against_sheet([("p", [a, b, ("diff", a, b)], None)], plain, "t", cols), [0])
            boxes = [[0, 0, 16, 16]] * 30
            out = os.path.join(d, "crops.jpg")
            drawn = laneimg.against_sheet([("p", [a, b, ("diff", a, b)], (a, b, boxes)),
                                           ("q", [a, None, None], None)], out, "t", cols)
            self.assertEqual(drawn, [24, 0])
            with Image.open(out) as o, Image.open(plain) as p:
                self.assertGreater(o.size[1], p.size[1])

    def test_a_region_larger_than_a_tile_is_shrunk(self):
        self.assertEqual(laneimg._zoom([0, 0, 20, 10], 172, 178), 8)
        self.assertEqual(laneimg._zoom([0, 0, 60, 10], 172, 178), 2)
        self.assertLess(laneimg._zoom([0, 0, 1280, 720], 172, 178), 1)


class RunExit(unittest.TestCase):
    def test_without_against_the_rule_is_unchanged(self):
        for passed in (True, False):
            for smoke in (0, 2):
                for no_compare in (True, False):
                    comp = {"passed": passed, "counts": {"smoke-fail": smoke} if smoke else {"pass": 1}}
                    old = (1 if smoke else 0) if no_compare else (0 if passed else 1)
                    self.assertEqual(lane.run_exit(comp, None, no_compare), old, (passed, smoke, no_compare))

    def test_with_against_its_verdict_decides_unless_no_compare(self):
        comp = {"passed": False, "counts": {"moved": 3}}
        self.assertEqual(lane.run_exit(comp, {"passed": True}, False), 0)
        self.assertEqual(lane.run_exit(dict(comp, passed=True), {"passed": False}, False), 1)
        self.assertEqual(lane.run_exit(comp, {"passed": False}, True), 0)
        self.assertEqual(lane.run_exit({"passed": True, "counts": {"smoke-fail": 1}}, {"passed": True}, True), 1)


def make_run(root, run_id, frames, hw=HW, statuses=None):
    """A fetched run directory: `frames` maps a pose to one (colour, poke) per launch."""
    run = os.path.join(root, run_id)
    poses = {}
    for pid, launches in frames.items():
        hashes = []
        for r, (colour, poke) in enumerate(launches):
            out = os.path.join(run, pid, f"r{r}", "out")
            os.makedirs(out)
            size = poke.pop("size", (64, 64)) if isinstance(poke, dict) else (64, 64)
            path = png(os.path.join(out, "main.png"), colour, size, None if isinstance(poke, dict) else poke)
            hashes.append(laneimg.pixel_hash(path)[0])
        status = (statuses or {}).get(pid, "pass")
        poses[pid] = {"status": status, "repeats": len(hashes), "hashes": hashes, "failures": []}
    write_json(os.path.join(run, "manifest.json"), {"run_id": run_id, "hardware": hw, "commit": "c",
                                                     "code_tree_sha256": "t" + run_id, "launches": []})
    write_json(os.path.join(run, "compare.json"), {"run_id": run_id, "poses": poses, "counts": {}, "passed": True})
    return run


def snapshot(root):
    return {rel: core.file_digest(os.path.join(root, rel)) for rel in core.walk_files(root)}


GREY = ((90, 90, 90), None)


class CompareRuns(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name
        self.repo = os.path.join(self.d, "repo")
        os.makedirs(os.path.join(self.repo, "dev", "lane"))
        self.gold = os.path.join(self.repo, core.GOLDENS_REL)
        with open(self.gold, "w") as f:
            f.write(core.dump_goldens({"version": 1, "goldens": {"a@start": {"x": 1}}}))
        os.chmod(self.gold, stat.S_IRUSR)
        self.saved = lane.REPO, lane.STORE
        lane.REPO, lane.STORE = self.repo, os.path.join(self.d, "store")

    def tearDown(self):
        lane.REPO, lane.STORE = self.saved
        os.chmod(self.gold, stat.S_IRUSR | stat.S_IWUSR)
        self.tmp.cleanup()

    def compare(self, run, ref):
        before = core.read_text(self.gold), snapshot(ref), core.read_text(os.path.join(run, "compare.json"))
        code = 0
        try:
            lane.main(["compare", run, "--against", ref])
        except SystemExit as e:
            code = e.code
        self.assertEqual(before, (core.read_text(self.gold),
                                  snapshot(ref) if ref != run else before[1],
                                  core.read_text(os.path.join(run, "compare.json"))))
        self.assertFalse(os.path.exists(lane.STORE))
        name = json.loads(core.read_text(os.path.join(ref, "manifest.json")))["run_id"]
        return code, json.loads(core.read_text(os.path.join(run, f"against-{name}.json"))), name

    def test_a_run_against_itself_moves_nothing(self):
        run = make_run(self.d, "r1", {"a@start": [GREY, GREY], "b@start": [((10, 200, 30), None)] * 2,
                                      "c@start": [GREY, GREY], "extra@start": [GREY, GREY]})
        ref_only = os.path.join(self.d, "r1copy")
        shutil.copytree(run, ref_only)
        # This run lacks one of the reference's poses, one reference frame is gone from disk, and one
        # of this run's frames no longer matches its recorded hash.
        compare = json.loads(core.read_text(os.path.join(run, "compare.json")))
        del compare["poses"]["extra@start"]
        write_json(os.path.join(run, "compare.json"), compare)
        os.remove(os.path.join(ref_only, "c@start", "r0", "out", "main.png"))
        png(os.path.join(run, "a@start", "r0", "out", "main.png"), (91, 90, 90))
        code, res, name = self.compare(run, ref_only)
        self.assertEqual(code, 0)
        self.assertEqual({p: e["status"] for p, e in res["poses"].items()},
                         {"a@start": "unchanged", "b@start": "unchanged", "c@start": "unchanged"})
        self.assertEqual(res["poses"]["c@start"]["frame_mismatch"], ["earlier run: frame missing"])
        self.assertEqual(res["poses"]["a@start"]["frame_mismatch"], ["this run: frame differs from its recorded hash"])
        self.assertEqual(res["poses"]["b@start"]["frame_mismatch"], [])
        self.assertEqual(res["not_in_this_run"], ["extra@start"])
        self.assertTrue(res["passed"])
        self.assertIsNone(res["sheet"])
        self.assertFalse(os.path.exists(os.path.join(run, f"against-{name}.jpg")))

    def test_the_same_directory_as_both_runs(self):
        run = make_run(self.d, "r1", {"a@start": [GREY, GREY]})
        code, res, _ = self.compare(run, run)
        self.assertEqual((code, res["counts"]), (0, {"unchanged": 1}))

    def test_one_moved_pose_shows_and_nothing_else(self):
        ref = make_run(self.d, "r0", {"a@start": [GREY, GREY], "b@start": [GREY, GREY], "c@start": [GREY, GREY]})
        poke = ((40, 41), (91, 90, 90))
        run = make_run(self.d, "r1", {"a@start": [GREY, GREY], "b@start": [((90, 90, 90), poke)] * 2,
                                      "c@start": [GREY, GREY]})
        code, res, name = self.compare(run, ref)
        self.assertEqual(code, 1)
        self.assertEqual({p: e["status"] for p, e in res["poses"].items()},
                         {"a@start": "unchanged", "b@start": "moved", "c@start": "unchanged"})
        self.assertEqual(res["poses"]["b@start"]["regions"], [[32, 32, 56, 56]])
        self.assertEqual(res["poses"]["b@start"]["diff"], {"n_gt0": 1, "n_gt16": 0, "max": 1})
        self.assertNotIn("regions", res["poses"]["a@start"])
        self.assertEqual(res["sheet"], os.path.join(run, f"against-{name}.jpg"))
        self.assertTrue(os.path.exists(res["sheet"]))

    def test_a_frame_that_changed_size(self):
        ref = make_run(self.d, "r0", {"a@start": [GREY, GREY], "b@start": [GREY, GREY]})
        run = make_run(self.d, "r1", {"a@start": [GREY, GREY],
                                      "b@start": [((90, 90, 90), {"size": (64, 32)}),
                                                  ((90, 90, 90), {"size": (64, 32)})]})
        code, res, _ = self.compare(run, ref)
        b = res["poses"]["b@start"]
        self.assertEqual((code, b["status"], b["regions"]), (1, "moved", None))
        self.assertIn("size_mismatch", b["diff"])
        self.assertTrue(os.path.exists(res["sheet"]))

    def test_a_missing_reference_refuses(self):
        run = make_run(self.d, "r1", {"a@start": [GREY, GREY]})
        for missing in (os.path.join(self.d, "nope"), "no-such-run-id"):
            with self.assertRaises(SystemExit) as cm:
                lane.main(["compare", run, "--against", missing])
            self.assertEqual(cm.exception.code, 2)
        broken = os.path.join(self.d, "broken")
        os.makedirs(broken)
        write_json(os.path.join(broken, "manifest.json"), {"run_id": "broken", "hardware": HW})
        with self.assertRaises(SystemExit) as cm:
            lane.main(["compare", run, "--against", broken])
        self.assertEqual(cm.exception.code, 2)

    def test_run_against_a_missing_reference_refuses_before_the_guard(self):
        calls = []
        saved = lane.lane_config

        # The double refuses, so a reference check moved after the guard still stops before ssh.
        def config(path):
            calls.append(path)
            raise ValueError("refused")

        lane.lane_config = config
        try:
            with self.assertRaises(SystemExit) as cm:
                lane.main(["run", "--wi", "3001", "--against", os.path.join(self.d, "nope")])
        finally:
            lane.lane_config = saved
        self.assertEqual((cm.exception.code, calls), (2, []))
        self.assertFalse(os.path.exists(os.path.join(self.repo, "tmp")))


if __name__ == "__main__":
    unittest.main()
