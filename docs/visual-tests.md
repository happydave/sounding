# Visual-test lane

A rendering or engine change is checked by machine on a capture host's GPU (WI 2991; the goldens were taken on
an RTX 5090). The lane copies this tree to the host (tracked and untracked files, compared by content), builds
it there, launches each enabled pose in [dev/lane/poses.json](../dev/lane/poses.json) off-screen in **capture
mode**, checks each scene's health, and compares each frame exactly against the approved golden in
[dev/lane/goldens.json](../dev/lane/goldens.json).

```sh
python3 dev/lane/lane.py run --wi <WI>                  # exit 0 pass, 1 frames moved or smoke failed, 2 refused
python3 dev/lane/lane.py approve tmp/lane/<run-id>      # accept the moved/new frames as goldens
```

```sh
python3 dev/lane/lane.py run --wi <WI> --against <earlier-run-id>    # also compare with an earlier run
python3 dev/lane/lane.py compare <run-id> --against <earlier-run-id> # the same, for two fetched runs
```

- **A full run** (every enabled pose, 2 fresh launches each, 4 at a time) takes about 3 minutes without a
  rebuild; a launch is about 11 s (600 frames at 60 Hz). A cold build on the host adds about 3 minutes.
- **Statuses:** `pass` (pixel-identical to the golden); `moved` (differs); `new` (no golden yet);
  `rebaseline` (the golden was taken on another host, GPU or driver); `unstable` (the two launches
  differ); `allowance` (a pose known not to be bit-stable, smoke-checked only, naming the work item
  that removes it); `smoke-fail` (the app exited non-zero, logged `Path not found`, a panic or an
  `ERROR` that no pattern in the pose file's `error_allowlist` matches, was not ready at its shot, its
  bus port was not its own, reported the wrong atmosphere or an
  atmosphere altitude outside the pose's `expect.atmosphere_altitude_m` range, or rendered one flat
  colour). A disabled pose is skipped and listed, under its work item.
- **Outputs** go to `tmp/lane/<run-id>/`: the run's manifest (host, GPU, driver, VBIOS, kernel,
  commit, tree hash, Bevy version), every frame and sidecar, the app logs, and `sheet.jpg`, one
  labelled row per frame that did not pass: golden, new, and their difference ×8.
- **Goldens:** `approve` is the only command that changes them. Each entry in `goldens.json` records
  the pixel hash and where it was taken; the images live outside the repo in
  `~/.local/share/sounding-lane/frames/` (`SOUNDING_LANE_STORE`), keyed by pixel hash. Approval needs
  2 identical launches, no smoke failure, no allowance, and a run of the current working tree.
- **Against an earlier run** (WI 3001): `--against` (a run id under `tmp/lane/`, or a path) classifies each
  pose by pixel hash against that run's frames as well as against the goldens: `unchanged`, `moved`, `new`
  (the earlier run has no single stable frame for it: absent, smoke-failed, no frame, or its launches
  differed), `rebaseline` (other host, GPU or driver), `unstable`, `allowance` or `smoke-fail`. It writes
  `against-<earlier-run-id>.json` and, when anything did not stay the same, `against-<earlier-run-id>.jpg`:
  one row per such pose (earlier, this, difference ×8) followed by enlarged crops of each changed region (8
  px cells holding any channel difference of 1 or more, touching cells, corners included, grouped). The exit
  status then follows this comparison; the goldens comparison, `sheet.jpg` and approval are unchanged.
  `compare` does the same for two runs already fetched, with no guard and no GPU.
- **A sequence of frame-moving items:** each runs `--against` the previous item's run (the first against the
  newest approved run), so its against sheet shows only its own changes. The goldens sheet of each run is
  the cumulative picture, and the final run of the finished tree is the one approved, once.
- **Capture mode** is `SOUNDING_CAPTURE=<plan.json>` on the ordinary binary: no window, a frozen
  1/60 s clock, debug commands (the `POST /debug` body) applied at fixed frames, and shots taken at
  fixed frames once streaming, the star bake and asset loads have been quiet for the plan's
  readiness window. The lane writes the plans; see `crates/app/src/capture.rs`.
- **Headless UI layout** is tested without a GPU in the ordinary `cargo test` run
  (`crates/app/src/ui_layout.rs`: stacking, overlap and fit of the workshop Build UI and the gallery).

## Configuration

`run` reads `~/.config/sounding-lane.json`, or the file `SOUNDING_LANE_CONFIG` names, and refuses to start
without it:

```json
{"host": "gpuhost", "guard": ["my-claims", "check", "{host}", "{wi}"]}
```

- `host` is the capture host's ssh name. It needs Rust, rsync, Python 3 with Pillow, an NVIDIA GeForce RTX 5090
  (`ADAPTER` in `dev/lane/lanecore.py`: a frame from any other adapter fails), and a ComfyUI server on port 8188,
  which the lane asks to free its GPU memory.
- `guard` is a command that says whether the host is free for this run. It runs before the copy and again before
  the build, with `{host}` and `{wi}` (the `--wi` argument) replaced, and any exit but 0 refuses the run. A host
  that nobody shares can use `["true"]`.

The golden images are not in this repository, so a run on another host with that GPU needs goldens of its own (`approve`).
