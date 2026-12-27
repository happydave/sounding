# Runtime bus

While the app runs, a runtime state/command bus listens on
`http://127.0.0.1:8787` (a synchronous HTTP server on its own thread). It is the
shared substrate later consumers — the AI companion, second screen, multiplayer
sync — adapt onto. It is distinct from the dev-only Bevy Remote Protocol.
`SOUNDING_BUS_PORT=<port>` overrides the port (WI 1205) so a second instance on
one machine keeps its bus; off the default port the screenshot file becomes
`sounding-screenshot-<port>.png` (collision-free cwd sharing — callers read the
actual path from the `GET /screenshot` response either way). Defaults unchanged.

- `GET /telemetry` — current simulation snapshot as JSON (time, warp, paused,
  craft orbit and position, energy-drift metric; plus additive `active` / `rover` /
  `thermal` blocks when a scene publishes them — e.g. `thermal.max_skin_temp` in the dive;
  the multiplayer `peers` / `subspaces` blocks while connected, and `engagement`
  (WI 1331) while engaged — carrying `last_verdict` after a contact verdict,
  with `applied_to_us` / `delta_v_mps` / `destroyed` for this craft (WI 1332));
  and a `cockpit` block while the scenario scene flies a craft (WI 3326): the
  craft's pad-local position, velocity, orientation `[x, y, z, w]`, angular
  velocity, throttle, propellant, SAS mode and camera view, plus one row per peer
  marker (position, velocity, range, closing speed, and the range line it draws)
  — what the screen shows, as data).
- `POST /command` — inject a JSON command into the flight-control executor;
  malformed input returns HTTP 400.
- `POST /input` — **dev builds only** (`--features dev`; 404 otherwise, WI 830):
  inject a keyboard/mouse action (`{"key":{"key":"enter"}}` taps Enter;
  `{"click":{"x":40,"y":260}}` moves the cursor and left-clicks;
  `{"scroll":{"lines":-2}}` zooms). Injected input is indistinguishable from real
  input — mode toggles, brushes, and palette clicks are scriptable, so
  scene-interaction checks pair with `GET /screenshot` as keyboard-free anchors.
- `POST /debug` — debug camera/overlay control (WI 784), including
  `{"set_sun":{"elevation_deg":-25.0,"azimuth_deg":52.0}}` (WI 1200) to move a
  sky scene's sun (night on demand; lenient no-op elsewhere), the multiplayer
  join/hand-off ops (WIs 1203/1220), and `{"engage":{}}` / `{"disengage":{}}`
  (WI 1331 — the explicit engagement flag; lenient no-op without a net link).
  Camera commands (`set_orbit`, `set_pose`, `nudge`, `named_pose`) move the
  camera in `-- surface`, `-- planet` and the scenario scenes (WI 3003); in a
  scenario scene the chase camera then stays where the command put it.
- `GET /sky` — the star-sky snapshot (WI 1200): bake state, sun
  elevation/azimuth/preset, the camera's altitude in the rendered atmosphere
  (`optics.altitude_m`, `null` when airless; WI 2987), and the nearest-to-centre
  sprite's optics (per-channel transmittance, veil, twinkle amplitude, net factor).
  `-- dive` and `-- planet` have no star sky but report the atmosphere and its
  altitude here too (WI 3003).

```bash
curl -s localhost:8787/telemetry
curl -s -X POST localhost:8787/command -d '{"SetWarp":8.0}'
curl -s -X POST localhost:8787/command -d '{"SetPaused":true}'
curl -s -X POST localhost:8787/command \
  -d '{"ExecuteManeuver":{"delta_v":[0.0,0.1]}}'
```

A dev-only **MCP bridge** over this bus lives at [`dev/mcp/`](../dev/mcp/README.md) (WI 639): a
stdlib-only stdio server exposing telemetry, history, screenshots, replay, commands, input and the debug camera as tools so an AI assistant can observe and
steer the running scene. It is registered by the user, never part of the game build.

## AI companion

`cargo run -p companion` starts an external agent that flies the craft through
the bus alone — it only reads `GET /telemetry` and issues `POST /command`,
reasoning purely from exposed telemetry (no privileged access). The shipped
deterministic navigator circularizes the orbit (coast to apoapsis, then a
prograde burn), narrating as it goes. The decision logic sits behind a `Brain`
trait, so an LLM-backed brain can replace it without changing the bus loop.

Run `cargo run -p sounding` first, then `cargo run -p companion` in a second
terminal. The app starts on a mildly eccentric orbit, so the navigator has a
visible circularization to perform; watch its narration in the companion's
terminal (the orbit runs headless behind the 3D scene).
