# Building and testing

## The crates

- [crates/sim/](../crates/sim/) — `sounding_sim`, the **headless, rendering-free**
  simulation core. Depends on Bevy *sub-crates* (`bevy_app`, `bevy_ecs`), never
  the `bevy` umbrella, so it builds and runs with no display, GPU, or windowing
  libraries. The simulation logic lives here.
- [crates/app/](../crates/app/) — `sounding`, the windowed Bevy application. Pulls in
  rendering (the `bevy` umbrella) and wraps the core.
- [crates/server/](../crates/server/) — `sounding_server`, the multiplayer universe server. It stores and
  relays records and never simulates.
- [crates/netclient/](../crates/netclient/) — `sounding_netclient`, the client side of that server, and the
  headless participant.
- [crates/companion/](../crates/companion/) — `companion`, an external agent that flies the craft over the
  [runtime bus](runtime-bus.md).

## Prerequisites

- A modern Rust toolchain via [rustup](https://rustup.rs) (stable; developed on
  1.99). A distro `rustc` may be too old for Bevy 0.20 (MSRV 1.97.1).
- For the **windowed app** on Linux, Bevy's system libraries — at minimum
  `libwayland-dev` and `libxkbcommon-dev`; gamepad support and linking Bevy's audio crate may also need
  `libasound2-dev` and `libudev-dev`. The headless core needs none of these. The app plays no sound and
  builds without Bevy's audio output (WI 2974), so it opens no audio device at launch.

## Build, run, test

- Build everything: `cargo build`
- Run the windowed app: `cargo run -p sounding`
- Run with dev tooling (Bevy Remote Protocol over HTTP): `cargo run -p sounding --features dev`
- Test the headless core (no display required): `cargo test -p sounding_sim`
- Quality gates: `dev/gates.sh [tag]` runs the full chain as discrete steps — no inline
  `#[cfg(test)]` module of 100 lines or more outside a crate root
  (`dev/extract_test_modules.py --check 100`), the assets against their lockfile
  (`dev/check_assets.py`, [assets.md](assets.md)) and that check's tests, `cargo fmt --all --check`, `cargo build` (plain
  and `--features dev`), `cargo clippy --all-targets` (plain and
  `dev`, warnings denied), `cargo test --workspace`, the Python unit tests of `dev/lane`,
  `dev/mp_e2e.py` (`dev/test_mp_e2e.py`), the scripted fly-in (`dev/test_mp_flyin.py`), the dev
  MCP bridge's screenshot wait
  (`dev/mcp/test_screenshot.py`) and its stdio self-test (`dev/mcp/test_bridge.py`), the
  headless `cargo tree` checks below, and
  unchanged goldens — logging each to `tmp/gate_<tag>_<step>.log` and stopping at the first failure
- Dev-build performance: the dev profile optimizes dependencies and the sim crate (root `Cargo.toml`
  `[profile.dev...]`, WI 778) so a debug `cargo run` runs the engine + procedural surface at a playable
  frame rate. The **first** build after a clean/checkout is slower (deps compile optimized once), then
  cached; release builds are unaffected.

Running the server, joining it and adding a headless peer are in [multiplayer.md](multiplayer.md). Continuous
integration ([ci.yml](../.github/workflows/ci.yml)) runs formatting, clippy, the tests of the crates that need
no window, the Python tests, the asset check and the headless checks.

## Notes

- **Headless invariant.** The core's freedom from rendering is verifiable:
  `cargo tree -p sounding_sim` shows no `bevy_render`, `bevy_winit`, or `wgpu`.
  Keep core-side crates on Bevy sub-crates so workspace feature unification does
  not drag rendering in.
- **Dev tooling is opt-in.** The Bevy Remote Protocol is compiled only under the
  `dev` feature, never in default or release builds.
