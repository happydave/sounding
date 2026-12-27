# Sounding

![An ocean world from 1,000 km, with stars behind it](docs/images/planet.jpg)

Sounding is a space-flight sandbox in the spirit of Kerbal Space Program, written in Rust with the
[Bevy](https://bevyengine.org) engine. You build craft from blocks and parts, and fly, drive, sail or sink
them. It is an academic exercise: the aim is physics real enough to learn from, and a failed experiment is a
fine result.

A *sounding rocket* probes the upper atmosphere, and a *sounding* measures the depth of the sea. The game
covers both ends, from orbit to the sea floor.

| | |
|---|---|
| ![A green 4x4 truck driving over cracked ground](docs/images/truck.jpg) | ![The truck in the workshop, with the parts palette](docs/images/workshop.jpg) |
| A truck built from 37 parts, each with its own mass and mounting point | The workshop, where vehicles are built and then test-driven |
| ![A cratered moon with bright ray systems](docs/images/moon.jpg) | ![A rocket standing on the ground, with the flight display](docs/images/rocket.jpg) |
| A generated moon, seen from orbit | A rocket ready to fly by hand |

## What works

- **Building:** block hulls in five materials, wheels, engines, tanks and batteries. Mass, balance, drag and
  buoyancy come from what you built.
- **Flight:** orbits with time warp, lift and drag in any fluid, re-entry heating with an ablating shield,
  stability assist and simple autopilots.
- **Driving:** suspension, tyre grip and slip, and wheels and parts that break off in a crash.
- **Water:** boats and submersibles that float on their real displacement, with ballast, sealed compartments,
  breaches and flooding.
- **Worlds:** planets, moons and whole star systems generated from a seed, streamed from orbit down to the
  ground. The bright stars in the sky are the real ones.
- **Scenarios:** missions, worlds and craft are data files, and a flight can be saved and resumed.
- **Multiplayer:** several players in one universe, each with their own time warp. It is an early version, for
  a network you trust.
- **An open control bus:** every running game serves its telemetry and takes commands over local HTTP, for
  autopilots, second screens and AI assistants.

## Getting started

You need Rust 1.97.1 or later from [rustup](https://rustup.rs), and a graphics card that Bevy supports. The game
is developed and tested on Linux. On Debian or Ubuntu, install Bevy's libraries first:

```sh
sudo apt install build-essential pkg-config libwayland-dev libxkbcommon-dev libasound2-dev libudev-dev
```

Then start in the workshop:

```sh
git clone https://github.com/happydave/sounding.git
cd sounding
cargo run -p sounding -- workshop --craft truck
```

The first build compiles the whole engine, so it takes a while. Press `Enter` to switch between building and
driving.

## Scenes to try

Start each with `cargo run -p sounding -- <scene>`.

| Scene | What it is | Main controls |
|---|---|---|
| `workshop` | Build a craft, then drive or fly it | Left-click place, right-click remove, middle-drag orbit, `Enter` test |
| `truck` | Drive the 4x4 over bumpy ground (`truck demo` drives itself) | `W`/`S` drive, `A`/`D` steer, `Space` brake |
| `play` | Fly a rocket by hand | `Shift`/`Ctrl` throttle, `W` `A` `S` `D` `Q` `E` attitude, `,`/`.` time warp |
| `dive` | Orbit to atmosphere to ocean, in one continuous fall | Watch |
| `harbor` | Build a boat, float it, dive it | `Enter` build or float, `W` `A` `S` `D` drive, `F`/`G` dive and surface |
| `surface 7 ocean` | Fly over a generated ocean world | `W` `A` `S` `D` move, `R`/`F` up and down, arrows look |
| `moon` | Drive a rover, drawn as a wireframe, on a generated moon | `W`/`S` drive, `A`/`D` steer |

With no scene, the game opens an older block editor. [docs/scenes.md](docs/scenes.md) lists every scene and
command.

## Documentation

- [Scenes and commands](docs/scenes.md)
- [Building and testing](docs/building.md)
- [Content documents](docs/content.md): packs, scenarios, missions and vehicle parts
- [Runtime bus](docs/runtime-bus.md): telemetry, commands and the AI companion
- [Multiplayer](docs/multiplayer.md)
- [Visual tests](docs/visual-tests.md) and [observability](docs/observability.md), for development
- [ARCHITECTURE.md](ARCHITECTURE.md): the code map

The simulation (`crates/sim`) runs without graphics. The game (`crates/app`) draws it, and the server, its
client library and the companion are crates of their own.

## Status

Sounding is playable as a set of scenes, not yet as one game. There is no sound, no economy or campaign, and no
release build to download. The physics is well tested; the look and feel of many scenes is still rough. Save
files may break between versions.

## AI use

AI coding tools, mainly Anthropic's Claude, were used heavily in this project. The maintainers direct the work and are responsible for what is released.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)

at your option. This is the standard dual license of the Rust ecosystem.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

See [ATTRIBUTION.md](ATTRIBUTION.md) for third-party code and bundled-asset
attribution.
