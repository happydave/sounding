# Sounding

A KSP-inspired space-flight sandbox, built as an academic exercise in Rust + the
Bevy engine. This repository is the implementation; the architecture and design
live in the project's `tickets` repository under `docs/projects/sounding/`.

> Status: bootstrap (WI 496). A two-crate workspace skeleton — a headless
> simulation core and a windowed application — with dev-only remote tooling.

## Workspace layout

- [crates/sim/](crates/sim/) — `sounding_sim`, the **headless, rendering-free**
  simulation core. Depends on Bevy *sub-crates* (`bevy_app`, `bevy_ecs`), never
  the `bevy` umbrella, so it builds and runs with no display, GPU, or windowing
  libraries. The simulation logic lives here.
- [crates/app/](crates/app/) — `sounding`, the windowed Bevy application. Pulls in
  rendering (the `bevy` umbrella) and wraps the core.
- [content/](content/) — authored **content documents** (RON): `packs/` hold typed
  device / material / resource / body-reference records the sim looks up by id
  (WI 547; real physical quantities only); `overrides/` hold tuning documents —
  set / multiply / extend / delete field ops resolved through a deterministic
  named-phase merge ladder with per-value provenance (WI 548); `settings/` hold
  **named balance scalars** that can only *multiply* physically-defined values,
  frozen first and baked into the resolved catalog with the real value + named
  modifier kept in provenance (WI 549 — the physical-truth seam).
  `missions/` hold **mission documents** (WI 551) — offer / objective / effects,
  where objectives are condition trees over the bus telemetry snapshot and
  effects are envelope commands or lore beats;
  `scenarios/` hold **scenario documents** (WI 550) — each composes a playthrough by
  reference: a world (world-building's saved systems/bodies, or the built-in
  earthlike), enabled packs, settings docs, override sets, and a starting
  blueprint + placement + device-class → catalog-record bindings; `blueprints/`
  hold shipped starting craft (versioned persist documents); `catalogs/` hold the
  star catalogue (`hyg.ron`) and the parts a vehicle is built from
  (`vehicle-parts.ron`, WI 3631).
  `packs/core.ron`, `overrides/example-scenario.ron`,
  `settings/example-settings.ron`, `scenarios/first-flight.ron`,
  `missions/first-hop.ron`, and `blueprints/first-flight.json` are the first
  of each. **WI 739 (convergence A2)** migrated the real scenes onto this layer:
  `scenarios/{play,launch,autopilot}.ron` (the flight family — `launch`/`autopilot`
  auto-fly via `missions/liftoff.ron`, a timed mission whose effect is a throttle
  command), `scenarios/dive.ron` (orbit-entry placement), and `scenarios/harbor.ron`
  (afloat placement), with `blueprints/{sounding-rocket,dive-capsule,harbor-seed}.json`.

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
- Run the universe server (multiplayer arc, `multiplayer` branch): `cargo run -p sounding_server -- --invite-token <token>` (`--addr`/`--content`/`--ttl`/`--save` optional; wire contract in `crates/server/src/router.rs` docs — protocol v3 since WI 1221: v2's first-class subspaces (detach/forward-join, WI 1201) + the FTL seam (`POST /export` serializes a held vessel out of the universe as a portable `VesselExport` artifact leaving a `Departed` marker; `POST /import` registers it id-stable into another server — proven file-level, two live servers); LAN threat model — no TLS). **Protocol v4 since WI 1331 (M4a):** the server also opens a **push channel** (a WebSocket on `--push-addr`, default the HTTP port + 1, advertised as `push_port` at handshake; same `x-session-token` header) carrying the live-motion overlay — `MotionFrame`s relayed to an engagement's members + adjudicator, and membership events — and the launch **bundles a resident adjudicator** (a `sounding_participant --adjudicate` child beside the server binary; `--no-adjudicator` opts out — no engagement can then form, and the refusal is visible; a missing binary warns loudly: build the workspace first). `--formation auto|explicit` sets the engagement formation policy (default auto-form on proximity). v3 clients still handshake as rails-only citizens. Nothing on the push channel is persisted. **M4b (WI 1332):** the bundled adjudicator also **judges contacts** between an engagement's members from the motion feed (the sim's own craft↔craft contact manifold; a closing contact exchanges a restitution impulse) and issues **one binding `verdict` per contact event** over the push channel, stamped with feed time; the server relays it to the member holders only (a member cannot forge one — dropped + counted), each holder applies its own outcome through `Command::ContactImpact` (velocity + spin into the flight body, then the breakage stress proxy under the contact force: a crushing contact destroys the craft — the session ends crashed and the usual tombstone follows) and republishes its record as the only durable trace. A verdict never writes a record; the store keeps only a last-verdict summary (`GET /engagement.last_verdict`).
- Join a shared universe (M1, observe-only): set `SOUNDING_SERVER=http://<host>:8790 SOUNDING_INVITE=<token> SOUNDING_PLAYER=<name>` and run any scenario scene (e.g. `cargo run -p sounding -- scenario`); peers appear as translucent ghosts + a `peers` telemetry block — since WI 2975 each ghost is drawn where the peer is and carries a marker (a box, range and closing speed, name · owner, state), the nearest peer off screen gets an edge pointer, and `Tab` frames it in the target view; **since WI 1202 (M2b) a warp or pause detaches you into a fresh subspace** (the design's time-stream divergence rule) and a `subspaces` telemetry block reports every live subspace (derived time, rate, how far ahead, members, yours marked). **Since WI 1203 (M2 close) the registry is operable**: `F9` opens the subspace panel (times, rates, how-far-ahead, members, yours marked), `J` sync-forward joins the nearest-ahead subspace, and `POST /debug {"join_subspace":{"subspace_id":…}}` joins a named one — the local clock re-seeds forward (the resume-precedent jump), the target's rate is adopted, ghosts re-materialize at the joined time; joins are rails-scoped (held-on-pad or recovered — an active flight cannot jump its clock) and a backward join is refused loudly end to end. `dev/mp_e2e.py` automates this whole choreography end to end (WI 1205; see Runtime bus). **Since WI 1220 (M3a) hand-off is operable**: `POST /debug {"claim_vessel":{"vessel_id":…}}` / `{"release_vessel":…}` / `{"transfer_vessel":{"vessel_id":…,"to_session":…}}` move a vessel's write authority through the server ledger (guard rejections — already held, sync-forward-first, unknown target — land verbatim on the F9 panel notice); the panel's VESSELS section and the `peers` block's additive `authority` field show every holder, and a foreign holder is announced on the ghost label ("held by <player>"). **Since WI 1331 (M4a) live engagement exists**: while flying in a shared rate-1 subspace, the adapter reports proximity candidacy (live peers within 2 km, judged from their presence or their last rails fix); mutual candidacy with the adjudicator present forms an **engagement** — motion frames stream at 10 Hz over the push channel and each engaged peer's ghost is posed from its dead-reckoned **presence** (smoothed; frozen + flagged past 2 s of staleness), with `· engaged` on its label and an ENGAGEMENT section on the F9 panel. Leaving happens by distance (beyond 3 km for 2 s), by warp (= detach), by landing, or by **demotion** — a member more than 2 s behind the engagement's leading member (peer-relative lag, so members that are all equally slow stay consistent; the WI 1223 drift budget) is force-detached into a fresh subspace; the panel shows each member's anchor-relative drift, e.g. `bob(+3.1s)`, and the engagement block your own lag; an adjudicator over budget or lost dissolves the engagement. `POST /debug {"engage":{}}` flags candidacy as explicit (required under `--formation explicit`); `{"disengage":{}}` leaves. The additive `engagement` telemetry block (members with presence/staleness, own drift, last event), the top-level `engagement_events` list (the recent membership events with their reasons, newest last, kept after the engagement ends — WI 1333) and the `subspaces` block's additive `member_drift`/`engagement_id` make all of it data-verifiable. No contact consequences yet (M4b). Unset ⇒ single-player, byte-identical
- Add a headless presence peer (solo testing / CI soak): `cargo run -p sounding_netclient --bin sounding_participant -- --server http://<host>:8790 --invite <token>` — parks a blueprint craft beside the pad as a ghost peer (`--orbit` for a LEO conic; `--for <s>` bounded runs; kill = lease lapse, vessel goes stale-but-claimable). With `--adjudicate` (WI 1331) the same binary runs the **engagement adjudicator** instead: no vessel, the wildcard content identity `*`, registered with the server and **moving** to wherever a formation is pending (a fresh session anchored at that subspace's time, then a forward join); it judges spatial sanity and the motion feed and dissolves loudly on failure. `--exit-on-disconnect <s>` makes it stop once the server is gone (the bundled child's setting).
- Test the headless core (no display required): `cargo test -p sounding_sim`
- Quality gates: `dev/gates.sh [tag]` runs the full chain as discrete steps — no inline
  `#[cfg(test)]` module of 100 lines or more outside a crate root
  (`dev/extract_test_modules.py --check 100`), `cargo fmt --all --check`, `cargo build` (plain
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

## Toy 5 — voxel ship editor

`cargo run -p sounding` opens the voxel editor: build a craft from voxels and
devices and watch its centre of mass, principal inertia axes, and aero
cross-sectional-area curve update live (all derived from the same voxels). A
craft saves and loads as a blueprint or a reusable subassembly through the
versioned serialization format. Editor controls:

- Arrow keys / `PageUp`·`PageDown` — move the build cursor (X/Z, then Y)
- `Space` add a voxel · `Backspace` remove voxel/device · `Tab` cycle material
- `G` place a device · `M` log mass properties
- `K` save vehicle · `O` load vehicle — a **named library** of many builds under
  `saves/crafts/` (WI 675): `K` opens a name prompt, `O` a load browser (↑/↓/Enter)
- `B` save blueprint · `N` save subassembly · `L` load subassembly · `V` insert it at the cursor

Camera: `Q`/`E` orbit · `R`/`F` pitch · `Z`/`C` zoom. The magenta marker is the
centre of mass, the RGB lines are the principal inertia axes, and the cyan plot
is the cross-section curve. Earlier toys keep running headless: the on-rails
orbit (Toy 1) and the runtime bus (Toys 2–3).

The app selects a toy scene at launch:

- `cargo run -p sounding` — the Toy 5 voxel editor (default)
- `cargo run -p sounding -- planet` — the Toy 4 floating-origin planet + atmosphere
- `cargo run -p sounding -- check [recipe-id] [--pack FILE ...] [--save FILE]` — the **recipe-authoring report** (WI 896, headless, exits before any window): derived medium beside its pins with provenance, pin-vs-relation deviations, pin-shadowed inputs, gated-off ocean intent, a shaped record's drawn independents with stream tags, suppress marks, layer stacks, star records (independents with stream tags, derived luminosity/temperature/radius/lifetime/habitable zone, stage — WI 943), a kept system via `--system FILE` (compiled through the placed view; placed-vs-intrinsic divergence WARNs — WI 946), and (with `--save`) the save-vs-catalog digest classification. Warnings exit 0; typed errors exit nonzero
- `cargo run -p sounding -- generate-system <star-id> --seed N [--star-seed M] [--name NAME] [--pack FILE ...] [--out-pack FILE] [--out-system FILE] [--keep]` — the **system generator** (WI 946, headless): forms a planetary system around the star (Dole accretion, WI 945), emits it as recipes + placements, self-verifies (compose → compile → digest compare) before returning anything, and with `--keep` persists to `saves/packs/<slug>.ron` + `saves/systems/<slug>.json` for `check --system` and future scenarios
- `cargo run -p sounding -- export-body <id> [--seed N] [--freeze] [--id NEW-ID] [--pack FILE ...] [--out FILE]` — **re-author a sampled body as pack content** (WI 897, headless): emits a one-record pack expressing the body as `parent + surface_seed` (tracks the family) or, with `--freeze`, the WI 880 suppress spelling pinning every drawn value (survives band tuning). Self-verified before emission (cross-spelling digest equivalence; generated ids also anchor against `generate()`); the pack goes to stdout or `--out`, the verification receipt to stderr
- `cargo run -p sounding -- galaxy sector <address>` · `galaxy sky [--observer X,Y,Z] [--mag M] [--top N] [--atlas FILE]` · `galaxy star <star-address> [--out FILE]` (each `[--catalog FILE|none]`) — the **galaxy layer** (WI 1129, universe-gen slice 5, headless): octree sector addresses (`g:<12 octal digits>/<class>/<index>[/c]`, 8 pc leaves in a 32 768 pc cube centred on the galactic centre, the Sun at `HOME`), a deterministic per-sector stellar population from the cited solar-neighbourhood census (five main-sequence classes, field-conditioned age/metallicity, coeval companions), the **sky catalog** from any observer to a magnitude limit (one entry per system, direction + apparent V magnitude + temperature + address), the cubemap-cross **all-sky atlas** as an 8-bit PGM, and a one-record fixed star pack per addressed star that `generate-system <address> --pack FILE --seed <system seed>` forms a system around. Same address ⇒ same population forever (`GALAXY_OUTPUT_VERSION` goldens: sector digests, drift-gated histograms, byte-exact atlas). **Since WI 1137 the bright sky is real**: the HYG **star catalog document** (`content/catalogs/hyg.ron` — a runtime-loaded content file since WI 1138, nothing compiled in; HYG v4.4 — Hipparcos/Yale/Gliese, CC BY-SA 4.0, see [ATTRIBUTION.md](ATTRIBUTION.md)) puts every naked-eye star (V ≤ 6.5) and every catalogued star within 25 pc into the sky and the sector populations at their true positions, addressed `g:<sector>/hyg/<HYG id>`; procedural stars that a real star accounts for are suppressed (a real faint star displaces one from its class stream's tail; a procedural system that would outshine V 6.5 from home is removed), so the V ≤ 6.5 sky from home *is* the real sky. `galaxy sector` lists a leaf's real stars and the merge's suppression counts, `galaxy sky` names real entries, `galaxy star <hyg address>` prints the record and — for a main-sequence star — emits a recipe with the catalog's luminosity/temperature/radius pinned (α Cen A/B, Proxima, Barnard's Star … form systems; giants, B stars and white dwarfs are sky-only). **`--catalog`** (WI 1138, also on `generate-system` and `check`): the document the galaxy's star-catalog context is built from — the shipped `content/catalogs/hyg.ron` by default (relative to the working directory; a missing or invalid document is a typed exit 1, never a silent fallback), an explicit file, or `none` for the pure procedural galaxy. A kept System whose primary is a catalog address (`g:…/hyg/<id>`) compiles only when that id resolves in the loaded document (`UnresolvedReference` otherwise)
- `cargo run -p sounding -- hyg-pack <csv> [--out FILE] [--mag M] [--radius R] [--nominal D]` — the **build-time HYG converter** (WI 1137): reads the HYG catalog CSV (fetch `hyg_v44.csv.gz` from <https://codeberg.org/astronexus/hyg> into the gitignored `tmp/hyg/`), selects the naked-eye set (`--mag`, default 6.5) ∪ the nearby set (`--radius`, default 25 pc), rotates positions to the galactic frame, and writes the committed document (default `content/catalogs/hyg.ron`). Same CSV ⇒ byte-identical pack; the pack carries the catalog version and the CC BY-SA attribution in its header
- `cargo run -p sounding -- bodies` — the **body generator / keep loop** (WI 762): generate a celestial body from a seed + archetype (`Space` next seed, `Tab` Moon / Rocky Planet / Ocean World), shown as a coarse medium-tinted sphere with an atmosphere shell; `K` **keeps** it to `saves/bodies` (the reusable BodyAsset library). Middle-drag orbit, scroll zoom. Coarse render is a placeholder until the procedural surface (WI 763/764)
- `cargo run -p sounding -- surface [seed] [archetype]` — the **procedural surface renderer** (WI 764): fly a generated body from orbit down to its real cratered surface, tessellated live on a **spherified-cube quadtree LOD** over WI 763's analytic field (chunks meshed off-thread on the async compute pool, uploaded under a per-frame budget, **crack-free** via skirts). `W/A/S/D` move, `R/F` up/down, arrows look; `F3` toggles a debug overlay (per-LOD chunk wireframe + the nadir contact-patch marker for WI 765), `F4` a telemetry box (FPS graph + streaming stats), **`F6` cycles the surface color view** (WI 869: **biome tint** — the shipping per-vertex biome-blended look, replacing the old flat per-body tint — then the debug views: dominant biome / temperature / moisture). **`F7` toggles terrain texture splatting** (WI 872: near-ground biome PBR textures from three global KTX2 arrays, distance-faded into the tint; instant A/B for comparisons). **The night sky is the galaxy** (WI 1138, universe-gen slice 7): a cubemap baked at scene load from the galaxy layer's sky catalog (V ≤ 8 from the Sun: 9.2 k real HYG stars + 11.5 k procedural systems, 6 × 1024² f16) behind everything, plus the 256 brightest stars as live sprites — every point of light has an address; **`F8`** shows the sky overlay (catalog identity, counts, bake timings, and the sprite star nearest the view centre: name, V, T, address). Also in `-- moon` and the scenario scenes (`play`/`first-flight`/`launch`/`autopilot` carry `star_catalog: "hyg"`; Bevy's atmosphere composites over the skybox, so the stars fade with daylight). **Stars answer to the atmosphere** (WI 1200, slice 8): the bright sprites are extinguished, reddened and washed out by a CPU mirror of the scene's own scattering medium (per-channel transmittance × a daylight veil × scintillation — invisible at noon, emerging at dusk, twinkling at night; a star behind the planet is occluded), and **`N` cycles the sun** day → dusk → night in the sky scenes (bus: `set_sun`); on an airless body the sky stays hard — full-strength sprites, no twinkle (the airless-vs-thick differential is the feature). The F8 overlay adds the numbers (sun elevation, T per channel, veil, twinkle, net factor), also served as JSON at `GET /sky`. Per-body atmosphere is **data-driven** (airless bodies render without one). LOD transitions are hole-free (coverage-gated chunk despawn, WI 771) and LOD boundaries are **seam-welded** (WI 795 — no grazing “zippering” teeth; `SOUNDING_NO_SKIRT=1` runs the skirt-less diagnostic build). Render only — physics contact is `-- moon`
- `cargo run -p sounding -- moon` — **land and drive on a generated cratered moon** (WI 765, the world-building acceptance milestone): a rover drives on the **analytic** procedural surface field via the contact rebind (`W`/`S` throttle, `A`/`D` steer, `Space` brake, `P` pause), while the WI 764 streamer renders that same surface textured around it. Physics queries the field, never the mesh — so the rover can't fall through ungenerated ground and contact is stable under LOD/rebasing. Validated headless by a per-axis kraken test on the light editor-scale fixture
- `cargo run -p sounding -- scenario [path]` — **play a scenario from pure data** (WI 550, content Slice 1): loads a scenario document (default `content/scenarios/first-flight.ron`), composes its packs × settings × override sets into the resolved catalog, compiles its world by reference, loads its starting blueprint, and the **scenario director** spawns the craft onto the pad through the command envelope (`Command::SpawnScenario` — the same bus a player or MCP client uses) with engine/tank physics taken from the **catalog bindings**, balance scalars already baked (the shipped starter flies at 3200 × 0.85 × 0.9 = **2448 m/s** exhaust velocity — real value × named modifiers, shown with their rationales on the HUD and the bus `scenario` telemetry block). `Z` full throttle / `X` cut · `WSAD/QE` attitude · `T` SAS hold / `F` off · `P` pause · `.` step. Every reference is validated at load (missing packs/blueprints/systems/bindings/missions fail loudly by name). **WI 551:** the scenario's **missions** run live — the HUD lists each mission's state and latched progress (the shipped **First Hop** completes past 100 m and surfaces its lore beat), objective trees (`All`/`Any`/`Sequence` over altitude/speed/airborne leaves) evaluate against the same telemetry snapshot the bus serves, completion effects go through the command envelope, and `AfterMission` offers chain missions into a linear campaign. **WI 739:** the presentation is full flight-HUD parity (throttle ramp, SAS/autopilot/tier/gain keys, warp via the envelope, gamepad, session phase, Δv/G/apsides) — the `-- play`/`-- launch`/`-- autopilot` flags are aliases of this scene with their shipped documents
- `cargo run -p sounding -- resume [slug]` — **resume a saved world** (WI 553): `F5` in any scenario-family scene quicksaves the flight (content identity + missions + session + craft state) to `saves/worlds/<scenario-id>.json`; `-- resume` reloads it (most recent save when the slug is omitted), re-resolving the recorded scenario against **current** content — the build pass owns migration, and any pack/scenario/settings drift since the save is warned by name
- `cargo run -p sounding -- rover` — the Toy 6 rover on terrain (`W`/`S` drive, `A`/`D` steer, `Space` brake, `P` pause, `.` step, `G` cockpit overlay; HUD shows speed/height; the overlay boxes live signal sparklines — contact_jitter/speed/ang.vel/hull_pen — WI 645/646). Built on the **same drivetrain as the workshop rover** (WI 641): off-road tyre/suspension wheel stations, quarter-car wheel hop, speed-eased steering — a fixed sandbox rover (no build UI) for exercising and inspecting the current rover physics
- `cargo run -p sounding -- truck [demo]` — a **4x4 built from vehicle parts** (WIs 3623, 3631), the shipped craft `content/blueprints/truck.json`, on bumpy ground with the same rover physics as `-- rover`: solid axles, springs, shock absorbers and drive shafts are placed from the simulated wheels in each frame. The same truck opens in the workshop (`-- workshop --craft truck`). `W`/`S` drive, `A`/`D` steer, `Space` brake, `P` pause, `.` step; middle-drag and the wheel look round. With `demo` it drives itself for 20 seconds and is then shown from all round
- `cargo run -p sounding -- dive` — the Toy 9 dive, the **full live chain in SI** (WI 527): one craft starts on a Kepler orbit, coasts down under time warp, **auto-drops** to active physics at the atmospheric entry interface, then **glides** (lift + transonic wave drag, weathervaning to trim — WI 526) vacuum→atmosphere→ocean to splashdown — drag/buoyancy/pressure all from one fluid field, and it enters at genuine **orbital speed** (~7 km/s, WI 693) and **heats on re-entry** (WI 691): a two-node thermal model glows it red→white-hot, and its **ablative heat-shield nose** (WI 688) ablates to survive — a draining `shield: NN %` on the HUD — while the composite hull survives (HUD shows gear, altitude/speed/medium, static hull pressure, dynamic ram pressure / max-Q, and **skin temperature** + an OVERHEAT flag). **From scenario data** since WI 739: capsule/orbit/entry-interface come from `content/scenarios/dive.ron` (or `-- dive <path>`)
- `cargo run -p sounding -- harbor` — **build-a-boat sandbox** (WI 706+): a **Build ↔ Float** loop (toggle `Enter`) that makes the buoyancy / compartment / flooding physics buildable. **Build** a hull on the shared editor — mouse place/remove, the left-edge **clickable palette** (WI 738), `Tab` material, **`T` panel mode** (thin plates placed on the clicked **face**, in the palette material — glass makes a window; WI 716→824; since WI 825 plates render everywhere craft render solid — harbor, workshop, scenarios — with a generated **frame/trim** edge language: mullion seams between plates, rebate lines against solid blocks, so a glass panel reads as a framed window; since WI 826 clicking an **existing plate extends the wall coplanarly** toward the click — free-standing panel walls grow plate by plate — and a **ghost previews the pending plate** at the exact boundary a click would fill) — with a **live float/sink predictor** (WI 720). **Float** it on calm water at its **real material mass** (WI 717): a panel hull floats upright and **self-rights** (WI 705 righting buoyancy + WI 711 enclosed-air), a solid one **sinks** to the sea floor. A floated hull **sails and steers** (`W`/`S` throttle, `A`/`D` rudder — WI 708/725), **dives / surfaces** on ballast (`F` flood / `G` blow — WI 709), **breaches and floods** (`X` — WI 718/520), or **swamps** over the rim if open-topped (WI 713); interior water renders through one region-driven renderer (WI 729). Middle-drag orbit + wheel zoom; HUD shows draft / heel / net-buoyancy / thrust / ballast. **From scenario data** since WI 739: the seed hull is `content/scenarios/harbor.ron`'s blueprint, and Float spawns the live build through the scenario director's afloat arm (assembly + flood physics sim-side)
- `cargo run -p sounding -- break` — structural breakage: a voxel bar spins up until the centripetal load snaps it into connected-component fragments that tumble apart
- `cargo run -p sounding -- compartments` — airtight compartments: a hollow craft's sealed volumes, colour-coded; `H` toggles a hatch (merge/split), `B` breaches the hull (vent)
- `cargo run -p sounding -- flooding` — decompression/flooding: a submerged craft; `B` breaches a compartment and it floods, tilts, and sinks as floodwater mass shifts the centre of mass
- `cargo run -p sounding -- windtunnel` — aero: live lift curve (Cl vs angle of attack) and wave-drag curve (Cd vs speed); `M` cycles the medium so the transonic spike appears in air and vanishes in water/vacuum
- `cargo run -p sounding -- launch` — surface lift-off, **from scenario data** (WI 739): the scenario scene playing `content/scenarios/launch.ron` — the rocket rests on the pad and the **liftoff mission** (`ElapsedAbove(2 s)`, its effect a throttle command through the envelope) sends it up
- `cargo run -p sounding -- autopilot` — a hands-off sounding, **from scenario data** (WI 739): `content/scenarios/autopilot.ron` on the scenario scene — Launch → Flight → Recovery with the session phase, G-force, and attitude gizmo on the shared flight HUD
- `cargo run -p sounding -- play` — fly a craft by hand, **from scenario data** since WI 739 (`content/scenarios/play.ron` on the scenario scene; controls/HUD per WI 535): Shift/Ctrl throttle · Z/X full/cut · WSAD/QE attitude · T hold / R kill-rot / F SAS off / G re-capture-toggle · **1 prograde / 2 retrograde / 3 gravity-turn / 0 autopilot-off** (WI 565) · **`[`/`]` tune kp, `-`/`=` tune kd** (WI 566) · `,`/`.` warp; full flight HUD with Δv, apoapsis/periapsis, specific energy, the **control tier** (direct/stabilized/canned/tunable/uncontrolled — WI 562/565/566), SAS availability/re-capture (WI 564), the engaged autopilot, live SAS gains, and (WI 570) a **battery charge gauge** for a craft assembled from placed devices (control point + computer + battery) — on depletion the installed tier label is unchanged but an **ASSIST OFFLINE (low power)** marker appears and assistance drops to the unpowered floor. **C/V** (WI 571) downshift / restore the **player-selected control tier** (fly below capability for skill or to conserve power); the HUD shows **avail / sel / eff** tiers. **Camera (WI 2975, every scenario scene):** right- or middle-drag turns the chase view, the wheel zooms, `Home` resets the look and zoom, and `Tab` (pad: right-stick click) toggles a **target view** that frames the nearest other craft from behind your own (multiplayer); a camera line above the help line names the mode
- `cargo run -p sounding -- skins` — voxel-skin comparison (WI 582/583): the same craft rendered two ways and flown side by side from one sim state under the `hull_panel` PBR — **blocky** (per-cell cubes, Stormworks-style) vs the **greedy-meshed hull** (Starbase-style, the primary look), over a tiled **rocky-ground** surface (WI 588). WI 582 lands the blocky skin + the scene; WI 583 adds the hull
- `cargo run -p sounding -- land` — craft↔terrain collision demo (WI 590–592): a craft is dropped onto the tiled ground and the penalty contact response (detection via `parry3d-f64`) brings it to rest — `R` re-drop, `1`/`2` low/high drop
- `cargo run -p sounding -- collide [projectile] [target]` — craft↔craft collision demo (WI 593): fire a projectile craft (`SPACE`) at a target, plus a settling debris pile — the same penalty response generalized to body↔body — `R` reset. Optionally name saved crafts for either slot (WI 843; `-` keeps a default, e.g. `-- collide wedge-dart`) — shaped builds collide on their real form hulls
- `cargo run -p sounding -- crash [projectile] [target]` — breakage-on-impact demo (WI 594): hold `SPACE` to ram a frangible craft into a heavy block; a hard impact routes the contact force into fracture and it shatters into collidable fragments — `R` reset. Optionally name saved crafts for either slot (WI 843; try the shipped `-- crash wedge-dart`) — shaped cells draw and collide as their forms
- `cargo run -p sounding -- workshop` — grounded build-and-test sandbox (WI 599/602/603/604/607/611/612/613/614/618/630/631a/631b/634): **Build** a craft with the **mouse** on a solid 0.1 m grid (left-click a face to add, right-click to remove, middle-drag orbit, scroll zoom; pick blocks/devices/parts/wheels from the on-screen **palette** down the left edge — wheels come as **off-road / road / slick** rim+tyre presets (each drives differently) with an **optional suspension** strut (omit it and the wheel rides on the tyre's give) — or the keyboard: `Tab` material · `T` panel mode (thin plates on faces, WI 826 — same brush as the harbor) · `1`-`5` devices · `6`/`7` road wheel · `U` suspension · `8`/`9`/`0`/`-` seat/antenna/solar/bumper · **`K` save vehicle / `O` load vehicle** into a named library under `saves/crafts/` — `K` names it, `O` browses saved builds (WI 637/675); each material renders with its own surface) ↔ **Test** — *what you built*: a build with **wheels drives as a rover** (solid chassis + steering tyres + parts; W/S drive · A/D steer (smoothed + eased at speed) · Space brake; **change the tyres** and feel it — the HUD shows the wheel's grip/radius/slip, and each wheel now has its **own mass and suspension travel**, so it **hops and soaks up bumps** (you can watch the wheels work) instead of tracking the ground rigidly; **roll it** with a hard turn at speed or an obstacle clip, while normal driving stays upright; drive off the **30° ramp** to catch air and tumble; **ram an obstacle** and the facing **wheels shear off**, or **land a big drop too hard** and they tear off too (it then drives lopsided / rests on its **hull** — flip it over and it rests on its chassis, not bouncing on its wheels); hit it hard but short of shearing and a **part fails first** — a **tyre blows** (it runs on the rim, low grip, more drag), a **rim bends** (the corner pulls), or a **damper blows** (that corner goes bouncy), and the HUD/console names what broke; hit an obstacle **hard enough** and the **chassis itself fractures** (WI 629) into tumbling, collidable debris that settles on the pad — driving ends, **`Backspace` → BUILD** to rebuild; strong brakes lock at the grip limit; powered by an engine+tank → **fuel** or battery+solar → **charge**, shown in the HUD — run dry and it coasts; collides with **obstacles** on the pad), anything else **flies** on the textured ground with live collision (land, rest, crash → shatter); toggle with `Enter`, `Backspace` rebuilds, **`P` pauses/resumes** the world and **`.` steps** a paused world forward a beat (WI 638/643; also in `-- rover` and `-- play`; `.`/`Step` is also a bus/MCP command for inspection); **`G`** toggles a **cockpit overlay** of live signal sparklines (WI 645/646) and **`R`** enters a **replay cam** — scrub the last few seconds with `[`/`]` (WI 648; replay + screenshot are bus/MCP-drivable for AI inspection). **WI 624/652/653/654/655:** structural materials render with **bespoke per-material PBR textures** (brushed aluminium / steel / titanium / carbon, asset-harness; glass renders translucent, WI 821); catalog **parts and devices render as their real mechanical-kit glb meshes**, seated on the clicked chassis face (Build **and** while driving); pick a **motor tier** with **`M`** (Economy / Standard / Performance / Heavy — sizes the drivetrain's torque, top-speed, mass, draw), shown in the HUD. **WI 617 (gamepad):** a connected **game controller** drives/flies/orbits alongside keyboard+mouse (additive) — left stick steer/roll + pitch, **triggers** throttle, **bumpers** yaw (air) / handbrake (ground), **right stick** camera (build orbit **and** free-look while driving/flying, WI 665), **Y** SAS, **Start** pause, **Back** → BUILD; rebindable mapping table with a deadzone (layout rationale in `docs/projects/sounding/design/controller-mapping-research.md`). **WI 775 (drive on a moon):** add `moon [seed]` — `cargo run -p sounding -- workshop moon` — to Test a built rover on a generated cratered **moonlet** instead of the flat pad. The wheels contact the **analytic** procedural surface (WI 765 rebind, streamed textured via WI 764) so it can't fall through and stays kraken-free; the HUD shows the moonlet's radius/gravity. The default `-- workshop` (flat pad) is unchanged. **WI 3065:** `-- workshop test` starts in Test with the default craft (the visual-test lane's `workshop@test` pose); the flying Test sizes propellant and engine flow to the cell volume, attitude authority to the craft's inertia and its ground contact to its mass and inertia, so a 0.1 m build rests on the pad and flies at the same thrust-to-weight as the same build at 1 m. **WI 3122:** both Test cameras stand off at a distance sized to the build's radius about its centre of mass (wheels included for a rover), so a build of any cell size fills a fixed share of the frame (about a third of its height for the default craft). **WI 3631 (vehicle parts):** the `O` list shows the shipped crafts after the saved ones, marked `(shipped)`; what you save goes to `saves/crafts/`. `--craft <name>` starts with a craft of that name, before or after `test` or `moon`: `cargo run -p sounding -- workshop --craft truck` opens the 4x4, drawn from its parts in Build and in Test. **WI 3632 (build a vehicle):** the palette's *Vehicle* tab lists the parts. Pick the frame and click to put it down (it takes the place of the craft the workshop opens with, if you have not changed that), then pick another part: the places it can go light up, a see-through copy shows at the nearest one, and a click puts it there, on both sides where the part has a pair (`Y` for one side). A right click removes the part under the pointer and what is mounted on it. A vehicle with no wheels stays in Build. The *Blocks* tab is the palette as before. **WI 3633 (a crash takes parts off):** drive a vehicle into the wall, a rock or the post, 15 to 30 m ahead of where it starts, and what its joints cannot hold comes off and lies about: clip the post and a mirror goes, hit a rock and a wheel goes, meet the wall flat out and the bumper goes, then the cab, the bed and the rest. What is left drives on with what it still has, and the read-out says how many parts are on and what the last hit took. `Backspace` puts it back together
- `cargo run -p sounding -- gallery` — **part catalog viewer** (WI 653): every mechanical-kit part laid out on the ground grouped by category, slowly spinning; **middle-drag** orbit · **scroll** zoom · **WASD** pan · **Space** spin; **click a part** to inspect its read-only properties (name, category, material, orientation, verts, device mass)

## Runtime bus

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

A dev-only **MCP bridge** over this bus lives at [`dev/mcp/`](dev/mcp/README.md) (WI 639): a
stdlib-only stdio server exposing `get_telemetry` / `send_command` so an AI assistant can observe and
steer the running scene. It is registered by the user, never part of the game build.

A **multiplayer e2e harness** lives at [`dev/mp_e2e.py`](dev/mp_e2e.py) (WI 1205; M3 legs
WI 1222; M4 legs WI 1333): one command (`python3 dev/mp_e2e.py`) launches the universe server
plus two game instances and drives the whole committed-milestone choreography over their
buses — M2's warp-detach / explicit sync-forward join / ghost materialization, then M3's
hand-off (release → guarded claim → atomic transfer back, holders asserted from the `peers`
authority field) and the FTL seam (a ferry protocol session exports a released craft to a
real file and imports it into a **second universe server**; the origin keeps a `Departed`
marker and the peer's ghost despawns as its clock passes the departure), then M4's shared
active engagement (both instances relaunch fresh into one subspace, both craft launch from
one pad and engage under the server's bundled adjudicator; each bus sees the other craft move; the launch overlap lands as one contact
verdict, identical on both buses and applied by each holder; killing the adjudicator
dissolves the engagement and a replacement re-forms it; suspending one instance's process
until its peer is 3.5 s ahead gets it demoted) — asserting each step from telemetry,
dropping registry snapshots + screenshots into `tmp/mp_e2e/<stamp>/`, and printing a
per-assertion verdict (34 assertions). It refuses to start when one of its ports is already
taken. `--keep` leaves the windows running so a human can take over (`F9` panel, `J` join,
`Tab` target view;
after the M4 legs both instances are relaunched fresh on the pad in one subspace, ready to
fly one craft into the other) — the milestone gate's setup tool, not its replacement.
Without a display, run it under a virtual one (`Xvfb :93 &`, then `DISPLAY=:93`).

A **scripted fly-in** lives at [`dev/mp_flyin.py`](dev/mp_flyin.py) (WI 3326): one command
(`python3 dev/mp_flyin.py --bin-dir <dir> --tree <dir> --commit <sha>`) launches the server and
two `play` instances in capture mode (off-screen, 60 fps; it needs a GPU host) and flies one craft
into the other with keys alone — each pilot reads its own bus's `cockpit` block and steers through
`POST /input`, so a dev build is required. After the contact both craft back off, braking at a 10°
tilt, and while the contact leans a craft past 20° it throttles back to the vertical component of
its thrust, unless it is sinking faster than 3 m/s. The run waits until each has held its retreat
point (within 3 m, under 1 m/s) for 2 s, or for at most 40 s. It passes when one contact verdict
lands identically on both buses, the pilot's marker agrees with both craft's own telemetry, and
each flown craft has held its retreat point when the phase ends, within 3 m of it and under the
guidance's 3 m/s cap. It writes `verdict.json` (every check, the marker
samples, every request the run sent, each pilot's step-by-step trace, the binaries' and tree's
digests) and a labelled sheet of both windows at finding the craft, approach, impact and after (4 s
after the impact) into `tmp/flyin/<stamp>/`, and exits 0 on a pass, 1 on a failed check, 2 when a
precondition (a taken port, a missing or non-dev binary, another process on a bus port, a slow sim)
refuses the run. Its ports are 7096 (server), 7097 (push) and 7098/7099 (the two buses).

## Visual-test lane

A rendering or engine change is checked by machine on `ai3`'s RTX 5090 (WI 2991). The lane copies this
tree to `ai3` (tracked and untracked files, compared by content), builds it there, launches each enabled pose in
[dev/lane/poses.json](dev/lane/poses.json) off-screen in **capture mode**, checks each scene's health, and
compares each frame exactly against the approved golden in [dev/lane/goldens.json](dev/lane/goldens.json).

```sh
reeve reserve ai3 --wi <WI> --for 1h --gpu rtx5090 --note "Sounding visual-test lane"
python3 dev/lane/lane.py run --wi <WI>                  # exit 0 pass, 1 frames moved or smoke failed, 2 refused
python3 dev/lane/lane.py approve tmp/lane/<run-id>      # accept the moved/new frames as goldens
reeve release ai3 --wi <WI>
```

```sh
python3 dev/lane/lane.py run --wi <WI> --against <earlier-run-id>    # also compare with an earlier run
python3 dev/lane/lane.py compare <run-id> --against <earlier-run-id> # the same, for two fetched runs
```

- **A full run** (every enabled pose, 2 fresh launches each, 4 at a time) takes about 3 minutes without a
  rebuild; a launch is about 11 s (600 frames at 60 Hz). A cold build on `ai3` adds about 3 minutes.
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
  `compare` does the same for two runs already on `ai`, with no claim and no GPU.
- **A sequence of frame-moving items:** each runs `--against` the previous item's run (the first against the
  newest approved run), so its against sheet shows only its own changes. The goldens sheet of each run is
  the cumulative picture, and the final run of the finished tree is the one approved, once. The steps are in
  the tickets runbook `docs/projects/sounding/runbooks/visual-lane.md`.
- **Capture mode** is `SOUNDING_CAPTURE=<plan.json>` on the ordinary binary: no window, a frozen
  1/60 s clock, debug commands (the `POST /debug` body) applied at fixed frames, and shots taken at
  fixed frames once streaming, the star bake and asset loads have been quiet for the plan's
  readiness window. The lane writes the plans; see `crates/app/src/capture.rs`.
- **Headless UI layout** is tested without a GPU in the ordinary `cargo test` run
  (`crates/app/src/ui_layout.rs`: stacking, overlap and fit of the workshop Build UI and the gallery).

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

## Notes

- **Headless invariant.** The core's freedom from rendering is verifiable:
  `cargo tree -p sounding_sim` shows no `bevy_render`, `bevy_winit`, or `wgpu`.
  Keep core-side crates on Bevy sub-crates so workspace feature unification does
  not drag rendering in.
- **Dev tooling is opt-in.** The Bevy Remote Protocol is compiled only under the
  `dev` feature, never in default or release builds.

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
