# Content documents

- [content/](../content/) — authored **content documents** (RON): `packs/` hold typed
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
