//! Scenario director (WI 550, content Slice 1).
//!
//! The runtime piece of the scenario layer: it takes a loaded, validated
//! scenario's **spawn payload** and instantiates the starting state into the
//! one-craft flight chain — the same [`FlightCraft`] + [`ActiveBody`] +
//! [`LaunchPad`] + [`flight_step`] pipeline the play/workshop scenes drive —
//! then advances it each frame. The craft is thereafter flown by ordinary
//! [`Command`]s through the tier-gated executor; the director has exactly the
//! authority a scene has, and mutates nothing outside the command routing.
//!
//! **How the spawn is command-driven.** The loader boundary (a scene, a test,
//! eventually a save-restore) stages the payload in [`PendingSpawn`] and posts
//! [`Command::SpawnScenario`]; [`apply_spawn_scenario`] — the structural arm,
//! the `SetGear` pattern — consumes the stage and performs the spawn. There is
//! no file IO in the command path: the payload was fully loaded and validated
//! before it was staged.
//!
//! **The catalog is consumed here.** Engine exhaust velocity / max mass flow
//! and tank capacity come from the scenario's device bindings into the
//! resolved catalog — final physical values with the balance scalars already
//! baked (the sim never sees a scalar). The workshop's hardcoded assembly
//! constants are exactly what this replaces for scenario craft.

use crate::active::ActiveBody;
use crate::attitude::{AttitudeControl, AttitudePilot, ReactionWheels, Sas};
use crate::command::Command;
use crate::contact::{body_slip_damping, ContactParams};
use crate::content::{DeviceSpec, Record, Setting};
use crate::control::assemble_control;
use crate::flight::{flight_step, FlightCraft, FlightParams, GroundContact};
use crate::fluid::FluidMedium;
use crate::launch::LaunchPad;
use crate::medium::max_cross_section;
use crate::mission::{Effect, Mission, MissionState, NodeState, Offer};
use crate::propulsion::{Engine, EngineCommand, Propulsion};
use crate::resource::{Reservoir, ReservoirId, ResourceGraph, ResourceType};
use crate::scenario::{Scenario, StartPlacement};
use crate::session::GameSession;
use crate::sim::SimClock;
use crate::voxel::{DeviceKind, VoxelCraft};
use crate::world_save::{ContentIdentity, MissionSave, ScenarioSaveState};
use bevy_app::prelude::*;
use bevy_ecs::prelude::*;
use bevy_time::prelude::*;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// The scenario propellant resource (the flight chain's single-tank model).
const PROPELLANT: ResourceType = ResourceType(0);
/// Flight sub-step, s (the play/workshop convention).
const SUBSTEP_DT: f64 = 0.004;
/// Per-frame sub-step cap (the active-vehicle warp cap).
const MAX_SUBSTEPS: u32 = 250;
/// Bounded chunk of the WI 643 step budget consumed per frame while paused.
const STEP_CHUNK_SECONDS: f64 = 1.0 / 60.0;
/// Mission-evaluation poll cadence, sim-seconds of flight time (WI 551) —
/// bounded, warp-safe (latching makes coarse polls defined semantics).
const MISSION_POLL_SECONDS: f64 = 0.25;
/// Attitude authority + reaction-wheel defaults (the workshop's assembly
/// constants — control-system tuning stays code/blueprint-authored this
/// slice; the catalog owns engine/tank physics).
///
/// SCAFFOLD: these should be catalog device records (reaction wheels / RCS as
/// content) resolved through scenario bindings like engines/tanks are, not
/// engine constants.
const ATTITUDE_AUTHORITY: f64 = 5_000.0;
const WHEEL_TORQUE: f64 = 8_000.0;
const WHEEL_MOMENTUM: f64 = 1e9;
const LOW_POWER_RESERVE: f64 = 6.0;
/// Standard gravity for the G-force readout, m/s² (WI 739).
const G0: f64 = 9.80665;
/// Ambient / radiative-sink temperature for an orbit-entry spawn, K (WI 739,
/// the dive's value).
///
/// SCAFFOLD: thermal ambience is a property of the world/body (content), not
/// a director constant.
const ORBIT_AMBIENT_K: f64 = 250.0;
/// Initial rails-coast time-warp on an orbit-entry spawn (the entry trigger
/// drops it back to 1× at the interface).
///
/// SCAFFOLD: a pacing choice the scenario document should make.
const RAILS_COAST_WARP: f64 = 30.0;

/// Everything the director needs to spawn a scenario's starting state —
/// **fully resolved**: catalog values are final physical numbers, the world is
/// reduced to its root-body constants. Serde-able (it is the operand of a
/// [`Command`]-driven structural change, staged rather than carried inline).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScenarioSpawn {
    /// Scenario identity (surfaced on telemetry).
    pub id: String,
    /// Display name.
    pub name: String,
    /// The starting craft's lattice (from the blueprint).
    pub craft: VoxelCraft,
    /// Engine physics from the bound catalog record, if the craft has engines:
    /// (exhaust velocity m/s, max mass flow kg/s).
    pub engine: Option<(f64, f64)>,
    /// Per-tank propellant capacity (kg) from the bound catalog record, if the
    /// craft has tanks.
    pub tank_capacity: Option<f64>,
    /// Root-body gravitational parameter, m³/s².
    pub mu: f64,
    /// Root-body surface radius, m.
    pub surface_radius: f64,
    /// The root body's fluid-medium field.
    pub medium: FluidMedium,
    /// Where the craft starts.
    pub placement: StartPlacement,
    /// The composed balance settings (names are a semi-public contract;
    /// surfaced on telemetry as "real × named modifier").
    pub settings: BTreeMap<String, Setting>,
    /// The scenario's mission definitions, in declared order (WI 551).
    #[serde(default)]
    pub missions: Vec<Mission>,
    /// The resolved-content identity (WI 553) — recorded into world saves.
    #[serde(default)]
    pub content: ContentIdentity,
    /// Saved state to restore after assembly (WI 553): resume = fresh spawn
    /// + dynamic overwrite, one spawn path. Boxed — it embeds a full craft.
    #[serde(default)]
    pub resume: Option<Box<ScenarioSaveState>>,
    /// Per-body world-save records for this world (WI 891): built from the
    /// scenario's resolved assets (root ⇒ snapshot tier, the rest ⇒ digest
    /// tier — the production default), carried to the flight and written into
    /// world saves by `capture`. On resume, loaded snapshot pins are
    /// preserved verbatim (`world_save::reconcile_body_records`).
    #[serde(default)]
    pub bodies: Vec<crate::world_save::SavedBodyRecord>,
}

impl ScenarioSpawn {
    /// Resolves a loaded scenario into its spawn payload: device bindings →
    /// final catalog values, world → root-body constants.
    ///
    /// The scenario was validated at load (bindings exist, classes match,
    /// required classes bound), so the lookups here cannot fail; they are
    /// written defensively anyway (`None` when absent) because a payload can
    /// also be constructed by hand in tests.
    pub fn from_scenario(s: &Scenario) -> ScenarioSpawn {
        let device_spec = |class: crate::content::DeviceClass| {
            s.bindings
                .get(&class)
                .and_then(|id| s.catalog.get(id))
                .and_then(|e| match &e.record {
                    Record::Device(d) => Some(d.spec.clone()),
                    _ => None,
                })
        };
        let engine = device_spec(crate::content::DeviceClass::Engine).and_then(|spec| match spec {
            DeviceSpec::Engine {
                exhaust_velocity,
                max_mass_flow,
            } => Some((exhaust_velocity, max_mass_flow)),
            _ => None,
        });
        let tank_capacity =
            device_spec(crate::content::DeviceClass::Tank).and_then(|spec| match spec {
                DeviceSpec::Tank { capacity } => Some(capacity),
                _ => None,
            });
        let body = s.root_asset.central_body();
        ScenarioSpawn {
            id: s.id.clone(),
            name: s.name.clone(),
            craft: s.blueprint.clone(),
            engine,
            tank_capacity,
            mu: body.mu,
            surface_radius: body.radius,
            // The WI 944 §C seam: placed view when one exists, intrinsic
            // otherwise. The flight body is the root — the primary's seat,
            // which never has a view — so this is bit-equal to the historical
            // `root_asset.fluid_medium()` for every shipping scenario (the
            // star-less compatibility invariant; the switch becomes live when
            // a scenario places the flight on a star-placed body).
            medium: s.effective_medium(s.root_frame, &s.root_asset),
            placement: s.placement,
            settings: s.catalog.settings.clone(),
            missions: s.missions.clone(),
            content: ContentIdentity::from_scenario(s),
            resume: None,
            bodies: crate::world_save::body_records(
                &s.assets,
                &std::iter::once(s.root_asset.id.clone()).collect(),
            ),
        }
    }
}

/// The staged spawn payload [`Command::SpawnScenario`] consumes. The loader
/// boundary inserts it (validated), the command triggers it, the director
/// takes it. `None` when nothing is staged (the command is then a no-op).
#[derive(Resource, Default)]
pub struct PendingSpawn(pub Option<ScenarioSpawn>);

/// The spawned scenario flight — the one-craft chain as a resource, stepped by
/// the director and flown through the ordinary command systems.
#[derive(Resource)]
pub struct ScenarioFlight {
    /// Scenario identity (telemetry).
    pub id: String,
    /// Display name (HUD).
    pub name: String,
    /// The rigid body.
    pub body: ActiveBody,
    /// The assembled craft (propulsion, attitude, control).
    pub craft: FlightCraft,
    /// Step parameters (world constants + drag reference).
    pub params: FlightParams,
    /// The launch pad (rest + release).
    pub pad: LaunchPad,
    /// The composed balance settings (telemetry).
    pub settings: BTreeMap<String, Setting>,
    /// Frame-time accumulator for fixed sub-stepping.
    pub accumulator: f64,
    /// Mission runtime state, in declared order (WI 551).
    pub missions: Vec<MissionRun>,
    /// The most recent lore beat surfaced by a mission effect (WI 551).
    pub lore: Option<String>,
    /// Integrated flight sim time, s — the evaluator's poll clock (the orbit
    /// plugin owns `SimClock.time`; this is the scenario flight's own time,
    /// warp-scaled by construction).
    pub elapsed: f64,
    /// Flight time of the last mission poll.
    pub last_poll: f64,
    /// The played session — Launch → Flight → Recovery with landed/crashed
    /// outcome, driven by simulation state (WI 739, absorbing the play/
    /// autopilot scenes' session tracking). Terminal Recovery freezes the
    /// stepper, matching the migrated scenes' behaviour.
    pub session: GameSession,
    /// Felt (proper) acceleration over the last sub-step, in g (WI 739).
    pub g_force: f64,
    /// The resolved-content identity this flight was composed from (WI 553)
    /// — what a world save records.
    pub content: ContentIdentity,
    /// Per-body world-save records (WI 891) — what `capture` writes. On a
    /// resumed flight, loaded snapshot pins were preserved verbatim so a
    /// re-save never silently re-stamps a pinned body's output version.
    pub bodies: Vec<crate::world_save::SavedBodyRecord>,
}

/// One mission's runtime state: its definition, lifecycle state, and the
/// latch tree mirroring its objective (WI 551).
pub struct MissionRun {
    /// The authored definition.
    pub def: Mission,
    /// Lifecycle state (Pending / Active / Completed).
    pub state: MissionState,
    /// Objective latch state (monotone progress).
    pub nodes: NodeState,
}

impl MissionRun {
    fn new(def: Mission) -> MissionRun {
        let state = match def.offer {
            Offer::Immediate => MissionState::Active,
            Offer::AfterMission(_) => MissionState::Pending,
        };
        let nodes = NodeState::for_condition(&def.objective);
        MissionRun { def, state, nodes }
    }
}

impl ScenarioFlight {
    /// The scenario telemetry block — **one construction** shared by the bus
    /// publisher and the mission evaluator, so objective leaves query exactly
    /// the shape the wire serves (WI 551).
    pub fn telemetry(&self) -> crate::telemetry::ScenarioTelemetry {
        crate::telemetry::ScenarioTelemetry {
            id: self.id.clone(),
            name: self.name.clone(),
            settings: self.settings.clone(),
            altitude: self.pad.altitude(&self.body),
            speed: self.body.velocity.length(),
            airborne: self.pad.released,
            elapsed: self.elapsed,
            session: Some(self.session),
            g_force: self.g_force,
            missions: self
                .missions
                .iter()
                .map(|m| crate::telemetry::MissionTelemetry {
                    id: m.def.id.clone(),
                    name: m.def.name.clone(),
                    state: m.state,
                    progress: m.nodes.progress(&m.def.objective),
                })
                .collect(),
            lore: self.lore.clone(),
        }
    }

    /// Sync-forward clock jump (WI 1203, multiplayer M2): re-seeds `elapsed`
    /// **and** the mission poll cursor to `target` — the resume path's
    /// re-seed, applied forward (director resume: "the clock re-seeds from
    /// the restored elapsed time (no burst poll)"). Mission latches are
    /// monotone and untouched; physical state is untouched — callers gate on
    /// rails states (a parked craft's physics doesn't move). Returns the
    /// jumped delta, or `None` (no-op) when `target` is not ahead.
    pub fn sync_forward(&mut self, target: f64) -> Option<f64> {
        if target <= self.elapsed {
            return None;
        }
        let delta = target - self.elapsed;
        self.elapsed = target;
        self.last_poll = target;
        Some(delta)
    }
}

/// Assembles a **Pad-placement** spawn payload into the one-craft chain.
/// `None` for an empty lattice (no mass) — the same honest failure as the
/// workshop — or for a non-Pad placement (those spawn through their own arms;
/// see [`apply_spawn_scenario`]). Engines take their physics from the
/// payload's catalog-resolved values; a craft with engine devices but no
/// engine parameters assembles **engine-less** rather than inventing numbers
/// (the validated path can't produce that state).
pub fn instantiate(spawn: &ScenarioSpawn) -> Option<ScenarioFlight> {
    if !matches!(spawn.placement, StartPlacement::Pad) {
        return None;
    }
    let voxels = spawn.craft.clone();
    let mp = voxels.mass_properties()?;
    let s = voxels.cell_size;
    let com = mp.center_of_mass;

    let engine_cells: Vec<glam::IVec3> = voxels
        .devices
        .iter()
        .filter(|d| d.kind == DeviceKind::Engine)
        .map(|d| d.cell)
        .collect();
    let tanks = voxels
        .devices
        .iter()
        .filter(|d| d.kind == DeviceKind::Tank)
        .count();

    // Catalog-resolved physics: propellant mass per tank, engine performance.
    let propellant = match (&spawn.engine, spawn.tank_capacity) {
        (Some(_), Some(capacity)) if !engine_cells.is_empty() => tanks.max(1) as f64 * capacity,
        _ => 0.0,
    };
    // SCAFFOLD: one engine record for every Engine device, thrust forced
    // along +Y through the CoM with no gimbal, and one pooled propellant
    // reservoir of `tanks × capacity` — proper per-device assembly mounts
    // each engine/tank at its own cell with its own record binding and
    // gimbal. (Resource mass-typing itself landed with WI 810.)
    let engines: Vec<Engine> = match spawn.engine {
        Some((exhaust_velocity, max_mass_flow)) => engine_cells
            .iter()
            .map(|c| Engine {
                tank: ReservoirId(0),
                exhaust_velocity,
                max_mass_flow,
                // Thrust along +Y through the CoM in X/Z (the workshop's
                // fly-straight convention).
                mount: DVec3::new(com.x, c.y as f64 * s, com.z),
                axis: DVec3::Y,
                max_gimbal: 0.0,
            })
            .collect(),
        None => Vec::new(),
    };
    let n_engines = engines.len();
    let mut propulsion = Propulsion {
        graph: ResourceGraph {
            reservoirs: vec![Reservoir::new(PROPELLANT, propellant, propellant)],
            ..Default::default()
        },
        // The pooled propellant tank masses at the CoM, so wet CoM = dry CoM
        // and thrust-through-the-CoM flies straight. The battery reservoir
        // `assemble_control` appends needs no mount: it is massless (WI 810).
        // SCAFFOLD: the mount belongs at the tank devices' cells; goes away
        // with per-device assembly.
        tank_mounts: vec![com],
        engines,
        commands: vec![EngineCommand::default(); n_engines],
    };
    let mut control = assemble_control(&voxels, &mut propulsion.graph);
    control.low_power_reserve = LOW_POWER_RESERVE;
    let attitude = AttitudePilot {
        sas: Sas::default(),
        manual: DVec3::ZERO,
        authority: ATTITUDE_AUTHORITY,
        recapture_on_release: true,
        actuators: AttitudeControl {
            wheels: Some(ReactionWheels::new(WHEEL_TORQUE, WHEEL_MOMENTUM)),
            rcs: None,
        },
    };

    // Pad placement: at rest on the root body's surface, supported by the
    // launch pad until thrust beats weight.
    let rest_radius = spawn.surface_radius + com.y;
    let body = ActiveBody::new(
        DVec3::new(0.0, rest_radius, 0.0),
        DVec3::ZERO,
        mp.mass + propellant,
        mp.inertia,
    );
    let pad = LaunchPad::resting(rest_radius);

    let params = FlightParams {
        mu: spawn.mu,
        surface_radius: spawn.surface_radius,
        medium: spawn.medium,
        drag_area: max_cross_section(&voxels),
        drag_coefficient: 1.0,
        lift: None,
        // A ground plane at the surface so a craft that comes back down
        // lands/rests instead of tunnelling (WI 592 model). Its friction is
        // capped for the dry craft, the lighter body, so the cap holds at any
        // fill (WI 3070).
        ground: Some(GroundContact {
            normal: DVec3::Y,
            offset: spawn.surface_radius,
            contact: ContactParams {
                slip_damping: body_slip_damping(mp.mass, &voxels, SUBSTEP_DT),
                ..Default::default()
            },
        }),
    };

    let mut flight = ScenarioFlight {
        id: spawn.id.clone(),
        name: spawn.name.clone(),
        body,
        craft: FlightCraft {
            dry_mass: mp.mass,
            dry_com: com,
            voxels,
            propulsion,
            attitude,
            control,
            autopilot: None,
        },
        params,
        pad,
        settings: spawn.settings.clone(),
        accumulator: 0.0,
        missions: spawn
            .missions
            .iter()
            .cloned()
            .map(MissionRun::new)
            .collect(),
        lore: None,
        elapsed: 0.0,
        last_poll: 0.0,
        session: {
            let mut s = GameSession::new();
            s.begin_launch();
            s
        },
        g_force: 1.0,
        content: spawn.content.clone(),
        bodies: spawn.bodies.clone(),
    };
    if let Some(saved) = &spawn.resume {
        apply_resume(&mut flight, saved, &spawn.missions);
        // Carry loaded snapshot pins through the resume verbatim (WI 891) —
        // a rebuilt record must not re-stamp a pin's recorded output version.
        flight.bodies =
            crate::world_save::reconcile_body_records(spawn.bodies.clone(), &saved.bodies);
    }
    Some(flight)
}

/// Overwrites a freshly-assembled flight with saved dynamic state (WI 553):
/// resume = fresh spawn + overwrite, so there is exactly one assembly path.
///
/// The restored craft replaces the assembled one wholesale (it carries its
/// own reservoirs, SAS, control, autopilot); the body's dynamic degrees of
/// freedom come from the save while mass stays stepper-derived (the flight
/// step recomputes wet mass from the craft's reservoirs every sub-step) and
/// inertia is rebuilt from the restored lattice, so nothing saved can
/// disagree with what the stepper derives. The mission evaluator's poll
/// clock re-seeds from the restored elapsed time (no burst poll); the dry
/// mass/CoM caches re-derive from the restored lattice.
fn apply_resume(flight: &mut ScenarioFlight, saved: &ScenarioSaveState, defs: &[Mission]) {
    flight.craft = saved.craft.clone();
    if let Some(mp) = flight.craft.voxels.mass_properties() {
        flight.craft.dry_mass = mp.mass;
        flight.craft.dry_com = mp.center_of_mass;
        flight.body = ActiveBody::new(
            saved.body.position,
            saved.body.velocity,
            mp.mass,
            mp.inertia,
        );
    } else {
        flight.body.position = saved.body.position;
        flight.body.velocity = saved.body.velocity;
    }
    flight.body.orientation = saved.body.orientation;
    flight.body.angular_momentum = saved.body.angular_momentum;
    flight.pad = saved.pad;
    flight.session = saved.session;
    flight.elapsed = saved.elapsed;
    flight.last_poll = saved.elapsed;
    flight.lore = saved.lore.clone();
    flight.g_force = saved.g_force;
    let (missions, report) = reconcile_missions(defs, &saved.missions);
    flight.missions = missions;
    for line in report {
        bevy_log::warn!("resume: {line}");
    }
}

/// Rebuilds mission runtime state from saved rows against the re-resolved
/// definitions (WI 553's drift-tolerant reconcile):
///
/// - a saved row applies where its id exists **and** its latch tree still
///   matches the current objective's shape; a shape mismatch resets that
///   mission's latches (reported);
/// - a saved id absent from the current scenario is dropped (reported);
/// - a definition with no saved row starts fresh;
/// - `AfterMission` activation is then recomputed from restored completion,
///   so a completed prerequisite's successor is Active after resume.
pub fn reconcile_missions(
    defs: &[Mission],
    saved: &[MissionSave],
) -> (Vec<MissionRun>, Vec<String>) {
    let mut report = Vec::new();
    let mut runs: Vec<MissionRun> = defs.iter().cloned().map(MissionRun::new).collect();
    for row in saved {
        match runs.iter_mut().find(|r| r.def.id == row.id) {
            Some(run) => {
                // The lifecycle state always applies (a Completed mission
                // must stay Completed — its effects were already issued);
                // the latch tree applies only while it still matches the
                // re-resolved objective's shape.
                run.state = row.state;
                if row.nodes.matches(&run.def.objective) {
                    run.nodes = row.nodes.clone();
                } else {
                    report.push(format!(
                        "mission `{}` objective changed since the save — progress reset",
                        row.id
                    ));
                }
            }
            None => report.push(format!(
                "mission `{}` is no longer in the scenario — saved state dropped",
                row.id
            )),
        }
    }
    // Recompute AfterMission activation from restored completion.
    let completed: Vec<String> = runs
        .iter()
        .filter(|r| r.state == MissionState::Completed)
        .map(|r| r.def.id.clone())
        .collect();
    for run in &mut runs {
        if run.state == MissionState::Pending {
            if let Offer::AfterMission(dep) = &run.def.offer {
                if completed.iter().any(|c| c == dep) {
                    run.state = MissionState::Active;
                }
            }
        }
    }
    (runs, report)
}

/// The structural arm for [`Command::SpawnScenario`] (the `SetGear` pattern):
/// consumes the staged payload and spawns the placement's regime. No stage ⇒
/// no-op (logged); an empty-lattice payload ⇒ no spawn (logged).
///
/// **Pad** inserts the [`ScenarioFlight`] one-craft chain. **Orbit** (WI 739,
/// the dive) configures the app's single on-rails craft entity instead: the
/// entry orbit, a real gear state, the diving description + thermal state,
/// and the entry-interface resource — the existing sim plugins
/// ([`crate::handoff::HandoffPlugin`], the [`EntryInterface`] trigger,
/// [`crate::medium::DescentPlugin`]) then run the rails → wake → descent
/// chain; the director configures, it does not step.
///
/// The director's initial state is issued as **ordinary commands**: SAS
/// hold-attitude on a Pad spawn (a fixed engine below the CoM is
/// pendulum-unstable; the starter carries a Tier-0 command core exactly so
/// its first flight flies straight — a craft without one simply ignores the
/// command, the tier gate's honest behaviour), and the rails-coast time-warp
/// on an Orbit spawn (the entry trigger's warp filter drops it back to 1×).
#[allow(clippy::type_complexity)]
fn apply_spawn_scenario(
    mut messages: ParamSet<(MessageReader<Command>, MessageWriter<Command>)>,
    mut pending: ResMut<PendingSpawn>,
    mut commands: Commands,
    mut rails: Query<(
        Entity,
        &mut crate::sim::Craft,
        &mut crate::handoff::GearState,
    )>,
) {
    let triggered = messages
        .p0()
        .read()
        .any(|cmd| matches!(cmd, Command::SpawnScenario));
    if !triggered {
        return;
    }
    let Some(spawn) = pending.0.take() else {
        bevy_log::warn!("SpawnScenario with no staged payload — no-op");
        return;
    };
    // A saved-state resume is honest only for the Pad flight family (WI 553);
    // if the recorded scenario's placement drifted to another regime, the
    // spawn proceeds fresh and says so.
    if spawn.resume.is_some() && !matches!(spawn.placement, StartPlacement::Pad) {
        bevy_log::warn!(
            "resume: scenario `{}` placement is no longer Pad — saved state ignored, spawning fresh",
            spawn.id
        );
    }
    match spawn.placement {
        StartPlacement::Pad => {
            let resumed = spawn.resume.is_some();
            match instantiate(&spawn) {
                Some(flight) => {
                    bevy_log::info!(
                        "scenario `{}` spawned: {} on the pad{}",
                        flight.id,
                        flight.name,
                        if resumed { " (resumed from save)" } else { "" }
                    );
                    commands.insert_resource(flight);
                    if !resumed {
                        // The restored craft carries its own SAS state; only a
                        // fresh spawn gets the director's hold-attitude nudge.
                        messages
                            .p1()
                            .write(Command::SetSas(crate::command::SasMode::Hold));
                    }
                }
                None => bevy_log::warn!("scenario spawn: blueprint has no mass — nothing spawned"),
            }
        }
        StartPlacement::Orbit {
            altitude,
            speed,
            interface,
        } => {
            let Some(mp) = spawn.craft.mass_properties() else {
                bevy_log::warn!("scenario spawn: blueprint has no mass — nothing spawned");
                return;
            };
            let Ok((entity, mut craft, mut gear)) = rails.single_mut() else {
                bevy_log::warn!("orbit-entry spawn: no on-rails craft entity — nothing spawned");
                return;
            };
            // The entry orbit: start at the +Y high point with +X tangential
            // velocity (the dive scene's flat-ground render convention).
            let r0 = spawn.surface_radius + altitude;
            let Some(orbit) = crate::orbit::Orbit::from_state(
                spawn.mu,
                glam::DVec2::new(0.0, r0),
                glam::DVec2::new(speed, 0.0),
                0.0,
            ) else {
                bevy_log::warn!("orbit-entry spawn: unbound start state — nothing spawned");
                return;
            };
            craft.orbit = orbit;
            *gear = crate::handoff::GearState::new(mp.mass, mp.inertia);
            let descent = crate::medium::DescentParams {
                medium: spawn.medium,
                mu: spawn.mu,
                surface_radius: spawn.surface_radius,
                drag_area: max_cross_section(&spawn.craft),
                drag_coefficient: 1.0,
                slam_coefficient: crate::medium::DEFAULT_SLAM_COEFFICIENT,
            };
            // SCAFFOLD: forward axis +Z and drag coefficient 1.0 are
            // conventions the blueprint/catalog should declare.
            let glide =
                crate::medium::GlideParams::for_craft(descent, &spawn.craft, crate::voxel::Axis::Z);
            let thermal = crate::medium::CraftThermal::new(
                &spawn.craft,
                ORBIT_AMBIENT_K,
                ORBIT_AMBIENT_K,
                crate::medium::DIVE_HEAT_SCALE,
            );
            commands.entity(entity).insert((
                crate::medium::DivingCraft::new(spawn.craft.clone(), mp.center_of_mass, glide),
                thermal,
            ));
            commands.insert_resource(crate::medium::EntryInterface {
                surface_radius: spawn.surface_radius,
                altitude: interface,
            });
            bevy_log::info!(
                "scenario `{}` spawned: {} on rails at {altitude} m, entry interface {interface} m",
                spawn.id,
                spawn.name
            );
            messages.p1().write(Command::SetWarp(RAILS_COAST_WARP));
        }
        StartPlacement::Afloat => {
            // The harbor regime (WI 739): assemble at real material mass and
            // spawn the floating chain the shared DescentPlugin steps —
            // synthesized drive/rudder/ballast until the device palette
            // (WI 715), interior-flood physics alongside.
            let Some((body, dc)) =
                crate::afloat::assemble_float(&spawn.craft, spawn.mu, spawn.surface_radius)
            else {
                bevy_log::warn!("scenario spawn: blueprint has no mass — nothing spawned");
                return;
            };
            let marine = crate::afloat::synth_marine(&spawn.craft);
            let ballast = crate::afloat::synth_ballast(&spawn.craft, spawn.surface_radius);
            let rudder = crate::afloat::synth_rudder(&spawn.craft);
            let flood = crate::afloat::FloodComps::for_craft(&spawn.craft);
            let mut vessel = commands.spawn((
                body,
                dc,
                marine,
                rudder,
                flood,
                crate::afloat::ScenarioVessel,
            ));
            if let Some(b) = ballast {
                vessel.insert(b);
            }
            bevy_log::info!(
                "scenario `{}` spawned: {} afloat at the origin",
                spawn.id,
                spawn.name
            );
        }
    }
}

/// Advances every vessel's interior flooding (WI 739, the physics half of
/// the old harbor flood step): breached compartments take on water and the
/// hull's enclosed-buoyancy set shrinks, so the shared descent step feels
/// the lost buoyancy. Render (occluders, rising water) stays scene-side.
fn step_vessel_flooding(
    time: Res<Time>,
    mut vessels: Query<(
        &crate::active::ActiveBody,
        &mut crate::medium::DivingCraft,
        &mut crate::afloat::FloodComps,
    )>,
) {
    let dt = time.delta_secs_f64();
    for (body, mut dc, mut comps) in &mut vessels {
        crate::afloat::step_flooding(&mut comps, body, &mut dc, dt);
    }
}

/// Routes flight commands (throttle, attitude, SAS, autopilot, tier) from the
/// message envelope into the spawned craft's tier-gated applicator — so the
/// scenario craft is flown by ordinary [`Command`]s from any source (keyboard,
/// bus/MCP, a future mission effect) through one path.
fn apply_flight_commands(
    mut reader: MessageReader<Command>,
    flight: Option<ResMut<ScenarioFlight>>,
) {
    let Some(mut flight) = flight else { return };
    for cmd in reader.read() {
        let orientation = flight.body.orientation;
        flight.craft.apply_command(cmd, orientation);
    }
}

/// Advances the spawned flight with fixed sub-steps, honouring pause + the
/// WI 643 step budget and the command-driven [`SimClock::warp`].
fn step_scenario_flight(
    time: Res<Time>,
    mut clock: ResMut<SimClock>,
    flight: Option<ResMut<ScenarioFlight>>,
) {
    let Some(mut flight) = flight else { return };
    // A terminal session (Recovery) freezes the flight — the migrated play/
    // autopilot behaviour (WI 739).
    if flight.session.is_terminal() {
        return;
    }
    let dt = if !clock.paused {
        time.delta_secs_f64()
    } else if clock.step_budget > 0.0 {
        let chunk = clock.step_budget.min(STEP_CHUNK_SECONDS);
        clock.step_budget -= chunk;
        chunk
    } else {
        return;
    };
    flight.accumulator += dt * clock.warp;
    let mut n = 0;
    while flight.accumulator >= SUBSTEP_DT && n < MAX_SUBSTEPS && !flight.session.is_terminal() {
        let v0 = flight.body.velocity;
        let r0 = flight.body.position.length();
        let up0 = if r0 > 0.0 {
            flight.body.position / r0
        } else {
            DVec3::Y
        };
        let mu = flight.params.mu;
        let ScenarioFlight {
            body,
            craft,
            params,
            pad,
            ..
        } = &mut *flight;
        // `SimClock.time` is NOT advanced here — the orbit plugin's
        // `advance_clock` owns it (advancing it from two places would
        // double-count sim time in the composed app).
        flight_step(body, craft, params, pad, SUBSTEP_DT);

        // Felt acceleration (what an accelerometer reads) and the session
        // phase, from simulation state (WI 739 — the play/autopilot wiring).
        let gravity_accel = -mu / (r0 * r0) * up0;
        let felt = (flight.body.velocity - v0) / SUBSTEP_DT - gravity_accel;
        flight.g_force = felt.length() / G0;
        let altitude = flight.pad.altitude(&flight.body);
        let vertical_speed = flight.body.velocity.dot(up0);
        let speed = flight.body.velocity.length();
        let released = flight.pad.released;
        flight
            .session
            .update(released, altitude, vertical_speed, speed);

        flight.accumulator -= SUBSTEP_DT;
        flight.elapsed += SUBSTEP_DT;
        n += 1;
    }
}

/// The mission evaluator (WI 551): at a bounded flight-time cadence, builds
/// the bus-shaped snapshot (the same construction the publisher uses) and
/// polls every Active mission's objective tree. Node satisfaction latches
/// (monotone — warp-coarse polling is defined semantics, not a race). On
/// completion the mission's effects issue **once**: `Command` effects as
/// ordinary envelope messages (validated by the executor/tier gates exactly
/// like player commands — fire-and-forget, a rejection does not un-complete),
/// `Lore` effects onto the scenario state (telemetry + HUD). Completion
/// activates any Pending mission whose `AfterMission` offer names it (the
/// linear campaign primitive). No new warp-drop triggers; paused flights
/// accrue no flight time, so no polls.
fn evaluate_missions(
    clock: Res<SimClock>,
    flight: Option<ResMut<ScenarioFlight>>,
    mut commands: MessageWriter<Command>,
) {
    let Some(mut flight) = flight else { return };
    if flight.missions.is_empty() || flight.elapsed - flight.last_poll < MISSION_POLL_SECONDS {
        return;
    }
    flight.last_poll = flight.elapsed;

    // The snapshot the leaves query — the wire shape, not sim internals.
    let snap = crate::telemetry::Telemetry::capture(&clock, None, flight.params.mu, None)
        .with_scenario(flight.telemetry());

    let mut completed: Vec<String> = Vec::new();
    let mut beats: Vec<String> = Vec::new();
    for run in flight.missions.iter_mut() {
        if run.state != MissionState::Active {
            continue;
        }
        if run.nodes.poll(&run.def.objective, &snap) {
            run.state = MissionState::Completed;
            bevy_log::info!("mission `{}` complete: {}", run.def.id, run.def.name);
            for effect in &run.def.effects {
                match effect {
                    Effect::Lore(text) => beats.push(text.clone()),
                    Effect::Command(cmd) => {
                        commands.write(*cmd);
                    }
                }
            }
            completed.push(run.def.id.clone());
        }
    }
    if let Some(beat) = beats.pop() {
        flight.lore = Some(beat);
    }
    // Offer successors of anything that just completed.
    for done in &completed {
        for run in flight.missions.iter_mut() {
            if run.state == MissionState::Pending
                && matches!(&run.def.offer, Offer::AfterMission(after) if after == done)
            {
                run.state = MissionState::Active;
                bevy_log::info!("mission `{}` offered: {}", run.def.id, run.def.name);
            }
        }
    }
}

/// The scenario director: registers the command message (idempotent with
/// [`crate::command::FlightControlPlugin`]), the pending-spawn stage, the
/// structural spawn arm, and the flight stepper. Headless — composes into the
/// windowed app and into a test [`App`] identically.
pub struct DirectorPlugin;

impl Plugin for DirectorPlugin {
    fn build(&self, app: &mut App) {
        app.add_message::<Command>()
            .init_resource::<PendingSpawn>()
            .add_systems(
                Update,
                (
                    apply_spawn_scenario,
                    apply_flight_commands,
                    apply_contact_impacts,
                    step_scenario_flight,
                    step_vessel_flooding,
                    evaluate_missions,
                )
                    .chain()
                    .in_set(crate::sim::SimSystems::Director),
            );
        crate::sim::order_sim_systems(app);
    }
}

/// Applies a contact verdict's outcome to the active flight (WI 1332,
/// multiplayer M4b): the adjudicated velocity change and angular impulse go
/// into the body, then the breakage stress proxy judges the contact force —
/// a fracture destroys the craft (the session ends `Recovery/Crashed`; the
/// director has no fragment handling — WI 701's line). Its own arm, like
/// `SetGear`: the command reaches the body and the session, outside
/// `apply_command`'s reach. A terminal session ignores impacts.
fn apply_contact_impacts(
    mut reader: MessageReader<Command>,
    flight: Option<ResMut<ScenarioFlight>>,
) {
    let Some(mut flight) = flight else {
        return;
    };
    for cmd in reader.read() {
        let Command::ContactImpact {
            delta_v,
            angular_impulse,
            contact_force,
        } = cmd
        else {
            continue;
        };
        if flight.session.is_terminal() {
            continue;
        }
        flight.body.velocity += *delta_v;
        flight.body.angular_momentum += *angular_impulse;
        let destroyed =
            crate::breakage::fracture_on_impact(&flight.craft.voxels, &flight.body, *contact_force)
                .is_some();
        if destroyed {
            flight.session.destroy();
            bevy_log::warn!(
                "contact impact destroyed the craft (|F| = {:.0} N)",
                contact_force.length()
            );
        } else {
            bevy_log::info!(
                "contact impact applied: Δv {:.2} m/s, |F| = {:.0} N — holds",
                delta_v.length(),
                contact_force.length()
            );
        }
    }
}

#[cfg(test)]
mod tests;
