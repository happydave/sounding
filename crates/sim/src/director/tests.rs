use super::*;
use crate::control::{BatterySpec, ControlComputer};
use crate::voxel::{Device, Material, Voxel};
use bevy_ecs::query::Without;
use bevy_ecs::resource::IsResource;
use glam::IVec3;

/// The starter blueprint (also the shipped `content/blueprints` artifact):
/// a light 0.35 m-cell build — one composite cell, crewed control point,
/// Tier-0 computer, battery, engine, tank — sized so the shipped small
/// engine (3200 × 0.85 × 0.9 m/s × 1.5 kg/s ≈ 3.7 kN) out-thrusts its
/// ~310 kg all-up weight (with the 100 kg starter tank): it rests, then
/// lifts off at full throttle. (The 50-unit battery was sized small when
/// charge still counted toward wet mass; since WI 810 charge is massless
/// and the size is a content choice, not a physics mitigation.)
fn blueprint() -> VoxelCraft {
    let mut craft = VoxelCraft::new(0.35);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::COMPOSITE,
    });
    craft
        .devices
        .push(Device::control_point(IVec3::new(0, 2, 0), 40.0, true));
    craft.devices.push(Device::computer(
        IVec3::new(0, 2, 0),
        5.0,
        ControlComputer::command_core(0.5),
    ));
    craft.devices.push(Device::battery(
        IVec3::new(0, 1, 0),
        10.0,
        BatterySpec::full(50.0),
    ));
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 30.0, DeviceKind::Engine));
    craft.devices.push(Device::structural(
        IVec3::new(0, 1, 0),
        5.0,
        DeviceKind::Tank,
    ));
    craft
}

fn spawn_payload() -> ScenarioSpawn {
    ScenarioSpawn {
        id: "s".into(),
        name: "S".into(),
        craft: blueprint(),
        engine: Some((2448.0, 2.0)),
        tank_capacity: Some(100.0),
        mu: crate::sim::CentralBody::EARTHLIKE.mu,
        surface_radius: crate::sim::CentralBody::EARTHLIKE.radius,
        medium: FluidMedium::EARTHLIKE,
        placement: StartPlacement::Pad,
        settings: BTreeMap::new(),
        missions: Vec::new(),
        content: ContentIdentity::default(),
        resume: None,
        bodies: Vec::new(),
    }
}

/// A payload carrying the given missions.
fn spawn_with_missions(missions: Vec<Mission>) -> ScenarioSpawn {
    ScenarioSpawn {
        missions,
        ..spawn_payload()
    }
}

fn hop(id: &str, offer: Offer, altitude: f64) -> Mission {
    Mission {
        format: 2,
        id: id.into(),
        name: format!("hop {id}"),
        offer,
        objective: crate::mission::Condition::AltitudeAbove(altitude),
        effects: vec![Effect::Lore(format!("{id} done"))],
    }
}

#[test]
fn instantiate_assembles_catalog_values_and_pad_rest() {
    let spawn = spawn_payload();
    let flight = instantiate(&spawn).unwrap();
    // Engine physics are the payload's catalog-resolved values.
    assert_eq!(flight.craft.propulsion.engines.len(), 1);
    assert_eq!(flight.craft.propulsion.engines[0].exhaust_velocity, 2448.0);
    assert_eq!(flight.craft.propulsion.engines[0].max_mass_flow, 2.0);
    // Propellant = tanks × bound capacity.
    assert_eq!(flight.craft.propulsion.graph.reservoirs[0].amount, 100.0);
    // At rest on the pad at surface radius + CoM height.
    assert!(!flight.pad.released);
    assert!(flight.body.position.y > spawn.surface_radius);
    assert_eq!(flight.body.velocity, DVec3::ZERO);
}

#[test]
fn empty_lattice_does_not_instantiate() {
    let mut spawn = spawn_payload();
    spawn.craft = VoxelCraft::new(1.0);
    assert!(instantiate(&spawn).is_none());
}

/// Regenerates the shipped starter blueprint. Run explicitly when the
/// fixture craft changes:
/// `cargo test -p sounding_sim --lib write_first_flight_blueprint -- --ignored`
#[test]
#[ignore = "writes the shipped content/blueprints/first-flight.json artifact"]
fn write_first_flight_blueprint() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content/blueprints");
    let path = crate::library::save_blueprint(&dir, "First Flight", &blueprint()).unwrap();
    assert!(path.ends_with("first-flight.json"));
}

/// The flight-family blueprint (WI 739): the play/launch/autopilot
/// scenes' 1 m-cell composite stack — crewed control point, Tier-2
/// tuning computer, battery — plus Engine/Tank devices so the director's
/// catalog-bound assembly supplies the propulsion (the scenes hardcoded
/// it). With the core pack's medium engine/tank records the all-up mass
/// gives the scenes' TWR ≈ 1.6.
fn sounding_rocket_blueprint() -> VoxelCraft {
    let mut craft = VoxelCraft::new(1.0);
    for y in 0..5 {
        craft.voxels.push(Voxel {
            cell: IVec3::new(0, y, 0),
            material: Material::COMPOSITE,
        });
    }
    craft
        .devices
        .push(Device::control_point(IVec3::new(0, 0, 0), 120.0, true));
    craft.devices.push(Device::computer(
        IVec3::new(0, 2, 0),
        40.0,
        ControlComputer::tuning_computer(0.4),
    ));
    craft.devices.push(Device::battery(
        IVec3::new(0, 3, 0),
        60.0,
        BatterySpec::full(120.0),
    ));
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 150.0, DeviceKind::Engine));
    craft.devices.push(Device::structural(
        IVec3::new(0, 1, 0),
        50.0,
        DeviceKind::Tank,
    ));
    craft
}

/// The dive-capsule blueprint (WI 739): the dive scene's slender re-entry
/// body along +Z — a 3×3×4 composite hull with an ablative heat-shield
/// nose tip at the windward front (positive static margin → it
/// weathervanes into the airflow). No devices — a passive capsule.
fn dive_capsule_blueprint() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for z in 0..4 {
        for x in 0..3 {
            for y in 0..3 {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    c.voxels.push(Voxel {
        cell: IVec3::new(1, 1, 4),
        material: Material::ABLATOR,
    });
    c
}

/// Regenerates the shipped dive-capsule blueprint (WI 739):
/// `cargo test -p sounding_sim --lib write_dive_capsule_blueprint -- --ignored`
#[test]
#[ignore = "writes the shipped content/blueprints/dive-capsule.json artifact"]
fn write_dive_capsule_blueprint() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content/blueprints");
    let path =
        crate::library::save_blueprint(&dir, "Dive Capsule", &dive_capsule_blueprint()).unwrap();
    assert!(path.ends_with("dive-capsule.json"));
}

/// Regenerates the shipped flight-family blueprint (WI 739):
/// `cargo test -p sounding_sim --lib write_sounding_rocket_blueprint -- --ignored`
#[test]
#[ignore = "writes the shipped content/blueprints/sounding-rocket.json artifact"]
fn write_sounding_rocket_blueprint() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content/blueprints");
    let path =
        crate::library::save_blueprint(&dir, "Sounding Rocket", &sounding_rocket_blueprint())
            .unwrap();
    assert!(path.ends_with("sounding-rocket.json"));
}

/// The shipped fixture, end to end: content/scenarios/first-flight.ron
/// composes the three Slice 0 example documents + the starter blueprint,
/// and the assembled engine carries the provenance-honest value
/// 3200 (pack, physical) × 0.85 (setting) × 0.9 (scenario override).
#[test]
fn shipped_first_flight_scenario_composes_end_to_end() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let roots = crate::scenario::ScenarioRoots {
        content: root.join("content"),
        saves: root.join("saves"),
    };
    let s =
        crate::scenario::load_scenario(&root.join("content/scenarios/first-flight.ron"), &roots)
            .unwrap();
    assert_eq!(s.name, "First Flight");
    let spawn = ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.engine, Some((3200.0 * 0.85 * 0.9, 1.5)));
    assert_eq!(spawn.tank_capacity, Some(100.0));
    // The composed settings ride the payload for telemetry, rationale included.
    assert!(spawn.settings.contains_key("engine_efficiency"));
    let flight = instantiate(&spawn).unwrap();
    assert_eq!(
        flight.craft.propulsion.engines[0].exhaust_velocity,
        3200.0 * 0.85 * 0.9
    );
    assert_eq!(
        flight.craft.propulsion.graph.reservoirs[0].amount, 100.0,
        "one shipped tank × bound capacity"
    );
    assert!(!flight.pad.released, "starts at rest on the pad");
    // The shipped mission rides the payload and starts Active (WI 551).
    assert_eq!(spawn.missions.len(), 1);
    assert_eq!(spawn.missions[0].id, "first-hop");
    assert_eq!(flight.missions[0].state, MissionState::Active);
}

/// WI 1332 (M4b): a contact verdict's outcome is command-routed into the
/// flight body, and the breakage stress proxy decides survival — a gentle
/// load holds, a crushing one ends the session `Recovery/Crashed`.
#[test]
fn contact_impact_is_command_routed_and_judged_by_the_stress_proxy() {
    let mut app = App::new();
    app.add_plugins(bevy_time::TimePlugin);
    app.init_resource::<SimClock>();
    app.add_plugins(crate::command::FlightControlPlugin);
    app.add_plugins(DirectorPlugin);
    // A two-cell column: the stress proxy needs a bond to cut (a single
    // node can never be severed).
    let mut payload = spawn_payload();
    payload.craft.voxels.push(crate::voxel::Voxel {
        cell: IVec3::new(0, 1, 0),
        material: crate::voxel::Material::COMPOSITE,
    });
    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(payload);
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    app.world_mut().write_message(Command::SetPaused(true));
    app.update();
    let v0 = app.world().resource::<ScenarioFlight>().body.velocity;

    // A gentle impact: the velocity change lands; the craft holds.
    let delta_v = DVec3::new(0.3, 0.5, 0.0);
    app.world_mut().write_message(Command::ContactImpact {
        delta_v,
        angular_impulse: DVec3::ZERO,
        contact_force: DVec3::new(0.0, 10.0, 0.0),
    });
    app.update();
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert!(
            (flight.body.velocity - (v0 + delta_v)).length() < 1e-9,
            "Δv applied: {} vs {}",
            flight.body.velocity,
            v0 + delta_v
        );
        assert!(!flight.session.is_terminal(), "a gentle load holds");
    }

    // A crushing impact: the stress proxy fractures the craft — destroyed.
    app.world_mut().write_message(Command::ContactImpact {
        delta_v: DVec3::ZERO,
        angular_impulse: DVec3::ZERO,
        contact_force: DVec3::new(0.0, 1.0e12, 0.0),
    });
    app.update();
    let flight = app.world().resource::<ScenarioFlight>();
    assert!(flight.session.is_terminal(), "destroyed ⇒ terminal");
    assert_eq!(flight.session.outcome, crate::session::Outcome::Crashed);

    // Terminal sessions ignore further impacts (no double-apply).
    let v_end = flight.body.velocity;
    app.world_mut().write_message(Command::ContactImpact {
        delta_v: DVec3::new(100.0, 0.0, 0.0),
        angular_impulse: DVec3::ZERO,
        contact_force: DVec3::ZERO,
    });
    app.update();
    assert_eq!(
        app.world().resource::<ScenarioFlight>().body.velocity,
        v_end
    );
}

/// Advances the paused app by `seconds` of sim time through the WI 643
/// step budget — deterministic, wall-clock-free test time.
fn step_sim(app: &mut App, seconds: f64) {
    app.world_mut().write_message(Command::Step { seconds });
    // Budget is consumed in bounded chunks, one per update.
    let updates = (seconds / STEP_CHUNK_SECONDS).ceil() as usize + 2;
    for _ in 0..updates {
        app.update();
    }
}

#[test]
fn spawn_is_command_driven_then_flies_on_commands() {
    let mut app = App::new();
    app.add_plugins(bevy_time::TimePlugin);
    app.init_resource::<SimClock>();
    // The real executor applies SetPaused/Step; the director applies the
    // spawn and routes flight commands — all through one envelope.
    app.add_plugins(crate::command::FlightControlPlugin);
    app.add_plugins(DirectorPlugin);

    // Nothing staged: the command is a no-op, not a panic.
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    assert!(app.world().get_resource::<ScenarioFlight>().is_none());

    // Stage + trigger: the director spawns the chain.
    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(spawn_payload());
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    let rest_y = {
        let flight = app.world().resource::<ScenarioFlight>();
        assert_eq!(flight.id, "s");
        assert!(!flight.pad.released);
        flight.body.position.y
    };

    // Freeze the clock and drive time by command: at zero throttle the
    // pad holds the craft at exact rest.
    app.world_mut().write_message(Command::SetPaused(true));
    app.update();
    step_sim(&mut app, 1.0);
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert!(!flight.pad.released);
        assert!((flight.body.position.y - rest_y).abs() < 1e-9, "held");
    }

    // Full throttle by ordinary command: the engine out-thrusts the
    // weight, the pad releases, and the craft climbs.
    app.world_mut().write_message(Command::SetThrottle(1.0));
    app.update();
    step_sim(&mut app, 4.0);
    let flight = app.world().resource::<ScenarioFlight>();
    assert!(flight.pad.released, "thrust > weight releases the pad");
    assert!(flight.body.position.is_finite());
    assert!(
        flight.body.position.y > rest_y + 1.0,
        "climbing: {} vs rest {}",
        flight.body.position.y,
        rest_y
    );
    assert!(flight.body.velocity.y > 0.0, "ascending");
    // The spawn-time SAS hold keeps the unguided ascent upright (the
    // starter's command core doing its job).
    assert!(
        (flight.body.orientation * glam::DVec3::Y).y > 0.99,
        "upright under SAS hold"
    );
    // Propellant drew from the catalog-bound tank over the burn.
    assert!(flight.craft.propulsion.graph.reservoirs[0].amount < 100.0);
}

/// Builds the standard headless app: executor + director + a spawned
/// payload, paused, ready to be driven by `Command::Step`.
fn mission_app(missions: Vec<Mission>) -> App {
    let mut app = App::new();
    app.add_plugins(bevy_time::TimePlugin);
    app.init_resource::<SimClock>();
    app.add_plugins(crate::command::FlightControlPlugin);
    app.add_plugins(DirectorPlugin);
    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(spawn_with_missions(missions));
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    app.world_mut().write_message(Command::SetPaused(true));
    app.update();
    app
}

#[test]
fn first_hop_completes_end_to_end_with_lore() {
    let mut app = mission_app(vec![hop("hop", Offer::Immediate, 100.0)]);
    // At rest: Active, zero progress, no lore.
    step_sim(&mut app, 1.0);
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert_eq!(flight.missions[0].state, MissionState::Active);
        let block = flight.telemetry();
        assert_eq!(block.missions[0].progress, 0.0);
        assert_eq!(block.lore, None);
        assert!(!block.airborne);
    }
    // Full throttle: the climb passes 100 m; the mission completes and
    // the lore beat surfaces on the (bus-shaped) scenario block.
    app.world_mut().write_message(Command::SetThrottle(1.0));
    app.update();
    step_sim(&mut app, 4.0);
    step_sim(&mut app, 4.0);
    let flight = app.world().resource::<ScenarioFlight>();
    assert_eq!(flight.missions[0].state, MissionState::Completed);
    let block = flight.telemetry();
    assert_eq!(block.missions[0].progress, 1.0);
    assert_eq!(block.lore.as_deref(), Some("hop done"));
    assert!(block.altitude > 100.0);
}

#[test]
fn completion_latches_and_after_mission_chains() {
    // Mission 2 offers after mission 1; both are one-leaf altitude hops.
    let mut app = mission_app(vec![
        hop("one", Offer::Immediate, 50.0),
        hop("two", Offer::AfterMission("one".into()), 120.0),
    ]);
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert_eq!(flight.missions[0].state, MissionState::Active);
        assert_eq!(flight.missions[1].state, MissionState::Pending, "gated");
    }
    app.world_mut().write_message(Command::SetThrottle(1.0));
    app.update();
    step_sim(&mut app, 4.0);
    step_sim(&mut app, 4.0);
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert_eq!(flight.missions[0].state, MissionState::Completed);
        assert_eq!(
            flight.missions[1].state,
            MissionState::Completed,
            "offered on one's completion, then completed by the same climb"
        );
    }
    // Latching: cut throttle, fall back — completed missions stay completed.
    app.world_mut().write_message(Command::SetThrottle(0.0));
    app.update();
    step_sim(&mut app, 4.0);
    let flight = app.world().resource::<ScenarioFlight>();
    assert_eq!(flight.missions[0].state, MissionState::Completed);
    assert_eq!(flight.missions[1].state, MissionState::Completed);
}

/// WI 1203 (multiplayer M2): the sync-forward jump re-seeds elapsed and
/// the mission poll cursor (no burst poll — the resume precedent),
/// refuses backward, and leaves mission latch state untouched.
#[test]
fn sync_forward_reseeds_elapsed_without_burst_poll() {
    let mut app = mission_app(vec![]);
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    step_sim(&mut app, 1.0);
    let mut flight = app.world_mut().resource_mut::<ScenarioFlight>();
    let before = flight.elapsed;
    assert!(before > 0.5);
    // Backward / equal: refused, nothing moves.
    assert_eq!(flight.sync_forward(before - 0.5), None);
    assert_eq!(flight.sync_forward(before), None);
    assert_eq!(flight.elapsed, before);
    // Forward: both fields re-seed; the delta is exact.
    let delta = flight.sync_forward(5000.0).expect("forward jump");
    assert!((delta - (5000.0 - before)).abs() < 1e-9);
    assert_eq!(flight.elapsed, 5000.0);
    assert_eq!(flight.last_poll, 5000.0, "poll cursor re-seeded — no burst");
    // The scene keeps stepping sanely from the jumped time.
    step_sim(&mut app, 0.5);
    let flight = app.world().resource::<ScenarioFlight>();
    assert!(flight.elapsed > 5000.0 && flight.elapsed < 5001.5);
}

/// WI 739 Stage 1: the shipped launch scenario end to end — the craft
/// rests on the pad with no player input, the liftoff mission's
/// `ElapsedAbove` objective completes at ~2 s of flight time, its effect
/// throttles the engine through the envelope, and the rocket lifts off:
/// the session tracks Launch → Flight and the telemetry block carries
/// elapsed time, session, and G-force.
#[test]
fn shipped_launch_scenario_lifts_off_by_mission_effect() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let roots = crate::scenario::ScenarioRoots {
        content: root.join("content"),
        saves: root.join("saves"),
    };
    let s =
        crate::scenario::load_scenario(&root.join("content/scenarios/launch.ron"), &roots).unwrap();
    let spawn = ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.engine, Some((3000.0, 70.0)), "physical, unscaled");
    assert_eq!(spawn.tank_capacity, Some(5000.0));

    let mut app = mission_app(spawn.missions.clone());
    // Re-stage with the real payload (mission_app staged the test one).
    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(spawn);
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    {
        let flight = app.world().resource::<ScenarioFlight>();
        assert!(!flight.pad.released);
        assert_eq!(flight.session.phase, crate::session::Phase::Launch);
    }
    // No input at all: one second in, still held (the mission waits).
    step_sim(&mut app, 1.0);
    assert!(!app.world().resource::<ScenarioFlight>().pad.released);
    // Past the 2 s hold the effect throttles up; TWR ≈ 1.6 releases the
    // pad and the rocket climbs.
    step_sim(&mut app, 4.0);
    let flight = app.world().resource::<ScenarioFlight>();
    assert_eq!(flight.missions[0].state, MissionState::Completed);
    assert!(flight.pad.released, "mission effect throttled it up");
    assert!(flight.body.velocity.y > 0.0, "ascending");
    assert_eq!(flight.session.phase, crate::session::Phase::Flight);
    let block = flight.telemetry();
    assert!(block.elapsed > 4.0);
    assert_eq!(
        block.session.map(|s| s.phase),
        Some(crate::session::Phase::Flight)
    );
    assert!(block.g_force > 0.0);
}

/// WI 739 Stage 2: the shipped dive scenario loads (empty pack list, no
/// bindings — a passive capsule) and its orbit-entry payload spawn
/// configures the on-rails craft entity; the existing sim plugins then
/// run the chain: rails coast under the spawn-issued warp, auto-wake at
/// the entry interface (warp filter back to 1×), finite active descent.
#[test]
fn shipped_dive_scenario_spawns_rails_and_wakes_at_the_interface() {
    use crate::handoff::{GearState, HandoffPlugin};
    use crate::medium::{DescentPlugin, DiveTriggerPlugin, EntryInterface};
    use crate::sim::{CentralBody, Craft, OrbitPlugin};
    use bevy_time::Time;
    use std::time::Duration;

    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let roots = crate::scenario::ScenarioRoots {
        content: root.join("content"),
        saves: root.join("saves"),
    };
    let s =
        crate::scenario::load_scenario(&root.join("content/scenarios/dive.ron"), &roots).unwrap();
    assert!(s.bindings.is_empty(), "a passive capsule needs no bindings");
    let spawn = ScenarioSpawn::from_scenario(&s);
    assert_eq!(
        spawn.placement,
        StartPlacement::Orbit {
            altitude: 120_000.0,
            speed: 7_000.0,
            interface: 100_000.0,
        }
    );

    let body = CentralBody::EARTHLIKE;
    // Any parking orbit — the spawn arm replaces it with the entry orbit.
    let parking = crate::orbit::Orbit::from_state(
        body.mu,
        glam::DVec2::new(body.radius + 500_000.0, 0.0),
        glam::DVec2::new(0.0, (body.mu / (body.radius + 500_000.0)).sqrt()),
        0.0,
    )
    .unwrap();
    let mut app = App::new();
    app.insert_resource(Time::<()>::default()); // drive time manually (deterministic)
    app.insert_resource(crate::active::Gravity { mu: body.mu });
    app.add_plugins(OrbitPlugin {
        central_body: body,
        initial_orbit: parking,
    });
    app.add_plugins(crate::command::FlightControlPlugin);
    app.add_plugins(HandoffPlugin);
    app.add_plugins(DiveTriggerPlugin {
        // Placeholder config — the spawn arm overwrites it from the payload.
        interface: EntryInterface {
            surface_radius: body.radius,
            altitude: 1.0,
        },
    });
    app.add_plugins(DescentPlugin {
        substep_dt: 0.004,
        max_substeps: 250,
    });
    app.add_plugins(DirectorPlugin);

    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(spawn);
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    // The spawn arm configured the interface from the document and issued
    // the rails-coast warp through the envelope.
    assert_eq!(app.world().resource::<EntryInterface>().altitude, 100_000.0);
    {
        let mut q = app.world_mut().query::<&Craft>();
        let orbit = q.single(app.world()).unwrap().orbit;
        assert!(
            orbit.periapsis_radius() < body.radius,
            "an entry trajectory: periapsis inside the atmosphere"
        );
    }
    app.update();
    assert_eq!(app.world().resource::<SimClock>().warp, RAILS_COAST_WARP);

    // Coast to the interface and wake; then descend actively and finitely.
    let mut transitioned = false;
    for _ in 0..2_000 {
        app.world_mut()
            .resource_mut::<Time<()>>()
            .advance_by(Duration::from_secs_f64(0.5));
        app.update();
        let mut q = app
            .world_mut()
            .query_filtered::<Option<&crate::active::ActiveBody>, Without<IsResource>>();
        if let Some(active) = q.single(app.world()).unwrap() {
            transitioned = true;
            assert!(
                active.position.is_finite() && active.velocity.is_finite(),
                "active descent state must stay finite"
            );
            let altitude = active.position.length() - body.radius;
            assert!(altitude < 100_500.0, "woke at/below the interface");
            if altitude < 80_000.0 {
                break; // well into active descent — the chain runs
            }
        }
    }
    assert!(
        transitioned,
        "rails must hand off to active at the interface"
    );
    // The entry trigger's warp filter dropped the coast warp.
    assert_eq!(app.world().resource::<SimClock>().warp, 1.0);
    // The gear state carries the blueprint's real mass.
    let mp = dive_capsule_blueprint().mass_properties().unwrap();
    let mut q = app.world_mut().query::<&GearState>();
    assert_eq!(q.single(app.world()).unwrap().mass, mp.mass);
}

/// WI 739 Stage 3: the shipped harbor scenario loads and its afloat
/// payload spawns the floating chain — the seed panel pontoon settles on
/// the water (finite, near the waterline, righting from its starting
/// list) on the shared descent step, with the synthesized drive/rudder/
/// ballast and the flood physics aboard.
#[test]
fn shipped_harbor_scenario_spawns_afloat_and_settles() {
    use crate::afloat::{FloodComps, ScenarioVessel};
    use crate::medium::{DescentPlugin, DivingCraft};
    use bevy_time::Time;
    use std::time::Duration;

    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let roots = crate::scenario::ScenarioRoots {
        content: root.join("content"),
        saves: root.join("saves"),
    };
    let s =
        crate::scenario::load_scenario(&root.join("content/scenarios/harbor.ron"), &roots).unwrap();
    let spawn = ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.placement, StartPlacement::Afloat);

    let mut app = App::new();
    app.insert_resource(Time::<()>::default()); // drive time manually
    app.init_resource::<SimClock>();
    app.add_plugins(crate::command::FlightControlPlugin);
    app.add_plugins(DescentPlugin {
        substep_dt: 0.002,
        max_substeps: 64,
    });
    app.add_plugins(DirectorPlugin);

    app.world_mut().resource_mut::<PendingSpawn>().0 = Some(spawn);
    app.world_mut().write_message(Command::SpawnScenario);
    app.update();
    {
        let mut q = app
            .world_mut()
            .query_filtered::<(&ActiveBody, &FloodComps), With<ScenarioVessel>>();
        let (body, flood) = q.single(app.world()).unwrap();
        assert!(body.orientation.to_axis_angle().1 > 0.1, "starting list");
        assert!(
            !flood.comps.is_empty(),
            "sealed pontoon: flood physics aboard"
        );
    }

    // Let it settle for ~12 s of sim time.
    for _ in 0..240 {
        app.world_mut()
            .resource_mut::<Time<()>>()
            .advance_by(Duration::from_secs_f64(0.05));
        app.update();
    }
    let surface = crate::sim::CentralBody::EARTHLIKE.radius;
    let mut q = app
        .world_mut()
        .query_filtered::<(&ActiveBody, &DivingCraft), With<ScenarioVessel>>();
    let (body, _dc) = q.single(app.world()).unwrap();
    assert!(
        body.position.is_finite() && body.velocity.is_finite(),
        "afloat state stays finite"
    );
    let altitude = body.position.length() - surface;
    assert!(
        altitude.abs() < 3.0,
        "the panel pontoon rides near the waterline: {altitude} m"
    );
    assert!(
        body.velocity.length() < 1.0,
        "settled: {} m/s",
        body.velocity.length()
    );
    // Righted from the 0.2 rad starting list.
    let up_alignment =
        (body.orientation * glam::DVec3::Y).dot(body.position.normalize_or(glam::DVec3::Y));
    assert!(up_alignment > 0.98, "self-righted: {up_alignment}");
}

#[test]
fn command_effects_act_through_the_executor() {
    // A mission whose effect is an envelope command: on completion the
    // executor applies it exactly as a player command (warp changes).
    let mut m = hop("warpme", Offer::Immediate, 50.0);
    m.effects = vec![Effect::Command(Command::SetWarp(4.0))];
    let mut app = mission_app(vec![m]);
    assert_eq!(app.world().resource::<SimClock>().warp, 1.0);
    app.world_mut().write_message(Command::SetThrottle(1.0));
    app.update();
    step_sim(&mut app, 4.0);
    step_sim(&mut app, 4.0);
    assert_eq!(
        app.world().resource::<ScenarioFlight>().missions[0].state,
        MissionState::Completed
    );
    assert_eq!(app.world().resource::<SimClock>().warp, 4.0);
}

/// WI 891: `capture` writes the flight's per-body records; an empty list
/// stays absent from the JSON (pre-891 world saves are byte-unchanged by
/// this WI); records round-trip through the envelope; and a resume
/// carries a loaded snapshot pin through reconciliation verbatim.
#[test]
fn capture_carries_body_records_and_resume_preserves_pins() {
    use crate::world_save::SavedBodyRecord;
    // Empty records: the member is absent (the additive rule's byte test).
    let spawn = spawn_payload();
    let flight = instantiate(&spawn).unwrap();
    let json = crate::persist::SavedDocument::new(crate::persist::Payload::WorldSave(
        crate::world_save::capture(&flight, vec![]),
    ))
    .to_json()
    .unwrap();
    assert!(!json.contains("\"bodies\""), "absent member stays absent");

    // With records: capture writes them; the envelope round-trips them.
    let root = crate::body_asset::BodyAsset::earthlike();
    let mut spawn = spawn_payload();
    spawn.bodies = crate::world_save::body_records(
        std::slice::from_ref(&root),
        &std::iter::once(root.id.clone()).collect(),
    );
    let flight = instantiate(&spawn).unwrap();
    let payload = crate::world_save::capture(&flight, vec![]);
    let json = crate::persist::SavedDocument::new(crate::persist::Payload::WorldSave(payload))
        .to_json()
        .unwrap();
    let saved = match crate::persist::SavedDocument::from_json(&json)
        .unwrap()
        .payload
    {
        crate::persist::Payload::WorldSave(w) => w.scenario.unwrap(),
        _ => panic!("world scope"),
    };
    assert_eq!(saved.bodies, spawn.bodies);

    // Resume: a loaded pin (older output version) survives reconciliation
    // verbatim — a re-save must not re-stamp it with this build's version.
    let mut old = saved.clone();
    match &mut old.bodies[0] {
        SavedBodyRecord::Snapshot { output_version, .. } => *output_version = 0,
        other => panic!("root record should be a snapshot, got {other:?}"),
    }
    let resumed = instantiate(&ScenarioSpawn {
        resume: Some(old.clone()),
        ..spawn.clone()
    })
    .unwrap();
    assert_eq!(resumed.bodies, old.bodies, "pin preserved verbatim");
}

/// WI 892 (scenario A-3b): a v2 world save carrying WI 891 per-body
/// records migrates coherently — the snapshot record's embedded body gets
/// the flat→stack conversion and its digest is restored over the migrated
/// body (integrity by construction) while its recorded output_version is
/// left untouched (an old snapshot stays an old-generator pin: the WI 891
/// drift line fires, the snapshot wins); a digest-tier record is carried
/// unmodified (its stale version already routes to "expected reroll").
#[test]
fn v2_world_save_body_records_migrate_coherently() {
    use crate::world_save::{apply_body_records, SavedBodyRecord};
    let root = crate::body_asset::BodyAsset::earthlike();
    let visited = crate::bodygen::generate(42, crate::bodygen::Archetype::RockyPlanet);
    let mut spawn = spawn_payload();
    spawn.bodies = crate::world_save::body_records(
        &[root.clone(), visited.clone()],
        &std::iter::once(root.id.clone()).collect(),
    );
    let flight = instantiate(&spawn).unwrap();
    let payload = crate::world_save::capture(&flight, vec![]);
    let doc = crate::persist::SavedDocument::new(crate::persist::Payload::WorldSave(payload));

    // Regress the document to v2 shape: version tag, flat surfaces on the
    // snapshot record's embedded body, a stale (old-layout) digest, and
    // output_version 1 (the v2 era's value).
    let mut v2 = serde_json::to_value(&doc).unwrap();
    v2["format_version"] = 2.into();
    let rec = &mut v2["payload"]["scenario"]["bodies"][0];
    assert_eq!(rec["tier"], "snapshot");
    rec["output_version"] = 1.into();
    rec["digest"] = "0123456789abcdef".into(); // stale old-layout digest
    rec["body"]["surface"] = serde_json::json!({
        "seed": 0, "terrain": null, "crater": null,
        "material": { "temperature": -5.0 }
    });
    v2["payload"]["scenario"]["bodies"][1]["output_version"] = 1.into();

    let migrated =
        crate::persist::SavedDocument::from_json(&v2.to_string()).expect("v2 world save migrates");
    assert_eq!(migrated.format_version, crate::persist::FORMAT_VERSION);
    let crate::persist::Payload::WorldSave(w) = &migrated.payload else {
        panic!("world scope");
    };
    let records = &w.scenario.as_ref().unwrap().bodies;

    // Snapshot record: surface converted, digest restored, version kept.
    let SavedBodyRecord::Snapshot {
        output_version,
        digest,
        body,
        ..
    } = &records[0]
    else {
        panic!("snapshot tier");
    };
    assert_eq!(*output_version, 1, "recorded output_version untouched");
    assert_eq!(
        *digest,
        crate::body_digest::digest_hex(body),
        "digest restored over the migrated body"
    );
    assert_eq!(
        body.surface.layers.len(),
        1,
        "flat material area became one layer"
    );
    let pinned_body = (**body).clone();

    // And the load path accepts it: integrity passes, the stale versions
    // are the designed drift lines, the snapshot substitutes.
    let mut assets = vec![root.clone(), visited.clone()];
    let drift = apply_body_records(records, &mut assets).expect("no integrity failure");
    assert!(
        drift.iter().any(|l| l.contains("pins output version")),
        "{drift:?}"
    );
    assert!(
        drift.iter().any(|l| l.contains("expected reroll")),
        "digest-tier stale version reads as the designed reroll: {drift:?}"
    );
    assert_eq!(assets[0], pinned_body, "snapshot substituted");
}

/// WI 553: capture → JSON → restore is a live-state round-trip — the
/// resumed flight matches the saved one (dynamic state, reservoirs,
/// session, elapsed, mission latches) and keeps flying.
#[test]
fn world_save_resume_restores_an_equivalent_flight() {
    // Fly: two missions (one completes mid-burn, one chained), full
    // throttle, a few seconds of ascent.
    let missions = vec![
        hop("first", Offer::Immediate, 10.0),
        hop("second", Offer::AfterMission("first".into()), 1.0e7),
    ];
    let mut app = mission_app(missions.clone());
    app.world_mut().write_message(Command::SetThrottle(1.0));
    app.update();
    step_sim(&mut app, 4.0);
    step_sim(&mut app, 4.0);

    // Capture through the persist envelope (the real save path).
    let json = {
        let flight = app.world().resource::<ScenarioFlight>();
        assert!(flight.pad.released, "airborne before capture");
        assert_eq!(flight.missions[0].state, MissionState::Completed);
        assert_eq!(flight.missions[1].state, MissionState::Active);
        let payload = crate::world_save::capture(flight, vec![]);
        crate::persist::SavedDocument::new(crate::persist::Payload::WorldSave(payload))
            .to_json()
            .unwrap()
    };
    let world = match crate::persist::SavedDocument::from_json(&json)
        .unwrap()
        .payload
    {
        crate::persist::Payload::WorldSave(w) => w,
        _ => panic!("world scope"),
    };
    let saved = world.scenario.expect("scenario state present");

    // Resume in a fresh app: same defs, saved state riding the spawn.
    let mut app2 = App::new();
    app2.add_plugins(bevy_time::TimePlugin);
    app2.init_resource::<SimClock>();
    app2.add_plugins(crate::command::FlightControlPlugin);
    app2.add_plugins(DirectorPlugin);
    app2.world_mut().resource_mut::<PendingSpawn>().0 = Some(ScenarioSpawn {
        resume: Some(saved.clone()),
        ..spawn_with_missions(missions)
    });
    app2.world_mut().write_message(Command::SpawnScenario);
    app2.update();
    // Freeze the clock (the harness convention) so continuation is
    // driven deterministically by Command::Step.
    app2.world_mut().write_message(Command::SetPaused(true));
    app2.update();

    {
        let a = app2.world().resource::<ScenarioFlight>();
        let tol = 1e-9;
        assert!((a.body.position - saved.body.position).length() < tol);
        assert!((a.body.velocity - saved.body.velocity).length() < tol);
        assert!((a.body.angular_momentum - saved.body.angular_momentum).length() < tol);
        assert!(a.pad.released, "pad release restored");
        assert_eq!(a.session, saved.session, "session restored verbatim");
        assert!((a.elapsed - saved.elapsed).abs() < tol);
        assert_eq!(a.last_poll, a.elapsed, "poll clock re-seeded, no burst");
        assert_eq!(a.missions[0].state, MissionState::Completed);
        assert_eq!(a.missions[1].state, MissionState::Active, "chain restored");
        assert!(
            (a.craft.propulsion.graph.reservoirs[0].amount
                - saved.craft.propulsion.graph.reservoirs[0].amount)
                .abs()
                < tol,
            "reservoir levels restored"
        );
        // The telemetry block (the wire equivalence surface) agrees.
        let t = a.telemetry();
        assert!((t.elapsed - saved.elapsed).abs() < tol);
        assert_eq!(t.missions.len(), 2);
    }

    // The resumed flight keeps flying: still under the throttle the
    // restored craft carries, it climbs on.
    let y0 = app2.world().resource::<ScenarioFlight>().body.position.y;
    step_sim(&mut app2, 2.0);
    let flight = app2.world().resource::<ScenarioFlight>();
    assert!(flight.body.position.is_finite());
    assert!(flight.body.position.y > y0, "resumed flight continues");
}

/// WI 553: the drift-tolerant mission reconcile — unknown saved ids
/// drop (reported), shape mismatches reset (reported), and AfterMission
/// activation recomputes from restored completion.
#[test]
fn reconcile_missions_handles_drift() {
    use crate::world_save::MissionSave;
    let defs = vec![
        hop("a", Offer::Immediate, 10.0),
        hop("b", Offer::AfterMission("a".into()), 20.0),
    ];
    // `a` completed with a matching (leaf) tree; `ghost` no longer
    // exists; `b` saved with a wrong-shape tree (composite of 2). The
    // latched leaf arrives through serde — exactly how a save delivers it.
    let done: NodeState =
        serde_json::from_str(r#"{"latched":true,"children":[]}"#).expect("latch tree decodes");
    let wrong_shape = NodeState::for_condition(&crate::mission::Condition::All(vec![
        crate::mission::Condition::Airborne,
        crate::mission::Condition::Airborne,
    ]));
    let saved = vec![
        MissionSave {
            id: "a".into(),
            state: MissionState::Completed,
            nodes: done,
        },
        MissionSave {
            id: "ghost".into(),
            state: MissionState::Active,
            nodes: NodeState::for_condition(&crate::mission::Condition::Airborne),
        },
        MissionSave {
            id: "b".into(),
            state: MissionState::Active,
            nodes: wrong_shape,
        },
    ];
    let (runs, report) = reconcile_missions(&defs, &saved);
    assert_eq!(runs.len(), 2);
    assert_eq!(runs[0].state, MissionState::Completed);
    assert!(runs[0].nodes.matches(&defs[0].objective));
    // b keeps its lifecycle state (Active) but its mismatched latch tree
    // was reset to the re-resolved objective's fresh shape.
    assert_eq!(runs[1].state, MissionState::Active);
    assert!(runs[1].nodes.matches(&defs[1].objective), "fresh tree");
    assert_eq!(runs[1].nodes.progress(&defs[1].objective), 0.0, "reset");
    let text = report.join("\n");
    assert!(text.contains("ghost"), "{text}");
    assert!(text.contains("`b` objective changed"), "{text}");
}

/// A scenario flight that comes back down rests still on its ground plane (WI 3070): the light
/// 0.35 m starter craft, released 1 m above the plane, from 3 s to 13 s.
#[test]
fn a_landed_flight_keeps_still_on_the_ground() {
    let mut f = instantiate(&spawn_payload()).expect("the starter assembles");
    f.pad.released = true;
    f.body.position.y += 1.0;
    let mut start = None;
    let (mut speed, mut spin) = (0.0_f64, DVec3::ZERO);
    for k in 0..(13.0 / SUBSTEP_DT).round() as usize {
        let ScenarioFlight {
            body,
            craft,
            params,
            pad,
            ..
        } = &mut f;
        flight_step(body, craft, params, pad, SUBSTEP_DT);
        if (k + 1) as f64 * SUBSTEP_DT >= 3.0 {
            let b = &f.body;
            start.get_or_insert(b.position);
            speed = speed.max(DVec3::new(b.velocity.x, 0.0, b.velocity.z).length());
            spin = spin.max(b.angular_velocity().abs());
        }
    }
    let d = f.body.position - start.expect("stepped past 3 s");
    let drift = DVec3::new(d.x, 0.0, d.z).length();
    assert!(speed <= 1e-3, "horizontal speed {speed} m/s at rest");
    assert!(
        spin.max_element() <= 5e-3,
        "angular velocity {spin} rad/s at rest"
    );
    assert!(drift <= 1e-3, "crept {drift} m in 10 s");
}

/// The coupling audit (WI 3121): the ground contact `instantiate` gives the starter blueprint, scaled
/// (cells and devices) from 1 kg to 10 t, is within the margins for the dry lattice it sizes from.
#[test]
fn the_flights_ground_contact_passes_the_coupling_audit() {
    use crate::contact::face_inverse_mass;
    use crate::coupling::body_coupling;
    use crate::coupling::sweep::{scaled, Audit, SWEEP_KG};
    let at = |s: f64| {
        let mut craft = blueprint();
        let volume = (s / craft.cell_size).powi(3);
        craft.cell_size = s;
        for d in &mut craft.devices {
            d.mass *= volume;
        }
        craft
    };
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        let craft = scaled(&at, 0.35, kg);
        let mut spawn = spawn_payload();
        spawn.craft = craft.clone();
        let flight = instantiate(&spawn).expect("the starter assembles");
        let dry = craft.mass_properties().expect("mass").mass;
        let inverse = face_inverse_mass(dry, &craft).expect("sizable");
        let gravity = spawn.mu / (spawn.surface_radius * spawn.surface_radius);
        let contact = flight.params.ground.expect("a ground plane").contact;
        audit.check(
            "starter flight on its ground",
            dry,
            body_coupling(&contact, &inverse, dry, gravity, SUBSTEP_DT),
        );
    }
    audit.finish(SWEEP_KG.len());
}

/// The craft being flown in a world save has its vehicle parts sorted and checked too (WI 3630).
#[test]
fn a_saved_flights_vehicle_parts_are_sorted_and_checked() {
    use crate::persist::{FormatError, Payload, SavedDocument};
    let truck = crate::vehicle::tests::truck();
    let load = |parts: Vec<crate::vehicle::VehiclePart>| {
        let mut flight = instantiate(&spawn_payload()).unwrap();
        flight.craft.voxels.vehicle_parts = parts;
        let saved = Payload::WorldSave(crate::world_save::capture(&flight, vec![]));
        SavedDocument::from_json(&SavedDocument::new(saved).to_json().unwrap())
    };

    let mut parts = truck.vehicle_parts.clone();
    parts.reverse();
    let Payload::WorldSave(save) = load(parts).unwrap().payload else {
        panic!("world scope");
    };
    let flown = save.scenario.unwrap().craft.voxels;
    assert_eq!(flown.vehicle_parts, truck.vehicle_parts);

    let mut parts = truck.vehicle_parts;
    parts[3].mass = -1.0;
    let refusal = load(parts);
    assert!(
        matches!(&refusal, Err(FormatError::Malformed(why)) if why.contains("part 4 (cab)")),
        "{refusal:?}"
    );
}
