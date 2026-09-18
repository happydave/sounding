use super::*;
use crate::attitude::{AttitudeControl, ReactionWheels, Sas};
use crate::command::SasMode;
use crate::propulsion::{Engine, EngineCommand};
use crate::resource::{Reservoir, ReservoirId, ResourceGraph, ResourceType};
use crate::sim::CentralBody;
use crate::voxel::{Material, Voxel};
use glam::IVec3;

const PROP: ResourceType = ResourceType(0);
const BODY: CentralBody = CentralBody::EARTHLIKE;

fn rocket() -> (FlightCraft, f64) {
    let mut voxels = VoxelCraft::new(1.0);
    for y in 0..5 {
        voxels.voxels.push(Voxel {
            cell: IVec3::new(0, y, 0),
            material: Material::COMPOSITE,
        });
    }
    let mp = voxels.mass_properties().unwrap();
    let propellant = 4_000.0;
    let propulsion = Propulsion {
        graph: ResourceGraph {
            reservoirs: vec![Reservoir::new(PROP, propellant, propellant)],
            ..Default::default()
        },
        tank_mounts: vec![DVec3::new(mp.center_of_mass.x, 0.5, mp.center_of_mass.z)],
        engines: vec![Engine {
            tank: ReservoirId(0),
            exhaust_velocity: 3_000.0,
            max_mass_flow: 60.0,
            mount: DVec3::new(mp.center_of_mass.x, 0.0, mp.center_of_mass.z),
            axis: DVec3::Y,
            max_gimbal: 0.0,
        }],
        commands: vec![EngineCommand::default()],
    };
    let attitude = AttitudePilot {
        sas: Sas::default(),
        manual: DVec3::ZERO,
        authority: 1_000.0,
        recapture_on_release: true,
        actuators: AttitudeControl {
            wheels: Some(ReactionWheels::new(5_000.0, 1e9)),
            rcs: None,
        },
    };
    let craft = FlightCraft {
        dry_mass: mp.mass,
        dry_com: mp.center_of_mass,
        voxels,
        propulsion,
        attitude,
        control: crate::control::ControlSystem::crewed_stabilized(),
        autopilot: None,
    };
    (craft, mp.mass + propellant)
}

#[test]
fn uncontrolled_craft_rejects_manual_commands() {
    use crate::command::Command;
    let (mut craft, _) = rocket();
    craft.control = ControlSystem::default(); // no control point → Uncontrolled
    assert_eq!(craft.resolve_control(), ControlTier::Uncontrolled);
    let ok = craft.apply_command(&Command::SetThrottle(1.0), DQuat::IDENTITY);
    assert!(!ok, "uncontrolled craft rejects throttle");
    assert_eq!(
        craft.propulsion.commands[0].throttle, 0.0,
        "throttle unchanged on rejection"
    );
}

#[test]
fn direct_craft_accepts_manual_throttle() {
    use crate::command::Command;
    let (mut craft, _) = rocket();
    craft.control = ControlSystem::crewed_manual(); // Direct
    assert_eq!(craft.resolve_control(), ControlTier::Direct);
    let ok = craft.apply_command(&Command::SetThrottle(0.5), DQuat::IDENTITY);
    assert!(ok, "direct craft accepts throttle");
    assert!((craft.propulsion.commands[0].throttle - 0.5).abs() < 1e-9);
}

#[test]
fn engaging_sas_requires_command_core() {
    use crate::command::Command;
    let (mut craft, _) = rocket(); // crewed_stabilized → Stabilized
    assert!(
        craft.apply_command(&Command::SetSas(SasMode::Hold), DQuat::IDENTITY),
        "stabilized craft engages SAS"
    );
    // Drop to Direct (crewed manual, no command core).
    craft.attitude.sas.set_mode(SasMode::Off, DQuat::IDENTITY);
    craft.control = crate::control::ControlSystem::crewed_manual();
    assert_eq!(craft.resolve_control(), ControlTier::Direct);
    assert!(
        !craft.apply_command(&Command::SetSas(SasMode::Hold), DQuat::IDENTITY),
        "Direct refuses engaging SAS"
    );
    assert!(
        craft.apply_command(&Command::SetSas(SasMode::Off), DQuat::IDENTITY),
        "SetSas(Off) always allowed"
    );
}

#[test]
fn sas_lost_when_command_core_battery_drains() {
    use crate::control::{ControlComputer, ControlPoint, ControlSystem, ELECTRICITY};
    let (mut craft, wet0) = rocket();
    // A crewed control point + a powered command core on a tiny battery.
    let bi = craft.propulsion.graph.reservoirs.len();
    craft
        .propulsion
        .graph
        .reservoirs
        .push(Reservoir::massless(ELECTRICITY, 0.02, 100.0));
    let sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(10.0)], // 10/s draw
        battery: Some(ReservoirId(bi)),
        ..Default::default()
    };
    craft
        .propulsion
        .graph
        .consumers
        .push(sys.power_consumer().unwrap());
    craft.control = sys;
    assert_eq!(
        craft.resolve_control(),
        ControlTier::Stabilized,
        "powered: stabilized"
    );

    let p = params(crate::medium::max_cross_section(&craft.voxels));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    // 0.02 units at 10/s drains in 0.002 s — a couple of 4 ms steps.
    for _ in 0..5 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    assert!(
        craft.propulsion.graph.reservoirs[bi].amount <= 1e-9,
        "battery drained"
    );
    assert_eq!(
        craft.resolve_control(),
        ControlTier::Direct,
        "unpowered: SAS lost, falls to Direct"
    );
}

#[test]
fn assembled_battery_drains_to_assist_offline_in_flight() {
    // WI 570: assemble the control system from placed devices (control point +
    // computer + battery), then drain it through flight_step. The available tier
    // stays Stabilized; the effective tier falls to Direct (crewed floor) and
    // `assist_offline` reports the low-power cause.
    use crate::control::{assemble_control, BatterySpec, ControlComputer};
    use crate::voxel::Device;
    use glam::IVec3;
    let (mut craft, wet0) = rocket();
    // Place real functional devices on the lattice.
    craft
        .voxels
        .devices
        .push(Device::control_point(IVec3::new(0, 0, 0), 50.0, true));
    craft.voxels.devices.push(Device::computer(
        IVec3::new(0, 1, 0),
        20.0,
        ControlComputer::command_core(10.0), // 10/s draw
    ));
    craft.voxels.devices.push(Device::battery(
        IVec3::new(0, 2, 0),
        30.0,
        BatterySpec::full(0.02), // tiny: drains in ~2 ms
    ));
    // Assemble control from the devices into the shared propulsion graph.
    craft.control = assemble_control(&craft.voxels, &mut craft.propulsion.graph);
    assert_eq!(craft.available_control(), ControlTier::Stabilized);
    assert_eq!(craft.resolve_control(), ControlTier::Stabilized);
    assert!(!craft.assist_offline());

    let p = params(crate::medium::max_cross_section(&craft.voxels));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    for _ in 0..5 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    assert_eq!(
        craft.available_control(),
        ControlTier::Stabilized,
        "installed tier unchanged by depletion"
    );
    assert_eq!(
        craft.resolve_control(),
        ControlTier::Direct,
        "effective tier falls to the crewed floor"
    );
    assert!(craft.assist_offline(), "assist offline due to low power");
}

#[test]
fn autopilot_engagement_requires_canned_tier() {
    use crate::autopilot::Autopilot;
    use crate::command::Command;
    let (mut craft, _) = rocket(); // crewed_stabilized → Stabilized (no Tier 1)
    assert!(
        !craft.apply_command(
            &Command::SetAutopilot(Some(Autopilot::Prograde)),
            DQuat::IDENTITY
        ),
        "Stabilized refuses engaging an autopilot"
    );
    assert!(craft.autopilot.is_none());
    // Disengage (None) is always allowed.
    assert!(craft.apply_command(&Command::SetAutopilot(None), DQuat::IDENTITY));
    // Upgrade to a Tier-1 computer → engaging is accepted.
    craft.control = crate::control::ControlSystem::crewed_canned();
    assert_eq!(craft.resolve_control(), ControlTier::Canned);
    assert!(craft.apply_command(
        &Command::SetAutopilot(Some(Autopilot::Prograde)),
        DQuat::IDENTITY
    ));
    assert_eq!(craft.autopilot, Some(Autopilot::Prograde));
}

#[test]
fn gravity_turn_autopilot_ascends_and_gains_horizontal_velocity() {
    use crate::autopilot::{Autopilot, GravityTurn};
    let (mut craft, wet0) = rocket();
    craft.control = crate::control::ControlSystem::crewed_canned();
    // A capable engine + ample propellant so the demo has TWR to climb and time to
    // thrust through the turn (the stock rocket is deliberately marginal).
    craft.propulsion.engines[0].max_mass_flow = 200.0;
    craft.propulsion.graph.reservoirs[0] = Reservoir::new(PROP, 8_000.0, 8_000.0);
    craft.autopilot = Some(Autopilot::GravityTurn(GravityTurn {
        pitchover_altitude: 800.0,
        turn_end_altitude: 2_500.0,
        target_apoapsis: 120_000.0,
    }));

    let p = params(crate::medium::max_cross_section(&craft.voxels));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0), // up = +Y; downrange = +X
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    let apo0 = crate::autopilot::apoapsis_radius(body.position, body.velocity, p.mu);
    // The autopilot owns throttle (gravity turn); no manual input. Climb + turn.
    for _ in 0..12_000 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    assert!(pad.released, "lifted off");
    assert!(
        body.position.length() - BODY.radius > 1_000.0,
        "climbed past pitchover"
    );
    assert!(
        body.velocity.x.abs() > 50.0,
        "gained horizontal (downrange) velocity"
    );
    let apo1 = crate::autopilot::apoapsis_radius(body.position, body.velocity, p.mu);
    assert!(
        apo1.unwrap_or(0.0) > apo0.unwrap_or(0.0).max(body.position.length()),
        "raised apoapsis (ascending toward orbit)"
    );
    assert!(body.position.is_finite() && body.velocity.is_finite());
}

#[test]
fn gain_tuning_requires_tunable_tier() {
    use crate::command::Command;
    let (mut craft, _) = rocket();
    craft.control = crate::control::ControlSystem::crewed_canned(); // Canned < Tunable
    assert!(
        !craft.apply_command(&Command::SetSasGains(20.0, 10.0), DQuat::IDENTITY),
        "Canned tier refuses gain tuning"
    );
    craft.control = crate::control::ControlSystem::crewed_tunable();
    assert_eq!(craft.resolve_control(), ControlTier::Tunable);
    assert!(craft.apply_command(&Command::SetSasGains(20.0, 10.0), DQuat::IDENTITY));
    assert_eq!((craft.attitude.sas.kp, craft.attitude.sas.kd), (20.0, 10.0));
}

#[test]
fn selecting_direct_disables_assist_then_restores() {
    // WI 571: a Stabilized craft downshifted to Direct refuses SAS engagement; the
    // available tier is unchanged; clearing the selection restores assist.
    use crate::command::Command;
    let (mut craft, _) = rocket(); // crewed_stabilized → Stabilized
    assert_eq!(craft.resolve_control(), ControlTier::Stabilized);

    assert!(
        craft.apply_command(
            &Command::SetControlTier(Some(ControlTier::Direct)),
            DQuat::IDENTITY
        ),
        "downshift is always permitted"
    );
    assert_eq!(
        craft.resolve_control(),
        ControlTier::Direct,
        "operating at Direct"
    );
    assert_eq!(
        craft.available_control(),
        ControlTier::Stabilized,
        "installed tier unchanged"
    );
    assert!(
        !craft.apply_command(&Command::SetSas(SasMode::Hold), DQuat::IDENTITY),
        "Direct refuses engaging SAS (assist off)"
    );

    // A selection above capability cannot lift the operating tier.
    craft.apply_command(
        &Command::SetControlTier(Some(ControlTier::Tunable)),
        DQuat::IDENTITY,
    );
    assert_eq!(craft.resolve_control(), ControlTier::Stabilized);

    // Clear the cap → assist available again.
    assert!(craft.apply_command(&Command::SetControlTier(None), DQuat::IDENTITY));
    assert_eq!(craft.resolve_control(), ControlTier::Stabilized);
    assert!(
        craft.apply_command(&Command::SetSas(SasMode::Hold), DQuat::IDENTITY),
        "assist restored after clearing the downshift"
    );
}

fn params(drag_area: f64) -> FlightParams {
    FlightParams {
        mu: BODY.mu,
        surface_radius: BODY.radius,
        medium: FluidMedium::EARTHLIKE,
        drag_area,
        drag_coefficient: 1.0,
        lift: None,
        ground: None,
    }
}

/// A wide flat plate (beam-spread along X), no propulsion/attitude — a hull for buoyancy tests.
fn raft() -> FlightCraft {
    let mut voxels = VoxelCraft::new(1.0);
    for x in -2..=2 {
        voxels.voxels.push(Voxel {
            cell: IVec3::new(x, 0, 0),
            material: Material::COMPOSITE,
        });
    }
    let mp = voxels.mass_properties().unwrap();
    FlightCraft {
        dry_mass: mp.mass,
        dry_com: mp.center_of_mass,
        voxels,
        propulsion: Propulsion::default(),
        attitude: AttitudePilot {
            sas: Sas::default(),
            manual: DVec3::ZERO,
            authority: 0.0,
            recapture_on_release: false,
            actuators: AttitudeControl {
                wheels: None,
                rcs: None,
            },
        },
        control: crate::control::ControlSystem::crewed_manual(),
        autopilot: None,
    }
}

/// WI 712 (Split B1): `flight_step` now buoys via the distributed `buoyancy_wrench`, so a heeled
/// hull at the waterline develops a **righting moment** — where the old central `buoyancy_force`
/// produced none. A +Z roll submerges the −X side, whose upward buoyancy yields `torque_z < 0`.
#[test]
fn flight_buoyancy_rights_a_heeled_hull_on_water() {
    let mut craft = raft();
    let mp = craft.voxels.mass_properties().unwrap();
    let mut body =
        ActiveBody::from_mass_properties(DVec3::new(0.0, BODY.radius, 0.0), DVec3::ZERO, &mp);
    body.orientation = DQuat::from_rotation_z(0.2); // heel about the roll axis
    let mut pad = LaunchPad::resting(BODY.radius);
    pad.released = true; // integrate freely (not pad-held) so the hull can rotate
    for _ in 0..5 {
        flight_step(&mut body, &mut craft, &params(1.0), &mut pad, 1.0 / 240.0);
    }
    let omega = body.angular_velocity();
    assert!(
        omega.z < -1e-9,
        "buoyancy produces a restoring spin opposing the +Z heel; got omega.z = {}",
        omega.z
    );
    assert!(
        omega.is_finite(),
        "no kraken: angular velocity stays finite"
    );
}

/// WI 712: in air (above sea level) the buoyancy contribution is zero — no submerged cells — so
/// the swap does not perturb ascent. From rest with no thrust/attitude, the hull stays unspun.
#[test]
fn flight_buoyancy_is_inert_in_air() {
    let mut craft = raft();
    let mp = craft.voxels.mass_properties().unwrap();
    let mut body = ActiveBody::from_mass_properties(
        DVec3::new(0.0, BODY.radius + 5_000.0, 0.0),
        DVec3::ZERO,
        &mp,
    );
    body.orientation = DQuat::from_rotation_z(0.2);
    let mut pad = LaunchPad::resting(BODY.radius);
    pad.released = true;
    for _ in 0..5 {
        flight_step(&mut body, &mut craft, &params(1.0), &mut pad, 1.0 / 240.0);
    }
    assert!(
        body.angular_velocity().length() < 1e-9,
        "no buoyancy torque in air: the hull does not spin"
    );
}

#[test]
fn flight_step_with_ground_lands_and_rests() {
    // WI 599: collision live in the flight pipeline. A craft released above a flat ground,
    // no thrust, falls under gravity and the in-step penalty contact brings it to rest just
    // above the surface — no tunnelling, no kraken.
    let (mut craft, wet0) = rocket();
    let mut p = params(crate::medium::max_cross_section(&craft.voxels));
    let surface = BODY.radius;
    p.ground = Some(GroundContact {
        normal: DVec3::Y,
        offset: surface,
        contact: ContactParams::default(),
    });
    // Released pad so collision (not the pad) supports it; start a few metres up.
    let mut pad = LaunchPad::resting(surface);
    pad.released = true;
    let mut body = ActiveBody::new(
        DVec3::new(0.0, surface + craft.dry_com.y + 5.0, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    for _ in 0..8_000 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    let altitude = body.position.y - surface; // CoM height above the plane
    assert!(
        body.velocity.length() < 0.1,
        "came to rest: v={}",
        body.velocity.length()
    );
    // Rests with the base on the surface: CoM ≈ dry_com.y above it (tiny penalty sink).
    assert!(
        altitude > craft.dry_com.y - 0.2 && altitude <= craft.dry_com.y + 1e-3,
        "resting on the surface: altitude={altitude}, com.y={}",
        craft.dry_com.y
    );
    assert!(body.position.is_finite());
}

#[test]
fn flight_step_launches_and_ascends() {
    let (mut craft, wet0) = rocket();
    let p = params(crate::medium::max_cross_section(&craft.voxels));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );

    // Idle: held on the pad.
    for _ in 0..50 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    assert!(!pad.released, "idle: on the pad");

    // Throttle up via the propulsion command, hold attitude via SAS.
    craft
        .propulsion
        .apply_command(&crate::command::Command::SetThrottle(1.0));
    craft.attitude.sas.set_mode(SasMode::Hold, body.orientation);
    for _ in 0..2_000 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
    }
    assert!(pad.released, "lifts off under thrust");
    assert!(pad.altitude(&body) > 0.0, "climbed off the pad");
    assert!(body.velocity.y > 0.0, "ascending");
    assert!(body.position.is_finite() && body.velocity.is_finite());
    assert!(
        craft.propulsion.graph.reservoirs[0].amount < 4_000.0,
        "propellant burned"
    );
    // SAS hold kept the craft from tumbling.
    assert!(
        body.angular_velocity().length() < 1e-2,
        "attitude held during ascent"
    );
}

#[test]
fn sounding_runs_launch_then_flight_then_recovery() {
    use crate::session::{GameSession, Phase};
    // A short sounding: small propellant → quick up-and-down.
    let (mut craft, _) = rocket();
    craft.propulsion.graph.reservoirs[0] = Reservoir::new(PROP, 150.0, 150.0);
    let wet0 = craft.dry_mass + 150.0;
    let p = params(crate::medium::max_cross_section(&craft.voxels));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    let mut session = GameSession::new();
    session.begin_launch();
    craft
        .propulsion
        .apply_command(&crate::command::Command::SetThrottle(1.0));
    craft.attitude.sas.set_mode(SasMode::Hold, body.orientation);

    let mut saw_flight = false;
    for _ in 0..200_000 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
        let r = body.position.length();
        let up = body.position / r;
        let altitude = r - BODY.radius;
        let vertical_speed = body.velocity.dot(up);
        session.update(
            pad.released,
            altitude,
            vertical_speed,
            body.velocity.length(),
        );
        if session.phase == Phase::Flight {
            saw_flight = true;
        }
        if session.is_terminal() {
            break;
        }
    }
    assert!(saw_flight, "passed through Flight");
    assert!(
        session.is_terminal(),
        "reached Recovery (landed or crashed)"
    );
    assert!(body.position.is_finite());
}

#[test]
fn flight_step_one_pipeline_is_finite_with_lift() {
    // With an optional lift profile present, the step stays finite (a winged
    // craft path through the same pipeline).
    let (mut craft, wet0) = rocket();
    let mut p = params(crate::medium::max_cross_section(&craft.voxels));
    p.lift = Some(GlideParams::for_craft(
        crate::medium::DescentParams {
            medium: FluidMedium::EARTHLIKE,
            mu: BODY.mu,
            surface_radius: BODY.radius,
            drag_area: p.drag_area,
            drag_coefficient: 1.0,
            slam_coefficient: 0.0, // flight pipeline does not model water-entry slam (WI 700)
        },
        &craft.voxels,
        crate::voxel::Axis::Y,
    ));
    let pad_radius = BODY.radius + craft.dry_com.y;
    let mut pad = LaunchPad::resting(pad_radius);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, pad_radius, 0.0),
        DVec3::ZERO,
        wet0,
        craft.voxels.mass_properties().unwrap().inertia,
    );
    craft
        .propulsion
        .apply_command(&crate::command::Command::SetThrottle(1.0));
    for _ in 0..1_000 {
        flight_step(&mut body, &mut craft, &p, &mut pad, 0.004);
        assert!(body.position.is_finite() && body.velocity.is_finite());
    }
}
