use super::*;
use crate::active::ActiveBody;
use crate::resource::{Reservoir, ResourceType};
use glam::DMat3;

const PROP: ResourceType = ResourceType(0);

/// One engine drawing one tank, thrust along +X, mounted at the origin.
fn single_engine(prop_kg: f64, max_flow: f64, v_e: f64) -> Propulsion {
    Propulsion {
        graph: ResourceGraph {
            reservoirs: vec![Reservoir::new(PROP, prop_kg, prop_kg.max(1.0))],
            ..Default::default()
        },
        tank_mounts: vec![DVec3::ZERO],
        engines: vec![Engine {
            tank: ReservoirId(0),
            exhaust_velocity: v_e,
            max_mass_flow: max_flow,
            mount: DVec3::ZERO,
            axis: DVec3::X,
            max_gimbal: 0.0,
        }],
        commands: vec![EngineCommand::default()],
    }
}

#[test]
fn throttle_scales_draw_and_thrust() {
    let mut p = single_engine(1000.0, 10.0, 3000.0);
    p.commands[0].throttle = 0.5;
    let (f, _) = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 1.0);
    // mdot = 0.5·10 = 5 kg/s; thrust = 5·3000 = 15 000 N along +X.
    assert!(
        (f - DVec3::new(15_000.0, 0.0, 0.0)).length() < 1e-6,
        "{f:?}"
    );
    // Drew 5 kg.
    assert!((p.graph.reservoirs[0].amount - 995.0).abs() < 1e-9);
    // Zero throttle → no thrust, no draw.
    p.commands[0].throttle = 0.0;
    let (f0, _) = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 1.0);
    assert_eq!(f0, DVec3::ZERO);
    assert!((p.graph.reservoirs[0].amount - 995.0).abs() < 1e-9);
}

#[test]
fn flame_out_when_tank_empty() {
    let mut p = single_engine(10.0, 10.0, 3000.0); // 1 s of propellant
    p.commands[0].throttle = 1.0;
    // Burn it dry over 2 s.
    let mut last = DVec3::ZERO;
    for _ in 0..200 {
        last = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 0.01).0;
    }
    assert!(p.graph.reservoirs[0].amount >= 0.0, "never negative");
    assert!(p.graph.reservoirs[0].amount < 1e-6, "tank drained");
    // After empty, thrust is zero (flame-out).
    let (f, _) = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 0.01);
    assert_eq!(f, DVec3::ZERO, "flamed out; last nonzero was {last:?}");
}

#[test]
fn shared_tank_rations_proportionally() {
    // Two engines on one tank with only enough for half the combined demand.
    let mut p = single_engine(3.0, 10.0, 1000.0); // tank holds 3 kg
    p.engines.push(p.engines[0]); // second engine, same tank
    p.commands.push(EngineCommand::default());
    p.commands[0].throttle = 1.0;
    p.commands[1].throttle = 1.0;
    // Demand over 1 s = (10 + 10)·1 = 20 kg; only 3 available → ration 3/20.
    let _ = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 1.0);
    // Total draw == available; tank not negative.
    assert!(
        p.graph.reservoirs[0].amount.abs() < 1e-9,
        "tank emptied, not over-drawn"
    );
}

#[test]
fn thrust_accelerates_a_body_per_tsiolkovsky() {
    // 1000 kg dry + 1000 kg propellant; v_e 3000; burn to depletion in vacuum.
    let dry = 1000.0;
    let mut p = single_engine(1000.0, 10.0, 3000.0);
    p.commands[0].throttle = 1.0;
    let mut body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, dry + 1000.0, DMat3::IDENTITY);
    let dt = 0.01;
    for _ in 0..20_000 {
        let com = DVec3::ZERO;
        let (f, tq) = p.thrust_step(body.orientation, com, dt);
        body.mass = p.wet_mass(dry, com).mass; // mass falls as propellant burns
        body.integrate_wrench(f, tq, dt);
        if p.graph.reservoirs[0].amount <= 0.0 {
            break;
        }
    }
    // Ideal Δv = v_e·ln(m0/m1) = 3000·ln(2000/1000) ≈ 2079 m/s along +X.
    let dv_ideal = 3000.0 * (2000.0_f64 / 1000.0).ln();
    assert!(body.velocity.is_finite());
    assert!(
        (body.velocity.x - dv_ideal).abs() < 0.02 * dv_ideal,
        "Tsiolkovsky: got {} vs ideal {dv_ideal}",
        body.velocity.x
    );
    assert!(body.velocity.y.abs() < 1e-6 && body.velocity.z.abs() < 1e-6);
}

#[test]
fn propellant_drain_shifts_mass_and_com() {
    // Tank mounted off-origin (+X); dry CoM at origin.
    let mut p = single_engine(500.0, 10.0, 3000.0);
    p.tank_mounts[0] = DVec3::new(2.0, 0.0, 0.0);
    let full = p.wet_mass(1000.0, DVec3::ZERO);
    assert!((full.mass - 1500.0).abs() < 1e-9);
    assert!(
        full.center_of_mass.x > 0.0,
        "CoM pulled toward the full tank"
    );
    // Drain it.
    p.commands[0].throttle = 1.0;
    for _ in 0..6000 {
        p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 0.01);
    }
    let empty = p.wet_mass(1000.0, DVec3::ZERO);
    assert!(empty.mass < full.mass, "wet mass fell as propellant burned");
    assert!((empty.mass - 1000.0).abs() < 1e-3, "back to dry mass");
    assert!(
        empty.center_of_mass.x < full.center_of_mass.x,
        "CoM shifted back toward dry as the tank emptied"
    );
}

#[test]
fn gimbal_deflects_axis_and_makes_a_steering_moment() {
    // Engine mounted behind the CoM (−X), thrust +X, gimbal-capable.
    let mut p = single_engine(1000.0, 10.0, 3000.0);
    p.engines[0].mount = DVec3::new(-3.0, 0.0, 0.0);
    p.engines[0].max_gimbal = 0.1; // ~5.7°
    p.commands[0].throttle = 1.0;
    p.commands[0].gimbal = DVec2::new(0.1, 0.0); // deflect about a ⟂ axis
    let (f, tq) = p.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 0.01);
    assert!(f.x > 0.0, "still mostly forward");
    assert!(
        f.length() - f.x.abs() > 1e-6 || tq.length() > 1e-6,
        "gimbal produced a lateral component / steering moment: f={f:?} tq={tq:?}"
    );
    assert!(
        tq.length() > 1e-3,
        "off-axis gimballed thrust yields a moment"
    );
    // Zero-limit engine ignores gimbal (pure axial thrust, no moment about the line).
    let mut p2 = single_engine(1000.0, 10.0, 3000.0);
    p2.engines[0].mount = DVec3::new(-3.0, 0.0, 0.0); // on the thrust line
    p2.commands[0].throttle = 1.0;
    p2.commands[0].gimbal = DVec2::new(0.1, 0.0);
    let (_f2, tq2) = p2.thrust_step(DQuat::IDENTITY, DVec3::ZERO, 0.01);
    assert!(
        tq2.length() < 1e-9,
        "no gimbal → thrust on the line → no moment"
    );
}

#[test]
fn command_sets_throttle_and_clamped_gimbal() {
    let mut p = single_engine(1000.0, 10.0, 3000.0);
    p.engines[0].max_gimbal = 0.05;
    assert!(p.apply_command(&Command::SetThrottle(1.5))); // clamps to 1
    assert_eq!(p.commands[0].throttle, 1.0);
    assert!(p.apply_command(&Command::SetGimbal(DVec2::new(1.0, 0.0)))); // clamps to 0.05
    assert!((p.commands[0].gimbal.length() - 0.05).abs() < 1e-9);
    // A non-propulsion command is ignored.
    assert!(!p.apply_command(&Command::SetPaused(true)));
}

#[test]
fn delta_v_matches_the_rocket_equation() {
    let p = single_engine(1_000.0, 10.0, 3_000.0); // 1000 kg propellant, v_e 3000
                                                   // Δv = 3000·ln((1000 dry + 1000 prop)/1000) = 3000·ln 2 ≈ 2079 m/s.
    let expected = 3_000.0 * 2.0_f64.ln();
    assert!(
        (p.delta_v(1_000.0) - expected).abs() < 1e-6,
        "{}",
        p.delta_v(1_000.0)
    );
    // No propellant → no Δv.
    let mut empty = single_engine(1_000.0, 10.0, 3_000.0);
    empty.graph.reservoirs[0].amount = 0.0;
    assert_eq!(empty.delta_v(1_000.0), 0.0);
    assert!((p.propellant() - 1_000.0).abs() < 1e-9);
}

#[test]
fn massless_reservoir_carries_no_mass_fuel_or_delta_v() {
    // WI 810: a battery-style charge store in the shared graph must not
    // weigh, count as fuel, or enter the rocket equation.
    let mut p = single_engine(500.0, 10.0, 3000.0);
    let baseline = p.wet_mass(1000.0, DVec3::ZERO);
    let fuel = p.propellant();
    let dv = p.delta_v(1000.0);
    p.graph
        .reservoirs
        .push(Reservoir::massless(ResourceType(10), 120.0, 120.0));
    // No mount on purpose: massless ⇒ the mount must not matter either.
    let with_charge = p.wet_mass(1000.0, DVec3::ZERO);
    assert_eq!(with_charge.mass, baseline.mass, "charge weighs nothing");
    assert_eq!(with_charge.center_of_mass, baseline.center_of_mass);
    assert_eq!(with_charge.propellant_mass, baseline.propellant_mass);
    assert_eq!(p.propellant(), fuel, "charge is not fuel");
    assert_eq!(p.delta_v(1000.0), dv, "charge is not Δv");
}

#[test]
fn unmounted_mass_bearing_reservoir_masses_at_the_dry_com() {
    // WI 810: a missing tank_mounts entry defaults to the dry CoM (the
    // physically neutral point), never the lattice origin.
    let dry_com = DVec3::new(0.0, 3.0, 0.0);
    let mut p = single_engine(500.0, 10.0, 3000.0);
    p.tank_mounts.clear(); // the tank is now unmounted
    let wet = p.wet_mass(1000.0, dry_com);
    assert!((wet.mass - 1500.0).abs() < 1e-9, "mass still folds");
    assert!(
        (wet.center_of_mass - dry_com).length() < 1e-12,
        "unmounted mass sits at the dry CoM, not the origin: {:?}",
        wet.center_of_mass
    );
}

#[test]
fn legacy_reservoir_json_defaults_to_unit_mass() {
    // Pre-810 serialized reservoirs carry no mass_per_unit field; they must
    // deserialize to the legacy kg-per-unit model.
    let json = r#"{"resource":0,"amount":5.0,"capacity":10.0}"#;
    let r: Reservoir = serde_json::from_str(json).expect("legacy shape loads");
    assert_eq!(r.mass_per_unit, 1.0);
}

#[test]
fn propulsion_round_trips_through_serde() {
    let mut p = single_engine(1000.0, 10.0, 3000.0);
    p.commands[0].throttle = 0.7;
    let json = serde_json::to_string(&p).unwrap();
    let back: Propulsion = serde_json::from_str(&json).unwrap();
    assert_eq!(p, back);
}
