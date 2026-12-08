use super::*;
use crate::resource::{Reservoir, ResourceType};
use glam::DMat3;

const PROP: ResourceType = ResourceType(0);

fn body(inertia: f64) -> ActiveBody {
    ActiveBody::new(
        DVec3::ZERO,
        DVec3::ZERO,
        1.0,
        DMat3::from_diagonal(DVec3::splat(inertia)),
    )
}

fn wheels_only(max_torque: f64, max_momentum: f64) -> AttitudePilot {
    AttitudePilot {
        sas: Sas::default(),
        manual: DVec3::ZERO,
        authority: 5.0,
        actuators: AttitudeControl {
            wheels: Some(ReactionWheels::new(max_torque, max_momentum)),
            rcs: None,
        },
        recapture_on_release: true,
    }
}

fn empty_graph() -> ResourceGraph {
    ResourceGraph::default()
}

// --- Tier-gated control authority (WI 562) ---

#[test]
fn gated_torque_suppresses_manual_when_disallowed() {
    let mut pilot = wheels_only(100.0, 1e9);
    pilot.manual = DVec3::new(1.0, 0.0, 0.0); // full pitch demand
    let b = body(1.0);
    let mut g = empty_graph();
    let allowed = pilot.control_torque_gated(&b, &mut g, 0.1, true, false);
    let denied = pilot.control_torque_gated(&b, &mut g, 0.1, false, false);
    assert!(allowed.length() > 1e-6, "manual allowed produces torque");
    assert!(
        denied.length() < 1e-9,
        "manual disallowed produces no torque"
    );
}

#[test]
fn gated_torque_suppresses_sas_when_disallowed() {
    // Direct (no stabilization): SAS demand is suppressed even when engaged.
    let mut pilot = wheels_only(100.0, 1e9);
    pilot
        .sas
        .set_mode(crate::command::SasMode::Hold, DQuat::IDENTITY);
    let mut b = body(1.0);
    b.orientation = DQuat::from_rotation_x(0.3); // error vs the hold target
    let mut g = empty_graph();
    let with_sas = pilot.control_torque_gated(&b, &mut g, 0.1, false, true);
    let no_sas = pilot.control_torque_gated(&b, &mut g, 0.1, false, false);
    assert!(with_sas.length() > 1e-6, "SAS allowed corrects the error");
    assert!(
        no_sas.length() < 1e-9,
        "Direct tier: no stabilization torque"
    );
}

// --- Command arbitration (WI 563) ---

#[test]
fn arbitrate_axes_single_owner_by_priority() {
    // Manual (priority 1) claims x; SAS (priority 2) claims all. Result: manual
    // owns x (5, not SAS's 1, not the sum 6); SAS owns y, z.
    let manual = (DVec3::new(5.0, 0.0, 0.0), [true, false, false]);
    let sas = (DVec3::new(1.0, 2.0, 3.0), [true, true, true]);
    let out = arbitrate_axes(&[manual, sas]);
    assert_eq!(out, DVec3::new(5.0, 2.0, 3.0));
}

#[test]
fn arbitrate_axes_priority_is_positional_and_deterministic() {
    let a = (DVec3::new(5.0, 0.0, 0.0), [true, false, false]);
    let b = (DVec3::new(1.0, 2.0, 3.0), [true, true, true]);
    // Order defines priority: first claimant wins x.
    assert_eq!(arbitrate_axes(&[a, b]).x, 5.0);
    assert_eq!(arbitrate_axes(&[b, a]).x, 1.0);
    // Same inputs → same output (determinism).
    assert_eq!(arbitrate_axes(&[a, b]), arbitrate_axes(&[a, b]));
    // No claimant on an axis → zero (no actuation).
    let none = (DVec3::new(9.0, 9.0, 9.0), [false, false, false]);
    assert_eq!(arbitrate_axes(&[none]), DVec3::ZERO);
}

#[test]
fn manual_overrides_sas_per_axis_through_control_torque() {
    // KillRotation SAS on a body spinning about all axes demands torque on each;
    // a manual pitch (x) demand overrides SAS on x while SAS keeps yaw/roll.
    let mut pilot = wheels_only(1e6, 1e9); // huge limits → applied ≈ desired
    pilot
        .sas
        .set_mode(crate::command::SasMode::KillRotation, DQuat::IDENTITY);
    let b = body(1.0).with_angular_velocity(DVec3::new(0.5, 0.5, 0.5)); // identity orientation
    let mut g = empty_graph();

    let mut p_sas = pilot;
    let sas_only = p_sas.control_torque_gated(&b, &mut g, 0.01, false, true);
    let mut p_man = pilot;
    p_man.manual = DVec3::new(1.0, 0.0, 0.0);
    let man_only = p_man.control_torque_gated(&b, &mut g, 0.01, true, false);
    let mut p_both = pilot;
    p_both.manual = DVec3::new(1.0, 0.0, 0.0);
    let both = p_both.control_torque_gated(&b, &mut g, 0.01, true, true);

    assert!((both.x - man_only.x).abs() < 1e-9, "manual owns pitch");
    assert!(
        (both.y - sas_only.y).abs() < 1e-9 && (both.z - sas_only.z).abs() < 1e-9,
        "SAS owns yaw/roll"
    );
    assert!(
        (both.x - (man_only.x + sas_only.x)).abs() > 1e-9,
        "arbitration, not summation"
    );
}

// --- SAS hold-target re-capture (WI 564) ---

#[test]
fn recapture_on_release_moves_hold_target_to_release_attitude() {
    let mut pilot = wheels_only(100.0, 1e9);
    pilot.recapture_on_release = true;
    let t0 = DQuat::IDENTITY;
    pilot.apply_command(&Command::SetSas(SasMode::Hold), t0);
    assert_eq!(pilot.sas.target, t0);
    // Nudge (manual active), then release at a new attitude t1.
    pilot.apply_command(&Command::SetAttitude(DVec3::new(1.0, 0.0, 0.0)), t0);
    let t1 = DQuat::from_rotation_x(0.5);
    pilot.apply_command(&Command::SetAttitude(DVec3::ZERO), t1);
    assert_eq!(pilot.sas.target, t1, "re-capture: the nudge sticks");
}

#[test]
fn return_to_target_keeps_hold_target_on_release() {
    let mut pilot = wheels_only(100.0, 1e9);
    pilot.recapture_on_release = false;
    let t0 = DQuat::IDENTITY;
    pilot.apply_command(&Command::SetSas(SasMode::Hold), t0);
    pilot.apply_command(&Command::SetAttitude(DVec3::new(1.0, 0.0, 0.0)), t0);
    pilot.apply_command(
        &Command::SetAttitude(DVec3::ZERO),
        DQuat::from_rotation_x(0.5),
    );
    assert_eq!(
        pilot.sas.target, t0,
        "return-to-target: original target kept"
    );
}

#[test]
fn recapture_only_applies_to_hold() {
    let mut pilot = wheels_only(100.0, 1e9);
    pilot.recapture_on_release = true;
    pilot.apply_command(&Command::SetSas(SasMode::KillRotation), DQuat::IDENTITY);
    let before = pilot.sas.target;
    pilot.apply_command(
        &Command::SetAttitude(DVec3::new(1.0, 0.0, 0.0)),
        DQuat::IDENTITY,
    );
    pilot.apply_command(
        &Command::SetAttitude(DVec3::ZERO),
        DQuat::from_rotation_x(0.5),
    );
    assert_eq!(
        pilot.sas.target, before,
        "KillRotation has no hold-target re-capture"
    );
}

#[test]
fn sas_gains_tune_and_clamp() {
    let mut pilot = wheels_only(1e6, 1e9);
    assert!(pilot.apply_command(&Command::SetSasGains(50.0, 30.0), DQuat::IDENTITY));
    assert_eq!((pilot.sas.kp, pilot.sas.kd), (50.0, 30.0));
    // Negative / huge inputs clamp to a sane non-negative range.
    pilot.apply_command(&Command::SetSasGains(-5.0, 1e9), DQuat::IDENTITY);
    assert_eq!(pilot.sas.kp, 0.0);
    assert!(pilot.sas.kd <= 1_000.0);
}

#[test]
fn higher_kp_gives_stronger_correction() {
    // Same attitude error, two kp values → proportionally different SAS torque
    // (the tuning is real, not cosmetic). Unit inertia, kd=0.
    let mut b = body(1.0);
    b.orientation = DQuat::from_rotation_x(0.2);
    let mut g = empty_graph();
    let mut soft = wheels_only(1e6, 1e9);
    soft.sas
        .set_mode(crate::command::SasMode::Hold, DQuat::IDENTITY);
    soft.sas.kp = 5.0;
    soft.sas.kd = 0.0;
    let mut stiff = soft;
    stiff.sas.kp = 50.0;
    let t_soft = soft
        .control_torque_gated(&b, &mut g, 0.01, false, true)
        .length();
    let t_stiff = stiff
        .control_torque_gated(&b, &mut g, 0.01, false, true)
        .length();
    assert!(
        t_stiff > t_soft * 5.0,
        "higher kp → proportionally stronger correction"
    );
}

#[test]
fn set_sas_recapture_command_toggles_policy() {
    let mut pilot = wheels_only(100.0, 1e9);
    pilot.recapture_on_release = true;
    assert!(pilot.apply_command(&Command::SetSasRecapture(false), DQuat::IDENTITY));
    assert!(!pilot.recapture_on_release);
}

// --- Actuators ---

#[test]
fn reaction_wheel_provides_torque_then_saturates() {
    let mut w = ReactionWheels::new(2.0, 1.0); // 1 N·m·s of storage
    let dt = 0.1;
    let mut total_impulse = 0.0;
    let mut last = 0.0;
    for _ in 0..100 {
        let t = w.provide(DVec3::new(5.0, 0.0, 0.0), dt); // demand exceeds max_torque
        total_impulse += t.x * dt;
        last = t.x;
    }
    // Torque was capped at max_torque early, then fell to zero at saturation.
    assert!(last.abs() < 1e-9, "saturated wheel provides no more torque");
    // Stored momentum saturated at the limit; impulse delivered ≈ max_momentum.
    assert!(
        (w.stored.x.abs() - 1.0).abs() < 1e-9,
        "stored {}",
        w.stored.x
    );
    assert!(
        (total_impulse.abs() - 1.0).abs() < 1e-6,
        "impulse {total_impulse}"
    );
}

#[test]
fn rcs_consumes_propellant_and_flames_out() {
    let mut a = AttitudeControl {
        wheels: None,
        rcs: Some(Rcs {
            propellant: ReservoirId(0),
            max_torque: 3.0,
            mass_flow_per_torque: 0.01,
        }),
    };
    let mut g = ResourceGraph {
        reservoirs: vec![Reservoir::new(PROP, 1.0, 1.0)],
        ..Default::default()
    };
    let dt = 0.1;
    let mut produced_after_empty = None;
    for _ in 0..500 {
        let t = a.actuate(DVec3::new(3.0, 0.0, 0.0), &mut g, dt);
        if g.reservoirs[0].amount <= 0.0 && produced_after_empty.is_none() {
            // next step after empty:
            let t2 = a.actuate(DVec3::new(3.0, 0.0, 0.0), &mut g, dt);
            produced_after_empty = Some(t2.x);
        }
        let _ = t;
    }
    assert!(g.reservoirs[0].amount >= 0.0, "never negative");
    assert!(g.reservoirs[0].amount < 1e-9, "propellant burned");
    assert_eq!(produced_after_empty, Some(0.0), "flame-out → no torque");
}

// --- SAS convergence ---

#[test]
fn kill_rotation_stops_a_tumble() {
    let mut body = body(2.0).with_angular_velocity(DVec3::new(0.4, -0.3, 0.5));
    let mut pilot = wheels_only(20.0, 1e6);
    let mut g = empty_graph();
    pilot.sas.set_mode(SasMode::KillRotation, body.orientation);
    for _ in 0..4_000 {
        pilot.step(&mut body, &mut g, 0.01);
    }
    assert!(
        body.angular_velocity().length() < 1e-3,
        "tumble killed: {}",
        body.angular_velocity().length()
    );
}

#[test]
fn hold_attitude_returns_after_a_perturbation() {
    let mut body = body(2.0);
    let mut pilot = wheels_only(30.0, 1e6);
    let mut g = empty_graph();
    let target = body.orientation;
    pilot.sas.set_mode(SasMode::Hold, target);
    // Perturb: a manual kick for a moment, then release to SAS.
    pilot.manual = DVec3::new(1.0, 0.0, 0.0);
    for _ in 0..50 {
        pilot.step(&mut body, &mut g, 0.01);
    }
    pilot.manual = DVec3::ZERO;
    for _ in 0..8_000 {
        pilot.step(&mut body, &mut g, 0.01);
    }
    let err = (body.orientation.conjugate() * target).w.abs(); // 1 ⇒ aligned
    assert!(err > 0.9999, "returned to held attitude (w = {err})");
    assert!(body.angular_velocity().length() < 1e-3, "and at rest");
}

#[test]
fn point_aligns_the_nose_with_a_target() {
    let mut body = body(2.0);
    let mut pilot = wheels_only(30.0, 1e6);
    let mut g = empty_graph();
    let target = DVec3::new(1.0, 0.0, 0.0); // want the +Y nose to point +X
    pilot.sas.set_mode(SasMode::Point(target), body.orientation);
    for _ in 0..8_000 {
        pilot.step(&mut body, &mut g, 0.01);
    }
    let nose = (body.orientation * pilot.sas.nose).normalize();
    assert!(
        nose.dot(target.normalize()) > 0.9999,
        "nose aligned with target: dot {}",
        nose.dot(target.normalize())
    );
    assert!(body.angular_velocity().length() < 1e-3);
}

#[test]
fn manual_intent_rotates_the_craft() {
    let mut body = body(2.0);
    let mut pilot = wheels_only(20.0, 1e6); // SAS off by default
    let mut g = empty_graph();
    pilot.manual = DVec3::new(1.0, 0.0, 0.0);
    for _ in 0..100 {
        pilot.step(&mut body, &mut g, 0.01);
    }
    assert!(
        body.orientation.dot(DQuat::IDENTITY).abs() < 0.9999,
        "manual intent rotated the craft"
    );
    assert!(body.angular_velocity().length() > 0.0);
}

#[test]
fn command_sets_sas_and_attitude() {
    let mut pilot = wheels_only(10.0, 1e6);
    let cur = DQuat::from_rotation_x(0.3);
    assert!(pilot.apply_command(&Command::SetSas(SasMode::Hold), cur));
    assert_eq!(pilot.sas.mode, SasMode::Hold);
    assert_eq!(pilot.sas.target, cur, "Hold captured the current attitude");
    assert!(pilot.apply_command(&Command::SetAttitude(DVec3::new(2.0, 0.0, -2.0)), cur));
    assert_eq!(
        pilot.manual,
        DVec3::new(1.0, 0.0, -1.0),
        "intent clamped to [-1,1]"
    );
    assert!(
        !pilot.apply_command(&Command::SetPaused(true), cur),
        "ignores others"
    );
}

#[test]
fn pilot_round_trips_through_serde() {
    let pilot = wheels_only(10.0, 5.0);
    let json = serde_json::to_string(&pilot).unwrap();
    let back: AttitudePilot = serde_json::from_str(&json).unwrap();
    assert_eq!(pilot, back);
}
