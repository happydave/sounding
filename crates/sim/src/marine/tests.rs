use super::*;
use crate::active::ActiveBody;
use crate::resource::Reservoir;
use crate::resource::ResourceType;
use glam::DMat3;

const FUEL: ResourceType = ResourceType(0);
const WATER_RHO: f64 = 1025.0;
const AIR_RHO: f64 = 1.225;

/// One thruster on one tank, thrust along +Z (forward), mounted at the origin.
fn single(fuel: f64, max_thrust: f64, max_draw: f64) -> MarinePropulsion {
    MarinePropulsion {
        graph: ResourceGraph {
            reservoirs: vec![Reservoir::new(FUEL, fuel, fuel.max(1.0))],
            ..Default::default()
        },
        thrusters: vec![MarineThruster {
            tank: ReservoirId(0),
            max_thrust,
            reference_density: WATER_RHO,
            max_draw,
            mount: DVec3::ZERO,
            axis: DVec3::Z,
        }],
        commands: vec![ThrusterCommand::default()],
        last_thrust: 0.0,
    }
}

/// A medium with an ocean of `WATER_RHO` below the surface and air above (so the
/// altitude sign selects the medium).
fn earthlike() -> FluidMedium {
    FluidMedium::EARTHLIKE
}

// --- Invariant: thrust scales with medium density, zero in vacuum ---

#[test]
fn thrust_scales_with_density_full_in_water_negligible_in_air_zero_in_vacuum() {
    let t = MarineThruster {
        tank: ReservoirId(0),
        max_thrust: 10_000.0,
        reference_density: WATER_RHO,
        max_draw: 1.0,
        mount: DVec3::ZERO,
        axis: DVec3::Z,
    };
    let water = t.thrust(1.0, WATER_RHO);
    let air = t.thrust(1.0, AIR_RHO);
    let vac = t.thrust(1.0, 0.0);
    assert!(
        (water - 10_000.0).abs() < 1e-9,
        "full thrust at reference density"
    );
    assert_eq!(vac, 0.0, "exactly zero in vacuum");
    assert!(
        air.abs() < 0.01 * water,
        "air thrust is a negligible fraction of water: {air} vs {water}"
    );
    // Denser-than-reference does not exceed max (clamped factor).
    assert!((t.thrust(1.0, 2.0 * WATER_RHO) - 10_000.0).abs() < 1e-9);
    // Linear in throttle.
    assert!((t.thrust(0.5, WATER_RHO) - 5_000.0).abs() < 1e-9);
    // Reverse flips the sign.
    assert!((t.thrust(-1.0, WATER_RHO) + 10_000.0).abs() < 1e-9);
    // A degenerate reference density is inert, not a panic.
    let bad = MarineThruster {
        reference_density: 0.0,
        ..t
    };
    assert_eq!(bad.thrust(1.0, WATER_RHO), 0.0);
}

// --- Required behaviour: drive + flame-out + rationing through thrust_step ---

/// A thruster a few metres under the surface (so the medium samples as water)
/// drives forward; lifting it clear (in air) develops essentially nothing.
#[test]
fn thrust_step_drives_in_water_and_not_in_air() {
    let mut p = single(1_000.0, 8_000.0, 1.0);
    p.commands[0].throttle = 1.0;
    let medium = earthlike();
    let r = FluidMedium::EARTHLIKE; // for clarity
    let _ = r;
    let surface = 600_000.0;
    // Body 3 m below the surface (mount at origin ⇒ the thruster is submerged).
    let under = DVec3::new(0.0, surface - 3.0, 0.0);
    let (f_w, _) = p.thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 0.1);
    assert!(f_w.z > 0.0, "drives forward (+Z) in water: {f_w:?}");
    assert!(
        (f_w.length() - 8_000.0).abs() < 1.0,
        "full thrust submerged"
    );
    // Body 3 m above the surface (thruster in air).
    let above = DVec3::new(0.0, surface + 3.0, 0.0);
    let (f_a, _) = p.thrust_step(&medium, surface, above, DQuat::IDENTITY, DVec3::ZERO, 0.1);
    assert!(
        f_a.length() < 0.01 * f_w.length(),
        "negligible thrust clear of the water: {f_a:?}"
    );
}

#[test]
fn flame_out_when_tank_empty_then_coasts() {
    let mut p = single(0.5, 8_000.0, 1.0); // 0.5 s of fuel at full throttle
    p.commands[0].throttle = 1.0;
    let medium = earthlike();
    let surface = 600_000.0;
    let under = DVec3::new(0.0, surface - 3.0, 0.0);
    let mut last = 0.0;
    for _ in 0..200 {
        last = p
            .thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 0.01)
            .0
            .length();
    }
    assert!(p.fuel() >= 0.0, "never negative");
    assert!(p.fuel() < 1e-6, "tank drained");
    let (f, _) = p.thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 0.01);
    assert_eq!(f.length(), 0.0, "flamed out; last nonzero was {last}");
    assert_eq!(p.last_thrust, 0.0);
}

#[test]
fn shared_tank_rations_proportionally() {
    // Two thrusters on one tank, only enough fuel for part of the combined demand.
    let mut p = single(0.3, 8_000.0, 1.0);
    let second = p.thrusters[0];
    p.thrusters.push(second);
    p.commands.push(ThrusterCommand::default());
    p.commands[0].throttle = 1.0;
    p.commands[1].throttle = 1.0;
    let medium = earthlike();
    let surface = 600_000.0;
    let under = DVec3::new(0.0, surface - 3.0, 0.0);
    // Demand over 1 s = (1 + 1) = 2 units; only 0.3 available → tank empties, not over-drawn.
    let _ = p.thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 1.0);
    assert!(p.fuel().abs() < 1e-9, "tank emptied, not over-drawn");
}

// --- Steering: differential thrust yields a yaw moment ---

#[test]
fn differential_thrust_makes_a_yaw_moment_equal_thrust_does_not() {
    // Port/starboard thrusters at ±X, thrust along +Z.
    let mut p = single(10_000.0, 8_000.0, 1.0);
    p.thrusters[0].mount = DVec3::new(1.5, 0.0, -2.0); // starboard
    let mut port = p.thrusters[0];
    port.mount = DVec3::new(-1.5, 0.0, -2.0);
    p.thrusters.push(port);
    p.commands.push(ThrusterCommand::default());
    let medium = earthlike();
    let surface = 600_000.0;
    let under = DVec3::new(0.0, surface - 3.0, 0.0);

    // Equal forward thrust: pure forward force, ~zero yaw.
    p.drive(1.0, 0.0);
    let (f, tq) = p.thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 0.1);
    assert!(f.z > 0.0, "net forward");
    assert!(tq.y.abs() < 1e-6, "no yaw from symmetric thrust: {tq:?}");

    // Turn: differential throttle ⇒ a yaw couple about up (+Y).
    p.drive(0.5, 0.5);
    let (_f2, tq2) = p.thrust_step(&medium, surface, under, DQuat::IDENTITY, DVec3::ZERO, 0.1);
    assert!(tq2.y.abs() > 1e-3, "differential thrust yaws: {tq2:?}");
}

// --- The wrench actually accelerates a body (closes the loop) ---

#[test]
fn thrust_accelerates_a_floating_body_forward() {
    let mut p = single(1e6, 8_000.0, 0.1);
    p.commands[0].throttle = 1.0;
    let medium = earthlike();
    let surface = 600_000.0;
    let mut body = ActiveBody::new(
        DVec3::new(0.0, surface - 3.0, 0.0),
        DVec3::ZERO,
        1_000.0,
        DMat3::IDENTITY,
    );
    let dt = 0.01;
    for _ in 0..200 {
        let (f, tq) = p.thrust_step(
            &medium,
            surface,
            body.position,
            body.orientation,
            DVec3::ZERO,
            dt,
        );
        body.integrate_wrench(f, tq, dt);
    }
    assert!(
        body.velocity.z > 0.0,
        "accelerated forward: {:?}",
        body.velocity
    );
    assert!(body.velocity.is_finite());
}

#[test]
fn drive_clamps_and_sets_per_side() {
    let mut p = single(10.0, 8_000.0, 1.0);
    p.thrusters[0].mount = DVec3::new(1.0, 0.0, 0.0);
    let mut port = p.thrusters[0];
    port.mount = DVec3::new(-1.0, 0.0, 0.0);
    p.thrusters.push(port);
    p.commands.push(ThrusterCommand::default());
    p.drive(2.0, 0.0); // over-range forward clamps to 1
    assert!((p.commands[0].throttle - 1.0).abs() < 1e-9);
    assert!((p.commands[1].throttle - 1.0).abs() < 1e-9);
    p.drive(0.0, 1.0);
    assert!(
        p.commands[0].throttle > 0.0 && p.commands[1].throttle < 0.0,
        "opposite sides"
    );
}

#[test]
fn fuel_fraction_tracks_the_tanks() {
    let p = single(500.0, 8_000.0, 1.0); // capacity 500
    assert!((p.fuel_fraction() - 1.0).abs() < 1e-9);
    let empty = single(0.0, 8_000.0, 1.0);
    assert_eq!(empty.fuel_fraction(), 0.0);
}

#[test]
fn marine_round_trips_through_serde() {
    let mut p = single(1_000.0, 8_000.0, 1.0);
    p.commands[0].throttle = 0.6;
    let json = serde_json::to_string(&p).unwrap();
    let back: MarinePropulsion = serde_json::from_str(&json).unwrap();
    assert_eq!(p, back);
}

// --- WI 725: the rudder ---

/// A stern rudder (aft of the CoM, low, forward +Z), deflected hard over.
fn rudder() -> Rudder {
    Rudder {
        mount: DVec3::new(0.0, -0.5, -2.0),
        forward: DVec3::Z,
        area: 0.4,
        slope: 6.0,
        max_angle: 0.5,
        angle: 0.0,
    }
}

#[test]
fn rudder_yaw_scales_with_speed_and_is_zero_at_rest() {
    let mut r = rudder();
    r.set_turn(1.0); // hard over
    let m = earthlike();
    let surface = 600_000.0;
    let pos = DVec3::new(0.0, surface - 3.0, 0.0); // rudder submerged
                                                   // At rest: no flow ⇒ no steering.
    let (_, t0) = r.wrench(&m, surface, pos, DQuat::IDENTITY, DVec3::ZERO, DVec3::ZERO);
    assert_eq!(t0, DVec3::ZERO);
    // Underway: a real yaw moment (dominant about up = +Y here), growing with v².
    let (_, t1) = r.wrench(
        &m,
        surface,
        pos,
        DQuat::IDENTITY,
        DVec3::new(0.0, 0.0, 3.0),
        DVec3::ZERO,
    );
    let (_, t2) = r.wrench(
        &m,
        surface,
        pos,
        DQuat::IDENTITY,
        DVec3::new(0.0, 0.0, 6.0),
        DVec3::ZERO,
    );
    assert!(t1.length() > 0.0, "underway the rudder steers");
    assert!(
        t1.y.abs() > t1.x.abs() && t1.y.abs() > t1.z.abs(),
        "yaw (about up) dominates: {t1:?}"
    );
    assert!(
        (t2.length() - 4.0 * t1.length()).abs() < 1e-6 * t2.length(),
        "v² scaling: {} vs {}",
        t1.length(),
        t2.length()
    );
}

#[test]
fn rudder_negligible_out_of_the_water_and_zero_in_vacuum() {
    let mut r = rudder();
    r.set_turn(1.0);
    let m = earthlike();
    let surface = 600_000.0;
    let vel = DVec3::new(0.0, 0.0, 6.0);
    // Submerged: a strong bite.
    let under = DVec3::new(0.0, surface - 3.0, 0.0);
    let (fw, _) = r.wrench(&m, surface, under, DQuat::IDENTITY, vel, DVec3::ZERO);
    // In air: density-scaled like the screw ⇒ a negligible fraction of the water bite.
    let above = DVec3::new(0.0, surface + 5.0, 0.0);
    let (fa, _) = r.wrench(&m, surface, above, DQuat::IDENTITY, vel, DVec3::ZERO);
    assert!(fw.length() > 0.0);
    assert!(
        fa.length() < 0.01 * fw.length(),
        "negligible bite in air: air {} vs water {}",
        fa.length(),
        fw.length()
    );
    // True vacuum: exactly zero.
    let (fv, tv) = r.wrench(
        &FluidMedium::VACUUM,
        surface,
        under,
        DQuat::IDENTITY,
        vel,
        DVec3::ZERO,
    );
    assert_eq!(fv, DVec3::ZERO);
    assert_eq!(tv, DVec3::ZERO);
}

#[test]
fn rudder_deflection_sign_and_reverse_flip_the_yaw() {
    let m = earthlike();
    let surface = 600_000.0;
    let pos = DVec3::new(0.0, surface - 3.0, 0.0);
    let fwd = DVec3::new(0.0, 0.0, 6.0);
    let yaw = |angle: f64, vel: DVec3| {
        let mut r = rudder();
        r.angle = angle;
        r.wrench(&m, surface, pos, DQuat::IDENTITY, vel, DVec3::ZERO)
            .1
            .y
    };
    // Opposite deflections ⇒ opposite yaw.
    assert!(
        yaw(0.4, fwd) * yaw(-0.4, fwd) < 0.0,
        "deflection sign sets yaw"
    );
    // Same deflection in reverse ⇒ opposite yaw to forward.
    let rev = DVec3::new(0.0, 0.0, -6.0);
    assert!(
        yaw(0.4, fwd) * yaw(0.4, rev) < 0.0,
        "reverse flips the steering"
    );
}

#[test]
fn rudder_steers_a_coasting_body_no_power() {
    // A body coasting forward with a deflected rudder gains yaw — no engine, no resource.
    let mut r = rudder();
    r.set_turn(1.0);
    let m = earthlike();
    let surface = 600_000.0;
    let mut body = ActiveBody::new(
        DVec3::new(0.0, surface - 3.0, 0.0),
        DVec3::new(0.0, 0.0, 6.0),
        1_000.0,
        DMat3::IDENTITY,
    );
    for _ in 0..50 {
        let (f, t) = r.wrench(
            &m,
            surface,
            body.position,
            body.orientation,
            body.velocity,
            DVec3::ZERO,
        );
        body.integrate_wrench(f, t, 0.01);
    }
    assert!(
        body.angular_velocity().length() > 0.0,
        "the coasting hull turned under rudder alone: {:?}",
        body.angular_velocity()
    );
    assert!(body.velocity.is_finite() && body.angular_velocity().is_finite());
}

#[test]
fn rudder_round_trips_through_serde() {
    let mut r = rudder();
    r.set_turn(0.5);
    let json = serde_json::to_string(&r).unwrap();
    let back: Rudder = serde_json::from_str(&json).unwrap();
    assert_eq!(r, back);
}
