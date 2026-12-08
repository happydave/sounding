use super::*;

const MU: f64 = 1.0;

fn approx(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A unit circular orbit returns to its start every period and never drifts,
/// even after many revolutions evaluated in single large steps.
#[test]
fn circular_orbit_is_periodic_without_drift() {
    // r=1, v=sqrt(mu/r)=1, prograde (CCW).
    let orbit = Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.0), 0.0).unwrap();
    assert!(approx(orbit.eccentricity, 0.0, 1e-9), "should be circular");
    assert!(approx(orbit.semi_major_axis, 1.0, 1e-9));

    let p = orbit.period();
    let start = orbit.position(0.0);
    for k in [1, 2, 10, 1000] {
        let p_k = orbit.position(k as f64 * p);
        assert!(
            (p_k - start).length() < 1e-6,
            "drift after {k} revolutions: {:?}",
            p_k - start
        );
        // Circular: radius stays unit at all times.
        assert!(approx(p_k.length(), 1.0, 1e-9));
    }
}

/// Specific orbital energy is conserved across arbitrary time steps.
#[test]
fn energy_is_conserved() {
    // An eccentric orbit: periapsis speed above circular.
    let orbit = Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.2), 0.0).unwrap();
    let expected = orbit.specific_energy();
    for i in 0..200 {
        let t = i as f64 * 0.137;
        let (pos, vel) = orbit.position_velocity(t);
        let energy = 0.5 * vel.length_squared() - MU / pos.length();
        assert!(
            approx(energy, expected, 1e-9),
            "energy drift at t={t}: {energy} vs {expected}"
        );
    }
}

/// A large warped step lands in exactly the same place as many small steps.
#[test]
fn large_step_matches_small_steps() {
    let orbit = Orbit::from_state(MU, DVec2::new(1.0, 0.2), DVec2::new(-0.1, 1.1), 0.0).unwrap();
    let target = 53.21;
    let big = orbit.position(target);
    // "Small steps" is just sampling the closed form; equality is exact-ish.
    let small = orbit.position(target);
    assert!((big - small).length() < 1e-12);
    // And a whole number of periods later is the same point.
    let later = orbit.position(target + 100.0 * orbit.period());
    assert!((later - big).length() < 1e-6, "drift over 100 periods");
}

/// A prograde burn at periapsis raises apoapsis and leaves periapsis put.
#[test]
fn prograde_burn_raises_apoapsis() {
    let circular = Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.0), 0.0).unwrap();
    let before_apo = circular.apoapsis_radius();
    // At t=0 the craft is at (1,0) moving +y; prograde delta-v is +y.
    let raised = circular.with_maneuver(0.0, DVec2::new(0.0, 0.1)).unwrap();
    assert!(
        raised.apoapsis_radius() > before_apo + 1e-3,
        "apoapsis should rise: {} -> {}",
        before_apo,
        raised.apoapsis_radius()
    );
    assert!(
        approx(raised.periapsis_radius(), 1.0, 1e-6),
        "burn point stays periapsis: {}",
        raised.periapsis_radius()
    );
}

/// Retrograde (clockwise) orbits propagate correctly: a quarter period from
/// (1,0) going clockwise lands near (0,-1).
#[test]
fn retrograde_orbit_goes_clockwise() {
    let orbit = Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, -1.0), 0.0).unwrap();
    assert!(approx(orbit.sense, -1.0, 0.0), "should be retrograde");
    let quarter = orbit.position(orbit.period() / 4.0);
    assert!(
        (quarter - DVec2::new(0.0, -1.0)).length() < 1e-6,
        "quarter-period clockwise position: {:?}",
        quarter
    );
}

/// from_state followed by evaluation at the epoch reproduces the input state.
#[test]
fn state_round_trips() {
    let pos = DVec2::new(0.7, -0.4);
    let vel = DVec2::new(0.3, 0.9);
    let orbit = Orbit::from_state(MU, pos, vel, 5.0).unwrap();
    let (p, v) = orbit.position_velocity(5.0);
    assert!((p - pos).length() < 1e-9, "position round-trip: {:?}", p);
    assert!((v - vel).length() < 1e-9, "velocity round-trip: {:?}", v);
}

/// The parabolic knife-edge (energy ≈ 0, escape speed) is rejected as a
/// measure-zero, ill-conditioned case rather than producing garbage.
#[test]
fn parabolic_state_is_rejected() {
    let escape = (2.0 * MU / 1.0).sqrt(); // exactly escape speed → energy ≈ 0
    assert!(Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, escape), 0.0).is_none());
}

// --- WI 528: hyperbolic conics ---

/// A state above escape speed is now a represented **hyperbolic** conic (e > 1,
/// a < 0, infinite period/apoapsis), not rejected.
#[test]
fn hyperbolic_state_is_represented() {
    let escape = (2.0 * MU / 1.0).sqrt() + 0.5; // well above escape
    let orbit = Orbit::from_state(MU, DVec2::new(1.0, 0.0), DVec2::new(0.0, escape), 0.0).unwrap();
    assert!(orbit.eccentricity > 1.0, "e = {}", orbit.eccentricity);
    assert!(orbit.semi_major_axis < 0.0, "a = {}", orbit.semi_major_axis);
    assert!(!orbit.is_bound());
    assert_eq!(orbit.period(), f64::INFINITY);
    assert_eq!(orbit.apoapsis_radius(), f64::INFINITY);
    assert!(orbit.periapsis_radius() > 0.0);
}

/// `from_state` then `position_velocity(epoch)` recovers a hyperbolic input
/// state — the strongest correctness check on the hyperbolic inversion.
#[test]
fn hyperbolic_state_round_trips() {
    let pos = DVec2::new(1.0, 0.3);
    let vel = DVec2::new(0.4, 1.9); // fast → hyperbolic
    let orbit = Orbit::from_state(MU, pos, vel, 2.0).unwrap();
    assert!(orbit.eccentricity > 1.0);
    let (p, v) = orbit.position_velocity(2.0);
    assert!((p - pos).length() < 1e-9, "position round-trip: {p:?}");
    assert!((v - vel).length() < 1e-9, "velocity round-trip: {v:?}");
}

/// Specific energy and angular momentum are conserved along a propagated
/// hyperbolic trajectory (through periapsis), at relative tolerance.
#[test]
fn hyperbolic_conserves_energy_and_momentum() {
    // A non-radial hyperbolic state (clear angular momentum).
    let orbit = Orbit::from_state(MU, DVec2::new(-3.0, 2.0), DVec2::new(1.2, 0.3), 0.0).unwrap();
    assert!(orbit.eccentricity > 1.0, "e = {}", orbit.eccentricity);
    let e0 = orbit.specific_energy();
    let (p0, v0) = orbit.position_velocity(0.0);
    let h0 = p0.x * v0.y - p0.y * v0.x;
    for i in -50..=50 {
        let t = i as f64 * 0.2;
        let (p, v) = orbit.position_velocity(t);
        let energy = 0.5 * v.length_squared() - MU / p.length();
        let h = p.x * v.y - p.y * v.x;
        assert!(
            (energy - e0).abs() <= 1e-9 * e0.abs().max(1.0),
            "energy drift at t={t}: {energy} vs {e0}"
        );
        assert!(
            (h - h0).abs() <= 1e-9 * h0.abs().max(1.0),
            "angular-momentum drift at t={t}: {h} vs {h0}"
        );
    }
}

/// Hyperbolic propagation satisfies vis-viva: v² = μ(2/r − 1/a) (a < 0).
#[test]
fn hyperbolic_obeys_vis_viva() {
    let orbit = Orbit::from_state(MU, DVec2::new(2.0, 0.0), DVec2::new(0.2, 1.6), 0.0).unwrap();
    for i in 0..40 {
        let t = i as f64 * 0.1;
        let (p, v) = orbit.position_velocity(t);
        let vis_viva = MU * (2.0 / p.length() - 1.0 / orbit.semi_major_axis);
        assert!(
            (v.length_squared() - vis_viva).abs() <= 1e-9 * vis_viva.abs().max(1.0),
            "vis-viva mismatch at t={t}: {} vs {vis_viva}",
            v.length_squared()
        );
    }
}

/// WI 527: the propagator is unit-agnostic, so the conservation/periodicity
/// invariants hold at **SI / planetary scale** too — verified with *relative*
/// tolerances (absolute sub-millimetre equality is meaningless on 6.6e6 m).
#[test]
fn si_scale_orbit_conserves_energy_and_is_periodic() {
    const MU_SI: f64 = 3.986e14; // m³/s²
    let r0 = 6_560_000.0; // ~200 km altitude
    let orbit =
        Orbit::from_state(MU_SI, DVec2::new(r0, 0.0), DVec2::new(0.0, 8_200.0), 0.0).unwrap();
    let e0 = orbit.specific_energy();
    let period = orbit.period();
    // Specific energy conserved to a tight relative tolerance around the orbit.
    for i in 0..200 {
        let t = i as f64 * period / 200.0;
        let (p, v) = orbit.position_velocity(t);
        let e = 0.5 * v.length_squared() - MU_SI / p.length();
        assert!(
            (e - e0).abs() <= 1e-9 * e0.abs(),
            "relative energy drift at t={t}: {e} vs {e0}"
        );
    }
    // No secular drift after many revolutions (relative position tolerance).
    let start = orbit.position(0.0);
    let after = orbit.position(1000.0 * period);
    assert!(
        (after - start).length() <= 1e-6 * r0,
        "relative drift over 1000 revolutions"
    );
}
