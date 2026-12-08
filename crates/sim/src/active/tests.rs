use super::*;
use crate::orbit::Orbit;
use crate::voxel::{Material, Thermal, Voxel, VoxelCraft};
use glam::{DVec2, IVec3};
use std::f64::consts::TAU;

fn test_orbit() -> Orbit {
    Orbit::from_state(1.0, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.1), 0.0).unwrap()
}

fn body_on(orbit: &Orbit) -> ActiveBody {
    let (p, v) = orbit.position_velocity(0.0);
    ActiveBody::new(
        DVec3::new(p.x, p.y, 0.0),
        DVec3::new(v.x, v.y, 0.0),
        1.0,
        DMat3::IDENTITY,
    )
}

#[test]
fn tracks_analytic_orbit_over_one_period() {
    let orbit = test_orbit();
    let mut body = body_on(&orbit);
    let mu = 1.0;
    let period = TAU * (orbit.semi_major_axis.powi(3) / mu).sqrt();
    let steps = (period / FIXED_DT) as u32;

    let mut t = 0.0;
    let mut max_err = 0.0_f64;
    for _ in 0..steps {
        body.step(mu, FIXED_DT);
        t += FIXED_DT;
        let (apos, _) = orbit.position_velocity(t);
        max_err = max_err.max((body.position.truncate() - apos).length());
    }
    assert!(
        max_err < 1e-2,
        "max position error over one orbit: {max_err}"
    );
}

#[test]
fn energy_and_momentum_bounded_over_many_orbits() {
    let orbit = test_orbit();
    let mut body = body_on(&orbit);
    let mu = 1.0;
    let e0 = body.specific_energy(mu);
    let l0 = body.specific_angular_momentum();

    let mut max_e_drift = 0.0_f64;
    let mut max_l_drift = 0.0_f64;
    for _ in 0..20_000 {
        body.step(mu, FIXED_DT);
        max_e_drift = max_e_drift.max(body.energy_drift(mu, e0));
        max_l_drift = max_l_drift.max(body.angular_momentum_drift(l0));
    }
    // ~50 orbits: energy oscillates within a small bound, momentum ~exact.
    assert!(max_e_drift < 1e-2, "energy drift unbounded: {max_e_drift}");
    assert!(
        max_l_drift < 1e-9,
        "angular momentum not conserved: {max_l_drift}"
    );
}

#[test]
fn torque_free_rotation_conserves_momentum_and_unit_quaternion() {
    // No gravity (mu = 0): isolate rotation. Asymmetric inertia, spinning.
    let inertia = DMat3::from_cols(
        DVec3::new(2.0, 0.0, 0.0),
        DVec3::new(0.0, 3.0, 0.0),
        DVec3::new(0.0, 0.0, 5.0),
    );
    let mut body = ActiveBody::new(DVec3::new(5.0, 0.0, 0.0), DVec3::ZERO, 1.0, inertia)
        .with_angular_velocity(DVec3::new(0.3, 0.1, 0.2));
    let l0 = body.angular_momentum;

    for _ in 0..2_000 {
        body.step(0.0, FIXED_DT);
    }
    // Angular momentum conserved (exact, by construction) and quaternion unit.
    assert!((body.angular_momentum - l0).length() < 1e-12);
    assert!((body.orientation.length() - 1.0).abs() < 1e-9);
    // The body actually rotated away from the identity.
    assert!(body.orientation.dot(DQuat::IDENTITY).abs() < 0.999);
}

#[test]
fn integration_is_deterministic() {
    let orbit = test_orbit();
    let mut a = body_on(&orbit);
    let mut b = body_on(&orbit);
    for _ in 0..500 {
        a.step(1.0, FIXED_DT);
        b.step(1.0, FIXED_DT);
    }
    assert_eq!(a.position, b.position);
    assert_eq!(a.velocity, b.velocity);
}

/// WI 527: the symplectic integrator's conservation invariants hold at **SI /
/// planetary scale** too (relative tolerances). A low-Earth-orbit circular state
/// integrated for several minutes keeps energy bounded and momentum ~exact.
#[test]
fn si_scale_active_conserves_energy_and_momentum() {
    const MU_SI: f64 = 3.986e14;
    let r0 = 6_560_000.0;
    let v_circ = (MU_SI / r0).sqrt();
    let mut body = ActiveBody::new(
        DVec3::new(r0, 0.0, 0.0),
        DVec3::new(0.0, v_circ, 0.0),
        1.0,
        DMat3::IDENTITY,
    );
    let e0 = body.specific_energy(MU_SI);
    let l0 = body.specific_angular_momentum();
    let mut max_e_rel = 0.0_f64;
    let mut max_l_rel = 0.0_f64;
    // ~5 minutes of flight at the fixed step.
    for _ in 0..20_000 {
        body.step(MU_SI, FIXED_DT);
        max_e_rel = max_e_rel.max((body.specific_energy(MU_SI) - e0).abs() / e0.abs());
        max_l_rel = max_l_rel.max((body.specific_angular_momentum() - l0).length() / l0.length());
    }
    assert!(
        max_e_rel < 1e-6,
        "relative energy drift bounded at SI scale: {max_e_rel}"
    );
    assert!(
        max_l_rel < 1e-9,
        "angular momentum ~conserved at SI scale: {max_l_rel}"
    );
}

#[test]
fn warp_is_capped() {
    let orbit = test_orbit();
    let mut body = body_on(&orbit);
    // A huge elapsed time integrates only up to the cap.
    let n = body.advance(1.0, 1_000.0, FIXED_DT, MAX_SUBSTEPS);
    assert_eq!(n, MAX_SUBSTEPS);
}

#[test]
fn from_mass_properties_uses_voxel_inertia() {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material {
            density: 1_000.0,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    });
    let mp = craft.mass_properties().unwrap();
    let body = ActiveBody::from_mass_properties(DVec3::ZERO, DVec3::ZERO, &mp);
    assert!((body.mass - mp.mass).abs() < 1e-9);
    assert!((body.inertia.col(0).x - mp.inertia.col(0).x).abs() < 1e-9);
}

#[test]
fn gravity_singularity_and_degenerate_inertia_are_guarded() {
    // Gravity at the centre is zero, not non-finite.
    assert_eq!(gravity_accel(DVec3::ZERO, 1.0), DVec3::ZERO);
    // A body with singular (zero) inertia has zero angular velocity, no NaN.
    let body = ActiveBody::new(DVec3::new(1.0, 0.0, 0.0), DVec3::ZERO, 5.0, DMat3::ZERO)
        .with_angular_velocity(DVec3::new(1.0, 1.0, 1.0));
    assert_eq!(body.angular_velocity(), DVec3::ZERO);
}

#[test]
fn plugin_advances_without_panic() {
    let mut app = App::new();
    app.add_plugins(bevy_time::TimePlugin);
    app.insert_resource(SimClock::default());
    app.add_plugins(ActivePlugin { mu: 1.0 });
    let orbit = test_orbit();
    app.world_mut().spawn(body_on(&orbit));
    app.update();
    app.update();
}
