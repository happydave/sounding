use super::*;
use crate::collision::{craft_bounds, craft_collision_shape, ground_half_space};
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::IVec3;

fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::COMPOSITE,
    });
    c
}

#[test]
fn resting_craft_is_pushed_up_without_torque() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let mp = craft.mass_properties().unwrap();
    let ground = ground_half_space(0.0);
    let params = ContactParams::default();
    // CoM at y = 0.5 - d → the cell's 4 bottom corners penetrate by d.
    let d = 0.05;
    let body = ActiveBody::new(
        DVec3::new(0.0, 0.5 - d, 0.0),
        DVec3::ZERO,
        mp.mass,
        mp.inertia,
    );
    let (f, t) = ground_contact_wrench(
        &body,
        &shape,
        craft_bounds(&craft),
        mp.center_of_mass,
        &ground,
        &params,
    );
    assert!(f.y > 0.0, "pushed up");
    assert!(
        (f.y - 4.0 * params.normal_stiffness * d).abs() < 1e-6,
        "4 corners × k·d"
    );
    assert!(
        f.x.abs() < 1e-6 && f.z.abs() < 1e-6,
        "no lateral force at rest"
    );
    assert!(t.length() < 1e-6, "symmetric → no torque");
}

#[test]
fn friction_opposes_lateral_sliding() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let mp = craft.mass_properties().unwrap();
    let ground = ground_half_space(0.0);
    let params = ContactParams::default();
    let d = 0.05;
    let body = ActiveBody::new(
        DVec3::new(0.0, 0.5 - d, 0.0),
        DVec3::new(2.0, 0.0, 0.0), // sliding +x
        mp.mass,
        mp.inertia,
    );
    let (f, _) = ground_contact_wrench(
        &body,
        &shape,
        craft_bounds(&craft),
        mp.center_of_mass,
        &ground,
        &params,
    );
    assert!(f.x < 0.0, "friction opposes +x sliding");
    // Capped at μ·N.
    let n = 4.0 * params.normal_stiffness * d;
    assert!(f.x.abs() <= params.friction * n + 1e-6, "friction ≤ μ·N");
}

#[test]
fn clear_craft_has_no_contact_wrench() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let mp = craft.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::new(0.0, 10.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    let (f, t) = ground_contact_wrench(
        &body,
        &shape,
        craft_bounds(&craft),
        mp.center_of_mass,
        &ground_half_space(0.0),
        &ContactParams::default(),
    );
    assert_eq!(f, DVec3::ZERO);
    assert_eq!(t, DVec3::ZERO);
}

/// Net contact wrench on a body from gravity helper: `-g·m` along world Y.
fn weight(body: &ActiveBody, g: f64) -> DVec3 {
    DVec3::new(0.0, -g * body.mass, 0.0)
}

/// Total kinetic energy (translational + rotational) of a body.
fn kinetic_energy(body: &ActiveBody) -> f64 {
    0.5 * body.mass * body.velocity.length_squared()
        + 0.5 * body.angular_velocity().dot(body.angular_momentum)
}

#[test]
fn contact_force_is_equal_and_opposite() {
    // Two overlapping unit craft → the force on B is the negation of the force on A.
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let params = ContactParams::default();
    let a = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia);
    let b = ActiveBody::new(DVec3::new(0.6, 0.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    let ((fa, _), (fb, _)) = body_contact_wrench(
        &a,
        &shape,
        bounds,
        mp.center_of_mass,
        &b,
        &shape,
        bounds,
        mp.center_of_mass,
        &params,
    );
    assert!(fa.length() > 0.0, "overlap produces a force");
    assert!((fa + fb).length() < 1e-9, "Newton's third law: f_b = -f_a");
    assert!(fa.x < 0.0, "A (left) is pushed in −x, away from B");
}

#[test]
fn head_on_pair_separates_without_energy_injection() {
    // Two craft approach head-on in free space (no gravity); they collide and bounce apart,
    // and the pair's total kinetic energy does not increase (penalty is dissipative).
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let params = ContactParams::default();
    let dt = 0.004;
    let mut a = ActiveBody::new(
        DVec3::new(-2.0, 0.0, 0.0),
        DVec3::new(2.0, 0.0, 0.0),
        mp.mass,
        mp.inertia,
    );
    let mut b = ActiveBody::new(
        DVec3::new(2.0, 0.0, 0.0),
        DVec3::new(-2.0, 0.0, 0.0),
        mp.mass,
        mp.inertia,
    );
    let ke_before = kinetic_energy(&a) + kinetic_energy(&b);
    for _ in 0..6_000 {
        let (wa, wb) =
            body_contact_wrench(&a, &shape, bounds, com, &b, &shape, bounds, com, &params);
        a.integrate_wrench(wa.0, wa.1, dt);
        b.integrate_wrench(wb.0, wb.1, dt);
    }
    let ke_after = kinetic_energy(&a) + kinetic_energy(&b);
    // They bounced: each CoM velocity reversed sign.
    assert!(a.velocity.x < -0.01, "A reversed: {}", a.velocity.x);
    assert!(b.velocity.x > 0.01, "B reversed: {}", b.velocity.x);
    // Separated, no interpenetration runaway.
    assert!(
        (b.position.x - a.position.x) > 1.0,
        "separated: gap {}",
        b.position.x - a.position.x
    );
    // No energy injection.
    assert!(
        ke_after <= ke_before + 1e-6,
        "energy not injected: before={ke_before}, after={ke_after}"
    );
    assert!(a.position.is_finite() && b.position.is_finite());
}

#[test]
fn stack_of_two_craft_rests_stably() {
    // B rests on the ground; A rests on B. Released slightly high, the stack settles and
    // stays stacked, finite, near-stationary — penalty stacking is stable.
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let ground = ground_half_space(0.0);
    let params = ContactParams::default();
    let g = 9.81;
    let dt = 0.004;
    let mut bottom = ActiveBody::new(DVec3::new(0.0, 1.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    let mut top = ActiveBody::new(DVec3::new(0.0, 2.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    for _ in 0..8_000 {
        // Top↔bottom (top is body A so its out-normal points up, off the bottom).
        let ((fa_t, ta_t), (fb_t, tb_t)) = body_contact_wrench(
            &top, &shape, bounds, com, &bottom, &shape, bounds, com, &params,
        );
        // Bottom↔ground.
        let (fg, tg) = ground_contact_wrench(&bottom, &shape, bounds, com, &ground, &params);
        top.integrate_wrench(fa_t + weight(&top, g), ta_t, dt);
        bottom.integrate_wrench(fb_t + fg + weight(&bottom, g), tb_t + tg, dt);
    }
    assert!(
        top.velocity.length() < 0.05,
        "top settled: v={}",
        top.velocity.length()
    );
    assert!(
        bottom.velocity.length() < 0.05,
        "bottom settled: v={}",
        bottom.velocity.length()
    );
    // Bottom resting just above the ground; top resting just above the bottom.
    assert!(
        bottom.position.y > 0.40 && bottom.position.y <= 0.5,
        "bottom: {}",
        bottom.position.y
    );
    assert!(
        top.position.y > 1.40 && top.position.y <= 1.5,
        "top: {}",
        top.position.y
    );
    let gap = top.position.y - bottom.position.y;
    assert!(gap > 0.95 && gap <= 1.0, "no interpenetration: gap={gap}");
    assert!(top.position.is_finite() && bottom.position.is_finite());
}

#[test]
fn body_contact_is_deterministic() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let params = ContactParams::default();
    let dt = 0.004;
    let run = || {
        let mut a = ActiveBody::new(
            DVec3::new(-1.0, 0.1, 0.0),
            DVec3::new(1.5, 0.0, 0.0),
            mp.mass,
            mp.inertia,
        );
        let mut b = ActiveBody::new(DVec3::new(1.0, 0.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
        for _ in 0..2_000 {
            let (wa, wb) =
                body_contact_wrench(&a, &shape, bounds, com, &b, &shape, bounds, com, &params);
            a.integrate_wrench(wa.0, wa.1, dt);
            b.integrate_wrench(wb.0, wb.1, dt);
        }
        (a.position, a.velocity, b.position, b.velocity)
    };
    assert_eq!(run(), run());
}

#[test]
fn a_wedge_dropped_hypotenuse_down_settles_on_that_face() {
    // WI 837 AC (dynamic half): a single-wedge craft dropped hypotenuse-down
    // comes to rest ON the hypotenuse — resting CoM height 1/(3√2) ≈ 0.2357
    // (the centroid's distance to the y = z plane; plan-derived), not the
    // 0.5 cube rest — with the orientation essentially unchanged (no
    // phantom-corner tip: the empty cube corners sit 1/√2 below the resting
    // face and must never touch).
    use crate::shape::{FillMode, Form, ShapedCell};
    let mut craft = unit_craft();
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let ground = ground_half_space(0.0);
    let params = ContactParams::default();
    let q = DQuat::from_axis_angle(DVec3::X, (-135.0_f64).to_radians());
    let g = 9.81;
    let dt = 0.004;
    let mut body = ActiveBody::new(DVec3::new(0.0, 1.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    body.orientation = q;
    for _ in 0..6_000 {
        let weight = DVec3::new(0.0, -g * body.mass, 0.0);
        let (cf, ct) =
            ground_contact_wrench(&body, &shape, bounds, mp.center_of_mass, &ground, &params);
        body.integrate_wrench(weight + cf, ct, dt);
    }
    let rest = 1.0 / (3.0 * 2.0_f64.sqrt()); // ≈ 0.2357
    assert!(
        body.velocity.length() < 0.05,
        "came to rest: v={}",
        body.velocity.length()
    );
    assert!(
        body.position.y > rest - 0.1 && body.position.y <= rest + 1e-6,
        "resting on the hypotenuse (CoM ≈ {rest:.4}): y={}",
        body.position.y
    );
    assert!(
        body.orientation.dot(q).abs() > 0.999,
        "no phantom-corner tip: q·q0 = {}",
        body.orientation.dot(q).abs()
    );
}

#[test]
fn craft_dropped_under_gravity_settles_to_rest() {
    // Isolate collision: constant gravity + the contact wrench through integrate_wrench.
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let mp = craft.mass_properties().unwrap();
    let ground = ground_half_space(0.0);
    let params = ContactParams::default();
    let g = 9.81;
    let dt = 0.004;
    let mut body = ActiveBody::new(DVec3::new(0.0, 2.0, 0.0), DVec3::ZERO, mp.mass, mp.inertia);
    for _ in 0..6_000 {
        let weight = DVec3::new(0.0, -g * body.mass, 0.0);
        let (cf, ct) =
            ground_contact_wrench(&body, &shape, bounds, mp.center_of_mass, &ground, &params);
        body.integrate_wrench(weight + cf, ct, dt);
    }
    // Settled: nearly stationary, resting just above the ground (CoM ≈ 0.5 − small sink).
    assert!(
        body.velocity.length() < 0.05,
        "came to rest: v={}",
        body.velocity.length()
    );
    assert!(
        body.position.y > 0.40 && body.position.y <= 0.5,
        "resting near the surface: y={}",
        body.position.y
    );
    assert!(body.position.is_finite());
}

/// One ground contact pressed 1 mm in, sliding along +x at `speed` (WI 3067).
fn sliding_contact(speed: f64, params: &ContactParams) -> (DVec3, f64) {
    let depth = 1.0e-3;
    let f = penalty_contact_force(DVec3::Y, depth, DVec3::new(speed, 0.0, 0.0), params)
        .expect("pressed in, so pushed out");
    (f, params.normal_stiffness * depth)
}

#[test]
fn default_friction_is_the_regularised_coulomb_force() {
    let params = ContactParams::default();
    for speed in [0.0, 1.0e-4, 1.0e-2, 1.0] {
        let (f, n) = sliding_contact(speed, &params);
        let v_t = DVec3::new(speed, 0.0, 0.0);
        let expected = -(params.friction * n) * v_t / (v_t.length() + FRICTION_V_EPS);
        assert_eq!(
            f.x, expected.x,
            "default friction changed at |v_t| = {speed}"
        );
        assert_eq!(f.y, n, "normal force at |v_t| = {speed}");
        assert_eq!(f.z, 0.0);
    }
}

#[test]
fn slip_damping_caps_friction_at_low_slip_only() {
    let base = ContactParams::default();
    let n = base.normal_stiffness * 1.0e-3;
    // At 1 mm/s the regularised slope is μN/(2ε); a cap a hundredth of that binds.
    let slope = 0.01 * base.friction * n / (2.0 * FRICTION_V_EPS);
    let params = ContactParams {
        slip_damping: slope,
        ..base
    };

    let (f, _) = sliding_contact(1.0e-3, &params);
    assert!(
        (f.x + slope * 1.0e-3).abs() <= 1e-12 * slope,
        "below the knee friction is the damper −s·v_t: {} N, expected {} N",
        f.x,
        -slope * 1.0e-3
    );

    // Far above the knee the regularised Coulomb force is the smaller and stands, below μN.
    let fast = 10.0;
    let (f, _) = sliding_contact(fast, &params);
    let coulomb = -(base.friction * n) * fast / (fast + FRICTION_V_EPS);
    assert_eq!(f.x, coulomb, "Coulomb friction at high slip");
    assert!(f.x.abs() < base.friction * n);

    for speed in [1.0e-3, fast] {
        let (f, n) = sliding_contact(speed, &params);
        assert!(f.x < 0.0, "friction opposes the slip at {speed} m/s");
        assert_eq!(f.y, n, "the cap leaves the normal force alone");
        assert_eq!(f.z, 0.0);
    }

    let (f, _) = sliding_contact(0.0, &params);
    assert_eq!(f.x, 0.0, "no slip, no friction");
}

/// The procedural 2³ composite cube at 1 m cells (the land and collide scenes' craft).
fn two_cube() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    c
}

#[test]
fn a_body_caps_its_friction_slope_from_its_lever_mass_and_points() {
    let cube = two_cube();
    // 12,800 kg; I_min = m·(2² + 2²)/12; the farthest vertex at √3 from the CoM; 4 boxes on a face.
    let m = 12_800.0;
    let m_eff = 1.0 / (1.0 / m + 3.0 / (m * 8.0 / 12.0));
    let n = 16.0;
    for dt in [0.004, 1.0 / 1920.0] {
        let s = body_slip_damping(m, &cube, dt);
        let want = SLIP_BOUND * m_eff / (n * dt);
        assert!(
            (s - want).abs() <= 1e-12 * want,
            "cap {s} at dt {dt}, expected {want} (m_eff {m_eff}, n {n})"
        );
        let correction = n * s * dt / m_eff;
        assert!(
            (correction - SLIP_BOUND).abs() <= 1e-12 && correction < 2.0,
            "a face of points corrects {correction} of the slip per substep"
        );
    }
    assert!(
        (body_slip_damping(m, &cube, 0.004) - 40_727.272_727).abs() < 1e-3,
        "the cube's cap at 4 ms"
    );
}

#[test]
fn an_unsizable_body_keeps_the_uncapped_default() {
    assert_eq!(
        body_slip_damping(1.0, &VoxelCraft::new(1.0), 0.004),
        f64::INFINITY
    );
    assert_eq!(body_slip_damping(0.0, &two_cube(), 0.004), f64::INFINITY);
}

#[test]
fn a_pair_takes_the_series_value_of_its_two_caps() {
    assert_eq!(pair_slip_damping(3.0, 6.0), 2.0);
    assert_eq!(pair_slip_damping(f64::INFINITY, 5.0), 5.0);
    assert_eq!(pair_slip_damping(5.0, f64::INFINITY), 5.0);
}

/// The sized contact (WI 3121) puts a face's normal mode at `ω_c`, critically damped, and its friction
/// cap at the slip bound: `k·Λ_n = ω²`, `c·Λ_n = 2ω`, `slip·Λ_t = 2ω`, for a 1 m 2³ block whose Λ
/// `face_inverse_mass_matches_a_hand_sum` pins.
#[test]
fn the_sized_contact_puts_each_face_at_the_contact_frequency() {
    let mut v = VoxelCraft::new(1.0);
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                v.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    let m = v.mass_properties().expect("mass").mass;
    let inverse = face_inverse_mass(m, &v).expect("sizable");
    let p = sized_contact(&inverse, 0.004);
    let w = CONTACT_OMEGA;
    for (got, want, what) in [
        (p.normal_stiffness * inverse.normal, w * w, "k·Λ_n"),
        (p.normal_damping * inverse.normal, 2.0 * w, "c·Λ_n"),
        (p.slip_damping * inverse.tangential, 2.0 * w, "slip·Λ_t"),
    ] {
        assert!(
            (got - want).abs() < 1e-12 * want,
            "{what} {got}, want {want}"
        );
    }
    assert_eq!(p.friction, ContactParams::default().friction);
    assert_eq!(
        body_contact(m, &v, 0.004).normal_stiffness,
        p.normal_stiffness
    );
}

/// `ω_c` is exactly 140 at the scenes' 4 ms substep and at the rover's, and the `h·ω` cap lowers it
/// at a longer step: 0.56 / 0.01 s = 56 rad/s.
#[test]
fn the_contact_frequency_is_capped_at_long_steps() {
    assert_eq!(contact_omega(0.004), 140.0);
    assert_eq!(contact_omega(1.0 / 1920.0), 140.0);
    assert!((contact_omega(0.01) - 56.0).abs() < 1e-12);
}

/// A pair takes each rate's series value; an infinite side (a static partner) leaves the other's.
#[test]
fn a_pair_contact_is_the_series_value_of_its_two() {
    let a = ContactParams {
        normal_stiffness: 3.0,
        normal_damping: 6.0,
        friction: 0.8,
        slip_damping: 12.0,
    };
    let b = ContactParams {
        normal_stiffness: 6.0,
        normal_damping: 3.0,
        friction: 0.5,
        slip_damping: 4.0,
    };
    let p = pair_contact(&a, &b);
    assert!((p.normal_stiffness - 2.0).abs() < 1e-12, "{p:?}");
    assert!((p.normal_damping - 2.0).abs() < 1e-12, "{p:?}");
    assert!((p.slip_damping - 3.0).abs() < 1e-12, "{p:?}");
    assert_eq!(p.friction, 0.5);
    let wall = ContactParams {
        normal_stiffness: f64::INFINITY,
        normal_damping: f64::INFINITY,
        friction: 0.8,
        slip_damping: f64::INFINITY,
    };
    let q = pair_contact(&a, &wall);
    assert_eq!(
        (q.normal_stiffness, q.normal_damping, q.slip_damping),
        (3.0, 6.0, 12.0)
    );
}

/// A body with nothing to size takes the default contact; it has no shape to touch with.
#[test]
fn an_empty_craft_takes_the_default_contact() {
    let v = VoxelCraft::new(1.0);
    assert!(face_inverse_mass(1.0, &v).is_none());
    let p = body_contact(1.0, &v, 0.004);
    let d = ContactParams::default();
    assert_eq!(
        (p.normal_stiffness, p.normal_damping, p.slip_damping),
        (d.normal_stiffness, d.normal_damping, d.slip_damping)
    );
}

/// The sized contact on a lone 0.1 m aluminium cube passes the coupling audit at the scenes' substep
/// and at the rover's, where the default fails (`coupling::tests`).
#[test]
fn the_sized_contact_passes_the_audit_on_a_light_cube() {
    use crate::coupling::body_coupling;
    let mut v = VoxelCraft::new(0.1);
    v.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let m = v.mass_properties().expect("mass").mass;
    let inverse = face_inverse_mass(m, &v).expect("sizable");
    for h in [0.004, 1.0 / 1920.0] {
        let c = body_coupling(&body_contact(m, &v, h), &inverse, m, 9.81, h);
        assert!(c.passes(), "h {h}: {c}");
    }
}
