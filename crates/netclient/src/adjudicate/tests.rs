use super::*;
use sounding_sim::voxel::{Material, Voxel};

fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c
}

fn view<'a>(craft: &'a VoxelCraft, x: f64, y: f64, vx: f64) -> BodyView<'a> {
    BodyView {
        craft,
        position: DVec3::new(x, y, 0.0),
        attitude: DQuat::IDENTITY,
        velocity: DVec3::new(vx, 0.0, 0.0),
        angular_velocity: DVec3::ZERO,
    }
}

/// WI 1332 B2: a head-on approach of two unit crafts overlapping by 0.2 m
/// yields one momentum-conserving, antiparallel verdict with the pinned
/// restitution and a centred (zero) angular impulse.
#[test]
fn head_on_closing_contact_yields_a_momentum_conserving_verdict() {
    let (ca, cb) = (unit_craft(), unit_craft());
    let a = view(&ca, 0.0, 0.0, 10.0);
    let b = view(&cb, 0.8, 0.0, -10.0);
    let j = judge_pair(&a, &b, false);
    assert!(j.contact);
    let v = j.verdict.expect("closing contact ⇒ verdict");
    let m = ca.mass_properties().unwrap().mass;
    // n pushes a (at lower x) out of b: −x.
    assert!((v.normal - DVec3::NEG_X).length() < 1e-9, "{}", v.normal);
    let expected_j = (1.0 + RESTITUTION) * 20.0 / (2.0 / m);
    assert!(
        (v.impulse - expected_j).abs() < 1e-6,
        "{} vs {expected_j}",
        v.impulse
    );
    // Momentum conserved; antiparallel equal-magnitude Δv for equal masses.
    let p = m * v.a.delta_v + m * v.b.delta_v;
    assert!(p.length() < 1e-9, "momentum {p}");
    assert!((v.a.delta_v + v.b.delta_v).length() < 1e-9);
    assert!(
        v.a.delta_v.x < 0.0 && v.b.delta_v.x > 0.0,
        "each pushed away from the other"
    );
    assert!(
        (v.a.delta_v.x + 12.0).abs() < 1e-6,
        "Δv_a = −(1.2·20)/2 = −12: {}",
        v.a.delta_v.x
    );
    // Centred hit: no angular impulse on either side.
    assert!(v.a.angular_impulse.length() < 1e-6 && v.b.angular_impulse.length() < 1e-6);
    // The contact force is the impulse over the window.
    let f = v.a.contact_force;
    assert!((f - v.a.delta_v * m / IMPACT_FORCE_WINDOW_S).length() < 1e-6);
}

/// WI 1332 B2: separating, latched, and apart pairs never produce a
/// verdict; `contact` reports touching honestly.
#[test]
fn separating_latched_and_apart_pairs_produce_no_verdict() {
    let (ca, cb) = (unit_craft(), unit_craft());
    // Overlapping but moving apart.
    let a = view(&ca, 0.0, 0.0, -10.0);
    let b = view(&cb, 0.8, 0.0, 10.0);
    let j = judge_pair(&a, &b, false);
    assert!(j.contact && j.verdict.is_none(), "separating: {j:?}");
    // Overlapping, closing, but latched.
    let a = view(&ca, 0.0, 0.0, 10.0);
    let b = view(&cb, 0.8, 0.0, -10.0);
    let j = judge_pair(&a, &b, true);
    assert!(j.contact && j.verdict.is_none(), "latched: {j:?}");
    // Apart.
    let b = view(&cb, 5.0, 0.0, -10.0);
    let j = judge_pair(&a, &b, false);
    assert!(!j.contact && j.verdict.is_none());
    // Resting overlap (zero closing speed) — the same-pad case.
    let a = view(&ca, 0.0, 0.0, 0.0);
    let b = view(&cb, 0.8, 0.0, 0.0);
    let j = judge_pair(&a, &b, false);
    assert!(j.contact && j.verdict.is_none());
}

/// WI 1332 B2: an off-centre hit carries a lever arm — a nonzero angular
/// impulse — while momentum still balances.
#[test]
fn off_centre_hit_carries_an_angular_impulse() {
    let (ca, cb) = (unit_craft(), unit_craft());
    let a = view(&ca, 0.0, 0.0, 10.0);
    let b = view(&cb, 0.8, 0.6, -10.0);
    let v = judge_pair(&a, &b, false).verdict.expect("closing");
    assert!(
        v.a.angular_impulse.length() > 1e-6,
        "{:?}",
        v.a.angular_impulse
    );
    let m = ca.mass_properties().unwrap().mass;
    assert!((m * v.a.delta_v + m * v.b.delta_v).length() < 1e-9);
}

/// A massless (empty) craft cannot exchange an impulse.
#[test]
fn massless_craft_is_never_judged() {
    let empty = VoxelCraft::new(1.0);
    let cb = unit_craft();
    let a = view(&empty, 0.0, 0.0, 10.0);
    let b = view(&cb, 0.5, 0.0, -10.0);
    let j = judge_pair(&a, &b, false);
    assert!(!j.contact && j.verdict.is_none());
}
