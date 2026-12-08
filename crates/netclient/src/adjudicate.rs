//! The adjudicator's contact judge (WI 1332, multiplayer M4b): pure geometry
//! and impulse arithmetic over two engaged vessels' crafts and dead-reckoned
//! states — the M4 amendment's *exactly one adjudicator* turning the motion
//! feed into a binding verdict.
//!
//! Contact comes from the sim's own narrow phase (`collision_detect::contacts`,
//! craft↔craft box manifolds); a verdict is produced only for a **closing**
//! contact (the contact point's relative velocity along the normal is
//! approaching) and only when the pair is not **latched** (one verdict per
//! contact event — the caller latches on a verdict and re-arms after
//! [`CONTACT_REARM_S`] out of contact). The impulse is the point-mass exchange
//! along the normal with restitution [`RESTITUTION`]; momentum is conserved by
//! construction; the angular impulse is the lever arm from each centre of mass;
//! the contact force spreads the impulse over [`IMPACT_FORCE_WINDOW_S`] — the
//! input the breakage stress proxy consumes on the holder's side. Rotational
//! effective mass is a recorded simplification.
//!
//! Pure and clock-free; the caller stamps the verdict with feed time.

use glam::{DQuat, DVec3};
use sounding_sim::collision::{craft_bounds, craft_collision_shape};
use sounding_sim::collision_detect::contacts;
use sounding_sim::engagement::{CONTACT_PREDICTION_M, IMPACT_FORCE_WINDOW_S, RESTITUTION};
use sounding_sim::voxel::VoxelCraft;

/// One vessel as the judge sees it: its craft (the record's structure) and
/// its dead-reckoned rigid state at the judging time. `position` is the
/// **centre of mass** in the world frame (the flight body's position), so the
/// craft lattice is placed with its CoM there.
#[derive(Clone, Debug)]
pub struct BodyView<'a> {
    pub craft: &'a VoxelCraft,
    pub position: DVec3,
    pub attitude: DQuat,
    pub velocity: DVec3,
    pub angular_velocity: DVec3,
}

/// One side of a pair verdict: the kinematic outcome + the contact force.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SideOutcome {
    pub delta_v: DVec3,
    pub angular_impulse: DVec3,
    pub contact_force: DVec3,
}

/// A pair's adjudicated contact: the point, the normal (pushing `a` out of
/// `b`), the impulse magnitude, and both sides' outcomes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairVerdict {
    pub contact_point: DVec3,
    pub normal: DVec3,
    pub impulse: f64,
    pub a: SideOutcome,
    pub b: SideOutcome,
}

/// The judge's answer for one pair at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairJudgement {
    /// The crafts touch or penetrate.
    pub contact: bool,
    /// A verdict, when the contact is closing and the pair is not latched.
    pub verdict: Option<PairVerdict>,
}

/// The pose `collision_detect` expects for a craft whose lattice-frame CoM is
/// `com` and whose CoM sits at `position` in the world: the lattice origin's
/// world position + the attitude.
fn lattice_pose(view: &BodyView<'_>, com: DVec3) -> (DVec3, DQuat) {
    (view.position - view.attitude * com, view.attitude)
}

/// Judges one pair. `None` verdict when the pair is apart, separating, or
/// latched; `contact` reports touching either way. A massless craft cannot
/// exchange an impulse: the pair is reported as in contact but never judged.
pub fn judge_pair(a: &BodyView<'_>, b: &BodyView<'_>, latched: bool) -> PairJudgement {
    let (Some(mp_a), Some(mp_b)) = (a.craft.mass_properties(), b.craft.mass_properties()) else {
        return PairJudgement {
            contact: false,
            verdict: None,
        };
    };
    let shape_a = craft_collision_shape(a.craft);
    let shape_b = craft_collision_shape(b.craft);
    let points = contacts(
        &shape_a,
        lattice_pose(a, mp_a.center_of_mass),
        craft_bounds(a.craft),
        &shape_b,
        lattice_pose(b, mp_b.center_of_mass),
        craft_bounds(b.craft),
        CONTACT_PREDICTION_M,
    );
    if points.is_empty() {
        return PairJudgement {
            contact: false,
            verdict: None,
        };
    }
    if latched || mp_a.mass <= 0.0 || mp_b.mass <= 0.0 {
        return PairJudgement {
            contact: true,
            verdict: None,
        };
    }
    // The event acts at the manifold's depth-weighted centroid (a face-on
    // overlap reports its corners; the centroid is the face centre) along the
    // deepest point's normal.
    let deepest = points
        .iter()
        .max_by(|p, q| p.depth.total_cmp(&q.depth))
        .expect("non-empty");
    let n = deepest.normal.normalize_or_zero();
    if n == DVec3::ZERO {
        return PairJudgement {
            contact: true,
            verdict: None,
        };
    }
    let weight_sum: f64 = points.iter().map(|p| p.depth.max(0.0)).sum();
    let point = if weight_sum > 0.0 {
        points
            .iter()
            .fold(DVec3::ZERO, |acc, p| acc + p.point * p.depth.max(0.0))
            / weight_sum
    } else {
        points.iter().fold(DVec3::ZERO, |acc, p| acc + p.point) / points.len() as f64
    };
    let r_a = point - a.position;
    let r_b = point - b.position;
    let v_point_a = a.velocity + a.angular_velocity.cross(r_a);
    let v_point_b = b.velocity + b.angular_velocity.cross(r_b);
    // Closing speed along the normal that pushes `a` out of `b`: `a` moving
    // against that normal (into `b`) is approaching.
    let closing = -(v_point_a - v_point_b).dot(n);
    if closing <= 0.0 {
        return PairJudgement {
            contact: true,
            verdict: None,
        };
    }
    let j = (1.0 + RESTITUTION) * closing / (1.0 / mp_a.mass + 1.0 / mp_b.mass);
    let impulse_a = j * n;
    let impulse_b = -impulse_a;
    let side = |impulse: DVec3, r: DVec3, mass: f64| SideOutcome {
        delta_v: impulse / mass,
        angular_impulse: r.cross(impulse),
        contact_force: impulse / IMPACT_FORCE_WINDOW_S,
    };
    PairJudgement {
        contact: true,
        verdict: Some(PairVerdict {
            contact_point: point,
            normal: n,
            impulse: j,
            a: side(impulse_a, r_a, mp_a.mass),
            b: side(impulse_b, r_b, mp_b.mass),
        }),
    }
}

#[cfg(test)]
mod tests {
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
}
