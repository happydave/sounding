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
mod tests;
