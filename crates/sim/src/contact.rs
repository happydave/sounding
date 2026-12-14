//! Contact response (WI 592, WI 593) — resolve collision manifolds into the f64 rigid body.
//!
//! A **penalty** response (the rover's proven philosophy, generalized to the hull): each
//! contact (WI 591) contributes a spring-damper **normal** force plus **regularized Coulomb
//! friction**, evaluated against the **relative** contact-point velocity and applied at the
//! contact point so it produces force + torque about the CoM through
//! `ActiveBody::integrate_wrench`. No new mutation path — collision is a physical wrench in the
//! active-flight step.
//!
//! WI 592 handled a single craft against **static ground**; WI 593 generalizes the same
//! per-contact penalty to **body↔body** ([`body_contact_wrench`]): both partners move, the
//! force is evaluated against their relative contact-point velocity, and the equal-and-opposite
//! reaction is applied to the partner (torque about each body's own CoM). The ground case is
//! the body↔body case with a static partner, so [`ground_contact_wrench`] now delegates to the
//! shared per-contact helper and its observable results are unchanged.

use crate::active::ActiveBody;
use crate::collision::{Bounds, CollisionShape};
use crate::collision_detect::{contacts, ContactPoint};
use glam::{DQuat, DVec3};

/// Penalty contact parameters.
#[derive(Clone, Copy, Debug)]
pub struct ContactParams {
    /// Normal spring stiffness, N/m (per contact point).
    pub normal_stiffness: f64,
    /// Normal damping, N·s/m (per contact point).
    pub normal_damping: f64,
    /// Coulomb friction coefficient (μ); the friction magnitude is capped at `μ·N`.
    pub friction: f64,
    /// Per-point cap on friction's slope, N·s/m: its magnitude never exceeds `slip_damping·|v_t|`.
    /// Below `FRICTION_V_EPS` the regularised friction is a damper of slope `μN/ε`, too steep for
    /// an explicit substep: on a resting body it reverses every step and the body creeps (WI 3067).
    /// Uncapped (infinite) by default.
    pub slip_damping: f64,
}

impl Default for ContactParams {
    fn default() -> Self {
        Self {
            normal_stiffness: 2.0e6,
            normal_damping: 8.0e4,
            friction: 0.8,
            slip_damping: f64::INFINITY,
        }
    }
}

/// Tangential speed below which friction is regularized to avoid chatter at rest.
const FRICTION_V_EPS: f64 = 1.0e-3;

/// The penalty **force on body A** at a single contact, given the contact `normal` (pointing to
/// push A out), the penetration `depth`, and the **relative** contact-point velocity
/// `v_rel = v_A(point) − v_B(point)`. `None` when the normal magnitude is non-positive (the
/// contact is separating faster than the spring pushes — never adhesive). The reaction on body
/// B is the negation of this force.
fn penalty_contact_force(
    normal: DVec3,
    depth: f64,
    v_rel: DVec3,
    params: &ContactParams,
) -> Option<DVec3> {
    let vn = v_rel.dot(normal);
    // Spring (penetration) plus damping (resisting approach when `vn < 0`). The damping
    // magnitude is **clamped to the spring force** so it cannot exceed `k·depth`: at first
    // contact (`depth ≈ 0`) this kills the discontinuous "damping kick" that an explicit
    // integrator turns into spurious energy — the instability that appears for body↔body, where
    // the reduced mass halves the linear-damping stability margin. It is a no-op for any
    // already-stable contact (resting/landing, where `|c·vn| ≤ k·depth`), so the WI 592/597
    // craft↔ground behavior is preserved. Never adhesive (`fn_mag ≥ 0`).
    let spring = params.normal_stiffness * depth;
    let damping = (-params.normal_damping * vn).clamp(-spring, spring);
    let fn_mag = (spring + damping).max(0.0);
    if fn_mag <= 0.0 {
        return None;
    }
    let f_normal = fn_mag * normal;
    // Regularized Coulomb friction opposing the tangential relative velocity, capped at μ·N by
    // construction (magnitude → μ·N as |v_t| grows, →0 at rest).
    let v_t = v_rel - vn * normal;
    let mut f_t = -(params.friction * fn_mag) * v_t / (v_t.length() + FRICTION_V_EPS);
    // `∞·0` is NaN and compares false, so a zero slip under the default cap keeps its zero force.
    if f_t.length() > params.slip_damping * v_t.length() {
        f_t = -params.slip_damping * v_t;
    }
    Some(f_normal + f_t)
}

/// World pose `(position, orientation)` that places `body`'s lattice-frame collision shape so
/// the CoM at `dry_com` sits at `body.position`.
fn shape_pose(body: &ActiveBody, dry_com: DVec3) -> (DVec3, DQuat) {
    (body.position - body.orientation * dry_com, body.orientation)
}

/// Contact-point velocity of `body` at world `point`: `v + ω × (point − CoM)`.
fn point_velocity(body: &ActiveBody, point: DVec3) -> DVec3 {
    body.velocity + body.angular_velocity().cross(point - body.position)
}

/// Net contact **force and torque** (world frame, torque about the CoM) on a craft whose
/// collision `shape` is in the lattice frame with the CoM at `dry_com`, resting on / impacting
/// the static `ground`. The craft's `ActiveBody::position` is its CoM, so the shape is placed
/// with the `dry_com` offset and torque arms are taken about `body.position`. The ground is the
/// body↔body case with a static partner (`v_B = 0`).
pub fn ground_contact_wrench(
    body: &ActiveBody,
    shape: &CollisionShape,
    bounds: Option<Bounds>,
    dry_com: DVec3,
    ground: &CollisionShape,
    params: &ContactParams,
) -> (DVec3, DVec3) {
    let a_pose = shape_pose(body, dry_com);
    let cs = contacts(
        shape,
        a_pose,
        bounds,
        ground,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        0.0,
    );
    let mut force = DVec3::ZERO;
    let mut torque = DVec3::ZERO;
    for c in cs {
        let v_rel = point_velocity(body, c.point); // static ground → v_B = 0
        if let Some(f) = penalty_contact_force(c.normal, c.depth, v_rel, params) {
            force += f;
            torque += (c.point - body.position).cross(f);
        }
    }
    (force, torque)
}

/// A net contact wrench on one body: `(force, torque-about-its-CoM)`, world frame.
pub type Wrench = (DVec3, DVec3);

/// Net contact wrenches for a **pair of movable bodies** (WI 593). Both `a` and `b` carry a
/// lattice-frame collision `shape` (a cuboid compound), broad-phase `bounds`, and a `dry_com`
/// offset; their `ActiveBody::position` is each body's CoM. Returns `(wrench_a, wrench_b)`.
///
/// Each contact's penalty force is evaluated against the **relative** contact-point velocity
/// and applied to A; the equal-and-opposite reaction is applied to B (torque about each body's
/// own CoM). Bounciness is damping-governed (no per-material restitution; WI 593 decision).
#[allow(clippy::too_many_arguments)]
pub fn body_contact_wrench(
    a: &ActiveBody,
    shape_a: &CollisionShape,
    bounds_a: Option<Bounds>,
    dry_com_a: DVec3,
    b: &ActiveBody,
    shape_b: &CollisionShape,
    bounds_b: Option<Bounds>,
    dry_com_b: DVec3,
    params: &ContactParams,
) -> (Wrench, Wrench) {
    let a_pose = shape_pose(a, dry_com_a);
    let b_pose = shape_pose(b, dry_com_b);
    // `contacts` returns normals that push body A out of B (the convention WI 591 documents).
    let cs: Vec<ContactPoint> = contacts(shape_a, a_pose, bounds_a, shape_b, b_pose, bounds_b, 0.0);
    let mut force_a = DVec3::ZERO;
    let mut torque_a = DVec3::ZERO;
    let mut force_b = DVec3::ZERO;
    let mut torque_b = DVec3::ZERO;
    for c in cs {
        let v_rel = point_velocity(a, c.point) - point_velocity(b, c.point);
        if let Some(f) = penalty_contact_force(c.normal, c.depth, v_rel, params) {
            force_a += f;
            torque_a += (c.point - a.position).cross(f);
            // Newton's third law: B gets the negation at the same world point.
            force_b -= f;
            torque_b += (c.point - b.position).cross(-f);
        }
    }
    ((force_a, torque_a), (force_b, torque_b))
}

#[cfg(test)]
mod tests;
