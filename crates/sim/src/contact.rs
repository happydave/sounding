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
use crate::collision::{craft_collision_shape, Bounds, BoxShape, CollisionShape};
use crate::collision_detect::{contacts, ContactPoint};
use crate::voxel::VoxelCraft;
use glam::{DMat3, DQuat, DVec3};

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
    /// Per-point stiffness of a stuck pair's tangential anchor, N/m (WI 3177): a pair whose friction
    /// holds keeps its slip on this spring and `slip_damping` instead of creeping. 0 (no stick) by
    /// default; only [`body_contact_wrench_stuck`] reads it.
    pub stick_stiffness: f64,
}

impl Default for ContactParams {
    fn default() -> Self {
        Self {
            normal_stiffness: 2.0e6,
            normal_damping: 8.0e4,
            friction: 0.8,
            slip_damping: f64::INFINITY,
            stick_stiffness: 0.0,
        }
    }
}

/// Tangential speed below which friction is regularized to avoid chatter at rest.
pub(crate) const FRICTION_V_EPS: f64 = 1.0e-3;

/// The most one substep's friction may correct a body's slip on one face, as a fraction of the slip
/// (WI 3067's `2ω_c·dt` = 2·140·0.004). An explicit step diverges at 2.
pub const SLIP_BOUND: f64 = 1.12;

/// A sized contact's frequency for its body's stiffest mode with one face touching, rad/s (WI 3121).
pub const CONTACT_OMEGA: f64 = 140.0;
/// The most `h·ω` a sized contact reaches: a substep longer than 4 ms lowers its frequency to
/// `CONTACT_OMEGA_DT_MAX / h`.
pub const CONTACT_OMEGA_DT_MAX: f64 = 0.56;
/// The damping ratio of a sized contact's stiffest mode.
pub const CONTACT_DAMPING_RATIO: f64 = 1.0;

/// A body's inverse mass as its contact sees it (WI 3121), each the largest over the six extreme faces of
/// its collision shape of a sum over that face's vertices: `normal` of `1/m + (r×n)ᵀI⁻¹(r×n)`, and
/// `tangential` of the larger eigenvalue of the vertex's in-plane 2×2 inverse-mass matrix. Each bounds the
/// largest eigenvalue of the face's normal (or tangential) coupling from above, since that eigenvalue is
/// subadditive over the vertices. `points` is the vertex count of the face that sets `tangential`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceInverseMass {
    pub normal: f64,
    pub tangential: f64,
    pub points: usize,
}

/// The vertices [`face_inverse_mass`] reads from a collision shape: box corners and convex points. A
/// half-space has none.
pub fn shape_vertices(shape: &CollisionShape) -> Vec<DVec3> {
    match shape {
        CollisionShape::CuboidCompound(boxes) => box_corners(boxes),
        CollisionShape::Compound { boxes, convexes } => {
            let mut v = box_corners(boxes);
            v.extend(convexes.iter().flat_map(|c| c.points.iter().copied()));
            v
        }
        CollisionShape::HalfSpace { .. } => Vec::new(),
    }
}

/// [`FaceInverseMass`] of `vertices`, in the body's lattice frame whose centre of mass is `com`, on a
/// body of `mass` and inertia tensor `inertia`; a vertex lies on a face within `tol` of its extreme.
/// `None` for a non-positive mass, a singular inertia or no vertices.
pub fn vertices_inverse_mass(
    mass: f64,
    inertia: DMat3,
    com: DVec3,
    vertices: &[DVec3],
    tol: f64,
) -> Option<FaceInverseMass> {
    let inv = inertia.inverse();
    if mass <= 0.0 || vertices.is_empty() || !inv.is_finite() || inertia.determinant() <= 0.0 {
        return None;
    }
    let along = |a: DVec3, b: DVec3| a.dot(inv * b);
    let mut best = FaceInverseMass {
        normal: 0.0,
        tangential: 0.0,
        points: 0,
    };
    for axis in 0..3 {
        let (n, t1, t2) = (
            DVec3::AXES[axis],
            DVec3::AXES[(axis + 1) % 3],
            DVec3::AXES[(axis + 2) % 3],
        );
        let lo = vertices
            .iter()
            .map(|v| v[axis])
            .fold(f64::INFINITY, f64::min);
        let hi = vertices
            .iter()
            .map(|v| v[axis])
            .fold(f64::NEG_INFINITY, f64::max);
        for extreme in [lo, hi] {
            let (mut normal, mut tangential, mut points) = (0.0, 0.0, 0);
            for v in vertices.iter().filter(|v| (v[axis] - extreme).abs() <= tol) {
                let r = *v - com;
                let rn = r.cross(n);
                normal += 1.0 / mass + along(rn, rn);
                let (a1, a2) = (r.cross(t1), r.cross(t2));
                let q11 = 1.0 / mass + along(a1, a1);
                let q22 = 1.0 / mass + along(a2, a2);
                let q12 = along(a1, a2);
                let half_gap = 0.5 * (q11 - q22);
                tangential += 0.5 * (q11 + q22) + (half_gap * half_gap + q12 * q12).sqrt();
                points += 1;
            }
            best.normal = best.normal.max(normal);
            if tangential > best.tangential {
                best.tangential = tangential;
                best.points = points;
            }
        }
    }
    Some(best)
}

/// A body's [`FaceInverseMass`] from its lattice: the lattice's inertia and CoM, its collision shape's
/// vertices, and the body's `mass` (which may differ from the lattice's, as a wet craft's does).
pub fn face_inverse_mass(mass: f64, voxels: &VoxelCraft) -> Option<FaceInverseMass> {
    let mp = voxels.mass_properties()?;
    let vertices = shape_vertices(&craft_collision_shape(voxels));
    vertices_inverse_mass(
        mass,
        mp.inertia,
        mp.center_of_mass,
        &vertices,
        1e-6 * voxels.cell_size,
    )
}

fn box_corners(boxes: &[BoxShape]) -> Vec<DVec3> {
    let mut out = Vec::with_capacity(boxes.len() * 8);
    for b in boxes {
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    out.push(b.center + b.half_extents * DVec3::new(sx, sy, sz));
                }
            }
        }
    }
    out
}

/// The frequency a sized contact gives at substep `dt`: [`CONTACT_OMEGA`], or less where a longer step
/// would put `h·ω` past [`CONTACT_OMEGA_DT_MAX`].
pub fn contact_omega(dt: f64) -> f64 {
    if CONTACT_OMEGA * dt <= CONTACT_OMEGA_DT_MAX {
        CONTACT_OMEGA
    } else {
        CONTACT_OMEGA_DT_MAX / dt
    }
}

/// The contact sized to a body's `inverse` mass at substep `dt` (WI 3121): per point
/// `k = ω²/Λ_n` and `c = 2ζω/Λ_n`, so the stiffest normal mode of a face is at most `ω` and critically
/// damped, and friction's slope capped at `2ζω/Λ_t`, so a face corrects at most [`SLIP_BOUND`] of its
/// slip per substep. A stuck pair's tangential spring is `ω²/Λ_t` (WI 3177), so with that damper the
/// tangential mode matches the normal one.
pub fn sized_contact(inverse: &FaceInverseMass, dt: f64) -> ContactParams {
    let omega = contact_omega(dt);
    ContactParams {
        normal_stiffness: omega * omega / inverse.normal,
        normal_damping: 2.0 * CONTACT_DAMPING_RATIO * omega / inverse.normal,
        friction: ContactParams::default().friction,
        slip_damping: 2.0 * CONTACT_DAMPING_RATIO * omega / inverse.tangential,
        stick_stiffness: omega * omega / inverse.tangential,
    }
}

/// [`sized_contact`] for a body of `mass` built from `voxels`; the default for a body without mass,
/// inertia or shape, which has nothing to size.
pub fn body_contact(mass: f64, voxels: &VoxelCraft, dt: f64) -> ContactParams {
    face_inverse_mass(mass, voxels)
        .map(|inverse| sized_contact(&inverse, dt))
        .unwrap_or_default()
}

/// The contact between two bodies with contacts `a` and `b`: each rate's series value. The pair's
/// relative motion sees both bodies' inverse masses, so with `k_a·Λ_a = k_b·Λ_b = ω²` the series
/// stiffness on `Λ_a + Λ_b` is `ω²` again (and the same for the damping, the friction cap and the
/// stick). An infinite side (a static partner) leaves the other's; a side with no stick leaves none.
pub fn pair_contact(a: &ContactParams, b: &ContactParams) -> ContactParams {
    let series = |x: f64, y: f64| 1.0 / (1.0 / x + 1.0 / y);
    ContactParams {
        normal_stiffness: series(a.normal_stiffness, b.normal_stiffness),
        normal_damping: series(a.normal_damping, b.normal_damping),
        friction: a.friction.min(b.friction),
        slip_damping: series(a.slip_damping, b.slip_damping),
        stick_stiffness: series(a.stick_stiffness, b.stick_stiffness),
    }
}

/// The penalty **force on body A** at a single contact, given the contact `normal` (pointing to
/// push A out), the penetration `depth`, and the **relative** contact-point velocity
/// `v_rel = v_A(point) − v_B(point)`. `None` when the normal magnitude is non-positive (the
/// contact is separating faster than the spring pushes — never adhesive). The reaction on body
/// B is the negation of this force.
pub(crate) fn penalty_contact_force(
    normal: DVec3,
    depth: f64,
    v_rel: DVec3,
    params: &ContactParams,
) -> Option<DVec3> {
    point_force(normal, depth, v_rel, params).map(|p| p.normal + p.friction)
}

/// One contact point's penalty force on body A, by part: `normal` is the normal force,
/// `friction` the regularised Coulomb friction, `pressure` the normal force's magnitude and
/// `slip_velocity` the tangential relative velocity.
struct PointForce {
    normal: DVec3,
    friction: DVec3,
    pressure: f64,
    slip_velocity: DVec3,
}

/// [`penalty_contact_force`] by part; `None` when the normal magnitude is non-positive.
fn point_force(
    normal: DVec3,
    depth: f64,
    v_rel: DVec3,
    params: &ContactParams,
) -> Option<PointForce> {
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
    Some(PointForce {
        normal: f_normal,
        friction: f_t,
        pressure: fn_mag,
        slip_velocity: v_t,
    })
}

/// Where a stuck pair contact holds (WI 3177): body A's centre-of-mass frame in body B's, as it was
/// when the pair last stuck. A contact point's slip is how far A's material point there has moved
/// relative to B since then, so the anchor needs no identity for the manifold's points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Anchor {
    offset: DVec3,
    rotation: DQuat,
}

impl Anchor {
    /// The pair's relative pose now.
    pub fn new(a: &ActiveBody, b: &ActiveBody) -> Self {
        let into_b = b.orientation.inverse();
        Self {
            offset: into_b * (a.position - b.position),
            rotation: into_b * a.orientation,
        }
    }

    /// The displacement, since this anchor, of A's material point now at world `point`, relative to B.
    pub fn slip(&self, a: &ActiveBody, b: &ActiveBody, point: DVec3) -> DVec3 {
        let local = a.orientation.inverse() * (point - a.position);
        point - (b.position + b.orientation * (self.offset + self.rotation * local))
    }
}

/// [`body_contact_wrench`] with static friction (WI 3177), for a caller that keeps the pair's
/// `anchor` between substeps. Each contact point's tangential force is the anchor's spring and the
/// slip damper, `−k_t·slip_t − slip_damping·v_t`, while the pair's total stays inside Coulomb
/// (`Σ|f_t| ≤ μ·ΣN`), and the anchor is kept. A pair past its cone slips on the regularised
/// friction this substep and re-anchors where it is, so a sliding pair carries no stored spring.
/// The anchor is dropped when the pair has no contact force. Without a stick (`stick_stiffness`
/// 0 or an uncapped `slip_damping`) this is [`body_contact_wrench`], and holds no anchor.
#[allow(clippy::too_many_arguments)]
pub fn body_contact_wrench_stuck(
    a: &ActiveBody,
    shape_a: &CollisionShape,
    bounds_a: Option<Bounds>,
    dry_com_a: DVec3,
    b: &ActiveBody,
    shape_b: &CollisionShape,
    bounds_b: Option<Bounds>,
    dry_com_b: DVec3,
    params: &ContactParams,
    anchor: &mut Option<Anchor>,
) -> (Wrench, Wrench) {
    if params.stick_stiffness <= 0.0 || !params.slip_damping.is_finite() {
        *anchor = None;
        return body_contact_wrench(
            a, shape_a, bounds_a, dry_com_a, b, shape_b, bounds_b, dry_com_b, params,
        );
    }
    let a_pose = shape_pose(a, dry_com_a);
    let b_pose = shape_pose(b, dry_com_b);
    let cs: Vec<ContactPoint> = contacts(shape_a, a_pose, bounds_a, shape_b, b_pose, bounds_b, 0.0);
    let here = Anchor::new(a, b);
    let held = anchor.unwrap_or(here);
    let mut points = Vec::with_capacity(cs.len());
    let mut pressure = 0.0;
    let mut demand = 0.0;
    for c in &cs {
        let v_rel = point_velocity(a, c.point) - point_velocity(b, c.point);
        if let Some(p) = point_force(c.normal, c.depth, v_rel, params) {
            let slip = held.slip(a, b, c.point);
            let slip_t = slip - slip.dot(c.normal) * c.normal;
            let stick = -params.stick_stiffness * slip_t - params.slip_damping * p.slip_velocity;
            pressure += p.pressure;
            demand += stick.length();
            points.push((c.point, p, stick));
        }
    }
    let stuck = demand <= params.friction * pressure;
    *anchor = match (points.is_empty(), stuck) {
        (true, _) => None,
        (false, true) => Some(held),
        (false, false) => Some(here),
    };
    let mut force_a = DVec3::ZERO;
    let mut torque_a = DVec3::ZERO;
    let mut force_b = DVec3::ZERO;
    let mut torque_b = DVec3::ZERO;
    for (point, p, stick) in points {
        let f = p.normal + if stuck { stick } else { p.friction };
        force_a += f;
        torque_a += (point - a.position).cross(f);
        force_b -= f;
        torque_b += (point - b.position).cross(-f);
    }
    ((force_a, torque_a), (force_b, torque_b))
}

/// World pose `(position, orientation)` that places `body`'s lattice-frame collision shape so
/// the CoM at `dry_com` sits at `body.position`.
pub(crate) fn shape_pose(body: &ActiveBody, dry_com: DVec3) -> (DVec3, DQuat) {
    (body.position - body.orientation * dry_com, body.orientation)
}

/// Contact-point velocity of `body` at world `point`: `v + ω × (point − CoM)`.
pub(crate) fn point_velocity(body: &ActiveBody, point: DVec3) -> DVec3 {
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
