//! Collision detection adapter (WI 591) — the `parry3d-f64` seam.
//!
//! The **only** module that names parry/glamx types. It converts our `CollisionShape`s + f64
//! poses into parry's glamx types,
//! runs narrow-phase contact, and returns **contact manifolds in our types**. A
//! `CuboidCompound` (the craft) is the movable **body A**; it is queried **box-by-box** so a
//! craft's bottom cells each contribute a contact — a natural multi-point manifold for stable
//! resting, without parry's persistent-manifold pipeline. Broad phase culls by bounding
//! sphere first.
//!
//! Two contact paths: **box↔box via parry's multi-point contact manifold** (the general case,
//! craft↔craft; SAT + face clipping yields up to 4 coplanar points for a face-face rest, which
//! is what makes stacking stable — a single deepest point cannot resist tipping); and
//! **box-corner↔plane analytically** for flat ground (exact, no half-space-orientation
//! ambiguity, and it yields a contact per penetrating corner → 4-corner support for a
//! resting craft).
//!
//! Convention: a [`ContactPoint`]'s `normal` is the direction to push **body A out** of the
//! contact (the separating/MTV direction for A), with a non-negative penetration `depth`.

use crate::collision::{Bounds, BoxShape, CollisionShape, ConvexShape};
use glam::{DQuat, DVec3};
use parry3d_f64::math::{Pose, Rot3, Vector};
use parry3d_f64::query::details::{contact_manifold_cuboid_cuboid, contact_manifold_pfm_pfm};
use parry3d_f64::query::{ContactManifold, TrackedContact};
use parry3d_f64::shape::{ConvexPolyhedron, Cuboid, PackedFeatureId, PolygonalFeatureMap, Shape};

/// A single contact: a world point, a unit `normal` (the direction to push **body A** out of
/// penetration), and a non-negative penetration `depth`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPoint {
    pub point: DVec3,
    pub normal: DVec3,
    pub depth: f64,
}

/// A body's pose: world position + orientation (body → world).
pub type Pose6 = (DVec3, DQuat);

/// The eight corner sign-combinations of a box.
const CORNER_SIGNS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [-1.0, 1.0, 1.0],
    [1.0, 1.0, 1.0],
];

fn to_v(v: DVec3) -> Vector {
    Vector::from_array(v.to_array())
}
fn from_v(v: Vector) -> DVec3 {
    DVec3::from_array(v.to_array())
}
/// World pose of a sub-box of body `body`: translate by the rotated box centre.
fn box_pose(body: Pose6, b: &BoxShape) -> Pose {
    let world_center = body.0 + body.1 * b.center;
    Pose::from_parts(to_v(world_center), Rot3::from_array(body.1.to_array()))
}

/// Contact manifold between two posed shapes. **Body A must be a `CuboidCompound`** (the
/// movable craft); body B is the ground half-space or another craft. `normal`s push A out.
/// `prediction` is the separation below which near contacts are reported (0 = touching/
/// penetrating only).
pub fn contacts(
    a: &CollisionShape,
    a_pose: Pose6,
    a_bounds: Option<Bounds>,
    b: &CollisionShape,
    b_pose: Pose6,
    b_bounds: Option<Bounds>,
    prediction: f64,
) -> Vec<ContactPoint> {
    // Broad phase: cull by bounding sphere when both bodies have bounds.
    if let (Some(ba), Some(bb)) = (a_bounds, b_bounds) {
        let ca = a_pose.0 + a_pose.1 * ba.sphere_center;
        let cb = b_pose.0 + b_pose.1 * bb.sphere_center;
        if (ca - cb).length() > ba.sphere_radius + bb.sphere_radius + prediction {
            return Vec::new();
        }
    }

    let Some((boxes_a, convexes_a)) = compound_parts(a) else {
        return Vec::new(); // A is expected to be the movable craft compound.
    };
    match b {
        CollisionShape::HalfSpace { normal, offset } => {
            let mut out = boxes_vs_plane(boxes_a, a_pose, *normal, *offset);
            out.extend(convexes_vs_plane(convexes_a, a_pose, *normal, *offset));
            out
        }
        _ => {
            let Some((boxes_b, convexes_b)) = compound_parts(b) else {
                return Vec::new();
            };
            let mut out = boxes_vs_boxes(boxes_a, a_pose, boxes_b, b_pose, prediction);
            out.extend(convex_pairs(
                (boxes_a, convexes_a),
                a_pose,
                (boxes_b, convexes_b),
                b_pose,
                prediction,
            ));
            out
        }
    }
}

/// A compound's (boxes, convexes) part slices — a plain cuboid compound has no
/// convex parts (WI 837). `None` for a half-space.
fn compound_parts(shape: &CollisionShape) -> Option<(&[BoxShape], &[ConvexShape])> {
    match shape {
        CollisionShape::CuboidCompound(b) => Some((b, &[])),
        CollisionShape::Compound { boxes, convexes } => Some((boxes, convexes)),
        CollisionShape::HalfSpace { .. } => None,
    }
}

/// Each box corner below the ground plane (`p·normal < offset`) is a contact pushing the
/// craft along `normal` (up). Exact; gives a contact per penetrating corner.
fn boxes_vs_plane(
    boxes: &[BoxShape],
    pose: Pose6,
    normal: DVec3,
    offset: f64,
) -> Vec<ContactPoint> {
    let mut out = Vec::new();
    for b in boxes {
        points_vs_plane(box_corners(b), pose, normal, offset, &mut out);
    }
    out
}

fn box_corners(b: &BoxShape) -> impl Iterator<Item = DVec3> + '_ {
    let corner = |s| b.center + b.half_extents * DVec3::from_array(s);
    CORNER_SIGNS.into_iter().map(corner)
}

/// Each of a body's `points` below the plane is a contact.
fn points_vs_plane(
    points: impl Iterator<Item = DVec3>,
    pose: Pose6,
    normal: DVec3,
    offset: f64,
    out: &mut Vec<ContactPoint>,
) {
    for local in points {
        let point = pose.0 + pose.1 * local;
        let sd = point.dot(normal) - offset;
        if sd < 0.0 {
            out.push(ContactPoint {
                point,
                normal,
                depth: -sd,
            });
        }
    }
}

/// Each convex-part hull vertex below the ground plane is a contact pushing the craft
/// along `normal` (the box corner path generalized — WI 837). Exact; a contact per
/// penetrating vertex, so a wedge resting on its hypotenuse gets its quad's support.
fn convexes_vs_plane(
    convexes: &[ConvexShape],
    pose: Pose6,
    normal: DVec3,
    offset: f64,
) -> Vec<ContactPoint> {
    let mut out = Vec::new();
    for c in convexes {
        points_vs_plane(c.points.iter().copied(), pose, normal, offset, &mut out);
    }
    out
}

/// A convex part's parry polyhedron. The part's points are already in the **body**
/// frame (cell offset baked in), so its parry pose is the body pose itself. `None`
/// only for degenerate input, which admitted catalog forms cannot produce
/// (positive volume is an admission invariant) — skipped defensively.
fn convex_poly(c: &ConvexShape) -> Option<ConvexPolyhedron> {
    let pts: Vec<Vector> = c.points.iter().map(|&p| to_v(p)).collect();
    ConvexPolyhedron::from_convex_hull(&pts)
}

/// World pose of a body itself (a convex part bakes its offset into its points).
fn body_pose(body: Pose6) -> Pose {
    Pose::from_parts(to_v(body.0), Rot3::from_array(body.1.to_array()))
}

/// One PFM↔PFM pair via parry's **face-clipped multi-point manifold** (WI 837:
/// the same manifold quality the cuboid path has — up to 4 coplanar points for a
/// face rest, which is what makes resting/stacking stable). Border radii 0; fresh
/// manifold per pair (the cuboid path's lifecycle); normals negated to push A out.
fn pfm_pair<S1, S2>(
    s1: &S1,
    p1: &Pose,
    s2: &S2,
    p2: &Pose,
    prediction: f64,
    out: &mut Vec<ContactPoint>,
) where
    S1: ?Sized + PolygonalFeatureMap + Shape,
    S2: ?Sized + PolygonalFeatureMap + Shape,
{
    let pos12 = p1.inv_mul(p2);
    let mut manifold: ContactManifold<(), ()> = ContactManifold::new();
    contact_manifold_pfm_pfm(
        &pos12,
        s1,
        0.0,
        None,
        s2,
        0.0,
        None,
        prediction,
        &mut manifold,
    );
    if manifold.points.is_empty() {
        return;
    }
    let size = s1.compute_local_aabb().half_extents().length()
        + s2.compute_local_aabb().half_extents().length();
    clamp_exact_touch(&mut manifold.points, size);
    // local_n1 is A's outward normal (A→B); the push-A-out direction is its negation.
    let normal = -from_v(p1.transform_vector(manifold.local_n1));
    for p in &manifold.points {
        if p.dist <= 0.0 {
            out.push(ContactPoint {
                point: from_v(p1.transform_point(p.local_p1)),
                normal,
                depth: -p.dist,
            });
        }
    }
}

/// A PFM manifold's depth tolerance, as a fraction of the pair's size: the sum of the two shapes'
/// local bounding half-diagonals (WI 3277).
const EXACT_TOUCH_TOLERANCE: f64 = 1e-9;

/// Reports an exactly touching PFM manifold's points no deeper than its GJK/EPA witness (WI 3277).
///
/// At an exact touch, parry 0.31.1's EPA leaves through its numerical-errors exit with an arbitrary
/// face normal. The manifold clips the support features along that normal, so the clipped points
/// carry the shapes' extents as depth. The witness, the one point with both feature ids
/// `PackedFeatureId::UNKNOWN`, is GJK's or EPA's own closest pair and keeps the true depth. A positive
/// witness `dist` lifts the clipped points out of `pfm_pair`'s contacts. A converged EPA can report a
/// penetrating pair's witness shallower than its clipped points, which are then right, so a witness
/// deeper than the tolerance is left alone.
fn clamp_exact_touch<D>(points: &mut [TrackedContact<D>], size: f64) {
    let tol = EXACT_TOUCH_TOLERANCE * size;
    let Some(witness) = points
        .iter()
        .find(|p| p.fid1 == PackedFeatureId::UNKNOWN && p.fid2 == PackedFeatureId::UNKNOWN)
        .map(|p| p.dist)
    else {
        return;
    };
    if witness.abs() > tol || !points.iter().any(|p| p.dist < witness - tol) {
        return;
    }
    for p in points.iter_mut() {
        p.dist = p.dist.max(witness);
    }
}

/// Every compound pair that involves a convex part (WI 837): convex↔box,
/// box↔convex, convex↔convex — all through the PFM manifold (`Cuboid` and
/// `ConvexPolyhedron` both implement `PolygonalFeatureMap`). Box↔box pairs stay
/// on the dedicated cuboid path (`boxes_vs_boxes`), keeping unshaped behaviour
/// bit-identical.
fn convex_pairs(
    a: (&[BoxShape], &[ConvexShape]),
    a_pose: Pose6,
    b: (&[BoxShape], &[ConvexShape]),
    b_pose: Pose6,
    prediction: f64,
) -> Vec<ContactPoint> {
    let mut out = Vec::new();
    if a.1.is_empty() && b.1.is_empty() {
        return out;
    }
    let polys_a: Vec<ConvexPolyhedron> = a.1.iter().filter_map(convex_poly).collect();
    let polys_b: Vec<ConvexPolyhedron> = b.1.iter().filter_map(convex_poly).collect();
    let pa_body = body_pose(a_pose);
    let pb_body = body_pose(b_pose);
    for ca in &polys_a {
        for bb in b.0 {
            let cb = Cuboid::new(to_v(bb.half_extents));
            pfm_pair(
                ca,
                &pa_body,
                &cb,
                &box_pose(b_pose, bb),
                prediction,
                &mut out,
            );
        }
        for cb in &polys_b {
            pfm_pair(ca, &pa_body, cb, &pb_body, prediction, &mut out);
        }
    }
    for ba in a.0 {
        let ca = Cuboid::new(to_v(ba.half_extents));
        let pa = box_pose(a_pose, ba);
        for cb in &polys_b {
            pfm_pair(&ca, &pa, cb, &pb_body, prediction, &mut out);
        }
    }
    out
}

/// Box↔box via parry's **multi-point contact manifold**, per box pair. parry's `local_n1` is
/// box-A's outward normal (A→B); we negate it to push **A** out (B→A). Each manifold point that
/// is penetrating (`dist ≤ 0`) becomes a [`ContactPoint`] at the point on A's surface — so a
/// face-resting pair contributes its (up to 4) coplanar corners and rests/stacks without
/// tipping.
fn boxes_vs_boxes(
    boxes_a: &[BoxShape],
    a_pose: Pose6,
    boxes_b: &[BoxShape],
    b_pose: Pose6,
    prediction: f64,
) -> Vec<ContactPoint> {
    let mut out = Vec::new();
    for ba in boxes_a {
        let ca = Cuboid::new(to_v(ba.half_extents));
        let pa = box_pose(a_pose, ba);
        for bb in boxes_b {
            let cb = Cuboid::new(to_v(bb.half_extents));
            let pb = box_pose(b_pose, bb);
            box_pair(&ca, &pa, &cb, &pb, prediction, &mut out);
        }
    }
    out
}

/// One pair of [`boxes_vs_boxes`].
fn box_pair(
    ca: &Cuboid,
    pa: &Pose,
    cb: &Cuboid,
    pb: &Pose,
    prediction: f64,
    out: &mut Vec<ContactPoint>,
) {
    let pos12 = pa.inv_mul(pb); // pose of B in A's frame
    let mut manifold: ContactManifold<(), ()> = ContactManifold::new();
    contact_manifold_cuboid_cuboid(&pos12, ca, cb, prediction, &mut manifold);
    if manifold.points.is_empty() {
        return;
    }
    // local_n1 is A's outward normal (A→B); the push-A-out direction is its negation.
    let normal = -from_v(pa.transform_vector(manifold.local_n1));
    for p in &manifold.points {
        if p.dist <= 0.0 {
            out.push(ContactPoint {
                point: from_v(pa.transform_point(p.local_p1)),
                normal,
                depth: -p.dist,
            });
        }
    }
}

/// One convex solid of a body, in the body's frame, made ready once to be tried against others many times
/// (WI 3633).
#[derive(Clone, Debug)]
pub struct Solid {
    form: Form,
    extent: BoxShape,
}

#[derive(Clone, Debug)]
enum Form {
    Box(BoxShape),
    /// The corners it meets a plane with, and the hull it meets the rest with, if there is one.
    Convex(Vec<DVec3>, Option<ConvexPolyhedron>),
}

impl Solid {
    pub fn of_box(b: BoxShape) -> Self {
        Self {
            form: Form::Box(b),
            extent: b,
        }
    }

    pub fn convex(c: ConvexShape) -> Self {
        let (low, high) = c
            .points
            .iter()
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(low, high), p| {
                (low.min(*p), high.max(*p))
            });
        let extent = BoxShape {
            center: (low + high) / 2.0,
            half_extents: (high - low) / 2.0,
        };
        Self {
            form: Form::Convex(c.points.clone(), convex_poly(&c)),
            extent,
        }
    }

    /// A wheel about the x axis through `center`: a prism of `rolls` sides to a plane, and of the fewer
    /// `meets` to another solid, which costs more the more corners it has.
    pub fn wheel(center: DVec3, half_width: f64, radius: f64, rolls: usize, meets: usize) -> Self {
        let prism = |sides: usize| -> Vec<DVec3> {
            let corner = |i: usize| {
                let at = std::f64::consts::TAU * (i / 2) as f64 / sides as f64;
                let side = if i.is_multiple_of(2) { 1.0 } else { -1.0 };
                center + DVec3::new(side * half_width, radius * at.cos(), radius * at.sin())
            };
            (0..2 * sides).map(corner).collect()
        };
        let hull = ConvexShape {
            points: prism(meets),
        };
        Self {
            form: Form::Convex(prism(rolls), convex_poly(&hull)),
            extent: BoxShape {
                center,
                half_extents: DVec3::new(half_width, radius, radius),
            },
        }
    }

    /// The box, square to the body's axes, that holds it.
    pub fn extent(&self) -> BoxShape {
        self.extent
    }

    /// Adds its contacts with the plane `p·normal = offset`, each of its corners that is below it.
    pub fn on_plane(&self, pose: Pose6, normal: DVec3, offset: f64, out: &mut Vec<ContactPoint>) {
        match &self.form {
            Form::Box(b) => points_vs_plane(box_corners(b), pose, normal, offset, out),
            Form::Convex(points, _) => {
                points_vs_plane(points.iter().copied(), pose, normal, offset, out);
            }
        }
    }

    /// Adds its contacts with another body's solid. Their normals push this one out.
    pub fn against(&self, pose: Pose6, b: &Solid, b_pose: Pose6, out: &mut Vec<ContactPoint>) {
        let (pa, pb) = (self.placed(pose), b.placed(b_pose));
        let (a_box, b_box) = (self.cuboid(), b.cuboid());
        if let (Form::Box(_), Form::Box(_)) = (&self.form, &b.form) {
            box_pair(&a_box, &pa, &b_box, &pb, 0.0, out);
        } else if let (Some(a), Some(b)) = (self.hull(&a_box), b.hull(&b_box)) {
            pfm_pair(a, &pa, b, &pb, 0.0, out);
        }
    }

    fn placed(&self, pose: Pose6) -> Pose {
        match &self.form {
            Form::Box(b) => box_pose(pose, b),
            Form::Convex(..) => body_pose(pose),
        }
    }

    fn cuboid(&self) -> Cuboid {
        Cuboid::new(to_v(self.extent.half_extents))
    }

    /// What parry tries it as, `cuboid` being a box's. Nothing for corners with no hull.
    fn hull<'a>(&'a self, cuboid: &'a Cuboid) -> Option<&'a dyn Hull> {
        match &self.form {
            Form::Box(_) => Some(cuboid),
            Form::Convex(_, hull) => hull.as_ref().map(|h| h as &dyn Hull),
        }
    }
}

/// A shape [`pfm_pair`] takes.
trait Hull: PolygonalFeatureMap + Shape {}
impl<T: PolygonalFeatureMap + Shape> Hull for T {}

#[cfg(test)]
mod tests;
