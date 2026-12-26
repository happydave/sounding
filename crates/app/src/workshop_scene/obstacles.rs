//! The rover pad's obstacles, and the rover's collision shape against them.

use bevy::math::{DMat3, DVec3};
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::collision::{
    craft_body_shape, craft_bounds, Bounds, BoxShape, CollisionShape, ConvexShape,
};
use sounding_sim::contact::{
    body_contact_wrench, shape_vertices, sized_contact, vertices_inverse_mass, ContactParams,
};
use sounding_sim::debris::Shape;
use sounding_sim::rover::{Rover, SUBSTEP_DT as ROVER_SUBSTEP_DT};
use sounding_sim::voxel::VoxelCraft;

/// Supplemental inward-velocity damping for obstacle contact (1/s): unclamped, approach-only damping
/// that bleeds the rover's speed *into* an obstacle so it thuds and stops instead of springing back
/// off the (elastic) penalty contact. Safe against a static obstacle (no reduced-mass instability).
pub(super) const OBSTACLE_CONTACT_DAMP: f64 = 40.0;

/// A few obstacles scattered on the pad to drive into (WI 610): a low wall ahead and a couple of
/// rocks off to the sides, clear of the spawn.
pub(super) fn rover_obstacles() -> Vec<Obstacle> {
    vec![
        Obstacle::new(DVec3::new(0.0, 0.5, 4.0), DVec3::new(2.0, 0.5, 0.25)),
        Obstacle::new(DVec3::new(2.2, 0.4, 2.0), DVec3::new(0.4, 0.4, 0.4)),
        Obstacle::new(DVec3::new(-2.0, 0.35, 2.8), DVec3::new(0.35, 0.35, 0.35)),
    ]
}

/// The course for a craft with vehicle parts (WI 3633): the wall far enough ahead to reach a speed that
/// breaks it, the rocks as far before the wall as [`rover_obstacles`] has them, and a post half way to
/// catch a mirror on.
pub(super) fn vehicle_obstacles(lattice: &VoxelCraft) -> Vec<Obstacle> {
    // It starts with its centre of mass at z = 0.
    let com = lattice
        .mass_properties()
        .map_or(0.0, |mp| mp.center_of_mass.z);
    let nose = craft_bounds(lattice).map_or(0.0, |b| b.aabb_max.z) - com;
    let mut course = rover_obstacles();
    let farther = nose + WALL_AHEAD + course[0].half.z - course[0].body.position.z;
    for o in &mut course {
        o.body.position.z += farther;
    }
    course.push(Obstacle::new(
        DVec3::new(POST_LEFT, 1.5, nose + POST_AHEAD),
        DVec3::new(0.15, 1.5, 0.15),
    ));
    course
}

/// How far ahead of a vehicle's nose the wall's near face is (m).
const WALL_AHEAD: f64 = 30.0;
/// Where a vehicle's post is, ahead of its nose and to its left (m).
const POST_AHEAD: f64 = 15.0;
const POST_LEFT: f64 = 3.0;

/// A static collidable obstacle on the rover pad (WI 610): a fixed box the rover bumps into.
pub(super) struct Obstacle {
    /// Fixed body at the box centre (zero velocity, effectively infinite mass).
    pub(super) body: ActiveBody,
    pub(super) shape: CollisionShape,
    pub(super) bounds: Option<Bounds>,
    /// The same shape, for the loose pieces.
    pub(super) solid: Shape,
    /// Half-extents (m), for rendering the box mesh.
    pub(super) half: DVec3,
}

impl Obstacle {
    pub(super) fn new(center: DVec3, half: DVec3) -> Self {
        let shape = CollisionShape::CuboidCompound(vec![BoxShape {
            center: DVec3::ZERO,
            half_extents: half,
        }]);
        Self {
            body: ActiveBody::new(center, DVec3::ZERO, 1.0e12, DMat3::IDENTITY),
            solid: Shape::of_obstacle(&shape),
            shape,
            bounds: Some(Bounds {
                aabb_min: -half,
                aabb_max: half,
                sphere_center: DVec3::ZERO,
                sphere_radius: half.length(),
            }),
            half,
        }
    }
}

/// One obstacle's push on the rover for a substep (WIs 610, 672): the contact wrench, with an unclamped
/// damper along the contact normal while the rover still moves into the obstacle, so a hit thuds and
/// stops rather than rebounding. Also returns the contact force before that damper, the structural load
/// that fracture is judged on.
pub(super) fn obstacle_push(
    body: &ActiveBody,
    shape: &CollisionShape,
    com: DVec3,
    obs: &Obstacle,
    contact: &ContactParams,
) -> ((DVec3, DVec3), DVec3) {
    let ((mut force, torque), _) = body_contact_wrench(
        body,
        shape,
        None,
        com,
        &obs.body,
        &obs.shape,
        obs.bounds,
        DVec3::ZERO,
        contact,
    );
    let raw_force = force;
    if force.length_squared() > 1e-9 {
        let n = force.normalize();
        let vn = body.velocity.dot(n);
        if vn < 0.0 {
            force -= n * (vn * OBSTACLE_CONTACT_DAMP * body.mass);
        }
    }
    ((force, torque), raw_force)
}

/// A rover's collision shape (WI 631c): the chassis boxes and convexes with each live wheel's proxy box.
pub(super) fn rover_collision_shape(
    chassis_boxes: &[BoxShape],
    chassis_convexes: &[ConvexShape],
    rover: &Rover,
    com: DVec3,
) -> CollisionShape {
    let mut boxes = chassis_boxes.to_vec();
    boxes.extend(rover.wheel_collider_boxes(com));
    if chassis_convexes.is_empty() {
        CollisionShape::CuboidCompound(boxes)
    } else {
        CollisionShape::Compound {
            boxes,
            convexes: chassis_convexes.to_vec(),
        }
    }
}

/// A lattice's chassis collision parts, wheels left out: its boxes and its shaped cells' convex hulls.
pub(super) fn chassis_parts(lattice: &VoxelCraft) -> (Vec<BoxShape>, Vec<ConvexShape>) {
    match craft_body_shape(lattice) {
        CollisionShape::CuboidCompound(b) => (b, Vec::new()),
        CollisionShape::Compound { boxes, convexes } => (boxes, convexes),
        _ => (Vec::new(), Vec::new()),
    }
}

/// The rover's contact with the pad obstacles, sized once at assembly to its whole collision shape,
/// wheels included, on the chassis body's mass and the lattice's inertia (WI 3121). A wheel that
/// shears off later only removes points, which softens it.
pub(super) fn rover_obstacle_contact(
    lattice: &VoxelCraft,
    rover: &Rover,
    com: DVec3,
) -> ContactParams {
    let (boxes, convexes) = chassis_parts(lattice);
    let shape = rover_collision_shape(&boxes, &convexes, rover, com);
    vertices_inverse_mass(
        rover.body.mass,
        rover.body.inertia,
        com,
        &shape_vertices(&shape),
        1e-6 * lattice.cell_size,
    )
    .map(|inverse| sized_contact(&inverse, ROVER_SUBSTEP_DT))
    .unwrap_or_default()
}
