//! The Test chase cameras, and how far back Build's stands.

use bevy::camera::PerspectiveProjection;
use bevy::prelude::*;

use sounding_sim::collision::craft_bounding_radius;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::voxel::VoxelCraft;

use crate::craft_library::CraftLoaded;
use crate::editor::{EditorState, OrbitCam};
use crate::floating_origin::{AnchorCamera, WorldPlacement};
use crate::gamepad::{orbit_offset, ChaseLook};

use super::markers::RoverTestCam;
use super::world::WorkshopWorld;

/// The share of the Test camera's vertical field of view that the build's bounding sphere spans
/// (WI 3122).
const CHASE_FRAME_SHARE: f64 = 0.45;

/// The least gap (m) between the build's bounding sphere and a Test chase camera, which keeps a tiny
/// build clear of the 0.1 m near plane.
const CHASE_MIN_GAP_M: f64 = 0.3;

/// The rocket chase camera's direction from the craft.
const ROCKET_CHASE_DIR: Vec3 = Vec3::new(14.0, 7.0, 16.0);

/// The rover chase camera's look target and its eye offset from that target, before sizing: the
/// eye sits behind and above the rover and looks a little ahead of it.
const ROVER_CHASE_TARGET: Vec3 = Vec3::new(0.0, 1.0, 4.0);

const ROVER_CHASE_OFFSET: Vec3 = Vec3::new(0.0, 6.0, -20.0);

/// The chase distance (m) at which a build of bounding radius `radius` spans [`CHASE_FRAME_SHARE`]
/// of the Test camera's vertical field of view, and at least [`CHASE_MIN_GAP_M`] beyond the build
/// (WI 3122). The Test cameras are `Camera3d::default()`, so their field of view is Bevy's default.
pub(super) fn chase_distance(radius: f64) -> f64 {
    let fov = PerspectiveProjection::default().fov as f64;
    (radius / (CHASE_FRAME_SHARE * fov * 0.5).sin()).max(radius + CHASE_MIN_GAP_M)
}

/// Moves Build's camera back to the chase distance if it is nearer, so that all of a craft that was
/// opened is in view (WI 3631).
pub(super) fn frame_build(cam: &mut OrbitCam, craft: &VoxelCraft) {
    let radius = craft_bounding_radius(craft).unwrap_or(0.0);
    cam.back_to(chase_distance(radius) as f32);
}

/// Frames a craft loaded from the library.
pub(super) fn frame_loaded_craft(
    mut loaded: MessageReader<CraftLoaded>,
    editor: Res<EditorState>,
    mut cam: ResMut<OrbitCam>,
) {
    if loaded.read().count() > 0 {
        frame_build(&mut cam, &editor.craft);
    }
}

/// The rocket chase camera's eye offset from the craft: [`ROCKET_CHASE_DIR`] at the chase distance,
/// orbited by the free-look (WI 665), which keeps the distance.
pub(super) fn rocket_chase_offset(radius: f64, look: &ChaseLook) -> Vec3 {
    let base = ROCKET_CHASE_DIR.normalize() * chase_distance(radius) as f32;
    orbit_offset(base, look.yaw, look.pitch)
}

/// The rover chase camera's look target and eye, in the rover-anchored render frame (the rover's
/// CoM at the origin): the default pose scaled so the eye sits at the chase distance from the CoM.
pub(super) fn rover_chase_pose(radius: f64, look: &ChaseLook) -> (Vec3, Vec3) {
    let k = chase_distance(radius) as f32 / (ROVER_CHASE_TARGET + ROVER_CHASE_OFFSET).length();
    let target = ROVER_CHASE_TARGET * k;
    let eye = target + orbit_offset(ROVER_CHASE_OFFSET * k, look.yaw, look.pitch);
    (target, eye)
}

pub(super) fn follow_camera(
    world: Res<WorkshopWorld>,
    look: Res<ChaseLook>,
    mut camera: Query<(&mut Transform, &mut WorldPlacement), With<AnchorCamera>>,
) {
    if world.rover.is_some() {
        return; // the rover uses its own chase camera (rover-anchored rendering), see rover_chase_camera
    }
    if let Ok((mut tf, mut placement)) = camera.single_mut() {
        let target = world.focus();
        let eye = target + rocket_chase_offset(world.view_radius, &look).as_dvec3();
        placement.0 = WorldPos::new(FrameId::CENTRAL_BODY, eye);
        let look_dir = (target - eye).as_vec3().normalize_or_zero();
        if look_dir != Vec3::ZERO {
            tf.rotation = Transform::default().looking_to(look_dir, Vec3::Y).rotation;
        }
    }
}

/// Orbits the rover's chase camera with the gamepad free-look (WI 665). The rover renders anchored
/// near the origin (terrain scrolls beneath it), so the camera orbits a fixed render point; `(0, 0)`
/// reproduces the static framing `enter_test` spawns.
pub(super) fn rover_chase_camera(
    world: Res<WorkshopWorld>,
    look: Res<ChaseLook>,
    mut camera: Query<&mut Transform, With<RoverTestCam>>,
) {
    let Some(rs) = &world.rover else {
        return;
    };
    if let Ok(mut tf) = camera.single_mut() {
        let (target, eye) = rover_chase_pose(rs.view_radius, &look);
        *tf = Transform::from_translation(eye).looking_at(target, Vec3::Y);
    }
}

/// Reset the chase free-look to the default view on entering Test (WI 665), so a held view doesn't
/// carry over between sessions.
pub(super) fn reset_chase_look(mut look: ResMut<ChaseLook>) {
    look.reset();
}
