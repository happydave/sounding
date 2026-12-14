//! The flight scenes' camera (WI 2975): the chase view, turned by mouse drag or the right stick and
//! zoomed by the wheel, and the target view, which frames the nearest other craft from behind the own
//! craft.

use bevy::math::DVec3;
use bevy::prelude::*;

use crate::gamepad::{orbit_offset, ChaseLook};
use crate::peer_marker::fmt_range;

/// The chase view's eye offset from the craft at the default look and zoom (metres).
pub const CHASE_OFFSET: Vec3 = Vec3::new(16.0, 7.0, 16.0);
/// The target view's eye: this far behind the own craft on the line from the peer (metres)…
const TARGET_BACK_M: f64 = 22.0;
/// …and this far above that line (metres), so the own craft sits below the peer on screen.
const TARGET_RISE_M: f64 = 6.0;
/// Under this range (metres) the line to the peer gives no direction, and the last one is kept.
const MIN_TARGET_RANGE_M: f64 = 1.0;
/// Zoom factor bounds on the view's distance.
const ZOOM_MIN: f32 = 0.25;
const ZOOM_MAX: f32 = 40.0;
/// Drag look rate (rad per logical pixel) and zoom step per wheel unit: the editor's.
const DRAG_RAD_PER_PX: f32 = 0.01;
const ZOOM_STEP: f32 = 0.1;

/// The camera mode and zoom of a flight scene.
#[derive(Resource, Clone, Copy, Debug, PartialEq)]
pub struct FlightCamera {
    /// The target view is selected (it frames the chase view while there is no peer).
    pub target_view: bool,
    /// Multiplies the view's distance from the own craft.
    pub zoom: f32,
    /// The last unit direction from the own craft to the target, kept while the two overlap.
    pub last_dir: Option<DVec3>,
}

impl Default for FlightCamera {
    fn default() -> Self {
        Self {
            target_view: false,
            zoom: 1.0,
            last_dir: None,
        }
    }
}

/// One frame's camera input.
#[derive(Clone, Copy, Debug, Default)]
pub struct CameraInput {
    /// Toggle the target view.
    pub toggle: bool,
    /// Reset the look and zoom.
    pub reset: bool,
    /// Mouse motion (logical pixels) while a look button is held, else zero.
    pub drag: Vec2,
    /// Wheel units, positive away from the user (zooms in).
    pub scroll: f32,
}

/// Applies one frame's input. Drag look turns the chase view only; the target view is a fixed framing.
pub fn apply_input(cam: &mut FlightCamera, look: &mut ChaseLook, input: CameraInput) {
    if input.toggle {
        cam.target_view = !cam.target_view;
    }
    if input.reset {
        cam.zoom = 1.0;
        look.reset();
    }
    if !cam.target_view && input.drag != Vec2::ZERO {
        look.yaw += input.drag.x * DRAG_RAD_PER_PX;
        look.pitch = (look.pitch + input.drag.y * DRAG_RAD_PER_PX)
            .clamp(-ChaseLook::PITCH_LIMIT, ChaseLook::PITCH_LIMIT);
    }
    if input.scroll != 0.0 {
        cam.zoom = (cam.zoom * (1.0 - ZOOM_STEP * input.scroll)).clamp(ZOOM_MIN, ZOOM_MAX);
    }
}

/// The chase view's eye offset from the craft: [`CHASE_OFFSET`] turned by the free-look, scaled by the
/// zoom.
pub fn chase_offset(look: &ChaseLook, zoom: f32) -> Vec3 {
    orbit_offset(CHASE_OFFSET, look.yaw, look.pitch) * zoom
}

/// A target view: where the eye is, what it looks at, its up, and the direction it was built from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetFraming {
    pub eye: DVec3,
    pub look_at: DVec3,
    pub up: DVec3,
    pub dir: DVec3,
}

/// Frames the peer from behind the own craft (pad-local metres), or `None` without a peer, or when the
/// two overlap and no earlier direction is known.
pub fn target_framing(
    own: DVec3,
    peer: Option<DVec3>,
    last_dir: Option<DVec3>,
    zoom: f32,
) -> Option<TargetFraming> {
    let peer = peer?;
    let gap = peer - own;
    let range = gap.length();
    let (dir, sees_peer) = if range >= MIN_TARGET_RANGE_M {
        (gap / range, true)
    } else {
        (last_dir?, false)
    };
    let up = up_across(dir);
    let zoom = f64::from(zoom);
    let eye = own - dir * TARGET_BACK_M * zoom + up * TARGET_RISE_M * zoom;
    let look_at = if sees_peer { peer } else { eye + dir };
    Some(TargetFraming {
        eye,
        look_at,
        up,
        dir,
    })
}

/// The camera's pad-local eye and rotation this frame: the target view when it is selected and can
/// frame the peer, else the chase view (the free-look offset, scaled by the zoom, looking at the craft).
/// A `None` rotation leaves the camera's rotation as it is.
pub fn camera_pose(
    own: DVec3,
    look: &ChaseLook,
    cam: &mut FlightCamera,
    peer: Option<DVec3>,
) -> (DVec3, Option<Quat>) {
    if cam.target_view {
        if let Some(framing) = target_framing(own, peer, cam.last_dir, cam.zoom) {
            cam.last_dir = Some(framing.dir);
            let rotation = Transform::default()
                .looking_to(
                    (framing.look_at - framing.eye).as_vec3(),
                    framing.up.as_vec3(),
                )
                .rotation;
            return (framing.eye, Some(rotation));
        }
    }
    let eye = own + chase_offset(look, cam.zoom).as_dvec3();
    let look_dir = (own - eye).as_vec3().normalize_or_zero();
    let rotation = (look_dir != Vec3::ZERO)
        .then(|| Transform::default().looking_to(look_dir, Vec3::Y).rotation);
    (eye, rotation)
}

/// World up made perpendicular to `dir`; a horizontal one when `dir` is within 0.1° of vertical.
fn up_across(dir: DVec3) -> DVec3 {
    let up = DVec3::Y - dir * dir.y;
    if up.length() > 0.1_f64.to_radians().sin() {
        return up.normalize();
    }
    let level = DVec3::new(1.0, 0.0, 1.0).normalize();
    (level - dir * level.dot(dir)).normalize()
}

/// The camera line: the mode and its keys, and in the target view the peer and its range.
pub fn camera_line(cam: &FlightCamera, target: Option<(&str, f64)>) -> String {
    if !cam.target_view {
        return "camera: chase · right/middle-drag look · wheel zoom · Tab target · Home reset"
            .to_string();
    }
    let keys = "Tab chase · wheel zoom · Home reset";
    match target {
        Some((name, range)) => format!("camera: TARGET {name} {} · {keys}", fmt_range(range)),
        None => format!("camera: TARGET (no other craft) · {keys}"),
    }
}

#[cfg(test)]
mod tests;
