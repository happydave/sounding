//! Screen-space maths for the markers on other craft (WI 2975): projection into the window, the
//! off-screen edge point and its arrow, range and closing speed, and their text. Pure, so the markers
//! are tested without a renderer.

use bevy::math::{DVec3, Rect, Vec2, Vec3};
use bevy::ui::Val;

/// Points nearer than this in front of the camera (metres) count as behind it.
const NEAR_M: f32 = 0.1;
/// Inset of the off-screen pointer from the window's sides and top (logical pixels).
const EDGE_MARGIN_PX: f32 = 24.0;
/// Its inset from the bottom, which keeps it clear of the camera and help lines.
const EDGE_MARGIN_BOTTOM_PX: f32 = 64.0;
/// Closing speeds under this magnitude (m/s) read as steady.
const STEADY_MPS: f64 = 0.5;
/// Ranges under this (metres) give no direction, so no closing speed.
const MIN_RANGE_M: f64 = 1e-3;

/// Where a point lands relative to the window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScreenPos {
    /// Inside the window, at this logical pixel (origin top-left, y down).
    On(Vec2),
    /// Outside the window or behind the camera: the unit direction to it from the window centre, in
    /// pixel space (y down).
    Off(Vec2),
}

/// Projects `view`, a point in camera space (x right, y up, −z forward), through a perspective camera
/// with vertical field of view `fov_y` (radians) into a window of logical `size`.
pub fn project(view: Vec3, fov_y: f32, size: Vec2) -> ScreenPos {
    let t = (fov_y * 0.5).tan();
    let aspect = size.x / size.y;
    if view.z < -NEAR_M {
        let depth = -view.z;
        let p = Vec2::new(
            size.x * 0.5 * (1.0 + view.x / depth / (t * aspect)),
            size.y * 0.5 * (1.0 - view.y / depth / t),
        );
        if p.x >= 0.0 && p.x <= size.x && p.y >= 0.0 && p.y <= size.y {
            return ScreenPos::On(p);
        }
    }
    // Perspective scales x and y alike, so the pixel-space direction is (x, −y) in front and behind.
    let dir = Vec2::new(view.x, -view.y).normalize_or_zero();
    ScreenPos::Off(if dir == Vec2::ZERO { Vec2::Y } else { dir })
}

/// The area the off-screen pointer's edge point stays in: the window inset by the margins.
pub fn pointer_area(size: Vec2) -> Rect {
    Rect::new(
        EDGE_MARGIN_PX,
        EDGE_MARGIN_PX,
        size.x - EDGE_MARGIN_PX,
        size.y - EDGE_MARGIN_BOTTOM_PX,
    )
}

/// The point where a ray from the window centre along `dir` meets the border of `area`, an area that
/// holds the centre.
pub fn edge_point(dir: Vec2, size: Vec2, area: Rect) -> Vec2 {
    let centre = size * 0.5;
    let reach = |d: f32, low: f32, high: f32, from: f32| {
        if d > f32::EPSILON {
            (high - from) / d
        } else if d < -f32::EPSILON {
            (low - from) / d
        } else {
            f32::INFINITY
        }
    };
    let t = reach(dir.x, area.min.x, area.max.x, centre.x)
        .min(reach(dir.y, area.min.y, area.max.y, centre.y));
    if t.is_finite() {
        centre + dir * t.max(0.0)
    } else {
        centre
    }
}

/// The arrow for a pixel-space direction (y down), by octant.
pub fn arrow(dir: Vec2) -> char {
    const ARROWS: [char; 8] = ['→', '↘', '↓', '↙', '←', '↖', '↑', '↗'];
    let octant = (dir.y.atan2(dir.x) / std::f32::consts::FRAC_PI_4).round() as i32;
    ARROWS[octant.rem_euclid(8) as usize]
}

/// Range (metres) and closing speed (m/s, positive while the gap shrinks) between the own craft and a
/// peer, from their positions and velocities in one frame.
pub fn range_and_closing(own: DVec3, own_vel: DVec3, peer: DVec3, peer_vel: DVec3) -> (f64, f64) {
    let gap = peer - own;
    let range = gap.length();
    if range < MIN_RANGE_M {
        return (range, 0.0);
    }
    (range, -gap.dot(peer_vel - own_vel) / range)
}

/// A range for a label: metres under 1 km, two decimals of a kilometre under 100 km.
pub fn fmt_range(m: f64) -> String {
    if m < 1_000.0 {
        format!("{m:.0} m")
    } else if m < 100_000.0 {
        format!("{:.2} km", m / 1_000.0)
    } else {
        format!("{:.0} km", m / 1_000.0)
    }
}

/// A closing speed for a label.
pub fn fmt_closing(v: f64) -> String {
    if v.abs() < STEADY_MPS {
        "steady".to_string()
    } else if v > 0.0 {
        format!("closing {v:.0} m/s")
    } else {
        format!("opening {:.0} m/s", -v)
    }
}

/// A marker's second line: range and closing speed.
pub fn range_line(range: f64, closing: f64) -> String {
    format!("{} · {}", fmt_range(range), fmt_closing(closing))
}

/// The off-screen pointer's text.
pub fn pointer_text(dir: Vec2, player: &str, range: f64, closing: f64) -> String {
    format!("{} {player} {}", arrow(dir), range_line(range, closing))
}

/// Insets that pin a node's corner nearest the window edge at `p`, so the node extends inward from it:
/// `(left, right, top, bottom)`, the unused side of each pair `Val::Auto`. On the centre line it
/// extends right, away from the telemetry block at the top left.
pub fn edge_anchor(p: Vec2, size: Vec2) -> (Val, Val, Val, Val) {
    let (left, right) = if p.x > size.x * 0.5 {
        (Val::Auto, Val::Px(size.x - p.x))
    } else {
        (Val::Px(p.x), Val::Auto)
    };
    let (top, bottom) = if p.y >= size.y * 0.5 {
        (Val::Auto, Val::Px(size.y - p.y))
    } else {
        (Val::Px(p.y), Val::Auto)
    };
    (left, right, top, bottom)
}

/// Insets for a marker root holding a `box_px` box and a label, so the box is centred on `at` and the
/// label extends toward the window centre: `(left, right, label_on_left)`. In the right half the root
/// is pinned by its right edge and lays its box last.
pub fn marker_anchor(at: Vec2, size: Vec2, box_px: f32) -> (Val, Val, bool) {
    if at.x >= size.x * 0.5 {
        (Val::Auto, Val::Px(size.x - at.x - box_px * 0.5), true)
    } else {
        (Val::Px(at.x - box_px * 0.5), Val::Auto, false)
    }
}

#[cfg(test)]
mod tests;
