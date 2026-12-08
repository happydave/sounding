//! World coordinates and reference-frame handling (WI 497).
//!
//! The authoritative simulation works in **f64 3D world coordinates** expressed
//! relative to a named **body-centered inertial reference frame**. A coordinate
//! is therefore never ambiguous about which body's frame it lives in: it carries
//! a [`FrameId`].
//!
//! Today the universe has a single central body, so exactly one frame exists
//! ([`FrameId::CENTRAL_BODY`]) and the transform from a body-centered frame to the
//! canonical world frame is the identity. [`WorldPos::transform_to`] is the
//! documented seam where multi-body sphere-of-influence transforms (the on-rails
//! ↔ active hand-off, WI 508) and floating-origin rebasing (WI 504) will later
//! compose; it is deliberately minimal now.

use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Identity of a body-centered inertial reference frame.
///
/// Each celestial body defines an inertial frame centered on it. With a single
/// central body today, only [`FrameId::CENTRAL_BODY`] exists; additional frames
/// are introduced when multiple bodies and sphere-of-influence transitions arrive.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct FrameId(pub u32);

impl FrameId {
    /// The single central body's inertial frame, which is also the canonical
    /// world frame today (and the root frame of a multi-body universe).
    pub const CENTRAL_BODY: FrameId = FrameId(0);
}

/// Supplies the relative state of one body-centered inertial frame's origin with
/// respect to another at a given time — exactly the data a frame transform needs.
/// Because the frames are inertial (non-rotating), the transform between them is a
/// pure translation by this offset. Implemented by the multi-body universe
/// (`universe::Universe`, WI 528); kept as a trait here so `frame.rs` stays free of
/// an `Orbit`/universe dependency.
pub trait FrameTree {
    /// Position and velocity of `from`'s origin expressed in `reference`'s frame at
    /// time `t`. `Some((ZERO, ZERO))` when `from == reference`; `None` if either
    /// frame is unknown.
    fn relative_state(&self, from: FrameId, reference: FrameId, t: f64) -> Option<(DVec3, DVec3)>;
}

/// An f64 3D position in a specific body-centered inertial frame.
///
/// The inner [`DVec3`] is public so full vector math is available; the [`FrameId`]
/// keeps the coordinate unambiguous about its frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldPos {
    /// The frame this position is expressed in.
    pub frame: FrameId,
    /// Position, world units (metres), f64.
    pub pos: DVec3,
}

impl WorldPos {
    /// Constructs a position in `frame`.
    pub fn new(frame: FrameId, pos: DVec3) -> Self {
        Self { frame, pos }
    }

    /// Distance from the frame's central body (the frame origin). Used to derive
    /// altitude/depth for fluid-medium sampling.
    pub fn radius(&self) -> f64 {
        self.pos.length()
    }

    /// Expresses this position in `target` at time `t`, using `frames` for the
    /// relative state of the two frame origins. Because body-centered frames are
    /// inertial (non-rotating), this is a translation: `pos_target = pos_self +
    /// (origin_self − origin_target)`. Returns the identity for the same frame and
    /// `None` if a frame is unknown to `frames` (WI 528).
    pub fn transform_to(&self, target: FrameId, frames: &impl FrameTree, t: f64) -> Option<DVec3> {
        let (offset, _) = frames.relative_state(self.frame, target, t)?;
        Some(self.pos + offset)
    }
}

/// An f64 3D velocity in a specific body-centered inertial frame.
///
/// Interpreted in the **same** body-centered frame as the position it accompanies.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldVel {
    /// The frame this velocity is expressed in.
    pub frame: FrameId,
    /// Velocity, world units per second (m/s), f64.
    pub vel: DVec3,
}

impl WorldVel {
    /// Constructs a velocity in `frame`.
    pub fn new(frame: FrameId, vel: DVec3) -> Self {
        Self { frame, vel }
    }

    /// Expresses this velocity in `target` at time `t`: `vel_target = vel_self +
    /// (vel_origin_self − vel_origin_target)` (inertial frames, WI 528).
    pub fn transform_to(&self, target: FrameId, frames: &impl FrameTree, t: f64) -> Option<DVec3> {
        let (_, vel_offset) = frames.relative_state(self.frame, target, t)?;
        Some(self.vel + vel_offset)
    }
}

#[cfg(test)]
mod tests;
