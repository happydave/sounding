//! The presence store (WI 1331, M4a): pure materialization state for the
//! **live-motion overlay** — per engaged remote vessel the newest received
//! [`MotionFrame`], dead-reckoned to a queried local time.
//!
//! The overlay is never truth: a presence is a rendering feed, latest-wins,
//! never persisted, dropped when the engagement ends. Between frames the pose
//! extrapolates ballistically (`p0 + v0·dt`, attitude advanced by `ω·dt`) up
//! to [`EXTRAPOLATE_MAX_S`]; past [`PRESENCE_FREEZE_S`] of staleness the
//! presence **freezes** at its last extrapolated pose and is flagged — the
//! honest LMP rule already used for rails ghosts, applied to motion. No
//! rollback, no re-simulation of a peer's physics.
//!
//! Pure and clock-free: callers supply local (subspace) time.

use glam::{DQuat, DVec3};
use sounding_sim::engagement::{MotionFrame, EXTRAPOLATE_MAX_S, PRESENCE_FREEZE_S};
use std::collections::BTreeMap;

/// One vessel's newest frame + the local time it was received.
#[derive(Clone, Debug)]
pub struct Presence {
    pub frame: MotionFrame,
    pub received: f64,
}

/// A dead-reckoned pose at a queried local time.
#[derive(Clone, Debug, PartialEq)]
pub struct PresenceState {
    /// Position, metres, in the frame's coordinates.
    pub position: DVec3,
    /// Velocity, m/s.
    pub velocity: DVec3,
    /// Attitude (body → frame), advanced by the angular velocity.
    pub attitude: DQuat,
    /// Angular velocity, rad/s.
    pub angular_velocity: DVec3,
    /// Local seconds since the frame's stamp (may be slightly negative when
    /// the peer's stamp runs marginally ahead; extrapolation clamps at 0).
    pub stale: f64,
    /// Past the freeze threshold: the pose holds at the max extrapolation.
    pub frozen: bool,
    /// The frame's universe-time stamp.
    pub stamp: f64,
}

/// The presence store. Deterministic iteration (BTreeMap by vessel id).
#[derive(Default)]
pub struct PresenceStore {
    by_vessel: BTreeMap<String, Presence>,
}

impl PresenceStore {
    /// Ingests a frame received at local time `t`; a newer-or-equal stamp
    /// replaces the slot, an older one is ignored (newest-wins).
    pub fn ingest(&mut self, frame: MotionFrame, t: f64) {
        let newer = self
            .by_vessel
            .get(&frame.vessel_id)
            .is_none_or(|p| frame.stamp >= p.frame.stamp);
        if newer {
            self.by_vessel
                .insert(frame.vessel_id.clone(), Presence { frame, received: t });
        }
    }

    /// The dead-reckoned state of `vessel_id` at local time `t`, if a frame
    /// is held.
    pub fn state_at(&self, vessel_id: &str, t: f64) -> Option<PresenceState> {
        self.by_vessel
            .get(vessel_id)
            .map(|p| dead_reckon(&p.frame, t))
    }

    /// Every held presence at local time `t`, by vessel id.
    pub fn all_at(&self, t: f64) -> Vec<(String, PresenceState)> {
        self.by_vessel
            .iter()
            .map(|(id, p)| (id.clone(), dead_reckon(&p.frame, t)))
            .collect()
    }

    /// The raw newest frame for `vessel_id`, if held.
    pub fn frame(&self, vessel_id: &str) -> Option<&Presence> {
        self.by_vessel.get(vessel_id)
    }

    /// True when a frame is held for `vessel_id`.
    pub fn has(&self, vessel_id: &str) -> bool {
        self.by_vessel.contains_key(vessel_id)
    }

    /// Held vessel ids (sorted).
    pub fn vessel_ids(&self) -> Vec<String> {
        self.by_vessel.keys().cloned().collect()
    }

    /// Drops one vessel's presence.
    pub fn remove(&mut self, vessel_id: &str) {
        self.by_vessel.remove(vessel_id);
    }

    /// Drops every presence (the engagement ended).
    pub fn clear(&mut self) {
        self.by_vessel.clear();
    }

    /// Number of held presences.
    pub fn len(&self) -> usize {
        self.by_vessel.len()
    }

    /// True when nothing is held.
    pub fn is_empty(&self) -> bool {
        self.by_vessel.is_empty()
    }
}

/// Dead-reckons one frame to local time `t` (pure): ballistic position,
/// attitude rotated by `ω·dt`, `dt` clamped to `[0, EXTRAPOLATE_MAX_S]`; past
/// the freeze threshold the pose holds at the max extrapolation.
pub fn dead_reckon(frame: &MotionFrame, t: f64) -> PresenceState {
    let stale = t - frame.stamp;
    let frozen = stale > PRESENCE_FREEZE_S;
    let dt = stale.clamp(0.0, EXTRAPOLATE_MAX_S);
    let p0 = DVec3::from_array(frame.position);
    let v0 = DVec3::from_array(frame.velocity);
    let q0 = DQuat::from_array(frame.attitude);
    let omega = DVec3::from_array(frame.angular_velocity);
    let position = p0 + v0 * dt;
    let angle = omega.length() * dt;
    let attitude = if angle > 1e-12 {
        (DQuat::from_axis_angle(omega.normalize(), angle) * q0).normalize()
    } else {
        q0.normalize()
    };
    PresenceState {
        position,
        velocity: v0,
        attitude,
        angular_velocity: omega,
        stale,
        frozen,
        stamp: frame.stamp,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sounding_sim::frame::FrameId;

    fn frame(
        vessel: &str,
        stamp: f64,
        pos: [f64; 3],
        vel: [f64; 3],
        omega: [f64; 3],
    ) -> MotionFrame {
        MotionFrame {
            vessel_id: vessel.into(),
            stamp,
            frame: FrameId::CENTRAL_BODY,
            position: pos,
            velocity: vel,
            attitude: [0.0, 0.0, 0.0, 1.0],
            angular_velocity: omega,
            controlled: true,
        }
    }

    #[test]
    fn extrapolates_ballistically_clamps_and_freezes() {
        let mut store = PresenceStore::default();
        store.ingest(
            frame("v", 100.0, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0; 3]),
            100.0,
        );
        // Exact at dt = 0.5.
        let s = store.state_at("v", 100.5).unwrap();
        assert_eq!(s.position, DVec3::new(5.0, 0.0, 0.0));
        assert!(!s.frozen && (s.stale - 0.5).abs() < 1e-12);
        // Clamped at EXTRAPOLATE_MAX_S: 1.5 s later still the 1 s pose.
        let s = store.state_at("v", 101.5).unwrap();
        assert_eq!(s.position, DVec3::new(10.0, 0.0, 0.0));
        assert!(!s.frozen);
        // Past the freeze threshold: flagged, pose held at the max extrapolation.
        let s = store.state_at("v", 103.0).unwrap();
        assert!(s.frozen);
        assert_eq!(s.position, DVec3::new(10.0, 0.0, 0.0));
        // A slightly-ahead stamp (peer marginally ahead): no backward extrapolation.
        let s = store.state_at("v", 99.9).unwrap();
        assert_eq!(s.position, DVec3::ZERO);
        assert!(s.stale < 0.0);
    }

    #[test]
    fn attitude_rotates_by_omega_dt() {
        let f = frame(
            "v",
            0.0,
            [0.0; 3],
            [0.0; 3],
            [0.0, std::f64::consts::FRAC_PI_2, 0.0],
        );
        let s = dead_reckon(&f, 1.0);
        // A quarter turn about +Y after 1 s: +X maps to −Z.
        let x = s.attitude * DVec3::X;
        assert!((x - DVec3::new(0.0, 0.0, -1.0)).length() < 1e-9, "{x}");
        // Zero spin keeps the attitude.
        let f0 = frame("v", 0.0, [0.0; 3], [0.0; 3], [0.0; 3]);
        assert_eq!(dead_reckon(&f0, 5.0).attitude, DQuat::IDENTITY);
    }

    #[test]
    fn newest_stamp_wins_and_clear_drops_everything() {
        let mut store = PresenceStore::default();
        store.ingest(frame("v", 10.0, [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]), 10.0);
        store.ingest(frame("v", 5.0, [9.0, 0.0, 0.0], [0.0; 3], [0.0; 3]), 10.0); // older: ignored
        assert_eq!(store.state_at("v", 10.0).unwrap().position.x, 1.0);
        store.ingest(frame("w", 10.0, [2.0, 0.0, 0.0], [0.0; 3], [0.0; 3]), 10.0);
        assert_eq!(store.vessel_ids(), vec!["v".to_string(), "w".to_string()]);
        assert_eq!(store.all_at(10.0).len(), 2);
        store.remove("v");
        assert!(!store.has("v") && store.has("w"));
        store.clear();
        assert!(store.is_empty());
    }
}
