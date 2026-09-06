//! Shared-active-engagement wire types (WI 1331, multiplayer M4a).
//!
//! The M4 amendment (`tickets/docs/projects/sounding/multiplayer/design-m4.md`)
//! reintroduces live motion under one rule: **an overlay, never the truth**.
//! A [`MotionFrame`] is an ephemeral, latest-wins rendering/adjudication feed
//! for vessels inside an engagement — never persisted, never a persist
//! `Payload`, never a substitute for the vessel record. These types are the
//! push channel's vocabulary, shared by the universe server (validate + relay)
//! and the net-adapter core (publish + presences); the sim itself does not
//! consume them. Headless, serde-only.
//!
//! The tunables the amendment left to planning live here as named constants
//! (WI 1331 plan §Required Behaviors), one place for every crate.

use crate::frame::FrameId;
use serde::{Deserialize, Serialize};

/// Proximity envelope: vessels closer than this (metres) are engagement
/// candidates.
pub const ENGAGE_RADIUS_M: f64 = 2000.0;
/// Leave hysteresis: a member farther than `LEAVE_FACTOR × ENGAGE_RADIUS_M`
/// from every other member for `LEAVE_GRACE_S` leaves.
pub const LEAVE_FACTOR: f64 = 1.5;
/// Seconds beyond the leave radius before a member leaves.
pub const LEAVE_GRACE_S: f64 = 2.0;
/// A candidacy report expires after this many wall seconds.
pub const CANDIDACY_WINDOW_S: f64 = 5.0;
/// Client motion-frame send period, seconds (10 Hz).
pub const FRAME_PERIOD_S: f64 = 0.1;
/// Server-enforced minimum interval between accepted frames per vessel (the
/// rate cap; 25 Hz).
pub const FRAME_MIN_INTERVAL_S: f64 = 0.04;
/// A presence older than this (seconds of local time) freezes at its last
/// extrapolated pose and is flagged.
pub const PRESENCE_FREEZE_S: f64 = 2.0;
/// Dead-reckoning never extrapolates further than this past a frame's stamp.
pub const EXTRAPOLATE_MAX_S: f64 = 1.0;
/// Render smoothing time constant toward the dead-reckoned target.
pub const SMOOTH_TAU_S: f64 = 0.1;
/// A member behind its subspace's derived clock by more than this is demoted
/// (an adjudicator over it dissolves the engagement) — the WI 1223 position.
pub const DRIFT_BUDGET_S: f64 = 2.0;
/// The adjudicator's spatial-sanity window after formation.
pub const SANITY_WINDOW_S: f64 = 5.0;
/// Members farther apart than `SANITY_FACTOR × ENGAGE_RADIUS_M` fail sanity.
pub const SANITY_FACTOR: f64 = 2.0;
/// A member silent on the motion feed for this long (after the sanity window)
/// is reported by the adjudicator.
pub const ADJUDICATOR_FEED_TIMEOUT_S: f64 = 5.0;

/// One live-motion sample of a vessel: kinematic state stamped with the
/// sender's **universe time** in an explicit frame — the same currency
/// discipline as records, applied to motion (never wall time, never render
/// state). Newest-wins per vessel everywhere it is held.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotionFrame {
    /// The vessel this frame describes (its holder is the only legal sender).
    pub vessel_id: String,
    /// Universe time at which this state holds (the sender's subspace time).
    pub stamp: f64,
    /// Reference frame of `position`/`velocity` (body-centred inertial).
    pub frame: FrameId,
    /// Position, metres.
    pub position: [f64; 3],
    /// Velocity, m/s.
    pub velocity: [f64; 3],
    /// Attitude (body → frame) as a unit quaternion, `[x, y, z, w]`.
    pub attitude: [f64; 4],
    /// Angular velocity in the frame, rad/s.
    pub angular_velocity: [f64; 3],
    /// The holder is actively controlling the craft (vs coasting).
    #[serde(default)]
    pub controlled: bool,
}

impl MotionFrame {
    /// True iff every numeric field is finite (the R4 hygiene rule for
    /// motion; JSON cannot carry a non-finite float, so this is the guard on
    /// both the pre-encode and the post-decode side).
    pub fn is_finite(&self) -> bool {
        self.stamp.is_finite()
            && self.position.iter().all(|v| v.is_finite())
            && self.velocity.iter().all(|v| v.is_finite())
            && self.attitude.iter().all(|v| v.is_finite())
            && self.angular_velocity.iter().all(|v| v.is_finite())
    }
}

/// One engaged vessel and the session holding it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngagementMember {
    pub vessel_id: String,
    pub session_id: String,
    /// Holder's player name (display; may be empty on the wire).
    #[serde(default)]
    pub player: String,
}

/// The server's picture of one engagement (ephemeral protocol state).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngagementInfo {
    /// Engagement id (server-minted).
    pub id: String,
    /// The one subspace it lives in.
    pub subspace_id: String,
    /// The adjudicator's session id.
    pub adjudicator: String,
    /// Member vessels with their holders.
    pub members: Vec<EngagementMember>,
    /// Universe time at which it opened.
    pub opened_at: f64,
}

/// A pending formation an idle adjudicator is asked to host: the subspace
/// to move to and its derived time/rate (read *before* the adjudicator
/// anchors — the forward-join legality argument in the WI 1331 plan).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Assignment {
    pub subspace_id: String,
    pub universe_time: f64,
    pub rate: f64,
}

/// A membership event on the push channel. `name` is one of `formed`,
/// `joined`, `left`, `demoted`, `dissolved`, `assign`; the optional fields
/// carry what that event needs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PushEvent {
    pub name: String,
    /// The engagement after the event (absent once dissolved).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engagement: Option<EngagementInfo>,
    /// `demoted`: the fresh singleton subspace the member now occupies.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subspace_id: Option<String>,
    /// `joined`/`left`: the vessel concerned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vessel_id: Option<String>,
    /// `left`/`dissolved`/`demoted`: why.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// `demoted`: the measured drift that exceeded the budget.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drift_s: Option<f64>,
    /// `assign`: the pending formation to host.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assignment: Option<Assignment>,
}

impl PushEvent {
    /// A bare event with only its name.
    pub fn named(name: &str) -> Self {
        Self {
            name: name.to_string(),
            engagement: None,
            subspace_id: None,
            vessel_id: None,
            reason: None,
            drift_s: None,
            assignment: None,
        }
    }
}

/// The push channel's message envelope (JSON text frames, both directions):
/// `{"kind":"frame","frame":{…}}` or `{"kind":"event","event":{…}}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PushMessage {
    /// A vessel's live-motion sample (client → server, relayed to the
    /// engagement's other members + adjudicator).
    Frame { frame: MotionFrame },
    /// A membership event (server → client).
    Event { event: PushEvent },
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(stamp: f64) -> MotionFrame {
        MotionFrame {
            vessel_id: "v-1".into(),
            stamp,
            frame: FrameId::CENTRAL_BODY,
            position: [1.0, 2.0, 3.0],
            velocity: [0.5, 0.0, -0.5],
            attitude: [0.0, 0.0, 0.0, 1.0],
            angular_velocity: [0.0, 0.1, 0.0],
            controlled: true,
        }
    }

    #[test]
    fn envelope_round_trips_and_is_kind_tagged() {
        let msg = PushMessage::Frame { frame: frame(10.0) };
        let json = serde_json::to_string(&msg).unwrap();
        assert!(json.starts_with(r#"{"kind":"frame""#), "{json}");
        let back: PushMessage = serde_json::from_str(&json).unwrap();
        assert_eq!(back, msg);

        let mut ev = PushEvent::named("demoted");
        ev.subspace_id = Some("s-2".into());
        ev.drift_s = Some(3.5);
        let json = serde_json::to_string(&PushMessage::Event { event: ev.clone() }).unwrap();
        assert!(json.contains(r#""kind":"event""#) && json.contains(r#""name":"demoted""#));
        assert!(!json.contains("assignment"), "absent optionals are omitted");
        let back: PushMessage = serde_json::from_str(&json).unwrap();
        assert_eq!(back, PushMessage::Event { event: ev });
    }

    #[test]
    fn finiteness_guard_catches_every_field() {
        assert!(frame(1.0).is_finite());
        let mut f = frame(f64::NAN);
        assert!(!f.is_finite());
        f = frame(1.0);
        f.attitude[3] = f64::INFINITY;
        assert!(!f.is_finite());
        f = frame(1.0);
        f.angular_velocity[1] = f64::NEG_INFINITY;
        assert!(!f.is_finite());
    }
}
