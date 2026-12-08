//! Durable vessel identity + the vessel record (WI 855, multiplayer arc).
//!
//! The **vessel record** is the multiplayer sync unit and the future world-save
//! element (design: `tickets/docs/projects/sounding/multiplayer/design.md`): a
//! vessel's semantic state — structure + rails motion — stamped with the
//! **universe time** at which it is true, so any receiver materializes it in its
//! own time-stream by rails arithmetic alone. No positions-at-wall-times, ever.
//!
//! **Vessel identity is instance identity**, deliberately distinct from
//! [`CraftSubgraph`]'s `id` (a document/slug identity): two spawns of one
//! blueprint share the blueprint's document id but are different vessels. An id
//! is minted when a craft first becomes a shareable universe instance and is
//! kept for the vessel's life across saves, hand-offs, and servers (the FTL
//! requirement).
//!
//! Headless and networking-free: this module defines the artifact and its
//! assembly/materialization; the universe server (WI 856) and the net adapter
//! (WI 857) move it. Record-content *validation* (size caps, finiteness) is
//! deliberately the server's job (design R4), not encoded here.

use crate::frame::{FrameId, WorldPos};
use crate::orbit::Orbit;
use crate::persist::CraftSubgraph;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Mints a fresh, globally-unique vessel id (hyphenated UUIDv4).
///
/// Client-minted at first share (design decision: survives server migration and
/// keeps ids stable across the FTL export/import seam, unlike server-minted ids).
pub fn mint_vessel_id() -> String {
    uuid::Uuid::new_v4().to_string()
}

/// A vessel's rails motion state at the record's universe-time stamp.
///
/// Both variants are pure functions of time — the reason cross-subspace
/// materialization is arithmetic, never simulation (the LMP extrapolate rule as
/// architecture). An actively-flying vessel has no analytic future and is *not*
/// representable here by design: its record simply goes stale (`live` flag on
/// the record) until it next enters rails.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum MotionState {
    /// On a conic about `frame`'s central body: the existing analytic [`Orbit`]
    /// elements (elliptical or hyperbolic), propagated closed-form.
    Conic { frame: FrameId, orbit: Orbit },
    /// Fixed to a body: landed/splashed is rails too (a surface fix in the
    /// body's frame, time-invariant here; body rotation is a later concern
    /// alongside the app's landed representation).
    SurfaceFix { position: WorldPos },
}

impl MotionState {
    /// The frame this motion is expressed in.
    pub fn frame(&self) -> FrameId {
        match self {
            MotionState::Conic { frame, .. } => *frame,
            MotionState::SurfaceFix { position } => position.frame,
        }
    }

    /// Rails-propagates to universe time `t`: a frame-tagged position, by
    /// arithmetic only. The conic delegates to the one closed-form propagator
    /// (planar orbit embedded at z = 0, the WI 508 hand-off convention); a
    /// surface fix is time-invariant.
    pub fn position_at(&self, t: f64) -> WorldPos {
        match self {
            MotionState::Conic { frame, orbit } => {
                let (p, _v) = orbit.position_velocity(t);
                WorldPos::new(*frame, DVec3::new(p.x, p.y, 0.0))
            }
            MotionState::SurfaceFix { position } => *position,
        }
    }
}

/// A terminal fate: the R2 tombstone. A record carrying a fate is a vessel's
/// final state; observers *behind* `stamp` still materialize the vessel until
/// their own clock passes it (the causality rule), so the last structure/motion
/// remain present and materializable.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Fate {
    /// Destroyed (breakup, crash — the applied-destructive-event outcome).
    Destroyed,
    /// Recovered (deliberately removed from the universe, e.g. mission end).
    Recovered,
    /// Departed to another universe server (the FTL seam, WI 1221): terminal
    /// *in the universe that was left* — uniquely among fates, a later
    /// arrival (re-import at-or-after this stamp) may supersede it.
    Departed,
}

/// The FTL export artifact (WI 1221): a vessel record traveling between
/// universe servers as a portable, versioned envelope — over the wire or
/// through a file. Shared by `sounding_server` (mint/validate) and
/// `sounding_netclient` (carry); the record inside rides the persist line's
/// own versioning.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VesselExport {
    /// Server protocol version that minted this artifact (equality-checked on
    /// import, like the handshake).
    pub protocol_version: u32,
    /// The exporting universe's content identity (must equal the importing
    /// universe's — two servers must resolve the same catalog).
    pub content_identity: String,
    /// Universe time at which the vessel left its origin universe (the
    /// departure marker's stamp there).
    pub departed_at: f64,
    /// The traveling state: the vessel's last record — identity, structure,
    /// motion, its own stamp; authority/subspace cleared (they are per-universe
    /// vocabulary and do not travel).
    pub record: VesselRecord,
}

/// The vessel record: identity + ownership + time-stamped semantic state.
///
/// Serialized additively on the persist line (a [`crate::persist::Payload`]
/// variant; format version unchanged per the documented additive-variant rule).
/// Optional fields are default-absent so minimal records stay minimal; the
/// authority/subspace/session vocabulary is owned by the server protocol
/// (WI 856) — here they are opaque identifiers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VesselRecord {
    /// Durable, globally-unique instance id ([`mint_vessel_id`]).
    pub vessel_id: String,
    /// Human-facing display name.
    pub name: String,
    /// Owning player identity (opaque; protocol vocabulary is WI 856's).
    pub owner: String,
    /// Session currently holding write authority, if any (single-writer lock).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub authority: Option<String>,
    /// Subspace (time-stream) the owner occupied when this state was published.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subspace: Option<String>,
    /// Universe time (SI seconds, the sim clock axis) at which this state holds.
    pub stamp: f64,
    /// The structure: the versioned craft subgraph (lattice, devices, panels,
    /// shapes — the persist line's craft-scope payload, embedded whole).
    pub structure: CraftSubgraph,
    /// Rails motion at `stamp`.
    pub motion: MotionState,
    /// Owner is currently flying this vessel in the active gear (its shared
    /// state is going stale; peers show last-known). Default false.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub live: bool,
    /// Terminal tombstone (R2), absent while the vessel exists.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fate: Option<Fate>,
}

impl VesselRecord {
    /// Assembles a record from live rails parts: a craft on `orbit` about
    /// `frame`'s body, structure `structure`, true at universe time `stamp`.
    pub fn from_rails(
        vessel_id: impl Into<String>,
        name: impl Into<String>,
        owner: impl Into<String>,
        stamp: f64,
        frame: FrameId,
        orbit: Orbit,
        structure: CraftSubgraph,
    ) -> Self {
        Self {
            vessel_id: vessel_id.into(),
            name: name.into(),
            owner: owner.into(),
            authority: None,
            subspace: None,
            stamp,
            structure,
            motion: MotionState::Conic { frame, orbit },
            live: false,
            fate: None,
        }
    }

    /// Assembles a record for a landed/splashed vessel fixed at `position`.
    pub fn from_surface(
        vessel_id: impl Into<String>,
        name: impl Into<String>,
        owner: impl Into<String>,
        stamp: f64,
        position: WorldPos,
        structure: CraftSubgraph,
    ) -> Self {
        Self {
            vessel_id: vessel_id.into(),
            name: name.into(),
            owner: owner.into(),
            authority: None,
            subspace: None,
            stamp,
            structure,
            motion: MotionState::SurfaceFix { position },
            live: false,
            fate: None,
        }
    }

    /// True if this record is a tombstone (terminal; see [`Fate`]).
    pub fn is_tombstone(&self) -> bool {
        self.fate.is_some()
    }

    /// Materialization: rails-propagates the recorded motion to universe time
    /// `t` (arithmetic only — see [`MotionState::position_at`]). Answers for
    /// tombstoned records too: an observer behind the tombstone still sees the
    /// vessel at its last state (the causality rule).
    pub fn position_at(&self, t: f64) -> WorldPos {
        self.motion.position_at(t)
    }

    /// Materialization: the structure to spawn from (the reverse of assembly —
    /// the embedded subgraph is the complete persist-grade craft).
    pub fn structure(&self) -> &CraftSubgraph {
        &self.structure
    }
}

#[cfg(test)]
mod tests;
