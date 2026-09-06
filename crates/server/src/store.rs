//! The universe store: vessel-record table + subspace registry + authority
//! ledger + session leases. **Pure and clock-free** — every operation takes an
//! explicit `now` (monotonic seconds, caller-supplied), so time is fully
//! test-controlled and the store never simulates or reads a clock.
//!
//! Rules enforced here (multiplayer design, `tickets/docs/projects/sounding/
//! multiplayer/design.md`):
//! - **Bounded storage**: exactly one current record per vessel id (a tombstone
//!   is that one row); a monotonic change cursor; no queues, no history.
//! - **Single-writer authority**: first publish of an unknown vessel grants the
//!   publisher authority; later writes require it; a tombstone releases it
//!   (R2); claim needs unheld + not tombstoned + claimant time ≥ record stamp
//!   (the causality guard); transfer is atomic release+claim.
//! - **Causality**: a session's reported universe time is non-decreasing; a
//!   vessel's record stamps are non-decreasing.
//! - **R4 hygiene**: motion-state finiteness checked before storing (the size
//!   cap is the router's, at the byte boundary).
//! - **R5 leases**: sessions renew on any authenticated request (and explicit
//!   heartbeat); idle-past-TTL sessions are swept, releasing their locks with
//!   the last published record standing.

use crate::engagement::{Candidacy, Engagement, FormationPolicy, FrameSlot, PushStats};
use sounding_sim::engagement::PushEvent;
use sounding_sim::vessel::{Fate, MotionState, VesselExport, VesselRecord};
use std::collections::{BTreeMap, HashMap};

/// The protocol version checked at handshake. Bump on any wire-visible change
/// to the operations or their shapes (the versioned-public-contract NFR).
/// v3 (WI 1221): the FTL export/import ops. v4 (WI 1331): the push channel,
/// engagements, the adjudicator role, heartbeat-reported time.
pub const PROTOCOL_VERSION: u32 = 4;
/// The oldest client version still accepted at handshake (WI 1331): a v3
/// poll-only client is a legal rails-only citizen that never engages — v4 is
/// additive over v3 on every shape it shares.
pub const MIN_PROTOCOL_VERSION: u32 = 3;
/// The wildcard content identity (WI 1331): accepted against any pinned
/// identity and never pinning an unpinned store. For sessions with no content
/// of their own — the adjudicator materializes structure from records.
pub const WILDCARD_CONTENT: &str = "*";

/// Server configuration (transport-independent parts).
#[derive(Clone, Debug)]
pub struct StoreConfig {
    /// Pre-shared invite token exchanged for a session at handshake.
    pub invite_token: String,
    /// Expected content identity (opaque canonical string). `None` ⇒ the first
    /// successful handshake pins it (zero-config LAN default).
    pub content_identity: Option<String>,
    /// Lease TTL in seconds: a session idle longer than this expires.
    pub lease_ttl: f64,
}

impl Default for StoreConfig {
    fn default() -> Self {
        Self {
            invite_token: String::new(),
            content_identity: None,
            lease_ttl: 30.0,
        }
    }
}

/// An R1 subspace time anchor: universe time at a server-monotonic instant,
/// plus the current rate (warp; pause = 0). Current time is derived on demand —
/// the server never advances anything.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Anchor {
    /// Universe time (SI seconds) at `wall`.
    pub universe_time: f64,
    /// Server-monotonic seconds when the anchor was reported.
    pub wall: f64,
    /// Time rate (warp factor; 0 = paused).
    pub rate: f64,
}

impl Anchor {
    /// The subspace's current universe time at server-monotonic `now`.
    pub fn current_time(&self, now: f64) -> f64 {
        self.universe_time + self.rate * (now - self.wall)
    }
}

/// A first-class subspace (WI 1201, M2a): one shared time-stream. Created as
/// a singleton at handshake (fresh-session-per-attempt composes: new attempt ⇒
/// new session ⇒ new subspace); grown by joins; shrunk by detaches and lease
/// expiry; dropped the moment it empties (bounded registry). Runtime-only —
/// like sessions and locks, subspaces do not survive a server restart.
#[derive(Clone, Debug)]
pub struct Subspace {
    /// Public subspace id (UUID).
    pub id: String,
    /// The R1 time anchor, once any member reports one.
    pub anchor: Option<Anchor>,
    /// Public session ids of the members (insertion order).
    pub members: Vec<String>,
}

/// A connected session (a lease). The `id` is public (it names authority in
/// records and the registry); the `token` is the secret bearer credential and
/// never appears in records, registry entries, or saves.
#[derive(Clone, Debug)]
pub struct Session {
    /// Public session id (UUID).
    pub id: String,
    /// Player display identity.
    pub player: String,
    /// Server-monotonic seconds of the last authenticated activity.
    pub last_seen: f64,
    /// The id of the subspace this session occupies (always present: a
    /// handshake creates a singleton subspace).
    pub subspace: String,
    /// The session's most recent reported universe time and the server wall
    /// it arrived at (anchor reports, heartbeats, accepted frames) — the
    /// basis of the WI 1223 drift measurement (WI 1331).
    pub reported: Option<(f64, f64)>,
    /// Registered as an engagement adjudicator (WI 1331).
    pub adjudicator: bool,
    /// The session's fresh proximity candidacy, if any (WI 1331).
    pub(crate) candidacy: Option<Candidacy>,
}

/// A stored record with its change sequence (the cursor unit).
#[derive(Clone, Debug)]
pub(crate) struct StoredRecord {
    pub(crate) record: VesselRecord,
    pub(crate) seq: u64,
}

/// A store operation error: every variant maps to one legible protocol
/// rejection. `msg()` is the wire text.
#[derive(Clone, Debug, PartialEq)]
pub enum StoreError {
    /// Handshake: wrong invite token.
    BadInvite,
    /// Handshake: protocol version mismatch (client, server).
    ProtocolMismatch(u32, u32),
    /// Handshake: content identity mismatch (client, server).
    ContentMismatch(String, String),
    /// Unknown, invalid, or expired session token.
    Unauthorized,
    /// Anchor report behind the session's previously reported universe time.
    BackwardSync { reported: f64, previous: f64 },
    /// Record write without holding the vessel's authority.
    NotAuthority,
    /// Record stamp older than the stored record's.
    StaleStamp { stamp: f64, stored: f64 },
    /// Write or claim on a tombstoned (terminal) vessel.
    Tombstoned,
    /// R4: a non-finite motion-state value.
    NonFinite,
    /// Claim: vessel already held by a live session.
    AlreadyHeld,
    /// Claim/transfer causality guard: claimant time < record stamp.
    ClaimBehindRecord { claimant_time: f64, stamp: f64 },
    /// Claim/transfer/join: the session's subspace has no anchor yet.
    NoAnchor,
    /// Subspace op on an unknown subspace id.
    UnknownSubspace,
    /// Anchor report changing the rate inside a multi-member subspace: warp is
    /// divergence, and divergence is detach (WI 1201).
    DetachFirst { current: f64, reported: f64 },
    /// Join causality guard: the target subspace is behind the requester
    /// (sync-forward only — you may only join a subspace at or ahead of you).
    JoinBehindTarget {
        requester_time: f64,
        target_time: f64,
    },
    /// Lock op on a vessel the store does not hold.
    UnknownVessel,
    /// Transfer target is not a live session.
    UnknownTarget,
    /// Export causality guard (WI 1221): exporter time < the record stamp.
    ExportBehindRecord { exporter_time: f64, stamp: f64 },
    /// Import causality guard (WI 1221): importer time < the arriving stamp.
    ImportBehindStamp { importer_time: f64, stamp: f64 },
    /// Import id collision (WI 1221): the vessel exists here and is not a
    /// superseded departure.
    ImportCollision,
    /// Import onto this universe's departure marker with an *older* state
    /// (WI 1221): the arrival predates the departure — a stale artifact.
    ImportBehindDeparture { arrival: f64, departed: f64 },
    /// Candidacy for a vessel whose record is not live (WI 1331): only a
    /// flying craft engages.
    NotLive,
    /// Candidacy from a subspace not at rate 1 (WI 1331): engagements run at
    /// rate 1 — a warping subspace cannot engage.
    NotRateOne { rate: f64 },
    /// A dissolve op from a session that is not adjudicating (WI 1331).
    NotAdjudicator,
}

impl StoreError {
    /// The legible wire message for this rejection.
    pub fn msg(&self) -> String {
        match self {
            StoreError::BadInvite => "invite token rejected".into(),
            StoreError::ProtocolMismatch(c, s) => {
                format!("protocol version mismatch: client {c}, server {s}")
            }
            StoreError::ContentMismatch(c, s) => {
                format!("content identity mismatch: client \"{c}\", server \"{s}\"")
            }
            StoreError::Unauthorized => "unknown, invalid, or expired session token".into(),
            StoreError::BackwardSync { reported, previous } => format!(
                "backward sync rejected: reported universe time {reported} is behind previously reported {previous}"
            ),
            StoreError::NotAuthority => "session does not hold this vessel's authority".into(),
            StoreError::StaleStamp { stamp, stored } => format!(
                "stale record rejected: stamp {stamp} is behind the stored record's {stored}"
            ),
            StoreError::Tombstoned => "vessel is tombstoned (terminal)".into(),
            StoreError::NonFinite => "record rejected: non-finite motion-state value".into(),
            StoreError::AlreadyHeld => "vessel authority is already held".into(),
            StoreError::ClaimBehindRecord {
                claimant_time,
                stamp,
            } => format!(
                "claim rejected by the causality guard: claimant time {claimant_time} is behind the record stamp {stamp} — sync forward first"
            ),
            StoreError::NoAnchor => "claimant has reported no subspace anchor".into(),
            StoreError::UnknownSubspace => "no such subspace".into(),
            StoreError::DetachFirst { current, reported } => format!(
                "rate change ({current} -> {reported}) inside a shared subspace: detach first"
            ),
            StoreError::JoinBehindTarget {
                requester_time,
                target_time,
            } => format!(
                "join rejected: target subspace time {target_time} is behind the requester's {requester_time} — sync-forward only"
            ),
            StoreError::UnknownVessel => "no such vessel".into(),
            StoreError::UnknownTarget => "transfer target is not a live session".into(),
            StoreError::ExportBehindRecord {
                exporter_time,
                stamp,
            } => format!(
                "export rejected by the causality guard: exporter time {exporter_time} is behind the record stamp {stamp} — sync forward first"
            ),
            StoreError::ImportBehindStamp {
                importer_time,
                stamp,
            } => format!(
                "import rejected by the causality guard: importer time {importer_time} is behind the arriving record's stamp {stamp} — sync forward first"
            ),
            StoreError::ImportCollision => {
                "import rejected: this vessel id already exists in this universe".into()
            }
            StoreError::ImportBehindDeparture { arrival, departed } => format!(
                "import rejected: the arriving state (stamp {arrival}) predates this universe's departure marker ({departed}) — a stale artifact"
            ),
            StoreError::NotLive => {
                "candidacy rejected: the vessel is not flying (record not live)".into()
            }
            StoreError::NotRateOne { rate } => format!(
                "engagements run at rate 1 — a subspace at rate {rate} cannot engage (drop out of warp first)"
            ),
            StoreError::NotAdjudicator => {
                "session is not the adjudicator of an engagement".into()
            }
        }
    }
}

/// The universe store. See the module docs for the rules it enforces.
pub struct UniverseStore {
    config: StoreConfig,
    /// Pinned content identity (from config, or adopted at first handshake).
    content: Option<String>,
    /// Live sessions, keyed by secret token.
    pub(crate) sessions: HashMap<String, Session>,
    /// Live subspaces, keyed by id (BTreeMap: deterministic listings).
    pub(crate) subspaces: BTreeMap<String, Subspace>,
    /// Newest record per vessel id (BTreeMap: deterministic iteration/saves).
    pub(crate) records: BTreeMap<String, StoredRecord>,
    /// Monotonic change cursor; advances only on an accepted record write.
    cursor: u64,
    // ----- WI 1331 (M4a): ephemeral engagement state; see `engagement.rs` --
    /// Engagement formation policy (decision record Q1).
    pub(crate) policy: FormationPolicy,
    /// Live engagements, keyed by id.
    pub(crate) engagements: BTreeMap<String, Engagement>,
    /// Pending formations (subspace id → wall of the last `assign` emission).
    pub(crate) pending: BTreeMap<String, f64>,
    /// Newest accepted frame per engaged vessel (dropped on leave/dissolve).
    pub(crate) frames: HashMap<String, FrameSlot>,
    /// Membership-event outbox, drained by the transport: (session id, event).
    pub(crate) events: Vec<(String, PushEvent)>,
    /// Push-channel counters.
    pub(crate) push_stats: PushStats,
    /// Live push connections (reported by the transport hub).
    pub(crate) push_connections: usize,
    /// The push listener's port, advertised at handshake.
    pub(crate) push_port: Option<u16>,
}

impl UniverseStore {
    /// An empty store.
    pub fn new(config: StoreConfig) -> Self {
        let content = config.content_identity.clone();
        Self {
            config,
            content,
            sessions: HashMap::new(),
            subspaces: BTreeMap::new(),
            records: BTreeMap::new(),
            cursor: 0,
            policy: FormationPolicy::Auto,
            engagements: BTreeMap::new(),
            pending: BTreeMap::new(),
            frames: HashMap::new(),
            events: Vec::new(),
            push_stats: PushStats::default(),
            push_connections: 0,
            push_port: None,
        }
    }

    /// A store loaded from a world-save's vessels (restart path): records are
    /// restored exactly except **authority is cleared** (sessions did not
    /// survive — the R5 posture) and the cursor restarts with every record
    /// freshly sequenced (reconnecting clients re-handshake and fetch from 0).
    pub fn from_vessels(config: StoreConfig, vessels: Vec<VesselRecord>) -> Self {
        let mut store = Self::new(config);
        for mut record in vessels {
            record.authority = None;
            store.cursor += 1;
            let seq = store.cursor;
            store
                .records
                .insert(record.vessel_id.clone(), StoredRecord { record, seq });
        }
        store
    }

    /// The record table for a world-save, in deterministic (vessel-id) order.
    pub fn vessels(&self) -> Vec<VesselRecord> {
        self.records.values().map(|s| s.record.clone()).collect()
    }

    /// Sweeps expired sessions (idle past the TTL), releasing every lock each
    /// held — the last published record stands (R5). Called at router entry so
    /// a crashed client's vessels free without it ever returning.
    pub fn sweep(&mut self, now: f64) {
        let ttl = self.config.lease_ttl;
        let expired: Vec<String> = self
            .sessions
            .iter()
            .filter(|(_, s)| now - s.last_seen > ttl)
            .map(|(token, _)| token.clone())
            .collect();
        for token in expired {
            if let Some(session) = self.sessions.remove(&token) {
                self.session_left_subspace(&session.id, "lease expired");
                self.release_all_locks(&session.id);
                self.leave_subspace(&session.subspace.clone(), &session.id);
            }
        }
    }

    /// Removes a session from a subspace's member list, dropping the subspace
    /// the moment it empties (I4: bounded registry, no leak).
    fn leave_subspace(&mut self, subspace_id: &str, session_id: &str) {
        if let Some(sub) = self.subspaces.get_mut(subspace_id) {
            sub.members.retain(|m| m != session_id);
            if sub.members.is_empty() {
                self.subspaces.remove(subspace_id);
            }
        }
    }

    fn release_all_locks(&mut self, session_id: &str) {
        // Each release re-sequences its record into the diff stream (the
        // WI 1220 rule — an in-place authority change is invisible to
        // caught-up clients), same as an explicit release op.
        for stored in self.records.values_mut() {
            if stored.record.authority.as_deref() == Some(session_id) {
                stored.record.authority = None;
                self.cursor += 1;
                stored.seq = self.cursor;
            }
        }
    }

    /// Handshake: validates protocol version, invite token, and content
    /// identity (pinning it if unconfigured), then opens a session lease.
    /// Returns `(public session id, secret token)`.
    pub fn handshake(
        &mut self,
        now: f64,
        protocol_version: u32,
        invite_token: &str,
        player: &str,
        content_identity: &str,
    ) -> Result<(String, String), StoreError> {
        if !(MIN_PROTOCOL_VERSION..=PROTOCOL_VERSION).contains(&protocol_version) {
            return Err(StoreError::ProtocolMismatch(
                protocol_version,
                PROTOCOL_VERSION,
            ));
        }
        if invite_token != self.config.invite_token {
            return Err(StoreError::BadInvite);
        }
        // The wildcard (WI 1331) neither checks nor pins: a content-less
        // session (the adjudicator) fits any universe.
        if content_identity != WILDCARD_CONTENT {
            match &self.content {
                Some(expected) if expected != content_identity => {
                    return Err(StoreError::ContentMismatch(
                        content_identity.to_string(),
                        expected.clone(),
                    ));
                }
                Some(_) => {}
                None => self.content = Some(content_identity.to_string()),
            }
        }
        let id = uuid::Uuid::new_v4().to_string();
        let token = uuid::Uuid::new_v4().to_string();
        let subspace_id = uuid::Uuid::new_v4().to_string();
        self.subspaces.insert(
            subspace_id.clone(),
            Subspace {
                id: subspace_id.clone(),
                anchor: None,
                members: vec![id.clone()],
            },
        );
        self.sessions.insert(
            token.clone(),
            Session {
                id: id.clone(),
                player: player.to_string(),
                last_seen: now,
                subspace: subspace_id,
                reported: None,
                adjudicator: false,
                candidacy: None,
            },
        );
        Ok((id, token))
    }

    /// Authenticates a token, renewing the lease (any authenticated request is
    /// activity). Returns the public session id.
    pub fn auth(&mut self, now: f64, token: &str) -> Result<String, StoreError> {
        let ttl = self.config.lease_ttl;
        let expired = match self.sessions.get(token) {
            None => return Err(StoreError::Unauthorized),
            Some(s) => now - s.last_seen > ttl,
        };
        if expired {
            // Expired but not yet swept: sweep it now (locks release, R5).
            let session = self.sessions.remove(token).expect("present");
            self.session_left_subspace(&session.id, "lease expired");
            self.release_all_locks(&session.id);
            self.leave_subspace(&session.subspace.clone(), &session.id);
            return Err(StoreError::Unauthorized);
        }
        let s = self.sessions.get_mut(token).expect("present");
        s.last_seen = now;
        Ok(s.id.clone())
    }

    /// Reports the session's subspace anchor (R1): at handshake-time zero
    /// knowledge, then on every warp/pause change. Reported universe time must
    /// be non-decreasing (causality: sync-backward does not exist). Since
    /// WI 1201 the anchor belongs to the session's **subspace**; a report that
    /// changes the rate inside a multi-member subspace is rejected
    /// (`DetachFirst`) — warp is divergence, and divergence is detach.
    pub fn report_anchor(
        &mut self,
        now: f64,
        token: &str,
        universe_time: f64,
        rate: f64,
    ) -> Result<(), StoreError> {
        self.auth(now, token)?;
        let subspace_id = self
            .sessions
            .get(token)
            .expect("just authed")
            .subspace
            .clone();
        let sub = self
            .subspaces
            .get_mut(&subspace_id)
            .expect("session subspace exists");
        if let Some(prev) = sub.anchor {
            if sub.members.len() > 1 && rate != prev.rate {
                return Err(StoreError::DetachFirst {
                    current: prev.rate,
                    reported: rate,
                });
            }
            if universe_time < prev.universe_time {
                return Err(StoreError::BackwardSync {
                    reported: universe_time,
                    previous: prev.universe_time,
                });
            }
        }
        sub.anchor = Some(Anchor {
            universe_time,
            wall: now,
            rate,
        });
        // An anchor report is a reported time (the drift basis, WI 1331).
        if let Some(s) = self.sessions.get_mut(token) {
            s.reported = Some((universe_time, now));
        }
        Ok(())
    }

    /// Detaches the session into a fresh, **unanchored** subspace (WI 1201;
    /// revised in WI 1202): the client's next anchor report declares the new
    /// time-stream — the server never invents a time claim on the client's
    /// behalf. (The first cut carried the old anchor's *derived* time forward,
    /// which made the detach-then-anchor flow — a warp — bounce as
    /// `BackwardSync` whenever the client's clock lagged the server's
    /// extrapolation by even a frame; live-proven in the WI 1202 B5 check.)
    /// Legal from a singleton too, so a client detaches on warp without
    /// caring about membership. Returns the new subspace id.
    pub fn detach(&mut self, now: f64, token: &str) -> Result<String, StoreError> {
        let session_id = self.auth(now, token)?;
        // Warp is divergence, divergence is detach — and detach leaves any
        // engagement (WI 1331).
        self.session_left_subspace(&session_id, "warped (detached)");
        Ok(self.move_to_fresh_subspace(token))
    }

    /// The detach's membership move (no auth, no hooks): leaves the current
    /// subspace, opens a fresh unanchored singleton, returns its id.
    fn move_to_fresh_subspace(&mut self, token: &str) -> String {
        let session_id = self.sessions.get(token).expect("present").id.clone();
        let old_id = self.sessions.get(token).expect("present").subspace.clone();
        self.leave_subspace(&old_id, &session_id);
        let new_id = uuid::Uuid::new_v4().to_string();
        self.subspaces.insert(
            new_id.clone(),
            Subspace {
                id: new_id.clone(),
                anchor: None,
                members: vec![session_id],
            },
        );
        let s = self.sessions.get_mut(token).expect("present");
        s.subspace = new_id.clone();
        s.reported = None; // a fresh time-stream: the next report declares it
        new_id
    }

    /// A server-initiated detach by public session id (WI 1331 demotion): the
    /// same membership move as [`Self::detach`], without auth or hooks (the
    /// caller has already removed the member from its engagement). `None` if
    /// the session is unknown.
    pub(crate) fn detach_session_id(&mut self, session_id: &str) -> Option<String> {
        let token = self
            .sessions
            .iter()
            .find(|(_, s)| s.id == session_id)
            .map(|(t, _)| t.clone())?;
        Some(self.move_to_fresh_subspace(&token))
    }

    /// Joins the target subspace (WI 1201): membership movement plus the
    /// causality validation only — the requester's clock catch-up is client
    /// work (the store never simulates). Sync-forward only: the target's
    /// derived time must be at or ahead of the requester's. Joining one's own
    /// subspace is an idempotent success. Returns the target's
    /// `(subspace id, derived universe time, rate)` — what the client must
    /// catch up to.
    pub fn join(
        &mut self,
        now: f64,
        token: &str,
        subspace_id: &str,
    ) -> Result<(String, f64, f64), StoreError> {
        let session_id = self.auth(now, token)?;
        let own_id = self
            .sessions
            .get(token)
            .expect("just authed")
            .subspace
            .clone();
        let own_anchor = self
            .subspaces
            .get(&own_id)
            .and_then(|sub| sub.anchor)
            .ok_or(StoreError::NoAnchor)?;
        let target = self
            .subspaces
            .get(subspace_id)
            .ok_or(StoreError::UnknownSubspace)?;
        let target_anchor = target.anchor.ok_or(StoreError::NoAnchor)?;
        let (requester_time, target_time) = (
            own_anchor.current_time(now),
            target_anchor.current_time(now),
        );
        if subspace_id == own_id {
            return Ok((own_id, requester_time, own_anchor.rate));
        }
        if target_time < requester_time {
            return Err(StoreError::JoinBehindTarget {
                requester_time,
                target_time,
            });
        }
        self.session_left_subspace(&session_id, "joined another subspace");
        self.leave_subspace(&own_id, &session_id);
        self.subspaces
            .get_mut(subspace_id)
            .expect("checked above")
            .members
            .push(session_id);
        let s = self.sessions.get_mut(token).expect("present");
        s.subspace = subspace_id.to_string();
        // A reported time belongs to one time-stream: the joiner reports anew
        // (its clock jumps forward client-side) before any drift is measured.
        s.reported = None;
        Ok((subspace_id.to_string(), target_time, target_anchor.rate))
    }

    /// The subspace listing with derived current times (R1), id order.
    pub fn subspaces(&self, now: f64) -> Vec<(Subspace, Option<f64>)> {
        self.subspaces
            .values()
            .map(|sub| (sub.clone(), sub.anchor.map(|a| a.current_time(now))))
            .collect()
    }

    /// Live subspace count (status endpoint).
    pub fn subspace_count(&self) -> usize {
        self.subspaces.len()
    }

    /// A session's derived current universe time via its subspace's anchor.
    fn session_time(&self, token: &str, now: f64) -> Option<f64> {
        let session = self.sessions.get(token)?;
        self.subspaces
            .get(&session.subspace)?
            .anchor
            .map(|a| a.current_time(now))
    }

    /// Explicit lease renewal (a no-op beyond the `auth` it performs).
    pub fn heartbeat(&mut self, now: f64, token: &str) -> Result<(), StoreError> {
        self.heartbeat_at(now, token, None)
    }

    /// Lease renewal carrying the client's local (subspace) time (WI 1331):
    /// the drift basis for sessions that send no frames. The subspace anchor
    /// is **never** re-based by it — a shared clock is nobody's to drag.
    pub fn heartbeat_at(
        &mut self,
        now: f64,
        token: &str,
        local_time: Option<f64>,
    ) -> Result<(), StoreError> {
        self.auth(now, token)?;
        if let Some(t) = local_time.filter(|t| t.is_finite()) {
            if let Some(s) = self.sessions.get_mut(token) {
                s.reported = Some((t, now));
            }
        }
        Ok(())
    }

    /// The registry: every live session with its derived current time (R1),
    /// via its subspace's anchor since WI 1201.
    pub fn registry(&self, now: f64) -> Vec<(Session, Option<f64>)> {
        let mut out: Vec<(Session, Option<f64>)> = self
            .sessions
            .values()
            .map(|s| {
                let t = self
                    .subspaces
                    .get(&s.subspace)
                    .and_then(|sub| sub.anchor)
                    .map(|a| a.current_time(now));
                (s.clone(), t)
            })
            .collect();
        out.sort_by(|a, b| a.0.id.cmp(&b.0.id));
        out
    }

    /// R4 hygiene: every motion-state value must be finite. (The byte-size cap
    /// is enforced at the router boundary, before parsing.)
    fn check_finite(record: &VesselRecord) -> Result<(), StoreError> {
        let finite = match &record.motion {
            MotionState::Conic { orbit, .. } => {
                orbit.mu.is_finite()
                    && orbit.semi_major_axis.is_finite()
                    && orbit.eccentricity.is_finite()
                    && orbit.arg_periapsis.is_finite()
                    && orbit.mean_anomaly_at_epoch.is_finite()
                    && orbit.epoch.is_finite()
                    && orbit.sense.is_finite()
            }
            MotionState::SurfaceFix { position } => position.pos.is_finite(),
        };
        if finite && record.stamp.is_finite() {
            Ok(())
        } else {
            Err(StoreError::NonFinite)
        }
    }

    /// Publishes a record. First publish of an unknown vessel grants the
    /// publisher authority; later writes require holding it; stamps are
    /// per-vessel non-decreasing; a tombstoned vessel is terminal. A tombstone
    /// write releases authority (R2). Returns the new cursor.
    pub fn publish(
        &mut self,
        now: f64,
        token: &str,
        mut record: VesselRecord,
    ) -> Result<u64, StoreError> {
        let session_id = self.auth(now, token)?;
        Self::check_finite(&record)?;
        if let Some(stored) = self.records.get(&record.vessel_id) {
            if stored.record.is_tombstone() {
                return Err(StoreError::Tombstoned);
            }
            if stored.record.authority.as_deref() != Some(session_id.as_str()) {
                return Err(StoreError::NotAuthority);
            }
            if record.stamp < stored.record.stamp {
                return Err(StoreError::StaleStamp {
                    stamp: record.stamp,
                    stored: stored.record.stamp,
                });
            }
        }
        // The server owns the authority and subspace fields (WI 856 / WI 1202):
        // a tombstone releases both (R2); anything else records the writing
        // session as holder and stamps the subspace it occupies — the server
        // knows both authoritatively, so clients never guess (and an early
        // publish, before the client has even fetched its own subspace id,
        // is stamped correctly).
        let (authority, subspace) = if record.is_tombstone() {
            (None, None)
        } else {
            let subspace = self
                .sessions
                .get(token)
                .map(|s| s.subspace.clone())
                .expect("just authed");
            (Some(session_id), Some(subspace))
        };
        record.authority = authority;
        record.subspace = subspace;
        self.cursor += 1;
        let seq = self.cursor;
        let dropped = record.is_tombstone() || !record.live;
        let vessel_id = record.vessel_id.clone();
        self.records
            .insert(vessel_id.clone(), StoredRecord { record, seq });
        if dropped {
            // Landed/recovered/destroyed: not a live craft — it leaves any
            // engagement (WI 1331).
            self.vessel_dropped(&vessel_id, "record no longer live");
        }
        Ok(self.cursor)
    }

    /// Fetch-since: exactly the records (tombstones included) whose change
    /// sequence is past `cursor`, oldest change first, plus the new cursor.
    pub fn fetch_since(
        &mut self,
        now: f64,
        token: &str,
        cursor: u64,
    ) -> Result<(Vec<VesselRecord>, u64), StoreError> {
        self.auth(now, token)?;
        let mut changed: Vec<&StoredRecord> =
            self.records.values().filter(|s| s.seq > cursor).collect();
        changed.sort_by_key(|s| s.seq);
        Ok((
            changed.into_iter().map(|s| s.record.clone()).collect(),
            self.cursor,
        ))
    }

    /// The design's materialization rule over what the bounded store holds:
    /// the records visible to an observer at universe time `t` (stamp ≤ t).
    /// A future-stamped record does not exist for a past observer.
    pub fn visible_records(&self, t: f64) -> Vec<&VesselRecord> {
        self.records
            .values()
            .filter(|s| s.record.stamp <= t)
            .map(|s| &s.record)
            .collect()
    }

    /// Releases a held vessel (holder only). The last record stands, and the
    /// authority change is **re-sequenced** into the diff stream so every
    /// client's next fetch carries the new (un)holder (WI 1220 — the live
    /// probe found in-place lock mutations invisible to the cursor).
    pub fn release(&mut self, now: f64, token: &str, vessel_id: &str) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        let stored = self
            .records
            .get_mut(vessel_id)
            .ok_or(StoreError::UnknownVessel)?;
        if stored.record.authority.as_deref() != Some(session_id.as_str()) {
            return Err(StoreError::NotAuthority);
        }
        stored.record.authority = None;
        self.cursor += 1;
        let stored = self.records.get_mut(vessel_id).expect("just mutated");
        stored.seq = self.cursor;
        self.vessel_dropped(vessel_id, "authority released");
        Ok(())
    }

    /// Claims an unheld vessel: not tombstoned, and the claimant's derived
    /// subspace time must be at or past the record stamp (the causality guard —
    /// no one edits a vessel's past; sync forward first).
    pub fn claim(&mut self, now: f64, token: &str, vessel_id: &str) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        let claimant_time = self.session_time(token, now).ok_or(StoreError::NoAnchor)?;
        let stored = self
            .records
            .get_mut(vessel_id)
            .ok_or(StoreError::UnknownVessel)?;
        if stored.record.is_tombstone() {
            return Err(StoreError::Tombstoned);
        }
        if stored.record.authority.is_some() {
            return Err(StoreError::AlreadyHeld);
        }
        if claimant_time < stored.record.stamp {
            return Err(StoreError::ClaimBehindRecord {
                claimant_time,
                stamp: stored.record.stamp,
            });
        }
        stored.record.authority = Some(session_id);
        self.cursor += 1;
        let stored = self.records.get_mut(vessel_id).expect("just mutated");
        stored.seq = self.cursor;
        Ok(())
    }

    /// Atomic transfer: holder hands a vessel to a live target session, which
    /// must satisfy the same causality guard as a claim.
    pub fn transfer(
        &mut self,
        now: f64,
        token: &str,
        vessel_id: &str,
        to_session: &str,
    ) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        let target = self
            .sessions
            .values()
            .find(|s| s.id == to_session)
            .ok_or(StoreError::UnknownTarget)?;
        let target_time = self
            .subspaces
            .get(&target.subspace)
            .and_then(|sub| sub.anchor)
            .map(|a| a.current_time(now))
            .ok_or(StoreError::NoAnchor)?;
        let stored = self
            .records
            .get_mut(vessel_id)
            .ok_or(StoreError::UnknownVessel)?;
        if stored.record.is_tombstone() {
            return Err(StoreError::Tombstoned);
        }
        if stored.record.authority.as_deref() != Some(session_id.as_str()) {
            return Err(StoreError::NotAuthority);
        }
        if target_time < stored.record.stamp {
            return Err(StoreError::ClaimBehindRecord {
                claimant_time: target_time,
                stamp: stored.record.stamp,
            });
        }
        stored.record.authority = Some(to_session.to_string());
        self.cursor += 1;
        let stored = self.records.get_mut(vessel_id).expect("just mutated");
        stored.seq = self.cursor;
        self.vessel_dropped(vessel_id, "authority transferred");
        Ok(())
    }

    /// FTL export (WI 1221): the holding session serializes its vessel out of
    /// this universe. Returns the portable artifact; the stored row becomes a
    /// **departure marker** — the same record tombstoned `Departed`, stamped
    /// at the exporter's derived time, authority/subspace cleared,
    /// re-sequenced into the diff stream. Behind-observers keep materializing
    /// the craft until their clocks pass the departure (R2 causality).
    pub fn export(
        &mut self,
        now: f64,
        token: &str,
        vessel_id: &str,
    ) -> Result<VesselExport, StoreError> {
        let session_id = self.auth(now, token)?;
        let exporter_time = self.session_time(token, now).ok_or(StoreError::NoAnchor)?;
        let content = self.content.clone().unwrap_or_default();
        let stored = self
            .records
            .get_mut(vessel_id)
            .ok_or(StoreError::UnknownVessel)?;
        if stored.record.is_tombstone() {
            return Err(StoreError::Tombstoned);
        }
        if stored.record.authority.as_deref() != Some(session_id.as_str()) {
            return Err(StoreError::NotAuthority);
        }
        if exporter_time < stored.record.stamp {
            return Err(StoreError::ExportBehindRecord {
                exporter_time,
                stamp: stored.record.stamp,
            });
        }
        let mut record = stored.record.clone();
        record.authority = None;
        record.subspace = None;
        record.live = false;
        let artifact = VesselExport {
            protocol_version: PROTOCOL_VERSION,
            content_identity: content,
            departed_at: exporter_time,
            record,
        };
        stored.record.authority = None;
        stored.record.subspace = None;
        stored.record.live = false;
        stored.record.fate = Some(Fate::Departed);
        stored.record.stamp = exporter_time;
        self.cursor += 1;
        let stored = self.records.get_mut(vessel_id).expect("just mutated");
        stored.seq = self.cursor;
        self.vessel_dropped(vessel_id, "departed");
        Ok(artifact)
    }

    /// FTL import (WI 1221): registers a traveling vessel into this universe,
    /// id-stable, held by the importing session. Validation: protocol version
    /// and content identity equal (the handshake discipline applied to the
    /// artifact), R4 finiteness, importer time ≥ the arriving stamp (no one
    /// edits a vessel's past), and the id rules — unknown id lands fresh; this
    /// universe's own `Departed` marker is superseded iff the arrival is
    /// at-or-after it (the round-trip case); anything else is a collision.
    pub fn import(
        &mut self,
        now: f64,
        token: &str,
        artifact: VesselExport,
    ) -> Result<u64, StoreError> {
        let session_id = self.auth(now, token)?;
        let importer_time = self.session_time(token, now).ok_or(StoreError::NoAnchor)?;
        if artifact.protocol_version != PROTOCOL_VERSION {
            return Err(StoreError::ProtocolMismatch(
                artifact.protocol_version,
                PROTOCOL_VERSION,
            ));
        }
        let content = self.content.clone().unwrap_or_default();
        if artifact.content_identity != content {
            return Err(StoreError::ContentMismatch(
                artifact.content_identity,
                content,
            ));
        }
        let mut record = artifact.record;
        if record.is_tombstone() {
            // A dead vessel does not travel.
            return Err(StoreError::Tombstoned);
        }
        Self::check_finite(&record)?;
        if !record.stamp.is_finite() || !artifact.departed_at.is_finite() {
            return Err(StoreError::NonFinite);
        }
        if importer_time < record.stamp {
            return Err(StoreError::ImportBehindStamp {
                importer_time,
                stamp: record.stamp,
            });
        }
        if let Some(stored) = self.records.get(&record.vessel_id) {
            match stored.record.fate {
                Some(Fate::Departed) if record.stamp >= stored.record.stamp => {}
                Some(Fate::Departed) => {
                    return Err(StoreError::ImportBehindDeparture {
                        arrival: record.stamp,
                        departed: stored.record.stamp,
                    });
                }
                _ => return Err(StoreError::ImportCollision),
            }
        }
        let subspace = self
            .sessions
            .get(token)
            .map(|s| s.subspace.clone())
            .expect("just authed");
        record.authority = Some(session_id);
        record.subspace = Some(subspace);
        self.cursor += 1;
        let seq = self.cursor;
        self.records
            .insert(record.vessel_id.clone(), StoredRecord { record, seq });
        Ok(self.cursor)
    }

    /// Introspection counts for the status endpoint.
    pub fn status_counts(&self) -> (usize, usize, u64) {
        (self.sessions.len(), self.records.len(), self.cursor)
    }

    /// The pinned content identity, if any (config or adopted).
    pub fn content_identity(&self) -> Option<&str> {
        self.content.as_deref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DVec2, DVec3};
    use sounding_sim::frame::{FrameId, WorldPos};
    use sounding_sim::orbit::Orbit;
    use sounding_sim::persist::CraftSubgraph;
    use sounding_sim::sim::CentralBody;
    use sounding_sim::vessel::{mint_vessel_id, Fate, VesselRecord};
    use sounding_sim::voxel::{Material, Voxel, VoxelCraft};

    fn config() -> StoreConfig {
        StoreConfig {
            invite_token: "invite".into(),
            content_identity: None,
            lease_ttl: 30.0,
        }
    }

    fn open_session(store: &mut UniverseStore, now: f64, player: &str) -> (String, String) {
        store
            .handshake(now, PROTOCOL_VERSION, "invite", player, "content-a")
            .expect("handshake")
    }

    fn sample_record(stamp: f64) -> VesselRecord {
        let mu = CentralBody::EARTHLIKE.mu;
        let orbit = Orbit::from_state(
            mu,
            DVec2::new(7.0e6, 0.0),
            DVec2::new(0.0, (mu / 7.0e6).sqrt()),
            stamp,
        )
        .expect("bound");
        let mut craft = VoxelCraft::new(1.0);
        craft.voxels.push(Voxel {
            cell: glam::IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        VesselRecord::from_rails(
            mint_vessel_id(),
            "Ranger",
            "dave",
            stamp,
            FrameId::CENTRAL_BODY,
            orbit,
            CraftSubgraph::new(
                "starter",
                "Starter",
                WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO),
                craft,
            ),
        )
    }

    #[test]
    fn published_records_carry_the_publishers_subspace() {
        // WI 1202: the server stamps the subspace like it stamps authority —
        // authoritative, race-free (an early publish before the client ever
        // fetched its own id is still stamped), released by a tombstone.
        let mut store = UniverseStore::new(config());
        let (_, token) = open_session(&mut store, 0.0, "alice");
        let record = sample_record(10.0);
        let vessel_id = record.vessel_id.clone();
        store.publish(0.0, &token, record).unwrap();
        let own_subspace = store.registry(0.0)[0].0.subspace.clone();
        let (records, _) = store.fetch_since(0.0, &token, 0).unwrap();
        assert_eq!(records[0].subspace.as_deref(), Some(own_subspace.as_str()));
        // After a detach, the next publish carries the fresh subspace.
        let fresh = store.detach(1.0, &token).unwrap();
        let mut update = sample_record(20.0);
        update.vessel_id = vessel_id.clone();
        store.publish(1.0, &token, update).unwrap();
        let (records, _) = store.fetch_since(1.0, &token, 0).unwrap();
        assert_eq!(records[0].subspace.as_deref(), Some(fresh.as_str()));
        // A tombstone releases the subspace along with authority.
        let mut tomb = sample_record(30.0);
        tomb.vessel_id = vessel_id;
        tomb.fate = Some(Fate::Destroyed);
        store.publish(2.0, &token, tomb).unwrap();
        let (records, _) = store.fetch_since(2.0, &token, 0).unwrap();
        assert!(records[0].is_tombstone());
        assert_eq!(records[0].subspace, None);
    }

    #[test]
    fn handshake_creates_singleton_subspaces() {
        // WI 1201 B1: one fresh subspace per session; M1-shaped usage is the
        // singleton special case.
        let mut store = UniverseStore::new(config());
        let (a_id, _) = open_session(&mut store, 0.0, "alice");
        let (b_id, _) = open_session(&mut store, 0.0, "bob");
        assert_eq!(store.subspace_count(), 2);
        let subs = store.subspaces(0.0);
        let members: Vec<&str> = subs
            .iter()
            .flat_map(|(sub, _)| sub.members.iter().map(String::as_str))
            .collect();
        assert!(members.contains(&a_id.as_str()) && members.contains(&b_id.as_str()));
        assert!(subs
            .iter()
            .all(|(sub, t)| sub.members.len() == 1 && t.is_none()));
    }

    #[test]
    fn detach_yields_an_unanchored_fresh_subspace_and_drops_the_empty_one() {
        // WI 1201 B3, revised WI 1202: the fresh subspace is unanchored — the
        // client's next report declares its clock (the server never invents a
        // time claim), so the detach-then-anchor warp flow is always legal
        // even when the client's clock lags the server's extrapolation.
        let mut store = UniverseStore::new(config());
        let (_, token) = open_session(&mut store, 0.0, "alice");
        store.report_anchor(10.0, &token, 1000.0, 2.0).unwrap();
        let new_id = store.detach(20.0, &token).expect("detach");
        assert_eq!(store.subspace_count(), 1, "old singleton dropped");
        let subs = store.subspaces(20.0);
        assert_eq!(subs[0].0.id, new_id);
        assert!(subs[0].0.anchor.is_none(), "fresh subspace is unanchored");
        // The warp flow: an anchor marginally *behind* the old stream's
        // extrapolation (the client's real clock) is legal in the fresh
        // subspace — the exact case the derived-time carry broke (B5).
        store
            .report_anchor(20.5, &token, 1019.0, 100.0)
            .expect("post-detach warp anchor, slightly behind the old derivation");
        assert_eq!(store.subspaces(20.5)[0].1, Some(1019.0));
        // Anchorless detach is legal too (fresh id, no anchor).
        let (_, t2) = open_session(&mut store, 20.0, "bob");
        let fresh = store.detach(21.0, &t2).expect("anchorless detach");
        assert!(store
            .subspaces(21.0)
            .iter()
            .any(|(s, t)| s.id == fresh && t.is_none()));
    }

    #[test]
    fn join_moves_membership_forward_only() {
        // WI 1201 B4: sync-forward join; backward typed-rejected; idempotent
        // self-join; unknown target 404-class; anchorless requester rejected.
        let mut store = UniverseStore::new(config());
        let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
        let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
        store.report_anchor(0.0, &a_token, 5000.0, 1.0).unwrap();
        store.report_anchor(0.0, &b_token, 1000.0, 1.0).unwrap();
        let a_sub = store.registry(0.0)[0].0.subspace.clone();
        let (a_sub, b_sub) = {
            let reg = store.registry(0.0);
            let find = |id: &str| {
                reg.iter()
                    .find(|(s, _)| s.id == id)
                    .map(|(s, _)| s.subspace.clone())
                    .unwrap()
            };
            let _ = a_sub;
            (find(&a_id), find(&b_id))
        };
        // Behind-target join rejected: Alice (5000) → Bob's subspace (1000).
        let err = store.join(1.0, &a_token, &b_sub).unwrap_err();
        assert!(matches!(err, StoreError::JoinBehindTarget { .. }));
        assert!(err.msg().contains("sync-forward"));
        // Forward join lands: Bob (1000) → Alice's subspace (5000).
        let (joined, t, rate) = store.join(1.0, &b_token, &a_sub).expect("forward join");
        assert_eq!(joined, a_sub);
        assert_eq!(t, 5001.0); // 5000 + 1·1
        assert_eq!(rate, 1.0);
        assert_eq!(store.subspace_count(), 1, "Bob's emptied subspace dropped");
        assert_eq!(store.subspaces(1.0)[0].0.members.len(), 2);
        // Self-join is an idempotent success.
        let (again, _, _) = store.join(2.0, &b_token, &a_sub).expect("self-join");
        assert_eq!(again, a_sub);
        assert_eq!(store.subspaces(2.0)[0].0.members.len(), 2);
        // Unknown subspace.
        assert_eq!(
            store.join(2.0, &b_token, "nope").unwrap_err(),
            StoreError::UnknownSubspace
        );
        // Anchorless requester cannot validate forwardness.
        let (_, c_token) = open_session(&mut store, 2.0, "carol");
        assert_eq!(
            store.join(2.0, &c_token, &a_sub).unwrap_err(),
            StoreError::NoAnchor
        );
    }

    #[test]
    fn shared_subspace_rejects_rate_change_until_detach() {
        // WI 1201 B2: warp is divergence, and divergence is detach.
        let mut store = UniverseStore::new(config());
        let (_, a_token) = open_session(&mut store, 0.0, "alice");
        let (_, b_token) = open_session(&mut store, 0.0, "bob");
        store.report_anchor(0.0, &a_token, 1000.0, 1.0).unwrap();
        store.report_anchor(0.0, &b_token, 500.0, 1.0).unwrap();
        let a_sub = store.registry(0.0)[0].0.subspace.clone();
        let a_sub = {
            let reg = store.registry(0.0);
            let _ = a_sub;
            reg.iter()
                .find(|(s, _)| s.player == "alice")
                .unwrap()
                .0
                .subspace
                .clone()
        };
        store.join(1.0, &b_token, &a_sub).expect("join forward");
        // Same-rate forward re-anchor stays legal (drift correction)...
        store
            .report_anchor(2.0, &b_token, 1010.0, 1.0)
            .expect("same rate");
        // ...but a rate change inside the shared subspace is DetachFirst.
        let err = store
            .report_anchor(3.0, &b_token, 1020.0, 100.0)
            .unwrap_err();
        assert_eq!(
            err,
            StoreError::DetachFirst {
                current: 1.0,
                reported: 100.0
            }
        );
        assert!(err.msg().contains("detach first"));
        // After detaching, the same report is legal.
        store.detach(4.0, &b_token).expect("detach");
        store
            .report_anchor(5.0, &b_token, 1020.0, 100.0)
            .expect("post-detach warp");
    }

    #[test]
    fn lease_expiry_prunes_subspace_membership() {
        // WI 1201 B6: expiry composes — shared subspaces keep survivors,
        // emptied singletons drop.
        let mut store = UniverseStore::new(config());
        let (_, a_token) = open_session(&mut store, 0.0, "alice");
        let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
        let (_, c_token) = open_session(&mut store, 0.0, "carol");
        store.report_anchor(0.0, &a_token, 100.0, 1.0).unwrap();
        store.report_anchor(0.0, &b_token, 50.0, 1.0).unwrap();
        let a_sub = {
            let reg = store.registry(0.0);
            reg.iter()
                .find(|(s, _)| s.player == "alice")
                .unwrap()
                .0
                .subspace
                .clone()
        };
        store.join(1.0, &b_token, &a_sub).expect("join");
        assert_eq!(store.subspace_count(), 2); // shared + carol's singleton
                                               // Alice and Carol idle out; Bob stays active.
        store.heartbeat(15.0, &b_token).unwrap();
        store.sweep(40.0);
        assert_eq!(store.subspace_count(), 1, "carol's singleton dropped");
        let subs = store.subspaces(40.0);
        assert_eq!(subs[0].0.id, a_sub, "the shared subspace survives");
        assert_eq!(subs[0].0.members, vec![b_id], "only the survivor remains");
        let _ = c_token;
    }

    #[test]
    fn handshake_validates_version_invite_and_content_and_adopts_first_identity() {
        let mut store = UniverseStore::new(config());
        // Wrong protocol version: error names both versions.
        let err = store
            .handshake(0.0, PROTOCOL_VERSION + 1, "invite", "p", "content-a")
            .unwrap_err();
        assert_eq!(
            err,
            StoreError::ProtocolMismatch(PROTOCOL_VERSION + 1, PROTOCOL_VERSION)
        );
        assert!(err.msg().contains(&PROTOCOL_VERSION.to_string()));
        // Wrong invite token.
        assert_eq!(
            store
                .handshake(0.0, PROTOCOL_VERSION, "wrong", "p", "content-a")
                .unwrap_err(),
            StoreError::BadInvite
        );
        // First success pins the (unconfigured) content identity...
        assert!(store.content_identity().is_none());
        let (id, token) = open_session(&mut store, 0.0, "alice");
        assert_ne!(id, token, "public id and secret token are distinct");
        assert_eq!(store.content_identity(), Some("content-a"));
        // ...and a mismatching later client is rejected, naming both.
        let err = store
            .handshake(1.0, PROTOCOL_VERSION, "invite", "q", "content-b")
            .unwrap_err();
        assert!(matches!(err, StoreError::ContentMismatch(..)));
        assert!(err.msg().contains("content-a") && err.msg().contains("content-b"));
    }

    #[test]
    fn leases_renew_on_activity_and_expiry_releases_locks_and_invalidates_the_token() {
        let mut store = UniverseStore::new(config());
        let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
        let (_b_id, b_token) = open_session(&mut store, 0.0, "bob");
        let record = sample_record(10.0);
        let vessel_id = record.vessel_id.clone();
        store.publish(0.0, &a_token, record).expect("publish");
        // Activity at half-TTL keeps Alice alive past the original TTL window;
        // Bob heartbeats regularly throughout.
        store.heartbeat(15.0, &a_token).expect("renewal");
        store.heartbeat(25.0, &b_token).expect("bob");
        store.heartbeat(40.0, &a_token).expect("alice alive at 40");
        store.heartbeat(50.0, &b_token).expect("bob");
        store.heartbeat(75.0, &b_token).expect("bob");
        // Bob catches up fully before the expiry (the WI 1220 re-sequencing
        // assertion below needs a drained cursor).
        let (_, caught_up) = store.fetch_since(75.0, &b_token, 0).expect("drain");
        // The sweep at t=80 (router entry in real traffic) expires the now-idle
        // Alice (last seen 40, TTL 30): her lock releases, the record stands.
        store.sweep(80.0);
        store.heartbeat(80.0, &b_token).expect("bob alive");
        // WI 1220: the expiry's release re-sequences the record — a caught-up
        // client's next diff carries the now-unheld record.
        let (delta, _) = store
            .fetch_since(80.0, &b_token, caught_up)
            .expect("post-expiry diff");
        assert_eq!(delta.len(), 1, "expiry release re-sequenced");
        assert_eq!(delta[0].authority, None);
        let (records, _) = store.fetch_since(80.0, &b_token, 0).expect("fetch");
        assert_eq!(records.len(), 1);
        assert_eq!(records[0].vessel_id, vessel_id);
        assert_eq!(
            records[0].authority, None,
            "expired lease released the lock"
        );
        assert!(
            !records[0].is_tombstone(),
            "the last published record stands"
        );
        // Alice's token is dead; she must re-handshake.
        assert_eq!(
            store.heartbeat(81.0, &a_token).unwrap_err(),
            StoreError::Unauthorized
        );
        let _ = a_id;
    }

    #[test]
    fn anchors_derive_current_time_and_reject_backward_sync() {
        let mut store = UniverseStore::new(config());
        let (_, token) = open_session(&mut store, 0.0, "alice");
        // Anchor at universe time 1000, rate 100 (warp), reported at now=10.
        store.report_anchor(10.0, &token, 1000.0, 100.0).unwrap();
        let reg = store.registry(20.0);
        assert_eq!(reg.len(), 1);
        // 10 wall-seconds later at rate 100 => 1000 + 1000.
        assert_eq!(reg[0].1, Some(2000.0));
        // Pause (rate 0) at the derived moment: time stands still.
        store.report_anchor(20.0, &token, 2000.0, 0.0).unwrap();
        assert_eq!(store.registry(44.0)[0].1, Some(2000.0));
        // Backward report is causality-rejected, naming both times (within the
        // lease window: last activity 20, TTL 30).
        let err = store.report_anchor(45.0, &token, 500.0, 1.0).unwrap_err();
        assert_eq!(
            err,
            StoreError::BackwardSync {
                reported: 500.0,
                previous: 2000.0
            }
        );
        assert!(err.msg().contains("500") && err.msg().contains("2000"));
    }

    #[test]
    fn publish_enforces_authority_stamps_hygiene_and_cursor_semantics() {
        let mut store = UniverseStore::new(config());
        let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
        let (_b_id, b_token) = open_session(&mut store, 0.0, "bob");

        // First publish grants the publisher authority.
        let record = sample_record(10.0);
        let vessel_id = record.vessel_id.clone();
        let c1 = store.publish(1.0, &a_token, record.clone()).unwrap();
        assert_eq!(c1, 1);
        let (fetched, cursor) = store.fetch_since(1.0, &a_token, 0).unwrap();
        assert_eq!(cursor, 1);
        assert_eq!(fetched[0].authority.as_deref(), Some(a_id.as_str()));

        // A second session cannot write the held vessel.
        let mut update = record.clone();
        update.stamp = 20.0;
        assert_eq!(
            store.publish(2.0, &b_token, update.clone()).unwrap_err(),
            StoreError::NotAuthority
        );
        // Rejected writes do not advance the cursor.
        assert_eq!(store.status_counts().2, 1);

        // Stale stamp rejected (no past edits).
        let mut stale = record.clone();
        stale.stamp = 5.0;
        assert!(matches!(
            store.publish(3.0, &a_token, stale).unwrap_err(),
            StoreError::StaleStamp { .. }
        ));

        // R4: a non-finite motion value is rejected.
        let mut bad = record.clone();
        if let sounding_sim::vessel::MotionState::Conic { orbit, .. } = &mut bad.motion {
            orbit.semi_major_axis = f64::NAN;
        }
        bad.stamp = 30.0;
        assert_eq!(
            store.publish(4.0, &a_token, bad).unwrap_err(),
            StoreError::NonFinite
        );

        // The holder updates; newest-per-vessel stays bounded (one row).
        let c2 = store.publish(5.0, &a_token, update).unwrap();
        assert_eq!(c2, 2);
        let (all, _) = store.fetch_since(5.0, &a_token, 0).unwrap();
        assert_eq!(all.len(), 1, "one current record per vessel");
        assert_eq!(all[0].stamp, 20.0);

        // Fetch-since returns exactly the delta.
        let (none, c) = store.fetch_since(5.0, &a_token, c2).unwrap();
        assert!(none.is_empty());
        assert_eq!(c, c2);

        // Tombstone: terminal, releases authority, is fetchable as the delta.
        let mut tomb = sample_record(25.0);
        tomb.vessel_id = vessel_id.clone();
        tomb.fate = Some(Fate::Destroyed);
        let c3 = store.publish(6.0, &a_token, tomb).unwrap();
        let (delta, _) = store.fetch_since(6.0, &b_token, c2).unwrap();
        assert_eq!(delta.len(), 1);
        assert!(delta[0].is_tombstone());
        assert_eq!(delta[0].authority, None, "tombstone releases authority");
        // Writes after the tombstone are rejected: terminal means terminal.
        let mut after = sample_record(40.0);
        after.vessel_id = vessel_id;
        assert_eq!(
            store.publish(7.0, &a_token, after).unwrap_err(),
            StoreError::Tombstoned
        );
        let _ = c3;
    }

    #[test]
    fn future_records_are_invisible_to_past_observers() {
        let mut store = UniverseStore::new(config());
        let (_, token) = open_session(&mut store, 0.0, "alice");
        let record = sample_record(1000.0);
        store.publish(0.0, &token, record).unwrap();
        // An observer at t=500 (behind the stamp) does not see the vessel...
        assert!(store.visible_records(500.0).is_empty());
        // ...an observer at/past the stamp does (sync forward ⇒ it appears).
        assert_eq!(store.visible_records(1000.0).len(), 1);
        assert_eq!(store.visible_records(2000.0).len(), 1);
    }

    #[test]
    fn handoff_release_claim_transfer_with_the_causality_guard() {
        let mut store = UniverseStore::new(config());
        let (_a_id, a_token) = open_session(&mut store, 0.0, "alice");
        let (b_id, b_token) = open_session(&mut store, 0.0, "bob");

        let record = sample_record(1000.0);
        let vessel_id = record.vessel_id.clone();
        store.publish(0.0, &a_token, record).unwrap();

        // Claim while held is rejected.
        store.report_anchor(0.0, &b_token, 2000.0, 1.0).unwrap();
        assert_eq!(
            store.claim(1.0, &b_token, &vessel_id).unwrap_err(),
            StoreError::AlreadyHeld
        );

        // Alice releases; the record stands, unheld.
        store.release(2.0, &a_token, &vessel_id).unwrap();

        // A claimant with no anchor is rejected; a claimant behind the record
        // stamp is rejected by the causality guard (sync forward first).
        let (_c_id, c_token) = open_session(&mut store, 2.0, "carol");
        assert_eq!(
            store.claim(3.0, &c_token, &vessel_id).unwrap_err(),
            StoreError::NoAnchor
        );
        store.report_anchor(3.0, &c_token, 500.0, 1.0).unwrap();
        assert!(matches!(
            store.claim(3.0, &c_token, &vessel_id).unwrap_err(),
            StoreError::ClaimBehindRecord { .. }
        ));
        // Carol syncs forward (anchor ahead of the stamp) and claims.
        store.report_anchor(4.0, &c_token, 1500.0, 1.0).unwrap();
        store
            .claim(4.0, &c_token, &vessel_id)
            .expect("claim after sync");

        // Carol can now publish; Bob cannot.
        let mut update = sample_record(1600.0);
        update.vessel_id = vessel_id.clone();
        assert_eq!(
            store.publish(5.0, &b_token, update.clone()).unwrap_err(),
            StoreError::NotAuthority
        );
        store
            .publish(5.0, &c_token, update)
            .expect("holder publishes");

        // Transfer to a target behind the stamp is rejected; to a synced
        // target it lands atomically.
        store.report_anchor(6.0, &b_token, 2000.0, 1.0).unwrap();
        store
            .transfer(6.0, &c_token, &vessel_id, &b_id)
            .expect("transfer to synced target");
        let (records, _) = store.fetch_since(6.0, &b_token, 0).unwrap();
        assert_eq!(records[0].authority.as_deref(), Some(b_id.as_str()));
    }

    /// WI 1220 (live-probe finding): a lock op is a record change — it must
    /// re-sequence the record into the diff stream, or every already-caught-up
    /// client keeps the stale holder forever.
    #[test]
    fn lock_ops_resequence_into_the_diff_stream() {
        let mut store = UniverseStore::new(config());
        let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
        let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
        store.report_anchor(0.0, &a_token, 2000.0, 1.0).unwrap();
        store.report_anchor(0.0, &b_token, 2000.0, 1.0).unwrap();

        let record = sample_record(1000.0);
        let vessel_id = record.vessel_id.clone();
        store.publish(0.0, &a_token, record).unwrap();

        // Bob catches up fully; the cursor is drained.
        let (_, cursor) = store.fetch_since(1.0, &b_token, 0).unwrap();
        let (empty, cursor) = store.fetch_since(1.0, &b_token, cursor).unwrap();
        assert!(empty.is_empty(), "caught up");

        // Release: the next diff carries the unheld record (same stamp).
        store.release(2.0, &a_token, &vessel_id).unwrap();
        let (delta, cursor) = store.fetch_since(2.0, &b_token, cursor).unwrap();
        assert_eq!(delta.len(), 1, "release re-sequenced");
        assert_eq!(delta[0].vessel_id, vessel_id);
        assert_eq!(delta[0].authority, None);
        assert_eq!(delta[0].stamp, 1000.0, "the last record stands");

        // Claim: the next diff carries the new holder.
        store.claim(3.0, &b_token, &vessel_id).unwrap();
        let (delta, cursor) = store.fetch_since(3.0, &b_token, cursor).unwrap();
        assert_eq!(delta.len(), 1, "claim re-sequenced");
        assert_eq!(delta[0].authority.as_deref(), Some(b_id.as_str()));

        // Transfer: likewise.
        store.transfer(4.0, &b_token, &vessel_id, &a_id).unwrap();
        let (delta, _) = store.fetch_since(4.0, &b_token, cursor).unwrap();
        assert_eq!(delta.len(), 1, "transfer re-sequenced");
        assert_eq!(delta[0].authority.as_deref(), Some(a_id.as_str()));
    }

    /// WI 1221: the FTL story at the store level — export mints the artifact
    /// and leaves a causally-correct departure marker; import registers
    /// id-stable under the handshake discipline and the causality guard; a
    /// round trip supersedes the origin's marker; a stale artifact does not.
    #[test]
    fn export_and_import_walk_the_ftl_story() {
        // -- Universe A ------------------------------------------------------
        let mut a = UniverseStore::new(config());
        let (_alice_id, alice) = open_session(&mut a, 0.0, "alice");
        let (_bob_id, bob) = open_session(&mut a, 0.0, "bob");
        a.report_anchor(0.0, &alice, 2000.0, 1.0).unwrap();
        let record = sample_record(1000.0);
        let vessel_id = record.vessel_id.clone();
        a.publish(0.0, &alice, record).unwrap();
        let (_, caught_up) = a.fetch_since(0.0, &bob, 0).unwrap();

        // Export guards: unknown vessel, non-holder, no anchor.
        assert_eq!(
            a.export(1.0, &alice, "nope").unwrap_err(),
            StoreError::UnknownVessel
        );
        assert_eq!(
            a.export(1.0, &bob, &vessel_id).unwrap_err(),
            StoreError::NoAnchor,
            "bob never anchored"
        );
        a.report_anchor(1.0, &bob, 2000.0, 1.0).unwrap();
        assert_eq!(
            a.export(1.0, &bob, &vessel_id).unwrap_err(),
            StoreError::NotAuthority
        );

        // The export: artifact carries the traveling state; the row becomes a
        // re-sequenced departure marker.
        let artifact = a.export(2.0, &alice, &vessel_id).expect("export");
        assert_eq!(artifact.protocol_version, PROTOCOL_VERSION);
        assert_eq!(artifact.content_identity, "content-a");
        assert!(artifact.departed_at >= 2000.0);
        assert_eq!(artifact.record.vessel_id, vessel_id);
        assert_eq!(artifact.record.stamp, 1000.0, "the record's own stamp");
        assert_eq!(artifact.record.authority, None);
        assert_eq!(artifact.record.subspace, None);
        assert!(!artifact.record.is_tombstone());
        let (delta, _) = a.fetch_since(2.0, &bob, caught_up).unwrap();
        assert_eq!(delta.len(), 1, "departure re-sequenced");
        assert_eq!(delta[0].fate, Some(Fate::Departed));
        assert_eq!(delta[0].stamp, artifact.departed_at);
        assert_eq!(delta[0].authority, None);
        // Departed is terminal here: no writes, no claims, no re-export.
        assert_eq!(
            a.claim(3.0, &bob, &vessel_id).unwrap_err(),
            StoreError::Tombstoned
        );
        assert_eq!(
            a.export(3.0, &alice, &vessel_id).unwrap_err(),
            StoreError::Tombstoned
        );

        // -- Universe B ------------------------------------------------------
        let mut b = UniverseStore::new(config());
        let (carol_id, carol) = open_session(&mut b, 0.0, "carol");
        assert_eq!(
            b.import(1.0, &carol, artifact.clone()).unwrap_err(),
            StoreError::NoAnchor
        );
        b.report_anchor(1.0, &carol, 500.0, 1.0).unwrap();
        assert!(matches!(
            b.import(1.0, &carol, artifact.clone()).unwrap_err(),
            StoreError::ImportBehindStamp { .. }
        ));
        // Artifact validation: version and content are the handshake
        // discipline applied at the door; a dead vessel does not travel.
        b.report_anchor(2.0, &carol, 2500.0, 1.0).unwrap();
        let mut wrong_version = artifact.clone();
        wrong_version.protocol_version = PROTOCOL_VERSION - 1;
        assert!(matches!(
            b.import(2.0, &carol, wrong_version).unwrap_err(),
            StoreError::ProtocolMismatch(..)
        ));
        let mut wrong_content = artifact.clone();
        wrong_content.content_identity = "content-z".into();
        assert!(matches!(
            b.import(2.0, &carol, wrong_content).unwrap_err(),
            StoreError::ContentMismatch(..)
        ));
        let mut dead = artifact.clone();
        dead.record.fate = Some(Fate::Destroyed);
        assert_eq!(
            b.import(2.0, &carol, dead).unwrap_err(),
            StoreError::Tombstoned
        );

        // The arrival: id-stable, held by the importer, in her subspace.
        b.import(3.0, &carol, artifact.clone()).expect("import");
        let (records, _) = b.fetch_since(3.0, &carol, 0).unwrap();
        let arrived = records.iter().find(|r| r.vessel_id == vessel_id).unwrap();
        assert_eq!(arrived.authority.as_deref(), Some(carol_id.as_str()));
        assert!(arrived.subspace.is_some());
        assert_eq!(arrived.stamp, 1000.0);
        assert_eq!(
            arrived.structure, artifact.record.structure,
            "the craft subgraph travels intact"
        );
        // A second import of the same id is a collision (the row is live).
        assert_eq!(
            b.import(4.0, &carol, artifact.clone()).unwrap_err(),
            StoreError::ImportCollision
        );

        // -- The round trip --------------------------------------------------
        // Carol flies on (a later record in B), then departs back to A.
        let mut update = sample_record(2600.0);
        update.vessel_id = vessel_id.clone();
        b.report_anchor(5.0, &carol, 2700.0, 1.0).unwrap();
        b.publish(5.0, &carol, update).unwrap();
        let returning = b.export(6.0, &carol, &vessel_id).expect("export back");
        assert_eq!(returning.record.stamp, 2600.0);
        // A stale artifact (the original, stamp 1000) cannot re-enter A over
        // its departure marker (stamped ≥ 2000).
        let (_dave_id, dave) = open_session(&mut a, 4.0, "dave");
        a.report_anchor(4.0, &dave, 3000.0, 1.0).unwrap();
        assert!(matches!(
            a.import(4.0, &dave, artifact).unwrap_err(),
            StoreError::ImportBehindDeparture { .. }
        ));
        // The genuine return supersedes the marker: the vessel is back, alive,
        // held by its importer.
        a.import(5.0, &dave, returning).expect("return import");
        let (records, _) = a.fetch_since(5.0, &dave, 0).unwrap();
        let returned = records.iter().find(|r| r.vessel_id == vessel_id).unwrap();
        assert!(!returned.is_tombstone(), "the departure marker superseded");
        assert_eq!(returned.stamp, 2600.0);
    }

    #[test]
    fn restart_from_vessels_restores_records_clears_authority_and_resequences() {
        let mut store = UniverseStore::new(config());
        let (_, token) = open_session(&mut store, 0.0, "alice");
        let r1 = sample_record(10.0);
        let r2 = sample_record(20.0);
        store.publish(0.0, &token, r1.clone()).unwrap();
        store.publish(1.0, &token, r2.clone()).unwrap();
        let saved = store.vessels();
        assert_eq!(saved.len(), 2);
        assert!(saved.iter().all(|r| r.authority.is_some()));

        let restored = UniverseStore::from_vessels(config(), saved.clone());
        let vessels = restored.vessels();
        assert_eq!(vessels.len(), 2);
        assert!(
            vessels.iter().all(|r| r.authority.is_none()),
            "sessions did not survive the restart; authority cleared (R5)"
        );
        // Everything else round-trips exactly.
        for (a, b) in vessels.iter().zip(saved.iter()) {
            let mut expect = b.clone();
            expect.authority = None;
            assert_eq!(a, &expect);
        }
        assert_eq!(restored.status_counts().2, 2, "records freshly sequenced");
    }
}
