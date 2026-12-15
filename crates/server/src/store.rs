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
    /// Universe seconds per server second between this time-stream's reports, measured across at
    /// least [`RATE_WINDOW_S`] (WI 2953): the rate its reports are extrapolated at. `None` until
    /// two reports that far apart.
    pub report_rate: Option<f64>,
    /// The earlier report the next rate measurement spans from: `(universe time, wall)`.
    pub(crate) rate_base: Option<(f64, f64)>,
    /// This time-stream's offset from its engagement's leading clock, settled the first time the
    /// session is measured as an engaged member holder (WI 2953): the drift budget judges only
    /// the lag it accrues beyond it. Kept across engagements until the session leaves the stream.
    pub stream_offset: Option<f64>,
    /// Registered as an engagement adjudicator (WI 1331).
    pub adjudicator: bool,
    /// The session's fresh proximity candidacy, if any (WI 1331).
    pub(crate) candidacy: Option<Candidacy>,
}

/// The least server time (s) a report-rate measurement spans (WI 2953): long enough that a
/// report's arrival jitter does not swamp the rate, short against the 5 s heartbeat.
pub const RATE_WINDOW_S: f64 = 1.0;

/// A measured report rate above this multiple of the subspace's rate is a clock jump (a joiner
/// adopting the subspace's time after a report from before it), not a pace: the measurement
/// starts again from the jumped report (WI 2953).
pub const RATE_JUMP_FACTOR: f64 = 2.0;

impl Session {
    /// Records a reported universe time at server time `now`, and measures the report rate once
    /// [`RATE_WINDOW_S`] has passed since the rate's base report; `subspace_rate` (when anchored)
    /// tells a pace from a jump.
    pub(crate) fn note_report(&mut self, time: f64, now: f64, subspace_rate: Option<f64>) {
        self.reported = Some((time, now));
        match self.rate_base {
            Some((t0, w0)) if now - w0 >= RATE_WINDOW_S => {
                let rate = ((time - t0) / (now - w0)).max(0.0);
                let jump = subspace_rate.is_some_and(|r| rate > RATE_JUMP_FACTOR * r);
                self.report_rate = (!jump).then_some(rate);
                self.rate_base = Some((time, now));
            }
            Some(_) => {}
            None => self.rate_base = Some((time, now)),
        }
    }

    /// Forgets the reports, rate and offset of a time-stream the session has left.
    pub(crate) fn clear_reports(&mut self) {
        self.reported = None;
        self.report_rate = None;
        self.rate_base = None;
        self.stream_offset = None;
    }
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
                report_rate: None,
                rate_base: None,
                stream_offset: None,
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
            s.note_report(universe_time, now, Some(rate));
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
        s.clear_reports(); // a fresh time-stream: the next report declares it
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
        s.clear_reports();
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

    /// The rate of the session's subspace, if anchored.
    pub(crate) fn session_rate(&self, token: &str) -> Option<f64> {
        let session = self.sessions.get(token)?;
        self.subspaces
            .get(&session.subspace)?
            .anchor
            .map(|a| a.rate)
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
            let rate = self.session_rate(token);
            if let Some(s) = self.sessions.get_mut(token) {
                s.note_report(t, now, rate);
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
mod tests;
