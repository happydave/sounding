//! The sync worker: owns all blocking I/O on a background thread.
//!
//! Lifecycle: handshake → initial anchor → cadenced heartbeat + fetch-since →
//! queued publishes/anchors, with exponential backoff and automatic
//! re-handshake on transport failure or lease loss (a 401 after expiry). On
//! every (re)handshake the cursor resets to 0 and the full record set is
//! refetched — ghost ingest is idempotent, and this is what makes a server
//! restart (runtime-only cursors) transparent.
//!
//! **WI 1331 (M4a):** the worker also owns the **push link** (opened lazily
//! by the first candidacy/adjudication, re-opened after a re-handshake),
//! drains its inbox on every tick into the [`PresenceStore`] and the event
//! log, polls `GET /engagement` on the fetch cadence, sends heartbeats with
//! the local time (the server's drift basis), and applies membership events —
//! notably `demoted`: adopt the fresh subspace, drop presences, re-anchor at
//! the true local time.
//!
//! The caller (frame system or headless loop) communicates through
//! [`SyncCommand`]s and polls the shared state: connection status, the ghost
//! store, and its own **local time**, which the caller writes each tick (the
//! subspace time ghosts and presences materialize against).

use crate::ghost::GhostStore;
use crate::presence::PresenceStore;
use crate::push::{push_url, PushLink};
use crate::{JoinInfo, NetClient, NetConfig, NetError, RegistryView, SessionInfo};
use sounding_sim::engagement::{
    Assignment, EngagementInfo, MotionFrame, PushEvent, Verdict, VerdictSummary,
};
use sounding_sim::vessel::VesselRecord;
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Bounded event-log depth in [`SyncShared::push_events`].
const EVENT_LOG: usize = 32;

/// Commands from the caller to the worker.
#[derive(Debug)]
pub enum SyncCommand {
    /// Publish (or republish) our vessel's record. The worker remembers the
    /// latest as "current" and republishes it after a re-handshake.
    Publish(Box<VesselRecord>),
    /// Report the subspace anchor (universe time + rate; pause = 0).
    Anchor { universe_time: f64, rate: f64 },
    /// Detach into a fresh subspace (WI 1202): the local time-stream diverged
    /// (warp gear or pause change). Sent *before* the accompanying anchor so
    /// the rate change lands in the fresh singleton, never as a
    /// `DetachFirst` rejection in a shared subspace. No replay: a
    /// re-handshake opens a fresh singleton subspace anyway.
    Detach,
    /// Sync-forward join the named subspace (WI 1203): the wire call runs
    /// here; the outcome — the target's time/rate to catch up to, or the
    /// server's legible rejection — lands in [`SyncShared::join_result`] for
    /// the caller to take and apply (the local clock jump is the caller's).
    Join { subspace_id: String },
    /// Claim an unheld vessel's authority (WI 1220): the wire call runs here;
    /// the outcome — granted, or the server's legible rejection (e.g. the
    /// sync-forward-to-claim guard) — lands in [`SyncShared::lock_result`].
    Claim { vessel_id: String },
    /// Release a held vessel's authority (WI 1220); outcome as for `Claim`.
    Release { vessel_id: String },
    /// Atomically transfer a held vessel to a named live session (WI 1220);
    /// outcome as for `Claim`.
    Transfer {
        vessel_id: String,
        to_session: String,
    },
    /// A live-motion frame for our vessel (WI 1331): sent over the push link
    /// while it is open; dropped otherwise (frames are ephemeral by design).
    Frame(Box<MotionFrame>),
    /// The holder's proximity candidacy (WI 1331): opens the push link first
    /// (formation events need a socket to land on), then posts.
    Candidate {
        vessel_id: String,
        near: Vec<String>,
        explicit: bool,
    },
    /// Leave our engagement (WI 1331).
    LeaveEngagement,
    /// Register as an adjudicator (WI 1331); opens the push link first.
    Adjudicate,
    /// Unregister as an adjudicator (WI 1331).
    Unadjudicate,
    /// As the adjudicator, dissolve the engagement naming why (WI 1331).
    Dissolve { reason: String },
    /// As the adjudicator, issue a contact verdict over the push link
    /// (WI 1332); dropped when the link is not open (verdicts are ephemeral —
    /// the pair stays latched on the adjudicator's side regardless).
    Verdict(Box<Verdict>),
    /// Drop the session and open a fresh one (a new scenario attempt = a new
    /// subspace: new session id, fresh anchor history — the plan-review fix).
    NewSession,
    /// Stop the worker thread.
    Shutdown,
}

/// Connection status snapshot.
#[derive(Clone, Debug, PartialEq)]
pub enum SyncStatus {
    /// Not yet connected / retrying (with the last error, if any).
    Connecting(Option<String>),
    /// Live session.
    Connected {
        /// Public session id.
        session_id: String,
    },
    /// Worker stopped.
    Stopped,
}

/// State shared between the worker and the caller.
pub struct SyncShared {
    /// Connection status.
    pub status: SyncStatus,
    /// Materialization state for remote vessels.
    pub ghosts: GhostStore,
    /// The caller's local (subspace) time, written by the caller each tick;
    /// the worker stamps ingests with it.
    pub local_time: f64,
    /// The most recent non-fatal operation failure (e.g. a publish rejection),
    /// for observability — never silent (code-review fix). Cleared on success.
    pub last_error: Option<String>,
    /// Our current subspace id (WI 1202): from detach responses and the
    /// registry's own-session row; `None` until known (fresh session).
    pub subspace_id: Option<String>,
    /// The latest fetched registry snapshot (WI 1202), refreshed on the fetch
    /// cadence; stale-but-present across a fetch failure.
    pub registry: Option<RegistryView>,
    /// The outcome of the most recent [`SyncCommand::Join`] (WI 1203):
    /// `Ok(JoinInfo)` = membership moved, catch up to its time/rate;
    /// `Err(message)` = the server's legible rejection (or "not connected").
    /// **Single-consumer**: the caller `take()`s it — a stale success must
    /// never re-apply (plan-review note).
    pub join_result: Option<Result<JoinInfo, String>>,
    /// The outcome of the most recent lock op (WI 1220 — claim/release/
    /// transfer): `Ok` = a short completion line ("claimed <vessel>"),
    /// `Err` = the server's legible rejection (or "not connected").
    /// **Single-consumer**: the caller `take()`s it, like [`Self::join_result`].
    pub lock_result: Option<Result<String, String>>,
    /// The engagement we take part in (WI 1331), from events + polls.
    pub engagement: Option<EngagementInfo>,
    /// The live-motion overlay (WI 1331): presences of engaged remote vessels.
    pub presences: PresenceStore,
    /// Our own drift behind the subspace clock (WI 1331), from the server.
    pub drift_s: Option<f64>,
    /// A pending formation for an idle adjudicator (WI 1331).
    /// **Single-consumer**: the adjudicator `take()`s it.
    pub assignment: Option<Assignment>,
    /// Why our fresh candidacy has not formed anything (WI 1331).
    pub refusal: Option<String>,
    /// The most recent membership-event line (WI 1331).
    pub last_event: Option<String>,
    /// Recent membership-event lines, oldest first, bounded (WI 1331).
    pub push_events: Vec<String>,
    /// The push link is open (WI 1331).
    pub push_open: bool,
    /// Contact verdicts received and not yet applied (WI 1332), oldest first,
    /// bounded. **Single-consumer**: the caller takes them.
    pub verdicts: Vec<Verdict>,
    /// Verdicts this session issued as an adjudicator (WI 1332).
    pub verdicts_sent: u64,
    /// The server's summary of the engagement's last verdict (WI 1332), from
    /// the engagement poll.
    pub last_verdict: Option<VerdictSummary>,
}

/// Bounded verdict inbox depth in [`SyncShared::verdicts`].
const VERDICT_INBOX: usize = 16;

/// A running sync worker: command sender + shared state.
pub struct SyncHandle {
    /// Shared state (lock briefly; the worker never holds it across I/O).
    pub shared: Arc<Mutex<SyncShared>>,
    tx: Sender<SyncCommand>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl SyncHandle {
    /// Starts the worker for `config`.
    pub fn start(config: NetConfig) -> Self {
        let shared = Arc::new(Mutex::new(SyncShared {
            status: SyncStatus::Connecting(None),
            ghosts: GhostStore::default(),
            local_time: 0.0,
            last_error: None,
            subspace_id: None,
            registry: None,
            join_result: None,
            lock_result: None,
            engagement: None,
            presences: PresenceStore::default(),
            drift_s: None,
            assignment: None,
            refusal: None,
            last_event: None,
            push_events: Vec::new(),
            push_open: false,
            verdicts: Vec::new(),
            verdicts_sent: 0,
            last_verdict: None,
        }));
        let (tx, rx) = std::sync::mpsc::channel();
        let shared2 = shared.clone();
        let thread = std::thread::spawn(move || worker_loop(config, shared2, rx));
        Self {
            shared,
            tx,
            thread: Some(thread),
        }
    }

    /// Sends a command to the worker (best-effort once stopped).
    pub fn send(&self, cmd: SyncCommand) {
        let _ = self.tx.send(cmd);
    }

    /// Stops the worker and joins it.
    pub fn shutdown(mut self) {
        let _ = self.tx.send(SyncCommand::Shutdown);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Worker-local session state.
struct Live {
    session: SessionInfo,
    cursor: u64,
    last_heartbeat: Instant,
    last_fetch: Instant,
    /// The push link, once opened (WI 1331).
    push: Option<PushLink>,
}

impl Live {
    fn push_alive(&self) -> bool {
        self.push.as_ref().is_some_and(PushLink::is_alive)
    }
}

/// Renders one membership event as a log line.
fn event_line(ev: &PushEvent) -> String {
    let mut line = ev.name.clone();
    if let Some(v) = &ev.vessel_id {
        line.push_str(&format!(" {}", &v[..8.min(v.len())]));
    }
    if let Some(d) = ev.drift_s {
        line.push_str(&format!(" ({d:+.1}s)"));
    }
    if let Some(r) = &ev.reason {
        line.push_str(&format!(" — {r}"));
    }
    line
}

/// Opens the push link for a live session if the server advertises one and
/// it is not already open. Records why when it cannot.
fn ensure_push(config: &NetConfig, live: &mut Live, shared: &Arc<Mutex<SyncShared>>) -> bool {
    if live.push_alive() {
        return true;
    }
    if let Some(old) = live.push.take() {
        old.close();
    }
    let Some(port) = live.session.push_port else {
        if let Ok(mut s) = shared.lock() {
            s.last_error = Some("server advertises no push channel (rails-only universe)".into());
            s.push_open = false;
        }
        return false;
    };
    let url = push_url(&config.server_url, port);
    match PushLink::open(&url, &live.session.session_token) {
        Ok(link) => {
            live.push = Some(link);
            if let Ok(mut s) = shared.lock() {
                s.push_open = true;
                s.last_error = None;
            }
            true
        }
        Err(e) => {
            if let Ok(mut s) = shared.lock() {
                s.last_error = Some(e);
                s.push_open = false;
            }
            false
        }
    }
}

fn worker_loop(config: NetConfig, shared: Arc<Mutex<SyncShared>>, rx: Receiver<SyncCommand>) {
    let client = NetClient::new(&config.server_url);
    let mut live: Option<Live> = None;
    // The latest published record + anchor, replayed after any re-handshake.
    let mut current_record: Option<VesselRecord> = None;
    let mut current_anchor: Option<(f64, f64)> = None;
    // The push link is wanted once anything engagement-shaped was asked for
    // (re-opened after a re-handshake).
    let mut push_wanted = false;
    let mut backoff = Duration::from_millis(250);
    let mut next_attempt = Instant::now();
    let tick = Duration::from_millis(50);

    loop {
        // 1) Drain commands (never blocking the loop on the channel).
        loop {
            match rx.try_recv() {
                Ok(SyncCommand::Shutdown) => {
                    if let Some(l) = live.take() {
                        if let Some(p) = l.push {
                            p.close();
                        }
                    }
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Stopped;
                        s.push_open = false;
                    }
                    return;
                }
                Ok(SyncCommand::NewSession) => {
                    if let Some(l) = live.take() {
                        if let Some(p) = l.push {
                            p.close();
                        }
                    }
                    current_record = None;
                    current_anchor = None;
                    push_wanted = false;
                    next_attempt = Instant::now();
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Connecting(None);
                        s.subspace_id = None;
                        s.registry = None;
                        s.join_result = None;
                        s.lock_result = None;
                        s.engagement = None;
                        s.presences.clear();
                        s.assignment = None;
                        s.refusal = None;
                        s.drift_s = None;
                        s.push_open = false;
                    }
                }
                Ok(SyncCommand::Claim { vessel_id }) => {
                    let outcome = run_lock_op(&client, &mut live, &shared, |c, token| {
                        c.claim(token, &vessel_id)
                            .map(|()| format!("claimed {vessel_id}"))
                    });
                    if let Ok(mut s) = shared.lock() {
                        s.lock_result = Some(outcome);
                    }
                }
                Ok(SyncCommand::Release { vessel_id }) => {
                    let outcome = run_lock_op(&client, &mut live, &shared, |c, token| {
                        c.release(token, &vessel_id)
                            .map(|()| format!("released {vessel_id}"))
                    });
                    if let Ok(mut s) = shared.lock() {
                        s.lock_result = Some(outcome);
                    }
                }
                Ok(SyncCommand::Transfer {
                    vessel_id,
                    to_session,
                }) => {
                    let outcome = run_lock_op(&client, &mut live, &shared, |c, token| {
                        c.transfer(token, &vessel_id, &to_session)
                            .map(|()| format!("transferred {vessel_id} to {to_session}"))
                    });
                    if let Ok(mut s) = shared.lock() {
                        s.lock_result = Some(outcome);
                    }
                }
                Ok(SyncCommand::Join { subspace_id }) => {
                    let outcome = match &live {
                        Some(l) => match client.join(&l.session.session_token, &subspace_id) {
                            Ok(info) => Ok(info),
                            Err(NetError::Server {
                                status: 401,
                                message,
                            }) => {
                                // Lease loss: drop for re-handshake; the join
                                // outcome is the disconnection itself.
                                live = None;
                                if let Ok(mut s) = shared.lock() {
                                    s.status = SyncStatus::Connecting(Some(message.clone()));
                                }
                                Err(message)
                            }
                            Err(NetError::Transport(message)) => {
                                live = None;
                                if let Ok(mut s) = shared.lock() {
                                    s.status = SyncStatus::Connecting(Some(message.clone()));
                                }
                                Err(message)
                            }
                            Err(NetError::Server { message, .. }) => Err(message),
                            Err(other) => Err(other.to_string()),
                        },
                        None => Err("not connected".to_string()),
                    };
                    if let Ok(mut s) = shared.lock() {
                        if let Ok(info) = &outcome {
                            s.subspace_id = Some(info.subspace_id.clone());
                            s.last_error = None;
                            // A move is a fresh time-stream for presences too.
                            s.presences.clear();
                            s.engagement = None;
                        }
                        s.join_result = Some(outcome);
                    }
                }
                Ok(SyncCommand::Detach) => {
                    // Only meaningful while live: a fresh handshake lands in a
                    // fresh singleton subspace anyway (WI 1201 semantics).
                    if let Some(l) = &live {
                        match client.detach(&l.session.session_token) {
                            Ok(id) => {
                                if let Ok(mut s) = shared.lock() {
                                    s.subspace_id = Some(id);
                                    s.last_error = None;
                                    s.presences.clear();
                                    s.engagement = None;
                                }
                            }
                            Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                        }
                    }
                }
                Ok(SyncCommand::Publish(record)) => {
                    // The *server* stamps `record.subspace` (like `authority`)
                    // — authoritative and race-free; nothing to do here
                    // (WI 1202 decision, after a client-side stamp raced the
                    // first registry fetch).
                    let record = *record;
                    current_record = Some(record.clone());
                    if let Some(l) = &live {
                        drop_on_auth_error(
                            client
                                .publish(&l.session.session_token, &record)
                                .map(|_| ()),
                            &mut live,
                            &shared,
                        );
                    }
                }
                Ok(SyncCommand::Anchor {
                    universe_time,
                    rate,
                }) => {
                    current_anchor = Some((universe_time, rate));
                    if let Some(l) = &live {
                        drop_on_auth_error(
                            client.anchor(&l.session.session_token, universe_time, rate),
                            &mut live,
                            &shared,
                        );
                    }
                }
                Ok(SyncCommand::Frame(frame)) => {
                    if let Some(l) = &live {
                        if let Some(p) = &l.push {
                            if p.is_alive() {
                                p.send_frame(&frame);
                            }
                        }
                    }
                }
                Ok(SyncCommand::Candidate {
                    vessel_id,
                    near,
                    explicit,
                }) => {
                    push_wanted = true;
                    if let Some(l) = &mut live {
                        if ensure_push(&config, l, &shared) {
                            let result = client.candidate(
                                &l.session.session_token,
                                &vessel_id,
                                &near,
                                explicit,
                            );
                            drop_on_auth_error(result, &mut live, &shared);
                        }
                    }
                }
                Ok(SyncCommand::LeaveEngagement) => {
                    if let Some(l) = &live {
                        let result = client.leave_engagement(&l.session.session_token);
                        drop_on_auth_error(result, &mut live, &shared);
                    }
                }
                Ok(SyncCommand::Adjudicate) => {
                    push_wanted = true;
                    if let Some(l) = &mut live {
                        if ensure_push(&config, l, &shared) {
                            let result = client.adjudicate(&l.session.session_token, true);
                            drop_on_auth_error(result, &mut live, &shared);
                        }
                    }
                }
                Ok(SyncCommand::Unadjudicate) => {
                    if let Some(l) = &live {
                        let result = client.adjudicate(&l.session.session_token, false);
                        drop_on_auth_error(result, &mut live, &shared);
                    }
                }
                Ok(SyncCommand::Dissolve { reason }) => {
                    if let Some(l) = &live {
                        let result = client.dissolve(&l.session.session_token, &reason);
                        drop_on_auth_error(result, &mut live, &shared);
                    }
                }
                Ok(SyncCommand::Verdict(verdict)) => {
                    if let Some(l) = &live {
                        if let Some(p) = &l.push {
                            if p.is_alive() {
                                p.send_verdict(&verdict);
                                if let Ok(mut s) = shared.lock() {
                                    s.verdicts_sent += 1;
                                }
                            }
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    if let Some(l) = live.take() {
                        if let Some(p) = l.push {
                            p.close();
                        }
                    }
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Stopped;
                        s.push_open = false;
                    }
                    return;
                }
            }
        }

        // 2) Connect (with backoff) when down.
        if live.is_none() && Instant::now() >= next_attempt {
            match client.handshake(&config) {
                Ok(session) => {
                    let now = Instant::now();
                    // Replay identity-critical state on the fresh session:
                    // anchor first (the claim guard needs it), then — for a
                    // *reconnect* carrying an existing vessel — re-claim its
                    // authority (the old lease's expiry released it; a publish
                    // requires holding it) before republishing. A claim
                    // rejection is expected for a brand-new vessel
                    // (UnknownVessel) and harmless; publish failures surface
                    // via `last_error`, never silently (code-review fix).
                    if let Some((t, r)) = current_anchor {
                        report_op(client.anchor(&session.session_token, t, r), &shared);
                    }
                    if let Some(rec) = &current_record {
                        let _ = client.claim(&session.session_token, &rec.vessel_id);
                        report_op(
                            client.publish(&session.session_token, rec).map(|_| ()),
                            &shared,
                        );
                    }
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Connected {
                            session_id: session.session_id.clone(),
                        };
                        // Fresh session ⇒ fresh singleton subspace; the id
                        // arrives with the first registry fetch.
                        s.subspace_id = None;
                        s.registry = None;
                        s.engagement = None;
                        s.presences.clear();
                        s.push_open = false;
                    }
                    let mut l = Live {
                        session,
                        cursor: 0, // full refetch; ingest is idempotent
                        last_heartbeat: now,
                        last_fetch: now - Duration::from_secs(3600), // fetch now
                        push: None,
                    };
                    if push_wanted {
                        ensure_push(&config, &mut l, &shared);
                    }
                    live = Some(l);
                    backoff = Duration::from_millis(250);
                }
                Err(e) => {
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Connecting(Some(e.to_string()));
                    }
                    next_attempt = Instant::now() + backoff;
                    backoff = (backoff * 2).min(Duration::from_secs(10));
                }
            }
        }

        // 3) Cadenced work while live.
        if let Some(l) = &mut live {
            let now = Instant::now();
            if now.duration_since(l.last_heartbeat).as_secs_f64() >= config.heartbeat_period {
                l.last_heartbeat = now;
                let token = l.session.session_token.clone();
                let local_time = shared.lock().map(|s| s.local_time).unwrap_or(0.0);
                // The heartbeat carries the local time (WI 1331): the server's
                // drift basis for sessions that send no frames. It never
                // re-bases a shared subspace's anchor.
                let result = client.heartbeat_at(&token, Some(local_time));
                drop_on_auth_error(result, &mut live, &shared);
                // R1 drift re-anchor (WI 1222, harness finding): the server
                // *derives* a subspace's time as anchor + rate × wall — a
                // client whose sim runs below wall speed (a throttled window,
                // a laggy machine) floats above its own clock and eventually
                // fails forward-only guards it should pass. Re-reporting the
                // anchor at the true local time on the heartbeat cadence (the
                // design's R1 wording) bounds the drift. **Singleton
                // subspaces only**: re-anchoring a shared subspace would move
                // every member's derived clock — the M4 amendment makes this
                // permanent (decision 7): a member that cannot keep up is
                // demoted, never accommodated.
                if live.is_some() {
                    let (local_time, singleton) = {
                        match shared.lock() {
                            Ok(s) => {
                                let singleton = match (&s.subspace_id, &s.registry) {
                                    (Some(id), Some(reg)) => reg
                                        .subspaces
                                        .iter()
                                        .find(|sub| sub.id == *id)
                                        .is_some_and(|sub| sub.members.len() <= 1),
                                    _ => false,
                                };
                                (s.local_time, singleton)
                            }
                            Err(_) => (0.0, false),
                        }
                    };
                    if singleton {
                        if let Some((reported, rate)) = current_anchor {
                            // `>=`, not `>`: an equal-time report re-bases the
                            // server's wall reference (the store accepts it),
                            // which is exactly what bounds the drift for a
                            // fully stalled clock too.
                            if local_time >= reported {
                                let result = client.anchor(&token, local_time, rate);
                                if result.is_ok() {
                                    current_anchor = Some((local_time, rate));
                                }
                                drop_on_auth_error(result, &mut live, &shared);
                            }
                        }
                    }
                }
            }
        }
        if let Some(l) = &mut live {
            let now = Instant::now();
            if now.duration_since(l.last_fetch).as_secs_f64() >= config.fetch_period {
                l.last_fetch = now;
                match client.fetch_since(&l.session.session_token, l.cursor) {
                    Ok((records, cursor)) => {
                        l.cursor = cursor;
                        if let Ok(mut s) = shared.lock() {
                            let t = s.local_time;
                            for record in records {
                                s.ghosts.ingest(record, t);
                            }
                        }
                        // The registry rides the same cadence (WI 1202): the
                        // subspace picture for telemetry + our own row's id.
                        // Failure is non-fatal — the stale snapshot persists.
                        match client.registry(&l.session.session_token) {
                            Ok(view) => {
                                if let Ok(mut s) = shared.lock() {
                                    let own = view
                                        .sessions
                                        .iter()
                                        .find(|row| row.id == l.session.session_id)
                                        .map(|row| row.subspace_id.clone());
                                    // Our drift from our own member row (WI 1331).
                                    s.drift_s = own.as_deref().and_then(|sub| {
                                        view.subspaces
                                            .iter()
                                            .find(|row| row.id == sub)
                                            .and_then(|row| {
                                                row.members
                                                    .iter()
                                                    .find(|m| m.session_id == l.session.session_id)
                                            })
                                            .and_then(|m| m.drift_s)
                                    });
                                    s.subspace_id = own;
                                    s.registry = Some(view);
                                }
                            }
                            Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                        }
                        // The engagement picture (WI 1331) rides the same
                        // cadence: our engagement, an assignment for an idle
                        // adjudicator, the refusal for an unformed candidacy.
                        if let Some(l) = &live {
                            match client.engagement(&l.session.session_token) {
                                Ok(q) => {
                                    if let Ok(mut s) = shared.lock() {
                                        if q.engagement.is_none() && s.engagement.is_some() {
                                            // The server says we are not engaged: drop
                                            // the overlay even if the event was missed.
                                            s.presences.clear();
                                        }
                                        s.engagement = q.engagement;
                                        if q.assignment.is_some() {
                                            s.assignment = q.assignment;
                                        }
                                        s.refusal = q.refusal;
                                        if q.drift_s.is_some() {
                                            s.drift_s = q.drift_s;
                                        }
                                        s.last_verdict = q.last_verdict;
                                    }
                                }
                                Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                            }
                        }
                    }
                    Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                }
            }
        }

        // 4) Drain the push link every tick (WI 1331): frames → presences,
        // events → the engagement view + the log (+ the demotion re-anchor).
        if let Some(l) = &mut live {
            let drained = l.push.as_ref().map(PushLink::drain);
            let alive = l.push_alive();
            if let Some((frames, events, verdicts)) = drained {
                let token = l.session.session_token.clone();
                let mut reanchor: Option<(f64, f64)> = None;
                if let Ok(mut s) = shared.lock() {
                    let t = s.local_time;
                    for frame in frames {
                        s.presences.ingest(frame, t);
                    }
                    for verdict in verdicts {
                        if s.verdicts.len() >= VERDICT_INBOX {
                            s.verdicts.remove(0);
                        }
                        s.verdicts.push(verdict);
                    }
                    for ev in events {
                        let line = event_line(&ev);
                        match ev.name.as_str() {
                            "formed" | "joined" => s.engagement = ev.engagement.clone(),
                            "left" => {
                                let own =
                                    ev.vessel_id.as_deref().is_some_and(|v| s.ghosts.is_own(v));
                                if own {
                                    s.engagement = None;
                                    s.presences.clear();
                                } else {
                                    s.engagement = ev.engagement.clone();
                                    if let Some(v) = &ev.vessel_id {
                                        s.presences.remove(v);
                                    }
                                }
                            }
                            "dissolved" => {
                                s.engagement = None;
                                s.presences.clear();
                            }
                            "demoted" => {
                                s.subspace_id = ev.subspace_id.clone();
                                s.engagement = None;
                                s.presences.clear();
                                let rate = current_anchor.map(|(_, r)| r).unwrap_or(1.0);
                                reanchor = Some((s.local_time, rate));
                            }
                            "assign" => s.assignment = ev.assignment.clone(),
                            _ => {}
                        }
                        if s.push_events.len() >= EVENT_LOG {
                            s.push_events.remove(0);
                        }
                        s.push_events.push(line.clone());
                        s.last_event = Some(line);
                    }
                    s.push_open = alive;
                }
                if let Some((t, rate)) = reanchor {
                    // Demoted into a fresh unanchored singleton: declare its
                    // clock at the true local time (always forward-legal).
                    let result = client.anchor(&token, t, rate);
                    if result.is_ok() {
                        current_anchor = Some((t, rate));
                    }
                    drop_on_auth_error(result, &mut live, &shared);
                }
            } else if let Ok(mut s) = shared.lock() {
                s.push_open = false;
            }
        }

        std::thread::sleep(tick);
    }
}

/// Runs one lock op (WI 1220) with the Join command's failure discipline:
/// a 401 or transport failure drops the session for re-handshake (the outcome
/// is the disconnection itself); any other server rejection is returned as the
/// legible message with the session left live.
fn run_lock_op(
    client: &NetClient,
    live: &mut Option<Live>,
    shared: &Arc<Mutex<SyncShared>>,
    op: impl FnOnce(&NetClient, &str) -> Result<String, NetError>,
) -> Result<String, String> {
    match live {
        Some(l) => match op(client, &l.session.session_token) {
            Ok(done) => Ok(done),
            Err(NetError::Server {
                status: 401,
                message,
            }) => {
                *live = None;
                if let Ok(mut s) = shared.lock() {
                    s.status = SyncStatus::Connecting(Some(message.clone()));
                }
                Err(message)
            }
            Err(NetError::Transport(message)) => {
                *live = None;
                if let Ok(mut s) = shared.lock() {
                    s.status = SyncStatus::Connecting(Some(message.clone()));
                }
                Err(message)
            }
            Err(NetError::Server { message, .. }) => Err(message),
            Err(other) => Err(other.to_string()),
        },
        None => Err("not connected".to_string()),
    }
}

/// Records a non-fatal op outcome into `last_error` (success clears it) —
/// operation failures are observable, never silent.
fn report_op(result: Result<(), NetError>, shared: &Arc<Mutex<SyncShared>>) {
    if let Ok(mut s) = shared.lock() {
        s.last_error = match result {
            Ok(()) => None,
            Err(e) => Some(e.to_string()),
        };
    }
}

/// On an auth failure (expired lease / server restart) or transport error,
/// drop the session so the loop re-handshakes with backoff; other server
/// rejections (e.g. a stale stamp) are not connection failures — they are
/// recorded via [`report_op`] and the session stays live.
fn drop_on_auth_error(
    result: Result<(), NetError>,
    live: &mut Option<Live>,
    shared: &Arc<Mutex<SyncShared>>,
) {
    match result {
        Ok(()) => report_op(Ok(()), shared),
        Err(NetError::Server {
            status: 401,
            message,
        }) => {
            if let Some(l) = live.take() {
                if let Some(p) = l.push {
                    p.close();
                }
            }
            if let Ok(mut s) = shared.lock() {
                s.status = SyncStatus::Connecting(Some(message));
                s.push_open = false;
            }
        }
        Err(NetError::Transport(message)) => {
            if let Some(l) = live.take() {
                if let Some(p) = l.push {
                    p.close();
                }
            }
            if let Ok(mut s) = shared.lock() {
                s.status = SyncStatus::Connecting(Some(message));
                s.push_open = false;
            }
        }
        Err(other) => report_op(Err(other), shared),
    }
}
