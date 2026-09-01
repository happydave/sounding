//! The sync worker: owns all blocking I/O on a background thread.
//!
//! Lifecycle: handshake → initial anchor → cadenced heartbeat + fetch-since →
//! queued publishes/anchors, with exponential backoff and automatic
//! re-handshake on transport failure or lease loss (a 401 after expiry). On
//! every (re)handshake the cursor resets to 0 and the full record set is
//! refetched — ghost ingest is idempotent, and this is what makes a server
//! restart (runtime-only cursors) transparent.
//!
//! The caller (frame system or headless loop) communicates through
//! [`SyncCommand`]s and polls the shared state: connection status, the ghost
//! store, and its own **local time**, which the caller writes each tick (the
//! subspace time ghosts materialize against).

use crate::ghost::GhostStore;
use crate::{JoinInfo, NetClient, NetConfig, NetError, RegistryView, SessionInfo};
use sounding_sim::vessel::VesselRecord;
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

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
}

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
}

fn worker_loop(config: NetConfig, shared: Arc<Mutex<SyncShared>>, rx: Receiver<SyncCommand>) {
    let client = NetClient::new(&config.server_url);
    let mut live: Option<Live> = None;
    // The latest published record + anchor, replayed after any re-handshake.
    let mut current_record: Option<VesselRecord> = None;
    let mut current_anchor: Option<(f64, f64)> = None;
    let mut backoff = Duration::from_millis(250);
    let mut next_attempt = Instant::now();
    let tick = Duration::from_millis(50);

    loop {
        // 1) Drain commands (never blocking the loop on the channel).
        loop {
            match rx.try_recv() {
                Ok(SyncCommand::Shutdown) => {
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Stopped;
                    }
                    return;
                }
                Ok(SyncCommand::NewSession) => {
                    live = None;
                    current_record = None;
                    current_anchor = None;
                    next_attempt = Instant::now();
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Connecting(None);
                        s.subspace_id = None;
                        s.registry = None;
                        s.join_result = None;
                        s.lock_result = None;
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
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    if let Ok(mut s) = shared.lock() {
                        s.status = SyncStatus::Stopped;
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
                    }
                    live = Some(Live {
                        session,
                        cursor: 0, // full refetch; ingest is idempotent
                        last_heartbeat: now,
                        last_fetch: now - Duration::from_secs(3600), // fetch now
                    });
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
                let result = client.heartbeat(&token);
                drop_on_auth_error(result, &mut live, &shared);
                // R1 drift re-anchor (WI 1222, harness finding): the server
                // *derives* a subspace's time as anchor + rate × wall — a
                // client whose sim runs below wall speed (a throttled window,
                // a laggy machine) floats above its own clock and eventually
                // fails forward-only guards it should pass. Re-reporting the
                // anchor at the true local time on the heartbeat cadence (the
                // design's R1 wording) bounds the drift. **Singleton
                // subspaces only**: re-anchoring a shared subspace would move
                // every member's derived clock (whose time-stream it is is a
                // recorded open question for the shared case).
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
                                    s.subspace_id = view
                                        .sessions
                                        .iter()
                                        .find(|row| row.id == l.session.session_id)
                                        .map(|row| row.subspace_id.clone());
                                    s.registry = Some(view);
                                }
                            }
                            Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                        }
                    }
                    Err(e) => drop_on_auth_error(Err(e), &mut live, &shared),
                }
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
            *live = None;
            if let Ok(mut s) = shared.lock() {
                s.status = SyncStatus::Connecting(Some(message));
            }
        }
        Err(NetError::Transport(message)) => {
            *live = None;
            if let Ok(mut s) = shared.lock() {
                s.status = SyncStatus::Connecting(Some(message));
            }
        }
        Err(other) => report_op(Err(other), shared),
    }
}
