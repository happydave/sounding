//! Sounding universe server (WI 856, multiplayer arc): a headless
//! **store-and-relay** — vessel records, subspace registry, authority ledger,
//! session leases — behind a small versioned JSON-over-HTTP protocol. It
//! **never simulates**: times are derived arithmetically from R1 anchors, and
//! reconciliation stays state-based end to end (design:
//! `tickets/docs/projects/sounding/multiplayer/design.md`).
//!
//! **WI 1331 (M4a):** a second listener — the **push channel** — carries the
//! M4 amendment's ephemeral traffic: motion frames (client → server, relayed
//! to an engagement's other members + adjudicator) and membership events
//! (server → client), as WebSocket text frames. It lives in the same process
//! and launch as the HTTP listener on an adjacent port advertised at
//! handshake (`push_port`); the store validates + slots frames, the hub only
//! fans out. Nothing on it is persisted (design-m4: an overlay, never truth).
//!
//! Threat model (deliberate, documented): LAN/friends scale. A pre-shared
//! invite token gates the handshake; per-session bearer tokens scope authority
//! (the push socket authenticates with the same header); there is no TLS — do
//! not expose this to a hostile network.
//!
//! The crate is a library (so integration tests — here and in WIs 857/858 —
//! run server + clients in one process via [`start`] on an ephemeral port)
//! plus a small binary (`main.rs`) that runs it from flags.

pub mod engagement;
pub mod router;
pub mod store;

use engagement::FormationPolicy;
use router::DEFAULT_SIZE_CAP;
use sounding_sim::engagement::PushMessage;
use sounding_sim::persist::{FormatError, Payload, SavedDocument, WorldPayload};
use std::collections::HashMap;
use std::io::ErrorKind;
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use store::{StoreConfig, UniverseStore};
use tiny_http::{Response, Server};
use tungstenite::handshake::server::{ErrorResponse, Request as WsRequest, Response as WsResponse};
use tungstenite::{Message, WebSocket};

/// Everything needed to run a server.
#[derive(Clone, Debug)]
pub struct ServerOptions {
    /// Bind address; port 0 binds an ephemeral port (tests).
    pub addr: String,
    /// Store rules (invite token, content pin, lease TTL).
    pub store: StoreConfig,
    /// R4 request-body byte cap.
    pub size_cap: usize,
    /// World-save path: loaded at start if present, rewritten (atomically)
    /// after every accepted record mutation. `None` ⇒ in-memory only.
    pub save_path: Option<PathBuf>,
    /// Push-channel bind address (WI 1331); `None` ⇒ no push listener (a
    /// rails-only server — legal, and what every pre-M4 fixture gets). Port 0
    /// binds an ephemeral port.
    pub push_addr: Option<String>,
    /// Engagement formation policy (decision record Q1; default auto-form).
    pub formation_policy: FormationPolicy,
}

impl Default for ServerOptions {
    fn default() -> Self {
        Self {
            addr: "127.0.0.1:0".to_string(),
            store: StoreConfig::default(),
            size_cap: DEFAULT_SIZE_CAP,
            save_path: None,
            push_addr: None,
            formation_policy: FormationPolicy::Auto,
        }
    }
}

/// A running server: bound address + shutdown. Dropping the handle without
/// [`ServerHandle::shutdown`] leaves the threads serving until process exit.
pub struct ServerHandle {
    /// The actually-bound HTTP address (resolves port 0).
    pub addr: SocketAddr,
    /// The actually-bound push-channel address, if a listener runs.
    pub push_addr: Option<SocketAddr>,
    server: Arc<Server>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
    push_thread: Option<std::thread::JoinHandle<()>>,
}

impl ServerHandle {
    /// Stops the accept loops and joins the server threads (push connection
    /// threads observe the stop flag and close on their own).
    pub fn shutdown(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        self.server.unblock();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        if let Some(t) = self.push_thread.take() {
            let _ = t.join();
        }
    }
}

/// A startup failure: bind or world-save load.
#[derive(Debug)]
pub enum StartError {
    /// Could not bind the address.
    Bind(String),
    /// The world-save exists but does not load (wrong version/kind/shape) —
    /// loud by design; a corrupt universe must not silently start empty.
    Save(String),
}

impl std::fmt::Display for StartError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            StartError::Bind(e) => write!(f, "bind failed: {e}"),
            StartError::Save(e) => write!(f, "world-save load failed: {e}"),
        }
    }
}

impl std::error::Error for StartError {}

/// Loads a store from `options` (world-save if configured and present, else
/// empty). Public for tests exercising the restart path without a socket.
pub fn load_store(options: &ServerOptions) -> Result<UniverseStore, StartError> {
    let mut store = match &options.save_path {
        Some(path) if path.exists() => {
            let json = std::fs::read_to_string(path)
                .map_err(|e| StartError::Save(format!("{}: {e}", path.display())))?;
            let doc = SavedDocument::from_json(&json)
                .map_err(|e| StartError::Save(format!("{}: {e}", path.display())))?;
            match doc.payload {
                Payload::WorldSave(w) => {
                    UniverseStore::from_vessels(options.store.clone(), w.vessels)
                }
                other => {
                    return Err(StartError::Save(format!(
                        "{}: expected a world_save document, found {:?}",
                        path.display(),
                        other.kind()
                    )))
                }
            }
        }
        _ => UniverseStore::new(options.store.clone()),
    };
    store.set_formation_policy(options.formation_policy);
    Ok(store)
}

/// Serializes the store's record table as a world-save document.
pub fn world_save_json(store: &UniverseStore) -> Result<String, FormatError> {
    SavedDocument::new(Payload::WorldSave(WorldPayload {
        vessels: store.vessels(),
        // The server persists the shared vessel table only; scenario state
        // (WI 553) is a client-side solo-save concern. Engagements, frames,
        // and candidacies are runtime-only by design (never saved).
        ..Default::default()
    }))
    .to_json()
}

fn write_save(path: &PathBuf, json: &str) {
    // Atomic-enough for LAN scale: write a sibling tmp, then rename over.
    let tmp = path.with_extension("json.tmp");
    if std::fs::write(&tmp, json).is_ok() {
        let _ = std::fs::rename(&tmp, path);
    }
}

/// The push hub: one outbound channel per connected session (by public
/// session id). Lock order everywhere: **store, then hub** — never the
/// reverse — so a frame's validation (store) and its fan-out (hub) can't
/// deadlock against a concurrent HTTP request.
#[derive(Default)]
struct PushHub {
    senders: HashMap<String, Sender<String>>,
}

impl PushHub {
    fn send(&mut self, session_id: &str, text: &str) {
        let dead = match self.senders.get(session_id) {
            Some(tx) => tx.send(text.to_string()).is_err(),
            None => false,
        };
        if dead {
            self.senders.remove(session_id);
        }
    }
}

/// Serializes and fans out drained store events to their target sessions.
fn fan_out_events(
    hub: &Arc<Mutex<PushHub>>,
    events: Vec<(String, sounding_sim::engagement::PushEvent)>,
) {
    if events.is_empty() {
        return;
    }
    let mut hub = hub.lock().expect("hub poisoned");
    for (session_id, event) in events {
        if let Ok(text) = serde_json::to_string(&PushMessage::Event { event }) {
            hub.send(&session_id, &text);
        }
    }
}

/// Starts the server: binds, loads the world-save (loudly failing on a corrupt
/// one), and serves on background threads. `now` on the wire is monotonic
/// seconds since start (shared by both listeners).
pub fn start(options: ServerOptions) -> Result<ServerHandle, StartError> {
    let mut store = load_store(&options)?;
    let server =
        Arc::new(Server::http(options.addr.as_str()).map_err(|e| StartError::Bind(e.to_string()))?);
    let addr = match server.server_addr() {
        tiny_http::ListenAddr::IP(a) => a,
        #[cfg(unix)]
        tiny_http::ListenAddr::Unix(_) => {
            return Err(StartError::Bind("unix sockets unsupported".into()))
        }
    };
    let push_listener = match &options.push_addr {
        Some(a) => {
            let l = TcpListener::bind(a).map_err(|e| StartError::Bind(format!("push {a}: {e}")))?;
            l.set_nonblocking(true)
                .map_err(|e| StartError::Bind(format!("push {a}: {e}")))?;
            Some(l)
        }
        None => None,
    };
    let push_addr = push_listener.as_ref().and_then(|l| l.local_addr().ok());
    store.set_push_port(push_addr.map(|a| a.port()));

    let t0 = Instant::now();
    let stop = Arc::new(AtomicBool::new(false));
    let store = Arc::new(Mutex::new(store));
    let hub = Arc::new(Mutex::new(PushHub::default()));
    let save_path = options.save_path.clone();
    let size_cap = options.size_cap;
    let server2 = server.clone();
    let stop2 = stop.clone();
    let store2 = store.clone();
    let hub2 = hub.clone();
    let thread = std::thread::spawn(move || {
        for mut request in server2.incoming_requests() {
            if stop2.load(Ordering::SeqCst) {
                break;
            }
            let now = t0.elapsed().as_secs_f64();
            let method = request.method().as_str().to_owned();
            let url = request.url().to_owned();
            let token = request
                .headers()
                .iter()
                .find(|h| h.field.equiv("x-session-token"))
                .map(|h| h.value.as_str().to_owned());
            let mut body = String::new();
            let _ = request.as_reader().read_to_string(&mut body);
            let mut guard = store2.lock().expect("store poisoned");
            let (_, _, cursor_before) = guard.status_counts();
            let (status, payload) = router::handle_request(
                &mut guard,
                now,
                &method,
                &url,
                token.as_deref(),
                &body,
                size_cap,
            );
            // Persist on any accepted record mutation (records are the only
            // durable state; sessions/locks/cursor/engagements are runtime-only).
            if let Some(path) = &save_path {
                let (_, _, cursor_after) = guard.status_counts();
                if cursor_after != cursor_before {
                    if let Ok(json) = world_save_json(&guard) {
                        write_save(path, &json);
                    }
                }
            }
            let events = guard.take_events();
            drop(guard);
            fan_out_events(&hub2, events);
            let _ = request.respond(Response::from_string(payload).with_status_code(status));
        }
    });

    let push_thread = push_listener.map(|listener| {
        let stop = stop.clone();
        let store = store.clone();
        let hub = hub.clone();
        std::thread::spawn(move || serve_push(listener, store, hub, stop, t0))
    });

    Ok(ServerHandle {
        addr,
        push_addr,
        server,
        stop,
        thread: Some(thread),
        push_thread,
    })
}

/// The push accept loop: one thread per connection.
fn serve_push(
    listener: TcpListener,
    store: Arc<Mutex<UniverseStore>>,
    hub: Arc<Mutex<PushHub>>,
    stop: Arc<AtomicBool>,
    t0: Instant,
) {
    loop {
        if stop.load(Ordering::SeqCst) {
            break;
        }
        match listener.accept() {
            Ok((stream, _)) => {
                let (store, hub, stop) = (store.clone(), hub.clone(), stop.clone());
                std::thread::spawn(move || push_connection(stream, store, hub, stop, t0));
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(_) => std::thread::sleep(Duration::from_millis(20)),
        }
    }
}

/// One push connection: handshake (token-authenticated), register, then a
/// non-blocking read/relay/drain loop until close, error, or shutdown.
/// (`result_large_err`: the callback's `Err` type is `tungstenite`'s
/// `ErrorResponse`, fixed by its `Callback` trait.)
#[allow(clippy::result_large_err)]
fn push_connection(
    stream: TcpStream,
    store: Arc<Mutex<UniverseStore>>,
    hub: Arc<Mutex<PushHub>>,
    stop: Arc<AtomicBool>,
    t0: Instant,
) {
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    // The handshake callback authenticates the `x-session-token` header
    // against the store (a bad token is an HTTP 401 at the door, no socket).
    let mut authed: Option<(String, String)> = None; // (token, session id)
    let store_cb = store.clone();
    let callback = |req: &WsRequest, resp: WsResponse| -> Result<WsResponse, ErrorResponse> {
        let token = req
            .headers()
            .get("x-session-token")
            .and_then(|v| v.to_str().ok())
            .map(str::to_owned);
        let reject = |msg: &str| {
            let mut r = ErrorResponse::new(Some(msg.to_string()));
            *r.status_mut() = tungstenite::http::StatusCode::UNAUTHORIZED;
            r
        };
        let Some(token) = token else {
            return Err(reject("missing x-session-token"));
        };
        let now = t0.elapsed().as_secs_f64();
        let session_id = store_cb
            .lock()
            .expect("store poisoned")
            .auth(now, &token)
            .map_err(|e| reject(&e.msg()))?;
        authed = Some((token, session_id));
        Ok(resp)
    };
    let mut ws: WebSocket<TcpStream> = match tungstenite::accept_hdr(stream, callback) {
        Ok(ws) => ws,
        Err(_) => return,
    };
    let Some((token, session_id)) = authed else {
        return;
    };
    let _ = ws.get_ref().set_read_timeout(None);
    let _ = ws.get_ref().set_nonblocking(true);
    let (tx, rx): (Sender<String>, Receiver<String>) = std::sync::mpsc::channel();
    {
        let mut h = hub.lock().expect("hub poisoned");
        h.senders.insert(session_id.clone(), tx);
        let n = h.senders.len();
        drop(h);
        store
            .lock()
            .expect("store poisoned")
            .set_push_connections(n);
    }
    let mut pending_flush = false;
    loop {
        if stop.load(Ordering::SeqCst) {
            let _ = ws.close(None);
            break;
        }
        // Inbound.
        match ws.read() {
            Ok(Message::Text(text)) => {
                let now = t0.elapsed().as_secs_f64();
                let relay = match serde_json::from_str::<PushMessage>(&text) {
                    Ok(PushMessage::Frame { frame }) => {
                        let mut guard = store.lock().expect("store poisoned");
                        let outcome = guard.ingest_frame(now, &token, frame);
                        let events = guard.take_events();
                        drop(guard);
                        fan_out_events(&hub, events);
                        match outcome {
                            Ok(Ok(targets)) => Some(targets),
                            Ok(Err(_drop)) => None, // counted in the store
                            Err(_) => break,        // session gone: close
                        }
                    }
                    Ok(PushMessage::Verdict { verdict }) => {
                        // WI 1332: only the engagement's adjudicator may issue
                        // one; relayed verbatim to the member holders.
                        let mut guard = store.lock().expect("store poisoned");
                        let outcome = guard.ingest_verdict(now, &token, verdict);
                        // `auth` may sweep an expired session on the way in,
                        // which can emit membership events (the frame arm
                        // drains for the same reason).
                        let events = guard.take_events();
                        drop(guard);
                        fan_out_events(&hub, events);
                        match outcome {
                            Ok(Ok(targets)) => Some(targets),
                            Ok(Err(_drop)) => None, // counted in the store
                            Err(_) => break,        // session gone: close
                        }
                    }
                    _ => None, // events are server → client only
                };
                if let Some(targets) = relay {
                    let mut h = hub.lock().expect("hub poisoned");
                    for t in targets {
                        h.send(&t, &text);
                    }
                }
            }
            Ok(Message::Close(_)) => break,
            Ok(_) => {}
            Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {}
            Err(_) => break,
        }
        // Outbound.
        if pending_flush {
            match ws.flush() {
                Ok(()) => pending_flush = false,
                Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => break,
            }
        }
        let mut closed = false;
        while !pending_flush {
            match rx.try_recv() {
                Ok(text) => match ws.send(Message::text(text)) {
                    Ok(()) => {}
                    Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {
                        pending_flush = true;
                    }
                    Err(_) => {
                        closed = true;
                        break;
                    }
                },
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    closed = true;
                    break;
                }
            }
        }
        if closed {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let mut h = hub.lock().expect("hub poisoned");
    h.senders.remove(&session_id);
    let n = h.senders.len();
    drop(h);
    store
        .lock()
        .expect("store poisoned")
        .set_push_connections(n);
}
