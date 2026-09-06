//! The push link (WI 1331, M4a): the client end of the universe server's push
//! channel — one WebSocket per session on its own thread, carrying motion
//! frames out and frames + membership events in.
//!
//! Threading follows the crate's rule: all blocking I/O off the caller's
//! thread. The link thread owns the socket (non-blocking after the handshake)
//! and loops: read → inbox; drain the outbound channel → send; sleep briefly.
//! The sync worker opens/closes links and drains the [`Inbox`] on its tick.
//! Nothing here is persisted; the inbox is newest-per-vessel for frames and a
//! bounded queue for events (the leak lesson, client side).

use sounding_sim::engagement::{MotionFrame, PushEvent, PushMessage, Verdict};
use std::collections::{HashMap, VecDeque};
use std::io::ErrorKind;
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tungstenite::handshake::client::generate_key;
use tungstenite::http::Request;
use tungstenite::{Message, WebSocket};

/// Bounded event queue depth (older events drop first).
const EVENT_QUEUE: usize = 64;

/// What the link thread has received and the worker has not yet drained.
#[derive(Default)]
pub struct Inbox {
    /// Newest frame per vessel since the last drain.
    pub frames: HashMap<String, MotionFrame>,
    /// Membership events in arrival order (bounded).
    pub events: VecDeque<PushEvent>,
    /// Contact verdicts in arrival order (bounded; WI 1332).
    pub verdicts: VecDeque<Verdict>,
}

/// Builds the push URL from the configured server URL's host and the
/// handshake's advertised port: `ws://<host>:<port>/push`. The server never
/// bakes its bind address into a URL (WI 1331 plan-review fix).
pub fn push_url(server_url: &str, push_port: u16) -> String {
    let without_scheme = server_url
        .trim_end_matches('/')
        .split_once("://")
        .map(|(_, rest)| rest)
        .unwrap_or(server_url);
    let host = without_scheme
        .split('/')
        .next()
        .unwrap_or(without_scheme)
        .rsplit_once(':')
        .map(|(h, _)| h)
        .unwrap_or(without_scheme);
    format!("ws://{host}:{push_port}/push")
}

/// An open push link.
pub struct PushLink {
    tx: Sender<String>,
    inbox: Arc<Mutex<Inbox>>,
    alive: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl PushLink {
    /// Connects and handshakes (blocking — call from the worker thread), then
    /// starts the link thread. The session token rides the same
    /// `x-session-token` header as HTTP.
    pub fn open(url: &str, token: &str) -> Result<Self, String> {
        let host_port = url
            .split_once("://")
            .map(|(_, rest)| rest)
            .unwrap_or(url)
            .split('/')
            .next()
            .unwrap_or("")
            .to_string();
        let stream =
            TcpStream::connect(&host_port).map_err(|e| format!("push connect {host_port}: {e}"))?;
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .map_err(|e| e.to_string())?;
        let request = Request::builder()
            .uri(url)
            .header("Host", &host_port)
            .header("Connection", "Upgrade")
            .header("Upgrade", "websocket")
            .header("Sec-WebSocket-Version", "13")
            .header("Sec-WebSocket-Key", generate_key())
            .header("x-session-token", token)
            .body(())
            .map_err(|e| e.to_string())?;
        let (ws, _resp) =
            tungstenite::client(request, stream).map_err(|e| format!("push handshake: {e}"))?;
        let _ = ws.get_ref().set_read_timeout(None);
        ws.get_ref()
            .set_nonblocking(true)
            .map_err(|e| e.to_string())?;
        let (tx, rx) = std::sync::mpsc::channel();
        let inbox = Arc::new(Mutex::new(Inbox::default()));
        let alive = Arc::new(AtomicBool::new(true));
        let stop = Arc::new(AtomicBool::new(false));
        let (inbox2, alive2, stop2) = (inbox.clone(), alive.clone(), stop.clone());
        let thread = std::thread::spawn(move || link_loop(ws, rx, inbox2, alive2, stop2));
        Ok(Self {
            tx,
            inbox,
            alive,
            stop,
            thread: Some(thread),
        })
    }

    /// Queues a frame for sending (best-effort once the link is dead).
    pub fn send_frame(&self, frame: &MotionFrame) {
        if let Ok(text) = serde_json::to_string(&PushMessage::Frame {
            frame: frame.clone(),
        }) {
            let _ = self.tx.send(text);
        }
    }

    /// Queues a verdict for sending (the adjudicator's path; WI 1332).
    pub fn send_verdict(&self, verdict: &Verdict) {
        if let Ok(text) = serde_json::to_string(&PushMessage::Verdict {
            verdict: verdict.clone(),
        }) {
            let _ = self.tx.send(text);
        }
    }

    /// Takes everything received since the last drain: frames, events,
    /// verdicts.
    pub fn drain(&self) -> (Vec<MotionFrame>, Vec<PushEvent>, Vec<Verdict>) {
        let mut inbox = self.inbox.lock().expect("push inbox");
        let frames: Vec<MotionFrame> = inbox.frames.drain().map(|(_, f)| f).collect();
        let events: Vec<PushEvent> = inbox.events.drain(..).collect();
        let verdicts: Vec<Verdict> = inbox.verdicts.drain(..).collect();
        (frames, events, verdicts)
    }

    /// False once the socket closed or failed (the worker re-opens on demand).
    pub fn is_alive(&self) -> bool {
        self.alive.load(Ordering::SeqCst)
    }

    /// Closes the link and joins its thread.
    pub fn close(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn link_loop(
    mut ws: WebSocket<TcpStream>,
    rx: Receiver<String>,
    inbox: Arc<Mutex<Inbox>>,
    alive: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
) {
    let mut pending_flush = false;
    loop {
        if stop.load(Ordering::SeqCst) {
            let _ = ws.close(None);
            break;
        }
        match ws.read() {
            Ok(Message::Text(text)) => {
                if let Ok(msg) = serde_json::from_str::<PushMessage>(&text) {
                    let mut inbox = inbox.lock().expect("push inbox");
                    match msg {
                        PushMessage::Frame { frame } => {
                            let newer = inbox
                                .frames
                                .get(&frame.vessel_id)
                                .is_none_or(|f| frame.stamp >= f.stamp);
                            if newer {
                                inbox.frames.insert(frame.vessel_id.clone(), frame);
                            }
                        }
                        PushMessage::Event { event } => {
                            if inbox.events.len() >= EVENT_QUEUE {
                                inbox.events.pop_front();
                            }
                            inbox.events.push_back(event);
                        }
                        PushMessage::Verdict { verdict } => {
                            if inbox.verdicts.len() >= EVENT_QUEUE {
                                inbox.verdicts.pop_front();
                            }
                            inbox.verdicts.push_back(verdict);
                        }
                    }
                }
            }
            Ok(Message::Close(_)) => break,
            Ok(_) => {}
            Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {}
            Err(_) => break,
        }
        if pending_flush {
            match ws.flush() {
                Ok(()) => pending_flush = false,
                Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {}
                Err(_) => break,
            }
        }
        let mut dead = false;
        while !pending_flush {
            match rx.try_recv() {
                Ok(text) => match ws.send(Message::text(text)) {
                    Ok(()) => {}
                    Err(tungstenite::Error::Io(e)) if e.kind() == ErrorKind::WouldBlock => {
                        pending_flush = true;
                    }
                    Err(_) => {
                        dead = true;
                        break;
                    }
                },
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    dead = true;
                    break;
                }
            }
        }
        if dead {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    alive.store(false, Ordering::SeqCst);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn push_url_uses_the_configured_host_and_the_advertised_port() {
        assert_eq!(
            push_url("http://127.0.0.1:8790", 8791),
            "ws://127.0.0.1:8791/push"
        );
        assert_eq!(
            push_url("http://lanbox:8790/", 9000),
            "ws://lanbox:9000/push"
        );
        assert_eq!(push_url("http://10.0.0.5", 8791), "ws://10.0.0.5:8791/push");
    }
}
