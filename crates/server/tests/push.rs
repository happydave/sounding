//! WI 1331 (M4a, plan B4): the push hub over real sockets — token-authenticated
//! WebSocket upgrades, membership events on formation/dissolve, a frame relayed
//! to the engagement's other members + adjudicator, a bad token rejected at the
//! door, and the `/status` push counters.

use sounding_server::store::PROTOCOL_VERSION;
use sounding_server::{start, ServerOptions};
use sounding_sim::engagement::{MotionFrame, PushMessage};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
use sounding_sim::voxel::VoxelCraft;
use std::net::TcpStream;
use std::time::{Duration, Instant};
use tungstenite::handshake::client::generate_key;
use tungstenite::http::Request;
use tungstenite::{Message, WebSocket};

struct Api {
    base: String,
}

impl Api {
    fn post(
        &self,
        path: &str,
        token: Option<&str>,
        body: serde_json::Value,
    ) -> (u16, serde_json::Value) {
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .http_status_as_error(false)
            .build()
            .into();
        let mut req = agent.post(format!("{}{path}", self.base));
        if let Some(t) = token {
            req = req.header("x-session-token", t);
        }
        let mut resp = req.send(body.to_string()).expect("http");
        let status = resp.status().as_u16();
        let text = resp.body_mut().read_to_string().expect("body");
        (
            status,
            serde_json::from_str(&text).unwrap_or(serde_json::Value::Null),
        )
    }

    fn get(&self, path: &str, token: &str) -> serde_json::Value {
        let text = ureq::get(format!("{}{path}", self.base))
            .header("x-session-token", token)
            .call()
            .expect("http")
            .into_body()
            .read_to_string()
            .expect("body");
        serde_json::from_str(&text).expect("json")
    }

    /// Handshake → (session id, token, push port).
    fn session(&self, player: &str, content: &str) -> (String, String, u16) {
        let (status, hs) = self.post(
            "/handshake",
            None,
            serde_json::json!({
                "protocol_version": PROTOCOL_VERSION,
                "invite_token": "invite",
                "player": player,
                "content_identity": content,
            }),
        );
        assert_eq!(status, 200, "{hs}");
        (
            hs["session_id"].as_str().unwrap().to_string(),
            hs["session_token"].as_str().unwrap().to_string(),
            hs["push_port"].as_u64().expect("push_port advertised") as u16,
        )
    }
}

fn ws_connect(port: u16, token: &str) -> Result<WebSocket<TcpStream>, String> {
    let stream = TcpStream::connect(("127.0.0.1", port)).map_err(|e| e.to_string())?;
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    let request = Request::builder()
        .uri(format!("ws://127.0.0.1:{port}/push"))
        .header("Host", format!("127.0.0.1:{port}"))
        .header("Connection", "Upgrade")
        .header("Upgrade", "websocket")
        .header("Sec-WebSocket-Version", "13")
        .header("Sec-WebSocket-Key", generate_key())
        .header("x-session-token", token)
        .body(())
        .unwrap();
    tungstenite::client(request, stream)
        .map(|(ws, _)| ws)
        .map_err(|e| e.to_string())
}

/// Reads until a message of the wanted shape arrives (events by name, or any
/// frame), skipping others; panics after the deadline.
fn wait_message(ws: &mut WebSocket<TcpStream>, want_event: Option<&str>) -> PushMessage {
    let deadline = Instant::now() + Duration::from_secs(8);
    while Instant::now() < deadline {
        match ws.read() {
            Ok(Message::Text(text)) => {
                let msg: PushMessage = serde_json::from_str(&text).expect("push message");
                match (&msg, want_event) {
                    (PushMessage::Event { event }, Some(name)) if event.name == name => return msg,
                    (PushMessage::Frame { .. }, None) => return msg,
                    _ => continue,
                }
            }
            Ok(_) => continue,
            Err(tungstenite::Error::Io(e))
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                continue
            }
            Err(e) => panic!("socket error while waiting: {e}"),
        }
    }
    panic!("timed out waiting for {want_event:?}");
}

fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(x, 6.0e6, 0.0));
    let mut r = VesselRecord::from_surface(
        vessel_id,
        "Craft",
        owner,
        stamp,
        position,
        CraftSubgraph::new(vessel_id, "Craft", position, VoxelCraft::new(1.0)),
    );
    r.live = true;
    r
}

#[test]
fn push_hub_authenticates_relays_frames_and_delivers_membership_events() {
    let handle = start(ServerOptions {
        push_addr: Some("127.0.0.1:0".into()),
        store: sounding_server::store::StoreConfig {
            invite_token: "invite".into(),
            ..Default::default()
        },
        ..Default::default()
    })
    .expect("server");
    let api = Api {
        base: format!("http://{}", handle.addr),
    };
    let (alice_id, alice, port) = api.session("alice", "content-a");
    let (_bob_id, bob, _) = api.session("bob", "content-a");
    let (judge_id, judge, _) = api.session("judge", "*");
    assert_eq!(Some(port), handle.push_addr.map(|a| a.port()));

    // A bad token is rejected at the upgrade (an HTTP 401, no socket).
    let err = ws_connect(port, "not-a-token").expect_err("bad token rejected");
    assert!(err.contains("401"), "{err}");

    // One rate-1 subspace: alice anchors; bob + the adjudicator join forward.
    api.post(
        "/anchor",
        Some(&alice),
        serde_json::json!({"universe_time": 1000.0, "rate": 1.0}),
    );
    api.post(
        "/anchor",
        Some(&bob),
        serde_json::json!({"universe_time": 900.0, "rate": 1.0}),
    );
    api.post(
        "/anchor",
        Some(&judge),
        serde_json::json!({"universe_time": 800.0, "rate": 1.0}),
    );
    let registry = api.get("/registry", &alice);
    let alice_sub = registry["sessions"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["id"] == alice_id.as_str())
        .unwrap()["subspace_id"]
        .as_str()
        .unwrap()
        .to_string();
    for t in [&bob, &judge] {
        let (status, body) = api.post(
            "/subspace",
            Some(t),
            serde_json::json!({"op": "join", "subspace_id": alice_sub}),
        );
        assert_eq!(status, 200, "{body}");
    }
    let (status, _) = api.post(
        "/engagement",
        Some(&judge),
        serde_json::json!({"op": "adjudicate"}),
    );
    assert_eq!(status, 200);
    let registry = api.get("/registry", &alice);
    let judge_row = registry["sessions"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["id"] == judge_id.as_str())
        .unwrap();
    assert_eq!(
        judge_row["adjudicator"], true,
        "registry shows the adjudicator"
    );

    // Live records for both holders.
    let va = mint_vessel_id();
    let vb = mint_vessel_id();
    let (status, body) = api.post(
        "/records",
        Some(&alice),
        serde_json::to_value(live_record(&va, "alice", 1000.0, 0.0)).unwrap(),
    );
    assert_eq!(status, 200, "{body}");
    api.post(
        "/records",
        Some(&bob),
        serde_json::to_value(live_record(&vb, "bob", 1000.0, 100.0)).unwrap(),
    );

    // Sockets open before candidacy (formation events need somewhere to land).
    let mut ws_alice = ws_connect(port, &alice).expect("alice socket");
    let mut ws_bob = ws_connect(port, &bob).expect("bob socket");
    let mut ws_judge = ws_connect(port, &judge).expect("judge socket");
    let deadline = Instant::now() + Duration::from_secs(3);
    while api.get("/status", &alice)["push"]["connections"] != 3 {
        assert!(
            Instant::now() < deadline,
            "three push connections registered"
        );
        std::thread::sleep(Duration::from_millis(20));
    }

    // Mutual candidacy ⇒ formed, delivered to both members + the adjudicator.
    api.post(
        "/engagement",
        Some(&alice),
        serde_json::json!({"op": "candidate", "vessel_id": va, "near": [vb]}),
    );
    let (status, body) = api.post(
        "/engagement",
        Some(&bob),
        serde_json::json!({"op": "candidate", "vessel_id": vb, "near": [va]}),
    );
    assert_eq!(status, 200, "{body}");
    for ws in [&mut ws_alice, &mut ws_bob, &mut ws_judge] {
        match wait_message(ws, Some("formed")) {
            PushMessage::Event { event } => {
                let e = event.engagement.expect("engagement carried");
                assert_eq!(e.members.len(), 2);
                assert_eq!(e.adjudicator, judge_id);
            }
            other => panic!("expected formed, got {other:?}"),
        }
    }
    let q = api.get("/engagement", &alice);
    assert!(q["engagement"].is_object() && q["refusal"].is_null(), "{q}");

    // Alice's frame reaches bob and the adjudicator, verbatim.
    let frame = MotionFrame {
        vessel_id: va.clone(),
        stamp: 1001.0,
        frame: FrameId::CENTRAL_BODY,
        position: [1.0, 6.0e6, 2.0],
        velocity: [3.0, 0.0, 0.0],
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0, 0.1, 0.0],
        controlled: true,
    };
    ws_alice
        .send(Message::text(
            serde_json::to_string(&PushMessage::Frame {
                frame: frame.clone(),
            })
            .unwrap(),
        ))
        .expect("send frame");
    for ws in [&mut ws_bob, &mut ws_judge] {
        match wait_message(ws, None) {
            PushMessage::Frame { frame: got } => assert_eq!(got, frame),
            other => panic!("expected a frame, got {other:?}"),
        }
    }
    // Bob cannot speak for alice's vessel: dropped + counted, socket stays up.
    let forged = MotionFrame {
        stamp: 1002.0,
        ..frame.clone()
    };
    ws_bob
        .send(Message::text(
            serde_json::to_string(&PushMessage::Frame { frame: forged }).unwrap(),
        ))
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let st = api.get("/status", &alice);
        if st["push"]["dropped_not_engaged"] == 1 {
            assert_eq!(st["push"]["frames_relayed"], 1);
            assert_eq!(st["engagements"], 1);
            break;
        }
        assert!(Instant::now() < deadline, "forged frame counted: {st}");
        std::thread::sleep(Duration::from_millis(20));
    }

    // The adjudicator dissolves; members hear it with the reason.
    let (status, _) = api.post(
        "/engagement",
        Some(&judge),
        serde_json::json!({"op": "dissolve", "reason": "test dissolve"}),
    );
    assert_eq!(status, 200);
    for ws in [&mut ws_alice, &mut ws_bob] {
        match wait_message(ws, Some("dissolved")) {
            PushMessage::Event { event } => {
                assert_eq!(event.reason.as_deref(), Some("test dissolve"));
            }
            other => panic!("expected dissolved, got {other:?}"),
        }
    }
    assert_eq!(api.get("/status", &alice)["engagements"], 0);

    let _ = ws_alice.close(None);
    let _ = ws_bob.close(None);
    let _ = ws_judge.close(None);
    handle.shutdown();
}

#[test]
fn a_rails_only_server_advertises_no_push_port_and_a_v3_client_is_accepted() {
    let handle = start(ServerOptions {
        store: sounding_server::store::StoreConfig {
            invite_token: "invite".into(),
            ..Default::default()
        },
        ..Default::default()
    })
    .expect("server");
    let api = Api {
        base: format!("http://{}", handle.addr),
    };
    assert!(handle.push_addr.is_none());
    let (status, hs) = api.post(
        "/handshake",
        None,
        serde_json::json!({
            "protocol_version": 3,
            "invite_token": "invite",
            "player": "old",
            "content_identity": "content-a",
        }),
    );
    assert_eq!(status, 200, "{hs}");
    assert_eq!(hs["protocol_version"], PROTOCOL_VERSION);
    assert!(
        hs["push_port"].is_null(),
        "no push listener ⇒ no port: {hs}"
    );
    let token = hs["session_token"].as_str().unwrap();
    // The wildcard never pins: a later real identity still pins the store.
    let (status, _) = api.post(
        "/handshake",
        None,
        serde_json::json!({
            "protocol_version": PROTOCOL_VERSION,
            "invite_token": "invite",
            "player": "judge",
            "content_identity": "*",
        }),
    );
    assert_eq!(status, 200);
    assert_eq!(api.get("/status", token)["content_identity"], "content-a");
    handle.shutdown();
}
