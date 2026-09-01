//! WI 1222 (multiplayer M3c) — the M3 milestone proof: design §Milestones
//! "M3 — Hand-off. Authority as full protocol: claim/release/transfer, the
//! sync-forward-to-claim guard, and the server-to-server export/import of a
//! vessel record (the FTL seam proven with a file-level transfer even before
//! a second live server exists)."
//!
//! One fixture run asserts the milestone's clauses **by name** (the
//! `m2_subspaces_meet_on_rails` pattern): each clause is individually proven
//! in the 1220/1221 suites; this run is the single named walk.

use sounding_netclient::{NetClient, NetConfig, NetError, SyncCommand, SyncHandle, SyncStatus};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerOptions};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, Fate, VesselExport, VesselRecord};
use sounding_sim::voxel::VoxelCraft;
use std::time::{Duration, Instant};

fn config(url: &str, player: &str) -> NetConfig {
    NetConfig::new(url, "invite", player, "content-m3")
}

fn record(vessel_id: &str, name: &str, owner: &str, stamp: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(stamp, 0.0, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, name, position, VoxelCraft::new(1.0));
    structure.vessel_id = Some(vessel_id.to_string());
    VesselRecord::from_surface(vessel_id, name, owner, stamp, position, structure)
}

fn server() -> (sounding_server::ServerHandle, String) {
    let handle = start(ServerOptions {
        store: StoreConfig {
            invite_token: "invite".into(),
            content_identity: None,
            lease_ttl: 30.0,
        },
        ..Default::default()
    })
    .expect("server");
    let url = format!("http://{}", handle.addr);
    (handle, url)
}

/// The M3 milestone: authority as full protocol + the FTL seam, end to end.
#[test]
fn m3_handoff_authority_as_full_protocol() {
    let (handle_a, url_a) = server();
    let client = NetClient::new(&url_a);
    let alice = client.handshake(&config(&url_a, "alice")).expect("alice");
    let bob = client.handshake(&config(&url_a, "bob")).expect("bob");
    client.anchor(&alice.session_token, 1000.0, 1.0).unwrap();
    let vessel = mint_vessel_id();
    client
        .publish(
            &alice.session_token,
            &record(&vessel, "Milestone", "alice", 1000.0),
        )
        .expect("publish");

    // Clause 1 — hand-off is a release-then-claim two-step: the holder
    // releases at t_r; a claimant at-or-past t_r is granted and *writes*
    // (write authority actually moves — no one ever edits the vessel's past).
    client
        .release(&alice.session_token, &vessel)
        .expect("clause 1: release");

    // Clause 2 — the sync-forward-to-claim guard: a claimant behind the
    // record stamp is refused with the legible instruction; syncing forward
    // makes the same claim legal.
    client.anchor(&bob.session_token, 400.0, 1.0).unwrap();
    match client.claim(&bob.session_token, &vessel).unwrap_err() {
        NetError::Server { status, message } => {
            assert_eq!(status, 409, "clause 2: guard refuses");
            assert!(message.contains("sync forward first"), "{message}");
        }
        other => panic!("clause 2: expected the guard, got {other:?}"),
    }
    client.anchor(&bob.session_token, 1500.0, 1.0).unwrap();
    client
        .claim(&bob.session_token, &vessel)
        .expect("clause 2: claim after sync-forward");
    client
        .publish(
            &bob.session_token,
            &record(&vessel, "Milestone", "alice", 1500.0),
        )
        .expect("clause 1: the new holder writes");

    // Clause 3 — direct transfer is the release/claim pair executed
    // atomically server-side, the same guard applied to the named target.
    client.anchor(&alice.session_token, 1600.0, 1.0).unwrap();
    client
        .transfer(&bob.session_token, &vessel, &alice.session_id)
        .expect("clause 3: atomic transfer");
    let (records, _) = client.fetch_since(&alice.session_token, 0).expect("fetch");
    let held = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(
        held.authority.as_deref(),
        Some(alice.session_id.as_str()),
        "clause 3: the named target holds"
    );

    // Clause 4 — the FTL seam, file-level: export out of universe A (leaving
    // the causally-correct departure marker), ride a real file, import
    // id-stable into universe B.
    let artifact = client
        .export(&alice.session_token, &vessel)
        .expect("clause 4: export");
    let path = std::env::temp_dir().join(format!("wi1222-m3-{vessel}.json"));
    std::fs::write(&path, serde_json::to_string(&artifact).unwrap()).expect("write");
    let carried: VesselExport =
        serde_json::from_str(&std::fs::read_to_string(&path).expect("read")).expect("parse");
    let _ = std::fs::remove_file(&path);
    let (records, _) = client.fetch_since(&alice.session_token, 0).expect("fetch");
    let marker = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(
        marker.fate,
        Some(Fate::Departed),
        "clause 4: the origin keeps a departure marker"
    );

    let (handle_b, url_b) = server();
    let client_b = NetClient::new(&url_b);
    let carol = client_b.handshake(&config(&url_b, "carol")).expect("carol");
    client_b.anchor(&carol.session_token, 2000.0, 1.0).unwrap();
    client_b
        .import(&carol.session_token, &carried)
        .expect("clause 4: import");
    let (records, _) = client_b
        .fetch_since(&carol.session_token, 0)
        .expect("fetch B");
    let arrived = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(
        arrived.authority.as_deref(),
        Some(carol.session_id.as_str()),
        "clause 4: id-stable arrival, held by the importer"
    );

    handle_a.shutdown();
    handle_b.shutdown();
}

/// WI 1222 (harness finding): the R1 drift re-anchor. The server derives a
/// subspace's time as anchor + rate × wall — a client whose sim runs below
/// wall speed floats above its own clock. The worker re-reports the anchor at
/// true local time on the heartbeat cadence (the design's R1 wording), but
/// **only in a singleton subspace** — a shared time-stream is never dragged
/// to one member's slow clock.
#[test]
fn heartbeat_reanchors_singleton_to_local_time_but_never_a_shared_subspace() {
    let (handle, url) = server();
    let fast = |player: &str| {
        let mut c = config(&url, player);
        c.heartbeat_period = 0.1;
        c.fetch_period = 0.05;
        c
    };
    let wait = |what: &str, f: &dyn Fn() -> bool| {
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            if f() {
                return;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        panic!("timed out waiting for {what}");
    };

    // A "throttled" singleton: anchored at 1000, its real clock barely moves.
    let slow = SyncHandle::start(fast("slow"));
    wait("slow connected", &|| {
        matches!(
            slow.shared.lock().unwrap().status,
            SyncStatus::Connected { .. }
        )
    });
    slow.send(SyncCommand::Anchor {
        universe_time: 1000.0,
        rate: 1.0,
    });
    slow.shared.lock().unwrap().local_time = 1000.5;
    std::thread::sleep(Duration::from_secs(3));
    let derived = {
        let s = slow.shared.lock().unwrap();
        let own = s.subspace_id.clone().expect("subspace known");
        s.registry
            .as_ref()
            .and_then(|reg| reg.subspaces.iter().find(|sub| sub.id == own))
            .and_then(|sub| sub.universe_time)
            .expect("anchored")
    };
    assert!(
        derived < 1002.0,
        "drift bounded: derived {derived} tracks the true local clock (1000.5), \
         not anchor + wall (~1003+)"
    );

    // A shared subspace is never dragged to a slow member's clock: bob joins
    // ahead-of-him alice, reports a low local time, and the shared derived
    // time keeps wall-advancing from alice's anchor.
    let alice = SyncHandle::start(fast("alice2"));
    let bob = SyncHandle::start(fast("bob2"));
    for (name, w) in [("alice2", &alice), ("bob2", &bob)] {
        wait(name, &|| {
            matches!(
                w.shared.lock().unwrap().status,
                SyncStatus::Connected { .. }
            )
        });
    }
    alice.send(SyncCommand::Anchor {
        universe_time: 5000.0,
        rate: 1.0,
    });
    alice.shared.lock().unwrap().local_time = 5000.0;
    bob.send(SyncCommand::Anchor {
        universe_time: 4000.0,
        rate: 1.0,
    });
    wait("alice's subspace visible to bob", &|| {
        bob.shared
            .lock()
            .unwrap()
            .registry
            .as_ref()
            .is_some_and(|reg| {
                reg.subspaces
                    .iter()
                    .any(|sub| sub.universe_time.unwrap_or(0.0) >= 5000.0 && sub.members.len() == 1)
            })
    });
    let target = {
        let s = bob.shared.lock().unwrap();
        let reg = s.registry.as_ref().unwrap();
        reg.subspaces
            .iter()
            .find(|sub| sub.universe_time.unwrap_or(0.0) >= 5000.0)
            .unwrap()
            .id
            .clone()
    };
    bob.send(SyncCommand::Join {
        subspace_id: target.clone(),
    });
    wait("bob joined", &|| {
        bob.shared.lock().unwrap().subspace_id.as_deref() == Some(target.as_str())
    });
    // Bob's sim is "very slow": his local clock sits far behind the shared
    // stream. Heartbeats fire; the shared subspace must not re-anchor to it.
    bob.shared.lock().unwrap().local_time = 4100.0;
    std::thread::sleep(Duration::from_secs(1));
    let shared_time = {
        let s = bob.shared.lock().unwrap();
        s.registry
            .as_ref()
            .and_then(|reg| reg.subspaces.iter().find(|sub| sub.id == target))
            .and_then(|sub| sub.universe_time)
            .expect("shared subspace")
    };
    assert!(
        shared_time >= 5000.0,
        "a shared subspace is never dragged to a slow member's clock \
         (derived {shared_time})"
    );

    slow.shutdown();
    alice.shutdown();
    bob.shutdown();
    handle.shutdown();
}
