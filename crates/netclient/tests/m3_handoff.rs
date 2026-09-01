//! WI 1220 (multiplayer M3a) — the headless hand-off proof: one in-process
//! universe server, sessions exchanging a vessel's write authority through
//! release / guarded claim / atomic transfer, end to end over the real wire
//! (the M1/M2 fixture pattern). The story asserted here is the design's
//! §Craft Hand-off two-step: no one ever edits a vessel's past, and a
//! completed hand-off means the new holder *actually writes*.

use sounding_netclient::{NetClient, NetConfig, NetError, SyncCommand, SyncHandle, SyncStatus};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerOptions};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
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

/// The B5 story at the protocol level: release is real (the released vessel is
/// writable by *no one*), the claim guard demands sync-forward, a granted
/// claim moves write authority, and direct transfer is the same guard applied
/// to the target.
#[test]
fn handoff_release_claim_transfer_end_to_end() {
    let (handle, url) = server();
    let client = NetClient::new(&url);

    let alice = client.handshake(&config(&url, "alice")).expect("alice");
    let bob = client.handshake(&config(&url, "bob")).expect("bob");
    client.anchor(&alice.session_token, 1000.0, 1.0).unwrap();
    client.anchor(&bob.session_token, 500.0, 1.0).unwrap(); // behind

    // Alice publishes; the server stamps her as holder.
    let vessel = mint_vessel_id();
    client
        .publish(
            &alice.session_token,
            &record(&vessel, "Ranger", "alice", 1000.0),
        )
        .expect("publish");
    let (records, _) = client.fetch_since(&bob.session_token, 0).expect("fetch");
    let stored = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(stored.authority.as_deref(), Some(alice.session_id.as_str()));

    // Bob cannot claim a held vessel.
    let err = client.claim(&bob.session_token, &vessel).unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("already held"), "{message}");
        }
        other => panic!("expected already-held, got {other:?}"),
    }

    // Alice releases: the vessel stands unheld, and even *she* cannot write it.
    client
        .release(&alice.session_token, &vessel)
        .expect("release");
    let (records, _) = client.fetch_since(&bob.session_token, 0).expect("fetch");
    let stored = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(stored.authority, None, "released ⇒ unheld");
    let err = client
        .publish(
            &alice.session_token,
            &record(&vessel, "Ranger", "alice", 1001.0),
        )
        .unwrap_err();
    match err {
        NetError::Server { status, .. } => assert_eq!(status, 403, "release is real"),
        other => panic!("expected not-authority, got {other:?}"),
    }

    // Bob, behind the record stamp, is refused by the causality guard —
    // legibly, with the sync-forward instruction.
    let err = client.claim(&bob.session_token, &vessel).unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("sync forward first"), "{message}");
        }
        other => panic!("expected the claim guard, got {other:?}"),
    }

    // Bob syncs forward (his own subspace, forward-only) and the claim is
    // granted; his publish proves write authority actually moved.
    client.anchor(&bob.session_token, 1200.0, 1.0).unwrap();
    client.claim(&bob.session_token, &vessel).expect("claim");
    client
        .publish(
            &bob.session_token,
            &record(&vessel, "Ranger", "alice", 1200.0),
        )
        .expect("the new holder writes");
    let (records, _) = client.fetch_since(&alice.session_token, 0).expect("fetch");
    let stored = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(stored.authority.as_deref(), Some(bob.session_id.as_str()));

    // Transfer to a dead session is refused by name.
    let err = client
        .transfer(&bob.session_token, &vessel, "no-such-session")
        .unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 404);
            assert!(message.contains("not a live session"), "{message}");
        }
        other => panic!("expected unknown-target, got {other:?}"),
    }

    // Transfer to Alice while she trails the 1200 stamp: the same causality
    // guard, applied to the *target's* derived time.
    let err = client
        .transfer(&bob.session_token, &vessel, &alice.session_id)
        .unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("sync forward first"), "{message}");
        }
        other => panic!("expected the transfer guard, got {other:?}"),
    }

    // Alice syncs forward; the atomic transfer hands the vessel back, and the
    // returning holder writes again.
    client.anchor(&alice.session_token, 1300.0, 1.0).unwrap();
    client
        .transfer(&bob.session_token, &vessel, &alice.session_id)
        .expect("transfer");
    client
        .publish(
            &alice.session_token,
            &record(&vessel, "Ranger", "alice", 1300.0),
        )
        .expect("the transferee writes");

    handle.shutdown();
}

/// The B2 worker surface: each lock op's outcome — success text or the
/// server's legible rejection — arrives through the single-consumer
/// `lock_result` slot.
#[test]
fn worker_lock_ops_report_outcomes() {
    let (handle, url) = server();

    let fast = |player: &str| {
        let mut c = config(&url, player);
        c.fetch_period = 0.05;
        c
    };
    let alice = SyncHandle::start(fast("alice"));
    let bob = SyncHandle::start(fast("bob"));
    // Bob's materialization clock sits past the stamp so Alice's record lands
    // *shown* (not pending) — the wait below reads `visible`.
    bob.shared.lock().unwrap().local_time = 3000.0;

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

    // Both live; Bob anchored *ahead* of the stamp so his claim is guard-legal.
    wait("alice connected", &|| {
        matches!(
            alice.shared.lock().unwrap().status,
            SyncStatus::Connected { .. }
        )
    });
    wait("bob connected", &|| {
        matches!(
            bob.shared.lock().unwrap().status,
            SyncStatus::Connected { .. }
        )
    });
    let alice_session = match &alice.shared.lock().unwrap().status {
        SyncStatus::Connected { session_id } => session_id.clone(),
        _ => unreachable!(),
    };
    alice.send(SyncCommand::Anchor {
        universe_time: 1000.0,
        rate: 1.0,
    });
    bob.send(SyncCommand::Anchor {
        universe_time: 2000.0,
        rate: 1.0,
    });
    let vessel = mint_vessel_id();
    alice.send(SyncCommand::Publish(Box::new(record(
        &vessel, "Ranger", "alice", 1000.0,
    ))));

    let take_lock_result = |h: &SyncHandle| h.shared.lock().unwrap().lock_result.take();
    let outcome = |h: &SyncHandle, what: &str, cmd: SyncCommand| {
        h.send(cmd);
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Some(result) = take_lock_result(h) {
                return result;
            }
            if Instant::now() >= deadline {
                panic!("timed out waiting for {what}");
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    };

    // Claim of a held vessel: the server's legible rejection through the slot.
    wait("record on server", &|| {
        bob.shared.lock().unwrap().ghosts.visible(3000.0).len() == 1
    });
    let err = outcome(
        &bob,
        "guarded claim",
        SyncCommand::Claim {
            vessel_id: vessel.clone(),
        },
    )
    .unwrap_err();
    assert!(err.contains("already held"), "{err}");

    // Release (holder) → claim (ahead session) → transfer back: three Ok
    // completions, each naming the vessel.
    let done = outcome(
        &alice,
        "release",
        SyncCommand::Release {
            vessel_id: vessel.clone(),
        },
    )
    .expect("release ok");
    assert!(done.contains("released") && done.contains(&vessel));
    let done = outcome(
        &bob,
        "claim",
        SyncCommand::Claim {
            vessel_id: vessel.clone(),
        },
    )
    .expect("claim ok");
    assert!(done.contains("claimed") && done.contains(&vessel));
    let done = outcome(
        &bob,
        "transfer",
        SyncCommand::Transfer {
            vessel_id: vessel.clone(),
            to_session: alice_session.clone(),
        },
    )
    .expect("transfer ok");
    assert!(done.contains("transferred") && done.contains(&alice_session));

    // Bob no longer holds it: his release is refused with the server's text.
    let err = outcome(
        &bob,
        "foreign release",
        SyncCommand::Release {
            vessel_id: vessel.clone(),
        },
    )
    .unwrap_err();
    assert!(err.contains("does not hold"), "{err}");

    alice.shutdown();
    bob.shutdown();
    handle.shutdown();
}
