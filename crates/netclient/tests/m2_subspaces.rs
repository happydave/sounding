//! WI 1201 (multiplayer M2a) — the headless subspace proof: one in-process
//! universe server + three protocol-v2 clients exercising detach, the
//! derived-time registry, a legal sync-forward join, the backward-join and
//! detach-first rejections, and lease-expiry registry hygiene, end to end
//! over the real wire (the M1 fixture pattern).

use sounding_netclient::{NetClient, NetConfig, NetError, SyncCommand, SyncHandle};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerOptions};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
use sounding_sim::voxel::VoxelCraft;
use std::time::{Duration, Instant};

fn config(url: &str, player: &str) -> NetConfig {
    NetConfig::new(url, "invite", player, "content-m2")
}

#[test]
fn subspaces_meet_on_rails_server_side() {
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
    let client = NetClient::new(&url);

    // Three sessions: Alice, Bob, and the resident-participant-shaped Carol.
    let alice = client.handshake(&config(&url, "alice")).expect("alice");
    let bob = client.handshake(&config(&url, "bob")).expect("bob");
    let carol = client.handshake(&config(&url, "carol")).expect("carol");

    // Everyone anchors; three singleton subspaces exist.
    client.anchor(&alice.session_token, 1000.0, 1.0).unwrap();
    client.anchor(&bob.session_token, 1000.0, 1.0).unwrap();
    client.anchor(&carol.session_token, 900.0, 1.0).unwrap();
    let reg = client.registry(&alice.session_token).expect("registry");
    assert_eq!(reg.subspaces.len(), 3);
    assert_eq!(reg.sessions.len(), 3);

    // Alice warps: detach into a fresh (unanchored — the WI 1202 revision)
    // subspace, then declare the new time-stream with the warp-rate anchor.
    let warped = client.detach(&alice.session_token).expect("detach");
    client.anchor(&alice.session_token, 1001.0, 100.0).unwrap();
    let reg = client.registry(&bob.session_token).expect("registry");
    let alice_row = reg
        .sessions
        .iter()
        .find(|s| s.player == "alice")
        .expect("alice listed");
    assert_eq!(alice_row.subspace_id, warped);
    assert_eq!(alice_row.rate, Some(100.0));

    // Bob joins Alice's (ahead-or-equal) subspace: membership moves, his
    // emptied singleton drops, and the join reports the time to catch up to.
    let join = client
        .join(&bob.session_token, &warped)
        .expect("forward join");
    assert_eq!(join.subspace_id, warped);
    assert!(join.universe_time >= 1000.0);
    assert_eq!(join.rate, 100.0);
    let reg = client.registry(&bob.session_token).expect("registry");
    assert_eq!(reg.subspaces.len(), 2, "bob's singleton dropped");
    let shared = reg
        .subspaces
        .iter()
        .find(|s| s.id == warped)
        .expect("shared subspace");
    assert_eq!(shared.members.len(), 2);
    let players: Vec<&str> = shared.members.iter().map(|m| m.player.as_str()).collect();
    assert!(players.contains(&"alice") && players.contains(&"bob"));

    // Carol (900 < the warped subspace's time) cannot be joined *by* someone
    // ahead: Alice's join to Carol's subspace is the backward case — typed 409.
    let carol_sub = reg
        .sessions
        .iter()
        .find(|s| s.player == "carol")
        .expect("carol listed")
        .subspace_id
        .clone();
    let err = client.join(&alice.session_token, &carol_sub).unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("sync-forward"), "{message}");
        }
        other => panic!("expected a server rejection, got {other:?}"),
    }

    // Inside the now-shared subspace, a rate change without detach is refused.
    let err = client
        .anchor(&bob.session_token, 12_000.0, 1.0)
        .unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("detach first"), "{message}");
        }
        other => panic!("expected detach-first, got {other:?}"),
    }

    // Carol syncs forward instead: joining the shared subspace from behind is
    // exactly the legal direction.
    let join = client
        .join(&carol.session_token, &warped)
        .expect("carol joins");
    assert_eq!(join.rate, 100.0);
    let reg = client.registry(&carol.session_token).expect("registry");
    assert_eq!(reg.subspaces.len(), 1, "one shared subspace remains");
    assert_eq!(reg.subspaces[0].members.len(), 3);

    handle.shutdown();
}

/// WI 1202 B1: the sync worker tracks its subspace — the registry lands on
/// the fetch cadence, `Detach` moves our id, and a `NewSession` resets both
/// until the fresh session's first fetch.
#[test]
fn worker_tracks_subspace_and_registry() {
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
    let mut config = config(&url, "wanda");
    config.fetch_period = 0.05;
    let worker = SyncHandle::start(config);
    worker.send(SyncCommand::Anchor {
        universe_time: 10.0,
        rate: 1.0,
    });

    let wait_subspace = |worker: &SyncHandle, not: Option<&str>| -> String {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            {
                let s = worker.shared.lock().expect("shared");
                if let Some(id) = &s.subspace_id {
                    if not != Some(id.as_str()) {
                        return id.clone();
                    }
                }
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for subspace id"
            );
            std::thread::sleep(Duration::from_millis(20));
        }
    };

    // The registry (and our singleton's id) lands on the fetch cadence.
    let first = wait_subspace(&worker, None);
    {
        let s = worker.shared.lock().expect("shared");
        let reg = s.registry.as_ref().expect("registry snapshot");
        assert!(reg.subspaces.iter().any(|sub| sub.id == first));
        assert!(reg
            .sessions
            .iter()
            .any(|row| row.player == "wanda" && row.subspace_id == first));
    }

    // Detach (the warp path): a fresh id, promptly visible.
    worker.send(SyncCommand::Detach);
    let second = wait_subspace(&worker, Some(first.as_str()));
    assert_ne!(second, first);

    // A new attempt resets, then recovers a (fresh) singleton id.
    worker.send(SyncCommand::NewSession);
    worker.send(SyncCommand::Anchor {
        universe_time: 20.0,
        rate: 1.0,
    });
    let third = wait_subspace(&worker, Some(second.as_str()));
    assert_ne!(third, second);

    worker.shutdown();
    handle.shutdown();
}

/// WI 1202 B4: the M1 shown+pending ghost rule under M2 conditions — peers in
/// different subspaces at different rates, detach mid-run, no blink-out, and
/// promotion exactly at the stamp. The ghost store is untouched by M2b; this
/// proves the *wiring* end to end over the real wire.
#[test]
fn ghosts_survive_cross_subspace_rates() {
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

    let fast_config = |player: &str| {
        let mut c = config(&url, player);
        c.fetch_period = 0.05;
        c
    };
    let record = |vessel_id: &str, name: &str, owner: &str, stamp: f64| {
        let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(stamp, 0.0, 0.0));
        let mut structure = CraftSubgraph::new(vessel_id, name, position, VoxelCraft::new(1.0));
        structure.vessel_id = Some(vessel_id.to_string());
        VesselRecord::from_surface(vessel_id, name, owner, stamp, position, structure)
    };

    // Alice publishes from t=1000; Bob observes from t=100 (behind).
    let alice = SyncHandle::start(fast_config("alice"));
    let bob = SyncHandle::start(fast_config("bob"));
    let vessel = mint_vessel_id();
    bob.shared.lock().unwrap().local_time = 100.0;
    alice.send(SyncCommand::Anchor {
        universe_time: 1000.0,
        rate: 1.0,
    });
    bob.send(SyncCommand::Anchor {
        universe_time: 100.0,
        rate: 1.0,
    });
    alice.send(SyncCommand::Publish(Box::new(record(
        &vessel, "Ranger", "alice", 1000.0,
    ))));

    let wait = |what: &str, f: &dyn Fn() -> bool| {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !f() {
            assert!(Instant::now() < deadline, "timed out: {what}");
            std::thread::sleep(Duration::from_millis(20));
        }
    };

    // Bob (behind the stamp) holds it pending — the future does not exist yet.
    wait("bob tracks the vessel", &|| {
        !bob.shared.lock().unwrap().ghosts.is_empty()
    });
    {
        let mut s = bob.shared.lock().unwrap();
        s.ghosts.advance(100.0);
        assert!(
            s.ghosts.visible(100.0).is_empty(),
            "a future record is invisible to a past observer"
        );
    }

    // Bob syncs forward past the stamp: the ghost appears at exactly t≥stamp.
    {
        let mut s = bob.shared.lock().unwrap();
        s.local_time = 1000.0;
        s.ghosts.advance(1000.0);
        let vis = s.ghosts.visible(1000.0);
        assert_eq!(vis.len(), 1);
        assert_eq!(vis[0].record.stamp, 1000.0);
        assert_eq!(
            vis[0].record.subspace.as_deref(),
            alice.shared.lock().unwrap().subspace_id.as_deref(),
            "the record carries the publisher's subspace (WI 1202 stamping)"
        );
    }

    // Alice warps: detach + rate 100 + an update from Bob's future.
    alice.send(SyncCommand::Detach);
    alice.send(SyncCommand::Anchor {
        universe_time: 1001.0,
        rate: 100.0,
    });
    alice.send(SyncCommand::Publish(Box::new(record(
        &vessel, "Ranger", "alice", 2000.0,
    ))));

    // Bob at 1500: no blink-out — the old state stays shown, the update pends.
    wait("the future update lands pending", &|| {
        let mut s = bob.shared.lock().unwrap();
        s.local_time = 1500.0;
        s.ghosts.advance(1500.0);
        let vis = s.ghosts.visible(1500.0);
        vis.len() == 1 && vis[0].record.stamp == 1000.0
    });

    // Bob reaches the update's stamp: promotion, and the fresh subspace id.
    {
        let mut s = bob.shared.lock().unwrap();
        s.local_time = 2000.0;
        s.ghosts.advance(2000.0);
    }
    wait("promotion at the stamp", &|| {
        let mut s = bob.shared.lock().unwrap();
        s.ghosts.advance(2000.0);
        let vis = s.ghosts.visible(2000.0);
        vis.len() == 1 && vis[0].record.stamp == 2000.0
    });
    // The registry picture: two distinct subspaces, each worker knowing its own.
    wait("registry shows both subspaces", &|| {
        let a = alice.shared.lock().unwrap();
        let b = bob.shared.lock().unwrap();
        match (&a.registry, &a.subspace_id, &b.subspace_id) {
            (Some(reg), Some(a_id), Some(b_id)) => {
                a_id != b_id
                    && reg.subspaces.iter().any(|s| &s.id == a_id)
                    && reg.subspaces.iter().any(|s| &s.id == b_id)
            }
            _ => false,
        }
    });

    alice.shutdown();
    bob.shutdown();
    handle.shutdown();
}
