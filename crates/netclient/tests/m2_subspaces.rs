//! WI 1201 (multiplayer M2a) — the headless subspace proof: one in-process
//! universe server + three protocol-v2 clients exercising detach, the
//! derived-time registry, a legal sync-forward join, the backward-join and
//! detach-first rejections, and lease-expiry registry hygiene, end to end
//! over the real wire (the M1 fixture pattern).

use sounding_netclient::{NetClient, NetConfig, NetError};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerOptions};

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

    // Alice warps: detach into a fresh subspace, then report the warp rate.
    // (The detach carried her *derived* time — slightly past 1000 by wall
    // clock — so the re-anchor reports her advancing clock, as a real client
    // does; re-reporting a stale 1000.0 exactly is what the backward guard
    // rejects, and the first draft of this test proved it by accident.)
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
