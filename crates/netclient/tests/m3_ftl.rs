//! WI 1221 (multiplayer M3b) — the FTL seam over the real wire, file-level:
//! a vessel exports out of one in-process universe server as a JSON artifact,
//! rides a real file, and imports id-stable into a second server. The origin
//! keeps a causally-correct `Departed` marker; the ghost store despawns the
//! craft only once the observer's clock passes the departure.

use sounding_netclient::{GhostStore, NetClient, NetConfig, NetError};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerOptions};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, Fate, VesselExport, VesselRecord};
use sounding_sim::voxel::VoxelCraft;

fn config(url: &str, player: &str) -> NetConfig {
    NetConfig::new(url, "invite", player, "content-ftl")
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

/// The file-level FTL round trip between two live servers, plus the client's
/// causality: the departure marker despawns a ghost only forward of the stamp.
#[test]
fn ftl_export_rides_a_file_and_imports_id_stable() {
    let (handle_a, url_a) = server();
    let (handle_b, url_b) = server();
    let a = NetClient::new(&url_a);
    let b = NetClient::new(&url_b);

    // Alice holds a vessel on server A, far ahead on the universe axis.
    let alice = a.handshake(&config(&url_a, "alice")).expect("alice");
    a.anchor(&alice.session_token, 5000.0, 1.0).unwrap();
    let vessel = mint_vessel_id();
    a.publish(
        &alice.session_token,
        &record(&vessel, "Traveler", "alice", 1000.0),
    )
    .expect("publish");

    // Export: the artifact arrives over the wire...
    let artifact = a.export(&alice.session_token, &vessel).expect("export");
    assert_eq!(artifact.record.vessel_id, vessel);
    assert_eq!(artifact.content_identity, "content-ftl");
    assert!(artifact.departed_at >= 5000.0);

    // ...and rides a real file (the milestone's file-level clause).
    let path = std::env::temp_dir().join(format!("wi1221-ftl-{vessel}.json"));
    std::fs::write(&path, serde_json::to_string(&artifact).unwrap()).expect("write artifact");
    let carried: VesselExport =
        serde_json::from_str(&std::fs::read_to_string(&path).expect("read artifact"))
            .expect("parse artifact");
    let _ = std::fs::remove_file(&path);
    assert_eq!(carried, artifact);

    // The origin now shows a departure marker: terminal, unheld, re-fetched.
    let (records, _) = a.fetch_since(&alice.session_token, 0).expect("fetch A");
    let marker = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(marker.fate, Some(Fate::Departed));
    assert_eq!(marker.authority, None);
    let err = a.claim(&alice.session_token, &vessel).unwrap_err();
    match err {
        NetError::Server { status, .. } => assert_eq!(status, 409, "departed = terminal here"),
        other => panic!("expected tombstoned, got {other:?}"),
    }

    // Client-side causality: a behind-observer keeps the craft until its
    // clock passes the departure; then it despawns.
    let mut ghosts = GhostStore::default();
    ghosts.ingest(artifact.record.clone(), 1500.0); // the pre-departure state
    ghosts.ingest(marker.clone(), 1500.0); // the marker, still in this observer's future
    ghosts.advance(1500.0);
    assert_eq!(
        ghosts.visible(1500.0).len(),
        1,
        "behind: still materialized"
    );
    ghosts.advance(marker.stamp + 1.0);
    assert!(
        ghosts.visible(marker.stamp + 1.0).is_empty(),
        "past the departure: despawned"
    );

    // Server B: bob imports the carried artifact after syncing past its stamp.
    let bob = b.handshake(&config(&url_b, "bob")).expect("bob");
    b.anchor(&bob.session_token, 500.0, 1.0).unwrap();
    let err = b.import(&bob.session_token, &carried).unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("sync forward first"), "{message}");
        }
        other => panic!("expected the import guard, got {other:?}"),
    }
    let bob2 = b.handshake(&config(&url_b, "bob2")).expect("bob2");
    b.anchor(&bob2.session_token, 6000.0, 1.0).unwrap();
    b.import(&bob2.session_token, &carried).expect("import");
    let (records, _) = b.fetch_since(&bob2.session_token, 0).expect("fetch B");
    let arrived = records.iter().find(|r| r.vessel_id == vessel).unwrap();
    assert_eq!(arrived.name, "Traveler");
    assert_eq!(arrived.stamp, 1000.0, "the record's own stamp travels");
    assert_eq!(
        arrived.authority.as_deref(),
        Some(bob2.session_id.as_str()),
        "held by the importer"
    );
    assert_eq!(
        arrived.structure.vessel_id.as_deref(),
        Some(vessel.as_str()),
        "identity rides the subgraph"
    );
    // A duplicate import collides (the row is live in B).
    let err = b.import(&bob2.session_token, &carried).unwrap_err();
    match err {
        NetError::Server { status, message } => {
            assert_eq!(status, 409);
            assert!(message.contains("already exists"), "{message}");
        }
        other => panic!("expected the collision, got {other:?}"),
    }

    handle_a.shutdown();
    handle_b.shutdown();
}
