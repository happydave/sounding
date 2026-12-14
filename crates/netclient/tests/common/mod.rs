//! Fixtures shared by the netclient integration suites: an in-process universe
//! server, client configs, vessel records, and the M4 engagement pair.
//!
//! Every suite compiles its own copy of this module and uses part of it.
#![allow(dead_code)]

use sounding_netclient::participant::{AdjudicatorConfig, ParticipantHandle};
use sounding_netclient::{NetConfig, SyncCommand, SyncHandle, SyncStatus, WILDCARD_CONTENT};
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerHandle, ServerOptions};
use sounding_sim::engagement::MotionFrame;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
use sounding_sim::voxel::{Material, Voxel, VoxelCraft};
use std::time::{Duration, Instant};

/// The altitude the M4 suites hold their craft at.
pub const Y: f64 = 6.0e6;

/// The fixture store: invite token `invite`, any content identity.
pub fn store(lease_ttl: f64) -> StoreConfig {
    StoreConfig {
        invite_token: "invite".into(),
        content_identity: None,
        lease_ttl,
    }
}

/// Starts a server on an ephemeral port and returns it with its base URL.
pub fn serve(options: ServerOptions) -> (ServerHandle, String) {
    let handle = start(options).expect("server");
    let url = format!("http://{}", handle.addr);
    (handle, url)
}

/// A rails-only server with a 30 s lease.
pub fn server() -> (ServerHandle, String) {
    serve(ServerOptions {
        store: store(30.0),
        ..Default::default()
    })
}

pub fn config(url: &str, player: &str, content: &str) -> NetConfig {
    NetConfig::new(url, "invite", player, content)
}

/// A client that heartbeats every 0.1 s and fetches every 0.05 s.
pub fn fast(url: &str, player: &str, content: &str) -> NetConfig {
    let mut c = config(url, player, content);
    c.heartbeat_period = 0.1;
    c.fetch_period = 0.05;
    c
}

pub fn wait(what: &str, secs: u64, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(secs);
    while !f() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

pub fn connected(h: &SyncHandle) -> bool {
    matches!(
        h.shared.lock().unwrap().status,
        SyncStatus::Connected { .. }
    )
}

/// The worker's own subspace id, once its latest registry snapshot lists that
/// subspace with a derived time, which the server gives only to an anchored
/// subspace. The id alone can show a tick before the worker sends a queued
/// anchor, and the server refuses a join to an unanchored subspace.
pub fn anchored_subspace_now(h: &SyncHandle) -> Option<String> {
    let s = h.shared.lock().unwrap();
    let id = s.subspace_id.as_ref()?;
    s.registry
        .as_ref()?
        .subspaces
        .iter()
        .any(|sub| &sub.id == id && sub.universe_time.is_some())
        .then(|| id.clone())
}

/// Waits up to `secs` for [`anchored_subspace_now`] and returns the id.
pub fn anchored_subspace(h: &SyncHandle, secs: u64) -> String {
    let mut id = None;
    wait("an anchored subspace", secs, || {
        id = anchored_subspace_now(h);
        id.is_some()
    });
    id.expect("the wait returned")
}

/// A one-cell aluminium craft (the adjudicator's judge needs geometry and mass).
pub fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c
}

/// A surface record at `x = stamp` with an empty craft, its vessel id threaded
/// into the subgraph.
pub fn record(vessel_id: &str, name: &str, owner: &str, stamp: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(stamp, 0.0, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, name, position, VoxelCraft::new(1.0));
    structure.vessel_id = Some(vessel_id.to_string());
    VesselRecord::from_surface(vessel_id, name, owner, stamp, position, structure)
}

/// A live surface record at `(x, Y, 0)` carrying `craft`.
pub fn live_record(
    vessel_id: &str,
    owner: &str,
    stamp: f64,
    x: f64,
    craft: VoxelCraft,
) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(x, Y, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, "Craft", position, craft);
    structure.vessel_id = Some(vessel_id.to_string());
    let mut r = VesselRecord::from_surface(vessel_id, "Craft", owner, stamp, position, structure);
    r.live = true;
    r
}

pub fn motion_frame(
    vessel_id: &str,
    stamp: f64,
    position: [f64; 3],
    velocity: [f64; 3],
) -> MotionFrame {
    MotionFrame {
        vessel_id: vessel_id.into(),
        stamp,
        frame: FrameId::CENTRAL_BODY,
        position,
        velocity,
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        controlled: true,
    }
}

/// A frame on the line `y = Y`, moving along x.
pub fn frame(vessel_id: &str, stamp: f64, x: f64, vx: f64) -> MotionFrame {
    motion_frame(vessel_id, stamp, [x, Y, 0.0], [vx, 0.0, 0.0])
}

/// Two anchored, rate-1 clients sharing one subspace (bob joined alice
/// forward), each holding a live record.
pub struct Pair {
    pub alice: SyncHandle,
    pub bob: SyncHandle,
    pub va: String,
    pub vb: String,
    pub subspace: String,
    /// Bob's local time at the join (his clock = this + elapsed).
    pub bob_base: f64,
    pub t0: Instant,
}

/// Starts the pair under `content`, alice's craft at x = 0 and bob's at
/// x = `bob_x`, both built by `craft`.
pub fn pair(url: &str, content: &str, bob_x: f64, craft: fn() -> VoxelCraft) -> Pair {
    let alice = SyncHandle::start(fast(url, "alice", content));
    let bob = SyncHandle::start(fast(url, "bob", content));
    wait("alice connected", 5, || connected(&alice));
    wait("bob connected", 5, || connected(&bob));
    let t0 = Instant::now();
    alice.send(SyncCommand::Anchor {
        universe_time: 1000.0,
        rate: 1.0,
    });
    alice.shared.lock().unwrap().local_time = 1000.0;
    bob.send(SyncCommand::Anchor {
        universe_time: 500.0,
        rate: 1.0,
    });
    bob.shared.lock().unwrap().local_time = 500.0;
    // Bob finds alice's subspace (derived ≥ 1000, one member) and joins forward.
    wait("alice's subspace visible", 5, || {
        bob.shared
            .lock()
            .unwrap()
            .registry
            .as_ref()
            .is_some_and(|reg| {
                reg.subspaces
                    .iter()
                    .any(|s| s.universe_time.unwrap_or(0.0) >= 1000.0 && s.members.len() == 1)
            })
    });
    let subspace = {
        let s = bob.shared.lock().unwrap();
        s.registry
            .as_ref()
            .unwrap()
            .subspaces
            .iter()
            .find(|s| s.universe_time.unwrap_or(0.0) >= 1000.0 && s.members.len() == 1)
            .unwrap()
            .id
            .clone()
    };
    bob.send(SyncCommand::Join {
        subspace_id: subspace.clone(),
    });
    let mut bob_base = 0.0;
    wait("bob joined", 5, || {
        let mut s = bob.shared.lock().unwrap();
        match s.join_result.take() {
            Some(Ok(info)) => {
                bob_base = info.universe_time - t0.elapsed().as_secs_f64();
                s.local_time = info.universe_time;
                true
            }
            Some(Err(e)) => panic!("join refused: {e}"),
            None => false,
        }
    });
    let va = mint_vessel_id();
    let vb = mint_vessel_id();
    alice.shared.lock().unwrap().ghosts.mark_own(&va);
    bob.shared.lock().unwrap().ghosts.mark_own(&vb);
    alice.send(SyncCommand::Publish(Box::new(live_record(
        &va,
        "alice",
        1000.0,
        0.0,
        craft(),
    ))));
    bob.send(SyncCommand::Publish(Box::new(live_record(
        &vb,
        "bob",
        1000.0,
        bob_x,
        craft(),
    ))));
    wait("records visible to each other", 5, || {
        let a = alice.shared.lock().unwrap();
        let b = bob.shared.lock().unwrap();
        a.ghosts
            .visible(a.local_time)
            .iter()
            .any(|p| p.record.vessel_id == vb)
            && b.ghosts
                .visible(b.local_time)
                .iter()
                .any(|p| p.record.vessel_id == va)
    });
    Pair {
        alice,
        bob,
        va,
        vb,
        subspace,
        bob_base,
        t0,
    }
}

pub fn adjudicator(url: &str) -> ParticipantHandle {
    ParticipantHandle::start_adjudicator(AdjudicatorConfig {
        net: fast(url, "judge", WILDCARD_CONTENT),
        tick: Duration::from_millis(20),
        log: false,
        exit_on_disconnect: None,
    })
}

/// Mutual candidacy: each holder names the other's vessel.
pub fn candidates(p: &Pair, explicit: bool) {
    p.alice.send(SyncCommand::Candidate {
        vessel_id: p.va.clone(),
        near: vec![p.vb.clone()],
        explicit,
    });
    p.bob.send(SyncCommand::Candidate {
        vessel_id: p.vb.clone(),
        near: vec![p.va.clone()],
        explicit,
    });
}
