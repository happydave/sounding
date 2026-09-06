//! WI 1332 (multiplayer M4b, plan B4) — the binding-verdict proof: server with
//! a push channel + an adjudicator participant + two engaged client cores in
//! one process. Frames drive two one-cell crafts into each other; the
//! adjudicator issues exactly one verdict per contact event, stamped with feed
//! time, relayed to both members and never back to itself; a member cannot
//! forge one; separation re-arms the pair for a second event; and losing the
//! adjudicator dissolves the engagement without any client-side outcome.

use sounding_netclient::participant::{AdjudicatorConfig, ParticipantHandle};
use sounding_netclient::{NetConfig, SyncCommand, SyncHandle, SyncStatus, WILDCARD_CONTENT};
use sounding_server::engagement::FormationPolicy;
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerHandle, ServerOptions};
use sounding_sim::engagement::{MotionFrame, Verdict, VesselOutcome, CONTACT_REARM_S};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
use sounding_sim::voxel::{Material, Voxel, VoxelCraft};
use std::time::{Duration, Instant};

const Y: f64 = 6.0e6;

fn server() -> (ServerHandle, String) {
    let handle = start(ServerOptions {
        push_addr: Some("127.0.0.1:0".into()),
        formation_policy: FormationPolicy::Auto,
        store: StoreConfig {
            invite_token: "invite".into(),
            content_identity: None,
            // Short lease: adjudicator loss is detected by expiry (crash
            // semantics — the stronger proof than a polite unregister).
            lease_ttl: 2.0,
        },
        ..Default::default()
    })
    .expect("server");
    let url = format!("http://{}", handle.addr);
    (handle, url)
}

fn fast(url: &str, player: &str, content: &str) -> NetConfig {
    let mut c = NetConfig::new(url, "invite", player, content);
    c.heartbeat_period = 0.1;
    c.fetch_period = 0.05;
    c
}

fn wait(what: &str, secs: u64, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(secs);
    while !f() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn connected(h: &SyncHandle) -> bool {
    matches!(
        h.shared.lock().unwrap().status,
        SyncStatus::Connected { .. }
    )
}

/// A one-cell aluminium craft: the judge needs geometry and mass.
fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c
}

fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(x, Y, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, "Craft", position, unit_craft());
    structure.vessel_id = Some(vessel_id.to_string());
    let mut r = VesselRecord::from_surface(vessel_id, "Craft", owner, stamp, position, structure);
    r.live = true;
    r
}

fn frame(vessel_id: &str, stamp: f64, x: f64, vx: f64) -> MotionFrame {
    MotionFrame {
        vessel_id: vessel_id.into(),
        stamp,
        frame: FrameId::CENTRAL_BODY,
        position: [x, Y, 0.0],
        velocity: [vx, 0.0, 0.0],
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        controlled: true,
    }
}

struct Pair {
    alice: SyncHandle,
    bob: SyncHandle,
    va: String,
    vb: String,
    bob_base: f64,
    t0: Instant,
}

/// Two anchored, rate-1 clients sharing one subspace (bob joined alice
/// forward), each holding a live one-cell craft 30 m from the other.
fn pair(url: &str) -> Pair {
    let alice = SyncHandle::start(fast(url, "alice", "content-m4b"));
    let bob = SyncHandle::start(fast(url, "bob", "content-m4b"));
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
        subspace_id: subspace,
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
        &va, "alice", 1000.0, 0.0,
    ))));
    bob.send(SyncCommand::Publish(Box::new(live_record(
        &vb, "bob", 1000.0, 30.0,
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
        bob_base,
        t0,
    }
}

fn adjudicator(url: &str) -> ParticipantHandle {
    ParticipantHandle::start_adjudicator(AdjudicatorConfig {
        net: fast(url, "judge", WILDCARD_CONTENT),
        tick: Duration::from_millis(20),
        log: false,
        exit_on_disconnect: None,
    })
}

fn candidates(p: &Pair) {
    p.alice.send(SyncCommand::Candidate {
        vessel_id: p.va.clone(),
        near: vec![p.vb.clone()],
        explicit: false,
    });
    p.bob.send(SyncCommand::Candidate {
        vessel_id: p.vb.clone(),
        near: vec![p.va.clone()],
        explicit: false,
    });
}

/// Advances both clocks at rate 1 and sends one frame per holder at the
/// positions/velocities `motion(τ)` gives for τ = seconds since `since`.
fn drive(p: &Pair, since: Instant, motion: impl Fn(f64) -> ((f64, f64), (f64, f64))) {
    let elapsed = p.t0.elapsed().as_secs_f64();
    let ta = 1000.0 + elapsed;
    let tb = p.bob_base + elapsed;
    p.alice.shared.lock().unwrap().local_time = ta;
    p.bob.shared.lock().unwrap().local_time = tb;
    let ((xa, vxa), (xb, vxb)) = motion(since.elapsed().as_secs_f64());
    p.alice
        .send(SyncCommand::Frame(Box::new(frame(&p.va, ta, xa, vxa))));
    p.bob
        .send(SyncCommand::Frame(Box::new(frame(&p.vb, tb, xb, vxb))));
}

/// Drives motion until `done` holds (or the timeout), at 20 Hz.
fn drive_until(
    p: &Pair,
    what: &str,
    secs: u64,
    motion: impl Fn(f64) -> ((f64, f64), (f64, f64)),
    mut done: impl FnMut() -> bool,
) {
    let since = Instant::now();
    let deadline = since + Duration::from_secs(secs);
    loop {
        drive(p, since, &motion);
        if done() {
            return;
        }
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Drives motion for `secs` seconds at 20 Hz.
fn drive_for(p: &Pair, secs: f64, motion: impl Fn(f64) -> ((f64, f64), (f64, f64))) {
    let since = Instant::now();
    while since.elapsed().as_secs_f64() < secs {
        drive(p, since, &motion);
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn verdicts_of(h: &SyncHandle) -> Vec<Verdict> {
    h.shared.lock().unwrap().verdicts.clone()
}

/// A plain v4 session used only to read the authenticated `/status`.
fn watcher_token(url: &str) -> String {
    let body = serde_json::json!({
        "protocol_version": 4, "invite_token": "invite",
        "player": "watcher", "content_identity": "content-m4b",
    })
    .to_string();
    let text = ureq::post(&format!("{url}/handshake"))
        .header("content-type", "application/json")
        .send(body.as_bytes())
        .expect("handshake")
        .body_mut()
        .read_to_string()
        .expect("handshake body");
    let reply: serde_json::Value = serde_json::from_str(&text).expect("handshake json");
    reply["session_token"].as_str().expect("token").to_string()
}

/// Reads one push counter through a fresh watcher session (a watcher never
/// heartbeats, and the fixture's lease is short).
fn push_counter(url: &str, name: &str) -> u64 {
    let token = watcher_token(url);
    let text = ureq::get(&format!("{url}/status"))
        .header("x-session-token", &token)
        .call()
        .expect("status")
        .body_mut()
        .read_to_string()
        .expect("status body");
    let status: serde_json::Value = serde_json::from_str(&text).expect("status json");
    status["push"][name].as_u64().unwrap_or(0)
}

/// Head-on at ±2 m/s from 10 m apart: contact at τ ≈ 2.25 s, closing for
/// 0.25 s (several frame periods — the judge samples the feed at the frame
/// cadence), then through.
fn approach(tau: f64) -> ((f64, f64), (f64, f64)) {
    ((2.0 * tau, 2.0), (10.0 - 2.0 * tau, -2.0))
}

/// Parked far apart, at rest.
fn apart(_tau: f64) -> ((f64, f64), (f64, f64)) {
    ((0.0, 0.0), (30.0, 0.0))
}

fn own(v: &Verdict, id: &str) -> VesselOutcome {
    v.outcome_for(id).cloned().expect("outcome for a member")
}

#[test]
fn one_agreed_verdict_per_contact_event_feed_stamped_and_adjudicator_only() {
    let (server, url) = server();
    let judge = adjudicator(&url);
    let p = pair(&url);
    candidates(&p);
    drive_until(&p, "engagement formed at both", 10, apart, || {
        p.alice.shared.lock().unwrap().engagement.is_some()
            && p.bob.shared.lock().unwrap().engagement.is_some()
    });
    let engagement_id = p
        .alice
        .shared
        .lock()
        .unwrap()
        .engagement
        .clone()
        .unwrap()
        .id;
    assert!(verdicts_of(&p.alice).is_empty() && verdicts_of(&p.bob).is_empty());

    // Phase 1: the approach — exactly one verdict lands at both members.
    drive_until(&p, "first verdict at both members", 10, approach, || {
        !verdicts_of(&p.alice).is_empty() && !verdicts_of(&p.bob).is_empty()
    });
    // Keep driving through the pass (still overlapping, then separating):
    // no second verdict for the same event.
    drive_for(&p, 1.5, |tau| approach(tau + 2.5));
    let va_seen = verdicts_of(&p.alice);
    let vb_seen = verdicts_of(&p.bob);
    assert_eq!(
        va_seen.len(),
        1,
        "alice: one verdict per contact event: {va_seen:?}"
    );
    assert_eq!(
        vb_seen.len(),
        1,
        "bob: one verdict per contact event: {vb_seen:?}"
    );
    let v = &va_seen[0];
    assert_eq!(v, &vb_seen[0], "the same verdict on both sides");
    assert_eq!(v.engagement_id, engagement_id);
    assert_eq!(v.seq, 1);
    assert!(v.is_finite());
    // Feed-stamped: inside the members' clock range, not wall time.
    let now_a = p.alice.shared.lock().unwrap().local_time;
    assert!(
        v.universe_time > 1000.0 && v.universe_time <= now_a + 0.5,
        "feed time {} vs alice {}",
        v.universe_time,
        now_a
    );
    // One outcome each; momentum conserved (equal masses ⇒ antiparallel,
    // equal Δv); each pushed away from the other.
    let oa = own(v, &p.va);
    let ob = own(v, &p.vb);
    assert_eq!(v.outcomes.len(), 2);
    let dva = glam::DVec3::from_array(oa.delta_v);
    let dvb = glam::DVec3::from_array(ob.delta_v);
    assert!((dva + dvb).length() < 1e-6, "momentum: {dva} + {dvb}");
    assert!(
        dva.x < 0.0 && dvb.x > 0.0,
        "alice (lower x) pushed −x, bob +x"
    );
    assert!(v.impulse > 0.0);
    assert!(glam::DVec3::from_array(oa.contact_force).length() > 0.0);
    // The adjudicator issued exactly one and never received it; the server
    // relayed one.
    assert_eq!(judge.shared.lock().unwrap().verdicts_sent, 1);
    assert!(judge.shared.lock().unwrap().verdicts.is_empty());
    assert_eq!(push_counter(&url, "verdicts_relayed"), 1);
    // The store's summary reaches the members' engagement poll.
    drive_until(&p, "last-verdict summary on the poll", 5, apart, || {
        p.bob
            .shared
            .lock()
            .unwrap()
            .last_verdict
            .as_ref()
            .is_some_and(|s| s.seq == 1)
    });
    let summary = p.bob.shared.lock().unwrap().last_verdict.clone().unwrap();
    assert_eq!(summary.universe_time, v.universe_time);
    assert_eq!(summary.vessels.len(), 2);

    // A member cannot forge a verdict: dropped + counted, bob sees nothing new.
    let mut forged = v.clone();
    forged.seq = 99;
    p.alice.send(SyncCommand::Verdict(Box::new(forged)));
    drive_until(&p, "forged verdict counted as dropped", 5, apart, || {
        push_counter(&url, "dropped_verdict") == 1
    });
    assert_eq!(verdicts_of(&p.bob).len(), 1, "the forgery never relayed");
    assert_eq!(push_counter(&url, "verdicts_relayed"), 1);

    // Phase 2: apart long enough to re-arm, then a second approach ⇒ seq 2.
    drive_for(&p, CONTACT_REARM_S + 1.0, apart);
    drive_until(&p, "second verdict at both members", 10, approach, || {
        verdicts_of(&p.alice).len() == 2 && verdicts_of(&p.bob).len() == 2
    });
    let second = verdicts_of(&p.alice)[1].clone();
    assert_eq!(second.seq, 2);
    assert!(second.universe_time > v.universe_time);
    assert_eq!(judge.shared.lock().unwrap().verdicts_sent, 2);

    // Adjudicator loss: the engagement dissolves — no client-side outcome.
    judge.shutdown();
    // Wait on the `dissolved` *event* at both members: the engagement poll
    // clears `engagement` a beat before the push drain, so waiting on the
    // field alone races the event this leg is about.
    let dissolved = |h: &SyncHandle| {
        h.shared
            .lock()
            .unwrap()
            .push_events
            .iter()
            .any(|e| e.contains("dissolved"))
    };
    drive_until(&p, "dissolved event at both members", 10, apart, || {
        dissolved(&p.alice) && dissolved(&p.bob)
    });
    {
        let a = p.alice.shared.lock().unwrap();
        assert!(a.engagement.is_none(), "engagement cleared");
        let ev = a.last_event.clone().unwrap_or_default();
        assert!(
            ev.contains("dissolved") && ev.contains("adjudicator"),
            "the reason names the adjudicator: {ev}"
        );
        assert!(
            a.presences.all_at(a.local_time).is_empty(),
            "presences dropped"
        );
    }
    assert_eq!(
        verdicts_of(&p.alice).len(),
        2,
        "no improvised verdict on loss"
    );
    assert_eq!(push_counter(&url, "verdicts_relayed"), 2);

    p.alice.shutdown();
    p.bob.shutdown();
    drop(server);
}
