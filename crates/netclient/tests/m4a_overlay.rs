//! WI 1331 (multiplayer M4a, plan B7) — the live-motion overlay proof: server
//! with a push channel + an adjudicator participant + two client cores in one
//! process. An engagement forms on mutual candidacy once the adjudicator moves
//! in; motion frames flow and dead-reckoned presences move on the other side;
//! a member whose clock stalls is demoted (its subspace changes, presences
//! drop) and the engagement dissolves below two. Plus the two refusal paths:
//! no adjudicator anywhere, and the explicit policy without the flag.

use sounding_netclient::participant::{AdjudicatorConfig, ParticipantHandle};
use sounding_netclient::{NetConfig, SyncCommand, SyncHandle, SyncStatus, WILDCARD_CONTENT};
use sounding_server::engagement::FormationPolicy;
use sounding_server::store::StoreConfig;
use sounding_server::{start, ServerHandle, ServerOptions};
use sounding_sim::engagement::MotionFrame;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, VesselRecord};
use sounding_sim::voxel::VoxelCraft;
use std::time::{Duration, Instant};

fn server(policy: FormationPolicy) -> (ServerHandle, String) {
    let handle = start(ServerOptions {
        push_addr: Some("127.0.0.1:0".into()),
        formation_policy: policy,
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

fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(x, 6.0e6, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, "Craft", position, VoxelCraft::new(1.0));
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
        position: [x, 6.0e6, 0.0],
        velocity: [vx, 0.0, 0.0],
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        controlled: true,
    }
}

/// Two anchored, rate-1 clients sharing one subspace (bob joined alice
/// forward), each holding a live record 100 m from the other.
struct Pair {
    alice: SyncHandle,
    bob: SyncHandle,
    va: String,
    vb: String,
    subspace: String,
    /// Bob's local time at the join (his clock = this + elapsed).
    bob_base: f64,
    t0: Instant,
}

fn pair(url: &str) -> Pair {
    let alice = SyncHandle::start(fast(url, "alice", "content-m4"));
    let bob = SyncHandle::start(fast(url, "bob", "content-m4"));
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
        &va, "alice", 1000.0, 0.0,
    ))));
    bob.send(SyncCommand::Publish(Box::new(live_record(
        &vb, "bob", 1000.0, 100.0,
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

fn adjudicator(url: &str) -> ParticipantHandle {
    ParticipantHandle::start_adjudicator(AdjudicatorConfig {
        net: fast(url, "judge", WILDCARD_CONTENT),
        tick: Duration::from_millis(20),
        log: false,
        exit_on_disconnect: None,
    })
}

fn candidates(p: &Pair, explicit: bool) {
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

/// Keeps both clocks advancing at rate 1 while a predicate is awaited (the
/// worker stamps ingests and heartbeats with `local_time`).
fn tick_clocks(p: &Pair, freeze_bob: bool) {
    let elapsed = p.t0.elapsed().as_secs_f64();
    p.alice.shared.lock().unwrap().local_time = 1000.0 + elapsed;
    if !freeze_bob {
        p.bob.shared.lock().unwrap().local_time = p.bob_base + elapsed;
    }
}

#[test]
fn engagement_forms_motion_flows_and_a_stalled_member_is_demoted() {
    let (server, url) = server(FormationPolicy::Auto);
    let judge = adjudicator(&url);
    let p = pair(&url);

    // Mutual candidacy: the adjudicator (idle in its own subspace) is asked to
    // move in; formation completes once it has. Candidacies are re-sent on
    // their window while we wait.
    let mut last_candidacy = Instant::now() - Duration::from_secs(10);
    wait("engagement formed on both sides", 15, || {
        tick_clocks(&p, false);
        if last_candidacy.elapsed() > Duration::from_secs(1) {
            candidates(&p, false);
            last_candidacy = Instant::now();
        }
        let a = p.alice.shared.lock().unwrap().engagement.clone();
        let b = p.bob.shared.lock().unwrap().engagement.clone();
        // The adjudicator's own view (event drain / engagement poll) lands a
        // tick after the members' — a wait, never an instant check (the
        // multi-session timing class from WI 1205).
        let (j_engagement, j_subspace) = {
            let j = judge.shared.lock().unwrap();
            (j.engagement.clone(), j.subspace_id.clone())
        };
        matches!((&a, &b, &j_engagement), (Some(ea), Some(eb), Some(ej))
            if ea.id == eb.id && ej.id == ea.id && ea.members.len() == 2)
            && j_subspace.as_deref() == Some(p.subspace.as_str())
    });
    let engagement = p.alice.shared.lock().unwrap().engagement.clone().unwrap();
    assert_eq!(engagement.subspace_id, p.subspace);
    {
        let j = judge.shared.lock().unwrap();
        assert_eq!(
            j.subspace_id.as_deref(),
            Some(p.subspace.as_str()),
            "the adjudicator moved in"
        );
        assert!(
            j.engagement.as_ref().is_some_and(|e| e.id == engagement.id),
            "and hosts it"
        );
    }
    assert!(p.alice.shared.lock().unwrap().push_open, "push link open");

    // Alice streams motion (10 m/s along +x); bob's presence of her moves and
    // matches the dead-reckoned position.
    let mut first: Option<f64> = None;
    wait("bob sees alice's presence move", 10, || {
        tick_clocks(&p, false);
        let ta = p.alice.shared.lock().unwrap().local_time;
        let x = 10.0 * (ta - 1000.0);
        p.alice
            .send(SyncCommand::Frame(Box::new(frame(&p.va, ta, x, 10.0))));
        std::thread::sleep(Duration::from_millis(100));
        let b = p.bob.shared.lock().unwrap();
        match b.presences.state_at(&p.va, b.local_time) {
            Some(state) => {
                let expected = 10.0 * (state.stamp - 1000.0) + 10.0 * state.stale.clamp(0.0, 1.0);
                assert!(
                    (state.position.x - expected).abs() < 1e-6,
                    "dead-reckoned x {} vs {expected}",
                    state.position.x
                );
                match first {
                    None => {
                        first = Some(state.position.x);
                        false
                    }
                    Some(x0) => state.position.x > x0 + 0.5,
                }
            }
            None => false,
        }
    });
    let telemetry_members = p
        .alice
        .shared
        .lock()
        .unwrap()
        .engagement
        .clone()
        .unwrap()
        .members;
    assert!(telemetry_members.iter().any(|m| m.vessel_id == p.vb));

    // Bob's clock stalls (his heartbeats keep reporting the same local time):
    // drift grows past the budget ⇒ demoted into a fresh singleton, presences
    // dropped; alice's engagement dissolves below two.
    let bob_subspace_before = p.bob.shared.lock().unwrap().subspace_id.clone().unwrap();
    wait("bob demoted", 15, || {
        tick_clocks(&p, true);
        let b = p.bob.shared.lock().unwrap();
        b.subspace_id
            .as_deref()
            .is_some_and(|s| s != bob_subspace_before)
            && b.engagement.is_none()
            && b.presences.is_empty()
    });
    {
        let b = p.bob.shared.lock().unwrap();
        assert!(
            b.push_events.iter().any(|l| l.starts_with("demoted")),
            "bob's log names the demotion: {:?}",
            b.push_events
        );
    }
    wait("alice's engagement dissolved", 10, || {
        tick_clocks(&p, true);
        let a = p.alice.shared.lock().unwrap();
        a.engagement.is_none() && a.presences.is_empty()
    });
    {
        let a = p.alice.shared.lock().unwrap();
        assert!(
            a.push_events.iter().any(|l| l.starts_with("dissolved")),
            "alice's log: {:?}",
            a.push_events
        );
    }
    // Bob's fresh subspace was re-anchored at his true local time (the
    // worker's demotion handling): the registry shows it anchored.
    wait("bob's fresh subspace anchored", 5, || {
        let b = p.bob.shared.lock().unwrap();
        let own = b.subspace_id.clone();
        b.registry.as_ref().is_some_and(|reg| {
            reg.subspaces
                .iter()
                .any(|s| Some(&s.id) == own.as_ref() && s.universe_time.is_some())
        })
    });

    judge.shutdown();
    p.alice.shutdown();
    p.bob.shutdown();
    server.shutdown();
}

#[test]
fn without_an_adjudicator_nothing_forms_and_the_refusal_is_visible() {
    let (server, url) = server(FormationPolicy::Auto);
    let p = pair(&url);
    candidates(&p, false);
    wait("refusal visible", 5, || {
        tick_clocks(&p, false);
        let a = p.alice.shared.lock().unwrap();
        a.refusal.as_deref() == Some("no adjudicator registered") && a.engagement.is_none()
    });
    p.alice.shutdown();
    p.bob.shutdown();
    server.shutdown();
}

#[test]
fn explicit_policy_refuses_unflagged_candidacies_and_forms_with_flags() {
    let (server, url) = server(FormationPolicy::Explicit);
    let judge = adjudicator(&url);
    let p = pair(&url);
    candidates(&p, false);
    wait("explicit refusal visible", 5, || {
        tick_clocks(&p, false);
        let a = p.alice.shared.lock().unwrap();
        a.refusal.as_deref() == Some("formation policy is explicit — engage explicitly")
    });
    let mut last = Instant::now() - Duration::from_secs(10);
    wait("flagged candidacies form", 15, || {
        tick_clocks(&p, false);
        if last.elapsed() > Duration::from_secs(1) {
            candidates(&p, true);
            last = Instant::now();
        }
        p.alice.shared.lock().unwrap().engagement.is_some()
    });
    judge.shutdown();
    p.alice.shutdown();
    p.bob.shutdown();
    server.shutdown();
}
