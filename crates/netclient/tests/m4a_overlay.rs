//! WI 1331 (multiplayer M4a, plan B7) — the live-motion overlay proof: server
//! with a push channel + an adjudicator participant + two client cores in one
//! process. An engagement forms on mutual candidacy once the adjudicator moves
//! in; motion frames flow and dead-reckoned presences move on the other side;
//! a member whose clock stalls is demoted (its subspace changes, presences
//! drop) and the engagement dissolves below two. Plus the two refusal paths:
//! no adjudicator anywhere, and the explicit policy without the flag.

mod common;

use common::{adjudicator, candidates, frame, serve, store, wait, Pair};
use sounding_netclient::SyncCommand;
use sounding_server::engagement::FormationPolicy;
use sounding_server::{ServerHandle, ServerOptions};
use sounding_sim::voxel::VoxelCraft;
use std::time::{Duration, Instant};

fn server(policy: FormationPolicy) -> (ServerHandle, String) {
    serve(ServerOptions {
        push_addr: Some("127.0.0.1:0".into()),
        formation_policy: policy,
        store: store(30.0),
        ..Default::default()
    })
}

/// The pair with empty crafts 100 m apart.
fn pair(url: &str) -> Pair {
    common::pair(url, "content-m4", 100.0, || VoxelCraft::new(1.0))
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
    // dropped; alice's engagement dissolves below two. The registry poll can
    // show the new subspace before the push event is drained, so the wait
    // includes the event (WI 2953).
    let bob_subspace_before = p.bob.shared.lock().unwrap().subspace_id.clone().unwrap();
    wait("bob demoted", 15, || {
        tick_clocks(&p, true);
        let b = p.bob.shared.lock().unwrap();
        b.subspace_id
            .as_deref()
            .is_some_and(|s| s != bob_subspace_before)
            && b.engagement.is_none()
            && b.presences.is_empty()
            && b.push_events.iter().any(|l| l.starts_with("demoted"))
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
        // The poll can end the engagement before the push event is drained.
        a.engagement.is_none()
            && a.presences.is_empty()
            && a.push_events.iter().any(|l| l.starts_with("dissolved"))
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
