//! WI 1332 (multiplayer M4b, plan B4) — the binding-verdict proof: server with
//! a push channel + an adjudicator participant + two engaged client cores in
//! one process. Frames drive two one-cell crafts into each other; the
//! adjudicator issues exactly one verdict per contact event, stamped with feed
//! time, relayed to both members and never back to itself; a member cannot
//! forge one; separation re-arms the pair for a second event; and losing the
//! adjudicator dissolves the engagement without any client-side outcome.

mod common;

use common::{adjudicator, candidates, frame, serve, store, unit_craft, Pair};
use sounding_netclient::{SyncCommand, SyncHandle};
use sounding_server::engagement::FormationPolicy;
use sounding_server::{ServerHandle, ServerOptions};
use sounding_sim::engagement::{Verdict, VesselOutcome, CONTACT_REARM_S};
use std::time::{Duration, Instant};

fn server() -> (ServerHandle, String) {
    serve(ServerOptions {
        push_addr: Some("127.0.0.1:0".into()),
        formation_policy: FormationPolicy::Auto,
        // Short lease: adjudicator loss is detected by expiry (crash
        // semantics — the stronger proof than a polite unregister).
        store: store(2.0),
        ..Default::default()
    })
}

/// The pair with one-cell crafts 30 m apart.
fn pair(url: &str) -> Pair {
    common::pair(url, "content-m4b", 30.0, unit_craft)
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
    candidates(&p, false);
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
