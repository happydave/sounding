use super::*;
use crate::store::{StoreConfig, PROTOCOL_VERSION};
use glam::DVec3;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, Fate, VesselRecord};
use sounding_sim::voxel::VoxelCraft;

fn store() -> UniverseStore {
    UniverseStore::new(StoreConfig {
        invite_token: "invite".into(),
        content_identity: None,
        lease_ttl: 30.0,
    })
}

fn session(store: &mut UniverseStore, now: f64, player: &str) -> (String, String) {
    store
        .handshake(now, PROTOCOL_VERSION, "invite", player, "content-a")
        .expect("handshake")
}

fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(x, 6.0e6, 0.0));
    let mut r = VesselRecord::from_surface(
        vessel_id,
        "Craft",
        owner,
        stamp,
        position,
        CraftSubgraph::new(vessel_id, "Craft", position, VoxelCraft::new(1.0)),
    );
    r.live = true;
    r
}

fn frame(vessel_id: &str, stamp: f64) -> MotionFrame {
    MotionFrame {
        vessel_id: vessel_id.into(),
        stamp,
        frame: FrameId::CENTRAL_BODY,
        position: [0.0, 6.0e6, 0.0],
        velocity: [0.0, 0.0, 0.0],
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        controlled: true,
    }
}

/// Two flying holders in one rate-1 subspace + an adjudicator member.
struct Rig {
    store: UniverseStore,
    alice: (String, String),
    bob: (String, String),
    judge: (String, String),
    va: String,
    vb: String,
    subspace: String,
}

fn rig(now: f64) -> Rig {
    let mut store = store();
    let alice = session(&mut store, now, "alice");
    let bob = session(&mut store, now, "bob");
    let judge = session(&mut store, now, "judge");
    store.report_anchor(now, &alice.1, 1000.0, 1.0).unwrap();
    store.report_anchor(now, &bob.1, 900.0, 1.0).unwrap();
    store.report_anchor(now, &judge.1, 800.0, 1.0).unwrap();
    let subspace = store
        .registry(now)
        .iter()
        .find(|(s, _)| s.id == alice.0)
        .unwrap()
        .0
        .subspace
        .clone();
    store
        .join(now, &bob.1, &subspace)
        .expect("bob joins forward");
    store
        .join(now, &judge.1, &subspace)
        .expect("judge joins forward");
    store.set_adjudicator(now, &judge.1, true).unwrap();
    let va = mint_vessel_id();
    let vb = mint_vessel_id();
    store
        .publish(now, &alice.1, live_record(&va, "alice", 1000.0, 0.0))
        .unwrap();
    store
        .publish(now, &bob.1, live_record(&vb, "bob", 1000.0, 100.0))
        .unwrap();
    Rig {
        store,
        alice,
        bob,
        judge,
        va,
        vb,
        subspace,
    }
}

fn verdict(engagement_id: &str, seq: u64, vessels: [&str; 2]) -> Verdict {
    Verdict {
        engagement_id: engagement_id.into(),
        seq,
        universe_time: 1002.0,
        contact_point: [0.5, 6.0e6, 0.0],
        normal: [-1.0, 0.0, 0.0],
        impulse: 100.0,
        outcomes: vessels
            .iter()
            .map(|v| sounding_sim::engagement::VesselOutcome {
                vessel_id: v.to_string(),
                delta_v: [1.0, 0.0, 0.0],
                angular_impulse: [0.0; 3],
                contact_force: [10.0, 0.0, 0.0],
            })
            .collect(),
    }
}

/// WI 1332 B1: a verdict relays only from the engagement's adjudicator,
/// only naming members, only finite — to the member holders and never
/// back to the adjudicator; the store keeps a summary and counts drops.
#[test]
fn verdicts_relay_from_the_adjudicator_only_to_the_members() {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.5, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let id = r.store.engagements()[0].id.clone();
    // A member forging a verdict.
    let v = verdict(&id, 1, [&r.va, &r.vb]);
    assert_eq!(
        r.store.ingest_verdict(2.0, &r.alice.1, v.clone()).unwrap(),
        Err(VerdictDrop::NotAdjudicator)
    );
    // The adjudicator naming a non-member.
    assert_eq!(
        r.store
            .ingest_verdict(2.0, &r.judge.1, verdict(&id, 1, [&r.va, "v-stranger"]))
            .unwrap(),
        Err(VerdictDrop::NotMember)
    );
    // Non-finite.
    let mut bad = v.clone();
    bad.impulse = f64::NAN;
    assert_eq!(
        r.store.ingest_verdict(2.0, &r.judge.1, bad).unwrap(),
        Err(VerdictDrop::NonFinite)
    );
    // An unknown engagement.
    assert_eq!(
        r.store
            .ingest_verdict(2.0, &r.judge.1, verdict("engage-nope", 1, [&r.va, &r.vb]))
            .unwrap(),
        Err(VerdictDrop::NotAdjudicator)
    );
    assert_eq!(r.store.push_stats().dropped_verdict, 4);
    assert_eq!(r.store.push_stats().verdicts_relayed, 0);
    assert!(r.store.engagements()[0].last_verdict.is_none());
    // The real thing: relayed to alice + bob, not the judge; summarized.
    let targets: BTreeSet<String> = r
        .store
        .ingest_verdict(2.0, &r.judge.1, v)
        .unwrap()
        .expect("accepted")
        .into_iter()
        .collect();
    assert_eq!(
        targets,
        [r.alice.0.clone(), r.bob.0.clone()].into_iter().collect()
    );
    assert_eq!(r.store.push_stats().verdicts_relayed, 1);
    let summary = r.store.engagements()[0].last_verdict.clone().unwrap();
    assert_eq!(summary.seq, 1);
    assert_eq!(summary.universe_time, 1002.0);
    assert_eq!(summary.vessels, vec![r.va.clone(), r.vb.clone()]);
    let q = r.store.engagement_query(2.5, &r.bob.1).unwrap();
    assert_eq!(q.last_verdict.map(|s| s.seq), Some(1));
    // A non-member session sees no summary.
    let carol = session(&mut r.store, 2.5, "carol");
    let q = r.store.engagement_query(2.6, &carol.1).unwrap();
    assert!(q.last_verdict.is_none());
}

fn events_named(events: &[(String, PushEvent)], name: &str) -> Vec<(String, PushEvent)> {
    events
        .iter()
        .filter(|(_, e)| e.name == name)
        .cloned()
        .collect()
}

#[test]
fn mutual_candidacy_with_an_adjudicator_member_forms_and_one_sided_does_not() {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    assert!(r.store.engagements().is_empty(), "one-sided: nothing forms");
    let q = r.store.engagement_query(1.0, &r.alice.1).unwrap();
    assert!(q.engagement.is_none() && q.refusal.is_none(), "{q:?}");
    r.store
        .candidate(1.5, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let es = r.store.engagements();
    assert_eq!(es.len(), 1, "mutual candidacy forms");
    assert_eq!(es[0].subspace, r.subspace);
    assert_eq!(es[0].adjudicator, r.judge.0);
    assert_eq!(es[0].members.len(), 2);
    let events = r.store.take_events();
    let formed = events_named(&events, "formed");
    let targets: BTreeSet<&str> = formed.iter().map(|(t, _)| t.as_str()).collect();
    assert_eq!(
        targets,
        [r.alice.0.as_str(), r.bob.0.as_str(), r.judge.0.as_str()]
            .into_iter()
            .collect(),
        "formed reaches members + adjudicator"
    );
    assert_eq!(formed[0].1.engagement.as_ref().unwrap().members.len(), 2);
    // The query shows it to a member and to the adjudicator.
    let q = r.store.engagement_query(2.0, &r.judge.1).unwrap();
    assert!(q.engagement.is_some() && q.assignment.is_none());
}

#[test]
fn candidacy_guards_holder_live_and_rate_one() {
    let mut r = rig(0.0);
    // Not the holder.
    assert_eq!(
        r.store
            .candidate(1.0, &r.alice.1, &r.vb, vec![], false)
            .unwrap_err(),
        StoreError::NotAuthority
    );
    // Not live: land alice's craft.
    let mut landed = live_record(&r.va, "alice", 1001.0, 0.0);
    landed.live = false;
    r.store.publish(1.0, &r.alice.1, landed).unwrap();
    assert_eq!(
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![], false)
            .unwrap_err(),
        StoreError::NotLive
    );
    // Not rate 1: a warping singleton.
    let carol = session(&mut r.store, 1.0, "carol");
    r.store.report_anchor(1.0, &carol.1, 5000.0, 8.0).unwrap();
    let vc = mint_vessel_id();
    r.store
        .publish(1.0, &carol.1, live_record(&vc, "carol", 5000.0, 0.0))
        .unwrap();
    let err = r
        .store
        .candidate(1.0, &carol.1, &vc, vec![], false)
        .unwrap_err();
    assert_eq!(err, StoreError::NotRateOne { rate: 8.0 });
    assert!(err.msg().contains("rate 1"));
}

#[test]
fn explicit_policy_requires_both_flags_and_says_so() {
    let mut r = rig(0.0);
    r.store.set_formation_policy(FormationPolicy::Explicit);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], true)
        .unwrap();
    assert!(
        r.store.engagements().is_empty(),
        "one un-flagged side: nothing"
    );
    let q = r.store.engagement_query(1.0, &r.alice.1).unwrap();
    assert_eq!(
        q.refusal.as_deref(),
        Some("formation policy is explicit — engage explicitly")
    );
    r.store
        .candidate(1.5, &r.alice.1, &r.va, vec![r.vb.clone()], true)
        .unwrap();
    assert_eq!(r.store.engagements().len(), 1, "both flagged: forms");
}

#[test]
fn no_adjudicator_means_pending_assignment_and_a_visible_refusal() {
    let mut store = store();
    let alice = session(&mut store, 0.0, "alice");
    let bob = session(&mut store, 0.0, "bob");
    store.report_anchor(0.0, &alice.1, 1000.0, 1.0).unwrap();
    store.report_anchor(0.0, &bob.1, 900.0, 1.0).unwrap();
    let subspace = store.registry(0.0)[0].0.subspace.clone();
    let subspace = store
        .registry(0.0)
        .iter()
        .find(|(s, _)| s.id == alice.0)
        .map(|(s, _)| s.subspace.clone())
        .unwrap_or(subspace);
    store.join(0.0, &bob.1, &subspace).unwrap();
    let va = mint_vessel_id();
    let vb = mint_vessel_id();
    store
        .publish(0.0, &alice.1, live_record(&va, "alice", 1000.0, 0.0))
        .unwrap();
    store
        .publish(0.0, &bob.1, live_record(&vb, "bob", 1000.0, 50.0))
        .unwrap();
    store
        .candidate(1.0, &alice.1, &va, vec![vb.clone()], false)
        .unwrap();
    store
        .candidate(1.0, &bob.1, &vb, vec![va.clone()], false)
        .unwrap();
    assert!(
        store.engagements().is_empty(),
        "no adjudicator ⇒ no engagement"
    );
    let q = store.engagement_query(1.0, &alice.1).unwrap();
    assert_eq!(q.refusal.as_deref(), Some("no adjudicator registered"));
    // An idle adjudicator elsewhere is asked to move here.
    let judge = session(&mut store, 1.0, "judge");
    store.report_anchor(1.0, &judge.1, 10.0, 1.0).unwrap();
    store.set_adjudicator(1.0, &judge.1, true).unwrap();
    let q = store.engagement_query(1.5, &alice.1).unwrap();
    assert_eq!(
        q.refusal.as_deref(),
        Some("no adjudicator in this subspace yet")
    );
    let q = store.engagement_query(1.5, &judge.1).unwrap();
    let a = q.assignment.expect("pending formation assigned");
    assert_eq!(a.subspace_id, subspace);
    assert!(a.universe_time >= 1000.0 && a.rate == 1.0);
    let events = store.take_events();
    let assigns = events_named(&events, "assign");
    assert!(
        assigns.iter().any(|(t, _)| *t == judge.0),
        "assign event to the idle adjudicator"
    );
    // The adjudicator moves in (join forward) ⇒ formation completes.
    store.join(2.0, &judge.1, &subspace).unwrap();
    store
        .candidate(2.0, &alice.1, &va, vec![vb.clone()], false)
        .unwrap();
    assert_eq!(store.engagements().len(), 1);
    let q = store.engagement_query(2.0, &judge.1).unwrap();
    assert!(q.assignment.is_none(), "no longer idle");
}

#[test]
fn frames_are_holder_only_engaged_only_finite_newer_and_rate_capped() {
    let mut r = rig(0.0);
    // Not engaged yet: dropped + counted.
    let out = r
        .store
        .ingest_frame(1.0, &r.alice.1, frame(&r.va, 1001.0))
        .unwrap();
    assert_eq!(out, Err(FrameDrop::NotEngaged));
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let _ = r.store.take_events();
    // Accepted: relayed to bob + the adjudicator, never back to alice.
    let targets = r
        .store
        .ingest_frame(1.1, &r.alice.1, frame(&r.va, 1001.1))
        .unwrap()
        .expect("accepted");
    let set: BTreeSet<&str> = targets.iter().map(String::as_str).collect();
    assert_eq!(
        set,
        [r.bob.0.as_str(), r.judge.0.as_str()].into_iter().collect()
    );
    // Rate cap: 20 ms later is dropped; 100 ms later is accepted.
    assert_eq!(
        r.store
            .ingest_frame(1.12, &r.alice.1, frame(&r.va, 1001.12))
            .unwrap(),
        Err(FrameDrop::Rate)
    );
    assert!(r
        .store
        .ingest_frame(1.2, &r.alice.1, frame(&r.va, 1001.2))
        .unwrap()
        .is_ok());
    // Stale stamp dropped.
    assert_eq!(
        r.store
            .ingest_frame(1.3, &r.alice.1, frame(&r.va, 1001.0))
            .unwrap(),
        Err(FrameDrop::Stale)
    );
    // Non-finite dropped.
    let mut bad = frame(&r.va, 1001.4);
    bad.velocity[0] = f64::NAN;
    assert_eq!(
        r.store.ingest_frame(1.4, &r.alice.1, bad).unwrap(),
        Err(FrameDrop::NonFinite)
    );
    // Bob cannot send alice's vessel.
    assert_eq!(
        r.store
            .ingest_frame(1.5, &r.bob.1, frame(&r.va, 1001.5))
            .unwrap(),
        Err(FrameDrop::NotEngaged)
    );
    let stats = r.store.push_stats();
    assert_eq!(stats.frames_relayed, 2);
    assert_eq!(stats.dropped_rate, 1);
    assert_eq!(stats.dropped_stale, 1);
    assert_eq!(stats.dropped_non_finite, 1);
    assert_eq!(stats.dropped_not_engaged, 2);
}

#[test]
fn a_member_over_the_drift_budget_is_demoted_and_the_engagement_dissolves_below_two() {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let _ = r.store.take_events();
    // Bob's frames carry a stalled stamp: at wall 1.0 the subspace derived
    // time is 1001; bob keeps reporting 1000.5 as wall advances, while
    // alice's frames keep pace (they also make her measurable, WI 2953).
    let alice_frame = |r: &mut Rig, wall: f64| {
        assert!(r
            .store
            .ingest_frame(wall, &r.alice.1, frame(&r.va, 1000.0 + wall))
            .unwrap()
            .is_ok());
    };
    alice_frame(&mut r, 1.0);
    assert!(r
        .store
        .ingest_frame(1.0, &r.bob.1, frame(&r.vb, 1000.5))
        .unwrap()
        .is_ok());
    assert!(r.store.member_drift(1.0, &r.bob.0).unwrap() < DRIFT_BUDGET_S);
    alice_frame(&mut r, 2.0);
    assert!(r
        .store
        .ingest_frame(2.0, &r.bob.1, frame(&r.vb, 1000.6))
        .unwrap()
        .is_ok());
    // At wall 4.0 bob reports 1000.7 and alice 1004: bob entered 0.5 s
    // behind her, so he has accrued 3.3 − 0.5 = 2.8 s.
    alice_frame(&mut r, 4.0);
    let out = r
        .store
        .ingest_frame(4.0, &r.bob.1, frame(&r.vb, 1000.7))
        .unwrap();
    assert_eq!(out, Ok(Vec::new()), "the demoting frame is not relayed");
    assert!(
        r.store.engagements().is_empty(),
        "one vessel left ⇒ dissolved"
    );
    let events = r.store.take_events();
    let demoted = events_named(&events, "demoted");
    assert_eq!(demoted.len(), 1);
    assert_eq!(demoted[0].0, r.bob.0);
    let fresh = demoted[0].1.subspace_id.clone().expect("fresh subspace");
    assert_ne!(fresh, r.subspace);
    assert!(demoted[0].1.drift_s.unwrap() > DRIFT_BUDGET_S);
    // Bob's session now sits in the fresh singleton, unanchored.
    let bob_row = r
        .store
        .registry(4.0)
        .into_iter()
        .find(|(s, _)| s.id == r.bob.0)
        .unwrap();
    assert_eq!(bob_row.0.subspace, fresh);
    assert!(
        bob_row.1.is_none(),
        "fresh subspace is unanchored until bob re-anchors"
    );
    // Alice and the adjudicator heard `left` then `dissolved`.
    let left = events_named(&events, "left");
    assert!(left.iter().any(|(t, _)| *t == r.alice.0));
    assert!(
        !left.iter().any(|(t, _)| *t == r.bob.0),
        "demotion does not also send the leaver `left`"
    );
    let dissolved = events_named(&events, "dissolved");
    assert!(dissolved.iter().any(|(t, _)| *t == r.judge.0));
    assert!(dissolved[0]
        .1
        .reason
        .as_deref()
        .unwrap()
        .contains("fewer than two"));
    // Frame slots are gone: alice's next frame is "not engaged".
    assert_eq!(
        r.store
            .ingest_frame(4.1, &r.alice.1, frame(&r.va, 1004.1))
            .unwrap(),
        Err(FrameDrop::NotEngaged)
    );
}

#[test]
fn adjudicator_over_budget_or_leaving_dissolves_and_detach_or_landing_leaves() {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let _ = r.store.take_events();
    // The adjudicator's heartbeat reports a clock far behind: dissolve.
    r.store.heartbeat_at(3.0, &r.judge.1, Some(900.0)).unwrap();
    r.store.evaluate(3.0);
    assert!(r.store.engagements().is_empty());
    let events = r.store.take_events();
    assert!(events_named(&events, "dissolved")[0]
        .1
        .reason
        .as_deref()
        .unwrap()
        .contains("adjudicator over drift budget"));

    // Re-form, then alice warps (detach): she leaves; dissolve at < 2.
    r.store.heartbeat_at(3.5, &r.judge.1, Some(1003.5)).unwrap();
    r.store
        .candidate(4.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(4.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    assert_eq!(r.store.engagements().len(), 1);
    let _ = r.store.take_events();
    r.store.detach(4.5, &r.alice.1).unwrap();
    assert!(r.store.engagements().is_empty());
    let events = r.store.take_events();
    assert!(events_named(&events, "left")[0]
        .1
        .reason
        .as_deref()
        .unwrap()
        .contains("detached"));

    // Re-form (alice rejoins), then bob lands (non-live record): leaves.
    r.store.report_anchor(5.0, &r.alice.1, 1005.0, 1.0).unwrap();
    r.store.join(5.0, &r.alice.1, &r.subspace).unwrap();
    r.store
        .candidate(5.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(5.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    assert_eq!(r.store.engagements().len(), 1);
    let _ = r.store.take_events();
    let mut landed = live_record(&r.vb, "bob", 1005.5, 100.0);
    landed.live = false;
    r.store.publish(5.5, &r.bob.1, landed).unwrap();
    assert!(r.store.engagements().is_empty());
    let events = r.store.take_events();
    assert!(events_named(&events, "left")[0]
        .1
        .reason
        .as_deref()
        .unwrap()
        .contains("no longer live"));

    // Adjudicator unregistering while adjudicating dissolves.
    let mut flying = live_record(&r.vb, "bob", 1006.0, 100.0);
    flying.live = true;
    r.store.publish(6.0, &r.bob.1, flying).unwrap();
    r.store
        .candidate(6.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(6.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    assert_eq!(r.store.engagements().len(), 1);
    r.store.set_adjudicator(6.5, &r.judge.1, false).unwrap();
    assert!(r.store.engagements().is_empty());
    // A tombstone leaves too (and a dissolve op by a non-adjudicator is refused).
    assert_eq!(
        r.store.dissolve(7.0, &r.alice.1, "x").unwrap_err(),
        StoreError::NotAdjudicator
    );
    let mut tomb = live_record(&r.va, "alice", 1007.0, 0.0);
    tomb.fate = Some(Fate::Destroyed);
    r.store.publish(7.0, &r.alice.1, tomb).unwrap();
}

#[test]
fn lease_expiry_leaves_and_a_third_vessel_joins_an_existing_engagement() {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let eid = r.store.engagements()[0].id.clone();
    let _ = r.store.take_events();
    // Carol joins the subspace, flies near alice: mutual with a member ⇒ joined.
    let carol = session(&mut r.store, 1.0, "carol");
    r.store.report_anchor(1.0, &carol.1, 500.0, 1.0).unwrap();
    r.store.join(1.0, &carol.1, &r.subspace).unwrap();
    let vc = mint_vessel_id();
    r.store
        .publish(1.0, &carol.1, live_record(&vc, "carol", 1001.0, 10.0))
        .unwrap();
    r.store
        .candidate(1.5, &carol.1, &vc, vec![r.va.clone()], false)
        .unwrap();
    r.store
        .candidate(
            1.5,
            &r.alice.1,
            &r.va,
            vec![r.vb.clone(), vc.clone()],
            false,
        )
        .unwrap();
    let es = r.store.engagements();
    assert_eq!(es.len(), 1, "same engagement");
    assert_eq!(es[0].id, eid);
    assert_eq!(es[0].members.len(), 3);
    let events = r.store.take_events();
    let joined = events_named(&events, "joined");
    assert_eq!(joined[0].1.vessel_id.as_deref(), Some(vc.as_str()));
    assert!(joined.iter().any(|(t, _)| *t == r.judge.0));
    // Bob's lease lapses (last seen 1.0, TTL 30) while the others stay
    // active: he leaves; two remain, no dissolve.
    r.store.heartbeat(20.0, &r.alice.1).unwrap();
    r.store.heartbeat(20.0, &carol.1).unwrap();
    r.store.heartbeat(20.0, &r.judge.1).unwrap();
    r.store.sweep(40.0);
    let es = r.store.engagements();
    assert_eq!(es.len(), 1);
    assert_eq!(es[0].members.len(), 2);
    let events = r.store.take_events();
    assert!(events_named(&events, "left")[0]
        .1
        .reason
        .as_deref()
        .unwrap()
        .contains("lease"));
    assert!(events_named(&events, "dissolved").is_empty());
}

#[test]
fn registry_rows_carry_drift_adjudicator_and_engagement() {
    let mut r = rig(0.0);
    r.store.heartbeat_at(2.0, &r.bob.1, Some(1001.0)).unwrap();
    // Derived at wall 2.0 = 1002; bob reported 1001 at wall 2.0 ⇒ 1 s behind.
    assert!((r.store.member_drift(2.0, &r.bob.0).unwrap() - 1.0).abs() < 1e-9);
    assert!(
        r.store.member_drift(2.0, &r.alice.0).is_some(),
        "the anchor report counts"
    );
    assert!(r.store.session_by_id(&r.judge.0).unwrap().adjudicator);
    assert!(r.store.subspace_engagement_id(&r.subspace).is_none());
}

// ----- WI 2953: the budget judges the lag a member accrues -----------------

/// The rate of a sim running below wall speed (WI 2953's reproduction ran at 0.26×).
const SLOW: f64 = 0.27;

/// The universe time at wall `w` of a clock that read `base` at wall 0 and runs at [`SLOW`].
fn slow(base: f64, w: f64) -> f64 {
    base + SLOW * w
}

/// The rig with alice and bob engaged at wall 1.0, the events drained.
fn engaged_rig() -> (Rig, String) {
    let mut r = rig(0.0);
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let eid = r.store.engagements()[0].id.clone();
    let _ = r.store.take_events();
    (r, eid)
}

/// Steps wall time in tenths from `from` (inclusive) to `to` (exclusive): each `(token, vessel,
/// base)` holder sends a frame stamped by its [`slow`] clock, then the store evaluates. Returns
/// every `demoted` event with the wall it came at.
fn fly(
    r: &mut Rig,
    from: u32,
    to: u32,
    holders: &[(String, String, f64)],
) -> Vec<(f64, PushEvent)> {
    let mut demoted = Vec::new();
    for i in from..to {
        let w = f64::from(i) / 10.0;
        for (token, vessel, base) in holders {
            let _ = r
                .store
                .ingest_frame(w, token, frame(vessel, slow(*base, w)));
        }
        r.store.evaluate(w);
        for (_, ev) in events_named(&r.store.take_events(), "demoted") {
            demoted.push((w, ev));
        }
    }
    demoted
}

#[test]
fn a_constant_offset_set_at_a_join_is_the_joiners_not_lag() {
    let (mut r, eid) = engaged_rig();
    // Bob joined onto the subspace's wall-derived time: his clock stands 2.5 s ahead of
    // alice's, and both run at the same slow rate.
    let holders = [
        (r.alice.1.clone(), r.va.clone(), 1000.0),
        (r.bob.1.clone(), r.vb.clone(), 1002.5),
    ];
    let demoted = fly(&mut r, 10, 610, &holders);
    assert!(demoted.is_empty(), "nobody falls behind: {demoted:?}");
    assert_eq!(r.store.engagements().len(), 1, "the engagement holds");
    for (who, id) in [("alice", &r.alice.0), ("bob", &r.bob.0)] {
        let lag = r.store.engagement_lag(60.9, &eid, id).expect("measured");
        assert!(lag.abs() < 0.05, "{who}'s accrued lag {lag}");
    }
}

#[test]
fn a_member_that_falls_behind_its_peers_is_still_demoted() {
    let (mut r, _) = engaged_rig();
    let alice = (r.alice.1.clone(), r.va.clone(), 1000.0);
    let bob = (r.bob.1.clone(), r.vb.clone(), 1002.5);
    assert!(fly(&mut r, 10, 200, &[alice.clone(), bob.clone()]).is_empty());
    // Alice's sim stalls at wall 20: she sends no frames, and her heartbeats carry her frozen
    // clock, while bob's run on.
    let frozen = slow(1000.0, 19.9);
    let mut demoted = Vec::new();
    for i in 200..300 {
        let w = f64::from(i) / 10.0;
        let _ = r
            .store
            .ingest_frame(w, &bob.0, frame(&bob.1, slow(bob.2, w)));
        if i % 10 == 0 {
            let _ = r.store.heartbeat_at(w, &alice.0, Some(frozen));
        }
        r.store.evaluate(w);
        for (target, ev) in events_named(&r.store.take_events(), "demoted") {
            demoted.push((w, target, ev));
        }
    }
    let (w, target, ev) = demoted.first().expect("alice is demoted").clone();
    assert_eq!(
        target, r.alice.0,
        "the member that stalled is the one demoted"
    );
    assert!(
        w > 25.0,
        "not before 5 s of stall (about 1.35 s accrued): demoted at wall {w}"
    );
    let drift = ev.drift_s.expect("the accrued lag");
    assert!(
        drift > DRIFT_BUDGET_S && drift < 3.0,
        "demoted at {drift} s"
    );
}

#[test]
fn reports_extrapolate_at_each_sessions_measured_rate() {
    let mut r = rig(0.0);
    // Bob reports only by heartbeat, every 5 s; alice sends frames. Both run slow, with no
    // offset between them.
    r.store
        .heartbeat_at(1.0, &r.bob.1, Some(slow(1000.0, 1.0)))
        .unwrap();
    r.store
        .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    let eid = r.store.engagements()[0].id.clone();
    let mut demoted = Vec::new();
    let mut at_10_9 = None;
    for i in 10..310 {
        let w = f64::from(i) / 10.0;
        if i % 50 == 10 {
            r.store
                .heartbeat_at(w, &r.bob.1, Some(slow(1000.0, w)))
                .unwrap();
        }
        let _ = r
            .store
            .ingest_frame(w, &r.alice.1, frame(&r.va, slow(1000.0, w)));
        r.store.evaluate(w);
        demoted.extend(events_named(&r.store.take_events(), "demoted"));
        if i == 109 {
            at_10_9 = r.store.engagement_lag(w, &eid, &r.alice.0);
        }
    }
    assert!(demoted.is_empty(), "nobody falls behind: {demoted:?}");
    // 4.9 s after bob's heartbeat at 6.0: at the subspace rate his clock would read 3.6 s ahead.
    let lag = at_10_9.expect("measured");
    assert!(
        lag.abs() < 0.05,
        "alice's lag 4.9 s after bob's report: {lag}"
    );
}

#[test]
fn a_later_joiner_brings_its_own_offset() {
    let (mut r, eid) = engaged_rig();
    let alice = (r.alice.1.clone(), r.va.clone(), 1000.0);
    let bob = (r.bob.1.clone(), r.vb.clone(), 1002.5);
    assert!(fly(&mut r, 10, 100, &[alice.clone(), bob.clone()]).is_empty());
    // Carol joins the subspace and the engagement at wall 10 with her clock 5 s ahead of bob's.
    let carol = session(&mut r.store, 10.0, "carol");
    r.store.report_anchor(10.0, &carol.1, 500.0, 1.0).unwrap();
    r.store.join(10.0, &carol.1, &r.subspace).unwrap();
    let vc = mint_vessel_id();
    r.store
        .publish(10.0, &carol.1, live_record(&vc, "carol", 1010.0, 10.0))
        .unwrap();
    r.store
        .candidate(10.0, &carol.1, &vc, vec![r.va.clone()], false)
        .unwrap();
    r.store
        .candidate(
            10.0,
            &r.alice.1,
            &r.va,
            vec![r.vb.clone(), vc.clone()],
            false,
        )
        .unwrap();
    assert_eq!(r.store.engagements()[0].members.len(), 3, "carol joined");
    let _ = r.store.take_events();
    let carol = (carol.1.clone(), vc, 1007.5);
    let demoted = fly(&mut r, 100, 300, &[alice, bob, carol.clone()]);
    assert!(demoted.is_empty(), "nobody falls behind: {demoted:?}");
    let carol_id = r
        .store
        .registry(29.9)
        .into_iter()
        .find(|(s, _)| s.player == "carol")
        .expect("carol")
        .0
        .id;
    for (who, id) in [
        ("alice", r.alice.0.clone()),
        ("bob", r.bob.0.clone()),
        ("carol", carol_id),
    ] {
        let lag = r.store.engagement_lag(29.9, &eid, &id).expect("measured");
        assert!(lag.abs() < 0.05, "{who}'s accrued lag {lag}");
    }
}

#[test]
fn a_report_rate_is_measured_across_a_second_and_forgotten_on_a_move() {
    let mut store = store();
    let a = session(&mut store, 0.0, "a");
    store.report_anchor(0.0, &a.1, 100.0, 1.0).unwrap();
    store.heartbeat_at(0.5, &a.1, Some(100.1)).unwrap();
    assert_eq!(
        store.session_by_id(&a.0).unwrap().report_rate,
        None,
        "half a second is too short to measure"
    );
    store.heartbeat_at(1.2, &a.1, Some(100.3)).unwrap();
    let rate = store.session_by_id(&a.0).unwrap().report_rate;
    assert!(
        rate.is_some_and(|r| (r - 0.25).abs() < 1e-12),
        "rate {rate:?}"
    );
    store.detach(2.0, &a.1).unwrap();
    assert_eq!(
        store.session_by_id(&a.0).unwrap().report_rate,
        None,
        "a fresh time-stream forgets it"
    );
}

#[test]
fn a_clock_jump_is_not_a_report_rate() {
    let mut store = store();
    let a = session(&mut store, 0.0, "a");
    store.report_anchor(0.0, &a.1, 100.0, 1.0).unwrap();
    store.heartbeat_at(1.0, &a.1, Some(101.0)).unwrap();
    assert_eq!(store.session_by_id(&a.0).unwrap().report_rate, Some(1.0));
    // The client adopts a time 30 s on (a join's catch-up), then runs on at its pace.
    store.heartbeat_at(2.0, &a.1, Some(132.0)).unwrap();
    assert_eq!(
        store.session_by_id(&a.0).unwrap().report_rate,
        None,
        "31 s in 1 s is a jump, not a pace"
    );
    store.heartbeat_at(3.0, &a.1, Some(133.0)).unwrap();
    assert_eq!(
        store.session_by_id(&a.0).unwrap().report_rate,
        Some(1.0),
        "measured again from the jumped report"
    );
}

#[test]
fn a_member_that_leaves_and_returns_settles_afresh() {
    let (mut r, eid) = engaged_rig();
    let alice = (r.alice.1.clone(), r.va.clone(), 1000.0);
    let bob = (r.bob.1.clone(), r.vb.clone(), 1002.5);
    assert!(fly(&mut r, 10, 50, &[alice.clone(), bob.clone()]).is_empty());
    // Carol joins 5 s ahead of bob, flies, warps away (a detach leaves the engagement), and
    // comes back with her clock 4 s behind where it stood.
    let carol = session(&mut r.store, 5.0, "carol");
    let vc = mint_vessel_id();
    let enter = |r: &mut Rig, w: f64| {
        r.store.report_anchor(w, &carol.1, 500.0, 1.0).unwrap();
        r.store.join(w, &carol.1, &r.subspace).unwrap();
        r.store
            .publish(w, &carol.1, live_record(&vc, "carol", 1000.0 + w, 10.0))
            .unwrap();
        r.store
            .candidate(w, &carol.1, &vc, vec![r.va.clone()], false)
            .unwrap();
        r.store
            .candidate(w, &r.alice.1, &r.va, vec![r.vb.clone(), vc.clone()], false)
            .unwrap();
        assert_eq!(r.store.engagements()[0].members.len(), 3, "carol in");
    };
    enter(&mut r, 5.0);
    let first = (carol.1.clone(), vc.clone(), 1007.5);
    assert!(fly(&mut r, 50, 100, &[alice.clone(), bob.clone(), first]).is_empty());
    r.store.detach(10.0, &carol.1).unwrap();
    assert_eq!(r.store.engagements()[0].members.len(), 2, "carol out");
    enter(&mut r, 10.1);
    let back = (carol.1.clone(), vc.clone(), 1003.5);
    let demoted = fly(&mut r, 102, 200, &[alice, bob, back]);
    assert!(demoted.is_empty(), "nobody falls behind: {demoted:?}");
    let lag = r
        .store
        .engagement_lag(19.9, &eid, &carol.0)
        .expect("measured");
    assert!(
        lag.abs() < 0.05,
        "carol's accrued lag after her return: {lag}"
    );
}

#[test]
fn a_deficit_outlives_a_reformed_engagement() {
    let (mut r, _) = engaged_rig();
    let alice = (r.alice.1.clone(), r.va.clone(), 1000.0);
    let bob = (r.bob.1.clone(), r.vb.clone(), 1002.5);
    assert!(fly(&mut r, 10, 100, &[alice.clone(), bob.clone()]).is_empty());
    // Alice loses 1.5 s on bob (her clock stands still for 1.5 / SLOW s of wall), under the
    // budget; then the adjudicator dissolves the engagement and the pair re-forms.
    let frozen = slow(1000.0, 9.9);
    let resume = 9.9 + 1.5 / SLOW;
    let mut w10 = 100;
    while f64::from(w10) / 10.0 < resume {
        let w = f64::from(w10) / 10.0;
        let _ = r
            .store
            .ingest_frame(w, &bob.0, frame(&bob.1, slow(bob.2, w)));
        if w10 % 10 == 0 {
            let _ = r.store.heartbeat_at(w, &alice.0, Some(frozen));
        }
        r.store.evaluate(w);
        w10 += 1;
    }
    assert!(events_named(&r.store.take_events(), "demoted").is_empty());
    let eid = r.store.engagements()[0].id.clone();
    let w = f64::from(w10) / 10.0;
    r.store.dissolve(w, &r.judge.1, "test").unwrap();
    assert!(r.store.engagements().is_empty());
    r.store
        .candidate(w, &r.alice.1, &r.va, vec![r.vb.clone()], false)
        .unwrap();
    r.store
        .candidate(w, &r.bob.1, &r.vb, vec![r.va.clone()], false)
        .unwrap();
    assert_ne!(r.store.engagements()[0].id, eid, "re-formed");
    // Alice runs on from her frozen clock at the slow rate: her 1.5 s deficit stands. A
    // further 1 s lost puts her 2.5 s behind, over the budget.
    let back = frozen - SLOW * w;
    let resume2 = w + 1.0 / SLOW;
    let mut demoted = Vec::new();
    let mut i = w10;
    while demoted.is_empty() && f64::from(i) / 10.0 < resume2 + 5.0 {
        let t = f64::from(i) / 10.0;
        let _ = r
            .store
            .ingest_frame(t, &bob.0, frame(&bob.1, slow(bob.2, t)));
        if t < resume2 {
            if i % 10 == 0 {
                let _ = r.store.heartbeat_at(t, &alice.0, Some(slow(back, w)));
            }
        } else {
            let _ = r
                .store
                .ingest_frame(t, &alice.0, frame(&alice.1, slow(back, t) - 1.0));
        }
        r.store.evaluate(t);
        demoted.extend(events_named(&r.store.take_events(), "demoted"));
        i += 1;
    }
    let ev = demoted
        .first()
        .map(|(_, e)| e.clone())
        .expect("alice is demoted");
    let drift = ev.drift_s.expect("the accrued lag");
    assert!(drift > DRIFT_BUDGET_S, "demoted at {drift} s");
}
