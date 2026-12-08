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
    // time is 1001; bob keeps reporting 1000.5 as wall advances.
    assert!(r
        .store
        .ingest_frame(1.0, &r.bob.1, frame(&r.vb, 1000.5))
        .unwrap()
        .is_ok());
    assert!(r.store.member_drift(1.0, &r.bob.0).unwrap() < DRIFT_BUDGET_S);
    assert!(r
        .store
        .ingest_frame(2.0, &r.bob.1, frame(&r.vb, 1000.6))
        .unwrap()
        .is_ok());
    // At wall 4.0 bob reports 1000.7: derived 1004 − 1000.7 = 3.3 s behind.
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
