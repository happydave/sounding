use super::*;
use glam::{DVec2, DVec3};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::orbit::Orbit;
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::sim::CentralBody;
use sounding_sim::vessel::{mint_vessel_id, Fate, VesselRecord};
use sounding_sim::voxel::{Material, Voxel, VoxelCraft};

fn config() -> StoreConfig {
    StoreConfig {
        invite_token: "invite".into(),
        content_identity: None,
        lease_ttl: 30.0,
    }
}

fn open_session(store: &mut UniverseStore, now: f64, player: &str) -> (String, String) {
    store
        .handshake(now, PROTOCOL_VERSION, "invite", player, "content-a")
        .expect("handshake")
}

fn sample_record(stamp: f64) -> VesselRecord {
    let mu = CentralBody::EARTHLIKE.mu;
    let orbit = Orbit::from_state(
        mu,
        DVec2::new(7.0e6, 0.0),
        DVec2::new(0.0, (mu / 7.0e6).sqrt()),
        stamp,
    )
    .expect("bound");
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    VesselRecord::from_rails(
        mint_vessel_id(),
        "Ranger",
        "dave",
        stamp,
        FrameId::CENTRAL_BODY,
        orbit,
        CraftSubgraph::new(
            "starter",
            "Starter",
            WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO),
            craft,
        ),
    )
}

#[test]
fn published_records_carry_the_publishers_subspace() {
    // WI 1202: the server stamps the subspace like it stamps authority —
    // authoritative, race-free (an early publish before the client ever
    // fetched its own id is still stamped), released by a tombstone.
    let mut store = UniverseStore::new(config());
    let (_, token) = open_session(&mut store, 0.0, "alice");
    let record = sample_record(10.0);
    let vessel_id = record.vessel_id.clone();
    store.publish(0.0, &token, record).unwrap();
    let own_subspace = store.registry(0.0)[0].0.subspace.clone();
    let (records, _) = store.fetch_since(0.0, &token, 0).unwrap();
    assert_eq!(records[0].subspace.as_deref(), Some(own_subspace.as_str()));
    // After a detach, the next publish carries the fresh subspace.
    let fresh = store.detach(1.0, &token).unwrap();
    let mut update = sample_record(20.0);
    update.vessel_id = vessel_id.clone();
    store.publish(1.0, &token, update).unwrap();
    let (records, _) = store.fetch_since(1.0, &token, 0).unwrap();
    assert_eq!(records[0].subspace.as_deref(), Some(fresh.as_str()));
    // A tombstone releases the subspace along with authority.
    let mut tomb = sample_record(30.0);
    tomb.vessel_id = vessel_id;
    tomb.fate = Some(Fate::Destroyed);
    store.publish(2.0, &token, tomb).unwrap();
    let (records, _) = store.fetch_since(2.0, &token, 0).unwrap();
    assert!(records[0].is_tombstone());
    assert_eq!(records[0].subspace, None);
}

#[test]
fn handshake_creates_singleton_subspaces() {
    // WI 1201 B1: one fresh subspace per session; M1-shaped usage is the
    // singleton special case.
    let mut store = UniverseStore::new(config());
    let (a_id, _) = open_session(&mut store, 0.0, "alice");
    let (b_id, _) = open_session(&mut store, 0.0, "bob");
    assert_eq!(store.subspace_count(), 2);
    let subs = store.subspaces(0.0);
    let members: Vec<&str> = subs
        .iter()
        .flat_map(|(sub, _)| sub.members.iter().map(String::as_str))
        .collect();
    assert!(members.contains(&a_id.as_str()) && members.contains(&b_id.as_str()));
    assert!(subs
        .iter()
        .all(|(sub, t)| sub.members.len() == 1 && t.is_none()));
}

#[test]
fn detach_yields_an_unanchored_fresh_subspace_and_drops_the_empty_one() {
    // WI 1201 B3, revised WI 1202: the fresh subspace is unanchored — the
    // client's next report declares its clock (the server never invents a
    // time claim), so the detach-then-anchor warp flow is always legal
    // even when the client's clock lags the server's extrapolation.
    let mut store = UniverseStore::new(config());
    let (_, token) = open_session(&mut store, 0.0, "alice");
    store.report_anchor(10.0, &token, 1000.0, 2.0).unwrap();
    let new_id = store.detach(20.0, &token).expect("detach");
    assert_eq!(store.subspace_count(), 1, "old singleton dropped");
    let subs = store.subspaces(20.0);
    assert_eq!(subs[0].0.id, new_id);
    assert!(subs[0].0.anchor.is_none(), "fresh subspace is unanchored");
    // The warp flow: an anchor marginally *behind* the old stream's
    // extrapolation (the client's real clock) is legal in the fresh
    // subspace — the exact case the derived-time carry broke (B5).
    store
        .report_anchor(20.5, &token, 1019.0, 100.0)
        .expect("post-detach warp anchor, slightly behind the old derivation");
    assert_eq!(store.subspaces(20.5)[0].1, Some(1019.0));
    // Anchorless detach is legal too (fresh id, no anchor).
    let (_, t2) = open_session(&mut store, 20.0, "bob");
    let fresh = store.detach(21.0, &t2).expect("anchorless detach");
    assert!(store
        .subspaces(21.0)
        .iter()
        .any(|(s, t)| s.id == fresh && t.is_none()));
}

#[test]
fn join_moves_membership_forward_only() {
    // WI 1201 B4: sync-forward join; backward typed-rejected; idempotent
    // self-join; unknown target 404-class; anchorless requester rejected.
    let mut store = UniverseStore::new(config());
    let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
    let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
    store.report_anchor(0.0, &a_token, 5000.0, 1.0).unwrap();
    store.report_anchor(0.0, &b_token, 1000.0, 1.0).unwrap();
    let a_sub = store.registry(0.0)[0].0.subspace.clone();
    let (a_sub, b_sub) = {
        let reg = store.registry(0.0);
        let find = |id: &str| {
            reg.iter()
                .find(|(s, _)| s.id == id)
                .map(|(s, _)| s.subspace.clone())
                .unwrap()
        };
        let _ = a_sub;
        (find(&a_id), find(&b_id))
    };
    // Behind-target join rejected: Alice (5000) → Bob's subspace (1000).
    let err = store.join(1.0, &a_token, &b_sub).unwrap_err();
    assert!(matches!(err, StoreError::JoinBehindTarget { .. }));
    assert!(err.msg().contains("sync-forward"));
    // Forward join lands: Bob (1000) → Alice's subspace (5000).
    let (joined, t, rate) = store.join(1.0, &b_token, &a_sub).expect("forward join");
    assert_eq!(joined, a_sub);
    assert_eq!(t, 5001.0); // 5000 + 1·1
    assert_eq!(rate, 1.0);
    assert_eq!(store.subspace_count(), 1, "Bob's emptied subspace dropped");
    assert_eq!(store.subspaces(1.0)[0].0.members.len(), 2);
    // Self-join is an idempotent success.
    let (again, _, _) = store.join(2.0, &b_token, &a_sub).expect("self-join");
    assert_eq!(again, a_sub);
    assert_eq!(store.subspaces(2.0)[0].0.members.len(), 2);
    // Unknown subspace.
    assert_eq!(
        store.join(2.0, &b_token, "nope").unwrap_err(),
        StoreError::UnknownSubspace
    );
    // Anchorless requester cannot validate forwardness.
    let (_, c_token) = open_session(&mut store, 2.0, "carol");
    assert_eq!(
        store.join(2.0, &c_token, &a_sub).unwrap_err(),
        StoreError::NoAnchor
    );
}

#[test]
fn shared_subspace_rejects_rate_change_until_detach() {
    // WI 1201 B2: warp is divergence, and divergence is detach.
    let mut store = UniverseStore::new(config());
    let (_, a_token) = open_session(&mut store, 0.0, "alice");
    let (_, b_token) = open_session(&mut store, 0.0, "bob");
    store.report_anchor(0.0, &a_token, 1000.0, 1.0).unwrap();
    store.report_anchor(0.0, &b_token, 500.0, 1.0).unwrap();
    let a_sub = store.registry(0.0)[0].0.subspace.clone();
    let a_sub = {
        let reg = store.registry(0.0);
        let _ = a_sub;
        reg.iter()
            .find(|(s, _)| s.player == "alice")
            .unwrap()
            .0
            .subspace
            .clone()
    };
    store.join(1.0, &b_token, &a_sub).expect("join forward");
    // Same-rate forward re-anchor stays legal (drift correction)...
    store
        .report_anchor(2.0, &b_token, 1010.0, 1.0)
        .expect("same rate");
    // ...but a rate change inside the shared subspace is DetachFirst.
    let err = store
        .report_anchor(3.0, &b_token, 1020.0, 100.0)
        .unwrap_err();
    assert_eq!(
        err,
        StoreError::DetachFirst {
            current: 1.0,
            reported: 100.0
        }
    );
    assert!(err.msg().contains("detach first"));
    // After detaching, the same report is legal.
    store.detach(4.0, &b_token).expect("detach");
    store
        .report_anchor(5.0, &b_token, 1020.0, 100.0)
        .expect("post-detach warp");
}

#[test]
fn lease_expiry_prunes_subspace_membership() {
    // WI 1201 B6: expiry composes — shared subspaces keep survivors,
    // emptied singletons drop.
    let mut store = UniverseStore::new(config());
    let (_, a_token) = open_session(&mut store, 0.0, "alice");
    let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
    let (_, c_token) = open_session(&mut store, 0.0, "carol");
    store.report_anchor(0.0, &a_token, 100.0, 1.0).unwrap();
    store.report_anchor(0.0, &b_token, 50.0, 1.0).unwrap();
    let a_sub = {
        let reg = store.registry(0.0);
        reg.iter()
            .find(|(s, _)| s.player == "alice")
            .unwrap()
            .0
            .subspace
            .clone()
    };
    store.join(1.0, &b_token, &a_sub).expect("join");
    assert_eq!(store.subspace_count(), 2); // shared + carol's singleton
                                           // Alice and Carol idle out; Bob stays active.
    store.heartbeat(15.0, &b_token).unwrap();
    store.sweep(40.0);
    assert_eq!(store.subspace_count(), 1, "carol's singleton dropped");
    let subs = store.subspaces(40.0);
    assert_eq!(subs[0].0.id, a_sub, "the shared subspace survives");
    assert_eq!(subs[0].0.members, vec![b_id], "only the survivor remains");
    let _ = c_token;
}

#[test]
fn handshake_validates_version_invite_and_content_and_adopts_first_identity() {
    let mut store = UniverseStore::new(config());
    // Wrong protocol version: error names both versions.
    let err = store
        .handshake(0.0, PROTOCOL_VERSION + 1, "invite", "p", "content-a")
        .unwrap_err();
    assert_eq!(
        err,
        StoreError::ProtocolMismatch(PROTOCOL_VERSION + 1, PROTOCOL_VERSION)
    );
    assert!(err.msg().contains(&PROTOCOL_VERSION.to_string()));
    // Wrong invite token.
    assert_eq!(
        store
            .handshake(0.0, PROTOCOL_VERSION, "wrong", "p", "content-a")
            .unwrap_err(),
        StoreError::BadInvite
    );
    // First success pins the (unconfigured) content identity...
    assert!(store.content_identity().is_none());
    let (id, token) = open_session(&mut store, 0.0, "alice");
    assert_ne!(id, token, "public id and secret token are distinct");
    assert_eq!(store.content_identity(), Some("content-a"));
    // ...and a mismatching later client is rejected, naming both.
    let err = store
        .handshake(1.0, PROTOCOL_VERSION, "invite", "q", "content-b")
        .unwrap_err();
    assert!(matches!(err, StoreError::ContentMismatch(..)));
    assert!(err.msg().contains("content-a") && err.msg().contains("content-b"));
}

#[test]
fn leases_renew_on_activity_and_expiry_releases_locks_and_invalidates_the_token() {
    let mut store = UniverseStore::new(config());
    let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
    let (_b_id, b_token) = open_session(&mut store, 0.0, "bob");
    let record = sample_record(10.0);
    let vessel_id = record.vessel_id.clone();
    store.publish(0.0, &a_token, record).expect("publish");
    // Activity at half-TTL keeps Alice alive past the original TTL window;
    // Bob heartbeats regularly throughout.
    store.heartbeat(15.0, &a_token).expect("renewal");
    store.heartbeat(25.0, &b_token).expect("bob");
    store.heartbeat(40.0, &a_token).expect("alice alive at 40");
    store.heartbeat(50.0, &b_token).expect("bob");
    store.heartbeat(75.0, &b_token).expect("bob");
    // Bob catches up fully before the expiry (the WI 1220 re-sequencing
    // assertion below needs a drained cursor).
    let (_, caught_up) = store.fetch_since(75.0, &b_token, 0).expect("drain");
    // The sweep at t=80 (router entry in real traffic) expires the now-idle
    // Alice (last seen 40, TTL 30): her lock releases, the record stands.
    store.sweep(80.0);
    store.heartbeat(80.0, &b_token).expect("bob alive");
    // WI 1220: the expiry's release re-sequences the record — a caught-up
    // client's next diff carries the now-unheld record.
    let (delta, _) = store
        .fetch_since(80.0, &b_token, caught_up)
        .expect("post-expiry diff");
    assert_eq!(delta.len(), 1, "expiry release re-sequenced");
    assert_eq!(delta[0].authority, None);
    let (records, _) = store.fetch_since(80.0, &b_token, 0).expect("fetch");
    assert_eq!(records.len(), 1);
    assert_eq!(records[0].vessel_id, vessel_id);
    assert_eq!(
        records[0].authority, None,
        "expired lease released the lock"
    );
    assert!(
        !records[0].is_tombstone(),
        "the last published record stands"
    );
    // Alice's token is dead; she must re-handshake.
    assert_eq!(
        store.heartbeat(81.0, &a_token).unwrap_err(),
        StoreError::Unauthorized
    );
    let _ = a_id;
}

#[test]
fn anchors_derive_current_time_and_reject_backward_sync() {
    let mut store = UniverseStore::new(config());
    let (_, token) = open_session(&mut store, 0.0, "alice");
    // Anchor at universe time 1000, rate 100 (warp), reported at now=10.
    store.report_anchor(10.0, &token, 1000.0, 100.0).unwrap();
    let reg = store.registry(20.0);
    assert_eq!(reg.len(), 1);
    // 10 wall-seconds later at rate 100 => 1000 + 1000.
    assert_eq!(reg[0].1, Some(2000.0));
    // Pause (rate 0) at the derived moment: time stands still.
    store.report_anchor(20.0, &token, 2000.0, 0.0).unwrap();
    assert_eq!(store.registry(44.0)[0].1, Some(2000.0));
    // Backward report is causality-rejected, naming both times (within the
    // lease window: last activity 20, TTL 30).
    let err = store.report_anchor(45.0, &token, 500.0, 1.0).unwrap_err();
    assert_eq!(
        err,
        StoreError::BackwardSync {
            reported: 500.0,
            previous: 2000.0
        }
    );
    assert!(err.msg().contains("500") && err.msg().contains("2000"));
}

#[test]
fn publish_enforces_authority_stamps_hygiene_and_cursor_semantics() {
    let mut store = UniverseStore::new(config());
    let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
    let (_b_id, b_token) = open_session(&mut store, 0.0, "bob");

    // First publish grants the publisher authority.
    let record = sample_record(10.0);
    let vessel_id = record.vessel_id.clone();
    let c1 = store.publish(1.0, &a_token, record.clone()).unwrap();
    assert_eq!(c1, 1);
    let (fetched, cursor) = store.fetch_since(1.0, &a_token, 0).unwrap();
    assert_eq!(cursor, 1);
    assert_eq!(fetched[0].authority.as_deref(), Some(a_id.as_str()));

    // A second session cannot write the held vessel.
    let mut update = record.clone();
    update.stamp = 20.0;
    assert_eq!(
        store.publish(2.0, &b_token, update.clone()).unwrap_err(),
        StoreError::NotAuthority
    );
    // Rejected writes do not advance the cursor.
    assert_eq!(store.status_counts().2, 1);

    // Stale stamp rejected (no past edits).
    let mut stale = record.clone();
    stale.stamp = 5.0;
    assert!(matches!(
        store.publish(3.0, &a_token, stale).unwrap_err(),
        StoreError::StaleStamp { .. }
    ));

    // R4: a non-finite motion value is rejected.
    let mut bad = record.clone();
    if let sounding_sim::vessel::MotionState::Conic { orbit, .. } = &mut bad.motion {
        orbit.semi_major_axis = f64::NAN;
    }
    bad.stamp = 30.0;
    assert_eq!(
        store.publish(4.0, &a_token, bad).unwrap_err(),
        StoreError::NonFinite
    );

    // The holder updates; newest-per-vessel stays bounded (one row).
    let c2 = store.publish(5.0, &a_token, update).unwrap();
    assert_eq!(c2, 2);
    let (all, _) = store.fetch_since(5.0, &a_token, 0).unwrap();
    assert_eq!(all.len(), 1, "one current record per vessel");
    assert_eq!(all[0].stamp, 20.0);

    // Fetch-since returns exactly the delta.
    let (none, c) = store.fetch_since(5.0, &a_token, c2).unwrap();
    assert!(none.is_empty());
    assert_eq!(c, c2);

    // Tombstone: terminal, releases authority, is fetchable as the delta.
    let mut tomb = sample_record(25.0);
    tomb.vessel_id = vessel_id.clone();
    tomb.fate = Some(Fate::Destroyed);
    let c3 = store.publish(6.0, &a_token, tomb).unwrap();
    let (delta, _) = store.fetch_since(6.0, &b_token, c2).unwrap();
    assert_eq!(delta.len(), 1);
    assert!(delta[0].is_tombstone());
    assert_eq!(delta[0].authority, None, "tombstone releases authority");
    // Writes after the tombstone are rejected: terminal means terminal.
    let mut after = sample_record(40.0);
    after.vessel_id = vessel_id;
    assert_eq!(
        store.publish(7.0, &a_token, after).unwrap_err(),
        StoreError::Tombstoned
    );
    let _ = c3;
}

#[test]
fn future_records_are_invisible_to_past_observers() {
    let mut store = UniverseStore::new(config());
    let (_, token) = open_session(&mut store, 0.0, "alice");
    let record = sample_record(1000.0);
    store.publish(0.0, &token, record).unwrap();
    // An observer at t=500 (behind the stamp) does not see the vessel...
    assert!(store.visible_records(500.0).is_empty());
    // ...an observer at/past the stamp does (sync forward ⇒ it appears).
    assert_eq!(store.visible_records(1000.0).len(), 1);
    assert_eq!(store.visible_records(2000.0).len(), 1);
}

#[test]
fn handoff_release_claim_transfer_with_the_causality_guard() {
    let mut store = UniverseStore::new(config());
    let (_a_id, a_token) = open_session(&mut store, 0.0, "alice");
    let (b_id, b_token) = open_session(&mut store, 0.0, "bob");

    let record = sample_record(1000.0);
    let vessel_id = record.vessel_id.clone();
    store.publish(0.0, &a_token, record).unwrap();

    // Claim while held is rejected.
    store.report_anchor(0.0, &b_token, 2000.0, 1.0).unwrap();
    assert_eq!(
        store.claim(1.0, &b_token, &vessel_id).unwrap_err(),
        StoreError::AlreadyHeld
    );

    // Alice releases; the record stands, unheld.
    store.release(2.0, &a_token, &vessel_id).unwrap();

    // A claimant with no anchor is rejected; a claimant behind the record
    // stamp is rejected by the causality guard (sync forward first).
    let (_c_id, c_token) = open_session(&mut store, 2.0, "carol");
    assert_eq!(
        store.claim(3.0, &c_token, &vessel_id).unwrap_err(),
        StoreError::NoAnchor
    );
    store.report_anchor(3.0, &c_token, 500.0, 1.0).unwrap();
    assert!(matches!(
        store.claim(3.0, &c_token, &vessel_id).unwrap_err(),
        StoreError::ClaimBehindRecord { .. }
    ));
    // Carol syncs forward (anchor ahead of the stamp) and claims.
    store.report_anchor(4.0, &c_token, 1500.0, 1.0).unwrap();
    store
        .claim(4.0, &c_token, &vessel_id)
        .expect("claim after sync");

    // Carol can now publish; Bob cannot.
    let mut update = sample_record(1600.0);
    update.vessel_id = vessel_id.clone();
    assert_eq!(
        store.publish(5.0, &b_token, update.clone()).unwrap_err(),
        StoreError::NotAuthority
    );
    store
        .publish(5.0, &c_token, update)
        .expect("holder publishes");

    // Transfer to a target behind the stamp is rejected; to a synced
    // target it lands atomically.
    store.report_anchor(6.0, &b_token, 2000.0, 1.0).unwrap();
    store
        .transfer(6.0, &c_token, &vessel_id, &b_id)
        .expect("transfer to synced target");
    let (records, _) = store.fetch_since(6.0, &b_token, 0).unwrap();
    assert_eq!(records[0].authority.as_deref(), Some(b_id.as_str()));
}

/// WI 1220 (live-probe finding): a lock op is a record change — it must
/// re-sequence the record into the diff stream, or every already-caught-up
/// client keeps the stale holder forever.
#[test]
fn lock_ops_resequence_into_the_diff_stream() {
    let mut store = UniverseStore::new(config());
    let (a_id, a_token) = open_session(&mut store, 0.0, "alice");
    let (b_id, b_token) = open_session(&mut store, 0.0, "bob");
    store.report_anchor(0.0, &a_token, 2000.0, 1.0).unwrap();
    store.report_anchor(0.0, &b_token, 2000.0, 1.0).unwrap();

    let record = sample_record(1000.0);
    let vessel_id = record.vessel_id.clone();
    store.publish(0.0, &a_token, record).unwrap();

    // Bob catches up fully; the cursor is drained.
    let (_, cursor) = store.fetch_since(1.0, &b_token, 0).unwrap();
    let (empty, cursor) = store.fetch_since(1.0, &b_token, cursor).unwrap();
    assert!(empty.is_empty(), "caught up");

    // Release: the next diff carries the unheld record (same stamp).
    store.release(2.0, &a_token, &vessel_id).unwrap();
    let (delta, cursor) = store.fetch_since(2.0, &b_token, cursor).unwrap();
    assert_eq!(delta.len(), 1, "release re-sequenced");
    assert_eq!(delta[0].vessel_id, vessel_id);
    assert_eq!(delta[0].authority, None);
    assert_eq!(delta[0].stamp, 1000.0, "the last record stands");

    // Claim: the next diff carries the new holder.
    store.claim(3.0, &b_token, &vessel_id).unwrap();
    let (delta, cursor) = store.fetch_since(3.0, &b_token, cursor).unwrap();
    assert_eq!(delta.len(), 1, "claim re-sequenced");
    assert_eq!(delta[0].authority.as_deref(), Some(b_id.as_str()));

    // Transfer: likewise.
    store.transfer(4.0, &b_token, &vessel_id, &a_id).unwrap();
    let (delta, _) = store.fetch_since(4.0, &b_token, cursor).unwrap();
    assert_eq!(delta.len(), 1, "transfer re-sequenced");
    assert_eq!(delta[0].authority.as_deref(), Some(a_id.as_str()));
}

/// WI 1221: the FTL story at the store level — export mints the artifact
/// and leaves a causally-correct departure marker; import registers
/// id-stable under the handshake discipline and the causality guard; a
/// round trip supersedes the origin's marker; a stale artifact does not.
#[test]
fn export_and_import_walk_the_ftl_story() {
    // -- Universe A ------------------------------------------------------
    let mut a = UniverseStore::new(config());
    let (_alice_id, alice) = open_session(&mut a, 0.0, "alice");
    let (_bob_id, bob) = open_session(&mut a, 0.0, "bob");
    a.report_anchor(0.0, &alice, 2000.0, 1.0).unwrap();
    let record = sample_record(1000.0);
    let vessel_id = record.vessel_id.clone();
    a.publish(0.0, &alice, record).unwrap();
    let (_, caught_up) = a.fetch_since(0.0, &bob, 0).unwrap();

    // Export guards: unknown vessel, non-holder, no anchor.
    assert_eq!(
        a.export(1.0, &alice, "nope").unwrap_err(),
        StoreError::UnknownVessel
    );
    assert_eq!(
        a.export(1.0, &bob, &vessel_id).unwrap_err(),
        StoreError::NoAnchor,
        "bob never anchored"
    );
    a.report_anchor(1.0, &bob, 2000.0, 1.0).unwrap();
    assert_eq!(
        a.export(1.0, &bob, &vessel_id).unwrap_err(),
        StoreError::NotAuthority
    );

    // The export: artifact carries the traveling state; the row becomes a
    // re-sequenced departure marker.
    let artifact = a.export(2.0, &alice, &vessel_id).expect("export");
    assert_eq!(artifact.protocol_version, PROTOCOL_VERSION);
    assert_eq!(artifact.content_identity, "content-a");
    assert!(artifact.departed_at >= 2000.0);
    assert_eq!(artifact.record.vessel_id, vessel_id);
    assert_eq!(artifact.record.stamp, 1000.0, "the record's own stamp");
    assert_eq!(artifact.record.authority, None);
    assert_eq!(artifact.record.subspace, None);
    assert!(!artifact.record.is_tombstone());
    let (delta, _) = a.fetch_since(2.0, &bob, caught_up).unwrap();
    assert_eq!(delta.len(), 1, "departure re-sequenced");
    assert_eq!(delta[0].fate, Some(Fate::Departed));
    assert_eq!(delta[0].stamp, artifact.departed_at);
    assert_eq!(delta[0].authority, None);
    // Departed is terminal here: no writes, no claims, no re-export.
    assert_eq!(
        a.claim(3.0, &bob, &vessel_id).unwrap_err(),
        StoreError::Tombstoned
    );
    assert_eq!(
        a.export(3.0, &alice, &vessel_id).unwrap_err(),
        StoreError::Tombstoned
    );

    // -- Universe B ------------------------------------------------------
    let mut b = UniverseStore::new(config());
    let (carol_id, carol) = open_session(&mut b, 0.0, "carol");
    assert_eq!(
        b.import(1.0, &carol, artifact.clone()).unwrap_err(),
        StoreError::NoAnchor
    );
    b.report_anchor(1.0, &carol, 500.0, 1.0).unwrap();
    assert!(matches!(
        b.import(1.0, &carol, artifact.clone()).unwrap_err(),
        StoreError::ImportBehindStamp { .. }
    ));
    // Artifact validation: version and content are the handshake
    // discipline applied at the door; a dead vessel does not travel.
    b.report_anchor(2.0, &carol, 2500.0, 1.0).unwrap();
    let mut wrong_version = artifact.clone();
    wrong_version.protocol_version = PROTOCOL_VERSION - 1;
    assert!(matches!(
        b.import(2.0, &carol, wrong_version).unwrap_err(),
        StoreError::ProtocolMismatch(..)
    ));
    let mut wrong_content = artifact.clone();
    wrong_content.content_identity = "content-z".into();
    assert!(matches!(
        b.import(2.0, &carol, wrong_content).unwrap_err(),
        StoreError::ContentMismatch(..)
    ));
    let mut dead = artifact.clone();
    dead.record.fate = Some(Fate::Destroyed);
    assert_eq!(
        b.import(2.0, &carol, dead).unwrap_err(),
        StoreError::Tombstoned
    );

    // The arrival: id-stable, held by the importer, in her subspace.
    b.import(3.0, &carol, artifact.clone()).expect("import");
    let (records, _) = b.fetch_since(3.0, &carol, 0).unwrap();
    let arrived = records.iter().find(|r| r.vessel_id == vessel_id).unwrap();
    assert_eq!(arrived.authority.as_deref(), Some(carol_id.as_str()));
    assert!(arrived.subspace.is_some());
    assert_eq!(arrived.stamp, 1000.0);
    assert_eq!(
        arrived.structure, artifact.record.structure,
        "the craft subgraph travels intact"
    );
    // A second import of the same id is a collision (the row is live).
    assert_eq!(
        b.import(4.0, &carol, artifact.clone()).unwrap_err(),
        StoreError::ImportCollision
    );

    // -- The round trip --------------------------------------------------
    // Carol flies on (a later record in B), then departs back to A.
    let mut update = sample_record(2600.0);
    update.vessel_id = vessel_id.clone();
    b.report_anchor(5.0, &carol, 2700.0, 1.0).unwrap();
    b.publish(5.0, &carol, update).unwrap();
    let returning = b.export(6.0, &carol, &vessel_id).expect("export back");
    assert_eq!(returning.record.stamp, 2600.0);
    // A stale artifact (the original, stamp 1000) cannot re-enter A over
    // its departure marker (stamped ≥ 2000).
    let (_dave_id, dave) = open_session(&mut a, 4.0, "dave");
    a.report_anchor(4.0, &dave, 3000.0, 1.0).unwrap();
    assert!(matches!(
        a.import(4.0, &dave, artifact).unwrap_err(),
        StoreError::ImportBehindDeparture { .. }
    ));
    // The genuine return supersedes the marker: the vessel is back, alive,
    // held by its importer.
    a.import(5.0, &dave, returning).expect("return import");
    let (records, _) = a.fetch_since(5.0, &dave, 0).unwrap();
    let returned = records.iter().find(|r| r.vessel_id == vessel_id).unwrap();
    assert!(!returned.is_tombstone(), "the departure marker superseded");
    assert_eq!(returned.stamp, 2600.0);
}

#[test]
fn restart_from_vessels_restores_records_clears_authority_and_resequences() {
    let mut store = UniverseStore::new(config());
    let (_, token) = open_session(&mut store, 0.0, "alice");
    let r1 = sample_record(10.0);
    let r2 = sample_record(20.0);
    store.publish(0.0, &token, r1.clone()).unwrap();
    store.publish(1.0, &token, r2.clone()).unwrap();
    let saved = store.vessels();
    assert_eq!(saved.len(), 2);
    assert!(saved.iter().all(|r| r.authority.is_some()));

    let restored = UniverseStore::from_vessels(config(), saved.clone());
    let vessels = restored.vessels();
    assert_eq!(vessels.len(), 2);
    assert!(
        vessels.iter().all(|r| r.authority.is_none()),
        "sessions did not survive the restart; authority cleared (R5)"
    );
    // Everything else round-trips exactly.
    for (a, b) in vessels.iter().zip(saved.iter()) {
        let mut expect = b.clone();
        expect.authority = None;
        assert_eq!(a, &expect);
    }
    assert_eq!(restored.status_counts().2, 2, "records freshly sequenced");
}
