use super::*;
use glam::{DQuat, DVec3};

fn member(v: &str) -> EngagementMember {
    EngagementMember {
        vessel_id: v.into(),
        session_id: format!("s-{v}"),
        player: v.into(),
    }
}

fn state(x: f64, stale: f64) -> PresenceState {
    PresenceState {
        position: DVec3::new(x, 0.0, 0.0),
        velocity: DVec3::ZERO,
        attitude: DQuat::IDENTITY,
        angular_velocity: DVec3::ZERO,
        stale,
        frozen: false,
        stamp: 0.0,
    }
}

/// WI 1332 B2: the judge over a member list — one verdict per contact
/// event (latched while overlapping, re-armed once the pair has been apart
/// for `CONTACT_REARM_S`), and never a judgement from a frozen presence or
/// a member whose craft is not yet known.
#[test]
fn judge_members_latches_per_contact_event_and_skips_stale_or_unknown() {
    use sounding_sim::voxel::{Material, Voxel};
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let members = vec![member("v-a"), member("v-b")];
    let mut crafts = HashMap::new();
    crafts.insert("v-a".to_string(), craft.clone());
    crafts.insert("v-b".to_string(), craft.clone());
    // Overlapping and closing.
    let closing = |x: f64, vx: f64| PresenceState {
        position: DVec3::new(x, 0.0, 0.0),
        velocity: DVec3::new(vx, 0.0, 0.0),
        ..state(x, 0.0)
    };
    let touching = vec![
        ("v-a".to_string(), closing(0.0, 2.0)),
        ("v-b".to_string(), closing(0.8, -2.0)),
    ];
    let mut latches = HashMap::new();

    let first = judge_members(&members, &touching, &crafts, &mut latches, 100.0);
    assert_eq!(first.pairs_evaluated, 1);
    assert_eq!(first.pairs_in_contact, 1);
    assert_eq!(first.verdicts.len(), 1, "the contact event is judged once");

    // Still overlapping a moment later: latched, no second verdict.
    let again = judge_members(&members, &touching, &crafts, &mut latches, 100.1);
    assert_eq!(again.pairs_in_contact, 1);
    assert!(again.verdicts.is_empty(), "latched: {:?}", again.verdicts);

    // Apart (no contact) — the latch re-arms only after the interval.
    let apart = vec![
        ("v-a".to_string(), closing(0.0, 2.0)),
        ("v-b".to_string(), closing(50.0, -2.0)),
    ];
    judge_members(&members, &apart, &crafts, &mut latches, 100.2);
    let too_soon = judge_members(&members, &touching, &crafts, &mut latches, 100.3);
    assert!(too_soon.verdicts.is_empty(), "inside the re-arm interval");
    judge_members(&members, &apart, &crafts, &mut latches, 100.4);
    let rearmed = judge_members(
        &members,
        &touching,
        &crafts,
        &mut latches,
        100.4 + CONTACT_REARM_S + 0.1,
    );
    assert_eq!(rearmed.verdicts.len(), 1, "a fresh contact event is judged");

    // A frozen presence is never judged (no verdict from stale data).
    let frozen = vec![
        ("v-a".to_string(), closing(0.0, 2.0)),
        (
            "v-b".to_string(),
            PresenceState {
                frozen: true,
                ..closing(0.8, -2.0)
            },
        ),
    ];
    let mut fresh_latches = HashMap::new();
    let r = judge_members(&members, &frozen, &crafts, &mut fresh_latches, 200.0);
    assert_eq!(r.pairs_evaluated, 0, "frozen ⇒ not evaluated");
    assert!(r.verdicts.is_empty());

    // A member whose craft is unknown yet (record not visible) is skipped.
    let mut one_craft = HashMap::new();
    one_craft.insert("v-a".to_string(), craft);
    let r = judge_members(&members, &touching, &one_craft, &mut fresh_latches, 200.0);
    assert_eq!(r.pairs_evaluated, 0, "unknown craft ⇒ not evaluated");
    assert!(r.verdicts.is_empty());
}

/// WI 1331 B6: the adjudicator's pure verdict — waits inside the window,
/// reports a missing feed after it, fails out-of-range pairs, and times
/// out a silent feed.
#[test]
fn sanity_verdict_waits_then_reports_missing_range_and_timeout() {
    let members = [member("aaaaaaaa"), member("bbbbbbbb")];
    // Within the window with a feed missing: wait.
    let one = [("aaaaaaaa".to_string(), state(0.0, 0.1))];
    assert_eq!(sanity_verdict(&members, &one, 1.0), None);
    // Past the window: the missing feed is named.
    let v = sanity_verdict(&members, &one, SANITY_WINDOW_S + 1.0).unwrap();
    assert!(v.contains("no motion feed from bbbbbbbb"), "{v}");
    // Both present, in range: fine (even inside the window).
    let near = [
        ("aaaaaaaa".to_string(), state(0.0, 0.1)),
        ("bbbbbbbb".to_string(), state(1500.0, 0.1)),
    ];
    assert_eq!(sanity_verdict(&members, &near, 1.0), None);
    // Out of range: named, immediately.
    let far = [
        ("aaaaaaaa".to_string(), state(0.0, 0.1)),
        (
            "bbbbbbbb".to_string(),
            state(SANITY_FACTOR * ENGAGE_RADIUS_M + 1.0, 0.1),
        ),
    ];
    let v = sanity_verdict(&members, &far, 0.5).unwrap();
    assert!(v.contains("not within engagement range"), "{v}");
    // A feed silent past the timeout, after the window: named.
    let silent = [
        ("aaaaaaaa".to_string(), state(0.0, 0.1)),
        (
            "bbbbbbbb".to_string(),
            state(10.0, ADJUDICATOR_FEED_TIMEOUT_S + 0.5),
        ),
    ];
    assert_eq!(
        sanity_verdict(&members, &silent, 1.0),
        None,
        "inside the window: tolerated"
    );
    let v = sanity_verdict(&members, &silent, SANITY_WINDOW_S + 1.0).unwrap();
    assert!(v.contains("timed out"), "{v}");
}
