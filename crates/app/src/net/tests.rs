use super::*;
use bevy::math::DVec3;
use sounding_sim::voxel::VoxelCraft;

fn row(id: &str, ahead: Option<f64>, ours: bool) -> SubspaceTelemetry {
    SubspaceTelemetry {
        subspace_id: id.into(),
        universe_time: ahead.map(|a| 1000.0 + a),
        rate: Some(1.0),
        ahead_s: ahead,
        members: vec![],
        ours,
        member_drift: None,
        engagement_id: None,
    }
}

/// WI 1203: the J-key target pick — nearest strictly-ahead, never ours,
/// never a guess on anchorless rows.
#[test]
fn nearest_ahead_picks_the_gentlest_forward_jump() {
    // Ours and behind rows are never picked; the least-ahead wins.
    let rows = vec![
        row("ours", Some(50.0), true),
        row("behind", Some(-30.0), false),
        row("far", Some(500.0), false),
        row("near", Some(20.0), false),
        row("anchorless", None, false),
    ];
    assert_eq!(nearest_ahead(&rows).unwrap().subspace_id, "near");
    // Nothing ahead ⇒ None.
    let none = vec![row("ours", Some(1.0), true), row("b", Some(-2.0), false)];
    assert!(nearest_ahead(&none).is_none());
    assert!(nearest_ahead(&[]).is_none());
}

/// WI 1203: the rails scope — joins allowed while held on the pad (the
/// session is `Launch` phase *before* release — the director's spawn
/// test's own assertion, which the first cut of this gate missed and the
/// B7 live probe caught) and in recovery; refused once released and
/// flying.
#[test]
fn join_gate_is_rails_scoped() {
    // Parked: pad held, phase already Launch — allowed.
    assert!(join_allowed(Phase::Launch, false));
    assert!(join_allowed(Phase::Build, false));
    // Released and flying — refused.
    assert!(!join_allowed(Phase::Launch, true));
    assert!(!join_allowed(Phase::Flight, true));
    // Recovered — allowed (rails again).
    assert!(join_allowed(Phase::Recovery, true));
}

/// WI 1203: the panel body — rows render with ours marked, sparse fields
/// degrade, the notice and hint lines appear.
#[test]
fn panel_text_renders_rows_notice_and_hint() {
    let rows = vec![SubspaceTelemetry {
        subspace_id: "abcdef1234".into(),
        universe_time: Some(1500.0),
        rate: Some(100.0),
        ahead_s: Some(320.0),
        members: vec!["alice".into()],
        ours: true,
        member_drift: None,
        engagement_id: None,
    }];
    let s = panel_text(Some(&rows), &[], "joined!");
    assert!(s.contains("abcdef12") && s.contains("t=1500s") && s.contains("100x"));
    assert!(s.contains("+320s") && s.contains("[alice]") && s.contains("<< OURS"));
    assert!(s.contains("joined!") && s.contains("J join nearest-ahead"));
    assert!(!s.contains("VESSELS"), "no vessels section when empty");
    let empty = panel_text(None, &[], "");
    assert!(empty.contains("(not connected)") && !empty.contains("  \n"));
}

/// WI 1220: holder rendering — player name via the registry map, short
/// session id unmapped, "unheld" when authority is absent.
#[test]
fn holder_display_maps_names_and_degrades() {
    let names = vec![("sess-1234567890".to_string(), "bob".to_string())];
    assert_eq!(holder_display(Some("sess-1234567890"), &names), "bob");
    assert_eq!(
        holder_display(Some("sess-unknown-xyz"), &names),
        "session sess-unk"
    );
    assert_eq!(holder_display(None, &names), "unheld");
}

/// WI 1220: the label suffix appears only for a non-owner holder.
#[test]
fn label_suffix_only_for_foreign_holders() {
    let names = vec![
        ("s-alice".to_string(), "alice".to_string()),
        ("s-bob".to_string(), "bob".to_string()),
    ];
    // Held by the owner: quiet.
    assert_eq!(label_holder_suffix("alice", Some("s-alice"), &names), None);
    // Held by someone else: announced.
    assert_eq!(
        label_holder_suffix("alice", Some("s-bob"), &names),
        Some("held by bob".to_string())
    );
    // Unheld: quiet.
    assert_eq!(label_holder_suffix("alice", None, &names), None);
}

/// WI 1220: the panel's vessels section — one line per ghost with the
/// holder rendered, and the section header only when rows exist.
#[test]
fn panel_vessels_section_renders_holders() {
    let names = vec![("s-bob".to_string(), "bob".to_string())];
    let peers = vec![PeerTelemetry {
        vessel_id: "v-1".into(),
        name: "Ranger".into(),
        player: "alice".into(),
        live: false,
        stamp: 10.0,
        stale: 0.0,
        authority: Some("s-bob".into()),
    }];
    let lines = vessel_lines(&peers, &names);
    assert_eq!(lines.len(), 1);
    assert!(lines[0].contains("Ranger") && lines[0].contains("alice"));
    assert!(lines[0].contains("bob"));
    let s = panel_text(None, &lines, "");
    assert!(s.contains("VESSELS") && s.contains("Ranger"));
}

/// WI 1202: the registry snapshot → telemetry rows mapping (pure); WI 1331
/// adds per-member drift and the engagement id.
#[test]
fn subspace_rows_map_ahead_ours_drift_and_engagement() {
    use sounding_netclient::{MemberView, RegistryView, SubspaceView};
    let reg = RegistryView {
        subspaces: vec![
            SubspaceView {
                id: "a".into(),
                universe_time: Some(1500.0),
                rate: Some(100.0),
                members: vec![MemberView {
                    session_id: "s1".into(),
                    player: "alice".into(),
                    drift_s: Some(0.4),
                }],
                engagement_id: Some("e-1".into()),
            },
            SubspaceView {
                id: "b".into(),
                universe_time: None,
                rate: None,
                members: vec![],
                engagement_id: None,
            },
        ],
        sessions: vec![],
    };
    let rows = subspace_rows(&reg, Some("a"), 1000.0);
    assert_eq!(rows.len(), 2);
    assert!(rows[0].ours && !rows[1].ours);
    assert_eq!(rows[0].ahead_s, Some(500.0));
    assert_eq!(rows[0].members, vec!["alice".to_string()]);
    assert_eq!(rows[1].ahead_s, None, "anchorless: never a guess");
    assert_eq!(rows[0].engagement_id.as_deref(), Some("e-1"));
    let drift = rows[0].member_drift.as_ref().unwrap();
    assert_eq!(drift[0].player, "alice");
    assert_eq!(drift[0].drift_s, Some(0.4));
    // Member labels carry the drift suffix only when measurable + notable.
    assert_eq!(member_labels(&rows[0]), vec!["alice(+0.4s)".to_string()]);
    let mut quiet = rows[0].clone();
    quiet.member_drift = Some(vec![MemberDrift {
        player: "alice".into(),
        drift_s: Some(0.01),
    }]);
    assert_eq!(member_labels(&quiet), vec!["alice".to_string()]);
    let s = panel_text(Some(&rows), &[], "");
    assert!(s.contains("*engaged*") && s.contains("alice(+0.4s)"));
}

// The pure B3 mapping: flight parts → the record we publish.
#[test]
fn assemble_record_maps_state_and_identity() {
    let pos = DVec3::new(1.0, 6.36e6, -2.0);
    let voxels = VoxelCraft::new(1.0);
    let record = assemble_record_parts(
        "first-flight",
        "First Flight",
        pos,
        &voxels,
        42.5,
        "vessel-1",
        "dave",
        false,
        None,
    );
    assert_eq!(record.vessel_id, "vessel-1");
    assert_eq!(record.owner, "dave");
    assert_eq!(record.stamp, 42.5);
    assert!(!record.live && record.fate.is_none());
    assert_eq!(
        record.structure.vessel_id.as_deref(),
        Some("vessel-1"),
        "instance id rides the subgraph"
    );
    match record.motion {
        sounding_sim::vessel::MotionState::SurfaceFix { position } => {
            assert_eq!(position.pos, pos);
            assert_eq!(position.frame, FrameId::CENTRAL_BODY);
        }
        _ => panic!("a scenario craft records a surface fix"),
    }

    let live = assemble_record_parts("s", "S", pos, &voxels, 50.0, "vessel-1", "dave", true, None);
    assert!(live.live);
    let tomb = assemble_record_parts(
        "s",
        "S",
        pos,
        &voxels,
        60.0,
        "vessel-1",
        "dave",
        false,
        Some(Fate::Destroyed),
    );
    assert!(tomb.is_tombstone());
}

/// WI 1331: the frame assembly — stamp = elapsed, central-body frame,
/// attitude as xyzw (the order the presence store decodes).
#[test]
fn assemble_frame_maps_kinematics_and_attitude_order() {
    let q = DQuat::from_axis_angle(DVec3::Y, 0.5);
    let f = assemble_frame_parts(
        "v-1",
        12.5,
        DVec3::new(1.0, 2.0, 3.0),
        DVec3::new(4.0, 5.0, 6.0),
        q,
        DVec3::new(0.0, 0.1, 0.0),
    );
    assert_eq!(f.vessel_id, "v-1");
    assert_eq!(f.stamp, 12.5);
    assert_eq!(f.frame, FrameId::CENTRAL_BODY);
    assert_eq!(f.position, [1.0, 2.0, 3.0]);
    assert_eq!(f.velocity, [4.0, 5.0, 6.0]);
    assert_eq!(f.attitude, [q.x, q.y, q.z, q.w]);
    assert_eq!(DQuat::from_array(f.attitude), q, "xyzw round-trips");
    assert_eq!(f.angular_velocity, [0.0, 0.1, 0.0]);
    assert!(f.controlled && f.is_finite());
}

/// WI 1331: candidacy — live peers inside the radius only, sorted;
/// parked peers and far peers never qualify.
#[test]
fn candidates_pick_live_peers_inside_the_radius() {
    let own = DVec3::new(0.0, 6.0e6, 0.0);
    let peers = vec![
        (
            "far".to_string(),
            true,
            DVec3::new(ENGAGE_RADIUS_M + 1.0, 6.0e6, 0.0),
        ),
        ("near-b".to_string(), true, DVec3::new(100.0, 6.0e6, 0.0)),
        ("parked".to_string(), false, DVec3::new(10.0, 6.0e6, 0.0)),
        ("near-a".to_string(), true, DVec3::new(-500.0, 6.0e6, 300.0)),
    ];
    assert_eq!(
        candidates(own, &peers),
        vec!["near-a".to_string(), "near-b".to_string()]
    );
    assert!(candidates(own, &[]).is_empty());
}

/// WI 1331: the live gate + the leave predicate.
#[test]
fn live_gate_and_leave_predicate() {
    assert!(own_live(Phase::Flight, true) && own_live(Phase::Launch, true));
    assert!(
        !own_live(Phase::Launch, false),
        "held on the pad is not flying"
    );
    assert!(!own_live(Phase::Recovery, true), "down is rails again");
    let limit = LEAVE_FACTOR * ENGAGE_RADIUS_M;
    assert!(all_others_far(&[Some(limit + 1.0)]));
    assert!(
        !all_others_far(&[Some(limit + 1.0), Some(10.0)]),
        "one near member keeps us"
    );
    assert!(!all_others_far(&[None]), "unknown is not far");
    assert!(
        all_others_far(&[Some(limit + 1.0), None]),
        "unknowns don't veto known-far"
    );
    assert!(!all_others_far(&[]));
}

/// WI 1332: a verdict is accepted once per `(engagement, seq)`; the
/// outcome addressed to our vessel is the one returned (absent when the
/// verdict concerns other members).
#[test]
fn verdicts_dedupe_by_engagement_and_seq_and_select_own_outcome() {
    let outcome = |id: &str| sounding_sim::engagement::VesselOutcome {
        vessel_id: id.into(),
        delta_v: [1.0, 0.0, 0.0],
        angular_impulse: [0.0; 3],
        contact_force: [0.0; 3],
    };
    let v = Verdict {
        engagement_id: "e1".into(),
        seq: 1,
        universe_time: 10.0,
        contact_point: [0.0; 3],
        normal: [1.0, 0.0, 0.0],
        impulse: 5.0,
        outcomes: vec![outcome("v-a"), outcome("v-b")],
    };
    let mut seen = Vec::new();
    let first = accept_verdict(&mut seen, &v, "v-a").expect("fresh");
    assert_eq!(first.map(|o| o.vessel_id.as_str()), Some("v-a"));
    assert!(accept_verdict(&mut seen, &v, "v-a").is_none(), "duplicate");
    let mut other = v.clone();
    other.seq = 2;
    let second = accept_verdict(&mut seen, &other, "v-z").expect("fresh seq");
    assert!(
        second.is_none(),
        "not addressed to us: recorded, nothing applied"
    );
    let mut elsewhere = v.clone();
    elsewhere.engagement_id = "e2".into();
    assert!(
        accept_verdict(&mut seen, &elsewhere, "v-a").is_some(),
        "keyed by engagement too"
    );
    assert_eq!(seen.len(), 3);
}

/// WI 1331: the engagement section + the presence label suffix.
#[test]
fn engagement_section_and_presence_suffix_render() {
    let e = EngagementTelemetry {
        engagement_id: "engage-1234".into(),
        subspace_id: "sub".into(),
        adjudicator_present: true,
        members: vec![
            EngagementMemberTelemetry {
                vessel_id: "v-a".into(),
                player: "alice".into(),
                presence: true,
                stale_s: Some(0.1),
                position: None,
            },
            EngagementMemberTelemetry {
                vessel_id: "v-b".into(),
                player: "bob".into(),
                presence: true,
                stale_s: Some(4.0),
                position: None,
            },
            EngagementMemberTelemetry {
                vessel_id: "v-c".into(),
                player: "carol".into(),
                presence: false,
                stale_s: None,
                position: None,
            },
        ],
        drift_s: Some(0.3),
        last_event: Some("joined v-c".into()),
        last_verdict: None,
    };
    let lines = engagement_lines(&e, "not-a-member");
    let own = engagement_lines(&e, "v-c");
    assert!(
        own[3].contains("carol · you"),
        "own craft is never 'no feed': {own:?}"
    );
    assert!(lines[0].contains("engage-1") && lines[0].contains("3 vessels"));
    assert!(lines[1].contains("alice · live"));
    assert!(lines[2].contains("bob · frozen t+4s"));
    assert!(lines[3].contains("carol · no feed"));
    assert!(lines.iter().any(|l| l.contains("drift +0.3s")));
    assert!(lines.iter().any(|l| l.contains("joined v-c")));
    let s = panel_text_full(None, &[], &lines, "");
    assert!(s.contains("ENGAGEMENT") && s.contains("alice · live"));

    let fresh = PresenceState {
        position: DVec3::ZERO,
        velocity: DVec3::ZERO,
        attitude: DQuat::IDENTITY,
        angular_velocity: DVec3::ZERO,
        stale: 0.2,
        frozen: false,
        stamp: 0.0,
    };
    assert_eq!(
        label_presence_suffix(Some(&fresh)).as_deref(),
        Some("engaged")
    );
    let frozen = PresenceState {
        stale: 3.4,
        frozen: true,
        ..fresh.clone()
    };
    assert_eq!(
        label_presence_suffix(Some(&frozen)).as_deref(),
        Some("engaged (frozen t+3s)")
    );
    assert_eq!(label_presence_suffix(None), None);
}

/// WI 1331: the smoothed pose snaps on the first frame and converges
/// toward the target afterwards.
#[test]
fn smoothed_pose_snaps_then_converges() {
    let state = PresenceState {
        position: DVec3::new(10.0, 6.0e6 + 5.0, 0.0),
        velocity: DVec3::ZERO,
        attitude: DQuat::IDENTITY,
        angular_velocity: DVec3::ZERO,
        stale: 0.0,
        frozen: false,
        stamp: 0.0,
    };
    let (p, _) = smoothed_pose(None, &state, 6.0e6, 0.016);
    assert_eq!(p, Vec3::new(10.0, 5.0, 0.0), "first pose snaps");
    let (p2, _) = smoothed_pose(Some((Vec3::ZERO, Quat::IDENTITY)), &state, 6.0e6, 0.05);
    assert!(p2.x > 0.0 && p2.x < 10.0, "partway toward the target: {p2}");
    let (p3, _) = smoothed_pose(Some((Vec3::ZERO, Quat::IDENTITY)), &state, 6.0e6, 10.0);
    assert!(
        (p3 - Vec3::new(10.0, 5.0, 0.0)).length() < 1e-3,
        "converged: {p3}"
    );
}
