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

/// A 4-voxel column: dry centre of mass (0.5, 2, 0.5) in its lattice.
fn column() -> VoxelCraft {
    use sounding_sim::voxel::{Material, Voxel};
    let mut voxels = VoxelCraft::new(1.0);
    for y in 0..4 {
        voxels.voxels.push(Voxel {
            cell: IVec3::new(0, y, 0),
            material: Material::COMPOSITE,
        });
    }
    voxels
}

fn peer_view(world: DVec3) -> PeerView {
    let record =
        assemble_record_parts("s", "S", world, &column(), 1.0, "peer", "bravo", true, None);
    PeerView { record, stale: 0.0 }
}

/// WI 2975: a ghost is placed like the own craft — rebased by the floating origin, its skin at
/// `−dry_com` from the peer's body position — so it is drawn where the peer is.
#[test]
fn a_ghost_is_drawn_where_its_peer_is() {
    use crate::floating_origin::{AnchorCamera, FloatingOriginPlugin};
    use bevy::ecs::system::RunSystemOnce;
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        bevy::asset::AssetPlugin::default(),
        bevy::transform::TransformPlugin,
    ))
    .init_asset::<Mesh>()
    .init_asset::<Image>()
    .init_asset::<StandardMaterial>()
    .add_plugins(FloatingOriginPlugin);
    app.world_mut().spawn((
        Transform::default(),
        WorldPlacement(WorldPos::new(
            FrameId::CENTRAL_BODY,
            DVec3::new(500.0, 30.0, -200.0),
        )),
        AnchorCamera,
    ));
    let radius = 1000.0;
    let view = peer_view(DVec3::new(100.0, radius + 10.0, 50.0));
    let com = column().mass_properties().unwrap().center_of_mass.as_vec3();
    assert_eq!(com, Vec3::new(0.5, 2.0, 0.5));
    app.world_mut()
        .run_system_once(
            move |mut commands: Commands,
                  assets: Res<AssetServer>,
                  mut meshes: ResMut<Assets<Mesh>>,
                  mut materials: ResMut<Assets<StandardMaterial>>| {
                spawn_ghost(
                    &mut commands,
                    &view,
                    1.0,
                    radius,
                    &assets,
                    &mut meshes,
                    &mut materials,
                );
            },
        )
        .unwrap();
    app.update();
    app.update();
    let world = app.world_mut();
    let (root, root_tf, children) = world
        .query::<(Entity, &Transform, &Children)>()
        .iter(world)
        .find(|(e, ..)| world.get::<NetGhost>(*e).is_some())
        .map(|(e, tf, c)| (e, *tf, c.iter().collect::<Vec<_>>()))
        .expect("the ghost");
    assert_eq!(
        root_tf.translation,
        Vec3::new(-400.0, 10.0, 250.0),
        "the ghost {root:?} is rebased by the anchor"
    );
    assert!(!children.is_empty(), "the ghost has its skin");
    for child in children {
        let at = world.get::<GlobalTransform>(child).unwrap().translation();
        assert!(
            (at - (root_tf.translation - com)).length() < 1e-4,
            "skin at {at}, root at {}",
            root_tf.translation
        );
    }
}

/// WI 2975: the ghost and peer-target systems, from a snapshot set by hand: the ghost spawns at the
/// rails placement and moves to its presence as a placement the floating origin rebases; its target
/// carries where it is drawn and the presence's velocity; it leaves with its view.
#[test]
fn ghosts_and_targets_follow_the_snapshot() {
    use crate::floating_origin::FloatingOriginPlugin;
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        bevy::asset::AssetPlugin::default(),
        bevy::transform::TransformPlugin,
    ))
    .init_asset::<Mesh>()
    .init_asset::<Image>()
    .init_asset::<StandardMaterial>()
    .add_plugins(FloatingOriginPlugin)
    .init_resource::<NetSnapshot>()
    .init_resource::<NetSessionNames>()
    .init_resource::<PeerTargets>()
    .add_systems(Update, (net_ghosts, net_peer_targets).chain());
    app.world_mut().spawn((
        Transform::default(),
        WorldPlacement(WorldPos::new(
            FrameId::CENTRAL_BODY,
            DVec3::new(500.0, 30.0, -200.0),
        )),
        AnchorCamera,
    ));
    let radius = 1000.0;
    let view = peer_view(DVec3::new(100.0, radius + 10.0, 50.0));
    let snapshot = |presences: Vec<(String, PresenceState)>, views: Vec<PeerView>| {
        NetSnapshot(Some(PeerSnapshot {
            t: 1.0,
            surface_radius: radius,
            own: DVec3::new(100.0, 10.0, -50.0),
            own_vel: DVec3::new(0.0, 0.0, 20.0),
            views,
            presences,
        }))
    };
    let only_target = |app: &App| {
        let targets = &app.world().resource::<PeerTargets>().0;
        assert_eq!(targets.len(), 1, "{targets:?}");
        targets[0].clone()
    };
    let ghost = |app: &mut App| {
        let world = app.world_mut();
        world
            .query_filtered::<(&WorldPlacement, &Transform), With<NetGhost>>()
            .single(world)
            .map(|(p, t)| (p.0.pos, t.translation))
            .expect("one ghost")
    };

    app.insert_resource(snapshot(vec![], vec![view.clone()]));
    app.update();
    let rails = only_target(&app);
    assert_eq!(rails.position, DVec3::new(100.0, 10.0, 50.0));
    assert_eq!((rails.range, rails.closing), (100.0, 20.0));
    app.update();
    assert_eq!(
        ghost(&mut app),
        (
            DVec3::new(100.0, 10.0, 50.0),
            Vec3::new(-400.0, 10.0, 250.0)
        )
    );

    let presence = PresenceState {
        position: DVec3::new(130.0, radius + 10.0, 50.0),
        velocity: DVec3::new(0.0, 0.0, -10.0),
        attitude: DQuat::IDENTITY,
        angular_velocity: DVec3::ZERO,
        stale: 0.0,
        frozen: false,
        stamp: 1.0,
    };
    app.insert_resource(snapshot(
        vec![("peer".to_string(), presence)],
        vec![view.clone()],
    ));
    app.update();
    assert_eq!(
        ghost(&mut app),
        (
            DVec3::new(130.0, 10.0, 50.0),
            Vec3::new(-370.0, 10.0, 250.0)
        )
    );
    let live = only_target(&app);
    assert_eq!(live.position, DVec3::new(130.0, 10.0, 50.0));
    assert_eq!(live.velocity, DVec3::new(0.0, 0.0, -10.0));
    // Gap (30, 0, 100), relative velocity (0, 0, −30): closing 3000 / 104.403 m.
    assert!((live.closing - 28.735).abs() < 1e-3, "{live:?}");
    assert!(live.state.ends_with("· engaged"), "{live:?}");
    assert_eq!(
        (live.player.as_str(), live.who.as_str()),
        ("bravo", "S · bravo")
    );

    app.insert_resource(snapshot(vec![], vec![]));
    app.update();
    let world = app.world_mut();
    assert_eq!(world.query::<&NetGhost>().iter(world).count(), 0);
    assert!(app.world().resource::<PeerTargets>().0.is_empty());
}

/// WI 2975: the pose the update path writes is a pad-local placement — from the presence when one
/// exists, else from the rails record — never a render translation.
#[test]
fn a_ghost_pose_is_a_pad_local_placement() {
    let radius = 6.0e6;
    let view = peer_view(DVec3::new(7.0, radius + 3.0, -2.0));
    let state = PresenceState {
        position: DVec3::new(100.0, radius + 10.0, 50.0),
        velocity: DVec3::ZERO,
        attitude: DQuat::from_rotation_z(0.3),
        angular_velocity: DVec3::ZERO,
        stale: 0.0,
        frozen: false,
        stamp: 0.0,
    };
    let (at, rotation, smoothed) = ghost_pose(None, &view, Some(&state), 1.0, radius, 0.016);
    assert_eq!(at.pos, DVec3::new(100.0, 10.0, 50.0));
    assert!(rotation.angle_between(Quat::from_rotation_z(0.3)) < 1e-5);
    assert!(smoothed.is_some());
    let (at, rotation, smoothed) = ghost_pose(smoothed, &view, None, 1.0, radius, 0.016);
    assert_eq!(at.pos, DVec3::new(7.0, 3.0, -2.0));
    assert_eq!(rotation, Quat::IDENTITY);
    assert!(smoothed.is_none());
}

/// WI 2975: a rails peer's velocity — zero for a surface fix, the orbit's on a conic.
#[test]
fn rails_velocity_is_zero_on_a_fix_and_the_orbits_on_a_conic() {
    let fix = peer_view(DVec3::new(0.0, 6.0e6, 0.0)).record;
    assert_eq!(rails_velocity(&fix, 10.0), DVec3::ZERO);
    let body = sounding_sim::sim::CentralBody::EARTHLIKE;
    let orbit = sounding_sim::orbit::Orbit::from_state(
        body.mu,
        bevy::math::DVec2::new(body.radius + 200_000.0, 0.0),
        bevy::math::DVec2::new(0.0, 8_000.0),
        0.0,
    )
    .unwrap();
    let conic = VesselRecord::from_rails(
        "c",
        "C",
        "alice",
        0.0,
        FrameId::CENTRAL_BODY,
        orbit,
        fix.structure.clone(),
    );
    let t = 600.0;
    let v = orbit.position_velocity(t).1;
    let want = DVec3::new(v.x, v.y, 0.0);
    let got = rails_velocity(&conic, t);
    assert!(
        (got - want).length() < 1e-3 * want.length(),
        "{got} against {want}"
    );
}

fn target(id: &str, position: DVec3, range: f64) -> PeerTarget {
    PeerTarget {
        vessel_id: id.into(),
        player: id.into(),
        who: format!("{id} · {id}"),
        state: "flying · last seen t+0s".into(),
        position,
        velocity: DVec3::ZERO,
        range,
        closing: 0.0,
    }
}

#[test]
fn the_nearest_peer_is_the_closest_then_the_smaller_id() {
    let targets = PeerTargets(vec![
        target("b", DVec3::ZERO, 300.0),
        target("c", DVec3::ZERO, 120.0),
        target("a", DVec3::ZERO, 120.0),
    ]);
    assert_eq!(targets.nearest().map(|t| t.vessel_id.as_str()), Some("a"));
    assert!(PeerTargets::default().nearest().is_none());
}

/// The markers in a 1280×720 window from `PeerTargets` set by hand, with a camera at the pad-local
/// origin looking down −Z.
mod markers {
    use super::*;
    use crate::ui_layout::{fits, headless_ui_app, rect};

    fn marker_app(w: u32, h: u32, with_camera: bool) -> App {
        let mut app = headless_ui_app(w, h);
        app.init_resource::<PeerTargets>()
            .add_systems(Update, net_markers);
        if with_camera {
            app.world_mut().spawn((
                Camera3d::default(),
                Camera {
                    order: 1,
                    ..default()
                },
                Transform::default(),
                WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO)),
                AnchorCamera,
            ));
        }
        app
    }

    fn set(app: &mut App, targets: Vec<PeerTarget>) {
        app.world_mut().resource_mut::<PeerTargets>().0 = targets;
        app.update();
    }

    fn marker(app: &mut App, id: &str) -> Option<(Entity, Visibility)> {
        let world = app.world_mut();
        world
            .query::<(Entity, &PeerMarker, &Visibility)>()
            .iter(world)
            .find(|(_, m, _)| m.vessel_id == id)
            .map(|(e, _, v)| (e, *v))
    }

    fn marker_box(app: &mut App, root: Entity) -> Entity {
        let world = app.world_mut();
        world
            .get::<Children>(root)
            .expect("the marker's parts")
            .iter()
            .find(|c| world.get::<PeerMarkerBox>(*c).is_some())
            .expect("the box")
    }

    fn label(app: &mut App, root: Entity) -> String {
        let world = app.world_mut();
        let child = world
            .get::<Children>(root)
            .unwrap()
            .iter()
            .find(|c| world.get::<PeerMarkerLabel>(*c).is_some())
            .expect("the label");
        world.get::<Text>(child).unwrap().0.clone()
    }

    fn pointer(app: &mut App) -> (Entity, String, Visibility) {
        let world = app.world_mut();
        world
            .query_filtered::<(Entity, &Text, &Visibility), With<PeerPointer>>()
            .single(world)
            .map(|(e, t, v)| (e, t.0.clone(), *v))
            .expect("the pointer")
    }

    #[test]
    fn a_peer_in_view_is_boxed_where_it_is_and_labelled() {
        let mut app = marker_app(1280, 720, true);
        let mut a = target("a", DVec3::new(0.0, 0.0, -100.0), 1_240.0);
        a.closing = 45.2;
        set(&mut app, vec![a]);
        let (root, visibility) = marker(&mut app, "a").expect("a's marker");
        assert_eq!(visibility, Visibility::Visible);
        let b = marker_box(&mut app, root);
        let centre = rect(&app, b).center();
        assert!(
            (centre - Vec2::new(640.0, 360.0)).length() < 1.0,
            "box at {centre}"
        );
        assert_eq!(
            label(&mut app, root),
            "1.24 km · closing 45 m/s\na · a\nflying · last seen t+0s"
        );
        let (_, _, pointer_visibility) = pointer(&mut app);
        assert_eq!(pointer_visibility, Visibility::Hidden);
    }

    /// Markers project from the camera's pose as the scene set it, and follow it when it moves.
    #[test]
    fn markers_follow_the_cameras_pose() {
        let mut app = marker_app(1280, 720, true);
        // The camera 20 m left of the pad-local origin: a peer 100 m ahead of the origin is right of
        // centre (x = 640 + 0.2/(t·a)·640).
        let world = app.world_mut();
        let camera = world
            .query_filtered::<Entity, With<AnchorCamera>>()
            .single(world)
            .unwrap();
        world
            .entity_mut(camera)
            .insert(WorldPlacement(WorldPos::new(
                FrameId::CENTRAL_BODY,
                DVec3::new(-20.0, 0.0, 0.0),
            )));
        let a = target("a", DVec3::new(0.0, 0.0, -100.0), 100.0);
        set(&mut app, vec![a.clone()]);
        let (root, visibility) = marker(&mut app, "a").expect("a's marker");
        assert_eq!(visibility, Visibility::Visible);
        let marker_box = marker_box(&mut app, root);
        let centre = rect(&app, marker_box).center();
        assert!(
            (centre - Vec2::new(813.82, 360.0)).length() < 1.0,
            "box at {centre}"
        );
        // Turned 0.1 rad to the left, the camera sees the peer further right: view (29.88, 0, −97.50).
        app.world_mut()
            .entity_mut(camera)
            .insert(Transform::from_rotation(Quat::from_rotation_y(0.1)));
        set(&mut app, vec![a]);
        let centre = rect(&app, marker_box).center();
        assert!(
            (centre - Vec2::new(906.37, 360.0)).length() < 1.0,
            "box at {centre}"
        );
    }

    /// A marker right of centre puts its label on its left, inside the window.
    #[test]
    fn a_marker_right_of_centre_labels_to_its_left() {
        let mut app = marker_app(1280, 720, true);
        // 30 m right at 100 m ahead: x = 640 + 0.3/(t·a)·640 ≈ 900.
        set(
            &mut app,
            vec![target("a", DVec3::new(30.0, 0.0, -100.0), 100.0)],
        );
        let (root, _) = marker(&mut app, "a").expect("a's marker");
        let marker_box = marker_box(&mut app, root);
        let b = rect(&app, marker_box);
        assert!((b.center().x - 900.7).abs() < 1.5, "box at {b:?}");
        let world = app.world_mut();
        let text = world
            .get::<Children>(root)
            .unwrap()
            .iter()
            .find(|c| world.get::<PeerMarkerLabel>(*c).is_some())
            .unwrap();
        let l = rect(&app, text);
        assert!(l.max.x <= b.min.x, "label {l:?} left of box {b:?}");
    }

    #[test]
    fn the_nearest_peer_off_screen_gets_the_pointer_instead() {
        let mut app = marker_app(1280, 720, true);
        set(
            &mut app,
            vec![target("a", DVec3::new(0.0, 0.0, -100.0), 100.0)],
        );
        set(
            &mut app,
            vec![target("a", DVec3::new(0.0, 0.0, 100.0), 100.0)],
        );
        app.update();
        assert_eq!(marker(&mut app, "a").unwrap().1, Visibility::Hidden);
        let (p, text, visibility) = pointer(&mut app);
        assert_eq!(visibility, Visibility::Visible);
        assert!(text.starts_with("↓ a "), "{text}");
        // The edge point sits 64 px above the bottom, clear of the camera and help lines.
        let r = rect(&app, p);
        assert!((r.max.y - 656.0).abs() < 0.5, "pointer at {r:?}");
    }

    #[test]
    fn several_peers_each_get_a_marker_and_the_pointer_follows_the_nearest() {
        let mut app = marker_app(1280, 720, true);
        let a = target("a", DVec3::new(0.0, 0.0, -300.0), 300.0);
        set(
            &mut app,
            vec![a.clone(), target("b", DVec3::new(0.0, 0.0, -100.0), 100.0)],
        );
        assert_eq!(marker(&mut app, "a").unwrap().1, Visibility::Visible);
        assert_eq!(marker(&mut app, "b").unwrap().1, Visibility::Visible);
        assert_eq!(pointer(&mut app).2, Visibility::Hidden);
        set(
            &mut app,
            vec![a.clone(), target("b", DVec3::new(0.0, 0.0, 100.0), 100.0)],
        );
        assert_eq!(marker(&mut app, "a").unwrap().1, Visibility::Visible);
        assert_eq!(marker(&mut app, "b").unwrap().1, Visibility::Hidden);
        let (_, text, visibility) = pointer(&mut app);
        assert_eq!(visibility, Visibility::Visible);
        assert!(text.contains(" b "), "{text}");
        set(&mut app, vec![a]);
        assert!(marker(&mut app, "b").is_none(), "b's marker leaves with it");
        assert_eq!(pointer(&mut app).2, Visibility::Hidden);
    }

    #[test]
    fn without_a_camera_nothing_is_marked() {
        let mut app = marker_app(1280, 720, false);
        set(
            &mut app,
            vec![target("a", DVec3::new(0.0, 0.0, -100.0), 100.0)],
        );
        let world = app.world_mut();
        assert_eq!(world.query::<&PeerMarker>().iter(world).count(), 0);
        assert_eq!(world.query::<&PeerPointer>().iter(world).count(), 0);
    }

    /// The pointer with its longest text stays inside the window at every edge, and a marker at the
    /// centre with the longest label does too.
    #[test]
    fn the_pointer_and_markers_fit_the_window() {
        for (w, h) in [(1280, 720), (1080, 720)] {
            let mut app = marker_app(w, h, true);
            let name = "a-twenty-four-char-name!";
            assert_eq!(name.chars().count(), 24);
            let long = |position: DVec3| PeerTarget {
                player: name.into(),
                who: format!("{name} · {name}"),
                state: "flying · last seen t+9999s · engaged (frozen t+99s)".into(),
                closing: 9_999.0,
                ..target("p", position, 999_000.0)
            };
            for (x, y) in [
                (1.0, 0.0),
                (1.0, 1.0),
                (0.0, 1.0),
                (-1.0, 1.0),
                (-1.0, 0.0),
                (-1.0, -1.0),
                (0.0, -1.0),
                (1.0, -1.0),
            ] {
                set(&mut app, vec![long(DVec3::new(x, y, 0.0) * 1_000.0)]);
                app.update();
                let (p, text, visibility) = pointer(&mut app);
                assert_eq!(visibility, Visibility::Visible, "({x}, {y})");
                assert!(text.contains("999 km · closing 9999 m/s"), "{text}");
                let r = rect(&app, p);
                assert!(fits(r, w, h), "{w}x{h} ({x}, {y}): pointer {r:?}");
                assert!(
                    r.max.y <= h as f32 - 64.0 + 0.5,
                    "{w}x{h} ({x}, {y}): pointer {r:?} on the bottom lines"
                );
            }
            set(&mut app, vec![long(DVec3::new(0.0, 0.0, -100.0))]);
            app.update();
            let (root, _) = marker(&mut app, "p").expect("the marker");
            let r = rect(&app, root);
            assert!(fits(r, w, h), "{w}x{h}: marker {r:?}");
        }
    }
}
