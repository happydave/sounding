use super::*;

const VALID: &str = r#"{
    "size": [1280, 720],
    "out_dir": "/tmp/x",
    "actions": [
        {"frame": 1, "debug": {"set_sun": {"elevation_deg": 10.0, "azimuth_deg": 0.0}}},
        {"frame": 1, "debug": {"named_pose": "high_orbit"}}
    ],
    "shots": [{"frame": 600, "name": "a"}, {"frame": 900, "name": "b"}],
    "ready_window": 120
}"#;

#[test]
fn a_valid_plan_parses_whole() {
    let plan = parse_plan(VALID).expect("valid");
    assert_eq!(plan.size, (1280, 720));
    assert_eq!(plan.out_dir, PathBuf::from("/tmp/x"));
    assert_eq!(plan.actions.len(), 2);
    assert_eq!(
        plan.actions[1].debug,
        DebugCommand::NamedPose("high_orbit".into())
    );
    assert_eq!(
        plan.shots[1],
        ShotSpec {
            frame: 900,
            name: "b".into()
        }
    );
    assert_eq!(plan.ready_window, 120);
}

#[test]
fn the_readiness_window_defaults_to_300() {
    let plan = parse_plan(r#"{"size":[8,8],"out_dir":"d","shots":[{"frame":5,"name":"s"}]}"#)
        .expect("valid");
    assert_eq!(plan.ready_window, 300);
    assert!(plan.actions.is_empty());
}

#[test]
fn each_refusal_names_its_own_error() {
    let cases: [(&str, PlanError); 5] = [
        (
            r#"{"size":[0,720],"out_dir":"d","shots":[{"frame":5,"name":"s"}]}"#,
            PlanError::ZeroSize,
        ),
        (
            r#"{"size":[8,8],"out_dir":"d","shots":[]}"#,
            PlanError::NoShots,
        ),
        (
            r#"{"size":[8,8],"out_dir":"d","actions":[{"frame":0,"debug":{"named_pose":"x"}}],"shots":[{"frame":5,"name":"s"}]}"#,
            PlanError::FrameZero("action 0".into()),
        ),
        (
            r#"{"size":[8,8],"out_dir":"d","shots":[{"frame":0,"name":"s"}]}"#,
            PlanError::FrameZero("shot \"s\"".into()),
        ),
        (
            r#"{"size":[8,8],"out_dir":"d","shots":[{"frame":5,"name":"s"},{"frame":9,"name":"s"}]}"#,
            PlanError::DuplicateShot("s".into()),
        ),
    ];
    for (text, want) in cases {
        assert_eq!(parse_plan(text), Err(want), "{text}");
    }
}

#[test]
fn malformed_json_and_unknown_fields_are_refused() {
    assert!(matches!(parse_plan("{"), Err(PlanError::Json(_))));
    assert!(matches!(
        parse_plan(r#"{"size":[8,8],"out_dir":"d","shots":[{"frame":5,"name":"s"}],"extra":1}"#),
        Err(PlanError::Json(_))
    ));
    // A debug body the bus would refuse is refused here too.
    assert!(matches!(
        parse_plan(
            r#"{"size":[8,8],"out_dir":"d","actions":[{"frame":1,"debug":{"no_such_command":{}}}],"shots":[{"frame":5,"name":"s"}]}"#
        ),
        Err(PlanError::Json(_))
    ));
}

#[test]
fn an_action_body_is_the_bus_debug_body() {
    // The exact `POST /debug` body WI 2986's harness sent for `sun_in_view`.
    let body = r#"{"set_orbit": {"altitude_m": 2000.0, "lat_deg": 89.5, "lon_deg": 0.0,
                   "look": {"direction": [0.9848, 0.1736, 0.0]}}}"#;
    let from_bus: DebugCommand = serde_json::from_str(body).expect("bus form");
    let plan = parse_plan(&format!(
        r#"{{"size":[8,8],"out_dir":"d","actions":[{{"frame":3,"debug":{body}}}],"shots":[{{"frame":5,"name":"s"}}]}}"#
    ))
    .expect("valid");
    assert_eq!(plan.actions[0].debug, from_bus);
}

fn track(entries: &[(&'static str, u32)]) -> BTreeMap<&'static str, u32> {
    entries.iter().copied().collect()
}

#[test]
fn ready_for_exactly_the_window_passes() {
    // Window 10 ending at frame 100 is frames 91..=100; pending last at 90 is outside it.
    assert_eq!(gate(100, 10, &track(&[("surface-stream", 90)])), Ok(()));
}

#[test]
fn one_pending_frame_inside_the_window_refuses_and_names_the_source() {
    assert_eq!(
        gate(100, 10, &track(&[("surface-stream", 91), ("star-sky", 40)])),
        Err(vec![("surface-stream".to_owned(), 91)])
    );
    assert_eq!(
        gate(100, 10, &track(&[("assets", 100)])),
        Err(vec![("assets".to_owned(), 100)])
    );
}

#[test]
fn every_pending_source_is_named() {
    let refused = gate(100, 10, &track(&[("a", 95), ("b", 99), ("c", 50)])).unwrap_err();
    assert_eq!(refused, vec![("a".to_owned(), 95), ("b".to_owned(), 99)]);
}

#[test]
fn a_window_longer_than_the_run_refuses() {
    assert!(gate(9, 10, &track(&[])).is_err());
    assert_eq!(gate(10, 10, &track(&[])), Ok(()));
}

#[test]
fn exit_waits_for_every_shot_then_reports() {
    use ShotState::*;
    assert_eq!(exit_decision(&[Written, Requested], 700, 600), None);
    assert_eq!(exit_decision(&[Waiting], 10, 600), None);
    assert_eq!(exit_decision(&[Written, Written], 700, 600), Some(0));
    assert_eq!(
        exit_decision(&[Written, NotReady], 700, 600),
        Some(EXIT_NOT_READY)
    );
}

#[test]
fn an_image_that_never_arrives_times_out() {
    use ShotState::*;
    assert_eq!(
        exit_decision(&[Requested], 600 + WRITE_TIMEOUT_FRAMES, 600),
        None
    );
    assert_eq!(
        exit_decision(&[Requested], 601 + WRITE_TIMEOUT_FRAMES, 600),
        Some(EXIT_WRITE_TIMEOUT)
    );
}

#[test]
fn load_states_count_as_readiness_needs() {
    assert_eq!(classify_load(None), DepState::Done);
    assert_eq!(classify_load(Some(&LoadState::Loaded)), DepState::Done);
    assert_eq!(classify_load(Some(&LoadState::Loading)), DepState::Pending);
    assert_eq!(
        classify_load(Some(&LoadState::NotLoaded)),
        DepState::Pending
    );
}

#[test]
fn readiness_reports_add_up_per_source() {
    let mut r = Readiness::default();
    r.report("assets", 2);
    r.report("assets", 1);
    r.report("star-sky", 0);
    assert_eq!(r.pending.get("assets"), Some(&3));
    assert_eq!(r.pending.get("star-sky"), Some(&0));
}

/// The shot scheduler end to end in a headless app: actions are written on their frame, a shot
/// whose window never saw pending work is requested on its frame, and a pending source inside
/// the window refuses the shot. No render backend, so nothing is written; states are read.
#[test]
fn actions_and_shots_fire_on_their_frames() {
    let dir = std::env::temp_dir().join(format!("sounding-capture-test-{}", std::process::id()));
    let plan = CapturePlan {
        size: (8, 8),
        out_dir: dir.clone(),
        actions: vec![ActionSpec {
            frame: 3,
            debug: DebugCommand::NamedPose("high_orbit".into()),
        }],
        shots: vec![
            ShotSpec {
                frame: 5,
                name: "early".into(),
            },
            ShotSpec {
                frame: 8,
                name: "late".into(),
            },
        ],
        ready_window: 3,
    };
    std::fs::create_dir_all(&dir).expect("temp dir");
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_message::<DebugCommand>()
        .insert_resource(crate::bus::BusSky::for_tests("{}"))
        .insert_resource(crate::bus::BusCamera::for_tests("{}"))
        .insert_resource(CaptureTarget(Handle::default()))
        .insert_resource(CaptureRun {
            states: vec![ShotState::Waiting; 2],
            plan,
            first_ready_streak: None,
        })
        .init_resource::<Readiness>()
        .init_resource::<ReadyTrack>()
        .init_resource::<SeenActions>()
        .add_systems(First, clear_readiness)
        .add_systems(PreUpdate, apply_actions)
        .add_systems(Update, (record_actions, pending_on_frame_6))
        .add_systems(PostUpdate, (track_readiness, take_shots).chain());
    for _ in 0..10 {
        app.update();
    }
    let seen = &app.world().resource::<SeenActions>().0;
    assert_eq!(
        seen,
        &vec![(3, DebugCommand::NamedPose("high_orbit".into()))]
    );
    let run = app.world().resource::<CaptureRun>();
    // `early` at frame 5: frames 3..=5 were ready, so it was requested (no renderer answers).
    assert_eq!(run.states[0], ShotState::Requested);
    // `late` at frame 8: frames 6..=8 include the pending frame 6.
    assert_eq!(run.states[1], ShotState::NotReady);
    let sidecar: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("late.json")).expect("sidecar"))
            .expect("json");
    assert_eq!(sidecar["ready"], false);
    assert_eq!(sidecar["not_ready"][0]["source"], "test-source");
    assert_eq!(sidecar["not_ready"][0]["last_pending_frame"], 6);
    assert!(dir.join("early.json").exists());
    assert!(!dir.join(".tmp-late.json").exists());
    let _ = std::fs::remove_dir_all(&dir);
}

#[derive(Resource, Default)]
struct SeenActions(Vec<(u32, DebugCommand)>);

fn record_actions(
    frame: Res<FrameCount>,
    mut reader: MessageReader<DebugCommand>,
    mut seen: ResMut<SeenActions>,
) {
    for cmd in reader.read() {
        seen.0.push((frame.0, cmd.clone()));
    }
}

fn pending_on_frame_6(frame: Res<FrameCount>, mut readiness: ResMut<Readiness>) {
    readiness.report("test-source", u32::from(frame.0 == 6));
}

/// No plugin group the app builds opens an audio device (WI 2974): `AudioPlugin` is a member, disabled.
#[test]
fn no_plugin_group_enables_audio() {
    use bevy::audio::AudioPlugin;
    for (name, group) in [
        ("launch", crate::launch_plugins(None)),
        ("capture launch", crate::launch_plugins(Some((64, 64)))),
    ] {
        assert!(
            group.contains::<AudioPlugin>(),
            "{name}: no AudioPlugin member"
        );
        assert!(
            !group.enabled::<AudioPlugin>(),
            "{name}: AudioPlugin enabled"
        );
    }
    let app = crate::ui_layout::headless_ui_app(64, 64);
    assert!(app.is_plugin_added::<bevy::window::WindowPlugin>());
    assert!(
        !app.is_plugin_added::<AudioPlugin>(),
        "UI test app: AudioPlugin added"
    );
}
