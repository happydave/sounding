use super::*;

fn ring(items: &[&str]) -> Mutex<VecDeque<String>> {
    Mutex::new(items.iter().map(|s| s.to_string()).collect())
}

/// Route a request with throwaway command / screenshot / replay / debug channels
/// and **no input sender** (the non-dev shape; `/input` must 404).
fn route(
    method: &str,
    url: &str,
    body: &str,
    telemetry: &Mutex<VecDeque<String>>,
) -> (u16, String) {
    let (tx, _rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let camera = Mutex::new(r#"{"available":false}"#.to_owned());
    let sky = Mutex::new(String::new());
    handle_request(
        method,
        url,
        body,
        telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    )
}

/// Route a request with an input sender wired (the dev shape), returning the
/// receiver so forwarding can be asserted.
fn route_with_input(
    method: &str,
    url: &str,
    body: &str,
) -> (u16, String, mpsc::Receiver<InputCommand>) {
    let telemetry = ring(&[]);
    let (tx, _rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let (itx, irx) = mpsc::channel();
    let camera = Mutex::new(r#"{"available":false}"#.to_owned());
    let sky = Mutex::new(String::new());
    let (status, payload) = handle_request(
        method,
        url,
        body,
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        Some(&itx),
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    (status, payload, irx)
}

#[test]
fn get_telemetry_returns_the_newest_snapshot() {
    // The latest is the back of the ring (WI 644).
    let (status, body) = route(
        "GET",
        "/telemetry",
        "",
        &ring(&[r#"{"t":1}"#, r#"{"t":2}"#]),
    );
    assert_eq!(status, 200);
    assert_eq!(body, r#"{"t":2}"#);
}

#[test]
fn get_telemetry_is_empty_object_when_no_snapshots() {
    let (status, body) = route("GET", "/telemetry", "", &ring(&[]));
    assert_eq!(status, 200);
    assert_eq!(body, "{}");
}

#[test]
fn get_telemetry_history_is_a_json_array_oldest_first() {
    let (status, body) = route(
        "GET",
        "/telemetry/history",
        "",
        &ring(&[r#"{"t":1}"#, r#"{"t":2}"#, r#"{"t":3}"#]),
    );
    assert_eq!(status, 200);
    assert_eq!(body, r#"[{"t":1},{"t":2},{"t":3}]"#);
    let parsed: serde_json::Value = serde_json::from_str(&body).unwrap();
    assert_eq!(parsed.as_array().unwrap().len(), 3);
}

#[test]
fn get_telemetry_history_empty_is_empty_array() {
    let (status, body) = route("GET", "/telemetry/history", "", &ring(&[]));
    assert_eq!(status, 200);
    assert_eq!(body, "[]");
}

#[test]
fn get_screenshot_signals_capture_and_returns_the_path() {
    let telemetry = ring(&[]);
    let (tx, _rx) = mpsc::channel();
    let (stx, srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let camera = Mutex::new(String::new());
    let sky = Mutex::new(String::new());
    let (status, body) = handle_request(
        "GET",
        "/screenshot",
        "",
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert!(srx.try_recv().is_ok(), "a capture request was queued");
    let parsed: serde_json::Value = serde_json::from_str(&body).unwrap();
    assert_eq!(parsed["ok"], true);
    assert_eq!(parsed["path"], "/tmp/shot.png");
}

#[test]
fn get_sky_returns_the_published_snapshot() {
    // WI 1200: the route serves whatever `publish_sky` last wrote.
    let telemetry = ring(&[]);
    let (tx, _rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let camera = Mutex::new(String::new());
    let sky = Mutex::new(r#"{"available":true,"sun":{"elevation_deg":-25.0}}"#.to_owned());
    let (status, body) = handle_request(
        "GET",
        "/sky",
        "",
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(body, r#"{"available":true,"sun":{"elevation_deg":-25.0}}"#);
}

#[test]
fn post_valid_command_is_accepted_and_forwarded() {
    let telemetry = ring(&[]);
    let (tx, rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let camera = Mutex::new(String::new());
    let sky = Mutex::new(String::new());
    let (status, _) = handle_request(
        "POST",
        "/command",
        r#"{"SetWarp":8.0}"#,
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(rx.try_recv().unwrap(), Command::SetWarp(8.0));
}

#[test]
fn post_replay_is_accepted_and_forwarded() {
    let telemetry = ring(&[]);
    let (tx, _rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, rrx) = mpsc::channel();
    let (dtx, _drx) = mpsc::channel();
    let camera = Mutex::new(String::new());
    let sky = Mutex::new(String::new());
    let (status, _) = handle_request(
        "POST",
        "/replay",
        r#"{"scrub":-2}"#,
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(rrx.try_recv().unwrap(), ReplayCommand::Scrub(-2));
}

#[test]
fn post_camera_and_debug_are_accepted_and_forwarded() {
    let telemetry = ring(&[]);
    let (tx, _rx) = mpsc::channel();
    let (stx, _srx) = mpsc::channel();
    let (rtx, _rrx) = mpsc::channel();
    let (dtx, drx) = mpsc::channel();
    let camera = Mutex::new(r#"{"available":true}"#.to_owned());
    let sky = Mutex::new(String::new());
    // POST /camera → a DebugCommand on the debug channel.
    let (status, _) = handle_request(
        "POST",
        "/camera",
        r#"{"named_pose":"nadir_200km"}"#,
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(
        drx.try_recv().unwrap(),
        DebugCommand::NamedPose("nadir_200km".to_owned())
    );
    // POST /debug (overlay) uses the same channel.
    let (status, _) = handle_request(
        "POST",
        "/debug",
        r#"{"set_overlay":{"lod":true}}"#,
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(
        drx.try_recv().unwrap(),
        DebugCommand::SetOverlay {
            lod: Some(true),
            biome_view: None,
            splat: None,
            sky: None
        }
    );
    // GET /camera returns the published pose JSON.
    let (status, body) = handle_request(
        "GET",
        "/camera",
        "",
        &telemetry,
        &tx,
        &stx,
        &rtx,
        &dtx,
        None,
        &camera,
        &sky,
        "/tmp/shot.png",
    );
    assert_eq!(status, 200);
    assert_eq!(body, r#"{"available":true}"#);
}

#[test]
fn post_malformed_camera_is_rejected() {
    let (status, _) = route("POST", "/camera", "not json", &ring(&[]));
    assert_eq!(status, 400);
}

#[test]
fn post_malformed_command_is_rejected() {
    let (status, _) = route("POST", "/command", "not json", &ring(&[]));
    assert_eq!(status, 400);
}

#[test]
fn unknown_route_is_404() {
    let (status, _) = route("GET", "/nope", "", &ring(&[]));
    assert_eq!(status, 404);
}

#[test]
fn post_input_without_a_sender_is_404() {
    // The non-dev shape (WI 830): no injection channel exists, so the route is
    // absent — indistinguishable from any unknown route.
    let (status, _) = route("POST", "/input", r#"{"key":{"key":"enter"}}"#, &ring(&[]));
    assert_eq!(status, 404);
}

#[test]
fn post_input_with_a_sender_validates_and_forwards() {
    use crate::input_inject::KeyAction;

    // Valid command → forwarded.
    let (status, _, irx) = route_with_input("POST", "/input", r#"{"key":{"key":"enter"}}"#);
    assert_eq!(status, 200);
    assert_eq!(
        irx.try_recv().unwrap(),
        InputCommand::Key {
            key: "enter".into(),
            action: KeyAction::Tap
        }
    );

    // Unknown key name → 400 at the route, nothing forwarded.
    let (status, body, irx) = route_with_input("POST", "/input", r#"{"key":{"key":"hyperspace"}}"#);
    assert_eq!(status, 400);
    assert!(body.contains("unknown key"), "{body}");
    assert!(irx.try_recv().is_err());

    // Malformed JSON → 400.
    let (status, _, irx) = route_with_input("POST", "/input", "not json");
    assert_eq!(status, 400);
    assert!(irx.try_recv().is_err());
}

// WI 1205: the port override is pure — no env set ⇒ the constructed port;
// a parseable override wins; junk falls back with a warning message.
#[test]
fn bus_port_override_resolves_purely() {
    assert_eq!(resolve_bus_port(DEFAULT_PORT, None), (DEFAULT_PORT, None));
    assert_eq!(resolve_bus_port(DEFAULT_PORT, Some("8788")), (8788, None));
    let (port, warning) = resolve_bus_port(DEFAULT_PORT, Some("junk"));
    assert_eq!(port, DEFAULT_PORT);
    assert!(warning
        .expect("warns on junk")
        .contains("SOUNDING_BUS_PORT"));
    let (port, warning) = resolve_bus_port(DEFAULT_PORT, Some("70000"));
    assert_eq!(port, DEFAULT_PORT);
    assert!(warning.is_some());
}

// WI 1205: the default port keeps the historical screenshot name (the
// Sounding-MCP contract); any other port gets a suffixed, collision-free name.
#[test]
fn shot_filename_suffixes_only_off_default() {
    assert_eq!(shot_filename(DEFAULT_PORT), "sounding-screenshot.png");
    assert_eq!(shot_filename(8788), "sounding-screenshot-8788.png");
}

/// Runs `publish_telemetry` for `frames` updates in a minimal world holding `cockpit` and returns the
/// newest published snapshot.
fn published_after(frames: u32, cockpit: Option<CockpitTelemetry>) -> Option<serde_json::Value> {
    let ring = Arc::new(Mutex::new(VecDeque::new()));
    let mut world = World::new();
    world.insert_resource(BusTelemetry(ring.clone()));
    world.insert_resource(SimClock::default());
    world.insert_resource(CentralBody::EARTHLIKE);
    world.insert_resource(DiagnosticsStore::default());
    world.insert_resource(ActiveFlight::default());
    world.insert_resource(GroundedRover::default());
    world.insert_resource(DiveThermal::default());
    world.insert_resource(FlightCockpit(cockpit));
    let publish = world.register_system(publish_telemetry);
    for _ in 0..frames {
        world.run_system(publish).expect("publish runs");
    }
    let newest = ring.lock().unwrap().back().cloned();
    newest.map(|json| serde_json::from_str(&json).unwrap())
}

fn cockpit_fixture() -> CockpitTelemetry {
    CockpitTelemetry {
        position: [1.0, 2.0, 3.0],
        velocity: [0.0; 3],
        orientation: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        throttle: 0.5,
        propellant_kg: 10.0,
        sas: "hold".into(),
        view: "chase".into(),
        targets: vec![],
    }
}

/// WI 3326: the bridge's cockpit block reaches the published snapshot, and an empty bridge publishes
/// no `cockpit` key. The ring takes every third update, so both cases first see a snapshot exist.
#[test]
fn publish_attaches_the_cockpit_block_only_when_a_scene_set_one() {
    let with = published_after(3, Some(cockpit_fixture())).expect("a snapshot after three updates");
    assert_eq!(
        with["cockpit"]["position"],
        serde_json::json!([1.0, 2.0, 3.0])
    );
    assert_eq!(with["cockpit"]["sas"], "hold");
    let without = published_after(3, None).expect("a snapshot after three updates");
    assert!(
        without.get("cockpit").is_none(),
        "an empty bridge attaches nothing: {without}"
    );
}
