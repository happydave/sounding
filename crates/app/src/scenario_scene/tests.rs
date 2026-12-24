use super::*;
use sounding_sim::sim::CentralBody;

/// The flight's frame is the same in every launch only if nothing that reads
/// or writes the flight runs in an order left to the executor.
#[test]
fn the_scenario_scene_leaves_no_flight_data_to_system_order() {
    let body = CentralBody::EARTHLIKE;
    let mut app = App::new();
    app.init_resource::<Assets<Mesh>>()
        .init_resource::<Assets<StandardMaterial>>()
        .add_plugins(sounding_sim::sim::OrbitPlugin {
            central_body: body,
            initial_orbit: sounding_sim::orbit::Orbit::from_state(
                body.mu,
                bevy::math::DVec2::new(body.radius + 200_000.0, 0.0),
                bevy::math::DVec2::new(0.0, 8_200.0),
                0.0,
            )
            .unwrap(),
        })
        .add_plugins(sounding_sim::command::FlightControlPlugin)
        .add_plugins(ScenarioScenePlugin::default());
    let conflicts = crate::schedule_check::unordered_conflicts(&mut app);
    let c = app.world().components();
    let watched = [
        (c.component_id::<SimClock>(), "SimClock"),
        (
            c.component_id::<bevy::ecs::message::Messages<Command>>(),
            "Messages<Command>",
        ),
        (c.component_id::<ScenarioFlight>(), "ScenarioFlight"),
    ];
    assert!(watched.iter().all(|(id, _)| id.is_some()), "{watched:?}");
    let pairs = crate::schedule_check::on_watched(&conflicts, &watched);
    assert!(pairs.is_empty(), "unordered pairs on {pairs:?}");
}

/// The camera input system reads the devices: a right drag turns the chase view, Tab toggles the
/// target view.
#[test]
fn camera_input_reads_the_mouse_and_keys() {
    use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
    let mut app = App::new();
    app.init_resource::<ButtonInput<KeyCode>>()
        .init_resource::<ButtonInput<MouseButton>>()
        .init_resource::<AccumulatedMouseMotion>()
        .init_resource::<AccumulatedMouseScroll>()
        .init_resource::<GamepadMap>()
        .init_resource::<ChaseLook>()
        .init_resource::<FlightCamera>()
        .add_systems(Update, flight_camera_input);
    app.world_mut()
        .resource_mut::<ButtonInput<MouseButton>>()
        .press(MouseButton::Right);
    app.world_mut()
        .resource_mut::<AccumulatedMouseMotion>()
        .delta = Vec2::new(50.0, 0.0);
    app.update();
    assert!((app.world().resource::<ChaseLook>().yaw - 0.5).abs() < 1e-6);
    assert!(!app.world().resource::<FlightCamera>().target_view);
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::Tab);
    app.update();
    assert!(app.world().resource::<FlightCamera>().target_view);
    app.world_mut()
        .resource_mut::<ButtonInput<MouseButton>>()
        .release(MouseButton::Right);
    app.world_mut()
        .resource_mut::<ButtonInput<MouseButton>>()
        .clear();
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .clear();
    app.world_mut().resource_mut::<FlightCamera>().target_view = false;
    app.update();
    let yaw = app.world().resource::<ChaseLook>().yaw;
    assert!((yaw - 0.5).abs() < 1e-6, "no button held, no turn: {yaw}");
    app.world_mut()
        .resource_mut::<ButtonInput<MouseButton>>()
        .press(MouseButton::Middle);
    app.update();
    let yaw = app.world().resource::<ChaseLook>().yaw;
    assert!((yaw - 1.0).abs() < 1e-6, "middle drag turns too: {yaw}");
}

/// The camera line follows the mode and names the nearest peer, in the target colour.
#[test]
fn the_camera_line_follows_the_mode() {
    let mut app = App::new();
    app.init_resource::<FlightCamera>()
        .init_resource::<PeerTargets>()
        .add_systems(Update, update_camera_line);
    let line = app
        .world_mut()
        .spawn((Text::new(String::new()), TextColor(HELP_COLOR), CameraLine))
        .id();
    app.update();
    let read = |app: &App| {
        let world = app.world();
        (
            world.get::<Text>(line).unwrap().0.clone(),
            world.get::<TextColor>(line).unwrap().0,
        )
    };
    assert!(read(&app).0.starts_with("camera: chase"));
    assert_eq!(read(&app).1, HELP_COLOR);
    app.world_mut().resource_mut::<FlightCamera>().target_view = true;
    app.world_mut()
        .resource_mut::<PeerTargets>()
        .0
        .push(crate::net::PeerTarget {
            vessel_id: "v".into(),
            player: "bravo".into(),
            who: "bravo · bob".into(),
            state: "parked".into(),
            position: DVec3::ZERO,
            velocity: DVec3::ZERO,
            range: 850.0,
            closing: 0.0,
        });
    app.update();
    let (text, color) = read(&app);
    assert!(text.starts_with("camera: TARGET bravo 850 m"), "{text}");
    assert_eq!(color, TARGET_COLOR);
}

/// The HUD laid out headless: the camera line sits over the help line in the bottom-left, both
/// inside the window and clear of each other and of the telemetry block, the help line where it
/// was before the camera line (bottom 10 px, left 12 px).
#[test]
fn the_camera_and_help_lines_fit_and_keep_the_help_line_in_place() {
    use crate::ui_layout::{fits, headless_ui_app, overlap, rect};
    // A full telemetry block, as `update_hud` writes it with two missions.
    let telemetry = [
        "scenario: Play — fly by hand",
        "phase:    FLIGHT",
        "throttle: [##########] 100%",
        "fuel:     [##########]   4858 kg",
        "power:    [##########]   116 / 120",
        "\u{0394}v:          1366 m/s",
        "G-force:    1.6 g",
        "altitude: 12 m",
        "v-speed:      +12 m/s",
        "speed:       12.0 m/s",
        "orbit:    suborbital  apoapsis 22 m",
        "energy:     -62.67 MJ/kg",
        "medium:   atmosphere   tilt 0\u{00b0}   SAS hold (recap)",
        "control:  avail tunable  sel auto  eff tunable   autopilot off   gains kp=8/kd=6",
        "missions:",
        "  Reach space — active (40%)",
        "  Land safely — pending (0%)",
    ]
    .join("\n");
    for (w, h) in [(1280_u32, 720_u32), (1080, 720)] {
        let mut app = headless_ui_app(w, h);
        app.add_systems(Startup, |mut commands: Commands| {
            spawn_hud_text(&mut commands, "Play — fly by hand");
        });
        app.update();
        let world = app.world_mut();
        let hud = world
            .query_filtered::<Entity, With<Hud>>()
            .single(world)
            .expect("the telemetry block");
        world.get_mut::<Text>(hud).unwrap().0 = telemetry.clone();
        for _ in 0..2 {
            app.update();
        }
        let world = app.world_mut();
        let camera = world
            .query_filtered::<Entity, With<CameraLine>>()
            .single(world)
            .expect("the camera line");
        let help = world
            .query_filtered::<Entity, With<HelpLine>>()
            .single(world)
            .expect("the help line");
        let (c, hl, t) = (rect(&app, camera), rect(&app, help), rect(&app, hud));
        for (name, r) in [("camera line", c), ("help line", hl), ("telemetry", t)] {
            assert!(
                r.width() > 0.0 && r.height() > 0.0,
                "{name} laid out: {r:?}"
            );
            assert!(fits(r, w, h), "{w}x{h}: {name} {r:?}");
        }
        assert!(
            !overlap(c, hl),
            "{w}x{h}: camera line {c:?} on help line {hl:?}"
        );
        assert!(
            !overlap(c, t),
            "{w}x{h}: camera line {c:?} on telemetry {t:?}"
        );
        assert!(
            c.max.y <= hl.min.y,
            "{w}x{h}: camera line {c:?} above help {hl:?}"
        );
        assert!(
            (hl.max.y - (h as f32 - 10.0)).abs() < 0.5 && (hl.min.x - 12.0).abs() < 0.5,
            "{w}x{h}: help line {hl:?}"
        );
    }
}
