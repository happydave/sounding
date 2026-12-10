use super::*;

const R: f64 = 730_000.0;
const CENTER: DVec3 = DVec3::new(0.0, -R, 0.0);

#[test]
fn command_json_round_trips() {
    let cmds = vec![
        DebugCommand::SetOrbit {
            altitude_m: 8000.0,
            lat_deg: 12.0,
            lon_deg: -30.0,
            look: LookMode::Nadir,
        },
        DebugCommand::SetPose {
            position: [1.0, 2.0, 3.0],
            look_at: [0.0, 0.0, 0.0],
        },
        DebugCommand::Nudge {
            forward_m: 100.0,
            right_m: 0.0,
            up_m: -5.0,
            yaw_deg: 10.0,
            pitch_deg: -2.0,
        },
        DebugCommand::NamedPose("nadir_200km".into()),
        DebugCommand::SetOverlay {
            lod: Some(true),
            biome_view: Some("dominant".into()),
            splat: None,
            sky: None,
        },
    ];
    for c in cmds {
        let j = serde_json::to_string(&c).unwrap();
        assert_eq!(c, serde_json::from_str(&j).unwrap(), "{j}");
    }
}

#[test]
fn overlay_command_parses_from_partial_json() {
    // Fields default to None when omitted (additive/backward-compatible —
    // pre-869 clients send only `lod`); present values parse.
    let c: DebugCommand = serde_json::from_str(r#"{"set_overlay":{"lod":true}}"#).unwrap();
    assert_eq!(
        c,
        DebugCommand::SetOverlay {
            lod: Some(true),
            biome_view: None,
            splat: None,
            sky: None
        }
    );
    let c: DebugCommand = serde_json::from_str(r#"{"set_overlay":{}}"#).unwrap();
    assert_eq!(
        c,
        DebugCommand::SetOverlay {
            lod: None,
            biome_view: None,
            splat: None,
            sky: None
        }
    );
    let c: DebugCommand =
        serde_json::from_str(r#"{"set_overlay":{"biome_view":"temperature"}}"#).unwrap();
    assert_eq!(
        c,
        DebugCommand::SetOverlay {
            lod: None,
            biome_view: Some("temperature".into()),
            splat: None,
            sky: None
        }
    );
    // Unknown view names parse as data and are ignored at apply time.
    assert_eq!(SurfaceView::parse("bogus"), None);
    assert_eq!(
        SurfaceView::parse("dominant"),
        Some(SurfaceView::DominantBiome)
    );
}

#[test]
fn latlon_directions_are_unit_and_oriented() {
    assert!((dir_from_latlon(0.0, 0.0) - DVec3::X).length() < 1e-9);
    assert!((dir_from_latlon(90.0, 0.0) - DVec3::Y).length() < 1e-9);
    assert!((dir_from_latlon(0.0, 90.0) - DVec3::Z).length() < 1e-9);
    for (lat, lon) in [(12.0, -30.0), (-80.0, 170.0), (45.0, 45.0)] {
        assert!((dir_from_latlon(lat, lon).length() - 1.0).abs() < 1e-9);
    }
}

#[test]
fn orbit_pose_places_at_altitude_and_aims_down_for_nadir() {
    let (pos, rot) = orbit_pose(CENTER, R, 10_000.0, 0.0, 0.0, LookMode::Nadir);
    // Position is `altitude` above the surface along the lat/long direction.
    let body = pos - CENTER;
    assert!((body.length() - (R + 10_000.0)).abs() < 1e-3);
    // Nadir look points inward (toward the body centre): forward · (−radial) ≈ 1.
    let fwd = (rot * Vec3::NEG_Z).as_dvec3();
    let radial = body.normalize();
    assert!(fwd.dot(-radial) > 0.99, "nadir should look straight down");
}

#[test]
fn horizon_pose_aims_tangent() {
    let (pos, rot) = orbit_pose(CENTER, R, 6_000.0, 0.0, 0.0, LookMode::Horizon);
    let body = pos - CENTER;
    let radial = body.normalize();
    let fwd = (rot * Vec3::NEG_Z).as_dvec3();
    // Tangent view: forward ⟂ radial (near zero dot).
    assert!(fwd.dot(radial).abs() < 0.05, "horizon should look tangent");
}

#[test]
fn named_poses_resolve_and_unknown_is_none() {
    assert!(resolve_named("nadir_200km").is_some());
    assert!(resolve_named("grazing_horizon_6km").is_some());
    assert!(resolve_named("does_not_exist").is_none());
}

/// An app running only `apply_debug_commands`, with or without a controllable camera.
fn command_app(controllable: bool) -> App {
    let mut app = App::new();
    app.add_message::<DebugCommand>()
        .insert_resource(DebugCameraContext(Some((CENTER, R))))
        .init_resource::<DebugOverlayState>()
        .init_resource::<BiomeViewState>()
        .init_resource::<SplatState>()
        .init_resource::<StarSkyOverlay>()
        .init_resource::<DebugCameraHeld>()
        .add_systems(Update, apply_debug_commands);
    if controllable {
        app.world_mut().spawn((
            Transform::default(),
            WorldPlacement(sounding_sim::frame::WorldPos::new(
                sounding_sim::frame::FrameId::CENTRAL_BODY,
                DVec3::ZERO,
            )),
            DebugControllable,
        ));
    }
    app
}

fn send(app: &mut App, json: &str) -> bool {
    let cmd: DebugCommand = serde_json::from_str(json).expect("command parses");
    app.world_mut().write_message(cmd);
    app.update();
    app.world().resource::<DebugCameraHeld>().0
}

const ORBIT: &str =
    r#"{"set_orbit":{"altitude_m":2000.0,"lat_deg":0.0,"lon_deg":0.0,"look":"horizon"}}"#;

#[test]
fn a_camera_command_holds_the_camera_and_an_overlay_does_not() {
    let mut app = command_app(true);
    assert!(
        !send(&mut app, r#"{"set_overlay":{"lod":true}}"#),
        "an overlay command does not hold the camera"
    );
    assert!(send(&mut app, ORBIT), "a placed camera is held");
}

#[test]
fn a_camera_command_without_a_camera_holds_nothing() {
    let mut app = command_app(false);
    assert!(!send(&mut app, ORBIT), "no camera was placed");
}
