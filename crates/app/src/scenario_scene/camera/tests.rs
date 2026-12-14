use super::*;

fn drag(x: f32, y: f32) -> CameraInput {
    CameraInput {
        drag: Vec2::new(x, y),
        ..default()
    }
}

#[test]
fn drag_turns_the_chase_view_only() {
    let mut cam = FlightCamera::default();
    let mut look = ChaseLook::default();
    apply_input(&mut cam, &mut look, drag(100.0, 0.0));
    assert!((look.yaw - 1.0).abs() < 1e-6, "yaw {}", look.yaw);
    apply_input(&mut cam, &mut look, drag(0.0, 1_000.0));
    assert_eq!(look.pitch, ChaseLook::PITCH_LIMIT, "pitch clamps");
    let before = look;
    cam.target_view = true;
    apply_input(&mut cam, &mut look, drag(100.0, 50.0));
    assert_eq!((look.yaw, look.pitch), (before.yaw, before.pitch));
}

#[test]
fn the_wheel_zooms_within_bounds_and_home_resets() {
    let mut cam = FlightCamera::default();
    let mut look = ChaseLook::default();
    let wheel = |scroll| CameraInput {
        scroll,
        ..default()
    };
    apply_input(&mut cam, &mut look, wheel(1.0));
    assert!((cam.zoom - 0.9).abs() < 1e-6, "zoom {}", cam.zoom);
    for _ in 0..200 {
        apply_input(&mut cam, &mut look, wheel(-1.0));
    }
    assert_eq!(cam.zoom, 40.0);
    for _ in 0..200 {
        apply_input(&mut cam, &mut look, wheel(1.0));
    }
    assert_eq!(cam.zoom, 0.25);
    apply_input(&mut cam, &mut look, drag(30.0, 20.0));
    apply_input(
        &mut cam,
        &mut look,
        CameraInput {
            reset: true,
            ..default()
        },
    );
    assert_eq!((look.yaw, look.pitch, cam.zoom), (0.0, 0.0, 1.0));
}

#[test]
fn tab_toggles_the_target_view() {
    let mut cam = FlightCamera::default();
    let mut look = ChaseLook::default();
    let tab = CameraInput {
        toggle: true,
        ..default()
    };
    apply_input(&mut cam, &mut look, tab);
    assert!(cam.target_view);
    apply_input(&mut cam, &mut look, tab);
    assert!(!cam.target_view);
}

#[test]
fn the_chase_view_at_default_zoom_is_the_orbit_offset_exactly() {
    let look = ChaseLook {
        yaw: 0.3,
        pitch: -0.2,
    };
    assert_eq!(
        chase_offset(&look, 1.0),
        orbit_offset(CHASE_OFFSET, 0.3, -0.2)
    );
    assert_eq!(chase_offset(&ChaseLook::default(), 1.0), CHASE_OFFSET);
    assert_eq!(
        chase_offset(&look, 2.0),
        orbit_offset(CHASE_OFFSET, 0.3, -0.2) * 2.0
    );
}

fn close(a: DVec3, b: DVec3) -> bool {
    (a - b).length() < 1e-4
}

#[test]
fn the_target_view_sits_behind_the_own_craft_and_looks_at_the_peer() {
    let own = DVec3::ZERO;
    let peer = DVec3::new(0.0, 0.0, -100.0);
    let f = target_framing(own, Some(peer), None, 1.0).expect("a framing");
    assert!(close(f.eye, DVec3::new(0.0, 6.0, 22.0)), "{f:?}");
    assert_eq!(f.look_at, peer);
    let far = target_framing(own, Some(peer), None, 2.0).expect("a framing");
    assert!(close(far.eye, DVec3::new(0.0, 12.0, 44.0)), "{far:?}");
}

#[test]
fn a_peer_straight_above_gives_a_level_up_and_a_finite_rotation() {
    let peer = DVec3::new(0.0, 500.0, 0.0);
    let f = target_framing(DVec3::ZERO, Some(peer), None, 1.0).expect("a framing");
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert!(close(f.up, DVec3::new(h, 0.0, h)), "{f:?}");
    assert!(close(f.eye, DVec3::new(6.0 * h, -22.0, 6.0 * h)), "{f:?}");
    let look = (f.look_at - f.eye).as_vec3();
    let rotation = Transform::default()
        .looking_to(look, f.up.as_vec3())
        .rotation;
    assert!(rotation.is_finite(), "{rotation:?}");
    let forward = rotation * Vec3::NEG_Z;
    assert!(
        (forward - look.normalize()).length() < 1e-4,
        "forward {forward:?} toward {look:?}"
    );
}

#[test]
fn overlapping_craft_keep_the_last_direction_and_no_peer_gives_none() {
    let own = DVec3::ZERO;
    let first =
        target_framing(own, Some(DVec3::new(0.0, 0.0, -100.0)), None, 1.0).expect("a framing");
    let kept = target_framing(own, Some(DVec3::new(0.0, 0.0, -0.5)), Some(first.dir), 1.0)
        .expect("the kept direction");
    assert!(close(kept.eye, DVec3::new(0.0, 6.0, 22.0)), "{kept:?}");
    assert!(target_framing(own, Some(DVec3::new(0.0, 0.0, -0.5)), None, 1.0).is_none());
    assert!(target_framing(own, None, Some(first.dir), 1.0).is_none());
}

#[test]
fn the_camera_line_names_the_mode() {
    let chase = FlightCamera::default();
    assert_eq!(
        camera_line(&chase, Some(("bravo", 850.0))),
        "camera: chase · right/middle-drag look · wheel zoom · Tab target · Home reset"
    );
    let target = FlightCamera {
        target_view: true,
        ..default()
    };
    assert_eq!(
        camera_line(&target, Some(("bravo", 1_240.0))),
        "camera: TARGET bravo 1.24 km · Tab chase · wheel zoom · Home reset"
    );
    assert_eq!(
        camera_line(&target, None),
        "camera: TARGET (no other craft) · Tab chase · wheel zoom · Home reset"
    );
}

#[test]
fn the_pose_is_the_chase_view_unless_the_target_view_can_frame_a_peer() {
    let own = DVec3::new(10.0, 20.0, 30.0);
    let peer = own + DVec3::new(0.0, 0.0, -100.0);
    let look = ChaseLook::default();
    let chase_eye = own + CHASE_OFFSET.as_dvec3();
    let chase_rotation = Transform::default()
        .looking_to(-CHASE_OFFSET, Vec3::Y)
        .rotation;

    let is_chase = |(eye, rotation): (DVec3, Option<Quat>)| {
        eye == chase_eye && rotation.is_some_and(|r| r.angle_between(chase_rotation) < 1e-5)
    };
    let mut cam = FlightCamera::default();
    assert!(
        is_chase(camera_pose(own, &look, &mut cam, Some(peer))),
        "the chase view ignores the peer"
    );

    cam.target_view = true;
    let (eye, rotation) = camera_pose(own, &look, &mut cam, Some(peer));
    assert!(close(eye, own + DVec3::new(0.0, 6.0, 22.0)), "{eye}");
    let forward = rotation.expect("a rotation") * Vec3::NEG_Z;
    let toward = (peer - eye).as_vec3().normalize();
    assert!(
        (forward - toward).length() < 1e-4,
        "{forward} toward {toward}"
    );
    assert_eq!(cam.last_dir, Some(DVec3::new(0.0, 0.0, -1.0)));

    let mut alone = FlightCamera {
        target_view: true,
        ..default()
    };
    assert!(
        is_chase(camera_pose(own, &look, &mut alone, None)),
        "no peer: the chase view"
    );
}
