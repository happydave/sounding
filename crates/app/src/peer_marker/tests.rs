use super::*;
use std::f32::consts::FRAC_PI_4;

const SIZE: Vec2 = Vec2::new(1280.0, 720.0);

fn on_screen(p: ScreenPos) -> Vec2 {
    match p {
        ScreenPos::On(v) => v,
        ScreenPos::Off(d) => panic!("expected on screen, got off toward {d:?}"),
    }
}

fn off_screen(p: ScreenPos) -> Vec2 {
    match p {
        ScreenPos::Off(d) => d,
        ScreenPos::On(v) => panic!("expected off screen, got {v:?}"),
    }
}

#[test]
fn a_point_in_front_projects_with_the_aspect_ratio() {
    let centre = on_screen(project(Vec3::new(0.0, 0.0, -10.0), FRAC_PI_4, SIZE));
    assert!(
        (centre - Vec2::new(640.0, 360.0)).length() < 1e-3,
        "{centre:?}"
    );
    let p = on_screen(project(Vec3::new(2.0, 1.0, -10.0), FRAC_PI_4, SIZE));
    assert!((p.x - 813.82).abs() < 0.01, "x {p:?}");
    assert!((p.y - 273.09).abs() < 0.01, "y {p:?}");
}

#[test]
fn a_point_behind_or_outside_is_off_screen_toward_it() {
    assert_eq!(
        off_screen(project(Vec3::new(0.0, 0.0, 10.0), FRAC_PI_4, SIZE)),
        Vec2::Y
    );
    let behind_right = off_screen(project(Vec3::new(1.0, 0.0, 10.0), FRAC_PI_4, SIZE));
    assert!((behind_right - Vec2::X).length() < 1e-6, "{behind_right:?}");
    let far_right = off_screen(project(Vec3::new(20.0, 0.0, -10.0), FRAC_PI_4, SIZE));
    assert!((far_right - Vec2::X).length() < 1e-6, "{far_right:?}");
    // y up in camera space is up the screen: a pixel direction with negative y.
    let above = off_screen(project(Vec3::new(0.0, 50.0, -10.0), FRAC_PI_4, SIZE));
    assert!((above + Vec2::Y).length() < 1e-6, "{above:?}");
}

#[test]
fn the_edge_point_lies_on_the_pointer_area_border() {
    let area = pointer_area(SIZE);
    assert_eq!(area, Rect::new(24.0, 24.0, 1256.0, 656.0));
    assert_eq!(edge_point(Vec2::X, SIZE, area), Vec2::new(1256.0, 360.0));
    assert_eq!(edge_point(-Vec2::Y, SIZE, area), Vec2::new(640.0, 24.0));
    let diag = edge_point(Vec2::ONE.normalize(), SIZE, area);
    assert!((diag - Vec2::new(936.0, 656.0)).length() < 1e-3, "{diag:?}");
    let left = edge_point(Vec2::new(-1.0, 0.1).normalize(), SIZE, area);
    assert!((left - Vec2::new(24.0, 421.6)).length() < 1e-3, "{left:?}");
}

#[test]
fn the_arrow_follows_the_octant_with_y_down() {
    assert_eq!(arrow(Vec2::X), '→');
    assert_eq!(arrow(Vec2::Y), '↓');
    assert_eq!(arrow(Vec2::new(-1.0, -1.0)), '↖');
    assert_eq!(arrow(Vec2::new(0.92, 0.38)), '→');
    assert_eq!(arrow(Vec2::new(0.92, 0.40)), '↘');
    assert_eq!(arrow(-Vec2::Y), '↑');
}

#[test]
fn closing_speed_is_the_rate_the_gap_shrinks() {
    let o = DVec3::ZERO;
    let up = DVec3::new(0.0, 10.0, 0.0);
    let peer = DVec3::new(0.0, 100.0, 0.0);
    assert_eq!(range_and_closing(o, up, peer, DVec3::ZERO), (100.0, 10.0));
    assert_eq!(
        range_and_closing(o, up, peer, up),
        (100.0, 0.0),
        "flying together"
    );
    assert_eq!(
        range_and_closing(o, DVec3::ZERO, peer, DVec3::new(5.0, 0.0, 0.0)),
        (100.0, 0.0),
        "crossing"
    );
    assert_eq!(
        range_and_closing(o, up, peer, DVec3::new(0.0, 30.0, 0.0)),
        (100.0, -20.0),
        "opening"
    );
    assert_eq!(range_and_closing(o, up, o, DVec3::ZERO), (0.0, 0.0));
}

#[test]
fn range_and_closing_format_for_a_glance() {
    assert_eq!(fmt_range(850.0), "850 m");
    assert_eq!(fmt_range(1_240.0), "1.24 km");
    assert_eq!(fmt_range(123_400.0), "123 km");
    assert_eq!(fmt_closing(45.2), "closing 45 m/s");
    assert_eq!(fmt_closing(-12.0), "opening 12 m/s");
    assert_eq!(fmt_closing(0.4), "steady");
    assert_eq!(fmt_closing(-0.4), "steady");
    assert_eq!(range_line(1_240.0, 45.2), "1.24 km · closing 45 m/s");
    assert_eq!(
        pointer_text(-Vec2::Y, "bravo", 850.0, -12.0),
        "↑ bravo 850 m · opening 12 m/s"
    );
}

#[test]
fn the_anchor_pins_the_corner_nearest_the_edge() {
    assert_eq!(
        edge_anchor(Vec2::new(1256.0, 360.0), SIZE),
        (Val::Auto, Val::Px(24.0), Val::Auto, Val::Px(360.0))
    );
    assert_eq!(
        edge_anchor(Vec2::new(24.0, 24.0), SIZE),
        (Val::Px(24.0), Val::Auto, Val::Px(24.0), Val::Auto)
    );
    // Straight up: the text runs right of the centre line, away from the telemetry block.
    assert_eq!(
        edge_anchor(Vec2::new(640.0, 24.0), SIZE),
        (Val::Px(640.0), Val::Auto, Val::Px(24.0), Val::Auto)
    );
}

#[test]
fn a_marker_labels_toward_the_window_centre() {
    assert_eq!(
        marker_anchor(Vec2::new(300.0, 360.0), SIZE, 28.0),
        (Val::Px(286.0), Val::Auto, false)
    );
    assert_eq!(
        marker_anchor(Vec2::new(1000.0, 360.0), SIZE, 28.0),
        (Val::Auto, Val::Px(266.0), true)
    );
}

/// The projection agrees with Bevy's own for a camera in a window of the same size.
#[test]
fn the_projection_agrees_with_bevys() {
    use bevy::prelude::*;
    let mut app = crate::ui_layout::headless_ui_app(1280, 720);
    let rotation = Quat::from_rotation_y(0.4) * Quat::from_rotation_x(-0.2);
    let camera = app
        .world_mut()
        .spawn((
            Camera3d::default(),
            Camera {
                order: 1,
                ..default()
            },
            Transform::from_xyz(3.0, 2.0, 1.0).with_rotation(rotation),
        ))
        .id();
    for _ in 0..3 {
        app.update();
    }
    let world = app.world();
    let cam = world.get::<Camera>(camera).expect("the camera");
    let gt = *world.get::<GlobalTransform>(camera).expect("placed");
    let Some(Projection::Perspective(persp)) = world.get::<Projection>(camera) else {
        panic!("a perspective camera");
    };
    let eye = Vec3::new(3.0, 2.0, 1.0);
    for target in [
        Vec3::new(-10.0, 0.0, -30.0),
        Vec3::new(0.0, 5.0, -20.0),
        Vec3::new(-20.0, -3.0, -25.0),
    ] {
        let bevy = cam
            .world_to_viewport(&gt, target)
            .expect("Bevy projects the point");
        let ours = on_screen(project(
            rotation.inverse() * (target - eye),
            persp.fov,
            SIZE,
        ));
        assert!(
            (bevy - ours).length() < 0.5,
            "{target:?}: Bevy {bevy:?}, ours {ours:?}"
        );
    }
}
