use super::*;
use crate::floating_origin::{
    render_translation, AnchorCamera, FloatingOrigin, FloatingOriginPlugin,
};
use bevy::transform::TransformPlugin;

/// Ocean World 0007's radius and scale height, metres.
const RADIUS: f64 = 7_971_160.0;
const SCALE_HEIGHT: f32 = 12_254.0;

fn params(h: f32) -> AtmosphereParams {
    AtmosphereParams {
        bottom_radius: RADIUS as f32,
        top_radius: RADIUS as f32 + 12.0 * h,
        ground_albedo: [0.1, 0.2, 0.4],
        scale_height: h,
    }
}

/// The falloff parameter `p` at `altitude` metres in a shell `shell` metres thick (1 at the ground).
fn p_at(altitude: f32, shell: f32) -> f32 {
    1.0 - altitude / shell
}

fn assert_near(got: f32, want: f32, tol: f32, what: &str) {
    assert!((got - want).abs() <= tol, "{what}: {got} vs {want}");
}

/// A camera at latitude 0 of the debug frame, 6 km up, sees the atmosphere's centre where the
/// body's is: its distance from it is the radius plus 6 km, not the camera's height above the
/// render origin.
#[test]
fn the_atmosphere_follows_the_body_centre() {
    let mut app = App::new();
    app.add_plugins((TransformPlugin, FloatingOriginPlugin))
        .init_resource::<Assets<ScatteringMedium>>();
    let centre = DVec3::new(0.0, -RADIUS, 0.0);
    let cam_world = centre + DVec3::new(RADIUS + 6_000.0, 0.0, 0.0);
    let cam = app
        .world_mut()
        .spawn((
            Transform::default(),
            WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, cam_world)),
            AnchorCamera,
        ))
        .id();
    let p = params(SCALE_HEIGHT);
    let atmo = app
        .world_mut()
        .resource_scope(|world, mut media: Mut<Assets<ScatteringMedium>>| {
            let mut commands = world.commands();
            spawn_body_atmosphere(&mut commands, &p, centre, &mut media)
        });
    app.world_mut().flush();
    app.update();

    let anchor = app.world().resource::<FloatingOrigin>().0;
    let atmo_at = app
        .world()
        .get::<GlobalTransform>(atmo)
        .unwrap()
        .translation();
    let want = render_translation(centre, anchor);
    assert!(
        (atmo_at - want).length() <= 1.0,
        "the atmosphere renders at {atmo_at}, not the rebased body centre {want}"
    );
    let cam_at = app
        .world()
        .get::<GlobalTransform>(cam)
        .unwrap()
        .translation();
    let altitude = cam_at.distance(atmo_at) - p.bottom_radius;
    assert_near(
        altitude,
        6_000.0,
        2.0,
        "the camera's altitude in the atmosphere",
    );
}

/// The Rayleigh density falls to 1/e one body scale height up, and the Mie density 0.15 of one.
#[test]
fn the_medium_falls_off_at_the_bodys_scale_heights() {
    let p = params(SCALE_HEIGHT);
    let shell = p.top_radius - p.bottom_radius;
    let m = body_medium(&p);
    let e1 = (-1.0f32).exp();
    assert_near(
        m.terms[0].falloff.sample(p_at(SCALE_HEIGHT, shell)),
        e1,
        1e-4,
        "Rayleigh density one scale height up",
    );
    assert_near(
        m.terms[1]
            .falloff
            .sample(p_at(MIE_SCALE_HEIGHT_RATIO * SCALE_HEIGHT, shell)),
        e1,
        1e-4,
        "Mie density one Mie scale height up",
    );
}

/// Mie haze scatters nine times what it absorbs (Hillaire 2020), not the reverse.
#[test]
fn mie_scatters_more_than_it_absorbs() {
    let m = body_medium(&params(SCALE_HEIGHT));
    let mie = &m.terms[1];
    for c in 0..3 {
        assert_near(
            mie.scattering[c] / mie.absorption[c],
            3.996 / 0.444,
            1e-3,
            "Mie scattering over absorption",
        );
    }
}

/// Scattering coefficient times scale height, the vertical column, is Earth's at any scale height.
#[test]
fn the_column_is_earths_at_any_scale_height() {
    let earth = 33.100e-6_f64 * 8_000.0;
    for h in [8_000.0f32, SCALE_HEIGHT] {
        let m = body_medium(&params(h));
        let column = m.terms[0].scattering.z as f64 * h as f64;
        assert!(
            (column - earth).abs() <= 1e-5 * earth,
            "H = {h}: blue Rayleigh column {column}, Earth's {earth}"
        );
    }
}
