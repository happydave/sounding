use super::*;
use crate::star_optics::transmittance;

/// Earth's shell (the `Atmosphere::earth` radii), metres.
const INNER: f32 = 6_360_000.0;
const OUTER: f32 = 6_460_000.0;

/// The one sprite's direction: 30° above the horizon, ahead of a camera that
/// looks down −Z, so it is the nearest sprite and its ray is not grounded.
fn sprite_dir() -> Vec3 {
    Vec3::new(0.0, 0.5, -(0.75f32).sqrt())
}

fn medium() -> ScatteringMedium {
    ScatteringMedium::earth(16, 16)
}

/// A bare app running only `apply_sprite_optics`, with one sky sprite.
fn optics_app() -> App {
    let mut app = App::new();
    app.init_resource::<Time>()
        .init_resource::<SunState>()
        .init_resource::<SkyOptics>()
        .init_resource::<Assets<ScatteringMedium>>()
        .init_resource::<Assets<StandardMaterial>>()
        .add_systems(Update, apply_sprite_optics);
    let material = app
        .world_mut()
        .resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial::default());
    app.world_mut().spawn((
        SkySprite {
            direction: sprite_dir(),
            radius_px: 2.0,
            magnitude: 1.0,
            temperature: 5800.0,
            address: "test".into(),
            label: "test".into(),
            real: false,
            base: Vec3::ONE,
            seed: 1,
            last_factor: Vec3::ONE,
        },
        MeshMaterial3d(material),
    ));
    app
}

fn spawn_camera(app: &mut App, y: f32, settings: bool) {
    let mut cam = app.world_mut().spawn((
        StarSkyCamera,
        GlobalTransform::from_translation(Vec3::new(0.0, y, 0.0)),
    ));
    if settings {
        cam.insert(AtmosphereSettings::default());
    }
}

/// Spawns an atmosphere entity; `centre: None` leaves Bevy's default placement
/// (`inner_radius` below the origin).
fn spawn_atmosphere(app: &mut App, inner: f32, outer: f32, centre: Option<Vec3>) -> Entity {
    let medium = app
        .world_mut()
        .resource_mut::<Assets<ScatteringMedium>>()
        .add(medium());
    let atmosphere = Atmosphere {
        inner_radius: inner,
        outer_radius: outer,
        ground_albedo: Vec3::splat(0.3),
        medium,
    };
    match centre {
        Some(c) => app
            .world_mut()
            .spawn((atmosphere, GlobalTransform::from_translation(c)))
            .id(),
        None => app.world_mut().spawn(atmosphere).id(),
    }
}

fn optics(app: &App) -> SkyOptics {
    app.world().resource::<SkyOptics>().clone()
}

fn expected_transmittance(altitude: f64) -> [f32; 3] {
    transmittance(
        &ShellGeometry::new(INNER, OUTER, altitude),
        &medium(),
        sprite_dir(),
    )
    .to_array()
}

fn assert_close(got: [f32; 3], want: [f32; 3], what: &str) {
    for c in 0..3 {
        assert!(
            (got[c] - want[c]).abs() <= 1e-6,
            "{what}: channel {c}: {} vs {}",
            got[c],
            want[c]
        );
    }
}

/// An atmosphere scene: the atmosphere is its own entity, not a camera
/// component, and the sky must still read it.
#[test]
fn atmosphere_entity_reads_as_atmosphere() {
    let mut app = optics_app();
    spawn_camera(&mut app, 100.0, true);
    spawn_atmosphere(&mut app, INNER, OUTER, None);
    app.update();
    let o = optics(&app);
    assert!(
        o.atmosphere,
        "an atmosphere entity must read as an atmosphere"
    );
    let n = o.nearest.expect("one sprite");
    for c in 0..3 {
        assert!(
            n.transmittance[c] < 1.0,
            "channel {c} not extinguished: {:?}",
            n.transmittance
        );
    }
}

/// Altitude is the camera's distance from the atmosphere's centre minus
/// `inner_radius`, not the camera's `y`: a centre 5 km below the default puts
/// a camera at `y = 100` at 5,100 m.
#[test]
fn altitude_is_measured_from_the_atmosphere_centre() {
    let mut app = optics_app();
    spawn_camera(&mut app, 100.0, true);
    spawn_atmosphere(
        &mut app,
        INNER,
        OUTER,
        Some(Vec3::new(0.0, -(INNER + 5_000.0), 0.0)),
    );
    app.update();
    let n = optics(&app).nearest.expect("one sprite");
    let at_5100 = expected_transmittance(5_100.0);
    let at_100 = expected_transmittance(100.0);
    assert!(
        (at_5100[2] - at_100[2]).abs() > 1e-3,
        "the fixture must tell the two altitudes apart: {at_5100:?} vs {at_100:?}"
    );
    assert_close(n.transmittance, at_5100, "altitude 5,100 m");
    let reported = optics(&app)
        .altitude_m
        .expect("an atmosphere reports its altitude");
    assert!(
        (reported - 5_100.0).abs() <= 1e-6,
        "the sky reports {reported} m, not 5,100 m"
    );
}

/// Two atmospheres: the renderer draws the nearer one, so the optics use it.
/// The farther one is spawned first, so a first-found read takes the wrong one.
#[test]
fn nearest_atmosphere_wins() {
    let mut app = optics_app();
    spawn_camera(&mut app, 100.0, true);
    spawn_atmosphere(
        &mut app,
        3_389_500.0,
        3_509_500.0,
        Some(Vec3::new(0.0, 0.0, 5.0e7)),
    );
    spawn_atmosphere(&mut app, INNER, OUTER, None);
    app.update();
    let o = optics(&app);
    assert!(o.atmosphere);
    assert_close(
        o.nearest.expect("one sprite").transmittance,
        expected_transmittance(100.0),
        "the near atmosphere at 100 m",
    );
}

/// The renderer draws no atmosphere for a camera without `AtmosphereSettings`,
/// so its sky is airless even with an atmosphere entity in the world.
#[test]
fn camera_without_settings_is_airless() {
    let mut app = optics_app();
    spawn_camera(&mut app, 100.0, false);
    spawn_atmosphere(&mut app, INNER, OUTER, None);
    // A stale altitude from an earlier frame must not survive into an airless one.
    app.world_mut().resource_mut::<SkyOptics>().altitude_m = Some(1.0);
    app.update();
    let o = optics(&app);
    assert!(!o.atmosphere, "no AtmosphereSettings ⇒ airless");
    assert_eq!(o.altitude_m, None, "an airless sky reports no altitude");
    assert_eq!(o.nearest.expect("one sprite").factor, [1.0; 3]);
}

/// Equidistant atmospheres go to the lower `Entity`, as in the renderer,
/// whatever order the query yields them in.
#[test]
fn ties_go_to_the_lower_entity() {
    let mut world = World::new();
    let (a, b) = (world.spawn_empty().id(), world.spawn_empty().id());
    let (low, high) = (a.min(b), a.max(b));
    assert_ne!(low, high);
    let handle = Handle::<ScatteringMedium>::default();
    let shell = |inner: f32| Atmosphere {
        inner_radius: inner,
        outer_radius: inner + 100_000.0,
        ground_albedo: Vec3::splat(0.3),
        medium: handle.clone(),
    };
    let (a_low, a_high) = (shell(INNER), shell(INNER + 1_000.0));
    let at = GlobalTransform::from_translation(Vec3::new(0.0, -INNER, 0.0));
    let (picked, _) = rendered_atmosphere(
        Vec3::new(0.0, 100.0, 0.0),
        true,
        [(high, &a_high, &at), (low, &a_low, &at)],
    )
    .expect("an atmosphere");
    assert_eq!(picked.inner_radius, INNER, "the lower Entity's atmosphere");
}

/// The one sprite's material colour, as linear RGBA bits.
fn sprite_colour(app: &mut App) -> [u32; 4] {
    let mut q = app.world_mut().query::<&MeshMaterial3d<StandardMaterial>>();
    let handle = q.single(app.world()).expect("one sprite").0.clone();
    let m = app.world().resource::<Assets<StandardMaterial>>();
    m.get(&handle)
        .expect("the sprite's material")
        .base_color
        .to_linear()
        .to_f32_array()
        .map(f32::to_bits)
}

/// The star bake arrives on a frame set by wall time, so a sprite's colour must
/// depend on the optics of the current frame alone, not on the frame its
/// sprite began on. Two sprites under the same twinkling sky, one updated from
/// the first step and one from a later step, show the same colour at the end.
/// The time step keeps each update's change in the factor below
/// `FACTOR_EPSILON` while the run as a whole moves it by many times that.
#[test]
fn a_sprite_colour_does_not_depend_on_the_frame_it_began() {
    let mut early = optics_app();
    let mut late = optics_app();
    for app in [&mut early, &mut late] {
        spawn_camera(app, 100.0, true);
        spawn_atmosphere(app, INNER, OUTER, None);
    }
    let step = std::time::Duration::from_micros(20);
    let (steps, late_start) = (600, 237);
    let mut midway = None;
    for i in 0..steps {
        for app in [&mut early, &mut late] {
            app.world_mut().resource_mut::<Time>().advance_by(step);
        }
        early.update();
        if i >= late_start {
            late.update();
        }
        if i == steps / 2 {
            midway = Some(sprite_colour(&mut early));
        }
    }
    let end = sprite_colour(&mut early);
    assert_ne!(
        midway,
        Some(end),
        "the fixture must move the factor across the run"
    );
    assert_eq!(
        end,
        sprite_colour(&mut late),
        "the colour must not depend on the frame the sprite began"
    );
}

#[test]
fn the_bake_is_pending_until_built_or_failed() {
    let mut state = StarSkyState::default();
    assert_eq!(bake_pending(false, &state), 0, "no sky wanted");
    assert_eq!(bake_pending(true, &state), 1, "wanted, not yet built");
    state.ready = true;
    assert_eq!(bake_pending(true, &state), 0, "built");
    state.ready = false;
    state.error = Some("boom".into());
    assert_eq!(
        bake_pending(true, &state),
        0,
        "failed: an error, not pending"
    );
}

/// A bare app running only the sky report of a scene without a star sky.
fn report_app() -> App {
    let mut app = App::new();
    app.init_resource::<SkyOptics>()
        .init_resource::<Assets<ScatteringMedium>>()
        .add_systems(Update, report_sky_altitude);
    app
}

/// Without a star sky the anchor camera's altitude is still the renderer's: measured from the
/// atmosphere's centre, not the camera's `y`.
#[test]
fn the_sky_report_measures_from_the_atmosphere_centre() {
    let mut app = report_app();
    app.world_mut().spawn((
        AnchorCamera,
        AtmosphereSettings::default(),
        GlobalTransform::from_translation(Vec3::new(0.0, 100.0, 0.0)),
    ));
    spawn_atmosphere(
        &mut app,
        INNER,
        OUTER,
        Some(Vec3::new(0.0, -(INNER + 5_000.0), 0.0)),
    );
    app.update();
    let o = optics(&app);
    assert!(o.atmosphere, "the report reads the atmosphere entity");
    let reported = o.altitude_m.expect("an atmosphere reports its altitude");
    assert!(
        (reported - 5_100.0).abs() <= 1e-6,
        "the sky reports {reported} m, not 5,100 m"
    );
}

/// A camera the renderer draws no atmosphere for reports none, clearing an earlier altitude.
#[test]
fn the_sky_report_without_settings_is_airless() {
    let mut app = report_app();
    app.world_mut().resource_mut::<SkyOptics>().altitude_m = Some(1.0);
    app.world_mut().resource_mut::<SkyOptics>().atmosphere = true;
    app.world_mut().spawn((
        AnchorCamera,
        GlobalTransform::from_translation(Vec3::new(0.0, 100.0, 0.0)),
    ));
    spawn_atmosphere(&mut app, INNER, OUTER, None);
    app.update();
    let o = optics(&app);
    assert!(!o.atmosphere, "no settings, no atmosphere");
    assert_eq!(o.altitude_m, None, "an airless sky reports no altitude");
}
