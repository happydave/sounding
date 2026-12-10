//! The **star sky** plugin (WI 1138, universe-gen slice 7 — design item 7,
//! the app-side rider): a cubemap baked at scene load from the galaxy
//! layer's sky catalog (`sounding_sim::sky_bake`) drawn behind everything
//! as a Bevy `Skybox`, plus the brightest-N live sprites, plus the F8
//! "what is that star?" overlay. Every star on screen is a `SkyEntry` with
//! an address (U6); the app consumes, never generates (U8).
//!
//! **Flow.** A scene inserts a [`StarSkySpec`] (the star catalog context,
//! the observer, the bake spec) and tags its camera [`StarSkyCamera`]. The
//! bake (catalog query + rasterisation + f16 encoding) runs on a
//! `std::thread`; a poll system receives the product, builds the cubemap
//! `Image` (`D2`, six layers, `Rgba16Float`, `Cube` view, render-world
//! only), publishes it for `attach_skybox` (which puts `Skybox` on every
//! tagged camera, including one spawned after the bake returns), spawns the
//! sprites. No frame
//! does bake work (plan I7); the sky appears a fraction of a second after
//! the scene, black until then (the camera's clear colour is set black on
//! tag).
//!
//! **Units.** A face texel is Vega-irradiance per steradian;
//! `Skybox.brightness = VEGA_LUX × STAR_BOOST` is cd/m² × an artistic boost
//! (see [`STAR_BOOST`]); Bevy multiplies by the camera's exposure.
//!
//! **Frames.** The bake is in the render frame (galactic north = +Y; the
//! z negation for cube-map space happened in the bake); `Skybox.rotation`
//! is identity this slice. Sprites are quads kept `SPRITE_RANGE_M` from the
//! camera along their render-frame direction each frame (no
//! `WorldPlacement` — the floating origin never rebases them), facing the
//! camera, sized to their apparent pixel radius from the projection.
//! They are `unlit` + `AlphaMode::Add` in the transparent phase, so they
//! composite over the atmosphere unattenuated — slice 8's per-star
//! extinction is where that changes.

use crate::debug_control::StarSkyOverlay;
use crate::floating_origin::AnchorCamera;
use crate::frame_order::FrameSystems;
use crate::star_optics::{
    ray_optics, sprite_seed, twinkle, twinkle_amplitude, veil, zenith_tau_mean, ShellGeometry,
};
use crate::sun_rig::SunState;
use bevy::asset::RenderAssetUsages;
use bevy::camera::ClearColorConfig;
use bevy::core_pipeline::Skybox;
use bevy::image::{Image, ImageSampler};
use bevy::light::{atmosphere::ScatteringMedium, Atmosphere};
use bevy::math::DVec3;
use bevy::pbr::AtmosphereSettings;
use bevy::prelude::*;
use bevy::render::render_resource::{
    Extent3d, TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension,
};
use bevy::window::PrimaryWindow;
use serde::Serialize;
use sounding_sim::galaxy::StarKind;
use sounding_sim::galaxy_hyg::StarCatalog;
use sounding_sim::galaxy_sky::sky_catalog;
use sounding_sim::sky_bake::{
    bake, face_bytes, psf_texture, sprite_intensity, sprite_radius_px, BakeSpec, SkyBake, VEGA_LUX,
};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// The artistic scale on the physical skybox brightness (plan "Radiance →
/// Bevy units"). Physically `brightness = VEGA_LUX` (2.54 × 10⁻⁶ cd/m² per
/// Vega-unit/sr) — under the sky scenes' `Exposure { ev100: 13 }` (≈ 10⁻⁴)
/// that puts even Vega at a few 10⁻⁴ of display range: correct physics,
/// invisible stars, as every shipped star renderer found (research R.2).
/// The boost lifts a 6th-magnitude texel star to a faint but visible point
/// and a 2nd-magnitude one near display white; settled by the plan's E.3
/// inspection (see code.md).
pub const STAR_BOOST: f64 = 1.0e6;

/// Scene-linear colour scale of a sprite at intensity 1 (the saturation
/// magnitude); matched to the cubemap's visual weight at `SPRITE_M_SAT` in
/// the E.3 inspection. Unlit material output is not exposure-scaled.
pub const SPRITE_BRIGHTNESS: f32 = 3.0;

/// Sprite distance from the camera, metres: beyond the largest body's limb
/// from any altitude the scenes reach (~150 Earth radii); the projection is
/// infinite reverse-Z and mesh culling ignores the far plane, so the range
/// costs nothing; f32 precision there is ~64 m against ~10⁶ m quads.
pub const SPRITE_RANGE_M: f32 = 1.0e9;

/// The PSF texture's side, texels.
pub const PSF_PX: usize = 32;

/// The shipped star catalog document from the default content root
/// (`content/catalogs/hyg.ron`, CWD-relative like every content document).
/// A missing or invalid document **refuses the scene** — a panic carrying
/// the typed error, the scenario scenes' posture (plan I4) — never a
/// silent procedural sky.
pub fn load_shipped_catalog() -> StarCatalog {
    use sounding_sim::galaxy_hyg::SHIPPED_STAR_CATALOG_ID;
    use sounding_sim::scenario::ScenarioRoots;
    match StarCatalog::load(&ScenarioRoots::default().content, SHIPPED_STAR_CATALOG_ID) {
        Ok(c) => c,
        Err(e) => panic!("star sky: {e} (run from the repository root, or fix the document)"),
    }
}

/// What sky a scene wants (inserted by the scene; the plugin does the rest).
#[derive(Resource, Clone)]
pub struct StarSkySpec {
    /// The star catalog context (real stars) — `none` is the procedural sky.
    pub catalog: StarCatalog,
    /// The observer, galaxy frame (pc). `HOME` for every scene this slice.
    pub observer: DVec3,
    /// Face size, cut, sprite count.
    pub bake: BakeSpec,
}

impl StarSkySpec {
    /// The default sky from `observer` with `catalog`.
    pub fn new(catalog: StarCatalog, observer: DVec3) -> Self {
        StarSkySpec {
            catalog,
            observer,
            bake: BakeSpec::default(),
        }
    }
}

/// Marks the camera the skybox attaches to (the scene tags its camera).
#[derive(Component)]
pub struct StarSkyCamera;

/// One live sprite star: its render-frame direction and apparent radius,
/// plus what the optics pass (WI 1200) needs — the spawn-time material
/// colour to scale from, a stable twinkle seed, and the last factor written
/// (so frames whose rounded factor is unchanged skip the material touch).
#[derive(Component)]
pub struct SkySprite {
    pub direction: Vec3,
    pub radius_px: f32,
    pub magnitude: f32,
    pub temperature: f32,
    pub address: String,
    pub label: String,
    pub real: bool,
    /// Scene-linear material colour as spawned (`rgb × intensity × brightness`).
    pub base: Vec3,
    /// Per-sprite scintillation seed (FNV-1a of the address).
    pub seed: u64,
    /// The rounded factor last written to the material (starts at 1).
    pub last_factor: Vec3,
}

/// The overlay text node.
#[derive(Component)]
struct StarSkyText;

/// What the bake thread sends back.
struct BakeResult {
    bake: SkyBake,
    entries: usize,
    real: usize,
    query: Duration,
    rasterise: Duration,
}

/// The in-flight bake (one per scene).
#[derive(Resource)]
struct BakeInFlight(Mutex<Receiver<Result<BakeResult, String>>>);

/// The baked cubemap, ready to attach. Held as a resource rather than
/// inserted once on receipt: the scenario scenes spawn their camera on
/// `ScenarioFlight`, a frame or more after the bake thread starts, so the
/// product can arrive before any [`StarSkyCamera`] exists — `attach_skybox`
/// then picks the camera up whenever it appears.
#[derive(Resource)]
struct StarSkyCubemap {
    image: Handle<Image>,
    brightness: f32,
}

/// Per-frame sky-optics snapshot (WI 1200): what the atmosphere is doing to
/// the sprites right now — read by the F8 overlay and served by `GET /sky`.
#[derive(Resource, Default, Clone, Serialize)]
pub struct SkyOptics {
    /// The renderer draws an atmosphere for the sky camera (false ⇒ airless:
    /// factors 1).
    pub atmosphere: bool,
    /// The camera's altitude above that atmosphere's `inner_radius`, metres,
    /// as the renderer measures it; `None` when airless.
    pub altitude_m: Option<f64>,
    /// The sprite nearest the view centre, with its numbers.
    pub nearest: Option<NearestOptics>,
}

/// The nearest-to-centre sprite's optics record (the `[agent]` readback).
#[derive(Clone, Serialize)]
pub struct NearestOptics {
    pub label: String,
    pub magnitude: f32,
    pub off_deg: f32,
    /// Per-channel atmospheric transmittance along its ray.
    pub transmittance: [f32; 3],
    /// Daylight-washout visibility (1 = night).
    pub veil: f32,
    /// Scintillation amplitude.
    pub twinkle_amplitude: f32,
    /// The net per-channel factor applied to the sprite material.
    pub factor: [f32; 3],
}

/// Published state (the overlay, the bus, the log).
#[derive(Resource, Default, Clone, Serialize)]
pub struct StarSkyState {
    pub ready: bool,
    pub error: Option<String>,
    pub catalog_identity: String,
    pub m_lim: f64,
    pub face_px: usize,
    pub entries: usize,
    pub real: usize,
    pub sprites: usize,
    pub query_ms: f64,
    pub rasterise_ms: f64,
    pub upload_ms: f64,
}

/// The plugin. Add to a scene that inserts a [`StarSkySpec`] and tags a
/// [`StarSkyCamera`]; inert (one log line) otherwise.
pub struct StarSkyPlugin;

impl Plugin for StarSkyPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<StarSkyState>()
            .init_resource::<SkyOptics>()
            .add_systems(
                Update,
                (
                    black_before_the_sky,
                    start_bake.run_if(resource_added::<StarSkySpec>),
                    poll_bake.run_if(resource_exists::<BakeInFlight>),
                    attach_skybox.run_if(resource_exists::<StarSkyCubemap>),
                    place_sprites,
                    apply_sprite_optics,
                    toggle_overlay,
                    update_overlay,
                    publish_readiness.run_if(resource_exists::<crate::capture::Readiness>),
                )
                    .chain()
                    .in_set(FrameSystems::Follow)
                    .after(crate::sun_rig::publish_sun),
            );
        crate::frame_order::order_frame_systems(app);
    }
}

/// The sky report without a star sky (`-- dive`, `-- planet`): [`SkyOptics`]'s atmosphere and
/// altitude for the scene's [`AnchorCamera`], so `GET /sky` reports the altitude the renderer
/// uses. A scene with [`StarSkyPlugin`] does not add it.
pub struct SkyReportPlugin;

impl Plugin for SkyReportPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<StarSkyState>()
            .init_resource::<SkyOptics>()
            .add_systems(Update, report_sky_altitude.in_set(FrameSystems::Follow));
        crate::frame_order::order_frame_systems(app);
    }
}

/// Writes the atmosphere the renderer draws for the anchor camera, and the camera's altitude in
/// it ([`rendered_atmosphere`]), into [`SkyOptics`].
fn report_sky_altitude(
    mut optics: ResMut<SkyOptics>,
    cam: Query<(&GlobalTransform, Has<AtmosphereSettings>), With<AnchorCamera>>,
    atmospheres: Query<(Entity, &Atmosphere, &GlobalTransform)>,
) {
    let Ok((cam_tf, has_settings)) = cam.single() else {
        return;
    };
    let altitude = rendered_atmosphere(cam_tf.translation(), has_settings, atmospheres)
        .map(|(_, altitude)| altitude);
    optics.atmosphere = altitude.is_some();
    optics.altitude_m = altitude;
}

/// Reports the bake to the capture mode's readiness signal (WI 2991): pending from the scene's
/// spec until the cubemap is built; a failed bake is an error, not pending.
pub(crate) fn publish_readiness(
    spec: Option<Res<StarSkySpec>>,
    state: Res<StarSkyState>,
    mut readiness: ResMut<crate::capture::Readiness>,
) {
    if let Some(e) = &state.error {
        readiness.error(format!("star sky: {e}"));
    }
    readiness.report("star-sky", bake_pending(spec.is_some(), &state));
}

/// 1 while a sky is wanted and neither built nor failed, else 0.
fn bake_pending(wanted: bool, state: &StarSkyState) -> u32 {
    u32::from(wanted && !state.ready && state.error.is_none())
}

/// A tagged camera clears to black (the transition is black → stars, never
/// grey → stars).
fn black_before_the_sky(mut cams: Query<&mut Camera, Added<StarSkyCamera>>) {
    for mut cam in &mut cams {
        cam.clear_color = ClearColorConfig::Custom(Color::BLACK);
    }
}

/// Spawns the bake thread when the scene's spec appears.
fn start_bake(mut commands: Commands, spec: Res<StarSkySpec>, mut state: ResMut<StarSkyState>) {
    let (tx, rx): (Sender<Result<BakeResult, String>>, Receiver<_>) = std::sync::mpsc::channel();
    state.catalog_identity = spec.catalog.identity();
    state.m_lim = spec.bake.m_lim;
    state.face_px = spec.bake.face_px;
    let spec = spec.clone();
    info!(
        "star sky: baking from ({:.1}, {:.1}, {:.1}) pc to V ≤ {} with catalog {} ({}² faces, {} sprites)",
        spec.observer.x,
        spec.observer.y,
        spec.observer.z,
        spec.bake.m_lim,
        spec.catalog.identity(),
        spec.bake.face_px,
        spec.bake.brightest_n
    );
    std::thread::Builder::new()
        .name("star-sky-bake".into())
        .spawn(move || {
            let t0 = Instant::now();
            let sky = sky_catalog(
                &spec.catalog,
                spec.observer,
                spec.bake.m_lim,
                usize::MAX,
                None,
            );
            let query = t0.elapsed();
            let real = sky
                .iter()
                .filter(|e| e.address.kind == StarKind::Catalog)
                .count();
            let t1 = Instant::now();
            let product = bake(&sky, &spec.bake, &spec.catalog);
            let rasterise = t1.elapsed();
            let _ = tx.send(Ok(BakeResult {
                bake: product,
                entries: sky.len(),
                real,
                query,
                rasterise,
            }));
        })
        .expect("spawn the star-sky bake thread");
    commands.insert_resource(BakeInFlight(Mutex::new(rx)));
}

/// Receives the bake, builds the cubemap and the sprites, publishes the
/// cubemap for [`attach_skybox`]. Runs until the channel yields once.
fn poll_bake(
    mut commands: Commands,
    inflight: Res<BakeInFlight>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut state: ResMut<StarSkyState>,
) {
    let msg = match inflight.0.lock().unwrap().try_recv() {
        Ok(m) => m,
        Err(std::sync::mpsc::TryRecvError::Empty) => return,
        Err(std::sync::mpsc::TryRecvError::Disconnected) => {
            state.error = Some("the bake thread ended without a result".into());
            error!("star sky: {}", state.error.as_deref().unwrap());
            commands.remove_resource::<BakeInFlight>();
            return;
        }
    };
    commands.remove_resource::<BakeInFlight>();
    let result = match msg {
        Ok(r) => r,
        Err(e) => {
            state.error = Some(e);
            error!("star sky: bake failed: {}", state.error.as_deref().unwrap());
            return;
        }
    };
    let t_up = Instant::now();
    let f = result.bake.spec.face_px as u32;
    let mut image = Image::new(
        Extent3d {
            width: f,
            height: f,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        result.bake.faces,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..default()
    });
    image.sampler = ImageSampler::nearest();
    let cubemap = images.add(image);

    // The PSF: white RGB × the bump alpha (the material premultiplies).
    let psf = psf_texture(PSF_PX);
    let mut rgba = Vec::with_capacity(psf.len() * 4);
    for a in psf {
        rgba.extend_from_slice(&[255, 255, 255, a]);
    }
    let psf_image = images.add(Image::new(
        Extent3d {
            width: PSF_PX as u32,
            height: PSF_PX as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::RENDER_WORLD,
    ));
    let quad = meshes.add(Rectangle::new(1.0, 1.0));

    commands.insert_resource(StarSkyCubemap {
        image: cubemap,
        brightness: (VEGA_LUX * STAR_BOOST) as f32,
    });

    for s in &result.bake.sprites {
        let k = sprite_intensity(s.magnitude) as f32 * SPRITE_BRIGHTNESS;
        let base = Vec3::new(
            s.rgb[0] as f32 * k,
            s.rgb[1] as f32 * k,
            s.rgb[2] as f32 * k,
        );
        let address = s.address.to_string();
        let material = materials.add(StandardMaterial {
            base_color: Color::linear_rgb(base.x, base.y, base.z),
            base_color_texture: Some(psf_image.clone()),
            unlit: true,
            alpha_mode: AlphaMode::Add,
            cull_mode: None,
            ..default()
        });
        commands.spawn((
            Mesh3d(quad.clone()),
            MeshMaterial3d(material),
            Transform::default(),
            SkySprite {
                direction: s.direction.as_vec3().normalize(),
                radius_px: sprite_radius_px(s.magnitude) as f32,
                magnitude: s.magnitude as f32,
                temperature: s.temperature as f32,
                seed: sprite_seed(&address),
                address,
                label: s.label.clone(),
                real: s.address.kind == StarKind::Catalog,
                base,
                last_factor: Vec3::ONE,
            },
        ));
    }

    state.ready = true;
    state.entries = result.entries;
    state.real = result.real;
    state.sprites = result.bake.sprites.len();
    state.query_ms = result.query.as_secs_f64() * 1e3;
    state.rasterise_ms = result.rasterise.as_secs_f64() * 1e3;
    state.upload_ms = t_up.elapsed().as_secs_f64() * 1e3;
    info!(
        "star sky: {} entries ({} real) → {} sprites + {}² × 6 faces ({:.1} MB); query {:.0} ms, rasterise {:.0} ms, image build {:.1} ms; {} edge-crossing footprints",
        state.entries,
        state.real,
        state.sprites,
        f,
        (6 * face_bytes(f as usize)) as f64 / 1e6,
        state.query_ms,
        state.rasterise_ms,
        state.upload_ms,
        result.bake.edge_crossing
    );
}

/// Attaches the baked skybox to every tagged camera that does not carry
/// one yet — the frame the bake arrives when the camera already exists, or
/// the frame the camera appears (the scenario scenes' `spawn_visuals`).
fn attach_skybox(
    mut commands: Commands,
    ready: Res<StarSkyCubemap>,
    cams: Query<Entity, (With<StarSkyCamera>, Without<Skybox>)>,
) {
    for cam in &cams {
        commands.entity(cam).insert(Skybox {
            image: Some(ready.image.clone()),
            brightness: ready.brightness,
            rotation: Quat::IDENTITY,
        });
        info!(
            "star sky: skybox attached to camera {cam} (brightness {:.3e})",
            ready.brightness
        );
    }
}

/// Keeps every sprite at `SPRITE_RANGE_M` from the camera along its
/// direction, facing the camera, sized to its apparent radius.
fn place_sprites(
    cam: Query<(&GlobalTransform, &Projection), With<StarSkyCamera>>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut sprites: Query<(&mut Transform, &SkySprite)>,
) {
    let Ok((cam_tf, projection)) = cam.single() else {
        return;
    };
    let Ok(window) = window.single() else {
        return;
    };
    let fov = match projection {
        Projection::Perspective(p) => p.fov,
        _ => std::f32::consts::FRAC_PI_4,
    };
    let height_px = window.resolution.physical_height().max(1) as f32;
    // Screen pixels → radians at the view centre.
    let rad_per_px = 2.0 * (fov * 0.5).tan() / height_px;
    let cam_pos = cam_tf.translation();
    let up = cam_tf.up();
    for (mut tf, s) in &mut sprites {
        let pos = cam_pos + s.direction * SPRITE_RANGE_M;
        let half = SPRITE_RANGE_M * s.radius_px * rad_per_px;
        // `looking_to(direction)` points the quad's −Z away from the camera,
        // so its +Z face (the Rectangle's normal) faces the camera.
        *tf = Transform::from_translation(pos)
            .looking_to(s.direction, *up)
            .with_scale(Vec3::splat(2.0 * half));
    }
}

/// The grid a sprite's optics factor is rounded to before it reaches the
/// material: a factor that stays in one cell is not re-uploaded. The sun crawls
/// slowly; twinkle deliberately crosses cells at meaningful amplitude (plan B2).
const FACTOR_EPSILON: f32 = 1.0 / 512.0;

/// The factor a sprite's material shows: each channel rounded to the nearest
/// multiple of [`FACTOR_EPSILON`]. A function of the current factor alone, so the
/// colour does not depend on which frames wrote before (the frame the bake
/// arrived on varies with wall time).
fn material_factor(factor: Vec3) -> Vec3 {
    (factor / FACTOR_EPSILON).round() * FACTOR_EPSILON
}

/// The atmosphere Bevy's renderer draws for a camera at `cam`
/// (`bevy_pbr::atmosphere::extract_atmosphere`): none unless the camera has
/// `AtmosphereSettings`, else the `Atmosphere` entity nearest the camera,
/// ties to the lower `Entity`. Returned with the camera's altitude above its
/// `inner_radius`, measured in the atmosphere entity's (scaled) frame as the
/// shader's view position is.
fn rendered_atmosphere<'a>(
    cam: Vec3,
    has_settings: bool,
    atmospheres: impl IntoIterator<Item = (Entity, &'a Atmosphere, &'a GlobalTransform)>,
) -> Option<(&'a Atmosphere, f64)> {
    if !has_settings {
        return None;
    }
    let (_, atmo, tf) = atmospheres.into_iter().min_by(|(ea, _, ta), (eb, _, tb)| {
        let da = cam.distance(ta.translation());
        let db = cam.distance(tb.translation());
        da.total_cmp(&db).then_with(|| ea.cmp(eb))
    })?;
    let (scale, _, centre) = tf.to_scale_rotation_translation();
    let local = (cam.as_dvec3() - centre.as_dvec3()) / scale.as_dvec3();
    Some((atmo, local.length() - atmo.inner_radius as f64))
}

/// Applies the atmosphere to every sprite (WI 1200, plan B2): colour ×
/// `transmittance × veil × twinkle`, computed by the CPU mirror
/// (`crate::star_optics`) from the atmosphere the renderer draws for the sky
/// camera ([`rendered_atmosphere`]) and its medium (plan I3). Without one the
/// sprites keep their spawned colour — slice-7 behavior exactly (plan I2).
/// Also publishes the nearest-to-centre sprite's numbers ([`SkyOptics`]) for
/// the overlay and `GET /sky`.
#[allow(clippy::too_many_arguments)]
fn apply_sprite_optics(
    time: Res<Time>,
    sun: Res<SunState>,
    mut optics: ResMut<SkyOptics>,
    media: Res<Assets<ScatteringMedium>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    cam: Query<(&GlobalTransform, Has<AtmosphereSettings>), With<StarSkyCamera>>,
    atmospheres: Query<(Entity, &Atmosphere, &GlobalTransform)>,
    mut sprites: Query<(&mut SkySprite, &MeshMaterial3d<StandardMaterial>)>,
) {
    let Ok((cam_tf, has_settings)) = cam.single() else {
        return;
    };
    let atmosphere = rendered_atmosphere(cam_tf.translation(), has_settings, atmospheres);
    let fwd = *cam_tf.forward();
    let mut best: Option<(f32, NearestOptics)> = None;
    fn consider(best: &mut Option<(f32, NearestOptics)>, d: f32, n: NearestOptics) {
        if best.as_ref().is_none_or(|(b, _)| d > *b) {
            *best = Some((d, n));
        }
    }
    let Some((atmo, altitude)) = atmosphere else {
        // Airless: sprites stay at spawn colour; report factors of 1.
        for (sp, _) in &sprites {
            let d = sp.direction.dot(fwd);
            consider(
                &mut best,
                d,
                NearestOptics {
                    label: sp.label.clone(),
                    magnitude: sp.magnitude,
                    off_deg: d.clamp(-1.0, 1.0).acos().to_degrees(),
                    transmittance: [1.0; 3],
                    veil: 1.0,
                    twinkle_amplitude: 0.0,
                    factor: [1.0; 3],
                },
            );
        }
        optics.atmosphere = false;
        optics.altitude_m = None;
        optics.nearest = best.map(|(_, n)| n);
        return;
    };
    let geo = ShellGeometry::new(atmo.inner_radius, atmo.outer_radius, altitude);
    let Some(medium) = media.get(&atmo.medium) else {
        return; // medium asset not ready yet; next frame
    };
    let zenith = zenith_tau_mean(&geo, medium);
    // No sun rig in an atmosphere scene ⇒ don't guess a daylight veil.
    let sun_sin = if sun.available {
        sun.elevation_deg.to_radians().sin() as f32
    } else {
        -1.0
    };
    let t_now = time.elapsed_secs();
    for (mut sp, mat) in &mut sprites {
        let (t_rgb, x) = ray_optics(&geo, medium, sp.direction, zenith);
        let lum = 0.2126 * sp.base.x + 0.7152 * sp.base.y + 0.0722 * sp.base.z;
        let v = veil(sun_sin, (t_rgb.x + t_rgb.y + t_rgb.z) / 3.0, lum);
        // Invisible stars don't twinkle (plan B1).
        let amp = if v > 0.02 { twinkle_amplitude(x) } else { 0.0 };
        let w = twinkle(sp.seed, t_now, amp);
        let factor = t_rgb * (v * w);
        let d = sp.direction.dot(fwd);
        consider(
            &mut best,
            d,
            NearestOptics {
                label: sp.label.clone(),
                magnitude: sp.magnitude,
                off_deg: d.clamp(-1.0, 1.0).acos().to_degrees(),
                transmittance: t_rgb.to_array(),
                veil: v,
                twinkle_amplitude: amp,
                factor: factor.to_array(),
            },
        );
        let shown = material_factor(factor);
        if shown != sp.last_factor {
            if let Some(mut m) = materials.get_mut(&mat.0) {
                let c = sp.base * shown;
                m.base_color = Color::linear_rgb(c.x, c.y, c.z);
                sp.last_factor = shown;
            }
        }
    }
    optics.atmosphere = true;
    optics.altitude_m = Some(altitude);
    optics.nearest = best.map(|(_, n)| n);
}

/// F8 toggles the overlay (the bus `set_overlay { sky }` sets it too).
fn toggle_overlay(keys: Res<ButtonInput<KeyCode>>, mut overlay: ResMut<StarSkyOverlay>) {
    if keys.just_pressed(KeyCode::F8) {
        overlay.0 = !overlay.0;
    }
}

/// The "what is that star?" overlay: the sky's identity and counts, and the
/// sprite star nearest the view centre.
#[allow(clippy::too_many_arguments)]
fn update_overlay(
    mut commands: Commands,
    overlay: Res<StarSkyOverlay>,
    state: Res<StarSkyState>,
    optics: Res<SkyOptics>,
    sun: Res<SunState>,
    spec: Option<Res<StarSkySpec>>,
    cam: Query<&GlobalTransform, With<StarSkyCamera>>,
    sprites: Query<&SkySprite>,
    mut text: Query<(Entity, &mut Text, &mut Visibility), With<StarSkyText>>,
) {
    if spec.is_none() {
        return;
    }
    let Ok((_, mut t, mut vis)) = text.single_mut() else {
        // Spawn once (bottom-right, the HUD pattern).
        commands.spawn((
            Text::new(String::new()),
            StarSkyText,
            TextFont {
                font_size: FontSize::Px(14.0),
                ..default()
            },
            TextColor(Color::srgb(0.85, 0.9, 1.0)),
            Node {
                position_type: PositionType::Absolute,
                bottom: Val::Px(10.0),
                right: Val::Px(12.0),
                ..default()
            },
            Visibility::Hidden,
        ));
        return;
    };
    if !overlay.0 {
        *vis = Visibility::Hidden;
        return;
    }
    *vis = Visibility::Visible;
    let mut s = format!(
        "STAR SKY (F8)\ncatalog: {}\nbake: V ≤ {}  {}² faces  {}\n",
        state.catalog_identity,
        state.m_lim,
        state.face_px,
        if state.ready {
            format!(
                "{} entries ({} real, {} procedural), {} sprites; query {:.0} ms, rasterise {:.0} ms, image {:.1} ms",
                state.entries,
                state.real,
                state.entries - state.real,
                state.sprites,
                state.query_ms,
                state.rasterise_ms,
                state.upload_ms
            )
        } else if let Some(e) = &state.error {
            format!("FAILED: {e}")
        } else {
            "baking…".to_string()
        }
    );
    if let Ok(cam_tf) = cam.single() {
        let fwd = *cam_tf.forward();
        let mut best: Option<(f32, &SkySprite)> = None;
        for sp in &sprites {
            let d = sp.direction.dot(fwd);
            if best.is_none_or(|(b, _)| d > b) {
                best = Some((d, sp));
            }
        }
        if let Some((d, sp)) = best {
            let off_deg = d.clamp(-1.0, 1.0).acos().to_degrees();
            s.push_str(&format!(
                "nearest sprite to centre: {}  V {:.2}  T {:.0} K  {}  {}  ({:.1}° off)\n",
                sp.label,
                sp.magnitude,
                sp.temperature,
                if sp.real { "real (HYG)" } else { "procedural" },
                sp.address,
                off_deg
            ));
        }
    }
    // The optics readback (WI 1200): the numbers the atmosphere applies.
    if sun.available {
        s.push_str(&format!(
            "sun: elevation {:+.1}°  azimuth {:.0}°  [{:?}]  light ×{:.2}\n",
            sun.elevation_deg, sun.azimuth_deg, sun.preset, sun.horizon_factor
        ));
    } else {
        s.push_str("sun: no rig in this scene\n");
    }
    if !optics.atmosphere {
        s.push_str("optics: airless — sprites untouched\n");
    } else if let Some(n) = &optics.nearest {
        s.push_str(&format!(
            "optics: T ({:.2} {:.2} {:.2})  veil {:.2}  twinkle ±{:.2}  → factor ({:.2} {:.2} {:.2})\n",
            n.transmittance[0],
            n.transmittance[1],
            n.transmittance[2],
            n.veil,
            n.twinkle_amplitude,
            n.factor[0],
            n.factor[1],
            n.factor[2]
        ));
    }
    **t = s;
}

#[cfg(test)]
mod tests;
