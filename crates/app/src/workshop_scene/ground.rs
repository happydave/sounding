//! The Test ground: the flat pad with its ramp, or the moonlet.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::contact_surface::{ContactSurface, SurfacePatch};
use sounding_sim::surface_field::SurfaceField;
use sounding_sim::terrain::{Ramp, Terrain};

use crate::surface_stream::ChunkStreamer;

/// Rover acceleration gravity in the workshop (m/s²).
pub(super) const ROVER_GRAVITY: f64 = 9.81;

/// A 30° wedge ramp off the left of the pad (WI 630 test affordance): steer left and drive up it to
/// launch off the lip and check the rover tumbles. Clear of the spawn and the obstacle course.
pub(super) const ROVER_TEST_RAMP: Ramp = Ramp {
    center_x: -4.5,
    half_width: 1.8,
    start_z: 1.0,
    run: 3.0,
    angle: std::f64::consts::FRAC_PI_6, // 30°
};

/// Whether the workshop Test drives on a generated moon (WI 775), and its seed. Set once at launch
/// from the `-- workshop moon [seed]` argument; when off (the default), Test uses the flat pad and every
/// existing behaviour is unchanged.
#[derive(Resource, Clone, Copy)]
pub(super) struct MoonMode {
    on: bool,
    seed: u64,
}

/// Radius (m) of the workshop's drivable moonlet (WI 775/776). Kept **above** the surface field's
/// amplitude-clamp threshold (~20 km) so crater walls stay in the WI 765-proven *drivable* slope
/// regime (below it the clamp forces 300 m of relief onto a tiny body → steep, un-driveable in low g),
/// while small enough that the horizon curves and km-scale craters are visible.
const MOONLET_RADIUS: f64 = 30_000.0;

/// Surface gravity (m/s²) of the moonlet — low, moon-like.
const MOONLET_GRAVITY: f64 = 1.6;

/// Parse `-- workshop moon [seed]` (WI 775): the moon ground is opt-in, so plain `-- workshop` stays
/// on the flat pad.
pub(super) fn parse_moon_mode() -> MoonMode {
    let args: Vec<String> = std::env::args().collect();
    let after: Vec<&String> = args
        .iter()
        .skip_while(|a| *a != "workshop")
        .skip(1)
        .collect();
    let on = after.first().map(|s| s.as_str()) == Some("moon");
    let seed = after
        .get(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(918_273_645);
    MoonMode { on, seed }
}

/// The Test-mode ground the rover contacts (WI 775): the flat pad [`Terrain`] or a spherical
/// [`SurfacePatch`] over a generated moon's analytic field. Both are a [`ContactSurface`], so the rover
/// step and every ground query route through one abstraction — a surface-source swap (WI 765), not a
/// force-law change. `Copy` so it threads through the step exactly as the old `Terrain` did.
#[derive(Clone, Copy)]
pub(super) enum TestGround {
    Flat(Terrain),
    Moon(SurfacePatch),
}

impl ContactSurface for TestGround {
    fn height(&self, x: f64, z: f64) -> f64 {
        match self {
            TestGround::Flat(t) => t.height(x, z),
            TestGround::Moon(p) => p.height(x, z),
        }
    }
    fn normal(&self, x: f64, z: f64) -> DVec3 {
        match self {
            TestGround::Flat(t) => ContactSurface::normal(t, x, z),
            TestGround::Moon(p) => p.normal(x, z),
        }
    }
    fn material_at(&self, x: f64, z: f64) -> sounding_sim::surface::SurfaceMaterial {
        match self {
            TestGround::Flat(t) => t.material_at(x, z),
            TestGround::Moon(p) => p.material_at(x, z),
        }
    }
}

impl TestGround {
    /// The flat pad terrain, if this is the flat ground (for the pad-only render/affordances).
    pub(super) fn flat(&self) -> Option<&Terrain> {
        match self {
            TestGround::Flat(t) => Some(t),
            TestGround::Moon(_) => None,
        }
    }
    pub(super) fn is_moon(&self) -> bool {
        matches!(self, TestGround::Moon(_))
    }
}

/// The moon Test render state (WI 775): the analytic field, the streamer, and the render mapping — held
/// only while driving on a moon (inserted on Test enter, removed on exit). The rover's *contact* ground
/// is the `SurfacePatch` in [`RoverState`](super::world::RoverState); this is the *visual* half.
#[derive(Resource)]
pub(super) struct MoonRender {
    pub(super) field: SurfaceField,
    pub(super) patch: SurfacePatch,
    /// Body-centre world offset (`(0,-radius,0)`), so the landing site is at the world origin.
    pub(super) body_center: DVec3,
    pub(super) streamer: ChunkStreamer,
    pub(super) material: Handle<StandardMaterial>,
    pub(super) radius: f64,
    pub(super) gravity: f64,
    pub(super) name: String,
    /// True until the near ground has streamed in (WI 777): the rover is frozen and a "Loading
    /// terrain…" indicator shows, so it doesn't sit on invisible ground while chunks build.
    pub(super) loading: bool,
    /// Frames spent loading — a safety timeout so loading always ends even if the streamer stalls.
    pub(super) load_frames: u32,
}

impl MoonRender {
    /// World position of a rover local-frame point (patch frame → body-centred → world).
    pub(super) fn rover_world(&self, local: DVec3) -> DVec3 {
        self.body_center + self.patch.local_to_world(local)
    }
}

/// Build the Test ground (WI 775): the flat pad `Terrain` (with the launch ramp), or — with
/// `-- workshop moon` — a generated cratered moon's `SurfacePatch` (landing at field-direction +Y so
/// the patch's local frame == the render frame) plus its [`MoonRender`] streaming state. Returns the
/// ground, the surface gravity to assemble the rover at, and the moon render state (if any).
pub(super) fn build_test_ground(
    moon_mode: &MoonMode,
    materials: &mut Assets<StandardMaterial>,
) -> (TestGround, f64, Option<MoonRender>) {
    if moon_mode.on {
        // A small **moonlet** (not a 200–2000 km body): the field's features are planetary-wavelength,
        // so on a big body the surface is dead-flat at rover scale. A ~12 km radius makes the horizon
        // curvature and the km-scale craters visible to drive across, while the analytic contact is
        // identical. Finer eye-level surface detail is a field-content follow-up (WI 763 territory).
        let radius = MOONLET_RADIUS;
        let gravity = MOONLET_GRAVITY;
        let field = SurfaceField::new(moon_mode.seed, radius);
        let patch = SurfacePatch::new(field, DVec3::Y);
        // Warm regolith so the surface reads as ground (a grey material vanished against the grey
        // background, WI 776); shadows (enabled on the moon sun) then give it relief/contrast.
        let material = materials.add(StandardMaterial {
            base_color: Color::srgb(0.60, 0.50, 0.38),
            perceptual_roughness: 1.0,
            ..default()
        });
        let mr = MoonRender {
            field,
            patch,
            body_center: DVec3::new(0.0, -radius, 0.0),
            streamer: ChunkStreamer::default(),
            material,
            radius,
            gravity,
            name: format!("Moonlet {:04X}", (moon_mode.seed & 0xFFFF) as u16),
            loading: true,
            load_frames: 0,
        };
        (TestGround::Moon(patch), gravity, Some(mr))
    } else {
        let terrain = Terrain {
            amplitude: 0.0,
            // A 30° wedge off to the side to drive up and launch off (WI 630 test affordance).
            ramp: Some(ROVER_TEST_RAMP),
            ..Default::default()
        };
        (TestGround::Flat(terrain), ROVER_GRAVITY, None)
    }
}
