//! The **scene sun rig** (WI 1200, universe-gen slice 8): makes night
//! reachable. Every sky scene's `DirectionalLight` is tagged [`SceneSun`];
//! this rig can then swing it — over the bus (`DebugCommand::SetSun` on
//! `POST /debug`) or from the keyboard (`N` cycles day → dusk → night) — and
//! the atmosphere's sky, sun disc and ambient follow the light natively.
//!
//! Below the horizon a `DirectionalLight` would keep lighting geometry from
//! underneath (Bevy does not know the planet is in the way), so the rig
//! scales `illuminance` by a smooth [`horizon_factor`] — full sun above
//! ~+5°, extinguished below ~−2°. The authored spawn pose and illuminance
//! are captured on tag ([`SunAuthored`]) and restored exactly by the day
//! preset. The current sun state is published ([`SunState`]) for the F8
//! overlay and `GET /sky`.

use crate::debug_control::DebugCommand;
use crate::frame_order::FrameSystems;
use bevy::prelude::*;
use serde::Serialize;

/// Tags a scene's sun for the rig (the scene adds it to its
/// `DirectionalLight` spawn).
#[derive(Component)]
pub struct SceneSun;

/// The authored spawn pose + illuminance, captured when the tag appears —
/// the "day" preset restores these exactly.
#[derive(Component, Clone, Copy)]
pub struct SunAuthored {
    pub rotation: Quat,
    pub illuminance: f32,
}

/// The preset the `N` key cycles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SunPreset {
    /// The scene's authored pose.
    #[default]
    Day,
    /// Elevation −2°: twilight, stars emerging over the glow.
    Dusk,
    /// Elevation −25°: full night.
    Night,
    /// Placed by an explicit `SetSun` — not on the key cycle.
    Custom,
}

impl SunPreset {
    /// The `N`-key order (custom re-enters at day).
    pub fn next(self) -> Self {
        match self {
            SunPreset::Day => SunPreset::Dusk,
            SunPreset::Dusk => SunPreset::Night,
            SunPreset::Night | SunPreset::Custom => SunPreset::Day,
        }
    }

    /// The preset's elevation, degrees — `None` for day (authored pose).
    pub fn elevation_deg(self) -> Option<f64> {
        match self {
            SunPreset::Day | SunPreset::Custom => None,
            SunPreset::Dusk => Some(-2.0),
            SunPreset::Night => Some(-25.0),
        }
    }
}

/// The published sun state (F8 overlay, `GET /sky`).
#[derive(Resource, Default, Clone, Serialize)]
pub struct SunState {
    /// A tagged sun exists in this scene.
    pub available: bool,
    /// Sun elevation above the horizon, degrees (negative = below).
    pub elevation_deg: f64,
    /// Sun azimuth, degrees (0 = `+X`, increasing toward `+Z`).
    pub azimuth_deg: f64,
    /// The active preset.
    pub preset: SunPreset,
    /// The illuminance scale currently applied ([`horizon_factor`]).
    pub horizon_factor: f32,
}

/// The illuminance scale for a sun at `sin(elevation)`: 1 above ~+5°
/// (sin ≈ 0.087), 0 below ~−2° (sin ≈ −0.035), smooth between — so a
/// below-horizon sun stops uplighting geometry the planet should shadow
/// (plan B3).
pub fn horizon_factor(sun_sin: f32) -> f32 {
    let t = ((sun_sin + 0.035) / (0.087 + 0.035)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The unit direction *toward* the sun for elevation/azimuth degrees.
pub fn sun_direction(elevation_deg: f64, azimuth_deg: f64) -> Vec3 {
    let (es, ec) = elevation_deg.to_radians().sin_cos();
    let (as_, ac) = azimuth_deg.to_radians().sin_cos();
    Vec3::new((ec * ac) as f32, es as f32, (ec * as_) as f32)
}

/// The light rotation whose −Z (light travel) points away from the sun.
pub fn sun_rotation(elevation_deg: f64, azimuth_deg: f64) -> Quat {
    let dir = -sun_direction(elevation_deg, azimuth_deg);
    // Near-vertical light: fall back to +X as the basis up (degenerate cross).
    let up = if dir.cross(Vec3::Y).length() < 1e-4 {
        Vec3::X
    } else {
        Vec3::Y
    };
    Transform::default().looking_to(dir, up).rotation
}

/// The (elevation°, azimuth°) a light rotation encodes (inverse of
/// [`sun_rotation`] wherever elevation is not ±90°).
pub fn sun_angles(rotation: Quat) -> (f64, f64) {
    let sun = -(rotation * Vec3::NEG_Z); // −forward = toward the sun
    let elevation = (sun.y.clamp(-1.0, 1.0) as f64).asin().to_degrees();
    let azimuth = (sun.z as f64).atan2(sun.x as f64).to_degrees();
    (elevation, azimuth)
}

/// Captures the authored pose the frame a [`SceneSun`] tag appears.
#[allow(clippy::type_complexity)]
fn register_sun(
    mut commands: Commands,
    suns: Query<(Entity, &Transform, &DirectionalLight), (With<SceneSun>, Without<SunAuthored>)>,
) {
    for (e, tf, light) in &suns {
        commands.entity(e).insert(SunAuthored {
            rotation: tf.rotation,
            illuminance: light.illuminance,
        });
    }
}

/// Applies `SetSun` bus commands and the `N`-key preset cycle to every
/// tagged sun, scaling illuminance by [`horizon_factor`]. Lenient no-op
/// without a tagged sun.
fn apply_sun(
    mut reader: MessageReader<DebugCommand>,
    keys: Res<ButtonInput<KeyCode>>,
    mut state: ResMut<SunState>,
    mut suns: Query<(&mut Transform, &mut DirectionalLight, &SunAuthored), With<SceneSun>>,
) {
    // Wanted pose this frame, if any input arrived.
    let mut wanted: Option<(SunPreset, Option<(f64, f64)>)> = None;
    for cmd in reader.read() {
        if let DebugCommand::SetSun {
            elevation_deg,
            azimuth_deg,
        } = cmd
        {
            wanted = Some((SunPreset::Custom, Some((*elevation_deg, *azimuth_deg))));
        }
    }
    if keys.just_pressed(KeyCode::KeyN) {
        wanted = Some((state.preset.next(), None));
    }
    let Some((preset, angles)) = wanted else {
        return;
    };
    for (mut tf, mut light, authored) in &mut suns {
        let rotation = match (preset, angles) {
            (_, Some((elev, azim))) => sun_rotation(elev, azim),
            (SunPreset::Day, None) | (SunPreset::Custom, None) => authored.rotation,
            (p, None) => {
                // Dusk/night presets keep the authored azimuth.
                let (_, azimuth) = sun_angles(authored.rotation);
                sun_rotation(p.elevation_deg().unwrap_or(0.0), azimuth)
            }
        };
        tf.rotation = rotation;
        let (elevation, _) = sun_angles(rotation);
        light.illuminance =
            authored.illuminance * horizon_factor(elevation.to_radians().sin() as f32);
    }
    state.preset = preset;
}

/// Publishes the current sun pose each frame (overlay + `GET /sky`).
pub(crate) fn publish_sun(
    mut state: ResMut<SunState>,
    suns: Query<(&Transform, &DirectionalLight, &SunAuthored), With<SceneSun>>,
) {
    match suns.iter().next() {
        Some((tf, light, authored)) => {
            let (elevation, azimuth) = sun_angles(tf.rotation);
            state.available = true;
            state.elevation_deg = elevation;
            state.azimuth_deg = azimuth;
            state.horizon_factor = if authored.illuminance > 0.0 {
                light.illuminance / authored.illuminance
            } else {
                1.0
            };
        }
        None => *state = SunState::default(),
    }
}

/// Registers the rig. Global (like `DebugControlPlugin`): inert in scenes
/// without a [`SceneSun`].
pub struct SunRigPlugin;

impl Plugin for SunRigPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<SunState>().add_systems(
            Update,
            (register_sun, apply_sun, publish_sun)
                .chain()
                .in_set(FrameSystems::Follow)
                .after(crate::debug_control::publish_camera_pose),
        );
        crate::frame_order::order_frame_systems(app);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Plan B3: the preset cycle order, custom re-entering at day.
    #[test]
    fn preset_cycle_is_day_dusk_night() {
        assert_eq!(SunPreset::Day.next(), SunPreset::Dusk);
        assert_eq!(SunPreset::Dusk.next(), SunPreset::Night);
        assert_eq!(SunPreset::Night.next(), SunPreset::Day);
        assert_eq!(SunPreset::Custom.next(), SunPreset::Day);
    }

    /// Plan B3: the horizon law — endpoints and monotonicity. Pinned at the
    /// documented ramp (−2°…+5°), not at any tunable optics constant.
    #[test]
    fn horizon_factor_extinguishes_below_the_horizon() {
        assert_eq!(horizon_factor(-0.5), 0.0);
        assert_eq!(horizon_factor((-3.0_f32).to_radians().sin()), 0.0);
        assert_eq!(horizon_factor(0.5), 1.0);
        assert_eq!(horizon_factor((6.0_f32).to_radians().sin()), 1.0);
        let mut last = -0.1;
        for deg in [-3.0_f32, -1.0, 0.0, 1.5, 3.0, 6.0] {
            let f = horizon_factor(deg.to_radians().sin());
            assert!(f >= last, "{deg}°: {f} < {last}");
            last = f;
        }
    }

    /// Plan B3: elevation/azimuth → rotation → angles round-trips, and the
    /// rotation lights *away from* the sun.
    #[test]
    fn sun_rotation_round_trips() {
        for (e, a) in [(30.0, 40.0), (-2.0, 120.0), (-25.0, -60.0), (75.0, 0.0)] {
            let (er, ar) = sun_angles(sun_rotation(e, a));
            assert!((er - e).abs() < 1e-3, "elev {e} → {er}");
            let da = ((ar - a).rem_euclid(360.0) + 180.0).rem_euclid(360.0) - 180.0;
            assert!(da.abs() < 1e-3, "azim {a} → {ar}");
            // Light forward is opposite the sun direction.
            let fwd = sun_rotation(e, a) * Vec3::NEG_Z;
            assert!(fwd.dot(sun_direction(e, a)) < -0.999);
        }
    }

    /// The bus envelope: `SetSun` parses with `azimuth_deg` optional.
    #[test]
    fn set_sun_parses_from_the_bus() {
        let full: DebugCommand =
            serde_json::from_str(r#"{"set_sun":{"elevation_deg":-25.0,"azimuth_deg":40.0}}"#)
                .unwrap();
        assert_eq!(
            full,
            DebugCommand::SetSun {
                elevation_deg: -25.0,
                azimuth_deg: 40.0
            }
        );
        let short: DebugCommand =
            serde_json::from_str(r#"{"set_sun":{"elevation_deg":-2.0}}"#).unwrap();
        assert_eq!(
            short,
            DebugCommand::SetSun {
                elevation_deg: -2.0,
                azimuth_deg: 0.0
            }
        );
    }
}
