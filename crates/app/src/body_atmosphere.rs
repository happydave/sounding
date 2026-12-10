//! The atmosphere of a spherical body (`surface` and `moon`, WI 2987; `dive`, the scenario scenes
//! and `planet`, WI 3003): Bevy's `Atmosphere` entity placed at the body centre, and the
//! scattering medium derived from the body's scale height.
//!
//! The renderer measures the camera's altitude from the atmosphere entity's translation
//! (`bevy_pbr` `extract_atmosphere`). The floating origin pins the camera to render X/Z = 0, so an
//! atmosphere left at Bevy's default placement (`inner_radius` below the render origin) would sit
//! under the camera wherever it flies. A [`WorldPlacement`] at the body centre lets the floating
//! origin rebase it with the terrain.

use bevy::light::atmosphere::{Falloff, PhaseFunction, ScatteringMedium, ScatteringTerm};
use bevy::light::Atmosphere;
use bevy::math::DVec3;
use bevy::prelude::*;
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::surface_mesh::AtmosphereParams;

use crate::floating_origin::WorldPlacement;

/// Earth's Rayleigh scale height, metres. The medium's coefficients are Earth's, so scaling them
/// by `EARTH_SCALE_HEIGHT_M / H` keeps Earth's vertical optical depth on a body of scale height `H`.
const EARTH_SCALE_HEIGHT_M: f32 = 8_000.0;

/// Mie (aerosol) scale height as a fraction of the Rayleigh one: Earth's 1.2 km over 8 km.
const MIE_SCALE_HEIGHT_RATIO: f32 = 1.2 / 8.0;

/// Spawns the body's atmosphere entity, centred on `centre` (world metres), and returns it.
pub fn spawn_body_atmosphere(
    commands: &mut Commands,
    params: &AtmosphereParams,
    centre: DVec3,
    media: &mut Assets<ScatteringMedium>,
) -> Entity {
    commands
        .spawn((
            Atmosphere {
                inner_radius: params.bottom_radius,
                outer_radius: params.top_radius,
                ground_albedo: Vec3::from_array(params.ground_albedo),
                medium: media.add(body_medium(params)),
            },
            Transform::default(),
            WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, centre)),
        ))
        .id()
}

/// The scattering medium for a body's shell: Earth's Rayleigh, Mie and ozone terms (Hillaire 2020),
/// with the scale heights taken from the body and the density scaled to Earth's vertical column.
/// Not Bevy 0.19's `ScatteringMedium::earth`, which swaps the Mie scattering and absorption and
/// sizes its scale heights for a 60 km shell (fixed upstream in bevy#26143).
pub fn body_medium(params: &AtmosphereParams) -> ScatteringMedium {
    let h = params.scale_height;
    let shell = params.top_radius - params.bottom_radius;
    ScatteringMedium::new(
        256,
        256,
        [
            ScatteringTerm {
                absorption: Vec3::ZERO,
                scattering: Vec3::new(5.802e-6, 13.558e-6, 33.100e-6),
                falloff: Falloff::Exponential { scale: h / shell },
                phase: PhaseFunction::Rayleigh,
            },
            ScatteringTerm {
                absorption: Vec3::splat(0.444e-6),
                scattering: Vec3::splat(3.996e-6),
                falloff: Falloff::Exponential {
                    scale: MIE_SCALE_HEIGHT_RATIO * h / shell,
                },
                phase: PhaseFunction::Mie { asymmetry: 0.8 },
            },
            // Ozone: a 30 km layer peaking at 25 km on Earth's shell, so its fraction of the shell
            // carries over.
            ScatteringTerm {
                absorption: Vec3::new(0.650e-6, 1.881e-6, 0.085e-6),
                scattering: Vec3::ZERO,
                falloff: Falloff::Tent {
                    center: 0.75,
                    width: 0.3,
                },
                phase: PhaseFunction::Isotropic,
            },
        ],
    )
    .with_density_multiplier(EARTH_SCALE_HEIGHT_M / h)
    .with_label("body_atmosphere")
}

#[cfg(test)]
mod tests;
