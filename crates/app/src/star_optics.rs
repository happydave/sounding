//! The **atmospheric star-visibility optics mirror** (WI 1200, universe-gen
//! slice 8 — design item 8): pure CPU math that answers, for one sky-sprite
//! view ray, "how much of this star survives the atmosphere, and how much is
//! it washed out by daylight?" — computed from **the same `ScatteringMedium`
//! terms and `Atmosphere` geometry the GPU scattering pass consumes** (plan
//! I3: one source of optical truth), in the shader's own frame (Bevy
//! `functions.wgsl::get_view_position`: world origin on the surface, up = +Y,
//! `r = bottom_radius + camera_y × scene_units_to_m`).
//!
//! Why a mirror at all: the baked faint-field cubemap sits *behind*
//! `RenderSky`, whose dual-source blend multiplies it by per-channel
//! transmittance and buries it under exposure-scaled inscattering. The 256
//! live sprites are additive quads in the transparent phase, which runs
//! *after* `RenderSky` (bevy_pbr graph edge `MainOpaquePass → RenderSky →
//! MainTransparentPass`), so they bypass both terms. This module computes what
//! the pass would have done to them — extinction + reddening as physics
//! ([`transmittance`]), daylight washout as a calibrated veil law ([`veil`],
//! required because an *additive* sprite cannot be hidden by transmittance
//! alone: earthlike zenith T is ~0.6–0.95 per channel) — plus scintillation
//! ([`twinkle`]), the night-sky texture extinction cannot provide.
//!
//! Everything here is plain math over plain values: no ECS, no GPU, no
//! `Assets` — the caller (`star_sky::apply_sprite_optics`) snapshots the
//! camera's `Atmosphere` + medium and hands them in. The falloff formulas are
//! transcribed from `bevy_pbr::medium.rs` (its `Falloff::sample` is private),
//! including the normalised exponential — **not** the textbook `exp(−h/H)`;
//! the medium *values* are never copied, only read from the live asset.

use bevy::math::{Vec3, Vec3A};
use bevy::pbr::{Falloff, ScatteringMedium};

/// Quadrature sample count for one ray's optical depth. The self-consistency
/// test pins 40 vs 400 within 1 %, so the choice is cost, not correctness;
/// 40 matches the shader's own `transmittance_lut_samples` default.
pub const OPTICS_SAMPLES: usize = 40;

/// Daylight sky radiance scale, scene-linear luminance units (the same units
/// as sprite colours: `StandardMaterial` unlit output, not exposure-scaled).
/// Anchor: a daylit zenith sky is ~10⁴ cd/m²; through the sky scenes'
/// `ev100 13` exposure (≈ 10⁻⁴) that is order-1 in scene units, and sprites
/// peak near `SPRITE_BRIGHTNESS` = 3 — so the veil must swing well past both.
/// Artistic beyond the anchor (the `STAR_BOOST` precedent); settled by the
/// plan-B6 inspection.
pub const VEIL_B_DAY: f32 = 40.0;

/// Contrast weight in the veil law `v = S / (S + VEIL_K · B)`: how much
/// background radiance beats sprite radiance. 1.0 = the pure contrast ratio;
/// larger hides stars earlier in twilight. Tuned in B6.
pub const VEIL_K: f32 = 1.0;

/// The dawn ramp over `sin(sun elevation)`: washout is zero below
/// [`SUN_SIN_DARK`] (civil-twilight-ish) and full above [`SUN_SIN_BRIGHT`].
pub const SUN_SIN_DARK: f32 = -0.10;
/// See [`SUN_SIN_DARK`].
pub const SUN_SIN_BRIGHT: f32 = 0.25;

/// Scintillation amplitude at airmass 1 (zenith). Naked-eye twinkle exists
/// even at the zenith; it grows toward the horizon.
pub const SCINT_A0: f32 = 0.10;
/// Airmass exponent of the amplitude law (literature puts scintillation
/// growth near `X^0.8`; the exact value is look, not physics — tuned in B6).
pub const SCINT_EXP: f32 = 0.7;
/// Amplitude ceiling — a star may flicker, never vanish-and-double.
pub const SCINT_A_MAX: f32 = 0.35;

/// The atmosphere geometry the shader uses, snapshotted from the camera's
/// `Atmosphere` component + `AtmosphereSettings.scene_units_to_m` and the
/// camera's world-space height. All metres, f64 for the ray geometry.
#[derive(Clone, Copy, Debug)]
pub struct ShellGeometry {
    /// `Atmosphere::bottom_radius`, m.
    pub bottom_radius: f64,
    /// `Atmosphere::top_radius`, m.
    pub top_radius: f64,
    /// Camera radius `r₀ = bottom + max(0, camera_y × scene_units_to_m)`,
    /// clamped into `[bottom, ∞)` the way the shader clamps to the surface.
    pub camera_radius: f64,
}

impl ShellGeometry {
    /// Builds the geometry from the camera's component values, mirroring
    /// `get_view_position` (clamp below the surface to the surface).
    pub fn new(bottom_radius: f32, top_radius: f32, camera_y_m: f64) -> Self {
        let bottom = bottom_radius as f64;
        Self {
            bottom_radius: bottom,
            top_radius: top_radius as f64,
            camera_radius: (bottom + camera_y_m).max(bottom),
        }
    }
}

/// What one ray meets: the `[t_enter, t_exit]` metres of shell it crosses,
/// and whether it ends on the ground (the star is behind the planet).
#[derive(Clone, Copy, Debug, PartialEq)]
enum RayPath {
    /// Never touches the shell (camera above `top_radius`, looking away).
    Misses,
    /// Crosses atmosphere over `[enter, exit]` and leaves through the top.
    Through { enter: f64, exit: f64 },
    /// Crosses atmosphere over `[enter, exit]` and hits the surface at `exit`.
    Grounded { enter: f64, exit: f64 },
}

/// Distances `t ≥ 0` where the ray from radius `r` with `mu = cos(zenith
/// angle)` meets the sphere of radius `radius`; the standard quadratic (the
/// origin sits `r` above the planet centre on the +Y axis; `mu` fixes the
/// geometry — azimuth cancels).
fn sphere_hits(r: f64, mu: f64, radius: f64) -> Option<(f64, f64)> {
    // |P + t d|² = radius² with P·d = r·mu, |P| = r, |d| = 1.
    let b = r * mu;
    let c = r * r - radius * radius;
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    Some((-b - s, -b + s))
}

/// Classifies the ray against the shell.
fn ray_path(geo: &ShellGeometry, mu: f64) -> RayPath {
    let r = geo.camera_radius;
    let top = sphere_hits(r, mu, geo.top_radius);
    let Some((_, top_exit)) = top else {
        return RayPath::Misses; // outside, aimed wide of the shell entirely
    };
    if top_exit <= 0.0 {
        return RayPath::Misses; // shell is entirely behind the camera
    }
    let enter = if r <= geo.top_radius {
        0.0
    } else {
        match top {
            Some((t0, _)) if t0 > 0.0 => t0,
            _ => return RayPath::Misses, // inside-out grazing: no forward entry
        }
    };
    // Ground hit: the first positive root against the bottom sphere.
    if let Some((g0, g1)) = sphere_hits(r, mu, geo.bottom_radius) {
        let ground = if g0 > 1e-3 {
            Some(g0)
        } else if g1 > 1e-3 && mu < 0.0 {
            Some(g1)
        } else {
            None
        };
        if let Some(g) = ground {
            if g < top_exit {
                return RayPath::Grounded { enter, exit: g };
            }
        }
    }
    RayPath::Through {
        enter,
        exit: top_exit,
    }
}

/// The falloff-parameter `p ∈ [0, 1]` at radius `r`: 1 at the surface, 0 at
/// the shell top, linear in radius between (the medium LUT's own mapping).
fn falloff_p(geo: &ShellGeometry, r: f64) -> f32 {
    let span = (geo.top_radius - geo.bottom_radius).max(1.0);
    (1.0 - (r - geo.bottom_radius) / span).clamp(0.0, 1.0) as f32
}

/// `Falloff` sampled exactly as `bevy_pbr::medium.rs` samples it (the
/// function there is private, so the formulas are transcribed — normalised
/// exponential and all; the *values* still come from the live asset).
fn sample_falloff(f: &Falloff, p: f32) -> f32 {
    match f {
        Falloff::Linear => p,
        Falloff::Exponential { scale } => {
            if *scale == 0.0 {
                p
            } else {
                let s = -1.0 / scale;
                let exp_p_s = ((1.0 - p) * s).exp();
                let exp_s = s.exp();
                (exp_p_s - exp_s) / (1.0 - exp_s)
            }
        }
        Falloff::Tent { center, width } => (1.0 - (p - center).abs() / (0.5 * width)).max(0.0),
        // Curves carry their own sample; out-of-range → no density.
        Falloff::Curve(curve) => bevy::math::Curve::sample(&**curve, p).unwrap_or(0.0),
    }
}

/// Per-channel optical depth along the ray with `mu = cos(zenith angle)`,
/// midpoint quadrature with `samples` points. Returns `(τ_rgb, grounded)`.
fn optical_depth(
    geo: &ShellGeometry,
    medium: &ScatteringMedium,
    mu: f64,
    samples: usize,
) -> (Vec3A, bool) {
    let (enter, exit, grounded) = match ray_path(geo, mu) {
        RayPath::Misses => return (Vec3A::ZERO, false),
        RayPath::Through { enter, exit } => (enter, exit, false),
        RayPath::Grounded { enter, exit } => (enter, exit, true),
    };
    let length = (exit - enter).max(0.0);
    let dt = length / samples as f64;
    let r0 = geo.camera_radius;
    let mut tau = Vec3A::ZERO;
    for i in 0..samples {
        let t = enter + (i as f64 + 0.5) * dt;
        // Radius at distance t: |P + t d| with P·d = r·mu.
        let r = (r0 * r0 + t * t + 2.0 * r0 * t * mu).sqrt();
        let p = falloff_p(geo, r);
        for term in &medium.terms {
            let density = sample_falloff(&term.falloff, p);
            if density > 0.0 {
                let k = Vec3A::from(term.absorption) + Vec3A::from(term.scattering);
                tau += k * (density * dt as f32);
            }
        }
    }
    (tau, grounded)
}

/// Per-channel transmittance of a star seen along `dir` (render frame,
/// need not be normalised; up = +Y): `exp(−τ)`, and **0 when the ray ends on
/// the planet** — a star behind the ground is occluded, not reddened.
/// A ray that never meets the shell is 1 (plan edge case).
///
/// The single-ray reference API: production's hot path is [`ray_optics`]
/// (one shared quadrature); this form is exercised by the unit tests.
#[cfg_attr(not(test), allow(dead_code))]
pub fn transmittance(geo: &ShellGeometry, medium: &ScatteringMedium, dir: Vec3) -> Vec3 {
    let mu = (dir.normalize_or_zero().y as f64).clamp(-1.0, 1.0);
    let (tau, grounded) = optical_depth(geo, medium, mu, OPTICS_SAMPLES);
    if grounded {
        return Vec3::ZERO;
    }
    Vec3::from(Vec3A::new((-tau.x).exp(), (-tau.y).exp(), (-tau.z).exp()))
}

/// Relative airmass of the ray: mean optical depth along `dir` over the mean
/// depth at the zenith from the same camera (1 at the zenith by construction,
/// growing toward the horizon). Grounded or depth-free rays report 0 —
/// nothing to scintillate through (or nothing visible). Reference API like
/// [`transmittance`]; production uses [`ray_optics`].
#[cfg_attr(not(test), allow(dead_code))]
pub fn airmass(geo: &ShellGeometry, medium: &ScatteringMedium, dir: Vec3) -> f32 {
    let mu = (dir.normalize_or_zero().y as f64).clamp(-1.0, 1.0);
    let (tau, grounded) = optical_depth(geo, medium, mu, OPTICS_SAMPLES);
    if grounded {
        return 0.0;
    }
    let (zenith, _) = optical_depth(geo, medium, 1.0, OPTICS_SAMPLES);
    let (t_mean, z_mean) = (
        (tau.x + tau.y + tau.z) / 3.0,
        (zenith.x + zenith.y + zenith.z) / 3.0,
    );
    if z_mean <= 0.0 {
        0.0
    } else {
        t_mean / z_mean
    }
}

/// Mean zenith optical depth from the camera — computed once per frame and
/// shared across every sprite's [`ray_optics`] call (airmass needs it).
pub fn zenith_tau_mean(geo: &ShellGeometry, medium: &ScatteringMedium) -> f32 {
    let (tau, _) = optical_depth(geo, medium, 1.0, OPTICS_SAMPLES);
    (tau.x + tau.y + tau.z) / 3.0
}

/// One ray's `(transmittance, relative airmass)` in a single integration —
/// the per-sprite hot path ([`transmittance`] + [`airmass`] share their
/// quadrature here instead of integrating twice). Grounded rays are
/// `(0, 0)`: occluded, nothing to scintillate.
pub fn ray_optics(
    geo: &ShellGeometry,
    medium: &ScatteringMedium,
    dir: Vec3,
    zenith_mean: f32,
) -> (Vec3, f32) {
    let mu = (dir.normalize_or_zero().y as f64).clamp(-1.0, 1.0);
    let (tau, grounded) = optical_depth(geo, medium, mu, OPTICS_SAMPLES);
    if grounded {
        return (Vec3::ZERO, 0.0);
    }
    let t = Vec3::new((-tau.x).exp(), (-tau.y).exp(), (-tau.z).exp());
    let mean = (tau.x + tau.y + tau.z) / 3.0;
    let x = if zenith_mean > 0.0 {
        mean / zenith_mean
    } else {
        0.0
    };
    (t, x)
}

/// The daylight veil: how visible a sprite of scene-linear luminance
/// `sprite_lum` stays against the estimated background sky radiance along its
/// ray. `sun_sin` = sin(sun elevation); `t_mean` = the ray's mean
/// transmittance (scattered light needs scatterers: a thin path scatters
/// little sky into the line of sight). Returns `v ∈ [0, 1]`, 1 = night.
pub fn veil(sun_sin: f32, t_mean: f32, sprite_lum: f32) -> f32 {
    let ramp = smoothstep(SUN_SIN_DARK, SUN_SIN_BRIGHT, sun_sin);
    let background = VEIL_B_DAY * ramp * (1.0 - t_mean).clamp(0.0, 1.0);
    let s = sprite_lum.max(1e-6);
    s / (s + VEIL_K * background)
}

/// Scintillation amplitude for relative airmass `x` (0 ⇒ no twinkle).
pub fn twinkle_amplitude(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    (SCINT_A0 * x.powf(SCINT_EXP)).clamp(0.0, SCINT_A_MAX)
}

/// The scintillation factor at time `t` seconds for a sprite with hash
/// `seed`: mean-1 by construction (a sum of sines), bounded to
/// `[1 − a, 1 + a]`. Deterministic in `(seed, t)`.
pub fn twinkle(seed: u64, t: f32, amplitude: f32) -> f32 {
    if amplitude <= 0.0 {
        return 1.0;
    }
    // Two incommensurate frequencies + hash-spread phases: flicker, not pulse.
    let phase1 = (seed % 6283) as f32 * 1e-3; // [0, 2π)
    let phase2 = (seed / 6283 % 6283) as f32 * 1e-3;
    let f1 = 2.3 + (seed % 17) as f32 * 0.11; // ~2.3–4.1 Hz
    let f2 = 5.7 + (seed % 13) as f32 * 0.23; // ~5.7–8.5 Hz
    let tau = std::f32::consts::TAU;
    let n = 0.6 * (tau * f1 * t + phase1).sin() + 0.4 * (tau * f2 * t + phase2).sin();
    1.0 + amplitude * n
}

/// A stable per-sprite seed from its address string (FNV-1a 64).
pub fn sprite_seed(address: &str) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in address.as_bytes() {
        h ^= *b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// Hermite smoothstep on `[e0, e1]`.
fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Earth's shell (the `Atmosphere::earthlike` geometry) from sea level.
    fn earth() -> ShellGeometry {
        ShellGeometry::new(6_360_000.0, 6_460_000.0, 0.0)
    }

    fn earth_medium() -> ScatteringMedium {
        // Resolutions only matter for GPU LUT creation; the CPU reads terms.
        ScatteringMedium::earthlike(16, 16)
    }

    /// Plan B1: 40-sample vs 400-sample quadrature agree within 1 % per
    /// channel (the count is cost, not correctness). Independent of every
    /// tunable constant.
    #[test]
    fn quadrature_is_self_consistent() {
        let (geo, medium) = (earth(), earth_medium());
        for mu in [1.0, 0.5, 0.1, 0.0] {
            let (a, ga) = optical_depth(&geo, &medium, mu, 40);
            let (b, gb) = optical_depth(&geo, &medium, mu, 400);
            assert_eq!(ga, gb);
            for c in 0..3 {
                let (x, y) = (a[c], b[c]);
                assert!(
                    (x - y).abs() <= 0.01 * y.max(1e-6),
                    "mu {mu} channel {c}: {x} vs {y}"
                );
            }
        }
    }

    /// Plan B1: reddening ordering (blue extinguished most), strict
    /// monotonicity in elevation, horizon ≪ zenith, and the banded
    /// sea-level zenith anchors (generous — the falloff is Bevy's normalised
    /// exponential, not the textbook one). Independent of the veil/twinkle
    /// constants.
    #[test]
    fn earthlike_transmittance_reddens_and_orders() {
        let (geo, medium) = (earth(), earth_medium());
        let zenith = transmittance(&geo, &medium, Vec3::Y);
        assert!(zenith.x > zenith.y && zenith.y > zenith.z, "{zenith:?}");
        assert!((0.5..=0.85).contains(&zenith.z), "blue {}", zenith.z);
        assert!((0.85..=0.995).contains(&zenith.x), "red {}", zenith.x);
        // Strictly more sky survives the higher you look.
        let mut last = Vec3::ZERO;
        for elev_deg in [1.0_f32, 5.0, 15.0, 45.0, 90.0] {
            let (s, c) = elev_deg.to_radians().sin_cos();
            let t = transmittance(&geo, &medium, Vec3::new(c, s, 0.0));
            assert!(
                t.x > last.x && t.y > last.y && t.z > last.z,
                "elev {elev_deg}: {t:?} !> {last:?}"
            );
            last = t;
        }
        // Horizon ≪ zenith (mean).
        let horizon = transmittance(&geo, &medium, Vec3::X);
        assert!(horizon.element_sum() < 0.25 * zenith.element_sum());
    }

    /// Plan B1 edge cases: a ray that misses the shell is exactly 1; no
    /// medium terms ⇒ exactly 1; below-surface camera clamps to the surface
    /// value; a downward ray from altitude is grounded ⇒ 0.
    #[test]
    fn edges_miss_airless_clamp_ground() {
        let medium = earth_medium();
        // Camera 500 km up (above the 100 km shell), looking up: miss.
        let high = ShellGeometry::new(6_360_000.0, 6_460_000.0, 500_000.0);
        assert_eq!(transmittance(&high, &medium, Vec3::Y), Vec3::ONE);
        // Looking down from up there: grounded ⇒ occluded.
        assert_eq!(transmittance(&high, &medium, -Vec3::Y), Vec3::ZERO);
        // A medium with no terms extinguishes nothing.
        let empty = ScatteringMedium::new(16, 16, []);
        assert_eq!(transmittance(&earth(), &empty, Vec3::Y), Vec3::ONE);
        // Below the surface = at the surface (the shader's clamp).
        let sunk = ShellGeometry::new(6_360_000.0, 6_460_000.0, -5_000.0);
        assert_eq!(
            transmittance(&sunk, &medium, Vec3::Y),
            transmittance(&earth(), &medium, Vec3::Y)
        );
        // Slightly above the horizon from sea level still escapes (not
        // grounded): tangent geometry.
        let grazing = transmittance(&earth(), &medium, Vec3::new(1.0, 0.01, 0.0));
        assert!(grazing.element_sum() > 0.0);
    }

    /// Plan B1: airmass is 1 at the zenith, monotonic to the horizon, finite;
    /// grounded rays report 0.
    #[test]
    fn airmass_grows_toward_horizon() {
        let (geo, medium) = (earth(), earth_medium());
        assert!((airmass(&geo, &medium, Vec3::Y) - 1.0).abs() < 1e-3);
        let mut last = 0.0;
        for elev_deg in [90.0_f32, 45.0, 15.0, 5.0, 1.0] {
            let (s, c) = elev_deg.to_radians().sin_cos();
            let x = airmass(&geo, &medium, Vec3::new(c, s, 0.0));
            assert!(x.is_finite() && x > last, "elev {elev_deg}: {x} !> {last}");
            last = x;
        }
        assert!(last > 5.0, "horizon-ward airmass should be large: {last}");
        let high = ShellGeometry::new(6_360_000.0, 6_460_000.0, 500_000.0);
        assert_eq!(airmass(&high, &medium, -Vec3::Y), 0.0);
    }

    /// Plan B1: the veil is 1 (invisible-effect) below the dark ramp end,
    /// falls toward 0 as background swamps the sprite, and is monotonic in
    /// sun elevation. Depends deliberately on the *shape* (ramp endpoints,
    /// contrast law), not on `VEIL_B_DAY`/`VEIL_K` magnitudes.
    #[test]
    fn veil_follows_the_sun() {
        // Night: sun well below the ramp.
        assert_eq!(veil(-0.5, 0.5, 3.0), 1.0);
        // Day beats night for the same sprite and path.
        let day = veil(1.0, 0.5, 3.0);
        assert!(day < veil(0.0, 0.5, 3.0));
        // Monotonic in sun elevation.
        let mut last = 1.1;
        for sun in [-0.2_f32, 0.0, 0.1, 0.2, 0.5, 1.0] {
            let v = veil(sun, 0.5, 3.0);
            assert!(v <= last, "sun {sun}: {v} !<= {last}");
            last = v;
        }
        // A clear path (t_mean → 1) scatters nothing into the eye: no veil.
        assert_eq!(veil(1.0, 1.0, 3.0), 1.0);
        // A brighter sprite survives longer than a dim one at midday.
        assert!(veil(1.0, 0.5, 3.0) > veil(1.0, 0.5, 0.05));
    }

    /// Plan B5: the per-frame optics bound, measured (run with
    /// `cargo test -p sounding report_optics -- --ignored --nocapture`).
    /// 256 sprites × one shared-quadrature `ray_optics` each — the whole
    /// per-frame math load of `apply_sprite_optics` minus the material writes.
    #[test]
    #[ignore]
    fn report_optics_performance() {
        let (geo, medium) = (earth(), earth_medium());
        let zenith = zenith_tau_mean(&geo, &medium);
        let dirs: Vec<Vec3> = (0..256)
            .map(|i| {
                let a = i as f32 * 0.3;
                Vec3::new(
                    a.cos() * 0.8,
                    (i as f32 / 256.0) * 0.9 + 0.05,
                    a.sin() * 0.8,
                )
            })
            .collect();
        let t0 = std::time::Instant::now();
        let frames = 100;
        let mut acc = 0.0f32;
        for f in 0..frames {
            for d in &dirs {
                let (t, x) = ray_optics(&geo, &medium, *d, zenith);
                acc += t.x + x + f as f32 * 0.0;
            }
        }
        let per_frame = t0.elapsed().as_secs_f64() * 1e3 / frames as f64;
        println!("optics: 256 sprites/frame = {per_frame:.3} ms (accumulator {acc:.1})");
    }

    /// Plan B1: twinkle is bounded by its amplitude, exactly 1 at amplitude
    /// 0, deterministic in (seed, t), and mean ≈ 1 over a long window.
    #[test]
    fn twinkle_is_bounded_fair_and_deterministic() {
        assert_eq!(twinkle(42, 1.23, 0.0), 1.0);
        assert_eq!(twinkle_amplitude(0.0), 0.0);
        assert!(twinkle_amplitude(50.0) <= SCINT_A_MAX + 1e-6);
        let seed = sprite_seed("g:1/2/3/hyg/32349");
        let a = 0.2;
        let mut sum = 0.0;
        let n = 10_000;
        for i in 0..n {
            let t = i as f32 * 0.0173; // incommensurate with the frequencies
            let w = twinkle(seed, t, a);
            assert!((1.0 - a - 1e-4..=1.0 + a + 1e-4).contains(&w), "{w}");
            assert_eq!(w, twinkle(seed, t, a));
            sum += w;
        }
        let mean = sum / n as f32;
        assert!((mean - 1.0).abs() < 0.01, "mean {mean}");
        // Different sprites flicker on different schedules.
        assert_ne!(
            twinkle(sprite_seed("a"), 1.0, a),
            twinkle(sprite_seed("b"), 1.0, a)
        );
    }
}
