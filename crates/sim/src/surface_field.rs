//! Procedural surface field (WI 763).
//!
//! The spherical analog of [`crate::terrain`]: a **pure, deterministic** function
//! from a [`BodyAsset`](crate::body_asset::BodyAsset) and a direction on the body
//! to a surface **elevation** (metres, relative to the reference radius) and a
//! **surface material**. This is the single analytic surface both the renderer
//! (WI 764, which tessellates it on a spherified-cube quadtree) and physics /
//! contact (WI 765, which queries it directly) will read — never a mesh, so the
//! contact point can't "pop" under LOD or floating-origin rebasing.
//!
//! **Seamless by construction.** Noise is sampled at the **3D unit-sphere
//! position** (the direction), not a 2D per-face parameterization, so the field
//! is continuous over the whole sphere with no cube-face/chunk seams. The noise
//! input is a unit vector, so it stays small regardless of body radius — radius
//! only scales the elevation amplitude, so there is no planetary-precision issue
//! in the field itself.
//!
//! **Bounded crater cost (R3).** Craters are a deterministic seed-derived
//! population addressed by 3D spatial cell hashes — since WI 782 a small fixed
//! set of **octaves** ([`CRATER_OCTAVES`]: large/sparse/deep, medium, small/
//! dense/shallow) on **pairwise-incommensurate lattice frequencies**, so no two
//! octaves' cell periods align and the population reads as a natural
//! distribution instead of a single lattice's rows/chains. An elevation sample
//! sums, per octave, only the query's own + adjacent cells (a fixed 3×3×3 =
//! 27-cell neighbourhood). Each neighbourhood is **exact by construction**
//! (WI 866, held per octave): a crater is a *lattice-space* ball around its
//! unnormalized jittered centre, its reach is strictly below one cell per axis,
//! and its centre lies inside its own cell — so any crater able to influence a
//! query lives in one of the 27 cells, and nothing pops in or out as the query
//! crosses a lattice plane. Per-sample cost is therefore a constant (octaves ×
//! 27 cells), **independent of the total crater count**, and the crater term is
//! continuous (every profile exactly zero at reach, rim included). Per-body
//! crater **density/depth multipliers** ([`CraterParams`]) ride the first
//! enabled `crater` layer of the surface stack (`SurfaceRecipe::params_of`,
//! WI 892; lenient parse, defaults on anything absent or malformed).

use crate::biome::{classify, BiomeFamily, BiomeWeights, BodyClimate, ClimateSample};
use crate::body_asset::BodyAsset;
use crate::surface::SurfaceMaterial;
use glam::DVec3;

/// Domain-warp strength (fraction of a base-frequency cell).
const WARP_STRENGTH: f64 = 0.35;

/// One crater population: a lattice of jittered-centre bowls at its own frequency,
/// evaluated by the shared WI 866 mechanism (see [`SurfaceField::crater_delta`]).
#[derive(Clone, Copy, Debug)]
struct CraterOctave {
    /// Lattice frequency (cells across the direction sphere). Frequencies are
    /// **pairwise incommensurate** across the table (non-integer ratios) so no two
    /// octaves' lattice periods or plane families align — the WI 782 anti-grid
    /// property (a single lattice reads as rows/chains of same-sized craters).
    freq: f64,
    /// Per-cell crater probability, before the per-body density multiplier.
    density: f64,
    /// Reach span in lattice units. `reach_max` strictly below 1 keeps the
    /// 27-cell window exact per axis (the WI 866 invariant, per octave).
    reach_min: f64,
    reach_max: f64,
    /// Depth scale as a fraction of the body's relief amplitude.
    depth_frac: f64,
}

/// The default crater populations (WI 782): large/sparse/deep basins, the
/// familiar medium scale (WI 763's original ~14), and small/dense/shallow
/// texture craters. The summed `depth_frac` is [`CRATER_TOTAL_DEPTH_FRAC`],
/// the crater half of [`SurfaceField::relief_bound`]'s budget.
const CRATER_OCTAVES: [CraterOctave; 3] = [
    CraterOctave {
        freq: 6.3,
        density: 0.30,
        reach_min: 0.35,
        reach_max: 0.9,
        depth_frac: 0.50,
    },
    CraterOctave {
        freq: 14.0,
        density: 0.45,
        reach_min: 0.3,
        reach_max: 0.9,
        depth_frac: 0.40,
    },
    CraterOctave {
        freq: 29.7,
        density: 0.55,
        reach_min: 0.3,
        reach_max: 0.9,
        depth_frac: 0.15,
    },
];

/// Σ `depth_frac` over [`CRATER_OCTAVES`] — the crater relief budget.
const CRATER_TOTAL_DEPTH_FRAC: f64 = 0.50 + 0.40 + 0.15;

/// How many leading [`CRATER_OCTAVES`] carry ejecta rays (WI 873): the large
/// and medium populations only — the small octave's craters are sub-visible at
/// the orbital altitudes rays are for, and skipping it bounds the query cost.
const EJECTA_OCTAVES: usize = 2;

/// Fraction of craters that are "young" (carry a ray system): a fresh per-cell
/// hash against this, so ray systems are a clear minority of craters. (Gate
/// iteration: 0.2 → 0.12 — the real Moon shows a handful of prominent systems
/// per hemisphere, and per-pixel ray cost scales with how many systems overlap
/// a pixel.)
const EJECTA_YOUNG_FRACTION: f64 = 0.12;

/// Full ray extent as a multiple of the crater's own reach (the shader draws
/// rays out to this)…
const EJECTA_EXTENT_FACTOR: f64 = 2.5;

/// …capped **strictly below one lattice cell**, so the WI 866 exactness
/// argument (influence reach < 1 cell per axis + centre inside its own cell ⇒
/// the 27-cell window is exact) holds for the ejecta reach verbatim.
const EJECTA_EXTENT_MAX: f64 = 0.95;

/// The classifier halo's extent as a fraction of the full ray extent (gate
/// iteration): the sim field carries only the **round bright blanket** hugging
/// the crater — thin rays run much farther, per-pixel, in the render shader
/// (`ejecta_systems` is that seam). Splitting them this way removed the
/// vertex-resolution constraint that forced the rejected few-fat-straight-arm
/// look.
const EJECTA_HALO_FRACTION: f64 = 0.55;

/// Per-chunk budget of ray systems passed to the render shader — the gather
/// ranks by visual contribution (intensity × extent²) and truncates; typical
/// coarse-chunk overlap is ~3, and anything truncated is the faintest and
/// resolves in as chunks split.
pub const MAX_EJECTA_SYSTEMS: usize = 8;

/// One young crater's ray system, as the render shader consumes it (WI 873
/// gate iteration): where the system is and its per-crater hash parameters.
/// The shader owns the ray *pattern*; this owns the ray *placement* — derived
/// from the same occupancy/jitter/reach hash streams as the crater bowls and
/// the halo, so all three always coincide.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EjectaSystem {
    /// Unit direction of the crater centre (body frame).
    pub center_dir: DVec3,
    /// First tangent of the centre's frame (the second is
    /// `center_dir × tangent`) — precomputed so the shader pays no per-pixel
    /// frame construction.
    pub tangent: DVec3,
    /// Full ray extent, radians of arc from the centre.
    pub extent: f64,
    /// Per-crater ray-pattern seed in `[0, 1)`.
    pub ray_seed: f64,
    /// Per-crater brightness in `[0.55, 1.0)` (the halo's intensity hash).
    pub intensity: f64,
}

/// Per-body crater parameters (WI 782), read from the first enabled `crater`
/// layer of the surface stack (`SurfaceRecipe::params_of`, WI 892).
/// Lenient: absent / null / non-object values and
/// missing or non-numeric keys all fall back to defaults; recognized keys are
/// `"density"` and `"depth"` — global multipliers over the octave table, each
/// clamped to `[0, 4]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CraterParams {
    /// Multiplier on every octave's per-cell crater probability (default 1).
    pub density: f64,
    /// Multiplier on every octave's depth scale (default 1).
    pub depth: f64,
}

impl Default for CraterParams {
    fn default() -> Self {
        Self {
            density: 1.0,
            depth: 1.0,
        }
    }
}

impl CraterParams {
    /// Parses the reserved recipe area. Never fails; anything unrecognized
    /// yields the default for that key.
    pub fn from_value(v: &serde_json::Value) -> Self {
        let get = |key: &str| {
            v.get(key)
                .and_then(|x| x.as_f64())
                .map(|x| x.clamp(0.0, 4.0))
        };
        Self {
            density: get("density").unwrap_or(1.0),
            depth: get("depth").unwrap_or(1.0),
        }
    }
}

/// A deterministic surface field for one body, derived from its seed and radius.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceField {
    seed: u64,
    /// Reference (sea-level) radius, metres.
    radius: f64,
    /// Peak relief amplitude, metres.
    amplitude: f64,
    /// Base terrain noise frequency (feature count across the sphere).
    base_freq: f64,
    /// Per-body crater multipliers over [`CRATER_OCTAVES`] (WI 782).
    crater: CraterParams,
    /// Per-body climate inputs for the biome layer (WI 868).
    climate: BodyClimate,
}

/// Equator-to-pole temperature drop, Kelvin (applied as `drop · lat²`).
const LATITUDE_TEMPERATURE_DROP: f64 = 75.0;

/// Atmospheric lapse rate, Kelvin per metre above sea level.
const LAPSE_PER_M: f64 = 6.5e-3;

/// A surface sample: elevation (metres, relative to the reference radius) and the
/// surface material at a direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceSample {
    /// Elevation above (or below) the reference radius, metres.
    pub elevation: f64,
    /// Surface material (friction / rolling resistance).
    pub material: SurfaceMaterial,
}

impl SurfaceField {
    /// Builds the field for `asset` from its `surface.seed`, `radius`, the
    /// (reserved-area) crater parameters (WI 782), and the climate inputs the
    /// biome layer reads from the asset's existing fields (WI 868).
    pub fn from_asset(asset: &BodyAsset) -> Self {
        Self::with_params(
            asset.surface.seed,
            asset.radius,
            CraterParams::from_value(
                asset
                    .surface
                    .params_of(crate::body_asset::SurfaceLayerType::Crater),
            ),
            BodyClimate::from_asset(asset),
        )
    }

    /// Builds a field from an explicit seed and reference radius (metres), with
    /// the default crater configuration and climate (an airless 200 K body).
    pub fn new(seed: u64, radius: f64) -> Self {
        Self::with_crater_params(seed, radius, CraterParams::default())
    }

    /// Builds a field with explicit per-body crater multipliers (WI 782) and
    /// the default climate.
    pub fn with_crater_params(seed: u64, radius: f64, crater: CraterParams) -> Self {
        Self::with_params(seed, radius, crater, BodyClimate::default())
    }

    /// Builds a field with explicit crater and climate configuration (WI 868).
    pub fn with_params(seed: u64, radius: f64, crater: CraterParams, climate: BodyClimate) -> Self {
        let amplitude = (radius.abs() * 0.015).clamp(300.0, 9_000.0);
        Self {
            seed,
            radius: radius.abs().max(1.0),
            amplitude,
            base_freq: 2.5,
            crater,
            climate,
        }
    }

    /// Reference radius, metres.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// A conservative bound on `|elevation|` anywhere on the body, metres — the sum
    /// of the terrain amplitude and the crater relief budget (every octave's depth
    /// scale, times the per-body depth multiplier). Lets distance tests bracket the
    /// surface without sampling the field (used by the LOD split pre-test, WI 795).
    pub fn relief_bound(&self) -> f64 {
        self.amplitude * (1.0 + CRATER_TOTAL_DEPTH_FRAC * self.crater.depth)
    }

    /// Elevation (metres, relative to the reference radius) at a direction from the
    /// body centre. `dir` need not be normalized; a zero vector falls back to +X.
    pub fn elevation(&self, dir: DVec3) -> f64 {
        let d = normalize_or_x(dir);
        let p = d * self.base_freq;
        // Domain warp: offset the sample point by a low-octave vector field.
        let warp = DVec3::new(
            fbm(p + DVec3::splat(11.5), self.seed ^ 0xA1, 2),
            fbm(p + DVec3::splat(53.2), self.seed ^ 0xB2, 2),
            fbm(p + DVec3::splat(97.1), self.seed ^ 0xC3, 2),
        ) * WARP_STRENGTH;
        let pw = p + warp;
        // Rolling terrain (fBm, [-1,1]) + ridged mountains ([0,1]) masked by a
        // low-frequency field so ranges cluster instead of covering the globe.
        let rolling = fbm(pw, self.seed, 5);
        let mountains = ridged(pw * 2.0, self.seed ^ 0xD4, 4);
        let mask = (fbm(pw * 0.5, self.seed ^ 0xE5, 2) * 0.5 + 0.5).clamp(0.0, 1.0);
        let relief = 0.6 * rolling + 0.8 * (mountains - 0.5) * mask;
        relief * self.amplitude + self.crater_delta(d)
    }

    /// Surface material at a direction: since WI 868 the **weight-blended**
    /// friction/rolling of the biome table (see [`Self::biome_weights`]) — same
    /// signature and query pattern as before, blended in value, so a consumer
    /// crossing a biome frontier sees a ramp, never a step. The pre-868 rules
    /// (steep → bedrock, polar/cold → ice, else regolith) survive as table rows.
    pub fn material(&self, dir: DVec3) -> SurfaceMaterial {
        self.biome_weights(dir).material()
    }

    /// The biome blend at a direction (WI 868): climate-field evaluation +
    /// weight-blended classification against the body family's biome table.
    /// Pure and deterministic; no allocation. See `crate::biome` for the
    /// weights-not-ids contract and the continuity argument.
    pub fn biome_weights(&self, dir: DVec3) -> BiomeWeights {
        let d = normalize_or_x(dir);
        let (n, elevation) = self.normal_and_elevation(d);
        self.biome_weights_at(d, elevation, n)
    }

    /// [`Self::biome_weights`] with the elevation and normal supplied by the
    /// caller — the mesh builder's seam (WI 869): chunk generation already
    /// samples both per vertex, so its per-vertex biome query pays only the
    /// climate fields + classification, not a second finite-difference normal.
    /// `elevation`/`normal` **must** come from this same field at `dir`
    /// (`elevation(dir)` / `normal(dir)`), or the classification is
    /// inconsistent with the terrain.
    pub fn biome_weights_at(&self, dir: DVec3, elevation: f64, normal: DVec3) -> BiomeWeights {
        let d = normalize_or_x(dir);
        let slope = 1.0 - normal.dot(d).clamp(-1.0, 1.0);
        let sea = self.climate.sea_level.unwrap_or(0.0);
        // Family-irrelevant channels stay neutral and unevaluated (their rows
        // mark them "don't care"): the atmospheric path never pays for the
        // crater-bowl or ejecta queries and the airless path never pays for
        // moisture.
        let (moisture, albedo, roughness, bowl, ejecta) = match self.climate.family {
            BiomeFamily::Atmospheric => (self.moisture(d), 0.5, 0.5, 0.0, 0.0),
            BiomeFamily::Airless => (
                0.5,
                self.albedo_field(d),
                self.roughness_field(d),
                self.bowl(d),
                self.ejecta(d),
            ),
        };
        // A dry world has no marine biomes (WI 869 finding): without an ocean,
        // the elevation channel floors just above the marine bands (ocean /
        // shallows / beach all close by 0.03), so basins read as low plains and
        // classify by climate instead. `max` keeps the channel continuous; the
        // floored region is constant, so no new frontier appears.
        let e = (elevation - sea) / self.amplitude;
        let elevation_channel = if self.climate.sea_level.is_some() {
            e
        } else {
            e.max(0.03)
        };
        let sample = ClimateSample {
            temperature: self.temperature_at_elevation(d, elevation),
            moisture,
            elevation: elevation_channel,
            slope,
            latitude: self.warped_latitude(d),
            albedo,
            roughness,
            bowl,
            ejecta,
        };
        classify(self.climate.family, &sample)
    }

    /// Temperature (Kelvin-anchored classifier scale) at a direction: body base
    /// temperature − latitude gradient − altitude lapse (WI 868). Latitude is
    /// measured against the body's **rotation axis**; the lapse applies above
    /// sea level on atmospheric bodies only (airless bodies have no atmosphere
    /// to cool through).
    pub fn temperature(&self, dir: DVec3) -> f64 {
        let d = normalize_or_x(dir);
        self.temperature_at_elevation(d, self.elevation(d))
    }

    /// The temperature model with elevation as an explicit input — the internal
    /// seam `temperature` composes with `elevation`, and the tests exercise
    /// directly (the lapse is unobservable from directions alone because
    /// elevation is itself a function of direction).
    fn temperature_at_elevation(&self, d: DVec3, elevation: f64) -> f64 {
        let lat = self.warped_latitude(d);
        // The WI 870 per-body offset shifts the classifier's base only — the
        // physics medium keeps its own temperature (WI 875 owns that side).
        let base = self.climate.base_temperature + self.climate.params.temperature;
        let mut t = base - LATITUDE_TEMPERATURE_DROP * lat * lat;
        if self.climate.family == BiomeFamily::Atmospheric {
            let sea = self.climate.sea_level.unwrap_or(0.0);
            t -= LAPSE_PER_M * (elevation - sea).max(0.0);
        }
        t
    }

    /// Moisture in `[0, 1]` at a direction: an independent low-frequency
    /// domain-warped fbm (WI 868). A real hydrology model is explicitly out of
    /// scope; ocean-adjacent wetness emerges from the classifier's elevation
    /// gates instead.
    pub fn moisture(&self, dir: DVec3) -> f64 {
        let d = normalize_or_x(dir);
        let p = d * 1.4;
        let warp = DVec3::new(
            fbm(p + DVec3::splat(7.3), self.seed ^ 0x30B5, 2),
            fbm(p + DVec3::splat(41.9), self.seed ^ 0x30B6, 2),
            fbm(p + DVec3::splat(83.7), self.seed ^ 0x30B7, 2),
        ) * 0.5;
        // WI 870 knobs: `moisture` shifts the midpoint, `moisture_scale`
        // widens/narrows the deviation around the shifted midpoint — both
        // constant per body (continuity preserved), result still in [0, 1].
        let deviation = 0.8 * fbm(p + warp, self.seed ^ 0x30B0, 3);
        (0.5 + self.climate.params.moisture + self.climate.params.moisture_scale * deviation)
            .clamp(0.0, 1.0)
    }

    /// Warped absolute latitude in `[0, 1]` against the rotation axis: the raw
    /// `|d·axis|` plus a low-frequency wander so no biome edge traces a perfect
    /// parallel (the design's domain-warped-inputs rule).
    fn warped_latitude(&self, d: DVec3) -> f64 {
        let raw = d.dot(self.climate.axis).abs();
        (raw + 0.06 * fbm(d * 2.5, self.seed ^ 0x1A71, 2)).clamp(0.0, 1.0)
    }

    /// Airless-family albedo field in `[0, 1]` (maria vs bright highlands).
    fn albedo_field(&self, d: DVec3) -> f64 {
        (0.5 + 0.85 * fbm(d * 1.8, self.seed ^ 0xA1BED0, 3)).clamp(0.0, 1.0)
    }

    /// Airless-family roughness field in `[0, 1]` (boulder fields).
    fn roughness_field(&self, d: DVec3) -> f64 {
        (0.5 + 0.85 * fbm(d * 5.0, self.seed ^ 0x40C4, 2)).clamp(0.0, 1.0)
    }

    /// Crater-interior factor in `[0, 1]`: a smooth ramp over the (continuous,
    /// WI 866) crater term, →1 in deep bowls — the cold-trap gate input.
    fn bowl(&self, d: DVec3) -> f64 {
        let t = (-self.crater_delta(d) / (0.08 * self.amplitude)).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }

    /// Elevation + material at a direction.
    pub fn sample(&self, dir: DVec3) -> SurfaceSample {
        SurfaceSample {
            elevation: self.elevation(dir),
            material: self.material(dir),
        }
    }

    /// Outward unit surface normal at a direction, from the analytic surface via a
    /// finite difference of three nearby surface points. Deterministic; used by the
    /// renderer (764) and contact (765).
    pub fn normal(&self, dir: DVec3) -> DVec3 {
        self.normal_and_elevation(normalize_or_x(dir)).0
    }

    /// The normal plus the centre elevation from the same three-point finite
    /// difference — shared so the biome query pays exactly the pre-868
    /// `material()` cost (three elevation evaluations), not a fourth.
    fn normal_and_elevation(&self, d: DVec3) -> (DVec3, f64) {
        let (t1, t2) = tangent_basis(d);
        let eps = 1e-3;
        let point = |u: DVec3| {
            let un = normalize_or_x(u);
            un * (self.radius + self.elevation(un))
        };
        let e0 = self.elevation(d);
        let pc = d * (self.radius + e0);
        let pu = point(d + t1 * eps);
        let pv = point(d + t2 * eps);
        let n = (pu - pc).cross(pv - pc);
        let n = if n.length_squared() > 0.0 {
            n.normalize()
        } else {
            d
        };
        (if n.dot(d) < 0.0 { -n } else { n }, e0)
    }

    /// The crater-population elevation delta at a direction (usually a depression):
    /// the sum of the [`CRATER_OCTAVES`] populations (WI 782). Per-sample cost is a
    /// constant — octave count × 27 cells — independent of the total crater count.
    fn crater_delta(&self, d: DVec3) -> f64 {
        let mut delta = 0.0;
        for (i, o) in CRATER_OCTAVES.iter().enumerate() {
            delta += self.octave_delta(d, i as u64, o);
        }
        delta
    }

    /// One octave's crater delta — the WI 866 mechanism at the octave's own
    /// lattice frequency with an octave-salted hash stream.
    ///
    /// Continuity (WI 866, held per octave): the whole per-crater profile is
    /// exactly zero at and beyond its reach, and influence is measured **in
    /// lattice space against the unnormalized centre** — a crater's reach
    /// (< 1 cell per axis) plus its centre lying inside its own cell means every
    /// crater that can influence `q` has its cell within `floor(q) ± 1`, so the
    /// 27-cell window is exact by construction and nothing can pop when the query
    /// crosses a lattice plane. (Projecting centres onto the sphere — the pre-866
    /// behaviour — displaced them radially by up to ~1.7 cells and broke exactly
    /// that argument.)
    fn octave_delta(&self, d: DVec3, index: u64, o: &CraterOctave) -> f64 {
        // Independent population per octave: salt the seed before the existing
        // per-purpose XORs so octave hash streams don't correlate.
        let oseed = self
            .seed
            .wrapping_add(0x9E37_79B9_7F4A_7C15u64.wrapping_mul(index + 1));
        let q = d * o.freq;
        let base = q.floor();
        let density = (o.density * self.crater.density).min(1.0);
        let amp = self.amplitude * o.depth_frac * self.crater.depth;
        let mut delta = 0.0;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let c = base + DVec3::new(dx as f64, dy as f64, dz as f64);
                    let (cx, cy, cz) = (c.x as i64, c.y as i64, c.z as i64);
                    if hash_unit(cx, cy, cz, oseed ^ 0x00C0_FFEE) >= density {
                        continue;
                    }
                    let jitter = DVec3::new(
                        hash_unit(cx, cy, cz, oseed ^ 0x11),
                        hash_unit(cx, cy, cz, oseed ^ 0x22),
                        hash_unit(cx, cy, cz, oseed ^ 0x33),
                    );
                    // Lattice-space centre, inside cell `c`. Never projected onto
                    // the sphere: the crater is a lattice-space ball and the
                    // surface trace is its intersection with the |q| = freq shell
                    // (cells whose ball misses the shell contribute nowhere).
                    let center = c + jitter;
                    let chord = (q - center).length();
                    let ar = o.reach_min
                        + (o.reach_max - o.reach_min) * hash_unit(cx, cy, cz, oseed ^ 0x44);
                    if chord >= ar {
                        continue;
                    }
                    let t = chord / ar;
                    let depth = amp
                        * (0.3 + 0.7 * hash_unit(cx, cy, cz, oseed ^ 0x55))
                        * (ar / o.reach_max);
                    // Bowl: −depth at the centre rising to exactly 0 at reach;
                    // plus the raised rim bump near t ≈ 0.85 (see [`rim_bump`] —
                    // IEEE-primitive-only since WI 890).
                    let bowl = -depth * (1.0 - t * t);
                    delta += bowl + rim_bump(t, depth);
                }
            }
        }
        delta
    }

    /// Ejecta **halo** intensity in `[0, 1]` at a direction (WI 873, gate
    /// iteration): the round bright blanket around the deterministic "young"
    /// subset of the large and medium crater populations, feeding the airless
    /// classifier's `ejecta` channel — **albedo only**, never elevation. The
    /// pass reuses each octave's own occupancy/jitter/reach hash streams, so
    /// every halo sits on a real crater; overlapping halos combine by a
    /// saturating product, so the result stays bounded and continuous. The
    /// thin ray streaks are **not here**: they are drawn per-pixel by the
    /// render shader from [`Self::ejecta_systems`] (same hashes, same centres),
    /// because ray-width detail is below vertex-tint resolution at orbital LOD.
    ///
    /// Continuity (the WI 866 rules, applied to the new reach): each halo is
    /// exactly zero at and beyond its extent (zero slope there — no perimeter
    /// ring); influence is measured in lattice space against the unnormalized
    /// centre and stays strictly below one cell ([`EJECTA_EXTENT_MAX`]), so
    /// the 27-cell window is exact and nothing pops at lattice planes. A pure
    /// radial profile has no angular term at all, so the pre-iteration azimuth
    /// hazards are gone by construction.
    pub fn ejecta(&self, dir: DVec3) -> f64 {
        let d = normalize_or_x(dir);
        // Product of (1 − contribution): saturating combine of overlaps.
        let mut clear = 1.0;
        for (i, o) in CRATER_OCTAVES.iter().take(EJECTA_OCTAVES).enumerate() {
            let oseed = self
                .seed
                .wrapping_add(0x9E37_79B9_7F4A_7C15u64.wrapping_mul(i as u64 + 1));
            let q = d * o.freq;
            let base = q.floor();
            let density = (o.density * self.crater.density).min(1.0);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let c = base + DVec3::new(dx as f64, dy as f64, dz as f64);
                        let (cx, cy, cz) = (c.x as i64, c.y as i64, c.z as i64);
                        // Same occupancy gate as the crater term — a ray system
                        // exists only where its crater does (and the per-body
                        // density multiplier zeroes both together).
                        if hash_unit(cx, cy, cz, oseed ^ 0x00C0_FFEE) >= density {
                            continue;
                        }
                        if hash_unit(cx, cy, cz, oseed ^ 0x66) >= EJECTA_YOUNG_FRACTION {
                            continue;
                        }
                        let jitter = DVec3::new(
                            hash_unit(cx, cy, cz, oseed ^ 0x11),
                            hash_unit(cx, cy, cz, oseed ^ 0x22),
                            hash_unit(cx, cy, cz, oseed ^ 0x33),
                        );
                        let center = c + jitter;
                        let ar = o.reach_min
                            + (o.reach_max - o.reach_min) * hash_unit(cx, cy, cz, oseed ^ 0x44);
                        let er = (EJECTA_EXTENT_FACTOR * ar).min(EJECTA_EXTENT_MAX);
                        let eh = EJECTA_HALO_FRACTION * er;
                        let chord = (q - center).length();
                        if chord >= eh {
                            continue;
                        }
                        let t = chord / eh;
                        // Radial halo: 1 at the centre, smoothly exactly 0 at
                        // the halo extent (zero slope there — no perimeter
                        // ring). Round on purpose: small/distant real ray
                        // systems read as round bright splotches.
                        let envelope = {
                            let u = 1.0 - t * t;
                            u * u
                        };
                        let intensity = 0.55 + 0.45 * hash_unit(cx, cy, cz, oseed ^ 0x99);
                        clear *= 1.0 - (intensity * envelope).clamp(0.0, 1.0);
                    }
                }
            }
        }
        1.0 - clear
    }

    /// The young-crater ray systems overlapping a query cone (WI 873 gate
    /// iteration) — the render shader's placement seam. `dir` is the cone axis
    /// (a chunk's centre direction), `angular_radius` its half-angle; a system
    /// overlaps when its centre is within `angular_radius + extent` of the
    /// axis. Systems come from the same occupancy/jitter/reach hash streams as
    /// the crater bowls and the halo (invariant: all three coincide), are
    /// ranked by visual contribution (intensity × extent²), and truncate to
    /// [`MAX_EJECTA_SYSTEMS`] — anything cut is the faintest overlap and
    /// resolves in as chunks split. Pure and deterministic; returns the array
    /// plus the valid count. Atmospheric bodies have no ray systems (same
    /// family rule as the classifier's ejecta channel).
    pub fn ejecta_systems(
        &self,
        dir: DVec3,
        angular_radius: f64,
    ) -> ([EjectaSystem; MAX_EJECTA_SYSTEMS], usize) {
        let mut out = [EjectaSystem::default(); MAX_EJECTA_SYSTEMS];
        if self.climate.family == BiomeFamily::Atmospheric {
            return (out, 0);
        }
        let d = normalize_or_x(dir);
        // (system, ranking key); kept sorted descending by key, ties broken by
        // the deterministic iteration order (octave, then cell scan order).
        let mut found: Vec<(EjectaSystem, f64)> = Vec::new();
        for (i, o) in CRATER_OCTAVES.iter().take(EJECTA_OCTAVES).enumerate() {
            let oseed = self
                .seed
                .wrapping_add(0x9E37_79B9_7F4A_7C15u64.wrapping_mul(i as u64 + 1));
            let q = d * o.freq;
            let density = (o.density * self.crater.density).min(1.0);
            // Lattice-space window covering the cone plus the maximum reach
            // (+1 for centre-in-cell), clamped to the lattice's shell range so
            // a whole-face cone degrades to a bounded full scan.
            let w = angular_radius * o.freq + EJECTA_EXTENT_MAX + 1.0;
            let lo = |x: f64| ((x - w).floor().max(-o.freq - 2.0)) as i64;
            let hi = |x: f64| ((x + w).floor().min(o.freq + 2.0)) as i64;
            for cx in lo(q.x)..=hi(q.x) {
                for cy in lo(q.y)..=hi(q.y) {
                    for cz in lo(q.z)..=hi(q.z) {
                        if hash_unit(cx, cy, cz, oseed ^ 0x00C0_FFEE) >= density {
                            continue;
                        }
                        if hash_unit(cx, cy, cz, oseed ^ 0x66) >= EJECTA_YOUNG_FRACTION {
                            continue;
                        }
                        let jitter = DVec3::new(
                            hash_unit(cx, cy, cz, oseed ^ 0x11),
                            hash_unit(cx, cy, cz, oseed ^ 0x22),
                            hash_unit(cx, cy, cz, oseed ^ 0x33),
                        );
                        let center = DVec3::new(cx as f64, cy as f64, cz as f64) + jitter;
                        let ar = o.reach_min
                            + (o.reach_max - o.reach_min) * hash_unit(cx, cy, cz, oseed ^ 0x44);
                        let er = (EJECTA_EXTENT_FACTOR * ar).min(EJECTA_EXTENT_MAX);
                        // A lattice ball only traces onto the sphere if it
                        // reaches the |q| = freq shell.
                        if (center.length() - o.freq).abs() >= er {
                            continue;
                        }
                        let cdir = normalize_or_x(center);
                        let extent = er / o.freq;
                        // Separation via the chord metric |d − cdir| = 2·sin(sep/2)
                        // (WI 890): acos-free — the same spelling the render
                        // shader already uses (precision-safe near dot ≈ 1, and
                        // IEEE-primitive-only). Chord ≤ angle, so this cull
                        // predicate only *widens*: every system the old angle
                        // cull admitted is admitted here (at cones already at
                        // the MAX_EJECTA_SYSTEMS cap the intensity ranking may
                        // shift which faintest-overlap systems survive
                        // truncation — accepted, render-side).
                        let sep_chord = (d - cdir).length();
                        if sep_chord >= angular_radius + extent {
                            continue;
                        }
                        let sys = EjectaSystem {
                            center_dir: cdir,
                            tangent: tangent_basis(cdir).0,
                            extent,
                            ray_seed: hash_unit(cx, cy, cz, oseed ^ 0x77),
                            intensity: 0.55 + 0.45 * hash_unit(cx, cy, cz, oseed ^ 0x99),
                        };
                        found.push((sys, sys.intensity * extent * extent));
                    }
                }
            }
        }
        found.sort_by(|a, b| b.1.total_cmp(&a.1));
        let n = found.len().min(MAX_EJECTA_SYSTEMS);
        for (slot, (sys, _)) in out.iter_mut().zip(found.into_iter().take(n)) {
            *slot = sys;
        }
        (out, n)
    }
}

/// The crater rim bump (WI 890): a **windowed polynomial** replacing the old
/// exp-based Gaussian so the height path is IEEE-primitive-only (multiply-add
/// exact, bit-stable cross-platform — the design's no-libm noise rule).
///
/// Contract (pinned by test): support is `t ∈ (0.70, 1.00)` — the old
/// Gaussian's effective window — with the value AND slope exactly zero at
/// both edges (strictly smoother than the old clipped Gaussian, whose clip
/// edges were kinked; the WI 866 zero-at-reach continuity invariant holds by
/// construction, no residual-subtraction trick needed); peak at `t = 0.85`
/// of exactly `0.25 · depth` (the height the old 0.3163 coefficient existed
/// to preserve under its residual subtraction); exactly linear in `depth`.
fn rim_bump(t: f64, depth: f64) -> f64 {
    let x = (t - 0.85) / 0.15;
    let u = (1.0 - x * x).max(0.0);
    0.25 * depth * u * u
}

/// Normalizes `v`, falling back to +X for a (near-)zero vector.
fn normalize_or_x(v: DVec3) -> DVec3 {
    let n = v.normalize_or_zero();
    if n == DVec3::ZERO {
        DVec3::X
    } else {
        n
    }
}

/// Two orthonormal tangents at a unit direction `d`.
fn tangent_basis(d: DVec3) -> (DVec3, DVec3) {
    let a = if d.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let t1 = (a - d * a.dot(d)).normalize();
    let t2 = d.cross(t1);
    (t1, t2)
}

/// A 64-bit hash of integer lattice coordinates + seed (splitmix-style mixing).
fn hash3(x: i64, y: i64, z: i64, seed: u64) -> u64 {
    let mut h = seed ^ 0x9E37_79B9_7F4A_7C15;
    for v in [x as u64, y as u64, z as u64] {
        h ^= v.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        h = (h ^ (h >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h = (h ^ (h >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        h ^= h >> 31;
    }
    h
}

/// A hash of lattice coordinates + seed in `[0, 1)`.
fn hash_unit(x: i64, y: i64, z: i64, seed: u64) -> f64 {
    (hash3(x, y, z, seed) >> 11) as f64 / ((1u64 << 53) as f64)
}

/// 3D value noise in `[-1, 1]`: trilinear-interpolated corner hashes with a
/// smoothstep fade.
fn value_noise(p: DVec3, seed: u64) -> f64 {
    let pf = p.floor();
    let f = p - pf;
    let (ix, iy, iz) = (pf.x as i64, pf.y as i64, pf.z as i64);
    // Smoothstep fade per component.
    let w = f * f * (DVec3::splat(3.0) - 2.0 * f);
    let corner = |dx: i64, dy: i64, dz: i64| hash_unit(ix + dx, iy + dy, iz + dz, seed);
    let lerp = |a: f64, b: f64, t: f64| a + (b - a) * t;
    let x00 = lerp(corner(0, 0, 0), corner(1, 0, 0), w.x);
    let x10 = lerp(corner(0, 1, 0), corner(1, 1, 0), w.x);
    let x01 = lerp(corner(0, 0, 1), corner(1, 0, 1), w.x);
    let x11 = lerp(corner(0, 1, 1), corner(1, 1, 1), w.x);
    let y0 = lerp(x00, x10, w.y);
    let y1 = lerp(x01, x11, w.y);
    2.0 * lerp(y0, y1, w.z) - 1.0
}

/// Fractional Brownian motion (sum of octaves), normalized to `[-1, 1]`.
fn fbm(p: DVec3, seed: u64, octaves: u32) -> f64 {
    let (mut amp, mut freq, mut sum, mut norm) = (1.0, 1.0, 0.0, 0.0);
    for o in 0..octaves {
        sum += amp * value_noise(p * freq, seed.wrapping_add(o as u64 * 0x1000));
        norm += amp;
        amp *= 0.5;
        freq *= 2.0;
    }
    sum / norm
}

/// Ridged multifractal (sharpened `1 − |noise|`), in `[0, 1]`.
fn ridged(p: DVec3, seed: u64, octaves: u32) -> f64 {
    let (mut amp, mut freq, mut sum, mut norm) = (1.0, 1.0, 0.0, 0.0);
    for o in 0..octaves {
        let n = 1.0 - value_noise(p * freq, seed.wrapping_add(o as u64 * 0x2000)).abs();
        sum += amp * n * n;
        norm += amp;
        amp *= 0.5;
        freq *= 2.0;
    }
    sum / norm
}

#[cfg(test)]
mod tests;
