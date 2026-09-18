//! Deterministic celestial-body generator (WI 762).
//!
//! Turns a `seed` (+ an [`Archetype`]) into a [`BodyAsset`] — the "generate some,
//! keep some" engine of the world-building aspect. Generation is a **pure,
//! deterministic** function: the same `(seed, archetype)` yields a bit-identical
//! body on every run and platform, so a body you like is reproducible forever
//! (and the same `surface.seed` will drive the procedural surface in WI 763).
//!
//! Randomness comes from a small self-contained **splitmix64** stream (integer
//! ops only) rather than an external RNG crate: gameplay randomness needs to be
//! deterministic and portable, not cryptographic, and this keeps the crate
//! dependency-free and the output reproducible across builds.
//!
//! A body is kept internally consistent: surface gravity `g` is drawn per
//! archetype and `mu = g · radius²`, with the medium's `gravity` set to the same
//! `g`, so orbits, weight, and ocean pressure all agree.

use crate::body_asset::{BodyAsset, Rotation, SurfaceRecipe};
use crate::body_derive;
use crate::fluid::FluidMedium;
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A family of body the generator can produce. Determines the medium (atmosphere
/// and/or ocean) and the size/gravity ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Archetype {
    /// An airless rocky body: no atmosphere, no ocean.
    Moon,
    /// A rocky planet: an atmosphere, no ocean.
    RockyPlanet,
    /// An ocean world: an atmosphere over a global ocean.
    OceanWorld,
}

impl Archetype {
    /// All archetypes, in a stable order (for a UI to cycle through).
    pub const ALL: [Archetype; 3] = [
        Archetype::Moon,
        Archetype::RockyPlanet,
        Archetype::OceanWorld,
    ];

    /// A short human label.
    pub fn label(self) -> &'static str {
        match self {
            Archetype::Moon => "Moon",
            Archetype::RockyPlanet => "Rocky Planet",
            Archetype::OceanWorld => "Ocean World",
        }
    }

    /// A filesystem/id-friendly slug.
    pub fn slug(self) -> &'static str {
        match self {
            Archetype::Moon => "moon",
            Archetype::RockyPlanet => "rocky",
            Archetype::OceanWorld => "ocean",
        }
    }

    /// Inverse of [`slug`](Self::slug), for persisted refs (WI 891). `None`
    /// for an unknown slug — persisted input is reported, never panicked on.
    pub fn from_slug(slug: &str) -> Option<Archetype> {
        Archetype::ALL.into_iter().find(|a| a.slug() == slug)
    }
}

// ---------------------------------------------------------------------------
// Hash-derived child seeds (WI 889).
//
// `child_seed = hash(parent_seed, domain_tag)` — the design's seeding contract
// (I1, the Elite/Qud discipline), replacing the old `seed ^ archetype-salt`
// single stream. Every drawn field gets its OWN single-purpose stream keyed by
// a stable tag (`"<archetype-slug>/<field>"`), so adding, removing, or
// reordering a generation step can never shift another field's draw, and the
// old struct-literal-source-order stream layout is retired outright.
//
// The tag strings are **output-contract** inputs: changing a tag (or the hash
// composition below) is itself a deliberate stream break requiring a
// `BODY_OUTPUT_VERSION` bump. Pure integer ops throughout — bit-identical on
// every platform and Rust release.
// ---------------------------------------------------------------------------

/// FNV-1a 64 offset basis (the same primitive `body_digest` uses).
const FNV_OFFSET: u64 = 0xCBF2_9CE4_8422_2325;
/// FNV-1a 64 prime.
const FNV_PRIME: u64 = 0x0000_0100_0000_01B3;

/// One FNV-1a update pass over `bytes` (byte-serial, so hashing concatenated
/// parts equals hashing the concatenation).
fn fnv1a(mut h: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        h = (h ^ b as u64).wrapping_mul(FNV_PRIME);
    }
    h
}

/// Folds the parent seed into a tag hash and finishes with the splitmix64
/// avalanche, so low bits are well mixed even for short tags and tiny seeds.
fn finish_child_seed(tag_hash: u64, parent_seed: u64) -> u64 {
    let mut z = tag_hash ^ parent_seed;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// `child_seed = hash(parent_seed, domain_tag)`: FNV-1a 64 over the tag bytes,
/// folded with the parent seed, splitmix64-finished. Allocation-free, integer
/// only, no special-casing of any seed value (0 and `u64::MAX` included).
///
/// The design's seeding primitive (its literals are test-pinned); production
/// body draws go through [`field_seed`], which hashes the same composite tag
/// without allocating — other subsystems enter here with their own domain
/// tags (first taker: the WI 890 height-golden probe directions, test-side).
#[allow(dead_code)] // the contract primitive; exercised/pinned from tests
pub(crate) fn child_seed(parent_seed: u64, domain_tag: &str) -> u64 {
    finish_child_seed(fnv1a(FNV_OFFSET, domain_tag.as_bytes()), parent_seed)
}

/// The child seed for one drawn body field: the domain tag is
/// `"<archetype-slug>/<field>"` (hashed serially, no allocation). Equivalent to
/// [`child_seed`] over the concatenated tag — pinned by a test.
fn field_seed(parent_seed: u64, archetype: Archetype, field: &str) -> u64 {
    let h = fnv1a(FNV_OFFSET, archetype.slug().as_bytes());
    let h = fnv1a(h, b"/");
    let h = fnv1a(h, field.as_bytes());
    finish_child_seed(h, parent_seed)
}

/// A tiny deterministic value source (splitmix64). Integer-only, so its stream is
/// identical on every platform for a given seed. `pub(crate)` since WI 945:
/// the formation engine draws through the same primitive (single-purpose
/// `child_seed` streams, first draw each — the shipped pin semantics).
pub(crate) struct Rng {
    state: u64,
}

impl Rng {
    pub(crate) fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// The next 64-bit value (splitmix64).
    pub(crate) fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// A value in `[0, 1)` with 53 bits of resolution.
    pub(crate) fn next_unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }

    /// A value in `[lo, hi)`.
    pub(crate) fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.next_unit() * (hi - lo)
    }
}

/// The per-archetype parameter **bands** — the `[min, max)` range of every
/// independently-drawn field (WI 883). The seeded [`sample`] draws each drawn
/// field uniformly from its band; the archetype's *structure* (which fields are
/// drawn vs literal, the draw order, the ocean-pressure coupling, the μ/gravity
/// derivations) stays in `sample` as the deterministic spine. Fields a shape
/// never draws are left at their [`Default`] (`(0.0, 0.0)`) and ignored.
///
/// The band **numbers** live in authored body **recipes** (WI 883/884): a
/// `BodyRecipe` carrying a `shape` supplies its bands as ladder-tunable fields,
/// and the canonical archetype bands ship in the embedded bodies pack
/// (`crates/sim/content/bodies.ron`) — the single source since WI 884 deleted
/// the in-code defaults. [`generate`] reads them back through
/// `content::canonical_bands`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct ArchetypeBands {
    pub radius: (f64, f64),
    pub gravity: (f64, f64),
    pub sidereal_period: (f64, f64),
    pub atmosphere_surface_pressure: (f64, f64),
    // The drawn independent set (WI 889): the medium is DERIVED from these
    // via the `body_derive` relations, never drawn directly.
    pub nominal_insolation: (f64, f64),
    pub bond_albedo: (f64, f64),
    pub greenhouse_delta_t: (f64, f64),
    pub mean_molar_mass: (f64, f64),
    pub ocean_surface_density: (f64, f64),
    pub ocean_temperature: (f64, f64),
}

/// The generator-drawn fields of each archetype, in the **recipe vocabulary**
/// (WI 880): the names authors may `suppress`. These are the band base-names —
/// note the one seam: the recipe says `rotation_period` where the sampler's
/// stream tag says `sidereal_period` ([`recipe_alias`] maps it; the tags are
/// frozen, they key committed golden streams). [`SUPPRESSIBLE_FIELDS`] is the
/// union (= OceanWorld's full set); membership drift against `sample`'s actual
/// draws is pinned by test.
pub(crate) fn suppressible_fields(archetype: Archetype) -> &'static [&'static str] {
    match archetype {
        Archetype::Moon => &SUPPRESSIBLE_FIELDS[..5],
        Archetype::RockyPlanet => &SUPPRESSIBLE_FIELDS[..8],
        Archetype::OceanWorld => &SUPPRESSIBLE_FIELDS,
    }
}

/// Every suppressible (generator-drawn) field name, recipe vocabulary.
/// Ordered so each archetype's set is a prefix: the Moon five, then the
/// atmosphere trio (Rocky), then the ocean pair (OceanWorld).
pub const SUPPRESSIBLE_FIELDS: [&str; 10] = [
    "radius",
    "gravity",
    "rotation_period",
    "nominal_insolation",
    "bond_albedo",
    "atmosphere_surface_pressure",
    "greenhouse_delta_t",
    "mean_molar_mass",
    "ocean_surface_density",
    "ocean_temperature",
];

/// The recipe-vocabulary name of a sampler stream tag (WI 880): identity for
/// every field except the `sidereal_period` tag, which authors know as
/// `rotation_period`.
fn recipe_alias(tag: &str) -> &str {
    if tag == "sidereal_period" {
        "rotation_period"
    } else {
        tag
    }
}

/// The synthesized identity of a generated body: the `gen-<slug>-<016x>` id
/// and the label-based display name [`sample`] stamps (WI 897: the export
/// path reuses these so an exported record's defaults match `generate`'s
/// output exactly — the formats live only here).
pub(crate) fn generated_identity(seed: u64, archetype: Archetype) -> (String, String) {
    (
        format!("gen-{}-{:016x}", archetype.slug(), seed),
        format!("{} {:04X}", archetype.label(), (seed & 0xFFFF) as u16),
    )
}

/// Parse a generated-body id (`gen-<slug>-<16 lowercase hex>`) back to its
/// archetype and seed — the inverse of [`generated_identity`]'s id half.
/// `None` for anything else (a real catalog record named `gen-…` is looked
/// up first by callers; this is for ids that exist nowhere but a save or a
/// keep-loop screenshot). Pinned round-trip by test.
pub fn parse_generated_id(id: &str) -> Option<(Archetype, u64)> {
    let rest = id.strip_prefix("gen-")?;
    let (slug, hex) = rest.rsplit_once('-')?;
    let archetype = Archetype::from_slug(slug)?;
    if hex.len() != 16
        || hex
            .chars()
            .any(|c| !c.is_ascii_hexdigit() || c.is_ascii_uppercase())
    {
        return None;
    }
    let seed = u64::from_str_radix(hex, 16).ok()?;
    Some((archetype, seed))
}

// ---------------------------------------------------------------------------
// Stellar band sampling (WI 943, universe-gen slice 1).
//
// A sampled `Star` record draws each independent (mass, age, metallicity)
// uniformly from its band as the **first draw of its own hash-derived
// stream**, keyed by the stable domain tag `"star/<field>"` through the same
// `child_seed` primitive the body draws use — the shift-free property holds
// identically. All stellar archetypes draw the same independent trio, so
// there is exactly one tag family (no per-archetype slug prefix — the record
// id distinguishes archetypes, the seed distinguishes draws). The tag strings
// are **output-contract** inputs (pinned by test): changing one is a
// deliberate stream break requiring a `STAR_OUTPUT_VERSION` bump.
// ---------------------------------------------------------------------------

/// The stellar drawn independents, in draw-vocabulary order (also the check
/// report's render order).
pub const STAR_DRAWN_FIELDS: [&str; 3] = ["mass", "age", "metallicity"];

/// The full stream tag of one stellar drawn field: `"star/<field>"`.
pub(crate) fn star_stream_tag(field: &str) -> String {
    format!("star/{field}")
}

/// The first draw of the `"star/<field>"` stream at `parent_seed`, uniform in
/// `[lo, hi)` (degenerate `lo == hi` draws its single value). Equivalent to
/// [`child_seed`] over the concatenated tag — pinned by test.
pub(crate) fn star_field_draw(parent_seed: u64, field: &str, band: (f64, f64)) -> f64 {
    let h = fnv1a(FNV_OFFSET, b"star/");
    let h = fnv1a(h, field.as_bytes());
    Rng::new(finish_child_seed(h, parent_seed)).range(band.0, band.1)
}

/// The sampler stream tag of a recipe-vocabulary field name — the inverse of
/// [`recipe_alias`].
fn tag_alias(recipe_name: &str) -> &str {
    if recipe_name == "rotation_period" {
        "sidereal_period"
    } else {
        recipe_name
    }
}

/// The drawn independents of one sampled body, in the recipe vocabulary
/// (WI 896, for `sounding check`): for each field the `archetype` draws, the
/// value [`sample`] consumed — a suppressed field's pin, otherwise the first
/// draw of the field's own stream — plus the stream's full domain tag (empty
/// for a pinned field: its stream is never opened). Welded to `sample` by
/// test, so this view cannot drift from what the sampler actually did.
pub(crate) fn drawn_independents(
    seed: u64,
    archetype: Archetype,
    bands: &ArchetypeBands,
    pins: &BTreeMap<&str, f64>,
) -> Vec<(&'static str, f64, String)> {
    suppressible_fields(archetype)
        .iter()
        .map(|&name| {
            let band = match name {
                "radius" => bands.radius,
                "gravity" => bands.gravity,
                "rotation_period" => bands.sidereal_period,
                "nominal_insolation" => bands.nominal_insolation,
                "bond_albedo" => bands.bond_albedo,
                "atmosphere_surface_pressure" => bands.atmosphere_surface_pressure,
                "greenhouse_delta_t" => bands.greenhouse_delta_t,
                "mean_molar_mass" => bands.mean_molar_mass,
                "ocean_surface_density" => bands.ocean_surface_density,
                "ocean_temperature" => bands.ocean_temperature,
                other => unreachable!("suppressible field {other} has no band"),
            };
            let tag = tag_alias(name);
            match pins.get(name) {
                Some(v) => (name, *v, String::new()),
                None => (
                    name,
                    Rng::new(field_seed(seed, archetype, tag)).range(band.0, band.1),
                    format!("{}/{}", archetype.slug(), tag),
                ),
            }
        })
        .collect()
}

/// Samples a [`BodyAsset`] deterministically from `seed`, an `archetype`
/// (structure), its parameter `bands` (numbers), and any suppressed-field
/// `pins` (WI 880: recipe-vocabulary name → explicit value, replacing that
/// field's draw).
///
/// Pure: the same inputs always produce a bit-identical body. Every drawn field
/// is the **first draw of its own hash-derived stream** (WI 889 — see
/// [`child_seed`]), keyed `"<archetype-slug>/<field>"`, so the set of drawn
/// fields — not any draw *order* — defines the output. That is exactly what
/// makes a pin shift-free: a pinned field's stream is simply never opened, and
/// no other field can notice (an empty `pins` map is bit-identical to the
/// pre-pin sampler). The body's `mu` is
/// derived as `g · radius²` and its medium's `gravity` set to the same `g`;
/// the ocean's surface pressure is continuous with the atmosphere.
/// Only `surface.seed` is set (to `seed`, **verbatim** — the persisted
/// `BodyRef` round-trip regenerates from it); detailed surface/render stay
/// reserved.
pub(crate) fn sample(
    seed: u64,
    archetype: Archetype,
    bands: &ArchetypeBands,
    pins: &BTreeMap<&str, f64>,
) -> BodyAsset {
    // One single-purpose stream per drawn field — unless the field is pinned
    // (suppressed + explicit), in which case its stream is never opened.
    let draw = |field: &str, band: (f64, f64)| -> f64 {
        match pins.get(recipe_alias(field)) {
            Some(v) => *v,
            None => Rng::new(field_seed(seed, archetype, field)).range(band.0, band.1),
        }
    };

    // Size + surface gravity.
    let radius = draw("radius", bands.radius);
    let g = draw("gravity", bands.gravity);
    let mu = g * radius * radius;

    // Rotation about +Z.
    let rotation = Rotation {
        axis: DVec3::Z,
        sidereal_period: draw("sidereal_period", bands.sidereal_period),
    };

    // Medium: presence of atmosphere/ocean is the archetype's defining trait,
    // and since WI 889 the medium is **derived, never drawn** — the sampler
    // draws the independent set (insolation / albedo / greenhouse / molar
    // mass) and the same `body_derive` relations the fixed arm uses compute
    // temperature, density, and scale height (design I2: one physics).
    let t_surf_from = |draw: &dyn Fn(&str, (f64, f64)) -> f64, greenhouse: f64| {
        body_derive::surface_temperature(
            body_derive::equilibrium_temperature(
                draw("nominal_insolation", bands.nominal_insolation),
                draw("bond_albedo", bands.bond_albedo),
            ),
            greenhouse,
        )
    };
    let fluid_medium = match archetype {
        Archetype::Moon => {
            // Airless: the equilibrium temperature of the drawn independents
            // (no atmosphere ⇒ zero greenhouse), one vocabulary across shapes.
            let t_surf = t_surf_from(&draw, 0.0);
            FluidMedium {
                atmosphere_surface_density: 0.0,
                atmosphere_surface_pressure: 0.0,
                atmosphere_scale_height: 1.0, // positive placeholder; density is zero
                ocean_surface_density: 0.0,
                ocean_surface_pressure: 0.0,
                ocean_density_gradient: 0.0,
                gravity: g,
                atmosphere_temperature: t_surf,
                // No ocean; the inert value follows the surface ambient.
                ocean_temperature: t_surf,
            }
        }
        Archetype::RockyPlanet => {
            let surface_pressure = draw(
                "atmosphere_surface_pressure",
                bands.atmosphere_surface_pressure,
            );
            let molar_mass = draw("mean_molar_mass", bands.mean_molar_mass);
            let t_surf = t_surf_from(&draw, draw("greenhouse_delta_t", bands.greenhouse_delta_t));
            FluidMedium {
                atmosphere_surface_density: body_derive::atmosphere_surface_density(
                    surface_pressure,
                    molar_mass,
                    t_surf,
                ),
                atmosphere_surface_pressure: surface_pressure,
                atmosphere_scale_height: body_derive::scale_height(t_surf, molar_mass, g),
                ocean_surface_density: 0.0,
                ocean_surface_pressure: 0.0,
                ocean_density_gradient: 0.0,
                gravity: g,
                atmosphere_temperature: t_surf,
                // No ocean; the inert value follows the surface ambient.
                ocean_temperature: t_surf,
            }
        }
        Archetype::OceanWorld => {
            let surface_pressure = draw(
                "atmosphere_surface_pressure",
                bands.atmosphere_surface_pressure,
            );
            let molar_mass = draw("mean_molar_mass", bands.mean_molar_mass);
            let t_surf = t_surf_from(&draw, draw("greenhouse_delta_t", bands.greenhouse_delta_t));
            // Drawn ocean; pressure is continuous with the atmosphere at the
            // surface; gating (frozen/airless ⇒ no liquid) is the same shared
            // decision the fixed arm applies.
            let (ocean_surface_density, ocean_surface_pressure, ocean_density_gradient) =
                body_derive::gate_ocean(
                    t_surf,
                    surface_pressure,
                    draw("ocean_surface_density", bands.ocean_surface_density),
                    surface_pressure,
                    0.0,
                );
            FluidMedium {
                atmosphere_surface_density: body_derive::atmosphere_surface_density(
                    surface_pressure,
                    molar_mass,
                    t_surf,
                ),
                atmosphere_surface_pressure: surface_pressure,
                atmosphere_scale_height: body_derive::scale_height(t_surf, molar_mass, g),
                ocean_surface_density,
                ocean_surface_pressure,
                ocean_density_gradient,
                gravity: g,
                atmosphere_temperature: t_surf,
                ocean_temperature: draw("ocean_temperature", bands.ocean_temperature),
            }
        }
    };

    let (id, name) = generated_identity(seed, archetype);
    BodyAsset {
        id,
        name,
        mu,
        radius,
        rotation,
        fluid_medium,
        surface: SurfaceRecipe::from_seed(seed),
        render: serde_json::Value::Null,
    }
}

/// Generates a [`BodyAsset`] deterministically from `seed` and `archetype`.
///
/// Deterministic: the same inputs always produce a bit-identical body. Since
/// WI 884 the archetype's parameter bands come from the **shipped canonical
/// recipes** (the embedded bodies pack, via `content::canonical_bands`) — the
/// single authored source — and are fed to [`sample`], which owns the draw
/// structure. The historical output is pinned by the golden-stream test below
/// plus the content-side characterization against independent literal fixtures.
/// The body's `mu` is derived as `g · radius²` and its medium's `gravity` set to
/// the same `g`, so it is internally consistent. Detailed surface/render
/// parameters stay reserved (WI 763/764); only `surface.seed` is set (to `seed`).
pub fn generate(seed: u64, archetype: Archetype) -> BodyAsset {
    // The canonical path never suppresses (empty pins ⇒ bit-identical draws).
    sample(
        seed,
        archetype,
        &crate::content::canonical_bands(archetype),
        &BTreeMap::new(),
    )
}

#[cfg(test)]
mod tests;
