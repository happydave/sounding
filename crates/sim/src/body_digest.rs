//! Body output digests + the output version (WI 888, slice 5 of
//! bodies-as-recipes): "same recipe + seed ⇒ same body, forever" as enforced
//! machinery, not hope.
//!
//! [`digest_body`] hashes a resolved [`BodyAsset`] over a **canonical byte
//! layout** (documented below) with an in-crate FNV-1a 64 — deliberately *not*
//! `std`'s `DefaultHasher`, whose algorithm is unstable across Rust releases,
//! and not an external hash crate (the sim stays dependency-free). The
//! committed golden file (`crates/sim/golden/body_digests.txt`) pins the
//! digests of N archetypes × M seeds plus the canonical fixed bodies, so **any
//! unintended bit change to generator output is a red test naming the body**
//! (the Elite 800-ly-typo lesson), and every kept/saved body stays
//! reproducible.
//!
//! **The version taxonomy** (three constants, three jobs):
//! - [`crate::content::CONTENT_FORMAT_VERSION`] — the authored RON pack
//!   grammar (migrate/reject on load).
//! - [`crate::persist::FORMAT_VERSION`] — the machine-written save envelope.
//! - [`BODY_OUTPUT_VERSION`] (here) — the **bit-level resolved-body output**:
//!   bump it deliberately when generator output is *meant* to change; the
//!   golden regeneration path refuses to rewrite digests without it. Future
//!   consumers: the world-save body digest (design D1/N1) and the
//!   surface-chunk cache key. Granularity is deliberately **global** for now
//!   (design-review N2): per-subsystem versions exist to protect persistent
//!   caches from over-invalidation, and no persistent cache exists yet —
//!   revisit at the persistence slice.
//!
//! **Placement caveat (WI 944):** "same body digest ⇒ same surface" holds
//! only **at fixed placement**. Under a stellar primary the effective
//! climate — biome tint, sea level, base temperature — comes from the
//! placed-body view (`crate::placed`), which re-derives with true stellar
//! flux while this digest (intrinsic, by design U4) does not move. The
//! future chunk-cache key therefore gains a **placement term**
//! ([`crate::placed_digest::placement_digest`]):
//! `(body_digest, BODY_OUTPUT_VERSION, placement term, chunk_id)` — where a
//! star-less body contributes the defined absent term
//! ([`crate::placed_digest::PLACEMENT_TERM_ABSENT`]), so today's
//! `(body_digest, output_version, chunk_id)` reading is the strict
//! special case of the placement-aware key.
//!
//! **Digest layout contract** (changing it is itself an output change —
//! regenerate + bump): id, name, mu, radius, rotation axis (x, y, z), sidereal
//! period, the nine `FluidMedium` fields in declaration order, surface seed,
//! then the **surface-layer stack** (WI 892: layer count, then per layer its
//! id, type slug, enabled flag, and params JSON — in stack order) and the
//! `render` JSON area. Strings and JSON are length-prefixed UTF-8 (JSON via
//! `serde_json::to_string`, which is deterministic here: the default feature
//! set stores maps sorted); `f64` as `to_bits` little-endian; integers
//! little-endian.
//!
//! **Deliberate-break policy** (recorded WI 888, updated WI 892/889): the
//! surface-layer stack landed at output version 2 (a **layout** bump), and
//! the two batched intentional **stream** breaks landed together at output
//! version 3 (WI 889): hash-derived per-field child seeds (replacing
//! `seed ^ salt` — the domain-tag strings in `bodygen` are output-contract
//! inputs) and sampled-path derivation (archetype bands draw the independent
//! set; the medium derives via `body_derive`). Bodies kept/saved at version
//! ≤ 2 still **load** (snapshots bypass derive; refs/digest records carry
//! their recorded version) but are **no longer regenerable at their old
//! values** — resolution reports the version move as the deliberate-reroll
//! fork (catalog-vs-snapshot, design I3). **WI 890 (inside the same
//! version-3 break window) closed the last boundary gap**: the height
//! path's libm transcendentals are gone (the crater-rim exp Gaussian became
//! a windowed polynomial; the ejecta-placement acos became the shader's
//! chord metric), so surface **heights** are IEEE-primitive-only,
//! cross-platform bit-stable, and pinned by their own golden
//! (`golden/surface_heights.txt` via the test-side `digest_surface_heights`
//! — same header/version/refusal mechanics, sharing [`BODY_OUTPUT_VERSION`] per
//! the N2 global-granularity resolution: a deliberate height change bumps
//! the one constant and regenerates BOTH golden files). A source-scan test
//! in `surface_field.rs` guards the boundary permanently. Body *resolution*
//! remains clean: `bodygen`/`body_derive` are integer-splitmix + sqrt only.

use crate::body_asset::BodyAsset;

/// The bit-level resolved-body output version. Bump **deliberately** when
/// generator output is meant to change, and regenerate the golden file in the
/// same commit (the regeneration test refuses digest changes without a bump).
/// History: 1 = WI 888 baseline; 2 = WI 892 surface-layer stack (canonical
/// layout change only — no value/stream change); 3 = WI 889 batched stream
/// breaks (hash-derived per-field child seeds + sampled-path derivation —
/// every `gen:` row moved, the two `canonical:` rows byte-identical).
pub const BODY_OUTPUT_VERSION: u32 = 3;

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

/// Minimal FNV-1a 64 accumulator over the canonical layout. `pub(crate)`
/// since WI 943: the stellar digest (`star_digest.rs`) folds its own
/// canonical layout through the **same** byte conventions (length-prefixed
/// UTF-8 strings, `f64` as `to_bits` little-endian, integers little-endian) —
/// one accumulator, so the conventions cannot drift apart.
pub(crate) struct Fnv(u64);

impl Fnv {
    pub(crate) fn new() -> Self {
        Fnv(FNV_OFFSET)
    }
    pub(crate) fn bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ b as u64).wrapping_mul(FNV_PRIME);
        }
    }
    pub(crate) fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }
    pub(crate) fn f64(&mut self, v: f64) {
        self.bytes(&v.to_bits().to_le_bytes());
    }
    pub(crate) fn str(&mut self, s: &str) {
        self.u64(s.len() as u64);
        self.bytes(s.as_bytes());
    }
    fn json(&mut self, v: &serde_json::Value) {
        self.str(&v.to_string());
    }
    pub(crate) fn finish(&self) -> u64 {
        self.0
    }
}

/// [`digest_body`] as 16 lowercase hex digits — the golden file's spelling,
/// and the one persisted surface (WI 891: catalog refs and world-save body
/// records store and compare this string form).
pub fn digest_hex(a: &BodyAsset) -> String {
    format!("{:016x}", digest_body(a))
}

/// The stable digest of a resolved body — a pure function of the asset's
/// canonical byte layout (module docs). Feeds the golden harness now; the
/// world-save digest and surface-chunk cache key later.
///
/// Exhaustive destructuring (no `..`) is deliberate: adding a field to
/// [`BodyAsset`] (or its parts) is a **compile error here**, so a new field
/// can never be silently omitted from the digest — extending the layout is a
/// conscious act (and an output change: regenerate + bump).
pub fn digest_body(a: &BodyAsset) -> u64 {
    let BodyAsset {
        id,
        name,
        mu,
        radius,
        rotation,
        fluid_medium,
        surface,
        render,
    } = a;
    let crate::body_asset::Rotation {
        axis,
        sidereal_period,
    } = rotation;
    let crate::fluid::FluidMedium {
        atmosphere_surface_density,
        atmosphere_surface_pressure,
        atmosphere_scale_height,
        ocean_surface_density,
        ocean_surface_pressure,
        ocean_density_gradient,
        gravity,
        atmosphere_temperature,
        ocean_temperature,
    } = fluid_medium;
    let crate::body_asset::SurfaceRecipe { seed, layers } = surface;

    let mut h = Fnv::new();
    h.str(id);
    h.str(name);
    h.f64(*mu);
    h.f64(*radius);
    h.f64(axis.x);
    h.f64(axis.y);
    h.f64(axis.z);
    h.f64(*sidereal_period);
    h.f64(*atmosphere_surface_density);
    h.f64(*atmosphere_surface_pressure);
    h.f64(*atmosphere_scale_height);
    h.f64(*ocean_surface_density);
    h.f64(*ocean_surface_pressure);
    h.f64(*ocean_density_gradient);
    h.f64(*gravity);
    h.f64(*atmosphere_temperature);
    h.f64(*ocean_temperature);
    h.u64(*seed);
    h.u64(layers.len() as u64);
    for layer in layers {
        // Exhaustive like the rest of the layout: a new layer field is a
        // compile error here, never a silent digest under-coverage.
        let crate::body_asset::SurfaceLayer {
            id: layer_id,
            layer_type,
            enabled,
            params,
        } = layer;
        h.str(layer_id);
        h.str(layer_type.slug());
        h.u64(*enabled as u64);
        h.json(params);
    }
    h.json(render);
    h.0
}

#[cfg(test)]
mod tests;
