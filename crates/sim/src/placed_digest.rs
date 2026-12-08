//! Placed-view digests + the placed output version (WI 944, universe-gen
//! slice 2): "same system + catalog + output version ⇒ same placed climate,
//! forever" as enforced machinery — the WI 888 body harness and WI 943 star
//! harness, applied to the placement-time derivation (design review C1.3).
//!
//! [`digest_placed_view`] hashes a [`PlacedBodyView`] over a **canonical byte
//! layout** (below) with the same in-crate FNV-1a 64 and byte conventions as
//! [`crate::body_digest`] (shared accumulator — the conventions cannot
//! drift). The committed golden file (`crates/sim/golden/placed_views.txt`)
//! pins, per fixture system: the system id + the primary's star digest, and
//! per placed body (sorted by frame — the deterministic view order) the full
//! placement product. Fixtures are built in test code from **embedded
//! content only**, with authored `Orbit` element literals (never
//! `Orbit::from_state`, whose outputs are platform-variant).
//!
//! **Golden scope (deliberate, recorded):** the golden digests the
//! **placed-view product and its placement inputs — not the raw
//! [`crate::universe::Universe`]**. C1.3's letter says "per-system
//! compiled-Universe golden", but `Body::child`'s `soi_radius` is a
//! `powf(0.4)` product (a libm transcendental): digesting it would
//! platform-pin the file, violating the same review's C2 discipline this
//! harness exists to uphold. The C1.3 *intent* — a flux-formula change moves
//! this golden while every body digest stays green — is fully preserved:
//! the golden pins d, S, and all nine effective-medium fields per placed
//! body. SOI/orbit structural correctness stays pinned by the `system.rs` /
//! `universe.rs` unit tests.
//!
//! [`PLACED_OUTPUT_VERSION`] is **independent** of
//! [`crate::body_digest::BODY_OUTPUT_VERSION`] and
//! [`crate::star_digest::STAR_OUTPUT_VERSION`] (the universe-gen design
//! grants each derivation domain its own constant). It guards: the flux
//! relation and its constants ([`SOLAR_LUMINOSITY_W`]), the distance rule,
//! the ocean **boil threshold** (`biome::OCEAN_BOIL_THRESHOLD_K` — see its
//! dual-guard note: an intrinsic-visible threshold change also implicates
//! `BODY_OUTPUT_VERSION`), the placed-view digest layout, the placement-term
//! layout, and the golden matrix. Granularity is deliberately **global
//! within the placed domain** — the `body_digest.rs` "deliberately global
//! for now" posture, mirrored by WI 943's star digest.
//!
//! **Digest layout contract** (changing it is itself an output change —
//! regenerate + bump): frame (u64), asset id (length-prefixed UTF-8),
//! distance `to_bits`, flux `to_bits`, then the nine `FluidMedium` fields in
//! declaration order as `to_bits` — all little-endian, exhaustively
//! destructured (a new field on the view or the medium is a compile error
//! here, never silent under-coverage).
//!
//! **The placement term (C1.2, §E):** [`placement_digest`] is the composable
//! per-body placement term for climate-dependent render caches — 16 hex
//! digits over (`PLACED_OUTPUT_VERSION`, flux bits, the nine effective-medium
//! fields). No persistent chunk cache exists yet (the
//! `(body_digest, output_version, chunk_id)` key in `body_digest.rs` is a
//! documented future consumer); the future contract is
//! `(body_digest, BODY_OUTPUT_VERSION, placement term, chunk_id)`, where an
//! **absent** placement (star-less — every current scene) contributes
//! [`PLACEMENT_TERM_ABSENT`], so today's contract is a strict special case.

use crate::body_digest::Fnv;
use crate::placed::PlacedBodyView;

#[cfg(doc)]
use crate::placed::SOLAR_LUMINOSITY_W;

/// The bit-level placement-time derivation output version. Bump
/// **deliberately** when placed output is meant to change (flux relation /
/// constants, distance rule, boil threshold, digest or placement-term
/// layout, golden matrix), and regenerate the golden file in the same commit
/// (the regeneration test refuses digest changes without it). History: 1 =
/// WI 944 baseline (IAU-L☉ flux over authored semi-major axis; boil bound;
/// this layout).
pub const PLACED_OUTPUT_VERSION: u32 = 1;

/// The defined **absent** placement term (§E): what a star-less world — no
/// placed view — contributes to a climate-keyed cache key, so the future
/// placement-aware chunk-cache contract degrades to exactly today's key
/// shape. A deliberate non-hex spelling: it can never collide with a real
/// [`placement_digest`] (16 lowercase hex digits).
pub const PLACEMENT_TERM_ABSENT: &str = "intrinsic";

/// The stable digest of one placed-body view — a pure function of the view's
/// canonical byte layout (module docs). Exhaustive destructuring (no `..`)
/// is deliberate: extending [`PlacedBodyView`] or the medium is a compile
/// error here, so the layout is always a conscious decision (and an output
/// change: regenerate + bump).
pub fn digest_placed_view(v: &PlacedBodyView) -> u64 {
    let PlacedBodyView {
        frame,
        asset_id,
        distance,
        flux,
        medium,
    } = v;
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
    } = medium;

    let mut h = Fnv::new();
    h.u64(frame.0 as u64);
    h.str(asset_id);
    h.f64(*distance);
    h.f64(*flux);
    h.f64(*atmosphere_surface_density);
    h.f64(*atmosphere_surface_pressure);
    h.f64(*atmosphere_scale_height);
    h.f64(*ocean_surface_density);
    h.f64(*ocean_surface_pressure);
    h.f64(*ocean_density_gradient);
    h.f64(*gravity);
    h.f64(*atmosphere_temperature);
    h.f64(*ocean_temperature);
    h.finish()
}

/// The composable placement term (C1.2): 16 lowercase hex digits over
/// (`PLACED_OUTPUT_VERSION`, flux bits, the nine effective-medium fields) —
/// same body at the same orbit ⇒ same term; a different orbit (different
/// flux/medium) ⇒ a different term. Star-less content has no view and
/// contributes [`PLACEMENT_TERM_ABSENT`] instead. Note the term deliberately
/// excludes the frame/asset identity: it is *composed beside* the body
/// digest in the future chunk-cache key, and one asset at equal flux derives
/// an equal placed climate (the C3 coherence).
pub fn placement_digest(v: &PlacedBodyView) -> String {
    let PlacedBodyView {
        frame: _,
        asset_id: _,
        distance: _,
        flux,
        medium,
    } = v;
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
    } = medium;
    let mut h = Fnv::new();
    h.u64(PLACED_OUTPUT_VERSION as u64);
    h.f64(*flux);
    h.f64(*atmosphere_surface_density);
    h.f64(*atmosphere_surface_pressure);
    h.f64(*atmosphere_scale_height);
    h.f64(*ocean_surface_density);
    h.f64(*ocean_surface_pressure);
    h.f64(*ocean_density_gradient);
    h.f64(*gravity);
    h.f64(*atmosphere_temperature);
    h.f64(*ocean_temperature);
    format!("{:016x}", h.finish())
}

#[cfg(test)]
mod tests;
