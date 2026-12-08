//! Stellar output digests + the stellar output version (WI 943, universe-gen
//! slice 1): "same recipe + pack set + output version + seed ⇒ same star,
//! forever" as enforced machinery — the WI 888 body harness, applied to the
//! stellar domain.
//!
//! [`digest_star`] hashes a resolved [`StarDefinition`] over a **canonical
//! byte layout** (documented below) with the same in-crate FNV-1a 64 and byte
//! conventions as [`crate::body_digest`] (shared accumulator — the
//! conventions cannot drift). The committed golden file
//! (`crates/sim/golden/star_digests.txt`) pins every shipped stellar
//! archetype sampled across a seed set spanning the u64 range plus the fixed
//! `sol` row — covering both resolve arms and the ladder — with the same
//! header/matching/refusal/regeneration mechanics as the body goldens.
//!
//! [`STAR_OUTPUT_VERSION`] is **separate** from
//! [`crate::body_digest::BODY_OUTPUT_VERSION`]: the universe-gen design
//! grants new derivation domains their own constants (the C1 placed-body
//! precedent) — body goldens must not churn when stellar relations evolve,
//! and vice versa. Within the stellar domain, granularity is global (the N2
//! posture): a deliberate change to the relations, the `star/<field>` stream
//! tags, or this layout bumps the one constant and regenerates the file.
//!
//! **Digest layout contract** (changing it is itself an output change —
//! regenerate + bump): name, mass, age, metallicity, seed (presence flag
//! 0/1 then the value; fixed records fold flag 0 + value 0), luminosity,
//! effective temperature, radius, main-sequence lifetime, stage label
//! (length-prefixed string), habitable-zone inner, habitable-zone outer.
//! Strings length-prefixed UTF-8; `f64` as `to_bits` little-endian; integers
//! little-endian. Exhaustive destructuring — a new [`StarDefinition`] field
//! is a compile error here, never silent under-coverage.

use crate::body_digest::Fnv;
use crate::content::StarDefinition;

/// The bit-level resolved-star output version. Bump **deliberately** when
/// stellar output is meant to change, and regenerate the golden file in the
/// same commit (the regeneration test refuses digest changes without it).
/// History: 1 = WI 943 baseline (relations + `star/<field>` streams + this
/// layout).
pub const STAR_OUTPUT_VERSION: u32 = 1;

/// The stable digest of a resolved star — a pure function of the
/// definition's canonical byte layout (module docs). Exhaustive
/// destructuring (no `..`) is deliberate: extending [`StarDefinition`] is a
/// compile error here, so the layout is always a conscious decision (and an
/// output change: regenerate + bump).
pub fn digest_star(s: &StarDefinition) -> u64 {
    let StarDefinition {
        name,
        mass,
        age,
        metallicity,
        seed,
        luminosity,
        effective_temperature,
        radius,
        main_sequence_lifetime,
        stage,
        habitable_zone_inner,
        habitable_zone_outer,
    } = s;

    let mut h = Fnv::new();
    h.str(name);
    h.f64(*mass);
    h.f64(*age);
    h.f64(*metallicity);
    h.u64(seed.is_some() as u64);
    h.u64(seed.unwrap_or(0));
    h.f64(*luminosity);
    h.f64(*effective_temperature);
    h.f64(*radius);
    h.f64(*main_sequence_lifetime);
    h.str(stage.label());
    h.f64(*habitable_zone_inner);
    h.f64(*habitable_zone_outer);
    h.finish()
}

#[cfg(test)]
mod tests;
