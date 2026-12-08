//! Formation output digests + the formation output version (WI 945,
//! universe-gen slice 3): the star/placed harness mechanics applied to the
//! formation domain.
//!
//! [`digest_formation`] hashes a [`FormationOutput`] over a canonical byte
//! layout with the shared [`crate::body_digest::Fnv`] accumulator. The
//! committed golden file (`crates/sim/golden/formation_digests.txt`) pins
//! the five shipped stellar archetypes resampled at the star harness's
//! 8-seed set **as formation inputs** (star resample seed = formation seed)
//! plus fixed `sol` across the same seeds — 48 rows. The aggregate
//! statistics golden (`crates/sim/golden/formation_histograms.txt`, review
//! N2) commits binned counts over a pinned 256-seed corpus × three fixture
//! stars, compared on recompute by a Pearson chi-squared drift statistic at
//! p = 0.001 (pooled below expected 5) — **never** exact hashes.
//!
//! [`FORMATION_OUTPUT_VERSION`] is separate from the body/star/placed
//! constants (per-domain granularity, the shipped posture). It guards the
//! §B–§D laws and constants, the stream-tag family and caps, the §C.0
//! pipeline order, the §E spellings' outputs, this digest layout, and both
//! golden matrices. Both regeneration tests refuse to rewrite changed
//! artifacts while the version is unchanged (bootstrap from empty allowed —
//! WI 945's initial commit is the bootstrap).
//!
//! **Digest layout contract** (changing it is itself an output change —
//! regenerate + bump): planet count, then per planet (emitted order):
//! semi-major axis, eccentricity, mass, radius (`f64` as `to_bits`
//! little-endian), class code, locked/stripped/migrated flags (small
//! integers); then every diagnostic (initial dust, remaining dust, nuclei
//! injected, accretion merges, hill merges, sweep cap hits). Exhaustive
//! destructuring — a new field is a compile error here.

use crate::body_digest::Fnv;
use crate::formation::{FormationDiagnostics, FormationOutput, ProtoPlanet};

/// The bit-level formation output version. Bump **deliberately** when
/// formation output is meant to change, and regenerate both golden files in
/// the same commit. History: 1 = WI 945 baseline (Dole core + post-process
/// + `formation/…` streams + this layout); 2 = WI 947 luminosity-dependent
///   gas-capture coefficient `B·√L` (bright-star inner giants closed; sol
///   rows bit-identical by the L = 1 weld); 3 = WI 949 mass-scaled disc dust
///   budget `A·min(M^1.5, 1)` (the giant-frequency gradient restored; sol
///   and every M ≥ 1 row bit-identical by the capped-factor weld); 4 =
///   WI 953a honest classification (`CompositionClass` judged from final
///   mass at the Jovian breakpoint via `is_giant_final_mass`; `merge_class`
///   re-judged the same way; the supercritical latch stays as capture
///   dynamics only — latch-label lie populations dissolve and sub-90 M⊕
///   bodies stop migrating, so rows move on lie-bearing fixtures; the sol
///   weld is consciously retired per WI 953 plan I-5); 5 = WI 953b inherent
///   giant-frequency law (disc budget uncapped to the bare `M★^1.5`, new
///   per-system bounded disc-mass scatter `10^(0.8·tanh(2(2u−1))/tanh 2)`
///   dex on the new pinned stream `formation/disc/scatter`,
///   `CRITICAL_MASS_B` ×4 → 4.8e-5 — every row moves: the scatter stream
///   re-randomizes every system's dust budget); 6 = WI 964 short-period
///   small-planet laws (L1 extent-renormalized disc budget
///   `ρ_p = (A_eff/√L)·exp(−α·x^⅓)` — total solids ∝ M★^1.5, the √L
///   extent leak removed; L2 luminosity-free critical core mass
///   `M_crit = B·q_n^(−¾)`; L3 additive dust-only pebble-drift inner
///   enrichment `ρ_d = (A_eff/√L)·A_d(M★)·(1/x)·e^(−x/1.4)` with
///   `A_d = 21.09·e^(−3·M★)`, gas tracking the primordial component only;
///   L4 recalibrations `CRITICAL_MASS_B` ×1.15 → 5.52e-5 and
///   `DISC_SCATTER_DEX` 0.8 → 0.5 — every row moves: every disc's budget,
///   threshold, scatter width, and inner solids change).
pub const FORMATION_OUTPUT_VERSION: u32 = 6;

/// The stable digest of a formation output — a pure function of the
/// canonical byte layout (module docs). Exhaustive destructuring (no `..`)
/// is deliberate: extending [`FormationOutput`] or its parts is a compile
/// error here, so the layout is always a conscious decision.
pub fn digest_formation(out: &FormationOutput) -> u64 {
    let FormationOutput {
        planets,
        diagnostics,
    } = out;
    let FormationDiagnostics {
        initial_dust_mass,
        remaining_dust_mass,
        nuclei_injected,
        accretion_merges,
        hill_merges,
        sweep_cap_hits,
    } = diagnostics;

    let mut h = Fnv::new();
    h.u64(planets.len() as u64);
    for p in planets {
        let ProtoPlanet {
            semi_major_axis,
            eccentricity,
            mass,
            radius,
            class,
            tidally_locked,
            atmosphere_stripped,
            migrated,
        } = p;
        h.f64(*semi_major_axis);
        h.f64(*eccentricity);
        h.f64(*mass);
        h.f64(*radius);
        h.u64(class.digest_code());
        h.u64(*tidally_locked as u64);
        h.u64(*atmosphere_stripped as u64);
        h.u64(*migrated as u64);
    }
    h.f64(*initial_dust_mass);
    h.f64(*remaining_dust_mass);
    h.u64(*nuclei_injected as u64);
    h.u64(*accretion_merges as u64);
    h.u64(*hill_merges as u64);
    h.u64(*sweep_cap_hits as u64);
    h.finish()
}

/// Shared drift-statistics helpers for histogram goldens (WI 945 here,
/// WI 1129's galaxy histograms): the pinned p = 0.001 criticals and the
/// pooled Pearson chi-squared. Test-only, crate-visible so the galaxy harness
/// welds to the same rule rather than copying it.
#[cfg(test)]
pub(crate) mod drift;

#[cfg(test)]
mod tests;
