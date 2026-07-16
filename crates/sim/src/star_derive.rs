//! Stellar derivation: the named main-sequence relations (WI 943, universe-gen
//! slice 1).
//!
//! The independent → derived half of stars-as-recipes: a `Star` record authors
//! the small independent set (mass, age, metallicity) and these pure relations
//! compute the rest at resolution (`content`'s star validate arm orchestrates
//! the pin-or-derive choice per field; this module owns only the physics —
//! the `body_derive` split, applied to the stellar domain). Game fidelity:
//! physically-standard approximations — the piecewise main-sequence
//! mass–luminosity power law, a single mass–radius law, the Stefan–Boltzmann
//! identity in solar-anchored form, the fuel/burn-rate lifetime, and
//! Kasting/Kopparapu-style effective-flux habitable-zone bounds — not stellar
//! structure.
//!
//! **Units:** nominal solar masses / luminosities / radii, Gyr, K, AU.
//! Metallicity ([Fe/H], dex) feeds **no** slice-1 relation — it is validated,
//! carried, and reported; its consumers are formation (WI 945) and the galaxy
//! fields (slice 5). A stated decision, not an omission.
//!
//! **Determinism (design I1):** `f64` throughout, IEEE primitives only. Every
//! fractional exponent is a dyadic rational spelled as a sqrt/multiply chain
//! (2.25 = 2 + ¼, 3.5 = 3 + ½, 0.75 = ½ + ¼, fourth root = nested `sqrt`),
//! so no libm-variant transcendental enters stellar derivation and the same
//! record resolves bit-identically on every platform — the same boundary
//! `bodygen`/`body_derive`/`content` hold for bodies, enforced here by the
//! WI-890-style source-scan test below.

/// The IAU nominal solar effective temperature, K — the Stefan–Boltzmann
/// anchor: a star of solar luminosity and solar radius is exactly 5772 K.
pub(crate) const SOLAR_EFFECTIVE_TEMPERATURE: f64 = 5772.0;

/// The nominal solar main-sequence lifetime, Gyr — the lifetime anchor: a
/// star of solar mass and solar luminosity lives exactly 10 Gyr.
pub(crate) const SOLAR_MS_LIFETIME_GYR: f64 = 10.0;

/// Mass–luminosity breakpoint between the low-mass (M-dwarf) branch and the
/// central mass⁴ branch, solar masses.
pub(crate) const ML_LOW_BREAKPOINT: f64 = 0.43;

/// Mass–luminosity breakpoint between the central mass⁴ branch and the
/// high-mass branch, solar masses.
pub(crate) const ML_HIGH_BREAKPOINT: f64 = 2.0;

/// Habitable-zone inner-edge effective flux (runaway-greenhouse bound), in
/// units of the solar constant at 1 AU (Kasting-style conservative value).
pub(crate) const HZ_INNER_EFFECTIVE_FLUX: f64 = 1.1;

/// Habitable-zone outer-edge effective flux (maximum-greenhouse bound), same
/// units.
pub(crate) const HZ_OUTER_EFFECTIVE_FLUX: f64 = 0.53;

/// The low branch: `L = 0.43^1.75 · m^2.25` (m < 0.43). The coefficient is
/// **derived from the breakpoint** — the value that meets `m⁴` at 0.43
/// (`0.43^(4−2.25) = 0.43^1.75 ≈ 0.228`, the literature's ≈ 0.23) — so the
/// piecewise law is continuous by construction, never by an independently
/// authored constant. Exponents as sqrt chains: `x^1.75 = x·√x·√√x`,
/// `m^2.25 = m²·√√m`.
fn ml_low(mass: f64) -> f64 {
    let c = ML_LOW_BREAKPOINT * ML_LOW_BREAKPOINT.sqrt() * ML_LOW_BREAKPOINT.sqrt().sqrt();
    c * (mass * mass) * mass.sqrt().sqrt()
}

/// The central branch: `L = m⁴` (0.43 ≤ m ≤ 2.0), spelled `(m²)²`. Exact at
/// the Sun by construction.
fn ml_mid(mass: f64) -> f64 {
    (mass * mass) * (mass * mass)
}

/// The high branch: `L = √2 · m^3.5` (m > 2.0). The coefficient is the value
/// that meets `m⁴` at 2.0 (`2^(4−3.5) = √2 ≈ 1.414`, the literature's ≈ 1.4).
/// `m^3.5 = m³·√m`.
fn ml_high(mass: f64) -> f64 {
    let c = ML_HIGH_BREAKPOINT.sqrt();
    c * (mass * mass * mass) * mass.sqrt()
}

/// Main-sequence luminosity from mass, solar luminosities (mass in solar
/// masses, domain m > 0): the standard piecewise mass–luminosity power law
/// with dyadic exponents, exactly continuous at both breakpoints by
/// construction (each outer branch's coefficient is derived from the
/// breakpoint value of the middle branch). Strictly monotone in mass.
pub(crate) fn luminosity_from_mass(mass: f64) -> f64 {
    if mass < ML_LOW_BREAKPOINT {
        ml_low(mass)
    } else if mass <= ML_HIGH_BREAKPOINT {
        ml_mid(mass)
    } else {
        ml_high(mass)
    }
}

/// Main-sequence radius from mass, solar radii (mass in solar masses, domain
/// m > 0): `R = m^0.75` across the whole range, spelled `√m·√√m`. Single,
/// monotone, exact at the Sun, observationally sane from late-M through A.
pub(crate) fn radius_from_mass(mass: f64) -> f64 {
    mass.sqrt() * mass.sqrt().sqrt()
}

/// Effective temperature from luminosity and radius, K (solar units, domains
/// L > 0, R > 0): the Stefan–Boltzmann identity in solar-anchored form,
/// `T = 5772 K · (L / R²)^¼`, fourth root as nested `sqrt` (the `body_derive`
/// precedent). Callers pass the **effective** (pinned-or-derived) luminosity
/// and radius, so pins re-flow downstream.
pub(crate) fn effective_temperature(luminosity: f64, radius: f64) -> f64 {
    SOLAR_EFFECTIVE_TEMPERATURE * (luminosity / (radius * radius)).sqrt().sqrt()
}

/// Main-sequence lifetime from mass and (effective) luminosity, Gyr (solar
/// units, domains m > 0, L > 0): fuel over burn rate, `t = 10 Gyr · m / L`.
pub(crate) fn main_sequence_lifetime(mass: f64, luminosity: f64) -> f64 {
    SOLAR_MS_LIFETIME_GYR * mass / luminosity
}

/// Habitable-zone inner bound from (effective) luminosity, AU (domain L > 0):
/// the orbital distance where the effective flux equals the runaway-greenhouse
/// bound, `d = √(L / 1.1)`.
pub(crate) fn habitable_zone_inner(luminosity: f64) -> f64 {
    (luminosity / HZ_INNER_EFFECTIVE_FLUX).sqrt()
}

/// Habitable-zone outer bound from (effective) luminosity, AU (domain L > 0):
/// the orbital distance where the effective flux equals the maximum-greenhouse
/// bound, `d = √(L / 0.53)`.
pub(crate) fn habitable_zone_outer(luminosity: f64) -> f64 {
    (luminosity / HZ_OUTER_EFFECTIVE_FLUX).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / a.abs().max(b.abs())
    }

    #[test]
    fn solar_reference_star_is_exact_by_construction() {
        // Mass 1.0: L = (1²)² = 1, R = √1·√√1 = 1, T = 5772·(1/1)^¼ = 5772,
        // t = 10·1/1 = 10 — all exact at the Sun (assert to ≤ 1e-9 relative).
        let l = luminosity_from_mass(1.0);
        let r = radius_from_mass(1.0);
        assert!(rel(l, 1.0) <= 1e-9);
        assert!(rel(r, 1.0) <= 1e-9);
        assert!(rel(effective_temperature(l, r), 5772.0) <= 1e-9);
        assert!(rel(main_sequence_lifetime(1.0, l), 10.0) <= 1e-9);
        // HZ ≈ [0.95, 1.37] AU (±0.01): √(1/1.1), √(1/0.53).
        assert!((habitable_zone_inner(l) - 0.9535).abs() <= 0.01);
        assert!((habitable_zone_outer(l) - 1.3736).abs() <= 0.01);
    }

    #[test]
    fn m_dwarf_reference_star_lands_in_its_observational_envelope() {
        // Mass 0.25 (low branch): L ≈ 0.010, R ≈ 0.35, T ≈ 3080 K, t ≈ 248 Gyr.
        let l = luminosity_from_mass(0.25);
        let r = radius_from_mass(0.25);
        assert!((0.005..=0.02).contains(&l), "L = {l}");
        assert!((0.3..=0.4).contains(&r), "R = {r}");
        let t = effective_temperature(l, r);
        assert!((2800.0..=3500.0).contains(&t), "T = {t}");
        assert!(main_sequence_lifetime(0.25, l) > 50.0);
    }

    #[test]
    fn f_a_reference_star_lands_in_its_observational_envelope() {
        // Mass 1.6 (middle branch): L = 1.6⁴ ≈ 6.55, R ≈ 1.42, T ≈ 7740 K,
        // t ≈ 2.4 Gyr.
        let l = luminosity_from_mass(1.6);
        let r = radius_from_mass(1.6);
        assert!((4.0..=10.0).contains(&l), "L = {l}");
        assert!((1.2..=1.6).contains(&r), "R = {r}");
        let t = effective_temperature(l, r);
        assert!((7000.0..=8300.0).contains(&t), "T = {t}");
        let life = main_sequence_lifetime(1.6, l);
        assert!((1.0..=4.0).contains(&life), "t = {life}");
    }

    #[test]
    fn piecewise_branches_agree_at_both_breakpoints() {
        // Continuity by construction: adjacent branches agree to ≤ 1e-12
        // relative at 0.43 and 2.0 (bit-exact equality across the different
        // operation orders is not required — this tolerance is the contract).
        assert!(rel(ml_low(ML_LOW_BREAKPOINT), ml_mid(ML_LOW_BREAKPOINT)) <= 1e-12);
        assert!(rel(ml_mid(ML_HIGH_BREAKPOINT), ml_high(ML_HIGH_BREAKPOINT)) <= 1e-12);
    }

    #[test]
    fn luminosity_is_strictly_monotone_across_the_breakpoints() {
        // A sweep spanning both breakpoints: strictly increasing throughout.
        let mut prev = 0.0;
        for i in 0..=500 {
            let mass = 0.08 + (20.0 - 0.08) * (i as f64 / 500.0);
            let l = luminosity_from_mass(mass);
            assert!(l > prev, "not strictly monotone at mass {mass}");
            prev = l;
        }
    }

    #[test]
    fn sqrt_chains_agree_with_the_mathematical_powers() {
        // The powf cross-check lives in tests only (the body_derive fourth-root
        // precedent) — production spellings are sqrt chains.
        for mass in [0.1_f64, 0.25, 0.43, 0.7, 1.0, 1.6, 2.0, 3.0, 8.0] {
            let expected = if mass < ML_LOW_BREAKPOINT {
                ML_LOW_BREAKPOINT.powf(1.75) * mass.powf(2.25)
            } else if mass <= ML_HIGH_BREAKPOINT {
                mass.powf(4.0)
            } else {
                ML_HIGH_BREAKPOINT.powf(0.5) * mass.powf(3.5)
            };
            assert!(
                rel(luminosity_from_mass(mass), expected) <= 1e-9,
                "luminosity at {mass}"
            );
            assert!(
                rel(radius_from_mass(mass), mass.powf(0.75)) <= 1e-9,
                "radius at {mass}"
            );
        }
        let t = effective_temperature(6.5536, 1.4225);
        let expected = SOLAR_EFFECTIVE_TEMPERATURE * (6.5536_f64 / 1.4225_f64.powi(2)).powf(0.25);
        assert!(rel(t, expected) <= 1e-9);
    }

    /// WI 943 (the WI-890 audit pattern, extended over the stellar module per
    /// plan §E): the production half of this file — everything before the
    /// test module — contains NO libm-variant transcendental, so stellar
    /// derivation stays IEEE-primitive-only and cross-platform bit-stable.
    /// `#[cfg(test)]` cross-checks are exempt (not shipped output). A
    /// deliberate re-introduction must re-open the boundary (ARCHITECTURE.md
    /// Forbidden line) and take a deliberate STAR_OUTPUT_VERSION bump.
    #[test]
    fn production_code_has_no_libm_transcendentals() {
        let src = include_str!("star_derive.rs");
        let (prod, _tests) = src
            .split_once("#[cfg(test)]\nmod tests {")
            .expect("the test-module marker must exist");
        const FORBIDDEN: [&str; 20] = [
            ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
            ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(",
            ".log", ".cbrt(", ".hypot(",
        ];
        for (lineno, line) in prod.lines().enumerate() {
            let code = line.split("//").next().unwrap_or("");
            for tok in FORBIDDEN {
                assert!(
                    !code.contains(tok),
                    "libm-variant `{tok}` in production code at star_derive.rs:{} — \
                     stellar derivation must stay IEEE-primitive-only (WI 943)",
                    lineno + 1
                );
            }
        }
    }
}
