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

/// WI 943: `star_derive.rs` contains NO libm-variant transcendental, so
/// stellar derivation stays IEEE-primitive-only and cross-platform
/// bit-stable. The whole file is scanned, `#[cfg(test)]` items included;
/// test-only code that needs libm goes in this file, which the scan does
/// not read. A deliberate re-introduction must re-open the boundary
/// (ARCHITECTURE.md Forbidden line) and take a deliberate
/// STAR_OUTPUT_VERSION bump.
#[test]
fn production_code_has_no_libm_transcendentals() {
    let src = include_str!("../star_derive.rs");
    const FORBIDDEN: [&str; 20] = [
        ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
        ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(", ".log",
        ".cbrt(", ".hypot(",
    ];
    for (lineno, line) in src.lines().enumerate() {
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
