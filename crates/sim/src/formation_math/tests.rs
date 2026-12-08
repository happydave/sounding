use super::*;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / a.abs().max(b.abs())
}

/// §E accuracy contract: det_exp within 1e-9 relative of libm across the
/// specified domain [−20, +2] (dense sweep + the engine's real argument
/// families: dust-profile exponents and the metallicity dex map).
#[test]
fn det_exp_matches_libm_within_1e_9_on_the_domain() {
    for i in 0..=220_000 {
        let x = -20.0 + 22.0 * (i as f64 / 220_000.0);
        assert!(
            rel(det_exp(x), x.exp()) <= 1e-9,
            "det_exp({x}) = {} vs {}",
            det_exp(x),
            x.exp()
        );
    }
    // Domain endpoints exactly.
    for x in [-20.0, 2.0, 0.0, -18.4, 1.4, -4.6] {
        assert!(rel(det_exp(x), x.exp()) <= 1e-9);
    }
}

/// WI 1129 (plan B.1, review Co-2): the galaxy's `det_exp` arguments run
/// far below −20 (sech² at the cube edge, the age weights at |z| beyond
/// 14 kpc, the atlas tonemap). The Cody–Waite construction holds there —
/// this sweep makes `[−160, +2]` a pinned contract (relative 1e-9).
#[test]
fn det_exp_matches_libm_within_1e_9_down_to_minus_160() {
    for i in 0..=324_000 {
        let x = -160.0 + 162.0 * (i as f64 / 324_000.0);
        assert!(
            rel(det_exp(x), x.exp()) <= 1e-9,
            "det_exp({x}) = {} vs {}",
            det_exp(x),
            x.exp()
        );
    }
    assert!(rel(det_exp(-160.0), (-160.0f64).exp()) <= 1e-9);
}

/// WI 1129 accuracy contract: det_log2 within 1e-12 absolute (log₂
/// units) of libm over [1e-30, 1e30] (dense log-spaced sweep + exact
/// powers of two + subnormals).
#[test]
fn det_log2_matches_libm_within_1e_12_absolute() {
    let mut x = 1e-30;
    while x < 1e30 {
        assert!(
            (det_log2(x) - x.log2()).abs() <= 1e-12,
            "det_log2({x}) = {} vs {}",
            det_log2(x),
            x.log2()
        );
        x *= 1.0173;
    }
    for k in -1022..=1023i32 {
        let p = 2f64.powi(k);
        assert!((det_log2(p) - k as f64).abs() <= 1e-12, "2^{k}");
    }
    // Subnormal powers of two from their bit patterns (`powi` underflows
    // to 0 below 2^-1022): 2^k = bits 1 << (k + 1074).
    for k in [-1074i32, -1060, -1040, -1023] {
        let p = f64::from_bits(1u64 << (k + 1074));
        assert!((det_log2(p) - k as f64).abs() <= 1e-12, "2^{k} (subnormal)");
    }
    assert_eq!(det_log2(1.0), 0.0);
    assert!(det_log2(0.0).is_nan());
    assert!(det_log2(-1.0).is_nan());
    assert!((det_log10(1000.0) - 3.0).abs() <= 1e-12);
}

/// WI 1129 accuracy contract: det_pow10 within 2e-9 relative of libm on
/// [−22, 22] (the galaxy's range), exact at integers, deterministic.
#[test]
fn det_pow10_matches_libm_within_2e_9_on_the_domain() {
    for i in 0..=440_000 {
        let x = -22.0 + 44.0 * (i as f64 / 440_000.0);
        assert!(
            rel(det_pow10(x), 10f64.powf(x)) <= 2e-9,
            "det_pow10({x}) = {} vs {}",
            det_pow10(x),
            10f64.powf(x)
        );
    }
    for n in -22..=22i32 {
        assert_eq!(det_pow10(n as f64), 10f64.powi(n), "10^{n} exact");
    }
    assert!(rel(det_pow10(30.5), 10f64.powf(30.5)) <= 1e-8);
    assert!(rel(det_pow10(-30.5), 10f64.powf(-30.5)) <= 1e-8);
    assert_eq!(det_pow10(3.3).to_bits(), det_pow10(3.3).to_bits());
}

/// §E accuracy contract: det_cbrt within 1e-12 relative of libm across
/// the engine's range (masses ~1e-12 M☉ to distances ~1e3 AU).
#[test]
fn det_cbrt_matches_libm_within_1e_12_on_the_domain() {
    let mut x = 1e-13;
    while x < 2e3 {
        assert!(
            rel(det_cbrt(x), x.cbrt()) <= 1e-12,
            "det_cbrt({x}) = {} vs {}",
            det_cbrt(x),
            x.cbrt()
        );
        x *= 1.037;
    }
    assert!(rel(det_cbrt(1.0), 1.0) <= 1e-12);
    assert_eq!(det_cbrt(0.0), 0.0);
    assert_eq!(det_cbrt(-4.0), 0.0);
}

/// §E: pow_u equals the mathematical power at the truncated exponent
/// (bit-exactness of intent), and is within the 2⁻²⁰-exponent envelope of
/// the true x^u; endpoints are exact-by-construction.
#[test]
fn pow_u_matches_the_truncated_exponent_and_envelope() {
    let xs = [0.031, 0.5, 2.0, 7.5, 225.0, 1666.0];
    let us = [0.0, 1e-7, 0.1, 0.25, 1.0 / 3.0, 0.5, 0.75, 0.999_999, 1.0];
    for &x in &xs {
        for &u in &us {
            let m = ((u * 1_048_576.0) as u64).min(1 << 20);
            let u_trunc = m as f64 / 1_048_576.0;
            let got = pow_u(x, u);
            let want = x.powf(u_trunc);
            assert!(rel(got, want) <= 1e-12 || got == want, "pow_u({x}, {u})");
            // Envelope vs the untruncated power: |Δexponent| ≤ 2⁻²⁰.
            let bound = (x.ln().abs() * 2.0f64.powi(-20)).exp() - 1.0;
            assert!(
                rel(got, x.powf(u)) <= bound + 1e-12,
                "pow_u({x}, {u}) outside the truncation envelope"
            );
        }
    }
    assert_eq!(pow_u(7.5, 0.0), 1.0);
    assert_eq!(pow_u(7.5, 1.0), 7.5);
}

/// WI 953b accuracy contract: det_tanh within 1e-9 relative of libm
/// across the [−10, 10] domain (dense sweep, |x| ≥ 1e-6), exact 0 at 0,
/// odd bit-exactly, bounded in (−1, 1), monotone over the engine's real
/// argument band [−2, 2].
#[test]
fn det_tanh_matches_libm_within_1e_9_on_the_domain() {
    for i in 0..=200_000 {
        let x = -10.0 + 20.0 * (i as f64 / 200_000.0);
        if x.abs() < 1e-6 {
            continue;
        }
        assert!(
            rel(det_tanh(x), x.tanh()) <= 1e-9,
            "det_tanh({x}) = {} vs {}",
            det_tanh(x),
            x.tanh()
        );
    }
    // Exact zero, odd symmetry (bit-exact by the select), bounds.
    assert_eq!(det_tanh(0.0), 0.0);
    for x in [1e-9, 1e-6, 0.1, 0.5, 1.0, 2.0, 4.0, 10.0] {
        assert_eq!(det_tanh(-x).to_bits(), (-det_tanh(x)).to_bits());
        assert!(det_tanh(x) > 0.0 && det_tanh(x) < 1.0);
    }
    // Normalized-form exactness: tanh(c)/tanh(c) = 1 exactly (x/x = 1).
    assert_eq!(det_tanh(2.0) / det_tanh(2.0), 1.0);
    // Monotone over the engine band [−2, 2].
    let mut prev = f64::NEG_INFINITY;
    for i in 0..=4000 {
        let x = -2.0 + 4.0 * (i as f64 / 4000.0);
        let t = det_tanh(x);
        assert!(t >= prev, "det_tanh not monotone at {x}");
        prev = t;
    }
}

/// §C.3 accuracy contract: the polynomial quantile within 1e-3 absolute
/// of the exact (clamped) Rayleigh quantile across the full draw range;
/// bounded in [0, 0.3]; monotone non-decreasing.
#[test]
fn rayleigh_ecc_matches_the_exact_quantile_within_1e_3() {
    let exact = |u: f64| -> f64 {
        let q = 0.05 * (-2.0 * (1.0 - u).ln()).sqrt();
        q.min(0.3)
    };
    let mut prev = -1.0;
    for i in 0..=1_000_000u64 {
        let u = i as f64 / 1_000_001.0;
        let e = rayleigh_ecc(u);
        assert!((0.0..=0.3).contains(&e), "rayleigh_ecc({u}) = {e}");
        assert!((e - exact(u)).abs() <= 1e-3, "quantile err at u = {u}");
        assert!(e >= prev, "not monotone at u = {u}");
        prev = e;
    }
    // The extreme tail (u one ulp under 1) stays clamped and finite.
    let top = rayleigh_ecc(1.0 - f64::EPSILON / 2.0);
    assert_eq!(top, 0.3);
    assert_eq!(rayleigh_ecc(0.0), 0.0);
    // Mode sanity: the median lands near σ·√(2 ln 2) ≈ 0.0589.
    assert!((rayleigh_ecc(0.5) - 0.0589).abs() < 1e-3);
}

/// Fixed-sequence determinism: repeat calls are bit-identical (trivially
/// true for pure fns, pinned to catch accidental state introduction).
#[test]
fn spellings_are_bit_deterministic() {
    for x in [1e-9, 0.37, 1.0, 42.0, 900.0] {
        assert_eq!(det_cbrt(x).to_bits(), det_cbrt(x).to_bits());
        assert_eq!(pow_u(x, 0.617).to_bits(), pow_u(x, 0.617).to_bits());
    }
    for x in [-19.5, -6.45, -1.125, 0.9, 1.38] {
        assert_eq!(det_exp(x).to_bits(), det_exp(x).to_bits());
    }
    for u in [0.0, 0.123, 0.5, 0.999_999_9] {
        assert_eq!(rayleigh_ecc(u).to_bits(), rayleigh_ecc(u).to_bits());
    }
}
