//! Deterministic transcendental spellings for the formation engine (WI 945,
//! universe-gen slice 3) — plan §E's three capabilities plus the Rayleigh
//! inverse CDF, all built from IEEE-754 primitives only (`+ − × ÷`, `sqrt`,
//! comparisons, integer/bit ops, literals), so formation output is
//! cross-platform bit-stable (design review C2).
//!
//! Four formation **capabilities** live here — [`det_exp`], [`det_cbrt`],
//! the dyadic-truncated power [`pow_u`], and [`det_tanh`] (WI 953b, spelled
//! *from* `det_exp` on the non-positive half-domain) — plus the §C.3
//! [`rayleigh_ecc`] quantile (a fixed polynomial approximation, not a
//! capability), and since WI 1129 the galaxy's logarithm/power-of-ten pair
//! [`det_log2`] (+ [`det_log10`]) and [`det_pow10`], spelled from the IEEE
//! exponent field and `det_exp` on a sub-unit argument. Fixed dyadic exponents (`x^(5/64)`,
//! fourth roots, `q^¾`, the mass–radius slopes) are **spellings**, not
//! capabilities: nested-sqrt chains at their call sites in `formation.rs`
//! (the `star_derive` technique). No `ln` spelling exists anywhere in the
//! engine: the two draw laws that would classically use one are spelled by
//! the polynomial inverse CDF here and by [`pow_u`] (plan review cycle 1,
//! Co-1).
//!
//! Every function is a **fixed operation sequence for a given input** —
//! no data-dependent iteration counts, no libm. Accuracy contracts (pinned
//! by the test-side libm cross-checks below):
//! - [`det_exp`]: relative error ≤ 1e-9 on `[−20, +2]`.
//! - [`det_cbrt`]: relative error ≤ 1e-12 on positive reals in `~1e-12..~1e3`.
//! - [`pow_u`]: exponent quantized to `u`'s leading 20 dyadic bits (error
//!   2⁻²⁰ in the exponent — quantile-ample for the sampling law it serves).
//! - [`det_tanh`]: relative error ≤ 1e-9 on `[−10, +10]` for `|x| ≥ 1e-6`,
//!   exact 0 at `x = 0`, odd by construction (the engine's arguments are
//!   `c·(2u−1) ∈ [−2, 2]` — the WI 953b disc-scatter shape).
//! - [`rayleigh_ecc`]: quantile absolute error ≤ 1e-3 (measured ~1e-10).

/// Deterministic `exp(x)` on the contract domain `[−20, +2]` (plan §E).
///
/// Cody–Waite range reduction by exact powers of two: `k = round(x/ln 2)`
/// (IEEE `round`, an exact operation), `f = (x − k·LN2_HI) − k·LN2_LO` with
/// the split-constant trick so `f` is computed without cancellation error,
/// then a fixed degree-11 Taylor polynomial in Horner form on
/// `|f| ≤ ln 2 / 2 ≈ 0.347` (truncation ≤ f¹²/12! ≈ 6e-15 relative), and the
/// exact scale `2^k` assembled from integer exponent arithmetic. Relative
/// error ≤ 1e-9 over the domain (test-pinned against libm).
pub(crate) fn det_exp(x: f64) -> f64 {
    const LOG2_E: f64 = std::f64::consts::LOG2_E;
    // ln 2 split with a short high part (musl's split — the extra written
    // digits pin the intended trailing-zero bit pattern), so k·LN2_HI is
    // exact for the |k| ≤ 32 this domain produces.
    #[allow(clippy::excessive_precision)]
    const LN2_HI: f64 = 0.693_147_180_369_123_816_49;
    const LN2_LO: f64 = 1.908_214_929_270_587_7e-10;
    let k = (x * LOG2_E).round();
    let f = (x - k * LN2_HI) - k * LN2_LO;
    // exp(f) = Σ fⁿ/n! through n = 11, Horner (fixed sequence).
    let p = 1.0
        + f * (1.0
            + f * (1.0 / 2.0
                + f * (1.0 / 6.0
                    + f * (1.0 / 24.0
                        + f * (1.0 / 120.0
                            + f * (1.0 / 720.0
                                + f * (1.0 / 5040.0
                                    + f * (1.0 / 40320.0
                                        + f * (1.0 / 362_880.0
                                            + f * (1.0 / 3_628_800.0
                                                + f * (1.0 / 39_916_800.0)))))))))));
    // 2^k exactly, via the exponent field (k ∈ [−30, 4] on the domain — all
    // normal). Integer ops only.
    let two_k = f64::from_bits(((1023 + k as i64) as u64) << 52);
    p * two_k
}

/// Deterministic cube root for positive `x` (plan §E): exponent-third initial
/// guess via bit manipulation (integer ops, exact), then a **fixed** count of
/// six Newton iterations — quadratic convergence carries the ~5 % seed error
/// to machine precision with margin. Relative error ≤ 1e-12 on
/// `~1e-12..~1e3` (test-pinned against libm). Non-positive input returns 0
/// (the engine's domain is positive; total for safety).
pub(crate) fn det_cbrt(x: f64) -> f64 {
    if x <= 0.0 {
        return 0.0;
    }
    // Kahan-style bit trick: dividing the biased exponent by 3 lands within a
    // few percent of x^(1/3); the magic constant recentres the bias.
    let mut y = f64::from_bits(x.to_bits() / 3 + 0x2A9F_7893_0000_0000);
    // Newton for y³ = x: y ← (2y + x/y²)/3, fixed six times.
    y = (2.0 * y + x / (y * y)) / 3.0;
    y = (2.0 * y + x / (y * y)) / 3.0;
    y = (2.0 * y + x / (y * y)) / 3.0;
    y = (2.0 * y + x / (y * y)) / 3.0;
    y = (2.0 * y + x / (y * y)) / 3.0;
    y = (2.0 * y + x / (y * y)) / 3.0;
    y
}

/// Dyadic-truncated power `x^u` for `x > 0`, `u ∈ [0, 1]` (plan §E, the
/// migration-destination capability — plan review cycle 1, Co-1 option ii).
///
/// The effective exponent is `u`'s leading **20 dyadic bits**
/// (`⌊u·2²⁰⌋ / 2²⁰`, one-sided truncation ≤ 2⁻²⁰): all 20 nested square
/// roots are computed unconditionally and multiplied in through a select
/// (multiply by the root or by 1.0), so the operation sequence is literally
/// fixed regardless of the bits. `u = 1` (all bits) yields `x` exactly via
/// the integer bit.
pub(crate) fn pow_u(x: f64, u: f64) -> f64 {
    let m = ((u * 1_048_576.0) as u64).min(1 << 20);
    let mut acc = if m >> 20 == 1 { x } else { 1.0 };
    let mut root = x;
    for j in 1..=20u32 {
        root = root.sqrt(); // x^(2^-j)
        let bit = (m >> (20 - j)) & 1;
        acc *= if bit == 1 { root } else { 1.0 };
    }
    acc
}

/// Deterministic `tanh(x)` on `[−10, +10]` (WI 953b, the disc-scatter
/// shape's capability — plan L3): spelled **from [`det_exp`] on the
/// non-positive half-domain** with an odd-symmetry select, IEEE primitives
/// otherwise. `tanh(|x|) = (1 − e^{−2|x|}) / (1 + e^{−2|x|})` — the
/// `det_exp` argument `−2|x| ∈ [−20, 0]` stays inside its `[−20, +2]`
/// accuracy domain by construction (domain guard: callers keep `|x| ≤ 10`;
/// the engine's real arguments are `c·(2u−1) ∈ [−2, 2]` for the scatter
/// shape `c = 2`). No cancellation trap: for `x = 0` the spelling returns
/// exactly 0 (`det_exp(0) = 1` exactly), and away from 0 the subtraction
/// `1 − e^{−2|x|}` loses at most ~`ulp/2|x|` relative — ≤ 1e-9 for
/// `|x| ≥ 1e-6` (test-pinned against libm). Odd and bounded in `(−1, 1)` by
/// construction; `x/x = 1` exactness at equal arguments makes normalized
/// forms like `tanh(c·1)/tanh(c)` exactly 1 (the scatter law's u = 1
/// bound).
pub(crate) fn det_tanh(x: f64) -> f64 {
    let e2 = det_exp(-2.0 * x.abs()); // ∈ (0, 1]; argument ∈ [−20, 0]
    let mag = (1.0 - e2) / (1.0 + e2); // tanh(|x|) ∈ [0, 1)
    if x < 0.0 {
        -mag
    } else {
        mag
    }
}

/// The Rayleigh-ish eccentricity re-sample quantile (plan §C.3): mode
/// σ = 0.05, truncated at `e_max = 0.3`, evaluated as a fixed polynomial
/// approximation — no `ln` capability.
///
/// Derivation: the Rayleigh quantile is `e = σ·√(−2·ln(1−u))`. Reduce with
/// `t = (1−u)^(1/16)` (four hardware sqrts, exact-per-IEEE), so
/// `−ln(1−u) = 16·x·g(x)` with `x = 1−t` and `g(x) = −ln(1−x)/x` — a smooth,
/// analytic factor on the bounded interval `[0, 0.68]` (the clamp point:
/// `x = 0.68` already maps above `e_max`). `g` is a fixed degree-14
/// Chebyshev interpolant (relative error ≤ 6e-10 on the interval, Clenshaw
/// evaluation — fixed sequence), giving quantile absolute error ~1e-10,
/// three-plus orders inside the 1e-3 budget. The `e_max` truncation is a
/// clamp: the untruncated quantile exceeds 0.3 only for
/// `u > 1 − exp(−18) ≈ 1 − 1.5e-8`, where the clamped value differs from the
/// exact truncated quantile by far less than the budget.
pub(crate) fn rayleigh_ecc(u: f64) -> f64 {
    const SIGMA: f64 = 0.05;
    const E_MAX: f64 = 0.3;
    const X_HI: f64 = 0.68;
    // Chebyshev coefficients of g(x) = −ln(1−x)/x on [0, 0.68] (degree 14,
    // interpolated at Chebyshev nodes; test-pinned against libm).
    const C: [f64; 15] = [
        1.277_395_808_972_831_2,
        0.325_484_631_885_579_97,
        0.057_719_223_845_876_1,
        0.011_714_772_397_317_602,
        0.002_557_793_439_642_750_6,
        0.000_584_527_851_815_005_4,
        0.000_137_804_219_248_878_95,
        3.322_924_791_400_219_7e-5,
        8.150_875_863_542_165e-6,
        2.026_309_987_114_632_2e-6,
        5.091_978_718_230_195e-7,
        1.290_934_314_895_095_3e-7,
        3.296_245_134_620_79e-8,
        8.435_854_432_904_623e-9,
        2.041_714_789_828_101e-9,
    ];
    let v = 1.0 - u; // (0, 1] for u ∈ [0, 1)
    let t = v.sqrt().sqrt().sqrt().sqrt(); // v^(1/16)
    let x = (1.0 - t).clamp(0.0, X_HI);
    // Clenshaw on the mapped variable (fixed sequence).
    let tm = (2.0 * x - X_HI) / X_HI;
    let mut b1 = 0.0;
    let mut b2 = 0.0;
    for i in (1..C.len()).rev() {
        let nb1 = 2.0 * tm * b1 - b2 + C[i];
        b2 = b1;
        b1 = nb1;
    }
    let g = tm * b1 - b2 + C[0];
    let e = SIGMA * (32.0 * x * g).sqrt();
    e.min(E_MAX)
}

/// Deterministic `log2(x)` for finite positive `x` (WI 1129, the galaxy's
/// magnitude capability — plan D.2). The exponent comes from the IEEE bit
/// field (integer ops, exact; subnormals are first scaled by 2⁶⁴ exactly),
/// the mantissa is recentred on `[√2/2, √2)` and its natural log spelled by
/// the atanh series `ln m = 2·(s + s³/3 + s⁵/5 + …)`, `s = (m−1)/(m+1)`,
/// `|s| ≤ 0.1716`, Horner through `s²⁵` (13 terms; truncation ≤ 1e-20) —
/// a fixed operation sequence. Absolute error ≤ 1e-12 in log₂ units over
/// `[1e-30, 1e30]` (test-pinned against libm). Non-positive or non-finite
/// input is outside the domain and returns NaN.
pub(crate) fn det_log2(x: f64) -> f64 {
    if x.is_nan() || x <= 0.0 || !x.is_finite() {
        return f64::NAN;
    }
    let mut bits = x.to_bits();
    let mut e: i64 = 0;
    if (bits >> 52) & 0x7ff == 0 {
        // Subnormal: scale into the normal range by an exact power of two.
        bits = (x * 18_446_744_073_709_551_616.0).to_bits();
        e -= 64;
    }
    e += ((bits >> 52) & 0x7ff) as i64 - 1023;
    let mut m = f64::from_bits((bits & 0x000f_ffff_ffff_ffff) | 0x3ff0_0000_0000_0000);
    if m > std::f64::consts::SQRT_2 {
        m *= 0.5;
        e += 1;
    }
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    // Σ s^{2k}/(2k+1), k = 0..=12, Horner (fixed sequence).
    let mut poly = 1.0 / 25.0;
    let mut k = 11i32;
    while k >= 0 {
        poly = 1.0 / (2 * k + 1) as f64 + s2 * poly;
        k -= 1;
    }
    let ln_m = 2.0 * s * poly;
    e as f64 + ln_m * std::f64::consts::LOG2_E
}

/// Deterministic `log10(x)`: a constant multiple of [`det_log2`].
pub(crate) fn det_log10(x: f64) -> f64 {
    det_log2(x) * std::f64::consts::LOG10_2
}

/// Deterministic `10^x` (WI 1129): `x = n + f` with `n = round(x)` and
/// `f ∈ [−½, ½]`, so `10^f = det_exp(f·ln 10)` keeps the `det_exp` argument
/// inside `[−1.16, +1.16]` — well inside its pinned contract — and `10^n`
/// is an exact table value for `|n| ≤ 22` (every power of ten up to 10²²
/// is exactly representable). Beyond the table the remaining decades are
/// applied by exact multiplications (deterministic; only reached far
/// outside the galaxy's argument range). Relative error ≤ 2e-9 on
/// `[−22, 22]` (test-pinned against libm).
pub(crate) fn det_pow10(x: f64) -> f64 {
    const TABLE: [f64; 23] = [
        1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16,
        1e17, 1e18, 1e19, 1e20, 1e21, 1e22,
    ];
    let n = x.round();
    let f = x - n;
    let frac = det_exp(f * std::f64::consts::LN_10);
    let mut n_i = n as i64;
    let mut acc = frac;
    while n_i > 22 {
        acc *= 1e22;
        n_i -= 22;
    }
    while n_i < -22 {
        acc /= 1e22;
        n_i += 22;
    }
    if n_i >= 0 {
        acc * TABLE[n_i as usize]
    } else {
        acc / TABLE[(-n_i) as usize]
    }
}

#[cfg(test)]
mod tests {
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
}
