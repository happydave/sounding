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
pub(crate) mod drift {
    /// Upper-0.001 (p = 0.001) chi-squared critical values for df 1..=32,
    /// pinned literals (no stats dependency). Index 0 unused.
    pub(crate) const CHI2_CRIT_P001: [f64; 33] = [
        f64::NAN,
        10.828,
        13.816,
        16.266,
        18.467,
        20.515,
        22.458,
        24.322,
        26.124,
        27.877,
        29.588,
        31.264,
        32.909,
        34.528,
        36.123,
        37.697,
        39.252,
        40.790,
        42.312,
        43.820,
        45.315,
        46.797,
        48.268,
        49.728,
        51.179,
        52.620,
        54.052,
        55.476,
        56.892,
        58.301,
        59.703,
        61.098,
        62.487,
    ];

    /// Pearson chi-squared of `observed` against `expected` with the
    /// standard validity rule: adjacent bins pooled left-to-right until the
    /// pooled expected count reaches 5 (a trailing remainder folds into the
    /// last pooled bin). Returns `(statistic, pooled degrees of freedom)`.
    pub(crate) fn chi_squared(observed: &[u64], expected: &[u64]) -> (f64, usize) {
        assert_eq!(observed.len(), expected.len());
        let mut pooled: Vec<(f64, f64)> = Vec::new();
        let mut acc_o = 0.0;
        let mut acc_e = 0.0;
        for (&o, &e) in observed.iter().zip(expected) {
            acc_o += o as f64;
            acc_e += e as f64;
            if acc_e >= 5.0 {
                pooled.push((acc_o, acc_e));
                acc_o = 0.0;
                acc_e = 0.0;
            }
        }
        if acc_e > 0.0 || acc_o > 0.0 {
            if let Some(last) = pooled.last_mut() {
                last.0 += acc_o;
                last.1 += acc_e;
            } else {
                pooled.push((acc_o, acc_e));
            }
        }
        let stat = pooled
            .iter()
            .map(|&(o, e)| {
                if e > 0.0 {
                    (o - e) * (o - e) / e
                } else {
                    // Only reachable for a degenerate all-empty golden row.
                    if o > 0.0 {
                        f64::INFINITY
                    } else {
                        0.0
                    }
                }
            })
            .sum();
        (stat, pooled.len().saturating_sub(1).max(1))
    }
}

#[cfg(test)]
mod tests {
    use super::drift::{chi_squared, CHI2_CRIT_P001};
    use super::*;
    use crate::bodygen::Rng;
    use crate::content::{self, Record, StarDefinition, StarRecord};
    use crate::formation::{form_system, CompositionClass};

    /// The committed per-system golden matrix (compile-time copy).
    const GOLDEN: &str = include_str!("../golden/formation_digests.txt");
    /// The committed histogram golden (compile-time copy).
    const GOLDEN_HIST: &str = include_str!("../golden/formation_histograms.txt");

    /// The shipped stellar archetypes, in pack order (the star harness set).
    const ARCHETYPES: [&str; 5] = ["m_dwarf", "k_dwarf", "g_dwarf", "f_star", "a_star"];

    /// Seeds spanning the u64 range (the shared golden discipline).
    const SEEDS: [u64; 8] = [
        0,
        1,
        42,
        7777,
        123_456_789,
        987_654_321,
        4_503_599_627_370_496, // 2^52
        u64::MAX,
    ];

    fn embedded_star(id: &str) -> StarRecord {
        match &content::embedded_catalog().get(id).unwrap().record {
            Record::Star(s) => s.clone(),
            other => panic!("canonical record `{id}` is not a star: {other:?}"),
        }
    }

    /// The full golden matrix: every shipped archetype resampled at each
    /// seed **as the formation input at that same seed** (one label per
    /// pair), plus fixed `sol` across the seed set — 48 rows covering both
    /// star arms and u64-spanning formation seeds.
    fn golden_matrix() -> Vec<(String, u64)> {
        let mut rows = Vec::new();
        for id in ARCHETYPES {
            let rec = embedded_star(id);
            for seed in SEEDS {
                let star = rec.resample(seed).expect("archetypes are sampled");
                let out = form_system(&star, seed).expect("catalog stars are in-domain");
                rows.push((format!("formation:{id}:{seed}"), digest_formation(&out)));
            }
        }
        let sol = embedded_star("sol").star;
        for seed in SEEDS {
            let out = form_system(&sol, seed).expect("sol is in-domain");
            rows.push((format!("formation:sol:{seed}"), digest_formation(&out)));
        }
        rows
    }

    fn render_golden(rows: &[(String, u64)]) -> String {
        let mut out = format!("output_version: {FORMATION_OUTPUT_VERSION}\n");
        for (label, digest) in rows {
            out.push_str(&format!("{label} {digest:016x}\n"));
        }
        out
    }

    /// Strict parse of the committed file: `(version, [(label, digest)])`.
    fn parse_golden(text: &str) -> (u32, Vec<(String, u64)>) {
        let mut lines = text.lines();
        let header = lines.next().expect("golden file: missing header");
        let version = header
            .strip_prefix("output_version: ")
            .and_then(|v| v.parse().ok())
            .expect("golden file: malformed header");
        let entries = lines
            .map(|l| {
                let (label, hex) = l.rsplit_once(' ').expect("golden file: malformed line");
                let digest =
                    u64::from_str_radix(hex, 16).expect("golden file: malformed digest hex");
                (label.to_string(), digest)
            })
            .collect();
        (version, entries)
    }

    #[test]
    fn digest_is_deterministic_and_field_sensitive() {
        let sol = embedded_star("sol").star;
        let out = form_system(&sol, 42).unwrap();
        assert_eq!(digest_formation(&out), digest_formation(&out.clone()));
        // Any single field change moves the digest.
        let mut a = out.clone();
        a.diagnostics.nuclei_injected += 1;
        assert_ne!(digest_formation(&out), digest_formation(&a));
        if !out.planets.is_empty() {
            let mut b = out.clone();
            b.planets[0].mass += 1e-9;
            assert_ne!(digest_formation(&out), digest_formation(&b));
            let mut c = out.clone();
            c.planets[0].migrated = !c.planets[0].migrated;
            assert_ne!(digest_formation(&out), digest_formation(&c));
        }
        // Distinct seeds differ.
        let other = form_system(&sol, 43).unwrap();
        assert_ne!(digest_formation(&out), digest_formation(&other));
    }

    /// THE formation harness: every output in the matrix matches its
    /// committed digest, generated at the current formation output version.
    /// A failure means formation output changed — if unintended, fix the
    /// drift; if deliberate, bump [`FORMATION_OUTPUT_VERSION`] and
    /// regenerate (`regenerate_golden_formation_digests`).
    #[test]
    fn golden_formation_digests_match() {
        let (version, committed) = parse_golden(GOLDEN);
        assert_eq!(
            version, FORMATION_OUTPUT_VERSION,
            "golden file generated at output_version {version}, but the build \
             is {FORMATION_OUTPUT_VERSION} — regenerate the goldens"
        );
        let fresh = golden_matrix();
        assert_eq!(
            committed.len(),
            fresh.len(),
            "golden matrix size changed — regenerate deliberately"
        );
        for ((c_label, c_digest), (f_label, f_digest)) in committed.iter().zip(&fresh) {
            assert_eq!(c_label, f_label, "golden matrix order/labels drifted");
            assert_eq!(
                c_digest, f_digest,
                "formation digest drifted for `{c_label}` — unintended \
                 formation change, or bump FORMATION_OUTPUT_VERSION deliberately"
            );
        }
    }

    /// Regeneration path (run explicitly:
    /// `cargo test -p sounding_sim regenerate_golden_formation_digests -- --ignored`).
    /// **Refuses** to rewrite changed digests while the version is unchanged
    /// (the shared refusal discipline). Bootstrap (empty committed file) is
    /// allowed — WI 945's initial commit is the bootstrap.
    #[test]
    #[ignore = "regenerates the committed golden file; run explicitly"]
    fn regenerate_golden_formation_digests() {
        let fresh = golden_matrix();
        if !GOLDEN.trim().is_empty() {
            let (old_version, old_entries) = parse_golden(GOLDEN);
            let digests_changed = old_entries
                .iter()
                .zip(&fresh)
                .any(|((ol, od), (fl, fd))| ol != fl || od != fd)
                || old_entries.len() != fresh.len();
            if digests_changed && old_version == FORMATION_OUTPUT_VERSION {
                let first = old_entries
                    .iter()
                    .zip(&fresh)
                    .find(|((ol, od), (fl, fd))| ol != fl || od != fd)
                    .map(|((ol, _), _)| ol.clone())
                    .unwrap_or_else(|| "matrix size".to_string());
                panic!(
                    "refusing to regenerate: digests changed (first: `{first}`) but \
                     FORMATION_OUTPUT_VERSION is still {FORMATION_OUTPUT_VERSION} — a \
                     deliberate output change requires a deliberate version bump first"
                );
            }
        }
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/formation_digests.txt");
        std::fs::write(&path, render_golden(&fresh)).expect("write golden file");
        println!("wrote {} entries to {}", fresh.len(), path.display());
    }

    // -----------------------------------------------------------------
    // Histogram goldens (review N2): pinned corpus, pinned bins, Pearson
    // chi-squared drift comparison at p = 0.001 — never exact hashes.
    // -----------------------------------------------------------------

    /// Planet-count bin upper edges (integer bins; final bin open).
    const COUNT_BIN_MAX: usize = 16;
    /// Mass bin edges, M⊕, log-spaced by decades (under/overflow bins).
    const MASS_EDGES: [f64; 9] = [1e-4, 1e-3, 1e-2, 0.1, 1.0, 10.0, 100.0, 1e3, 1e4];
    /// Semi-major-axis bin edges, AU, log-spaced by half-decades.
    const A_EDGES: [f64; 9] = [
        0.01,
        0.031_622_776_601_683_79,
        0.1,
        0.316_227_766_016_837_9,
        1.0,
        3.162_277_660_168_379,
        10.0,
        31.622_776_601_683_79,
        100.0,
    ];
    /// Eccentricity bin edges, linear (e ∈ [0, 0.3]; final bin open).
    const ECC_EDGES: [f64; 5] = [0.05, 0.1, 0.15, 0.2, 0.25];

    /// The pinned 256-seed histogram corpus: splitmix64 over a pinned base
    /// (u64-spanning, deterministically listed).
    fn corpus_seeds() -> Vec<u64> {
        let mut rng = Rng::new(0xD01E_ACC2_0000_0945);
        (0..256).map(|_| rng.next_u64()).collect()
    }

    /// The three fixture stars: fixed `sol`, plus the class extremes
    /// resampled at pinned seed 42 (isolates formation statistics from
    /// stellar variation).
    fn fixture_stars() -> Vec<(&'static str, StarDefinition)> {
        vec![
            ("sol", embedded_star("sol").star),
            (
                "m_dwarf",
                embedded_star("m_dwarf").resample(42).expect("sampled"),
            ),
            (
                "f_star",
                embedded_star("f_star").resample(42).expect("sampled"),
            ),
        ]
    }

    fn bin_by_edges(v: f64, edges: &[f64]) -> usize {
        edges.partition_point(|&e| e <= v)
    }

    /// One fixture star's four distributions over the corpus:
    /// `[count, mass, a, ecc]` binned counts.
    fn histograms_for(star: &StarDefinition) -> [Vec<u64>; 4] {
        let mut count = vec![0u64; COUNT_BIN_MAX + 1];
        let mut mass = vec![0u64; MASS_EDGES.len() + 1];
        let mut a = vec![0u64; A_EDGES.len() + 1];
        let mut ecc = vec![0u64; ECC_EDGES.len() + 1];
        for seed in corpus_seeds() {
            let out = form_system(star, seed).expect("fixture stars are in-domain");
            count[out.planets.len().min(COUNT_BIN_MAX)] += 1;
            for p in &out.planets {
                mass[bin_by_edges(p.mass, &MASS_EDGES)] += 1;
                a[bin_by_edges(p.semi_major_axis, &A_EDGES)] += 1;
                ecc[bin_by_edges(p.eccentricity, &ECC_EDGES)] += 1;
            }
        }
        [count, mass, a, ecc]
    }

    const DIST_NAMES: [&str; 4] = ["count", "mass", "a", "ecc"];

    fn fresh_histograms() -> Vec<(String, Vec<u64>)> {
        let mut rows = Vec::new();
        for (label, star) in fixture_stars() {
            let hists = histograms_for(&star);
            for (name, h) in DIST_NAMES.iter().zip(hists) {
                rows.push((format!("hist {label} {name}:"), h));
            }
        }
        rows
    }

    fn render_hist_golden(rows: &[(String, Vec<u64>)]) -> String {
        let mut out = format!("output_version: {FORMATION_OUTPUT_VERSION}\n");
        // The pinned bin edges, recorded in the header block (the code
        // constants are authoritative; the file copy makes drift visible).
        out.push_str(&format!("edges count: max {COUNT_BIN_MAX}\n"));
        out.push_str(&format!("edges mass: {MASS_EDGES:?}\n"));
        out.push_str(&format!("edges a: {A_EDGES:?}\n"));
        out.push_str(&format!("edges ecc: {ECC_EDGES:?}\n"));
        for (label, counts) in rows {
            let nums: Vec<String> = counts.iter().map(|c| c.to_string()).collect();
            out.push_str(&format!("{label} {}\n", nums.join(" ")));
        }
        out
    }

    /// Strict parse: `(version, header-edge lines, [(label, counts)])`.
    #[allow(clippy::type_complexity)]
    fn parse_hist_golden(text: &str) -> (u32, Vec<String>, Vec<(String, Vec<u64>)>) {
        let mut lines = text.lines();
        let header = lines.next().expect("histogram golden: missing header");
        let version = header
            .strip_prefix("output_version: ")
            .and_then(|v| v.parse().ok())
            .expect("histogram golden: malformed header");
        let mut edges = Vec::new();
        let mut rows = Vec::new();
        for l in lines {
            if let Some(rest) = l.strip_prefix("edges ") {
                edges.push(rest.to_string());
            } else {
                let (label, nums) = l.split_once(": ").expect("histogram golden: malformed row");
                let counts = nums
                    .split(' ')
                    .map(|n| n.parse().expect("histogram golden: malformed count"))
                    .collect();
                rows.push((format!("{label}:"), counts));
            }
        }
        (version, edges, rows)
    }

    /// THE histogram harness (N2): recompute the corpus and compare each
    /// distribution to its committed counts by chi-squared at the p = 0.001
    /// pinned critical value — drift statistics, never exact hashes.
    #[test]
    fn golden_formation_histograms_within_drift_threshold() {
        let (version, edges, committed) = parse_hist_golden(GOLDEN_HIST);
        assert_eq!(
            version, FORMATION_OUTPUT_VERSION,
            "histogram golden generated at output_version {version}, but the \
             build is {FORMATION_OUTPUT_VERSION} — regenerate the goldens"
        );
        // The recorded bin edges must match the pinned constants.
        assert_eq!(edges[0], format!("count: max {COUNT_BIN_MAX}"));
        assert_eq!(edges[1], format!("mass: {MASS_EDGES:?}"));
        assert_eq!(edges[2], format!("a: {A_EDGES:?}"));
        assert_eq!(edges[3], format!("ecc: {ECC_EDGES:?}"));
        let fresh = fresh_histograms();
        assert_eq!(committed.len(), fresh.len(), "histogram row set changed");
        for ((c_label, c_counts), (f_label, f_counts)) in committed.iter().zip(&fresh) {
            assert_eq!(c_label, f_label, "histogram row order/labels drifted");
            let (stat, df) = chi_squared(f_counts, c_counts);
            let crit = CHI2_CRIT_P001[df.min(32)];
            assert!(
                stat <= crit,
                "`{c_label}` drifted: chi-squared {stat:.3} > critical {crit} \
                 (df {df}, p = 0.001) — unintended distribution change, or \
                 bump FORMATION_OUTPUT_VERSION deliberately"
            );
        }
    }

    /// Histogram regeneration (run explicitly). Refuses to rewrite drifted
    /// counts at an unchanged version; bootstrap from empty allowed.
    #[test]
    #[ignore = "regenerates the committed histogram golden; run explicitly"]
    fn regenerate_golden_formation_histograms() {
        let fresh = fresh_histograms();
        if !GOLDEN_HIST.trim().is_empty() {
            let (old_version, _, old_rows) = parse_hist_golden(GOLDEN_HIST);
            let changed = old_rows != fresh;
            if changed && old_version == FORMATION_OUTPUT_VERSION {
                panic!(
                    "refusing to regenerate: histogram counts changed but \
                     FORMATION_OUTPUT_VERSION is still {FORMATION_OUTPUT_VERSION} — a \
                     deliberate output change requires a deliberate version bump first"
                );
            }
        }
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("golden/formation_histograms.txt");
        std::fs::write(&path, render_hist_golden(&fresh)).expect("write histogram golden");
        println!("wrote {} rows to {}", fresh.len(), path.display());
    }

    // -----------------------------------------------------------------
    // §I behavioral-envelope scenarios (plan-set calibration targets over
    // the sol corpus) + §H emergent-regularity scenarios + §J performance.
    // -----------------------------------------------------------------

    /// §I: mean planet count ∈ [5, 15]; ≥ 90 % of systems in [1, 20];
    /// ≥ 30 % giant-bearing; ≤ 5 % empty; total planetary mass < 0.05 M☉.
    #[test]
    fn sol_corpus_meets_the_behavioral_envelope() {
        let sol = embedded_star("sol").star;
        let seeds = corpus_seeds();
        let n = seeds.len() as f64;
        let mut total_count = 0usize;
        let mut in_1_20 = 0usize;
        let mut with_giant = 0usize;
        let mut empty = 0usize;
        for &seed in &seeds {
            let out = form_system(&sol, seed).unwrap();
            let count = out.planets.len();
            total_count += count;
            if (1..=20).contains(&count) {
                in_1_20 += 1;
            }
            if out
                .planets
                .iter()
                .any(|p| p.class == CompositionClass::GasGiant)
            {
                with_giant += 1;
            }
            if count == 0 {
                empty += 1;
            }
            let total_mass_solar: f64 = out
                .planets
                .iter()
                .map(|p| p.mass / crate::formation::M_SUN_IN_EARTH_MASSES)
                .sum();
            assert!(
                total_mass_solar < 0.05,
                "seed {seed}: total planetary mass {total_mass_solar} M☉ ≥ 0.05"
            );
        }
        let mean = total_count as f64 / n;
        assert!(
            (5.0..=15.0).contains(&mean),
            "mean planet count {mean} outside [5, 15]"
        );
        assert!(
            in_1_20 as f64 / n >= 0.9,
            "only {in_1_20}/{} systems have count in [1, 20]",
            seeds.len()
        );
        assert!(
            with_giant as f64 / n >= 0.3,
            "only {with_giant}/{} systems contain a gas giant",
            seeds.len()
        );
        assert!(
            empty as f64 / n <= 0.05,
            "{empty}/{} systems are empty",
            seeds.len()
        );
    }

    /// §H emergent regularities over the sol corpus: the mean `a` of
    /// unmigrated gas giants exceeds the mean `a` of rocky planets (the
    /// frost line emerging from the bookkeeping, not authored), and the
    /// mean adjacent spacing ratio lies in [1.2, 3.0].
    #[test]
    fn sol_corpus_shows_emergent_frost_line_and_spacing() {
        let sol = embedded_star("sol").star;
        let mut giant_a = (0.0f64, 0usize);
        let mut rocky_a = (0.0f64, 0usize);
        let mut ratio = (0.0f64, 0usize);
        for seed in corpus_seeds() {
            let out = form_system(&sol, seed).unwrap();
            for p in &out.planets {
                match p.class {
                    CompositionClass::GasGiant if !p.migrated => {
                        giant_a.0 += p.semi_major_axis;
                        giant_a.1 += 1;
                    }
                    CompositionClass::Rocky => {
                        rocky_a.0 += p.semi_major_axis;
                        rocky_a.1 += 1;
                    }
                    _ => {}
                }
            }
            for w in out.planets.windows(2) {
                ratio.0 += w[1].semi_major_axis / w[0].semi_major_axis;
                ratio.1 += 1;
            }
        }
        assert!(giant_a.1 > 0, "no unmigrated giants in the sol corpus");
        assert!(rocky_a.1 > 0, "no rocky planets in the sol corpus");
        let mean_giant = giant_a.0 / giant_a.1 as f64;
        let mean_rocky = rocky_a.0 / rocky_a.1 as f64;
        assert!(
            mean_giant > mean_rocky,
            "frost line failed to emerge: mean giant a {mean_giant} ≤ mean rocky a {mean_rocky}"
        );
        let mean_ratio = ratio.0 / ratio.1 as f64;
        assert!(
            (1.2..=3.0).contains(&mean_ratio),
            "mean adjacent spacing ratio {mean_ratio} outside [1.2, 3.0]"
        );
    }

    /// §J coarse timing regression: 64 sol systems in under 2 s (the sim
    /// package builds at opt-level 3 even in the dev profile).
    #[test]
    fn sixty_four_sol_systems_generate_in_under_two_seconds() {
        let sol = embedded_star("sol").star;
        let start = std::time::Instant::now();
        let mut planets = 0usize;
        for seed in 0..64u64 {
            planets += form_system(&sol, seed).unwrap().planets.len();
        }
        let elapsed = start.elapsed();
        assert!(planets > 0);
        println!(
            "64 sol systems in {elapsed:?} ({:.3} ms/system)",
            elapsed.as_secs_f64() * 1000.0 / 64.0
        );
        assert!(
            elapsed.as_secs_f64() < 2.0,
            "64 sol systems took {elapsed:?} (≥ 2 s)"
        );
    }

    /// WI 945 (the WI-890 audit pattern, plan §E): the production halves of
    /// every formation file — the engine, the math spellings, this digest
    /// module — contain NO libm-variant transcendental, so formation stays
    /// IEEE-primitive-only and cross-platform bit-stable (review C2).
    /// `#[cfg(test)]` cross-checks are exempt (not shipped output). A
    /// deliberate re-introduction must re-open the boundary (ARCHITECTURE.md
    /// Forbidden line) and take a deliberate FORMATION_OUTPUT_VERSION bump.
    #[test]
    fn production_code_has_no_libm_transcendentals() {
        const FORBIDDEN: [&str; 20] = [
            ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
            ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(",
            ".log", ".cbrt(", ".hypot(",
        ];
        for (name, src) in [
            ("formation.rs", include_str!("formation.rs")),
            ("formation_math.rs", include_str!("formation_math.rs")),
            ("formation_digest.rs", include_str!("formation_digest.rs")),
        ] {
            let prod = match src.split_once("#[cfg(test)]\nmod tests {") {
                Some((prod, _tests)) => prod,
                None => src, // a file without a test module is all production
            };
            for (lineno, line) in prod.lines().enumerate() {
                let code = line.split("//").next().unwrap_or("");
                for tok in FORBIDDEN {
                    assert!(
                        !code.contains(tok),
                        "libm-variant `{tok}` in production code at {name}:{} — \
                         formation must stay IEEE-primitive-only (WI 945)",
                        lineno + 1
                    );
                }
            }
        }
    }
}
