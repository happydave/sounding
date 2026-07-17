//! Planetary formation core (WI 945, universe-gen slice 3): a pure, headless,
//! deterministic-f64 clean-room Dole/Accrete accretion engine plus the
//! post-process pass, mapping a resolved [`StarDefinition`] + `u64` system
//! seed to an ordered list of proto-planets.
//!
//! **Units:** the formation domain works and emits in astronomical units —
//! AU for distances, nominal solar masses for the star and disc, Earth
//! masses/radii for planets. SI conversion (AU→m, M⊕→kg/μ) is the WI 946
//! emitter's concern, exactly as `placed.rs` owns L☉→W (plan §A).
//!
//! **Determinism (design I1, review C2):** every operation on the digested
//! path is an IEEE-754 primitive — `+ − × ÷`, `sqrt`, comparisons, integer
//! ops, literals. Fractional dyadic powers are nested-sqrt chains; the four
//! transcendental capabilities (`det_exp`, `det_cbrt`, `pow_u`, `det_tanh`)
//! and the Rayleigh quantile live in [`crate::formation_math`], all
//! fixed-sequence.
//! Randomness flows exclusively from `child_seed(system_seed, tag)` streams
//! (single-purpose, first-draw — the shipped pin semantics); the tag family
//! (`formation/disc/scatter`, `formation/nucleus/<i>/a|e`,
//! `formation/post/ecc/<j>`, `formation/post/migrate-select|dist/<j>`) is an
//! output contract pinned by literal-canary tests. Changing any tag, cap,
//! constant, or the pipeline order is a deliberate
//! `FORMATION_OUTPUT_VERSION` break (`crate::formation_digest`).
//!
//! **Termination (plan I-D, provable):** every path decrements a bounded
//! counter or is constant-bounded — (1) injections are capped by
//! [`N_MAX_NUCLEI`] and stop early at the dust floor; (2) each sweep is a
//! fixed-point iteration capped at [`SWEEP_CAP`] (a cap hit accepts the
//! current mass and increments a diagnostic — never an error, never
//! nondeterminism); (3) each accretion or Hill merge strictly reduces the
//! body count, so both merge loops are bounded by the current count; (4) the
//! eccentricity crossing clamp is a single ordered pass that only reduces
//! `e`; (5) dust only ever leaves the disc (sweeps remove, nothing adds), so
//! the dust floor is approached monotonically. No `(StarDefinition, seed)`
//! can fail to terminate.
//!
//! **Scope exclusions (plan I-E):** no tidal/gravitational heating — that is
//! deliberately deferred to WI 942 per design review C3 (the recipes
//! partition has no independent internal-heat field yet); no recipe/content
//! emission, no `BodyAsset`, no emitter rules (WI 946); no binaries or
//! companion planets, no galaxy; no placed-view or `Orbit`/`Universe`
//! coupling — formation emits scalars, never orbits.
//!
//! Algorithm provenance (plan I-F): clean-room from the Dole/Fogg algorithm
//! descriptions in the research record; `LeonidGrr/accrete` is a behavioral
//! oracle only (the §I envelope); unlicensed ports were not consulted.

use crate::bodygen::{child_seed, Rng};
use crate::content::StarDefinition;
use crate::formation_math::{det_cbrt, det_exp, det_tanh, pow_u, rayleigh_ecc};

// ---------------------------------------------------------------------------
// Output-contract constants (plan §B/§C defaults + calibration, bounded by
// the §I behavioral envelope; every value here is part of the digested
// output contract — changing one is a FORMATION_OUTPUT_VERSION break).
// ---------------------------------------------------------------------------

/// Hard cap on injected nuclei per system (plan §B.2, order 10³).
pub const N_MAX_NUCLEI: u32 = 1000;
/// Sweep fixed-point iteration cap (plan §B.4, order 10²).
const SWEEP_CAP: u32 = 100;
/// Sweep fixed-point relative-change convergence criterion (Dole's 10⁻⁴).
const SWEEP_TOL: f64 = 1e-4;
/// Dust-profile steepness `α` in `ρ = A_eff·exp(−α·r_n^(1/3))`. Calibrated
/// (plan freedom): flatter than Dole's 5 so outer feeding zones hold enough
/// mass for emergent giants while inner zones stay below the gas-capture
/// gate (§I envelope + invariant G7 — see code.md).
const DUST_ALPHA: f64 = 1.0;
/// Dust-profile base coefficient `A` (M☉ per AU of the linear dust density).
/// Calibrated against the §I envelope (see code.md).
const DUST_COEFF: f64 = 1.0e-5;
/// Disc dust-budget mass-scaling exponent `k` (WI 949, uncapped by
/// WI 953b, extent-renormalized by WI 964): the dust coefficient is
/// composed as `A_eff = A·10^[Fe/H]·M★^k·10^(D·t(u))` — see
/// [`disc_mass_factor`] for the bare relation and [`disc_scatter_factor`]
/// for the per-system scatter term. `k = 1.5` is the midpoint of the
/// observational disc-mass scaling `M_disc ∝ M★^1.3–1.9` (the Class-II
/// survey lineage). **WI 964 (plan L1): `A_eff` now buys total solids
/// directly** — the disc's linear density divides by `√L`
/// ([`Disc::new`]), cancelling the `√L` extent factor, so total
/// *primordial* disc solids are ∝ `M★^1.5` with **no luminosity leak**
/// (the shipped pre-964 law's total scaled as `A_eff·√L ∝ M★^1.5·√L` —
/// ×17.7 extra suppression at the m_dwarf fixture, ×3.75 at k, ×1.25 boost
/// at f, ×2.35 at a_star — the measured class-trend inverter, WI 964
/// diagnosis). The full total adds the drift component (∝ `A_d(M★)`, an
/// additive dust-only term — [`drift_amplitude`]); gas tracks the
/// primordial component only. The WI 949 `min(·, 1)` sol cap stays retired
/// (WI 953b). Authored constant — deliberately NOT exposed as a
/// recipe/editor knob.
pub const DISC_MASS_EXPONENT: f64 = 1.5;
/// Disc-mass scatter half-width `D`, dex (WI 953b, recalibrated by WI 964
/// plan L4 — loud and deliberate): the per-system dust budget carries a
/// factor `10^(D·t(u))` with `t ∈ [−1, 1]` — see [`disc_scatter_factor`].
/// Physical motivation: measured Class-II protoplanetary disc masses at
/// fixed stellar mass scatter by ~0.5–0.9 dex (the ALMA Class-II disc
/// surveys behind the `M_disc ∝ M★^1.3–1.9` relation — Lupus: Ansdell
/// et al. 2016, ApJ 828, 46; Chamaeleon I: Pascucci et al. 2016, ApJ 831,
/// 125; recalled-literature citation, not a ratified discover.md
/// benchmark).
///
/// **WI 964 renegotiation, 0.8 → 0.5 dex:** under the scale-invariant
/// WI 964 law pair (extent-renormalized budget + luminosity-free
/// `M_crit`), the ±0.8 dex smear was **measured broken** — it flattened
/// the k-host metallicity response out of band (window β 0.66 vs the
/// discover §2 contract band [1.2, 3.0]) and re-opened G7 inner-giant
/// violations; 0.5 dex restores β 1.90 (fine grid), hardens G7 to zero
/// over all 3 072 corpus systems, and zeroes the m_dwarf empty tail
/// (WI 964 planning probes, X4). Citation posture, honestly: **0.5 sits at
/// the low envelope edge of the same cited 0.5–0.9 dex observed
/// dispersion** — a further reduction would exit the citation. This is the
/// renegotiation channel the WI 953 stop-and-consult note prescribed
/// (re-plan + review — WI 964 plan Major Decision 4, owner-flagged).
/// **Domain guard: D ≤ 0.86** keeps the dex map's `det_exp` argument
/// `|D·ln 10| ≤ 1.98 < 2` inside its `[−20, +2]` accuracy domain
/// (|0.5·ln 10| ≈ 1.15). Changing D (or B/W/κ/x_c — the jointly measured
/// WI 964 calibration quintuple) is a stop-and-consult re-plan.
const DISC_SCATTER_DEX: f64 = 0.5;
/// Disc-mass scatter shape `c` (WI 953b, plan L3): `t = tanh(c·(2u−1)) /
/// tanh(c)` — a smooth, odd, bounded map of the unit draw onto [−1, 1]
/// with the saturating tanh form approaching the ±D bound smoothly (the
/// retired cap's job done by a functional form, not a clamp). `c = 2.0`
/// measured jointly with D and the threshold (see [`DISC_SCATTER_DEX`]);
/// the `det_tanh` argument `c·(2u−1) ∈ [−2, 2]` sits inside its [−10, 10]
/// domain.
const DISC_SCATTER_SHAPE: f64 = 2.0;
/// Disc extent, luminosity-normalized: `[0.3, 50]·√L` AU (Dole defaults).
const DISC_INNER: f64 = 0.3;
/// Outer disc edge multiplier (AU per √L☉).
const DISC_OUTER: f64 = 50.0;
/// Injection stops early when remaining dust falls below this fraction of
/// the initial dust mass (plan §B.2 `ε_dust`).
const EPS_DUST_FRACTION: f64 = 1e-4;
/// Dole's dust/gas ratio `K`: each cell carries `K×` its dust in gas,
/// available only to supercritical sweepers (plan §B.5).
const GAS_DUST_RATIO: f64 = 50.0;
/// Dole's critical-mass coefficient `B` (M☉): `M_crit = B·q_n^(−¾)`
/// (WI 947, made luminosity-free by WI 964 plan L2). Physical motivation:
/// the critical core mass for runaway gas capture is a property of the
/// core–envelope structure, not of stellar luminosity (Mizuno 1980;
/// Pollack et al. 1996 core-accretion lineage — recalled literature, not a
/// discover.md benchmark; canonical ~10–20 M⊕, and `B` at `q_n = 1` gives
/// 5.52e-5 M☉ ≈ 18.4 M⊕). The WI 947 `·√L` factor is retired: it existed
/// to track the pre-964 disc normalization (zone masses ∝ √L at fixed
/// normalized radius); the WI 964 extent renorm ([`Disc::new`]) removes
/// that √L from the budget, and dropping it here restores **exact scale
/// invariance of the accretion problem in the normalized frame** — giant
/// occurrence becomes a function of `A_eff ∝ M★^1.5·10^[Fe/H]` alone
/// (measured to land every giant class band, WI 964 probes C1/X4), and G7
/// inherits sol's zero-violation structure up to second-order raw-frame
/// terms (migration anchor, discard floor, Hill mass ratios — re-measured,
/// never assumed).
///
/// **WI 964 recalibration (plan L4, loud):** 4.8e-5 → **5.52e-5** (×1.15).
/// The renorm alone spends the bright-arm inner-capture margin — measured
/// renorm-only (B ×1): **5 a_star G7 inner-giant violations**; ×1.15 at
/// the chosen X4 joint calibration (B 5.52e-5, D 0.5 dex, W 1.05, κ 3.0,
/// x_c 1.4) measured **zero** across all 3 072 corpus systems while
/// landing sol window 8.2 % (G 8–12), sol CLS 10.7/100 ([10, 22]), and
/// every other giant class band. The quintuple was calibrated **jointly**:
/// any recalibration of B, W, κ, x_c, or D is a stop-and-consult re-plan —
/// G7 and every band were measured at exactly this point.
const CRITICAL_MASS_B: f64 = 5.52e-5;
/// Pebble-drift amplitude coefficient (WI 964, plan L3): the drift-
/// delivered inner-disc solids amplitude is `A_d(M★) = DRIFT_AMP_COEFF ·
/// exp(−DRIFT_MASS_RATE·M★)` — the authored decomposition `W·e^κ` with
/// `W = 1.05`, `κ = 3.0` (`1.05·e³ = 21.089813769347052`, the literal
/// below), i.e. `A_d = W·exp(κ·(1 − M★))`. Physical motivation: radial
/// pebble drift delivers the outer disc's solids to the inner disc
/// before/as the gas disperses; observed close-in planet mass around
/// low-mass stars exceeds their measured Class-II dust reservoirs, and
/// drift efficiency rises steeply toward low stellar mass (Manara et al.
/// 2018 "missing mass"; Mulders et al. 2021 drift resolution — recalled
/// literature, not a discover.md benchmark). The exponential-in-M★ form is
/// the **authored calibration form**, not derived physics: the WI 964
/// probe arc measured every alternative family G7-hostile somewhere
/// (power-law `M^(−γ)`: γ 1.5 left 3 a_star inner-giant violations, γ 2.5
/// moved them to m_dwarf (81), tanh-saturated γ 3 to k_dwarf (5)); the
/// exponential at κ = 3 is the smooth minimal form satisfying all six
/// fixtures' small-planet bands with G7 measured zero. Per-fixture
/// amplitudes: sol 1.05, m_dwarf@42 13.4, k_dwarf@42 4.5, g_dwarf@42 1.7,
/// f_star@42 0.74, a_star@42 0.21. Part of the jointly measured X4
/// quintuple (see [`CRITICAL_MASS_B`]) — stop-and-consult to change.
const DRIFT_AMP_COEFF: f64 = 21.089_813_769_347_052;
/// Pebble-drift amplitude mass rate `κ`, per M☉ (WI 964, plan L3 — see
/// [`DRIFT_AMP_COEFF`]). Domain guard: the `det_exp` argument `−3·M★`
/// leaves the `[−20, +2]` accuracy domain only for M★ > 6.67 M☉ (far
/// beyond the shipped archetypes, a_star ≈ 1.53 M☉), where the amplitude
/// is ≤ `21.09·e^(−20)` ≈ 4.4e-8 — negligible vs sol's 1.05; the argument
/// is floored at −20 in [`drift_amplitude`] (a spelling-accuracy guard in
/// the `rayleigh_ecc` quantile-guard precedent, not a behavioral cap).
const DRIFT_MASS_RATE: f64 = 3.0;
/// Pebble-drift radial cutoff `x_c` in luminosity-normalized units
/// (WI 964, plan L3): the drift component's linear density is
/// `(A_eff/√L)·A_d·(1/x)·exp(−x/x_c)` — the un-cutoff `1/x` profile hit
/// every small-planet band but flooded the capture zone (giant windows
/// +50–100 %, WI 964 probes C2/C3); the exponential cutoff at `x_c = 1.4`
/// confines the enrichment to the inner disc. Domain guard: the `det_exp`
/// argument `−x/x_c ∈ [−35.7, −0.21]` over the disc extent `x ∈ (0.3, 50)`
/// is floored at −20 in [`Disc::new`] (drift beyond x = 28 is ≤ 2e-9 of
/// amplitude — same spelling-accuracy posture as [`DRIFT_MASS_RATE`]).
/// Part of the jointly measured X4 quintuple — stop-and-consult to change.
const DRIFT_CUTOFF_X: f64 = 1.4;
/// Snow line at solar luminosity, AU: `a_snow = 2.7·√L` (plan §B.8).
const SNOW_LINE_AU: f64 = 2.7;
/// Migration selection probability per gas giant (plan §C.1).
const P_MIGRATE: f64 = 0.08;
/// Migration destination inner anchor, AU: `a′ = 0.03·(a/0.03)^u`.
const MIGRATE_INNER_AU: f64 = 0.03;
/// Mutual-Hill stability threshold `K` (plan §C.4 — the minimal-intervention
/// low end of the defensible 8–30 band; spacing stays emergent).
const HILL_SEPARATION_K: f64 = 8.0;
/// Tidal-locking calibration: `a_lock = K_LOCK·(M★²·age)^(1/6)` AU (M☉,
/// Gyr). 0.08 puts a solar-mass 4.5 Gyr lock radius at ≈ 0.103 AU — inside
/// Mercury (0.39, unlocked anchor), outside 0.05 (locked anchor). Plan §C.2.
const K_LOCK: f64 = 0.08;
/// Cosmic-shoreline calibration: stripped iff `S > k_shore·v_rel⁴` (S in
/// solar constants, v_rel² = (m/m⊕)/(R/R⊕)). 20 retains Earth (1 ≤ 20) and
/// strips the Moon (1 > 20·0.00203) with wide margins. Plan §C.5.
const K_SHORE: f64 = 20.0;
/// Injected nucleus seed mass, M☉ (Dole's 10⁻¹⁵).
const NUCLEUS_SEED_MASS: f64 = 1e-15;
/// "Accretes nothing" made numerical (plan §B.2): a nucleus whose converged
/// reach holds less dust than this (M☉ — ≈ 0.003 M⊕) is discarded without
/// sweeping. Also the knob that makes the zero-planet outcome reachable for
/// starved discs (Edge Cases).
const NUCLEUS_DISCARD_FLOOR: f64 = 1e-8;
/// Dust-disc cells (2¹³, log-spaced — the cell ratio is 13 nested sqrts).
/// Cell-quantized bookkeeping makes dust conservation exact by construction:
/// initial mass = Σ cells, every sweep zeroes whole cells.
const N_CELLS: usize = 8192;
/// ln 10 (the exact IEEE std constant): the metallicity dex map
/// `10^[Fe/H] = exp([Fe/H]·ln 10)`.
const LN_10: f64 = std::f64::consts::LN_10;
/// Earth masses per nominal solar mass (IAU nominal GM ratio, rounded to the
/// integer — a formation-domain contract literal, not an SI conversion).
pub const M_SUN_IN_EARTH_MASSES: f64 = 332_946.0;
/// Chen–Kipping Terran/Neptunian breakpoint, M⊕ (plan §D).
const TERRAN_MAX_ME: f64 = 2.0;
/// Neptunian/Jovian breakpoint, M⊕. Plan §D authors 130, but continuity from
/// the 2 M⊕ anchor at slope 19/32 puts R(130) ≈ 14.3 R⊕ — violating the
/// plan's own Jupiter scenario ([10, 13] R⊕) and "near 11". Resolved at 90
/// M⊕ (C_J ≈ 11.6 R⊕), inside the scenario window; see code.md.
const JOVIAN_MIN_ME: f64 = 90.0;
/// Metallicity input-domain guard, dex (plan Edge Cases, review C-2): keeps
/// the dex map's exp argument within the §E accuracy domain.
const METALLICITY_MIN: f64 = -2.0;
/// Upper metallicity bound, dex.
const METALLICITY_MAX: f64 = 0.6;

// ---------------------------------------------------------------------------
// Output contract types
// ---------------------------------------------------------------------------

/// Composition class (plan §B.5/§B.8 as amended by WI 953a): gas-giant is
/// judged from the body's **final mass** at the Jovian mass–radius
/// breakpoint (`is_giant_final_mass` — honest classification, WI 952 audit
/// site 7); non-giants are judged at formation (or merged) location — rocky
/// inside the snow line, icy at/beyond it. Giant permanence under merges and
/// migration is a theorem of mass monotonicity, not a stored rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompositionClass {
    /// Non-giant formed inside the snow line.
    Rocky,
    /// Non-giant formed at/beyond the snow line.
    Icy,
    /// Final mass at/above the Jovian breakpoint (`JOVIAN_MIN_ME`, 90 M⊕).
    GasGiant,
}

impl CompositionClass {
    /// Stable small-integer code for the canonical digest layout.
    pub(crate) fn digest_code(self) -> u64 {
        match self {
            CompositionClass::Rocky => 0,
            CompositionClass::Icy => 1,
            CompositionClass::GasGiant => 2,
        }
    }
}

/// One formed proto-planet (plan §A). Ordered by semi-major axis strictly
/// ascending in [`FormationOutput::planets`].
#[derive(Debug, Clone, PartialEq)]
pub struct ProtoPlanet {
    /// Semi-major axis, AU (final — post-migration).
    pub semi_major_axis: f64,
    /// Eccentricity (post re-sample + crossing clamp), in `[0, 0.3]`.
    pub eccentricity: f64,
    /// Mass, Earth masses.
    pub mass: f64,
    /// Radius, Earth radii (mass–radius relation §D, recomputed on merges).
    pub radius: f64,
    /// Composition class (final-mass giant judgment; non-giants by
    /// formation location — see [`CompositionClass`]).
    pub class: CompositionClass,
    /// Tidally locked to the star (plan §C.2, final orbit).
    pub tidally_locked: bool,
    /// Atmosphere stripped by the cosmic-shoreline rule (plan §C.5).
    pub atmosphere_stripped: bool,
    /// Migrated inward by the §C.1 hand-wave (gas giants only).
    pub migrated: bool,
}

/// Deterministic disc bookkeeping diagnostics (plan §A) — digested output.
#[derive(Debug, Clone, PartialEq)]
pub struct FormationDiagnostics {
    /// Initial disc dust mass, M☉ (Σ over the cell quadrature).
    pub initial_dust_mass: f64,
    /// Remaining (unswept) dust at termination, M☉.
    pub remaining_dust_mass: f64,
    /// Nuclei injection draws performed (committed + discarded), ≤ N_MAX.
    pub nuclei_injected: u32,
    /// Accretion-phase reach-overlap merges (§B.6).
    pub accretion_merges: u32,
    /// Mutual-Hill stability-filter merges (§C.4).
    pub hill_merges: u32,
    /// Sweeps that ended on the iteration cap rather than convergence.
    pub sweep_cap_hits: u32,
}

/// The formation function's output: a-sorted proto-planets + diagnostics.
#[derive(Debug, Clone, PartialEq)]
pub struct FormationOutput {
    /// Proto-planets sorted by semi-major axis strictly ascending.
    pub planets: Vec<ProtoPlanet>,
    /// Disc bookkeeping.
    pub diagnostics: FormationDiagnostics,
}

/// Typed refusal for out-of-domain star inputs (plan Edge Cases — the
/// `PlacedError` posture; never a panic).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormationError {
    /// The named `StarDefinition` field is non-finite or outside the
    /// formation input domain (positive mass/luminosity/radius, age ≥ 0,
    /// metallicity within `[−2.0, +0.6]` dex).
    InvalidStarField {
        /// The offending field's name.
        field: &'static str,
    },
}

impl std::fmt::Display for FormationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FormationError::InvalidStarField { field } => {
                write!(f, "star `{field}` is outside the formation input domain")
            }
        }
    }
}

impl std::error::Error for FormationError {}

// ---------------------------------------------------------------------------
// Stream draws (single-purpose, first-draw; tags are the §B.3 contract)
// ---------------------------------------------------------------------------

/// The system's disc-mass scatter unit draw (WI 953b): first draw of
/// `formation/disc/scatter`, opened unconditionally for every system before
/// the disc is built — feeds [`disc_scatter_factor`].
pub(crate) fn disc_scatter_draw(system_seed: u64) -> f64 {
    Rng::new(child_seed(system_seed, "formation/disc/scatter")).next_unit()
}

/// Injection `i`'s semi-major axis: first draw of `formation/nucleus/<i>/a`,
/// uniform in `[lo, hi)`.
pub(crate) fn nucleus_a_draw(system_seed: u64, i: u32, lo: f64, hi: f64) -> f64 {
    Rng::new(child_seed(system_seed, &format!("formation/nucleus/{i}/a"))).range(lo, hi)
}

/// Injection `i`'s eccentricity unit draw: first draw of
/// `formation/nucleus/<i>/e` (fed through [`dole_ecc`]).
pub(crate) fn nucleus_e_draw(system_seed: u64, i: u32) -> f64 {
    Rng::new(child_seed(system_seed, &format!("formation/nucleus/{i}/e"))).next_unit()
}

/// Planet `j`'s eccentricity re-sample unit draw: first draw of
/// `formation/post/ecc/<j>` (`j` = ordinal in the post-migration a-sorted
/// list).
pub(crate) fn post_ecc_draw(system_seed: u64, j: usize) -> f64 {
    Rng::new(child_seed(system_seed, &format!("formation/post/ecc/{j}"))).next_unit()
}

/// Gas giant `j`'s migration selection draw: first draw of
/// `formation/post/migrate-select/<j>` (`j` = ordinal in the pre-migration
/// a-sorted list; non-giants never open this stream).
pub(crate) fn migrate_select_draw(system_seed: u64, j: usize) -> f64 {
    Rng::new(child_seed(
        system_seed,
        &format!("formation/post/migrate-select/{j}"),
    ))
    .next_unit()
}

/// Migrating giant `j`'s destination draw: first draw of
/// `formation/post/migrate-dist/<j>`.
pub(crate) fn migrate_dist_draw(system_seed: u64, j: usize) -> f64 {
    Rng::new(child_seed(
        system_seed,
        &format!("formation/post/migrate-dist/{j}"),
    ))
    .next_unit()
}

// ---------------------------------------------------------------------------
// Deterministic law spellings (fixed dyadic exponents as sqrt chains)
// ---------------------------------------------------------------------------

/// Dole's skewed injection-eccentricity law, dyadic-rationalized (plan
/// §B.2): `e = 1 − (1−u)^(5/64)`, with `x^(5/64) = x^(1/16)·x^(1/64)` — six
/// nested sqrts + one multiply. `e ∈ [0, 1)` by construction; it feeds the
/// accretion dynamics only (the observable e is §C.3's re-sample).
pub(crate) fn dole_ecc(u: f64) -> f64 {
    let x = 1.0 - u; // (0, 1]
    let x16 = x.sqrt().sqrt().sqrt().sqrt(); // x^(1/16)
    let x64 = x16.sqrt().sqrt(); // x^(1/64)
    1.0 - x16 * x64
}

/// Dole's critical mass, luminosity-free (945 §B.5 as amended by WI 947,
/// re-amended by WI 964 plan L2): `M_crit = B·q_n^(−¾)` with `q_n` the
/// luminosity-normalized perihelion; `q^¾ = √q·√√q`. The WI 947 `·√L`
/// factor is retired (rationale + the scale-invariance measurement at
/// [`CRITICAL_MASS_B`]): the WI 964 extent-renormalized disc holds the
/// same solids at fixed normalized radius regardless of L, so a
/// luminosity-free threshold makes the accretion problem exactly
/// scale-invariant in the normalized frame — the capture boundary still
/// tracks the `2.7·√L` snow line for every in-domain luminosity. Dole's
/// radial `q_n^(−¾)` survives unchanged. At `√L = 1` (sol, L exactly 1)
/// the spelling equals the classic `B·q^(−¾)` bit-exactly (division by
/// 1.0 is exact).
pub(crate) fn critical_mass(a: f64, e: f64, sqrt_l: f64) -> f64 {
    let q_n = a * (1.0 - e) / sqrt_l;
    CRITICAL_MASS_B / (q_n.sqrt() * q_n.sqrt().sqrt())
}

/// The pebble-drift amplitude `A_d(M★)` (WI 964, plan L3): `A_d =
/// DRIFT_AMP_COEFF·exp(−DRIFT_MASS_RATE·M★)` — the authored `W·e^κ·e^(−κM★)`
/// spelling (constants + physical motivation + the recalled-literature
/// labels at [`DRIFT_AMP_COEFF`]). Monotone decreasing in stellar mass:
/// drift efficiency rises steeply toward low-mass stars. The `det_exp`
/// argument is floored at −20 (the [`DRIFT_MASS_RATE`] domain guard —
/// engaged only for M★ > 6.67 M☉ where the amplitude ≤ ~4.4e-8 is
/// negligible; no discontinuity, a spelling-accuracy guard only).
pub(crate) fn drift_amplitude(star_mass: f64) -> f64 {
    DRIFT_AMP_COEFF * det_exp((-DRIFT_MASS_RATE * star_mass).max(-20.0))
}

/// The stellar-mass disc dust-budget factor (WI 949, uncapped by WI 953b):
/// the **bare observational relation** `f(M★) = M★^k` with `k =`
/// [`DISC_MASS_EXPONENT`] `= 1.5`, spelled as the IEEE-primitive chain
/// `M·√M` — one hardware sqrt, one multiply; no libm.
///
/// **The law:** protoplanetary disc mass scales with stellar mass
/// (observationally `M_disc ∝ M★^1.3–1.9` — the Class-II survey lineage,
/// see [`DISC_SCATTER_DEX`]), while the engine's dust coefficient `A` was
/// L/M-independent — this factor makes the class giant-frequency gradient
/// emergent. **WI 964 (plan L1): the disc is extent-renormalized** — its
/// density carries a `/√L` ([`Disc::new`]) cancelling the `√L` extent
/// factor, so this factor now sets total *primordial* disc solids
/// **directly**: total ∝ `M★^1.5` with no luminosity leak (pre-964 the
/// total was ∝ `M★^1.5·√L`, the measured class-trend inverter — ×17.7
/// extra suppression at m_dwarf@42, ×3.75 at k, ×2.35 boost at a_star;
/// WI 964 diagnosis). The drift component adds its own `A_d(M★)`-scaled
/// dust on top ([`drift_amplitude`] — the full total is
/// ∝ `M★^1.5·(1 + A_d·k_drift)`). **The WI 949 sol cap `min(·, 1)` stays
/// retired (WI 953b):** the bright arm's G7 margin is carried by the
/// capture threshold ([`CRITICAL_MASS_B`]) plus the bounded per-system
/// scatter envelope ([`disc_scatter_factor`]), measured zero-violation
/// over the full corpus at the shipped calibration. Above 1 M☉ the
/// disc-mass relation keeps rising as observed (f_star@42 factor ≈ 1.18,
/// a_star@42 ≈ 1.898).
///
/// **Identities (bit-exact):** `√1 = 1` and `1·1 = 1` are exact, so
/// `f(1) = 1.0` exactly; dyadic masses stay exact (`f(0.25) = 0.125`
/// bit-exact — a power-of-two scale commutes with IEEE rounding).
pub(crate) fn disc_mass_factor(star_mass: f64) -> f64 {
    star_mass * star_mass.sqrt()
}

/// The per-system disc dust-budget scatter factor (WI 953b, plan L3 — the
/// smoothness carrier): `10^(D·t(u))` with `t = tanh(c·(2u−1)) / tanh(c)`,
/// `u` the system's [`disc_scatter_draw`], `D =` [`DISC_SCATTER_DEX`],
/// `c =` [`DISC_SCATTER_SHAPE`].
///
/// Identical stars grow different discs — the observed Class-II disc-mass
/// dispersion at fixed stellar mass (~0.5–0.9 dex; citations at
/// [`DISC_SCATTER_DEX`]) — and observed giant occurrence is the tail
/// statistic of that dispersion. This is the inherent mechanism that makes
/// occurrence smooth in *every* input (metallicity, stellar mass) without a
/// piecewise device: the WI 952 facet-2 metallicity cliff becomes a
/// convolution ramp spanning the benchmark's validity window. The
/// **bounded** support (±D dex exactly, approached smoothly by the
/// saturating tanh) is the authored envelope that keeps the bright-arm
/// budget deterministically inside the G7-clean region — the retired cap's
/// job ([`disc_mass_factor`]), done by a functional form.
///
/// IEEE spelling: `det_tanh` (spelled from `det_exp` on the non-positive
/// half-domain, argument `c·(2u−1) ∈ [−2, 2]`), one divide (`tanh(c·1)/
/// tanh(c) = 1` exactly at `u = 1`, so the ±D bound is hit exactly at the
/// draw extremes), and the dex-to-linear map `det_exp(D·t·ln 10)` with
/// argument `|D·t·ln 10| ≤ 1.842 ⊂ [−20, +2]` (domain guard D ≤ 0.86,
/// documented at the constant).
pub(crate) fn disc_scatter_factor(u: f64) -> f64 {
    let t = det_tanh(DISC_SCATTER_SHAPE * (2.0 * u - 1.0)) / det_tanh(DISC_SCATTER_SHAPE);
    det_exp(DISC_SCATTER_DEX * t * LN_10)
}

/// Gravitational reach of an accreting nucleus (plan §B.4): reduced mass
/// `μ_r = m/(1+m)` (star = 1 in solar masses), reach
/// `[a(1−e)(1−μ_r^¼), a(1+e)(1+μ_r^¼)]`, fourth root as nested sqrt.
fn reach(a: f64, e: f64, mass: f64) -> (f64, f64) {
    let mu = mass / (1.0 + mass);
    let mu4 = mu.sqrt().sqrt();
    (a * (1.0 - e) * (1.0 - mu4), a * (1.0 + e) * (1.0 + mu4))
}

/// `x^(9/32)` (= 1/4 + 1/32) as a sqrt chain — the Terran mass–radius slope
/// (within 0.01 of Chen–Kipping's 0.28).
fn pow_9_32(x: f64) -> f64 {
    let r4 = x.sqrt().sqrt(); // x^(1/4)
    let r32 = r4.sqrt().sqrt().sqrt(); // x^(1/32)
    r4 * r32
}

/// `x^(19/32)` (= 1/2 + 1/16 + 1/32) as a sqrt chain — the Neptunian slope
/// (within 0.01 of Chen–Kipping's 0.59).
fn pow_19_32(x: f64) -> f64 {
    let r2 = x.sqrt(); // x^(1/2)
    let r16 = r2.sqrt().sqrt().sqrt(); // x^(1/16)
    let r32 = r16.sqrt(); // x^(1/32)
    r2 * r16 * r32
}

/// Chen–Kipping-style piecewise mass–radius (plan §D), Earth units.
/// Continuity by construction: the Terran coefficient anchors
/// `R(1 m⊕) = 1 R⊕`; each outer branch's coefficient is derived from the
/// adjacent breakpoint value (the `ml_low`/`ml_high` precedent). Jovian
/// branch is the flat degenerate slope-0 constant.
pub(crate) fn mass_radius(mass_earth: f64) -> f64 {
    if mass_earth < TERRAN_MAX_ME {
        pow_9_32(mass_earth)
    } else {
        // Neptunian coefficient from the Terran breakpoint value.
        let c_n = pow_9_32(TERRAN_MAX_ME) / pow_19_32(TERRAN_MAX_ME);
        if mass_earth < JOVIAN_MIN_ME {
            c_n * pow_19_32(mass_earth)
        } else {
            // Jovian constant from the Neptunian breakpoint value.
            c_n * pow_19_32(JOVIAN_MIN_ME)
        }
    }
}

/// The honest classification judgment (WI 953a, plan L1): a body IS a gas
/// giant iff its **final mass** reaches the Jovian mass–radius breakpoint
/// ([`JOVIAN_MIN_ME`] = 90 M⊕ ≈ 0.28 M_Jup) — the same `≥` inequality that
/// selects the flat Jovian radius branch in [`mass_radius`], so the class
/// label and the radius branch agree at the same breakpoint by construction.
/// The supercritical capture latch (`sweep`) remains untouched as gas-capture
/// *dynamics* — it decides what mass a body reaches, no longer what the body
/// is *called* (WI 952 audit site 7: the latch label carried 30–100 %
/// "giants" below 90 M⊕ — sol 31 %, k_dwarf/m_dwarf 100 % — with zero
/// planets ≥ 0.3 M_Jup at k/m). Mass-judged giants are a measured strict
/// subset of latch giants (WI 953 planning probe P1: zero ≥ 90 M⊕ bodies
/// outside the latch set on every fixture), so this judgment only removes
/// lies, never invents giants; giant permanence is a theorem (mass only
/// grows under merges), not a rule.
pub(crate) fn is_giant_final_mass(mass_earth: f64) -> bool {
    mass_earth >= JOVIAN_MIN_ME
}

/// Tidal-locking radius (plan §C.2): `a_lock = K_LOCK·(M★²·age)^(1/6)`, the
/// sixth root as `cbrt(sqrt(·))`.
pub(crate) fn lock_radius(star_mass: f64, age_gyr: f64) -> f64 {
    K_LOCK * det_cbrt((star_mass * star_mass * age_gyr).sqrt())
}

/// Snow line, AU (plan §B.8): `a_snow = 2.7·√L`.
pub(crate) fn snow_line(sqrt_l: f64) -> f64 {
    SNOW_LINE_AU * sqrt_l
}

/// The cosmic-shoreline stripping rule for non-giants (plan §C.5), root-free:
/// stripped iff `S > k_shore·v_rel⁴`, with `S = L/a²` (solar constants) and
/// `v_rel² = (m/m⊕)/(R/R⊕)` the squared escape velocity relative to Earth's.
pub(crate) fn shoreline_stripped(
    luminosity: f64,
    a: f64,
    mass_earth: f64,
    radius_earth: f64,
) -> bool {
    let s = luminosity / (a * a);
    let v_rel_sq = mass_earth / radius_earth;
    s > K_SHORE * (v_rel_sq * v_rel_sq)
}

// ---------------------------------------------------------------------------
// Dust disc bookkeeping (cell-quantized bands — conservation by construction)
// ---------------------------------------------------------------------------

/// The dust/gas disc as `N_CELLS` log-spaced cells over
/// `[r_inner, r_outer]`. A "band" (the Dole representation) is a maximal run
/// of cells with the same availability; sweeping zeroes whole cells, so
/// `initial = Σ cells` and `Σ accreted + Σ remaining = initial` hold exactly
/// (the G3 conservation bound is by construction).
struct Disc {
    /// Cell midpoints, AU (ascending).
    mids: Vec<f64>,
    /// Current dust mass per cell, M☉.
    dust: Vec<f64>,
    /// Current gas mass per cell, M☉ (initially `K×` dust; supercritical
    /// sweepers consume it).
    gas: Vec<f64>,
    /// Σ dust at construction, M☉.
    initial_dust: f64,
}

impl Disc {
    /// Build the disc: log-spaced cells (ratio = 13 nested sqrts of
    /// `outer/inner`, since `N_CELLS = 2¹³`), each cell holding
    /// primordial + drift dust and gas tracking the primordial component
    /// only (WI 964, plan L1/L3):
    ///
    /// - **Primordial (L1, extent-renormalized):**
    ///   `ρ_p(x) = (A_eff/√L)·exp(−α·x^(1/3))`, `x = r/√L` — the `/√L`
    ///   cancels the `√L` disc-extent factor, so total primordial solids
    ///   are ∝ `A_eff ∝ M★^1.5·10^[Fe/H]` with no luminosity leak (the
    ///   pre-964 law's `A_eff·√L` total was the measured class-trend
    ///   inverter — WI 964 diagnosis).
    /// - **Drift (L3, dust-only inner enrichment):**
    ///   `ρ_d(x) = (A_eff/√L)·A_d·(1/x)·exp(−x/x_c)` with `A_d =`
    ///   [`drift_amplitude`]`(M★)` and `x_c =` [`DRIFT_CUTOFF_X`]; the
    ///   `det_exp` argument is floored at −20 (the documented
    ///   spelling-accuracy guard — drift beyond x = 28 is ≤ 2e-9 of
    ///   amplitude).
    /// - **Gas:** `K×` the **primordial** component only — drifted solids
    ///   never seed extra gas (plan I-4, the G7-safety load-bearing rule);
    ///   a drift-built core can still capture the primordial gas around it.
    ///
    /// `initial_dust` sums both components (conservation bookkeeping
    /// unchanged: initial = Σ cells exactly).
    fn new(inner: f64, outer: f64, a_eff: f64, sqrt_l: f64, drift_amp: f64) -> Disc {
        let mut ratio = outer / inner;
        for _ in 0..13 {
            ratio = ratio.sqrt();
        }
        let mut edges = Vec::with_capacity(N_CELLS + 1);
        let mut edge = inner;
        for _ in 0..N_CELLS {
            edges.push(edge);
            edge *= ratio;
        }
        edges.push(outer); // pin the outer edge exactly
        let mut mids = Vec::with_capacity(N_CELLS);
        let mut dust = Vec::with_capacity(N_CELLS);
        let mut gas = Vec::with_capacity(N_CELLS);
        let mut initial_dust = 0.0;
        // L1: the extent renorm — one divide, shared by both components.
        let a_norm = a_eff / sqrt_l;
        for i in 0..N_CELLS {
            let mid = 0.5 * (edges[i] + edges[i + 1]);
            let width = edges[i + 1] - edges[i];
            let x = mid / sqrt_l;
            let m_primordial = a_norm * det_exp(-DUST_ALPHA * det_cbrt(x)) * width;
            let m_drift =
                a_norm * drift_amp * (width / x) * det_exp((-x / DRIFT_CUTOFF_X).max(-20.0));
            let m = m_primordial + m_drift;
            mids.push(mid);
            dust.push(m);
            gas.push(GAS_DUST_RATIO * m_primordial);
            initial_dust += m;
        }
        Disc {
            mids,
            dust,
            gas,
            initial_dust,
        }
    }

    /// Cell index range whose midpoints lie in `[lo, hi]`.
    fn cell_range(&self, lo: f64, hi: f64) -> (usize, usize) {
        let start = self.mids.partition_point(|&m| m < lo);
        let end = self.mids.partition_point(|&m| m <= hi);
        (start, end)
    }

    /// Available (dust, gas) mass with cell midpoints in `[lo, hi]` — a pure
    /// query (the sweep fixed point evaluates this repeatedly).
    fn available(&self, lo: f64, hi: f64) -> (f64, f64) {
        let (start, end) = self.cell_range(lo, hi);
        let mut d = 0.0;
        let mut g = 0.0;
        for i in start..end {
            d += self.dust[i];
            g += self.gas[i];
        }
        (d, g)
    }

    /// Consume the reach `[lo, hi]`: zero (and return) the dust — and the
    /// gas too iff the sweeper is supercritical (plan §B.4: swept bands are
    /// dust-empty; gas-empty once the sweeper is supercritical).
    fn take(&mut self, lo: f64, hi: f64, with_gas: bool) -> (f64, f64) {
        let (start, end) = self.cell_range(lo, hi);
        let mut d = 0.0;
        let mut g = 0.0;
        for i in start..end {
            d += self.dust[i];
            self.dust[i] = 0.0;
            if with_gas {
                g += self.gas[i];
                self.gas[i] = 0.0;
            }
        }
        (d, g)
    }

    /// Σ remaining dust (left-to-right, fixed order — deterministic).
    fn remaining_dust(&self) -> f64 {
        let mut s = 0.0;
        for &d in &self.dust {
            s += d;
        }
        s
    }
}

// ---------------------------------------------------------------------------
// The accretion core
// ---------------------------------------------------------------------------

/// An accreting body during the core loop (internal).
#[derive(Debug, Clone, Copy)]
struct Nucleus {
    a: f64,
    e: f64,
    /// M☉ (seed + accreted dust + captured gas).
    mass: f64,
    supercritical: bool,
    reach_lo: f64,
    reach_hi: f64,
}

/// One capped fixed-point sweep (plan §B.4): grow `base` mass by the dust
/// (+ gas once supercritical, §B.5) available in the mass-dependent reach,
/// until relative change < `SWEEP_TOL` or `SWEEP_CAP` iterations. Pure
/// query — the caller commits via `Disc::take`. Returns
/// `(converged mass, supercritical)`.
fn sweep(
    disc: &Disc,
    a: f64,
    e: f64,
    base: f64,
    already_supercritical: bool,
    sqrt_l: f64,
    cap_hits: &mut u32,
) -> (f64, bool) {
    let m_crit = critical_mass(a, e, sqrt_l);
    let mut m = base;
    let mut sc = already_supercritical;
    let mut converged = false;
    for _ in 0..SWEEP_CAP {
        if m > m_crit {
            sc = true; // latched: supercritical is permanent (§B.5)
        }
        let (lo, hi) = reach(a, e, m);
        let (d, g) = disc.available(lo, hi);
        let m_new = base + d + if sc { g } else { 0.0 };
        let delta = (m_new - m).abs();
        m = m_new;
        if delta <= SWEEP_TOL * m {
            converged = true;
            break;
        }
    }
    if m > m_crit {
        sc = true;
    }
    if !converged {
        *cap_hits += 1;
    }
    (m, sc)
}

/// Input-domain guard (plan Edge Cases): non-finite or ≤ 0
/// mass/luminosity/radius, negative age, or metallicity outside
/// `[−2.0, +0.6]` dex ⇒ typed refusal naming the field.
fn validate(star: &StarDefinition) -> Result<(), FormationError> {
    let positive = |v: f64, field: &'static str| {
        if v.is_finite() && v > 0.0 {
            Ok(())
        } else {
            Err(FormationError::InvalidStarField { field })
        }
    };
    positive(star.mass, "mass")?;
    positive(star.luminosity, "luminosity")?;
    positive(star.radius, "radius")?;
    if !(star.age.is_finite() && star.age >= 0.0) {
        return Err(FormationError::InvalidStarField { field: "age" });
    }
    if !(star.metallicity.is_finite()
        && (METALLICITY_MIN..=METALLICITY_MAX).contains(&star.metallicity))
    {
        return Err(FormationError::InvalidStarField {
            field: "metallicity",
        });
    }
    Ok(())
}

/// THE formation function (plan §A): pure, allocation-local, no I/O — a
/// resolved star + system seed to an a-sorted proto-planet list, or a typed
/// refusal for out-of-domain inputs. Same inputs ⇒ bit-identical output on
/// every platform (I-A).
pub fn form_system(star: &StarDefinition, seed: u64) -> Result<FormationOutput, FormationError> {
    validate(star)?;
    let sqrt_l = star.luminosity.sqrt();
    // §B.1 (as amended by WI 949 + WI 953b + WI 964): metallicity scales
    // the dust coefficient (the dex-to-linear map through the deterministic
    // exp), stellar mass scales the disc budget through the bare `M★^1.5`
    // relation, and the system's scatter draw applies the bounded
    // per-system disc-mass dispersion — `A_eff = A·10^[Fe/H]·M★·√M★·
    // 10^(D·t(u))` (see `disc_mass_factor` / `disc_scatter_factor`).
    // WI 964 (plan L1): the disc divides its density by √L (`Disc::new`),
    // so `A_eff` buys the same total primordial solids at every luminosity
    // — total solids ∝ M★^1.5, no √L extent leak — plus the additive
    // dust-only drift enrichment scaled by `drift_amplitude(M★)`.
    let a_eff = DUST_COEFF
        * det_exp(star.metallicity * LN_10)
        * disc_mass_factor(star.mass)
        * disc_scatter_factor(disc_scatter_draw(seed));
    let r_inner = DISC_INNER * sqrt_l;
    let r_outer = DISC_OUTER * sqrt_l;
    let mut disc = Disc::new(r_inner, r_outer, a_eff, sqrt_l, drift_amplitude(star.mass));
    let initial_dust = disc.initial_dust;
    let eps_floor = EPS_DUST_FRACTION * initial_dust;

    let mut nuclei_injected = 0u32;
    let mut accretion_merges = 0u32;
    let mut sweep_cap_hits = 0u32;
    let mut remaining = initial_dust;
    let mut bodies: Vec<Nucleus> = Vec::new();

    // §B.2/§B.7: bounded injection loop.
    for i in 0..N_MAX_NUCLEI {
        if remaining < eps_floor {
            break; // dust exhausted
        }
        nuclei_injected += 1;
        let a = nucleus_a_draw(seed, i, r_inner, r_outer);
        let e = dole_ecc(nucleus_e_draw(seed, i));
        let (m, sc) = sweep(
            &disc,
            a,
            e,
            NUCLEUS_SEED_MASS,
            false,
            sqrt_l,
            &mut sweep_cap_hits,
        );
        let (lo, hi) = reach(a, e, m);
        let (avail_dust, _) = disc.available(lo, hi);
        if avail_dust < NUCLEUS_DISCARD_FLOOR {
            continue; // accretes nothing — discarded (§B.2), disc untouched
        }
        let (d, g) = disc.take(lo, hi, sc);
        remaining -= d;
        let mut body = Nucleus {
            a,
            e,
            mass: NUCLEUS_SEED_MASS + d + g,
            supercritical: sc,
            reach_lo: lo,
            reach_hi: hi,
        };
        // §B.6: merge while reaches overlap (each merge reduces the body
        // count by one — bounded), re-sweeping the merged body.
        loop {
            let overlap = bodies
                .iter()
                .position(|o| o.reach_hi >= body.reach_lo && o.reach_lo <= body.reach_hi);
            let Some(j) = overlap else { break };
            let other = bodies.remove(j);
            accretion_merges += 1;
            let total = body.mass + other.mass;
            let a_m = (body.a * body.mass + other.a * other.mass) / total;
            let e_m = (body.e * body.mass + other.e * other.mass) / total;
            let sc_m = body.supercritical || other.supercritical;
            let (m2, sc2) = sweep(&disc, a_m, e_m, total, sc_m, sqrt_l, &mut sweep_cap_hits);
            let (lo2, hi2) = reach(a_m, e_m, m2);
            let (d2, g2) = disc.take(lo2, hi2, sc2);
            remaining -= d2;
            body = Nucleus {
                a: a_m,
                e: e_m,
                mass: total + d2 + g2,
                supercritical: sc2,
                reach_lo: lo2,
                reach_hi: hi2,
            };
        }
        bodies.push(body);
    }

    // -----------------------------------------------------------------
    // Post-process pass (§C.0 pipeline order — part of the contract).
    // -----------------------------------------------------------------
    let a_snow = snow_line(sqrt_l);

    // (1) sort by a ascending (stable), assign classes — judged from the
    // body's FINAL mass at the Jovian breakpoint (WI 953a, `is_giant_final_
    // mass`); non-giants Rocky/Icy at formation location as before. The
    // supercritical latch stays inside the sweep as capture dynamics only.
    bodies.sort_by(|x, y| x.a.partial_cmp(&y.a).expect("finite semi-major axes"));
    let mut planets: Vec<Proto> = bodies
        .iter()
        .map(|b| Proto {
            a: b.a,
            e: b.e,
            mass_solar: b.mass,
            class: if is_giant_final_mass(b.mass * M_SUN_IN_EARTH_MASSES) {
                CompositionClass::GasGiant
            } else if b.a < a_snow {
                CompositionClass::Rocky
            } else {
                CompositionClass::Icy
            },
            migrated: false,
        })
        .collect();

    // (2) migration hand-wave (§C.1): each gas giant j (ordinal in this
    // a-sorted list) may migrate to a′ = 0.03·(a/0.03)^u — log-uniform in
    // [0.03 AU, a] up to the pow_u truncation. Non-giants never open the
    // migrate streams.
    for (j, p) in planets.iter_mut().enumerate() {
        if p.class == CompositionClass::GasGiant && migrate_select_draw(seed, j) < P_MIGRATE {
            let u = migrate_dist_draw(seed, j);
            p.a = MIGRATE_INNER_AU * pow_u(p.a / MIGRATE_INNER_AU, u);
            p.migrated = true;
        }
    }

    // (3) re-sort by a.
    planets.sort_by(|x, y| x.a.partial_cmp(&y.a).expect("finite semi-major axes"));

    // (4) eccentricity re-sample (§C.3) + neighbor-crossing clamp.
    for (j, p) in planets.iter_mut().enumerate() {
        p.e = rayleigh_ecc(post_ecc_draw(seed, j));
    }
    clamp_crossings(&mut planets);

    // (5) mutual-Hill stability filter (§C.4): merge adjacent pairs with
    // Δ < K until none violate; each merge reduces the count — bounded.
    let mut hill_merges = 0u32;
    loop {
        let mut merged_any = false;
        let mut i = 0;
        while i + 1 < planets.len() {
            let (m1, m2) = (planets[i].mass_solar, planets[i + 1].mass_solar);
            let (a1, a2) = (planets[i].a, planets[i + 1].a);
            let r_hill = det_cbrt((m1 + m2) / (3.0 * star.mass)) * 0.5 * (a1 + a2);
            if (a2 - a1) / r_hill < HILL_SEPARATION_K {
                let total = m1 + m2;
                let merged = Proto {
                    a: (a1 * m1 + a2 * m2) / total,
                    e: (planets[i].e * m1 + planets[i + 1].e * m2) / total,
                    mass_solar: total,
                    class: merge_class(&planets[i], &planets[i + 1], a_snow),
                    migrated: planets[i].migrated || planets[i + 1].migrated,
                };
                planets[i] = merged;
                planets.remove(i + 1);
                hill_merges += 1;
                merged_any = true;
                // a stays within [a1, a2]: global order is preserved; the
                // new neighbor pairs are re-checked from the top.
                break;
            }
            i += 1;
        }
        if !merged_any {
            break;
        }
    }
    // A Hill merge can raise a neighbor-facing eccentricity (mass-weighted
    // mean vs. the removed constituent) — re-run the e-only crossing clamp so
    // the final output provably satisfies §C.3 (a's untouched, so the Hill
    // separations just established are unaffected). See code.md.
    clamp_crossings(&mut planets);

    // (6)+(7) tidal locking + atmosphere stripping read final orbits/masses.
    let a_lock = lock_radius(star.mass, star.age);
    let out_planets: Vec<ProtoPlanet> = planets
        .iter()
        .map(|p| {
            let mass_earth = p.mass_solar * M_SUN_IN_EARTH_MASSES;
            let radius_earth = mass_radius(mass_earth);
            let locked = p.a <= a_lock;
            // §C.5 cosmic shoreline, root-free; gas giants are never
            // stripped (documented rule — a migrated low-mass giant can
            // genuinely exceed the shoreline, so this is a real gate).
            let stripped = if p.class == CompositionClass::GasGiant {
                false
            } else {
                shoreline_stripped(star.luminosity, p.a, mass_earth, radius_earth)
            };
            ProtoPlanet {
                semi_major_axis: p.a,
                eccentricity: p.e,
                mass: mass_earth,
                radius: radius_earth,
                class: p.class,
                tidally_locked: locked,
                atmosphere_stripped: stripped,
                migrated: p.migrated,
            }
        })
        .collect();

    let diagnostics = FormationDiagnostics {
        initial_dust_mass: initial_dust,
        remaining_dust_mass: disc.remaining_dust(),
        nuclei_injected,
        accretion_merges,
        hill_merges,
        sweep_cap_hits,
    };
    Ok(FormationOutput {
        planets: out_planets,
        diagnostics,
    })
}

/// Post-process working record (internal, solar-mass units).
#[derive(Debug, Clone, Copy)]
struct Proto {
    a: f64,
    e: f64,
    mass_solar: f64,
    class: CompositionClass,
    migrated: bool,
}

/// Merged composition class (§B.6/§C.4 as amended by WI 953a): the merged
/// body is re-judged the same way as everything else — mass first (the
/// final-mass giant judgment at the Jovian breakpoint), then Rocky/Icy at
/// the merged location against the snow line. No permanence rule is needed:
/// a merge only ever grows mass, so a constituent giant's merged body is a
/// giant by monotonicity (`total ≥ constituent ≥ 90 M⊕`) — permanence is a
/// theorem now, not a rule.
fn merge_class(p: &Proto, q: &Proto, a_snow: f64) -> CompositionClass {
    let total = p.mass_solar + q.mass_solar;
    if is_giant_final_mass(total * M_SUN_IN_EARTH_MASSES) {
        CompositionClass::GasGiant
    } else {
        let a_m = (p.a * p.mass_solar + q.a * q.mass_solar) / total;
        if a_m < a_snow {
            CompositionClass::Rocky
        } else {
            CompositionClass::Icy
        }
    }
}

/// The §C.3 neighbor-crossing clamp: one ordered pass; for each adjacent
/// pair the largest common eccentricity with apoapsis(inner) =
/// periapsis(outer) is `e* = (a₂−a₁)/(a₂+a₁)`; violating pairs clamp both
/// members to `min(e, e*)`. Only ever reduces `e` (never moves `a`), and a
/// reduced `e` also relaxes the preceding pair's constraint, so a single
/// left-to-right pass suffices.
fn clamp_crossings(planets: &mut [Proto]) {
    for i in 0..planets.len().saturating_sub(1) {
        let (a1, a2) = (planets[i].a, planets[i + 1].a);
        if a1 * (1.0 + planets[i].e) > a2 * (1.0 - planets[i + 1].e) {
            let e_star = (a2 - a1) / (a2 + a1);
            planets[i].e = planets[i].e.min(e_star);
            planets[i + 1].e = planets[i + 1].e.min(e_star);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::content::{self, Record, StarRecord, StellarStage};

    fn embedded_star(id: &str) -> StarRecord {
        match &content::embedded_catalog().get(id).unwrap().record {
            Record::Star(s) => s.clone(),
            other => panic!("canonical record `{id}` is not a star: {other:?}"),
        }
    }

    /// The §G property fixtures (WI 947 graduation): fixed `sol` plus **all
    /// five** shipped stellar archetypes resampled at pinned seed 42 — the
    /// full shipped stellar band, including the bright `a_star` end where the
    /// pre-947 L-invariant capture threshold opened inner-giant violations.
    fn fixture_stars() -> Vec<(&'static str, StarDefinition)> {
        let mut stars = vec![("sol", embedded_star("sol").star)];
        for id in ["m_dwarf", "k_dwarf", "g_dwarf", "f_star", "a_star"] {
            stars.push((id, embedded_star(id).resample(42).expect("sampled")));
        }
        stars
    }

    /// The §G property corpus: seed extremes + 510 splitmix64-derived seeds
    /// from the pinned base (u64-spanning, deterministically listed; the
    /// histogram corpus is its 256-seed prefix from the same base).
    fn property_corpus() -> Vec<u64> {
        let mut rng = Rng::new(0xD01E_ACC2_0000_0945);
        let mut seeds: Vec<u64> = vec![0, u64::MAX];
        seeds.extend((0..510).map(|_| rng.next_u64()));
        seeds
    }

    /// A guard-passing but formation-starved star (metallicity at the −2.0
    /// dex floor, tiny mass and luminosity): its whole disc holds less dust
    /// than the nucleus discard floor, so every injection is discarded —
    /// the zero-planet edge case, valid output, not an error.
    ///
    /// Re-pinned by WI 964 (was 0.08 M☉ / 1e-4 L☉): the drift enrichment +
    /// extent renorm lift that disc above the floor (it formed planets —
    /// the plan's predicted X4 failure). At 0.005 M☉ / 1e-6 L☉ the measured
    /// maximum `initial_dust_mass` over 512 scatter draws is 3.16e-9 M☉ —
    /// the **whole disc** holds ~3× less dust than the 1e-8 discard floor
    /// even at the +0.5 dex scatter extreme, so the zero-planet outcome is
    /// reachable at every draw by construction (search + measurement in
    /// WI 964 code.md).
    fn starved_star() -> StarDefinition {
        StarDefinition {
            name: "starved".to_string(),
            mass: 0.005,
            age: 1.0,
            metallicity: -2.0,
            seed: None,
            luminosity: 1e-6,
            effective_temperature: 2000.0,
            radius: 0.05,
            main_sequence_lifetime: 100.0,
            stage: StellarStage::MainSequence,
            habitable_zone_inner: 0.00095,
            habitable_zone_outer: 0.00137,
        }
    }

    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / a.abs().max(b.abs())
    }

    /// The §D habitability metric (WI 949, owner-requested): a system is
    /// **habitable** iff it contains at least one planet with composition
    /// class `Rocky`, `atmosphere_stripped == false`, and semi-major axis
    /// within the star's habitable zone (`HZ_inner ≤ a ≤ HZ_outer`, the
    /// `StarDefinition` AU bounds `√(L/1.1)` / `√(L/0.53)`).
    ///
    /// Rocky-only is not a judgment call: `HZ_outer ≈ 1.374·√L` lies strictly
    /// inside `a_snow = 2.7·√L` for every star, and any non-giant inside the
    /// snow line is Rocky by construction (formation-location classing; Hill
    /// merges re-judge at the merged location; only giants migrate) — an Icy
    /// planet in the HZ is impossible. Gas giants are deliberately not
    /// counted (no surface). Stripped excludes — load-bearing, not cosmetic:
    /// a shoreline-stripped bare rock in the HZ is not habitable, and most
    /// dim-star HZ rockies are stripped. Tidal lock deliberately does NOT
    /// exclude (an eyeball world is arguably habitable) — an owner-visible
    /// modeling choice.
    fn is_habitable(star: &StarDefinition, out: &FormationOutput) -> bool {
        out.planets.iter().any(|p| {
            p.class == CompositionClass::Rocky
                && !p.atmosphere_stripped
                && p.semi_major_axis >= star.habitable_zone_inner
                && p.semi_major_axis <= star.habitable_zone_outer
        })
    }

    /// Secondary stripping diagnostic (plan §D.3): any non-giant in the HZ,
    /// ignoring stripping — separates "nothing forms there" from "it forms
    /// but is stripped".
    fn has_hz_non_giant(star: &StarDefinition, out: &FormationOutput) -> bool {
        out.planets.iter().any(|p| {
            p.class != CompositionClass::GasGiant
                && p.semi_major_axis >= star.habitable_zone_inner
                && p.semi_major_axis <= star.habitable_zone_outer
        })
    }

    /// §A determinism scenario: two independent calls yield bit-equal
    /// outputs (field-for-field f64 bit equality via the digest, plus
    /// structural equality), for seeds including 0 and `u64::MAX` across
    /// the fixture stars.
    #[test]
    fn formation_is_deterministic_across_repeat_calls() {
        for (_, star) in fixture_stars() {
            for seed in [0u64, 1, 42, 4_503_599_627_370_496, u64::MAX] {
                let a = form_system(&star, seed).unwrap();
                let b = form_system(&star, seed).unwrap();
                assert_eq!(a, b);
                assert_eq!(
                    crate::formation_digest::digest_formation(&a),
                    crate::formation_digest::digest_formation(&b)
                );
            }
        }
    }

    /// §B.3 stream-tag contract: every formation draw is the first draw of
    /// its own `child_seed` stream over the pinned tag (reconstructed here
    /// independently), and the tag literals are cross-release canaries (a
    /// changed tag or hash literal is a deliberate FORMATION_OUTPUT_VERSION
    /// break) — the `star_field_draw` pin pattern.
    #[test]
    fn formation_stream_tags_are_pinned() {
        for parent in [0u64, 42, u64::MAX] {
            // WI 953b: the disc-scatter stream (one per system, first draw).
            assert_eq!(
                disc_scatter_draw(parent),
                Rng::new(child_seed(parent, "formation/disc/scatter")).next_unit()
            );
            for i in [0u32, 7, 999] {
                let a_tag = format!("formation/nucleus/{i}/a");
                let e_tag = format!("formation/nucleus/{i}/e");
                assert_eq!(
                    nucleus_a_draw(parent, i, 0.3, 50.0),
                    Rng::new(child_seed(parent, &a_tag)).range(0.3, 50.0)
                );
                assert_eq!(
                    nucleus_e_draw(parent, i),
                    Rng::new(child_seed(parent, &e_tag)).next_unit()
                );
            }
            for j in [0usize, 3, 11] {
                assert_eq!(
                    post_ecc_draw(parent, j),
                    Rng::new(child_seed(parent, &format!("formation/post/ecc/{j}"))).next_unit()
                );
                assert_eq!(
                    migrate_select_draw(parent, j),
                    Rng::new(child_seed(
                        parent,
                        &format!("formation/post/migrate-select/{j}")
                    ))
                    .next_unit()
                );
                assert_eq!(
                    migrate_dist_draw(parent, j),
                    Rng::new(child_seed(
                        parent,
                        &format!("formation/post/migrate-dist/{j}")
                    ))
                    .next_unit()
                );
            }
        }
        // Cross-release stability canaries (the child_seed_literals pattern).
        // WI 953b: the disc-scatter stream tag is a deliberate FORMATION
        // version-5 break — these literals pin it across releases.
        assert_eq!(
            child_seed(0, "formation/disc/scatter"),
            0xE20C_5109_EA76_8762
        );
        assert_eq!(
            child_seed(42, "formation/disc/scatter"),
            0x857E_70EB_75AA_94E8
        );
        assert_eq!(
            child_seed(u64::MAX, "formation/disc/scatter"),
            0x1B70_D7B4_4123_A99A
        );
        assert_eq!(
            child_seed(0, "formation/nucleus/0/a"),
            0x175D_AE0E_9727_A0AA
        );
        assert_eq!(
            child_seed(42, "formation/nucleus/7/e"),
            0x7C8A_4239_7EA5_FFA1
        );
        assert_eq!(child_seed(0, "formation/post/ecc/0"), 0xD1E5_F651_5440_3376);
        assert_eq!(
            child_seed(42, "formation/post/migrate-select/3"),
            0x799A_6FE1_2058_FAA5
        );
        assert_eq!(
            child_seed(u64::MAX, "formation/post/migrate-dist/11"),
            0xEF83_4EF0_E419_3BA9
        );
    }

    /// §D anchors: Earth exact-by-construction; Jupiter mass in [10, 13] R⊕;
    /// continuity ≤ 1e-12 relative at both breakpoints; monotone
    /// non-decreasing over a mass sweep.
    #[test]
    fn mass_radius_meets_its_anchors() {
        assert!(rel(mass_radius(1.0), 1.0) <= 1e-9, "Earth anchor");
        let r_jup = mass_radius(317.8);
        assert!((10.0..=13.0).contains(&r_jup), "Jupiter radius {r_jup}");
        // Continuity by construction at both breakpoints.
        let below = mass_radius(TERRAN_MAX_ME - f64::EPSILON * TERRAN_MAX_ME);
        assert!(rel(below, mass_radius(TERRAN_MAX_ME)) <= 1e-12);
        let below_j = mass_radius(JOVIAN_MIN_ME - f64::EPSILON * JOVIAN_MIN_ME);
        assert!(rel(below_j, mass_radius(JOVIAN_MIN_ME)) <= 1e-12);
        // Monotone non-decreasing sweep across four decades.
        let mut prev = 0.0;
        for i in 0..=4000 {
            let m = 1e-3 * det_exp((i as f64 / 4000.0) * 16.0);
            let r = mass_radius(m);
            assert!(r >= prev, "not monotone at {m} m⊕");
            assert!(r > 0.0);
            prev = r;
        }
    }

    /// §D/§E: every production sqrt chain agrees with the mathematical power
    /// (test-side powf cross-check — the star_derive pattern).
    #[test]
    fn sqrt_chains_agree_with_the_mathematical_powers() {
        for x in [1e-6_f64, 0.01, 0.5, 1.0, 2.0, 90.0, 317.8, 4000.0] {
            assert!(rel(pow_9_32(x), x.powf(9.0 / 32.0)) <= 1e-9, "9/32 at {x}");
            assert!(
                rel(pow_19_32(x), x.powf(19.0 / 32.0)) <= 1e-9,
                "19/32 at {x}"
            );
        }
        for u in [0.0_f64, 0.1, 0.5, 0.9, 0.999_999] {
            let expected = 1.0 - (1.0 - u).powf(5.0 / 64.0);
            assert!(rel(dole_ecc(u), expected).max(0.0) <= 1e-9, "dole e at {u}");
        }
        // WI 964 (plan L2): the critical-mass law is luminosity-free —
        // `B·q_n^(−¾)` with no √L factor.
        for (a, e, l) in [
            (0.3_f64, 0.0_f64, 1.0_f64),
            (1.0, 0.07, 1.0),
            (30.0, 0.5, 4.0),
        ] {
            let q = a * (1.0 - e) / l.sqrt();
            let expected = CRITICAL_MASS_B * q.powf(-0.75);
            assert!(rel(critical_mass(a, e, l.sqrt()), expected) <= 1e-9);
        }
        // WI 964 (plan L3): the drift amplitude's det spelling agrees with
        // the libm `W·e^{κ(1−M)}` over the shipped mass band.
        for m in [0.08_f64, 0.1502, 0.5164, 1.0, 1.5327, 2.1] {
            let expected = 1.05 * (3.0 * (1.0 - m)).exp();
            assert!(
                rel(drift_amplitude(m), expected) <= 1e-9,
                "drift amplitude at {m}"
            );
        }
        for m in [1e-15_f64, 1e-9, 1e-5, 1e-3] {
            let mu = m / (1.0 + m);
            let (lo, hi) = reach(2.0, 0.1, m);
            assert!(rel(lo, 2.0 * 0.9 * (1.0 - mu.powf(0.25))) <= 1e-9);
            assert!(rel(hi, 2.0 * 1.1 * (1.0 + mu.powf(0.25))) <= 1e-9);
        }
        // The locking sixth root.
        for (m, age) in [(1.0_f64, 4.5_f64), (0.25, 8.0), (2.0, 0.5)] {
            let expected = K_LOCK * (m * m * age).powf(1.0 / 6.0);
            assert!(rel(lock_radius(m, age), expected) <= 1e-9);
        }
        // WI 949/953b: the uncapped disc dust-budget factor's sqrt-chain
        // spelling agrees with the bare `M^k` across the shipped mass band
        // [0.08, 2.1] M☉ — no cap, rising above 1 M☉.
        for i in 0..=101 {
            let m = 0.08 + (2.1 - 0.08) * (i as f64 / 101.0);
            let expected = m.powf(DISC_MASS_EXPONENT);
            let got = disc_mass_factor(m);
            assert!(
                rel(got, expected) <= 1e-9,
                "disc mass factor at {m}: {got} vs {expected}"
            );
        }
    }

    /// WI 953b scatter-law cross-checks (plan §Slice B): the det-spelled
    /// factor agrees with the libm spelling `10^(D·tanh(c(2u−1))/tanh(c))`
    /// within 1e-9 relative over a pinned u sweep, and the boundary anchors
    /// hold — u = 0.5 within 1e-9 of exactly 1.0 (bit-exactness NOT
    /// required), the dex offset within [−D, D] always, and the u = 0/1
    /// extremes hit the ±D bound exactly (`tanh(c)/tanh(c) = 1` is an exact
    /// division identity).
    #[test]
    fn disc_scatter_factor_matches_libm_and_its_bounds() {
        // WI 964 (plan L4): D = 0.5 dex — the renegotiated envelope
        // (rationale at `DISC_SCATTER_DEX`).
        let libm_factor = |u: f64| -> f64 {
            let t = (2.0 * (2.0 * u - 1.0)).tanh() / 2.0f64.tanh();
            10.0f64.powf(0.5 * t)
        };
        // Pinned sweep (avoids the |x| < 1e-6 relative-error caveat at
        // exactly u = 0.5, asserted separately below).
        for u in [
            0.0, 0.001, 0.05, 0.1, 0.2, 0.3, 0.4, 0.45, 0.499, 0.501, 0.55, 0.6, 0.7, 0.8, 0.9,
            0.95, 0.999, 1.0,
        ] {
            let got = disc_scatter_factor(u);
            assert!(
                rel(got, libm_factor(u)) <= 1e-9,
                "scatter factor at u = {u}: {got} vs {}",
                libm_factor(u)
            );
            // Bounded support: the dex offset stays within ±D always — up
            // to the 1e-9 spelling tolerance of the det_exp/log10
            // round-trip (the map's t itself is within [−1, 1] exactly;
            // the exact ±D endpoints are asserted bit-level below).
            let dex = got.log10();
            assert!(
                (-0.5 - 1e-9..=0.5 + 1e-9).contains(&dex),
                "scatter dex {dex} outside ±0.5 at u = {u}"
            );
        }
        // u = 0.5 ⇒ factor within 1e-9 of 1.0 (t = det_tanh(0) = 0 exactly,
        // det_exp(0) = 1 exactly — measured exact, asserted tolerantly).
        assert!((disc_scatter_factor(0.5) - 1.0).abs() <= 1e-9);
        // u = 1 ⇒ exactly the +D bound; u = 0 ⇒ exactly the −D bound
        // (t = ±tanh(c)/tanh(c) = ±1 exactly by x/x = 1 and odd symmetry).
        assert_eq!(
            disc_scatter_factor(1.0).to_bits(),
            det_exp(0.5 * LN_10).to_bits()
        );
        assert_eq!(
            disc_scatter_factor(0.0).to_bits(),
            det_exp(-0.5 * LN_10).to_bits()
        );
        // Monotone in u (the map is strictly increasing).
        let mut prev = 0.0;
        for i in 0..=1000 {
            let u = i as f64 / 1000.0;
            let f = disc_scatter_factor(u);
            assert!(f > prev, "scatter factor not monotone at u = {u}");
            prev = f;
        }
    }

    /// WI 964 drift-law cross-checks (plan L3): the det-spelled amplitude
    /// and per-cell dust composition agree with test-side libm `exp` within
    /// 1e-9 relative over pinned M★/x sweeps spanning the fixture range and
    /// the domain-guard boundaries; the amplitude is positive and monotone
    /// non-increasing in M★ with the −20 floor engaging only beyond
    /// M★ = 6.67 M☉ (amplitude ≈ 4.4e-8 — negligible vs sol's 1.05, no
    /// discontinuity); and the drift term is **dust-only** (plan I-4): a
    /// drift-bearing disc carries bit-identical gas to the zero-amplitude
    /// disc (gas = `GAS_DUST_RATIO ×` primordial at every cell), dust ≥ the
    /// primordial component everywhere, and `initial_dust` = Σ cells
    /// exactly (conservation bookkeeping unchanged).
    #[test]
    fn drift_law_matches_libm_and_is_dust_only() {
        // Amplitude vs libm `W·e^{κ(1−M)}` across the fixture masses and
        // beyond (in-domain side of the guard).
        let libm_amp = |m: f64| 1.05 * (3.0 * (1.0 - m)).exp();
        for m in [
            0.005, 0.08, 0.1502, 0.5164, 0.8474, 1.0, 1.1164, 1.5327, 2.1, 4.0, 6.0, 6.66,
        ] {
            assert!(
                rel(drift_amplitude(m), libm_amp(m)) <= 1e-9,
                "drift amplitude at {m} Msun"
            );
        }
        // Radial-factor spelling vs libm at the same guarded argument,
        // spanning the x = 28 guard boundary (the guard is a
        // spelling-accuracy floor, not a behavioral cap: beyond it the
        // factor is ≤ e^(−20) ≈ 2.1e-9 of amplitude).
        for x in [0.3, 0.5, 1.0, 1.4, 2.0, 5.0, 10.0, 27.9, 28.1, 35.0, 49.9] {
            let arg: f64 = (-x / DRIFT_CUTOFF_X).max(-20.0);
            assert!(
                rel(det_exp(arg), arg.exp()) <= 1e-9,
                "radial drift factor at x = {x}"
            );
        }
        assert!(det_exp(-20.0) <= 2.1e-9);
        // Guard boundary: beyond M★ = 20/3 the amplitude floors at
        // 21.09·e^(−20) ≈ 4.4e-8 — flat, continuous, negligible.
        let floor = DRIFT_AMP_COEFF * det_exp(-20.0);
        assert!(floor <= 4.5e-8);
        assert_eq!(drift_amplitude(7.0).to_bits(), floor.to_bits());
        assert_eq!(drift_amplitude(100.0).to_bits(), floor.to_bits());
        assert!(
            rel(drift_amplitude(20.0 / 3.0), floor) <= 1e-9,
            "continuous at the guard boundary"
        );
        // Monotone non-increasing in stellar mass, positive everywhere.
        let mut prev = f64::INFINITY;
        for i in 0..=1000 {
            let m = 0.005 + (8.0 - 0.005) * (i as f64 / 1000.0);
            let a_d = drift_amplitude(m);
            assert!(a_d > 0.0 && a_d <= prev, "amplitude not monotone at {m}");
            prev = a_d;
        }
        // Dust-only (I-4) on a drift-heavy fixture (the m_dwarf@42 disc,
        // A_d ≈ 13.4): gas is bit-identical with the drift term on or off —
        // gas tracks the primordial component only — while dust gains a
        // nonnegative drift component in every cell.
        let star = embedded_star("m_dwarf").resample(42).expect("sampled");
        let sqrt_l = star.luminosity.sqrt();
        let (inner, outer) = (DISC_INNER * sqrt_l, DISC_OUTER * sqrt_l);
        let a_eff = DUST_COEFF * det_exp(star.metallicity * LN_10) * disc_mass_factor(star.mass);
        let amp = drift_amplitude(star.mass);
        assert!(amp > 10.0, "m_dwarf@42 is drift-heavy (A_d = {amp})");
        let with_drift = Disc::new(inner, outer, a_eff, sqrt_l, amp);
        let without = Disc::new(inner, outer, a_eff, sqrt_l, 0.0);
        // Test-side reconstruction of the cell grid (identical spelling ⇒
        // bit-identical edges) for the libm composed-dust cross-check.
        let mut ratio = outer / inner;
        for _ in 0..13 {
            ratio = ratio.sqrt();
        }
        let mut edges = Vec::with_capacity(N_CELLS + 1);
        let mut edge = inner;
        for _ in 0..N_CELLS {
            edges.push(edge);
            edge *= ratio;
        }
        edges.push(outer);
        let a_norm = a_eff / sqrt_l;
        let (mut sum, mut sum0) = (0.0f64, 0.0f64);
        for i in 0..N_CELLS {
            assert_eq!(
                with_drift.gas[i].to_bits(),
                without.gas[i].to_bits(),
                "cell {i}: the drift term changed the gas (I-4 violated)"
            );
            assert!(
                with_drift.dust[i] >= without.dust[i],
                "cell {i}: negative drift component"
            );
            let mid = 0.5 * (edges[i] + edges[i + 1]);
            let width = edges[i + 1] - edges[i];
            let x = mid / sqrt_l;
            let m_primordial_libm = a_norm * (-x.cbrt()).exp() * width;
            let m_drift_libm =
                a_norm * amp * (width / x) * ((-x / DRIFT_CUTOFF_X).max(-20.0)).exp();
            assert!(
                rel(with_drift.dust[i], m_primordial_libm + m_drift_libm) <= 1e-9,
                "cell {i}: composed dust vs libm"
            );
            assert!(
                rel(with_drift.gas[i], GAS_DUST_RATIO * m_primordial_libm) <= 1e-9,
                "cell {i}: gas vs GAS_DUST_RATIO x primordial"
            );
            sum += with_drift.dust[i];
            sum0 += without.dust[i];
        }
        // Conservation bookkeeping: initial = Σ cells exactly (same order).
        assert_eq!(with_drift.initial_dust.to_bits(), sum.to_bits());
        assert_eq!(without.initial_dust.to_bits(), sum0.to_bits());
    }

    /// WI 964 §D anchors (plan L2 — the WI 947 luminosity-scaling arms
    /// replaced by luminosity-free anchors; the old `√L` arm's removal IS
    /// the L2 change, recorded here): `M_crit = B·q_n^(−¾)` with no
    /// luminosity factor — `B` exactly at `q_n = 1` (the ~18.4 M⊕
    /// canonical-band anchor), the classic sol spelling bit-exact at
    /// `√L = 1`, and **bit-identical thresholds at equal `q_n` across
    /// luminosities** (the scale-invariance anchor; power-of-two `√L`
    /// commutes with IEEE rounding).
    #[test]
    fn critical_mass_anchors_are_luminosity_free() {
        // B at q_n = 1 exactly: sqrt(1) = 1 and division by 1 are exact.
        assert_eq!(
            critical_mass(1.0, 0.0, 1.0).to_bits(),
            CRITICAL_MASS_B.to_bits()
        );
        // ≈ 18.4 M⊕ — inside the canonical 10–20 M⊕ core-accretion band
        // (the L2 doc comment's recalled-literature anchor).
        let m_crit_earth = CRITICAL_MASS_B * M_SUN_IN_EARTH_MASSES;
        assert!((10.0..=20.0).contains(&m_crit_earth), "{m_crit_earth} Me");
        for (a, e) in [(0.3_f64, 0.0_f64), (1.0, 0.07), (5.0, 0.2), (30.0, 0.5)] {
            // Bit-exact sol identity: the classic `B·q^(−¾)` spelling,
            // verbatim (q_n = q/1.0 is exact).
            let q = a * (1.0 - e);
            let classic = CRITICAL_MASS_B / (q.sqrt() * q.sqrt().sqrt());
            assert_eq!(critical_mass(a, e, 1.0).to_bits(), classic.to_bits());
            // Luminosity-free: equal q_n ⇒ bit-identical threshold at
            // √L = 4 and √L = 0.5 (feed a·√L so q_n matches; the
            // power-of-two scale cancels exactly).
            assert_eq!(critical_mass(a * 4.0, e, 4.0).to_bits(), classic.to_bits());
            assert_eq!(critical_mass(a * 0.5, e, 0.5).to_bits(), classic.to_bits());
        }
    }

    /// WI 949 §A anchors for the disc dust-budget factor, as renegotiated by
    /// WI 953b (the cap retired — plan §Slice B): sol-identity and dyadic
    /// arms survive bit-exact; the capped bright-arm-identity arm is
    /// replaced by uncapped-value checks.
    #[test]
    fn disc_mass_factor_anchors() {
        // Arm 1 — sol identity (bit-exact): f(1) = 1.0 exactly (√1 = 1 and
        // 1·1 = 1 are exact IEEE operations), so the mass factor composes as
        // a bit-exact identity at one solar mass. (The historical sol
        // *output* weld is retired — plan I-5: the scatter stream
        // re-randomizes every system deliberately.)
        assert_eq!(disc_mass_factor(1.0).to_bits(), 1.0f64.to_bits());
        let sol = embedded_star("sol").star;
        assert_eq!(sol.mass.to_bits(), 1.0f64.to_bits(), "sol mass is 1.0");
        let pre = DUST_COEFF * det_exp(sol.metallicity * LN_10);
        let composed = pre * disc_mass_factor(sol.mass);
        assert_eq!(composed.to_bits(), pre.to_bits(), "f(1) composes as ×1");
        // Arm 2 — the uncapped bright arm (WI 953b, plan L2): above 1 M☉
        // the factor keeps rising as the bare `M^1.5` (vs test-side powf,
        // ≤ 1e-9 relative) — the fixture values the plan names: f_star@42
        // ≈ 1.18, a_star@42 ≈ 1.898.
        let f_star = embedded_star("f_star").resample(42).expect("sampled");
        let a_star = embedded_star("a_star").resample(42).expect("sampled");
        assert!(f_star.mass > 1.0 && a_star.mass > f_star.mass);
        for star in [&f_star, &a_star] {
            let expected = star.mass.powf(1.5);
            assert!(
                rel(disc_mass_factor(star.mass), expected) <= 1e-9,
                "uncapped factor at {}: {} vs {expected}",
                star.mass,
                disc_mass_factor(star.mass)
            );
            assert!(disc_mass_factor(star.mass) > 1.0, "rising above 1 M☉");
        }
        assert!((disc_mass_factor(f_star.mass) - 1.18).abs() < 0.01);
        assert!((disc_mass_factor(a_star.mass) - 1.898).abs() < 0.01);
        // Monotone through 1 M☉ — no kink artifact remains.
        assert!(disc_mass_factor(1.0 - f64::EPSILON) < 1.0);
        assert!(disc_mass_factor(1.0 + f64::EPSILON) > 1.0);
        // Arm 3 — dyadic scaling (bit-exact), WI 964 form: 0.25·√0.25 =
        // 0.125 = 2⁻³ exactly, and a power-of-two scale commutes with IEEE
        // rounding through the per-cell products and the fixed-order sum —
        // asserted on the **primordial component** (drift amplitude 0),
        // where two otherwise-identical discs differing only in the budget
        // factor differ in `initial_dust` by exactly ×2⁻³ at the bit
        // level. The full-pipeline `initial_dust_mass` deliberately no
        // longer scales dyadically in stellar mass: the WI 964 drift
        // amplitude `A_d(M★)` is itself mass-dependent (that mass
        // dependence IS the L3 law), so the whole-disc dyadic weld is
        // asserted at the `Disc` level with the drift term isolated.
        assert_eq!(disc_mass_factor(0.25).to_bits(), 0.125f64.to_bits());
        let sqrt_l = sol.luminosity.sqrt();
        let (inner, outer) = (DISC_INNER * sqrt_l, DISC_OUTER * sqrt_l);
        let pre_full = pre * disc_mass_factor(1.0);
        let pre_quarter = pre * disc_mass_factor(0.25);
        let full = Disc::new(inner, outer, pre_full, sqrt_l, 0.0);
        let quarter = Disc::new(inner, outer, pre_quarter, sqrt_l, 0.0);
        assert_eq!(
            quarter.initial_dust.to_bits(),
            (full.initial_dust * 0.125).to_bits(),
            "dyadic ×2⁻³ primordial dust scaling"
        );
    }

    /// §B.2: Dole's injection law has the right shape — e(0) = 0, e < 1
    /// always, and the grid mean lands at 5/69 ≈ 0.0725 (the faithful-draw
    /// property P-1 restored).
    #[test]
    fn dole_injection_eccentricity_has_the_dole_shape() {
        assert_eq!(dole_ecc(0.0), 0.0);
        let mut sum = 0.0;
        let n = 100_000;
        for i in 0..n {
            let u = (i as f64 + 0.5) / n as f64;
            let e = dole_ecc(u);
            assert!((0.0..1.0).contains(&e));
            sum += e;
        }
        let mean = sum / n as f64;
        assert!((mean - 5.0 / 69.0).abs() < 1e-3, "mean e = {mean}");
    }

    /// §C.2 anchors: for a solar-mass star at 4.5 Gyr, 0.05 AU is locked and
    /// 0.39 AU (Mercury) is not; a_lock grows with stellar mass and age.
    #[test]
    fn tidal_locking_meets_its_anchors() {
        let a_lock = lock_radius(1.0, 4.5);
        assert!(0.05 <= a_lock, "0.05 AU must be locked (a_lock = {a_lock})");
        assert!(
            0.39 > a_lock,
            "0.39 AU must not be locked (a_lock = {a_lock})"
        );
        assert!(lock_radius(1.0, 9.0) > a_lock, "older ⇒ larger a_lock");
        assert!(lock_radius(2.0, 4.5) > a_lock, "heavier ⇒ larger a_lock");
    }

    /// §C.5 anchors: an Earth-mass/Earth-radius body at 1 AU of a 1 L☉ star
    /// retains; a Moon-mass body at the same orbit is stripped.
    #[test]
    fn cosmic_shoreline_meets_its_anchors() {
        assert!(!shoreline_stripped(1.0, 1.0, 1.0, 1.0), "Earth retains");
        assert!(
            shoreline_stripped(1.0, 1.0, 0.0123, 0.273),
            "the Moon is stripped"
        );
    }

    /// Edge cases: out-of-domain star inputs get the typed refusal naming
    /// the offending field — never a panic.
    #[test]
    fn out_of_domain_stars_are_refused_typed() {
        let sol = embedded_star("sol").star;
        type Mutator = Box<dyn Fn(&mut StarDefinition)>;
        let cases: [(&str, Mutator); 8] = [
            ("mass", Box::new(|s| s.mass = 0.0)),
            ("mass", Box::new(|s| s.mass = f64::NAN)),
            ("luminosity", Box::new(|s| s.luminosity = -1.0)),
            ("radius", Box::new(|s| s.radius = f64::INFINITY)),
            ("age", Box::new(|s| s.age = -0.1)),
            ("metallicity", Box::new(|s| s.metallicity = -2.01)),
            ("metallicity", Box::new(|s| s.metallicity = 0.61)),
            ("metallicity", Box::new(|s| s.metallicity = f64::NAN)),
        ];
        for (field, mutate) in cases {
            let mut star = sol.clone();
            mutate(&mut star);
            assert_eq!(
                form_system(&star, 42),
                Err(FormationError::InvalidStarField { field }),
                "expected a `{field}` refusal"
            );
        }
        // The guard bounds themselves are in-domain (inclusive).
        let mut edge = sol.clone();
        edge.metallicity = -2.0;
        assert!(form_system(&edge, 42).is_ok());
        edge.metallicity = 0.6;
        assert!(form_system(&edge, 42).is_ok());
        // Display names the field.
        let err = FormationError::InvalidStarField { field: "mass" };
        assert!(err.to_string().contains("mass"));
    }

    /// Edge case: the zero-planet outcome is a valid output, not an error —
    /// the constructed metal-poor star's disc sweeps to nothing.
    #[test]
    fn starved_disc_yields_zero_planets() {
        let star = starved_star();
        for seed in [0u64, 1, 42, u64::MAX] {
            let out = form_system(&star, seed).unwrap();
            assert!(
                out.planets.is_empty(),
                "seed {seed}: expected zero planets, got {}",
                out.planets.len()
            );
            assert!(out.diagnostics.initial_dust_mass > 0.0);
            assert!(out.diagnostics.nuclei_injected <= N_MAX_NUCLEI);
        }
    }

    /// WI 953a honesty anchors (plan I-1): the class judgment is the
    /// final-mass rule at the shipped Jovian breakpoint — 92 M⊕ is a giant,
    /// 88 M⊕ (however gas-captured its history) is not, and exactly 90 M⊕
    /// is a giant (`≥`, matching the [`mass_radius`] branch inequality).
    /// Over the full 512-seed × six-fixture corpus, zero planets lie in
    /// either direction: no `GasGiant` label below 90 M⊕ and no non-giant
    /// label at/above 90 M⊕.
    ///
    /// Red-then-green record (code.md, slice A): run against the WI 952
    /// latch classification (`ed82862`), the corpus assertion failed with
    /// lie-giant counts sol 519, m_dwarf 119, k_dwarf 1730, g_dwarf 536,
    /// f_star 8, a_star 0 — and zero hidden giants everywhere (the P1
    /// strict-subset measurement, reproduced).
    #[test]
    fn class_is_judged_from_final_mass_over_the_corpus() {
        // Boundary anchors (Edge Cases: exactly 90 M⊕ is GasGiant).
        assert!(is_giant_final_mass(92.0), "92 Me is a giant");
        assert!(!is_giant_final_mass(88.0), "88 Me is not a giant");
        assert!(is_giant_final_mass(90.0), "exactly 90 Me is a giant (>=)");
        assert!(!is_giant_final_mass(90.0 - 90.0 * f64::EPSILON));
        // Corpus-wide I-1: zero lies in both directions.
        let mut lies: Vec<String> = Vec::new();
        for (label, star) in fixture_stars() {
            let (mut lie_giants, mut hidden_giants, mut giants) = (0usize, 0usize, 0usize);
            for seed in property_corpus() {
                let out = form_system(&star, seed).unwrap();
                for p in &out.planets {
                    let labeled_giant = p.class == CompositionClass::GasGiant;
                    if labeled_giant {
                        giants += 1;
                        if !is_giant_final_mass(p.mass) {
                            lie_giants += 1;
                        }
                    } else if is_giant_final_mass(p.mass) {
                        hidden_giants += 1;
                    }
                }
            }
            if lie_giants > 0 || hidden_giants > 0 {
                lies.push(format!(
                    "{label}: {lie_giants}/{giants} class-giants below 90 Me, \
                     {hidden_giants} non-giants at/above 90 Me"
                ));
            }
        }
        assert!(
            lies.is_empty(),
            "class labels lie about final mass (I-1):\n{}",
            lies.join("\n")
        );
    }

    /// §G property invariants (G2–G9) over the ≥512-seed corpus × the
    /// fixture stars. The passing run itself is the §B.7 termination
    /// evidence (every input completes within the suite budget).
    #[test]
    fn property_invariants_hold_over_the_seed_corpus() {
        const R_SUN_AU: f64 = 0.00465;
        for (label, star) in fixture_stars() {
            let sqrt_l = star.luminosity.sqrt();
            let a_snow = snow_line(sqrt_l);
            let a_lock_independent = K_LOCK * (star.mass * star.mass * star.age).powf(1.0 / 6.0);
            for seed in property_corpus() {
                let out = form_system(&star, seed)
                    .unwrap_or_else(|e| panic!("{label}/{seed}: refused: {e}"));
                let d = &out.diagnostics;
                // G9: diagnostics coherent.
                assert!(d.nuclei_injected <= N_MAX_NUCLEI, "{label}/{seed}");
                assert!(
                    d.remaining_dust_mass >= 0.0 && d.remaining_dust_mass <= d.initial_dust_mass,
                    "{label}/{seed}: remaining dust out of range"
                );
                // G2: sorted strictly ascending, count bounded.
                assert!(out.planets.len() <= N_MAX_NUCLEI as usize);
                for w in out.planets.windows(2) {
                    assert!(
                        w[0].semi_major_axis < w[1].semi_major_axis,
                        "{label}/{seed}: not strictly ascending"
                    );
                }
                // G3: masses/radii positive finite; exact conservation bound
                // (cell bookkeeping): Σ planets ≤ initial·(1+K) + summation slop.
                let mut total_solar = 0.0;
                for p in &out.planets {
                    assert!(p.mass.is_finite() && p.mass > 0.0, "{label}/{seed}");
                    assert!(p.radius > 0.0, "{label}/{seed}");
                    // §D recompute-equality: bit-equal, same spelling.
                    assert_eq!(p.radius, mass_radius(p.mass), "{label}/{seed}");
                    total_solar += p.mass / M_SUN_IN_EARTH_MASSES;
                }
                assert!(
                    total_solar
                        <= d.initial_dust_mass * (1.0 + GAS_DUST_RATIO) * (1.0 + 1e-9) + 1e-12,
                    "{label}/{seed}: mass conservation violated ({total_solar} M☉ from \
                     {} dust)",
                    d.initial_dust_mass
                );
                for (j, p) in out.planets.iter().enumerate() {
                    // G4: no planet inside the star.
                    assert!(
                        p.semi_major_axis * (1.0 - p.eccentricity) > star.radius * R_SUN_AU,
                        "{label}/{seed}: planet {j} inside the star"
                    );
                    // G5: bounded eccentricity.
                    assert!(
                        (0.0..=0.3).contains(&p.eccentricity),
                        "{label}/{seed}: e = {}",
                        p.eccentricity
                    );
                    // G7: unmigrated giants beyond half the snow line;
                    // migrated flag only on giants.
                    if p.class == CompositionClass::GasGiant && !p.migrated {
                        assert!(
                            p.semi_major_axis >= 0.5 * a_snow,
                            "{label}/{seed}: unmigrated giant at {} AU (a_snow {a_snow})",
                            p.semi_major_axis
                        );
                    }
                    if p.migrated {
                        assert_eq!(p.class, CompositionClass::GasGiant, "{label}/{seed}");
                    }
                    // G8: flags reproduce the rules, recomputed independently
                    // (libm-side weld; skip only boundary-ulp cases).
                    if rel(p.semi_major_axis, a_lock_independent) > 1e-9 {
                        assert_eq!(
                            p.tidally_locked,
                            p.semi_major_axis <= a_lock_independent,
                            "{label}/{seed}: locked flag mismatch at {} AU",
                            p.semi_major_axis
                        );
                    }
                    let expected_stripped = if p.class == CompositionClass::GasGiant {
                        false
                    } else {
                        star.luminosity / (p.semi_major_axis * p.semi_major_axis)
                            > K_SHORE * (p.mass / p.radius).powi(2)
                    };
                    assert_eq!(
                        p.atmosphere_stripped, expected_stripped,
                        "{label}/{seed}: stripped flag mismatch"
                    );
                }
                // G5: no adjacent orbit crossing (clamp equality can round a
                // half-ulp either way — assert with 1e-12 relative slack).
                for w in out.planets.windows(2) {
                    let apo = w[0].semi_major_axis * (1.0 + w[0].eccentricity);
                    let peri = w[1].semi_major_axis * (1.0 - w[1].eccentricity);
                    assert!(
                        apo <= peri * (1.0 + 1e-12),
                        "{label}/{seed}: adjacent orbits cross"
                    );
                }
                // G6: adjacent mutual-Hill separation ≥ K (libm recompute).
                for w in out.planets.windows(2) {
                    let m1 = w[0].mass / M_SUN_IN_EARTH_MASSES;
                    let m2 = w[1].mass / M_SUN_IN_EARTH_MASSES;
                    let r_h = ((m1 + m2) / (3.0 * star.mass)).cbrt()
                        * 0.5
                        * (w[0].semi_major_axis + w[1].semi_major_axis);
                    let delta = (w[1].semi_major_axis - w[0].semi_major_axis) / r_h;
                    assert!(
                        delta >= HILL_SEPARATION_K * (1.0 - 1e-9),
                        "{label}/{seed}: Hill separation {delta} < {HILL_SEPARATION_K}"
                    );
                }
            }
        }
    }

    /// §B per-class calibration contract (WI 949 — the 947-reflect
    /// extension of the sol-only §I envelope): plan-set bands over the
    /// 512-seed §G property corpus × the six shipped fixtures.
    ///
    /// Band provenance (WI 953b benchmark retune, plan I-3 — the first
    /// benchmark-window contract): the giant-occurrence assertion is the
    /// **benchmark-window spelling** — a system "bears a giant" iff it holds
    /// a planet ≥ 0.3 M_Jup (95.34 M⊕) within 3 AU — with bands derived from
    /// WI 952 discover.md §1's Benchmark line ("giants (≳0.3 M_Jup,
    /// a ≲ 3 AU): M dwarfs ~1–6 % (mid/late M < 2 %), K ~5–8 %, G ~8–12 %
    /// (2–8 AU integrated: 14 ± 2 %), F ~10–15 %, A/1.5–2 M☉ ~10–15 %
    /// peaking near 1.7 M☉") × the WI 953 P2 landings, re-measured at the
    /// WI 964 X4 calibration (B 5.52e-5, D 0.5 dex, drift W 1.05 / κ 3.0 /
    /// x_c 1.4). Per-band provenance (measured = WI 964 X4):
    /// - sol [6, 13] (G 8–12; measured 8.2; det-spelling headroom).
    /// - m_dwarf [0, 2] (mid/late-M < 2; measured 0.0 — no m-host giants
    ///   exist at all under honest classing).
    /// - k_dwarf [5, 18] (K 5–8; top widened for the metal-rich @42 draw,
    ///   +0.264 dex ≈ 1.84× dust; measured 14.6).
    /// - g_dwarf [8, 19] (G 8–12; +0.269 dex draw; measured 13.5).
    /// - f_star [8, 17] (F 10–15; measured 13.5).
    /// - a_star [5, 16] (A ~10–15; measured 15.0 — top of the observed
    ///   band; WI 964 retune, provenance below).
    /// - sol 2–8 AU rate [10, 22] planets/100 stars (CLS 14 ± 2, discover §1
    ///   Fulton et al. 2021; measured 10.7 — the D 0.5 scatter thins the
    ///   2–8 AU giant tail; the floor margin is the plan's named
    ///   stop-and-consult watch item).
    ///
    /// Mean-count bands are unchanged from WI 949 except the m_dwarf
    /// retune below. The empty ceiling is per-fixture: m_dwarf ≤ 4 %
    /// (measured 0.0 at X4 — the D 0.5 renegotiation zeroed the
    /// scatter-starved tail), all others ≤ 2 % (measured 0 % — the sharper
    /// tripwire kept per the plan-review observation). in-[1,20] ≥ 95 %
    /// uniform. The strengthened gradient (plan I-3): m_dwarf **any-a**
    /// label-giant-bearing ≤ 2 % AND at least 30 points below the minimum
    /// over {sol, g_dwarf, f_star, a_star} (k_dwarf excluded — its window
    /// band above carries its contract).
    ///
    /// WI 964 band retunes (plan I-2 — the ONLY two band changes, both
    /// provenance-documented; every other window/CLS/gradient/empty/
    /// in-[1, 20] assertion is unchanged):
    /// - a_star window [5, 15] → **[5, 16]**: the scale-invariant WI 964
    ///   law pair lifts the a_star fixture to the top of the observed A
    ///   band (measured 15.0 at the old edge — the 1.53 M☉ fixture sits
    ///   under the ~1.7 M☉ occurrence peak and carries a +0.273 dex draw;
    ///   the WI 953 sub-band residual 8.2 % is thereby cleared).
    /// - m_dwarf mean-count [3, 11] → **[8, 17]**: drift-built close-in
    ///   multiplicity (measured 13.85, min 8 max 22); raw multiplicity is
    ///   engine-plausibility, not benchmark-constrained (discover §3 note —
    ///   observation constrains the windowed rates, which the WI 964
    ///   small-planet contract carries).
    ///
    /// Red-then-green record (code.md, WI 964): against the WI 964 law
    /// with the pre-964 bands, exactly the two predicted tripwires fired —
    /// `m_dwarf: mean count 13.85 outside [3, 11]` and `a_star: window
    /// occurrence 15.0 % outside [5, 15] %` — and no other arm. (WI 953b
    /// red record: k_dwarf window 0 % < 5 %, f_star 25.8 % > 17 %, a_star
    /// 19.1 % > 15 % against the pre-953b law.)
    ///
    /// Any failure here under a changed law is a stop-and-consult
    /// escalation (945 §I rule, inherited via 947) — a miss is escalation,
    /// **never** band relaxation.
    #[test]
    fn per_class_calibration_contract_holds_over_the_corpus() {
        // label → (window-occurrence % band, mean-count band, empty ceiling %).
        let bands = [
            ("sol", (6.0, 13.0), (5.0, 15.0), 2.0),
            ("m_dwarf", (0.0, 2.0), (8.0, 17.0), 4.0),
            ("k_dwarf", (5.0, 18.0), (8.0, 17.0), 2.0),
            ("g_dwarf", (8.0, 19.0), (6.0, 14.0), 2.0),
            ("f_star", (8.0, 17.0), (5.0, 13.0), 2.0),
            ("a_star", (5.0, 16.0), (4.0, 12.0), 2.0),
        ];
        let seeds = property_corpus();
        let n = seeds.len() as f64;
        let mut label_pct: Vec<(&str, f64)> = Vec::new();
        let mut violations: Vec<String> = Vec::new();
        for (label, star) in fixture_stars() {
            let (mut window_sys, mut label_sys) = (0usize, 0usize);
            let (mut empty, mut in_1_20, mut total) = (0usize, 0usize, 0usize);
            let mut cls_planets = 0usize; // >= 0.3 MJup at 2-8 AU (sol row)
            for &seed in &seeds {
                let out = form_system(&star, seed).unwrap();
                let c = out.planets.len();
                total += c;
                if c == 0 {
                    empty += 1;
                }
                if (1..=20).contains(&c) {
                    in_1_20 += 1;
                }
                if out
                    .planets
                    .iter()
                    .any(|p| p.mass >= GIANT_MIN_ME && p.semi_major_axis <= 3.0)
                {
                    window_sys += 1;
                }
                if out
                    .planets
                    .iter()
                    .any(|p| p.class == CompositionClass::GasGiant)
                {
                    label_sys += 1;
                }
                cls_planets += out
                    .planets
                    .iter()
                    .filter(|p| p.mass >= GIANT_MIN_ME && (2.0..=8.0).contains(&p.semi_major_axis))
                    .count();
            }
            let w_pct = 100.0 * window_sys as f64 / n;
            let l_pct = 100.0 * label_sys as f64 / n;
            let mean_count = total as f64 / n;
            let empty_pct = 100.0 * empty as f64 / n;
            let in_band_pct = 100.0 * in_1_20 as f64 / n;
            label_pct.push((label, l_pct));
            let (_, (w_lo, w_hi), (c_lo, c_hi), empty_ceiling) = bands
                .iter()
                .find(|(b, _, _, _)| *b == label)
                .expect("fixture label has a band");
            if !(*w_lo..=*w_hi).contains(&w_pct) {
                violations.push(format!(
                    "{label}: window occurrence (>=0.3 MJup, a<=3AU) {w_pct:.1}% \
                     outside [{w_lo}, {w_hi}]%"
                ));
            }
            if label == "sol" {
                let cls_rate = 100.0 * cls_planets as f64 / n;
                if !(10.0..=22.0).contains(&cls_rate) {
                    violations.push(format!(
                        "sol: 2-8 AU giant rate {cls_rate:.1}/100 stars outside [10, 22]"
                    ));
                }
            }
            if !(*c_lo..=*c_hi).contains(&mean_count) {
                violations.push(format!(
                    "{label}: mean count {mean_count:.2} outside [{c_lo}, {c_hi}]"
                ));
            }
            if empty_pct > *empty_ceiling {
                violations.push(format!("{label}: empty {empty_pct:.1}% > {empty_ceiling}%"));
            }
            if in_band_pct < 95.0 {
                violations.push(format!("{label}: in-[1,20] {in_band_pct:.1}% < 95%"));
            }
        }
        // The strengthened gradient (plan I-3): m_dwarf any-a
        // label-giant-bearing ≤ 2 % AND ≥ 30 points below the
        // {sol, g_dwarf, f_star, a_star} minimum.
        let m = label_pct
            .iter()
            .find(|(l, _)| *l == "m_dwarf")
            .expect("m_dwarf measured")
            .1;
        let others_min = label_pct
            .iter()
            .filter(|(l, _)| *l != "m_dwarf" && *l != "k_dwarf")
            .map(|(_, g)| *g)
            .fold(f64::INFINITY, f64::min);
        if m > 2.0 {
            violations.push(format!(
                "gradient: m_dwarf any-a giant-bearing {m:.1}% > 2%"
            ));
        }
        if m > others_min - 30.0 {
            violations.push(format!(
                "gradient: m_dwarf giant-bearing {m:.1}% is not ≥ 30 points below \
                 the sol/g_dwarf/f_star/a_star minimum {others_min:.1}%"
            ));
        }
        assert!(
            violations.is_empty(),
            "per-class calibration contract violated (stop-and-consult, plan I-7 \
             — never retune silently):\n{}",
            violations.join("\n")
        );
    }

    /// WI 964 small-planet occurrence contract (plan I-1 — the engine's
    /// first short-period contract): per fixture over the 512-seed §G
    /// corpus, planets with radius 1–4 R⊕ and P < 200 d per star land in
    /// the benchmark-derived bands, the observed F→M class trend holds, and
    /// the facet-7 spacing window is measurably populated.
    ///
    /// Band provenance (WI 952 discover.md §3/§4 + the WI 964
    /// planning-probe X4 landings at the shipped calibration — B 5.52e-5,
    /// D 0.5 dex, W 1.05, κ 3.0, x_c 1.4):
    /// - sol [0.6, 1.0] (FGK ~0.6–0.9/star, discover §4; measured 0.855 —
    ///   top widened 0.9 → 1.0 for det-spelling headroom symmetric around
    ///   the landing, the WI 953 documented-widening precedent).
    /// - m_dwarf [2.1, 2.8] (M 2.5 ± 0.2/star = [2.3, 2.7], discover §3/§4,
    ///   Dressing & Charbonneau 2015; measured 2.334 — low edge widened
    ///   2.3 → 2.1 for det-spelling drift, top 2.7 → 2.8 symmetric. A
    ///   landing below the benchmark's own 2.3 floor is recorded in the
    ///   evidence pack even when the contract passes — the plan-review U-2
    ///   dual-edge recommendation).
    /// - k_dwarf [1.5, 3.3] (no separate K benchmark: K sits on the rising
    ///   F→M arc between the FGK band and the M value, and the @42 fixture
    ///   draw is metal-rich +0.264 dex; measured 2.898).
    /// - g_dwarf [0.9, 2.0] (FGK band × the +0.269 dex draw ≈ ×1.86;
    ///   measured 1.633).
    /// - f_star [0.5, 1.1] (FGK ~0.6–0.9; both edges widened around the
    ///   measured 0.854 — the same symmetric det-drift headroom as sol's
    ///   top edge, documented per plan-review P-2).
    /// - a_star [0.0, 0.3] (no observational A-star small-planet benchmark
    ///   exists — an engine-plausibility band; measured 0.055. The a_star
    ///   P < 200 d window is edge-limited: it lies almost entirely inside
    ///   the 0.70 AU disc inner edge — the plan's D1 probe finding,
    ///   reported, not chased).
    ///
    /// Class trend (discover §4: small-planet occurrence rises
    /// monotonically F → M, ×3.5 for 1–2.8 R⊕): f_star < g_dwarf < k_dwarf,
    /// and m_dwarf ≥ 2× sol.
    ///
    /// Facet-7 measurability (discover §7 — the WI 952 audit's
    /// unmeasurable-window finding closed): adjacent in-window pairs (both
    /// members 1–4 R⊕ & P < 200 d) number ≥ 50 on each of
    /// sol/m_dwarf/k_dwarf/g_dwarf (X4 measured 134/705/854/378), and zero
    /// pairs sit below Δ = 8 (the `HILL_SEPARATION_K` floor — holds by
    /// construction, asserted as the benchmark's ~8 stability-floor
    /// statement). The Δ and period-ratio distributions stay report-side in
    /// `reality_audit_report` — the owner has not ratified a mode band.
    ///
    /// Red-then-green record (code.md): run FIRST against the unchanged
    /// pre-964 law (`e2d8a67`), this contract failed with the baseline
    /// tripwires — sol 0.303, m_dwarf 0.000, k_dwarf 0.039, g_dwarf 0.510,
    /// f_star 0.486, the inverted trend rows, and pair counts 13/0/1.
    ///
    /// Any failure here under a changed law is a stop-and-consult
    /// escalation — a miss is escalation, **never** band relaxation.
    #[test]
    fn small_planet_occurrence_lands_in_the_benchmark_bands_over_the_corpus() {
        let bands = [
            ("sol", (0.6, 1.0)),
            ("m_dwarf", (2.1, 2.8)),
            ("k_dwarf", (1.5, 3.3)),
            ("g_dwarf", (0.9, 2.0)),
            ("f_star", (0.5, 1.1)),
            ("a_star", (0.0, 0.3)),
        ];
        let pair_floor_fixtures = ["sol", "m_dwarf", "k_dwarf", "g_dwarf"];
        let seeds = property_corpus();
        let n = seeds.len() as f64;
        let mut per_star: Vec<(&str, f64)> = Vec::new();
        let mut violations: Vec<String> = Vec::new();
        for (label, star) in fixture_stars() {
            let a200 = period_window_au(star.mass, 200.0);
            let in_window =
                |p: &ProtoPlanet| p.semi_major_axis < a200 && (1.0..=4.0).contains(&p.radius);
            let mut smalls = 0usize;
            let (mut pairs, mut pairs_below_floor) = (0usize, 0usize);
            for &seed in &seeds {
                let out = form_system(&star, seed).unwrap();
                smalls += out.planets.iter().filter(|p| in_window(p)).count();
                for w in out.planets.windows(2) {
                    if in_window(&w[0]) && in_window(&w[1]) {
                        pairs += 1;
                        let m1 = w[0].mass / M_SUN_IN_EARTH_MASSES;
                        let m2 = w[1].mass / M_SUN_IN_EARTH_MASSES;
                        let r_h = ((m1 + m2) / (3.0 * star.mass)).cbrt()
                            * 0.5
                            * (w[0].semi_major_axis + w[1].semi_major_axis);
                        let delta = (w[1].semi_major_axis - w[0].semi_major_axis) / r_h;
                        if delta < 8.0 {
                            pairs_below_floor += 1;
                        }
                    }
                }
            }
            let rate = smalls as f64 / n;
            per_star.push((label, rate));
            let (_, (lo, hi)) = bands.iter().find(|(b, _)| *b == label).expect("band");
            if !(*lo..=*hi).contains(&rate) {
                violations.push(format!(
                    "{label}: 1-4Re & P<200d occurrence {rate:.3}/star outside [{lo}, {hi}]"
                ));
            }
            if pair_floor_fixtures.contains(&label) && pairs < 50 {
                violations.push(format!(
                    "{label}: {pairs} adjacent in-window pairs < 50 — the facet-7 \
                     spacing benchmark window is unmeasurable"
                ));
            }
            if pairs_below_floor > 0 {
                violations.push(format!(
                    "{label}: {pairs_below_floor} in-window pairs below Delta = 8"
                ));
            }
        }
        let rate_of = |l: &str| per_star.iter().find(|(b, _)| *b == l).expect("measured").1;
        let (f, g, k) = (rate_of("f_star"), rate_of("g_dwarf"), rate_of("k_dwarf"));
        let (m, sol) = (rate_of("m_dwarf"), rate_of("sol"));
        if !(f < g && g < k) {
            violations.push(format!(
                "class trend inverted: f_star {f:.3} < g_dwarf {g:.3} < k_dwarf {k:.3} \
                 does not hold (discover §4: rising F→M)"
            ));
        }
        if m < 2.0 * sol {
            violations.push(format!("class trend: m_dwarf {m:.3} < 2x sol {sol:.3}"));
        }
        // Permanent measurement record (visible under --nocapture — the
        // WI 953 printed-evidence precedent).
        println!(
            "small-planet occurrence per star: {}",
            per_star
                .iter()
                .map(|(l, r)| format!("{l} {r:.3}"))
                .collect::<Vec<_>>()
                .join(", ")
        );
        assert!(
            violations.is_empty(),
            "small-planet contract violated (stop-and-consult, plan I-1 — never \
             retune silently):\n{}",
            violations.join("\n")
        );
    }

    /// I-4 metallicity-response contract (WI 953b; discover.md §2 Benchmark:
    /// `P(giant | [Fe/H]) ∝ 10^(β·[Fe/H])`, β canonical 2.0 with the
    /// inter-survey tolerance band **[1.2, 3.0]** — Fischer & Valenti 2005
    /// β = 2.0 / Johnson et al. 2010 β = 1.2 ± 0.2 / Reffert-lineage
    /// β = 3.0 ± 0.5 — valid over −0.5 ≲ [Fe/H] ≲ +0.5 for FGK hosts),
    /// asserted over pinned reduced grids in the benchmark-window spelling
    /// (≥ 0.3 M_Jup, a ≤ 3 AU) × the 512-seed corpus:
    ///
    /// - **k_dwarf@42 host** (the honest β instrument — its window contains
    ///   its whole giant zone, a_snow 0.72 AU, so the window response tracks
    ///   formation): 8-point grid [−0.1, +0.6] in 0.1-dex steps;
    ///   least-squares β of log₁₀(occurrence) over grid points with
    ///   occurrence in (0.5 %, 85 %) must land in [1.2, 3.0]. Full-grid
    ///   probe measurement 2.36; reduced-grid value re-measured at the
    ///   shipped spelling before pinning (code.md, slice B).
    /// - **sol host**: 11-point grid [−0.5, +0.5] in 0.1-dex steps —
    ///   occurrence > 0 at every grid point (no zero floor anywhere in the
    ///   benchmark validity window; the old cliff's hard floor is the
    ///   refuted shape) and max adjacent-step ≤ 10 percentage points
    ///   (smoothness; the old cliff's signature 0.05-dex steps were ~17).
    ///   The sol-host fitted β ≈ 0.5 is deliberately NOT asserted — the
    ///   ≤ 3 AU window samples only the inner tail of a 3–30 AU giant
    ///   population (candidate-5-entangled, plan Remaining Unknowns); the
    ///   k-host carries the in-band β contract.
    ///
    /// Grid literals are pinned; the 0.05-dex full sweeps live report-side
    /// in `reality_audit_report`. Failure is stop-and-consult (plan I-4).
    #[test]
    fn metallicity_response_is_smooth_and_in_band_over_the_window_grids() {
        const K_GRID: [f64; 8] = [-0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6];
        const SOL_GRID: [f64; 11] = [-0.5, -0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5];
        let seeds = property_corpus();
        let n = seeds.len() as f64;
        let window_occ = |host: &StarDefinition, feh: f64| -> f64 {
            let mut star = host.clone();
            star.metallicity = feh;
            let mut sys = 0usize;
            for &seed in &seeds {
                let out = form_system(&star, seed).unwrap();
                if out
                    .planets
                    .iter()
                    .any(|p| p.mass >= GIANT_MIN_ME && p.semi_major_axis <= 3.0)
                {
                    sys += 1;
                }
            }
            100.0 * sys as f64 / n
        };
        // k-host β fit over the unsaturated window (0.5 %, 85 %).
        let k_host = embedded_star("k_dwarf").resample(42).expect("sampled");
        let pts: Vec<(f64, f64)> = K_GRID
            .iter()
            .map(|&f| (f, window_occ(&k_host, f)))
            .collect();
        let usable: Vec<(f64, f64)> = pts
            .iter()
            .filter(|&&(_, pct)| pct > 0.5 && pct < 85.0)
            .map(|&(feh, pct)| (feh, (pct / 100.0).log10()))
            .collect();
        assert!(
            usable.len() >= 3,
            "k-host window response unmeasurable: {} usable grid points of {pts:?}",
            usable.len()
        );
        let nn = usable.len() as f64;
        let sx: f64 = usable.iter().map(|&(x, _)| x).sum();
        let sy: f64 = usable.iter().map(|&(_, y)| y).sum();
        let sxx: f64 = usable.iter().map(|&(x, _)| x * x).sum();
        let sxy: f64 = usable.iter().map(|&(x, y)| x * y).sum();
        let beta = (nn * sxy - sx * sy) / (nn * sxx - sx * sx);
        println!(
            "k-host reduced-grid window beta = {beta:.3} over {} usable points; grid {pts:?}",
            usable.len()
        );
        assert!(
            (1.2..=3.0).contains(&beta),
            "k-host window β {beta:.2} outside the discover §2 band [1.2, 3.0] \
             (points {pts:?}) — stop-and-consult, never retune silently"
        );
        // sol-host: no zero floor + smoothness over the validity window.
        let sol = embedded_star("sol").star;
        let sol_pts: Vec<(f64, f64)> = SOL_GRID.iter().map(|&f| (f, window_occ(&sol, f))).collect();
        for &(feh, pct) in &sol_pts {
            assert!(
                pct > 0.0,
                "sol-host window occurrence has a zero floor at [Fe/H] = {feh:+.1} \
                 (sub-solar giants are rare but present — discover §2)"
            );
        }
        for w in sol_pts.windows(2) {
            let step = (w[1].1 - w[0].1).abs();
            assert!(
                step <= 10.0,
                "sol-host adjacent-step {step:.1} points from {:+.1} to {:+.1} \
                 exceeds the 10-point smoothness bound",
                w[0].0,
                w[1].0
            );
        }
    }

    /// §D habitability probe (WI 949, owner-requested; dev tool, run
    /// explicitly with --nocapture): per fixture, the habitable-system
    /// fraction ([`is_habitable`]) over the pinned 16-seed spot-check list —
    /// **the first 16 seeds of the §G property corpus** (0, `u64::MAX`, then
    /// the first 14 splitmix64 outputs from base `0xD01E_ACC2_0000_0945`) —
    /// and over the full 512-seed corpus, plus the stripping diagnostic
    /// (non-giant in HZ ignoring stripping). Statistical honesty: at n = 16
    /// a 50 % fraction carries ≈ ±12.5-percentage-point binomial noise
    /// (σ = √(p(1−p)/16)); the 512-seed numbers (≈ ±2.2 points) are the
    /// statistically meaningful ones — the 16-seed table is the owner's
    /// requested spot-check.
    #[test]
    #[ignore = "habitability probe; run explicitly with --nocapture"]
    fn habitability_report() {
        let seeds = property_corpus();
        let n = seeds.len() as f64;
        let (mut all16, mut all512) = (0usize, 0usize);
        for (label, star) in fixture_stars() {
            let (mut hab16, mut hab512, mut hz512) = (0usize, 0usize, 0usize);
            for (i, &seed) in seeds.iter().enumerate() {
                let out = form_system(&star, seed).unwrap();
                if is_habitable(&star, &out) {
                    hab512 += 1;
                    if i < 16 {
                        hab16 += 1;
                    }
                }
                if has_hz_non_giant(&star, &out) {
                    hz512 += 1;
                }
            }
            all16 += hab16;
            all512 += hab512;
            println!(
                "{label}: habitable 16-seed {hab16}/16 ({:.1}%), 512-seed {:.1}%, \
                 hz-non-giant-any 512-seed {:.1}%",
                100.0 * hab16 as f64 / 16.0,
                100.0 * hab512 as f64 / n,
                100.0 * hz512 as f64 / n,
            );
        }
        println!(
            "overall: habitable 16-seed {all16}/96 ({:.1}%), 512-seed {:.1}%",
            100.0 * all16 as f64 / 96.0,
            100.0 * all512 as f64 / (6.0 * n),
        );
    }

    /// Calibration probe (dev tool, run explicitly with --nocapture):
    /// prints the §I envelope statistics for the current constants.
    #[test]
    #[ignore = "calibration probe; run explicitly with --nocapture"]
    fn calibration_report() {
        for (label, star) in fixture_stars() {
            let mut rng = Rng::new(0xD01E_ACC2_0000_0945);
            let mut seeds: Vec<u64> = vec![0, u64::MAX];
            seeds.extend((0..510).map(|_| rng.next_u64()));
            let n = seeds.len() as f64;
            let (mut total, mut in_1_20, mut giants, mut empty) = (0usize, 0usize, 0usize, 0usize);
            let (mut inner_giant, mut max_mass, mut counts) = (0usize, 0.0f64, Vec::new());
            let (mut ratio_sum, mut ratio_n) = (0.0f64, 0usize);
            let (mut giant_a, mut rocky_a) = ((0.0, 0usize), (0.0, 0usize));
            // WI 949 §D.3: the habitability metric reports permanently, so
            // every future law change surfaces it automatically.
            let (mut habitable, mut hz_any) = (0usize, 0usize);
            let a_snow = snow_line(star.luminosity.sqrt());
            for &seed in &seeds {
                let out = form_system(&star, seed).unwrap();
                if is_habitable(&star, &out) {
                    habitable += 1;
                }
                if has_hz_non_giant(&star, &out) {
                    hz_any += 1;
                }
                let c = out.planets.len();
                total += c;
                counts.push(c);
                if (1..=20).contains(&c) {
                    in_1_20 += 1;
                }
                if c == 0 {
                    empty += 1;
                }
                if out
                    .planets
                    .iter()
                    .any(|p| p.class == CompositionClass::GasGiant)
                {
                    giants += 1;
                }
                for p in &out.planets {
                    if p.class == CompositionClass::GasGiant
                        && !p.migrated
                        && p.semi_major_axis < 0.5 * a_snow
                    {
                        inner_giant += 1;
                    }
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
                    ratio_sum += w[1].semi_major_axis / w[0].semi_major_axis;
                    ratio_n += 1;
                }
                let tm: f64 = out
                    .planets
                    .iter()
                    .map(|p| p.mass / M_SUN_IN_EARTH_MASSES)
                    .sum();
                max_mass = max_mass.max(tm);
            }
            counts.sort_unstable();
            println!(
                "{label}: mean count {:.2} (min {} med {} max {}), in[1,20] {:.1}%, \
                 giants {:.1}%, empty {:.1}%, inner-giant violations {}, max mass {:.5} M☉, \
                 mean spacing ratio {:.2}, mean giant a {:.2}, mean rocky a {:.2}, a_snow {:.2}, \
                 habitable {:.1}%, hz-non-giant-any {:.1}%",
                total as f64 / n,
                counts[0],
                counts[counts.len() / 2],
                counts[counts.len() - 1],
                100.0 * in_1_20 as f64 / n,
                100.0 * giants as f64 / n,
                100.0 * empty as f64 / n,
                inner_giant,
                max_mass,
                ratio_sum / ratio_n.max(1) as f64,
                if giant_a.1 > 0 {
                    giant_a.0 / giant_a.1 as f64
                } else {
                    -1.0
                },
                if rocky_a.1 > 0 {
                    rocky_a.0 / rocky_a.1 as f64
                } else {
                    -1.0
                },
                a_snow,
                100.0 * habitable as f64 / n,
                100.0 * hz_any as f64 / n,
            );
        }
    }

    // =======================================================================
    // WI 952 reality audit — report-only probe machinery.
    //
    // Everything below measures engine demographics against the discover.md
    // observational benchmarks (docs/pending/952-…/discover.md). Report-only
    // (plan I-3): nothing here asserts a band; the probe prints, the durable
    // judgment lives in docs/projects/sounding/worldbuilding/reality-audit.md.
    // Deterministic (plan I-2): pinned corpora only — the §G 512-seed
    // property corpus × `fixture_stars()`, plus pinned [Fe/H] grids on pinned
    // fixture clones. Test-side libm (`powf`/`ln`/`cbrt`) is fine per the
    // source-scan exemption.
    // =======================================================================

    /// Earth masses per Jupiter mass (the `mass_radius` Jupiter-anchor
    /// literal) — benchmark mass windows are stated in M_Jup.
    const M_JUP_EARTH: f64 = 317.8;
    /// Benchmark giant floor: 0.3 M_Jup = 95.34 M⊕.
    const GIANT_MIN_ME: f64 = 0.3 * M_JUP_EARTH;
    /// Benchmark giant ceiling for the mass-function fit: 10 M_Jup.
    const GIANT_MAX_ME: f64 = 10.0 * M_JUP_EARTH;

    /// Kepler's third law in solar units (spelled once, printed with the
    /// report so the windows are auditable): `a = (M★ · P_yr²)^(1/3)` AU.
    fn period_window_au(m_star: f64, p_days: f64) -> f64 {
        let p_yr = p_days / 365.25;
        (m_star * p_yr * p_yr).cbrt()
    }

    /// Histogram bin index for ascending `edges`: bin 0 is `< edges[0]`,
    /// bin `edges.len()` is `≥ edges[last]`.
    fn bin_index(edges: &[f64], x: f64) -> usize {
        edges.iter().position(|&e| x < e).unwrap_or(edges.len())
    }

    /// Render a histogram with its bin labels (deterministic formatting).
    fn hist_line(edges: &[f64], counts: &[usize]) -> String {
        let mut parts = Vec::with_capacity(counts.len());
        for (i, &c) in counts.iter().enumerate() {
            let label = if i == 0 {
                format!("<{}", edges[0])
            } else if i == edges.len() {
                format!(">={}", edges[edges.len() - 1])
            } else {
                format!("{}-{}", edges[i - 1], edges[i])
            };
            parts.push(format!("{label}:{c}"));
        }
        parts.join(" ")
    }

    /// Facet-8 MLE: the exponent `α` of the truncated power law
    /// `dN/dlnM ∝ M^α` on `[lo, hi]` (M_Jup units — α is scale-invariant),
    /// by golden-section maximization of the exact log-likelihood
    /// `ℓ(α) = α·Σln m − n·ln Z(α)`, `Z(α) = (hi^α − lo^α)/α` (`ln(hi/lo)`
    /// at α = 0). Fixed 200 iterations on α ∈ [−6, 6] — deterministic.
    fn giant_mass_mle(masses_mjup: &[f64], lo: f64, hi: f64) -> f64 {
        let sum_ln: f64 = masses_mjup.iter().map(|m| m.ln()).sum();
        let n = masses_mjup.len() as f64;
        let ll = |alpha: f64| -> f64 {
            let z = if alpha.abs() < 1e-9 {
                (hi / lo).ln()
            } else {
                (hi.powf(alpha) - lo.powf(alpha)) / alpha
            };
            alpha * sum_ln - n * z.ln()
        };
        let phi = 0.5 * (5.0f64.sqrt() - 1.0);
        let (mut a, mut b) = (-6.0f64, 6.0f64);
        for _ in 0..200 {
            let c = b - phi * (b - a);
            let d = a + phi * (b - a);
            if ll(c) > ll(d) {
                b = d;
            } else {
                a = c;
            }
        }
        0.5 * (a + b)
    }

    /// Facet-2 effective β: least-squares slope of `log10(occurrence)` vs
    /// [Fe/H] over the unsaturated grid points only (0 % < occ < 100 % —
    /// the plan's fit-validity gate). Returns `(β, n_points, feh_lo,
    /// feh_hi)`, or `None` when fewer than two unsaturated points exist.
    fn effective_beta(points: &[(f64, f64)]) -> Option<(f64, usize, f64, f64)> {
        let usable: Vec<(f64, f64)> = points
            .iter()
            .filter(|&&(_, pct)| pct > 0.0 && pct < 100.0)
            .map(|&(feh, pct)| (feh, (pct / 100.0).log10()))
            .collect();
        if usable.len() < 2 {
            return None;
        }
        let n = usable.len() as f64;
        let sx: f64 = usable.iter().map(|&(x, _)| x).sum();
        let sy: f64 = usable.iter().map(|&(_, y)| y).sum();
        let sxx: f64 = usable.iter().map(|&(x, _)| x * x).sum();
        let sxy: f64 = usable.iter().map(|&(x, y)| x * y).sum();
        let beta = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        let lo = usable.iter().map(|&(x, _)| x).fold(f64::INFINITY, f64::min);
        let hi = usable
            .iter()
            .map(|&(x, _)| x)
            .fold(f64::NEG_INFINITY, f64::max);
        Some((beta, usable.len(), lo, hi))
    }

    /// One fixture's full facet sweep over the pinned corpus (facets 1 and
    /// 3–11; facet 2 is the swept-corpus probe below; facet 12 is untestable
    /// — recorded in the report, nothing to measure).
    #[allow(clippy::too_many_lines)]
    fn audit_fixture(label: &str, star: &StarDefinition, seeds: &[u64]) {
        let n_sys = seeds.len() as f64;
        let sqrt_l = star.luminosity.sqrt();
        let a_snow = snow_line(sqrt_l);
        let a10 = period_window_au(star.mass, 10.0);
        let a200 = period_window_au(star.mass, 200.0);
        let a400 = period_window_au(star.mass, 400.0);
        let a2000 = period_window_au(star.mass, 2000.0);
        println!(
            "\n--- {label}: M*={:.3} Msun, L={:.4} Lsun, a_snow={a_snow:.2} AU, \
             HZ=[{:.3}, {:.3}] AU",
            star.mass, star.luminosity, star.habitable_zone_inner, star.habitable_zone_outer,
        );
        println!(
            "    period windows (a = (M*.P_yr^2)^(1/3)): P<10d => a<{a10:.4} AU, \
             P<200d => a<{a200:.3}, P<400d => a<{a400:.3}, P<2000d => a<{a2000:.3}"
        );

        // Pinned bin edges (report-only literals).
        let a_edges = [0.3, 1.0, 3.0, 10.0, 30.0];
        let delta_edges = [8.0, 10.0, 15.0, 20.0, 30.0, 40.0];
        let pr_edges = [1.3, 1.5, 2.3, 3.0, 4.0];
        let e_edges = [0.05, 0.10, 0.15, 0.20, 0.25];
        let s_edges = [0.1, 1.0, 10.0, 100.0];

        // Accumulators.
        let (mut class_giant_sys, mut window_giant_sys) = (0usize, 0usize);
        let mut cls_window_planets = 0usize; // >=0.3 MJup at 2-8 AU
        let mut mult_hist = [0usize; 17]; // raw multiplicity 0..=15, 16+
        let mut total_planets = 0usize;
        let (mut n_r1_p400, mut n_small_p200) = (0usize, 0usize);
        let (mut n_small_lo, mut n_small_hi) = (0usize, 0usize); // 1-2.8 / 2.8-4 Re
        let mut giant_a_hist = [[0usize; 6]; 2]; // [unmigrated, migrated] x a bins
        let mut giant_al_hist = [[0usize; 6]; 2]; // same, a/sqrt(L)
        let mut hj_sys = 0usize;
        let (mut giants_total, mut giants_migrated) = (0usize, 0usize);
        let (mut delta_all, mut delta_win) = ([0usize; 7], [0usize; 7]);
        let (mut pr_all, mut pr_win) = ([0usize; 6], [0usize; 6]);
        let (mut pairs_all, mut pairs_win) = (0usize, 0usize);
        let mut giant_masses_mjup: Vec<f64> = Vec::new();
        let mut giants_in_p2000 = 0usize;
        // WI 953b side-effect instrumentation (candidate-3/5 mirror — plan
        // §Slice B evidence pack): largest single planet + super-Jovian tail.
        let mut max_planet_me = 0.0f64;
        let mut super_jovian = 0usize; // > 13 MJup = 4131.4 Me
        let (mut e_g_sum, mut e_g_n) = (0.0f64, 0usize);
        let (mut e_s_sum, mut e_s_n) = (0.0f64, 0usize);
        let (mut e_w_sum, mut e_w_n) = (0.0f64, 0usize);
        let (mut e_hist_g, mut e_hist_s) = ([0usize; 6], [0usize; 6]);
        let mut strip_bins = [(0usize, 0usize); 5]; // (stripped, total) per S bin
        let (mut hz_ng, mut hz_ng_stripped) = (0usize, 0usize);
        let mut eta_planets = 0usize;
        let mut habitable = 0usize;

        for &seed in seeds {
            let out = form_system(star, seed).unwrap();
            let c = out.planets.len();
            total_planets += c;
            mult_hist[c.min(16)] += 1;
            if is_habitable(star, &out) {
                habitable += 1;
            }
            let (mut has_class_giant, mut has_window_giant, mut has_hj) = (false, false, false);
            for p in &out.planets {
                let a = p.semi_major_axis;
                let in_p200 = a < a200;
                max_planet_me = max_planet_me.max(p.mass);
                if p.mass > 13.0 * M_JUP_EARTH {
                    super_jovian += 1;
                }
                // F1 spellings.
                if p.class == CompositionClass::GasGiant {
                    has_class_giant = true;
                    giants_total += 1;
                    if p.migrated {
                        giants_migrated += 1;
                    }
                    let row = usize::from(p.migrated);
                    giant_a_hist[row][bin_index(&a_edges, a)] += 1;
                    giant_al_hist[row][bin_index(&a_edges, a / sqrt_l)] += 1;
                }
                if p.mass >= GIANT_MIN_ME {
                    if a <= 3.0 {
                        has_window_giant = true;
                    }
                    if (2.0..=8.0).contains(&a) {
                        cls_window_planets += 1;
                    }
                    if a < a10 {
                        has_hj = true;
                    }
                    if p.mass <= GIANT_MAX_ME {
                        giant_masses_mjup.push(p.mass / M_JUP_EARTH);
                        if a < a2000 {
                            giants_in_p2000 += 1;
                        }
                    }
                }
                // F3/F4 small-planet windows.
                if p.radius >= 1.0 && a < a400 {
                    n_r1_p400 += 1;
                }
                if (1.0..=4.0).contains(&p.radius) && in_p200 {
                    n_small_p200 += 1;
                    if p.radius < 2.8 {
                        n_small_lo += 1;
                    } else {
                        n_small_hi += 1;
                    }
                }
                // F9 eccentricities.
                if p.class == CompositionClass::GasGiant {
                    e_g_sum += p.eccentricity;
                    e_g_n += 1;
                    e_hist_g[bin_index(&e_edges, p.eccentricity)] += 1;
                } else {
                    e_s_sum += p.eccentricity;
                    e_s_n += 1;
                    e_hist_s[bin_index(&e_edges, p.eccentricity)] += 1;
                }
                if (1.0..=4.0).contains(&p.radius) && in_p200 {
                    e_w_sum += p.eccentricity;
                    e_w_n += 1;
                }
                // F10 stripping vs insolation (non-giants).
                if p.class != CompositionClass::GasGiant {
                    let s = star.luminosity / (a * a);
                    let bin = bin_index(&s_edges, s);
                    strip_bins[bin].1 += 1;
                    if p.atmosphere_stripped {
                        strip_bins[bin].0 += 1;
                    }
                    if a >= star.habitable_zone_inner && a <= star.habitable_zone_outer {
                        hz_ng += 1;
                        if p.atmosphere_stripped {
                            hz_ng_stripped += 1;
                        }
                    }
                }
                // F11 eta-Earth window (occurrence — stripping ignored).
                if (0.5..=1.5).contains(&p.radius)
                    && a >= star.habitable_zone_inner
                    && a <= star.habitable_zone_outer
                {
                    eta_planets += 1;
                }
            }
            if has_class_giant {
                class_giant_sys += 1;
            }
            if has_window_giant {
                window_giant_sys += 1;
            }
            if has_hj {
                hj_sys += 1;
            }
            // F7 adjacent pairs (list is a-sorted).
            for w in out.planets.windows(2) {
                let (p1, p2) = (&w[0], &w[1]);
                let (a1, a2) = (p1.semi_major_axis, p2.semi_major_axis);
                let m1 = p1.mass / M_SUN_IN_EARTH_MASSES;
                let m2 = p2.mass / M_SUN_IN_EARTH_MASSES;
                let r_h = ((m1 + m2) / (3.0 * star.mass)).cbrt() * 0.5 * (a1 + a2);
                let delta = (a2 - a1) / r_h;
                let pr = (a2 / a1).powf(1.5);
                pairs_all += 1;
                delta_all[bin_index(&delta_edges, delta)] += 1;
                pr_all[bin_index(&pr_edges, pr)] += 1;
                let in_window =
                    |p: &ProtoPlanet| p.semi_major_axis < a200 && (1.0..=4.0).contains(&p.radius);
                if in_window(p1) && in_window(p2) {
                    pairs_win += 1;
                    delta_win[bin_index(&delta_edges, delta)] += 1;
                    pr_win[bin_index(&pr_edges, pr)] += 1;
                }
            }
        }

        println!(
            "F1 {label}: class-giant-bearing {:.1}%, window-giant-bearing (>=0.3MJup, a<=3AU) \
             {:.1}%, CLS-window (>=0.3MJup, 2-8AU) {:.1} planets/100 stars",
            100.0 * class_giant_sys as f64 / n_sys,
            100.0 * window_giant_sys as f64 / n_sys,
            100.0 * cls_window_planets as f64 / n_sys,
        );
        let mult = mult_hist
            .iter()
            .enumerate()
            .map(|(i, &c)| {
                if i == 16 {
                    format!("16+:{c}")
                } else {
                    format!("{i}:{c}")
                }
            })
            .collect::<Vec<_>>()
            .join(" ");
        println!(
            "F3 {label}: mean multiplicity {:.2}; hist {mult}; per-star R>=1Re&P<400d {:.3}; \
             per-star 1-4Re&P<200d {:.3}",
            total_planets as f64 / n_sys,
            n_r1_p400 as f64 / n_sys,
            n_small_p200 as f64 / n_sys,
        );
        println!(
            "F4 {label}: 1-4Re&P<200d {:.3}/star (1-2.8Re {:.3}, 2.8-4Re {:.3})",
            n_small_p200 as f64 / n_sys,
            n_small_lo as f64 / n_sys,
            n_small_hi as f64 / n_sys,
        );
        println!(
            "F5 {label}: giant a hist (AU) unmigrated [{}] migrated [{}]",
            hist_line(&a_edges, &giant_a_hist[0]),
            hist_line(&a_edges, &giant_a_hist[1]),
        );
        println!(
            "F5 {label}: giant a/sqrtL hist unmigrated [{}] migrated [{}]",
            hist_line(&a_edges, &giant_al_hist[0]),
            hist_line(&a_edges, &giant_al_hist[1]),
        );
        println!(
            "F6 {label}: hot-Jupiter systems (>=0.3MJup, P<10d) {:.2}%; migrated giants \
             {giants_migrated}/{giants_total} ({:.1}%)",
            100.0 * hj_sys as f64 / n_sys,
            100.0 * giants_migrated as f64 / (giants_total.max(1)) as f64,
        );
        println!(
            "F7 {label}: all pairs n={pairs_all}: Delta [{}]; PR [{}]",
            hist_line(&delta_edges, &delta_all),
            hist_line(&pr_edges, &pr_all),
        );
        println!(
            "F7 {label}: in-window pairs (both P<200d & 1-4Re) n={pairs_win}: Delta [{}]; \
             PR [{}]",
            hist_line(&delta_edges, &delta_win),
            hist_line(&pr_edges, &pr_win),
        );
        let n_gm = giant_masses_mjup.len();
        if n_gm >= 100 {
            let alpha = giant_mass_mle(&giant_masses_mjup, 0.3, 10.0);
            println!(
                "F8 {label}: giants 0.3-10MJup n={n_gm}, MLE alpha={alpha:.2} \
                 (dN/dlnM ~ M^alpha); in-window (P<2000d) n={giants_in_p2000}"
            );
        } else {
            println!(
                "F8 {label}: giants 0.3-10MJup n={n_gm} < 100 — unmeasurable (fit gate); \
                 in-window (P<2000d) n={giants_in_p2000}"
            );
        }
        println!(
            "F8+ {label}: largest planet {max_planet_me:.0} Me ({:.1} MJup); \
             super-Jovian (>13 MJup) n={super_jovian} (candidate-3/5 side-effect record)",
            max_planet_me / M_JUP_EARTH,
        );
        println!(
            "F9 {label}: mean e non-giant {:.4} (n={e_s_n}), giant {:.4} (n={e_g_n}); \
             hist non-giant [{}], giant [{}]; in-window (1-4Re, P<200d) mean e {:.4} (n={e_w_n})",
            e_s_sum / (e_s_n.max(1)) as f64,
            e_g_sum / (e_g_n.max(1)) as f64,
            hist_line(&e_edges, &e_hist_s),
            hist_line(&e_edges, &e_hist_g),
            e_w_sum / (e_w_n.max(1)) as f64,
        );
        let strip = strip_bins
            .iter()
            .enumerate()
            .map(|(i, &(s, t))| {
                let lab = match i {
                    0 => "S<0.1",
                    1 => "0.1-1",
                    2 => "1-10",
                    3 => "10-100",
                    _ => "S>=100",
                };
                format!("{lab}: {s}/{t}")
            })
            .collect::<Vec<_>>()
            .join(", ");
        println!(
            "F10 {label}: non-giant stripped/total by insolation (solar constants): {strip}; \
             HZ non-giants stripped {hz_ng_stripped}/{hz_ng}"
        );
        println!(
            "F11 {label}: eta-Earth window (0.5-1.5Re in HZ, stripping ignored) {:.4}/star; \
             habitable (stripped-excluded) {:.1}%",
            eta_planets as f64 / n_sys,
            100.0 * habitable as f64 / n_sys,
        );
    }

    /// Facet 2: giant occurrence vs metallicity over pinned [Fe/H] grids on
    /// pinned fixture clones (only `metallicity` replaced — the
    /// `disc_mass_factor_anchors` clone pattern; mass/L fixed, so the
    /// response is isolated). Grid literals stay inside the `validate`
    /// domain [−2.0, +0.6]. WI 953b: the fine (0.05-dex) sweeps run on the
    /// two honest instruments — the sol host (benchmark validity window
    /// ±0.5, discover §2) and the k host (whose ≤ 3 AU window contains its
    /// whole giant zone, making it the honest β instrument) — while the
    /// m host is recorded honestly as unmeasurable-in-window (no m-host
    /// giants exist under honest classification). Report-side only; the
    /// asserting layer is `metallicity_response_is_smooth_and_in_band_
    /// over_the_window_grids` (0.1-dex contract grids).
    fn audit_metallicity_sweep(seeds: &[u64]) {
        // m-host (WI 953b): giants are gone entirely under honest classing —
        // recorded honestly as unmeasurable-in-window; 0.1-dex coverage of
        // the domain suffices for the record.
        const M_GRID: [f64; 12] = [
            -0.5, -0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6,
        ];
        // 0.05-dex steps across the k-host unsaturated window under the
        // WI 953b law [−0.10, +0.60] (the contract's 0.1-dex grid is the
        // asserting layer; this is the corroborating fine sweep).
        const K_GRID: [f64; 15] = [
            -0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55,
            0.60,
        ];
        // 0.05-dex steps across the sol-host benchmark validity window
        // (discover §2: −0.5 ≲ [Fe/H] ≲ +0.5) plus the +0.6 domain edge.
        const SOL_GRID: [f64; 23] = [
            -0.50, -0.45, -0.40, -0.35, -0.30, -0.25, -0.20, -0.15, -0.10, -0.05, 0.0, 0.05, 0.10,
            0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60,
        ];
        println!(
            "\n--- F2 metallicity sweep (512-seed corpus per grid point; class = engine \
             GasGiant-bearing %, window = >=0.3MJup & a<=3AU %)"
        );
        let sol_host = embedded_star("sol").star;
        let m_host = embedded_star("m_dwarf").resample(42).expect("sampled");
        let k_host = embedded_star("k_dwarf").resample(42).expect("sampled");
        let hosts: [(&str, &StarDefinition, &[f64]); 3] = [
            ("sol-host", &sol_host, &SOL_GRID),
            ("m_dwarf@42-host", &m_host, &M_GRID),
            ("k_dwarf@42-host", &k_host, &K_GRID),
        ];
        for (label, host, grid) in hosts {
            println!(
                "F2 {label}: mass {:.3} Msun, L {:.4} Lsun, native [Fe/H] {:+.3}",
                host.mass, host.luminosity, host.metallicity
            );
            let mut class_pts: Vec<(f64, f64)> = Vec::new();
            let mut window_pts: Vec<(f64, f64)> = Vec::new();
            for &feh in grid {
                let mut star = host.clone();
                star.metallicity = feh;
                let (mut class_sys, mut window_sys) = (0usize, 0usize);
                for &seed in seeds {
                    let out = form_system(&star, seed).unwrap();
                    if out
                        .planets
                        .iter()
                        .any(|p| p.class == CompositionClass::GasGiant)
                    {
                        class_sys += 1;
                    }
                    if out
                        .planets
                        .iter()
                        .any(|p| p.mass >= GIANT_MIN_ME && p.semi_major_axis <= 3.0)
                    {
                        window_sys += 1;
                    }
                }
                let cp = 100.0 * class_sys as f64 / seeds.len() as f64;
                let wp = 100.0 * window_sys as f64 / seeds.len() as f64;
                println!("F2 {label} [Fe/H]={feh:+.2}: class {cp:.1}%, window {wp:.1}%");
                class_pts.push((feh, cp));
                window_pts.push((feh, wp));
            }
            for (kind, pts) in [("class", &class_pts), ("window", &window_pts)] {
                match effective_beta(pts) {
                    Some((beta, n, lo, hi)) => println!(
                        "F2 {label} effective beta ({kind}) = {beta:.2} over unsaturated \
                         [{lo:+.2}, {hi:+.2}] dex (n={n} grid points)"
                    ),
                    None => println!(
                        "F2 {label} effective beta ({kind}): unmeasurable — fewer than two \
                         unsaturated grid points"
                    ),
                }
            }
        }
    }

    /// WI 952 reality-audit probe (dev tool, run explicitly with
    /// --nocapture): prints every §B facet statistic per fixture over the
    /// 512-seed §G property corpus, plus the facet-2 metallicity-swept
    /// corpora. Report-only — the durable, severity-ranked judgment lives in
    /// docs/projects/sounding/worldbuilding/reality-audit.md.
    #[test]
    #[ignore = "WI 952 reality-audit probe; run explicitly with --nocapture"]
    fn reality_audit_report() {
        println!(
            "=== WI 952 reality audit: 512-seed property corpus x fixture_stars() ===\n\
             mass windows: 0.3 MJup = {GIANT_MIN_ME} Me, 10 MJup = {GIANT_MAX_ME} Me \
             (317.8 Me/MJup); period windows per fixture below"
        );
        let seeds = property_corpus();
        for (label, star) in fixture_stars() {
            audit_fixture(label, &star, &seeds);
        }
        audit_metallicity_sweep(&seeds);
    }
}
