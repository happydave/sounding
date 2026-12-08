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
mod tests;
