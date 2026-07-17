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
//! ops, literals. Fractional dyadic powers are nested-sqrt chains; the three
//! transcendental capabilities (`det_exp`, `det_cbrt`, `pow_u`) and the
//! Rayleigh quantile live in [`crate::formation_math`], all fixed-sequence.
//! Randomness flows exclusively from `child_seed(system_seed, tag)` streams
//! (single-purpose, first-draw — the shipped pin semantics); the tag family
//! (`formation/nucleus/<i>/a|e`, `formation/post/ecc/<j>`,
//! `formation/post/migrate-select|dist/<j>`) is an output contract pinned by
//! literal-canary tests. Changing any tag, cap, constant, or the pipeline
//! order is a deliberate `FORMATION_OUTPUT_VERSION` break
//! (`crate::formation_digest`).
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
use crate::formation_math::{det_cbrt, det_exp, pow_u, rayleigh_ecc};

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
/// Dole's critical-mass coefficient `B` (M☉): `M_crit = B·√L·q_n^(−¾)`
/// (WI 947). `B` is a solar calibration of the capture threshold against the
/// solar nebula's mass scale; the disc normalization scales zone masses ∝ √L
/// at fixed normalized radius, so the threshold carries the same `√L` factor
/// — the capture boundary then tracks the snow line for every luminosity.
const CRITICAL_MASS_B: f64 = 1.2e-5;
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

/// Composition class, judged at formation location (plan §B.5/§B.8):
/// gas-giant classification is permanent (survives migration); non-giants
/// are rocky inside the snow line, icy at/beyond it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompositionClass {
    /// Non-giant formed inside the snow line.
    Rocky,
    /// Non-giant formed at/beyond the snow line.
    Icy,
    /// Exceeded `M_crit` during accretion (captures gas); permanent.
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
    /// Composition class (formation-location judgment).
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

/// Dole's critical mass, luminosity-scaled (945 §B.5 as amended by WI 947):
/// `M_crit = B·√L·q_n^(−¾)` with `q_n` the luminosity-normalized perihelion;
/// `q^¾ = √q·√√q`. The `√L` factor carries the disc normalization — dust/gas
/// mass at fixed normalized radius scales ∝ √L (`Disc::new`), so scaling the
/// capture threshold by the same factor restores scale invariance of the
/// accretion problem in the normalized frame and the capture boundary tracks
/// the `2.7·√L` snow line for every in-domain luminosity (bright stars no
/// longer open a gas-capture window inside their snow line). At `√L = 1`
/// (sol, L exactly 1) the factor is a bit-exact identity. One extra IEEE
/// multiply — determinism posture (C2) unchanged.
pub(crate) fn critical_mass(a: f64, e: f64, sqrt_l: f64) -> f64 {
    let q_n = a * (1.0 - e) / sqrt_l;
    CRITICAL_MASS_B * sqrt_l / (q_n.sqrt() * q_n.sqrt().sqrt())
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
    /// `ρ(mid)·width` dust with `ρ(r) = A_eff·exp(−α·(r/√L)^(1/3))` (plan
    /// §B.1) and `K×` that in gas.
    fn new(inner: f64, outer: f64, a_eff: f64, sqrt_l: f64) -> Disc {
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
        for i in 0..N_CELLS {
            let mid = 0.5 * (edges[i] + edges[i + 1]);
            let width = edges[i + 1] - edges[i];
            let rho = a_eff * det_exp(-DUST_ALPHA * det_cbrt(mid / sqrt_l));
            let m = rho * width;
            mids.push(mid);
            dust.push(m);
            gas.push(GAS_DUST_RATIO * m);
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
    // §B.1: metallicity scales the dust coefficient — the dex-to-linear map
    // through the deterministic exp (the star_derive.rs promise closed).
    let a_eff = DUST_COEFF * det_exp(star.metallicity * LN_10);
    let r_inner = DISC_INNER * sqrt_l;
    let r_outer = DISC_OUTER * sqrt_l;
    let mut disc = Disc::new(r_inner, r_outer, a_eff, sqrt_l);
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

    // (1) sort by a ascending (stable), assign classes.
    bodies.sort_by(|x, y| x.a.partial_cmp(&y.a).expect("finite semi-major axes"));
    let mut planets: Vec<Proto> = bodies
        .iter()
        .map(|b| Proto {
            a: b.a,
            e: b.e,
            mass_solar: b.mass,
            class: if b.supercritical {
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

/// Merged composition class (§B.6/§C.4): gas-giant if either constituent
/// was (permanent); otherwise re-judged at the merged location against the
/// snow line (the §B.8 rule applied to the merged body — see code.md).
fn merge_class(p: &Proto, q: &Proto, a_snow: f64) -> CompositionClass {
    if p.class == CompositionClass::GasGiant || q.class == CompositionClass::GasGiant {
        CompositionClass::GasGiant
    } else {
        let total = p.mass_solar + q.mass_solar;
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
    /// dex floor, tiny luminosity): its whole disc holds less dust than the
    /// nucleus discard floor, so every injection is discarded — the
    /// zero-planet edge case, valid output, not an error.
    fn starved_star() -> StarDefinition {
        StarDefinition {
            name: "starved".to_string(),
            mass: 0.08,
            age: 1.0,
            metallicity: -2.0,
            seed: None,
            luminosity: 1e-4,
            effective_temperature: 2300.0,
            radius: 0.1,
            main_sequence_lifetime: 100.0,
            stage: StellarStage::MainSequence,
            habitable_zone_inner: 0.0095,
            habitable_zone_outer: 0.0137,
        }
    }

    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / a.abs().max(b.abs())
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
        for (a, e, l) in [
            (0.3_f64, 0.0_f64, 1.0_f64),
            (1.0, 0.07, 1.0),
            (30.0, 0.5, 4.0),
        ] {
            let q = a * (1.0 - e) / l.sqrt();
            let expected = CRITICAL_MASS_B * l.sqrt() * q.powf(-0.75);
            assert!(rel(critical_mass(a, e, l.sqrt()), expected) <= 1e-9);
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
    }

    /// WI 947 §A anchors: at `√L = 1` the luminosity-scaled law equals the
    /// pre-947 `B·q^(−¾)` **bit-exactly** (`x·1.0 = x` — the sol weld), and
    /// at `√L = 4` the threshold is **exactly** 4× the `√L = 1` value at
    /// equal `q_n` (a power-of-two scale commutes with rounding).
    #[test]
    fn critical_mass_luminosity_scaling_anchors() {
        for (a, e) in [(0.3_f64, 0.0_f64), (1.0, 0.07), (5.0, 0.2), (30.0, 0.5)] {
            // Bit-exact sol identity: the old law's spelling, verbatim.
            let q = a * (1.0 - e);
            let old_law = CRITICAL_MASS_B / (q.sqrt() * q.sqrt().sqrt());
            assert_eq!(critical_mass(a, e, 1.0).to_bits(), old_law.to_bits());
            // Exact 4x at sqrt_l = 4 for equal q_n: feed a·4 so q_n matches.
            let scaled = critical_mass(a * 4.0, e, 4.0);
            assert_eq!(scaled.to_bits(), (4.0 * old_law).to_bits());
        }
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
            let a_snow = snow_line(star.luminosity.sqrt());
            for &seed in &seeds {
                let out = form_system(&star, seed).unwrap();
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
                 mean spacing ratio {:.2}, mean giant a {:.2}, mean rocky a {:.2}, a_snow {:.2}",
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
            );
        }
    }
}
