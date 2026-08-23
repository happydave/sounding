//! The galaxy layer (WI 1129, universe-gen slice 5 — design-universe-gen
//! item 5): octree **sector addresses**, analytic **density / age /
//! metallicity fields**, and the deterministic **per-sector stellar
//! population sampler** whose every star is a fixed star-recipe spelling
//! (design U1/U6) with an address (U2). Pure and headless (U8): nothing is
//! persisted (U3); the same address yields the same population forever
//! (pinned by `galaxy_digest`).
//!
//! **One prior, two projections** (the plan's resolution of the owner's
//! two-weighting condition): the only population prior is the cited
//! volume-limited census by class ([`CLASSES`]); the near/flyable population
//! reads it directly, and the far/painted sky (`galaxy_sky`) is the same
//! population seen through a magnitude limit. Per-class independent streams
//! make the two views the *same stars*: sector `s` draws class `c` from
//! stream `(s, c)`, so a consumer that opens only the bright classes at
//! distance finds exactly the stars a flyer standing in the sector finds.
//!
//! **Determinism discipline.** Every draw is the first (or a fixed-count
//! sequence) of a single-purpose stream `galaxy/sector/<id>/<class>/<i>/<field>`
//! (the WI 889 doctrine — adding a draw never shifts another); every
//! transcendental is a `formation_math` spelling (`det_exp` with
//! non-positive arguments, `det_tanh`, `det_pow10`, `det_cbrt`, `pow_u`);
//! the no-libm source scan in `galaxy_digest` covers this file.
//!
//! **Evidence.** Every physical constant cites its row in the WI's
//! `research-galaxy-constants.md` with that row's label
//! (Confirmed / Supported / Hypothesis / Inference).

use crate::bodygen::{child_seed, Rng};
use crate::content::{self, StarDefinition};
use crate::formation_math::{det_cbrt, det_exp, det_log10, det_pow10, det_tanh, pow_u};
use crate::galaxy_hyg::{CatalogStar, StarCatalog};
use crate::galaxy_sky::{apparent_magnitude, system_absolute_v};
use crate::orbit::Orbit;
use crate::system_emit::GM_SUN;
pub use glam::DVec3;
use std::collections::{HashMap, VecDeque};
use std::fmt;
use std::rc::Rc;
use std::str::FromStr;

// ---------------------------------------------------------------------------
// Output version + the galaxy frame
// ---------------------------------------------------------------------------

/// Galaxy output-version constant (plan E.1): governs the sector digests, the
/// histogram golden, the sky atlas and the sky catalog. History: 1 = WI 1129;
/// 2 = WI 1137 (the HYG merge: R2 tail displacement + R1 magnitude hole,
/// catalog stars in every leaf population and in the sky).
pub const GALAXY_OUTPUT_VERSION: u32 = 2;

/// The galaxy master seed every sector stream descends from (an
/// output-contract literal; changing it is a `GALAXY_OUTPUT_VERSION` bump).
const GALAXY_SEED: u64 = 0x5EC7_0A1A_1129_0001;

/// Root octree cube side, parsecs: 2¹⁵ = 32 768 pc centred on the galactic
/// centre (plan A.2) — the 13.9 kpc disc edge plus its falloff tail fit
/// inside the 16 384 pc half-side.
pub const ROOT_SIDE_PC: f64 = 32_768.0;
/// Fixed leaf depth: 12 octant digits → leaves of 8 pc (plan A.2).
pub const LEAF_DEPTH: u32 = 12;
/// Leaf side, parsecs (`ROOT_SIDE_PC / 2^LEAF_DEPTH`).
pub const LEAF_SIDE_PC: f64 = 8.0;
/// Leaf volume, pc³.
const LEAF_VOLUME_PC3: f64 = LEAF_SIDE_PC * LEAF_SIDE_PC * LEAF_SIDE_PC;

/// The Sun's galactocentric radius, pc — research §E: GRAVITY 2019,
/// R₀ = 8178 ± 13 (stat) ± 22 (sys) pc (**Confirmed**).
pub const R0_PC: f64 = 8178.0;
/// The Sun's height above the Galactic plane, pc — research §E: Bennett &
/// Bovy 2019, z₀ = 20.8 ± 0.3 pc (**Supported**).
pub const Z0_PC: f64 = 20.8;
/// The home position in the galaxy frame (plan A.1): galactocentric Cartesian
/// parsecs, z toward the north Galactic pole, the Sun on the −x axis.
pub const HOME: DVec3 = DVec3::new(-R0_PC, 0.0, Z0_PC);

// ---------------------------------------------------------------------------
// Stellar classes — the census prior (plan "The population model")
// ---------------------------------------------------------------------------

/// The five main-sequence classes the shipped stellar archetypes cover, in
/// archetype order (the class index is part of every address).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum StarClass {
    M,
    K,
    G,
    F,
    A,
}

impl StarClass {
    /// All classes, address order.
    pub const ALL: [StarClass; 5] = [
        StarClass::M,
        StarClass::K,
        StarClass::G,
        StarClass::F,
        StarClass::A,
    ];

    /// The class's `bodies.ron` archetype id (the address slug).
    pub fn slug(self) -> &'static str {
        self.spec().slug
    }

    fn spec(self) -> &'static ClassSpec {
        &CLASSES[self as usize]
    }

    /// The class whose archetype mass band contains `mass` (bands tile
    /// [0.08, 2.1] M☉, lower-inclusive; `None` outside).
    pub fn of_mass(mass: f64) -> Option<StarClass> {
        for c in StarClass::ALL {
            let (lo, hi) = c.spec().mass_band;
            let last = c == StarClass::A;
            if mass >= lo && (mass < hi || (last && mass <= hi)) {
                return Some(c);
            }
        }
        None
    }

    fn from_slug(s: &str) -> Option<StarClass> {
        StarClass::ALL.into_iter().find(|c| c.slug() == s)
    }
}

/// One class's population constants.
struct ClassSpec {
    slug: &'static str,
    /// Archetype mass band, M☉ — `bodies.ron:175-219` (the shipped recipe
    /// vocabulary; the census fractions are assigned to these band names,
    /// plan limitation (b)).
    mass_band: (f64, f64),
    /// Archetype main-sequence-safe age band, Gyr — `bodies.ron:175-219`.
    age_band: (f64, f64),
    /// Census share by number of *stars* — research §A: RECONS 2018 /
    /// Reylé+21 (**Confirmed** counts; the share is an Inference from them):
    /// M 74 %, K 11.5 %, G 5 %, F 2 %, A 1 %, renormalised over the five
    /// classes in [`class_fraction`].
    census_percent: f64,
    /// Multiplicity frequency of primaries — research §D, Duchêne & Kraus
    /// 2013 Table 1: M 26 % (0.1–0.5 M☉ row, **Confirmed**); K 35 %
    /// (interpolated between the 26 % and 44 % rows — **Hypothesis**);
    /// G 44 % (0.7–1.3 M☉ row, **Confirmed**); F 47 % (interpolated between
    /// the G row and the "≥ 50 %" 1.5–5 M☉ row — **Hypothesis**); A 55 % (a
    /// pick inside the "≥ 50 %" row — **Inference**).
    multiplicity: f64,
}

const CLASSES: [ClassSpec; 5] = [
    ClassSpec {
        slug: "m_dwarf",
        mass_band: (0.08, 0.45),
        age_band: (1.0, 13.0),
        census_percent: 74.0,
        multiplicity: 0.26,
    },
    ClassSpec {
        slug: "k_dwarf",
        mass_band: (0.45, 0.8),
        age_band: (1.0, 13.0),
        census_percent: 11.5,
        multiplicity: 0.35,
    },
    ClassSpec {
        slug: "g_dwarf",
        mass_band: (0.8, 1.05),
        age_band: (0.5, 8.0),
        census_percent: 5.0,
        multiplicity: 0.44,
    },
    ClassSpec {
        slug: "f_star",
        mass_band: (1.05, 1.4),
        age_band: (0.2, 3.2),
        census_percent: 2.0,
        multiplicity: 0.47,
    },
    ClassSpec {
        slug: "a_star",
        mass_band: (1.4, 2.1),
        age_band: (0.05, 0.9),
        census_percent: 1.0,
        multiplicity: 0.55,
    },
];

/// The sum of the five census shares (93.5 %; the remaining 6.5 % are white
/// dwarfs and B/O stars the shipped physics does not model).
const CENSUS_TOTAL_PERCENT: f64 = 74.0 + 11.5 + 5.0 + 2.0 + 1.0;

/// The class's share of primaries (census share renormalised over the five
/// classes: M 0.791 · K 0.123 · G 0.053 · F 0.021 · A 0.011).
pub fn class_fraction(class: StarClass) -> f64 {
    class.spec().census_percent / CENSUS_TOTAL_PERCENT
}

/// The class's multiplicity frequency (see [`ClassSpec::multiplicity`]).
pub fn class_multiplicity(class: StarClass) -> f64 {
    class.spec().multiplicity
}

/// The class's archetype mass band, M☉.
pub fn class_mass_band(class: StarClass) -> (f64, f64) {
    class.spec().mass_band
}

/// The class's main-sequence-safe age band, Gyr.
pub fn class_age_band(class: StarClass) -> (f64, f64) {
    class.spec().age_band
}

// ---------------------------------------------------------------------------
// Addresses (plan A)
// ---------------------------------------------------------------------------

/// A leaf sector: 12 octant digits (3 bits each, root child first) packed
/// into 36 bits. Octant digit = (x ≥ mid) + 2·(y ≥ mid) + 4·(z ≥ mid).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SectorId(u64);

impl SectorId {
    /// The leaf containing `pos` (galaxy frame, pc); `None` outside the root
    /// cube (the half-open cube `[−S/2, S/2)` on each axis).
    pub fn from_position(pos: DVec3) -> Option<SectorId> {
        let half = ROOT_SIDE_PC / 2.0;
        let inside = |v: f64| v >= -half && v < half;
        if !(inside(pos.x) && inside(pos.y) && inside(pos.z)) {
            return None;
        }
        let mut min = DVec3::splat(-half);
        let mut side = ROOT_SIDE_PC;
        let mut bits = 0u64;
        for _ in 0..LEAF_DEPTH {
            side *= 0.5;
            let mid = min + DVec3::splat(side);
            let dx = (pos.x >= mid.x) as u64;
            let dy = (pos.y >= mid.y) as u64;
            let dz = (pos.z >= mid.z) as u64;
            let digit = dx | (dy << 1) | (dz << 2);
            bits = (bits << 3) | digit;
            if dx == 1 {
                min.x = mid.x;
            }
            if dy == 1 {
                min.y = mid.y;
            }
            if dz == 1 {
                min.z = mid.z;
            }
        }
        Some(SectorId(bits))
    }

    /// The packed 36-bit value.
    pub fn bits(self) -> u64 {
        self.0
    }

    /// From a packed value (`None` if any bit above 36 is set).
    pub fn from_bits(bits: u64) -> Option<SectorId> {
        if bits >> (3 * LEAF_DEPTH) == 0 {
            Some(SectorId(bits))
        } else {
            None
        }
    }

    /// The 12 octant digits, root child first.
    pub fn digits(self) -> [u8; LEAF_DEPTH as usize] {
        let mut d = [0u8; LEAF_DEPTH as usize];
        for (k, slot) in d.iter_mut().enumerate() {
            *slot = ((self.0 >> (3 * (LEAF_DEPTH as usize - 1 - k))) & 7) as u8;
        }
        d
    }

    /// The leaf's minimum corner (pc) and side (= [`LEAF_SIDE_PC`]).
    pub fn bounds(self) -> (DVec3, f64) {
        let mut min = DVec3::splat(-ROOT_SIDE_PC / 2.0);
        let mut side = ROOT_SIDE_PC;
        for digit in self.digits() {
            side *= 0.5;
            if digit & 1 == 1 {
                min.x += side;
            }
            if digit & 2 == 2 {
                min.y += side;
            }
            if digit & 4 == 4 {
                min.z += side;
            }
        }
        (min, side)
    }

    /// The leaf centre, pc.
    pub fn centre(self) -> DVec3 {
        let (min, side) = self.bounds();
        min + DVec3::splat(side * 0.5)
    }

    /// The leaf's stream tag id (12 octal digits).
    fn tag(self) -> String {
        self.digits().iter().map(|d| char::from(b'0' + d)).collect()
    }
}

impl fmt::Display for SectorId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.tag())
    }
}

/// The kind of entity an address names (WI 1137): a procedural star of one
/// class stream, or a real star of the loaded HYG catalog document (slug `hyg`,
/// index = the HYG id — never renumbered by the catalog, never reused
/// here). Catalog kinds order after every class so sky-sort ties stay
/// deterministic.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum StarKind {
    Class(StarClass),
    Catalog,
}

/// The catalog kind's address slug.
pub const CATALOG_SLUG: &str = "hyg";

impl StarKind {
    /// The address slug: the class's archetype id, or `hyg`.
    pub fn slug(self) -> &'static str {
        match self {
            StarKind::Class(c) => c.slug(),
            StarKind::Catalog => CATALOG_SLUG,
        }
    }

    /// The procedural class, if any.
    pub fn class(self) -> Option<StarClass> {
        match self {
            StarKind::Class(c) => Some(c),
            StarKind::Catalog => None,
        }
    }

    fn from_slug(s: &str) -> Option<StarKind> {
        if s == CATALOG_SLUG {
            Some(StarKind::Catalog)
        } else {
            StarClass::from_slug(s).map(StarKind::Class)
        }
    }
}

/// A star's galaxy address (plan A.2): sector → kind → index within the
/// kind's stream (the class stream, or the HYG id), with `companion` marking
/// a procedural primary's companion. Spelled
/// `g:<12 octal digits>/<slug>/<index>[/c]` — record-id safe, never reused,
/// never dependent on generation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct StarAddress {
    pub sector: SectorId,
    pub kind: StarKind,
    pub index: u32,
    pub companion: bool,
}

impl StarAddress {
    /// The primary's address (drops the companion mark).
    pub fn primary(self) -> StarAddress {
        StarAddress {
            companion: false,
            ..self
        }
    }
}

impl fmt::Display for StarAddress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "g:{}/{}/{}", self.sector, self.kind.slug(), self.index)?;
        if self.companion {
            f.write_str("/c")?;
        }
        Ok(())
    }
}

/// Typed galaxy errors (plan Edge Cases).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GalaxyError {
    /// An address string did not parse; `part` names the offending piece.
    BadAddress { text: String, part: &'static str },
    /// A position lies outside the root cube.
    OutsideGalaxy,
    /// An address indexes past the class's count in its sector (or names a
    /// HYG id the loaded catalog document does not hold — `count` is then
    /// the document's record count, 0 with no document).
    NoSuchStar { address: String, count: u32 },
    /// A procedural index the HYG merge suppressed (WI 1137 plan C.1): the
    /// address is real and stable, but no star stands there.
    Suppressed { address: String, rule: Suppression },
    /// A resolver was asked for the other kind of address (procedural vs
    /// catalog).
    WrongKind {
        address: String,
        expected: &'static str,
    },
}

/// Which merge rule suppressed a procedural index (WI 1137 plan C.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Suppression {
    /// R2: a real faint star of the same census class displaced the stream's
    /// tail.
    Displaced,
    /// R1: the system would outshine the pack's bright limit from HOME.
    Outshone,
}

impl fmt::Display for GalaxyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GalaxyError::BadAddress { text, part } => {
                write!(f, "malformed galaxy address `{text}`: bad {part}")
            }
            GalaxyError::OutsideGalaxy => write!(f, "position is outside the galaxy cube"),
            GalaxyError::NoSuchStar { address, count } => write!(
                f,
                "no star at `{address}`: its class has {count} star(s) in that sector"
            ),
            GalaxyError::Suppressed { address, rule } => match rule {
                Suppression::Displaced => write!(
                    f,
                    "no star at `{address}`: displaced by a real star of its class (HYG merge R2)"
                ),
                Suppression::Outshone => write!(
                    f,
                    "no star at `{address}`: it would outshine the HYG bright limit from HOME (merge R1)"
                ),
            },
            GalaxyError::WrongKind { address, expected } => {
                write!(f, "`{address}` is not a {expected} address")
            }
        }
    }
}

impl std::error::Error for GalaxyError {}

impl FromStr for StarAddress {
    type Err = GalaxyError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let bad = |part: &'static str| GalaxyError::BadAddress {
            text: s.to_string(),
            part,
        };
        let body = s.strip_prefix("g:").ok_or_else(|| bad("prefix"))?;
        let mut parts = body.split('/');
        let sector = parts.next().ok_or_else(|| bad("sector"))?;
        if sector.len() != LEAF_DEPTH as usize {
            return Err(bad("sector"));
        }
        let mut bits = 0u64;
        for ch in sector.chars() {
            let d = ch.to_digit(8).ok_or_else(|| bad("sector"))?;
            bits = (bits << 3) | d as u64;
        }
        let kind = parts
            .next()
            .and_then(StarKind::from_slug)
            .ok_or_else(|| bad("class"))?;
        let index: u32 = parts
            .next()
            .and_then(|i| i.parse().ok())
            .ok_or_else(|| bad("index"))?;
        let companion = match parts.next() {
            None => false,
            Some("c") => true,
            Some(_) => return Err(bad("companion mark")),
        };
        if parts.next().is_some() {
            return Err(bad("trailing text"));
        }
        if companion && kind == StarKind::Catalog {
            // HYG components are separate rows, never `/c` companions.
            return Err(bad("companion mark"));
        }
        Ok(StarAddress {
            sector: SectorId(bits),
            kind,
            index,
            companion,
        })
    }
}

// ---------------------------------------------------------------------------
// Analytic fields (plan B) — axisymmetric this slice; constants in-module
// (the pack form is deferred, design Sector-fields bullet).
// ---------------------------------------------------------------------------

/// System (primary) number density at the Sun, pc⁻³ — research §A:
/// 0.081 systems pc⁻³ (Inference from Reylé+21 / RECONS **Confirmed**
/// counts; GCNS 0.081 MS pc⁻³ **Supported**) × 0.935 (the five classes'
/// census share) = 0.0757 → **0.076**. The field is normalised so this holds
/// exactly at [`HOME`].
pub const N_SYS_HOME: f64 = 0.076;
/// Thin-disc radial scale length, pc — research §E: BHG16 2.6 ± 0.5 kpc
/// (**Confirmed**).
const THIN_HR_PC: f64 = 2600.0;
/// Thin-disc sech² z-scale, pc — 2 × the 300 ± 50 pc exponential scale
/// height (BHG16, **Supported**); sech²(z/2h) has the exponential far-field
/// of scale h.
const THIN_Z0_PC: f64 = 600.0;
/// Thick-disc radial scale length, pc — BHG16 2.0 ± 0.2 kpc (**Supported**).
const THICK_HR_PC: f64 = 2000.0;
/// Thick-disc sech² z-scale, pc — 2 × 900 ± 180 pc (BHG16, **Supported**).
const THICK_Z0_PC: f64 = 1800.0;
/// Thick/thin local number-density ratio — Jurić+08 12 % / literature 6–12 %
/// (**Supported**); 10 % adopted.
const THICK_FRACTION: f64 = 0.10;
/// Disc edge: the old-star density break at R ≈ 13.9 ± 0.5 kpc — Minniti+11
/// (**Confirmed**); spelled as a logistic falloff, never a cutoff (I7).
const EDGE_R_PC: f64 = 13_900.0;
/// Logistic width of the edge falloff, pc — implementer's choice inside the
/// plan's 1–2 kpc (the break is a transition to a sparse tail, LAMOST
/// **Supported**).
const EDGE_WIDTH_PC: f64 = 1500.0;
/// Bulge exponential scale, pc — an **Inference**: the research row is the
/// box/peanut bulge's ~1.5 kpc half-length (BHG16 **Confirmed**), used here
/// as a scale length for an axisymmetric spherical term.
const BULGE_SCALE_PC: f64 = 1500.0;
/// Bulge amplitude in thin-disc-at-R₀ units — implementer's choice subject
/// to the plan's "< 1 % of n₀ at the Sun" (2.0 · e^{−8178/1500} ≈ 0.86 % of
/// the disc term there); the galactic-centre digest leaf pins it.
const BULGE_AMPLITUDE: f64 = 2.0;

/// sech²(x) spelled from `det_exp` on a non-positive argument:
/// 4·e^{−2|x|} / (1 + e^{−2|x|})².
fn sech2(x: f64) -> f64 {
    let e = det_exp(-2.0 * x.abs());
    4.0 * e / ((1.0 + e) * (1.0 + e))
}

/// The logistic falloff 1 / (1 + e^{(r − R_e)/W}) spelled with a
/// non-positive `det_exp` argument on both sides of the edge.
fn edge_falloff(r: f64) -> f64 {
    let t = (r - EDGE_R_PC) / EDGE_WIDTH_PC;
    if t <= 0.0 {
        1.0 / (1.0 + det_exp(t))
    } else {
        let e = det_exp(-t);
        e / (1.0 + e)
    }
}

/// The unnormalised density shape at cylindrical (R, z) and spherical r.
fn density_shape(r_cyl: f64, z: f64, r_sph: f64) -> f64 {
    let thin = det_exp(-(r_cyl / THIN_HR_PC)) * sech2(z / THIN_Z0_PC);
    let thick = THICK_FRACTION * det_exp(-(r_cyl / THICK_HR_PC)) * sech2(z / THICK_Z0_PC);
    let bulge =
        BULGE_AMPLITUDE * det_exp(-(R0_PC / THIN_HR_PC)) * det_exp(-(r_sph / BULGE_SCALE_PC));
    (thin + thick + bulge) * edge_falloff(r_cyl)
}

/// Cylindrical radius, height and spherical radius of a galaxy-frame point.
fn coords(pos: DVec3) -> (f64, f64, f64) {
    let r_cyl = (pos.x * pos.x + pos.y * pos.y).sqrt();
    (r_cyl, pos.z, pos.length())
}

/// The system number-density field n_sys(pos), pc⁻³ (plan B.1): thin +
/// thick sech² discs × the edge falloff + an axisymmetric bulge, normalised
/// so `number_density(HOME) == N_SYS_HOME` exactly.
pub fn number_density(pos: DVec3) -> f64 {
    let (r, z, s) = coords(pos);
    let (r0, z0, s0) = coords(HOME);
    N_SYS_HOME * density_shape(r, z, s) / density_shape(r0, z0, s0)
}

/// Radial [Fe/H] gradient, dex/kpc — research §F: Gaia DR2 Cepheids
/// −0.045 ± 0.007 (**Confirmed**), open clusters −0.07 (**Supported**);
/// −0.05 adopted.
const FEH_RADIAL_DEX_PER_KPC: f64 = -0.05;
/// Vertical [Fe/H] gradient, dex/kpc — LAMOST+Gaia giants −0.12 (**Confirmed**).
const FEH_VERTICAL_DEX_PER_KPC: f64 = -0.12;
/// Local mean [Fe/H], dex — GALAH/TGAS −0.04, APOGEE +0.01 (**Supported**);
/// −0.05 adopted.
const FEH_LOCAL_DEX: f64 = -0.05;
/// Local [Fe/H] dispersion, dex — GALAH/TGAS σ 0.26, APOGEE 0.2 (**Supported**).
const FEH_SCATTER_SIGMA_DEX: f64 = 0.2;
/// The scatter's hard bound, dex (the WI 953 bounded-`det_tanh` pattern).
const FEH_SCATTER_BOUND_DEX: f64 = 0.6;
/// The B.2 compression centre and half-width: [Fe/H] = m + w·tanh((raw − m)/w)
/// maps every raw value into (m − w, m + w) = (−1.4, +0.6), strictly inside
/// `formation`'s [−2.0, +0.6] input guard, near-identity around the Sun.
const FEH_COMPRESS_CENTRE: f64 = -0.4;
const FEH_COMPRESS_HALF_WIDTH: f64 = 1.0;

/// The linear metallicity law lin(R, z), dex (plan B.2).
pub fn metallicity_mean(pos: DVec3) -> f64 {
    let (r, z, _) = coords(pos);
    FEH_LOCAL_DEX
        + FEH_RADIAL_DEX_PER_KPC * (r - R0_PC) / 1000.0
        + FEH_VERTICAL_DEX_PER_KPC * z.abs() / 1000.0
}

/// The B.2 compression of a raw (field + scatter) metallicity into
/// (−1.4, +0.6): monotone, analytic, no clamp.
pub fn compress_metallicity(raw: f64) -> f64 {
    FEH_COMPRESS_CENTRE
        + FEH_COMPRESS_HALF_WIDTH * det_tanh((raw - FEH_COMPRESS_CENTRE) / FEH_COMPRESS_HALF_WIDTH)
}

/// The age field's ten 1-Gyr bins (flat star-formation history over
/// 0–10 Gyr — research §F, **Supported**).
const AGE_BINS: usize = 10;
/// TRILEGAL scale-height law h(t) = 95·(1 + t/4.4 Gyr)^1.67 pc (research §F,
/// **Supported**): older populations sit higher.
fn scale_height_of_age(t_gyr: f64) -> f64 {
    let x = 1.0 + t_gyr / 4.4;
    95.0 * x * pow_u(x, 0.67)
}

/// The height-conditioned age-bin weights at height `z` (plan B.3):
/// w_i ∝ sech²(z / 2h(t_i)) / h(t_i) at each bin centre, normalised to 1.
pub fn age_bin_weights(z: f64) -> [f64; AGE_BINS] {
    let mut w = [0.0; AGE_BINS];
    let mut total = 0.0;
    for (i, slot) in w.iter_mut().enumerate() {
        let t = i as f64 + 0.5;
        let h = scale_height_of_age(t);
        *slot = sech2(z / (2.0 * h)) / h;
        total += *slot;
    }
    for slot in &mut w {
        *slot /= total;
    }
    w
}

// ---------------------------------------------------------------------------
// Population records (plan Data & State)
// ---------------------------------------------------------------------------

/// A stellar companion as an entity (review N1): its address, its resolved
/// star, and its conic about the primary — shaped to drop into
/// `system::StellarCompanion` unchanged.
#[derive(Clone, Debug, PartialEq)]
pub struct Companion {
    pub address: StarAddress,
    pub star: StarDefinition,
    pub orbit: Orbit,
}

/// One sampled system primary with its optional companion.
#[derive(Clone, Debug, PartialEq)]
pub struct SectorStar {
    pub address: StarAddress,
    /// Position in the galaxy frame, pc.
    pub position: DVec3,
    /// The resolved primary (the fixed-star derivation, no pins).
    pub star: StarDefinition,
    /// The star's system seed (plan C.1): the first draw of its `system`
    /// stream, masked to 53 bits so it is an authorable seed anywhere.
    pub system_seed: u64,
    pub companion: Option<Companion>,
}

impl SectorStar {
    /// The procedural class (a `SectorStar` is always a class-stream star).
    pub fn class(&self) -> StarClass {
        self.address
            .kind
            .class()
            .expect("a sampled star carries a class address")
    }
}

/// A leaf sector's full population: the five class streams concatenated in
/// class order, each in index order, after the HYG merge (WI 1137 plan C.1:
/// R2 tail displacement, then R1's magnitude hole), plus the leaf's real
/// stars from the loaded HYG catalog document (empty with `StarCatalog::none()`).
#[derive(Clone, Debug, PartialEq)]
pub struct SectorPopulation {
    pub sector: SectorId,
    pub stars: Vec<SectorStar>,
    pub catalog: Vec<CatalogStar>,
}

impl SectorPopulation {
    /// The stars of one class, in index order.
    pub fn class(&self, class: StarClass) -> impl Iterator<Item = &SectorStar> {
        self.stars
            .iter()
            .filter(move |s| s.address.kind == StarKind::Class(class))
    }
}

// ---------------------------------------------------------------------------
// Streams (the WI 889 single-purpose-stream doctrine)
// ---------------------------------------------------------------------------

fn sector_seed(sector: SectorId) -> u64 {
    child_seed(GALAXY_SEED, &format!("galaxy/sector/{}", sector.tag()))
}

fn class_seed(sector: SectorId, class: StarClass) -> u64 {
    child_seed(
        sector_seed(sector),
        &format!("galaxy/class/{}", class.slug()),
    )
}

/// The star's single-purpose field stream: `galaxy/star/<i>/<field>` under
/// the class seed.
fn star_stream(class_seed: u64, index: u32, field: &str) -> Rng {
    Rng::new(child_seed(
        class_seed,
        &format!("galaxy/star/{index}/{field}"),
    ))
}

/// Deterministic Poisson draw (plan C.1): Knuth's product-of-uniforms method
/// in chunks of mean ≤ 16 so `det_exp(−λ)` stays inside its pinned
/// contract; chunk counts sum. Exact zero for λ = 0 (no draw consumed
/// beyond one uniform).
fn poisson(rng: &mut Rng, lambda: f64) -> u32 {
    if lambda <= 0.0 {
        return 0;
    }
    let chunks = (lambda / 16.0).ceil().max(1.0);
    let per = lambda / chunks;
    let limit = det_exp(-per);
    let mut total = 0u32;
    for _ in 0..chunks as u32 {
        let mut k = 0u32;
        let mut p = 1.0;
        loop {
            p *= rng.next_unit();
            if p <= limit {
                break;
            }
            k += 1;
        }
        total += k;
    }
    total
}

/// A standard-normal draw as the sum of twelve uniforms (Irwin–Hall, no
/// transcendentals; bounded to ±6).
fn normal(rng: &mut Rng) -> f64 {
    let mut s = 0.0;
    for _ in 0..12 {
        s += rng.next_unit();
    }
    s - 6.0
}

/// Kroupa 2001 initial-mass-function slopes (ξ ∝ m^−α): α = 1.3 on
/// 0.08–0.5 M☉, α = 2.3 above 0.5 M☉ — **Hypothesis** (recalled, no row in
/// the research record; a within-band shape only, the class fractions are
/// the census).
const KROUPA_BREAK: f64 = 0.5;
const KROUPA_ALPHA_LOW: f64 = 1.3;
const KROUPA_ALPHA_HIGH: f64 = 2.3;

/// x^p for p = 1 − α ∈ {−0.3, −1.3} spelled with `pow_u`: x^{−0.3} =
/// 1/pow_u(x, 0.3); x^{−1.3} = 1/(x·pow_u(x, 0.3)).
fn pow_one_minus_alpha(x: f64, alpha: f64) -> f64 {
    let frac = 1.0 / pow_u(x, 0.3);
    if alpha > 2.0 {
        frac / x
    } else {
        frac
    }
}

/// The inverse of `pow_one_minus_alpha`: y^{1/(1−α)}; 1/(1−α) ∈ {−10/3, −10/13}.
fn root_one_minus_alpha(y: f64, alpha: f64) -> f64 {
    if alpha > 2.0 {
        // y^{−1/1.3} = y^{−0.769…} = 1 / pow_u(y, 10/13)
        1.0 / pow_u(y, 10.0 / 13.0)
    } else {
        // y^{−1/0.3} = y^{−10/3} = 1 / (y³ · pow_u(y, 1/3))
        1.0 / (y * y * y * pow_u(y, 1.0 / 3.0))
    }
}

/// Draw a mass from the power law ξ ∝ m^−α on [lo, hi] by inverse CDF.
fn power_law_draw(lo: f64, hi: f64, alpha: f64, u: f64) -> f64 {
    let a = pow_one_minus_alpha(lo, alpha);
    let b = pow_one_minus_alpha(hi, alpha);
    root_one_minus_alpha(a + u * (b - a), alpha)
}

/// The integral of m^−α over [lo, hi] up to the common 1/(1−α) factor's
/// sign — used only to weight the two Kroupa segments of a straddling band.
fn power_law_mass(lo: f64, hi: f64, alpha: f64) -> f64 {
    (pow_one_minus_alpha(hi, alpha) - pow_one_minus_alpha(lo, alpha)) / (1.0 - alpha)
}

/// A class's mass draw (plan C.1): the Kroupa shape within the archetype
/// band; the K band straddles the 0.5 M☉ break, so it is a two-segment
/// mixture with the continuous-density weights.
fn draw_mass(class: StarClass, u: f64) -> f64 {
    let (lo, hi) = class.spec().mass_band;
    if hi <= KROUPA_BREAK {
        power_law_draw(lo, hi, KROUPA_ALPHA_LOW, u)
    } else if lo >= KROUPA_BREAK {
        power_law_draw(lo, hi, KROUPA_ALPHA_HIGH, u)
    } else {
        // Continuity at the break: the high segment's density carries the
        // factor KROUPA_BREAK^(α_high − α_low).
        let w_low = power_law_mass(lo, KROUPA_BREAK, KROUPA_ALPHA_LOW);
        let w_high = pow_u(KROUPA_BREAK, KROUPA_ALPHA_HIGH - KROUPA_ALPHA_LOW)
            * power_law_mass(KROUPA_BREAK, hi, KROUPA_ALPHA_HIGH);
        let split = w_low / (w_low + w_high);
        if u < split {
            power_law_draw(lo, KROUPA_BREAK, KROUPA_ALPHA_LOW, u / split)
        } else {
            power_law_draw(
                KROUPA_BREAK,
                hi,
                KROUPA_ALPHA_HIGH,
                (u - split) / (1.0 - split),
            )
        }
    }
}

/// An age draw (plan B.3): the height-conditioned bin weights restricted to
/// the class's main-sequence-safe band, then uniform within the chosen
/// (intersected) bin. Two uniforms: bin, then position.
fn draw_age(class: StarClass, z: f64, u_bin: f64, u_in: f64) -> f64 {
    let (lo, hi) = class.spec().age_band;
    let weights = age_bin_weights(z);
    // Each bin's weight × its overlap length with the band.
    let mut overlap = [(0.0f64, 0.0f64, 0.0f64); AGE_BINS];
    let mut total = 0.0;
    for (i, slot) in overlap.iter_mut().enumerate() {
        let b_lo = (i as f64).max(lo);
        let b_hi = ((i + 1) as f64).min(hi);
        let len = (b_hi - b_lo).max(0.0);
        let w = weights[i] * len;
        *slot = (b_lo, b_hi, w);
        total += w;
    }
    let target = u_bin * total;
    let mut acc = 0.0;
    for &(b_lo, b_hi, w) in &overlap {
        if w <= 0.0 {
            continue;
        }
        acc += w;
        if target < acc {
            return b_lo + u_in * (b_hi - b_lo);
        }
    }
    // u_bin = 1 − ulp lands here: the last non-empty bin's top.
    let last = overlap
        .iter()
        .rev()
        .find(|o| o.2 > 0.0)
        .copied()
        .unwrap_or((lo, hi, 1.0));
    last.0 + u_in * (last.1 - last.0)
}

/// Companion period law (plan C.2): log₁₀ P(days) normal with μ 5.03,
/// σ 2.28 for G/F/A primaries (Raghavan+10, **Confirmed** peak /
/// **Supported** parameters); for M primaries the peak at a ≈ 5.3 AU with
/// σ 1.3 (Duchêne & Kraus 2013, **Confirmed**), the mean in log P derived
/// from 5.3 AU by Kepler's third law on the pair's mass. K primaries use the
/// M-dwarf law (the DK13 0.1–0.5 M☉ row is the nearest; **Hypothesis**).
const PERIOD_MU_SOLAR: f64 = 5.03;
const PERIOD_SIGMA_SOLAR: f64 = 2.28;
const M_DWARF_PEAK_AU: f64 = 5.3;
const PERIOD_SIGMA_M: f64 = 1.3;
const DAYS_PER_YEAR: f64 = 365.25;
/// Thermal eccentricity bound for wide binaries, e = e_max·√u — **Hypothesis**
/// (the research records only that binary eccentricities are broad).
const ECC_MAX: f64 = 0.9;
/// Minimum mass ratio (DK13 q ≥ 0.1 convention, **Supported**) and the
/// hydrogen-burning floor that raises it for light primaries — 0.08 M☉ is
/// the shipped M-archetype band floor (`bodies.ron`), coinciding with the
/// 0.075–0.08 M☉ limit research §G infers from the Mamajek rows
/// (**Inference**).
const Q_MIN: f64 = 0.1;
const HYDROGEN_BURNING_MSUN: f64 = 0.08;

/// The class stream's Poisson count (the first draw of `galaxy/count`).
fn class_count(sector: SectorId, class: StarClass, cs: u64) -> u32 {
    let (min, side) = sector.bounds();
    let centre = min + DVec3::splat(side * 0.5);
    let lambda = class_fraction(class) * number_density(centre) * LEAF_VOLUME_PC3;
    poisson(&mut Rng::new(child_seed(cs, "galaxy/count")), lambda)
}

/// R2's displacement count (WI 1137 plan C.1): the leaf's catalog stars of
/// this census class that R1 does not already account for (fainter than
/// the bright limit from HOME) — each displaces one star from the tail of
/// the class stream. Zero with no catalog (WI 1138: the 1129 population).
fn displaced_count(catalog: &StarCatalog, sector: SectorId, class: StarClass) -> u32 {
    let Some(limit) = catalog.bright_limit() else {
        return 0;
    };
    catalog
        .stars_in(sector)
        .iter()
        .filter(|c| c.census_class == Some(class) && c.apparent_v_home() > limit)
        .count() as u32
}

/// R1 (WI 1137 plan C.1): a procedural system that would appear at or
/// brighter than the pack's bright limit from HOME is a double of a real
/// star HYG is complete for — suppressed. Never with no catalog.
fn outshines(catalog: &StarCatalog, star: &SectorStar) -> bool {
    let Some(limit) = catalog.bright_limit() else {
        return false;
    };
    let d = (star.position - HOME).length();
    apparent_magnitude(system_absolute_v(star), d) <= limit
}

/// How many procedural stars the HYG merge suppressed in a leaf, per class
/// (WI 1137 plan G.1 — the `galaxy sector` report).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MergeReport {
    /// R2: stream-tail stars displaced by real faint stars of the class.
    pub displaced: [u32; 5],
    /// R1: survivors removed for outshining the bright limit from HOME.
    pub outshone: [u32; 5],
}

/// The merge's suppression counts for a leaf (all zero with no catalog).
pub fn merge_report(catalog: &StarCatalog, sector: SectorId) -> MergeReport {
    let mut r = MergeReport::default();
    let (min, side) = sector.bounds();
    for class in StarClass::ALL {
        let cs = class_seed(sector, class);
        let count = class_count(sector, class, cs);
        let kept = count.saturating_sub(displaced_count(catalog, sector, class));
        r.displaced[class as usize] = count - kept;
        r.outshone[class as usize] = (0..kept)
            .filter(|&i| outshines(catalog, &sample_star(sector, class, cs, i, min, side)))
            .count() as u32;
    }
    r
}

/// The class stream after R2 and **before** R1 (test-only stage, WI 1137
/// plan C.3 (ii)). The no-merge reference is simply
/// `sample_class(&StarCatalog::none(), ..)` since WI 1138.
#[cfg(test)]
pub(crate) fn sample_class_r2(
    catalog: &StarCatalog,
    sector: SectorId,
    class: StarClass,
) -> Vec<SectorStar> {
    let cs = class_seed(sector, class);
    let (min, side) = sector.bounds();
    let count =
        class_count(sector, class, cs).saturating_sub(displaced_count(catalog, sector, class));
    (0..count)
        .map(|i| sample_star(sector, class, cs, i, min, side))
        .collect()
}

/// Sample one class of one sector (plan C.1–C.2): the `(sector, class)`
/// stream alone determines these stars, whatever else is or is not sampled.
/// Since WI 1137 the result is the **merged** stream: R2 keeps the first
/// `count − n` stars (indices stable, the tail displaced by the leaf's real
/// faint stars of the class), then R1 removes any survivor that would
/// outshine the HYG bright limit from HOME — interior holes, so a consumer
/// must never index this vector by address index (`star_at` does not).
/// With `StarCatalog::none()` this is WI 1129's stream exactly (WI 1138 I1).
pub fn sample_class(catalog: &StarCatalog, sector: SectorId, class: StarClass) -> Vec<SectorStar> {
    let cs = class_seed(sector, class);
    let (min, side) = sector.bounds();
    let count =
        class_count(sector, class, cs).saturating_sub(displaced_count(catalog, sector, class));
    (0..count)
        .map(|i| sample_star(sector, class, cs, i, min, side))
        .filter(|s| !outshines(catalog, s))
        .collect()
}

fn sample_star(
    sector: SectorId,
    class: StarClass,
    cs: u64,
    index: u32,
    min: DVec3,
    side: f64,
) -> SectorStar {
    let mut pos_stream = star_stream(cs, index, "position");
    let position = min
        + DVec3::new(
            pos_stream.next_unit() * side,
            pos_stream.next_unit() * side,
            pos_stream.next_unit() * side,
        );
    let mass = draw_mass(class, star_stream(cs, index, "mass").next_unit());
    let mut age_stream = star_stream(cs, index, "age");
    let age = draw_age(
        class,
        position.z,
        age_stream.next_unit(),
        age_stream.next_unit(),
    );
    let scatter = FEH_SCATTER_BOUND_DEX
        * det_tanh(
            normal(&mut star_stream(cs, index, "metallicity")) * FEH_SCATTER_SIGMA_DEX
                / FEH_SCATTER_BOUND_DEX,
        );
    let metallicity = compress_metallicity(metallicity_mean(position) + scatter);
    let system_seed = star_stream(cs, index, "system").next_u64() & ((1u64 << 53) - 1);
    let address = StarAddress {
        sector,
        kind: StarKind::Class(class),
        index,
        companion: false,
    };
    let star = content::fixed_star_from_independents(address.to_string(), mass, age, metallicity);

    let multiple = star_stream(cs, index, "multiple").next_unit() < class_multiplicity(class);
    let companion = multiple.then(|| {
        let q_min = Q_MIN.max(HYDROGEN_BURNING_MSUN / mass);
        let q = q_min + star_stream(cs, index, "q").next_unit() * (1.0 - q_min);
        let m2 = q * mass;
        let total = mass + m2;
        let (mu, sigma) = match class {
            StarClass::M | StarClass::K => {
                // log10 P(days) at a = 5.3 AU for this pair: P_yr = √(a³/M).
                let p_yr = (M_DWARF_PEAK_AU * M_DWARF_PEAK_AU * M_DWARF_PEAK_AU / total).sqrt();
                (det_log10(p_yr * DAYS_PER_YEAR), PERIOD_SIGMA_M)
            }
            _ => (PERIOD_MU_SOLAR, PERIOD_SIGMA_SOLAR),
        };
        let log_p = mu + sigma * normal(&mut star_stream(cs, index, "period"));
        let p_yr = det_pow10(log_p) / DAYS_PER_YEAR;
        let a_au = det_cbrt(total * p_yr * p_yr);
        let ecc = ECC_MAX * star_stream(cs, index, "eccentricity").next_unit().sqrt();
        let c_address = StarAddress {
            companion: true,
            ..address
        };
        let c_star =
            content::fixed_star_from_independents(c_address.to_string(), m2, age, metallicity);
        Companion {
            address: c_address,
            star: c_star,
            orbit: Orbit {
                mu: GM_SUN * mass,
                semi_major_axis: a_au * crate::system_emit::AU_M,
                eccentricity: ecc,
                arg_periapsis: 0.0,
                mean_anomaly_at_epoch: 0.0,
                epoch: 0.0,
                sense: 1.0,
            },
        }
    });
    SectorStar {
        address,
        position,
        star,
        system_seed,
        companion,
    }
}

/// Sample a whole leaf sector (plan C.1): the five class streams in class
/// order. Pure — no cache involved; see [`Galaxy`] for the LRU front. The
/// star catalog context decides the merge: `none` ⇒ the 1129 population
/// with an empty `catalog` field.
pub fn sample_sector(catalog: &StarCatalog, sector: SectorId) -> SectorPopulation {
    let mut stars = Vec::new();
    for class in StarClass::ALL {
        stars.extend(sample_class(catalog, sector, class));
    }
    let catalog = catalog
        .stars_in(sector)
        .iter()
        .map(|&s| s.clone())
        .collect();
    SectorPopulation {
        sector,
        stars,
        catalog,
    }
}

/// Resolve one addressed procedural star (primary or companion) **by
/// address index** — one star drawn from its own streams, never a vector
/// position (WI 1137 plan C.1: R1 punches interior holes). Typed refusals:
/// past the class's count, displaced by R2, outshone under R1, a catalog
/// address (use `StarCatalog::star`).
pub fn star_at(catalog: &StarCatalog, address: StarAddress) -> Result<SectorStar, GalaxyError> {
    let class = address.kind.class().ok_or_else(|| GalaxyError::WrongKind {
        address: address.to_string(),
        expected: "procedural",
    })?;
    let cs = class_seed(address.sector, class);
    let count = class_count(address.sector, class, cs);
    if address.index >= count {
        return Err(GalaxyError::NoSuchStar {
            address: address.to_string(),
            count,
        });
    }
    if address.index >= count.saturating_sub(displaced_count(catalog, address.sector, class)) {
        return Err(GalaxyError::Suppressed {
            address: address.to_string(),
            rule: Suppression::Displaced,
        });
    }
    let (min, side) = address.sector.bounds();
    let star = sample_star(address.sector, class, cs, address.index, min, side);
    if outshines(catalog, &star) {
        return Err(GalaxyError::Suppressed {
            address: address.to_string(),
            rule: Suppression::Outshone,
        });
    }
    if address.companion && star.companion.is_none() {
        return Err(GalaxyError::NoSuchStar {
            address: address.to_string(),
            count,
        });
    }
    Ok(star)
}

// ---------------------------------------------------------------------------
// The LRU sector cache (plan C.3) — memory-only, unobservable
// ---------------------------------------------------------------------------

/// Sectors the cache holds before evicting the least recently used — 512:
/// ≈ 7 MB of solar-neighbourhood leaves (≈ 14 kB each), ≈ 220 MB in the
/// worst case of 512 galactic-centre leaves (≈ 430 kB each) — the measured
/// bound in the WI 1129 code log (plan D.4).
pub const SECTOR_CACHE_CAPACITY: usize = 512;

/// A galaxy handle: the star catalog context plus the sampler behind an LRU
/// cache. Results are identical to [`sample_sector`] with the same context —
/// the cache is a cost, never a semantics. Main-thread (`Rc`); a bake thread
/// clones the context (`Arc`) and queries without one.
pub struct Galaxy {
    catalog: StarCatalog,
    capacity: usize,
    cache: HashMap<SectorId, Rc<SectorPopulation>>,
    order: VecDeque<SectorId>,
}

impl Default for Galaxy {
    /// The procedural-only galaxy at the default capacity.
    fn default() -> Self {
        Self::with_capacity(StarCatalog::none(), SECTOR_CACHE_CAPACITY)
    }
}

impl Galaxy {
    /// A galaxy over `catalog` at the default capacity.
    pub fn new(catalog: StarCatalog) -> Self {
        Self::with_capacity(catalog, SECTOR_CACHE_CAPACITY)
    }

    /// A cache bounded to `capacity` sectors (the default is
    /// [`SECTOR_CACHE_CAPACITY`]).
    pub fn with_capacity(catalog: StarCatalog, capacity: usize) -> Self {
        Galaxy {
            catalog,
            capacity: capacity.max(1),
            cache: HashMap::new(),
            order: VecDeque::new(),
        }
    }

    /// The star catalog context this galaxy samples with.
    pub fn catalog(&self) -> &StarCatalog {
        &self.catalog
    }

    /// The sector's population (sampled on first touch, cached after).
    pub fn sector(&mut self, sector: SectorId) -> Rc<SectorPopulation> {
        if let Some(p) = self.cache.get(&sector) {
            let p = Rc::clone(p);
            self.touch(sector);
            return p;
        }
        let p = Rc::new(sample_sector(&self.catalog, sector));
        if self.cache.len() >= self.capacity {
            if let Some(old) = self.order.pop_front() {
                self.cache.remove(&old);
            }
        }
        self.cache.insert(sector, Rc::clone(&p));
        self.order.push_back(sector);
        p
    }

    fn touch(&mut self, sector: SectorId) {
        if let Some(i) = self.order.iter().position(|s| *s == sector) {
            self.order.remove(i);
            self.order.push_back(sector);
        }
    }

    /// Sectors currently cached.
    pub fn cached(&self) -> usize {
        self.cache.len()
    }
}

// ---------------------------------------------------------------------------
// Star emission to the authoring loop (plan F.1)
// ---------------------------------------------------------------------------

/// The pack id a star's one-record pack carries (unique per star, distinct
/// from the embedded pack's id).
pub fn star_pack_id(address: StarAddress) -> String {
    format!("galaxy-{}", address.to_string().replace([':', '/'], "-"))
}

/// A one-record **fixed** star pack for an addressed star: explicit
/// independents only (mass, age, metallicity — U1), generator provenance
/// tags, the address as the record id. Composes over the embedded pack and
/// resolves to exactly the sampler's `StarDefinition` (self-verified in
/// `galaxy_digest`).
pub fn star_pack_text(star: &StarDefinition, address: StarAddress) -> String {
    format!(
        "#![enable(implicit_some)]\n(\n    format: 2,\n    id: {:?},\n    version: \"1\",\n    \
         records: [\n        // A galaxy-sampled star (WI 1129): explicit independents with\n        \
         // generator provenance; luminosity/temperature/radius always derive.\n        \
         Star((\n            id: {:?},\n            name: {:?},\n            mass: {},\n            \
         age: {},\n            metallicity: {},\n            tags: [\"generated\", \"galaxy\"],\n        \
         )),\n    ],\n)\n",
        star_pack_id(address),
        address.to_string(),
        star.name,
        star.mass,
        star.age,
        star.metallicity,
    )
}

#[cfg(test)]
pub(crate) mod tests {
    /// The shipped star catalog (test-only cache, WI 1138).
    fn shipped() -> &'static StarCatalog {
        crate::galaxy_hyg::tests::shipped_catalog()
    }

    use super::*;
    use crate::content::StellarStage;

    fn rng(seed: u64) -> Rng {
        Rng::new(seed)
    }

    /// WI 1138 plan A.4: with no star catalog context the galaxy is WI
    /// 1129's — no catalog stars, no suppression, a procedural-only sky —
    /// and a catalog-kind address is a typed refusal.
    #[test]
    fn no_context_is_the_procedural_galaxy() {
        let none = StarCatalog::none();
        let home = SectorId::from_position(HOME).unwrap();
        let pop = sample_sector(&none, home);
        assert!(pop.catalog.is_empty());
        assert_eq!(merge_report(&none, home), MergeReport::default());
        let merged = sample_sector(shipped(), home);
        assert!(!merged.catalog.is_empty());
        assert!(merge_report(shipped(), home) != MergeReport::default());
        // The raw stream is the no-context stream, exactly.
        for class in StarClass::ALL {
            let raw = sample_class(&none, home, class);
            let cs = class_seed(home, class);
            let (min, side) = home.bounds();
            let count = class_count(home, class, cs);
            assert_eq!(raw.len(), count as usize);
            for (i, s) in raw.iter().enumerate() {
                assert_eq!(s, &sample_star(home, class, cs, i as u32, min, side));
                assert_eq!(star_at(&none, s.address).unwrap(), *s);
            }
        }
        // A catalog-kind address with no document: WrongKind for star_at
        // (it is not procedural), NoSuchStar for the context.
        let real = &merged.catalog[0];
        assert!(matches!(
            star_at(&none, real.address),
            Err(GalaxyError::WrongKind { .. })
        ));
        assert!(matches!(
            none.star(real.address),
            Err(GalaxyError::NoSuchStar { count: 0, .. })
        ));
        // The procedural-only sky from HOME has no catalog entries and is
        // not empty.
        let sky = crate::galaxy_sky::sky_catalog(&none, HOME, 6.5, usize::MAX, None);
        assert!(!sky.is_empty());
        assert!(sky.iter().all(|e| e.address.kind != StarKind::Catalog));
        assert_eq!(crate::galaxy_sky::catalog_entry_count(&none, HOME, 6.5), 0);
    }

    /// Leaves whose centre lies within `radius` pc of `centre`.
    pub(crate) fn leaves_within(centre: DVec3, radius: f64) -> Vec<SectorId> {
        let n = (radius / LEAF_SIDE_PC).ceil() as i64 + 1;
        let home = SectorId::from_position(centre).unwrap();
        let (hmin, side) = home.bounds();
        let mut out = Vec::new();
        for dx in -n..=n {
            for dy in -n..=n {
                for dz in -n..=n {
                    let c = hmin
                        + DVec3::new(
                            (dx as f64 + 0.5) * side,
                            (dy as f64 + 0.5) * side,
                            (dz as f64 + 0.5) * side,
                        );
                    if (c - centre).length() <= radius {
                        out.push(SectorId::from_position(c).unwrap());
                    }
                }
            }
        }
        out.sort();
        out
    }

    // --- A.3: addresses ---------------------------------------------------

    #[test]
    fn addresses_round_trip_and_leaves_tile_the_cube() {
        let mut r = rng(0xA11);
        for _ in 0..2000 {
            let half = ROOT_SIDE_PC / 2.0;
            let p = DVec3::new(
                r.range(-half, half),
                r.range(-half, half),
                r.range(-half, half),
            );
            let id = SectorId::from_position(p).expect("inside the cube");
            let (min, side) = id.bounds();
            assert_eq!(side, LEAF_SIDE_PC);
            for (v, m) in [(p.x, min.x), (p.y, min.y), (p.z, min.z)] {
                assert!(v >= m && v < m + side, "point outside its leaf bounds");
            }
            // The leaf's own centre maps back to the same leaf (exactly one
            // leaf contains each point: bounds are half-open and tile).
            assert_eq!(SectorId::from_position(id.centre()), Some(id));
            // A point just below the minimum corner is a different leaf.
            let below = min - DVec3::new(1e-6, 0.0, 0.0);
            if below.x >= -half {
                assert_ne!(SectorId::from_position(below), Some(id));
            }
            // Packed bits and digits agree.
            assert_eq!(SectorId::from_bits(id.bits()), Some(id));
            let text = id.to_string();
            assert_eq!(text.len(), 12);
            let class = StarClass::ALL[(r.next_u64() % 5) as usize];
            let index = (r.next_u64() % 1000) as u32;
            let companion = r.next_unit() < 0.5;
            let addr = StarAddress {
                sector: id,
                kind: StarKind::Class(class),
                index,
                companion,
            };
            let parsed: StarAddress = addr.to_string().parse().expect("round trip");
            assert_eq!(parsed, addr);
        }
        assert_eq!(SectorId::from_bits(1 << 36), None);
        // Outside the cube.
        assert_eq!(
            SectorId::from_position(DVec3::new(20_000.0, 0.0, 0.0)),
            None
        );
        // Negative parses name the bad part.
        for (text, part) in [
            ("x:000000000000/m_dwarf/0", "prefix"),
            ("g:00000000000/m_dwarf/0", "sector"),
            ("g:00000000008/m_dwarf/0", "sector"),
            ("g:000000000000/z_star/0", "class"),
            ("g:000000000000/m_dwarf/x", "index"),
            ("g:000000000000/m_dwarf/0/d", "companion mark"),
            ("g:000000000000/m_dwarf/0/c/extra", "trailing text"),
        ] {
            match text.parse::<StarAddress>() {
                Err(GalaxyError::BadAddress { part: got, .. }) => assert_eq!(got, part, "{text}"),
                other => panic!("{text}: expected BadAddress({part}), got {other:?}"),
            }
        }
        assert!(!HOME.to_string().is_empty());
    }

    // --- B.4: fields ------------------------------------------------------

    #[test]
    fn fields_meet_their_contracts() {
        assert_eq!(number_density(HOME), N_SYS_HOME, "exact at HOME (x/x = 1)");
        // Strictly decreasing in |z| at R0.
        let mut prev = f64::INFINITY;
        for k in 0..=200 {
            let z = 25.0 * k as f64;
            let n = number_density(DVec3::new(-R0_PC, 0.0, z));
            assert!(n < prev, "not decreasing in z at {z}");
            prev = n;
        }
        // Strictly decreasing in R beyond R0 at z = 0, through the edge.
        let mut prev = f64::INFINITY;
        for k in 0..=320 {
            let r = R0_PC + 25.0 * k as f64;
            let n = number_density(DVec3::new(-r, 0.0, 0.0));
            assert!(n < prev, "not decreasing in R at {r}");
            prev = n;
        }
        // Smoothness near the Sun: adjacent-leaf centre ratio within 1 ± 0.05.
        let home = SectorId::from_position(HOME).unwrap();
        let n0 = number_density(home.centre());
        for d in [
            DVec3::X,
            -DVec3::X,
            DVec3::Y,
            -DVec3::Y,
            DVec3::Z,
            -DVec3::Z,
        ] {
            let n1 = number_density(home.centre() + d * LEAF_SIDE_PC);
            assert!(
                (n1 / n0 - 1.0).abs() < 0.05,
                "cube step at {d:?}: {}",
                n1 / n0
            );
        }
        // Bulge negligible at the Sun: removing it changes n by < 1 %.
        let (r, z, s) = coords(HOME);
        let with = density_shape(r, z, s);
        let bulge =
            BULGE_AMPLITUDE * det_exp(-(R0_PC / THIN_HR_PC)) * det_exp(-(s / BULGE_SCALE_PC));
        assert!(
            bulge / with < 0.01,
            "bulge share at the Sun {}",
            bulge / with
        );
        // Metallicity at HOME (compressed lin, no scatter).
        let feh = compress_metallicity(metallicity_mean(HOME));
        assert!((feh - -0.066).abs() < 1e-3, "[Fe/H](HOME) = {feh}");
        // Compression range and monotonicity.
        let mut prev = f64::NEG_INFINITY;
        for k in -60..=60 {
            let raw = k as f64 / 10.0;
            let c = compress_metallicity(raw);
            assert!(c > -1.4 && c < 0.6);
            assert!(c > prev);
            prev = c;
        }
        // Age weights: sum to 1 and shift older with |z|.
        let mean_age = |z: f64| -> f64 {
            let w = age_bin_weights(z);
            let sum: f64 = w.iter().sum();
            assert!((sum - 1.0).abs() < 1e-12);
            w.iter()
                .enumerate()
                .map(|(i, w)| (i as f64 + 0.5) * w)
                .sum()
        };
        assert!(mean_age(0.0) < mean_age(300.0) && mean_age(300.0) < mean_age(1000.0));
    }

    // --- C.3–C.5: sampler ----------------------------------------------------

    #[test]
    fn class_streams_are_independent_and_the_cache_is_unobservable() {
        let home = SectorId::from_position(HOME).unwrap();
        let full = sample_sector(shipped(), home);
        for class in StarClass::ALL {
            let alone = sample_class(shipped(), home, class);
            let in_full: Vec<&SectorStar> = full.class(class).collect();
            assert_eq!(alone.len(), in_full.len());
            for (a, b) in alone.iter().zip(in_full) {
                assert_eq!(a, b, "class {class:?} differs when sampled alone");
            }
        }
        // C.5: a star drawn standalone by index is bit-identical to its
        // in-sector record — no draw depends on how many stars precede it.
        let (min, side) = home.bounds();
        for s in &full.stars {
            let cs = class_seed(home, s.class());
            assert_eq!(
                &sample_star(home, s.class(), cs, s.address.index, min, side),
                s,
                "{} differs when drawn standalone",
                s.address
            );
        }
        // star_at resolves the same record by address, primary and companion.
        for s in &full.stars {
            assert_eq!(&star_at(shipped(), s.address).unwrap(), s);
            if let Some(c) = &s.companion {
                assert_eq!(
                    star_at(shipped(), c.address).unwrap().companion.as_ref(),
                    Some(c)
                );
            } else {
                let c_addr = StarAddress {
                    companion: true,
                    ..s.address
                };
                assert!(matches!(
                    star_at(shipped(), c_addr),
                    Err(GalaxyError::NoSuchStar { .. })
                ));
            }
        }
        let past = StarAddress {
            sector: home,
            kind: StarKind::Class(StarClass::A),
            index: 10_000,
            companion: false,
        };
        assert!(matches!(
            star_at(shipped(), past),
            Err(GalaxyError::NoSuchStar { .. })
        ));
        // The cache: equal records, shared on repeat, evicted beyond capacity.
        let mut g = Galaxy::with_capacity(shipped().clone(), 2);
        let a = g.sector(home);
        assert_eq!(*a, full);
        let again = g.sector(home);
        assert!(Rc::ptr_eq(&a, &again));
        let others = leaves_within(HOME, 12.0);
        for id in others.iter().take(3) {
            let p = g.sector(*id);
            assert_eq!(*p, sample_sector(shipped(), *id));
        }
        assert_eq!(g.cached(), 2, "LRU bound holds");
        assert_eq!(
            *g.sector(home),
            full,
            "re-sampled after eviction, identical"
        );
    }

    #[test]
    fn near_home_population_meets_the_census_contracts() {
        let corpus = leaves_within(HOME, 32.0);
        assert!(corpus.len() >= 200, "corpus has {} leaves", corpus.len());
        let mut counts = [0usize; 5];
        let mut procedural = [0usize; 5];
        let mut multiples = [0usize; 5];
        let mut total = 0usize;
        for id in &corpus {
            let p = sample_sector(shipped(), *id);
            // WI 1137 plan C.3 (iv): the contract holds on the *merged*
            // primaries — procedural survivors + catalog stars with a
            // census class.
            for c in &p.catalog {
                if let Some(cl) = c.census_class {
                    total += 1;
                    counts[cl as usize] += 1;
                }
            }
            // Multiplicity is a property of the *unbiased* procedural
            // population — the R2 stage: R1 is a brightness cut that removes
            // binaries first (summed flux), so the survivors' fraction is
            // biased low by design (code.md, Inconsistencies).
            for class in StarClass::ALL {
                for s in sample_class_r2(shipped(), *id, class) {
                    procedural[class as usize] += 1;
                    if s.companion.is_some() {
                        multiples[class as usize] += 1;
                    }
                }
            }
            for s in &p.stars {
                total += 1;
                counts[s.class() as usize] += 1;
                let (lo, hi) = class_mass_band(s.class());
                assert!(s.star.mass >= lo && s.star.mass <= hi, "{}", s.address);
                assert_eq!(StarClass::of_mass(s.star.mass), Some(s.class()));
                assert_eq!(s.star.stage, StellarStage::MainSequence, "{}", s.address);
                let (alo, ahi) = class_age_band(s.class());
                assert!(s.star.age >= alo && s.star.age <= ahi, "{}", s.address);
                assert!(
                    s.star.metallicity > -0.7 && s.star.metallicity < 0.45,
                    "{}",
                    s.address
                );
                assert!(s.system_seed < (1u64 << 53));
                let (min, side) = id.bounds();
                assert!((s.position - min).min_element() >= 0.0);
                assert!((s.position - min).max_element() < side);
                if let Some(c) = &s.companion {
                    assert!(c.star.mass <= s.star.mass && c.star.mass >= HYDROGEN_BURNING_MSUN);
                    assert_eq!(c.star.age, s.star.age);
                    assert_eq!(c.star.metallicity, s.star.metallicity);
                    assert!(c.orbit.semi_major_axis > 0.0 && c.orbit.eccentricity < ECC_MAX);
                    assert_eq!(
                        c.address,
                        StarAddress {
                            companion: true,
                            ..s.address
                        }
                    );
                }
            }
        }
        let volume = corpus.len() as f64 * LEAF_VOLUME_PC3;
        let density = total as f64 / volume;
        assert!(
            (density / N_SYS_HOME - 1.0).abs() < 0.10,
            "density {density} vs {N_SYS_HOME} over {total} systems"
        );
        for class in StarClass::ALL {
            let frac = counts[class as usize] as f64 / total as f64;
            let want = class_fraction(class);
            let tol = if class == StarClass::A { 0.60 } else { 0.25 };
            assert!(
                (frac / want - 1.0).abs() < tol,
                "{class:?}: fraction {frac:.4} vs {want:.4} (n = {})",
                counts[class as usize]
            );
            if procedural[class as usize] >= 20 {
                let mf = multiples[class as usize] as f64 / procedural[class as usize] as f64;
                assert!(
                    (mf - class_multiplicity(class)).abs() < 0.10,
                    "{class:?}: multiplicity {mf:.3} vs {}",
                    class_multiplicity(class)
                );
            }
        }
    }

    // --- WI 1137 C.3: the HYG merge --------------------------------------

    #[test]
    fn merge_rules_hold_and_indices_stay_stable() {
        let limit = shipped().bright_limit().unwrap();
        assert_eq!(limit, 6.5);
        // (i) R1: no surviving procedural system within 30 pc of HOME is at
        // or brighter than the bright limit from HOME.
        let mut suppressed_r1 = 0usize;
        let mut displaced_r2 = 0usize;
        let mut r2_leaf: Option<(SectorId, StarClass)> = None;
        for id in leaves_within(HOME, 30.0) {
            let pop = sample_sector(shipped(), id);
            for s in &pop.stars {
                let d = (s.position - HOME).length();
                assert!(
                    apparent_magnitude(system_absolute_v(s), d) > limit,
                    "{} survives R1 at apparent V {}",
                    s.address,
                    apparent_magnitude(system_absolute_v(s), d)
                );
            }
            for class in StarClass::ALL {
                let raw = sample_class(&StarCatalog::none(), id, class);
                let r2 = sample_class_r2(shipped(), id, class);
                let n = displaced_count(shipped(), id, class) as usize;
                // (ii) the R2 stage is exactly the raw head, bit-identical.
                assert_eq!(r2.len(), raw.len().saturating_sub(n));
                assert_eq!(
                    &raw[..r2.len()],
                    &r2[..],
                    "{id} {class:?}: R2 is not the raw head"
                );
                displaced_r2 += raw.len() - r2.len();
                let merged = sample_class(shipped(), id, class);
                suppressed_r1 += r2.len() - merged.len();
                if n > 0 && class == StarClass::M && r2_leaf.is_none() {
                    r2_leaf = Some((id, class));
                }
                // Every merged star is an R2 survivor (R1 only removes).
                for m in &merged {
                    assert!(r2.contains(m));
                }
            }
        }
        assert!(suppressed_r1 > 0, "R1 never fired within 30 pc — untested");
        assert!(displaced_r2 > 0, "R2 never fired within 30 pc — untested");
        let (leaf, class) = r2_leaf.expect("a leaf with faint real M dwarfs exists within 30 pc");
        // star_at agrees with the merged stream by address index, and refuses
        // the displaced tail and the outshone interior with the typed rule.
        let raw = sample_class(&StarCatalog::none(), leaf, class);
        let r2 = sample_class_r2(shipped(), leaf, class);
        let merged = sample_class(shipped(), leaf, class);
        for s in &merged {
            assert_eq!(&star_at(shipped(), s.address).unwrap(), s);
        }
        for i in r2.len() as u32..raw.len() as u32 {
            let a = StarAddress {
                sector: leaf,
                kind: StarKind::Class(class),
                index: i,
                companion: false,
            };
            assert!(matches!(
                star_at(shipped(), a),
                Err(GalaxyError::Suppressed {
                    rule: Suppression::Displaced,
                    ..
                })
            ));
        }
        let past = StarAddress {
            sector: leaf,
            kind: StarKind::Class(class),
            index: raw.len() as u32,
            companion: false,
        };
        assert!(matches!(
            star_at(shipped(), past),
            Err(GalaxyError::NoSuchStar { .. })
        ));
        // An outshone star: find one anywhere within 30 pc.
        let mut found_outshone = false;
        'leaves: for id in leaves_within(HOME, 30.0) {
            for class in StarClass::ALL {
                for s in sample_class_r2(shipped(), id, class) {
                    if outshines(shipped(), &s) {
                        assert!(matches!(
                            star_at(shipped(), s.address),
                            Err(GalaxyError::Suppressed {
                                rule: Suppression::Outshone,
                                ..
                            })
                        ));
                        found_outshone = true;
                        break 'leaves;
                    }
                }
            }
        }
        assert!(found_outshone);
        // A catalog address is the other resolver's.
        let home = SectorId::from_position(HOME).unwrap();
        let pop = sample_sector(shipped(), home);
        assert!(!pop.catalog.is_empty(), "HOME's leaf holds real stars");
        assert!(matches!(
            star_at(shipped(), pop.catalog[0].address),
            Err(GalaxyError::WrongKind { .. })
        ));
        // The catalog field is the leaf index verbatim.
        assert_eq!(
            pop.catalog,
            shipped()
                .stars_in(home)
                .into_iter()
                .cloned()
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn every_address_in_the_cube_resolves_inside_formations_metallicity_guard() {
        let mut r = rng(0xFE11);
        let half = ROOT_SIDE_PC / 2.0;
        let mut seen = 0;
        for _ in 0..400 {
            let p = DVec3::new(
                r.range(-half, half),
                r.range(-half, half),
                r.range(-half, half),
            );
            let id = SectorId::from_position(p).unwrap();
            for s in sample_sector(shipped(), id).stars {
                seen += 1;
                assert!(
                    s.star.metallicity > -1.4 && s.star.metallicity < 0.6,
                    "{}",
                    s.address
                );
            }
        }
        // The galactic-centre leaf is the metal-rich extreme.
        let centre = SectorId::from_position(DVec3::new(4.0, 4.0, 4.0)).unwrap();
        let p = sample_sector(shipped(), centre);
        assert!(
            p.stars.len() > 200,
            "centre leaf holds {} systems",
            p.stars.len()
        );
        for s in &p.stars {
            assert!(s.star.metallicity > -1.4 && s.star.metallicity < 0.6);
        }
        assert!(seen > 0);
    }

    /// Owner-readable probe: the HOME leaf and the corpus at a glance.
    #[test]
    #[ignore = "report-only: prints the HOME leaf population"]
    fn report_home_leaf() {
        let home = SectorId::from_position(HOME).unwrap();
        let p = sample_sector(shipped(), home);
        println!("HOME leaf {home}: {} systems", p.stars.len());
        for s in &p.stars {
            println!(
                "  {:<28} m {:.3} age {:.2} [Fe/H] {:+.3} T {:.0} L {:.4} pos ({:.1},{:.1},{:.1}){}",
                s.address.to_string(),
                s.star.mass,
                s.star.age,
                s.star.metallicity,
                s.star.effective_temperature,
                s.star.luminosity,
                s.position.x,
                s.position.y,
                s.position.z,
                s.companion
                    .as_ref()
                    .map(|c| format!(" + companion m {:.3} a {:.2} AU e {:.2}", c.star.mass, c.orbit.semi_major_axis / crate::system_emit::AU_M, c.orbit.eccentricity))
                    .unwrap_or_default()
            );
        }
        let centre = SectorId::from_position(DVec3::new(4.0, 4.0, 4.0)).unwrap();
        println!(
            "galactic-centre leaf: {} systems",
            sample_sector(shipped(), centre).stars.len()
        );
    }
}
