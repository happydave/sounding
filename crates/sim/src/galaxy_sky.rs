//! The sky side of the galaxy layer (WI 1129, plan D + E.2): V-band
//! magnitudes for sampled stars, the pruned octree **sky catalog** query
//! (review N5: one positional spelling — unit direction + apparent
//! magnitude), and the headless CPU **all-sky atlas** (review N2: a cubemap
//! cross rasterized with no trigonometry, written as an 8-bit PGM with
//! `std` alone). Deterministic end to end: every transcendental is a
//! `formation_math` spelling and the raster sums in address order.

use crate::content::StarDefinition;
use crate::formation_math::{det_exp, det_log10, det_pow10};
use crate::galaxy::{
    class_mass_band, sample_class, Galaxy, SectorId, SectorStar, StarAddress, StarClass,
    LEAF_DEPTH, ROOT_SIDE_PC,
};
use crate::galaxy_hyg::StarCatalog;
use crate::star_derive;
use glam::DVec3;
use std::rc::Rc;

// ---------------------------------------------------------------------------
// Magnitudes (plan D.2)
// ---------------------------------------------------------------------------

/// The solar absolute bolometric magnitude, IAU 2015 Resolution B2 —
/// **Supported**: research §G.2 cross-checks it from the Pecaut–Mamajek G2V
/// row (`Mbol 4.72` at `logL 0.01` ⇒ 4.745).
pub const M_BOL_SUN: f64 = 4.74;

/// Bolometric correction BC_V as a piecewise-linear table in log₁₀ T_eff —
/// research §G.2: Pecaut & Mamajek dwarf sequence, version 2022.04.16
/// (**Confirmed**; rows B5V … M9V as printed, ordered by temperature).
/// Outside the table the end values hold (the shipped archetypes span
/// 0.08–2.1 M☉ ≈ 2 400–11 000 K, inside it).
const BC_V_TABLE: [(f64, f64); 19] = [
    (2380.0, -5.86),  // M9V
    (2570.0, -5.65),  // M8V
    (2810.0, -4.13),  // M6V
    (3060.0, -3.11),  // M5V
    (3210.0, -2.51),  // M4V
    (3560.0, -1.62),  // M2V
    (3850.0, -1.15),  // M0V
    (4100.0, -0.93),  // K7V
    (4440.0, -0.63),  // K5V
    (5270.0, -0.195), // K0V
    (5660.0, -0.105), // G5V
    (5770.0, -0.085), // G2V
    (5930.0, -0.065), // G0V
    (6550.0, -0.02),  // F5V
    (7220.0, 0.01),   // F0V
    (8100.0, 0.00),   // A5V
    (9700.0, -0.21),  // A0V
    (10700.0, -0.42), // B9V
    (15700.0, -1.34), // B5V
];

/// BC_V(T_eff): linear interpolation in log₁₀ T between table rows; the end
/// rows extend flat.
pub fn bolometric_correction_v(t_eff: f64) -> f64 {
    let lt = det_log10(t_eff);
    let first = BC_V_TABLE[0];
    if lt <= det_log10(first.0) {
        return first.1;
    }
    for w in BC_V_TABLE.windows(2) {
        let (t0, bc0) = w[0];
        let (t1, bc1) = w[1];
        let l0 = det_log10(t0);
        let l1 = det_log10(t1);
        if lt <= l1 {
            let f = (lt - l0) / (l1 - l0);
            return bc0 + f * (bc1 - bc0);
        }
    }
    BC_V_TABLE[BC_V_TABLE.len() - 1].1
}

/// Absolute bolometric magnitude from luminosity (solar units).
pub fn absolute_bolometric_magnitude(luminosity: f64) -> f64 {
    M_BOL_SUN - 2.5 * det_log10(luminosity)
}

/// Absolute V magnitude of a star: M_bol − BC_V(T_eff).
pub fn absolute_v_magnitude(star: &StarDefinition) -> f64 {
    absolute_bolometric_magnitude(star.luminosity)
        - bolometric_correction_v(star.effective_temperature)
}

/// Apparent magnitude at distance `d_pc` from an absolute magnitude.
pub fn apparent_magnitude(absolute: f64, d_pc: f64) -> f64 {
    absolute + 5.0 * det_log10(d_pc / 10.0)
}

/// Linear flux relative to magnitude 0: 10^{−0.4 m}.
pub fn flux_of_magnitude(m: f64) -> f64 {
    det_pow10(-0.4 * m)
}

/// The magnitude of a linear flux: −2.5 log₁₀ f.
pub fn magnitude_of_flux(f: f64) -> f64 {
    -2.5 * det_log10(f)
}

/// The brightest possible absolute V magnitude of a class (its band's top
/// mass through the stellar derivation).
pub fn class_brightest_absolute_v(class: StarClass) -> f64 {
    let (_, mass_max) = class_mass_band(class);
    let l = star_derive::luminosity_from_mass(mass_max);
    let r = star_derive::radius_from_mass(mass_max);
    let t = star_derive::effective_temperature(l, r);
    absolute_bolometric_magnitude(l) - bolometric_correction_v(t)
}

/// The pruning bound of plan D.1 **for systems** (code review E-1): a sky
/// entry is the primary + companion flux summed, and a companion's flux
/// never exceeds its primary's (m₂ ≤ m₁), so a system of class `c` is at
/// brightest one magnitude-of-two (2.5·log₁₀ 2 ≈ 0.753) brighter than the
/// class's brightest single star.
pub fn class_brightest_system_v(class: StarClass) -> f64 {
    class_brightest_absolute_v(class) - 2.5 * det_log10(2.0)
}

/// The distance (pc) to which a star of absolute magnitude `m_abs` stays at
/// or above the magnitude limit: d = 10^{(m_lim − M + 5)/5} (research §C).
pub fn visibility_distance(m_abs: f64, m_lim: f64) -> f64 {
    det_pow10((m_lim - m_abs + 5.0) / 5.0)
}

/// A system's absolute V magnitude as seen unresolved: primary + companion
/// fluxes summed before the magnitude (plan D.1, review Pr-5).
pub fn system_absolute_v(star: &SectorStar) -> f64 {
    let mut flux = flux_of_magnitude(absolute_v_magnitude(&star.star));
    if let Some(c) = &star.companion {
        flux += flux_of_magnitude(absolute_v_magnitude(&c.star));
    }
    magnitude_of_flux(flux)
}

// ---------------------------------------------------------------------------
// The sky catalog (plan D.1)
// ---------------------------------------------------------------------------

/// One sky-catalog entry (review N5): exactly one positional spelling.
#[derive(Clone, Debug, PartialEq)]
pub struct SkyEntry {
    /// Unit direction from the observer, galaxy-frame axes.
    pub direction: DVec3,
    /// Apparent V magnitude (the system's summed flux).
    pub magnitude: f64,
    /// The primary's effective temperature, K (the colour source).
    pub effective_temperature: f64,
    /// The primary's address.
    pub address: StarAddress,
}

/// Stars closer than this to the observer are skipped (their direction is
/// undefined) — plan Edge Cases.
const MIN_DISTANCE_PC: f64 = 1e-6;

/// The sky catalog from `observer` (galaxy frame, pc) to magnitude `m_lim`,
/// brightest `brightest_n` entries (sorted by magnitude, ties by address).
/// Walks the octree from the root, pruning nodes farther than every class's
/// visibility distance and opening only the visible class streams in each
/// leaf — the pruning never changes a result (plan D.3 pins equality with
/// the brute-force union). The star catalog context is explicit (WI 1138:
/// `none` ⇒ the procedural sky). A `Galaxy` cache is optional: pass one to
/// reuse sampled sectors across queries — it must carry the same document.
pub fn sky_catalog(
    catalog: &StarCatalog,
    observer: DVec3,
    m_lim: f64,
    brightest_n: usize,
    cache: Option<&mut Galaxy>,
) -> Vec<SkyEntry> {
    debug_assert!(
        cache
            .as_ref()
            .is_none_or(|g| g.catalog().same_document(catalog)),
        "sky_catalog: the cache samples a different star catalog"
    );
    let mut ctx = Walk {
        catalog,
        observer,
        m_lim,
        d_max: StarClass::ALL.map(|c| visibility_distance(class_brightest_system_v(c), m_lim)),
        cache,
        out: Vec::new(),
    };
    let half = ROOT_SIDE_PC / 2.0;
    ctx.visit(DVec3::splat(-half), ROOT_SIDE_PC, 0, 0);
    let mut out = ctx.out;
    catalog_entries(catalog, observer, m_lim, &mut out);
    sort_entries(&mut out);
    out.truncate(brightest_n);
    out
}

/// The real stars' sky entries (WI 1137 plan D.1): a direct pass over the
/// loaded document — no octree involvement, so a leaf's `catalog` field is
/// never a sky source and nothing is counted twice. Nothing with `none`.
fn catalog_entries(catalog: &StarCatalog, observer: DVec3, m_lim: f64, out: &mut Vec<SkyEntry>) {
    let Some(pack) = catalog.pack() else {
        return;
    };
    for s in &pack.stars {
        let rel = s.position - observer;
        let d = rel.length();
        if d < MIN_DISTANCE_PC {
            continue;
        }
        let m = apparent_magnitude(s.absolute_v, d);
        if m <= m_lim {
            out.push(SkyEntry {
                direction: rel / d,
                magnitude: m,
                effective_temperature: s.temperature,
                address: s.address,
            });
        }
    }
}

/// The number of catalog entries a query from `observer` to `m_lim` lists
/// (the direct pass's own count — the D.2 "never doubled" oracle).
pub fn catalog_entry_count(catalog: &StarCatalog, observer: DVec3, m_lim: f64) -> usize {
    let mut v = Vec::new();
    catalog_entries(catalog, observer, m_lim, &mut v);
    v.len()
}

fn sort_entries(out: &mut [SkyEntry]) {
    out.sort_by(|a, b| {
        a.magnitude
            .partial_cmp(&b.magnitude)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.address.cmp(&b.address))
    });
}

struct Walk<'a> {
    catalog: &'a StarCatalog,
    observer: DVec3,
    m_lim: f64,
    d_max: [f64; 5],
    cache: Option<&'a mut Galaxy>,
    out: Vec<SkyEntry>,
}

impl Walk<'_> {
    /// Nearest distance from the observer to the axis-aligned box.
    fn box_distance(&self, min: DVec3, side: f64) -> f64 {
        let max = min + DVec3::splat(side);
        let clamped = self.observer.clamp(min, max);
        (clamped - self.observer).length()
    }

    fn visit(&mut self, min: DVec3, side: f64, depth: u32, bits: u64) {
        let d = self.box_distance(min, side);
        let farthest = self.d_max.iter().cloned().fold(0.0, f64::max);
        if d > farthest {
            return;
        }
        if depth == LEAF_DEPTH {
            self.leaf(SectorId::from_bits(bits).expect("36-bit path"), d);
            return;
        }
        let half = side * 0.5;
        for digit in 0..8u64 {
            let off = DVec3::new(
                if digit & 1 == 1 { half } else { 0.0 },
                if digit & 2 == 2 { half } else { 0.0 },
                if digit & 4 == 4 { half } else { 0.0 },
            );
            self.visit(min + off, half, depth + 1, (bits << 3) | digit);
        }
    }

    fn leaf(&mut self, sector: SectorId, d_min: f64) {
        let visible: Vec<StarClass> = StarClass::ALL
            .into_iter()
            .filter(|c| self.d_max[*c as usize] >= d_min)
            .collect();
        if visible.is_empty() {
            return;
        }
        // The observer's own leaf (and any leaf every class reaches) is
        // sampled in full; otherwise only the visible class streams open.
        let all_visible = visible.len() == StarClass::ALL.len();
        let cached: Option<Rc<_>> = match (&mut self.cache, all_visible) {
            (Some(g), true) => Some(g.sector(sector)),
            _ => None,
        };
        let stars: Vec<SectorStar> = match cached {
            Some(p) => p.stars.clone(),
            None => visible
                .iter()
                .flat_map(|c| sample_class(self.catalog, sector, *c))
                .collect(),
        };
        for s in &stars {
            self.consider(s);
        }
    }

    fn consider(&mut self, s: &SectorStar) {
        let rel = s.position - self.observer;
        let d = rel.length();
        if d < MIN_DISTANCE_PC {
            return;
        }
        let m = apparent_magnitude(system_absolute_v(s), d);
        if m <= self.m_lim {
            self.out.push(SkyEntry {
                direction: rel / d,
                magnitude: m,
                effective_temperature: s.star.effective_temperature,
                address: s.address,
            });
        }
    }
}

/// The brute-force reference (plan D.3): every leaf within the farthest
/// visibility distance, fully sampled, filtered by magnitude — no pruning,
/// no class selection. Test-side oracle for `sky_catalog`.
pub fn sky_catalog_brute(catalog: &StarCatalog, observer: DVec3, m_lim: f64) -> Vec<SkyEntry> {
    // The honest radius: the brightest possible *system* of any class.
    let farthest = StarClass::ALL
        .map(|c| visibility_distance(class_brightest_system_v(c), m_lim))
        .into_iter()
        .fold(0.0, f64::max);
    let mut ctx = Walk {
        catalog,
        observer,
        m_lim,
        d_max: [farthest; 5],
        cache: None,
        out: Vec::new(),
    };
    let half = ROOT_SIDE_PC / 2.0;
    ctx.visit(DVec3::splat(-half), ROOT_SIDE_PC, 0, 0);
    let mut out = ctx.out;
    catalog_entries(catalog, observer, m_lim, &mut out);
    sort_entries(&mut out);
    out
}

// ---------------------------------------------------------------------------
// The all-sky atlas (plan E.2): a cubemap cross, PGM P5
// ---------------------------------------------------------------------------

/// Face resolution (pixels per side).
pub const ATLAS_FACE: usize = 128;
/// The 4 × 3 cross: width 512, height 384.
pub const ATLAS_WIDTH: usize = 4 * ATLAS_FACE;
pub const ATLAS_HEIGHT: usize = 3 * ATLAS_FACE;
/// Exposure: pixel = 255·(1 − e^{−k·flux}); k = 8 makes a 6th-magnitude
/// star ≈ 8/255 (visible) and a 0th-magnitude star saturate.
const ATLAS_EXPOSURE_K: f64 = 8.0;

/// Cube face of a direction: (face index, u, v) with u, v ∈ [−1, 1]; the
/// face is the dominant axis (+X 0, −X 1, +Y 2, −Y 3, +Z 4, −Z 5), the
/// coordinates are the other two components divided by the dominant one —
/// ratios only, no trigonometry.
pub(crate) fn cube_face(d: DVec3) -> (usize, f64, f64) {
    let ax = d.x.abs();
    let ay = d.y.abs();
    let az = d.z.abs();
    if ax >= ay && ax >= az {
        if d.x >= 0.0 {
            (0, -d.z / ax, -d.y / ax)
        } else {
            (1, d.z / ax, -d.y / ax)
        }
    } else if ay >= az {
        if d.y >= 0.0 {
            (2, d.x / ay, d.z / ay)
        } else {
            (3, d.x / ay, -d.z / ay)
        }
    } else if d.z >= 0.0 {
        (4, d.x / az, -d.y / az)
    } else {
        (5, -d.x / az, -d.y / az)
    }
}

/// The face's cell in the cross layout (column, row): row 0 holds +Y, row 1
/// holds −X +Z +X −Z, row 2 holds −Y.
fn cross_cell(face: usize) -> (usize, usize) {
    match face {
        0 => (2, 1),
        1 => (0, 1),
        2 => (1, 0),
        3 => (1, 2),
        4 => (1, 1),
        _ => (3, 1),
    }
}

/// Rasterize a catalog into the atlas's linear flux buffer (row-major,
/// `ATLAS_WIDTH × ATLAS_HEIGHT`), summing in catalog order.
pub fn rasterize_flux(catalog: &[SkyEntry]) -> Vec<f64> {
    let mut buf = vec![0.0f64; ATLAS_WIDTH * ATLAS_HEIGHT];
    for e in catalog {
        let (face, u, v) = cube_face(e.direction);
        let (cx, cy) = cross_cell(face);
        let px = (((u + 1.0) * 0.5) * ATLAS_FACE as f64) as usize;
        let py = (((v + 1.0) * 0.5) * ATLAS_FACE as f64) as usize;
        let px = px.min(ATLAS_FACE - 1);
        let py = py.min(ATLAS_FACE - 1);
        let x = cx * ATLAS_FACE + px;
        let y = cy * ATLAS_FACE + py;
        buf[y * ATLAS_WIDTH + x] += flux_of_magnitude(e.magnitude);
    }
    buf
}

/// The exposure tonemap of a flux buffer to 8-bit samples (cells outside
/// the cross stay 0).
pub fn tonemap(flux: &[f64]) -> Vec<u8> {
    flux.iter()
        .map(|&f| {
            let v = 255.0 * (1.0 - det_exp(-ATLAS_EXPOSURE_K * f));
            v.round() as u8
        })
        .collect()
}

/// The atlas as a binary PGM (`P5`) document; `identity` is the star
/// catalog context's identity line (WI 1138 plan F.1 — the second comment).
pub fn atlas_pgm(catalog: &[SkyEntry], identity: &str) -> Vec<u8> {
    let samples = tonemap(&rasterize_flux(catalog));
    // The output version and the catalog identity ride in PGM comment lines
    // so the golden's regeneration refusal can read them (viewers ignore
    // comments).
    let mut out = format!(
        "P5\n# galaxy_output_version {}\n# catalog {identity}\n{ATLAS_WIDTH} {ATLAS_HEIGHT}\n255\n",
        crate::galaxy::GALAXY_OUTPUT_VERSION
    )
    .into_bytes();
    out.extend_from_slice(&samples);
    out
}

#[cfg(test)]
mod tests;
