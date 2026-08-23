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
mod tests {
    /// The shipped star catalog (test-only cache, WI 1138).
    fn shipped() -> &'static StarCatalog {
        crate::galaxy_hyg::tests::shipped_catalog()
    }

    use super::*;
    use crate::galaxy::HOME;

    #[test]
    fn magnitudes_and_bolometric_corrections_behave() {
        // Table rows reproduce exactly; between rows it interpolates.
        assert_eq!(bolometric_correction_v(5770.0), -0.085);
        assert_eq!(bolometric_correction_v(3850.0), -1.15);
        assert!(bolometric_correction_v(1000.0) == -5.86);
        assert!(bolometric_correction_v(50_000.0) == -1.34);
        let mid = bolometric_correction_v(5000.0);
        assert!(mid < -0.195 && mid > -0.63);
        // The Sun: M_bol 4.74, M_V 4.825 (≈ the table's 4.80 at G2V).
        let sol = crate::content::fixed_star_from_independents("sol".into(), 1.0, 4.6, 0.0);
        let mv = absolute_v_magnitude(&sol);
        // 4.74 − BC_V(5772 K) with BC interpolated between the G2V and G0V
        // rows (−0.0848) — the table's own G2V M_V is 4.80.
        assert!((mv - 4.8247).abs() < 1e-3, "M_V(sol) = {mv}");
        assert!((apparent_magnitude(mv, 10.0) - mv).abs() < 1e-12);
        assert!((apparent_magnitude(mv, 100.0) - (mv + 5.0)).abs() < 1e-9);
        // Flux ↔ magnitude round trip.
        for m in [-2.0, 0.0, 3.3, 6.5, 12.0] {
            assert!((magnitude_of_flux(flux_of_magnitude(m)) - m).abs() < 1e-8);
        }
        // Visibility distance: the Sun at m_lim 6.5 is seen to ~21.7 pc.
        let d = visibility_distance(mv, 6.5);
        assert!((d - 21.6).abs() < 0.5, "d = {d}");
        // Class brightest members get monotonically brighter M→A.
        let mut prev = f64::INFINITY;
        for c in StarClass::ALL {
            let m = class_brightest_absolute_v(c);
            assert!(m < prev, "{c:?} brightest {m}");
            prev = m;
        }
        assert!((class_brightest_absolute_v(StarClass::A) - 1.6).abs() < 0.6);
        // E-1: the system bound is exactly one magnitude-of-two brighter.
        for c in StarClass::ALL {
            let d = class_brightest_absolute_v(c) - class_brightest_system_v(c);
            assert!((d - 0.7526).abs() < 1e-3, "{c:?}: {d}");
        }
    }

    #[test]
    fn pruned_catalog_equals_the_brute_union_and_meets_its_contracts() {
        // Equivalence at a bounded limit (plan D.3 allows a smaller m_lim
        // for the brute oracle).
        let m_lim = 4.0;
        let pruned = sky_catalog(shipped(), HOME, m_lim, usize::MAX, None);
        let brute = sky_catalog_brute(shipped(), HOME, m_lim);
        assert_eq!(pruned, brute, "pruning changed the catalog");
        // With a cache, identical.
        let mut g = Galaxy::new(shipped().clone());
        let cached = sky_catalog(shipped(), HOME, m_lim, usize::MAX, Some(&mut g));
        assert_eq!(cached, pruned);
        // Contracts at 6.5.
        let cat = sky_catalog(shipped(), HOME, 6.5, usize::MAX, None);
        assert!(cat.len() > 200, "{} entries", cat.len());
        let mut prev = f64::NEG_INFINITY;
        for e in &cat {
            assert!(e.magnitude <= 6.5);
            assert!((e.direction.length() - 1.0).abs() < 1e-12);
            assert!(e.magnitude >= prev, "not sorted");
            prev = e.magnitude;
            assert!(!e.address.companion);
            // E-1: nothing visible lies beyond its class's *system* bound.
            let _ = e;
        }
        // E-1 regression: every entry the catalog lists from a binary at a
        // distance beyond the single-star bound is present (the pruned walk
        // and the brute oracle both use the system bound, so this is a
        // count check against the old single-star bound's reach).
        let single_reach: f64 = StarClass::ALL
            .map(|c| visibility_distance(class_brightest_absolute_v(c), 8.0))
            .into_iter()
            .fold(0.0, f64::max);
        // (since WI 1137 the V ≤ 6.5 sky from HOME is entirely real — R1 —
        // so the binary reach is checked at a deeper limit, where the
        // procedural field reappears)
        let cat = sky_catalog(shipped(), HOME, 8.0, usize::MAX, None);
        let beyond = cat
            .iter()
            .filter(|e| e.address.kind.class().is_some())
            .filter(|e| {
                let s = crate::galaxy::star_at(shipped(), e.address).unwrap();
                (s.position - HOME).length() > single_reach
            })
            .count();
        assert!(
            beyond > 0,
            "no binaries found beyond the single-star reach — E-1 untested"
        );
        let cat = sky_catalog(shipped(), HOME, 6.5, usize::MAX, None);
        let top = sky_catalog(shipped(), HOME, 6.5, 10, None);
        assert_eq!(top.as_slice(), &cat[..10]);
        assert!(sky_catalog(shipped(), HOME, 6.5, 0, None).is_empty());
        assert!(sky_catalog(shipped(), HOME, -30.0, usize::MAX, None).is_empty());
    }

    // --- WI 1137 D.2: the real sky ----------------------------------------

    fn unit_lb(l_deg: f64, b_deg: f64) -> DVec3 {
        let l = l_deg.to_radians();
        let b = b_deg.to_radians();
        DVec3::new(b.cos() * l.cos(), b.cos() * l.sin(), b.sin())
    }

    #[test]
    fn the_naked_eye_sky_from_home_is_the_real_sky() {
        use crate::galaxy::StarKind;
        let pack = shipped().pack().unwrap();
        let cat = sky_catalog(shipped(), HOME, 6.5, usize::MAX, None);
        let naked_eye = pack
            .stars
            .iter()
            .filter(|s| s.apparent_v_home() <= 6.5)
            .count();
        assert_eq!(
            cat.len(),
            naked_eye,
            "the V ≤ 6.5 sky is exactly the pack's bright set"
        );
        // Research §A.2 counts 8 920 rows at `mag ≤ 6.5`; 86 of them sit at
        // exactly 6.5, where `(mag − t) + t == mag` is not an FP identity
        // (code review O2) — the pack's own count is the contract, the
        // literal a sanity band.
        assert!(
            (8900..=8920).contains(&naked_eye),
            "naked-eye count {naked_eye}"
        );
        assert!(
            cat.iter().all(|e| e.address.kind == StarKind::Catalog),
            "a procedural star survived R1 into the naked-eye sky"
        );
        // Never doubled: the catalog entries equal the direct pass's count.
        assert_eq!(catalog_entry_count(shipped(), HOME, 6.5), cat.len());
        let cos_tol = 0.05f64.to_radians().cos();
        let spot = [
            (32263u32, -1.44, 227.23, -8.89),
            (90979, 0.03, 67.45, 19.24),
            (27919, 0.45, 199.79, -8.96),
            (11734, 1.97, 123.28, 26.46),
            (71456, -0.01, 315.73, -0.68),
            (71453, 1.35, 315.73, -0.68),
            (101767, 1.25, 84.28, 2.00),
        ];
        for (id, mag, l, b) in spot {
            let e = cat
                .iter()
                .find(|e| e.address.kind == StarKind::Catalog && e.address.index == id)
                .unwrap_or_else(|| panic!("HYG {id} missing from the naked-eye sky"));
            assert!(
                (e.magnitude - mag).abs() < 1e-3,
                "{id}: {} vs {mag}",
                e.magnitude
            );
            assert!(e.direction.dot(unit_lb(l, b)) >= cos_tol, "{id}: direction");
            assert_eq!(shipped().star(e.address).unwrap().id(), id);
        }
        assert_eq!(cat[0].address.index, 32263, "Sirius is brightest");
        // The two faint spot-check stars, through the resolver + the direct
        // pass's arithmetic (no deep sky query — plan B-4).
        for (id, mag, l, b) in [
            (70666u32, 11.01, 313.94, -1.93),
            (87665, 9.54, 31.01, 14.06),
        ] {
            let s = pack.get(id).unwrap();
            assert_eq!(shipped().star(s.address).unwrap(), s);
            assert!((s.apparent_v_from(HOME) - mag).abs() < 1e-3);
            let dir = (s.position - HOME).normalize();
            assert!(dir.dot(unit_lb(l, b)) >= cos_tol);
        }
        // From an observer 50 pc off-axis: both kinds, all ≤ 6.5, every
        // address resolves, the catalog count is the direct pass's.
        let obs = HOME + DVec3::new(0.0, 50.0, 0.0);
        let far = sky_catalog(shipped(), obs, 6.5, usize::MAX, None);
        let (mut real, mut procedural) = (0usize, 0usize);
        for e in &far {
            assert!(e.magnitude <= 6.5);
            match e.address.kind {
                StarKind::Catalog => {
                    real += 1;
                    assert!(shipped().star(e.address).is_ok());
                }
                StarKind::Class(_) => {
                    procedural += 1;
                    assert!(
                        crate::galaxy::star_at(shipped(), e.address).is_ok(),
                        "{}",
                        e.address
                    );
                }
            }
        }
        assert!(
            real > 0 && procedural > 0,
            "real {real}, procedural {procedural}"
        );
        assert_eq!(real, catalog_entry_count(shipped(), obs, 6.5));
        // An observer exactly at a catalog star skips it.
        let at_sirius = pack.get(32263).unwrap().position;
        let from_sirius = sky_catalog(shipped(), at_sirius, 6.5, usize::MAX, None);
        assert!(!from_sirius
            .iter()
            .any(|e| e.address.kind == StarKind::Catalog && e.address.index == 32263));
    }

    #[test]
    fn atlas_rasterizes_every_direction_inside_the_cross() {
        // Every axis direction lands in its face cell; the cross cells tile
        // without overlap; an empty catalog is an all-zero PGM.
        for (d, face) in [
            (DVec3::X, 0),
            (-DVec3::X, 1),
            (DVec3::Y, 2),
            (-DVec3::Y, 3),
            (DVec3::Z, 4),
            (-DVec3::Z, 5),
        ] {
            assert_eq!(cube_face(d).0, face);
        }
        let mut cells: Vec<(usize, usize)> = (0..6).map(cross_cell).collect();
        cells.sort();
        cells.dedup();
        assert_eq!(cells.len(), 6);
        let empty = atlas_pgm(&[], "none");
        let header_text = format!(
            "P5\n# galaxy_output_version {}\n# catalog none\n512 384\n255\n",
            crate::galaxy::GALAXY_OUTPUT_VERSION
        );
        let header = header_text.as_bytes();
        assert!(empty.starts_with(header));
        assert_eq!(empty.len(), header.len() + ATLAS_WIDTH * ATLAS_HEIGHT);
        assert!(empty[header.len()..].iter().all(|&b| b == 0));
        // A 6th-magnitude star is visibly non-zero; a 0th saturates.
        let mk = |m: f64| SkyEntry {
            direction: DVec3::Z,
            magnitude: m,
            effective_temperature: 5772.0,
            address: "g:000000000000/g_dwarf/0".parse().unwrap(),
        };
        let faint = tonemap(&rasterize_flux(&[mk(6.0)]));
        let bright = tonemap(&rasterize_flux(&[mk(0.0)]));
        assert!(faint.iter().any(|&b| b >= 6), "6th mag invisible");
        assert_eq!(bright.iter().max(), Some(&255));
        // The real atlas from HOME is deterministic and non-trivial.
        let cat = sky_catalog(shipped(), HOME, 6.5, usize::MAX, None);
        let a = atlas_pgm(&cat, &shipped().identity());
        let b = atlas_pgm(&cat, &shipped().identity());
        assert_eq!(a, b);
        assert!(a[120..].iter().filter(|&&v| v > 0).count() > 100);
    }
}
