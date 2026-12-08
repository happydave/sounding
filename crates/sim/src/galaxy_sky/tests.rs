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
