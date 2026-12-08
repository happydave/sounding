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
    let bulge = BULGE_AMPLITUDE * det_exp(-(R0_PC / THIN_HR_PC)) * det_exp(-(s / BULGE_SCALE_PC));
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
                .map(|c| format!(
                    " + companion m {:.3} a {:.2} AU e {:.2}",
                    c.star.mass,
                    c.orbit.semi_major_axis / crate::system_emit::AU_M,
                    c.orbit.eccentricity
                ))
                .unwrap_or_default()
        );
    }
    let centre = SectorId::from_position(DVec3::new(4.0, 4.0, 4.0)).unwrap();
    println!(
        "galactic-centre leaf: {} systems",
        sample_sector(shipped(), centre).stars.len()
    );
}
