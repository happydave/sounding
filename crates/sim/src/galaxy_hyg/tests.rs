use super::*;
use crate::galaxy::LEAF_SIDE_PC;

/// Twelve real rows of `hyg_v44.csv` (research §A.3: the nine spot-check
/// stars, Sol, a placeholder-distance row, a row without `ci`).
const FIXTURE: &str = include_str!("../../tests/fixtures/hyg_fixture.csv");

fn unit_lb(l_deg: f64, b_deg: f64) -> DVec3 {
    let l = l_deg.to_radians();
    let b = b_deg.to_radians();
    DVec3::new(b.cos() * l.cos(), b.cos() * l.sin(), b.sin())
}

fn convert_fixture() -> (Conversion, HygPack) {
    let conv = convert_hyg_csv(FIXTURE, &ConvertParams::default()).expect("fixture converts");
    let pack = HygPack::from_ron_str(&conv.pack_text).expect("fixture pack validates");
    (conv, pack)
}

// --- A.3: converter contracts ----------------------------------------

#[test]
fn converter_meets_its_contracts_on_the_fixture() {
    let (conv, pack) = convert_fixture();
    assert_eq!(conv.count, 11, "12 rows minus Sol");
    assert_eq!(conv.nominal, 1);
    assert_eq!(conv.skipped_no_magnitude, 0);
    assert_eq!(conv.skipped_no_position, 0);
    assert!(pack.get(0).is_none(), "Sol is excluded");
    assert_eq!(pack.len(), 11);
    // Published galactic coordinates (research §A.3) to 0.01°.
    let published = [
        (32263u32, 227.23, -8.89),
        (90979, 67.45, 19.24),
        (27919, 199.79, -8.96),
        (11734, 123.28, 26.46),
        (71456, 315.73, -0.68),
        (71453, 315.73, -0.68),
        (70666, 313.94, -1.93),
        (101767, 84.28, 2.00),
        (87665, 31.01, 14.06),
    ];
    let cos_tol = 0.01f64.to_radians().cos();
    for (id, l, b) in published {
        let s = pack
            .get(id)
            .unwrap_or_else(|| panic!("id {id} in the pack"));
        let dir = (s.position - HOME).normalize();
        assert!(
            dir.dot(unit_lb(l, b)) >= cos_tol,
            "{id}: direction off the published (l, b) = ({l}, {b})"
        );
    }
    // Sgr A* from the matrix alone: (l, b) ≈ (359.944°, −0.046°).
    let ra = 266.41683f64.to_radians();
    let dec = -29.00781f64.to_radians();
    let p = DVec3::new(dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin());
    let g = equatorial_to_galaxy_frame(p) - HOME;
    assert!(g.dot(unit_lb(359.944, -0.046)) >= cos_tol);
    // Apparent V from HOME reproduces the catalog's `mag` to 1e-6.
    for (id, mag) in [
        (32263u32, -1.44),
        (90979, 0.03),
        (27919, 0.45),
        (11734, 1.97),
        (71456, -0.01),
        (71453, 1.35),
        (70666, 11.01),
        (101767, 1.25),
        (87665, 9.54),
        (208, 5.87),
        (32523, 5.54),
    ] {
        let s = pack.get(id).unwrap();
        assert!(
            (s.apparent_v_home() - mag).abs() < 1e-6,
            "{id}: apparent V {} vs catalog {mag}",
            s.apparent_v_home()
        );
    }
    // Ballesteros spot values (research §R.2 as printed), ±50 K.
    let vega = pack.get(90979).unwrap();
    assert!(
        (vega.temperature - 10_138.0).abs() < 50.0,
        "{}",
        vega.temperature
    );
    assert_eq!(vega.temperature_source, TemperatureSource::ColourIndex);
    let cen_b = pack.get(71453).unwrap();
    assert!(
        (cen_b.temperature - 4_996.0).abs() < 50.0,
        "{}",
        cen_b.temperature
    );
    // The placeholder row lands at the nominal distance, flagged.
    let ph = pack.get(208).unwrap();
    assert_eq!(ph.distance, DistanceQuality::Nominal);
    assert!(((ph.position - HOME).length() - 500.0).abs() < 1e-9);
    assert_eq!(ph.census_class, None);
    // The row without `ci` uses its spectral type (F5V → 6 550 K).
    let no_ci = pack.get(32523).unwrap();
    assert_eq!(no_ci.temperature_source, TemperatureSource::SpectralType);
    assert_eq!(no_ci.temperature, 6550.0);
    assert_eq!(no_ci.colour_index, None);
    // Names: proper first, Bayer/Flamsteed otherwise, HIP/HYG fallbacks.
    assert_eq!(vega.name.as_deref(), Some("Vega"));
    assert_eq!(vega.label(), "Vega");
    assert_eq!(no_ci.name, None);
    assert_eq!(no_ci.label(), "HIP 32609");
    assert_eq!(vega.constellation.as_deref(), Some("Lyr"));
    assert_eq!(vega.hip, Some(91262));
    // Converting twice is byte-identical (I5).
    let again = convert_hyg_csv(FIXTURE, &ConvertParams::default()).unwrap();
    assert_eq!(again.pack_text, conv.pack_text);
    // Every record lies in the leaf its address says.
    for s in &pack.stars {
        assert_eq!(SectorId::from_position(s.position), Some(s.address.sector));
        assert_eq!(s.address.kind, StarKind::Catalog);
        assert!(!s.address.companion);
        let parsed: StarAddress = s.address.to_string().parse().unwrap();
        assert_eq!(parsed, s.address);
    }
    // α Cen A/B and Proxima share a leaf or adjacent leaves.
    let a = pack.get(71456).unwrap().position;
    let p = pack.get(70666).unwrap().position;
    assert!((a - p).length() < 2.0 * LEAF_SIDE_PC);
}

#[test]
fn converter_refuses_malformed_input_by_line() {
    let bad = format!("{FIXTURE}1,2,3\n");
    match convert_hyg_csv(&bad, &ConvertParams::default()) {
        Err(HygError::Csv { line, .. }) => assert_eq!(line, 14),
        other => panic!("expected a CSV error, got {other:?}"),
    }
    let unterminated = format!("{FIXTURE}5,,,,\"\",\"oops,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,\n");
    assert!(matches!(
        convert_hyg_csv(&unterminated, &ConvertParams::default()),
        Err(HygError::Csv { .. })
    ));
    let no_col = FIXTURE.replacen("\"mag\"", "\"magnitude\"", 1);
    assert_eq!(
        convert_hyg_csv(&no_col, &ConvertParams::default()),
        Err(HygError::MissingColumn("mag".into()))
    );
    // A deeper cut keeps more of the fixture; a shallow one fewer.
    let deep = convert_hyg_csv(
        FIXTURE,
        &ConvertParams {
            bright_limit: 12.0,
            nearby_radius_pc: 0.0,
            nominal_distance_pc: 500.0,
        },
    )
    .unwrap();
    assert_eq!(deep.count, 11);
    let shallow = convert_hyg_csv(
        FIXTURE,
        &ConvertParams {
            bright_limit: 1.0,
            nearby_radius_pc: 0.0,
            nominal_distance_pc: 500.0,
        },
    )
    .unwrap();
    assert_eq!(shallow.count, 4, "Sirius, Vega, Betelgeuse, α Cen A");
}

// --- B.3: loader negatives ------------------------------------------

#[test]
fn loader_refuses_malformed_packs_with_typed_errors() {
    let (conv, _) = convert_fixture();
    let text = conv.pack_text;
    let stale = text.replacen("format: 1,", "format: 7,", 1);
    assert_eq!(
        HygPack::from_ron_str(&stale).err(),
        Some(HygError::Format { found: 7 })
    );
    let unknown = text.replacen("catalog: \"HYG\",", "catalog: \"HYG\", bogus: 1,", 1);
    assert!(matches!(
        HygPack::from_ron_str(&unknown),
        Err(HygError::Parse(_))
    ));
    let dup = text.replacen("(id: 90979,", "(id: 32263,", 1);
    assert_eq!(
        HygPack::from_ron_str(&dup).err(),
        Some(HygError::DuplicateId(32263))
    );
    let nan = text.replacen("absolute_v: 1.45", "absolute_v: NaN", 1);
    assert!(matches!(
        HygPack::from_ron_str(&nan),
        Err(HygError::NonFinite {
            id: 32263,
            field: "absolute_v"
        }) | Err(HygError::Parse(_))
    ));
    let outside = text.replacen("position: (-8", "position: (-800000", 1);
    assert!(matches!(
        HygPack::from_ron_str(&outside),
        Err(HygError::OutsideGalaxy { .. })
    ));
    let cold = text.replacen("temperature: 9", "temperature: -9", 1);
    assert!(matches!(
        HygPack::from_ron_str(&cold),
        Err(HygError::Unphysical {
            field: "temperature",
            ..
        })
    ));
    let miscount = text.replacen("count: 11,", "count: 10,", 1);
    assert_eq!(
        HygPack::from_ron_str(&miscount).err(),
        Some(HygError::CountMismatch {
            declared: 10,
            found: 11
        })
    );
    let no_licence = text.replacen("licence: \"CC BY-SA 4.0\",", "licence: \"\",", 1);
    assert_eq!(
        HygPack::from_ron_str(&no_licence).err(),
        Some(HygError::BadHeader { field: "licence" })
    );
}

// --- The shipped document (B.1, I2; runtime-loaded since WI 1138) -----

/// The shipped document, loaded once per test binary from the content
/// root (`CARGO_MANIFEST_DIR/../../content/catalogs/hyg.ron`) — a
/// test-only cache; production code has no global.
pub(crate) fn shipped_catalog() -> &'static StarCatalog {
    static CAT: std::sync::OnceLock<StarCatalog> = std::sync::OnceLock::new();
    CAT.get_or_init(|| {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
        StarCatalog::load(&root, SHIPPED_STAR_CATALOG_ID)
            .expect("the shipped star catalog document must load")
    })
}

#[test]
fn shipped_document_validates_and_carries_its_licence() {
    let cat = shipped_catalog();
    let pack = cat.pack().unwrap();
    assert_eq!(pack.id, "hyg");
    assert!(
        pack.identity().starts_with("HYG 4.4 hyg "),
        "{}",
        pack.identity()
    );
    assert_eq!(cat.identity(), pack.identity());
    assert_eq!(pack.licence, "CC BY-SA 4.0");
    assert!(pack.attribution.contains("HYG Database v4.4"));
    assert!(pack.attribution.contains("CC BY-SA 4.0"));
    assert_eq!(pack.catalog_version, "4.4");
    assert_eq!(pack.bright_limit, 6.5);
    assert_eq!(pack.count_with_mag_at_most(6.5), pack.naked_eye_count());
    assert!(pack.get(0).is_none());
    // Every record lies where its address says, and every address
    // round-trips (plan C.4, whole pack); ids are unique by construction.
    for s in &pack.stars {
        assert_eq!(SectorId::from_position(s.position), Some(s.address.sector));
        let parsed: StarAddress = s.address.to_string().parse().unwrap();
        assert_eq!(parsed, s.address);
    }
    // A built companion-marked catalog address is refused (review O4).
    let built = StarAddress {
        companion: true,
        ..pack.stars[0].address
    };
    assert!(matches!(
        cat.star(built),
        Err(GalaxyError::WrongKind { .. })
    ));
    assert!(pack.len() >= 11, "bootstrap pack or the real one");
    // A second load is the same document: same digest, `same_document`.
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
    let again = StarCatalog::load(&root, SHIPPED_STAR_CATALOG_ID).unwrap();
    assert_eq!(again.pack().unwrap().digest, pack.digest);
    assert!(again.same_document(cat));
    assert!(!StarCatalog::none().same_document(cat));
    assert!(StarCatalog::none().same_document(&StarCatalog::none()));
    assert_eq!(StarCatalog::none().identity(), "none");
}

#[test]
fn loader_refuses_missing_and_invalid_documents_by_path() {
    let root = std::env::temp_dir().join(format!("snd-1138-{}", std::process::id()));
    let dir = root.join(STAR_CATALOG_DIR);
    std::fs::create_dir_all(&dir).unwrap();
    let missing = StarCatalog::load(&root, "nope").unwrap_err();
    assert!(
        matches!(missing, StarCatalogError::Missing { ref path } if path.ends_with("catalogs/nope.ron"))
    );
    assert!(missing.to_string().contains("nope.ron"));
    std::fs::write(dir.join("stale.ron"), "(format: 99)").unwrap();
    let stale = StarCatalog::load(&root, "stale").unwrap_err();
    assert!(matches!(
        stale,
        StarCatalogError::Invalid {
            error: HygError::Format { found: 99 },
            ..
        }
    ));
    std::fs::write(dir.join("junk.ron"), "(format: 1, bogus: 1)").unwrap();
    assert!(matches!(
        StarCatalog::load(&root, "junk").unwrap_err(),
        StarCatalogError::Invalid {
            error: HygError::Parse(_),
            ..
        }
    ));
    // With no document every catalog address is a typed refusal.
    let none = StarCatalog::none();
    let s = &shipped_catalog().pack().unwrap().stars[0];
    assert!(matches!(
        none.star(s.address),
        Err(GalaxyError::NoSuchStar { count: 0, .. })
    ));
    assert!(none.stars_in(s.address.sector).is_empty());
    assert_eq!(none.bright_limit(), None);
    std::fs::remove_dir_all(&root).ok();
}

impl HygPack {
    fn count_with_mag_at_most(&self, m: f64) -> usize {
        self.stars
            .iter()
            .filter(|s| s.apparent_v_home() <= m)
            .count()
    }
    fn naked_eye_count(&self) -> usize {
        self.count_with_mag_at_most(self.bright_limit)
    }
}

// --- Spectral parsing, temperatures, census class ---------------------

#[test]
fn spectral_types_parse_as_documented() {
    use LuminosityClass::*;
    for (text, letter, class) in [
        ("A0Vvar", Some('A'), Dwarf),
        ("F7:Ib-IIv SB", Some('F'), Supergiant),
        ("K0III", Some('K'), Giant),
        ("K0IV", Some('K'), Subgiant),
        ("G8IV-V", Some('G'), Subgiant),
        ("M5Ve", Some('M'), Dwarf),
        ("M2Ib", Some('M'), Supergiant),
        ("B1Ia", Some('B'), Supergiant),
        ("O9.5Ia", Some('O'), Supergiant),
        ("sdM4", Some('M'), Dwarf),
        ("dM3", Some('M'), Dwarf),
        ("gK0", Some('K'), Giant),
        ("k2", Some('K'), Dwarf),
        ("m", Some('M'), Dwarf),
        ("A0m...", Some('A'), Unknown),
        ("F5V:+...", Some('F'), Dwarf),
        ("DA", None, WhiteDwarf),
        ("DC9", None, WhiteDwarf),
        ("D", None, WhiteDwarf),
        ("", None, Unknown),
        ("C5,4", None, Unknown),
        ("WN6", None, Unknown),
    ] {
        let p = SpectralParse::of(Some(text));
        assert_eq!((p.letter, p.luminosity), (letter, class), "`{text}`");
    }
    assert_eq!(SpectralParse::of(None).luminosity, Unknown);
}

#[test]
fn temperatures_follow_the_rule() {
    let g2 = SpectralParse::of(Some("G2V"));
    let (t, src) = temperature_of(Some(0.65), &g2);
    assert!((t - 5770.0).abs() < 10.0, "{t}");
    assert_eq!(src, TemperatureSource::ColourIndex);
    let (t, src) = temperature_of(None, &g2);
    assert_eq!((t, src), (5660.0, TemperatureSource::SpectralType));
    let (t, src) = temperature_of(None, &SpectralParse::of(Some("K5III")));
    assert_eq!((t, src), (3980.0, TemperatureSource::SpectralType));
    let (t, src) = temperature_of(None, &SpectralParse::of(Some("B1Ia")));
    assert_eq!((t, src), (13_400.0, TemperatureSource::SpectralType));
    let (t, src) = temperature_of(None, &SpectralParse::of(Some("DA")));
    assert_eq!((t, src), (10_000.0, TemperatureSource::SpectralType));
    let (t, src) = temperature_of(None, &SpectralParse::of(None));
    assert_eq!((t, src), (5660.0, TemperatureSource::Default));
    // An absurd colour index falls through to the table.
    let (_, src) = temperature_of(Some(-0.7), &g2);
    assert_eq!(src, TemperatureSource::SpectralType);
}

#[test]
fn census_class_and_recipes_follow_the_override_model() {
    let (_, pack) = convert_fixture();
    // α Cen A (G2V, M_V 4.38 → 1.085 M☉) → F by the shipped archetype
    // bands (the 1129 band-misalignment limitation: G/F splits at
    // 1.05 M☉); B (K1V, 5.74 → 0.885 M☉) → G for the same reason (K/G
    // splits at 0.8); Proxima (M5Ve, 15.45) → M; Barnard's (sdM4,
    // 13.24) → M.
    assert_eq!(pack.get(71456).unwrap().census_class, Some(StarClass::F));
    assert_eq!(pack.get(71453).unwrap().census_class, Some(StarClass::G));
    assert_eq!(pack.get(70666).unwrap().census_class, Some(StarClass::M));
    assert_eq!(pack.get(87665).unwrap().census_class, Some(StarClass::M));
    // Vega (A0V, M_V 0.60 → 2.6 M☉) is above the A band; Betelgeuse,
    // Polaris, Deneb are evolved; Sirius (A0m, M_V 1.45 → 2.0 M☉) fits.
    assert_eq!(pack.get(90979).unwrap().census_class, None);
    assert_eq!(pack.get(27919).unwrap().census_class, None);
    assert_eq!(pack.get(11734).unwrap().census_class, None);
    assert_eq!(pack.get(101767).unwrap().census_class, None);
    assert_eq!(pack.get(32263).unwrap().census_class, Some(StarClass::A));
    let cen_a = pack.get(71456).unwrap();
    let r = catalog_recipe(cen_a).unwrap();
    assert_eq!(r.class, StarClass::F);
    assert!((r.mass - 1.085).abs() < 0.03, "{}", r.mass);
    assert!((r.luminosity - 1.5).abs() < 0.15, "{}", r.luminosity);
    assert!((r.radius - 1.2).abs() < 0.15, "{}", r.radius);
    assert_eq!(r.metallicity, 0.0);
    assert_eq!(r.age, 0.5 * (0.2 + 3.2));
    let text = catalog_star_pack_text(cen_a).unwrap();
    assert!(text.contains("luminosity:") && text.contains("\"catalog\", \"hyg\""));
    for (id, word) in [
        (27919u32, "evolved"),
        (208, "nominal"),
        (90979, "archetype bands"),
    ] {
        match catalog_recipe(pack.get(id).unwrap()) {
            Err(HygError::NotEligible { reason, .. }) => {
                assert!(reason.contains(word), "{id}: {reason}")
            }
            other => panic!("{id}: expected NotEligible, got {other:?}"),
        }
    }
    assert_eq!(mass_from_absolute_v(4.80), Some(1.0));
    assert_eq!(mass_from_absolute_v(-2.0), None);
    assert_eq!(mass_from_absolute_v(25.0), None);
    let wd = SpectralParse::of(Some("DA"));
    assert_eq!(census_class(11.0, DistanceQuality::Measured, &wd), None);
}

#[test]
fn catalog_addresses_resolve_and_refuse_as_typed() {
    let cat = shipped_catalog();
    let pack = cat.pack().unwrap();
    let s = &pack.stars[0];
    assert_eq!(cat.star(s.address).unwrap(), s);
    let wrong_sector = StarAddress {
        sector: SectorId::from_position(HOME + DVec3::new(3000.0, 0.0, 0.0)).unwrap(),
        ..s.address
    };
    assert!(matches!(
        cat.star(wrong_sector),
        Err(GalaxyError::NoSuchStar { .. })
    ));
    let procedural = StarAddress {
        kind: StarKind::Class(StarClass::M),
        ..s.address
    };
    assert!(matches!(
        cat.star(procedural),
        Err(GalaxyError::WrongKind { .. })
    ));
    let with_c = format!("{}/c", s.address);
    assert!(matches!(
        with_c.parse::<StarAddress>(),
        Err(GalaxyError::BadAddress {
            part: "companion mark",
            ..
        })
    ));
}

/// WI 1138 plan A.5 / I3: no crate embeds the catalog document.
#[test]
fn no_source_embeds_the_star_catalog_document() {
    fn walk(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
        for e in std::fs::read_dir(dir).unwrap().flatten() {
            let p = e.path();
            if p.is_dir() {
                walk(&p, out);
            } else if p.extension().is_some_and(|x| x == "rs") {
                out.push(p);
            }
        }
    }
    let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let mut files = Vec::new();
    walk(&crates, &mut files);
    assert!(
        files.len() > 50,
        "{} sources found under crates/",
        files.len()
    );
    for f in files {
        let text = std::fs::read_to_string(&f).unwrap();
        for (n, line) in text.lines().enumerate() {
            let embeds = line.contains("include_str!") || line.contains("include_bytes!");
            assert!(
                !(embeds && line.contains("hyg.ron")),
                "{}:{}: embeds the star catalog document",
                f.display(),
                n + 1
            );
        }
    }
}

// --- A.4: the committed pack is the converter's output ----------------

/// Plan A.4: the committed pack is the converter's output. Asserts
/// byte-identity by default; set `HYG_REGEN=1` to rewrite the pack
/// instead (review O5).
#[test]
#[ignore = "needs tmp/hyg/hyg_v44.csv; asserts the committed pack (HYG_REGEN=1 rewrites it)"]
fn regenerate_hyg_pack_from_the_catalog() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap();
    let csv_path = root.join("tmp/hyg/hyg_v44.csv");
    let Ok(csv) = std::fs::read_to_string(&csv_path) else {
        println!("skipping: {} is absent", csv_path.display());
        return;
    };
    let conv = convert_hyg_csv(&csv, &ConvertParams::default()).expect("converts");
    println!(
        "converted {} records ({} nominal; skipped {} no-mag, {} no-position); {} bytes",
        conv.count,
        conv.nominal,
        conv.skipped_no_magnitude,
        conv.skipped_no_position,
        conv.pack_text.len()
    );
    let path = StarCatalog::path_of(&root.join("content"), SHIPPED_STAR_CATALOG_ID);
    let committed = std::fs::read_to_string(&path).expect("the shipped document exists");
    if conv.pack_text == committed {
        println!("committed pack is byte-identical to a fresh conversion");
    } else if std::env::var_os("HYG_REGEN").is_some() {
        std::fs::write(&path, &conv.pack_text).expect("write pack");
        println!(
            "wrote {} (differed from the committed pack)",
            path.display()
        );
    } else {
        panic!(
            "the committed pack differs from a fresh conversion ({} vs {} bytes); \
                 run with HYG_REGEN=1 to rewrite it deliberately",
            committed.len(),
            conv.pack_text.len()
        );
    }
}
