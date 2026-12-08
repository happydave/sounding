use super::*;
use crate::check::check_report;
use crate::content;
use crate::system_library::{load_system, save_system};

/// The committed emitted-output golden matrix (compile-time copy).
const GOLDEN: &str = include_str!("../../golden/emitted_system_digests.txt");

/// The shipped stellar archetypes, in pack order (the shared harness set).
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

/// The N4 fuzz corpus: 32 pinned u64-spanning system seeds (plan §G.3 —
/// fixed, no wall-clock, no randomness in the corpus itself).
const FUZZ_SEEDS: [u64; 32] = [
    0,
    1,
    2,
    3,
    5,
    7,
    11,
    13,
    17,
    23,
    29,
    31,
    42,
    99,
    123,
    1_000,
    7_777,
    12_345,
    99_999,
    1_048_576,  // 2^20
    16_777_215, // 2^24 - 1
    123_456_789,
    987_654_321,
    4_294_967_296,         // 2^32
    68_719_476_735,        // 2^36 - 1
    1_099_511_627_776,     // 2^40
    281_474_976_710_656,   // 2^48
    4_503_599_627_370_496, // 2^52
    9_007_199_254_740_992, // 2^53
    1 << 60,
    u64::MAX - 1,
    u64::MAX,
];

fn embedded() -> Vec<&'static str> {
    vec![content::embedded_pack_source()]
}

fn compose_with(pack: &str) -> Catalog {
    Catalog::compose(&[content::embedded_pack_source(), pack], &[], &[]).unwrap()
}

fn record_body<'a>(catalog: &'a Catalog, id: &str) -> &'a BodyAsset {
    match &catalog.get(id).unwrap().record {
        Record::BodyRecipe(r) => &r.body,
        other => panic!("record `{id}` is not a body recipe: {other:?}"),
    }
}

/// §A coherence courtesy: the two IAU nominal μ literals agree with the
/// formation domain's Earth-masses-per-solar-mass contract literal to
/// ≤ 1e-6 relative — independent literals, silent drift stopped.
#[test]
fn unit_conversion_constants_cohere_with_the_formation_literal() {
    let ratio = GM_SUN / GM_EARTH;
    let rel = (ratio - formation::M_SUN_IN_EARTH_MASSES).abs() / ratio;
    assert!(rel <= 1e-6, "GM_SUN/GM_EARTH = {ratio}, relative dev {rel}");
    // The AU spelling is the exact IAU 2012 value the placed tests pin.
    assert_eq!(AU_M, 1.495978707e11);
}

/// G.5 — the `emit/…` tag family is an output contract: tag spellings,
/// the child-seed literals, and the 53-bit mask are pinned (changing any
/// is a deliberate EMIT_OUTPUT_VERSION break).
#[test]
fn emit_stream_tags_and_literals_are_pinned() {
    assert_eq!(
        planet_stream_tag(0, "surface-seed"),
        "emit/planet/0/surface-seed"
    );
    assert_eq!(
        planet_stream_tag(3, "arg-periapsis"),
        "emit/planet/3/arg-periapsis"
    );
    assert_eq!(
        planet_stream_tag(1, "mean-anomaly"),
        "emit/planet/1/mean-anomaly"
    );
    assert_eq!(
        planet_stream_tag(7, "bond-albedo"),
        "emit/planet/7/bond-albedo"
    );
    // Cross-release stability canaries (the child_seed_literals pattern).
    assert_eq!(
        child_seed(0, "emit/planet/0/surface-seed"),
        0xA07A_9596_1606_9000
    );
    assert_eq!(
        child_seed(42, "emit/planet/3/arg-periapsis"),
        0x59E4_A6B4_D844_CC52
    );
    assert_eq!(
        child_seed(u64::MAX, "emit/planet/7/bond-albedo"),
        0xE0B2_694B_8BC3_3CD0
    );
    assert_eq!(
        child_seed(7, "emit/planet/1/mean-anomaly"),
        0xFA10_09C3_78C7_FFEB
    );
    // The surface seed is the masked stream value, inside the authored
    // numeric-slot bound.
    for (seed, j) in [(0u64, 0usize), (42, 3), (u64::MAX, 9)] {
        let s = planet_surface_seed(seed, j);
        assert_eq!(
            s,
            child_seed(seed, &planet_stream_tag(j, "surface-seed")) & SEED_MASK
        );
        assert!(s < MAX_AUTHORED_SEED);
    }
    // The mask and the content-side validation bound cannot drift.
    assert_eq!(MAX_AUTHORED_SEED as f64, content::MAX_AUTHORED_SEED);
}

/// I-E determinism: two independent calls with equal inputs yield
/// byte-identical pack text and byte-identical serialized documents.
#[test]
fn generation_is_deterministic_byte_identical() {
    let a = generate_system(&embedded(), "sol", 42, None, None, &StarCatalog::none()).unwrap();
    let b = generate_system(&embedded(), "sol", 42, None, None, &StarCatalog::none()).unwrap();
    assert_eq!(a.pack, b.pack);
    assert_eq!(a.system_json, b.system_json);
    assert_eq!(a.digest, b.digest);
    // The system value itself is field-for-field equal.
    assert_eq!(a.system, b.system);
}

/// The full-mapping fixture (sol @ seed 366 carries giants + icy +
/// stripped + locked + migrated planets — probed and pinned): every
/// emitted spelling lands in the pack text as specified (§§B.2–B.5),
/// including the C3 stripping rule and its NB-1 greenhouse sibling.
///
/// Re-pinned by WI 964 (was sol @ 11): the WI 964 formation laws
/// re-shaped every sol system (seed 11 lost its stripped planet);
/// seeds 0..4000 were searched under the shipped law and 366 is the
/// first seed carrying all five flags (search recorded in WI 964
/// code.md; the rare flag is `tidally_locked`, ~2 % of sol seeds).
#[test]
fn sol_seed_366_covers_the_full_mapping() {
    let star = match &content::embedded_catalog().get("sol").unwrap().record {
        Record::Star(s) => s.star.clone(),
        other => panic!("{other:?}"),
    };
    let out = formation::form_system(&star, 366).unwrap();
    assert!(out
        .planets
        .iter()
        .any(|p| p.class == CompositionClass::GasGiant));
    assert!(out.planets.iter().any(|p| p.class == CompositionClass::Icy));
    assert!(out.planets.iter().any(|p| p.atmosphere_stripped));
    assert!(out.planets.iter().any(|p| p.tidally_locked));
    assert!(out.planets.iter().any(|p| p.migrated));

    let gen = generate_system(&embedded(), "sol", 366, None, None, &StarCatalog::none()).unwrap();
    assert_eq!(gen.planet_count, out.planets.len());
    assert_eq!(gen.star_ref, "sol");
    assert!(gen.pack.contains("tags: [\"generated\", \"star-seat\"]"));

    for (j, p) in out.planets.iter().enumerate() {
        let record_id = format!("{}-p{j}", gen.system.id);
        let block = record_block(&gen.pack, &record_id);
        let a_m = p.semi_major_axis * AU_M;
        let flux = placed::stellar_flux(star.luminosity, a_m);
        // C3 rule 1: the authored insolation is the orbit's flux, and the
        // orbit stores the same a_m (checked on the system value).
        assert!(
            block.contains(&format!("nominal_insolation: {flux:?}")),
            "{block}"
        );
        match &gen.system.bodies[j + 1].placement {
            Placement::Orbiting { orbit, .. } => {
                assert_eq!(orbit.semi_major_axis.to_bits(), a_m.to_bits());
                assert_eq!(orbit.eccentricity.to_bits(), p.eccentricity.to_bits());
                assert_eq!(orbit.mu.to_bits(), (star.mass * GM_SUN).to_bits());
                assert!((0.0..TAU).contains(&orbit.arg_periapsis));
                assert!((0.0..TAU).contains(&orbit.mean_anomaly_at_epoch));
                assert_eq!(orbit.sense, 1.0);
                assert_eq!(orbit.epoch, 0.0);
            }
            other => panic!("planet {j} is not orbiting: {other:?}"),
        }
        match p.class {
            CompositionClass::GasGiant => {
                assert!(block.contains("parent: \"gas-giant\""), "{block}");
                assert!(
                    block.contains(&format!("mu: {:?}", p.mass * GM_EARTH)),
                    "{block}"
                );
                assert!(block.contains("class:gas-giant"), "{block}");
                assert!(
                    !block.contains("gravity:"),
                    "a fixed child authors mu, never gravity"
                );
                assert!(!block.contains("suppress:"), "{block}");
            }
            CompositionClass::Rocky | CompositionClass::Icy => {
                assert!(block.contains("parent: \"rocky\""), "{block}");
                assert!(
                    block.contains("suppress: [\"radius\", \"gravity\""),
                    "{block}"
                );
                assert!(
                    !block.contains("mu:"),
                    "a sampled child authors gravity, never mu"
                );
                let class_tag = if p.class == CompositionClass::Icy {
                    "class:icy"
                } else {
                    "class:rocky"
                };
                assert!(block.contains(class_tag), "{block}");
            }
        }
        // C3 rule 2 + NB-1: stripped ⇒ explicit pressure AND greenhouse
        // zero, suppress-admitted; unstripped ⇒ neither authored.
        if p.atmosphere_stripped {
            assert!(
                block.contains("atmosphere_surface_pressure: 0.0"),
                "{block}"
            );
            assert!(block.contains("greenhouse_delta_t: 0.0"), "{block}");
            assert!(block.contains("\"atmosphere_surface_pressure\""), "{block}");
            assert!(block.contains("stripped"), "{block}");
        } else if p.class != CompositionClass::GasGiant {
            assert!(!block.contains("atmosphere_surface_pressure"), "{block}");
            assert!(!block.contains("greenhouse_delta_t"), "{block}");
        }
        // Locked ⇒ rotation authored as the orbital period.
        if p.tidally_locked {
            let period = TAU * (a_m.powi(3) / (star.mass * GM_SUN)).sqrt();
            assert!(
                block.contains(&format!("rotation_period: {period:?}")),
                "{block}"
            );
            assert!(block.contains("locked"), "{block}");
        }
        if p.migrated {
            assert!(block.contains("migrated"), "{block}");
        }
    }
}

/// Extracts one record's text block from the emitted pack (id line to the
/// record's closing paren — the fixed emission layout).
fn record_block<'a>(pack: &'a str, id: &str) -> &'a str {
    let start = pack
        .find(&format!("id: {id:?}"))
        .unwrap_or_else(|| panic!("record `{id}` not in pack:\n{pack}"));
    let end = pack[start..]
        .find("\n    )),")
        .map(|e| start + e)
        .unwrap_or(pack.len());
    &pack[start..end]
}

/// G.4 — U1: no emitted field is a mode-relative derived name. Sampled
/// children never author `content::BODY_SAMPLED_DERIVED` (the medium
/// relations, `mu`, `ocean_density_gradient`); fixed children (seat,
/// giants) never author `content::BODY_FIXED_DERIVED` (the relations +
/// `gravity`). Welded to the vocabulary constants (WI 948), not a local
/// list. Scanned over the full 8-seed sol matrix (giant-, icy-, and
/// stripped-bearing).
#[test]
fn u1_no_emitted_field_is_a_derived_name() {
    for seed in SEEDS {
        let gen =
            generate_system(&embedded(), "sol", seed, None, None, &StarCatalog::none()).unwrap();
        for block in gen.pack.split("BodyRecipe((").skip(1) {
            let sampled = block.contains("parent: \"rocky\"");
            let (mode, derived): (&str, &[&str]) = if sampled {
                ("sampled", &content::BODY_SAMPLED_DERIVED)
            } else {
                ("fixed", &content::BODY_FIXED_DERIVED)
            };
            for &name in derived {
                assert!(
                    !block.contains(&format!("\n        {name}:")),
                    "derived `{name}` authored on a {mode} record:\n{block}"
                );
            }
        }
    }
}

/// §B.1 — the `--star-seed` variant: the pack emits exactly one star
/// child (`parent + seed`, nothing else star-shaped), the primary
/// references it, and the sampled star it resolves to drives the flux
/// (self-verified equality inside `generate_system`).
#[test]
fn star_seed_variant_emits_a_resolving_star_child() {
    let gen = generate_system(
        &embedded(),
        "g_dwarf",
        42,
        Some(7),
        None,
        &StarCatalog::none(),
    )
    .unwrap();
    assert_eq!(gen.star_ref, format!("{}-star", gen.system.id));
    assert!(gen.system.id.ends_with("-s0000000000000007"));
    assert!(gen.pack.contains("Star(("));
    assert!(gen.pack.contains("parent: \"g_dwarf\""));
    assert!(gen.pack.contains("seed: 7"));
    assert_eq!(gen.system.primary.as_ref().unwrap().star, gen.star_ref);
    // The composed child resolves to the archetype family's resample —
    // the shared arm, welded.
    let catalog = compose_with(&gen.pack);
    let (child, parent) = match (
        &catalog.get(&gen.star_ref).unwrap().record,
        &content::embedded_catalog().get("g_dwarf").unwrap().record,
    ) {
        (Record::Star(c), Record::Star(p)) => (c.star.clone(), p.clone()),
        other => panic!("{other:?}"),
    };
    assert_eq!(child, parent.resample(7).unwrap());
    // Determinism holds for the variant too.
    let again = generate_system(
        &embedded(),
        "g_dwarf",
        42,
        Some(7),
        None,
        &StarCatalog::none(),
    )
    .unwrap();
    assert_eq!(gen.pack, again.pack);
    assert_eq!(gen.system_json, again.system_json);
}

/// §C scenario — a zero-planet formation output emits a valid one-body
/// system (star seat root, no placements, primary set) that compiles
/// with zero views; never an error.
#[test]
fn zero_planet_output_emits_a_valid_seat_only_system() {
    // The starved-disc star (the formation fixture's spelling, authored
    // as a fixed catalog record with pinned luminosity/radius —
    // re-pinned by WI 964 alongside `starved_star()`: the drift term
    // lifted the old 0.08 M☉ / 1e-4 L☉ disc above the discard floor).
    let starved = r#"#![enable(implicit_some)]
            (format: 2, id: "t-starved", version: "1", records: [
                Star(( id: "starved", name: "Starved", mass: 0.005, age: 1.0,
                    metallicity: -2.0, luminosity: 0.000001, radius: 0.05 )),
            ])"#;
    let texts = vec![content::embedded_pack_source(), starved];
    let gen = generate_system(&texts, "starved", 42, None, None, &StarCatalog::none()).unwrap();
    assert_eq!(gen.planet_count, 0);
    assert_eq!(gen.system.bodies.len(), 1);
    assert!(matches!(gen.system.bodies[0].placement, Placement::Root));
    assert_eq!(gen.system.primary.as_ref().unwrap().star, "starved");
    // Compiles with zero views (the seat gets none by design).
    let mut all = texts.clone();
    all.push(&gen.pack);
    let catalog = Catalog::compose(&all, &[], &[]).unwrap();
    let assets = vec![record_body(&catalog, &gen.system.bodies[0].asset_id).clone()];
    let compiled =
        placed::compile_system(&gen.system, &assets, &catalog, &StarCatalog::none()).unwrap();
    assert!(compiled.views.is_empty());
}

/// Edge cases: every refusal is loud and typed (plan Edge Cases).
#[test]
fn refusals_are_loud_and_typed() {
    // Unknown star.
    assert!(matches!(
        generate_system(&embedded(), "nope", 1, None, None, &StarCatalog::none()),
        Err(EmitError::UnknownStar(id)) if id == "nope"
    ));
    // Not a star.
    assert!(matches!(
        generate_system(&embedded(), "earthlike", 1, None, None, &StarCatalog::none()),
        Err(EmitError::NotAStar(id)) if id == "earthlike"
    ));
    // --star-seed against the fixed `sol` record: no bands to draw.
    assert!(matches!(
        generate_system(&embedded(), "sol", 1, Some(7), None, &StarCatalog::none()),
        Err(EmitError::StarNotSampled(id)) if id == "sol"
    ));
    // A star seed above the authored ceiling.
    assert!(matches!(
        generate_system(&embedded(), "g_dwarf", 1, Some(MAX_AUTHORED_SEED + 1), None, &StarCatalog::none()),
        Err(EmitError::SeedCeiling { seed }) if seed == MAX_AUTHORED_SEED + 1
    ));
    // Exactly the ceiling is allowed (inclusive bound).
    generate_system(
        &embedded(),
        "g_dwarf",
        1,
        Some(MAX_AUTHORED_SEED),
        None,
        &StarCatalog::none(),
    )
    .unwrap();
    // A record-id collision with a user-pack id surfaces the composition's
    // typed DuplicateId through self-verification; nothing returned.
    let seat_id = generate_system(&embedded(), "sol", 3, None, None, &StarCatalog::none())
        .unwrap()
        .emitted_record_ids[0]
        .clone();
    let collide = format!(
        r#"#![enable(implicit_some)]
            (format: 2, id: "t-collide", version: "1", records: [
                BodyRecipe(( id: {seat_id:?}, name: "Squatter",
                    mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                    atmosphere_surface_pressure: 0.0,
                    nominal_insolation: 0.0, bond_albedo: 0.0, greenhouse_delta_t: 0.0,
                    ocean_surface_density: 0.0, ocean_density_gradient: 0.0,
                    ocean_temperature: 0.0, surface_seed: 0 )),
            ])"#
    );
    let texts = vec![content::embedded_pack_source(), collide.as_str()];
    assert!(matches!(
        generate_system(&texts, "sol", 3, None, None, &StarCatalog::none()),
        Err(EmitError::Content(_))
    ));
}

/// §D scenario — the canonical gas-giant base: absent from the catalog
/// (abstract = inheritance target, not content), welded to the emitter's
/// mirrored constants through a probe child, and giant-scaled fixed-arm
/// placed identity (authored insolation == orbit flux ⇒ bit-identical
/// placed view).
#[test]
fn gas_giant_base_is_abstract_welded_and_placed_identical() {
    let catalog = content::embedded_catalog();
    assert!(
        catalog.get("gas-giant").is_none(),
        "the base must not resolve into the catalog"
    );
    // A hand-authored child at a known orbit's flux.
    let d = 5.2 * AU_M;
    let s = placed::stellar_flux(1.0, d);
    let child = format!(
        r#"#![enable(implicit_some)]
            (format: 2, id: "t-giant", version: "1", records: [
                BodyRecipe(( id: "jove", name: "Jove", parent: "gas-giant",
                    mu: 1.26686534e17, radius: 6.9911e7,
                    nominal_insolation: {s:?}, bond_albedo: 0.34,
                    surface_seed: 5 )),
            ])"#
    );
    let catalog = compose_with(&child);
    let jove = record_body(&catalog, "jove");
    // Weld: the resolved child's inputs are the emitter's mirrored base
    // constants (bodies.ron and system_emit.rs cannot drift).
    let inputs = FixedBodyInputs {
        mu: Some(1.26686534e17),
        radius: Some(6.9911e7),
        atmosphere_surface_pressure: Some(GIANT_PRESSURE_PA),
        ocean_surface_density: Some(0.0),
        ocean_density_gradient: Some(0.0),
        ocean_temperature: Some(0.0),
        nominal_insolation: Some(s),
        bond_albedo: Some(0.34),
        greenhouse_delta_t: Some(GIANT_GREENHOUSE),
        mean_molar_mass: Some(GIANT_MOLAR_MASS),
        pin_gravity: None,
        pin_atmosphere_temperature: None,
        pin_atmosphere_surface_density: None,
        pin_atmosphere_scale_height: None,
        pin_ocean_surface_pressure: None,
    };
    let (_, _, medium) = body_derive::resolve_fixed_medium(&inputs).unwrap();
    assert_eq!(jove.fluid_medium, medium, "base weld");
    assert_eq!(jove.rotation.sidereal_period, GIANT_ROTATION_S, "base weld");
    // Fixed-arm placed identity, giant-scaled: placed == intrinsic
    // bit-identically at the authored insolation's orbit.
    let sys = System {
        id: "t".to_string(),
        name: "T".to_string(),
        bodies: vec![
            SystemBody {
                frame: FrameId(0),
                asset_id: "earthlike".to_string(),
                placement: Placement::Root,
            },
            SystemBody {
                frame: FrameId(1),
                asset_id: "jove".to_string(),
                placement: Placement::Orbiting {
                    parent: FrameId(0),
                    orbit: Orbit {
                        mu: 1.327e20,
                        semi_major_axis: d,
                        eccentricity: 0.0,
                        arg_periapsis: 0.0,
                        mean_anomaly_at_epoch: 0.0,
                        epoch: 0.0,
                        sense: 1.0,
                    },
                },
            },
        ],
        primary: Some(StellarPrimary {
            star: "sol".to_string(),
            companions: Vec::new(),
        }),
    };
    let assets = vec![record_body(&catalog, "earthlike").clone(), jove.clone()];
    let compiled = placed::compile_system(&sys, &assets, &catalog, &StarCatalog::none()).unwrap();
    let view = compiled.view(FrameId(1)).unwrap();
    assert_eq!(view.flux.to_bits(), s.to_bits());
    assert_eq!(
        view.medium, jove.fluid_medium,
        "placed == intrinsic, bit-identical"
    );
}

/// Edge case — float round-trip on extreme magnitudes: every emitted
/// numeric literal re-parses to the same bits (`{:?}` is the shortest
/// exact spelling; the per-generation digest equality pins the full
/// pipeline, this pins the raw spelling at the extremes).
#[test]
fn float_spelling_round_trips_at_extreme_magnitudes() {
    let cases = [
        GM_SUN,                                  // μ★ ~1e20
        2.1 * GM_SUN,                            // heaviest archetype star
        placed::stellar_flux(1.0, 50.0 * AU_M),  // ~0.54 W/m² at 50 AU
        placed::stellar_flux(1e-4, 50.0 * AU_M), // dim-star outer flux
        0.3 * AU_M,
        f64::MIN_POSITIVE,
    ];
    for v in cases {
        let text = format!("{v:?}");
        let back: f64 = text.parse().unwrap();
        assert_eq!(back.to_bits(), v.to_bits(), "{text}");
    }
}

/// §G.3 — THE N4 fuzz property test: 32 pinned u64-spanning seeds × the
/// six catalog stars, plus star-seed variants (212 runs): composition
/// succeeds (zero errors by construction); **every** emitted record's
/// `only`-narrowed check report carries 0 warnings (I-D); the compile
/// yields a view per planet, each bit-identical to intrinsic (I-B);
/// every placement's periapsis exceeds the star-seat radius (formation
/// G4 surviving conversion). Also the §H coarse budget: the sweep is one
/// suite-scale assertion (measured time logged).
#[test]
fn n4_fuzz_generated_systems_check_clean_by_construction() {
    let started = std::time::Instant::now();
    let mut runs = 0usize;
    let mut cases: Vec<(&str, u64, Option<u64>)> = Vec::new();
    for star in ["sol", "m_dwarf", "k_dwarf", "g_dwarf", "f_star", "a_star"] {
        for seed in FUZZ_SEEDS {
            cases.push((star, seed, None));
        }
    }
    // Star-seed variants: every sampled archetype × two star seeds × two
    // system seeds (the fixed `sol` has no bands — refused, tested above).
    for star in ARCHETYPES {
        for star_seed in [7u64, 9001] {
            for seed in [42u64, 7] {
                cases.push((star, seed, Some(star_seed)));
            }
        }
    }
    assert!(cases.len() >= 200, "{} runs", cases.len());

    for (star, seed, star_seed) in cases {
        let gen = generate_system(
            &embedded(),
            star,
            seed,
            star_seed,
            None,
            &StarCatalog::none(),
        )
        .unwrap_or_else(|e| panic!("{star}@{seed} (star seed {star_seed:?}): {e}"));
        runs += 1;
        let catalog = compose_with(&gen.pack);

        // I-D: every emitted record checks clean under `only` narrowing.
        for id in &gen.emitted_record_ids {
            let output = check_report(&catalog, Some(id), None)
                .unwrap_or_else(|e| panic!("{star}@{seed} `{id}`: {e}"));
            assert_eq!(
                output.warnings, 0,
                "{star}@{seed} `{id}` warns:\n{}",
                output.text
            );
        }

        // I-B + G4: compile independently of the emitter's own pass.
        let assets: Vec<BodyAsset> = gen
            .system
            .bodies
            .iter()
            .map(|b| record_body(&catalog, &b.asset_id).clone())
            .collect();
        let compiled = placed::compile_system(&gen.system, &assets, &catalog, &StarCatalog::none())
            .unwrap_or_else(|e| panic!("{star}@{seed}: {e}"));
        assert_eq!(compiled.views.len(), gen.planet_count, "{star}@{seed}");
        let seat_radius = assets[0].radius;
        for (view, body) in compiled.views.iter().zip(&gen.system.bodies[1..]) {
            let intrinsic = &record_body(&catalog, &view.asset_id).fluid_medium;
            assert_eq!(&view.medium, intrinsic, "{star}@{seed}: view != intrinsic");
            match &body.placement {
                Placement::Orbiting { orbit, .. } => assert!(
                    orbit.periapsis_radius() > seat_radius,
                    "{star}@{seed}: periapsis {} inside the seat {seat_radius}",
                    orbit.periapsis_radius()
                ),
                other => panic!("{other:?}"),
            }
        }
    }
    // §H: one coarse, generous ceiling — no flaky micro-benchmark.
    let elapsed = started.elapsed();
    println!("N4 fuzz: {runs} runs in {elapsed:?}");
    assert!(
        elapsed < std::time::Duration::from_secs(120),
        "fuzz sweep breached the coarse budget: {elapsed:?}"
    );
}

/// §E round-trip — THE end-to-end keep-loop proof: generate from `sol`,
/// keep both artifacts (the system through the real library, the pack as
/// a file), reload them, re-compose and re-compile through
/// `placed::compile_system` — the compiled views digest-match the
/// generation-time set exactly.
#[test]
fn generate_keep_reload_compile_round_trip_digest_matches() {
    use std::sync::atomic::{AtomicU32, Ordering};
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("snd-emit-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);

    // sol @ 366: the full-mapping seed (giants/icy/stripped/locked/
    // migrated — re-pinned by WI 964, was 11).
    let gen = generate_system(&embedded(), "sol", 366, None, None, &StarCatalog::none()).unwrap();
    assert!(gen.planet_count > 0);

    // Keep: the system document through the real library; the pack as text.
    let sys_path = save_system(&dir.join("systems"), &gen.system).unwrap();
    let pack_path = dir.join("packs").join("kept.ron");
    std::fs::create_dir_all(pack_path.parent().unwrap()).unwrap();
    std::fs::write(&pack_path, &gen.pack).unwrap();

    // Reload both.
    let system = load_system(&sys_path).unwrap();
    assert_eq!(
        system, gen.system,
        "the document reloads bit-equal (float_roundtrip)"
    );
    let pack_text = std::fs::read_to_string(&pack_path).unwrap();
    assert_eq!(pack_text, gen.pack);

    // Re-compose + re-compile: the kept world, cold.
    let catalog = compose_with(&pack_text);
    let assets: Vec<BodyAsset> = system
        .bodies
        .iter()
        .map(|b| record_body(&catalog, &b.asset_id).clone())
        .collect();
    let compiled =
        placed::compile_system(&system, &assets, &catalog, &StarCatalog::none()).unwrap();
    assert_eq!(compiled.views.len(), gen.planet_count);
    let recompiled: Vec<u64> = compiled.views.iter().map(digest_placed_view).collect();
    assert_eq!(
        recompiled, gen.view_digests,
        "kept views must digest-match the generation-time views"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Identity scheme (§B.5): deterministic, encodes star + seeds, and can
/// never collide with `bodygen::parse_generated_id`'s `gen-<slug>-<hex>`
/// family (a distinct prefix + shape).
#[test]
fn emitted_ids_are_distinct_from_the_generated_body_family() {
    let gen = generate_system(&embedded(), "sol", 42, None, None, &StarCatalog::none()).unwrap();
    assert_eq!(gen.system.id, "gen-sys-sol-000000000000002a");
    for id in &gen.emitted_record_ids {
        assert!(crate::bodygen::parse_generated_id(id).is_none(), "{id}");
        assert!(content::embedded_catalog().get(id).is_none(), "{id}");
    }
    // --name overrides the display name only: records and pack text are
    // name-independent.
    let named = generate_system(
        &embedded(),
        "sol",
        42,
        None,
        Some("Home Sweet Home"),
        &StarCatalog::none(),
    )
    .unwrap();
    assert_eq!(named.system.name, "Home Sweet Home");
    assert_eq!(named.pack, gen.pack);
    assert_eq!(named.system.id, gen.system.id);
}

/// `system_emit.rs` contains NO libm-variant transcendental, so the
/// emitted output stays IEEE-primitive-only and cross-platform bit-stable.
/// The whole file is scanned, `#[cfg(test)]` items included; test-only code
/// that needs libm goes in this file, which the scan does not read.
#[test]
fn production_code_has_no_libm_transcendentals() {
    const FORBIDDEN: [&str; 20] = [
        ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
        ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(", ".log",
        ".cbrt(", ".hypot(",
    ];
    let src = include_str!("../system_emit.rs");
    for (lineno, line) in src.lines().enumerate() {
        let code = line.split("//").next().unwrap_or("");
        for tok in FORBIDDEN {
            assert!(
                !code.contains(tok),
                "libm-variant `{tok}` in production code at system_emit.rs:{} — \
                     emission must stay IEEE-primitive-only (WI 946)",
                lineno + 1
            );
        }
    }
}

// --- G.2: the emitted-output golden (the shared harness discipline). ---

/// The golden matrix: `sol` across the 8-seed harness set, the five
/// stellar archetypes at seed 42, plus one `--star-seed` variant —
/// 14 rows.
fn golden_matrix() -> Vec<(String, u64)> {
    let mut rows = Vec::new();
    for seed in SEEDS {
        let gen =
            generate_system(&embedded(), "sol", seed, None, None, &StarCatalog::none()).unwrap();
        rows.push((
            format!("emit:sol:{seed}"),
            emit_digest(&gen.pack, &gen.system_json),
        ));
    }
    for id in ARCHETYPES {
        let gen = generate_system(&embedded(), id, 42, None, None, &StarCatalog::none()).unwrap();
        rows.push((
            format!("emit:{id}:42"),
            emit_digest(&gen.pack, &gen.system_json),
        ));
    }
    let gen = generate_system(
        &embedded(),
        "g_dwarf",
        42,
        Some(7),
        None,
        &StarCatalog::none(),
    )
    .unwrap();
    rows.push((
        "emit:g_dwarf:s7:42".to_string(),
        emit_digest(&gen.pack, &gen.system_json),
    ));
    rows
}

fn render_golden(rows: &[(String, u64)]) -> String {
    let mut out = format!("output_version: {EMIT_OUTPUT_VERSION}\n");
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
            let digest = u64::from_str_radix(hex, 16).expect("golden file: malformed digest hex");
            (label.to_string(), digest)
        })
        .collect();
    (version, entries)
}

/// THE emitted-output harness: every row matches its committed digest,
/// generated at the current emit output version. A failure means emitted
/// output changed — if unintended, fix the drift; if deliberate, bump
/// [`EMIT_OUTPUT_VERSION`] and regenerate
/// (`regenerate_golden_emitted_system_digests`). A formation-version
/// bump implies regenerating this file too.
#[test]
fn golden_emitted_system_digests_match() {
    let (version, committed) = parse_golden(GOLDEN);
    assert_eq!(
        version, EMIT_OUTPUT_VERSION,
        "golden file generated at output_version {version}, but the build \
             is {EMIT_OUTPUT_VERSION} — regenerate the goldens"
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
            "emitted-output digest drifted for `{c_label}` — unintended \
                 emitter change, or bump EMIT_OUTPUT_VERSION deliberately"
        );
    }
}

/// Regeneration path (run explicitly:
/// `cargo test -p sounding_sim regenerate_golden_emitted_system_digests -- --ignored`).
/// **Refuses** to rewrite changed digests while the version is unchanged
/// (the shared refusal discipline). Bootstrap (empty committed file) is
/// allowed — WI 946's initial commit is the bootstrap.
#[test]
#[ignore = "regenerates the committed golden file; run explicitly"]
fn regenerate_golden_emitted_system_digests() {
    let fresh = golden_matrix();
    if !GOLDEN.trim().is_empty() {
        let (old_version, old_entries) = parse_golden(GOLDEN);
        let digests_changed = old_entries
            .iter()
            .zip(&fresh)
            .any(|((ol, od), (fl, fd))| ol != fl || od != fd)
            || old_entries.len() != fresh.len();
        if digests_changed && old_version == EMIT_OUTPUT_VERSION {
            let first = old_entries
                .iter()
                .zip(&fresh)
                .find(|((ol, od), (fl, fd))| ol != fl || od != fd)
                .map(|((ol, _), _)| ol.clone())
                .unwrap_or_else(|| "matrix size".to_string());
            panic!(
                "refusing to regenerate: digests changed (first: `{first}`) but \
                     EMIT_OUTPUT_VERSION is still {EMIT_OUTPUT_VERSION} — a deliberate \
                     output change requires a deliberate version bump first"
            );
        }
    }
    let path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/emitted_system_digests.txt");
    std::fs::write(&path, render_golden(&fresh)).expect("write golden file");
    println!("wrote {} entries to {}", fresh.len(), path.display());
}
