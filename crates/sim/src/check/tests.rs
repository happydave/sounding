use super::*;
use crate::body_asset::BodyAsset;
use crate::body_digest::digest_hex;
use crate::content;
use crate::world_save::body_records;
use std::collections::BTreeSet;

fn pack(records: &str) -> String {
    format!(
            "#![enable(implicit_some)]\n(format: 2, id: \"test\", version: \"1\", records: [{records}])"
        )
}

fn report(pack_text: &str) -> CheckOutput {
    let catalog = Catalog::merge(&[pack_text], &[]).unwrap();
    check_report(&catalog, None, None).unwrap()
}

// --- WI 948: the report tables are welded to the vocabulary ---

/// The report text of one `== {header}…` section (up to the next one).
fn section<'a>(text: &'a str, header: &str) -> &'a str {
    let start = text
        .find(header)
        .unwrap_or_else(|| panic!("no section {header:?} in:\n{text}"));
    let rest = &text[start + header.len()..];
    let end = rest.find("\n== ").unwrap_or(rest.len());
    &rest[..end]
}

#[test]
fn fixed_body_report_lists_every_derived_name() {
    let out = check_report(content::embedded_catalog(), None, None).unwrap();
    let medium = section(&out.text, "== earthlike —");
    for name in content::BODY_FIXED_DERIVED {
        assert!(
            medium.contains(&format!("    {name} = ")),
            "fixed report's medium table lacks `{name}`:\n{medium}"
        );
    }
}

#[test]
fn star_report_lists_every_vocabulary_name() {
    let out = check_report(content::embedded_catalog(), None, None).unwrap();
    let sol = section(&out.text, "== sol — star (fixed)");
    for name in content::STAR_INDEPENDENTS
        .iter()
        .chain(content::STAR_DERIVED.iter())
    {
        assert!(
            sol.contains(&format!("    {name} = ")),
            "star report lacks `{name}`:\n{sol}"
        );
    }
}

// --- WI 946: the system section (`check --system`) ---

/// A generated system + the catalog it composes under (sol @ 366 — the
/// full-mapping seed: giants, icy, stripped, locked, migrated;
/// re-pinned by WI 964, was sol @ 11).
fn generated_fixture() -> (crate::system_emit::GeneratedSystem, Catalog) {
    let gen = crate::system_emit::generate_system(
        &[content::embedded_pack_source()],
        "sol",
        366,
        None,
        None,
        &StarCatalog::none(),
    )
    .unwrap();
    let catalog =
        Catalog::compose(&[content::embedded_pack_source(), &gen.pack], &[], &[]).unwrap();
    (gen, catalog)
}

/// §F: a freshly generated system checks with the section rendered and 0
/// system warnings (C3 rule-1 bit-identity — placed == intrinsic).
#[test]
fn generated_system_checks_clean_with_the_section_rendered() {
    let (gen, catalog) = generated_fixture();
    let output = system_report(&catalog, &gen.system, &StarCatalog::none()).unwrap();
    assert_eq!(output.warnings, 0, "{}", output.text);
    assert!(output
        .text
        .contains(&format!("== system `{}`", gen.system.id)));
    assert!(output.text.contains("primary: sol (L 1 Lsun)"));
    assert!(
        output.text.contains("(root — the primary's seat, no view)"),
        "{}",
        output.text
    );
    assert!(output.text.contains("flux "), "{}", output.text);
    assert!(output.text.contains(" AU) · e "), "{}", output.text);
    // Seed 366 carries flagged planets — the inert tags render.
    assert!(output.text.contains("tags "), "{}", output.text);
    assert!(
        output.text.contains("0 system warning(s)"),
        "{}",
        output.text
    );
}

/// §F: a hand-doubled semi-major axis diverges placed from intrinsic —
/// exactly one warning (the post-hand-move surface C3 anticipates).
#[test]
fn hand_moved_orbit_warns_exactly_once() {
    let (gen, catalog) = generated_fixture();
    let mut system = gen.system.clone();
    for body in &mut system.bodies {
        if let crate::system::Placement::Orbiting { orbit, .. } = &mut body.placement {
            orbit.semi_major_axis *= 2.0;
            break;
        }
    }
    let output = system_report(&catalog, &system, &StarCatalog::none()).unwrap();
    assert_eq!(output.warnings, 1, "{}", output.text);
    assert!(
        output.text.contains("deviates from intrinsic"),
        "{}",
        output.text
    );
}

/// §F: typed refusals — a missing body record and a bad star reference
/// (the placed error tier, surfaced).
#[test]
fn system_check_refusals_are_typed() {
    let (gen, catalog) = generated_fixture();
    let mut missing = gen.system.clone();
    missing.bodies[0].asset_id = "nope".to_string();
    assert!(matches!(
        system_report(&catalog, &missing, &StarCatalog::none()),
        Err(SystemCheckError::UnknownAsset(id)) if id == "nope"
    ));
    let mut bad_star = gen.system.clone();
    bad_star.primary.as_mut().unwrap().star = "nope".to_string();
    assert!(matches!(
        system_report(&catalog, &bad_star, &StarCatalog::none()),
        Err(SystemCheckError::Placed(
            crate::placed::PlacedError::UnknownStar { .. }
        ))
    ));
}

/// §F: a star-less system still renders (no views, no flux lines).
#[test]
fn star_less_system_renders_without_views() {
    let (gen, catalog) = generated_fixture();
    let mut system = gen.system.clone();
    system.primary = None;
    let output = system_report(&catalog, &system, &StarCatalog::none()).unwrap();
    assert_eq!(output.warnings, 0);
    assert!(output.text.contains("star-less"), "{}", output.text);
    assert!(!output.text.contains("flux "), "{}", output.text);
}

/// A valid fixed recipe with `extra` fields spliced in.
fn fixed_recipe(extra: &str) -> String {
    format!(
        r#"BodyRecipe(( id: "d1", name: "D1",
                mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                atmosphere_surface_pressure: 100000.0,
                nominal_insolation: 1361.0, bond_albedo: 0.3, greenhouse_delta_t: 33.0,
                mean_molar_mass: 0.029,
                ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                ocean_temperature: 285.0, surface_seed: 7, {extra} )),"#
    )
}

#[test]
fn canonical_report_is_deterministic_and_flags_the_isa_anchors() {
    // The shipped catalog's two fixed records pin the ISA density anchor
    // (1.225), which deviates from the ideal-gas relation at the pinned
    // 288.15 K — the deviation report exists to SHOW exactly that, so the
    // canonical render carries those two warnings and no others.
    let catalog = content::embedded_catalog();
    let a = check_report(catalog, None, None).unwrap();
    let b = check_report(catalog, None, None).unwrap();
    assert_eq!(a.text, b.text, "same inputs => byte-identical report");
    assert_eq!(a.warnings, 2, "the two ISA density anchors:\n{}", a.text);
    assert_eq!(
        a.text.matches("pinned atmosphere_surface_density").count(),
        2,
        "{}",
        a.text
    );
    // The pins are annotated with their source, and the shaped records
    // list their drawn independents with stream tags.
    assert!(a.text.contains("(pinned ← pack `"), "{}", a.text);
    assert!(
        a.text.contains("[stream rocky/sidereal_period]"),
        "{}",
        a.text
    );
}

#[test]
fn deviating_gravity_pin_warns_with_both_values() {
    // mu/R² = 11.11...; the pin says 5.0 — the report names both.
    let out = report(&pack(&fixed_recipe("gravity: 5.0,")));
    assert!(
        out.text
            .contains("pinned gravity = 5 deviates from its relation"),
        "{}",
        out.text
    );
}

#[test]
fn temperature_pin_deviation_and_shadowed_inputs_warn() {
    // A pinned temperature beside authored thermal inputs: the relation
    // disagrees (deviation) AND the inputs are dead (shadowed).
    let out = report(&pack(&fixed_recipe("atmosphere_temperature: 500.0,")));
    assert!(
        out.text
            .contains("pinned atmosphere_temperature = 500 deviates"),
        "{}",
        out.text
    );
    for name in ["nominal_insolation", "bond_albedo", "greenhouse_delta_t"] {
        assert!(
            out.text.contains(&format!("authored {name} is dead")),
            "{name}:\n{}",
            out.text
        );
    }
    // Molar mass stays alive (scale height + density still derive).
    assert!(
        !out.text.contains("mean_molar_mass is dead"),
        "{}",
        out.text
    );
}

#[test]
fn molar_mass_is_dead_when_both_gas_relations_are_pinned() {
    let out = report(&pack(&fixed_recipe(
        "atmosphere_surface_density: 1.2, atmosphere_scale_height: 8000.0,",
    )));
    assert!(
        out.text.contains(
            "authored mean_molar_mass is dead — density and scale height are both pinned"
        ),
        "{}",
        out.text
    );
}

#[test]
fn gated_ocean_intent_warns_on_both_arms() {
    // Fixed: a frozen pin (200 K) zeroes the authored ocean.
    let out = report(&pack(&fixed_recipe("atmosphere_temperature: 200.0,")));
    assert!(
        out.text
            .contains("ocean intent gated off (authored density 1000"),
        "{}",
        out.text
    );
    // Shaped: an OceanWorld whose bands are entirely below the freeze
    // point gates off at every seed.
    let cold = r#"BodyRecipe(( id: "cold", name: "Cold", shape: ocean_world,
            radius_min: 3.0e6, radius_max: 9.0e6,
            gravity_min: 5.0, gravity_max: 12.0,
            rotation_period_min: 20000.0, rotation_period_max: 200000.0,
            atmosphere_surface_pressure_min: 80000.0, atmosphere_surface_pressure_max: 180000.0,
            nominal_insolation_min: 200.0, nominal_insolation_max: 300.0,
            bond_albedo_min: 0.1, bond_albedo_max: 0.2,
            greenhouse_delta_t_min: 0.0, greenhouse_delta_t_max: 1.0,
            mean_molar_mass_min: 0.018, mean_molar_mass_max: 0.03,
            ocean_surface_density_min: 950.0, ocean_surface_density_max: 1100.0,
            ocean_temperature_min: 275.0, ocean_temperature_max: 300.0,
            surface_seed: 3 )),"#;
    let out = report(&pack(cold));
    assert!(
        out.text.contains("cold: ocean gated off at this seed"),
        "{}",
        out.text
    );
}

#[test]
fn shaped_report_shows_tags_suppress_marks_and_layers() {
    let layers =
        r#"SurfaceLayer(( id: "big-craters", layer_type: "crater", density: 1.5, depth: 2.0 )),"#;
    let shaped = r#"BodyRecipe(( id: "r1", name: "R1", shape: rocky_planet,
            radius_min: 2.5e6, radius_max: 8.0e6,
            gravity_min: 3.0, gravity_max: 12.0,
            rotation_period_min: 20000.0, rotation_period_max: 200000.0,
            atmosphere_surface_pressure_min: 50000.0, atmosphere_surface_pressure_max: 150000.0,
            nominal_insolation_min: 800.0, nominal_insolation_max: 2000.0,
            bond_albedo_min: 0.1, bond_albedo_max: 0.4,
            greenhouse_delta_t_min: 5.0, greenhouse_delta_t_max: 40.0,
            mean_molar_mass_min: 0.02, mean_molar_mass_max: 0.045,
            suppress: ["bond_albedo"], bond_albedo: 0.21,
            surface_stack: ["big-craters"],
            surface_seed: 42 )),"#;
    let out = report(&pack(&format!("{layers}{shaped}")));
    // Report 4: drawn fields carry stream tags; the suppressed field is
    // an explicit value with no stream.
    assert!(
        out.text
            .contains("bond_albedo = 0.21  (suppressed — explicit)"),
        "{}",
        out.text
    );
    assert!(out.text.contains("[stream rocky/radius]"), "{}", out.text);
    assert!(
        out.text.contains("[stream rocky/sidereal_period]"),
        "{}",
        out.text
    );
    // Report 8: the marks and their provenance.
    assert!(
        out.text.contains("suppress: [bond_albedo] ← pack `test`"),
        "{}",
        out.text
    );
    // Report 5: the stack with its source.
    assert!(
        out.text
            .contains("layers: big-craters (Crater, enabled)  [stack ← pack `test`]"),
        "{}",
        out.text
    );
    assert_eq!(out.warnings, 0, "{}", out.text);
}

#[test]
fn save_report_classifies_all_four_tiers() {
    let catalog = content::embedded_catalog();
    let earthlike = match &catalog.get("earthlike").unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        _ => unreachable!(),
    };
    let ice_age = match &catalog.get("earthlike-ice-age").unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        _ => unreachable!(),
    };
    let assets: Vec<BodyAsset> = vec![earthlike, ice_age];
    let snapshot_ids: BTreeSet<String> = ["earthlike".to_string()].into();
    let mut records = body_records(&assets, &snapshot_ids);
    // Tamper tier by tier: the ice-age digest goes stale; add a
    // version-moved record and a foreign id.
    for record in &mut records {
        if let SavedBodyRecord::Digest { id, digest, .. } = record {
            if id == "earthlike-ice-age" {
                *digest = "0000000000000000".into();
            }
        }
    }
    records.push(SavedBodyRecord::Digest {
        id: "earthlike".into(), // duplicate id is a LOAD error; use moon
        output_version: BODY_OUTPUT_VERSION - 1,
        digest: "1111111111111111".into(),
    });
    // Rename the duplicate to a distinct catalog record for the
    // version-moved tier, and add a generated id for the foreign tier.
    if let Some(SavedBodyRecord::Digest { id, .. }) = records.last_mut() {
        *id = "moon".into();
    }
    records.push(SavedBodyRecord::Digest {
        id: "gen-rocky-000000000000002a".into(),
        output_version: BODY_OUTPUT_VERSION,
        digest: "2222222222222222".into(),
    });
    let identity = ContentIdentity {
        scenario_id: "fixture".into(),
        scenario_version: None,
        packs: vec![PackIdentity {
            id: catalog.packs[0].0.clone(),
            version: "stale-version".into(),
        }],
        settings: BTreeMap::new(),
    };
    let save = SaveCheck {
        identity: &identity,
        bodies: &records,
    };
    let out = check_report(catalog, None, Some(&save)).unwrap();
    assert!(
        out.text
            .contains("body `earthlike`: snapshot (wins verbatim)"),
        "{}",
        out.text
    );
    assert!(
        out.text.contains("WARN body `earthlike-ice-age`: STALE"),
        "{}",
        out.text
    );
    assert!(
        out.text
            .contains("WARN body `moon`: would reroll — saved at output version"),
        "{}",
        out.text
    );
    assert!(
        out.text
            .contains("body `gen-rocky-000000000000002a`: not in the composed catalog"),
        "{}",
        out.text
    );
    assert!(out.text.contains("WARN identity drift:"), "{}", out.text);
    // Integrity tier: corrupt the snapshot's own digest.
    let mut corrupt = body_records(&assets, &snapshot_ids);
    if let Some(SavedBodyRecord::Snapshot { digest, .. }) = corrupt
        .iter_mut()
        .find(|r| matches!(r, SavedBodyRecord::Snapshot { .. }))
    {
        *digest = "dead000000000000".into();
    }
    let save = SaveCheck {
        identity: &identity,
        bodies: &corrupt,
    };
    let out = check_report(catalog, None, Some(&save)).unwrap();
    assert!(
        out.text
            .contains("WARN body `earthlike`: snapshot integrity FAILURE"),
        "{}",
        out.text
    );
}

#[test]
fn only_id_narrows_and_unknown_id_is_loud() {
    let catalog = content::embedded_catalog();
    let out = check_report(catalog, Some("moon"), None).unwrap();
    assert!(out.text.contains("== moon —"), "{}", out.text);
    assert!(!out.text.contains("== earthlike —"), "{}", out.text);
    assert_eq!(
        check_report(catalog, Some("nope"), None).unwrap_err(),
        CheckError::UnknownRecipe("nope".into())
    );
}

#[test]
fn quiet_fixed_recipe_renders_without_warnings() {
    // No pins beyond requirements, warm ocean, all inputs consumed.
    let out = report(&pack(&fixed_recipe("")));
    assert_eq!(out.warnings, 0, "{}", out.text);
    assert!(out.text.contains("== d1 — fixed"), "{}", out.text);
    assert!(out.text.contains("authored inputs:"), "{}", out.text);
    assert!(out.text.contains("layers: (none)"), "{}", out.text);
}

// --- WI 943: star sections ---

#[test]
fn canonical_star_sections_render_deterministically_and_stay_quiet() {
    // The embedded catalog now carries 6 stars (5 archetypes + sol);
    // determinism is re-pinned over the extended render, the canonical
    // stellar family adds NO warnings (main-sequence-safe bands), and the
    // sampled sections carry the star/<field> stream tags.
    let catalog = content::embedded_catalog();
    let a = check_report(catalog, None, None).unwrap();
    let b = check_report(catalog, None, None).unwrap();
    assert_eq!(a.text, b.text, "same inputs => byte-identical report");
    assert_eq!(a.warnings, 2, "still only the two ISA anchors:\n{}", a.text);
    assert!(a.text.contains("6 stars"), "{}", a.text);
    assert!(a.text.contains("== sol — star (fixed)"), "{}", a.text);
    assert!(a.text.contains("== g_dwarf — star (sampled)"), "{}", a.text);
    assert!(a.text.contains("[stream star/mass]"), "{}", a.text);
    assert!(a.text.contains("[stream star/metallicity]"), "{}", a.text);
    assert!(
        a.text.contains("effective_temperature = 5772 K"),
        "{}",
        a.text
    );
    assert!(
        a.text.contains("stage: main-sequence (age/lifetime 0.460)"),
        "{}",
        a.text
    );
}

#[test]
fn pinned_stellar_luminosity_warns_with_the_deviation_and_annotates() {
    let out = report(&pack(
        r#"Star(( id: "s1", name: "S", mass: 1.0, age: 1.0, metallicity: 0.0,
                luminosity: 2.0 )),"#,
    ));
    // The pin is annotated with its winning source…
    assert!(
        out.text
            .contains("luminosity = 2 Lsun  (pinned ← pack `test`)"),
        "{}",
        out.text
    );
    // …and the deviation against the relation (mass 1 ⇒ L 1) warns.
    assert!(
        out.text
            .contains("pinned luminosity = 2 deviates from its relation (1)"),
        "{}",
        out.text
    );
    // Downstream re-derives from the pin, so nothing else deviates.
    assert_eq!(out.warnings, 1, "{}", out.text);
}

#[test]
fn aged_star_warns_post_main_sequence() {
    // Mass 2.0 ⇒ L 16, lifetime 1.25 Gyr; age 2.0 is past it.
    let out = report(&pack(
        r#"Star(( id: "old", name: "Old", mass: 2.0, age: 2.0, metallicity: 0.0 )),"#,
    ));
    assert!(
        out.text.contains("stage: post-main-sequence"),
        "{}",
        out.text
    );
    assert!(
        out.text
            .contains("old: post-main-sequence (age 2 Gyr at/above lifetime 1.25 Gyr)"),
        "{}",
        out.text
    );
    assert_eq!(out.warnings, 1, "{}", out.text);
}

#[test]
fn stellar_plausibility_envelopes_warn_and_the_count_contract_holds() {
    // Legal-but-implausible on every axis: mass past hydrogen burning's
    // calibrated range, age older than the universe (and past the
    // lifetime), metallicity absurd. All WARN lines, never errors.
    let out = report(&pack(
        r#"Star(( id: "wild", name: "W", mass: 25.0, age: 15.0, metallicity: -5.0 )),"#,
    ));
    assert!(
        out.text.contains("mass 25 Msun outside [0.08, 20]"),
        "{}",
        out.text
    );
    assert!(out.text.contains("age 15 Gyr exceeds 14"), "{}", out.text);
    assert!(
        out.text.contains("metallicity -5 dex outside [-4, +1]"),
        "{}",
        out.text
    );
    assert!(
        out.text.contains("wild: post-main-sequence"),
        "{}",
        out.text
    );
    // The warnings count is exactly the WARN lines (the exit contract's
    // engine half — the CLI exits 0 on warnings).
    assert_eq!(
        out.warnings,
        out.text.matches("  WARN ").count(),
        "{}",
        out.text
    );
}

#[test]
fn check_narrows_to_a_star_id_and_the_unknown_id_error_generalizes() {
    let catalog = content::embedded_catalog();
    let out = check_report(catalog, Some("sol"), None).unwrap();
    assert!(out.text.contains("== sol — star (fixed)"), "{}", out.text);
    assert!(!out.text.contains("== earthlike —"), "{}", out.text);
    assert!(!out.text.contains("== g_dwarf —"), "{}", out.text);
    let err = check_report(catalog, Some("nope"), None).unwrap_err();
    assert_eq!(err, CheckError::UnknownRecipe("nope".into()));
    // The message must not claim "body recipe" alone — star ids are legal.
    assert_eq!(
        err.to_string(),
        "no body recipe or star `nope` in the composed catalog"
    );
}

#[test]
fn snapshot_digest_verifies_via_digest_hex() {
    // The save fixture above relies on body_records stamping digest_hex —
    // pin that relationship so the fixture cannot silently weaken.
    let catalog = content::embedded_catalog();
    let earthlike = match &catalog.get("earthlike").unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        _ => unreachable!(),
    };
    let records = body_records(std::slice::from_ref(&earthlike), &BTreeSet::new());
    match &records[0] {
        SavedBodyRecord::Digest { digest, .. } => {
            assert_eq!(digest, &digest_hex(&earthlike));
        }
        other => panic!("expected digest tier, got {other:?}"),
    }
}
