use super::*;
use crate::body_digest::digest_hex;
use crate::bodygen::Archetype;
use crate::bodygen::{generate, suppressible_fields};
use crate::content;

fn embedded() -> Vec<&'static str> {
    vec![content::embedded_pack_source()]
}

fn resolved_digest(texts: &[&str], id: &str) -> String {
    let catalog = Catalog::compose(texts, &[], &[]).unwrap();
    match &catalog.get(id).unwrap().record {
        Record::BodyRecipe(r) => digest_hex(&r.body),
        other => panic!("expected body recipe, got {other:?}"),
    }
}

#[test]
fn generated_id_export_reproduces_generate_verbatim() {
    // The keep-loop contract: both spellings, all archetypes.
    for arch in Archetype::ALL {
        for seed in [0u64, 1, 42, 7777] {
            let (gen_id, _) = bodygen::generated_identity(seed, arch);
            for freeze in [false, true] {
                let export = export_body(&embedded(), &gen_id, None, freeze, None).unwrap();
                assert_eq!(export.record_id, gen_id);
                assert_eq!(
                    export.digest,
                    digest_hex(&generate(seed, arch)),
                    "{arch:?}@{seed} freeze={freeze}"
                );
                // Literal content assertions (plan review: the
                // cross-spelling check alone cannot catch a coherent
                // wrong seed — the emitted text pins it).
                assert!(
                    export
                        .pack
                        .contains(&format!("parent: \"{}\"", arch.slug())),
                    "{}",
                    export.pack
                );
                assert!(
                    export.pack.contains(&format!("surface_seed: {seed},")),
                    "{}",
                    export.pack
                );
                // Never a flat dump: no derived medium field is authored.
                for derived in ["atmosphere_scale_height", "atmosphere_surface_density"] {
                    assert!(
                        !export.pack.contains(&format!("{derived}:")),
                        "{}",
                        export.pack
                    );
                }
            }
        }
    }
}

#[test]
fn freeze_spelling_suppresses_exactly_the_drawn_set() {
    let (gen_id, _) = bodygen::generated_identity(3, Archetype::Moon);
    let export = export_body(&embedded(), &gen_id, None, true, None).unwrap();
    // The Moon's five drawn fields, no more (per-archetype, not union).
    for field in suppressible_fields(Archetype::Moon) {
        assert!(
            export.pack.contains(&format!("\"{field}\"")),
            "{field} missing from suppress list:\n{}",
            export.pack
        );
    }
    assert!(
        !export.pack.contains("mean_molar_mass"),
        "a Moon draws no atmosphere trio:\n{}",
        export.pack
    );
    // The emitted pack is standalone-composable and resolves to the
    // verified digest.
    let texts = [content::embedded_pack_source(), export.pack.as_str()];
    assert_eq!(resolved_digest(&texts, &export.record_id), export.digest);
}

#[test]
fn shaped_catalog_export_verifies_cross_spelling() {
    // The catalog record's own seed by default; an explicit seed too.
    for seed in [None, Some(9u64)] {
        let by_seed = export_body(&embedded(), "rocky", seed, false, None).unwrap();
        let frozen = export_body(&embedded(), "rocky", seed, true, None).unwrap();
        assert_eq!(by_seed.digest, frozen.digest, "spellings converge");
        assert_eq!(by_seed.record_id, frozen.record_id);
        assert!(by_seed.pack.contains("parent: \"rocky\""));
    }
}

#[test]
fn band_tuning_moves_the_seed_export_but_not_the_frozen_one() {
    let (gen_id, _) = bodygen::generated_identity(11, Archetype::RockyPlanet);
    let by_seed = export_body(&embedded(), &gen_id, None, false, None).unwrap();
    let frozen = export_body(&embedded(), &gen_id, None, true, None).unwrap();
    assert_eq!(by_seed.digest, frozen.digest);
    // Tune the parent's gravity band and re-resolve both emitted packs.
    let tune = r#"(format: 2, id: "tune", phase: Scenario,
            overrides: [( target: Id("rocky"), field: "gravity_max", op: Multiply(1.5) )])"#;
    let digest_under = |pack: &str| {
        let texts = [content::embedded_pack_source(), pack];
        let catalog = Catalog::compose(&texts, &[], &[tune]).unwrap();
        match &catalog.get(&by_seed.record_id).unwrap().record {
            Record::BodyRecipe(r) => digest_hex(&r.body),
            other => panic!("{other:?}"),
        }
    };
    assert_ne!(
        digest_under(&by_seed.pack),
        by_seed.digest,
        "the seed spelling tracks the family: band tuning re-samples"
    );
    assert_eq!(
        digest_under(&frozen.pack),
        frozen.digest,
        "the frozen spelling pins the draws: band tuning changes nothing"
    );
}

#[test]
fn inherited_pins_and_stacks_ride_both_spellings() {
    // A tuned parent from a "--pack file": its own suppression AND an
    // authored layer stack (the plan-review B1 case).
    let tuned_parent = r#"#![enable(implicit_some)]
(format: 2, id: "mods", version: "1", records: [
    SurfaceLayer(( id: "big-craters", layer_type: "crater", density: 1.5, depth: 2.0 )),
    BodyRecipe(( id: "tuned", name: "Tuned", parent: "rocky",
        suppress: ["bond_albedo"], bond_albedo: 0.2,
        surface_stack: ["big-craters"],
        surface_seed: 5 )),
])"#;
    let texts = vec![content::embedded_pack_source(), tuned_parent];
    let by_seed = export_body(&texts, "tuned", Some(13), false, None).unwrap();
    let frozen = export_body(&texts, "tuned", Some(13), true, None).unwrap();
    assert_eq!(by_seed.digest, frozen.digest, "B1: stacks + pins covered");
    // The inherited pin freezes at the parent's explicit value...
    assert!(frozen.pack.contains("bond_albedo: 0.2,"), "{}", frozen.pack);
    // ...and neither spelling re-authors the stack (inheritance carries it).
    for pack in [&by_seed.pack, &frozen.pack] {
        assert!(!pack.contains("surface_stack"), "{pack}");
    }
    // The resolved export carries the inherited layer (digest-covered).
    let all = [
        content::embedded_pack_source(),
        tuned_parent,
        by_seed.pack.as_str(),
    ];
    let catalog = Catalog::compose(&all, &[], &[]).unwrap();
    match &catalog.get(&by_seed.record_id).unwrap().record {
        Record::BodyRecipe(r) => {
            assert_eq!(r.body.surface.layers.len(), 1);
            assert_eq!(r.body.surface.layers[0].id, "big-craters");
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn refusals_are_loud_and_typed() {
    // Unknown id (not gen-formed either).
    assert!(matches!(
        export_body(&embedded(), "nope", None, false, None),
        Err(ExportError::UnknownRecipe(id)) if id == "nope"
    ));
    // Fixed record: already authored content.
    assert!(matches!(
        export_body(&embedded(), "earthlike", None, false, None),
        Err(ExportError::NotShaped(id)) if id == "earthlike"
    ));
    // Seed ceiling: a generated id encoding a seed above 2^53.
    let (big, _) = bodygen::generated_identity(MAX_AUTHORED_SEED + 1, Archetype::Moon);
    assert!(matches!(
        export_body(&embedded(), &big, None, false, None),
        Err(ExportError::SeedCeiling { seed, .. }) if seed == MAX_AUTHORED_SEED + 1
    ));
    // Exactly 2^53 is allowed (inclusive bound).
    let (edge, _) = bodygen::generated_identity(MAX_AUTHORED_SEED, Archetype::Moon);
    export_body(&embedded(), &edge, None, false, None).unwrap();
    // --id collision with a composed record: the verification
    // composition's typed DuplicateId, surfaced.
    assert!(matches!(
        export_body(&embedded(), "rocky", Some(1), false, Some("earthlike")),
        Err(ExportError::Content(_))
    ));
    // The generate() anchor is self-guarding: replace the canonical pack
    // with retuned bands (same ids) and the gen-id export must refuse —
    // the emitted recipe cannot reproduce the real generate() output.
    let retuned = content::embedded_pack_source().replace("gravity_min: 3.0", "gravity_min: 4.0");
    assert_ne!(
        retuned,
        content::embedded_pack_source(),
        "fixture edits a band"
    );
    let (gen_id, _) = bodygen::generated_identity(11, Archetype::RockyPlanet);
    match export_body(&[&retuned], &gen_id, None, false, None) {
        Err(ExportError::RoundTrip { comparison, .. }) => {
            assert!(comparison.contains("generate()"), "{comparison}");
        }
        other => panic!("expected RoundTrip refusal, got {other:?}"),
    }
}

#[test]
fn export_is_deterministic_and_parse_generated_id_round_trips() {
    let (gen_id, _) = bodygen::generated_identity(42, Archetype::OceanWorld);
    let a = export_body(&embedded(), &gen_id, None, true, None).unwrap();
    let b = export_body(&embedded(), &gen_id, None, true, None).unwrap();
    assert_eq!(a.pack, b.pack, "same inputs => byte-identical document");
    // The id parser is the exact inverse of the synthesizer.
    for arch in Archetype::ALL {
        for seed in [0u64, 42, u64::MAX] {
            let (id, _) = bodygen::generated_identity(seed, arch);
            assert_eq!(bodygen::parse_generated_id(&id), Some((arch, seed)));
        }
    }
    assert_eq!(bodygen::parse_generated_id("gen-rocky-XYZ"), None);
    assert_eq!(bodygen::parse_generated_id("rocky"), None);
    assert_eq!(
        bodygen::parse_generated_id("gen-nope-0000000000000000"),
        None
    );
    // Strictly 16 *lowercase* hex: uppercase, wrong length, and a dashed
    // pseudo-slug (rsplit takes the LAST dash, so "rocky-extra" is no
    // archetype) are all rejected.
    assert_eq!(
        bodygen::parse_generated_id("gen-rocky-000000000000002A"),
        None
    );
    assert_eq!(
        bodygen::parse_generated_id("gen-rocky-000000000000002"),
        None
    );
    assert_eq!(
        bodygen::parse_generated_id("gen-rocky-00000000000000002a"),
        None
    );
    assert_eq!(
        bodygen::parse_generated_id("gen-rocky-extra-000000000000002a"),
        None
    );
}

#[test]
fn seed_ceiling_welds_to_the_validation_bound() {
    // The u64 ceiling here and the f64 validation bound in `content` are
    // the same number (2^53) — a drift in either direction breaks this.
    assert_eq!(MAX_AUTHORED_SEED as f64, content::MAX_AUTHORED_SEED);
    assert_eq!(content::MAX_AUTHORED_SEED as u64, MAX_AUTHORED_SEED);
}
