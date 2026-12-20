use super::catalog::*;
use super::*;
use crate::biome::OCEAN_FREEZE_THRESHOLD_K;
use crate::body_asset::{BodyAsset, Rotation};
use crate::body_derive;
use crate::bodygen::{self, Archetype};
use crate::fluid::FluidMedium;

/// A minimal valid pack around the given records list (RON snippet).
fn pack(records: &str) -> String {
    format!(
            "#![enable(implicit_some)]\n(format: 2, id: \"test\", version: \"1\", records: [{records}])"
        )
}

/// A minimal pack with an explicit id (multi-pack tests).
fn pack_named(id: &str, extra: &str, records: &str) -> String {
    format!(
            "#![enable(implicit_some)]\n(format: 2, id: \"{id}\", version: \"1\", {extra} records: [{records}])"
        )
}

/// A minimal override set.
fn override_set(id: &str, phase: &str, extra: &str, overrides: &str) -> String {
    format!("(format: 2, id: \"{id}\", phase: {phase}, {extra} overrides: [{overrides}])")
}

fn engine_base() -> &'static str {
    r#"Device(( id: "engine_base", abstract: true, class: Engine, exhaust_velocity: 3200.0 )),"#
}

fn engine_variant() -> &'static str {
    r#"Device(( id: "v", parent: "engine_base", density: 3000.0, max_mass_flow: 1.0 )),"#
}

fn engine_ev(cat: &Catalog, id: &str) -> f64 {
    match &cat.get(id).unwrap().record {
        Record::Device(d) => match d.spec {
            DeviceSpec::Engine {
                exhaust_velocity, ..
            } => exhaust_velocity,
            _ => unreachable!(),
        },
        _ => unreachable!(),
    }
}

// ------------------------------------------------------------------
// WI 547 — single-pack loading, inheritance, validation.
// ------------------------------------------------------------------

#[test]
fn shipped_core_pack_loads_and_resolves() {
    let path =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content/packs/core.ron");
    let cat = Catalog::load(&path).expect("shipped core pack loads");
    assert_eq!(cat.pack_id, "core");
    // The concrete engine inherits exhaust velocity from the abstract base
    // and carries its own mass flow + density.
    let entry = cat.get("lf_engine_small").expect("engine present");
    assert_eq!(entry.provenance.pack_id, "core");
    match &entry.record {
        Record::Device(d) => {
            assert_eq!(d.density, 3000.0);
            assert_eq!(
                d.spec,
                DeviceSpec::Engine {
                    exhaust_velocity: 3200.0,
                    max_mass_flow: 1.5
                }
            );
        }
        other => panic!("expected device, got {other:?}"),
    }
    // The abstract base is not content.
    assert!(cat.get("engine_base").is_none());
    // Material and resource records resolve.
    match &cat.get("aluminium").expect("material present").record {
        Record::Material(m) => {
            assert_eq!(m.material.density, 2700.0);
            assert_eq!(m.material.thermal.max_temp, 900.0);
        }
        other => panic!("expected material, got {other:?}"),
    }
    match &cat.get("liquid_fuel").expect("resource present").record {
        Record::Resource(r) => {
            assert_eq!(r.density, Some(800.0));
            assert!(r.tradable);
        }
        other => panic!("expected resource, got {other:?}"),
    }
}

#[test]
fn inheritance_chain_resolves_and_overrides() {
    let src = pack(&format!(
        r#"{base}
            Device(( id: "mid", parent: "engine_base", abstract: true, density: 2500.0 )),
            Device(( id: "leaf", parent: "mid", density: 3100.0, max_mass_flow: 2.0 )),"#,
        base = engine_base()
    ));
    let cat = Catalog::from_ron_str(&src).unwrap();
    match &cat.get("leaf").unwrap().record {
        Record::Device(d) => {
            // Grandparent's exhaust velocity, own density override, own flow.
            assert_eq!(d.density, 3100.0);
            assert_eq!(
                d.spec,
                DeviceSpec::Engine {
                    exhaust_velocity: 3200.0,
                    max_mass_flow: 2.0
                }
            );
        }
        other => panic!("expected device, got {other:?}"),
    }
    // Both abstracts are absent from the catalog.
    assert!(cat.get("engine_base").is_none() && cat.get("mid").is_none());
    assert_eq!(cat.len(), 1);
}

#[test]
fn editing_a_base_reflows_to_variants() {
    let a = pack(&format!("{}{}", engine_base(), engine_variant()));
    let b = pack(&format!(
        "{}{}",
        engine_base().replace("3200.0", "4400.0"),
        engine_variant()
    ));
    let va = Catalog::from_ron_str(&a).unwrap();
    let vb = Catalog::from_ron_str(&b).unwrap();
    assert_eq!(engine_ev(&va, "v"), 3200.0);
    assert_eq!(engine_ev(&vb, "v"), 4400.0);
}

#[test]
fn declaration_order_does_not_matter() {
    let fwd = pack(&format!("{}{}", engine_base(), engine_variant()));
    let rev = pack(&format!("{}{}", engine_variant(), engine_base()));
    assert_eq!(
        Catalog::from_ron_str(&fwd).unwrap(),
        Catalog::from_ron_str(&rev).unwrap()
    );
}

#[test]
fn duplicate_id_rejected_across_kinds() {
    let src = pack(
        r#"Resource(( id: "x" )),
               Material(( id: "x", density: 1.0, strength: 1.0, specific_heat: 1.0, conductivity: 1.0, emissivity: 0.5, max_temp: 100.0 )),"#,
    );
    match Catalog::from_ron_str(&src) {
        Err(ContentError::DuplicateId { id }) => assert_eq!(id, "x"),
        other => panic!("expected DuplicateId, got {other:?}"),
    }
}

#[test]
fn unknown_parent_rejected_naming_both() {
    let src = pack(r#"Device(( id: "child", parent: "ghost" )),"#);
    match Catalog::from_ron_str(&src) {
        Err(ContentError::UnknownParent { child, parent }) => {
            assert_eq!((child.as_str(), parent.as_str()), ("child", "ghost"));
        }
        other => panic!("expected UnknownParent, got {other:?}"),
    }
}

#[test]
fn cycles_rejected_including_self_parent() {
    let self_p = pack(r#"Device(( id: "a", parent: "a" )),"#);
    assert!(matches!(
        Catalog::from_ron_str(&self_p),
        Err(ContentError::Cycle { .. })
    ));
    let two = pack(
        r#"Device(( id: "a", parent: "b" )),
               Device(( id: "b", parent: "a" )),"#,
    );
    assert!(matches!(
        Catalog::from_ron_str(&two),
        Err(ContentError::Cycle { .. })
    ));
}

#[test]
fn parent_of_different_kind_rejected() {
    let src = pack(
        r#"Resource(( id: "base", abstract: true )),
               Device(( id: "child", parent: "base" )),"#,
    );
    match Catalog::from_ron_str(&src) {
        Err(ContentError::KindMismatch { child, parent }) => {
            assert_eq!((child.as_str(), parent.as_str()), ("child", "base"));
        }
        other => panic!("expected KindMismatch, got {other:?}"),
    }
}

#[test]
fn wrong_format_version_rejected() {
    let src = "(format: 99, id: \"p\", version: \"1\", records: [])";
    match Catalog::from_ron_str(src) {
        Err(ContentError::Format { found }) => assert_eq!(found, 99),
        other => panic!("expected Format, got {other:?}"),
    }
}

#[test]
fn unknown_field_and_unknown_kind_rejected() {
    let field = pack(r#"Resource(( id: "r", flavour: "grape" )),"#);
    assert!(matches!(
        Catalog::from_ron_str(&field),
        Err(ContentError::Parse(_))
    ));
    let kind = pack(r#"Widget(( id: "w" )),"#);
    assert!(matches!(
        Catalog::from_ron_str(&kind),
        Err(ContentError::Parse(_))
    ));
}

#[test]
fn missing_required_field_rejected() {
    // Concrete engine without a mass flow (base supplies velocity only).
    let src = pack(&format!(
        "{}Device(( id: \"v\", parent: \"engine_base\", density: 1.0 )),",
        engine_base()
    ));
    match Catalog::from_ron_str(&src) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!((id.as_str(), field), ("v", "max_mass_flow"));
        }
        other => panic!("expected MissingField, got {other:?}"),
    }
}

#[test]
fn inapplicable_field_rejected() {
    let src = pack(
        r#"Device(( id: "t", class: Tank, density: 500.0, capacity: 100.0, exhaust_velocity: 3000.0 )),"#,
    );
    match Catalog::from_ron_str(&src) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("t", "exhaust_velocity"));
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
}

#[test]
fn motor_and_battery_records_resolve() {
    let src = pack(
        r#"Device(( id: "motor_std", class: Motor, density: 4000.0, max_torque: 90.0, top_speed: 60.0, motor_mass: 45.0, draw: 1.0 )),
               Device(( id: "battery_s", class: Battery, density: 2500.0, capacity: 5.0e6 )),
               Body(( id: "start_moon", body: "training-moon" )),"#,
    );
    let cat = Catalog::from_ron_str(&src).unwrap();
    assert!(matches!(
        &cat.get("motor_std").unwrap().record,
        Record::Device(DeviceRecord {
            spec: DeviceSpec::Motor { .. },
            ..
        })
    ));
    assert!(matches!(
        &cat.get("battery_s").unwrap().record,
        Record::Device(DeviceRecord {
            spec: DeviceSpec::Battery { .. },
            ..
        })
    ));
    match &cat.get("start_moon").unwrap().record {
        Record::Body(b) => assert_eq!(b.body_slug, "training-moon"),
        other => panic!("expected body ref, got {other:?}"),
    }
}

#[test]
fn body_reference_requires_slug() {
    let src = pack(r#"Body(( id: "start_moon" )),"#);
    assert!(matches!(
        Catalog::from_ron_str(&src),
        Err(ContentError::MissingField { field: "body", .. })
    ));
}

#[test]
fn empty_pack_loads_to_empty_catalog() {
    let cat = Catalog::from_ron_str("(format: 2, id: \"p\", version: \"1\", records: [])").unwrap();
    assert!(cat.is_empty());
}

#[test]
fn loading_is_deterministic() {
    let src = pack(&format!(
        "{}{}Resource(( id: \"fuel\", density: 800.0 )),",
        engine_base(),
        engine_variant()
    ));
    let a = Catalog::from_ron_str(&src).unwrap();
    let b = Catalog::from_ron_str(&src).unwrap();
    assert_eq!(a, b);
    assert_eq!(a.ids().collect::<Vec<_>>(), vec!["fuel", "v"]);
}

// ------------------------------------------------------------------
// WI 548 — override model + merge ladder + provenance.
// ------------------------------------------------------------------

#[test]
fn base_multiply_reflows_to_variant_with_provenance() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Multiply(0.5) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&s]).unwrap();
    assert_eq!(engine_ev(&cat, "v"), 1600.0);
    // The inherited field's provenance traces to the base's override.
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    assert_eq!(
        fp.source,
        SourceRef::Override {
            source: "scn".into(),
            phase: OverridePhase::Scenario
        }
    );
    assert_eq!(
        fp.shadows,
        vec![Shadow {
            value: ProvValue::Number(3200.0),
            source: SourceRef::Pack { id: "test".into() }
        }]
    );
}

#[test]
fn later_phase_shadows_earlier_and_chain_is_recorded() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let scn = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Multiply(0.5) ),"#,
    );
    let local = override_set(
        "house",
        "Local",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Set(Number(9000.0)) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&local, &scn]).unwrap();
    assert_eq!(engine_ev(&cat, "v"), 9000.0);
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    assert_eq!(
        fp.source,
        SourceRef::Override {
            source: "house".into(),
            phase: OverridePhase::Local
        }
    );
    // Newest displaced first: the scenario's 1600, then the pack's 3200.
    assert_eq!(fp.shadows.len(), 2);
    assert_eq!(fp.shadows[0].value, ProvValue::Number(1600.0));
    assert_eq!(
        fp.shadows[0].source,
        SourceRef::Override {
            source: "scn".into(),
            phase: OverridePhase::Scenario
        }
    );
    assert_eq!(fp.shadows[1].value, ProvValue::Number(3200.0));
    assert_eq!(fp.shadows[1].source, SourceRef::Pack { id: "test".into() });
}

#[test]
fn multiply_on_unset_variant_field_errors_with_guidance() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("v"), field: "exhaust_velocity", op: Multiply(0.5) ),"#,
    );
    match Catalog::merge(&[&p], &[&s]) {
        Err(ContentError::UnsetField { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("v", "exhaust_velocity"));
        }
        other => panic!("expected UnsetField, got {other:?}"),
    }
}

#[test]
fn intra_phase_dependency_order_wins() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let a = override_set(
        "patch_a",
        "Patch",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Set(Number(1000.0)) ),"#,
    );
    // patch_b declares it comes after patch_a, so its write wins.
    let b = override_set(
        "patch_b",
        "Patch",
        "depends: [\"patch_a\"],",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Set(Number(2000.0)) ),"#,
    );
    // Input order must not matter.
    let cat = Catalog::merge(&[&p], &[&b, &a]).unwrap();
    assert_eq!(engine_ev(&cat, "v"), 2000.0);
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(1000.0));
}

#[test]
fn merge_is_deterministic_under_input_permutation() {
    let p1 = pack_named("alpha", "", engine_base());
    let p2 = pack_named(
        "beta",
        "depends: [\"alpha\"],",
        r#"Device(( id: "v", parent: "engine_base", density: 3000.0, max_mass_flow: 1.0 )),"#,
    );
    let s1 = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Multiply(2.0) ),"#,
    );
    let s2 = override_set(
        "house",
        "Local",
        "",
        r#"( target: Kind(Device), field: "tags", op: Set(List(["tuned"])) ),"#,
    );
    let a = Catalog::merge(&[&p1, &p2], &[&s1, &s2]).unwrap();
    let b = Catalog::merge(&[&p2, &p1], &[&s2, &s1]).unwrap();
    assert_eq!(a, b);
    assert_eq!(a.sources, vec!["alpha", "beta", "scn", "house"]);
    assert_eq!(a.pack_id, "alpha");
}

#[test]
fn set_defines_an_unset_field() {
    // The variant has no authored capacity... but capacity is not an
    // engine field; use a tank whose density comes from an override.
    let p = pack(r#"Device(( id: "t", class: Tank, capacity: 100.0 )),"#);
    let s = override_set(
        "patch",
        "Patch",
        "",
        r#"( target: Id("t"), field: "density", op: Set(Number(500.0)) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&s]).unwrap();
    match &cat.get("t").unwrap().record {
        Record::Device(d) => assert_eq!(d.density, 500.0),
        other => panic!("expected device, got {other:?}"),
    }
    let fp = &cat.get("t").unwrap().field_provenance["density"];
    assert_eq!(fp.shadows[0].value, ProvValue::Unset);
}

#[test]
fn extend_and_delete_on_tags() {
    let p = pack(r#"Resource(( id: "fuel", density: 800.0 )),"#);
    // Parentless + unset tags: extend starts from empty.
    let s1 = override_set(
        "patch",
        "Patch",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Extend(["starter", "cheap"]) ),"#,
    );
    let s2 = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Delete("cheap") ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&s1, &s2]).unwrap();
    match &cat.get("fuel").unwrap().record {
        Record::Resource(r) => assert_eq!(r.tags, vec!["starter"]),
        other => panic!("expected resource, got {other:?}"),
    }
    // Deleting an absent element is loud.
    let s3 = override_set(
        "house",
        "Local",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Delete("missing") ),"#,
    );
    match Catalog::merge(&[&p], &[&s1, &s3]) {
        Err(ContentError::AbsentElement { element, .. }) => assert_eq!(element, "missing"),
        other => panic!("expected AbsentElement, got {other:?}"),
    }
}

// WI 879: ordered, id-keyed list ops compose across the ladder without index
// dependence — insert-after and replace splice relative to a named element.
fn tags_of(cat: &Catalog, id: &str) -> Vec<String> {
    match &cat.get(id).unwrap().record {
        Record::Resource(r) => r.tags.clone(),
        other => panic!("expected resource, got {other:?}"),
    }
}

// -----------------------------------------------------------------
// WI 892 — the surface-layer stack.
// -----------------------------------------------------------------

/// A fixed recipe body carrying the derive_recipe independents plus
/// `extra` (e.g. a surface_stack) — the WI 892 stack fixtures' base.
fn stack_body(extra: &str) -> String {
    format!(
        r#"BodyRecipe(( id: "sb", name: "SB",
                mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                atmosphere_surface_pressure: 100000.0,
                nominal_insolation: 1361.0, bond_albedo: 0.3, greenhouse_delta_t: 33.0,
                mean_molar_mass: 0.029,
                ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                ocean_temperature: 285.0, surface_seed: 7, {extra} )),"#
    )
}

fn stack_layers_of(cat: &Catalog, id: &str) -> Vec<(String, String, bool)> {
    resolved_body(cat, id)
        .surface
        .layers
        .iter()
        .map(|l| (l.id.clone(), l.layer_type.slug().to_string(), l.enabled))
        .collect()
}

/// WI 892 Phase B scenario 1: an authored stack resolves in order; layer
/// params reach the body; a ladder `multiply` on the layer record's param
/// re-flows into the resolved stack (per-layer-field provenance for free).
#[test]
fn authored_stack_resolves_in_order_and_ladder_tunes_layer_params() {
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "big-craters", layer_type: "crater", density: 1.5, depth: 2.0 )),
               SurfaceLayer(( id: "climate", layer_type: "material", temperature: -10.0 )),
               {}"#,
        stack_body(r#"surface_stack: ["big-craters", "climate"],"#)
    ));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    assert_eq!(
        stack_layers_of(&cat, "sb"),
        vec![
            ("big-craters".to_string(), "crater".to_string(), true),
            ("climate".to_string(), "material".to_string(), true),
        ],
        "stack order is list order; enabled defaults true"
    );
    let body = resolved_body(&cat, "sb");
    assert_eq!(
        body.surface
            .params_of(crate::body_asset::SurfaceLayerType::Crater)["density"]
            .as_f64(),
        Some(1.5)
    );

    // Ladder-multiply the layer record's density: the body re-resolves
    // with the tuned value (layers are ordinary records to the ladder).
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("big-craters"), field: "density", op: Multiply(2.0) ),"#,
    );
    let cat2 = Catalog::merge(&[&p], &[&ov]).unwrap();
    assert_eq!(
        resolved_body(&cat2, "sb")
            .surface
            .params_of(crate::body_asset::SurfaceLayerType::Crater)["density"]
            .as_f64(),
        Some(3.0),
        "multiply on the layer record re-flows into the resolved stack"
    );
    // Provenance recorded on the layer record's field.
    let fp = &cat2.get("big-craters").unwrap().field_provenance["density"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(1.5));
}

/// WI 892 Phase B scenario 3 + edge cases: unknown / wrong-kind /
/// duplicate / abstract stack references and unknown layer types are
/// loud and named; off-type params are `InapplicableField`.
#[test]
fn stack_reference_failures_are_loud_and_named() {
    // Unknown id.
    let p = pack(&stack_body(r#"surface_stack: ["ghost"],"#));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnknownStackLayer { body, layer }) => {
            assert_eq!((body.as_str(), layer.as_str()), ("sb", "ghost"));
        }
        other => panic!("expected UnknownStackLayer, got {other:?}"),
    }
    // Wrong kind (a Resource is not a layer).
    let p = pack(&format!(
        r#"Resource(( id: "fuel", density: 800.0 )), {}"#,
        stack_body(r#"surface_stack: ["fuel"],"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::StackLayerWrongKind { body, layer }) => {
            assert_eq!((body.as_str(), layer.as_str()), ("sb", "fuel"));
        }
        other => panic!("expected StackLayerWrongKind, got {other:?}"),
    }
    // Duplicate id in one stack.
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "c", layer_type: "crater" )), {}"#,
        stack_body(r#"surface_stack: ["c", "c"],"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::DuplicateStackLayer { body, layer }) => {
            assert_eq!((body.as_str(), layer.as_str()), ("sb", "c"));
        }
        other => panic!("expected DuplicateStackLayer, got {other:?}"),
    }
    // An abstract layer is an inheritance target, not content.
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "base", abstract: true, layer_type: "crater" )), {}"#,
        stack_body(r#"surface_stack: ["base"],"#)
    ));
    assert!(matches!(
        Catalog::merge(&[&p], &[]),
        Err(ContentError::UnknownStackLayer { .. })
    ));
    // Unknown layer type.
    let p = pack(r#"SurfaceLayer(( id: "x", layer_type: "volcano" )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnknownLayerType { id, layer_type }) => {
            assert_eq!((id.as_str(), layer_type.as_str()), ("x", "volcano"));
        }
        other => panic!("expected UnknownLayerType, got {other:?}"),
    }
    // Off-type param (temperature on a crater layer) — Phase B scenario 4.
    let p = pack(r#"SurfaceLayer(( id: "x", layer_type: "crater", temperature: -5.0 )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("x", "temperature"));
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
    // Missing layer_type.
    let p = pack(r#"SurfaceLayer(( id: "x", density: 1.0 )),"#);
    assert!(matches!(
        Catalog::merge(&[&p], &[]),
        Err(ContentError::MissingField {
            field: "layer_type",
            ..
        })
    ));
    // layer_type is structural (a definition, not a tunable): an override
    // targeting it is rejected via the existing mechanism (plan invariant).
    let p = pack(r#"SurfaceLayer(( id: "x", layer_type: "crater" )),"#);
    let bad = override_set(
        "bad",
        "Patch",
        "",
        r#"( target: Id("x"), field: "layer_type", op: Set(Text("material")) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&bad]),
        Err(ContentError::StructuralField { .. })
    ));
}

/// WI 892 pinned sugar rule: the offset lands on the first ENABLED
/// material layer (overriding its own temperature); all-disabled ⇒
/// discarded; none ⇒ a synthesized well-known `material` layer appends.
#[test]
fn temperature_sugar_composes_per_the_pinned_rule() {
    use crate::body_asset::SurfaceLayerType;
    // First enabled material layer receives (and is overridden by) the sugar.
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "climate", layer_type: "material", temperature: -10.0, moisture: 0.2 )),
               {}"#,
        stack_body(r#"surface_stack: ["climate"], surface_temperature_offset: -40.0,"#)
    ));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    let body = resolved_body(&cat, "sb");
    let params = body.surface.params_of(SurfaceLayerType::Material);
    assert_eq!(params["temperature"].as_f64(), Some(-40.0), "sugar wins");
    assert_eq!(params["moisture"].as_f64(), Some(0.2), "other keys kept");
    assert_eq!(body.surface.layers.len(), 1, "no synthesized layer");

    // No material layer at all ⇒ synthesized well-known layer appended.
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "c", layer_type: "crater" )), {}"#,
        stack_body(r#"surface_stack: ["c"], surface_temperature_offset: -40.0,"#)
    ));
    let body = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "sb");
    assert_eq!(
        body.surface
            .layers
            .iter()
            .map(|l| l.id.as_str())
            .collect::<Vec<_>>(),
        vec!["c", "material"],
        "synthesized layer appended at the tail with the well-known id"
    );

    // Phase C scenario 2 (second half): all material layers disabled ⇒
    // the sugar is DISCARDED (explicit disable is the stronger authoring).
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "climate", layer_type: "material", temperature: -10.0, enabled: false )),
               {}"#,
        stack_body(r#"surface_stack: ["climate"], surface_temperature_offset: -40.0,"#)
    ));
    let body = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "sb");
    assert!(
        body.surface.params_of(SurfaceLayerType::Material).is_null(),
        "disabled layer reads as absent and the sugar does not resurrect it"
    );
    assert_eq!(body.surface.layers.len(), 1, "carried, not removed");
}

/// WI 892 Phase C: the WI 879 id-keyed ops splice `surface_stack`, and
/// `set enabled=false` on a layer record via the ladder is the design's
/// `disable` — the classifier returns to defaults, stack order untouched.
#[test]
fn stack_ops_splice_by_id_and_disable_is_a_field_set() {
    use crate::body_asset::SurfaceLayerType;
    let p = pack(&format!(
        r#"SurfaceLayer(( id: "craters", layer_type: "crater", density: 1.5 )),
               SurfaceLayer(( id: "climate", layer_type: "material", temperature: -40.0 )),
               SurfaceLayer(( id: "climate2", layer_type: "material", temperature: 5.0 )),
               {}"#,
        stack_body(r#"surface_stack: ["craters"],"#)
    ));
    // InsertAfter by id, then Replace by id (Phase C scenario 1).
    let ins = override_set(
        "ins",
        "Patch",
        "",
        r#"( target: Id("sb"), field: "surface_stack", op: InsertAfter(anchor: "craters", items: ["climate"]) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ins]).unwrap();
    assert_eq!(
        stack_layers_of(&cat, "sb")
            .iter()
            .map(|(id, _, _)| id.as_str())
            .collect::<Vec<_>>(),
        vec!["craters", "climate"]
    );
    let rep = override_set(
        "rep",
        "Scenario",
        "",
        r#"( target: Id("sb"), field: "surface_stack", op: Replace(target: "climate", items: ["climate2"]) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ins, &rep]).unwrap();
    assert_eq!(
        stack_layers_of(&cat, "sb")
            .iter()
            .map(|(id, _, _)| id.as_str())
            .collect::<Vec<_>>(),
        vec!["craters", "climate2"]
    );
    // Whole-list provenance shows the transitions.
    let fp = &cat.get("sb").unwrap().field_provenance["surface_stack"];
    assert_eq!(
        fp.shadows[0].value,
        ProvValue::List(vec!["craters".into(), "climate".into()])
    );

    // Disable via the ladder (Phase C scenario 2, first half): the layer
    // stays in the stack but reads as absent.
    let off = override_set(
        "off",
        "Local",
        "",
        r#"( target: Id("climate2"), field: "enabled", op: Set(Bool(false)) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ins, &rep, &off]).unwrap();
    let body = resolved_body(&cat, "sb");
    assert_eq!(
        stack_layers_of(&cat, "sb")
            .iter()
            .map(|(id, _, enabled)| (id.as_str(), *enabled))
            .collect::<Vec<_>>(),
        vec![("craters", true), ("climate2", false)],
        "order untouched; the layer is carried disabled"
    );
    assert!(
        body.surface.params_of(SurfaceLayerType::Material).is_null(),
        "disabled ⇒ classifier defaults"
    );
}

#[test]
fn insert_after_and_replace_are_id_keyed() {
    let p = pack(r#"Resource(( id: "fuel", density: 800.0 )),"#);
    // Seed an ordered list [a, b, c].
    let seed = override_set(
        "seed",
        "Patch",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Set(List(["a", "b", "c"])) ),"#,
    );
    // Insert after `a`, then replace `b` with two elements — id-keyed, so the
    // earlier insert shifting positions must not affect the later target.
    let ins = override_set(
        "ins",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "tags", op: InsertAfter(anchor: "a", items: ["x"]) ),"#,
    );
    let rep = override_set(
        "rep",
        "Local",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Replace(target: "b", items: ["y", "z"]) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&seed, &ins, &rep]).unwrap();
    assert_eq!(tags_of(&cat, "fuel"), vec!["a", "x", "y", "z", "c"]);
    // Determinism: an independent merge of the same inputs resolves identically.
    let cat_again = Catalog::merge(&[&p], &[&seed, &ins, &rep]).unwrap();
    assert_eq!(tags_of(&cat, "fuel"), tags_of(&cat_again, "fuel"));

    // Insert after the last element appends at the tail.
    let tail = override_set(
        "tail",
        "Local",
        "",
        r#"( target: Id("fuel"), field: "tags", op: InsertAfter(anchor: "c", items: ["end"]) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&seed, &tail]).unwrap();
    assert_eq!(tags_of(&cat, "fuel"), vec!["a", "b", "c", "end"]);

    // Provenance: the list op records the displaced whole list.
    let cat = Catalog::merge(&[&p], &[&seed, &ins]).unwrap();
    let fp = &cat.get("fuel").unwrap().field_provenance["tags"];
    assert_eq!(
        fp.shadows[0].value,
        ProvValue::List(vec!["a".into(), "b".into(), "c".into()])
    );
}

#[test]
fn insert_after_and_replace_absent_anchor_is_loud() {
    let p = pack(r#"Resource(( id: "fuel", density: 800.0 )),"#);
    let seed = override_set(
        "seed",
        "Patch",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Set(List(["a"])) ),"#,
    );
    let ins = override_set(
        "ins",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "tags", op: InsertAfter(anchor: "nope", items: ["x"]) ),"#,
    );
    match Catalog::merge(&[&p], &[&seed, &ins]) {
        Err(ContentError::AbsentElement { element, .. }) => assert_eq!(element, "nope"),
        other => panic!("expected AbsentElement, got {other:?}"),
    }
    let rep = override_set(
        "rep",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "tags", op: Replace(target: "nope", items: ["x"]) ),"#,
    );
    match Catalog::merge(&[&p], &[&seed, &rep]) {
        Err(ContentError::AbsentElement { element, .. }) => assert_eq!(element, "nope"),
        other => panic!("expected AbsentElement, got {other:?}"),
    }
}

#[test]
fn insert_after_on_wrong_slot_type_is_loud() {
    // `density` is a numeric slot, not a list.
    let p = pack(r#"Resource(( id: "fuel", density: 800.0 )),"#);
    let bad = override_set(
        "bad",
        "Patch",
        "",
        r#"( target: Id("fuel"), field: "density", op: InsertAfter(anchor: "a", items: ["x"]) ),"#,
    );
    match Catalog::merge(&[&p], &[&bad]) {
        Err(ContentError::TypeMismatch { op, .. }) => assert_eq!(op, "insert_after"),
        other => panic!("expected TypeMismatch, got {other:?}"),
    }
}

// WI 881: BodyRecipe as a content record kind — the canonical bodies authored
// as composable RON, characterization-equal to the constructors. Since WI 884
// the constructors *resolve the shipped pack*, so these inline fixtures are
// the **independent literal pins**: they no longer share a source with the
// constructors, and a drift in the shipped bodies.ron fails here.

/// The earthlike body as a recipe record — independent literal pin (WI 884).
/// WI 887: gravity and scale height are un-pinned here exactly as in the
/// shipped pack (they derive: μ/R² and R·T/(M·g)); mean molar mass supplies
/// the gas relation.
fn earthlike_recipe() -> &'static str {
    r#"BodyRecipe((
            id: "earthlike", name: "Earth-like",
            mu: 3.986e14, radius: 6360000.0, rotation_period: 86164.0905,
            atmosphere_surface_density: 1.225, atmosphere_surface_pressure: 101325.0,
            mean_molar_mass: 0.0289644,
            ocean_surface_density: 1025.0, ocean_surface_pressure: 101325.0,
            ocean_density_gradient: 0.0,
            atmosphere_temperature: 288.15, ocean_temperature: 290.0,
            surface_seed: 0,
        )),"#
}

fn resolved_body(cat: &Catalog, id: &str) -> BodyAsset {
    match &cat.get(id).unwrap().record {
        Record::BodyRecipe(b) => b.body.clone(),
        other => panic!("expected body recipe, got {other:?}"),
    }
}

fn body_offset(b: &BodyAsset) -> Option<f64> {
    b.surface
        .params_of(crate::body_asset::SurfaceLayerType::Material)
        .get("temperature")
        .and_then(|v| v.as_f64())
}

/// Field-for-field approximate equality (RON-decimal → f64 is not bit-exact).
fn assert_body_approx(got: &BodyAsset, want: &BodyAsset) {
    assert_eq!(got.id, want.id);
    assert_eq!(got.name, want.name);
    assert_physics_approx(got, want);
}

/// Approximate equality of everything the sampler/derivation computes, but
/// **not** the authoring identity (`id`/`name`). Used to characterize a
/// sampled recipe body against `bodygen::generate`, whose id/name are
/// synthesized and differ from the recipe's authored ones by construction.
fn assert_physics_approx(got: &BodyAsset, want: &BodyAsset) {
    let close = |x: f64, y: f64| (x - y).abs() <= 1e-6 * x.abs().max(1.0);
    assert!(close(got.mu, want.mu), "mu {} vs {}", got.mu, want.mu);
    assert!(close(got.radius, want.radius));
    assert_eq!(got.rotation.axis, want.rotation.axis);
    assert!(close(
        got.rotation.sidereal_period,
        want.rotation.sidereal_period
    ));
    let (g, w) = (&got.fluid_medium, &want.fluid_medium);
    for (x, y) in [
        (g.atmosphere_surface_density, w.atmosphere_surface_density),
        (g.atmosphere_surface_pressure, w.atmosphere_surface_pressure),
        (g.atmosphere_scale_height, w.atmosphere_scale_height),
        (g.ocean_surface_density, w.ocean_surface_density),
        (g.ocean_surface_pressure, w.ocean_surface_pressure),
        (g.ocean_density_gradient, w.ocean_density_gradient),
        (g.gravity, w.gravity),
        (g.atmosphere_temperature, w.atmosphere_temperature),
        (g.ocean_temperature, w.ocean_temperature),
    ] {
        assert!(close(x, y), "medium field {x} vs {y}");
    }
    assert_eq!(got.surface.seed, want.surface.seed);
    match (body_offset(got), body_offset(want)) {
        (None, None) => {}
        (Some(a), Some(b)) => assert!(close(a, b), "offset {a} vs {b}"),
        (a, b) => panic!("material offset presence mismatch: {a:?} vs {b:?}"),
    }
}

#[test]
fn earthlike_recipe_resolves_equal_to_constructor() {
    let p = pack(earthlike_recipe());
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    assert_body_approx(&resolved_body(&cat, "earthlike"), &BodyAsset::earthlike());
    // No offset authored ⇒ material is JSON null (matches the WI 875 earthlike).
    assert!(
        resolved_body(&cat, "earthlike").surface.layers.is_empty(),
        "no offset authored => empty stack (matches the WI 875 earthlike)"
    );
}

#[test]
fn ice_age_recipe_is_inheritance_plus_offset() {
    // Ice-age = parent earthlike + a single cold surface offset; nothing else
    // re-authored. Physics must match the temperate twin exactly (inherited).
    use crate::body_asset::EARTHLIKE_ICE_AGE_OFFSET;
    let ice_age = r#"BodyRecipe(( id: "earthlike-ice-age", name: "Earth-like (Ice Age)",
            parent: "earthlike", surface_temperature_offset: -40.15 )),"#;
    let p = pack(&format!("{}{}", earthlike_recipe(), ice_age));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    let temperate = resolved_body(&cat, "earthlike");
    let cold = resolved_body(&cat, "earthlike-ice-age");

    // Same physics: medium / mu / radius / rotation inherited unchanged.
    assert_eq!(cold.fluid_medium, temperate.fluid_medium);
    assert_eq!(cold.mu, temperate.mu);
    assert_eq!(cold.radius, temperate.radius);
    assert_eq!(cold.rotation, temperate.rotation);
    // Only the classifier offset differs, and it matches the constructor.
    assert!(temperate.surface.layers.is_empty());
    assert!(
        (body_offset(&cold).unwrap() - EARTHLIKE_ICE_AGE_OFFSET).abs() < 0.05,
        "ice-age offset {:?}",
        body_offset(&cold)
    );
    // And the whole body matches the ice-age constructor.
    assert_body_approx(&cold, &BodyAsset::earthlike_ice_age());
}

#[test]
fn body_recipe_participates_in_the_ladder() {
    let p = pack(earthlike_recipe());
    // A scenario override re-flows onto a recipe field, provenance-tracked.
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("earthlike"), field: "radius", op: Multiply(2.0) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    assert!((resolved_body(&cat, "earthlike").radius - 2.0 * 6_360_000.0).abs() < 1.0);
    let fp = &cat.get("earthlike").unwrap().field_provenance["radius"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(6_360_000.0));

    // Overriding a structural field is rejected.
    let bad_struct = override_set(
        "bad",
        "Patch",
        "",
        r#"( target: Id("earthlike"), field: "id", op: Set(Text("x")) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&bad_struct]),
        Err(ContentError::StructuralField { .. })
    ));

    // A type-mismatched op is rejected (multiply on the text `name`).
    let bad_type = override_set(
        "bad",
        "Patch",
        "",
        r#"( target: Id("earthlike"), field: "name", op: Multiply(2.0) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&bad_type]),
        Err(ContentError::TypeMismatch { .. })
    ));
}

#[test]
fn body_recipe_missing_required_field_is_loud() {
    let p = pack(r#"BodyRecipe(( id: "bare", name: "Bare" )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, .. }) => assert_eq!(id, "bare"),
        other => panic!("expected MissingField, got {other:?}"),
    }
}

// WI 883: archetypes as sampled recipes — an abstract base carrying a `shape`
// + parameter bands, a concrete child supplying a seed; resolving samples the
// bands and reproduces `bodygen::generate` for that shape. Since WI 884
// `generate` reads the *shipped* bands, so these inline literal fixtures are
// the independent pin welding the shipped bands to these values (the
// stream itself is pinned by bodygen's golden test). Re-authored to the
// WI 889 independent-set vocabulary, band-identical to the shipped pack.

/// The three archetype base recipes (abstract), bands = independent literal
/// copies of the shipped canonical bands (the WI 884 weld, re-authored at
/// WI 889), paired with the `Archetype` the oracle `generate` uses.
fn archetype_bases() -> [(&'static str, &'static str, Archetype); 3] {
    [
        (
            "moon",
            r#"BodyRecipe(( id: "moon", abstract: true, shape: moon,
                    radius_min: 2.0e5, radius_max: 2.0e6,
                    gravity_min: 0.5, gravity_max: 3.0,
                    rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                    nominal_insolation_min: 200.0, nominal_insolation_max: 3000.0,
                    bond_albedo_min: 0.05, bond_albedo_max: 0.35 )),"#,
            Archetype::Moon,
        ),
        (
            "rocky",
            r#"BodyRecipe(( id: "rocky", abstract: true, shape: rocky_planet,
                    radius_min: 2.5e6, radius_max: 8.0e6,
                    gravity_min: 3.0, gravity_max: 12.0,
                    rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                    atmosphere_surface_pressure_min: 50000.0, atmosphere_surface_pressure_max: 150000.0,
                    nominal_insolation_min: 800.0, nominal_insolation_max: 2000.0,
                    bond_albedo_min: 0.1, bond_albedo_max: 0.4,
                    greenhouse_delta_t_min: 5.0, greenhouse_delta_t_max: 40.0,
                    mean_molar_mass_min: 0.02, mean_molar_mass_max: 0.045 )),"#,
            Archetype::RockyPlanet,
        ),
        (
            "ocean",
            r#"BodyRecipe(( id: "ocean", abstract: true, shape: ocean_world,
                    radius_min: 3.0e6, radius_max: 9.0e6,
                    gravity_min: 5.0, gravity_max: 12.0,
                    rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                    atmosphere_surface_pressure_min: 80000.0, atmosphere_surface_pressure_max: 180000.0,
                    nominal_insolation_min: 1400.0, nominal_insolation_max: 2000.0,
                    bond_albedo_min: 0.15, bond_albedo_max: 0.3,
                    greenhouse_delta_t_min: 25.0, greenhouse_delta_t_max: 40.0,
                    mean_molar_mass_min: 0.018, mean_molar_mass_max: 0.03,
                    ocean_surface_density_min: 950.0, ocean_surface_density_max: 1100.0,
                    ocean_temperature_min: 275.0, ocean_temperature_max: 300.0 )),"#,
            Archetype::OceanWorld,
        ),
    ]
}

#[test]
fn archetype_recipe_reproduces_generate() {
    // Seeds chosen to be exactly representable as f64 (the recipe seed field is
    // numeric — WI 881's Num-seed tradeoff), so the recipe seed round-trips to
    // the same u64 the oracle draws from. (u64::MAX would not round-trip.)
    for (base_id, base_ron, arch) in archetype_bases() {
        for seed in [0u64, 1, 42, 7777, 4_503_599_627_370_496] {
            let child = format!(
                r#"BodyRecipe(( id: "body", name: "Body", parent: "{base_id}", surface_seed: {seed} )),"#
            );
            let p = pack(&format!("{base_ron}{child}"));
            let cat = Catalog::merge(&[&p], &[]).unwrap();
            let got = resolved_body(&cat, "body");
            // Physics is the seeded draw; id/name are the recipe's, not the
            // generator's synthesized ones (excluded from the comparison).
            assert_physics_approx(&got, &bodygen::generate(seed, arch));
            assert_eq!(got.id, "body");
        }
    }
}

#[test]
fn sampled_recipe_is_deterministic() {
    let (base_id, base_ron, _) = archetype_bases()[2]; // ocean (most draws)
    let child = format!(
        r#"BodyRecipe(( id: "body", name: "Body", parent: "{base_id}", surface_seed: 314159 )),"#
    );
    let p = pack(&format!("{base_ron}{child}"));
    let a = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "body");
    let b = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "body");
    assert_eq!(a, b, "same recipe + seed ⇒ byte-identical body");
}

/// A concrete sampled body authoring its own shape + bands (no parent), so the
/// band fields sit directly on a catalog record and are overridable there.
fn standalone_rocky() -> &'static str {
    r#"BodyRecipe(( id: "r1", name: "R1", shape: rocky_planet, surface_seed: 5,
            radius_min: 2.5e6, radius_max: 8.0e6,
            gravity_min: 3.0, gravity_max: 12.0,
            rotation_period_min: 20000.0, rotation_period_max: 200000.0,
            atmosphere_surface_pressure_min: 50000.0, atmosphere_surface_pressure_max: 150000.0,
            nominal_insolation_min: 800.0, nominal_insolation_max: 2000.0,
            bond_albedo_min: 0.1, bond_albedo_max: 0.4,
            greenhouse_delta_t_min: 5.0, greenhouse_delta_t_max: 40.0,
            mean_molar_mass_min: 0.02, mean_molar_mass_max: 0.045 )),"#
}

#[test]
fn archetype_bands_compose_with_overrides() {
    let p = pack(standalone_rocky());
    // `set` both radius bounds to a fixed value (collapse the band); `multiply`
    // the gravity upper bound. Both are ordinary scalar ops on band fields.
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("r1"), field: "radius_min", op: Set(Number(4000000.0)) ),
               ( target: Id("r1"), field: "radius_max", op: Set(Number(4000000.0)) ),
               ( target: Id("r1"), field: "gravity_max", op: Multiply(0.5) ),
               ( target: Id("r1"), field: "nominal_insolation_max", op: Multiply(0.5) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    let body = resolved_body(&cat, "r1");
    // Zero-width radius band ⇒ the draw returns exactly the pinned value.
    assert!((body.radius - 4.0e6).abs() < 1.0, "radius {}", body.radius);
    // gravity band is now [3, 6]; the sampled g (= medium.gravity) lies within.
    assert!(
        (3.0..=6.0).contains(&body.fluid_medium.gravity),
        "g {}",
        body.fluid_medium.gravity
    );
    // Provenance: the multiplies shadowed the authored upper bounds — the
    // WI 889 independent-set bands are ordinary ladder-tunable fields.
    let fp = &cat.get("r1").unwrap().field_provenance["gravity_max"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(12.0));
    let fp = &cat.get("r1").unwrap().field_provenance["nominal_insolation_max"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(2000.0));
}

#[test]
fn overriding_shape_is_rejected() {
    let p = pack(standalone_rocky());
    let bad = override_set(
        "bad",
        "Patch",
        "",
        r#"( target: Id("r1"), field: "shape", op: Set(Text("moon")) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&bad]),
        Err(ContentError::StructuralField { .. })
    ));
}

#[test]
fn sampled_recipe_missing_band_is_loud() {
    // A rocky-shaped recipe that omits the atmosphere bands its shape draws.
    let p = pack(
        r#"BodyRecipe(( id: "r1", name: "R1", shape: rocky_planet, surface_seed: 1,
                radius_min: 2.5e6, radius_max: 8.0e6, gravity_min: 3.0, gravity_max: 12.0,
                rotation_period_min: 20000.0, rotation_period_max: 200000.0 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!(id, "r1");
            // The drawn independents are checked first (WI 889); the first
            // missing band its shape requires is named.
            assert_eq!(field, "nominal_insolation_min");
        }
        other => panic!("expected MissingField, got {other:?}"),
    }
}

/// WI 889: the drawn-independent bands respect their physical domains —
/// a violating bound is loud, typed, and names record + bound.
#[test]
fn band_domain_violations_are_loud_and_named() {
    let moon_with = |albedo_max: &str, insolation: &str| {
        pack(&format!(
            r#"BodyRecipe(( id: "m1", name: "M", shape: moon, surface_seed: 1,
                    radius_min: 2.0e5, radius_max: 2.0e6,
                    gravity_min: 0.5, gravity_max: 3.0,
                    rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                    {insolation},
                    bond_albedo_min: 0.05, bond_albedo_max: {albedo_max} )),"#
        ))
    };
    let expect_unphysical = |p: String, want: &str| match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!(id, "m1");
            assert_eq!(field, want);
        }
        other => panic!("expected UnphysicalValue({want}), got {other:?}"),
    };
    // Albedo touching 1.0: `1 − A` must stay positive for T_eq.
    expect_unphysical(
        moon_with(
            "1.0",
            "nominal_insolation_min: 200.0, nominal_insolation_max: 3000.0",
        ),
        "bond_albedo_max",
    );
    // Negative insolation.
    expect_unphysical(
        moon_with(
            "0.35",
            "nominal_insolation_min: -1.0, nominal_insolation_max: 3000.0",
        ),
        "nominal_insolation_min",
    );
    // Inverted band (min > max).
    expect_unphysical(
        moon_with(
            "0.35",
            "nominal_insolation_min: 3000.0, nominal_insolation_max: 200.0",
        ),
        "nominal_insolation_min",
    );
    // Rocky's atmosphere trio: negative greenhouse; non-positive molar mass.
    let rocky_with = |greenhouse_min: &str, molar_min: &str| {
        pack(&format!(
            r#"BodyRecipe(( id: "m1", name: "R", shape: rocky_planet, surface_seed: 1,
                    radius_min: 2.5e6, radius_max: 8.0e6,
                    gravity_min: 3.0, gravity_max: 12.0,
                    rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                    atmosphere_surface_pressure_min: 50000.0, atmosphere_surface_pressure_max: 150000.0,
                    nominal_insolation_min: 800.0, nominal_insolation_max: 2000.0,
                    bond_albedo_min: 0.1, bond_albedo_max: 0.4,
                    greenhouse_delta_t_min: {greenhouse_min}, greenhouse_delta_t_max: 40.0,
                    mean_molar_mass_min: {molar_min}, mean_molar_mass_max: 0.045 )),"#
        ))
    };
    expect_unphysical(rocky_with("-5.0", "0.02"), "greenhouse_delta_t_min");
    expect_unphysical(rocky_with("5.0", "0.0"), "mean_molar_mass_min");
}

/// WI 889: ocean gating is one shared decision across both resolve arms —
/// a sampled ocean world drawn into the frozen regime loses its liquid
/// exactly as a fixed recipe does, while the canonical ocean bands clear
/// the gate at every corner of their band box.
#[test]
fn sampled_ocean_gating_is_uniform_with_the_fixed_arm() {
    let p = pack(
        r#"BodyRecipe(( id: "cold", name: "Cold", shape: ocean_world, surface_seed: 3,
                radius_min: 3.0e6, radius_max: 9.0e6,
                gravity_min: 5.0, gravity_max: 12.0,
                rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                atmosphere_surface_pressure_min: 80000.0, atmosphere_surface_pressure_max: 180000.0,
                nominal_insolation_min: 50.0, nominal_insolation_max: 60.0,
                bond_albedo_min: 0.25, bond_albedo_max: 0.3,
                greenhouse_delta_t_min: 0.0, greenhouse_delta_t_max: 1.0,
                mean_molar_mass_min: 0.018, mean_molar_mass_max: 0.03,
                ocean_surface_density_min: 950.0, ocean_surface_density_max: 1100.0,
                ocean_temperature_min: 275.0, ocean_temperature_max: 300.0 )),"#,
    );
    let body = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "cold");
    let m = &body.fluid_medium;
    assert!(
        m.atmosphere_temperature < OCEAN_FREEZE_THRESHOLD_K,
        "fixture must land frozen (T {})",
        m.atmosphere_temperature
    );
    assert_eq!(m.ocean_surface_density, 0.0, "frozen ⇒ no liquid ocean");
    assert_eq!(m.ocean_surface_pressure, 0.0);
    assert_eq!(m.ocean_density_gradient, 0.0);
    assert!(
        m.atmosphere_surface_density > 0.0,
        "the atmosphere survives the gate"
    );

    // Canonical ocean bands: every (S, A, ΔT) corner resolves above the
    // freeze gate — the shipped population always keeps its ocean.
    let bands = canonical_bands(Archetype::OceanWorld);
    for s in [bands.nominal_insolation.0, bands.nominal_insolation.1] {
        for a in [bands.bond_albedo.0, bands.bond_albedo.1] {
            for dt in [bands.greenhouse_delta_t.0, bands.greenhouse_delta_t.1] {
                let t = body_derive::surface_temperature(
                    body_derive::equilibrium_temperature(s, a),
                    dt,
                );
                assert!(
                    t > OCEAN_FREEZE_THRESHOLD_K,
                    "canonical corner (S={s}, A={a}, dT={dt}) freezes at {t} K"
                );
            }
        }
    }
}

/// WI 889 (plan-review H1): a stale `format: 1` pack authoring the
/// RETIRED band vocabulary — exactly the document class the grammar bump
/// exists for — is refused **by version** via the header-first probe, not
/// by an incidental unknown-field parse error.
#[test]
fn stale_format_pack_is_refused_by_version_not_parse() {
    let src = r#"(
            format: 1, id: "old", version: "1",
            records: [ BodyRecipe(( id: "r1", name: "R1", shape: rocky_planet, surface_seed: 1,
                radius_min: 2.5e6, radius_max: 8.0e6, gravity_min: 3.0, gravity_max: 12.0,
                rotation_period_min: 20000.0, rotation_period_max: 200000.0,
                atmosphere_surface_pressure_min: 50000.0, atmosphere_surface_pressure_max: 150000.0,
                atmosphere_surface_density_min: 0.2, atmosphere_surface_density_max: 2.0,
                atmosphere_scale_height_min: 5000.0, atmosphere_scale_height_max: 12000.0,
                atmosphere_temperature_min: 220.0, atmosphere_temperature_max: 300.0 )) ],
        )"#;
    match Catalog::merge(&[src], &[]) {
        Err(ContentError::Format { found: 1 }) => {}
        other => panic!("expected Format {{ found: 1 }}, got {other:?}"),
    }
}

// WI 884: the shipped canonical bodies — the embedded pack is the single
// authored source; these tests weld it to the engine physics constants and
// gate the build-integrity `expect`s in the canonical accessors.

#[test]
fn embedded_canonical_pack_welds_to_the_physics_consts() {
    use crate::body_asset::EARTHLIKE_ICE_AGE_OFFSET;
    use crate::sim::CentralBody;

    // The temperate earthlike: recipe values must equal the engine physics
    // constants **exactly** (the RON transcribes the same digit strings, and
    // decimal→f64 parsing is correctly rounded on both sides).
    let e = canonical_body("earthlike");
    assert_eq!(e.id, "earthlike");
    assert_eq!(e.mu, CentralBody::EARTHLIKE.mu);
    assert_eq!(e.radius, CentralBody::EARTHLIKE.radius);
    assert_eq!(e.rotation, Rotation::EARTHLIKE);
    assert_eq!(e.fluid_medium, FluidMedium::EARTHLIKE);
    assert_eq!(e.surface.seed, 0);
    assert!(e.surface.layers.is_empty());

    // The ice-age sibling: inherited physics identical to the twin; its
    // authored offset pins to the WI-875 derived constant (tolerance covers
    // the authored `-40.15` vs the computed `248 - 288.15` — ≲1e-13 apart).
    let i = canonical_body("earthlike-ice-age");
    assert_eq!(i.fluid_medium, e.fluid_medium);
    assert_eq!(i.mu, e.mu);
    assert_eq!(i.radius, e.radius);
    assert_eq!(i.rotation, e.rotation);
    let offset = i
        .surface
        .params_of(crate::body_asset::SurfaceLayerType::Material)["temperature"]
        .as_f64()
        .unwrap();
    assert!(
        (offset - EARTHLIKE_ICE_AGE_OFFSET).abs() < 1e-9,
        "shipped ice-age offset {offset} drifted from the derived constant \
             {EARTHLIKE_ICE_AGE_OFFSET} — update bodies.ron"
    );

    // Every archetype record retains ladder-resolved bands (spot-check the
    // moon's historic radius band exactly).
    for arch in Archetype::ALL {
        let _ = canonical_bands(arch); // panics if missing/not shaped
    }
    assert_eq!(canonical_bands(Archetype::Moon).radius, (2.0e5, 2.0e6));
}

#[test]
fn shaped_recipe_rejects_authored_fixed_scalars() {
    // A shaped recipe authoring a fixed scalar is a loud authoring error
    // (WI 884) — the sampled body's fields come from the draw, not scalars.
    let p = pack(
        r#"BodyRecipe(( id: "r1", name: "R1", shape: moon, surface_seed: 1, mu: 1.0e12,
                radius_min: 2.0e5, radius_max: 2.0e6, gravity_min: 0.5, gravity_max: 3.0,
                rotation_period_min: 20000.0, rotation_period_max: 200000.0 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!(id, "r1");
            assert_eq!(field, "mu");
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }

    // …and the same rejection fires when an override writes the scalar onto
    // a shaped record (validation runs after the ladder).
    let p = pack(standalone_rocky());
    let ov = override_set(
        "bad",
        "Scenario",
        "",
        r#"( target: Id("r1"), field: "mu", op: Set(Number(1.0e12)) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&ov]),
        Err(ContentError::InapplicableField { .. })
    ));
}

#[test]
fn fixed_recipe_rejects_authored_band_fields() {
    // Bands are meaningless without a sampler: a fixed (shapeless) recipe
    // authoring a band bound is rejected symmetrically (WI 884).
    let p = pack(
        r#"BodyRecipe(( id: "b1", name: "B1", radius_min: 1.0,
                mu: 3.986e14, radius: 6360000.0, rotation_period: 86164.0905,
                atmosphere_surface_density: 1.225, atmosphere_surface_pressure: 101325.0,
                atmosphere_scale_height: 8500.0, ocean_surface_density: 1025.0,
                ocean_surface_pressure: 101325.0, ocean_density_gradient: 0.0,
                gravity: 9.81, atmosphere_temperature: 288.15, ocean_temperature: 290.0,
                surface_seed: 0 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!(id, "b1");
            assert_eq!(field, "radius_min");
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
}

// WI 886: the derivation pass — fixed recipes author independents (or pins);
// derived medium fields are computed by the named relations in
// `body_derive`, pins hold exactly, gating decides ocean presence last.

/// A fixed recipe with the full independent set and NO pins — every derived
/// field must come from its relation. `{extra}` appends/overrides fields.
fn derive_recipe(extra: &str) -> String {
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

// ------------------------------------------------------------------
// WI 880 — `suppress`: do-not-generate on the sampled path (design I4).
// ------------------------------------------------------------------

fn shaped_child(base_id: &str, extra: &str) -> String {
    format!(
        r#"BodyRecipe(( id: "body", name: "Body", parent: "{base_id}", surface_seed: 42, {extra} )),"#
    )
}

fn shaped_body(base_ron: &str, base_id: &str, extra: &str) -> BodyAsset {
    let p = pack(&format!("{base_ron}{}", shaped_child(base_id, extra)));
    resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "body")
}

#[test]
fn suppress_pins_the_scalar_and_shifts_no_other_draw() {
    let (base_id, base_ron, _) = archetype_bases()[1]; // rocky
    let baseline = shaped_body(base_ron, base_id, "");
    let pinned = shaped_body(
        base_ron,
        base_id,
        r#"suppress: ["bond_albedo"], bond_albedo: 0.123,"#,
    );
    // Every unsuppressed stream is bit-untouched (WI 889 per-field
    // seeding: the vetoed field's stream is simply never opened)...
    assert_eq!(pinned.radius, baseline.radius);
    assert_eq!(pinned.mu, baseline.mu);
    assert_eq!(pinned.rotation, baseline.rotation);
    assert_eq!(
        pinned.fluid_medium.atmosphere_surface_pressure,
        baseline.fluid_medium.atmosphere_surface_pressure
    );
    // ...while the albedo-derived temperature moved.
    assert_ne!(
        pinned.fluid_medium.atmosphere_temperature,
        baseline.fluid_medium.atmosphere_temperature
    );
    // Suppressing the full thermal set determines T_surf exactly: the
    // explicit values feed the same shared relations, verbatim.
    let all = shaped_body(
        base_ron,
        base_id,
        r#"suppress: ["nominal_insolation", "bond_albedo", "greenhouse_delta_t"],
               nominal_insolation: 1361.0, bond_albedo: 0.3, greenhouse_delta_t: 33.0,"#,
    );
    assert_eq!(
        all.fluid_medium.atmosphere_temperature,
        body_derive::surface_temperature(body_derive::equilibrium_temperature(1361.0, 0.3), 33.0)
    );
    assert_eq!(all.radius, baseline.radius);
}

#[test]
fn suppressed_zero_pressure_is_a_coherent_airless_body() {
    // SpaceEngine's `NoAtmosphere`, spelled as data: suppress the drawn
    // pressure and author 0 — the derivation seam does the rest (airless
    // density, and `gate_ocean` closes the ocean at p_atm == 0).
    let (base_id, base_ron, _) = archetype_bases()[2]; // ocean world
    let baseline = shaped_body(base_ron, base_id, "");
    assert!(
        baseline.fluid_medium.ocean_surface_density > 0.0,
        "fixture bands must gate the baseline ocean open"
    );
    let airless = shaped_body(
        base_ron,
        base_id,
        r#"suppress: ["atmosphere_surface_pressure"], atmosphere_surface_pressure: 0.0,"#,
    );
    let m = &airless.fluid_medium;
    assert_eq!(m.atmosphere_surface_pressure, 0.0);
    assert_eq!(m.atmosphere_surface_density, 0.0);
    assert_eq!(m.ocean_surface_density, 0.0);
    assert_eq!(m.ocean_surface_pressure, 0.0);
    assert_eq!(m.ocean_density_gradient, 0.0);
    // The unsuppressed streams didn't move; the inert ocean temperature
    // is still its own draw.
    assert_eq!(airless.radius, baseline.radius);
    assert_eq!(m.ocean_temperature, baseline.fluid_medium.ocean_temperature);
}

#[test]
fn suppress_op_rides_the_ladder_with_its_own_provenance() {
    let (base_id, base_ron, _) = archetype_bases()[1];
    let p = pack(&format!("{base_ron}{}", shaped_child(base_id, "")));
    // A base-targeted suppress fans out to the variant's raw record; the
    // explicit value arrives as an ordinary ladder Set on the scalar the
    // wall now admits.
    let s = override_set(
        "scn",
        "Scenario",
        "",
        &format!(
            r#"( target: Base("{base_id}"), field: "bond_albedo", op: Suppress ),
                   ( target: Id("body"), field: "bond_albedo", op: Set(Number(0.2)) ),"#
        ),
    );
    let via_ladder = resolved_body(&Catalog::merge(&[&p], &[&s]).unwrap(), "body");
    // Semantics identical to authoring the suppression on the record.
    let via_record = shaped_body(
        base_ron,
        base_id,
        r#"suppress: ["bond_albedo"], bond_albedo: 0.2,"#,
    );
    assert_eq!(via_ladder, via_record);
    // The marker's provenance: its own `suppress` key, sourced to the
    // override set — never `delete`'s pathway, never a value shadow of
    // the drawn field itself (AC: no conflation).
    let cat = Catalog::merge(&[&p], &[&s]).unwrap();
    let fp = &cat.get("body").unwrap().field_provenance["suppress"];
    assert_eq!(
        fp.source,
        SourceRef::Override {
            source: "scn".into(),
            phase: OverridePhase::Scenario
        }
    );
    assert_eq!(
        fp.shadows,
        vec![Shadow {
            value: ProvValue::Unset,
            source: SourceRef::Pack { id: "test".into() }
        }]
    );
}

#[test]
fn suppress_inherits_whole_value_like_every_field() {
    let (base_id, base_ron, _) = archetype_bases()[1];
    // The base is abstract, so hang the suppression on a concrete middle
    // record and inherit from it.
    let mid = format!(
        r#"BodyRecipe(( id: "mid", name: "Mid", parent: "{base_id}", surface_seed: 42,
                suppress: ["bond_albedo"], bond_albedo: 0.2 )),"#
    );
    let child = r#"BodyRecipe(( id: "body", name: "Body", parent: "mid" )),"#;
    let p = pack(&format!("{base_ron}{mid}{child}"));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    // The child inherits list + scalar together and resolves identically
    // to authoring both directly.
    assert_eq!(
        resolved_body(&cat, "body").fluid_medium,
        shaped_body(
            base_ron,
            base_id,
            r#"suppress: ["bond_albedo"], bond_albedo: 0.2,"#
        )
        .fluid_medium
    );
    // A child declaring its OWN suppress list replaces the parent's
    // whole-value (the uniform field rule) — the still-inherited albedo
    // scalar is then no longer admitted, and the wall says so loudly
    // rather than half-merging the two lists.
    let child2 = r#"BodyRecipe(( id: "body2", name: "Body2", parent: "mid",
            suppress: ["greenhouse_delta_t"], greenhouse_delta_t: 10.0 )),"#;
    let p2 = pack(&format!("{base_ron}{mid}{child2}"));
    match Catalog::merge(&[&p2], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!(id, "body2");
            assert_eq!(field, "bond_albedo");
        }
        other => panic!("expected InapplicableField(bond_albedo), got {other:?}"),
    }
}

#[test]
fn suppress_twice_is_idempotent() {
    // Plan edge case: marking an already-suppressed field (authored + op,
    // with a duplicated authored entry for good measure) is one marker,
    // no error, and both sources stay visible in the ledger chain.
    let (base_id, base_ron, _) = archetype_bases()[1];
    let p = pack(&format!(
        "{base_ron}{}",
        shaped_child(
            base_id,
            r#"suppress: ["bond_albedo", "bond_albedo"], bond_albedo: 0.2,"#
        )
    ));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("body"), field: "bond_albedo", op: Suppress ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&s]).unwrap();
    assert_eq!(
        resolved_body(&cat, "body"),
        shaped_body(
            base_ron,
            base_id,
            r#"suppress: ["bond_albedo"], bond_albedo: 0.2,"#
        )
    );
    // The redundant op still ledgers: the pack-authored list is the
    // shadow, the override set is the current source.
    let fp = &cat.get("body").unwrap().field_provenance["suppress"];
    assert_eq!(
        fp.source,
        SourceRef::Override {
            source: "scn".into(),
            phase: OverridePhase::Scenario
        }
    );
    assert_eq!(
        fp.shadows,
        vec![Shadow {
            value: ProvValue::List(vec!["bond_albedo".into(), "bond_albedo".into()]),
            source: SourceRef::Pack { id: "test".into() }
        }]
    );
}

#[test]
fn suppress_misuse_is_loud_and_typed() {
    let (base_id, base_ron, _) = archetype_bases()[1];
    let (moon_id, moon_ron, _) = archetype_bases()[0];
    // (a) A fixed recipe has no generator to veto.
    let fixed = pack(&derive_recipe(r#"suppress: ["bond_albedo"],"#));
    match Catalog::merge(&[&fixed], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("d1", "suppress"));
        }
        other => panic!("(a) expected InapplicableField(suppress), got {other:?}"),
    }
    // (b) The shape never draws it (recipe-authored path).
    let p = pack(&format!(
        "{moon_ron}{}",
        shaped_child(
            moon_id,
            r#"suppress: ["ocean_temperature"], ocean_temperature: 280.0,"#
        )
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("body", "ocean_temperature"));
        }
        other => panic!("(b) expected InapplicableField(ocean_temperature), got {other:?}"),
    }
    // (c) Not a drawn field anywhere: derived quantities are not
    // suppressible (design I2) — recipe-authored path.
    let p = pack(&format!(
        "{base_ron}{}",
        shaped_child(base_id, r#"suppress: ["mu"],"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::NotSuppressible { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("body", "mu"));
        }
        other => panic!("(c) expected NotSuppressible(mu), got {other:?}"),
    }
    // (d) Same refusal at ladder time.
    let p = pack(&format!("{base_ron}{}", shaped_child(base_id, "")));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("body"), field: "mu", op: Suppress ),"#,
    );
    match Catalog::merge(&[&p], &[&s]) {
        Err(ContentError::NotSuppressible { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("body", "mu"));
        }
        other => panic!("(d) expected NotSuppressible(mu), got {other:?}"),
    }
    // (e) Suppress aimed at a kind with no generator at all.
    let p = pack(&format!(
        "{base_ron}{}Resource(( id: \"fuel\", density: 800.0 )),",
        shaped_child(base_id, "")
    ));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "bond_albedo", op: Suppress ),"#,
    );
    match Catalog::merge(&[&p], &[&s]) {
        Err(ContentError::UnknownField { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("fuel", "bond_albedo"));
        }
        other => panic!("(e) expected UnknownField, got {other:?}"),
    }
    // (f) Suppressed with no explicit source: the scalar is now required.
    let p = pack(&format!(
        "{base_ron}{}",
        shaped_child(base_id, r#"suppress: ["bond_albedo"],"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!((id.as_str(), field), ("body", "bond_albedo"));
        }
        other => panic!("(f) expected MissingField(bond_albedo), got {other:?}"),
    }
    // (g) The explicit scalar obeys the band domain — one albedo domain
    // across every arm (WI 889/893 posture).
    let p = pack(&format!(
        "{base_ron}{}",
        shaped_child(base_id, r#"suppress: ["bond_albedo"], bond_albedo: 1.0,"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!((id.as_str(), field), ("body", "bond_albedo"));
        }
        other => panic!("(g) expected UnphysicalValue(bond_albedo), got {other:?}"),
    }
    // (h) A scalar with NO matching suppress stays exactly as loud as
    // WI 884 left it — presence never implies suppression (design I4).
    let p = pack(&format!(
        "{base_ron}{}",
        shaped_child(base_id, r#"bond_albedo: 0.3,"#)
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("body", "bond_albedo"));
        }
        other => panic!("(h) expected InapplicableField(bond_albedo), got {other:?}"),
    }
    // (i) The suppress list itself is not a generic op target: the
    // dedicated op is the only ladder spelling (no delete conflation).
    let p = pack(&format!("{base_ron}{}", shaped_child(base_id, "")));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("body"), field: "suppress", op: Extend(["bond_albedo"]) ),"#,
    );
    match Catalog::merge(&[&p], &[&s]) {
        Err(ContentError::TypeMismatch { record, field, op }) => {
            assert_eq!(
                (record.as_str(), field.as_str(), op),
                ("body", "suppress", "extend")
            );
        }
        other => panic!("(i) expected TypeMismatch(suppress/extend), got {other:?}"),
    }
}

#[test]
fn fixed_recipe_derives_medium_from_independents() {
    let p = pack(&derive_recipe(""));
    let m = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1").fluid_medium;
    // Bit-exact against the relations (validate runs the same functions on
    // the same inputs).
    let g = crate::body_derive::surface_gravity(4.0e14, 6.0e6);
    let t = crate::body_derive::surface_temperature(
        crate::body_derive::equilibrium_temperature(1361.0, 0.3),
        33.0,
    );
    assert_eq!(m.gravity, g);
    assert_eq!(m.atmosphere_temperature, t);
    assert!(t > OCEAN_FREEZE_THRESHOLD_K, "fixture must not gate");
    assert_eq!(
        m.atmosphere_surface_density,
        crate::body_derive::atmosphere_surface_density(100_000.0, 0.029, t)
    );
    assert_eq!(
        m.atmosphere_scale_height,
        crate::body_derive::scale_height(t, 0.029, g)
    );
    // Ocean pressure derives by continuity; independents pass through.
    assert_eq!(m.ocean_surface_pressure, 100_000.0);
    assert_eq!(m.ocean_surface_density, 1_000.0);
    assert_eq!(m.ocean_temperature, 285.0);
}

/// WI 891 (parked decision (b), settled): the authored Num seed is
/// validated at its u64 cast — negative, fractional, and beyond-2^53
/// values are loud, never silently saturated/truncated/imprecise. The
/// ceiling itself (2^53, exactly representable) is allowed.
#[test]
fn unphysical_surface_seeds_are_loud() {
    let recipe = |seed: &str| {
        format!(
            r#"BodyRecipe(( id: "s1", name: "S1",
                    mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                    atmosphere_surface_pressure: 100000.0,
                    nominal_insolation: 1361.0, bond_albedo: 0.3, greenhouse_delta_t: 33.0,
                    mean_molar_mass: 0.029,
                    ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                    ocean_temperature: 285.0, surface_seed: {seed} )),"#
        )
    };
    for bad in ["-1", "1.5", "9007199254740994"] {
        let p = pack(&recipe(bad));
        match Catalog::merge(&[&p], &[]) {
            Err(ContentError::UnphysicalValue { id, field }) => {
                assert_eq!(id, "s1");
                assert_eq!(field, "surface_seed");
            }
            other => panic!("seed {bad}: expected UnphysicalValue, got {other:?}"),
        }
    }
    let ceiling = pack(&recipe("9007199254740992"));
    let cat = Catalog::merge(&[&ceiling], &[]).expect("2^53 exactly is allowed");
    assert_eq!(resolved_body(&cat, "s1").surface.seed, 1u64 << 53);
}

#[test]
fn derivation_is_deterministic() {
    let p = pack(&derive_recipe(""));
    let a = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1");
    let b = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1");
    assert_eq!(a, b, "same recipe ⇒ bit-identical derived body");
}

#[test]
fn pins_win_and_chain_through_derivation() {
    // Pin gravity and temperature; density/scale-height must derive from
    // the *effective* (pinned) upstream values — pin precedence composes
    // through the relation chain.
    let p = pack(&derive_recipe(
        "gravity: 5.0, atmosphere_temperature: 280.0,",
    ));
    let m = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1").fluid_medium;
    assert_eq!(m.gravity, 5.0);
    assert_eq!(m.atmosphere_temperature, 280.0);
    assert_eq!(
        m.atmosphere_scale_height,
        crate::body_derive::scale_height(280.0, 0.029, 5.0)
    );

    // A ladder op on a pin is a re-pin, provenance-tracked; the chain
    // re-flows from the new pin.
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("d1"), field: "gravity", op: Multiply(2.0) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    let m2 = resolved_body(&cat, "d1").fluid_medium;
    assert_eq!(m2.gravity, 10.0);
    assert_eq!(
        m2.atmosphere_scale_height,
        crate::body_derive::scale_height(280.0, 0.029, 10.0)
    );
    let fp = &cat.get("d1").unwrap().field_provenance["gravity"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(5.0));
}

#[test]
fn derivation_missing_inputs_are_loud() {
    // No temperature pin and an incomplete insolation chain: the error
    // names the missing *input* (more actionable than the derived field).
    let p = pack(
        r#"BodyRecipe(( id: "d1", name: "D1",
                mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                atmosphere_surface_pressure: 100000.0,
                nominal_insolation: 1361.0, greenhouse_delta_t: 33.0,
                mean_molar_mass: 0.029,
                ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                ocean_temperature: 285.0, surface_seed: 7 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!(id, "d1");
            assert_eq!(field, "bond_albedo");
        }
        other => panic!("expected MissingField, got {other:?}"),
    }
}

#[test]
fn unphysical_derivation_inputs_are_loud() {
    // A bond albedo above 1 would put a negative number under the fourth
    // root — rejected before any relation runs.
    let p = pack(
        r#"BodyRecipe(( id: "d1", name: "D1",
                mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                atmosphere_surface_pressure: 100000.0,
                nominal_insolation: 1361.0, bond_albedo: 1.5, greenhouse_delta_t: 33.0,
                mean_molar_mass: 0.029,
                ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                ocean_temperature: 285.0, surface_seed: 7 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!(id, "d1");
            assert_eq!(field, "bond_albedo");
        }
        other => panic!("expected UnphysicalValue, got {other:?}"),
    }
}

#[test]
fn fixed_albedo_domain_is_half_open_like_the_bands() {
    // WI 893: both resolve arms share one albedo domain, `[0, 1)`. The
    // fixture varies only the thermal fields; everything else is valid.
    let recipe = |thermal: &str| {
        pack(&format!(
            r#"BodyRecipe(( id: "d1", name: "D1",
                    mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                    atmosphere_surface_pressure: 100000.0,
                    nominal_insolation: 1361.0, {thermal} greenhouse_delta_t: 33.0,
                    mean_molar_mass: 0.029,
                    ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                    ocean_temperature: 285.0, surface_seed: 7 )),"#
        ))
    };
    // Exactly 1.0 on the derive path: refused loudly, naming the input —
    // not a silent T_eq = 0 K body (band parity: the shaped arm already
    // refuses any bound touching 1.0).
    match Catalog::merge(&[&recipe("bond_albedo: 1.0,")], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!(id, "d1");
            assert_eq!(field, "bond_albedo");
        }
        other => panic!("expected UnphysicalValue(bond_albedo), got {other:?}"),
    }
    // Just inside the boundary: resolves as before (the domain is
    // half-open at exactly 1.0, nothing below it moved).
    Catalog::merge(&[&recipe("bond_albedo: 0.999,")], &[]).expect("albedo just below 1 resolves");
    // A pinned temperature short-circuits the derivation, so the unused
    // albedo is never consumed — the WI 886 posture, preserved.
    Catalog::merge(
        &[&recipe("bond_albedo: 1.0, atmosphere_temperature: 285.0,")],
        &[],
    )
    .expect("pinned T_surf never consumes the albedo");
}

#[test]
fn fixed_greenhouse_domain_is_nonnegative_like_the_bands() {
    // WI 895: the thermal trio's last unguarded input. All three ΔT
    // doors (bands, suppressed scalar, fixed arm) share one domain:
    // finite, ≥ 0 — greenhouse is *warming* above equilibrium.
    let recipe = |thermal: &str| {
        pack(&format!(
            r#"BodyRecipe(( id: "d1", name: "D1",
                    mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                    atmosphere_surface_pressure: 100000.0,
                    nominal_insolation: 1361.0, bond_albedo: 0.3, {thermal}
                    mean_molar_mass: 0.029,
                    ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                    ocean_temperature: 285.0, surface_seed: 7 )),"#
        ))
    };
    // Negative and non-finite on the derive path: refused loudly,
    // naming the input — not a silently sub-equilibrium body.
    for bad in ["greenhouse_delta_t: -10.0,", "greenhouse_delta_t: inf,"] {
        match Catalog::merge(&[&recipe(bad)], &[]) {
            Err(ContentError::UnphysicalValue { id, field }) => {
                assert_eq!(id, "d1");
                assert_eq!(field, "greenhouse_delta_t");
            }
            other => panic!("{bad}: expected UnphysicalValue, got {other:?}"),
        }
    }
    // The zero boundary is legal — no greenhouse means T_surf = T_eq
    // bit-exactly (the airless posture, shared with the Moon arm).
    let cat = Catalog::merge(&[&recipe("greenhouse_delta_t: 0.0,")], &[])
        .expect("zero greenhouse resolves");
    assert_eq!(
        resolved_body(&cat, "d1")
            .fluid_medium
            .atmosphere_temperature,
        body_derive::equilibrium_temperature(1361.0, 0.3)
    );
    // A pinned temperature short-circuits the derivation, so the unused
    // ΔT is never consumed — the WI 886 posture, preserved.
    Catalog::merge(
        &[&recipe(
            "greenhouse_delta_t: -5.0, atmosphere_temperature: 285.0,",
        )],
        &[],
    )
    .expect("pinned T_surf never consumes the greenhouse delta");
}

#[test]
fn ocean_gating_zeroes_the_trio() {
    // Frozen (pinned T at/below the freeze point): the ocean trio zeroes —
    // even a *pinned* ocean pressure (gating is a presence decision and
    // applies last) — while temperatures stay.
    let p = pack(&derive_recipe(
        "atmosphere_temperature: 200.0, ocean_surface_pressure: 100000.0,",
    ));
    let m = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1").fluid_medium;
    assert_eq!(m.ocean_surface_density, 0.0);
    assert_eq!(m.ocean_surface_pressure, 0.0);
    assert_eq!(m.ocean_density_gradient, 0.0);
    assert_eq!(m.ocean_temperature, 285.0);

    // The WI-875 classifier offset is presentation-only: a warm medium
    // with a cold offset keeps its ocean (the ice-age contract).
    let p = pack(&derive_recipe(
        "atmosphere_temperature: 288.15, surface_temperature_offset: -40.15,",
    ));
    let m = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1").fluid_medium;
    assert_eq!(m.ocean_surface_density, 1_000.0);

    // Airless (P₀ = 0): the skeleton (density 0, placeholder scale height)
    // plus a gated-off ocean; no molar mass or insolation chain needed
    // when the remaining derived fields are pinned or skeleton-supplied.
    let p = pack(
        r#"BodyRecipe(( id: "d1", name: "D1",
                mu: 4.0e14, radius: 6.0e6, rotation_period: 86400.0,
                atmosphere_surface_pressure: 0.0, atmosphere_temperature: 200.0,
                ocean_surface_density: 1000.0, ocean_density_gradient: 0.0,
                ocean_temperature: 200.0, surface_seed: 7 )),"#,
    );
    let m = resolved_body(&Catalog::merge(&[&p], &[]).unwrap(), "d1").fluid_medium;
    assert_eq!(m.atmosphere_surface_density, 0.0);
    assert_eq!(m.atmosphere_scale_height, 1.0);
    assert_eq!(m.ocean_surface_density, 0.0);
    assert_eq!(m.ocean_surface_pressure, 0.0);
}

#[test]
fn derivation_inputs_inapplicable_on_shaped() {
    let p = pack(
        r#"BodyRecipe(( id: "r1", name: "R1", shape: moon, surface_seed: 1,
                nominal_insolation: 1361.0,
                radius_min: 2.0e5, radius_max: 2.0e6, gravity_min: 0.5, gravity_max: 3.0,
                rotation_period_min: 20000.0, rotation_period_max: 200000.0 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!(id, "r1");
            assert_eq!(field, "nominal_insolation");
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
}

#[test]
fn extend_on_unset_with_parent_errors() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("v"), field: "tags", op: Extend(["x"]) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&s]),
        Err(ContentError::UnsetField { .. })
    ));
}

#[test]
fn structural_and_unknown_fields_rejected() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let structural = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("v"), field: "parent", op: Set(Text("engine_base")) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&structural]),
        Err(ContentError::StructuralField { .. })
    ));
    let unknown = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("v"), field: "warp_factor", op: Set(Number(9.0)) ),"#,
    );
    match Catalog::merge(&[&p], &[&unknown]) {
        Err(ContentError::UnknownField { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("v", "warp_factor"));
        }
        other => panic!("expected UnknownField, got {other:?}"),
    }
}

#[test]
fn type_mismatches_rejected() {
    let p = pack(r#"Resource(( id: "fuel", density: 800.0, tradable: true )),"#);
    let mul_bool = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "tradable", op: Multiply(2.0) ),"#,
    );
    match Catalog::merge(&[&p], &[&mul_bool]) {
        Err(ContentError::TypeMismatch { field, op, .. }) => {
            assert_eq!((field.as_str(), op), ("tradable", "multiply"));
        }
        other => panic!("expected TypeMismatch, got {other:?}"),
    }
    let set_wrong = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("fuel"), field: "density", op: Set(Bool(true)) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&set_wrong]),
        Err(ContentError::TypeMismatch { .. })
    ));
}

#[test]
fn selectors_by_kind_and_by_base() {
    let p = pack(&format!(
        "{}{}Device(( id: \"w\", parent: \"engine_base\", density: 1.0, max_mass_flow: 2.0 )),
             Resource(( id: \"fuel\", density: 800.0 )),",
        engine_base(),
        engine_variant()
    ));
    // By base: both inheritors get the tag (base excluded, kind-wide not touched).
    let by_base = override_set(
        "patch",
        "Patch",
        "",
        r#"( target: Base("engine_base"), field: "tags", op: Set(List(["engine"])) ),"#,
    );
    // By kind: every resource (one) gets a density bump.
    let by_kind = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Kind(Resource), field: "density", op: Multiply(1.25) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&by_base, &by_kind]).unwrap();
    for id in ["v", "w"] {
        match &cat.get(id).unwrap().record {
            Record::Device(d) => assert_eq!(d.tags, vec!["engine"]),
            other => panic!("expected device, got {other:?}"),
        }
    }
    match &cat.get("fuel").unwrap().record {
        Record::Resource(r) => assert_eq!(r.density, Some(1000.0)),
        other => panic!("expected resource, got {other:?}"),
    }
    // Zero-match by-kind is legal.
    let zero = override_set(
        "house",
        "Local",
        "",
        r#"( target: Kind(Body), field: "tags", op: Set(List(["x"])) ),"#,
    );
    assert!(Catalog::merge(&[&p], &[&zero]).is_ok());
}

#[test]
fn unknown_targets_rejected() {
    let p = pack(engine_base());
    for target in [r#"Id("ghost")"#, r#"Base("ghost")"#] {
        let s = override_set(
            "scn",
            "Scenario",
            "",
            &format!(r#"( target: {target}, field: "tags", op: Set(List([])) ),"#),
        );
        assert!(matches!(
            Catalog::merge(&[&p], &[&s]),
            Err(ContentError::UnknownTarget { .. })
        ));
    }
}

#[test]
fn source_errors_rejected() {
    let p1 = pack_named("alpha", "", "");
    // Duplicate source id (pack vs override set).
    let s_dup = override_set("alpha", "Scenario", "", "");
    assert!(matches!(
        Catalog::merge(&[&p1], &[&s_dup]),
        Err(ContentError::DuplicateSource { .. })
    ));
    // Duplicate pack id (pack vs pack) — refused by the same one-namespace
    // check before any record collection, never last-wins; the carried id
    // names the collision (WI 900). Record ids are distinct so the failure
    // can only come from the source-id check, not `DuplicateId`.
    let dup_a = pack_named("alpha", "", r#"Resource(( id: "ore_a" )),"#);
    let dup_b = pack_named("alpha", "", r#"Resource(( id: "ore_b" )),"#);
    match Catalog::merge(&[&dup_a, &dup_b], &[]) {
        Err(ContentError::DuplicateSource { id }) => assert_eq!(id, "alpha"),
        other => panic!("expected DuplicateSource, got {other:?}"),
    }
    // Duplicate record definition across packs.
    let pa = pack_named("alpha", "", r#"Resource(( id: "fuel" )),"#);
    let pb = pack_named("beta", "", r#"Resource(( id: "fuel" )),"#);
    assert!(matches!(
        Catalog::merge(&[&pa, &pb], &[]),
        Err(ContentError::DuplicateId { .. })
    ));
    // Unknown + cyclic dependencies.
    let p_unknown = pack_named("gamma", "depends: [\"ghost\"],", "");
    assert!(matches!(
        Catalog::merge(&[&p_unknown], &[]),
        Err(ContentError::UnknownDependency { .. })
    ));
    let c1 = pack_named("c1", "depends: [\"c2\"],", "");
    let c2 = pack_named("c2", "depends: [\"c1\"],", "");
    assert!(matches!(
        Catalog::merge(&[&c1, &c2], &[]),
        Err(ContentError::DependencyCycle { .. })
    ));
}

#[test]
fn shipped_example_scenario_applies_over_core() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
    let core = std::fs::read_to_string(root.join("packs/core.ron")).unwrap();
    let scn = std::fs::read_to_string(root.join("overrides/example-scenario.ron")).unwrap();
    let cat = Catalog::merge(&[&core], &[&scn]).expect("shipped composition merges");
    // 3200 × 0.9, re-flowed through the abstract base to the variant.
    assert_eq!(engine_ev(&cat, "lf_engine_small"), 3200.0 * 0.9);
    match &cat.get("liquid_fuel").unwrap().record {
        Record::Resource(r) => assert_eq!(r.tags, vec!["starter"]),
        other => panic!("expected resource, got {other:?}"),
    }
    assert_eq!(cat.sources, vec!["core", "example-scenario"]);
}

// ------------------------------------------------------------------
// WI 549 — settings stage, physical-truth seam, detectors.
// ------------------------------------------------------------------

/// A minimal settings document.
fn settings_doc(id: &str, scalars: &str) -> String {
    format!("(format: 2, id: \"{id}\", scalars: [{scalars}])")
}

#[test]
fn scalar_factor_must_be_finite_and_positive() {
    // WI 550: ×0, negatives, and non-finite factors are rejected at
    // freeze with the scalar named — a multiply-only grammar cannot
    // express them as a physical modification.
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    for factor in ["0.0", "-0.5", "inf", "NaN"] {
        let s = settings_doc(
            "bal",
            &format!(
                r#"( name: "eff", factor: {factor}, target: Id("engine_base"), field: "exhaust_velocity" ),"#
            ),
        );
        match Catalog::compose(&[&p], &[&s], &[]) {
            Err(ContentError::InvalidScalarFactor { name, .. }) => assert_eq!(name, "eff"),
            other => panic!("factor {factor}: expected InvalidScalarFactor, got {other:?}"),
        }
    }
}

#[test]
fn scalar_rationale_surfaces_on_the_frozen_setting() {
    // WI 550: the authored rationale rides the frozen setting (the
    // telemetry trust line beside "real × modifier"); absent = None.
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = settings_doc(
        "bal",
        r#"( name: "eff", factor: 0.5, target: Id("engine_base"), field: "exhaust_velocity",
                 rationale: Some("engines simplified; orbits are the lesson") ),
               ( name: "plain", factor: 2.0, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    let cat = Catalog::compose(&[&p], &[&s], &[]).unwrap();
    let eff = cat.settings.get("eff").unwrap();
    assert_eq!(eff.factor, 0.5);
    assert_eq!(
        eff.rationale.as_deref(),
        Some("engines simplified; orbits are the lesson")
    );
    assert_eq!(cat.settings.get("plain").unwrap().rationale, None);
    // Both scalars multiply the same field — distinct names stack.
    assert_eq!(engine_ev(&cat, "v"), 3200.0 * 0.5 * 2.0);
}

#[test]
fn scalar_bakes_at_merge_with_frozen_set_and_provenance() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = settings_doc(
        "bal",
        r#"( name: "fuel_efficiency", factor: 0.7, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    let cat = Catalog::compose(&[&p], &[&s], &[]).unwrap();
    // Baked into the resolved physical value, re-flowed to the variant;
    // the sim-facing record carries no scalar anywhere.
    assert_eq!(engine_ev(&cat, "v"), 3200.0 * 0.7);
    // Frozen set exposed by name.
    assert_eq!(
        cat.settings.get("fuel_efficiency").map(|s| s.factor),
        Some(0.7)
    );
    // Provenance: winning source names document + scalar; shadow holds
    // the authored physical value (real × modifier for telemetry).
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    assert_eq!(
        fp.source,
        SourceRef::Setting {
            source: "bal".into(),
            scalar: "fuel_efficiency".into()
        }
    );
    assert_eq!(fp.shadows[0].value, ProvValue::Number(3200.0));
    assert_eq!(fp.shadows[0].source, SourceRef::Pack { id: "test".into() });
    // Settings resolve before packs in the ladder listing.
    assert_eq!(cat.sources, vec!["bal", "test"]);
}

#[test]
fn stacked_scalars_multiply_cumulatively_with_chain() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = settings_doc(
        "bal",
        r#"( name: "a", factor: 0.5, target: Id("engine_base"), field: "exhaust_velocity" ),
               ( name: "b", factor: 0.5, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    let cat = Catalog::compose(&[&p], &[&s], &[]).unwrap();
    assert_eq!(engine_ev(&cat, "v"), 3200.0 * 0.25);
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    // Newest displaced first: a's product (1600), then the authored 3200.
    assert_eq!(fp.shadows.len(), 2);
    assert_eq!(fp.shadows[0].value, ProvValue::Number(1600.0));
    assert_eq!(fp.shadows[1].value, ProvValue::Number(3200.0));
}

#[test]
fn scalars_apply_before_override_phases() {
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = settings_doc(
        "bal",
        r#"( name: "eff", factor: 0.5, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    // A local override multiplies the already-scaled value.
    let local = override_set(
        "house",
        "Local",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Multiply(2.0) ),"#,
    );
    let cat = Catalog::compose(&[&p], &[&s], &[&local]).unwrap();
    assert_eq!(engine_ev(&cat, "v"), 3200.0); // 3200 × 0.5 × 2.0
    let fp = &cat.get("v").unwrap().field_provenance["exhaust_velocity"];
    assert_eq!(
        fp.source,
        SourceRef::Override {
            source: "house".into(),
            phase: OverridePhase::Local
        }
    );
    assert_eq!(fp.shadows[0].value, ProvValue::Number(1600.0));
    assert!(matches!(fp.shadows[0].source, SourceRef::Setting { .. }));
}

#[test]
fn seam_violation_scalar_cannot_originate() {
    // The variant's exhaust velocity is unset (flows from the base) — a
    // scalar bound to it would originate, not modify.
    let p = pack(&format!("{}{}", engine_base(), engine_variant()));
    let s = settings_doc(
        "bal",
        r#"( name: "eff", factor: 0.7, target: Id("v"), field: "exhaust_velocity" ),"#,
    );
    match Catalog::compose(&[&p], &[&s], &[]) {
        Err(ContentError::SeamViolation {
            scalar,
            record,
            field,
        }) => {
            assert_eq!(
                (scalar.as_str(), record.as_str(), field.as_str()),
                ("eff", "v", "exhaust_velocity")
            );
        }
        other => panic!("expected SeamViolation, got {other:?}"),
    }
}

#[test]
fn duplicate_scalar_name_rejected_across_documents() {
    let p = pack(engine_base());
    let s1 = settings_doc(
        "bal_a",
        r#"( name: "eff", factor: 0.7, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    let s2 = settings_doc(
        "bal_b",
        r#"( name: "eff", factor: 0.9, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    match Catalog::compose(&[&p], &[&s1, &s2], &[]) {
        Err(ContentError::DuplicateScalar { name }) => assert_eq!(name, "eff"),
        other => panic!("expected DuplicateScalar, got {other:?}"),
    }
}

#[test]
fn scalar_bindings_validate_like_overrides() {
    let p = pack(engine_base());
    let ghost = settings_doc(
        "bal",
        r#"( name: "eff", factor: 0.7, target: Id("ghost"), field: "exhaust_velocity" ),"#,
    );
    assert!(matches!(
        Catalog::compose(&[&p], &[&ghost], &[]),
        Err(ContentError::UnknownTarget { .. })
    ));
    let bad_field = settings_doc(
        "bal",
        r#"( name: "eff", factor: 0.7, target: Id("engine_base"), field: "warp_factor" ),"#,
    );
    assert!(matches!(
        Catalog::compose(&[&p], &[&bad_field], &[]),
        Err(ContentError::UnknownField { .. })
    ));
}

#[test]
fn unresolved_body_reference_detector() {
    use std::collections::BTreeSet;
    let p = pack(r#"Body(( id: "start_moon", body: "training-moon" )),"#);
    let cat = Catalog::from_ron_str(&p).unwrap();
    let known: BTreeSet<String> = ["training-moon".to_string()].into();
    assert!(cat.validate_body_refs(&known).is_ok());
    let empty = BTreeSet::new();
    match cat.validate_body_refs(&empty) {
        Err(ContentError::UnresolvedReference { record, reference }) => {
            assert_eq!(
                (record.as_str(), reference.as_str()),
                ("start_moon", "training-moon")
            );
        }
        other => panic!("expected UnresolvedReference, got {other:?}"),
    }
}

#[test]
fn compose_is_deterministic_under_input_permutation() {
    let p1 = pack_named("alpha", "", engine_base());
    let p2 = pack_named("beta", "depends: [\"alpha\"],", engine_variant());
    let s1 = settings_doc(
        "bal_a",
        r#"( name: "eff", factor: 0.9, target: Id("engine_base"), field: "exhaust_velocity" ),"#,
    );
    let s2 = settings_doc(
        "bal_b",
        r#"( name: "dens", factor: 1.1, target: Id("v"), field: "density" ),"#,
    );
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("engine_base"), field: "exhaust_velocity", op: Multiply(2.0) ),"#,
    );
    let a = Catalog::compose(&[&p1, &p2], &[&s1, &s2], &[&ov]).unwrap();
    let b = Catalog::compose(&[&p2, &p1], &[&s2, &s1], &[&ov]).unwrap();
    assert_eq!(a, b);
    assert_eq!(a.sources, vec!["bal_a", "bal_b", "alpha", "beta", "scn"]);
}

#[test]
fn shipped_example_settings_composes_over_core() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
    let core = std::fs::read_to_string(root.join("packs/core.ron")).unwrap();
    let bal = std::fs::read_to_string(root.join("settings/example-settings.ron")).unwrap();
    let scn = std::fs::read_to_string(root.join("overrides/example-scenario.ron")).unwrap();
    let cat = Catalog::compose(&[&core], &[&bal], &[&scn]).expect("full composition merges");
    // 3200 × 0.85 (settings bake) × 0.9 (scenario multiply), via the base.
    assert_eq!(engine_ev(&cat, "lf_engine_small"), 3200.0 * 0.85 * 0.9);
    assert_eq!(
        cat.settings.get("engine_efficiency").map(|s| s.factor),
        Some(0.85)
    );
    assert_eq!(
        cat.sources,
        vec!["example-settings", "core", "example-scenario"]
    );
}

// --- WI 943: the stellar record kind ---

fn resolved_star(cat: &Catalog, id: &str) -> StarRecord {
    match &cat.get(id).unwrap().record {
        Record::Star(s) => s.clone(),
        other => panic!("expected star record, got {other:?}"),
    }
}

fn sol_star() -> &'static str {
    r#"Star(( id: "sol-test", name: "Sol", mass: 1.0, age: 4.6, metallicity: 0.0 )),"#
}

/// An abstract stellar base with bands (G-class-shaped numbers).
fn star_band_base() -> &'static str {
    r#"Star(( id: "class_g", abstract: true, name: "G Class",
            mass_min: 0.8, mass_max: 1.05,
            age_min: 0.5, age_max: 8.0,
            metallicity_min: -0.4, metallicity_max: 0.3 )),"#
}

#[test]
fn fixed_star_derives_by_the_relations_and_is_bit_deterministic() {
    let p = pack(sol_star());
    let a = resolved_star(&Catalog::merge(&[&p], &[]).unwrap(), "sol-test");
    let b = resolved_star(&Catalog::merge(&[&p], &[]).unwrap(), "sol-test");
    assert_eq!(a, b, "same pack => bit-identical resolved star");
    let s = &a.star;
    assert_eq!(s.luminosity, crate::star_derive::luminosity_from_mass(1.0));
    assert_eq!(s.radius, crate::star_derive::radius_from_mass(1.0));
    assert_eq!(
        s.effective_temperature,
        crate::star_derive::effective_temperature(s.luminosity, s.radius)
    );
    assert_eq!(
        s.main_sequence_lifetime,
        crate::star_derive::main_sequence_lifetime(1.0, s.luminosity)
    );
    assert_eq!(s.stage, StellarStage::MainSequence);
    assert!((s.habitable_zone_inner - 0.9535).abs() <= 0.01);
    assert!((s.habitable_zone_outer - 1.3736).abs() <= 0.01);
    assert_eq!(s.seed, None, "fixed records carry no seed");
    assert!(a.bands.is_none(), "fixed records retain no bands");
}

#[test]
fn stellar_abstract_base_flows_bands_to_a_seeded_child() {
    let child = r#"Star(( id: "g1", parent: "class_g", seed: 7 )),"#;
    let p = pack(&format!("{}{child}", star_band_base()));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    // The base is an inheritance target, not content.
    assert!(cat.get("class_g").is_none(), "abstract base not in catalog");
    let g1 = resolved_star(&cat, "g1");
    let s = &g1.star;
    assert_eq!(s.seed, Some(7));
    assert!((0.8..1.05).contains(&s.mass), "mass {} in band", s.mass);
    assert!((0.5..8.0).contains(&s.age), "age {} in band", s.age);
    assert!(
        (-0.4..0.3).contains(&s.metallicity),
        "metallicity {} in band",
        s.metallicity
    );
    // The draws are the pinned star/<field> streams, and derivation ran
    // on them exactly as on fixed independents (one physics).
    assert_eq!(s.mass, bodygen::star_field_draw(7, "mass", (0.8, 1.05)));
    assert_eq!(
        s.luminosity,
        crate::star_derive::luminosity_from_mass(s.mass)
    );
    // Retained bands are the ladder-resolved ones (the slice-5 seam), and
    // resampling at the record's own seed reproduces the record.
    assert_eq!(
        g1.bands,
        Some(StarBands {
            mass: (0.8, 1.05),
            age: (0.5, 8.0),
            metallicity: (-0.4, 0.3),
        })
    );
    assert_eq!(g1.resample(7).as_ref(), Some(&g1.star));
    assert_ne!(g1.resample(8).as_ref(), Some(&g1.star));
}

#[test]
fn star_body_cross_kind_parents_are_kind_mismatched() {
    // A star naming a BodyRecipe parent…
    let p = pack(&format!(
        "{}{}",
        earthlike_recipe(),
        r#"Star(( id: "s1", parent: "earthlike", seed: 1 )),"#
    ));
    assert!(matches!(
        Catalog::merge(&[&p], &[]),
        Err(ContentError::KindMismatch { .. })
    ));
    // …and vice versa.
    let p = pack(&format!(
        "{}{}",
        star_band_base(),
        r#"BodyRecipe(( id: "b1", parent: "class_g", surface_seed: 1 )),"#
    ));
    assert!(matches!(
        Catalog::merge(&[&p], &[]),
        Err(ContentError::KindMismatch { .. })
    ));
}

#[test]
fn multiply_on_mass_min_targeting_kind_star_moves_every_band_with_provenance() {
    // Kind(Star) over concrete band-owning records: every band moves and
    // the displaced values are shadowed. (An inheriting child with no own
    // bound is the existing `UnsetField` guidance — reach it through its
    // base, covered below — exactly the body ladder's semantics.)
    let k = r#"Star(( id: "k", name: "K", seed: 5,
            mass_min: 0.5, mass_max: 0.8,
            age_min: 0.5, age_max: 8.0,
            metallicity_min: -0.4, metallicity_max: 0.3 )),"#;
    let g = r#"Star(( id: "g", name: "G", seed: 5,
            mass_min: 0.9, mass_max: 1.05,
            age_min: 0.5, age_max: 8.0,
            metallicity_min: -0.4, metallicity_max: 0.3 )),"#;
    let p = pack(&format!("{k}{g}"));
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Kind(Star), field: "mass_min", op: Multiply(0.5) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    assert_eq!(resolved_star(&cat, "k").bands.unwrap().mass, (0.25, 0.8));
    assert_eq!(resolved_star(&cat, "g").bands.unwrap().mass, (0.45, 1.05));
    let fp = &cat.get("g").unwrap().field_provenance["mass_min"];
    assert!(matches!(&fp.source, SourceRef::Override { source, .. } if source == "scn"));
    assert_eq!(fp.shadows[0].value, ProvValue::Number(0.9));

    // The canonical family-tuning move: a write on the stellar abstract
    // base re-flows to every inheritor, provenance traced through it.
    let child = r#"Star(( id: "g1", parent: "class_g", seed: 7 )),"#;
    let p = pack(&format!("{}{child}", star_band_base()));
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("class_g"), field: "mass_min", op: Multiply(0.5) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    assert_eq!(resolved_star(&cat, "g1").bands.unwrap().mass, (0.4, 1.05));
    let fp = &cat.get("g1").unwrap().field_provenance["mass_min"];
    assert!(matches!(&fp.source, SourceRef::Override { source, .. } if source == "scn"));
    assert_eq!(fp.shadows[0].value, ProvValue::Number(0.8));
}

#[test]
fn star_mode_wall_is_loud_and_names_the_off_mode_field() {
    // Mixed record: any band field selects sampled mode; the wall names
    // the off-mode FIXED field (`mass`) in table order — the recorded
    // resolution of plan-review finding #1.
    let p = pack(
        r#"Star(( id: "s1", name: "S", mass: 1.0, age: 1.0, metallicity: 0.0,
                mass_min: 0.5, mass_max: 1.5, age_min: 0.1, age_max: 5.0,
                metallicity_min: -0.1, metallicity_max: 0.1, seed: 1 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("s1", "mass"));
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
    // A sampled record authoring a derived-name pin.
    let p = pack(&format!(
        "{}{}",
        star_band_base(),
        r#"Star(( id: "g1", parent: "class_g", seed: 1, luminosity: 2.0 )),"#
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("g1", "luminosity"));
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
    // A fixed record authoring a seed.
    let p =
        pack(r#"Star(( id: "s2", name: "S", mass: 1.0, age: 1.0, metallicity: 0.0, seed: 3 )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::InapplicableField { id, field }) => {
            assert_eq!((id.as_str(), field), ("s2", "seed"));
        }
        other => panic!("expected InapplicableField, got {other:?}"),
    }
}

#[test]
fn star_missing_and_unphysical_fields_are_loud() {
    // Missing mass on a concrete fixed star.
    let p = pack(r#"Star(( id: "s1", name: "S", age: 1.0, metallicity: 0.0 )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!((id.as_str(), field), ("s1", "mass"));
        }
        other => panic!("expected MissingField, got {other:?}"),
    }
    // Zero mass, non-finite metallicity, negative age: UnphysicalValue.
    for (extra, bad) in [
        (r#"mass: 0.0, age: 1.0, metallicity: 0.0"#, "mass"),
        (r#"mass: 1.0, age: 1.0, metallicity: inf"#, "metallicity"),
        (r#"mass: 1.0, age: -1.0, metallicity: 0.0"#, "age"),
    ] {
        let p = pack(&format!(r#"Star(( id: "s1", name: "S", {extra} )),"#));
        match Catalog::merge(&[&p], &[]) {
            Err(ContentError::UnphysicalValue { id, field }) => {
                assert_eq!((id.as_str(), field), ("s1", bad));
            }
            other => panic!("expected UnphysicalValue for {bad}, got {other:?}"),
        }
    }
    // A reversed band names the min bound (the verified body posture);
    // a lone bound is a MissingField for its twin.
    let p = pack(
        r#"Star(( id: "s1", name: "S", mass_min: 0.5, mass_max: 1.5,
                age_min: 6.0, age_max: 5.0,
                metallicity_min: -0.1, metallicity_max: 0.1, seed: 1 )),"#,
    );
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!((id.as_str(), field), ("s1", "age_min"));
        }
        other => panic!("expected UnphysicalValue, got {other:?}"),
    }
    let p = pack(r#"Star(( id: "s1", name: "S", mass_min: 0.5, seed: 1 )),"#);
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::MissingField { id, field }) => {
            assert_eq!((id.as_str(), field), ("s1", "mass_max"));
        }
        other => panic!("expected MissingField, got {other:?}"),
    }
    // The authored-seed rule verbatim (fractional here).
    let p = pack(&format!(
        "{}{}",
        star_band_base(),
        r#"Star(( id: "g1", parent: "class_g", seed: 1.5 )),"#
    ));
    match Catalog::merge(&[&p], &[]) {
        Err(ContentError::UnphysicalValue { id, field }) => {
            assert_eq!((id.as_str(), field), ("g1", "seed"));
        }
        other => panic!("expected UnphysicalValue, got {other:?}"),
    }
}

#[test]
fn suppress_aimed_at_a_star_fails_typed() {
    // `Op::Suppress` structurally requires a BodyRecipe target — a star
    // target is the existing typed `UnknownField` refusal (pinned, not
    // changed; stars have no suppress vocabulary per review C4).
    let p = pack(sol_star());
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("sol-test"), field: "mass", op: Suppress ),"#,
    );
    match Catalog::merge(&[&p], &[&ov]) {
        Err(ContentError::UnknownField { record, field }) => {
            assert_eq!((record.as_str(), field.as_str()), ("sol-test", "mass"));
        }
        other => panic!("expected UnknownField, got {other:?}"),
    }
}

#[test]
fn star_structural_fields_are_not_override_targets() {
    let p = pack(sol_star());
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("sol-test"), field: "parent", op: Set(Text("x")) ),"#,
    );
    assert!(matches!(
        Catalog::merge(&[&p], &[&ov]),
        Err(ContentError::StructuralField { .. })
    ));
}

#[test]
fn stellar_pins_hold_reflow_and_repin_via_the_ladder() {
    let p = pack(
        r#"Star(( id: "s1", name: "S", mass: 1.0, age: 1.0, metallicity: 0.0,
                luminosity: 2.0 )),"#,
    );
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    let s = resolved_star(&cat, "s1").star;
    // The pin holds exactly; downstream re-derives from the pinned value.
    assert_eq!(s.luminosity, 2.0);
    assert_eq!(s.radius, crate::star_derive::radius_from_mass(1.0));
    assert_eq!(
        s.effective_temperature,
        crate::star_derive::effective_temperature(2.0, s.radius)
    );
    assert_eq!(s.main_sequence_lifetime, 5.0, "10 Gyr × 1 / 2");
    assert_eq!(
        s.habitable_zone_inner,
        crate::star_derive::habitable_zone_inner(2.0)
    );
    // The pin appears in field provenance (what `check` reads).
    assert!(cat
        .get("s1")
        .unwrap()
        .field_provenance
        .contains_key("luminosity"));
    // A ladder Set on the pinned field re-pins and re-flows.
    let ov = override_set(
        "scn",
        "Scenario",
        "",
        r#"( target: Id("s1"), field: "luminosity", op: Set(Number(4.0)) ),"#,
    );
    let cat = Catalog::merge(&[&p], &[&ov]).unwrap();
    let s = resolved_star(&cat, "s1").star;
    assert_eq!(s.luminosity, 4.0);
    assert_eq!(s.main_sequence_lifetime, 2.5);
    let fp = &cat.get("s1").unwrap().field_provenance["luminosity"];
    assert_eq!(fp.shadows[0].value, ProvValue::Number(2.0));
}

#[test]
fn non_positive_or_non_finite_stellar_pins_are_unphysical() {
    // Stricter than body pins, deliberately: a non-positive pin would
    // poison the digested sqrt chains with NaN.
    for (extra, bad) in [
        ("luminosity: 0.0", "luminosity"),
        ("radius: -1.0", "radius"),
        ("effective_temperature: inf", "effective_temperature"),
    ] {
        let p = pack(&format!(
            r#"Star(( id: "s1", name: "S", mass: 1.0, age: 1.0, metallicity: 0.0, {extra} )),"#
        ));
        match Catalog::merge(&[&p], &[]) {
            Err(ContentError::UnphysicalValue { id, field }) => {
                assert_eq!((id.as_str(), field), ("s1", bad));
            }
            other => panic!("expected UnphysicalValue for {bad}, got {other:?}"),
        }
    }
}

#[test]
fn sampled_stars_differ_across_bands_at_the_same_seed() {
    // Two archetypes with different bands at the same seed draw distinct
    // values (each field's stream is seed-keyed, band-mapped).
    let k = r#"Star(( id: "k", name: "K", seed: 5,
            mass_min: 0.45, mass_max: 0.8,
            age_min: 0.5, age_max: 8.0,
            metallicity_min: -0.4, metallicity_max: 0.3 )),"#;
    let g = r#"Star(( id: "g", name: "G", seed: 5,
            mass_min: 0.8, mass_max: 1.05,
            age_min: 0.5, age_max: 8.0,
            metallicity_min: -0.4, metallicity_max: 0.3 )),"#;
    let p = pack(&format!("{k}{g}"));
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    let (ks, gs) = (resolved_star(&cat, "k").star, resolved_star(&cat, "g").star);
    assert_ne!(ks.mass, gs.mass);
    assert_eq!(ks.age, gs.age, "identical bands + seed draw identically");
}

#[test]
fn star_ids_share_the_flat_namespace_with_bodies() {
    let p = pack(&format!(
        "{}{}",
        earthlike_recipe(),
        r#"Star(( id: "earthlike", name: "E", mass: 1.0, age: 1.0, metallicity: 0.0 )),"#
    ));
    assert!(matches!(
        Catalog::merge(&[&p], &[]),
        Err(ContentError::DuplicateId { .. })
    ));
}

/// The shipped stellar archetype ids, in temperature (mass) order.
const STELLAR_ARCHETYPES: [&str; 5] = ["m_dwarf", "k_dwarf", "g_dwarf", "f_star", "a_star"];

#[test]
fn shipped_stellar_archetypes_stay_in_their_class_envelopes_across_seeds() {
    let cat = embedded_catalog();
    for id in STELLAR_ARCHETYPES {
        let rec = resolved_star(cat, id);
        let bands = rec.bands.expect("archetypes are sampled");
        for seed in [0u64, 1, 42, 7777, 123_456_789, u64::MAX] {
            let s = rec.resample(seed).expect("sampled records resample");
            assert!(
                s.mass >= bands.mass.0 && s.mass < bands.mass.1.max(bands.mass.0 + 1e-12),
                "{id}@{seed}: mass {} outside band",
                s.mass
            );
            // Main-sequence-safe by construction: no post-MS draw, ever —
            // and the plausibility envelopes stay quiet (mass hydrogen-
            // burning, age below 14 Gyr, metallicity sane).
            assert_eq!(s.stage, StellarStage::MainSequence, "{id}@{seed}");
            assert!(s.age < s.main_sequence_lifetime, "{id}@{seed}");
            assert!((0.08..=20.0).contains(&s.mass), "{id}@{seed}");
            assert!(s.age <= 14.0, "{id}@{seed}");
            assert!((-4.0..=1.0).contains(&s.metallicity), "{id}@{seed}");
            // Derived sanity: everything positive and finite.
            for v in [
                s.luminosity,
                s.effective_temperature,
                s.radius,
                s.main_sequence_lifetime,
                s.habitable_zone_inner,
                s.habitable_zone_outer,
            ] {
                assert!(v.is_finite() && v > 0.0, "{id}@{seed}: {v}");
            }
            assert!(s.habitable_zone_inner < s.habitable_zone_outer);
        }
    }
    // Temperature ordering M < K < G < F < A at the band midpoints.
    let mut prev = 0.0;
    for id in STELLAR_ARCHETYPES {
        let bands = resolved_star(cat, id).bands.unwrap();
        let mid = (bands.mass.0 + bands.mass.1) / 2.0;
        let t = crate::star_derive::effective_temperature(
            crate::star_derive::luminosity_from_mass(mid),
            crate::star_derive::radius_from_mass(mid),
        );
        assert!(t > prev, "{id}: T {t} not above the previous class");
        prev = t;
    }
}

#[test]
fn shipped_sol_is_the_exact_all_derived_reference_star() {
    let s = resolved_star(embedded_catalog(), "sol").star;
    let rel = |a: f64, b: f64| (a - b).abs() / a.abs().max(b.abs());
    assert_eq!((s.mass, s.age, s.metallicity), (1.0, 4.6, 0.0));
    assert!(rel(s.luminosity, 1.0) <= 1e-9);
    assert!(rel(s.radius, 1.0) <= 1e-9);
    assert!(rel(s.effective_temperature, 5772.0) <= 1e-9);
    assert!(rel(s.main_sequence_lifetime, 10.0) <= 1e-9);
    assert_eq!(s.stage, StellarStage::MainSequence);
    assert!((s.habitable_zone_inner - 0.9535).abs() <= 0.01);
    assert!((s.habitable_zone_outer - 1.3736).abs() <= 0.01);
    // No pins: nothing in field provenance beyond the authored fields.
    let entry = embedded_catalog().get("sol").unwrap();
    for pin in [
        "luminosity",
        "effective_temperature",
        "radius",
        "main_sequence_lifetime",
        "habitable_zone_inner",
        "habitable_zone_outer",
    ] {
        assert!(!entry.field_provenance.contains_key(pin), "{pin} pinned?");
    }
}

#[test]
fn settings_scalar_multiplies_star_fields_under_the_seam_rule() {
    let p = pack(sol_star());
    let bal = r#"(format: 2, id: "bal", scalars: [
            ( name: "star_mass", factor: 2.0, target: Id("sol-test"), field: "mass" ),
        ])"#;
    let cat = Catalog::compose(&[&p], &[bal], &[]).unwrap();
    assert_eq!(resolved_star(&cat, "sol-test").star.mass, 2.0);
}
