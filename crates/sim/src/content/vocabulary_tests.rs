//! WI 948: the vocabulary constants are the one source; every weld here
//! fails naming the name a consumer does not cover.
use super::fields::*;
use super::raw::*;
use super::vocabulary::*;
use super::*;
use std::collections::BTreeSet;

fn set<S: AsRef<str>>(names: &[S]) -> BTreeSet<String> {
    names.iter().map(|s| s.as_ref().to_string()).collect()
}

fn assert_same(what: &str, actual: &BTreeSet<String>, expected: &BTreeSet<String>) {
    let missing: Vec<_> = expected.difference(actual).cloned().collect();
    let extra: Vec<_> = actual.difference(expected).cloned().collect();
    assert!(
        missing.is_empty() && extra.is_empty(),
        "{what}: missing {missing:?}, extra {extra:?}"
    );
}

/// The sixteen fixed-mode scalars: independents ∪ inputs ∪ derived.
fn body_fixed_scalars() -> BTreeSet<String> {
    let mut all = set(&BODY_FIXED_INDEPENDENTS);
    all.extend(set(&BODY_DERIVATION_INPUTS));
    all.extend(set(&BODY_FIXED_DERIVED));
    all
}

#[test]
fn body_partition_closes() {
    // A.4: the three fixed sets are disjoint and total sixteen; the
    // drawn set lies inside them; the sampled-derived set is exactly the
    // complement of the drawn set within them.
    let all = body_fixed_scalars();
    assert_eq!(
        all.len(),
        BODY_FIXED_INDEPENDENTS.len() + BODY_DERIVATION_INPUTS.len() + BODY_FIXED_DERIVED.len(),
        "a name appears in more than one fixed-mode set"
    );
    let drawn = set(BODY_SAMPLED_DRAWN);
    let stray: Vec<_> = drawn.difference(&all).cloned().collect();
    assert!(
        stray.is_empty(),
        "drawn names outside the fixed scalars: {stray:?}"
    );
    // The complement check runs before the count so a stray addition is
    // named, not just counted.
    let complement: BTreeSet<String> = all.difference(&drawn).cloned().collect();
    assert_same(
        "BODY_SAMPLED_DERIVED",
        &set(&BODY_SAMPLED_DERIVED),
        &complement,
    );
    assert_eq!(all.len(), 16);
    let shared: Vec<_> = set(STAR_INDEPENDENTS)
        .intersection(&set(&STAR_DERIVED))
        .cloned()
        .collect();
    assert!(
        shared.is_empty(),
        "star names both independent and derived: {shared:?}"
    );
}

#[test]
fn body_mode_wall_is_welded() {
    // B.3: the wall's ordered arrays cover exactly the vocabulary.
    assert_same(
        "BODY_WALL_FIXED_SCALARS",
        &set(&BODY_WALL_FIXED_SCALARS),
        &body_fixed_scalars(),
    );
    assert_same(
        "BODY_WALL_BAND_FIELDS",
        &set(&BODY_WALL_BAND_FIELDS),
        &set(&band_names(BODY_SAMPLED_DRAWN)),
    );
}

#[test]
fn star_mode_wall_is_welded() {
    let mut fixed = set(STAR_INDEPENDENTS);
    fixed.extend(set(&STAR_DERIVED));
    assert_same(
        "STAR_WALL_FIXED_SCALARS",
        &set(&STAR_WALL_FIXED_SCALARS),
        &fixed,
    );
    assert_same(
        "STAR_WALL_BAND_FIELDS",
        &set(&STAR_WALL_BAND_FIELDS),
        &set(&band_names(STAR_INDEPENDENTS)),
    );
}

#[test]
fn override_vocabulary_is_welded() {
    // B.4: `field_names` is the union of the named sets, nothing implicit,
    // and every name resolves to a real slot on a raw record of its kind.
    let mut body = body_fixed_scalars();
    body.extend(set(&band_names(BODY_SAMPLED_DRAWN)));
    body.extend(set(&BODY_NON_PHYSICAL_FIELDS));
    assert_same(
        "field_names(BodyRecipe)",
        &set(field_names(RecordKind::BodyRecipe)),
        &body,
    );
    let mut star = set(STAR_INDEPENDENTS);
    star.extend(set(&STAR_DERIVED));
    star.extend(set(&band_names(STAR_INDEPENDENTS)));
    star.extend(set(&STAR_NON_PHYSICAL_FIELDS));
    assert_same(
        "field_names(Star)",
        &set(field_names(RecordKind::Star)),
        &star,
    );

    let raw_body: RawBodyRecipe = ron::from_str(r#"( id: "b" )"#).unwrap();
    let raw_body = RawRecord::BodyRecipe(Box::new(raw_body));
    for &name in field_names(RecordKind::BodyRecipe) {
        assert!(
            peek(&raw_body, name).is_some(),
            "BodyRecipe field `{name}` has no slot"
        );
    }
    let raw_star: RawStar = ron::from_str(r#"( id: "s" )"#).unwrap();
    let raw_star = RawRecord::Star(raw_star);
    for &name in field_names(RecordKind::Star) {
        assert!(
            peek(&raw_star, name).is_some(),
            "Star field `{name}` has no slot"
        );
    }
}

#[test]
fn derivation_inputs_are_retained_by_vocabulary() {
    // B.5: a fixed recipe authoring every derivation input retains each
    // one under its vocabulary name for `check`.
    let p = format!(
        "#![enable(implicit_some)]\n(format: 2, id: \"test\", version: \"1\", records: [{}])",
        r#"BodyRecipe(( id: "b1", name: "B1", mu: 3.986e14, radius: 6360000.0,
                rotation_period: 86164.0905, atmosphere_surface_pressure: 101325.0,
                ocean_surface_density: 1025.0, ocean_density_gradient: 0.0,
                ocean_temperature: 290.0, nominal_insolation: 1361.0, bond_albedo: 0.3,
                greenhouse_delta_t: 33.0, mean_molar_mass: 0.029, surface_seed: 0 )),"#
    );
    let cat = Catalog::merge(&[&p], &[]).unwrap();
    let Record::BodyRecipe(r) = &cat.get("b1").unwrap().record else {
        panic!("b1 is a body recipe");
    };
    for name in BODY_DERIVATION_INPUTS {
        assert!(
            r.derivation_inputs.contains_key(name),
            "derivation input `{name}` not retained: {:?}",
            r.derivation_inputs
        );
    }
}
