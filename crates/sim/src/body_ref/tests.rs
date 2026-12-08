use super::*;

/// A canonical ref regenerates the exact body it was recorded from —
/// AC 1's digest-verified round trip, at the type level.
#[test]
fn canonical_ref_resolves_bit_identical() {
    let r = BodyRef::for_canonical("earthlike").expect("earthlike is canonical");
    assert!(
        matches!(&r.source, BodyRefSource::Recipe { recipe_id, .. } if recipe_id == "earthlike")
    );
    let body = r.resolve().expect("clean resolve");
    assert_eq!(digest_hex(&body), r.digest, "digest-verified regeneration");
    assert_eq!(body, crate::body_asset::BodyAsset::earthlike());
}

/// A generated ref does the same through `bodygen::generate`.
#[test]
fn generated_ref_resolves_bit_identical() {
    let r = BodyRef::for_generated(Archetype::RockyPlanet, 42);
    let body = r.resolve().expect("clean resolve");
    assert_eq!(body, generate(42, Archetype::RockyPlanet));
    assert_eq!(digest_hex(&body), r.digest);
}

/// Tampered digest ⇒ a loud mismatch naming the body; recorded/computed
/// both surfaced (scenario A2).
#[test]
fn tampered_digest_is_a_named_mismatch() {
    let mut r = BodyRef::for_generated(Archetype::Moon, 7);
    let good = r.digest.clone();
    r.digest = "0000000000000000".to_string();
    match r.resolve() {
        Err(BodyRefError::DigestMismatch {
            name,
            recorded,
            computed,
            ..
        }) => {
            assert_eq!(name, r.name);
            assert_eq!(recorded, "0000000000000000");
            assert_eq!(computed, good);
        }
        other => panic!("expected DigestMismatch, got {other:?}"),
    }
}

/// A moved output version is its own distinguishable outcome — and the
/// deliberate-reroll path (`regenerate`) still works past it.
#[test]
fn moved_output_version_is_distinguishable_and_reroll_still_possible() {
    let mut r = BodyRef::for_generated(Archetype::OceanWorld, 3);
    r.output_version = BODY_OUTPUT_VERSION + 1;
    match r.resolve() {
        Err(BodyRefError::OutputVersionMoved {
            recorded, current, ..
        }) => {
            assert_eq!(recorded, BODY_OUTPUT_VERSION + 1);
            assert_eq!(current, BODY_OUTPUT_VERSION);
        }
        other => panic!("expected OutputVersionMoved, got {other:?}"),
    }
    assert!(r.regenerate().is_ok(), "the caller may still reroll");
}

/// WI 889 (kept-body semantics, workitem AC 3): a ref recorded at output
/// version **2** — the real predecessor of the batched stream break —
/// resolves to the designed deliberate-reroll fork, and `regenerate()`
/// past it yields the version-3 body. Regeneration at the old values is
/// retired: nothing can recreate the version-2 output from the ref.
#[test]
fn version_two_era_refs_reroll_to_the_version_three_body() {
    assert_eq!(BODY_OUTPUT_VERSION, 3, "this test narrates the 2 → 3 break");
    let mut r = BodyRef::for_generated(Archetype::RockyPlanet, 11);
    r.output_version = 2;
    r.digest = "feedfacefeedface".to_string(); // v2-era digest, unverifiable now
    match r.resolve() {
        Err(BodyRefError::OutputVersionMoved {
            recorded, current, ..
        }) => {
            assert_eq!(recorded, 2);
            assert_eq!(current, 3);
        }
        other => panic!("expected OutputVersionMoved, got {other:?}"),
    }
    let rerolled = r.regenerate().expect("deliberate reroll");
    assert_eq!(
        rerolled,
        crate::bodygen::generate(11, Archetype::RockyPlanet),
        "the reroll is the current-generator body"
    );
}

/// Unresolvable sources are typed and name the offender (scenarios A4 and
/// the unknown-archetype edge case).
#[test]
fn unknown_sources_are_typed_and_named() {
    assert!(BodyRef::for_canonical("no-such-recipe").is_none());
    let r = BodyRef {
        name: "Ghost".into(),
        source: BodyRefSource::Recipe {
            recipe_id: "no-such-recipe".into(),
            pack_id: "bodies".into(),
            pack_version: "0".into(),
        },
        seed: 0,
        output_version: BODY_OUTPUT_VERSION,
        digest: "0000000000000000".into(),
    };
    match r.resolve() {
        Err(BodyRefError::UnknownRecipe { recipe_id, .. }) => {
            assert_eq!(recipe_id, "no-such-recipe")
        }
        other => panic!("expected UnknownRecipe, got {other:?}"),
    }
    let g = BodyRef {
        name: "Ghost".into(),
        source: BodyRefSource::Generated {
            archetype: "gasbag".into(),
        },
        seed: 1,
        output_version: BODY_OUTPUT_VERSION,
        digest: "0000000000000000".into(),
    };
    match g.resolve() {
        Err(BodyRefError::UnknownArchetype { slug }) => assert_eq!(slug, "gasbag"),
        other => panic!("expected UnknownArchetype, got {other:?}"),
    }
}

/// Boundary seeds round-trip exactly through the ref's JSON spelling —
/// the u64 path never transits f64 (parked decision (b), settled).
#[test]
fn boundary_seeds_round_trip_exactly() {
    for seed in [0u64, 1 << 53, u64::MAX] {
        let r = BodyRef::for_generated(Archetype::Moon, seed);
        let json = serde_json::to_string(&r).unwrap();
        let back: BodyRef = serde_json::from_str(&json).unwrap();
        assert_eq!(back.seed, seed, "seed {seed} survives JSON exactly");
        assert_eq!(back, r);
        assert_eq!(back.resolve().unwrap(), r.resolve().unwrap());
    }
}
