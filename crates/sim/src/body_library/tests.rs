use super::*;
use std::sync::atomic::{AtomicU32, Ordering};

/// A unique scratch directory under the OS temp dir, so tests don't collide and
/// don't write into the repo.
fn scratch_dir(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("snd-body-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

fn named(name: &str, seed: u64) -> BodyAsset {
    let mut a = BodyAsset::earthlike();
    a.name = name.to_string();
    a.surface.seed = seed;
    a
}

#[test]
fn save_then_load_round_trips_the_asset() {
    let dir = scratch_dir("round-trip");
    let asset = named("Mun", 7);
    let path = save_body(&dir, &asset).unwrap();
    let back = load_body(&path).unwrap();
    assert_eq!(back.name, "Mun");
    assert_eq!(back.surface.seed, 7);
    assert_eq!(back.central_body().radius, asset.central_body().radius);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn two_names_do_not_clobber_and_resave_updates_one_slot() {
    let dir = scratch_dir("slots");
    save_body(&dir, &named("Mun", 1)).unwrap();
    save_body(&dir, &named("Minmus", 2)).unwrap();
    assert_eq!(
        list_bodies(&dir).len(),
        2,
        "two distinct slugs => two files"
    );
    // Re-save "Mun" with a new seed: same slug, one slot, updated content.
    save_body(&dir, &named("Mun", 99)).unwrap();
    let list = list_bodies(&dir);
    assert_eq!(list.len(), 2, "resave updates, not clobbers");
    let mun = list.iter().find(|e| e.name == "Mun").unwrap();
    assert_eq!(load_body(&mun.path).unwrap().surface.seed, 99);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn list_is_sorted_by_name() {
    let dir = scratch_dir("sort");
    save_body(&dir, &named("Zelda", 1)).unwrap();
    save_body(&dir, &named("alpha", 2)).unwrap();
    let names: Vec<String> = list_bodies(&dir).into_iter().map(|e| e.name).collect();
    assert_eq!(names, vec!["alpha".to_string(), "Zelda".to_string()]);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn missing_directory_lists_empty() {
    let dir = scratch_dir("missing").join("nope");
    assert!(list_bodies(&dir).is_empty());
}

#[test]
fn wrong_scope_and_corrupt_files_are_skipped_not_fatal() {
    let dir = scratch_dir("skip");
    save_body(&dir, &named("Good", 1)).unwrap();
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("garbage.json"), "not json {").unwrap();
    // A valid craft/world document is the wrong scope and must be skipped.
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    std::fs::write(dir.join("world.json"), ws).unwrap();
    let list = list_bodies(&dir);
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].name, "Good");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn wrong_scope_document_rejected_by_body_loader() {
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    assert!(matches!(
        body_from_document(&ws),
        Err(LibraryError::Format(_))
    ));
}

/// WI 891 scenario A1, library level: a saved ref lists by its recorded
/// name and loads by regenerating bit-identically (digest-verified inside
/// `BodyRef::resolve`), for both the generated and the canonical source.
#[test]
fn body_refs_save_list_and_regenerate_bit_identically() {
    use crate::bodygen::{generate, Archetype};
    let dir = scratch_dir("ref");
    let gen_ref = BodyRef::for_generated(Archetype::RockyPlanet, 42);
    let canon_ref = BodyRef::for_canonical("earthlike").expect("earthlike is canonical");
    let gen_path = save_body_ref(&dir, &gen_ref).unwrap();
    let canon_path = save_body_ref(&dir, &canon_ref).unwrap();

    let names: Vec<String> = list_bodies(&dir).into_iter().map(|e| e.name).collect();
    assert!(names.contains(&gen_ref.name) && names.contains(&canon_ref.name));

    assert_eq!(
        load_body(&gen_path).unwrap(),
        generate(42, Archetype::RockyPlanet)
    );
    assert_eq!(load_body(&canon_path).unwrap(), BodyAsset::earthlike());
    let _ = std::fs::remove_dir_all(&dir);
}

/// WI 891 scenario A2 at the library boundary: a tampered digest fails
/// typed (`LibraryError::BodyRef`), and discovery still lists the file
/// (verification is `load_body`'s job, not `list_bodies`').
#[test]
fn tampered_ref_fails_typed_but_still_lists() {
    use crate::bodygen::Archetype;
    let dir = scratch_dir("tamper");
    let mut r = BodyRef::for_generated(Archetype::Moon, 7);
    r.digest = "0000000000000000".to_string();
    let path = save_body_ref(&dir, &r).unwrap();
    assert!(matches!(
        load_body(&path),
        Err(LibraryError::BodyRef(
            crate::body_ref::BodyRefError::DigestMismatch { .. }
        ))
    ));
    assert_eq!(list_bodies(&dir).len(), 1, "listed, not resolved");
    let _ = std::fs::remove_dir_all(&dir);
}

/// WI 891 byte-identity posture: a ref document re-encodes byte-identically
/// after a load round trip.
#[test]
fn ref_document_is_byte_stable_across_load_save() {
    let r = BodyRef::for_canonical("earthlike").unwrap();
    let json = SavedDocument::new(Payload::BodyRef(r)).to_json().unwrap();
    let doc = SavedDocument::from_json(&json).unwrap();
    assert_eq!(doc.to_json().unwrap(), json);
}

#[test]
fn unsluggable_name_falls_back_and_still_saves() {
    let dir = scratch_dir("fallback");
    let path = save_body(&dir, &named("!!!", 5)).unwrap();
    assert_eq!(path.file_stem().unwrap().to_str().unwrap(), FALLBACK_SLUG);
    assert!(load_body(&path).is_ok());
    let _ = std::fs::remove_dir_all(&dir);
}
