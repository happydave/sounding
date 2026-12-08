use super::*;
use std::sync::atomic::{AtomicU32, Ordering};

/// A unique scratch directory under the OS temp dir, so tests don't collide
/// and don't write into the repo.
fn scratch_dir(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("snd-sys-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

fn named(name: &str, asset_id: &str) -> System {
    System::single_body(name.to_lowercase(), name, asset_id)
}

#[test]
fn save_then_load_round_trips_the_system() {
    let dir = scratch_dir("round-trip");
    let sys = named("Home", "earthlike");
    let path = save_system(&dir, &sys).unwrap();
    let back = load_system(&path).unwrap();
    assert_eq!(back, sys);
    let _ = std::fs::remove_dir_all(&dir);
}

/// §A (WI 944): a system with a stellar primary + one companion survives
/// the library save/load cycle field-for-field (the envelope path, on top
/// of the pure-serde round trip pinned in `system.rs`).
#[test]
fn primary_and_companion_survive_save_then_load() {
    use crate::orbit::Orbit;
    use crate::system::{StellarCompanion, StellarPrimary};
    let dir = scratch_dir("primary");
    let mut sys = named("Sunny", "earthlike");
    sys.primary = Some(StellarPrimary {
        star: "sol".to_string(),
        companions: vec![StellarCompanion {
            star: "m_dwarf".to_string(),
            orbit: Orbit {
                mu: 2.5e20,
                semi_major_axis: 7.0e12,
                eccentricity: 0.3,
                arg_periapsis: 0.25,
                mean_anomaly_at_epoch: 0.0,
                epoch: 0.0,
                sense: 1.0,
            },
        }],
    });
    let path = save_system(&dir, &sys).unwrap();
    let back = load_system(&path).unwrap();
    let (p, q) = (
        back.primary.as_ref().unwrap(),
        sys.primary.as_ref().unwrap(),
    );
    assert_eq!(p.star, q.star);
    assert_eq!(p.companions.len(), 1);
    assert_eq!(p.companions[0].star, q.companions[0].star);
    for (a, b) in [
        (p.companions[0].orbit.mu, q.companions[0].orbit.mu),
        (
            p.companions[0].orbit.semi_major_axis,
            q.companions[0].orbit.semi_major_axis,
        ),
        (
            p.companions[0].orbit.eccentricity,
            q.companions[0].orbit.eccentricity,
        ),
    ] {
        assert!((a - b).abs() <= 1e-9 * a.abs().max(1.0), "{a} !~ {b}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn resave_updates_one_slot_and_list_is_sorted() {
    let dir = scratch_dir("slots");
    save_system(&dir, &named("Zeta", "a")).unwrap();
    save_system(&dir, &named("Alpha", "b")).unwrap();
    save_system(&dir, &named("Zeta", "c")).unwrap(); // update, not clobber
    let list = list_systems(&dir);
    assert_eq!(list.len(), 2);
    assert_eq!(list[0].name, "Alpha");
    let zeta = list.iter().find(|e| e.name == "Zeta").unwrap();
    assert_eq!(load_system(&zeta.path).unwrap().bodies[0].asset_id, "c");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn wrong_scope_and_corrupt_files_are_skipped_not_fatal() {
    let dir = scratch_dir("skip");
    save_system(&dir, &named("Good", "a")).unwrap();
    std::fs::write(dir.join("garbage.json"), "not json {").unwrap();
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    std::fs::write(dir.join("world.json"), ws).unwrap();
    let list = list_systems(&dir);
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].name, "Good");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn wrong_scope_document_rejected_by_system_loader() {
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    assert!(matches!(
        system_from_document(&ws),
        Err(LibraryError::Format(_))
    ));
}

#[test]
fn missing_directory_lists_empty() {
    let dir = scratch_dir("missing").join("nope");
    assert!(list_systems(&dir).is_empty());
}
