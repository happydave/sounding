use super::*;
use crate::voxel::{AttachmentPoint, Device, DeviceKind, Face, Material, Voxel};
use glam::IVec3;
use std::sync::atomic::{AtomicU32, Ordering};

/// A unique scratch directory under the OS temp dir, so tests don't collide and
/// don't write into the repo. Removed-and-recreated for a clean slate.
fn scratch_dir(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("snd-lib-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// A small craft exercising voxels, devices, and attachments (the round-trip
/// fidelity invariant).
fn rich_craft() -> VoxelCraft {
    let mut craft = VoxelCraft::new(0.5);
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material::ALUMINIUM,
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(1, 0, 0),
        material: Material::ALUMINIUM,
    });
    craft.devices.push(Device::structural(
        IVec3::new(0, 1, 0),
        25.0,
        DeviceKind::Tank,
    ));
    craft.attachments.push(AttachmentPoint {
        cell: IVec3::new(0, 0, 0),
        face: Face::NegY,
    });
    craft
}

#[test]
fn slugify_is_filesystem_safe_and_collapses_separators() {
    assert_eq!(slugify("My Rover"), "my-rover");
    assert_eq!(slugify("  spaced  out  "), "spaced-out");
    assert_eq!(slugify("Rover #3!!!"), "rover-3");
    assert_eq!(slugify("a/b\\c:d"), "a-b-c-d");
    // Distinct names => distinct slugs (no clobber across different slugs).
    assert_ne!(slugify("Scout"), slugify("Hauler"));
}

#[test]
fn slugify_collision_is_intentional_same_slot() {
    // Names that differ only in punctuation/case slug identically (one slot).
    assert_eq!(slugify("My Rover"), slugify("my rover!"));
}

#[test]
fn slugify_empty_for_unsluggable_name() {
    assert_eq!(slugify("!!!"), "");
    assert_eq!(slugify("   "), "");
}

#[test]
fn slugify_is_length_bounded() {
    let slug = slugify(&"a".repeat(500));
    assert!(slug.len() <= MAX_SLUG_LEN);
}

#[test]
fn save_then_load_round_trips_voxels_devices_attachments() {
    let dir = scratch_dir("round-trip");
    let craft = rich_craft();
    let path = save_craft(&dir, "Scout", &craft).unwrap();
    let back = load_craft(&path).unwrap();
    assert_eq!(back.voxels, craft.voxels);
    assert_eq!(back.devices, craft.devices);
    assert_eq!(back.attachments, craft.attachments);
    assert_eq!(back.cell_size, craft.cell_size);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn two_different_names_do_not_clobber() {
    let dir = scratch_dir("no-clobber");
    let mut scout = rich_craft();
    scout.voxels.truncate(1);
    let hauler = rich_craft(); // 2 voxels
    save_craft(&dir, "Scout", &scout).unwrap();
    save_craft(&dir, "Hauler", &hauler).unwrap();

    let list = list_crafts(&dir);
    assert_eq!(list.len(), 2, "two distinct slugs => two files");
    // Each loads back to its own build.
    let by_name = |n: &str| list.iter().find(|e| e.name == n).unwrap().path.clone();
    assert_eq!(load_craft(&by_name("Scout")).unwrap().voxels.len(), 1);
    assert_eq!(load_craft(&by_name("Hauler")).unwrap().voxels.len(), 2);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn resaving_same_name_updates_one_slot() {
    let dir = scratch_dir("update");
    let mut craft = rich_craft();
    save_craft(&dir, "Scout", &craft).unwrap();
    craft.voxels.push(Voxel {
        cell: IVec3::new(2, 0, 0),
        material: Material::ALUMINIUM,
    });
    save_craft(&dir, "Scout", &craft).unwrap();
    let list = list_crafts(&dir);
    assert_eq!(
        list.len(),
        1,
        "same slug => same slot (update, not clobber)"
    );
    assert_eq!(load_craft(&list[0].path).unwrap().voxels.len(), 3);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn list_is_sorted_by_name_and_reports_display_name() {
    let dir = scratch_dir("list-sort");
    save_craft(&dir, "Zephyr", &rich_craft()).unwrap();
    save_craft(&dir, "alpha", &rich_craft()).unwrap();
    let list = list_crafts(&dir);
    let names: Vec<&str> = list.iter().map(|e| e.name.as_str()).collect();
    assert_eq!(names, vec!["alpha", "Zephyr"]);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn missing_directory_lists_empty() {
    let dir = scratch_dir("missing").join("does-not-exist");
    assert!(list_crafts(&dir).is_empty());
}

#[test]
fn corrupt_and_foreign_files_are_skipped_not_fatal() {
    let dir = scratch_dir("corrupt");
    save_craft(&dir, "Good", &rich_craft()).unwrap();
    std::fs::write(dir.join("garbage.json"), "not json {").unwrap();
    std::fs::write(dir.join("note.txt"), "ignored, wrong ext").unwrap();
    // A valid world-save document is the wrong scope and must be skipped.
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    std::fs::write(dir.join("world.json"), ws).unwrap();

    let list = list_crafts(&dir);
    assert_eq!(list.len(), 1, "only the one good craft is listed");
    assert_eq!(list[0].name, "Good");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn unsluggable_name_falls_back_and_still_saves() {
    let dir = scratch_dir("fallback");
    let path = save_craft(&dir, "!!!", &rich_craft()).unwrap();
    assert_eq!(path.file_stem().unwrap().to_str().unwrap(), FALLBACK_SLUG);
    assert!(load_craft(&path).is_ok());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn save_blueprint_round_trips_and_self_describes() {
    // WI 809: the blueprint writer shares save_craft's semantics but the
    // written document declares kind `blueprint`.
    let dir = scratch_dir("blueprint");
    let craft = rich_craft();
    let path = save_blueprint(&dir, "First Flight", &craft).unwrap();
    assert!(path.ends_with("first-flight.json"), "same slug idiom");

    // Round-trips through the ordinary loader (any craft-scope kind).
    let back = load_craft(&path).unwrap();
    assert_eq!(back.voxels, craft.voxels);
    assert_eq!(back.devices, craft.devices);
    assert_eq!(back.attachments, craft.attachments);
    assert_eq!(back.cell_size, craft.cell_size);

    // Self-describes: the document's payload — and therefore its serde
    // kind tag — is Blueprint, not Craft.
    let json = std::fs::read_to_string(&path).unwrap();
    let doc = SavedDocument::from_json(&json).unwrap();
    assert!(
        matches!(doc.payload, Payload::Blueprint(_)),
        "shipped artifact declares itself a blueprint"
    );
    assert!(
        json.contains("blueprint"),
        "kind tag serialized: {}",
        &json[..json.len().min(120)]
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn world_save_document_rejected_by_craft_loader() {
    let ws = SavedDocument::new(Payload::WorldSave(Default::default()))
        .to_json()
        .unwrap();
    assert!(matches!(
        craft_from_document(&ws),
        Err(LibraryError::Format(_))
    ));
}

#[test]
fn name_validation_rejects_blank() {
    assert!(!is_valid_name(""));
    assert!(!is_valid_name("   "));
    assert!(is_valid_name("Scout"));
}
