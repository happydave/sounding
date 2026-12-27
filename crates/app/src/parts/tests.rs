use super::*;

/// The kit's manifest, read from its file.
fn manifest() -> serde_json::Value {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("assets/models/rover-parts/manifest.json");
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

#[test]
fn every_catalog_part_has_a_shipped_glb() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
    for p in CATALOG {
        let f = root.join(part_glb_path(p.name).unwrap());
        assert!(f.exists(), "missing part glb: {}", f.display());
    }
}

#[test]
fn the_catalog_holds_each_part_of_the_kit_once() {
    let mut ours: Vec<&str> = CATALOG.iter().map(|p| p.name).collect();
    ours.sort_unstable();
    let manifest = manifest();
    let mut kits: Vec<&str> = manifest["parts"]
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    kits.sort_unstable();
    assert_eq!(ours, kits);
}

/// A kit made for another cell, or with another tire, needs the wheels' sizing looked at again.
#[test]
fn the_sizes_the_parts_are_scaled_from_are_the_kits() {
    let manifest = manifest();
    assert_eq!(manifest["reference_cell"], REFERENCE_CELL);
    assert_eq!(
        manifest["parts"]["tire"]["bounds_m"]["max"][1],
        TIRE_GLB_RADIUS
    );
}

/// The kit describes how a part looks. Its mass is the game's.
#[test]
fn a_parts_mass_is_that_of_its_device() {
    for p in CATALOG {
        assert_eq!(
            part_device_mass(p, REFERENCE_CELL),
            p.device.map(|k| device_mass(k, REFERENCE_CELL)),
            "{}",
            p.name
        );
    }
}

#[test]
fn every_device_kind_maps_to_a_catalogued_part_or_none() {
    for k in [
        DeviceKind::Command,
        DeviceKind::Engine,
        DeviceKind::Tank,
        DeviceKind::Rcs,
        DeviceKind::Computer,
        DeviceKind::Battery,
    ] {
        if let Some(name) = device_part_name(k) {
            assert!(
                catalog_part(name).is_some(),
                "{name} not in catalog for {k:?}"
            );
        }
    }
}

#[test]
fn face_normal_reads_top_and_side_and_falls_back() {
    use sounding_sim::voxel::{Material, Voxel};
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material::ALUMINIUM,
    });
    // A part placed on the top face sits in the empty cell above → normal +Y.
    let top = (IVec3::new(0, 1, 0).as_dvec3() + DVec3::splat(0.5)) * 1.0;
    assert_eq!(part_face_normal(&craft, top), Vec3::Y);
    // On the +X side face → normal +X.
    let side = (IVec3::new(1, 0, 0).as_dvec3() + DVec3::splat(0.5)) * 1.0;
    assert_eq!(part_face_normal(&craft, side), Vec3::X);
    // Far from any voxel → fallback +Y.
    let far = DVec3::new(20.0, 20.0, 20.0);
    assert_eq!(part_face_normal(&craft, far), Vec3::Y);
}

#[test]
fn build_pose_seats_cosmetic_on_the_face_and_orients_up_to_normal() {
    let mount = Vec3::new(0.0, 1.0, 0.0);
    // Cosmetic: anchored half a cell back along the normal (onto the face), +Y → normal.
    let (t, r) = part_build_pose(PartKind::Seat, mount, Vec3::Y, 0.5);
    assert!((t - Vec3::new(0.0, 0.75, 0.0)).length() < 1e-5);
    assert!((r * Vec3::Y - Vec3::Y).length() < 1e-5);
    // On a +X side face the part's up tips to +X and anchors back along +X.
    let (ts, rs) = part_build_pose(PartKind::Seat, mount, Vec3::X, 0.5);
    assert!((ts - Vec3::new(-0.25, 1.0, 0.0)).length() < 1e-5);
    assert!((rs * Vec3::Y - Vec3::X).length() < 1e-5);
}

#[test]
fn catalog_covers_all_categories() {
    for c in PartCategory::ORDER {
        assert!(
            CATALOG.iter().any(|p| p.category == c),
            "no parts in {:?}",
            c
        );
    }
}
