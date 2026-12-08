use super::*;

const STRUCTURAL: [Material; 4] = [
    Material::ALUMINIUM,
    Material::STEEL,
    Material::TITANIUM,
    Material::COMPOSITE,
];

#[test]
fn four_materials_have_distinct_bespoke_sets() {
    // Each structural material binds its own set name (WI 624) — no two share, and none falls
    // back to the shared default.
    let sets: Vec<&str> = STRUCTURAL.iter().map(|m| material_set_for(*m)).collect();
    for (i, a) in sets.iter().enumerate() {
        assert_ne!(
            *a, "hull_panel",
            "a structural material fell back to the shared set"
        );
        for b in sets.iter().skip(i + 1) {
            assert_ne!(a, b, "two structural materials share a set name");
        }
    }
}

#[test]
fn every_structural_set_has_its_four_maps() {
    // The bound bespoke assets must exist on disk (WI 624) — never bind a missing path.
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/materials");
    for m in STRUCTURAL {
        let set = material_set_for(m);
        for map in ["albedo", "normal", "metallic_roughness", "occlusion"] {
            let p = root.join(format!("{set}_{map}.png"));
            assert!(p.exists(), "missing material asset: {}", p.display());
        }
    }
}

#[test]
fn four_materials_have_distinct_tints() {
    // Guard against a copy-paste collision: no two structural materials share a tint (WI 614).
    for (i, a) in STRUCTURAL.iter().enumerate() {
        for b in STRUCTURAL.iter().skip(i + 1) {
            assert_ne!(
                material_visual(*a).tint,
                material_visual(*b).tint,
                "two structural materials share a tint"
            );
        }
    }
}

#[test]
fn glass_tint_is_distinct_from_the_structural_tints() {
    // WI 821: the glass swatch must not collide with any structural material's.
    for m in STRUCTURAL {
        assert_ne!(
            material_visual(Material::GLASS).tint,
            material_visual(m).tint,
            "glass shares a tint with a structural material"
        );
    }
}

#[test]
fn glass_material_is_translucent_smooth_and_untextured() {
    // WI 821: the one genuinely new render behavior, unit-tested without an
    // AssetServer (glass_material is pure by design).
    let mat = glass_material(material_visual(Material::GLASS).tint);
    assert_eq!(mat.alpha_mode, AlphaMode::Blend, "alpha-blended");
    assert!(
        mat.base_color.alpha() < 1.0 && mat.base_color.alpha() > 0.0,
        "translucent, not invisible: alpha = {}",
        mat.base_color.alpha()
    );
    assert!(mat.perceptual_roughness < 0.2, "smooth");
    assert_eq!(mat.metallic, 0.0, "dielectric");
    assert!(
        mat.base_color_texture.is_none() && mat.normal_map_texture.is_none(),
        "texture-less by design — never binds a missing asset path"
    );
}

#[test]
fn split_partitions_voxels_by_material() {
    // One entry per distinct material present, and the per-material counts sum to the whole
    // (no voxel dropped or duplicated) (WI 614).
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material::ALUMINIUM,
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(1, 0, 0),
        material: Material::STEEL,
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(2, 0, 0),
        material: Material::ALUMINIUM,
    });

    let present = materials_present(&craft);
    assert_eq!(present.len(), 2, "two distinct materials present");

    let total: usize = present
        .iter()
        .map(|m| craft.voxels.iter().filter(|v| v.material == *m).count())
        .sum();
    assert_eq!(
        total,
        craft.voxels.len(),
        "partition covers every voxel once"
    );
}

#[test]
fn empty_craft_has_no_submeshes() {
    let craft = VoxelCraft::new(1.0);
    assert!(skin_submeshes(&craft, VoxelSkin::Hull).is_empty());
}

#[test]
fn shape_records_ride_the_material_split() {
    // WI 833: a shaped aluminium wedge next to a steel cube — the aluminium
    // sub-mesh must be the wedge's 8 form triangles, not a 12-triangle cube
    // (the carry that makes shapes visible in every solid-render path).
    use sounding_sim::shape::{FillMode, Form, ShapedCell};
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(5, 0, 0),
        material: Material::STEEL,
    });
    for (m, mesh) in skin_submeshes(&craft, VoxelSkin::Hull) {
        let tris = mesh.indices().map(|i| i.len() / 3).unwrap_or(0);
        if m == Material::ALUMINIUM {
            assert_eq!(tris, 8, "the wedge renders as its form");
        } else {
            assert_eq!(tris, 12, "the lone cube keeps its six quads");
        }
    }
}

#[test]
fn trim_material_is_a_dark_neutral_distinct_from_every_tint() {
    // WI 825: the frame/trim colour break must not collide with any material's
    // swatch (the same distinctness discipline as the WI 614 tint tests), and it
    // must be texture-less (never binds an asset path).
    let trim = trim_material();
    let c = trim.base_color.to_srgba();
    assert!(c.red < 0.3 && c.green < 0.3 && c.blue < 0.3, "dark: {c:?}");
    for m in STRUCTURAL
        .iter()
        .copied()
        .chain(std::iter::once(Material::GLASS))
    {
        assert_ne!(trim.base_color, material_visual(m).tint);
    }
    assert_ne!(trim.base_color, PANEL_TINT, "distinct from the panel cast");
    assert!(trim.base_color_texture.is_none(), "texture-less");
}

#[test]
fn skin_data_conversion_generates_tangents_for_plates_and_trim() {
    // WI 825 (plan-review note): the shared conversion path must accept the
    // panel generators' output — valid UVs ⇒ tangent generation succeeds.
    let mut craft = VoxelCraft::new(0.5);
    craft.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));
    craft.set_face_panel(IVec3::new(0, 1, 0), IVec3::X, Some(Material::GLASS));
    for (_, data) in panel_submeshes(&craft) {
        let mesh = mesh_from_skin_data(data);
        assert!(mesh.attribute(Mesh::ATTRIBUTE_TANGENT).is_some());
    }
    let trim = mesh_from_skin_data(panel_trim_mesh(&craft));
    assert!(trim.attribute(Mesh::ATTRIBUTE_TANGENT).is_some());
}
