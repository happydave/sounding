use super::*;
use crate::voxel::{Material, Voxel};

fn craft_from(cells: &[IVec3]) -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for &cell in cells {
        c.voxels.push(Voxel {
            cell,
            material: Material::ALUMINIUM,
        });
    }
    c
}

#[test]
fn single_voxel_has_six_faces() {
    let m = blocky_mesh(&craft_from(&[IVec3::ZERO]));
    assert_eq!(m.face_count(), 6);
    assert_eq!(m.positions.len(), 24);
    assert_eq!(m.triangle_count(), 12);
    assert_eq!(m.indices.len(), 36);
    // UVs and normals are per-vertex parallel arrays.
    assert_eq!(m.normals.len(), 24);
    assert_eq!(m.uvs.len(), 24);
}

#[test]
fn adjacent_cells_cull_the_shared_face() {
    // A 1×1×2 column: 12 faces naively, minus the shared internal pair → 10.
    let m = blocky_mesh(&craft_from(&[IVec3::new(0, 0, 0), IVec3::new(0, 0, 1)]));
    assert_eq!(m.face_count(), 10);
}

#[test]
fn solid_block_emits_only_the_surface() {
    // A solid 2×2×2 block: only the 6 sides × 4 cells = 24 boundary faces; no interior.
    let mut cells = Vec::new();
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                cells.push(IVec3::new(x, y, z));
            }
        }
    }
    let m = blocky_mesh(&craft_from(&cells));
    assert_eq!(m.face_count(), 24, "surface only, interior faces culled");
}

#[test]
fn cell_size_scales_positions() {
    let mut c = craft_from(&[IVec3::ZERO]);
    c.cell_size = 2.0;
    let m = blocky_mesh(&c);
    // Every coordinate is 0 or cell_size (2.0) for a unit cell at the origin.
    for p in &m.positions {
        for &x in p {
            assert!(x == 0.0 || x == 2.0, "coordinate {x} scaled by cell_size");
        }
    }
}

#[test]
fn face_normals_are_unit_axis_aligned() {
    let m = blocky_mesh(&craft_from(&[IVec3::ZERO]));
    for n in &m.normals {
        let len2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
        assert!((len2 - 1.0).abs() < 1e-6, "unit normal");
    }
}

#[test]
fn empty_craft_is_empty_mesh() {
    let m = blocky_mesh(&VoxelCraft::new(1.0));
    assert!(m.positions.is_empty() && m.indices.is_empty());
    assert_eq!(m.face_count(), 0);
}

#[test]
fn winding_matches_outward_normal() {
    // For each emitted face the geometric winding (c1−c0)×(c2−c0) must agree with the
    // stored outward normal (front faces point outward under CCW back-face culling).
    let m = blocky_mesh(&craft_from(&[IVec3::ZERO]));
    for tri in m.indices.chunks(3).step_by(2) {
        // first triangle of each quad: indices [0,1,2] relative to the quad base
        let p0 = glam::Vec3::from(m.positions[tri[0] as usize]);
        let p1 = glam::Vec3::from(m.positions[tri[1] as usize]);
        let p2 = glam::Vec3::from(m.positions[tri[2] as usize]);
        let face_n = (p1 - p0).cross(p2 - p0).normalize();
        let stored = glam::Vec3::from(m.normals[tri[0] as usize]);
        assert!(
            face_n.dot(stored) > 0.99,
            "winding normal {face_n:?} agrees with stored {stored:?}"
        );
    }
}

// --- WI 583: greedy hull skin ---

/// Total surface area of an axis-aligned-rectangle quad mesh: Σ |(p1−p0)×(p3−p0)|.
fn quad_area_sum(m: &SkinMesh) -> f32 {
    (0..m.positions.len())
        .step_by(4)
        .map(|b| {
            let p0 = glam::Vec3::from(m.positions[b]);
            let p1 = glam::Vec3::from(m.positions[b + 1]);
            let p3 = glam::Vec3::from(m.positions[b + 3]);
            (p1 - p0).cross(p3 - p0).length()
        })
        .sum()
}

fn block(nx: i32, ny: i32, nz: i32) -> VoxelCraft {
    let mut cells = Vec::new();
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                cells.push(IVec3::new(x, y, z));
            }
        }
    }
    craft_from(&cells)
}

#[test]
fn greedy_solid_block_is_six_quads() {
    // Each side of a solid block merges to a single rectangle.
    let m = greedy_mesh(&block(2, 3, 4));
    assert_eq!(m.face_count(), 6, "one merged rectangle per side");
}

#[test]
fn greedy_column_merges_long_sides() {
    // 1×1×2: 4 long sides each merge two cells (4 quads) + 2 end caps = 6 (blocky: 10).
    let c = craft_from(&[IVec3::new(0, 0, 0), IVec3::new(0, 0, 1)]);
    assert_eq!(greedy_mesh(&c).face_count(), 6);
    assert_eq!(blocky_mesh(&c).face_count(), 10);
}

#[test]
fn greedy_single_voxel_matches_blocky() {
    // Nothing to merge: 6 quads, same as blocky.
    let c = craft_from(&[IVec3::ZERO]);
    assert_eq!(greedy_mesh(&c).face_count(), 6);
}

#[test]
fn greedy_conserves_exposed_area() {
    // The merged rectangles cover exactly the exposed surface: greedy area == the
    // naive per-cube exposed area (blocky face count, cell_size 1) — for a block, a
    // column, and a non-rectangular L silhouette.
    let l = craft_from(&[
        IVec3::new(0, 0, 0),
        IVec3::new(1, 0, 0),
        IVec3::new(0, 1, 0),
    ]);
    for c in [block(2, 2, 2), block(1, 1, 3), l] {
        let blocky_area = blocky_mesh(&c).face_count() as f32; // cell_size 1 → area = faces
        assert!(
            (quad_area_sum(&greedy_mesh(&c)) - blocky_area).abs() < 1e-4,
            "greedy area conserved vs blocky"
        );
    }
}

#[test]
fn greedy_has_fewer_vertices_than_blocky() {
    // The 2×2×5 hull the -- skins scene flies: greedy merges the broad faces.
    let hull = block(2, 2, 5);
    let g = greedy_mesh(&hull);
    let b = blocky_mesh(&hull);
    assert!(
        g.positions.len() < b.positions.len(),
        "greedy {} < blocky {} vertices",
        g.positions.len(),
        b.positions.len()
    );
}

#[test]
fn greedy_winding_matches_outward_normal() {
    // Both face signs: geometric winding agrees with the stored normal.
    let m = greedy_mesh(&block(2, 2, 2));
    for tri in m.indices.chunks(3).step_by(2) {
        let p0 = glam::Vec3::from(m.positions[tri[0] as usize]);
        let p1 = glam::Vec3::from(m.positions[tri[1] as usize]);
        let p2 = glam::Vec3::from(m.positions[tri[2] as usize]);
        let face_n = (p1 - p0).cross(p2 - p0).normalize();
        let stored = glam::Vec3::from(m.normals[tri[0] as usize]);
        assert!(face_n.dot(stored) > 0.99, "outward winding");
    }
}

// --- WI 833: shaped-cell emission + coverage-aware culling ---

use crate::shape::{FillMode, Form, ShapedCell};

fn wedge_at(craft: &mut VoxelCraft, cell: IVec3, orientation: u8) {
    craft.voxels.push(Voxel {
        cell,
        material: Material::ALUMINIUM,
    });
    craft.set_shape(ShapedCell {
        cell,
        form: Form::Wedge,
        orientation,
        fill: FillMode::Solid,
    });
}

#[test]
fn a_lone_wedge_emits_its_full_form_in_both_skins() {
    // One shaped wedge, no neighbours: all 8 canonical triangles emit (bottom 2 +
    // back 2 + hypotenuse 2 + two half sides), nothing culled — and the winding
    // still agrees with the stored flat normals.
    let mut c = VoxelCraft::new(1.0);
    wedge_at(&mut c, IVec3::ZERO, 0);
    for m in [blocky_mesh(&c), greedy_mesh(&c)] {
        assert_eq!(m.triangle_count(), 8, "the wedge's own triangles");
        for tri in m.indices.chunks(3) {
            let p0 = glam::Vec3::from(m.positions[tri[0] as usize]);
            let p1 = glam::Vec3::from(m.positions[tri[1] as usize]);
            let p2 = glam::Vec3::from(m.positions[tri[2] as usize]);
            let face_n = (p1 - p0).cross(p2 - p0).normalize();
            let stored = glam::Vec3::from(m.normals[tri[0] as usize]);
            assert!(face_n.dot(stored) > 0.99, "outward winding");
        }
    }
}

#[test]
fn a_fully_mated_face_culls_and_a_buried_half_face_culls() {
    // Wedge (y ≤ z) with a cube behind its full z=1 face: that boundary emits
    // nothing on either side — wedge 8−2=6 triangles, cube 5 faces (10).
    let mut c = VoxelCraft::new(1.0);
    wedge_at(&mut c, IVec3::ZERO, 0);
    c.voxels.push(Voxel {
        cell: IVec3::Z,
        material: Material::ALUMINIUM,
    });
    assert_eq!(blocky_mesh(&c).triangle_count(), 6 + 10);

    // Wedge with a cube beside its half-covered x=1 face: the wedge's half
    // triangle is buried against full coverage (culled, 8−1=7); the cube's face
    // is only partially covered, so it emits all 6 faces (12) — a partial
    // neighbour no longer hides the cube face behind it.
    let mut c = VoxelCraft::new(1.0);
    wedge_at(&mut c, IVec3::ZERO, 0);
    c.voxels.push(Voxel {
        cell: IVec3::X,
        material: Material::ALUMINIUM,
    });
    assert_eq!(blocky_mesh(&c).triangle_count(), 7 + 12);
}

#[test]
fn mated_complementary_wedges_emit_both_half_faces() {
    // The WI 832 seal fixture: complementary wedges across one X boundary seal
    // the sim, but each half-face triangle borders the neighbour's air, so both
    // emit (nothing fully mates) — visible geometry and sealing agree.
    let mask = crate::shape::face_masks(Form::Wedge, 0)[1]; // its x=1 face
    let complement = crate::shape::constants(Form::Wedge)
        .distinct_orientations
        .iter()
        .copied()
        .find(|&o| {
            let m = crate::shape::face_masks(Form::Wedge, o)[0]; // an x=0 face
            crate::shape::masks_seal(&mask, &m) && crate::shape::mask_popcount(&m) < 200
        })
        .expect("a complementary orientation exists");
    let mut c = VoxelCraft::new(1.0);
    wedge_at(&mut c, IVec3::ZERO, 0);
    wedge_at(&mut c, IVec3::X, complement);
    // Both wedges emit all 8 of their triangles: no face is fully mated.
    assert_eq!(blocky_mesh(&c).triangle_count(), 16);
    // And the boundary genuinely seals (the render-vs-seal agreement pin).
    let solid: std::collections::HashSet<IVec3> = c.voxels.iter().map(|v| v.cell).collect();
    assert!(c.boundary_sealed(&solid, IVec3::ZERO, IVec3::X));
}

#[test]
fn an_unshaped_craft_meshes_exactly_as_before() {
    // The fast-path invariant: no shapes ⇒ byte-identical generator output to
    // the original rule (same craft, shapes-free), for both skins.
    let c = block(2, 2, 5);
    assert!(c.shapes.is_empty());
    let m = blocky_mesh(&c);
    assert_eq!(m.face_count(), 2 * (2 * 2 + 2 * 5 + 2 * 5));
    assert_eq!(greedy_mesh(&c).face_count(), 6);
}

#[test]
fn greedy_still_merges_unshaped_cells_around_a_shaped_island() {
    // A 1×1×3 column whose middle cell is a wedge: the two unshaped end cells
    // still merge/emit their own faces; the wedge emits as a form island. The
    // craft renders with no holes: total triangles = ends' quads × 2 + wedge's
    // (8 − culled full faces).
    let mut c = VoxelCraft::new(1.0);
    for z in [0, 2] {
        c.voxels.push(Voxel {
            cell: IVec3::new(0, 0, z),
            material: Material::ALUMINIUM,
        });
    }
    // Wedge y ≤ z at the middle: full z=1 face mates the z=2 cube (culled);
    // its z=0 face is empty (nothing to cull); bottom y=0 face borders air.
    wedge_at(&mut c, IVec3::new(0, 0, 1), 0);
    let m = greedy_mesh(&c);
    // End cubes: z=0 cube emits 5 faces toward air + its z=1 face (the wedge
    // covers none of that face's plane — wedge z=0 coverage is empty) = 6;
    // z=2 cube emits 5 (its z=0 face fully mated by the wedge's full z=1 face
    // — culled). Wedge: 8 − 2 (z=1 mated) = 6 triangles.
    assert_eq!(m.triangle_count(), 6 * 2 + 5 * 2 + 6);
}

#[test]
fn greedy_tiles_uvs_across_merged_rectangle() {
    // A solid block's merged side spans multiple cells; its UVs must reach the cell
    // dimensions (tiling), not stay within [0,1] (stretched).
    let m = greedy_mesh(&block(2, 2, 2));
    let max_u = m.uvs.iter().map(|uv| uv[0]).fold(0.0_f32, f32::max);
    assert!(
        max_u >= 2.0,
        "UVs tile across the merged rectangle (got {max_u})"
    );
}
