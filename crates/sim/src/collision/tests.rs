use super::*;
use crate::voxel::{Material, Voxel};
use glam::IVec3;

fn craft_from(cells: &[IVec3], cell_size: f64) -> VoxelCraft {
    let mut c = VoxelCraft::new(cell_size);
    for &cell in cells {
        c.voxels.push(Voxel {
            cell,
            material: Material::ALUMINIUM,
        });
    }
    c
}

fn boxes(shape: &CollisionShape) -> &[BoxShape] {
    match shape {
        CollisionShape::CuboidCompound(b) => b,
        _ => panic!("expected a cuboid compound"),
    }
}

#[test]
fn single_cell_box_centre_and_extents() {
    let shape = craft_collision_shape(&craft_from(&[IVec3::ZERO], 2.0));
    let b = boxes(&shape);
    assert_eq!(b.len(), 1);
    assert_eq!(b[0].center, DVec3::splat(1.0)); // cell centre at half a 2 m cell
    assert_eq!(b[0].half_extents, DVec3::splat(1.0));
}

#[test]
fn compound_covers_the_solid_volume() {
    // One box per cell; total box volume == occupied voxel volume (no gaps/overhang).
    let cells: Vec<_> = (0..2)
        .flat_map(|x| (0..2).flat_map(move |y| (0..2).map(move |z| IVec3::new(x, y, z))))
        .collect();
    let craft = craft_from(&cells, 0.5);
    let shape = craft_collision_shape(&craft);
    let b = boxes(&shape);
    assert_eq!(b.len(), 8);
    let box_vol: f64 = b
        .iter()
        .map(|bx| 8.0 * bx.half_extents.x * bx.half_extents.y * bx.half_extents.z)
        .sum();
    assert!((box_vol - craft.occupied_volume()).abs() < 1e-9);
}

#[test]
fn bounds_aabb_and_sphere_enclose_the_craft() {
    let craft = craft_from(&[IVec3::ZERO, IVec3::new(2, 0, 0)], 1.0);
    let bounds = craft_bounds(&craft).unwrap();
    assert_eq!(bounds.aabb_min, DVec3::ZERO);
    assert_eq!(bounds.aabb_max, DVec3::new(3.0, 1.0, 1.0)); // cells 0 and 2 occupied
                                                            // The sphere encloses every box corner.
    let shape = craft_collision_shape(&craft);
    for bx in boxes(&shape) {
        let far = bx.center + bx.half_extents;
        assert!((far - bounds.sphere_center).length() <= bounds.sphere_radius + 1e-9);
    }
}

#[test]
fn empty_craft_has_no_bounds_and_empty_compound() {
    let craft = VoxelCraft::new(1.0);
    assert!(craft_bounds(&craft).is_none());
    assert!(boxes(&craft_collision_shape(&craft)).is_empty());
}

#[test]
fn ground_half_space_is_upward_plane() {
    match ground_half_space(5.0) {
        CollisionShape::HalfSpace { normal, offset } => {
            assert_eq!(normal, DVec3::Y);
            assert_eq!(offset, 5.0);
        }
        _ => panic!("expected a half-space"),
    }
}

#[test]
fn a_shaped_cell_contributes_its_form_hull_and_a_shell_matches_its_solid() {
    // WI 837: the wedge cell becomes its 6-vertex oriented hull (inside the
    // cell box, the two empty top-front cube corners absent — the phantom
    // corners are not in the geometry at all); unshaped neighbours stay
    // boxes; a shell twin produces the identical shape (solid-for-topology).
    use crate::shape::{FillMode, Form, ShapedCell};
    use glam::IVec3;
    let mut craft = craft_from(&[IVec3::ZERO, IVec3::new(1, 0, 0)], 2.0);
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let shape = craft_collision_shape(&craft);
    let CollisionShape::Compound { boxes, convexes } = &shape else {
        panic!("a shaped craft is a mixed compound");
    };
    assert_eq!(boxes.len(), 1, "the unshaped neighbour stays a box");
    assert_eq!(convexes.len(), 1);
    let pts = &convexes[0].points;
    assert_eq!(pts.len(), 6, "the wedge hull has six vertices");
    for p in pts {
        for i in 0..3 {
            assert!(
                (-1e-12..=2.0 + 1e-12).contains(&p[i]),
                "inside the cell box"
            );
        }
    }
    for empty in [DVec3::new(0.0, 2.0, 0.0), DVec3::new(2.0, 2.0, 0.0)] {
        assert!(
            pts.iter().all(|p| (*p - empty).length() > 1e-9),
            "no phantom corner at {empty:?}"
        );
    }
    let mut shell = craft.clone();
    shell.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Shell,
    });
    assert_eq!(
        craft_collision_shape(&shell),
        shape,
        "a shell collides as its solid form"
    );
    // And the fast path: clearing the record restores the exact box compound.
    let mut plain = craft.clone();
    plain.clear_shape(IVec3::ZERO);
    assert!(matches!(
        craft_collision_shape(&plain),
        CollisionShape::CuboidCompound(b) if b.len() == 2
    ));
}

#[test]
fn a_shed_plate_has_a_thin_collision_box_and_bounds() {
    // WI 828: a plate-only fragment collides as its thin plate — full face
    // span tangentially, plate thickness along the normal — so shed plates
    // land on the pad instead of ghosting through it.
    use crate::voxel::PANEL_FILL;
    let mut craft = VoxelCraft::new(2.0);
    craft.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    let b = boxes(&craft_collision_shape(&craft)).to_vec();
    assert_eq!(b.len(), 1);
    assert_eq!(b[0].center, DVec3::new(1.0, 2.0, 1.0)); // the +Y face centre
    assert_eq!(
        b[0].half_extents,
        DVec3::new(1.0, 0.5 * PANEL_FILL * 2.0, 1.0) // tangent half-cells, thin normal
    );
    let bounds = craft_bounds(&craft).expect("a plate bounds itself");
    assert!(
        bounds.aabb_max.y - bounds.aabb_min.y < 0.5,
        "thin along the normal"
    );
    assert!((bounds.aabb_max.x - bounds.aabb_min.x - 2.0).abs() < 1e-9);
}
