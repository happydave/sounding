use super::*;

fn craft() -> VoxelCraft {
    VoxelCraft::new(0.5)
}

/// A single X-normal plate with no neighbours: one submesh, one box, all four
/// edges free rims, and the box is thin along X only.
#[test]
fn lone_plate_is_one_thin_box_with_four_rim_edges() {
    let mut c = craft();
    c.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));

    let subs = panel_submeshes(&c);
    assert_eq!(subs.len(), 1);
    let (m, mesh) = &subs[0];
    assert_eq!(*m, Material::STEEL);
    assert_eq!(mesh.face_count(), 6, "one box per record");

    // Thin along the panel axis: X extent = plate thickness, Y/Z = full cell.
    let ext = |i: usize| {
        let vals: Vec<f32> = mesh.positions.iter().map(|p| p[i]).collect();
        vals.iter().cloned().fold(f32::MIN, f32::max)
            - vals.iter().cloned().fold(f32::MAX, f32::min)
    };
    let t = (c.cell_size * PANEL_FILL) as f32;
    assert!((ext(0) - t).abs() < 1e-6, "thin axis = plate thickness");
    assert!((ext(1) - 0.5).abs() < 1e-6, "full cell face");
    assert!((ext(2) - 0.5).abs() < 1e-6, "full cell face");

    let edges = classify_panel_edges(&c);
    assert_eq!(edges.len(), 4);
    assert!(edges.iter().all(|e| e.class == EdgeClass::Rim));
}

/// Two coplanar adjacent panels share exactly one edge (deduplicated): the seam
/// classifies mullion, the outer boundary rims.
#[test]
fn coplanar_pair_shares_one_mullion_edge() {
    let mut c = craft();
    c.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));
    c.set_face_panel(IVec3::new(0, 1, 0), IVec3::X, Some(Material::STEEL));

    let edges = classify_panel_edges(&c);
    assert_eq!(edges.len(), 7, "4 + 4 edges minus the shared one");
    let mullions: Vec<_> = edges
        .iter()
        .filter(|e| e.class == EdgeClass::Mullion)
        .collect();
    assert_eq!(mullions.len(), 1, "exactly the shared seam");
    assert_eq!(
        edges.iter().filter(|e| e.class == EdgeClass::Rim).count(),
        6
    );
}

/// A plate laminated onto a solid cube's face seats all four edges (rebate takes
/// precedence); a wall standing on a solid deck seats only its bottom edge.
#[test]
fn edges_against_solids_classify_rebate() {
    let mut c = craft();
    c.voxels.push(crate::voxel::Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));
    let edges = classify_panel_edges(&c);
    assert_eq!(edges.len(), 4);
    assert!(
        edges.iter().all(|e| e.class == EdgeClass::Rebate),
        "laminated plate seats on every edge"
    );

    // A free-standing X-normal wall one cell above a solid deck cell: only the
    // edge touching the deck seats.
    let mut c = craft();
    c.voxels.push(crate::voxel::Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c.set_face_panel(IVec3::new(0, 1, 0), IVec3::X, Some(Material::STEEL));
    let edges = classify_panel_edges(&c);
    assert_eq!(edges.len(), 4);
    assert_eq!(
        edges
            .iter()
            .filter(|e| e.class == EdgeClass::Rebate)
            .count(),
        1,
        "only the deck-touching edge seats"
    );
}

/// The framed-window case: a glass pane surrounded by four coplanar structural
/// panels gets mullions on all four of its edges.
#[test]
fn glass_pane_in_a_plate_wall_is_framed_by_mullions() {
    let mut c = craft();
    for (y, z) in [(1, 0), (1, 2), (0, 1), (2, 1)] {
        c.set_face_panel(IVec3::new(0, y, z), IVec3::X, Some(Material::STEEL));
    }
    c.set_face_panel(IVec3::new(0, 1, 1), IVec3::X, Some(Material::GLASS));

    let edges = classify_panel_edges(&c);
    let pane_corner = IVec3::new(1, 1, 1); // the glass face's lower lattice corner
    let pane_edges: Vec<_> = panel_edges(&FacePanel {
        cell: IVec3::new(0, 1, 1),
        axis: Axis::X,
        material: Material::GLASS,
    })
    .to_vec();
    assert_eq!(pane_edges[0].0, pane_corner, "fixture sanity");
    for (origin, axis) in pane_edges {
        let e = edges
            .iter()
            .find(|e| e.origin == origin && e.axis == axis)
            .expect("pane edge classified");
        assert_eq!(e.class, EdgeClass::Mullion, "window frame edge");
    }
}

/// Per-material grouping partitions the records: one submesh per distinct
/// material, box counts summing to the record count; glass groups separately.
#[test]
fn submeshes_partition_records_by_material() {
    let mut c = craft();
    c.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));
    c.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::STEEL));
    c.set_face_panel(IVec3::ZERO, IVec3::Z, Some(Material::GLASS));

    let subs = panel_submeshes(&c);
    assert_eq!(subs.len(), 2, "two distinct panel materials");
    let boxes: usize = subs.iter().map(|(_, m)| m.face_count() / 6).sum();
    assert_eq!(boxes, c.face_panels.len(), "one box per record");
}

/// One trim strip per classified edge, and generation is deterministic
/// (identical craft ⇒ identical vectors).
#[test]
fn trim_mesh_emits_one_strip_per_edge_deterministically() {
    let mut c = craft();
    c.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));
    c.set_face_panel(IVec3::new(0, 1, 0), IVec3::X, Some(Material::STEEL));

    let edges = classify_panel_edges(&c);
    let trim = panel_trim_mesh(&c);
    assert_eq!(trim.face_count(), edges.len() * 6, "one box per edge");

    assert_eq!(trim, panel_trim_mesh(&c), "deterministic trim");
    assert_eq!(
        panel_submeshes(&c),
        panel_submeshes(&c),
        "deterministic plates"
    );
}

/// No panels ⇒ empty output everywhere (panel-less scenes stay untouched).
#[test]
fn no_panels_no_geometry() {
    let c = craft();
    assert!(panel_submeshes(&c).is_empty());
    assert!(classify_panel_edges(&c).is_empty());
    assert_eq!(panel_trim_mesh(&c).face_count(), 0);
}
