use super::*;

#[test]
fn the_rotation_table_is_a_frozen_contract() {
    let rots = rotations();
    assert_eq!(rots.len(), 24);
    // Index 0 = identity — persisted orientation indices depend on this.
    assert!((rots[0] - DMat3::IDENTITY).abs_diff_eq(DMat3::ZERO, 1e-12));
    // Every entry is a proper rotation with integer entries.
    for r in rots.iter() {
        assert!((r.determinant() - 1.0).abs() < 1e-12);
        let should_be_identity = *r * r.transpose();
        assert!(should_be_identity.abs_diff_eq(DMat3::IDENTITY, 1e-12));
    }
    // All distinct.
    for i in 0..24 {
        for j in (i + 1)..24 {
            assert!(!rots[i].abs_diff_eq(rots[j], 1e-9), "{i} == {j}");
        }
    }
}

#[test]
fn cube_constants_match_hand_values() {
    let c = constants(Form::Cube);
    assert!((c.volume - 1.0).abs() < 1e-12);
    assert!((c.centroid - DVec3::splat(0.5)).length() < 1e-12);
    // Unit cube about its centre: diag 1/6, products zero.
    for i in 0..3 {
        for j in 0..3 {
            let want = if i == j { 1.0 / 6.0 } else { 0.0 };
            assert!(
                (c.unit_inertia.col(i)[j] - want).abs() < 1e-12,
                "I[{i}][{j}]"
            );
        }
    }
    assert_eq!(c.face_coverage, [1.0; 6]);
    assert!((c.shell_area - 6.0).abs() < 1e-12);
    assert!(
        (c.shell_centroid - DVec3::splat(0.5)).length() < 1e-12,
        "a cube's skin is centred on the cell (WI 836)"
    );
    assert_eq!(
        c.distinct_orientations,
        vec![0],
        "a cube has one orientation"
    );
}

#[test]
fn shell_centroids_match_hand_values_and_stay_inside_the_cell() {
    // WI 836: the wedge's five boundary faces — bottom y=0 (area 1, centroid
    // y 0), back z=1 (area 1, centroid y 1/2), two half-triangle sides (area
    // 1/2 each, centroid y 1/3), the hypotenuse quad (area √2, centroid y
    // 1/2) — give skin 3 + √2 and ȳ = (5/6 + √2/2)/(3 + √2), independent
    // arithmetic to the derivation's fold.
    let c = constants(Form::Wedge);
    let root2 = 2.0_f64.sqrt();
    assert!((c.shell_area - (3.0 + root2)).abs() < 1e-12);
    let want_y = (5.0 / 6.0 + root2 / 2.0) / (3.0 + root2);
    assert!((c.shell_centroid.x - 0.5).abs() < 1e-12);
    assert!((c.shell_centroid.y - want_y).abs() < 1e-12);
    // The wedge maps to itself under (y, z) → (1−z, 1−y), forcing y + z = 1.
    assert!((c.shell_centroid.y + c.shell_centroid.z - 1.0).abs() < 1e-12);
    // Every catalog form's skin centroid sits strictly inside the unit cell.
    for form in FORMS {
        let sc = constants(form).shell_centroid;
        for i in 0..3 {
            assert!(sc[i] > 0.0 && sc[i] < 1.0, "{form:?} axis {i}: {sc:?}");
        }
    }
    // The oriented accessor rotates about the cell centre like the solid
    // centroid's: identity is a no-op.
    assert!((c.shell_centroid_oriented(0) - c.shell_centroid).length() < 1e-12);
}

#[test]
fn wedge_constants_match_hand_values() {
    // The ramp y ≤ z: volume 1/2; centroid (1/2, 1/3, 2/3); faces — bottom
    // (y=0) and back (z=1) full, sides (x=0, x=1) half, top and front empty.
    let c = constants(Form::Wedge);
    assert!((c.volume - 0.5).abs() < 1e-12);
    assert!((c.centroid - DVec3::new(0.5, 1.0 / 3.0, 2.0 / 3.0)).length() < 1e-12);
    let cov = c.face_coverage;
    assert!((cov[0] - 0.5).abs() < 1e-12 && (cov[1] - 0.5).abs() < 1e-12); // x sides
    assert!((cov[2] - 1.0).abs() < 1e-12, "bottom full");
    assert!(cov[3].abs() < 1e-12, "top empty");
    assert!(cov[4].abs() < 1e-12, "front (z=0) empty");
    assert!((cov[5] - 1.0).abs() < 1e-12, "back full");
    // Analytic prism inertia about the centroid (unit density, mass 1/2):
    // for the right prism over triangle {(y,z): y ≤ z} with unit x-extent:
    //   ∫x² = 1/6 (about centroid x: m/12 = 1/24? — computed from moments)
    // Cross-check numerically instead against independent second moments:
    //   S over the wedge: Sxx = m/3? Use direct integrals:
    //   ∫∫∫_{y≤z} x² = 1/2·1/3 = 1/6; ∫ y² = ∫_z z³/3 = 1/12; ∫ z² = 1/4;
    //   ∫ xy = 1/2·... (x independent: mean x = 1/2): ∫xy = 1/2·∫y = 1/2·(1/6)=1/12;
    //   ∫ y over region = ∫_z z²/2 = 1/6; ∫ z = ∫ z·z = 1/3; ∫ x = 1/2·1/2 = 1/4.
    //   ∫ yz = ∫_z z·z²/2 = 1/8; ∫ xz = 1/2·1/3 = 1/6.
    let m = 0.5;
    let (cx, cy, cz) = (0.5, 1.0 / 3.0, 2.0 / 3.0);
    let (sxx, syy, szz) = (1.0 / 6.0, 1.0 / 12.0, 1.0 / 4.0);
    let (sxy, sxz, syz) = (1.0 / 12.0, 1.0 / 6.0, 1.0 / 8.0);
    let want_ixx = (syy + szz) - m * (cy * cy + cz * cz);
    let want_iyy = (sxx + szz) - m * (cx * cx + cz * cz);
    let want_izz = (sxx + syy) - m * (cx * cx + cy * cy);
    let want_ixy = -(sxy - m * cx * cy);
    let want_ixz = -(sxz - m * cx * cz);
    let want_iyz = -(syz - m * cy * cz);
    let i = c.unit_inertia;
    assert!((i.col(0).x - want_ixx).abs() < 1e-12);
    assert!((i.col(1).y - want_iyy).abs() < 1e-12);
    assert!((i.col(2).z - want_izz).abs() < 1e-12);
    assert!((i.col(1).x - want_ixy).abs() < 1e-12);
    assert!((i.col(2).x - want_ixz).abs() < 1e-12);
    assert!((i.col(2).y - want_iyz).abs() < 1e-12);
    assert_eq!(c.distinct_orientations.len(), 12, "wedge symmetry order 2");
}

#[test]
fn the_whole_catalog_is_admitted_with_expected_volumes() {
    let want = [
        (Form::Cube, 1.0),
        (Form::Wedge, 0.5),
        (Form::OuterCorner, 1.0 / 6.0),
        (Form::InnerCorner, 5.0 / 6.0),
        (Form::SlopeLow, 0.25),
        (Form::SlopeHigh, 0.75),
    ];
    for (form, volume) in want {
        let c = constants(form);
        assert!(
            (c.volume - volume).abs() < 1e-12,
            "{form:?}: {} vs {volume}",
            c.volume
        );
    }
    // The shallow pair mates: low's back profile equals high's front profile.
    let low = constants(Form::SlopeLow);
    let high = constants(Form::SlopeHigh);
    assert!(
        (low.face_coverage[5] - 0.5).abs() < 1e-12,
        "low back half-covered"
    );
    assert!(
        (high.face_coverage[4] - 0.5).abs() < 1e-12,
        "high front half-covered"
    );
}

#[test]
fn derivation_rejects_invariant_violations() {
    // Open mesh: a cube missing a face.
    let mut open = form_mesh(Form::Cube);
    open.triangles.truncate(10);
    assert!(derive_form(Form::Cube, &open)
        .unwrap_err()
        .contains("open mesh"));

    // Disconnected solid: two separated slabs in one cell.
    let slab = |x0: f64, x1: f64| -> (Vec<DVec3>, Vec<[usize; 3]>) {
        let v = vec![
            DVec3::new(x0, 0., 0.),
            DVec3::new(x1, 0., 0.),
            DVec3::new(x1, 1., 0.),
            DVec3::new(x0, 1., 0.),
            DVec3::new(x0, 0., 1.),
            DVec3::new(x1, 0., 1.),
            DVec3::new(x1, 1., 1.),
            DVec3::new(x0, 1., 1.),
        ];
        let t = form_mesh(Form::Cube).triangles;
        (v, t)
    };
    let (va, ta) = slab(0.0, 0.2);
    let (vb, tb) = slab(0.8, 1.0);
    let mut vertices = va;
    let offset = vertices.len();
    vertices.extend(vb);
    let mut triangles = ta;
    triangles.extend(tb.iter().map(|t| t.map(|i| i + offset)));
    let err = derive_form(
        Form::Cube,
        &FormMesh {
            vertices,
            triangles,
        },
    )
    .unwrap_err();
    assert!(
        err.contains("solid is not a single connected region"),
        "{err}"
    );

    // Inward winding: negative volume.
    let mut flipped = form_mesh(Form::Wedge);
    for t in &mut flipped.triangles {
        t.swap(1, 2);
    }
    assert!(derive_form(Form::Wedge, &flipped)
        .unwrap_err()
        .contains("volume"));
}

#[test]
fn face_masks_seal_complements_and_vent_duplicates() {
    // WI 832 mask level: a cube's faces are all FULL; the canonical wedge's
    // x1 face ({y ≤ z}) plus the diag(1,−1,−1)-rotated wedge's x0 face
    // ({y ≥ z}) jointly cover the boundary; two identical halves do not.
    assert!(face_masks(Form::Cube, 0).iter().all(|m| *m == MASK_FULL));
    let complement = rotations()
        .iter()
        .position(|r| r.abs_diff_eq(DMat3::from_diagonal(DVec3::new(1.0, -1.0, -1.0)), 1e-12))
        .unwrap() as u8;
    let a = face_masks(Form::Wedge, 0)[1];
    let b = face_masks(Form::Wedge, complement)[0];
    assert!(masks_seal(&a, &b), "complements cover the boundary");
    let same = face_masks(Form::Wedge, 0)[0];
    assert!(!masks_seal(&a, &same), "duplicate halves leave a gap");
    // Half coverage reads as ~half the samples (the jitter tie-breaks the
    // diagonal to one side).
    let n = mask_popcount(&a);
    assert!((100..156).contains(&n), "half face ≈ half the samples: {n}");
    assert_eq!(
        mask_popcount(&a) + mask_popcount(&b),
        256,
        "exact complements partition the samples"
    );
}

#[test]
fn overlap_and_seal_answer_consistently_on_one_pair() {
    // WI 835: the vocabulary's two closure operations, mutually pinned on
    // the mated-complement fixture — AND overlaps zero exactly where OR
    // seals (the partition property, from both sides).
    let a = face_masks(Form::Wedge, 0)[1];
    let complement = constants(Form::Wedge)
        .distinct_orientations
        .iter()
        .copied()
        .find(|&o| {
            let m = face_masks(Form::Wedge, o)[0];
            masks_seal(&a, &m) && mask_popcount(&m) < 200
        })
        .expect("a complementary orientation exists");
    let b = face_masks(Form::Wedge, complement)[0];
    assert!(masks_seal(&a, &b), "complements seal");
    assert_eq!(masks_overlap(&a, &b), 0, "and overlap nothing");
    // Degenerate anchors: full-vs-full is total; anything vs full is its
    // own popcount.
    assert_eq!(masks_overlap(&MASK_FULL, &MASK_FULL), 256);
    assert_eq!(masks_overlap(&a, &MASK_FULL), mask_popcount(&a));
    assert_eq!(masks_overlap(&a, &MASK_EMPTY), 0);
}

#[test]
fn the_outline_is_the_crease_edges_of_each_form() {
    // WI 833: the ghost wireframe drops triangulation diagonals and keeps the
    // polyhedron's real edges — cube 12, wedge (triangular prism) 9,
    // outer-corner tetrahedron 6.
    assert_eq!(form_outline(Form::Cube, 0).len(), 12);
    assert_eq!(form_outline(Form::Wedge, 0).len(), 9);
    assert_eq!(form_outline(Form::OuterCorner, 0).len(), 6);
}

#[test]
fn the_outline_rotates_with_the_orientation() {
    // Every oriented outline endpoint is the rotation of a canonical endpoint,
    // and stays inside the unit cell (rotation is about the cell centre).
    for &o in &constants(Form::Wedge).distinct_orientations {
        let base = form_outline(Form::Wedge, 0);
        let oriented = form_outline(Form::Wedge, o);
        assert_eq!(base.len(), oriented.len());
        let r = rotations()[o as usize];
        let map = |p: DVec3| r * (p - DVec3::splat(0.5)) + DVec3::splat(0.5);
        for ((a0, b0), (a, b)) in base.iter().zip(oriented.iter()) {
            assert!((map(*a0) - *a).length() < 1e-12);
            assert!((map(*b0) - *b).length() < 1e-12);
            for p in [a, b] {
                assert!((-1e-9..=1.0 + 1e-9).contains(&p.x));
                assert!((-1e-9..=1.0 + 1e-9).contains(&p.y));
                assert!((-1e-9..=1.0 + 1e-9).contains(&p.z));
            }
        }
    }
}

#[test]
fn oriented_centroid_and_inertia_transform_as_the_rotation() {
    let c = constants(Form::Wedge);
    for &o in &c.distinct_orientations {
        let r = rotations()[o as usize];
        let want = r * (c.centroid - DVec3::splat(0.5)) + DVec3::splat(0.5);
        assert!((c.centroid_oriented(o) - want).length() < 1e-12);
        let i = c.unit_inertia_oriented(o);
        // Still symmetric, same trace (rotation preserves it).
        assert!((i.col(0).y - i.col(1).x).abs() < 1e-12);
        let trace = |m: DMat3| m.col(0).x + m.col(1).y + m.col(2).z;
        assert!((trace(i) - trace(c.unit_inertia)).abs() < 1e-12);
    }
}
