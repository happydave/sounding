use super::*;

#[test]
fn cell_scaled_suspension_is_short_and_sprung() {
    // The strut's ride height and travel scale with the build (WI 630): a small build gets a short
    // strut, not the fixed 0.35 m one that reached far below the hub and glued a tipping rover's
    // raised wheels to the ground. A 0.1 m build's strut is far shorter than that old fixed value.
    let s = SuspensionSpec::for_cell_size(0.1);
    assert!(!s.rigid);
    assert!(
        s.rest_length < 0.1,
        "rest_length should scale down with the cell"
    );
    assert!(
        s.travel < s.rest_length,
        "travel is a fraction of the ride height"
    );
    // Doubling the cell doubles the ride height.
    let big = SuspensionSpec::for_cell_size(0.2);
    assert!((big.rest_length - 2.0 * s.rest_length).abs() < 1e-12);
}

/// Builds a solid rectangular block of cells, all of `material`.
fn block(nx: i32, ny: i32, nz: i32, cell_size: f64, material: Material) -> VoxelCraft {
    let mut craft = VoxelCraft::new(cell_size);
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                craft.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material,
                });
            }
        }
    }
    craft
}

#[test]
fn device_mass_scales_with_cell_volume_and_is_voxel_comparable() {
    // Mass scales with the cube of cell size (WI 615): doubling the cell ⇒ 8× mass.
    for kind in [
        DeviceKind::Command,
        DeviceKind::Computer,
        DeviceKind::Battery,
        DeviceKind::Engine,
        DeviceKind::Tank,
    ] {
        let m01 = device_mass(kind, 0.1);
        let m02 = device_mass(kind, 0.2);
        assert!(
            (m02 - 8.0 * m01).abs() < 1e-9,
            "device mass must scale with cell³"
        );
        // At 0.1 m a device is comparable to a FRAME-ish structural voxel (~1.6 kg), not 10–100×.
        let frame_voxel = 1_600.0 * 0.1 * 0.1 * 0.1; // ≈1.6 kg
        assert!(
            m01 > 0.2 * frame_voxel && m01 < 5.0 * frame_voxel,
            "device {kind:?} mass {m01} kg not voxel-comparable at 0.1 m"
        );
    }
}

#[test]
fn single_voxel_mass_and_com() {
    let craft = block(
        1,
        1,
        1,
        2.0,
        Material {
            density: 1_000.0,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    );
    let mp = craft.mass_properties().unwrap();
    // mass = density × cell³ = 1000 × 8 = 8000 kg.
    assert!((mp.mass - 8_000.0).abs() < 1e-6);
    // centre at the cell centre (1,1,1) for a 2 m cell at origin.
    assert!((mp.center_of_mass - DVec3::splat(1.0)).length() < 1e-9);
}

#[test]
fn attached_part_shifts_com_and_inertia() {
    // A symmetric block: CoM at its geometric centre, finite inertia.
    let base = block(2, 2, 2, 1.0, Material::COMPOSITE);
    let mp0 = base.mass_properties().unwrap();

    // Mount a heavy part outboard (+x) and low (−y) of the block.
    let mut craft = base.clone();
    let mount = DVec3::new(4.0, -1.0, 1.0);
    craft.parts.push(Part {
        mount,
        mass: 500.0,
        kind: PartKind::Seat,
        station: None,
    });
    let mp = craft.mass_properties().unwrap();

    // Mass grows by exactly the part mass.
    assert!((mp.mass - (mp0.mass + 500.0)).abs() < 1e-9);
    // CoM shifts toward the part: +x and −y of the bare centre.
    assert!(mp.center_of_mass.x > mp0.center_of_mass.x);
    assert!(mp.center_of_mass.y < mp0.center_of_mass.y);
    // The outboard mass raises the moments about the axes orthogonal to its offset
    // (parallel-axis): an outboard +x/−y mass increases izz (about z).
    assert!(mp.inertia.col(2).z > mp0.inertia.col(2).z);
}

#[test]
fn uniform_block_inertia_matches_analytic_box() {
    let (nx, ny, nz) = (4, 2, 6);
    let s = 0.5;
    let density = 1_200.0;
    let craft = block(
        nx,
        ny,
        nz,
        s,
        Material {
            density,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    );
    let mp = craft.mass_properties().unwrap();

    let (lx, ly, lz) = (nx as f64 * s, ny as f64 * s, nz as f64 * s);
    let m = mp.mass;
    let exp_ixx = m / 12.0 * (ly * ly + lz * lz);
    let exp_iyy = m / 12.0 * (lx * lx + lz * lz);
    let exp_izz = m / 12.0 * (lx * lx + ly * ly);

    // A filled box is exactly the sum of its unit cubes, so this matches tightly.
    assert!((mp.inertia.col(0).x - exp_ixx).abs() < 1e-6 * exp_ixx);
    assert!((mp.inertia.col(1).y - exp_iyy).abs() < 1e-6 * exp_iyy);
    assert!((mp.inertia.col(2).z - exp_izz).abs() < 1e-6 * exp_izz);
    // Off-diagonals vanish for an axis-aligned box about its centre.
    assert!(mp.inertia.col(0).y.abs() < 1e-6 * exp_ixx);
    assert!(mp.inertia.col(0).z.abs() < 1e-6 * exp_ixx);
    // Symmetric.
    assert!((mp.inertia.col(0).y - mp.inertia.col(1).x).abs() < 1e-12);
}

#[test]
fn principal_moments_recover_box_diagonal() {
    let craft = block(
        4,
        2,
        6,
        0.5,
        Material {
            density: 1_200.0,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    );
    let mp = craft.mass_properties().unwrap();
    // For an axis-aligned box the principal moments equal the diagonal entries.
    let mut got = [
        mp.principal_moments.x,
        mp.principal_moments.y,
        mp.principal_moments.z,
    ];
    let mut diag = [
        mp.inertia.col(0).x,
        mp.inertia.col(1).y,
        mp.inertia.col(2).z,
    ];
    got.sort_by(|a, b| a.partial_cmp(b).unwrap());
    diag.sort_by(|a, b| a.partial_cmp(b).unwrap());
    for (g, d) in got.iter().zip(diag.iter()) {
        assert!((g - d).abs() < 1e-6 * d);
    }
}

#[test]
fn center_of_mass_offsets_toward_heavier_region() {
    // Two equal-size cells, one denser; CoM shifts toward the dense one.
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material {
            density: 1_000.0,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(1, 0, 0),
        material: Material {
            density: 3_000.0,
            strength: 1.0e9,
            thermal: Thermal::INERT,
        },
    });
    let mp = craft.mass_properties().unwrap();
    // Cell centres at x=0.5 and x=1.5; mass-weighted mean > 1.0 (midpoint).
    assert!(mp.center_of_mass.x > 1.0);
    assert!(mp.center_of_mass.x < 1.5);
}

#[test]
fn a_wedge_cell_masses_half_a_cube_at_its_centroid() {
    // WI 831: one aluminium wedge at the origin (canonical: the ramp y ≤ z).
    // Mass = ρ·s³/2; CoM at the wedge centroid (1/2, 1/3, 2/3)·s.
    use crate::shape::{FillMode, Form, ShapedCell};
    let s = 0.5;
    let mut craft = VoxelCraft::new(s);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let full = craft.mass_properties().unwrap();
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let mp = craft.mass_properties().unwrap();
    assert!(
        (mp.mass - 0.5 * full.mass).abs() < 1e-9,
        "half a cube's mass"
    );
    let want = DVec3::new(0.5, 1.0 / 3.0, 2.0 / 3.0) * s;
    assert!(
        (mp.center_of_mass - want).length() < 1e-12,
        "CoM at the wedge centroid: {} vs {want}",
        mp.center_of_mass
    );
    // Clearing the shape restores the full cube exactly.
    craft.clear_shape(IVec3::ZERO);
    let back = craft.mass_properties().unwrap();
    assert!((back.mass - full.mass).abs() < 1e-12);
}

#[test]
fn rotating_a_wedge_moves_com_and_inertia_as_the_rotation() {
    use crate::shape::{constants, rotations, FillMode, Form, ShapedCell};
    let s = 1.0;
    let base = |orientation: u8| {
        let mut craft = VoxelCraft::new(s);
        craft.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::STEEL,
        });
        craft.set_shape(ShapedCell {
            cell: IVec3::ZERO,
            form: Form::Wedge,
            orientation,
            fill: FillMode::Solid,
        });
        craft.mass_properties().unwrap()
    };
    let c = constants(Form::Wedge);
    for &o in &c.distinct_orientations {
        let mp = base(o);
        let r = rotations()[o as usize];
        let want_com = r * (c.centroid - DVec3::splat(0.5)) + DVec3::splat(0.5);
        assert!(
            (mp.center_of_mass - want_com).length() < 1e-12,
            "orientation {o}"
        );
        // The craft inertia about the CoM is the rotated form inertia
        // (single voxel at its own centroid — no parallel-axis term).
        let want_i = r * c.unit_inertia * r.transpose() * Material::STEEL.density;
        assert!(
            (mp.inertia - want_i).abs_diff_eq(DMat3::ZERO, 1e-9),
            "orientation {o}: inertia mismatch"
        );
    }
}

// --- WI 834: shaped cells present fractional station areas (design R2).
// The WI 832 staging pin (`the_aero_envelope_ignores_shaped_cells_until_
// wi_834`) was deleted by this stage, as designed, and replaced by the
// positive tests below.

/// The 3×3×3 hull with a one-cell central cavity (the WI 832 fixture).
fn cavity_hull() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                if !(x == 1 && y == 1 && z == 1) {
                    c.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
    }
    c
}

fn shape_wedge(craft: &mut VoxelCraft, cell: IVec3, orientation: u8) {
    use crate::shape::{FillMode, Form, ShapedCell};
    craft.set_shape(ShapedCell {
        cell,
        form: Form::Wedge,
        orientation,
        fill: FillMode::Solid,
    });
}

#[test]
fn a_wedge_faired_shoulder_smooths_the_area_curve() {
    // The workitem's headline AC: a 2×2 body with a 1×1 nose stub steps
    // [4, 4, 4, 1]; wedging the three shoulder cells fairs it to
    // [4, 4, 2.5, 1] — the same occupancy is strictly smoother (one
    // 3-cell² step spread into 1.5 + 1.5) over the same peak area. At
    // mean-slice granularity shaping smooths *transitions* — the
    // area-ruling factor scores interior steps only.
    use crate::aero::area_ruling_factor;
    let build = |shaped: bool| {
        let mut c = VoxelCraft::new(1.0);
        for x in 0..3 {
            for y in 0..2 {
                for z in 0..2 {
                    c.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
        c.voxels.push(Voxel {
            cell: IVec3::new(3, 0, 0),
            material: Material::ALUMINIUM,
        });
        if shaped {
            for cell in [
                IVec3::new(2, 1, 0),
                IVec3::new(2, 0, 1),
                IVec3::new(2, 1, 1),
            ] {
                shape_wedge(&mut c, cell, 0);
            }
        }
        c
    };
    let stepped = build(false).area_curve(Axis::X);
    let faired = build(true).area_curve(Axis::X);
    assert_eq!(
        stepped,
        vec![(0, 4.0), (1, 4.0), (2, 4.0), (3, 1.0)],
        "the unshaped stub steps"
    );
    assert_eq!(
        faired,
        vec![(0, 4.0), (1, 4.0), (2, 2.5), (3, 1.0)],
        "the wedged shoulder fairs the transition"
    );
    let (fs, ff) = (area_ruling_factor(&stepped), area_ruling_factor(&faired));
    assert!(ff < fs, "faired {ff} strictly smoother than stepped {fs}");
    let peak = |c: &[(i32, f64)]| c.iter().map(|&(_, a)| a).fold(0.0_f64, f64::max);
    assert_eq!(peak(&stepped), peak(&faired), "same peak area");
}

#[test]
fn an_enclosed_wedge_remainder_counts_fully_and_an_exterior_one_does_not() {
    // Design R2, both halves on the WI 832 hull: a wedge whose open half
    // sits inside the sealed hull presents the full cell (the curve is the
    // unshaped hull's, exactly); a wedge whose open half faces the
    // exterior presents only its solid half (its station drops by the
    // remainder × cell²) — and the cavity stays sealed either way.
    use crate::shape::rotations;
    use glam::DMat3;
    let orientation_of = |want: DMat3| -> u8 {
        rotations()
            .iter()
            .position(|r| r.abs_diff_eq(want, 1e-12))
            .expect("rotation in the table") as u8
    };
    let plain = cavity_hull();
    let wedge_cell = IVec3::new(1, 1, 0);

    // Full face outward (−Z): the remainder joins the sealed cavity.
    let mut enclosed = cavity_hull();
    let out = orientation_of(DMat3::from_diagonal(glam::DVec3::new(-1.0, 1.0, -1.0)));
    shape_wedge(&mut enclosed, wedge_cell, out);
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(
            enclosed.area_curve(axis),
            plain.area_curve(axis),
            "enclosed remainder counts fully"
        );
    }

    // Identity: the full face points at the cavity (+Z), the open half at
    // the exterior — the remainder vents, the solid half presents.
    let mut vented = cavity_hull();
    shape_wedge(&mut vented, wedge_cell, 0);
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        let station = match axis {
            Axis::X => wedge_cell.x,
            Axis::Y => wedge_cell.y,
            Axis::Z => wedge_cell.z,
        };
        let expected: Vec<(i32, f64)> = plain
            .area_curve(axis)
            .into_iter()
            .map(|(s, a)| (s, if s == station { a - 0.5 } else { a }))
            .collect();
        assert_eq!(vented.area_curve(axis), expected);
    }
}

#[test]
fn a_cavity_behind_a_half_open_wall_vents_from_the_curve() {
    // The mode flip's topology: the exterior flows *through* a shaped
    // cell's open faces (exactly as the compartment fill does — one flood,
    // one semantics), so the WI 832 vented orientation empties the cavity
    // from the envelope: structure presents, the cavity and the wedge's
    // remainder do not.
    use crate::shape::{constants, face_masks, mask_popcount, Form};
    // A wedge orientation whose two Z faces are both partial (the WI 832
    // compartments fixture's mask-searched vented case).
    let partial = |m: &crate::shape::FaceMask| {
        let n = mask_popcount(m);
        n > 0 && n < 256
    };
    let vented_o = constants(Form::Wedge)
        .distinct_orientations
        .iter()
        .copied()
        .find(|&o| {
            let masks = face_masks(Form::Wedge, o);
            partial(&masks[4]) && partial(&masks[5])
        })
        .expect("a both-z-partial orientation exists");
    let mut c = cavity_hull();
    shape_wedge(&mut c, IVec3::new(1, 1, 0), vented_o);
    // Along X: stations 0 and 2 are solid 3×3 walls (9); station 1 loses
    // the cavity (1.0) and the wedge's remainder (0.5).
    assert_eq!(
        c.area_curve(Axis::X),
        vec![(0, 9.0), (1, 7.5), (2, 9.0)],
        "the cavity and the remainder vent; the structure presents"
    );
}

#[test]
fn a_lone_shaped_cell_presents_its_mean_slice_everywhere() {
    // The mean-slice identity, exhaustively: one shaped cell contributes
    // its solid volume fraction × cell² at its station — identical for
    // every catalog form, every distinct orientation, and every axis
    // (orientation-independence is the design invariant).
    use crate::shape::{constants, FillMode, ShapedCell, FORMS};
    for form in FORMS {
        let c = constants(form);
        for &o in &c.distinct_orientations {
            let mut craft = VoxelCraft::new(1.0);
            craft.voxels.push(Voxel {
                cell: IVec3::ZERO,
                material: Material::ALUMINIUM,
            });
            craft.set_shape(ShapedCell {
                cell: IVec3::ZERO,
                form,
                orientation: o,
                fill: FillMode::Solid,
            });
            for axis in [Axis::X, Axis::Y, Axis::Z] {
                let curve = craft.area_curve(axis);
                assert_eq!(curve.len(), 1, "{form:?} o{o} {axis:?}");
                assert_eq!(curve[0].0, 0);
                assert!(
                    (curve[0].1 - c.volume).abs() < 1e-12,
                    "{form:?} o{o} {axis:?}: presents {} want {}",
                    curve[0].1,
                    c.volume
                );
            }
        }
    }
}

// --- WI 836: shell fill-variants — plate-for-mass, solid-for-topology.

#[test]
fn a_glass_wedge_shell_masses_its_skin_and_seals_like_the_solid_wedge() {
    // AC 1 (sim half): the shell's mass is the exact skin identity —
    // shell_area × cell² × (PANEL_FILL × cell) × density, sitting at the
    // oriented skin centroid — while the seal predicate answers exactly as
    // the solid wedge's on every boundary (fill is never consulted).
    use crate::shape::{constants, FillMode, Form, ShapedCell};
    let build = |fill: FillMode| {
        let mut c = VoxelCraft::new(1.0);
        c.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::GLASS,
        });
        c.set_shape(ShapedCell {
            cell: IVec3::ZERO,
            form: Form::Wedge,
            orientation: 0,
            fill,
        });
        c
    };
    let shell = build(FillMode::Shell);
    let fc = constants(Form::Wedge);
    let v = &shell.voxels[0];
    let want_mass = Material::GLASS.density * fc.shell_area * PANEL_FILL;
    assert!((shell.voxel_mass(v) - want_mass).abs() < 1e-12);
    assert!((shell.voxel_centroid(v) - fc.shell_centroid_oriented(0)).length() < 1e-12);
    assert_eq!(shell.voxel_self_inertia(v), DMat3::ZERO, "point mass");
    // Solid-for-topology: every boundary of the cell seals identically.
    let solid_variant = build(FillMode::Solid);
    let occupied: HashSet<IVec3> = [IVec3::ZERO].into_iter().collect();
    for dir in [
        IVec3::X,
        IVec3::NEG_X,
        IVec3::Y,
        IVec3::NEG_Y,
        IVec3::Z,
        IVec3::NEG_Z,
    ] {
        assert_eq!(
            shell.boundary_sealed(&occupied, IVec3::ZERO, dir),
            solid_variant.boundary_sealed(&occupied, IVec3::ZERO, dir),
            "{dir:?}"
        );
    }
}

#[test]
fn a_shell_presents_its_solid_forms_station_areas() {
    // Topology pin, aero half: the WI 834 wedge-faired shoulder with its
    // three shoulder wedges as *shells* presents the identical area curve —
    // the envelope never consults fill.
    use crate::shape::{FillMode, Form, ShapedCell};
    let build = |fill: FillMode| {
        let mut c = VoxelCraft::new(1.0);
        for x in 0..4 {
            for y in 0..2 {
                for z in 0..2 {
                    if x == 3 && (y, z) != (0, 0) {
                        continue;
                    }
                    c.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
        for (cell, o) in [
            (IVec3::new(2, 1, 0), 0),
            (IVec3::new(2, 1, 1), 0),
            (IVec3::new(2, 0, 1), 0),
        ] {
            c.set_shape(ShapedCell {
                cell,
                form: Form::Wedge,
                orientation: o,
                fill,
            });
        }
        c
    };
    let solid = build(FillMode::Solid);
    let shell = build(FillMode::Shell);
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(
            solid.area_curve(axis),
            shell.area_curve(axis),
            "{axis:?}: a shell is its solid form to the envelope"
        );
    }
}

#[test]
fn a_shell_canopy_keeps_the_compartment_sealed_and_lightens_the_draft() {
    // AC 2: a 9×9×9 ablator hull (buoyant — walls ≈ 386 cells over a 343-
    // cell cavity) roofed with one glass cube canopy cell. Solid vs shell:
    // the enclosure is identical (a cube shell is the full cube to the
    // flood-fill — the bubble-canopy collapse), the shell craft is lighter
    // by exactly (1 − shell fraction) × cell³ × ρ_glass, and the harbor
    // float measure (weight ÷ fully-submerged displaced weight, enclosed
    // air included — `would_float`'s model) strictly improves.
    use crate::medium::enclosed_cells;
    use crate::shape::{constants, FillMode, Form, ShapedCell};
    let n = 9;
    let canopy = IVec3::new(4, 8, 4);
    let build = |fill: FillMode| {
        let mut c = VoxelCraft::new(1.0);
        for x in 0..n {
            for y in 0..n {
                for z in 0..n {
                    let interior = (1..n - 1).contains(&x)
                        && (1..n - 1).contains(&y)
                        && (1..n - 1).contains(&z);
                    if interior {
                        continue;
                    }
                    let cell = IVec3::new(x, y, z);
                    c.voxels.push(Voxel {
                        cell,
                        material: if cell == canopy {
                            Material::GLASS
                        } else {
                            Material::ABLATOR
                        },
                    });
                }
            }
        }
        c.set_shape(ShapedCell {
            cell: canopy,
            form: Form::Cube,
            orientation: 0,
            fill,
        });
        c
    };
    let solid = build(FillMode::Solid);
    let shell = build(FillMode::Shell);
    let mut enc_solid = enclosed_cells(&solid);
    let mut enc_shell = enclosed_cells(&shell);
    enc_solid.sort_by_key(|c| (c.x, c.y, c.z));
    enc_shell.sort_by_key(|c| (c.x, c.y, c.z));
    assert_eq!(enc_solid, enc_shell, "the compartment stays sealed");
    // Exactly the 7³ cavity — in particular the canopy cell itself is NOT
    // an air node (the cube's float-fold volume is 1 − ~1e-16; the ledger
    // thresholds at geometric epsilon, not > 0).
    assert_eq!(enc_solid.len(), (n as usize - 2).pow(3));
    let mass = |c: &VoxelCraft| c.mass_properties().unwrap().mass;
    let want_delta =
        (1.0 - constants(Form::Cube).shell_area * PANEL_FILL) * Material::GLASS.density;
    assert!((mass(&solid) - mass(&shell) - want_delta).abs() < 1e-9);
    // Weight ÷ fully-submerged displaced weight (hull + enclosed air), the
    // model the harbor prediction runs. Both variants float; the shell
    // floats strictly higher (glass is denser than water, so shedding its
    // interior sheds proportionally more weight than displacement).
    let ratio = |c: &VoxelCraft, enclosed: &[IVec3]| {
        let displaced: f64 =
            c.voxels.iter().map(|v| c.voxel_volume(v)).sum::<f64>() + enclosed.len() as f64;
        mass(c) / (1_025.0 * displaced)
    };
    let rs = ratio(&solid, &enc_solid);
    let rh = ratio(&shell, &enc_shell);
    assert!(rs < 1.0 && rh < 1.0, "both float: {rs} {rh}");
    assert!(rh < rs, "the shell canopy lightens the draft: {rh} vs {rs}");
}

#[test]
fn shapes_ride_subassembly_insertion() {
    use crate::shape::{FillMode, Form, ShapedCell};
    let mut sub = VoxelCraft::new(1.0);
    sub.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    sub.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::OuterCorner,
        orientation: 3,
        fill: FillMode::Solid,
    });
    let mut craft = VoxelCraft::new(1.0);
    craft.insert(&sub, IVec3::new(5, 0, 0));
    let s = craft
        .shape_at(IVec3::new(5, 0, 0))
        .expect("shape offset with its cell");
    assert_eq!(s.form, Form::OuterCorner);
    assert_eq!(s.orientation, 3);
}

#[test]
fn area_curve_conserves_volume() {
    let craft = block(3, 4, 5, 0.5, Material::ALUMINIUM);
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        let curve = craft.area_curve(axis);
        let integral: f64 = curve.iter().map(|(_, a)| a * craft.cell_size).sum();
        assert!((integral - craft.occupied_volume()).abs() < 1e-9);
    }
}

#[test]
fn empty_craft_has_no_mass_properties() {
    let craft = VoxelCraft::new(1.0);
    assert!(craft.mass_properties().is_none());
    assert!(craft.area_curve(Axis::X).is_empty());
}

#[test]
fn device_only_craft_has_mass() {
    let mut craft = VoxelCraft::new(1.0);
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 50.0, DeviceKind::Command));
    let mp = craft.mass_properties().unwrap();
    assert!((mp.mass - 50.0).abs() < 1e-9);
}

#[test]
fn control_point_presence_tracks_command_device() {
    // A bare lattice has no control point; adding a Command device gives it one
    // (the lattice-level controllability breakage reads, WI 562).
    let mut craft = block(1, 1, 1, 1.0, Material::STEEL);
    assert!(!craft.has_control_point());
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 5.0, DeviceKind::Engine));
    assert!(
        !craft.has_control_point(),
        "an engine is not a control point"
    );
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 10.0, DeviceKind::Command));
    assert!(craft.has_control_point());
}

#[test]
fn computer_or_battery_alone_is_not_a_control_point() {
    // A fragment carrying only a computer/battery (no control point) is
    // uncontrolled debris — `has_control_point` keys on `Command` only (WI 570).
    let mut craft = block(1, 1, 1, 1.0, Material::STEEL);
    craft.devices.push(Device::computer(
        IVec3::ZERO,
        10.0,
        crate::control::ControlComputer::command_core(0.5),
    ));
    craft.devices.push(Device::battery(
        IVec3::ZERO,
        20.0,
        crate::control::BatterySpec::full(100.0),
    ));
    assert!(
        !craft.has_control_point(),
        "computer + battery without a control point is not controllable"
    );
    // Adding a control point makes it controllable.
    craft
        .devices
        .push(Device::control_point(IVec3::ZERO, 50.0, true));
    assert!(craft.has_control_point());
}

#[test]
fn inserting_a_subassembly_sums_mass() {
    let a = block(2, 2, 2, 1.0, Material::STEEL);
    let b = block(1, 1, 3, 1.0, Material::TITANIUM);
    let ma = a.mass_properties().unwrap().mass;
    let mb = b.mass_properties().unwrap().mass;
    let mut combined = a.clone();
    combined.insert(&b, IVec3::new(5, 0, 0));
    let mc = combined.mass_properties().unwrap().mass;
    assert!((mc - (ma + mb)).abs() < 1e-6);
}

#[test]
fn material_is_data_driven() {
    // A new material is a value, not a code change.
    let exotic = Material {
        density: 19_300.0,
        strength: 1.0e9,
        thermal: Thermal::INERT,
    }; // tungsten-like
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: exotic,
    });
    let mp = craft.mass_properties().unwrap();
    assert!((mp.mass - 19_300.0).abs() < 1e-6);
}

#[test]
fn pre_thermal_material_loads_with_inert_thermal_defaults() {
    // A material serialized before WI 687 (no `thermal` field) must still load,
    // defaulting to inert thermal properties so legacy craft never melt.
    let json = r#"{"density":2700.0,"strength":3.1e8}"#;
    let m: Material = serde_json::from_str(json).unwrap();
    assert_eq!(m.density, 2_700.0);
    assert_eq!(m.thermal, Thermal::INERT);
    assert!(m.thermal.max_temp > 1.0e8, "inert default never fails");
}

// --- WI 824: face panels (cells are cubes; plates live on faces) ---

#[test]
fn face_panel_store_canonicalizes_both_sides_and_round_trips() {
    let mut craft = VoxelCraft::new(0.5);
    assert!(craft.face_panels.is_empty());
    // The same boundary addressed from either side is one canonical entry.
    let a = IVec3::new(1, 0, 0);
    craft.set_face_panel(a, IVec3::X, Some(Material::ALUMINIUM));
    assert_eq!(craft.face_panels.len(), 1);
    assert!(craft.face_panel_between(a, IVec3::X).is_some());
    assert!(craft
        .face_panel_between(a + IVec3::X, IVec3::NEG_X)
        .is_some());
    // Placing from the other side replaces the material, never doubles.
    craft.set_face_panel(a + IVec3::X, IVec3::NEG_X, Some(Material::GLASS));
    assert_eq!(craft.face_panels.len(), 1);
    assert_eq!(
        craft.face_panel_between(a, IVec3::X).unwrap().material,
        Material::GLASS
    );
    // Removal from either side clears the one entry.
    craft.set_face_panel(a, IVec3::X, None);
    assert!(craft.face_panels.is_empty());
}

#[test]
fn a_face_panel_masses_its_plate_and_an_all_panel_craft_has_mass() {
    let cs = 0.5;
    let mut craft = VoxelCraft::new(cs);
    craft.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    let mp = craft.mass_properties().expect("plates alone carry mass");
    let plate = Material::ALUMINIUM.density * cs * cs * (PANEL_FILL * cs);
    assert!(
        (mp.mass - plate).abs() < 1e-9,
        "plate mass: {} vs {plate}",
        mp.mass
    );
    // The plate sits at its face centre (one cell up from the cell centre's y).
    assert!((mp.center_of_mass.y - cs).abs() < 1e-9);
}

#[test]
fn a_plated_shell_presents_the_solid_cross_section_via_the_envelope() {
    // WI 827 sealed envelope (fixture rebuilt at WI 820, converter retired):
    // a plated hull is plates around sealed air, and the envelope
    // (everything the exterior cannot reach) is exactly the solid region —
    // so the curve equals the solid hull's (the flow goes around a closed
    // hull, not through it).
    let solid = block(2, 2, 2, 0.5, Material::ALUMINIUM);
    let cells: Vec<IVec3> = solid.voxels.iter().map(|v| v.cell).collect();
    let mut panel = VoxelCraft::new(0.5);
    panel.plate_shell(&cells, Material::ALUMINIUM);
    assert!(panel.voxels.is_empty());
    assert_eq!(panel.area_curve(Axis::X), solid.area_curve(Axis::X));
    assert_eq!(panel.area_curve(Axis::Y), solid.area_curve(Axis::Y));
    assert_eq!(panel.area_curve(Axis::Z), solid.area_curve(Axis::Z));
}

/// A solid-walled `n×n×n` box with a hollow interior (walls one cell thick).
fn hollow_box(n: i32, cell_size: f64) -> VoxelCraft {
    let mut craft = VoxelCraft::new(cell_size);
    for x in 0..n {
        for y in 0..n {
            for z in 0..n {
                let wall = x == 0 || x == n - 1 || y == 0 || y == n - 1 || z == 0 || z == n - 1;
                if wall {
                    craft.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
    }
    craft
}

#[test]
fn a_hollow_hull_presents_its_full_body_cross_section() {
    // The R2 comparison fixture (WI 827): before the envelope, a hollow
    // hull's mid-body slice counted only its walls (4×4 − 2×2 = 12 cells);
    // with the envelope the enclosed cavity presents too, so hollow == solid
    // (16 cells per mid slice). The air inside goes around with the hull.
    let hollow = hollow_box(4, 0.5);
    let solid = block(4, 4, 4, 0.5, Material::ALUMINIUM);
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(hollow.area_curve(axis), solid.area_curve(axis));
    }
    let cell_area = 0.5 * 0.5;
    let mid = hollow
        .area_curve(Axis::X)
        .iter()
        .find(|&&(s, _)| s == 1)
        .map(|&(_, a)| a)
        .unwrap();
    assert!(
        (mid - 16.0 * cell_area).abs() < 1e-9,
        "mid slice presents the full 4×4 body, was walls-only 12 pre-827 (got {mid})"
    );
}

#[test]
fn a_breached_hull_presents_only_its_structure() {
    // Reachability does the work: knock one wall cell out and the cavity
    // vents — only the remaining structure presents cross-section.
    let mut breached = hollow_box(4, 0.5);
    breached.voxels.retain(|v| v.cell != IVec3::new(0, 1, 1));
    let curve = breached.area_curve(Axis::X);
    let integral: f64 = curve.iter().map(|(_, a)| a * breached.cell_size).sum();
    assert!(
        (integral - breached.occupied_volume()).abs() < 1e-9,
        "a vented cavity contributes nothing: curve integrates to structure volume alone"
    );
}

#[test]
fn a_lone_plate_presents_its_plate() {
    // A free-standing plate presents its full face sliced along its normal
    // (at its owning cell's station) and its thin edge sliced tangentially.
    let cs = 0.5;
    let mut craft = VoxelCraft::new(cs);
    craft.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    let cell_area = cs * cs;
    assert_eq!(craft.area_curve(Axis::Y), vec![(0, cell_area)]);
    assert_eq!(craft.area_curve(Axis::X), vec![(0, PANEL_FILL * cell_area)]);
    assert_eq!(craft.area_curve(Axis::Z), vec![(0, PANEL_FILL * cell_area)]);
}

#[test]
fn a_plate_on_the_envelope_skin_adds_nothing() {
    // A plate flush against a solid cell is the hull's skin: the cell behind
    // it already presents that area — no double counting.
    let solid = block(1, 1, 1, 0.5, Material::ALUMINIUM);
    let mut skinned = solid.clone();
    skinned.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(skinned.area_curve(axis), solid.area_curve(axis));
    }
}

#[test]
fn an_open_door_does_not_vent_the_cross_section() {
    // Doors are structure for aero (WI 827 decision): an open hatch does not
    // delete the fuselage's drag area, so the curve is a build-time property
    // independent of door state — and equal to the fully sealed hull's.
    let sealed = hollow_box(4, 0.5);
    let mut doored = sealed.clone();
    let gap = IVec3::new(0, 1, 1);
    doored.voxels.retain(|v| v.cell != gap);
    doored.doors.push(Door {
        cell: gap,
        open: false,
    });
    let mut open = doored.clone();
    open.doors[0].open = true;
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_eq!(doored.area_curve(axis), open.area_curve(axis));
        assert_eq!(doored.area_curve(axis), sealed.area_curve(axis));
    }
}

#[test]
fn plate_shell_follows_the_r1_double_skin_rule() {
    // WI 820 (the builder that replaced the retired legacy converter): a
    // 3×3×3 shell around a cavity plates every face adjacent to a cell
    // outside the shell — inner and outer skins (the WI 824 audited
    // double-skin accounting), no voxels. Face cells (not corners/edges)
    // have exactly two such faces: exterior + cavity. Total plates:
    // 6×(1+1) + 12×2 + 8×3 = 60.
    let mut cells = Vec::new();
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                if !(x == 1 && y == 1 && z == 1) {
                    cells.push(IVec3::new(x, y, z));
                }
            }
        }
    }
    let mut shell = VoxelCraft::new(0.5);
    shell.plate_shell(&cells, Material::ALUMINIUM);
    assert!(shell.voxels.is_empty(), "a plated shell holds no voxels");
    assert_eq!(shell.face_panels.len(), 60);
    // Deterministic regardless of input order: the sorted panel store makes
    // reversed input build the identical craft.
    let mut reversed = VoxelCraft::new(0.5);
    let mut rev = cells.clone();
    rev.reverse();
    reversed.plate_shell(&rev, Material::ALUMINIUM);
    assert_eq!(reversed, shell);
}
