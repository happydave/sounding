use super::*;

#[test]
fn raycast_hits_top_face_of_a_voxel() {
    // A unit voxel at the origin cell; a ray straight down from above its centre.
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let hit = raycast_voxels(Vec3::new(0.5, 5.0, 0.5), Vec3::NEG_Y, &craft);
    assert_eq!(hit, Some((IVec3::ZERO, IVec3::Y)), "top face, +Y normal");
}

#[test]
fn raycast_misses_when_pointing_away() {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    // Ray above the voxel pointing up — never enters the box.
    assert_eq!(
        raycast_voxels(Vec3::new(0.5, 5.0, 0.5), Vec3::Y, &craft),
        None
    );
}

/// WI 826: the coplanar extension grows toward the hit point — hits near each of
/// a plate's four edges yield the four neighbouring boundaries, on both approach
/// sides, and the exact-centre tie is deterministic.
#[test]
fn coplanar_extension_grows_toward_the_click() {
    // An X-normal plate on the boundary between (0,0,0) and (1,0,0), cell 1 m:
    // the plane x = 1, spanning y,z ∈ [0,1]; centre (1.0, 0.5, 0.5).
    let (near, dir) = (IVec3::ZERO, IVec3::X);
    let cases = [
        (Vec3::new(1.0, 0.9, 0.5), IVec3::new(0, 1, 0)), // near +Y edge
        (Vec3::new(1.0, 0.1, 0.5), IVec3::new(0, -1, 0)), // near −Y edge
        (Vec3::new(1.0, 0.5, 0.95), IVec3::new(0, 0, 1)), // near +Z edge
        (Vec3::new(1.0, 0.5, 0.05), IVec3::new(0, 0, -1)), // near −Z edge
    ];
    for (hit, step) in cases {
        assert_eq!(
            coplanar_extension(1.0, near, dir, hit),
            (near + step, dir),
            "hit {hit:?} grows by {step:?}"
        );
    }
    // The other approach side reports the same boundary in its own frame:
    // near = (1,0,0), dir = −X — extension keeps that (near, dir) form.
    let (near2, dir2) = (IVec3::X, IVec3::NEG_X);
    assert_eq!(
        coplanar_extension(1.0, near2, dir2, Vec3::new(1.0, 0.9, 0.5)),
        (near2 + IVec3::Y, dir2)
    );
    // Exact centre: deterministic (first tangent axis in x→y→z order — Y for an
    // X-normal plate), positive sign.
    assert_eq!(
        coplanar_extension(1.0, near, dir, Vec3::new(1.0, 0.5, 0.5)),
        (near + IVec3::Y, dir)
    );
}

/// WI 826, end to end through the ray path: a ray hitting a lone plate near its
/// +Z edge extends the wall to the +Z neighbour boundary — the free-standing
/// wall no longer needs a solid face per plate.
#[test]
fn ray_on_a_plate_extends_the_wall_coplanarly() {
    let mut craft = VoxelCraft::new(1.0);
    craft.set_face_panel(IVec3::ZERO, IVec3::X, Some(Material::STEEL));

    // From +X looking −X at a point on the plate near its +Z edge.
    let o = Vec3::new(5.0, 0.5, 0.9);
    let d = Vec3::NEG_X;
    let (near, dir, t) = raycast_panels(o, d, &craft).expect("plate hit");
    let target = coplanar_extension(craft.cell_size, near, dir, o + d * t);
    assert_eq!(target, (near + IVec3::Z, dir));

    // Placing there yields a second coplanar plate on its own boundary.
    craft.set_face_panel(target.0, target.1, Some(Material::STEEL));
    assert_eq!(craft.face_panels.len(), 2);
    assert!(craft
        .face_panel_between(IVec3::new(0, 0, 1), IVec3::X)
        .is_some());
}

#[test]
fn palette_entries_round_trip_to_selection() {
    // Applying each palette entry to a fresh state must select it, and exactly the expected
    // entries then report active (WI 613 → 833): a Tool is active alone; a Material or Shape
    // shares the Voxel brush, so its *pair* (the default form or material) highlights with it.
    for (_group, entries) in PALETTE_GROUPS {
        for &entry in *entries {
            let mut state = EditorState::default();
            entry.apply(&mut state);
            assert!(
                entry.is_active(&state),
                "applied entry must read back as active: {}",
                entry.label()
            );
            let active: Vec<&str> = PALETTE_GROUPS
                .iter()
                .flat_map(|(_, es)| es.iter())
                .filter(|e| e.is_active(&state))
                .map(|e| e.label())
                .collect();
            let expected: Vec<&str> = match entry {
                // The material entry + the (default cube) shape entry, in palette order.
                PaletteEntry::Material(_) => vec![entry.label(), form_label(Form::Cube)],
                // The (default aluminium) material entry + the shape entry —
                // unless the shape *is* the cube, which is also the default.
                PaletteEntry::Shape(f) => vec![material_label(0), form_label(f)],
                PaletteEntry::Tool(_) => vec![entry.label()],
            };
            assert_eq!(active, expected, "active set for {}", entry.label());
        }
    }
}

#[test]
fn rotate_cycles_exactly_the_distinct_orientations() {
    // WI 833: advancing the pick walks the wedge's 12 distinct orientations in
    // order and wraps — the effective orientation never leaves the derived set.
    let mut state = EditorState {
        form: Form::Wedge,
        ..Default::default()
    };
    let distinct = constants(Form::Wedge).distinct_orientations.clone();
    assert_eq!(distinct.len(), 12);
    let mut seen = Vec::new();
    for _ in 0..distinct.len() * 2 {
        let next = advance_pick(state.orientation_pick, distinct.len());
        state.orientation_pick = Some(next);
        seen.push(effective_orientation(&state, None));
    }
    assert_eq!(&seen[..12], &distinct[..], "first lap visits each once");
    assert_eq!(&seen[12..], &distinct[..], "second lap wraps identically");
    // The cube has nothing to cycle.
    assert_eq!(
        constants(Form::Cube).distinct_orientations.len(),
        1,
        "cube is rotation-inert"
    );
}

#[test]
fn the_context_default_rests_the_wedge_on_the_clicked_face_ascending_away() {
    // WI 833: placing on top of a block (support −Y), viewing along +Z — the
    // default orientation has a fully-covered base and its mass biased away
    // from the viewer (the ramp ascends away). Deterministic.
    let view = Vec3::new(0.15, -0.4, 0.9);
    let o = default_orientation(Form::Wedge, IVec3::NEG_Y, view);
    let c = constants(Form::Wedge);
    assert_eq!(
        mask_popcount(&face_masks(Form::Wedge, o)[2]),
        256,
        "the y=0 base face is fully covered"
    );
    assert!(
        c.centroid_oriented(o).z > 0.5,
        "mass biased +Z: ascends away from the viewer"
    );
    assert_eq!(o, default_orientation(Form::Wedge, IVec3::NEG_Y, view));
}

#[test]
fn a_placed_form_writes_its_shape_record_and_the_cube_does_not() {
    // WI 833: the shape rides the placement; the cube stays a plain voxel so
    // pre-shape builds keep re-saving byte-identically.
    let mut craft = VoxelCraft::new(1.0);
    let target = BrushTarget {
        voxel_cell: IVec3::ZERO,
        device_cell: IVec3::ZERO,
        wheel_mount: DVec3::splat(0.5),
        shape: Some((Form::Wedge, 3, FillMode::Solid)),
    };
    place_brush(
        &mut craft,
        Brush::Voxel,
        Material::ALUMINIUM,
        &target,
        MotorTier::Standard,
    );
    let s = craft.shape_at(IVec3::ZERO).expect("shape record placed");
    assert_eq!((s.form, s.orientation), (Form::Wedge, 3));

    let mut plain = VoxelCraft::new(1.0);
    place_brush(
        &mut plain,
        Brush::Voxel,
        Material::ALUMINIUM,
        &target_at(DVec3::splat(0.5)),
        MotorTier::Standard,
    );
    assert!(plain.voxels.len() == 1 && plain.shapes.is_empty());
}

#[test]
fn a_shell_fill_rides_the_placement_and_a_cube_shell_writes_a_record() {
    // WI 836: the active fill rides the shape record, and a cube *shell*
    // writes a record (the bubble canopy) where a solid cube writes none
    // (pinned by `a_placed_form_writes_its_shape_record_and_the_cube_does_not`).
    let mut craft = VoxelCraft::new(1.0);
    let target = BrushTarget {
        voxel_cell: IVec3::ZERO,
        device_cell: IVec3::ZERO,
        wheel_mount: DVec3::splat(0.5),
        shape: Some((Form::Cube, 0, FillMode::Shell)),
    };
    place_brush(
        &mut craft,
        Brush::Voxel,
        Material::GLASS,
        &target,
        MotorTier::Standard,
    );
    let s = craft
        .shape_at(IVec3::ZERO)
        .expect("a cube shell writes a record");
    assert_eq!((s.form, s.fill), (Form::Cube, FillMode::Shell));
}

#[test]
fn the_hud_shape_label_names_the_fill() {
    // WI 836: the Build HUD names the active fill next to form/orientation.
    let mut state = EditorState {
        form: Form::Wedge,
        ..Default::default()
    };
    assert_eq!(shape_hud_label(&state), "wedge · auto/12 · solid [X/H]");
    state.fill = FillMode::Shell;
    assert_eq!(shape_hud_label(&state), "wedge · auto/12 · shell [X/H]");
}

#[test]
fn the_ghost_outline_matches_the_placement_orientation() {
    // WI 833: the ghost is the oriented form outline at the add cell — the same
    // effective orientation a click consumes — and the cube draws no form ghost.
    let state = EditorState {
        form: Form::Wedge,
        orientation_pick: Some(4),
        ..Default::default()
    };
    let h = Hovered {
        add_cell: IVec3::new(2, 1, 0),
        remove_cell: Some(IVec3::new(2, 0, 0)),
        highlight: IVec3::new(2, 0, 0),
        panel: None,
        panel_target: None,
        support: Some(IVec3::NEG_Y),
        view: Vec3::NEG_Y,
    };
    let ghost = shape_ghost(&state, &h).expect("a wedge ghosts");
    let o = effective_orientation(&state, Some((IVec3::NEG_Y, Vec3::NEG_Y)));
    let want = sounding_sim::shape::form_outline(Form::Wedge, o);
    assert_eq!(ghost.len(), want.len());
    let base = h.add_cell.as_dvec3() * state.craft.cell_size;
    for ((a, b), (wa, wb)) in ghost.iter().zip(want.iter()) {
        let s = state.craft.cell_size;
        assert!((*a - (base + *wa * s).as_vec3()).length() < 1e-6);
        assert!((*b - (base + *wb * s).as_vec3()).length() < 1e-6);
    }
    let cube = EditorState::default();
    assert!(
        shape_ghost(&cube, &h).is_none(),
        "the cube keeps the plain ghost"
    );
}

/// A shape-less brush target aiming everything at the origin / `mount` (the
/// pre-WI-833 test call shape).
fn target_at(mount: DVec3) -> BrushTarget {
    BrushTarget {
        voxel_cell: IVec3::ZERO,
        device_cell: IVec3::ZERO,
        wheel_mount: mount,
        shape: None,
    }
}

/// A small chassis to attach wheels to (gives the craft mass so assembly succeeds).
fn chassis() -> VoxelCraft {
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..4 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    craft
}

#[test]
fn wheel_brush_places_a_complete_station() {
    // Placing a wheel brush drops a rim + tire sharing one station id — a complete wheel (WI 630).
    let mut craft = chassis();
    let mount = DVec3::new(0.5, -0.2, 0.5);
    place_brush(
        &mut craft,
        Brush::Wheel {
            preset: WheelPreset::OffRoad,
            steer: true,
        },
        Material::COMPOSITE,
        &target_at(mount),
        MotorTier::Standard,
    );
    let rim = craft
        .parts
        .iter()
        .find(|p| matches!(p.kind, PartKind::Rim(_)))
        .unwrap();
    let tire = craft
        .parts
        .iter()
        .find(|p| matches!(p.kind, PartKind::Tire(_)))
        .unwrap();
    assert_eq!(rim.station, tire.station);
    assert!(rim.station.is_some());
    let asm = sounding_sim::rover::assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81)
        .expect("a placed wheel ⇒ a rover");
    assert_eq!(asm.rover.wheels.len(), 1);
    assert_eq!(asm.steer, vec![0]); // the steer flag carried onto the rim
}

#[test]
fn suspension_joins_the_wheels_station_and_makes_it_sprung() {
    // A suspension placed at the same corner joins the wheel's station (one station, three
    // components) and the assembled wheel is sprung rather than riding on the tire (WI 630).
    let mut craft = chassis();
    let mount = DVec3::new(0.5, -0.2, 0.5);
    place_brush(
        &mut craft,
        Brush::Wheel {
            preset: WheelPreset::Road,
            steer: false,
        },
        Material::COMPOSITE,
        &target_at(mount),
        MotorTier::Standard,
    );
    place_brush(
        &mut craft,
        Brush::Suspension,
        Material::COMPOSITE,
        &target_at(mount),
        MotorTier::Standard,
    );
    let ids: std::collections::BTreeSet<_> = craft.parts.iter().filter_map(|p| p.station).collect();
    assert_eq!(ids.len(), 1, "all three components share one station");
    assert_eq!(craft.parts.len(), 3, "rim + tire + suspension");
    let asm = sounding_sim::rover::assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81).unwrap();
    assert!(
        !asm.rover.wheels[0].rigid_suspension,
        "a station with a suspension is sprung"
    );
}

#[test]
fn reselecting_a_preset_replaces_the_rim_and_tire_in_place() {
    // Placing a different preset at an existing station swaps its rim+tire (not a second wheel),
    // and the tire character changes (WI 630).
    let mut craft = chassis();
    let mount = DVec3::new(0.5, -0.2, 0.5);
    let place = |craft: &mut VoxelCraft, preset| {
        place_brush(
            craft,
            Brush::Wheel {
                preset,
                steer: false,
            },
            Material::COMPOSITE,
            &target_at(mount),
            MotorTier::Standard,
        );
    };
    place(&mut craft, WheelPreset::Road);
    place(&mut craft, WheelPreset::Slick);
    assert_eq!(craft.parts.len(), 2, "still one rim + one tire");
    let asm = sounding_sim::rover::assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81).unwrap();
    assert_eq!(asm.rover.wheels.len(), 1);
    // Slick grip (1.6) replaced road grip (1.0).
    assert!((asm.rover.wheels[0].grip_scale - 1.6).abs() < 1e-9);
}

#[test]
fn voxel_brush_activates_the_selected_material_entry() {
    // With the Voxel brush, the active palette entry is the *material* being placed, so the
    // palette shows which block lands (WI 613).
    let state = EditorState {
        brush: Brush::Voxel,
        material: 2,
        ..Default::default()
    };
    assert!(PaletteEntry::Material(2).is_active(&state));
    assert!(!PaletteEntry::Material(0).is_active(&state));
}

#[test]
fn craft_save_load_round_trips_a_full_build() {
    // A full build — chassis voxels + a device + a complete wheel station — survives the craft
    // save/load path identically (WI 637). Whole-craft equality covers mass/inertia/parts/stations.
    let mut craft = chassis();
    craft.devices.push(Device::battery(
        IVec3::new(0, 0, 0),
        device_mass(DeviceKind::Battery, craft.cell_size),
        BatterySpec::full(20.0),
    ));
    place_brush(
        &mut craft,
        Brush::Wheel {
            preset: WheelPreset::Road,
            steer: true,
        },
        Material::COMPOSITE,
        &target_at(DVec3::new(0.5, -0.2, 0.5)),
        MotorTier::Standard,
    );

    let json = craft_to_json(&craft, Kind::Craft).expect("serialize");
    let back = craft_from_json(&json).expect("a craft document loads back");

    // Structural identity: voxels and devices survive exactly; the wheel station (rim + tire,
    // same station id) and cell size are preserved.
    assert_eq!(back.voxels, craft.voxels);
    assert_eq!(back.devices, craft.devices);
    assert_eq!(back.cell_size, craft.cell_size);
    assert_eq!(back.parts.len(), craft.parts.len());
    let stations: Vec<_> = back.parts.iter().map(|p| p.station).collect();
    assert_eq!(
        stations,
        vec![Some(0), Some(0)],
        "rim + tire share one station"
    );
    // Mass/inertia are preserved (the acceptance phrasing) to within float tolerance.
    let mp0 = craft.mass_properties().unwrap();
    let mp1 = back.mass_properties().unwrap();
    assert!((mp0.mass - mp1.mass).abs() < 1e-9);
    assert!((mp0.center_of_mass - mp1.center_of_mass).length() < 1e-9);
    // It is specifically a craft-kind document (not a blueprint/subassembly).
    assert_eq!(SavedDocument::from_json(&json).unwrap().kind(), Kind::Craft);
}

#[test]
fn raycast_nearest_voxel_wins() {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 3, 0),
        material: Material::ALUMINIUM,
    });
    // From far above looking down, the higher voxel (y=3) is hit first.
    let hit = raycast_voxels(Vec3::new(0.5, 20.0, 0.5), Vec3::NEG_Y, &craft);
    assert_eq!(hit, Some((IVec3::new(0, 3, 0), IVec3::Y)));
}
