use super::*;
use sounding_sim::ballast::BallastTank;
use sounding_sim::voxel::Voxel;

/// The shipped harbor seed hull (the scenario's blueprint) — the tests'
/// fixture is the same document the scene loads (WI 739).
fn seed_hull() -> VoxelCraft {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../content/blueprints/harbor-seed.json");
    sounding_sim::library::load_craft(&path).expect("shipped harbor-seed blueprint")
}

/// The seed geometry in **solid cubes** — the sinking comparison hull.
fn solid_shell() -> VoxelCraft {
    let mut c = VoxelCraft::new(0.5);
    let (w, h, l) = (7, 5, 11);
    for x in 0..w {
        for y in 0..h {
            for z in 0..l {
                if x == 0 || x == w - 1 || y == 0 || y == h - 1 || z == 0 || z == l - 1 {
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

/// Remove the top deck of an all-plate hull (WI 824 fixture): drop every
/// Y-normal panel on the hull's top boundary, opening the cavity.
fn open_top(mut craft: VoxelCraft) -> VoxelCraft {
    let top = craft
        .face_panels
        .iter()
        .filter(|p| p.axis == sounding_sim::voxel::Axis::Y)
        .map(|p| p.cell.y)
        .max()
        .expect("the hull has a deck");
    craft
        .face_panels
        .retain(|p| !(p.axis == sounding_sim::voxel::Axis::Y && p.cell.y == top));
    craft
}

/// WI 824 → 825: one rendered plate per face-panel record — the plate you see is
/// the plate that weighs/floats/seals; no inference, no plates without records.
/// The geometry now comes from the shared `panel_mesh` seam (a merged box mesh
/// per material, 6 quads per plate); the shipped seed renders exactly its
/// record count.
#[test]
fn seed_renders_one_plate_per_record_through_the_shared_seam() {
    use sounding_sim::panel_mesh::panel_submeshes;

    let seed = seed_hull();
    assert!(!seed.face_panels.is_empty(), "the seed is a plate hull");
    let boxes: usize = panel_submeshes(&seed)
        .iter()
        .map(|(_, m)| m.face_count() / 6)
        .sum();
    assert_eq!(boxes, seed.face_panels.len());

    // No panels ⇒ no plates.
    assert!(panel_submeshes(&VoxelCraft::new(0.5)).is_empty());
}

/// WI 713: an **open-top** hull (seed with its top removed) is predicted to FLOAT — on its held-out
/// volume — where without the open-cavity term the thin shell alone would read as SINK.
#[test]
fn would_float_predicts_an_open_top_hull_floats() {
    let open = open_top(seed_hull()); // remove the deck → an open boat
    assert!(
        !open_cavity(&open).cells.is_empty(),
        "removing the deck opens the cavity"
    );
    assert!(
        would_float(&open).0,
        "an open-top panel hull floats on its held-out volume"
    );
}

/// WI 720: the predictor agrees with the float — the panel seed predicts FLOAT (draft < 1), the
/// same hull in solid cubes predicts SINK.
#[test]
fn would_float_predicts_panel_floats_solid_sinks() {
    let seed = seed_hull();
    let (floats, draft) = would_float(&seed);
    assert!(floats, "the panel seed is predicted to float");
    assert!(draft > 0.0 && draft < 1.0, "with a real draft: {draft}");

    assert!(
        !would_float(&solid_shell()).0,
        "the same hull in solid cubes is predicted to sink"
    );

    // Empty craft: predicted to sink, no panic.
    assert!(!would_float(&VoxelCraft::new(0.5)).0);
}

/// WI 729: `build_flood_state` produces one render region per water source — a sealed compartment
/// (Sealed), the open cavity (Open), and each ballast tank (Ballast) — so the renderer is data-driven.
#[test]
fn build_flood_state_yields_one_region_per_source() {
    let count = |fs: &FloodState, pred: fn(&WaterSource) -> bool| {
        fs.regions.iter().filter(|r| pred(&r.source)).count()
    };

    // A sealed hull, no ballast: a Sealed region, no Open, no Ballast.
    let seed = seed_hull();
    let com = seed.mass_properties().unwrap().center_of_mass;
    let comps = FloodComps::for_craft(&seed);
    let sealed = build_flood_state(&seed, com, &comps, None);
    assert!(
        count(&sealed, |s| matches!(s, WaterSource::Sealed { .. })) >= 1,
        "the sealed hull yields at least one Sealed region"
    );
    assert_eq!(
        count(&sealed, |s| matches!(s, WaterSource::Open)),
        0,
        "a sealed hull has no open cavity"
    );
    assert_eq!(
        count(&sealed, |s| matches!(s, WaterSource::Ballast { .. })),
        0,
        "no ballast ⇒ no Ballast region"
    );
    assert_eq!(
        comps.comps.len(),
        count(&sealed, |s| matches!(s, WaterSource::Sealed { .. })),
        "each Sealed region maps to a compartment"
    );

    // An open-top hull: an Open region appears.
    let open = open_top(seed_hull());
    let open_com = open.mass_properties().unwrap().center_of_mass;
    let open_state = build_flood_state(&open, open_com, &FloodComps::for_craft(&open), None);
    assert_eq!(
        count(&open_state, |s| matches!(s, WaterSource::Open)),
        1,
        "an open-top hull yields exactly one Open region"
    );

    // With ballast: a Ballast region per tank, fed by the tank's fill.
    let ballast = Ballast {
        tanks: vec![BallastTank {
            capacity: 2.0,
            mount: DVec3::new(0.0, 0.5, 0.0),
            fill: 0.0,
            fill_rate: 1.0,
            blow_rate: 1.0,
        }],
        command: BallastCommand::Hold,
        dry_mass: 1.0,
    };
    let ballasted = build_flood_state(&seed, com, &comps, Some(&ballast));
    assert_eq!(
        count(&ballasted, |s| matches!(
            s,
            WaterSource::Ballast { tank: 0 }
        )),
        1,
        "one tank ⇒ one Ballast region"
    );
}

/// WI 733: the ballast render box fits **inside** the hull (no black cube poking through the skin) and
/// has positive extent (water can still rise in it) — decoupled from the buoyancy `capacity` that made
/// it a 2.6 m cube in a 2.5 m hull.
#[test]
fn ballast_region_fits_within_the_hull() {
    let seed = seed_hull();
    let com = seed.mass_properties().unwrap().center_of_mass;
    let ballast = sounding_sim::afloat::synth_ballast(&seed, BODY.radius)
        .expect("the sealed seed hull synthesizes ballast");
    let fs = build_flood_state(&seed, com, &FloodComps::for_craft(&seed), Some(&ballast));
    let region = fs
        .regions
        .iter()
        .find(|r| matches!(r.source, WaterSource::Ballast { .. }))
        .expect("a ballast region exists");

    // Hull bounds from the plate hull's paneled cells (WI 824 — no voxels).
    let hull_cells: Vec<IVec3> = seed.face_panels.iter().map(|p| p.cell).collect();
    let (hull_min, hull_max) = cell_aabb(&hull_cells, seed.cell_size, -com.as_vec3());
    let eps = 1e-4;
    assert!(
        region.min.cmpge(hull_min - Vec3::splat(eps)).all()
            && region.max.cmple(hull_max + Vec3::splat(eps)).all(),
        "ballast box {:?}..{:?} stays inside the hull {hull_min:?}..{hull_max:?}",
        region.min,
        region.max
    );
    let size = region.max - region.min;
    assert!(
        size.x > 0.01 && size.y > 0.01 && size.z > 0.01,
        "the tank has positive extent so water can rise: {size:?}"
    );
}

/// WI 729: the shared fill-raise math — a unit cube scaled to `frac` of the region height, its base
/// pinned at the floor so the surface rises from the bottom (empty floor-flat, full fills the region).
#[test]
fn fill_cuboid_rises_from_the_floor() {
    let (min_y, extent) = (2.0_f32, 4.0_f32);
    // Empty: floor-flat at the base.
    let (s0, t0) = fill_cuboid_y(min_y, extent, 0.0);
    assert!(
        s0 <= 0.001 && (t0 - min_y).abs() < 0.01,
        "empty sits on the floor"
    );
    // Half: half height, centred halfway up.
    let (s1, t1) = fill_cuboid_y(min_y, extent, 0.5);
    assert!(
        (s1 - 2.0).abs() < 1e-4 && (t1 - 3.0).abs() < 1e-4,
        "half fills to mid-height"
    );
    // Full: the whole region, centred at its middle. Over-fill clamps.
    let (s2, t2) = fill_cuboid_y(min_y, extent, 1.5);
    assert!(
        (s2 - 4.0).abs() < 1e-4 && (t2 - 4.0).abs() < 1e-4,
        "full clamps to the region"
    );
}

// The wave-height unit test moved to `scene_water` (WI 714).

/// The harbor's palette has no tabs above it.
#[test]
fn the_palette_is_the_cells_page_alone() {
    use bevy::ecs::system::RunSystemOnce;
    let mut app = crate::ui_layout::headless_scene_app();
    app.world_mut().run_system_once(enter_build).unwrap();
    app.update();
    let world = app.world_mut();
    let mut roots = world.query_filtered::<Entity, With<build::PaletteRoot>>();
    let root = roots.single(world).unwrap();
    assert_eq!(world.get::<Node>(root).unwrap().display, Display::Flex);
    let at = crate::ui_layout::rect(&app, root).min;
    assert_eq!(at, Vec2::new(12.0, 10.0));
}

/// The hull's frame is the same in every launch only if nothing that reads or
/// writes the simulation runs in an order left to the executor.
#[test]
fn the_harbor_leaves_no_simulation_data_to_system_order() {
    let mut app = App::new();
    app.add_plugins(bevy::state::app::StatesPlugin)
        .init_resource::<Assets<Mesh>>()
        .init_resource::<Assets<StandardMaterial>>()
        .add_plugins(sounding_sim::sim::OrbitPlugin {
            central_body: BODY,
            initial_orbit: sounding_sim::orbit::Orbit::from_state(
                BODY.mu,
                bevy::math::DVec2::new(BODY.radius + 200_000.0, 0.0),
                bevy::math::DVec2::new(0.0, 8_200.0),
                0.0,
            )
            .unwrap(),
        })
        .add_plugins(sounding_sim::command::FlightControlPlugin)
        .add_plugins(HarborScenePlugin);
    let conflicts = crate::schedule_check::unordered_conflicts(&mut app);
    let c = app.world().components();
    let watched = [
        (c.component_id::<sounding_sim::sim::SimClock>(), "SimClock"),
        (
            c.component_id::<bevy::ecs::message::Messages<Command>>(),
            "Messages<Command>",
        ),
        (c.component_id::<HarborReadout>(), "HarborReadout"),
        (c.component_id::<ActiveBody>(), "ActiveBody"),
        (c.component_id::<MarinePropulsion>(), "MarinePropulsion"),
    ];
    assert!(watched.iter().all(|(id, _)| id.is_some()), "{watched:?}");
    let pairs = crate::schedule_check::on_watched(&conflicts, &watched);
    assert!(pairs.is_empty(), "unordered pairs on {pairs:?}");
}
