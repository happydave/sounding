use super::*;

/// The default lattice assembles into a flyable craft: controllable, with an engine and
/// propellant, mass/inertia from the voxels.
#[test]
fn default_lattice_assembles_a_flyable_craft() {
    let (craft, _body, _pad) =
        assemble_from_lattice(&default_lattice()).expect("default lattice is non-empty");
    assert!(
        craft.resolve_control().allows_manual(),
        "a control point makes it controllable"
    );
    assert_eq!(
        craft.propulsion.engines.len(),
        1,
        "one engine device → one engine"
    );
    assert!(
        craft.propulsion.propellant() > 0.0,
        "a tank device gives it propellant"
    );
    let mp = default_lattice().mass_properties().unwrap();
    assert!(
        (craft.dry_mass - mp.mass).abs() < 1e-9,
        "mass from the lattice"
    );
}

/// A bare lattice (no devices) assembles into an **uncontrolled**, engineless craft — control
/// reflects what was built (the WI 604 acceptance case).
#[test]
fn deviceless_build_is_uncontrolled() {
    let mut v = VoxelCraft::new(1.0);
    for x in 0..2 {
        for z in 0..2 {
            v.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::ALUMINIUM,
            });
        }
    }
    let (craft, _, _) = assemble_from_lattice(&v).expect("non-empty");
    assert!(
        !craft.resolve_control().allows_manual(),
        "no control point → uncontrolled"
    );
    assert!(
        craft.propulsion.engines.is_empty(),
        "no engine device → no engine"
    );
}

/// An empty lattice has no mass, so it can't be assembled (the scene falls back to default).
#[test]
fn empty_lattice_does_not_assemble() {
    assert!(assemble_from_lattice(&VoxelCraft::new(1.0)).is_none());
}

/// A lattice with wheel stations is a rover: `assemble_rover` returns Some, and the rover Test
/// world places it resting on the pad with its drivetrain groups intact.
#[test]
fn wheeled_lattice_drives_as_a_rover() {
    use sounding_sim::voxel::{Part, PartKind, RimSpec, SuspensionSpec, TireSpec};
    let mut v = default_lattice();
    for (id, (x, z, steer)) in [(0, 0, false), (1, 0, false), (0, 1, true), (1, 1, true)]
        .into_iter()
        .enumerate()
    {
        // One complete component station per corner (WI 847 — the retired legacy
        // wheel's 0.35 m radius split as rim 0.245 + tire profile 0.105).
        let mount = DVec3::new(x as f64, -0.3, z as f64);
        let id = Some(id as u32);
        v.parts.push(Part {
            mount,
            mass: 0.0,
            kind: PartKind::Suspension(SuspensionSpec {
                rest_length: 0.35,
                travel: 0.35,
                rigid: false,
            }),
            station: id,
        });
        v.parts.push(Part {
            mount,
            mass: 30.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.245,
                drive: true,
                steer,
            }),
            station: id,
        });
        v.parts.push(Part {
            mount,
            mass: 30.0,
            kind: PartKind::Tire(TireSpec::new(0.105)),
            station: id,
        });
    }
    let asm = assemble_rover(&v, DVec3::ZERO, ROVER_GRAVITY).expect("wheels ⇒ rover");
    assert_eq!(asm.rover.wheels.len(), 4);
    assert_eq!(asm.steer.len(), 2);

    let world = WorkshopWorld::rover(
        asm,
        v,
        TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        }),
    );
    let rs = world.rover.as_ref().expect("rover world");
    // Rests on the pad: the CoM sits above the flat surface (height 0), finite.
    assert!(rs.rover.body.position.y > 0.0 && rs.rover.body.position.y.is_finite());
    assert_eq!(rs.drive.len(), 4);
}

/// The default (wheel-less) lattice is a rocket: `assemble_rover` is None, so the Test path
/// flies it (the discriminator).
#[test]
fn default_lattice_is_not_a_rover() {
    assert!(assemble_rover(&default_lattice(), DVec3::ZERO, ROVER_GRAVITY).is_none());
}

/// The Build UI laid out headless at 1280×720 (WI 2991, the WI 2986 stacking class).
mod build_ui_layout {
    use super::*;
    use crate::ui_layout::{fits, headless_ui_app, overlap, rect, stack_index};

    const W: u32 = 1280;
    const H: u32 = 720;

    fn build_ui() -> (App, [Entity; 4]) {
        let mut app = headless_ui_app(W, H);
        app.add_systems(Startup, enter_build);
        for _ in 0..3 {
            app.update();
        }
        let world = app.world_mut();
        let palette = world
            .query_filtered::<Entity, With<crate::build::PaletteRoot>>()
            .single(world)
            .expect("the palette");
        let hud = world
            .query_filtered::<Entity, With<BuildHud>>()
            .single(world)
            .expect("the Build HUD");
        let by_z = |world: &mut World, z: GlobalZIndex| {
            world
                .query::<(Entity, &GlobalZIndex)>()
                .iter(world)
                .find(|(_, g)| **g == z)
                .map(|(e, _)| e)
                .expect("a root at that z")
        };
        let help = by_z(world, crate::build::BUILD_HELP_Z);
        let modal = by_z(world, crate::build::MODAL_Z);
        (app, [palette, help, hud, modal])
    }

    #[test]
    fn the_help_line_draws_over_the_palette_and_the_modal_over_both() {
        let (app, [palette, help, _, modal]) = build_ui();
        assert!(
            stack_index(&app, help) > stack_index(&app, palette),
            "help line under the palette"
        );
        assert!(stack_index(&app, modal) > stack_index(&app, help));
        assert!(stack_index(&app, modal) > stack_index(&app, palette));
    }

    #[test]
    fn the_help_line_and_hud_fit_the_window() {
        let (app, [_, help, hud, _]) = build_ui();
        for (name, e) in [("help line", help), ("HUD", hud)] {
            let r = rect(&app, e);
            assert!(
                r.width() > 0.0 && r.height() > 0.0,
                "{name} laid out: {r:?}"
            );
            assert!(fits(r, W, H), "{name} {r:?} leaves the {W}x{H} window");
        }
    }

    #[test]
    fn the_palette_fits_the_window() {
        let (app, [palette, ..]) = build_ui();
        let r = rect(&app, palette);
        assert!(
            r.width() > 0.0 && r.height() > 0.0,
            "palette laid out: {r:?}"
        );
        assert!(fits(r, W, H), "palette {r:?} leaves the {W}x{H} window");
    }

    #[test]
    fn the_palette_ends_above_the_help_line() {
        let (app, [palette, help, ..]) = build_ui();
        let (p, h) = (rect(&app, palette), rect(&app, help));
        assert!(h.height() > 0.0, "help line laid out: {h:?}");
        assert!(!overlap(p, h), "palette {p:?} under the help line {h:?}");
    }

    /// Each palette entry is one button, in `PALETTE_GROUPS` order down the left column, then the right.
    #[test]
    fn the_palette_holds_every_entry_once_in_order() {
        let (app, [palette, ..]) = build_ui();
        let world = app.world();
        let mut found = Vec::new();
        let mut stack = vec![palette];
        while let Some(e) = stack.pop() {
            if let Some(b) = world.get::<crate::build::PaletteButton>(e) {
                found.push(b.0);
            }
            if let Some(children) = world.get::<Children>(e) {
                stack.extend(children.iter().rev());
            }
        }
        let expected: Vec<_> = crate::editor::PALETTE_GROUPS
            .iter()
            .flat_map(|(_, entries)| entries.iter().copied())
            .collect();
        let labels =
            |v: &[crate::editor::PaletteEntry]| v.iter().map(|e| e.label()).collect::<Vec<_>>();
        assert!(
            found == expected,
            "palette {:?}, groups {:?}",
            labels(&found),
            labels(&expected)
        );
    }

    #[test]
    fn the_hud_overlaps_neither_the_palette_nor_the_help_line() {
        let (app, [palette, help, hud, _]) = build_ui();
        let h = rect(&app, hud);
        assert!(!overlap(h, rect(&app, palette)), "HUD {h:?} on the palette");
        assert!(!overlap(h, rect(&app, help)), "HUD {h:?} on the help line");
    }
}
