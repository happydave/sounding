use super::*;
use crate::rest_probe::RestProbe;
use sounding_sim::shape::{FillMode, Form, ShapedCell};

/// A frangible bar with a shaped (wedge) nose cell — the minimal craft that
/// forces the WI 837 mixed compound.
fn shaped_dart() -> VoxelCraft {
    let mut c = frangible_bar(4);
    c.set_shape(ShapedCell {
        cell: IVec3::new(3, 0, 0),
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    c
}

#[test]
fn default_fixtures_are_the_procedural_bar_and_block_at_their_historic_heights() {
    let w = CrashWorld::new(&CrashFixtures::default());
    assert_eq!(w.pieces[0].voxels.voxels.len(), 6);
    assert_eq!(w.pieces[1].voxels.voxels.len(), 27);
    // The rest_height generalization reproduces the old hard-coded 0.5 / 1.5.
    assert!((w.pieces[0].body.position.y - 0.5).abs() < 1e-12);
    assert!((w.pieces[1].body.position.y - 1.5).abs() < 1e-12);
    assert!(matches!(
        w.pieces[0].shape(),
        CollisionShape::CuboidCompound(_)
    ));
}

#[test]
fn a_loaded_shaped_projectile_takes_the_compound_path_and_reset_restores_it() {
    let fixtures = CrashFixtures {
        projectile: Some(Fixture {
            name: "dart".into(),
            craft: shaped_dart(),
        }),
        target: None,
    };
    let mut w = CrashWorld::new(&fixtures);
    // Slot 0 carries the loaded shaped craft (mixed compound, WI 837); slot 1
    // keeps the procedural target (box fast path).
    assert!(matches!(
        w.pieces[0].shape(),
        CollisionShape::Compound { .. }
    ));
    assert!(matches!(
        w.pieces[1].shape(),
        CollisionShape::CuboidCompound(_)
    ));
    assert!((w.pieces[0].body.position.y - rest_height(&w.pieces[0].voxels)).abs() < 1e-12);
    // R after some simulation restores the *loaded* fixture, not the default bar.
    for _ in 0..10 {
        w.substep(SUBSTEP_DT);
    }
    w.reset(&fixtures);
    assert_eq!(w.pieces.len(), 2);
    assert!(w.intact);
    assert_eq!(w.pieces[0].voxels.voxels.len(), 4);
    assert!(matches!(
        w.pieces[0].shape(),
        CollisionShape::Compound { .. }
    ));
}

/// The coupling audit (WI 3121): each piece's ground contact and the bar–block pair, with the bar
/// and then the block scaled from 1 kg to 10 t against the other as shipped.
#[test]
fn the_contacts_pass_the_coupling_audit() {
    use crate::coupling_sweep::{scaled, Audit, SWEEP_KG};
    use sounding_sim::contact::face_inverse_mass;
    use sounding_sim::coupling::{body_coupling, pair_coupling};
    let bar = |s: f64| {
        let mut c = frangible_bar(6);
        c.cell_size = s;
        c
    };
    let steel = |s: f64| {
        let mut c = block(3, Material::STEEL);
        c.cell_size = s;
        c
    };
    let fixture = |craft: VoxelCraft| {
        Some(Fixture {
            name: "swept".into(),
            craft,
        })
    };
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        for (swept, fixtures) in [
            (
                0,
                CrashFixtures {
                    projectile: fixture(scaled(&bar, 1.0, kg)),
                    target: None,
                },
            ),
            (
                1,
                CrashFixtures {
                    projectile: None,
                    target: fixture(scaled(&steel, 1.0, kg)),
                },
            ),
        ] {
            let w = CrashWorld::new(&fixtures);
            let inverse: Vec<_> = w
                .pieces
                .iter()
                .map(|p| face_inverse_mass(p.body.mass, &p.voxels).expect("sizable"))
                .collect();
            let m = w.pieces[swept].body.mass;
            let label = ["bar", "block"][swept];
            audit.check(
                &format!("{label} on the ground"),
                m,
                body_coupling(&w.ground_contact(swept), &inverse[swept], m, G, SUBSTEP_DT),
            );
            let heavier = w.pieces[0].body.mass.max(w.pieces[1].body.mass);
            audit.check(
                &format!("bar on block, {label} swept"),
                m,
                pair_coupling(
                    &w.pair_contact(0, 1),
                    &inverse[0],
                    &inverse[1],
                    heavier,
                    G,
                    SUBSTEP_DT,
                ),
            );
        }
    }
    audit.finish(4 * SWEEP_KG.len());
}

/// A lone 0.1 m aluminium cube (2.7 kg) in each slot, released 1 mm above its rest, keeps still and
/// is never thrown above its release (WI 3121).
#[test]
fn a_lone_light_cube_rests() {
    let mut cube = VoxelCraft::new(0.1);
    cube.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let slot = || {
        Some(Fixture {
            name: "cube".into(),
            craft: cube.clone(),
        })
    };
    let mut world = CrashWorld::new(&CrashFixtures {
        projectile: slot(),
        target: slot(),
    });
    for p in &mut world.pieces {
        p.body.position.y += 0.001;
    }
    let mut probes: Vec<RestProbe> = world.pieces.iter().map(|_| RestProbe::from(4.0)).collect();
    let mut top = f64::NEG_INFINITY;
    ram(&mut world, 0.0, 10.0, |w, t| {
        for (p, piece) in probes.iter_mut().zip(&w.pieces) {
            p.sample(t, &piece.body);
            top = top.max(piece.body.position.y);
        }
    });
    assert_eq!(probes.len(), 2);
    for (i, p) in probes.iter().enumerate() {
        p.assert_still(&format!("cube {i}"));
    }
    assert!(top <= 0.052, "a cube rose to {top} m");
}

/// Holds thrust for `hold` seconds, then coasts to `secs`; `each(world, t)` after every substep.
fn ram(world: &mut CrashWorld, hold: f64, secs: f64, mut each: impl FnMut(&CrashWorld, f64)) {
    for k in 0..(secs / SUBSTEP_DT).round() as usize {
        world.thrust = (k as f64 * SUBSTEP_DT) < hold;
        world.substep(SUBSTEP_DT);
        each(world, (k + 1) as f64 * SUBSTEP_DT);
    }
}

/// Probes every piece from `from` to the end of a `hold`-second ram run to `secs`; pieces are
/// counted at `from`, after any fracture.
fn rest_after(hold: f64, from: f64, secs: f64) -> (CrashWorld, Vec<RestProbe>) {
    let mut world = CrashWorld::new(&CrashFixtures::default());
    let mut probes: Vec<RestProbe> = Vec::new();
    ram(&mut world, hold, secs, |w, t| {
        if t + 1e-9 >= from && probes.is_empty() {
            probes = w.pieces.iter().map(|_| RestProbe::from(t)).collect();
        }
        for (p, piece) in probes.iter_mut().zip(&w.pieces) {
            p.sample(t, &piece.body);
        }
    });
    (world, probes)
}

/// The bar and the block keep still at rest (WI 3070).
#[test]
fn the_pieces_keep_still_at_rest() {
    let (_, probes) = rest_after(0.0, 1.0, 11.0);
    for (i, p) in probes.iter().enumerate() {
        p.assert_still(&format!("piece {i}"));
    }
}

/// After a ram that leaves the bar intact, both keep still: the 212 t block's friction is capped
/// at its own value, not the bar's, so it does not skate.
#[test]
fn a_ram_that_leaves_the_bar_whole_leaves_both_still() {
    let (world, probes) = rest_after(0.35, 10.0, 14.0);
    assert!(world.intact, "a 0.35 s ram shattered the bar");
    assert_eq!(probes.len(), 2);
    for (i, p) in probes.iter().enumerate() {
        p.assert_still(&format!("piece {i}"));
    }
}

/// A ram at 12.1 m/s (thrust held 0.37 s) leaves the bar whole. Uncapped, the bar and block's
/// pair friction adds a sideways load of 0.8 times the normal one to a head-on impact, and the
/// fracture check reads the whole contact force, so this ram shattered it (WI 3070).
#[test]
fn a_ram_below_the_shatter_edge_leaves_the_bar_whole() {
    let mut world = CrashWorld::new(&CrashFixtures::default());
    ram(&mut world, 0.37, 3.0, |_, _| {});
    assert!(world.intact, "a 0.37 s ram shattered the bar");
}

/// A hard ram (thrust held 0.7 s, about 22 m/s) still shatters the bar, and the pieces then
/// keep still; a gentle one (0.3 s, under 10 m/s) does not shatter it.
#[test]
fn a_hard_ram_shatters_the_bar_and_a_gentle_one_does_not() {
    let (world, probes) = rest_after(0.7, 10.0, 14.0);
    assert!(!world.intact, "a 0.7 s ram left the bar whole");
    assert!(
        probes.len() > 2,
        "{} pieces after the shatter",
        probes.len()
    );
    for (i, p) in probes.iter().enumerate() {
        p.assert_still(&format!("piece {i} after the shatter"));
    }
    let mut gentle = CrashWorld::new(&CrashFixtures::default());
    ram(&mut gentle, 0.3, 3.0, |_, _| {});
    assert!(gentle.intact, "a 0.3 s ram shattered the bar");
}
