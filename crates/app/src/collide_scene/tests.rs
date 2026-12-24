use super::*;
use crate::rest_probe::RestProbe;
use sounding_sim::shape::{FillMode, Form, ShapedCell};

/// The coupling audit (WI 3121): the 2³ cube (projectile slot) and a one-cell aluminium cube (target
/// slot) scaled from 1 kg to 10 t, each on the ground and as a pair; and the shipped debris pile's
/// cubes on the ground and stacked.
#[test]
fn the_contacts_pass_the_coupling_audit() {
    use crate::coupling_sweep::{scaled, Audit, SWEEP_KG};
    use sounding_sim::contact::face_inverse_mass;
    use sounding_sim::coupling::{body_coupling, pair_coupling};
    let gravity = BODY.mu / (BODY.radius * BODY.radius);
    let at = |n: i32, material: Material| {
        move |s: f64| {
            let mut c = cube_craft(n, material);
            c.cell_size = s;
            c
        }
    };
    let fixture = |craft: VoxelCraft| {
        Some(Fixture {
            name: "swept".into(),
            craft,
        })
    };
    let inverse = |w: &CollideWorld| -> Vec<_> {
        w.colliders
            .iter()
            .map(|c| face_inverse_mass(c.body.mass, &c.voxels).expect("sizable"))
            .collect()
    };
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        let w = CollideWorld::new(&CollideFixtures {
            projectile: fixture(scaled(&at(2, Material::COMPOSITE), 1.0, kg)),
            target: fixture(scaled(&at(1, Material::ALUMINIUM), 1.0, kg)),
        });
        let inv = inverse(&w);
        for (i, label) in [(0, "2³ cube"), (1, "cell cube")] {
            let m = w.colliders[i].body.mass;
            audit.check(
                &format!("{label} on the ground"),
                m,
                body_coupling(&w.ground_contact(i), &inv[i], m, gravity, SUBSTEP_DT),
            );
        }
        let heavier = w.colliders[0].body.mass.max(w.colliders[1].body.mass);
        audit.check(
            "2³ cube on cell cube",
            kg,
            pair_coupling(
                &w.pair_contact(0, 1),
                &inv[0],
                &inv[1],
                heavier,
                gravity,
                SUBSTEP_DT,
            ),
        );
    }
    let w = CollideWorld::new(&CollideFixtures::default());
    let inv = inverse(&w);
    for (i, inverse) in inv.iter().enumerate().skip(2) {
        let m = w.colliders[i].body.mass;
        audit.check(
            &format!("pile cube {i} on the ground"),
            m,
            body_coupling(&w.ground_contact(i), inverse, m, gravity, SUBSTEP_DT),
        );
    }
    for (i, j) in [(2, 3), (3, 4)] {
        let m = w.colliders[i].body.mass;
        audit.check(
            &format!("pile cubes {i} and {j}"),
            m,
            pair_coupling(
                &w.pair_contact(i, j),
                &inv[i],
                &inv[j],
                m,
                gravity,
                SUBSTEP_DT,
            ),
        );
    }
    audit.finish(3 * SWEEP_KG.len() + 5);
}

#[test]
fn a_loaded_shaped_target_swaps_only_its_slot_and_rests_by_its_own_height() {
    let mut shaped = cube_craft(2, Material::ALUMINIUM);
    shaped.set_shape(ShapedCell {
        cell: IVec3::new(0, 1, 0),
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let fixtures = CollideFixtures {
        projectile: None,
        target: Some(Fixture {
            name: "shaped".into(),
            craft: shaped,
        }),
    };
    let w = CollideWorld::new(&fixtures);
    // Five bodies as always: slots 0/1 plus the untouched three-fragment pile.
    assert_eq!(w.colliders.len(), 5);
    // Slot 1 is the loaded shaped craft (mixed compound, WI 837); slot 0 keeps
    // the procedural cube at the historic `surface + 1.0` rest height.
    assert!(matches!(
        w.colliders[1].shape,
        CollisionShape::Compound { .. }
    ));
    assert!(matches!(
        w.colliders[0].shape,
        CollisionShape::CuboidCompound(_)
    ));
    assert!((w.colliders[0].body.position.y - BODY.radius - 1.0).abs() < 1e-9);
    let want = BODY.radius + rest_height(&w.colliders[1].voxels);
    assert!((w.colliders[1].body.position.y - want).abs() < 1e-9);
}

/// The two cubes keep still at rest, and the debris pile does not tumble (WI 3070). The pile
/// is not still: its pair contacts' normal damping, the default's, rocks the bottom cube, and
/// the capped friction lets the cubes above creep on that tilt.
#[test]
fn the_cubes_keep_still_and_the_pile_does_not_tumble() {
    let mut world = CollideWorld::new(&CollideFixtures::default());
    let n = world.colliders.len();
    let mut whole: Vec<RestProbe> = (0..n).map(|_| RestProbe::from(4.0)).collect();
    let mut last: Vec<RestProbe> = (0..n).map(|_| RestProbe::from(13.0)).collect();
    for k in 0..(14.0 / SUBSTEP_DT).round() as usize {
        world.substep(SUBSTEP_DT);
        let t = (k + 1) as f64 * SUBSTEP_DT;
        for (i, c) in world.colliders.iter().enumerate() {
            whole[i].sample(t, &c.body);
            last[i].sample(t, &c.body);
        }
    }
    whole[0].assert_still("projectile");
    whole[1].assert_still("target");
    for i in 2..n {
        let spin = whole[i].spin.max_element();
        assert!(spin <= 0.4, "pile cube {i} turning at {spin} rad/s");
        let speed = last[i].speed;
        assert!(
            speed <= 0.05,
            "pile cube {i} moving at {speed} m/s in the last second"
        );
    }
}
fn light_cube() -> VoxelCraft {
    let mut cube = cube_craft(1, Material::ALUMINIUM);
    cube.cell_size = 0.1;
    cube
}

/// Steps `world` for `secs`, probing every body from `from`; returns the probes and each body's
/// highest CoM height above the surface.
fn settle(world: &mut CollideWorld, secs: f64, from: f64) -> (Vec<RestProbe>, Vec<f64>) {
    let n = world.colliders.len();
    let mut probes: Vec<RestProbe> = (0..n).map(|_| RestProbe::from(from)).collect();
    let mut top = vec![f64::NEG_INFINITY; n];
    for k in 0..(secs / SUBSTEP_DT).round() as usize {
        world.substep(SUBSTEP_DT);
        let t = (k + 1) as f64 * SUBSTEP_DT;
        for (i, c) in world.colliders.iter().enumerate() {
            probes[i].sample(t, &c.body);
            top[i] = top[i].max(c.body.position.y - BODY.radius);
        }
    }
    (probes, top)
}

/// A lone 0.1 m aluminium cube (2.7 kg) in each slot, released 1 mm above its rest, keeps still and
/// is never thrown above its release (WI 3121).
#[test]
fn a_lone_light_cube_rests() {
    let slot = || {
        Some(Fixture {
            name: "cube".into(),
            craft: light_cube(),
        })
    };
    let mut world = CollideWorld::new(&CollideFixtures {
        projectile: slot(),
        target: slot(),
    });
    world.colliders.truncate(2);
    for c in &mut world.colliders {
        c.body.position.y += 0.001;
    }
    let (probes, top) = settle(&mut world, 10.0, 4.0);
    for i in 0..2 {
        probes[i].assert_still(&format!("cube {i}"));
        assert!(top[i] <= 0.052, "cube {i} rose to {} m", top[i]);
    }
}

/// Two 0.1 m aluminium cubes stacked 1 cm off centre, the upper released 0.5 mm above the lower:
/// both keep still, through their pair contact (WI 3121).
#[test]
fn a_stack_of_two_light_cubes_rests() {
    let surface = BODY.radius;
    let cube = light_cube();
    let mut world = CollideWorld::new(&CollideFixtures::default());
    world.colliders = vec![
        Collider::new(&cube, DVec3::new(0.0, surface + 0.051, 0.0), DVec3::ZERO),
        Collider::new(&cube, DVec3::new(0.01, surface + 0.1515, 0.0), DVec3::ZERO),
    ];
    let (probes, top) = settle(&mut world, 10.0, 4.0);
    for (i, rest) in [(0, 0.052), (1, 0.1525)] {
        probes[i].assert_still(&format!("cube {i}"));
        assert!(top[i] <= rest, "cube {i} rose to {} m", top[i]);
    }
}

/// The debris pile keeps still from 4 s: its upper cubes, each resting off-centre on the one below,
/// hold on their pairs' static friction instead of creeping (WI 3177).
#[test]
fn the_pile_keeps_still() {
    let mut world = CollideWorld::new(&CollideFixtures::default());
    let (probes, _) = settle(&mut world, 14.0, 4.0);
    for (i, p) in probes.iter().enumerate().skip(2) {
        p.assert_still(&format!("pile cube {i}"));
    }
}

/// The pile's resting pairs hold anchors, and a reset drops them with the bodies' state.
#[test]
fn a_reset_clears_the_piles_anchors() {
    let mut world = CollideWorld::new(&CollideFixtures::default());
    settle(&mut world, 4.0, 4.0);
    assert!(
        world.anchors.keys().any(|&(i, _)| i >= 2),
        "no pile pair anchored: {:?}",
        world.anchors.keys().collect::<Vec<_>>()
    );
    world.reset();
    assert!(world.anchors.is_empty());
}
