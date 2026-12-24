use super::*;
use crate::rest_probe::RestProbe;

/// Steps `secs` of substeps as `step_land` does, calling `each(world, t)` after each.
fn run(world: &mut LandWorld, secs: f64, mut each: impl FnMut(&mut LandWorld, f64)) {
    for k in 0..(secs / SUBSTEP_DT).round() as usize {
        let LandWorld {
            body,
            craft,
            params,
            pad,
            ..
        } = world;
        flight_step(body, craft, params, pad, SUBSTEP_DT);
        each(world, (k + 1) as f64 * SUBSTEP_DT);
    }
}

/// The coupling audit (WI 3121): the ground contact the scene gives its cube, scaled from 1 kg to
/// 10 t, is within the margins.
#[test]
fn the_ground_contact_passes_the_coupling_audit() {
    use crate::coupling_sweep::{scaled, Audit, SWEEP_KG};
    use sounding_sim::contact::face_inverse_mass;
    use sounding_sim::coupling::body_coupling;
    let gravity = BODY.mu / (BODY.radius * BODY.radius);
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        let v = scaled(&composite_cube, 1.0, kg);
        let world = LandWorld::with_craft(v.clone());
        let m = world.body.mass;
        let inverse = face_inverse_mass(m, &v).expect("sizable");
        let contact = world.params.ground.expect("a ground plane").contact;
        audit.check(
            "land cube on the ground",
            m,
            body_coupling(&contact, &inverse, m, gravity, SUBSTEP_DT),
        );
    }
    audit.finish(SWEEP_KG.len());
}

/// A lone 0.1 m aluminium cube (2.7 kg) released 1 mm above its rest keeps still on the ground and
/// is never thrown above its release (WI 3121).
#[test]
fn a_lone_light_cube_rests_on_the_ground() {
    let mut cube = VoxelCraft::new(0.1);
    cube.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mut world = LandWorld::with_craft(cube);
    world.body.position = DVec3::new(0.0, BODY.radius + 0.051, 0.0);
    let mut probe = RestProbe::from(4.0);
    let mut top = f64::NEG_INFINITY;
    run(&mut world, 10.0, |w, t| {
        probe.sample(t, &w.body);
        top = top.max(w.altitude());
    });
    probe.assert_still("lone cube");
    assert!(top <= 0.052, "the cube rose to {top} m");
    assert!(world.body.position.is_finite());
}

/// The dropped cube, landed, keeps still on the ground (WI 3070): its capped friction does not
/// reverse the slip every substep.
#[test]
fn the_dropped_craft_keeps_still_on_the_ground() {
    let mut world = LandWorld::new();
    let mut probe = RestProbe::from(4.0);
    run(&mut world, 14.0, |w, t| probe.sample(t, &w.body));
    probe.assert_still("landed cube");
}

/// Capped friction still stops a slide: kicked to 1 m/s along x at rest, the cube is below
/// 1 cm/s within 0.5 s and then holds its place.
#[test]
fn friction_stops_a_sliding_craft() {
    let mut world = LandWorld::new();
    run(&mut world, 4.0, |_, _| {});
    world.body.velocity.x += 1.0;
    let mut stopped = None;
    let mut hold = RestProbe::from(0.5);
    run(&mut world, 3.0, |w, t| {
        let v = w.body.velocity;
        if stopped.is_none() && DVec3::new(v.x, 0.0, v.z).length() < 0.01 {
            stopped = Some(t);
        }
        hold.sample(t, &w.body);
    });
    let stopped = stopped.expect("the slide never stopped");
    assert!(stopped <= 0.5, "still sliding {stopped} s after the kick");
    assert!(
        hold.drift() <= 1e-3,
        "moved {} m after stopping",
        hold.drift()
    );
}
