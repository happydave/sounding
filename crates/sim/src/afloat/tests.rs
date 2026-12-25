use super::*;
use crate::sim::CentralBody;
use crate::voxel::{Material, Voxel};

const BODY: CentralBody = CentralBody::EARTHLIKE;

/// The harbor seed hull (also the shipped `harbor-seed` blueprint): a
/// sealed **panel** pontoon — light, so it floats honestly under real
/// mass; the same hull in solid cubes would sink. Built directly as face
/// panels (WI 820 — the legacy flag converter is retired): inner+outer
/// skins around a double-hull void, the model the shipped blueprint
/// carries (pinned against the shipped file below).
pub(crate) fn seed_hull() -> VoxelCraft {
    let mut c = VoxelCraft::new(0.5);
    let (w, h, l) = (7, 5, 11);
    let mut cells = Vec::new();
    for x in 0..w {
        for y in 0..h {
            for z in 0..l {
                let on_surface =
                    x == 0 || x == w - 1 || y == 0 || y == h - 1 || z == 0 || z == l - 1;
                if on_surface {
                    cells.push(glam::IVec3::new(x, y, z));
                }
            }
        }
    }
    c.plate_shell(&cells, Material::ALUMINIUM);
    c
}

/// WI 820 fixture-faithfulness pin: the rewritten `seed_hull` (direct
/// plating, no legacy conversion) is exactly the craft the shipped
/// blueprint carries — the fixture rewrite cannot silently change shipped
/// content.
#[test]
fn the_seed_hull_matches_the_shipped_blueprint() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../content/blueprints/harbor-seed.json");
    let json = std::fs::read_to_string(path).expect("shipped blueprint readable");
    let doc = crate::persist::SavedDocument::from_json(&json).expect("shipped blueprint loads");
    let crate::persist::Payload::Blueprint(c) = &doc.payload else {
        panic!("blueprint payload expected");
    };
    assert_eq!(c.craft, seed_hull(), "fixture == shipped content");
}

/// The seed geometry in **solid cubes** (no panels) — the sinking
/// comparison hull (the legacy tests built this by clearing flags; since
/// WI 824 the seed has no flags to clear).
fn solid_shell() -> VoxelCraft {
    let mut c = VoxelCraft::new(0.5);
    let (w, h, l) = (7, 5, 11);
    for x in 0..w {
        for y in 0..h {
            for z in 0..l {
                let on_surface =
                    x == 0 || x == w - 1 || y == 0 || y == h - 1 || z == 0 || z == l - 1;
                if on_surface {
                    c.voxels.push(Voxel {
                        cell: glam::IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
    }
    c
}

/// Regenerates the shipped harbor seed-hull blueprint (WI 739):
/// `cargo test -p sounding_sim --lib write_harbor_seed_blueprint -- --ignored`
#[test]
#[ignore = "writes the shipped content/blueprints/harbor-seed.json artifact"]
fn write_harbor_seed_blueprint() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content/blueprints");
    let path = crate::library::save_blueprint(&dir, "Harbor Seed", &seed_hull()).unwrap();
    assert!(path.ends_with("harbor-seed.json"));
}

/// Net buoyancy of a craft fully submerged (max buoyancy − real weight):
/// >0 floats, <0 sinks.
fn net_buoyancy(craft: &VoxelCraft) -> f64 {
    let mp = craft.mass_properties().unwrap();
    let g = 9.81;
    let deep = DVec3::new(0.0, BODY.radius - 100.0, 0.0);
    let buoy = buoyancy_wrench(
        craft,
        mp.center_of_mass,
        deep,
        DQuat::IDENTITY,
        BODY.radius,
        0.0,
        1_025.0,
        g,
        &enclosed_cells(craft),
    )
    .force
    .length();
    buoy - mp.mass * g
}

#[test]
fn the_panel_seed_floats_but_a_solid_hull_sinks() {
    let seed = seed_hull();
    assert!(net_buoyancy(&seed) > 0.0, "the panel pontoon floats");
    assert!(
        net_buoyancy(&solid_shell()) < 0.0,
        "the same hull in solid cubes sinks"
    );
}

#[test]
fn assemble_float_uses_real_mass() {
    let seed = seed_hull();
    let (body, _) = assemble_float(&seed, BODY.mu, BODY.radius).unwrap();
    let mp = seed.mass_properties().unwrap();
    assert_eq!(body.mass, mp.mass, "real material mass — no auto-ballast");
}

#[test]
fn an_empty_lattice_does_not_assemble() {
    assert!(assemble_float(&VoxelCraft::new(0.5), BODY.mu, BODY.radius).is_none());
}

#[test]
fn synth_marine_drives_the_seed_hull_forward_and_steers() {
    let seed = seed_hull();
    let (body, dc) = assemble_float(&seed, BODY.mu, BODY.radius).unwrap();
    let mut mp = synth_marine(&seed);
    let fuel0 = mp.fuel();

    // Full ahead: forward thrust, fuel drawn.
    mp.drive(1.0, 0.0);
    let (f, tq) = mp.thrust_step(
        &crate::fluid::FluidMedium::EARTHLIKE,
        BODY.radius,
        body.position,
        body.orientation,
        dc.com,
        0.1,
    );
    assert!(
        f.length() > 0.0,
        "the keel screws are submerged and push: {f:?}"
    );
    let forward_world = body.orientation * DVec3::Z;
    assert!(f.dot(forward_world) > 0.0, "drives forward");
    assert!(mp.fuel() < fuel0, "fuel drawn under power");
    assert!(tq.length() >= 0.0);

    // Differential throttle yaws (nonzero steering moment about up).
    mp.drive(0.4, 0.6);
    let (_f2, tq2) = mp.thrust_step(
        &crate::fluid::FluidMedium::EARTHLIKE,
        BODY.radius,
        body.position,
        body.orientation,
        dc.com,
        0.1,
    );
    let up = body.position.normalize_or(DVec3::Y);
    assert!(
        tq2.dot(up).abs() > 1e-3,
        "differential thrust steers: {tq2:?}"
    );
}

#[test]
fn synth_ballast_overcomes_the_reserve() {
    let seed = seed_hull();
    let b = synth_ballast(&seed, BODY.radius).expect("a floating hull gets ballast");
    let reserve = net_buoyancy(&seed) / 9.81; // kg of reserve buoyancy
    let cap_mass = b.tanks[0].capacity * 1_025.0;
    assert!(
        cap_mass > reserve,
        "a full tank ({cap_mass} kg) overcomes the reserve ({reserve} kg)"
    );
    // A solid (sinking) hull gets none.
    assert!(synth_ballast(&solid_shell(), BODY.radius).is_none());
}

/// WI 725: the synthesized rudder sits in the water aft of the hull and
/// steers it **only when moving** — a yaw moment under way, nothing at a
/// standstill.
#[test]
fn synth_rudder_steers_the_moving_seed_hull_only_under_way() {
    let seed = seed_hull();
    let (body, dc) = assemble_float(&seed, BODY.mu, BODY.radius).unwrap();
    let mut r = synth_rudder(&seed);
    r.set_turn(1.0); // hard over
    let m = crate::fluid::FluidMedium::EARTHLIKE;

    // At rest: no flow ⇒ no steering.
    let (_, t_rest) = r.wrench(
        &m,
        BODY.radius,
        body.position,
        body.orientation,
        DVec3::ZERO,
        dc.com,
    );
    assert_eq!(t_rest, DVec3::ZERO, "no steering at a standstill");

    // Under way (forward, the hull's +Z): a real yaw moment about the local up.
    let forward = body.orientation * DVec3::Z;
    let (_, t_move) = r.wrench(
        &m,
        BODY.radius,
        body.position,
        body.orientation,
        forward * 5.0,
        dc.com,
    );
    let up = body.position.normalize_or(DVec3::Y);
    assert!(
        t_move.dot(up).abs() > 1e-3,
        "the rudder yaws the moving hull: {t_move:?}"
    );
}

/// WI 709: flooding the synthesized ballast flips the seed hull's net
/// buoyancy negative (it dives), and blowing it recovers positive net
/// buoyancy (it surfaces) — controllable and reversible.
#[test]
fn ballast_flips_net_buoyancy_dive_and_surface() {
    let seed = seed_hull();
    let mut b = synth_ballast(&seed, BODY.radius).expect("the panel hull has reserve buoyancy");
    let g = 9.81;
    let enc = enclosed_cells(&seed);
    let mp = seed.mass_properties().unwrap();
    let deep = DVec3::new(0.0, BODY.radius - 100.0, 0.0);
    let buoy = buoyancy_wrench(
        &seed,
        mp.center_of_mass,
        deep,
        DQuat::IDENTITY,
        BODY.radius,
        0.0,
        1_025.0,
        g,
        &enc,
    )
    .force
    .length();
    let net = |ballast: &Ballast| buoy - ballast.wet_mass(mp.center_of_mass, 1_025.0).mass * g;

    // Blown (empty): the panel hull floats.
    assert!(net(&b) > 0.0, "blown ballast ⇒ floats");
    // Flood it fully: it sinks.
    b.command = BallastCommand::Fill;
    b.step(100.0);
    assert!(net(&b) < 0.0, "flooded ballast ⇒ sinks (dives)");
    // Blow it again: it floats once more (reversible).
    b.command = BallastCommand::Blow;
    b.step(100.0);
    assert!(net(&b) > 0.0, "blown again ⇒ floats (reversible)");
}

#[test]
fn flooding_removes_buoyancy_bottom_up_and_sinks() {
    let seed = seed_hull();
    let (body, mut dc) = assemble_float(&seed, BODY.mu, BODY.radius).unwrap();
    let mut comps = FloodComps::for_craft(&seed);
    assert!(
        !comps.comps.is_empty(),
        "the sealed pontoon has a compartment"
    );
    let dry = dc.enclosed.len();
    comps.breach();
    // Step for a while: floodwater accumulates and the enclosed set shrinks.
    for _ in 0..600 {
        step_flooding(&mut comps, &body, &mut dc, 0.05);
    }
    assert!(comps.flooded_fraction() > 0.5, "breached: it floods");
    assert!(
        dc.enclosed.len() < dry,
        "enclosed-buoyancy cells shrink as it floods ({} < {dry})",
        dc.enclosed.len()
    );
    // Bottom-up: the remaining dry cells are the upper ones.
    if let Some(comp) = comps.comps.first() {
        let dry_cells = unflooded_cells(&comp.cells, comp.flood.flooded_fraction());
        if let (Some(first_all), Some(first_dry)) = (comp.cells.first(), dry_cells.first()) {
            assert!(first_dry.y >= first_all.y, "water filled from the bottom");
        }
    }
}

/// A craft of vehicle parts alone has a box around its parts (WI 3630).
#[test]
fn a_craft_of_vehicle_parts_has_a_finite_hull_box() {
    let (lo, hi) = hull_aabb(&crate::vehicle::tests::truck());
    assert!(lo.distance(DVec3::new(-0.94, 0.0, -2.90)) < 1.0e-9, "{lo}");
    assert!(hi.distance(DVec3::new(0.94, 2.30, 2.18)) < 1.0e-9, "{hi}");
}
