use super::*;
use crate::collision::{craft_bounds, craft_collision_shape, ground_half_space};
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::IVec3;

fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c
}

#[test]
fn box_penetrating_ground_reports_upward_corner_contacts() {
    // A unit craft lowered so its box (local y∈[0,1]) sinks below y=0.
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let ground = ground_half_space(0.0);
    // Body at y=-0.7 → box spans world y∈[-0.7, 0.3]; the 4 bottom corners are below 0.
    let pose = (DVec3::new(0.0, -0.7, 0.0), DQuat::IDENTITY);
    let cs = contacts(
        &shape,
        pose,
        craft_bounds(&craft),
        &ground,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        0.0,
    );
    assert_eq!(cs.len(), 4, "four bottom corners penetrate");
    for c in &cs {
        assert!(c.normal.dot(DVec3::Y) > 0.9, "normal points up");
        assert!((c.depth - 0.7).abs() < 1e-9, "0.7 below the ground");
    }
}

#[test]
fn box_clear_of_ground_has_no_contact() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let ground = ground_half_space(0.0);
    let pose = (DVec3::new(0.0, 10.0, 0.0), DQuat::IDENTITY);
    let cs = contacts(
        &shape,
        pose,
        craft_bounds(&craft),
        &ground,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        0.0,
    );
    assert!(cs.is_empty());
}

#[test]
fn broad_phase_culls_distant_bodies() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    let cs = contacts(
        &shape,
        (DVec3::ZERO, DQuat::IDENTITY),
        bounds,
        &shape,
        (DVec3::new(1000.0, 0.0, 0.0), DQuat::IDENTITY),
        bounds,
        0.0,
    );
    assert!(cs.is_empty());
}

#[test]
fn every_form_hull_volume_matches_the_catalog_volume() {
    // WI 837 derived-vs-derived: the mesh vertex hull IS the form. A future
    // non-convex catalog form would make the hull overclaim volume and fail
    // here loudly, by name — the convexity guard the collision fidelity
    // rests on.
    use crate::shape::{constants, hull_vertices, FORMS};
    use parry3d_f64::shape::Shape;
    for form in FORMS {
        let c = constants(form);
        for &o in &c.distinct_orientations {
            let pts: Vec<Vector> = hull_vertices(form, o).iter().map(|&p| to_v(p)).collect();
            let poly = ConvexPolyhedron::from_convex_hull(&pts).expect("admitted form hulls");
            let volume = 1.0 / poly.mass_properties(1.0).inv_mass;
            assert!(
                (volume - c.volume).abs() < 1e-9,
                "{form:?} o{o}: hull {volume} vs catalog {}",
                c.volume
            );
        }
    }
}

fn wedge_craft() -> VoxelCraft {
    use crate::shape::{FillMode, Form, ShapedCell};
    let mut c = unit_craft();
    c.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    c
}

/// The body rotation that faces the wedge's hypotenuse (outward normal
/// (0,1,−1)/√2) straight down: −135° about X. Under it the four hypotenuse-
/// quad vertices sit level (height 0 from the body origin), the two real
/// front vertices +1/√2 above, and the two *empty* cube corners 1/√2 BELOW
/// the resting face — the phantom-corner geometry in one pose.
fn hypotenuse_down() -> DQuat {
    DQuat::from_axis_angle(DVec3::X, (-135.0_f64).to_radians())
}

#[test]
fn a_hypotenuse_down_wedge_rests_on_its_quad_not_a_phantom_corner() {
    // WI 837 AC (geometric half). Same pose, shaped vs unshaped craft:
    // the wedge touches at exactly its four hypotenuse vertices at the
    // posed 0.01 penetration; the cube reports corners 1/√2 deeper — the
    // contact the wedge no longer has.
    let ground = ground_half_space(0.0);
    let pose = (DVec3::new(0.0, -0.01, 0.0), hypotenuse_down());
    let shaped = wedge_craft();
    let cs = contacts(
        &craft_collision_shape(&shaped),
        pose,
        craft_bounds(&shaped),
        &ground,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        0.0,
    );
    assert_eq!(cs.len(), 4, "the hypotenuse quad supports");
    for c in &cs {
        assert!((c.depth - 0.01).abs() < 1e-9, "flush rest: {}", c.depth);
        assert!(c.normal.dot(DVec3::Y) > 0.9);
    }
    let plain = unit_craft();
    let cb = contacts(
        &craft_collision_shape(&plain),
        pose,
        craft_bounds(&plain),
        &ground,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        0.0,
    );
    let max_depth = cb.iter().map(|c| c.depth).fold(0.0, f64::max);
    assert!(
        max_depth > 0.7,
        "the cube's phantom corner digs 1/√2 in: {max_depth}"
    );
}

#[test]
fn a_face_resting_convex_pair_gets_a_multi_point_manifold() {
    // WI 837: a cube craft face-resting on a wedge's full back (z = 1) face
    // through the PFM path yields the multi-point (face-clipped) manifold
    // that makes stacking stable — not a single deepest point.
    let cube = unit_craft();
    let wedge = wedge_craft();
    let cs = contacts(
        &craft_collision_shape(&cube),
        (DVec3::new(0.0, 0.0, 0.98), DQuat::IDENTITY), // 0.02 into the back face
        craft_bounds(&cube),
        &craft_collision_shape(&wedge),
        (DVec3::ZERO, DQuat::IDENTITY),
        craft_bounds(&wedge),
        0.0,
    );
    assert!(cs.len() >= 3, "face rest is multi-point: {}", cs.len());
    for c in &cs {
        assert!(
            c.normal.dot(DVec3::Z) > 0.9,
            "pushed out +Z: {:?}",
            c.normal
        );
        assert!(c.depth > 0.0 && c.depth < 0.05);
    }
}

#[test]
fn two_overlapping_craft_report_contact() {
    let craft = unit_craft();
    let shape = craft_collision_shape(&craft);
    let bounds = craft_bounds(&craft);
    // Boxes (each spans 0..1 locally) overlapped by 0.5 along x.
    let cs = contacts(
        &shape,
        (DVec3::ZERO, DQuat::IDENTITY),
        bounds,
        &shape,
        (DVec3::new(0.5, 0.0, 0.0), DQuat::IDENTITY),
        bounds,
        0.0,
    );
    assert!(!cs.is_empty(), "overlapping craft report a contact");
    assert!(cs[0].depth > 0.0);
}
