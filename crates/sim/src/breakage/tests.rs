use super::*;
use crate::voxel::{Material, Thermal, Voxel};

/// A straight bar of `n` unit cells along +x, all one material.
fn bar(n: i32, material: Material) -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for x in 0..n {
        c.voxels.push(Voxel {
            cell: IVec3::new(x, 0, 0),
            material,
        });
    }
    c
}

fn total_mass(frags: &[VoxelCraft]) -> f64 {
    frags
        .iter()
        .filter_map(|f| f.mass_properties().map(|mp| mp.mass))
        .sum()
}

/// A single unit-cell fragment + its body at `pos` with velocity `vel`.
fn cube_fragment(pos: DVec3, vel: DVec3) -> (VoxelCraft, ActiveBody) {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mp = c.mass_properties().expect("one voxel has mass");
    let body = ActiveBody::new(pos, vel, mp.mass, mp.inertia);
    (c, body)
}

fn flat_ground(y: f64) -> CollisionShape {
    CollisionShape::HalfSpace {
        normal: DVec3::Y,
        offset: y,
    }
}

// --- WI 629 debris stepper ---

#[test]
fn debris_fragment_falls_and_comes_to_rest() {
    // A cube released at y=5 over a ground at y=0 settles near the surface with ~zero speed.
    let mut frags = vec![cube_fragment(DVec3::new(0.0, 5.0, 0.0), DVec3::ZERO)];
    let ground = flat_ground(0.0);
    let g = DVec3::new(0.0, -9.81, 0.0);
    for _ in 0..3000 {
        step_debris(&mut frags, &ground, &[], g, 0.004);
    }
    let b = &frags[0].1;
    assert!(b.position.is_finite(), "position went non-finite");
    assert!(
        b.position.y < 5.0,
        "fragment did not fall: y={}",
        b.position.y
    );
    // Resting on the surface: the CoM (cube centre, ~0.5 above its base) hovers near +0.5, neither
    // sunk through the plane nor floating, and the speed has bled off.
    assert!(
        (-0.2..1.2).contains(&b.position.y),
        "fragment not resting on the ground: y={}",
        b.position.y
    );
    assert!(
        b.velocity.length() < 1.0,
        "fragment not at rest: |v|={}",
        b.velocity.length()
    );
}

#[test]
fn debris_overlapping_fragments_separate_without_sinking() {
    // Two cubes overlapping along x (ground far below, to isolate inter-fragment contact) push
    // apart: their x-separation grows and neither sinks through the distant ground.
    let mut frags = vec![
        cube_fragment(DVec3::new(0.0, 0.0, 0.0), DVec3::ZERO),
        cube_fragment(DVec3::new(0.5, 0.0, 0.0), DVec3::ZERO),
    ];
    let ground = flat_ground(-1000.0);
    let sep0 = (frags[1].1.position - frags[0].1.position).length();
    for _ in 0..50 {
        step_debris(&mut frags, &ground, &[], DVec3::ZERO, 0.004);
    }
    let sep1 = (frags[1].1.position - frags[0].1.position).length();
    assert!(
        sep1 >= sep0,
        "overlapping fragments did not separate: {sep0} -> {sep1}"
    );
    for (_, b) in &frags {
        assert!(b.position.is_finite());
        assert!(b.position.y > -1.5, "a fragment sank: y={}", b.position.y);
    }
}

#[test]
fn debris_free_fall_is_gravity_impulse_and_finite() {
    // No contact (ground far below): one step changes vertical velocity by exactly g·dt.
    let mut frags = vec![cube_fragment(DVec3::new(0.0, 0.0, 0.0), DVec3::ZERO)];
    let ground = flat_ground(-1000.0);
    let dt = 0.01;
    step_debris(&mut frags, &ground, &[], DVec3::new(0.0, -9.81, 0.0), dt);
    let b = &frags[0].1;
    assert!(b.velocity.is_finite() && b.position.is_finite());
    assert!(
        (b.velocity.y - (-9.81 * dt)).abs() < 1e-9,
        "free-fall Δv≠g·dt: vy={}",
        b.velocity.y
    );
    assert!(
        b.velocity.x.abs() < 1e-12 && b.velocity.z.abs() < 1e-12,
        "free fall gained lateral velocity"
    );
}

#[test]
fn debris_is_stopped_by_a_static_obstacle() {
    // A fragment sliding toward a static box (ground far below, no gravity) is pushed back, not
    // through it. Mirrors the app's `Obstacle` setup — box centred at the body via `shape_pose`
    // (local centre ZERO, dry_com ZERO), with broad-phase bounds.
    use crate::collision::BoxShape;
    use glam::DMat3;
    let mut frags = vec![cube_fragment(
        DVec3::new(0.0, 0.5, 0.0),
        DVec3::new(8.0, 0.0, 0.0),
    )];
    // A wall centred at x=3, spanning x∈[2.5,3.5].
    let half = DVec3::new(0.5, 1.0, 1.0);
    let wall_body = ActiveBody::new(
        DVec3::new(3.0, 0.5, 0.0),
        DVec3::ZERO,
        1.0e12,
        DMat3::IDENTITY,
    );
    let wall_shape = CollisionShape::CuboidCompound(vec![BoxShape {
        center: DVec3::ZERO,
        half_extents: half,
    }]);
    let obstacles = [StaticCollider {
        body: &wall_body,
        shape: &wall_shape,
        bounds: Some(Bounds {
            aabb_min: -half,
            aabb_max: half,
            sphere_center: DVec3::ZERO,
            sphere_radius: half.length(),
        }),
    }];
    let ground = flat_ground(-1000.0);
    for _ in 0..400 {
        step_debris(&mut frags, &ground, &obstacles, DVec3::ZERO, 0.004);
    }
    let b = &frags[0].1;
    assert!(b.position.is_finite());
    // The fragment (half-width 0.5) cannot have crossed to the wall's far face (x ≥ 3.5 − 0.5).
    assert!(
        b.position.x < 3.0,
        "fragment ghosted through the wall: x={}",
        b.position.x
    );
}

// --- I1 partition ---

#[test]
fn connected_bar_is_one_component() {
    let c = bar(4, Material::ALUMINIUM);
    let frags = connected_components(&c, &Severed::new());
    assert_eq!(frags.len(), 1);
    assert_eq!(frags[0].voxels.len(), 4);
}

#[test]
fn severing_a_bond_splits_in_two() {
    let c = bar(4, Material::ALUMINIUM);
    // Cut between x=1 and x=2.
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(1, 0, 0), IVec3::new(2, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert_eq!(frags.len(), 2);
    let mut sizes: Vec<usize> = frags.iter().map(|f| f.voxels.len()).collect();
    sizes.sort_unstable();
    assert_eq!(sizes, vec![2, 2]);
}

#[test]
fn fragment_without_control_point_is_uncontrolled() {
    // A bar with a Command device at x=0. Cut it in two: the fragment holding
    // the command device retains control; the other is uncontrolled debris (WI 562).
    use crate::voxel::{Device, DeviceKind};
    let mut c = bar(4, Material::ALUMINIUM);
    c.devices.push(Device::structural(
        IVec3::new(0, 0, 0),
        10.0,
        DeviceKind::Command,
    ));
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(1, 0, 0), IVec3::new(2, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert_eq!(frags.len(), 2);
    let controllable = frags.iter().filter(|f| f.has_control_point()).count();
    assert_eq!(
        controllable, 1,
        "exactly one fragment keeps the control point"
    );
    // The fragment containing x=0 is the controllable one; the other is inert.
    let with = frags
        .iter()
        .find(|f| f.voxels.iter().any(|v| v.cell.x == 0))
        .unwrap();
    let without = frags
        .iter()
        .find(|f| f.voxels.iter().all(|v| v.cell.x != 0))
        .unwrap();
    assert!(with.has_control_point());
    assert!(!without.has_control_point());
}

#[test]
fn non_separating_cut_stays_connected() {
    // An L: (0,0,0)-(1,0,0)-(1,1,0). Severing the x bond at y=0 leaves the
    // path around through (1,1,0)? No — (0,0,0) only connects via (1,0,0).
    // Build a loop so a single severed bond does not disconnect it.
    let mut c = VoxelCraft::new(1.0);
    for cell in [
        IVec3::new(0, 0, 0),
        IVec3::new(1, 0, 0),
        IVec3::new(1, 1, 0),
        IVec3::new(0, 1, 0),
    ] {
        c.voxels.push(Voxel {
            cell,
            material: Material::STEEL,
        });
    }
    // Cut one edge of the loop; the ring keeps it connected.
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(0, 0, 0), IVec3::new(1, 0, 0)));
    assert_eq!(connected_components(&c, &severed).len(), 1);
}

#[test]
fn devices_follow_their_component() {
    use crate::voxel::{Device, DeviceKind};
    let mut c = bar(4, Material::ALUMINIUM);
    c.devices.push(Device::structural(
        IVec3::new(0, 0, 0),
        50.0,
        DeviceKind::Tank,
    ));
    c.devices.push(Device::structural(
        IVec3::new(3, 0, 0),
        50.0,
        DeviceKind::Engine,
    ));
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(1, 0, 0), IVec3::new(2, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert_eq!(frags.len(), 2);
    // Each fragment kept exactly one device.
    assert!(frags.iter().all(|f| f.devices.len() == 1));
}

// --- I2 mass conservation ---

#[test]
fn severing_conserves_mass() {
    let c = bar(6, Material::STEEL);
    let before = c.mass_properties().unwrap().mass;
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(2, 0, 0), IVec3::new(3, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert!((total_mass(&frags) - before).abs() < 1e-9);
}

// --- I4 stress proxy ---

#[test]
fn strong_axial_load_breaks_weak_load_does_not() {
    // A long aluminium bar decelerating along its length.
    let c = bar(11, Material::ALUMINIUM);
    // Gentle: 1 m/s² — bonds (3.1e8 Pa × 1 m²) trivially hold.
    assert!(break_craft(&c, DVec3::new(-1.0, 0.0, 0.0), DVec3::ZERO).is_none());
    // Brutal: each cell is ~2700 kg; a huge deceleration overwhelms a bond.
    // Required across the mid-cut ≈ (outboard mass) · a; pick a that exceeds
    // 3.1e8 N. Outboard ~5 cells ≈ 13_500 kg → a ≈ 3e8/13500 ≈ 2.3e4 enough.
    let frags = break_craft(&c, DVec3::new(-5.0e4, 0.0, 0.0), DVec3::ZERO)
        .expect("brutal load should break it");
    assert!(frags.len() >= 2, "expected a break, got {}", frags.len());
}

#[test]
fn stronger_material_resists_the_same_load() {
    // A load in the window that breaks aluminium (3.1e8 Pa) but not titanium
    // (9.0e8 Pa). Mid-cut outboard ≈ 5 cells; aluminium 2700 kg/cell, titanium
    // 4500. At a = 3.0e4: Al 5·2700·3e4 = 4.05e8 > 3.1e8 (breaks); Ti
    // 5·4500·3e4 = 6.75e8 < 9.0e8 (holds).
    let load = DVec3::new(-3.0e4, 0.0, 0.0);
    let weak = bar(11, Material::ALUMINIUM);
    let strong = bar(11, Material::TITANIUM);
    assert!(break_craft(&weak, load, DVec3::ZERO).is_some());
    assert!(break_craft(&strong, load, DVec3::ZERO).is_none());
}

#[test]
fn single_voxel_never_breaks() {
    let c = bar(1, Material::ALUMINIUM);
    assert!(break_craft(&c, DVec3::new(0.0, -1.0e9, 0.0), DVec3::ZERO).is_none());
}

// --- I3 momentum conservation (the kinematic split) ---

#[test]
fn split_conserves_linear_and_angular_momentum() {
    // A spinning bar broken in the middle.
    let c = bar(6, Material::ALUMINIUM);
    let mp = c.mass_properties().unwrap();
    let parent = ActiveBody::new(
        DVec3::new(100.0, 0.0, 0.0),
        DVec3::new(0.0, 10.0, 0.0),
        mp.mass,
        mp.inertia,
    )
    .with_angular_velocity(DVec3::new(0.0, 0.0, 2.0));

    // Parent momenta (about the parent CoM). The active body stores angular
    // momentum (I_world·ω) directly as a public field.
    let p_parent = parent.mass * parent.velocity;
    let l_parent = parent.angular_momentum;

    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(2, 0, 0), IVec3::new(3, 0, 0)));
    let frags = connected_components(&c, &severed);
    let bodies = split_active(&c, &parent, &frags);
    assert_eq!(bodies.len(), 2);

    // Sum fragment momenta about the parent CoM.
    let mut p_sum = DVec3::ZERO;
    let mut l_sum = DVec3::ZERO;
    for b in &bodies {
        p_sum += b.mass * b.velocity;
        let r = b.position - parent.position;
        // spin (stored) + orbital about the parent CoM
        l_sum += b.angular_momentum + b.mass * r.cross(b.velocity - parent.velocity);
    }
    assert!(
        (p_sum - p_parent).length() < 1e-6,
        "linear: {p_sum} vs {p_parent}"
    );
    assert!(
        (l_sum - l_parent).length() < 1e-6,
        "angular: {l_sum} vs {l_parent}"
    );
}

#[test]
fn fracture_flings_fragments_apart_when_spinning() {
    // A fast-spinning bar: centripetal load snaps it; the tips fly off with
    // different velocities (the ω×r fling).
    let c = bar(9, Material::ALUMINIUM);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia)
        .with_angular_velocity(DVec3::new(0.0, 0.0, 200.0)); // very fast spin
    let pieces = fracture(&c, &body, DVec3::ZERO).expect("spin should snap it");
    assert!(pieces.len() >= 2);
    // The fragment bodies do not all share one velocity (tangential fling).
    let v0 = pieces[0].1.velocity;
    assert!(
        pieces.iter().any(|(_, b)| (b.velocity - v0).length() > 1.0),
        "fragments should fly apart"
    );
}

#[test]
fn intact_craft_does_not_fracture() {
    let c = bar(4, Material::TITANIUM);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia);
    assert!(fracture(&c, &body, DVec3::ZERO).is_none());
}

// --- WI 594: breakage-on-impact (contact force → fracture) ---

/// A frangible (low-strength) material so an achievable impact force crosses the threshold.
const FRANGIBLE: Material = Material {
    density: 2700.0,
    strength: 2.0e6,
    thermal: Thermal::INERT,
};

#[test]
fn hard_impact_force_fractures_but_gentle_does_not() {
    // A 6-cell frangible bar. Axial contact force along its length.
    let c = bar(6, FRANGIBLE);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::new(50.0, 0.0, 0.0), mp.mass, mp.inertia);
    // Gentle: a small contact force (CoM decel ~30 m/s²) — bonds hold.
    assert!(
        fracture_on_impact(&c, &body, DVec3::new(-5.0e5, 0.0, 0.0)).is_none(),
        "a light touch should not fracture"
    );
    // Hard: a large contact force (CoM decel ~300 m/s²) overruns the 2 MPa bonds.
    let pieces = fracture_on_impact(&c, &body, DVec3::new(-5.0e6, 0.0, 0.0))
        .expect("a hard impact should fracture");
    assert!(pieces.len() >= 2, "expected a break, got {}", pieces.len());
}

#[test]
fn impact_fragments_are_collidable() {
    // Every fragment from an impact has a non-empty collision shape and broad-phase bounds,
    // so it participates in collision thereafter (WI 593).
    use crate::collision::{craft_bounds, craft_collision_shape, CollisionShape};
    let c = bar(6, FRANGIBLE);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia);
    let pieces = fracture_on_impact(&c, &body, DVec3::new(-5.0e6, 0.0, 0.0)).unwrap();
    for (frag, _) in &pieces {
        let CollisionShape::CuboidCompound(boxes) = craft_collision_shape(frag) else {
            panic!("fragment shape is a cuboid compound");
        };
        assert!(!boxes.is_empty(), "fragment has collision boxes");
        assert!(
            craft_bounds(frag).is_some(),
            "fragment has broad-phase bounds"
        );
    }
}

#[test]
fn massless_body_does_not_fracture() {
    let c = bar(4, FRANGIBLE);
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, 0.0, glam::DMat3::ZERO);
    assert!(fracture_on_impact(&c, &body, DVec3::new(1.0e9, 0.0, 0.0)).is_none());
}

#[test]
fn strong_craft_survives_the_same_impact() {
    // The same hard impact that shatters the frangible bar leaves a titanium bar intact —
    // the threshold is the material's, not a fixed force.
    let c = bar(6, Material::TITANIUM);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia);
    assert!(fracture_on_impact(&c, &body, DVec3::new(-5.0e6, 0.0, 0.0)).is_none());
}

// --- durable-format strictness (WI 848) ---

#[test]
fn material_without_strength_is_rejected() {
    // WI 848 retired the pre-strength load default (1e12 Pa, "effectively
    // unbreakable") — it masked drift rather than enabling additive schema.
    // A strength-less material must now fail loudly, not load indestructible.
    let err = serde_json::from_str::<Material>(r#"{"density": 1234.0}"#).unwrap_err();
    assert!(err.to_string().contains("strength"), "{err}");
}

#[test]
fn fragment_inertia_is_finite_for_single_voxel_fragment() {
    // A 2-cell bar split into two single-voxel fragments: each has a defined,
    // finite inertia (guarded as in WI 505/515).
    let c = bar(2, Material::ALUMINIUM);
    let mp = c.mass_properties().unwrap();
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, mp.mass, mp.inertia)
        .with_angular_velocity(DVec3::new(1.0, 0.0, 0.0));
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::new(0, 0, 0), IVec3::new(1, 0, 0)));
    let frags = connected_components(&c, &severed);
    let bodies = split_active(&c, &body, &frags);
    for b in &bodies {
        assert!(b.position.is_finite() && b.velocity.is_finite());
        assert!(b.angular_velocity().is_finite());
    }
}

// --- WI 828: face panels in the breakage graph ---

/// The WI 824 interim seam, flipped by WI 828: a converted all-plate beam is
/// a structure now — its mullion edge bonds carry load and fail like any
/// other, while the solid beam's behaviour is untouched.
#[test]
fn a_converted_plate_beam_breaks_like_a_structure() {
    let mut solid = VoxelCraft::new(0.5);
    for x in 0..6 {
        solid.voxels.push(Voxel {
            cell: IVec3::new(x, 0, 0),
            material: Material::ALUMINIUM,
        });
    }
    // The beam as plates only, no voxels (WI 820: built directly via
    // plate_shell — the converted-legacy form this fixture used to build).
    let cells: Vec<IVec3> = solid.voxels.iter().map(|v| v.cell).collect();
    let mut panel = VoxelCraft::new(solid.cell_size);
    panel.plate_shell(&cells, Material::ALUMINIUM);
    assert!(panel.voxels.is_empty(), "plated beam is all plates");

    let heavy = DVec3::new(0.0, 200_000.0, 0.0); // a bending load past the beam's strength
    let light = DVec3::new(0.0, 1_000.0, 0.0); // a load neither beam fails under
    assert!(
        failing_cut(&solid, heavy, DVec3::ZERO).is_some(),
        "solid fractures under heavy load (unchanged)"
    );
    assert!(failing_cut(&solid, light, DVec3::ZERO).is_none());
    assert!(
        failing_cut(&panel, heavy, DVec3::ZERO).is_some(),
        "the plate tube's edge bonds fail under the heavy load (WI 828)"
    );
    assert!(
        failing_cut(&panel, light, DVec3::ZERO).is_none(),
        "the plate tube holds a light load"
    );
}

#[test]
fn a_plate_joint_is_never_stronger_than_the_solid_it_replaces() {
    // The R2 comparison with the outboard mass held constant: two cells with a
    // one-cell gap, bridged (a) by a solid cell (full face bonds, 1.0·S·s²)
    // and (b) by a plate spanning the gap's top boundary (one lattice edge to
    // each side, 0.05·S·s²). Pulling the far cell at the same acceleration:
    // the plate bridge tears where the solid bridge holds.
    //   plate bond: 0.05 · 3.1e8 = 1.55e7 N; far cell 2700 kg
    //   solid bond: 3.1e8 N
    //   a = 2.0e4 → load 5.4e7 N: plate ratio 3.5 (breaks), solid 0.17 (holds)
    let far = IVec3::new(2, 0, 0);
    let mut solid_bridge = VoxelCraft::new(1.0);
    for cell in [IVec3::ZERO, IVec3::new(1, 0, 0), far] {
        solid_bridge.voxels.push(Voxel {
            cell,
            material: Material::ALUMINIUM,
        });
    }
    let mut plate_bridge = VoxelCraft::new(1.0);
    for cell in [IVec3::ZERO, far] {
        plate_bridge.voxels.push(Voxel {
            cell,
            material: Material::ALUMINIUM,
        });
    }
    // The plate lies on the gap cell's +Y boundary; its x=1 and x=2 lattice
    // edges seat into the two cells (one edge each).
    plate_bridge.set_face_panel(IVec3::new(1, 0, 0), IVec3::Y, Some(Material::ALUMINIUM));

    let pull = DVec3::new(2.0e4, 0.0, 0.0);
    assert!(
        failing_cut(&plate_bridge, pull, DVec3::ZERO).is_some(),
        "the plate bridge tears"
    );
    assert!(
        failing_cut(&solid_bridge, pull, DVec3::ZERO).is_none(),
        "the solid bridge holds the same pull"
    );
}

#[test]
fn an_overloaded_plate_sail_sheds_while_the_frame_survives() {
    // A 3-cell beam continued by a 5-plate coplanar sail (each joint one
    // mullion edge, 0.05·S·s² = 1.55e7 N). Per unit acceleration:
    //   shed joint:  5 plates · 135 kg = 675 kg  / 1.55e7 → fails above a ≈ 2.3e4
    //   beam plane:  (1 cell + sail) = 3375 kg   / 3.1e8  → fails above a ≈ 9.2e4
    //   all-solid 8-cell beam, worst plane: 4·2700 / 3.1e8 → fails above a ≈ 2.87e4
    // a = 2.6e4 sits in the window: the sail sheds, both beams' solid joints hold.
    let mut framed = VoxelCraft::new(1.0);
    for x in 0..3 {
        framed.voxels.push(Voxel {
            cell: IVec3::new(x, 0, 0),
            material: Material::ALUMINIUM,
        });
    }
    for x in 3..8 {
        framed.set_face_panel(IVec3::new(x, 0, 0), IVec3::Y, Some(Material::ALUMINIUM));
    }
    let mut all_solid = VoxelCraft::new(1.0);
    for x in 0..8 {
        all_solid.voxels.push(Voxel {
            cell: IVec3::new(x, 0, 0),
            material: Material::ALUMINIUM,
        });
    }

    let pull = DVec3::new(2.6e4, 0.0, 0.0);
    let frags = break_craft(&framed, pull, DVec3::ZERO).expect("the sail sheds");
    assert_eq!(frags.len(), 2);
    let sail = frags
        .iter()
        .find(|f| f.voxels.is_empty())
        .expect("one fragment is the plate sail");
    let frame = frags
        .iter()
        .find(|f| !f.voxels.is_empty())
        .expect("one fragment is the solid frame");
    assert_eq!(
        sail.face_panels.len(),
        5,
        "the whole sail sheds as one piece"
    );
    assert_eq!(frame.voxels.len(), 3, "the frame survives intact");
    assert!(frame.face_panels.is_empty());
    assert!(
        break_craft(&all_solid, pull, DVec3::ZERO).is_none(),
        "the equivalent all-solid beam holds the same pull"
    );
}

#[test]
fn fragments_inherit_their_plates() {
    // A two-cell beam with an end-cap plate on each cell: severing the middle
    // yields two fragments, each carrying its own plate — nothing dropped.
    let mut c = VoxelCraft::new(1.0);
    for cell in [IVec3::ZERO, IVec3::new(1, 0, 0)] {
        c.voxels.push(Voxel {
            cell,
            material: Material::ALUMINIUM,
        });
    }
    c.set_face_panel(IVec3::ZERO, IVec3::NEG_X, Some(Material::ALUMINIUM));
    c.set_face_panel(IVec3::new(1, 0, 0), IVec3::X, Some(Material::GLASS));
    let before = c.mass_properties().unwrap().mass;

    let mut severed = Severed::new();
    severed.insert(bond(IVec3::ZERO, IVec3::new(1, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert_eq!(frags.len(), 2);
    assert!(frags.iter().all(|f| f.face_panels.len() == 1));
    assert!(
        (total_mass(&frags) - before).abs() < 1e-9,
        "plates keep their mass"
    );
}

#[test]
fn plate_only_crafts_partition_by_edge_adjacency() {
    // Two coplanar plates sharing a lattice edge are one component; two
    // disjoint plates are two — a plate-only hull is breakable structure.
    let mut joined = VoxelCraft::new(1.0);
    joined.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    joined.set_face_panel(IVec3::new(1, 0, 0), IVec3::Y, Some(Material::ALUMINIUM));
    assert_eq!(connected_components(&joined, &Severed::new()).len(), 1);

    let mut apart = VoxelCraft::new(1.0);
    apart.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    apart.set_face_panel(IVec3::new(3, 0, 0), IVec3::Y, Some(Material::ALUMINIUM));
    assert_eq!(connected_components(&apart, &Severed::new()).len(), 2);
}

#[test]
fn fragments_inherit_their_cell_shapes() {
    // WI 831: severing a two-cell beam whose far cell is a wedge yields two
    // fragments, the wedge riding its cell — total mass conserved.
    use crate::voxel::Material;
    let mut c = bar(2, Material::ALUMINIUM);
    c.set_shape(crate::shape::ShapedCell {
        cell: IVec3::new(1, 0, 0),
        form: crate::shape::Form::Wedge,
        orientation: 0,
        fill: crate::shape::FillMode::Solid,
    });
    let before = c.mass_properties().unwrap().mass;
    let mut severed = Severed::new();
    severed.insert(bond(IVec3::ZERO, IVec3::new(1, 0, 0)));
    let frags = connected_components(&c, &severed);
    assert_eq!(frags.len(), 2);
    let shaped = frags
        .iter()
        .find(|f| !f.shapes.is_empty())
        .expect("one fragment keeps the wedge");
    assert_eq!(shaped.shapes.len(), 1);
    assert!((total_mass(&frags) - before).abs() < 1e-9, "mass conserved");
}

#[test]
fn a_lone_plate_never_breaks() {
    // The panel analogue of `single_voxel_never_breaks`: one node, no bonds,
    // nothing to cut.
    let mut c = VoxelCraft::new(1.0);
    c.set_face_panel(IVec3::ZERO, IVec3::Y, Some(Material::ALUMINIUM));
    assert!(break_craft(&c, DVec3::new(0.0, -1.0e9, 0.0), DVec3::ZERO).is_none());
}

// --- WI 835: bond strength from coverage overlap ---

use crate::shape::{FillMode, Form, ShapedCell};

fn wedge_at(craft: &mut VoxelCraft, cell: IVec3, orientation: u8) {
    craft.set_shape(ShapedCell {
        cell,
        form: Form::Wedge,
        orientation,
        fill: FillMode::Solid,
    });
}

#[test]
fn a_half_face_bond_carries_the_overlap_fraction_exactly() {
    // The minimal pair: an inboard wedge (its half x=1 face toward the
    // neighbour) bonded to a cube. The bond equals the mask overlap ÷ 256
    // × the full-face strength — exactly (derived-vs-derived: the strength
    // cannot drift from the vocabulary) — and lands in the raster's
    // diagonal-tie-broken half window [0.4, 0.6].
    use crate::shape::{face_masks, masks_overlap, MASK_FULL};
    let mut c = bar(2, Material::ALUMINIUM);
    wedge_at(&mut c, IVec3::ZERO, 0);
    let bonds = structural_bonds(&c);
    assert_eq!(bonds.len(), 1);
    let full = Material::ALUMINIUM.strength * 1.0; // cell² = 1
    let overlap = masks_overlap(&face_masks(Form::Wedge, 0)[1], &MASK_FULL);
    assert_eq!(bonds[0].strength, full * overlap as f64 / 256.0);
    let fraction = bonds[0].strength / full;
    assert!(
        (0.4..0.6).contains(&fraction),
        "half face bonds at ~half strength: {fraction}"
    );
}

#[test]
fn a_half_face_joint_breaks_where_the_full_face_holds() {
    // The workitem's headline AC, behaviorally: a 4-cell aluminium beam
    // (cubes 0,1 · wedge 2 · cube 3 — the wedge inboard so the outboard
    // load stays a full cube). At pull 48 000 m/s² the all-cube beam's
    // worst plane is k=1 (load 5400·a = 0.836·S → holds) while the shaped
    // beam's is k=1 over the *half* bond cube1–wedge2 (load 4050·a ≈
    // 1.2–1.3× the bond → breaks, severing exactly that bond).
    let solid = bar(4, Material::ALUMINIUM);
    let mut shaped = bar(4, Material::ALUMINIUM);
    wedge_at(&mut shaped, IVec3::new(2, 0, 0), 0);
    let pull = DVec3::new(48_000.0, 0.0, 0.0);
    assert!(
        failing_cut(&solid, pull, DVec3::ZERO).is_none(),
        "the full-face beam holds this pull"
    );
    let severed =
        failing_cut(&shaped, pull, DVec3::ZERO).expect("the half-face joint fails the same pull");
    let expected: Severed = [bond(IVec3::new(1, 0, 0), IVec3::new(2, 0, 0))]
        .into_iter()
        .collect();
    assert_eq!(severed, expected, "exactly the half bond severs");
    // Fragments carry their forms (workitem AC): the shed nose keeps the
    // wedge record, and total mass stays the WI 831 fractional fold.
    let before = shaped.mass_properties().unwrap().mass;
    let frags = connected_components(&shaped, &severed);
    assert_eq!(frags.len(), 2);
    let nose = frags
        .iter()
        .find(|f| !f.shapes.is_empty())
        .expect("the nose fragment keeps the wedge");
    assert_eq!(nose.shapes[0].cell, IVec3::new(2, 0, 0));
    assert!((total_mass(&frags) - before).abs() < 1e-9, "mass conserved");
}

#[test]
fn zero_overlap_neighbours_are_not_bonded() {
    // Mated complementary wedges (the WI 832/833 seal fixture) share a
    // boundary that seals air but overlaps nothing — no bond, so with
    // nothing severed the craft already partitions into two fragments,
    // each keeping its form (a form touching only edge-to-edge does not
    // secretly hold).
    use crate::shape::{constants, face_masks, mask_popcount, masks_seal};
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
    let mut c = bar(2, Material::ALUMINIUM);
    wedge_at(&mut c, IVec3::ZERO, 0);
    wedge_at(&mut c, IVec3::new(1, 0, 0), complement);
    assert!(structural_bonds(&c).is_empty(), "no bond to carry");
    let frags = connected_components(&c, &Severed::new());
    assert_eq!(frags.len(), 2, "already two components");
    assert!(frags.iter().all(|f| f.shapes.len() == 1), "forms ride");
    // And the sealed boundary is real: the same pair passes the seal
    // predicate — holds air, holds no load.
    let solid: HashSet<IVec3> = c.voxels.iter().map(|v| v.cell).collect();
    assert!(c.boundary_sealed(&solid, IVec3::ZERO, IVec3::X));
}

#[test]
fn identical_stacked_wedges_bond_at_their_shared_triangle() {
    // The fractional middle case: same-orientation wedges meet
    // triangle-on-triangle — the bond is the triangle's overlap, strictly
    // between zero and full.
    use crate::shape::{face_masks, masks_overlap};
    let mut c = bar(2, Material::ALUMINIUM);
    wedge_at(&mut c, IVec3::ZERO, 0);
    wedge_at(&mut c, IVec3::new(1, 0, 0), 0);
    let bonds = structural_bonds(&c);
    assert_eq!(bonds.len(), 1);
    let full = Material::ALUMINIUM.strength;
    let overlap = masks_overlap(
        &face_masks(Form::Wedge, 0)[1],
        &face_masks(Form::Wedge, 0)[0],
    );
    assert_eq!(bonds[0].strength, full * overlap as f64 / 256.0);
    let fraction = bonds[0].strength / full;
    assert!(
        fraction > 0.3 && fraction < 0.7,
        "strictly fractional: {fraction}"
    );
}

#[test]
fn a_shell_bonds_as_its_solid_form_and_its_fill_rides_a_fragment() {
    // WI 836 solid-for-topology: bonds read the coverage masks, which never
    // consult fill — the stacked-wedge pair bonds identically as solids or
    // shells (strengths included). What *does* change is the mass the bond
    // must carry (a shell masses only its skin), which flows through
    // `voxel_mass` — and a severed shell fragment keeps its fill with the
    // skin masses conserving.
    use crate::shape::{FillMode, ShapedCell};
    let mut solid = bar(2, Material::GLASS);
    wedge_at(&mut solid, IVec3::ZERO, 0);
    wedge_at(&mut solid, IVec3::new(1, 0, 0), 0);
    let mut shell = solid.clone();
    for s in shell.shapes.clone() {
        shell.set_shape(ShapedCell {
            fill: FillMode::Shell,
            ..s
        });
    }
    let sb = structural_bonds(&solid);
    let hb = structural_bonds(&shell);
    assert_eq!(sb.len(), hb.len(), "same bond graph");
    for (a, b) in sb.iter().zip(&hb) {
        assert_eq!(a.strength, b.strength, "bond strength ignores fill");
    }
    let before = shell.mass_properties().unwrap().mass;
    let severed: Severed = [bond(IVec3::ZERO, IVec3::new(1, 0, 0))]
        .into_iter()
        .collect();
    let frags = connected_components(&shell, &severed);
    assert_eq!(frags.len(), 2);
    for f in &frags {
        assert_eq!(f.shapes.len(), 1, "the record rides");
        assert_eq!(f.shapes[0].fill, FillMode::Shell, "fill rides");
    }
    assert!(
        (total_mass(&frags) - before).abs() < 1e-9,
        "skin masses conserve"
    );
}

/// A fragment pair's friction is capped at the pair's series value (WI 3070): two 1 m cubes pressed
/// 1 mm together, the top one slipping at 0.1 mm/s, keep the sign of their slip over one substep.
/// Uncapped, the regularised slope reverses it.
#[test]
fn a_fragment_pairs_friction_does_not_reverse_their_slip() {
    let slip = 1.0e-4;
    let mut frags = vec![
        cube_fragment(DVec3::ZERO, DVec3::ZERO),
        cube_fragment(
            DVec3::new(0.0, 1.0 - 1.0e-3, 0.0),
            DVec3::new(slip, 0.0, 0.0),
        ),
    ];
    let far_ground = flat_ground(-100.0);
    step_debris(&mut frags, &far_ground, &[], DVec3::ZERO, 0.004);
    let after = frags[1].1.velocity.x - frags[0].1.velocity.x;
    assert!(
        after > 0.0 && after < slip,
        "relative slip {after} m/s after one substep, from {slip}"
    );
}

/// The coupling audit (WI 3121): a debris fragment's ground contact and a pair's, at the rover's
/// substep, for a one-cell aluminium fragment scaled from 1 kg to 10 t.
#[test]
fn debris_contacts_pass_the_coupling_audit() {
    use crate::contact::face_inverse_mass;
    use crate::coupling::sweep::{scaled, Audit, SWEEP_KG};
    use crate::coupling::{body_coupling, pair_coupling};
    let dt = 1.0 / 1920.0;
    let at = |s: f64| {
        let mut c = VoxelCraft::new(s);
        c.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        c
    };
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        let v = scaled(&at, 1.0, kg);
        let m = v.mass_properties().expect("mass").mass;
        let inverse = face_inverse_mass(m, &v).expect("sizable");
        let own = debris_contact(m, &v, dt);
        audit.check(
            "fragment on the ground",
            m,
            body_coupling(&own, &inverse, m, 9.81, dt),
        );
        let pair = debris_pair(&own, &own);
        audit.check(
            "fragment pair",
            m,
            pair_coupling(&pair, &inverse, &inverse, m, 9.81, dt),
        );
    }
    audit.finish(2 * SWEEP_KG.len());
}

/// A lone 0.1 m aluminium fragment (2.7 kg), released 1 mm above the ground against a wall it touches,
/// keeps still at the rover's substep and is never thrown above its release (WI 3121).
#[test]
fn a_lone_light_fragment_rests_against_a_wall() {
    use crate::collision::BoxShape;
    use glam::DMat3;
    let dt: f64 = 1.0 / 1920.0;
    let mut cube = VoxelCraft::new(0.1);
    cube.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mp = cube.mass_properties().expect("mass");
    let body = ActiveBody::new(
        DVec3::new(0.0, 0.051, 0.0),
        DVec3::ZERO,
        mp.mass,
        mp.inertia,
    );
    let mut frags = vec![(cube, body)];
    // A wall whose face is the cube's +x face, x = 0.05.
    let half = DVec3::splat(0.25);
    let wall_body = ActiveBody::new(
        DVec3::new(0.3, 0.25, 0.0),
        DVec3::ZERO,
        1.0e12,
        DMat3::IDENTITY,
    );
    let wall_shape = CollisionShape::CuboidCompound(vec![BoxShape {
        center: DVec3::ZERO,
        half_extents: half,
    }]);
    let obstacles = [StaticCollider {
        body: &wall_body,
        shape: &wall_shape,
        bounds: Some(Bounds {
            aabb_min: -half,
            aabb_max: half,
            sphere_center: DVec3::ZERO,
            sphere_radius: half.length(),
        }),
    }];
    let ground = flat_ground(0.0);
    let gravity = DVec3::new(0.0, -9.81, 0.0);
    let (mut start, mut speed, mut spin, mut top) = (None, 0.0_f64, DVec3::ZERO, f64::NEG_INFINITY);
    for k in 0..(10.0 / dt).round() as usize {
        step_debris(&mut frags, &ground, &obstacles, gravity, dt);
        let b = &frags[0].1;
        top = top.max(b.position.y);
        if (k + 1) as f64 * dt >= 4.0 {
            start.get_or_insert(b.position);
            speed = speed.max(DVec3::new(b.velocity.x, 0.0, b.velocity.z).length());
            spin = spin.max(b.angular_velocity().abs());
        }
    }
    let b = &frags[0].1;
    let d = b.position - start.expect("stepped past 4 s");
    let drift = DVec3::new(d.x, 0.0, d.z).length();
    assert!(b.position.is_finite());
    assert!(top <= 0.052, "the fragment rose to {top} m");
    assert!(speed <= 1e-3, "horizontal speed {speed} m/s at rest");
    assert!(
        spin.max_element() <= 5e-3,
        "angular velocity {spin} rad/s at rest"
    );
    assert!(drift <= 1e-3, "crept {drift} m");
}

/// A craft with vehicle parts breaks at their joints, not through its voxels (WI 3630).
#[test]
fn a_craft_with_vehicle_parts_has_no_failing_cut() {
    let mut beam = bar(6, Material::ALUMINIUM);
    let heavy = DVec3::new(0.0, 200_000.0, 0.0);
    assert!(failing_cut(&beam, heavy, DVec3::ZERO).is_some());
    beam.vehicle_parts = crate::vehicle::tests::truck().vehicle_parts;
    beam.vehicle_parts.truncate(1);
    assert!(failing_cut(&beam, heavy, DVec3::ZERO).is_none());
}
