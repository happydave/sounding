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

fn manifold_points(dists: &[(bool, f64)]) -> Vec<TrackedContact<()>> {
    dists
        .iter()
        .enumerate()
        .map(|(i, &(witness, dist))| {
            let id = if witness {
                PackedFeatureId::UNKNOWN
            } else {
                PackedFeatureId::vertex(i as u32 + 1)
            };
            TrackedContact::new(Vector::ZERO, Vector::ZERO, id, id, dist)
        })
        .collect()
}

fn dists(points: &[TrackedContact<()>]) -> Vec<f64> {
    points.iter().map(|p| p.dist).collect()
}

/// An exact touch's clipped points take the witness's depth (WI 3277): the
/// `CB Wedge-o11-s1|cube0.1 edge` touch from WI 3167's battery.
#[test]
fn an_exact_touch_reports_its_clipped_points_at_the_witness_depth() {
    let mut points = manifold_points(&[(true, -2.2e-16), (false, -1.071), (false, -1.141)]);
    clamp_exact_touch(&mut points, 0.953);
    assert_eq!(dists(&points), vec![-2.2e-16; 3]);
}

/// A witness separated by rounding lifts the clipped points above zero, so `pfm_pair` drops them
/// (WI 3277): the cube and wedge touching edge-on, as parry 0.31.1 reports them.
#[test]
fn an_exact_touch_with_a_separated_witness_lifts_its_points_clear() {
    let mut points = manifold_points(&[
        (false, -0.596148654962378),
        (false, -1.0176894114815154),
        (true, 4.655814516159652e-17),
    ]);
    clamp_exact_touch(&mut points, 1.732);
    assert_eq!(dists(&points), vec![4.655814516159652e-17; 3]);
}

/// A real penetration whose witness sits shallower than its clipped points keeps
/// them (WI 3277).
#[test]
fn a_penetration_with_a_shallow_witness_keeps_its_depths() {
    let mut points = manifold_points(&[(true, -0.03006), (false, -0.10183)]);
    clamp_exact_touch(&mut points, 1.0);
    assert_eq!(dists(&points), vec![-0.03006, -0.10183]);
}

/// A point within the tolerance of a touching witness is left as parry reports
/// it (WI 3277).
#[test]
fn a_touch_with_no_point_past_the_tolerance_is_unchanged() {
    let mut points = manifold_points(&[(true, -1e-16), (false, -1e-16), (false, -5e-10)]);
    clamp_exact_touch(&mut points, 1.0);
    assert_eq!(dists(&points), vec![-1e-16, -1e-16, -5e-10]);
}

/// A manifold without a GJK/EPA witness is left as it is (WI 3277).
#[test]
fn a_manifold_without_a_witness_is_unchanged() {
    let mut points = manifold_points(&[(false, -1e-17), (false, -1.141)]);
    clamp_exact_touch(&mut points, 0.953);
    assert_eq!(dists(&points), vec![-1e-17, -1.141]);
}

fn part_vertices(shape: &CollisionShape) -> Vec<DVec3> {
    let (boxes, convexes) = compound_parts(shape).expect("compound");
    let mut verts: Vec<DVec3> = convexes.iter().flat_map(|c| c.points.clone()).collect();
    for b in boxes {
        for i in 0..8 {
            let s = DVec3::new(
                if i & 1 == 0 { -1.0 } else { 1.0 },
                if i & 2 == 0 { -1.0 } else { 1.0 },
                if i & 4 == 0 { -1.0 } else { 1.0 },
            );
            verts.push(b.center + b.half_extents * s);
        }
    }
    verts
}

fn rotated_bounds(verts: &[DVec3], q: DQuat) -> (DVec3, DVec3) {
    verts.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &v| (lo.min(q * v), hi.max(q * v)),
    )
}

fn box_compound(half_extents: DVec3) -> CollisionShape {
    CollisionShape::CuboidCompound(vec![BoxShape {
        center: DVec3::ZERO,
        half_extents,
    }])
}

fn convex_compound(points: Vec<DVec3>) -> CollisionShape {
    CollisionShape::Compound {
        boxes: vec![],
        convexes: vec![ConvexShape { points }],
    }
}

/// WI 3167's mixed compound: two unit boxes and a wedge on the first.
fn mixed_compound() -> CollisionShape {
    use crate::shape::{hull_vertices, Form};
    CollisionShape::Compound {
        boxes: vec![
            BoxShape {
                center: DVec3::splat(0.5),
                half_extents: DVec3::splat(0.5),
            },
            BoxShape {
                center: DVec3::new(1.5, 0.5, 0.5),
                half_extents: DVec3::splat(0.5),
            },
        ],
        convexes: vec![ConvexShape {
            points: hull_vertices(Form::Wedge, 0)
                .into_iter()
                .map(|p| p + DVec3::Y)
                .collect(),
        }],
    }
}

/// The deepest contact `b`, posed on top of `a` at `q`, reports with its lowest point `sink` below
/// `a`'s top, `a` at the origin; `offset` slides `b` along X by that fraction of the narrower width.
fn deepest_on_top(a: &CollisionShape, b: &CollisionShape, q: DQuat, sink: f64, offset: f64) -> f64 {
    let (alo, ahi) = rotated_bounds(&part_vertices(a), DQuat::IDENTITY);
    let (blo, bhi) = rotated_bounds(&part_vertices(b), q);
    let (ac, bc) = (0.5 * (alo + ahi), 0.5 * (blo + bhi));
    let lateral = offset * (ahi.x - alo.x).min(bhi.x - blo.x);
    let pos = DVec3::new(ac.x - bc.x + lateral, ahi.y - sink - blo.y, ac.z - bc.z);
    contacts(
        a,
        (DVec3::ZERO, DQuat::IDENTITY),
        None,
        b,
        (pos, q),
        None,
        0.0,
    )
    .iter()
    .map(|c| c.depth)
    .fold(0.0, f64::max)
}

/// A convex pair touching exactly, or within 1e-15 of its height, reports no depth past the
/// guard's tolerance (WI 3277): every non-cube form at each distinct orientation, at scales 1 and
/// 0.1, on and under a 1 m cube, a 0.1 m cube and a panel, and WI 3167's mixed compound on and
/// under a 1 m cube, posed face, edge, vertex and tilted, centred and offset. Without the guard,
/// parry 0.31.1 reports extents as depth here (`MX mixed|cube1 edge touch` at 1.259 m in WI 3167's
/// battery).
#[test]
fn convex_pairs_touching_exactly_report_no_deep_contact() {
    use crate::shape::{constants, hull_vertices, Form, FORMS};
    let corner = DQuat::from_axis_angle(DVec3::X, (1.0f64 / 2f64.sqrt()).atan())
        * DQuat::from_axis_angle(DVec3::Z, std::f64::consts::FRAC_PI_4);
    let rotations = [
        ("face", DQuat::IDENTITY),
        (
            "edge",
            DQuat::from_axis_angle(DVec3::Z, std::f64::consts::FRAC_PI_4),
        ),
        ("vertex", corner),
        (
            "tilt",
            DQuat::from_axis_angle(DVec3::new(1.0, 0.0, 1.0).normalize(), 0.2),
        ),
    ];
    let boxes = [
        ("cube1", box_compound(DVec3::splat(0.5))),
        ("cube0.1", box_compound(DVec3::splat(0.05))),
        (
            "panel",
            box_compound(DVec3::new(0.5, 0.5, 0.5 * crate::voxel::PANEL_FILL)),
        ),
    ];
    let mut pairs: Vec<(String, &CollisionShape, CollisionShape)> = Vec::new();
    for form in FORMS.into_iter().filter(|&f| f != Form::Cube) {
        for &o in &constants(form).distinct_orientations {
            for s in [1.0, 0.1] {
                let convex =
                    convex_compound(hull_vertices(form, o).into_iter().map(|p| p * s).collect());
                for (name, b) in &boxes {
                    pairs.push((format!("{name}|{form:?}-o{o}-s{s}"), b, convex.clone()));
                }
            }
        }
    }
    pairs.push(("cube1|mixed".into(), &boxes[0].1, mixed_compound()));
    let mut checked = 0;
    for (name, a, b) in &pairs {
        for (x, y, order) in [(*a, b, "box below"), (b, *a, "box on top")] {
            let size = [x, y]
                .iter()
                .map(|s| {
                    let (lo, hi) = rotated_bounds(&part_vertices(s), DQuat::IDENTITY);
                    0.5 * (hi - lo).length()
                })
                .sum::<f64>();
            for (rname, q) in rotations {
                let (blo, bhi) = rotated_bounds(&part_vertices(y), q);
                let (alo, ahi) = rotated_bounds(&part_vertices(x), DQuat::IDENTITY);
                let h = (ahi.y - alo.y).min(bhi.y - blo.y);
                for sink in [0.0, 1e-15 * h, -1e-15 * h] {
                    for offset in [0.0, 0.3] {
                        let depth = deepest_on_top(x, y, q, sink, offset);
                        assert!(
                            depth <= 1e-9 * size,
                            "{name} {order} {rname} sink {sink:e} offset {offset}: depth {depth}"
                        );
                        checked += 1;
                    }
                }
            }
        }
    }
    assert!(checked > 1000, "poses checked: {checked}");
}

/// A real penetration whose GJK/EPA witness sits shallower than its deepest point keeps that
/// point's depth (WI 3277): the pose `BC cube0.1|Wedge-o2-s1 rand4` of WI 3167's battery, whose
/// separating-axis depth is 0.14367 and witness depth 0.12756.
#[test]
fn a_penetration_with_a_shallow_witness_reports_its_full_depth() {
    use crate::shape::{hull_vertices, Form};
    let cube = box_compound(DVec3::splat(0.05));
    let wedge = convex_compound(hull_vertices(Form::Wedge, 2));
    let qa = DQuat::from_array([
        -0.7780651618101001,
        0.20584006913381309,
        -0.44337350122961927,
        -0.39454329081077844,
    ]);
    let qb = DQuat::from_array([
        0.0051357332948206704,
        -0.6361085779808048,
        0.7707767440063646,
        -0.03525212279721529,
    ]);
    let pb = DVec3::new(0.1122741129566095, 0.2142562077448525, 0.723922041261782);
    let deepest = contacts(&cube, (DVec3::ZERO, qa), None, &wedge, (pb, qb), None, 0.0)
        .iter()
        .map(|c| c.depth)
        .fold(0.0, f64::max);
    assert!((deepest - 0.14367).abs() < 1e-4, "deepest {deepest}");
}
