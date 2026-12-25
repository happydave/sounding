use super::*;
use bevy::ecs::system::RunSystemOnce;
use bevy::gltf::{GltfMaterial, GltfPrimitive};
use sounding_sim::library;
use sounding_sim::rover::assemble_rover;
use std::path::Path;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

pub fn content() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content")
}

pub fn shipped_catalogue() -> VehicleCatalogue {
    VehicleCatalogue::load(&content(), SHIPPED_CATALOGUE_ID).unwrap_or_else(|e| panic!("{e}"))
}

pub fn shipped_truck() -> VoxelCraft {
    library::load_craft(&content().join("blueprints/truck.json")).unwrap()
}

/// The ids of the truck's parts with this name, in order: left before right, front before rear.
fn ids(craft: &VoxelCraft, name: &str) -> Vec<u32> {
    let named = craft.vehicle_parts.iter().filter(|p| p.name == name);
    named.map(|p| p.id).collect()
}

fn part_mut(craft: &mut VoxelCraft, id: u32) -> &mut VehiclePart {
    craft.vehicle_parts.iter_mut().find(|p| p.id == id).unwrap()
}

/// Every piece of a craft with where it is.
fn drawn(craft: &VoxelCraft, gear: &RunningGear) -> Vec<(Piece, Transform)> {
    let placer = Placer::new(craft, gear);
    pieces(craft, &shipped_catalogue())
        .into_iter()
        .map(|p| (p.clone(), placer.place(&p).unwrap()))
        .collect()
}

/// Where the pieces of one part are.
fn of_part(drawn: &[(Piece, Transform)], id: u32) -> Vec<Transform> {
    let its = drawn.iter().filter(|(p, _)| p.part == id);
    its.map(|(_, tf)| *tf).collect()
}

/// A state of the wheels, from each wheel's part and what is changed about it from as built.
fn gear(craft: &VoxelCraft, change: impl Fn(usize, &mut WheelState)) -> RunningGear {
    let wheels = ids(craft, "wheel").into_iter().enumerate();
    let state = |(i, part): (usize, u32)| {
        let mut w = WheelState {
            part,
            hub: craft.vehicle_part(part).unwrap().place,
            size: 1.0,
            ..default()
        };
        change(i, &mut w);
        w
    };
    RunningGear {
        wheels: wheels.map(state).collect(),
    }
}

#[track_caller]
fn assert_near(got: Vec3, want: DVec3, what: &str) {
    let apart = got.as_dvec3().distance(want);
    assert!(apart < 1e-3, "{what}: {got}, not {want}");
}

/// Two placings that put every point near the model in the same place.
#[track_caller]
fn assert_same(got: Transform, want: Transform, what: &str) {
    let (g, w) = (got.to_matrix(), want.to_matrix());
    assert!(g.abs_diff_eq(w, 1e-4), "{what}: {got:?}, not {want:?}");
}

// ---- the shipped parts and their files ----------------------------------------------------------

/// A mesh's bounds, from its file.
type Bounds = (Vec3, Vec3);

/// The bounds of each mesh in a model file, which must have no turned, moved or scaled node.
fn mesh_bounds(file: &str) -> Vec<Bounds> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("assets")
        .join(file);
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let length = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
    let json: serde_json::Value = serde_json::from_slice(&bytes[20..20 + length]).unwrap();
    for node in json["nodes"].as_array().unwrap() {
        for moved in ["translation", "rotation", "scale", "matrix"] {
            assert!(node[moved].is_null(), "{file}: a node has a {moved}");
        }
    }
    let corner =
        |a: &serde_json::Value| Vec3::from_array([0, 1, 2].map(|i| a[i].as_f64().unwrap() as f32));
    let of_mesh = |mesh: &serde_json::Value| {
        let mut bounds = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for p in mesh["primitives"].as_array().unwrap() {
            let at = p["attributes"]["POSITION"].as_u64().unwrap() as usize;
            let a = &json["accessors"][at];
            bounds.0 = bounds.0.min(corner(&a["min"]));
            bounds.1 = bounds.1.max(corner(&a["max"]));
        }
        bounds
    };
    json["meshes"]
        .as_array()
        .unwrap()
        .iter()
        .map(of_mesh)
        .collect()
}

/// The bounds of a drawn model in the craft's frame.
fn drawn_bounds(m: &Model, tf: Transform) -> Bounds {
    let meshes = mesh_bounds(&m.file);
    let of = match m.mesh {
        Some(i) => &meshes[i..=i],
        None => &meshes,
    };
    let mut bounds = (Vec3::INFINITY, Vec3::NEG_INFINITY);
    for (low, high) in of {
        for i in 0..8 {
            let corner = Vec3::from_array([0, 1, 2].map(|a| [low[a], high[a]][(i >> a) & 1]));
            let p = tf.transform_point(corner);
            bounds = (bounds.0.min(p), bounds.1.max(p));
        }
    }
    bounds
}

#[test]
fn every_model_is_a_shipped_file_with_its_mesh() {
    let catalogue = shipped_catalogue();
    let models = catalogue.entries().iter().flat_map(|e| &e.models);
    let mut seen = 0;
    for m in models {
        let meshes = mesh_bounds(&m.file).len();
        assert!(m.mesh.is_none_or(|i| i < meshes), "{}: {meshes}", m.file);
        seen += 1;
    }
    assert_eq!(seen, 24);
}

#[test]
fn each_parts_boxes_fit_its_models() {
    let craft = shipped_truck();
    let drawn = drawn(&craft, &RunningGear::default());
    for p in &craft.vehicle_parts {
        let mut models = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for (piece, tf) in drawn.iter().filter(|(q, _)| q.part == p.id) {
            let Shape::Model(m) = &piece.shape else {
                panic!("{}: drawn as a box", p.name)
            };
            let b = drawn_bounds(m, *tf);
            models = (models.0.min(b.0), models.1.max(b.1));
        }
        let low = |b: &BoxShape| (b.center - b.half_extents).as_vec3();
        let high = |b: &BoxShape| (b.center + b.half_extents).as_vec3();
        let boxes = (
            p.boxes.iter().map(low).reduce(Vec3::min).unwrap(),
            p.boxes.iter().map(high).reduce(Vec3::max).unwrap(),
        );
        for short in [boxes.0 - models.0, models.1 - boxes.1] {
            assert!(
                short.min_element() > -1e-3 && short.max_element() < 0.05,
                "{} ({}): boxes {boxes:?}, models {models:?}",
                p.name,
                p.id
            );
        }
    }
}

// ---- as built -----------------------------------------------------------------------------------

/// Where WI 3623's scene drew the parts that do not move, from its layout file: the part, its place, its
/// turn about X in degrees, and its scale. One with a mirror image has it at the same place across the
/// middle.
const OLD_PLACES: [(&str, [f64; 3], f64, f32, bool); 16] = [
    ("frame", [0.0, 0.0, 0.0], 0.0, 1.0, false),
    ("powertrain", [0.0, 0.62, 0.15], 0.0, 1.0, false),
    ("side_tank", [0.39, 0.56, 0.12], 0.0, 1.0, false),
    ("exhaust", [-0.56, 0.50, 0.55], 0.0, 1.0, false),
    ("bumper_front", [0.0, 0.80, 1.98], 0.0, 1.0, false),
    ("bumper_rear", [0.0, 0.78, -2.70], 0.0, 1.0, false),
    ("cab_interior", [0.0, 0.0, 0.0], 0.0, 1.0, false),
    ("seat", [0.40, 0.89, -0.10], 90.0, 1.4, true),
    ("steering_wheel", [0.38, 1.30, 0.50], -61.0, 1.0, false),
    ("cab", [0.0, 0.0, 0.0], 0.0, 1.0, false),
    ("front", [0.0, 0.0, 0.0], 0.0, 1.0, false),
    ("bed", [0.0, 0.0, 0.0], 0.0, 1.0, false),
    ("step", [0.72, 0.50, 0.25], 0.0, 1.0, true),
    ("mirror", [0.88, 1.42, 0.80], 0.0, 1.0, true),
    ("mudguard", [0.80, 0.45, -1.6], 0.0, 1.0, true),
    ("mudflap", [0.80, 0.60, -2.105], 0.0, 1.0, true),
];

#[test]
fn each_fixed_part_is_where_the_old_scene_drew_it() {
    let craft = shipped_truck();
    let drawn = drawn(&craft, &RunningGear::default());
    let mut seen = 0;
    for (name, [x, y, z], turn, scale, both) in OLD_PLACES {
        let sides: &[f64] = if both { &[1.0, -1.0] } else { &[1.0] };
        let parts = ids(&craft, name);
        assert_eq!(parts.len(), sides.len(), "{name}");
        for (id, &side) in parts.into_iter().zip(sides) {
            let want = Transform {
                translation: v(x * side, y, z).as_vec3(),
                rotation: Quat::from_rotation_x(turn.to_radians() as f32),
                scale: Vec3::new(side as f32, 1.0, 1.0) * scale,
            };
            assert_same(of_part(&drawn, id)[0], want, name);
            seen += 1;
        }
    }
    assert_eq!(seen, 21);
}

/// The ends, axes and scales of what the old scene posed from the wheels, at its layout's own figures.
#[test]
fn the_running_gear_is_where_the_old_scene_built_it() {
    let craft = shipped_truck();
    let drawn = drawn(&craft, &RunningGear::default());
    let half =
        |turned: bool| Quat::from_rotation_y(if turned { std::f32::consts::PI } else { 0.0 });
    let axles = [1.418, -1.6];
    // The gear's lean on each axle runs the other way at the back.
    let ways = [1.0, -1.0];
    for (end, name) in ["front_axle", "rear_axle"].into_iter().enumerate() {
        let want = Transform::from_translation(v(0.0, 0.45, axles[end]).as_vec3())
            .with_rotation(half(end == 0));
        assert_same(of_part(&drawn, ids(&craft, name)[0])[0], want, name);
    }
    for corner in 0..4 {
        let (side, end) = ([1.0, -1.0][corner % 2], corner / 2);
        let (z, way) = (axles[end], ways[end]);
        let at = |name: &str| of_part(&drawn, ids(&craft, name)[corner]);

        let wheel = Transform::from_translation(v(0.8 * side, 0.45, z).as_vec3())
            .with_rotation(half(side < 0.0));
        assert_same(at("wheel")[0], wheel, "wheel");

        let spring = Transform::from_translation(v(0.415 * side, 0.66, z).as_vec3());
        assert_same(at("leaf_spring")[0], spring, "leaf spring");

        let low = v(0.52 * side, 0.43, z - 0.12 * way);
        let high = v(0.52 * side, 0.86, z - 0.2 * way);
        let [body, rod] = at("shock")[..] else {
            panic!("a shock absorber has two halves")
        };
        assert_near(body.translation, low, "shock absorber's body");
        assert_near(rod.translation, high, "shock absorber's rod");
        for half in [body, rod] {
            assert_near(half.rotation * Vec3::Y, (high - low).normalize(), "lean");
            assert_eq!(half.scale, Vec3::ONE);
        }
    }
    for (end, name) in ["front_shaft", "rear_shaft"].into_iter().enumerate() {
        let shaft = of_part(&drawn, ids(&craft, name)[0])[0];
        let gearbox = v(0.0, 0.62, [0.35, -0.05][end]);
        let pinion = v(0.0, 0.47, axles[end] - 0.26 * ways[end]);
        assert_near(shaft.translation, gearbox, name);
        assert_near(shaft.transform_point(Vec3::Z), pinion, name);
        assert_eq!((shaft.scale.x, shaft.scale.y), (1.0, 1.0));
    }
}

/// A cab with a model that has a place, a turn and a scale, on a craft with parts at odd angles.
#[test]
fn a_piece_as_built_is_where_its_part_and_its_own_place_put_it() {
    let mut entries = shipped_catalogue().entries().to_vec();
    let turn = |x, y, z| sounding_sim::vehicle::catalogue::Turn { x, y, z };
    for e in &mut entries {
        for m in &mut e.models {
            if !matches!(m.moves, Motion::Between { .. }) {
                m.place = v(0.1, 0.2, 0.3);
                m.turn = turn(20.0, 30.0, 40.0);
                m.scale = 1.5;
            }
        }
    }
    let catalogue = VehicleCatalogue::checked(entries).unwrap();
    let mut craft = shipped_truck();
    for (i, p) in craft.vehicle_parts.iter_mut().enumerate() {
        p.turn = turn(5.0 * i as f64, -40.0, 15.0).rotation();
        p.mirrored = i % 2 == 0;
    }
    let as_built = RunningGear::default();
    let placer = Placer::new(&craft, &as_built);
    let mut models = 0;
    for piece in pieces(&craft, &catalogue) {
        let Shape::Model(m) = &piece.shape else {
            panic!("drawn as a box")
        };
        if matches!(m.moves, Motion::Between { .. }) {
            continue;
        }
        let p = craft.vehicle_part(piece.part).unwrap();
        let side = if p.mirrored { -1.0 } else { 1.0 };
        let part = Mat4::from_rotation_translation(p.turn.as_quat(), p.place.as_vec3())
            * Mat4::from_scale(Vec3::new(side, 1.0, 1.0));
        let own = Mat4::from_scale_rotation_translation(
            Vec3::splat(m.scale as f32),
            m.turn.rotation().as_quat(),
            m.place.as_vec3(),
        );
        let got = placer.place(&piece).unwrap().to_matrix();
        assert!(got.abs_diff_eq(part * own, 1e-4), "{}: {got}", p.name);
        models += 1;
    }
    assert_eq!(models, 27);

    let mut boxes = 0;
    for piece in pieces(&craft, &VehicleCatalogue::default()) {
        let Shape::Box(b) = &piece.shape else {
            panic!("drawn as a model")
        };
        let want = Transform::from_translation(b.center.as_vec3())
            .with_scale(2.0 * b.half_extents.as_vec3());
        assert_same(placer.place(&piece).unwrap(), want, "box");
        boxes += 1;
    }
    let all: usize = craft.vehicle_parts.iter().map(|p| p.boxes.len()).sum();
    assert_eq!(boxes, all);
}

// ---- moving -------------------------------------------------------------------------------------

/// The parts on the front axle, itself included.
fn on_front_axle(craft: &VoxelCraft) -> Vec<u32> {
    craft.vehicle_subtree(ids(craft, "front_axle")[0])
}

#[test]
fn an_axle_and_what_is_on_it_follow_its_hubs() {
    let craft = shipped_truck();
    let shift = v(0.01, 0.05, 0.012);
    let gear = gear(&craft, |i, w| {
        if i == 0 {
            w.hub += shift;
        }
    });
    let built = drawn(&craft, &RunningGear::default());
    let now = drawn(&craft, &gear);

    let front = on_front_axle(&craft);
    assert_eq!(front.len(), 8);
    for ((piece, was), (_, is)) in built.iter().zip(&now) {
        if !front.contains(&piece.part) {
            assert_eq!(was, is, "part {} moved", piece.part);
        }
    }

    // How the axle's own model moved: as a solid piece, its hub line onto the new one.
    let axle = ids(&craft, "front_axle")[0];
    let (was, is) = (of_part(&built, axle)[0], of_part(&now, axle)[0]);
    let moved = is.to_matrix() * was.to_matrix().inverse();
    let line = (v(1.6, 0.0, 0.0) + shift).normalize();
    assert_near(is.translation, v(0.0, 0.45, 1.418) + shift / 2.0, "middle");
    assert_near(moved.transform_vector3(Vec3::X), line, "hub line");
    assert!(moved.transform_vector3(Vec3::Y).z.abs() < 1e-5);
    assert!((moved.determinant() - 1.0).abs() < 1e-5);
    let tilt = moved.transform_vector3(Vec3::X).y.asin().to_degrees();
    assert!((tilt - 1.7787).abs() < 1e-3, "tilted by {tilt} degrees");
    let carried = |x, y, z| moved.transform_point3(Vec3::new(x, y, z)).as_dvec3();

    for corner in 0..2 {
        let side = [1.0, -1.0][corner];
        let part = |name| of_part(&now, ids(&craft, name)[corner]);
        let wheel = part("wheel")[0];
        let hub = v(0.8 * side, 0.45, 1.418) + shift * (1.0 - corner as f64);
        assert_near(wheel.translation, hub, "hub");
        assert_near(wheel.rotation * Vec3::X * side as f32, line, "wheel's axis");

        let seat = carried(0.415 * side as f32, 0.535, 1.418);
        let spring = part("leaf_spring")[0];
        assert_near(spring.translation, v(0.415 * side, 0.66, 1.418), "spring");
        let height = (0.66 - seat.y) / 0.125;
        assert!((spring.scale.y as f64 - height).abs() < 1e-4, "{spring:?}");
        assert_eq!(spring.rotation, Quat::IDENTITY);

        let low = carried(0.52 * side as f32, 0.43, 1.298);
        let high = v(0.52 * side, 0.86, 1.218);
        let halves = part("shock");
        assert_near(halves[0].translation, low, "shock absorber's body");
        assert_near(halves[1].translation, high, "shock absorber's rod");
        for half in halves {
            assert_near(half.rotation * Vec3::Y, (high - low).normalize(), "lean");
        }
    }
    let shaft = of_part(&now, ids(&craft, "front_shaft")[0])[0];
    assert_near(shaft.translation, v(0.0, 0.62, 0.35), "gearbox");
    let pinion = carried(0.0, 0.47, 1.158);
    assert_near(shaft.transform_point(Vec3::Z), pinion, "pinion");
}

/// The front axle's middle and how far it is tilted, in degrees.
fn front_axle(craft: &VoxelCraft, gear: &RunningGear) -> (Vec3, f32) {
    let axle = of_part(&drawn(craft, gear), ids(craft, "front_axle")[0])[0];
    // The front axle's model is turned half way round.
    let left = axle.rotation * Vec3::NEG_X;
    (axle.translation, left.y.asin().to_degrees())
}

#[test]
fn an_axle_with_a_wheel_missing_keeps_that_end_where_the_wheel_left_it() {
    // One front hub 5 cm up, and some wheels lost.
    let raised = |craft: &VoxelCraft, up: usize, lost: &'static [usize]| {
        gear(craft, |i, w| {
            w.lost = lost.contains(&i);
            if i == up {
                w.hub.y += 0.05;
            }
        })
    };
    // 5 cm over a track of 1.6 m, up to the left.
    let tilt = 1.7899;
    let check = |what: &str, (middle, tilted): (Vec3, f32), at: DVec3, by: f32| {
        assert_near(middle, at, what);
        assert!((tilted - by).abs() < 1e-3, "{what}: tilted {tilted}");
    };

    let craft = shipped_truck();
    let at = v(0.0, 0.475, 1.418);
    let gear = raised(&craft, 0, &[1]);
    check("right lost", front_axle(&craft, &gear), at, tilt);
    let gear = raised(&craft, 1, &[0]);
    check("left lost", front_axle(&craft, &gear), at, -tilt);
    let gear = raised(&craft, 1, &[1]);
    check("raised one lost", front_axle(&craft, &gear), at, -tilt);

    // Away from the craft's middle, where a hub mirrored across that would be 60 cm out.
    for (gone, what, by) in [
        (1, "right never fitted", tilt),
        (0, "left never fitted", -tilt),
    ] {
        let mut one = craft.clone();
        let wheel = ids(&craft, "wheel")[gone];
        one.vehicle_parts.retain(|p| p.id != wheel);
        for p in &mut one.vehicle_parts {
            p.place.x += 0.3;
        }
        let gear = raised(&one, 0, &[]);
        let at = v(0.3, 0.475, 1.418);
        check(what, front_axle(&one, &gear), at, by);
    }

    let gear = raised(&craft, 0, &[0, 1]);
    check("both lost", front_axle(&craft, &gear), at, tilt);
}

#[test]
fn a_steered_wheel_heads_left_and_a_rolled_ones_top_goes_forward() {
    let craft = shipped_truck();
    let built = drawn(&craft, &RunningGear::default());
    let gear = gear(&craft, |_, w| {
        w.steer = 0.3;
        w.roll = 0.2;
    });
    let now = drawn(&craft, &gear);
    for id in ids(&craft, "wheel") {
        let turned = of_part(&now, id)[0].rotation * of_part(&built, id)[0].rotation.inverse();
        // Its axis is level, and steered by 0.3 rad.
        let heading = (turned * Vec3::X).cross(Vec3::Y);
        assert_near(heading, v(0.3f64.sin(), 0.0, 0.3f64.cos()), "heading");
        let top = turned * Vec3::Y;
        assert!((top.dot(heading) - 0.2f32.sin()).abs() < 1e-5, "{top}");
        assert!((top.y - 0.2f32.cos()).abs() < 1e-5, "{top}");
    }
}

#[test]
fn a_wheel_is_drawn_at_its_size_and_a_lost_one_not_at_all() {
    let craft = shipped_truck();
    let gear = gear(&craft, |i, w| {
        w.size = 0.55;
        w.lost = i == 3;
    });
    // Off the hub, so that how far off is sized too.
    let mut craft = craft;
    let mut entries = shipped_catalogue().entries().to_vec();
    let wheel = entries.iter_mut().find(|e| e.name == "wheel").unwrap();
    wheel.models[0].place = v(0.0, 0.1, 0.0);
    for id in ids(&craft, "wheel") {
        part_mut(&mut craft, id).boxes[0].center.y += 0.1;
    }
    let off_hub = VehicleCatalogue::checked(entries).unwrap();
    // As models, and as boxes.
    for catalogue in [off_hub, VehicleCatalogue::default()] {
        let placer = Placer::new(&craft, &gear);
        for (i, id) in ids(&craft, "wheel").into_iter().enumerate() {
            let its = pieces(&craft, &catalogue);
            let piece = its.iter().find(|p| p.part == id).unwrap();
            let full = match &piece.shape {
                Shape::Model(_) => Vec3::ONE,
                Shape::Box(b) => 2.0 * b.half_extents.as_vec3(),
            };
            let size = if i == 3 { 0.0 } else { 0.55 };
            let tf = placer.place(piece).unwrap();
            let scale = tf.scale;
            assert!(scale.abs_diff_eq(full * size, 1e-6), "wheel {i}: {scale}");
            let hub = craft.vehicle_part(id).unwrap().place;
            let off = v(0.0, 0.1 * f64::from(size), 0.0);
            assert_near(tf.translation, hub + off, "its middle");
        }
    }
}

#[test]
fn a_parts_boxes_move_with_what_its_job_says() {
    let mut craft = shipped_truck();
    // A wheel's box off its hub, so that steering it moves the box.
    let wheel = ids(&craft, "wheel")[0];
    part_mut(&mut craft, wheel).boxes[0].center.z += 0.1;
    let gear = gear(&craft, |i, w| {
        if i == 0 {
            w.hub.y += 0.05;
            w.steer = std::f64::consts::FRAC_PI_2;
            w.roll = 1.0;
        }
    });
    let built = RunningGear::default();
    let (was, is) = (Placer::new(&craft, &built), Placer::new(&craft, &gear));
    let front = on_front_axle(&craft);
    let axle = ids(&craft, "front_axle")[0];
    let of_axle = |p: &Placer| {
        let its = pieces(&craft, &VehicleCatalogue::default());
        let first = its.iter().find(|q| q.part == axle).unwrap();
        p.place(first).unwrap()
    };
    let turn = of_axle(&is).rotation;
    for piece in pieces(&craft, &VehicleCatalogue::default()) {
        let (was, is) = (was.place(&piece).unwrap(), is.place(&piece).unwrap());
        assert_eq!(was.scale, is.scale);
        if piece.part == wheel {
            // Ahead of the hub has become left of it, and it has not rolled.
            let hub = v(0.8, 0.5, 1.418);
            let left = (turn * Vec3::X).as_dvec3() * 0.1;
            assert_near(is.translation, hub + left, "wheel's box");
            assert_near(is.rotation * Vec3::Y, (turn * Vec3::Y).as_dvec3(), "its up");
        } else if front.contains(&piece.part) {
            let own = is.translation - of_axle(&Placer::new(&craft, &gear)).translation;
            let arm = was.translation - v(0.0, 0.45, 1.418).as_vec3();
            assert_near(own, (turn * arm).as_dvec3(), "a box on the axle");
            assert_eq!(is.rotation, turn);
        } else {
            assert_eq!(was, is, "part {} moved", piece.part);
        }
    }
}

#[test]
fn a_spring_that_is_on_no_axle_is_drawn_as_built() {
    let mut craft = shipped_truck();
    let spring = ids(&craft, "leaf_spring")[0];
    let frame = ids(&craft, "frame")[0];
    part_mut(&mut craft, spring).mounting.as_mut().unwrap().on = frame;
    let gear = gear(&craft, |_, w| w.hub.y += 0.05);
    let built = drawn(&craft, &RunningGear::default());
    let now = drawn(&craft, &gear);
    assert_eq!(of_part(&built, spring), of_part(&now, spring));
    let other = ids(&craft, "leaf_spring")[1];
    assert_ne!(of_part(&built, other), of_part(&now, other));
}

#[test]
fn a_spring_is_never_squashed_flat_or_inside_out() {
    let craft = shipped_truck();
    let gear = gear(&craft, |_, w| w.hub.y += 0.3);
    let spring = of_part(&drawn(&craft, &gear), ids(&craft, "leaf_spring")[0])[0];
    assert_eq!(spring.scale, Vec3::new(1.0, 0.1, 1.0));
}

/// A gap that has no height as built has none to scale by.
#[test]
fn a_spring_on_its_side_is_not_squashed() {
    let mut craft = shipped_truck();
    let spring = ids(&craft, "leaf_spring")[0];
    part_mut(&mut craft, spring).turn = DQuat::from_rotation_x(1.56);
    for rise in [-0.05, 0.05] {
        let gear = gear(&craft, |_, w| w.hub.y += rise);
        let scale = of_part(&drawn(&craft, &gear), spring)[0].scale;
        assert_eq!(scale, Vec3::ONE, "{rise}");
    }
}

#[test]
fn a_mirrored_parts_gap_is_mirrored() {
    let mut craft = shipped_truck();
    let shock = ids(&craft, "shock")[0];
    let shaft = ids(&craft, "front_shaft")[0];
    let spring = ids(&craft, "leaf_spring")[0];
    let mut entries = shipped_catalogue().entries().to_vec();
    for e in &mut entries {
        for m in &mut e.models {
            if let Motion::Between { axle, body, .. } = &mut m.moves {
                axle.x += 0.1;
                body.x += 0.3;
            }
        }
    }
    let catalogue = VehicleCatalogue::checked(entries).unwrap();
    for id in [shock, shaft, spring] {
        part_mut(&mut craft, id).mirrored = true;
    }
    let as_built = RunningGear::default();
    let placer = Placer::new(&craft, &as_built);
    for (id, first, second) in [
        // A shock absorber's halves are at one end each. The others are at the body's.
        (shock, v(0.42, 0.43, 1.298), Some(v(0.22, 0.86, 1.218))),
        (shaft, v(-0.3, 0.62, 0.35), None),
        (spring, v(0.115, 0.66, 1.418), None),
    ] {
        let its = pieces(&craft, &catalogue).into_iter();
        let its = its.filter(|p| p.part == id);
        let places: Vec<Transform> = its.map(|p| placer.place(&p).unwrap()).collect();
        assert_near(places[0].translation, first, "first");
        if let Some(second) = second {
            assert_near(places[1].translation, second, "second");
        }
        for tf in places {
            assert!(tf.scale.x < 0.0, "part {id}: {}", tf.scale);
        }
    }
}

#[test]
fn an_axle_whose_hubs_give_no_line_is_drawn_as_built() {
    let craft = shipped_truck();
    let built = front_axle(&craft, &RunningGear::default());
    // Both hubs in one place, and one straight ahead of the other.
    for ahead in [0.0, 1.0] {
        let gear = gear(&craft, |_, w| {
            w.hub = v(0.0, 0.7, if w.part % 2 == 0 { ahead } else { 0.0 });
        });
        assert_eq!(front_axle(&craft, &gear), built, "{ahead}");
    }
}

#[test]
fn the_first_of_two_wheels_on_a_side_places_the_axle() {
    let mut craft = shipped_truck();
    let mut second = craft.vehicle_part(ids(&craft, "wheel")[0]).unwrap().clone();
    second.id = 100;
    second.place.x += 0.3;
    craft.vehicle_parts.push(second);
    let gear = gear(&craft, |_, w| {
        w.hub.y += if w.part == 100 { 0.2 } else { 0.0 };
    });
    let (middle, tilt) = front_axle(&craft, &gear);
    assert_near(middle, v(0.0, 0.45, 1.418), "middle");
    assert_eq!(tilt, 0.0);
}

// ---- from the rover -----------------------------------------------------------------------------

#[test]
fn the_running_gear_is_read_from_the_simulated_wheels() {
    let craft = shipped_truck();
    let com = craft.mass_properties().unwrap().center_of_mass;
    let mut a = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    // Nose down by 0.1 rad, so the world's down is not the craft's.
    a.rover.body.orientation = DQuat::from_rotation_x(0.1);
    let w = &mut a.rover.wheels;
    w[0].steer = 0.2;
    w[0].steer_bias = 0.05;
    w[1].radius = w[1].rim_radius;
    w[2].inert = true;
    w[3].axle_drop += 0.02;
    let gear = RunningGear::of(&craft, &a.rover, com, &a.wheel_parts, &[1.0, 2.0, 3.0, 4.0]);

    let states = &gear.wheels;
    let parts: Vec<u32> = states.iter().map(|w| w.part).collect();
    assert_eq!(parts, ids(&craft, "wheel"));
    assert_eq!(states[0].steer, 0.25);
    assert_eq!(states.iter().map(|w| w.roll).sum::<f64>(), 10.0);
    for (s, size) in states.iter().zip([1.0, 0.55, 1.0, 1.0]) {
        assert!((s.size - size).abs() < 1e-12, "{s:?}");
    }
    assert_eq!(states.iter().position(|w| w.lost), Some(2));
    for (w, s) in a.rover.wheels.iter().zip(states) {
        // Straight below the mount, by the axle's drop, as the world has it.
        let q = a.rover.body.orientation;
        let below = q * (s.hub - com - w.mount);
        assert!((below - v(0.0, -w.axle_drop, 0.0)).length() < 1e-12);
    }
}

// ---- loading and warning ------------------------------------------------------------------------

#[test]
fn a_missing_catalogue_is_an_error_that_leaves_none() {
    let mut parts = VehicleParts::from_folder("no/such/folder".into());
    let e = parts.load().unwrap_err();
    assert!(
        e.contains("no/such/folder/catalogs/vehicle-parts.ron"),
        "{e}"
    );
    assert_eq!(parts.catalogue, VehicleCatalogue::default());

    let mut parts = VehicleParts::from_folder(content());
    parts.load().unwrap();
    assert_eq!(parts.catalogue, shipped_catalogue());
}

/// A world with no vehicle catalogue where it looks.
fn without_a_catalogue() -> World {
    let mut world = World::new();
    world.insert_resource(VehicleParts::from_folder("no/such/folder".into()));
    world
}

#[test]
#[should_panic(expected = "no/such/folder/catalogs/vehicle-parts.ron is missing")]
fn a_scene_that_needs_the_catalogue_stops_without_it() {
    let _ = without_a_catalogue().run_system_once(load_catalogue_or_stop);
}

#[test]
fn a_scene_that_can_do_without_the_catalogue_goes_on() {
    let mut world = without_a_catalogue();
    world.run_system_once(load_catalogue).unwrap();
    let parts = world.resource::<VehicleParts>();
    assert_eq!(parts.catalogue, VehicleCatalogue::default());
}

#[test]
fn parts_with_no_models_are_named_once_until_they_change() {
    let mut parts = VehicleParts::from_folder(content());
    parts.load().unwrap();
    let truck = shipped_truck();
    let mut odd = truck.clone();
    part_mut(&mut odd, 11).name = "van".into();
    part_mut(&mut odd, 15).name = "tray".into();
    assert_eq!(parts.warning(&truck), None);
    let warning = parts.warning(&odd).unwrap();
    assert!(warning.contains("parts 11 (van), 15 (tray):"), "{warning}");
    assert_eq!(parts.warning(&odd), None);
    part_mut(&mut odd, 15).name = "bed".into();
    let warning = parts.warning(&odd).unwrap();
    assert!(warning.contains("parts 11 (van):"), "{warning}");
    assert_eq!(parts.warning(&truck), None);
    assert!(parts.warning(&odd).is_some());
    // Another vehicle with the same unknown part.
    odd.vehicle_parts.pop();
    let warning = parts.warning(&odd).unwrap();
    assert!(warning.contains("parts 11 (van):"), "{warning}");
}

/// The entities drawn for a craft, by part: models, and boxes.
fn drawn_entities(craft: VoxelCraft) -> std::collections::BTreeMap<u32, (usize, usize)> {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default()))
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .init_asset::<GltfMesh>()
        .init_asset::<WorldAsset>()
        .insert_resource(VehicleParts::from_folder(content()))
        .add_systems(
            Startup,
            (load_catalogue, move |mut drawer: VehicleDrawer| {
                let gear = RunningGear::default();
                drawer.draw(&craft, &gear, Transform::default(), (), ());
            })
                .chain(),
        );
    app.update();
    let world = app.world_mut();
    let mut roots = world.query_filtered::<Entity, With<VehicleRoot>>();
    assert_eq!(roots.iter(world).count(), 1);
    let mut found = std::collections::BTreeMap::new();
    let mut drawn = world.query::<(&Piece, Has<WorldAssetRoot>, Has<AwaitsMesh>, Has<Mesh3d>)>();
    for (piece, scene, mesh, cube) in drawn.iter(world) {
        let count: &mut (usize, usize) = found.entry(piece.part).or_default();
        count.0 += usize::from(scene) + usize::from(mesh);
        count.1 += usize::from(cube);
    }
    found
}

#[test]
fn only_a_part_the_catalogue_does_not_know_is_drawn_as_boxes() {
    let truck = shipped_truck();
    let known = drawn_entities(truck.clone());
    assert_eq!(known.len(), 37);
    assert_eq!(known.values().map(|c| c.0).sum::<usize>(), 41);
    assert_eq!(known.values().map(|c| c.1).sum::<usize>(), 0);

    let bed = ids(&truck, "bed")[0];
    let mut odd = truck;
    part_mut(&mut odd, bed).name = "tray".into();
    let mut want = known;
    want.insert(bed, (0, 8));
    assert_eq!(drawn_entities(odd), want);
}

/// The one mesh of a file that a piece waits for, with a material of the file and with none.
#[test]
fn a_piece_that_waits_for_a_mesh_is_given_it_with_its_material() {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default()))
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .init_asset::<GltfMesh>()
        .init_asset::<GltfMaterial>()
        .add_systems(Update, fill_meshes);
    let assets = app.world().resource::<AssetServer>().clone();
    let file = "models/truck/shock.glb";
    let primitive = |index: usize, material: Option<Handle<GltfMaterial>>| GltfPrimitive {
        index,
        parent_mesh_index: 0,
        name: String::new(),
        mesh: assets.load(format!("{file}#Mesh0/Primitive{index}")),
        material,
        extras: None,
        material_extras: None,
    };
    let own = GltfAssetLabel::Material {
        index: 1,
        is_scale_inverted: false,
    };
    let primitives = vec![
        primitive(0, Some(assets.load(own.from_asset(file)))),
        primitive(1, None),
    ];
    let meshes = app.world().resource::<Assets<GltfMesh>>();
    let late = meshes.reserve_handle();
    let piece = app.world_mut().spawn(AwaitsMesh(late.clone())).id();
    app.update();
    assert!(app.world().get::<Children>(piece).is_none());

    let mesh = GltfMesh {
        index: 0,
        name: String::new(),
        primitives,
        extras: None,
    };
    let mut meshes = app.world_mut().resource_mut::<Assets<GltfMesh>>();
    meshes.insert(&late, mesh).unwrap();
    app.update();
    app.update();
    let world = app.world();
    assert!(world.get::<AwaitsMesh>(piece).is_none());
    let children = world.get::<Children>(piece).unwrap();
    let drawn: Vec<_> = children
        .iter()
        .map(|e| {
            let mesh = &world.get::<Mesh3d>(e).unwrap().0;
            let material = &world.get::<MeshMaterial3d<StandardMaterial>>(e).unwrap().0;
            let path = |p: Option<&bevy::asset::AssetPath>| p.map(|p| p.to_string());
            (path(mesh.path()), path(material.path()))
        })
        .collect();
    let labelled = |label: &str| Some(format!("{file}#{label}"));
    assert_eq!(
        drawn,
        [
            (labelled("Mesh0/Primitive0"), labelled("Material1/std")),
            (labelled("Mesh0/Primitive1"), None),
        ]
    );
}
