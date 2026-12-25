use super::*;
use crate::rover::assemble_rover;
use crate::vehicle::{EngineSpec, WheelSpec};
use crate::voxel::{SuspensionSpec, TireSpec};
use serde_json::Value;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

fn content() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content")
}

fn shipped() -> VehicleCatalogue {
    VehicleCatalogue::load(&content(), SHIPPED_CATALOGUE_ID).unwrap_or_else(|e| panic!("{e}"))
}

fn shipped_text() -> String {
    std::fs::read_to_string(content().join("catalogs/vehicle-parts.ron")).unwrap()
}

/// What goes on which point of the finished truck: a part, the part it goes on, and the point there.
/// The wheels are in the order front left, front right, rear left, rear right.
const TRUCK: [(&str, Option<(&str, &str)>); 37] = [
    ("frame", None),
    ("powertrain", Some(("frame", "powertrain"))),
    ("side_tank", Some(("frame", "side_tank"))),
    ("exhaust", Some(("frame", "exhaust"))),
    ("bumper_front", Some(("frame", "bumper_front"))),
    ("bumper_rear", Some(("frame", "bumper_rear"))),
    ("cab_interior", Some(("frame", "cab_interior"))),
    ("seat", Some(("cab_interior", "seat_left"))),
    ("seat", Some(("cab_interior", "seat_right"))),
    ("steering_wheel", Some(("cab_interior", "steering_wheel"))),
    ("cab", Some(("frame", "cab"))),
    ("mirror", Some(("cab", "mirror_left"))),
    ("mirror", Some(("cab", "mirror_right"))),
    ("front", Some(("frame", "front"))),
    ("bed", Some(("frame", "bed"))),
    ("step", Some(("frame", "step_left"))),
    ("step", Some(("frame", "step_right"))),
    ("mudguard", Some(("frame", "mudguard_left"))),
    ("mudguard", Some(("frame", "mudguard_right"))),
    ("mudflap", Some(("frame", "mudflap_left"))),
    ("mudflap", Some(("frame", "mudflap_right"))),
    ("front_axle", Some(("frame", "front_axle"))),
    ("wheel", Some(("front_axle", "hub_left"))),
    ("wheel", Some(("front_axle", "hub_right"))),
    ("leaf_spring", Some(("front_axle", "spring_left"))),
    ("leaf_spring", Some(("front_axle", "spring_right"))),
    ("shock", Some(("front_axle", "shock_left"))),
    ("shock", Some(("front_axle", "shock_right"))),
    ("front_shaft", Some(("front_axle", "pinion"))),
    ("rear_axle", Some(("frame", "rear_axle"))),
    ("wheel", Some(("rear_axle", "hub_left"))),
    ("wheel", Some(("rear_axle", "hub_right"))),
    ("leaf_spring", Some(("rear_axle", "spring_left"))),
    ("leaf_spring", Some(("rear_axle", "spring_right"))),
    ("shock", Some(("rear_axle", "shock_left"))),
    ("shock", Some(("rear_axle", "shock_right"))),
    ("rear_shaft", Some(("rear_axle", "pinion"))),
];

/// The finished truck, on a craft of the workshop's cell size.
fn truck() -> VoxelCraft {
    let catalogue = shipped();
    let mut craft = VoxelCraft::new(0.1);
    for (name, on) in TRUCK {
        let on = on.map(|(parent, point)| {
            let parent = craft.vehicle_parts.iter().find(|p| p.name == parent);
            (parent.expect("listed before what goes on it").id, point)
        });
        catalogue
            .fit(&mut craft, name, on)
            .unwrap_or_else(|e| panic!("{e}"));
    }
    craft
}

/// Writes the shipped truck. Run it when the catalogue changes:
/// `cargo test -p sounding_sim --lib write_truck_blueprint -- --ignored`
#[test]
#[ignore = "writes the shipped content/blueprints/truck.json artifact"]
fn write_truck_blueprint() {
    let dir = content().join("blueprints");
    let path = crate::library::save_blueprint(&dir, "Truck", &truck()).unwrap();
    assert!(path.ends_with("truck.json"));
}

/// Where two documents differ, numbers being equal within 1e-9.
fn difference(a: &Value, b: &Value, at: String) -> Option<String> {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => {
            let apart = (x.as_f64()? - y.as_f64()?).abs();
            (apart > 1e-9).then(|| format!("{at}: {x} and {y}"))
        }
        (Value::Array(x), Value::Array(y)) if x.len() == y.len() => {
            let mut each = x.iter().zip(y).enumerate();
            each.find_map(|(i, (x, y))| difference(x, y, format!("{at}[{i}]")))
        }
        (Value::Object(x), Value::Object(y)) if x.keys().eq(y.keys()) => x
            .iter()
            .find_map(|(k, x)| difference(x, &y[k], format!("{at}.{k}"))),
        _ => (a != b).then(|| format!("{at}: {a} and {b}")),
    }
}

#[test]
fn the_shipped_truck_is_what_the_catalogue_builds() {
    let path = content().join("blueprints/truck.json");
    let shipped = crate::library::load_craft(&path).unwrap();
    shipped.check_vehicle_parts().unwrap();
    let json = |craft| serde_json::to_value(craft).unwrap();
    let found = difference(&json(&shipped), &json(&truck()), "craft".into());
    assert_eq!(
        found, None,
        "write the file again: see `write_truck_blueprint`"
    );
}

#[test]
fn the_truck_weighs_and_balances_as_the_one_it_replaces() {
    let craft = truck();
    assert_eq!(craft.vehicle_parts.len(), 37);
    let props = craft.mass_properties().unwrap();
    println!("{:.1} kg at {:.4}", props.mass, props.center_of_mass);
    assert!((props.mass - 2_400.0).abs() < 1.0, "{}", props.mass);
    let apart = props.center_of_mass - v(0.0, 0.866, -0.216);
    assert!(
        apart.abs().max_element() < 0.10,
        "{} is {apart} away",
        props.center_of_mass
    );
}

#[test]
fn the_truck_steers_by_its_front_wheels_and_drives_all_four() {
    let craft = truck();
    let a = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    assert_eq!(a.rover.wheels.len(), 4);
    assert_eq!(a.steer, [0, 1]);
    assert_eq!(a.drive, [0, 1, 2, 3]);
    for (i, w) in a.rover.wheels.iter().enumerate() {
        assert_eq!(w.radius, 0.45, "wheel {i}");
        assert!(w.mount.z > 0.0 || i > 1, "wheel {i} is at {}", w.mount);
    }
}

/// The engine, tyre, spring and wheel numbers are the voxel rover's, so that the two drive alike.
#[test]
fn the_running_gear_has_the_old_trucks_numbers() {
    let catalogue = shipped();
    let entry = |name| catalogue.entry(name).unwrap();
    let engine = EngineSpec {
        max_torque: 9_600.0,
        top_speed: 850.0,
        thirst: 1.0,
    };
    assert_eq!(entry("powertrain").job, Job::Engine(engine));
    let tire = TireSpec {
        profile: 0.2025,
        grip_scale: 1.35,
        slip_long: 4.5,
        slip_lat: 3.5,
        stiffness: 50_000.0,
    };
    let wheel = WheelSpec {
        rim_radius: 0.2475,
        tire,
        shear_speed: 8.0,
    };
    assert_eq!(entry("wheel").job, Job::Wheel(wheel));
    assert_eq!(entry("wheel").mass, 75.0);
    let spring = SuspensionSpec {
        rest_length: 0.105,
        travel: 0.075,
        rigid: false,
    };
    assert_eq!(entry("leaf_spring").job, Job::Spring(spring));
    // Four wheels at full torque burn 153.6 a second.
    assert_eq!(entry("side_tank").job, Job::Tank { fuel: 276_480.0 });
}

// ---- fitting ------------------------------------------------------------------------------------

/// A root `base` with a point `seat`, which takes `thing`, whose one box is off its middle.
fn base_and_thing(point: MountingPoint) -> VehicleCatalogue {
    let entry = |name: &str, fits: Option<&str>, points| CatalogueEntry {
        name: name.into(),
        display_name: name.into(),
        fits: fits.map(Into::into),
        mass: 10.0,
        strength: Some(500.0),
        boxes: vec![BoxShape {
            center: v(0.01, 0.02, 0.03),
            half_extents: v(0.1, 0.2, 0.3),
        }],
        job: Job::Structure,
        models: vec![Model {
            file: "models/a.glb".into(),
            mesh: None,
            place: DVec3::ZERO,
            turn: Turn::default(),
            scale: 1.0,
            moves: Motion::Body,
        }],
        points,
    };
    let thing = entry("thing", Some("k"), Vec::new());
    VehicleCatalogue::checked(vec![entry("base", None, vec![point]), thing]).unwrap()
}

fn seat(place: DVec3, turn: Turn, mirrored: bool) -> MountingPoint {
    MountingPoint {
        name: "seat".into(),
        kind: "k".into(),
        place,
        turn,
        mirrored,
        partner: None,
    }
}

/// `thing` on `seat` of a base that is moved, turned and perhaps mirrored first.
fn thing_on(point: MountingPoint, place: DVec3, turn: DQuat, mirrored: bool) -> VehiclePart {
    let catalogue = base_and_thing(point);
    let mut craft = VoxelCraft::new(0.1);
    let base = catalogue.fit(&mut craft, "base", None).unwrap();
    craft.vehicle_parts[0].place = place;
    craft.vehicle_parts[0].turn = turn;
    craft.vehicle_parts[0].mirrored = mirrored;
    let id = catalogue
        .fit(&mut craft, "thing", Some((base, "seat")))
        .unwrap();
    assert_eq!((base, id), (1, 2));
    craft.vehicle_part(id).unwrap().clone()
}

fn assert_near(got: DVec3, want: DVec3, what: &str) {
    assert!(got.distance(want) < 1e-12, "{what}: {got}, not {want}");
}

#[test]
fn a_turn_is_about_x_then_y_then_z() {
    let turn = |x, y, z| Turn { x, y, z }.rotation() * v(1.0, 2.0, 3.0);
    assert_near(turn(90.0, 0.0, 0.0), v(1.0, -3.0, 2.0), "x");
    assert_near(turn(90.0, 90.0, 0.0), v(2.0, -3.0, -1.0), "x, y");
    assert_near(turn(90.0, 90.0, 90.0), v(3.0, 2.0, -1.0), "x, y, z");
    let half = |x, y, z| Turn { x, y, z }.rotation();
    assert_eq!(half(0.0, 180.0, 0.0).to_array(), [0.0, 1.0, 0.0, 0.0]);
}

/// The base's turn takes (x, y, z) to (y, -z, -x). The point's takes it to (z, y, -x), and mirrored to
/// (-z, y, x), so the two together give (y, -x, z).
#[test]
fn a_mirrored_and_turned_part_carries_what_goes_on_it() {
    let base = Turn {
        x: 90.0,
        y: 90.0,
        z: 0.0,
    };
    let quarter = Turn {
        x: 0.0,
        y: 90.0,
        z: 0.0,
    };
    for point_mirrored in [true, false] {
        let point = seat(v(0.1, 0.2, 0.3), quarter, point_mirrored);
        let p = thing_on(point, v(10.0, 20.0, 30.0), base.rotation(), true);
        assert_near(p.place, v(10.2, 19.7, 30.1), "place");
        let turned = p.turn * v(1.0, 2.0, 3.0);
        assert_near(turned, v(2.0, -1.0, 3.0), "turn");
        assert_eq!(p.mirrored, !point_mirrored);
        // The box's middle, (0.01, 0.02, 0.03), is mirrored only if the part is.
        let x = if p.mirrored { -0.01 } else { 0.01 };
        assert_near(p.boxes[0].center, p.place + v(0.02, -x, 0.03), "box");
        assert_near(p.boxes[0].half_extents, v(0.2, 0.1, 0.3), "half extents");
        assert_eq!(p.mounting.unwrap().strength, Some(500.0));
    }
}

#[test]
fn a_turned_box_becomes_the_one_that_encloses_it() {
    let half = |y| {
        let turn = Turn { x: 0.0, y, z: 0.0 };
        let p = thing_on(
            seat(DVec3::ZERO, turn, false),
            DVec3::ZERO,
            DQuat::IDENTITY,
            false,
        );
        p.boxes[0].half_extents
    };
    let across = (0.1 + 0.3) * std::f64::consts::FRAC_1_SQRT_2;
    assert_near(half(45.0), v(across, 0.2, across), "45 degrees");
    assert_near(half(180.0), v(0.1, 0.2, 0.3), "180 degrees");
}

#[test]
fn fitting_refuses_and_changes_nothing() {
    let catalogue = shipped();
    let mut craft = VoxelCraft::new(0.1);
    let refused = |craft: &mut VoxelCraft, name: &str, on: Option<(u32, &str)>, why: &str| {
        let before = craft.clone();
        let e = catalogue.fit(craft, name, on).unwrap_err();
        assert!(e.contains(why) && e.contains(name), "{name}: {e}");
        if let Some((_, point)) = on {
            assert!(e.contains(point), "{name}: {e}");
        }
        assert_eq!(*craft, before, "{name}: {e}");
    };
    refused(&mut craft, "wheel", None, "a point of kind `hub`");
    refused(&mut craft, "anchor", None, "no such part");
    let frame = catalogue.fit(&mut craft, "frame", None).unwrap();
    refused(&mut craft, "frame", None, "has a root");
    refused(
        &mut craft,
        "cab",
        Some((9, "cab")),
        "craft has no such part",
    );
    refused(&mut craft, "cab", Some((frame, "roof")), "no such point");
    refused(&mut craft, "wheel", Some((frame, "cab")), "for kind `cab`");
    refused(&mut craft, "frame", Some((frame, "cab")), "for kind `cab`");
    catalogue
        .fit(&mut craft, "cab", Some((frame, "cab")))
        .unwrap();
    refused(
        &mut craft,
        "cab",
        Some((frame, "cab")),
        "part 2 (cab) is on",
    );

    let mut unknown = craft.clone();
    unknown.vehicle_parts[0].name = "chassis".into();
    refused(
        &mut unknown,
        "bed",
        Some((frame, "bed")),
        "`chassis` has no",
    );
    let mut stiff = craft.clone();
    let axle = catalogue
        .fit(&mut stiff, "front_axle", Some((frame, "front_axle")))
        .unwrap();
    stiff.vehicle_parts.last_mut().unwrap().job = Job::Structure;
    for (name, point) in [("wheel", "hub_left"), ("front_shaft", "pinion")] {
        refused(&mut stiff, name, Some((axle, point)), "must be on an axle");
    }
    let mut far = craft.clone();
    far.vehicle_parts[0].place = v(0.0, 0.0, 999.0);
    refused(
        &mut far,
        "bumper_front",
        Some((frame, "bumper_front")),
        "1 km",
    );
    let mut full = craft.clone();
    full.vehicle_parts[1].id = u32::MAX;
    refused(&mut full, "bed", Some((frame, "bed")), "no id is left");
}

#[test]
fn a_new_id_is_one_more_than_the_highest() {
    let catalogue = shipped();
    let mut craft = VoxelCraft::new(0.1);
    let frame = catalogue.fit(&mut craft, "frame", None).unwrap();
    craft.vehicle_parts[0].id = 7;
    assert_eq!(frame, 1);
    assert_eq!(catalogue.fit(&mut craft, "bed", Some((7, "bed"))), Ok(8));
}

#[test]
fn every_part_fits_wherever_it_can_go() {
    let catalogue = shipped();
    let mut fitted = 0;
    for on in catalogue.entries() {
        for point in &on.points {
            for e in catalogue.entries() {
                if e.fits.as_ref() != Some(&point.kind) {
                    continue;
                }
                for mirrored in [false, true] {
                    let mut craft = VoxelCraft::new(0.1);
                    let pose = Pose {
                        mirrored,
                        ..Pose::default()
                    };
                    craft.vehicle_parts.push(on.part(1, None, pose));
                    catalogue
                        .fit(&mut craft, &e.name, Some((1, &point.name)))
                        .unwrap();
                    craft.check_vehicle_parts().unwrap();
                    fitted += 1;
                }
            }
        }
    }
    // Each of the truck's points takes one part.
    assert_eq!(fitted, 2 * 36);
}

// ---- where a part can go -------------------------------------------------------------------------

/// Every point there is on a craft, and the root.
fn everywhere(catalogue: &VehicleCatalogue, craft: &VoxelCraft) -> Vec<Option<(u32, String)>> {
    let mut on = vec![None];
    for p in &craft.vehicle_parts {
        let points = catalogue.entry(&p.name).map(|e| e.points.clone());
        let points = points.unwrap_or_default().into_iter();
        on.extend(points.map(|point| Some((p.id, point.name))));
    }
    on
}

/// Asserts that every entry's places on this craft are where it can be fitted, and gives how many each has.
fn assert_places(catalogue: &VehicleCatalogue, craft: &VoxelCraft) -> Vec<(String, usize)> {
    let tried = |name: &str| {
        let on = everywhere(catalogue, craft).into_iter();
        let fitted = on.filter_map(|on| {
            let mut craft = craft.clone();
            let on = on.as_ref().map(|(id, point)| (*id, point.as_str()));
            catalogue.fit(&mut craft, name, on).ok()?;
            craft.vehicle_parts.pop()
        });
        fitted.collect::<Vec<_>>()
    };
    let entries = catalogue.entries().iter();
    let counted = entries.map(|e| {
        let places = catalogue.places(craft, &e.name);
        assert_eq!(places, tried(&e.name), "{}", e.name);
        (e.name.clone(), places.len())
    });
    counted.collect()
}

#[test]
fn a_parts_places_are_where_it_can_be_fitted() {
    let catalogue = shipped();
    let whole = truck();
    let mut craft = VoxelCraft::new(0.1);
    let mut most_wheels = 0;
    for step in 0..=whole.vehicle_parts.len() {
        craft.vehicle_parts = whole.vehicle_parts[..step].to_vec();
        let counts = assert_places(&catalogue, &craft);
        let free: Vec<_> = counts.iter().filter(|(_, n)| *n > 0).collect();
        match step {
            0 => assert_eq!(free, [&("frame".to_owned(), 1)]),
            37 => assert!(free.is_empty(), "{free:?}"),
            _ => assert!(!free.is_empty()),
        }
        let wheels = counts.iter().find(|(name, _)| name == "wheel").unwrap();
        most_wheels = most_wheels.max(wheels.1);
    }
    assert_eq!(
        most_wheels, 2,
        "an axle's wheels go on before the next axle"
    );
    assert_eq!(catalogue.places(&craft, "sidecar"), []);
}

/// What `fit` refuses for a reason other than the point's kind or its use.
#[test]
fn a_place_that_would_be_refused_is_not_listed() {
    let catalogue = shipped();
    let bare = |change: &dyn Fn(&mut VoxelCraft)| {
        let mut craft = truck();
        craft.vehicle_parts.retain(|p| {
            let kept = ["frame", "front_axle"];
            kept.contains(&p.name.as_str())
        });
        change(&mut craft);
        assert_places(&catalogue, &craft).into_iter().collect()
    };
    let counts: std::collections::HashMap<_, _> = bare(&|_| {});
    assert_eq!((counts["wheel"], counts["shock"], counts["cab"]), (2, 2, 1));
    let counts = bare(&|craft| craft.vehicle_parts[1].job = Job::Structure);
    assert_eq!((counts["wheel"], counts["shock"], counts["cab"]), (0, 2, 1));
    let counts = bare(&|craft| craft.vehicle_parts[0].place.z = REACH - 0.5);
    // The bed's boxes are behind the frame's middle, the front bumper is 1.98 m ahead of it.
    assert_eq!((counts["bed"], counts["bumper_front"]), (1, 0));
    let counts = bare(&|craft| craft.vehicle_parts[1].id = u32::MAX);
    assert!(counts.values().all(|n| *n == 0), "{counts:?}");
}

#[test]
fn both_sides_fills_the_point_and_its_free_partner() {
    let catalogue = shipped();
    let with_axle = || {
        let mut craft = VoxelCraft::new(0.1);
        let frame = catalogue.fit(&mut craft, "frame", None).unwrap();
        let on = Some((frame, "front_axle"));
        let axle = catalogue.fit(&mut craft, "front_axle", on).unwrap();
        (craft, frame, axle)
    };
    let points = |craft: &VoxelCraft, ids: &[u32]| -> Vec<String> {
        let part = |id: &u32| craft.vehicle_part(*id).unwrap();
        let point = |p: &VehiclePart| p.mounting.as_ref().unwrap().point.clone();
        ids.iter().map(part).map(point).collect()
    };
    let (mut craft, frame, axle) = with_axle();
    let mut fit = |name: &str, on: (u32, &str), both| {
        let ids = catalogue.fit_sides(&mut craft, name, Some(on), both);
        points(&craft, &ids.unwrap())
    };
    assert_eq!(
        fit("wheel", (axle, "hub_right"), true),
        ["hub_right", "hub_left"]
    );
    assert_eq!(fit("shock", (axle, "shock_left"), false), ["shock_left"]);
    // Its partner is taken.
    assert_eq!(fit("shock", (axle, "shock_right"), true), ["shock_right"]);
    assert_eq!(fit("cab", (frame, "cab"), true), ["cab"]);

    let (mut one_by_one, _, axle) = with_axle();
    for point in ["hub_right", "hub_left"] {
        let on = Some((axle, point));
        catalogue.fit(&mut one_by_one, "wheel", on).unwrap();
    }
    assert_eq!(craft.vehicle_parts[..4], one_by_one.vehicle_parts);

    let refused = catalogue.fit_sides(&mut craft, "wheel", Some((axle, "hub_left")), true);
    assert!(refused.unwrap_err().contains("is on it"));
    assert_eq!(craft.vehicle_parts.len(), 7);
    let mut empty = VoxelCraft::new(0.1);
    let root = catalogue.fit_sides(&mut empty, "frame", None, true);
    assert_eq!((root, empty.vehicle_parts.len()), (Ok(vec![1]), 1));
}

#[test]
fn a_part_is_removed_with_what_is_mounted_on_it() {
    let whole = truck();
    let id = |name: &str| {
        whole
            .vehicle_parts
            .iter()
            .find(|p| p.name == name)
            .unwrap()
            .id
    };
    let without = |id: u32| {
        let mut craft = whole.clone();
        craft.remove_vehicle_part(id);
        craft
    };
    let names = |craft: &VoxelCraft| -> Vec<&str> {
        let left = |id: u32| craft.vehicle_part(id).is_some();
        let gone = whole.vehicle_parts.iter().filter(|p| !left(p.id));
        gone.map(|p| TRUCK[p.id as usize - 1].0).collect()
    };
    let on_axle = [
        "wheel",
        "wheel",
        "leaf_spring",
        "leaf_spring",
        "shock",
        "shock",
    ];
    let axle: Vec<&str> = ["front_axle"]
        .into_iter()
        .chain(on_axle)
        .chain(["front_shaft"])
        .collect();
    assert_eq!(names(&without(id("front_axle"))), axle);
    assert_eq!(names(&without(id("cab"))), ["cab", "mirror", "mirror"]);
    assert_eq!(names(&without(id("mirror"))), ["mirror"]);
    assert_eq!(names(&without(id("frame"))).len(), 37);
    assert_eq!(without(99), whole);
    for id in 1..=37 {
        let craft = without(id);
        craft.check_vehicle_parts().unwrap();
        let mut kept = whole.vehicle_parts.clone();
        kept.retain(|p| craft.vehicle_part(p.id).is_some());
        assert_eq!(craft.vehicle_parts, kept, "without {id}");
    }
}

// ---- the check at load --------------------------------------------------------------------------

fn position(entries: &[CatalogueEntry], name: &str) -> usize {
    entries.iter().position(|e| e.name == name).unwrap()
}

type Change = fn(&mut CatalogueEntry);

#[test]
fn the_check_refuses_each_fault_and_names_the_entry() {
    fn point<'a>(e: &'a mut CatalogueEntry, name: &str) -> &'a mut MountingPoint {
        e.points.iter_mut().find(|p| p.name == name).unwrap()
    }
    fn between(e: &mut CatalogueEntry, model: usize) -> (&mut DVec3, &mut DVec3) {
        let Motion::Between { axle, body, .. } = &mut e.models[model].moves else {
            panic!("it does not move between two points");
        };
        (axle, body)
    }
    let cases: &[(&str, Change, &str)] = &[
        ("cab", |e| e.name = "bed".into(), "name is used twice"),
        (
            "cab",
            |e| {
                e.points[1].name = "mirror_left".into();
                e.points[0].partner = None;
            },
            "point `mirror_left`: the name is used twice",
        ),
        ("cab", |e| e.mass = 0.0, "mass must be above zero"),
        ("cab", |e| e.boxes.clear(), "it has no boxes"),
        (
            "cab",
            |e| e.strength = Some(0.0),
            "strength must be above zero",
        ),
        ("cab", |e| e.models.clear(), "it has no models"),
        (
            "cab",
            |e| e.models[0].file = "/models/cab.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "textures/cab.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/../cab.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/cab.gltf".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/a.glb#Scene0.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/a:cab.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/..\\cab.glb".into(),
            "under `models/`",
        ),
        (
            "cab",
            |e| e.models[0].file = "models/cab.glb/".into(),
            "under `models/`",
        ),
        (
            "wheel",
            |e| e.models[0].moves = Motion::Body,
            "must say what it moves with",
        ),
        (
            "front_axle",
            |e| e.models[0].moves = Motion::Body,
            "must say what it moves with",
        ),
        ("cab", |e| e.models[0].scale = 0.0009, "scale must be"),
        ("cab", |e| e.models[0].scale = 1001.0, "scale must be"),
        ("cab", |e| e.models[0].scale = f64::NAN, "scale must be"),
        (
            "cab",
            |e| e.models[0].place.x = -1001.0,
            "a model's place and turn",
        ),
        (
            "cab",
            |e| e.models[0].place.x = f64::NAN,
            "a model's place and turn",
        ),
        (
            "cab",
            |e| e.models[0].turn.x = f64::NAN,
            "a model's place and turn",
        ),
        (
            "cab",
            |e| e.models[0].turn.y = f64::NAN,
            "a model's place and turn",
        ),
        (
            "cab",
            |e| e.models[0].turn.z = f64::NAN,
            "a model's place and turn",
        ),
        (
            "cab",
            |e| e.models[0].moves = Motion::Wheel,
            "part is not one",
        ),
        (
            "front_shaft",
            |e| e.models[0].place.x = 0.1,
            "no place, turn or scale",
        ),
        (
            "front_shaft",
            |e| e.models[0].turn.x = 1.0,
            "no place, turn or scale",
        ),
        (
            "front_shaft",
            |e| e.models[0].scale = 2.0,
            "no place, turn or scale",
        ),
        (
            "front_shaft",
            |e| between(e, 0).0.x = f64::NAN,
            "two points must be finite",
        ),
        (
            "front_shaft",
            |e| between(e, 0).1.x = 1001.0,
            "two points must be finite",
        ),
        (
            "front_shaft",
            |e| *between(e, 0).1 = v(0.0, 0.0, -0.009),
            "at least 1 cm apart",
        ),
        (
            "front_shaft",
            |e| between(e, 0).1.z = 0.8,
            "wrong way round",
        ),
        ("shock", |e| between(e, 1).1.y = -0.43, "wrong way round"),
        (
            "leaf_spring",
            |e| between(e, 0).1.y = -0.125,
            "wrong way round",
        ),
        (
            "leaf_spring",
            |e| *between(e, 0).1 = v(1.0, 0.009, 0.0),
            "wrong way round",
        ),
        (
            "cab",
            |e| e.points[0].place.x = 1001.0,
            "point `mirror_left`: its place and turn",
        ),
        (
            "cab",
            |e| e.points[0].place.x = f64::NAN,
            "point `mirror_left`: its place and turn",
        ),
        (
            "cab",
            |e| e.points[0].turn.x = f64::NAN,
            "point `mirror_left`: its place and turn",
        ),
        (
            "frame",
            |e| point(e, "bed").kind = "tray".into(),
            "no part fits kind `tray`",
        ),
        (
            "cab",
            |e| e.points[0].partner = Some("mirror_left".into()),
            "its own partner",
        ),
        (
            "cab",
            |e| e.points[0].partner = Some("mirror_top".into()),
            "`mirror_top` is not on this part",
        ),
        (
            "frame",
            |e| point(e, "step_left").partner = Some("cab".into()),
            "`cab` is of another kind",
        ),
        (
            "front_axle",
            |e| point(e, "hub_right").partner = None,
            "point `hub_left`: its partner `hub_right` does not name it back",
        ),
        (
            "cab",
            |e| e.job = Job::Tank { fuel: -1.0 },
            "fuel must not be below zero",
        ),
        (
            "cab",
            |e| e.boxes[0].half_extents.x = 11.0,
            "from 2 mm to 20 m",
        ),
    ];
    let good = shipped().entries().to_vec();
    for &(name, fault, why) in cases {
        let mut entries = good.clone();
        let i = position(&entries, name);
        fault(&mut entries[i]);
        let named = entries[i].name.clone();
        match VehicleCatalogue::checked(entries) {
            Err(CatalogueError::Entry { name, fault }) => {
                assert!(
                    name == named && fault.contains(why),
                    "{name}: {fault}, not {why}"
                )
            }
            other => panic!("{name}, {why}: {other:?}"),
        }
    }
}

/// A part changed in place would leave its point with nothing that fits it, so these add one.
#[test]
fn the_check_refuses_a_part_with_nowhere_it_can_work() {
    let good = shipped().entries().to_vec();
    let on_frame = "it must be on an axle, and `frame` has a point of kind `bed`";
    for (like, fits, why) in [
        ("bed", Some("tray"), "no part has a point of kind `tray`"),
        ("wheel", Some("bed"), on_frame),
        ("leaf_spring", Some("bed"), on_frame),
        ("front_shaft", Some("bed"), on_frame),
        ("wheel", None, "it must be on an axle"),
    ] {
        let mut entries = good.clone();
        let mut extra = entries[position(&entries, like)].clone();
        extra.name = "extra".into();
        extra.fits = fits.map(Into::into);
        extra.strength = None;
        entries.push(extra);
        let name = "extra".to_owned();
        let fault = why.to_owned();
        assert_eq!(
            VehicleCatalogue::checked(entries),
            Err(CatalogueError::Entry { name, fault })
        );
    }
}

#[test]
fn the_check_takes_the_limits_themselves() {
    let good = shipped().entries().to_vec();
    let cases: [(&str, Change); 4] = [
        ("cab", |e| e.models[0].scale = 0.001),
        ("cab", |e| e.models[0].scale = 1000.0),
        ("cab", |e| e.models[0].place.x = -1000.0),
        ("front_shaft", |e| {
            e.models[0].moves = Motion::Between {
                axle: DVec3::ZERO,
                body: v(0.0, 0.0, -0.01),
                fit: Fit::Stretched,
            }
        }),
    ];
    for (i, (name, fault)) in cases.into_iter().enumerate() {
        let mut entries = good.clone();
        let at = position(&entries, name);
        fault(&mut entries[at]);
        if let Err(e) = VehicleCatalogue::checked(entries) {
            panic!("case {i}: {e}");
        }
    }
}

#[test]
fn a_catalogue_needs_a_root() {
    let mut entries = shipped().entries().to_vec();
    let frame = position(&entries, "frame");
    entries[frame].fits = Some("bed".into());
    assert_eq!(
        VehicleCatalogue::checked(entries),
        Err(CatalogueError::NoRoot)
    );
}

#[test]
fn a_document_of_another_shape_is_refused() {
    let text = shipped_text();
    let with = |from: &str, to: &str| {
        assert!(text.contains(from), "{from}");
        VehicleCatalogue::from_ron(&text.replacen(from, to, 1)).unwrap_err()
    };
    assert_eq!(
        with("format: 1,", "format: 2,"),
        CatalogueError::Format { found: 2 }
    );
    // A later version is named as one even if this one cannot read its parts.
    assert_eq!(
        with("format: 1,\n    parts: [", "format: 2, parts: [7,"),
        CatalogueError::Format { found: 2 }
    );
    for (from, to) in [
        ("format: 1,", "format: 1, colour: 3,"),
        (
            "display_name: \"Frame\",",
            "display_name: \"Frame\", colour: 3,",
        ),
        ("kind: \"powertrain\",", "kind: \"powertrain\", colour: 3,"),
        (
            "(file: \"models/truck/frame.glb\")",
            "(file: \"models/truck/frame.glb\", colour: 3)",
        ),
        ("turn: (x: 90.0)", "turn: (x: 90.0, w: 1.0)"),
        ("fit: squashed", "fit: squashed, colour: 3"),
    ] {
        match with(from, to) {
            CatalogueError::Parse(e) => assert!(e.contains("Unexpected field"), "{to}: {e}"),
            other => panic!("{to}: {other}"),
        }
    }
}

#[test]
fn a_catalogue_that_does_not_load_says_why_and_where() {
    let root = std::env::temp_dir().join(format!("sounding-catalogue-{}", std::process::id()));
    let dir = root.join("catalogs");
    // A folder in a file's place is there and cannot be read.
    std::fs::create_dir_all(dir.join("folder.ron")).unwrap();
    std::fs::write(dir.join("bad.ron"), "(format: 1, parts: [])").unwrap();
    let load = |id: &str| {
        let e = VehicleCatalogue::load(&root, id).unwrap_err();
        let path = dir.join(format!("{id}.ron"));
        assert!(e.to_string().contains(path.to_str().unwrap()), "{e}");
        (e, path)
    };
    let (missing, folder, bad) = (load("missing"), load("folder"), load("bad"));
    std::fs::remove_dir_all(&root).unwrap();
    assert_eq!(missing.0, CatalogueLoadError::Missing { path: missing.1 });
    assert!(matches!(folder.0, CatalogueLoadError::Io { path, .. } if path == folder.1));
    let error = CatalogueError::NoRoot;
    assert_eq!(bad.0, CatalogueLoadError::Invalid { path: bad.1, error });
}
