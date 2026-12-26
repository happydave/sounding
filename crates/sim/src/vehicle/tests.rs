use super::*;
use crate::breakage::connected_components;
use crate::collision::{
    craft_body_shape, craft_bounding_radius, craft_bounds, craft_collision_shape, CollisionShape,
};
use crate::coupling::{Coupling, HEAVE_ZETA_MIN};
use crate::frame::{FrameId, WorldPos};
use crate::persist::{CraftSubgraph, FormatError, Payload, SavedDocument, WorldPayload};
use crate::powertrain::{MotorTier, PowerSource};
use crate::rover::{assemble_rover, RoverAssembly, Wheel, SUBSTEP_DT};
use crate::shape::{FillMode, Form, ShapedCell};
use crate::terrain::Terrain;
use crate::vessel::VesselRecord;
use crate::voxel::{Device, DeviceKind, Material, Part, PartKind, Voxel};

const GRAVITY: f64 = 9.81;
/// The truck's tyre radius (m).
const TYRE: f64 = 0.45;

const FRAME: u32 = 1;
const ENGINE: u32 = 2;
const TANK: u32 = 3;
const CAB: u32 = 4;
const BED: u32 = 6;
const FRONT_AXLE: u32 = 9;
const REAR_AXLE: u32 = 10;
const FRONT_LEFT: u32 = 11;
const FRONT_RIGHT: u32 = 12;
const REAR_LEFT: u32 = 13;
const REAR_RIGHT: u32 = 14;
const REAR_LEFT_SPRING: u32 = 17;
const FRONT_SHAFT: u32 = 19;
const REAR_SHAFT: u32 = 20;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

fn solid(center: DVec3, half_extents: DVec3) -> BoxShape {
    BoxShape {
        center,
        half_extents,
    }
}

/// A part at the middle of its first box. `on` is the part it is mounted on, and the joint's strength.
fn part(
    id: u32,
    name: &str,
    on: Option<(u32, Option<f64>)>,
    mass: f64,
    boxes: Vec<BoxShape>,
    job: Job,
) -> VehiclePart {
    VehiclePart {
        id,
        name: name.into(),
        mounting: on.map(|(on, strength)| Mounting {
            on,
            point: name.into(),
            strength,
        }),
        place: boxes[0].center,
        turn: DQuat::IDENTITY,
        mirrored: false,
        mass,
        boxes,
        job,
    }
}

/// A craft of the given parts and nothing else.
fn craft_of(vehicle_parts: Vec<VehiclePart>) -> VoxelCraft {
    VoxelCraft {
        vehicle_parts,
        ..VoxelCraft::new(0.1)
    }
}

/// The truck the game ships.
pub(crate) fn shipped_truck() -> VoxelCraft {
    let content = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
    crate::library::load_craft(&content.join("blueprints/truck.json")).unwrap()
}

/// A 2,400 kg four-wheel-drive truck, 22 parts, standing on y = 0. Its front springs are shorter than
/// its rear ones, and each wheel has a shear speed of its own.
pub(crate) fn truck() -> VoxelCraft {
    let bolted = Some((FRAME, Some(2.0e5)));
    let mut parts = vec![
        part(
            FRAME,
            "frame",
            None,
            432.0,
            vec![solid(v(0.0, 0.78, -0.36), v(0.42, 0.10, 2.34))],
            Job::Structure,
        ),
        part(
            ENGINE,
            "engine",
            bolted,
            330.0,
            vec![solid(v(0.0, 1.05, 1.35), v(0.35, 0.30, 0.45))],
            Job::Engine(EngineSpec {
                max_torque: 9600.0,
                top_speed: 850.0,
                thirst: 1.0,
            }),
        ),
        part(
            TANK,
            "tank",
            bolted,
            60.0,
            vec![solid(v(0.60, 0.72, -0.60), v(0.15, 0.15, 0.40))],
            Job::Tank { fuel: 800.0 },
        ),
        part(
            CAB,
            "cab",
            bolted,
            380.0,
            vec![
                solid(v(0.0, 1.30, 0.10), v(0.85, 0.40, 0.75)),
                solid(v(0.0, 2.00, 0.0), v(0.70, 0.30, 0.60)),
            ],
            Job::Structure,
        ),
        part(
            5,
            "front",
            bolted,
            180.0,
            vec![solid(v(0.0, 1.10, 1.40), v(0.80, 0.20, 0.55))],
            Job::Trim,
        ),
        part(
            BED,
            "bed",
            bolted,
            300.0,
            vec![solid(v(0.0, 1.15, -1.70), v(0.85, 0.25, 1.00))],
            Job::Structure,
        ),
        part(
            7,
            "front bumper",
            bolted,
            40.0,
            vec![solid(v(0.0, 0.80, 2.08), v(0.85, 0.10, 0.10))],
            Job::Trim,
        ),
        part(
            8,
            "rear bumper",
            bolted,
            35.0,
            vec![solid(v(0.0, 0.75, -2.80), v(0.85, 0.10, 0.10))],
            Job::Trim,
        ),
        part(
            FRONT_AXLE,
            "front axle",
            bolted,
            110.0,
            vec![solid(v(0.0, TYRE, 1.418), v(0.60, 0.06, 0.06))],
            Job::Axle { steers: true },
        ),
        part(
            REAR_AXLE,
            "rear axle",
            bolted,
            125.0,
            vec![solid(v(0.0, TYRE, -1.60), v(0.60, 0.06, 0.06))],
            Job::Axle { steers: false },
        ),
    ];
    for (n, (axle, z, rest_length)) in [(FRONT_AXLE, 1.418, 0.105), (REAR_AXLE, -1.60, 0.14)]
        .into_iter()
        .enumerate()
    {
        for (side, x) in [1.0, -1.0].into_iter().enumerate() {
            let nth = (2 * n + side) as u32;
            parts.push(part(
                FRONT_LEFT + nth,
                "wheel",
                Some((axle, Some(8.0e4))),
                75.0,
                vec![solid(v(0.8 * x, TYRE, z), v(0.14, TYRE, TYRE))],
                Job::Wheel(WheelSpec {
                    rim_radius: 0.27,
                    tire: TireSpec {
                        profile: 0.18,
                        grip_scale: 1.35,
                        slip_long: 4.5,
                        slip_lat: 3.5,
                        stiffness: 5.0e4,
                    },
                    shear_speed: 18.0 + f64::from(nth),
                }),
            ));
            parts.push(part(
                15 + nth,
                "spring",
                Some((axle, None)),
                12.0,
                vec![solid(v(0.415 * x, 0.60, z), v(0.05, 0.08, 0.30))],
                Job::Spring(SuspensionSpec {
                    rest_length,
                    travel: 0.2,
                    rigid: false,
                }),
            ));
        }
    }
    parts.extend([
        part(
            FRONT_SHAFT,
            "front shaft",
            Some((FRONT_AXLE, None)),
            20.0,
            vec![solid(v(0.0, 0.60, 0.70), v(0.04, 0.04, 0.60))],
            Job::Shaft,
        ),
        part(
            REAR_SHAFT,
            "rear shaft",
            Some((REAR_AXLE, None)),
            20.0,
            vec![solid(v(0.0, 0.60, -0.90), v(0.04, 0.04, 0.65))],
            Job::Shaft,
        ),
        part(
            21,
            "seat",
            Some((CAB, None)),
            10.0,
            vec![solid(v(0.40, 1.20, 0.0), v(0.20, 0.25, 0.20))],
            Job::Trim,
        ),
        part(
            22,
            "seat",
            Some((CAB, None)),
            10.0,
            vec![solid(v(-0.40, 1.20, 0.0), v(0.20, 0.25, 0.20))],
            Job::Trim,
        ),
    ]);
    let mut craft = craft_of(parts);
    craft.normalize_vehicle_parts();
    craft
}

/// The truck with the parts of these ids left off.
fn truck_without(ids: &[u32]) -> VoxelCraft {
    let mut craft = truck();
    craft.vehicle_parts.retain(|p| !ids.contains(&p.id));
    craft
}

/// The truck with one part changed.
fn truck_with(id: u32, change: impl FnOnce(&mut VehiclePart)) -> VoxelCraft {
    let mut craft = truck();
    change(changed(&mut craft, id));
    craft
}

fn changed(craft: &mut VoxelCraft, id: u32) -> &mut VehiclePart {
    let part = craft.vehicle_parts.iter_mut().find(|p| p.id == id);
    part.expect("a part of the truck")
}

fn mass_of(craft: &VoxelCraft) -> (f64, DVec3, glam::DMat3) {
    let mp = craft.mass_properties().expect("a mass");
    (mp.mass, mp.center_of_mass, mp.inertia)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1.0e-9
}

// ---- the check -------------------------------------------------------------------------------------

#[test]
fn the_truck_passes_the_check() {
    assert_eq!(truck().check_vehicle_parts(), Ok(()));
    assert_eq!(VoxelCraft::new(0.5).check_vehicle_parts(), Ok(()));
    let (mass, ..) = mass_of(&truck());
    assert!(close(mass, 2400.0), "{mass} kg");
}

type Change = fn(&mut VehiclePart);

fn engine(p: &mut VehiclePart) -> &mut EngineSpec {
    match &mut p.job {
        Job::Engine(e) => e,
        _ => panic!("not an engine"),
    }
}

fn wheel(p: &mut VehiclePart) -> &mut WheelSpec {
    match &mut p.job {
        Job::Wheel(w) => w,
        _ => panic!("not a wheel"),
    }
}

fn spring(p: &mut VehiclePart) -> &mut SuspensionSpec {
    match &mut p.job {
        Job::Spring(s) => s,
        _ => panic!("not a spring"),
    }
}

fn mounting(p: &mut VehiclePart) -> &mut Mounting {
    p.mounting.as_mut().expect("a mounted part")
}

/// Each number that must be a real one, and above zero or not below it, is refused when it is not.
#[test]
fn the_check_refuses_each_bad_number() {
    const NAN: f64 = f64::NAN;
    const INF: f64 = f64::INFINITY;
    const SPRING: u32 = REAR_LEFT_SPRING;
    let cases: &[(u32, &str, Change)] = &[
        (CAB, "place", |p| p.place.y = NAN),
        (CAB, "place", |p| p.place.y = -1000.1),
        (CAB, "turn", |p| p.turn.x = NAN),
        (CAB, "turn", |p| {
            p.turn = DQuat::from_xyzw(0.0, 0.0, 0.0, 1.00001)
        }),
        (CAB, "mass", |p| p.mass = 0.0),
        (CAB, "mass", |p| p.mass = INF),
        (CAB, "no boxes", |p| p.boxes.clear()),
        (CAB, "a box", |p| p.boxes[1].center.z = NAN),
        (CAB, "a box", |p| p.boxes[1].center.z = 1000.1),
        (CAB, "2 mm", |p| p.boxes[1].half_extents.z = 0.0),
        (CAB, "2 mm", |p| p.boxes[1].half_extents.y = 0.9e-3),
        (CAB, "20 m", |p| p.boxes[1].half_extents.x = 10.1),
        (CAB, "20 m", |p| p.boxes[1].half_extents.x = NAN),
        (CAB, "strength", |p| mounting(p).strength = Some(0.0)),
        (CAB, "strength", |p| mounting(p).strength = Some(NAN)),
        (ENGINE, "top wheel speed", |p| engine(p).top_speed = 0.0),
        (ENGINE, "top wheel speed", |p| engine(p).top_speed = INF),
        (ENGINE, "torque", |p| engine(p).max_torque = -1.0),
        (ENGINE, "torque", |p| engine(p).max_torque = NAN),
        (ENGINE, "thirst", |p| engine(p).thirst = -1.0),
        (ENGINE, "thirst", |p| engine(p).thirst = NAN),
        (TANK, "fuel", |p| p.job = Job::Tank { fuel: -1.0 }),
        (TANK, "fuel", |p| p.job = Job::Tank { fuel: INF }),
        (REAR_LEFT, "rim", |p| wheel(p).rim_radius = 0.0),
        (REAR_LEFT, "profile", |p| wheel(p).tire.profile = 0.0),
        (REAR_LEFT, "grip", |p| wheel(p).tire.grip_scale = 0.0),
        (REAR_LEFT, "tyre rate", |p| wheel(p).tire.stiffness = 0.0),
        (REAR_LEFT, "tyre rate", |p| wheel(p).tire.stiffness = INF),
        (REAR_LEFT, "shear speed", |p| wheel(p).shear_speed = 0.0),
        (REAR_LEFT, "slip", |p| wheel(p).tire.slip_long = -1.0),
        (REAR_LEFT, "slip", |p| wheel(p).tire.slip_lat = -1.0),
        (REAR_LEFT, "slip", |p| wheel(p).tire.slip_lat = NAN),
        (SPRING, "length", |p| spring(p).rest_length = 0.0),
        (SPRING, "length", |p| spring(p).rest_length = NAN),
        (SPRING, "travel", |p| spring(p).travel = -1.0),
        (SPRING, "travel", |p| spring(p).travel = NAN),
    ];
    for (n, &(id, fault, change)) in cases.iter().enumerate() {
        let craft = truck_with(id, change);
        let name = &craft.vehicle_part(id).expect("the part").name;
        let refusal = craft.check_vehicle_parts().expect_err(fault);
        assert!(
            refusal.contains(&format!("part {id} ({name})")) && refusal.contains(fault),
            "case {n}: wanted part {id} ({name}) and '{fault}', got: {refusal}"
        );
    }
}

/// The numbers that may be zero are taken at zero, a joint may have no strength of its own, and the
/// limits on a place and a box's size are taken themselves.
#[test]
fn the_check_takes_zero_where_zero_means_something() {
    let mut craft = truck();
    let e = engine(changed(&mut craft, ENGINE));
    (e.max_torque, e.thirst) = (0.0, 0.0);
    changed(&mut craft, TANK).job = Job::Tank { fuel: 0.0 };
    let w = wheel(changed(&mut craft, REAR_LEFT));
    (w.tire.slip_long, w.tire.slip_lat) = (0.0, 0.0);
    spring(changed(&mut craft, REAR_LEFT_SPRING)).travel = 0.0;
    let cab = changed(&mut craft, CAB);
    mounting(cab).strength = None;
    cab.place.x = 1000.0;
    cab.boxes[0].half_extents = v(1.0e-3, 10.0, 10.0);
    assert_eq!(craft.check_vehicle_parts(), Ok(()));
}

#[test]
fn the_check_refuses_each_bad_tree() {
    let cases: &[(u32, &str, &str, Change)] = &[
        (BED, "part 4 (bed)", "used twice", |p| p.id = CAB),
        (CAB, "part 4 (cab)", "not there", |p| mounting(p).on = 99),
        (CAB, "part 4 (cab)", "second root", |p| p.mounting = None),
        (FRAME, "part 1 (frame)", "loop", |p| {
            p.mounting = Some(Mounting {
                on: CAB,
                point: "cab".into(),
                strength: None,
            })
        }),
        (REAR_LEFT, "part 13 (wheel)", "axle", |p| {
            mounting(p).on = FRAME
        }),
        (REAR_LEFT_SPRING, "part 17 (spring)", "axle", |p| {
            mounting(p).on = FRAME
        }),
        (FRONT_SHAFT, "part 19 (front shaft)", "axle", |p| {
            mounting(p).on = FRAME
        }),
    ];
    for &(id, named, fault, change) in cases {
        let refusal = truck_with(id, change)
            .check_vehicle_parts()
            .expect_err(fault);
        assert!(
            refusal.contains(named) && refusal.contains(fault),
            "wanted '{named}' and '{fault}', got: {refusal}"
        );
    }
    // A lone wheel is its own root, so it is on no axle.
    let mut lone = craft_of(vec![truck().vehicle_part(REAR_LEFT).unwrap().clone()]);
    lone.vehicle_parts[0].mounting = None;
    let refusal = lone.check_vehicle_parts().expect_err("a wheel for a root");
    assert!(refusal.contains("part 13 (wheel)") && refusal.contains("axle"));
}

/// A loop is refused, and the functions that walk the tree come back from one.
#[test]
fn a_loop_is_refused_and_does_not_hang_the_walk() {
    let mut pair = truck();
    mounting(changed(&mut pair, CAB)).on = BED;
    mounting(changed(&mut pair, BED)).on = CAB;
    let itself = truck_with(BED, |p| mounting(p).on = BED);
    for (craft, named, on_the_cab) in [
        (&pair, "part 4 (cab)", vec![CAB, BED, 21, 22]),
        (&itself, "part 6 (bed)", vec![CAB, 21, 22]),
    ] {
        let refusal = craft.check_vehicle_parts().expect_err("a loop");
        assert!(
            refusal.contains(named) && refusal.contains("loop"),
            "{refusal}"
        );
        assert_eq!(craft.vehicle_subtree(CAB), on_the_cab);
        assert_eq!(craft.vehicle_root().map(|p| p.id), Some(FRAME));
    }
    assert_eq!(itself.vehicle_subtree(BED), [BED]);

    // No part is a root here.
    let rootless = truck_with(FRAME, |p| {
        p.mounting = Some(Mounting {
            on: CAB,
            point: String::new(),
            strength: None,
        });
    });
    assert!(rootless.vehicle_root().is_none());
    assert_eq!(rootless.vehicle_subtree(FRAME).len(), 22);
}

#[test]
fn a_subtree_is_a_part_and_all_that_hangs_from_it() {
    let craft = truck();
    assert_eq!(
        craft.vehicle_part(CAB).map(|p| p.name.as_str()),
        Some("cab")
    );
    assert!(craft.vehicle_part(99).is_none());
    assert_eq!(craft.vehicle_subtree(REAR_AXLE), [10, 13, 14, 17, 18, 20]);
    assert_eq!(craft.vehicle_subtree(BED), [BED]);
    assert_eq!(craft.vehicle_subtree(FRAME).len(), 22);
    assert!(craft.vehicle_subtree(99).is_empty());
}

// ---- saving ----------------------------------------------------------------------------------------

fn at_origin() -> WorldPos {
    WorldPos {
        frame: FrameId::CENTRAL_BODY,
        pos: DVec3::ZERO,
    }
}

fn subgraph(craft: VoxelCraft) -> CraftSubgraph {
    CraftSubgraph::new("truck", "Truck", at_origin(), craft)
}

fn vessel(craft: VoxelCraft) -> VesselRecord {
    let site = WorldPos {
        pos: v(0.0, 6.36e6, 0.0),
        ..at_origin()
    };
    VesselRecord::from_surface("v-1", "Truck", "peer", 0.0, site, subgraph(craft))
}

fn load(payload: Payload) -> Result<SavedDocument, FormatError> {
    SavedDocument::from_json(&SavedDocument::new(payload).to_json().expect("writes"))
}

fn loaded_craft(craft: VoxelCraft) -> VoxelCraft {
    match load(Payload::Craft(subgraph(craft)))
        .expect("loads")
        .payload
    {
        Payload::Craft(c) => c.craft,
        _ => panic!("a craft document"),
    }
}

#[test]
fn a_truck_loads_as_it_was_saved() {
    let mut craft = truck();
    let cab = changed(&mut craft, CAB);
    cab.mirrored = true;
    cab.turn = DQuat::from_rotation_y(0.3);
    let first = SavedDocument::new(Payload::Craft(subgraph(craft.clone())))
        .to_json()
        .expect("writes");
    let read = SavedDocument::from_json(&first).expect("loads");
    assert_eq!(read.to_json().expect("writes"), first);
    assert_eq!(loaded_craft(craft.clone()), craft);
}

#[test]
fn a_craft_without_vehicle_parts_writes_no_key_for_them() {
    let json = SavedDocument::new(Payload::Craft(subgraph(VoxelCraft::new(0.5))))
        .to_json()
        .expect("writes");
    assert!(!json.contains("vehicle_parts"), "{json}");
}

/// Every kind of document that holds a craft sorts its vehicle parts and refuses a bad set, naming the
/// part. The flown craft of a world save is in the director's tests.
#[test]
fn every_craft_in_a_document_is_sorted_and_checked() {
    type Wrap = fn(VoxelCraft) -> Payload;
    type Unwrap = fn(Payload) -> VoxelCraft;
    let kinds: [(&str, Wrap, Unwrap); 5] = [
        (
            "craft",
            |c| Payload::Craft(subgraph(c)),
            |p| match p {
                Payload::Craft(c) => c.craft,
                _ => unreachable!(),
            },
        ),
        (
            "subassembly",
            |c| Payload::Subassembly(subgraph(c)),
            |p| match p {
                Payload::Subassembly(c) => c.craft,
                _ => unreachable!(),
            },
        ),
        (
            "blueprint",
            |c| Payload::Blueprint(subgraph(c)),
            |p| match p {
                Payload::Blueprint(c) => c.craft,
                _ => unreachable!(),
            },
        ),
        (
            "vessel",
            |c| Payload::VesselRecord(vessel(c)),
            |p| match p {
                Payload::VesselRecord(r) => r.structure.craft,
                _ => unreachable!(),
            },
        ),
        (
            "world save",
            |c| {
                Payload::WorldSave(WorldPayload {
                    vessels: vec![vessel(VoxelCraft::new(0.5)), vessel(c)],
                    scenario: None,
                })
            },
            |p| match p {
                Payload::WorldSave(mut w) => w.vessels.remove(1).structure.craft,
                _ => unreachable!(),
            },
        ),
    ];
    for (kind, wrap, unwrap) in kinds {
        let mut shuffled = truck();
        shuffled.vehicle_parts.reverse();
        let read = load(wrap(shuffled)).unwrap_or_else(|e| panic!("{kind}: {e:?}"));
        assert_eq!(unwrap(read.payload), truck(), "{kind}: sorted, none lost");

        // Dropping the repeat instead of refusing it would lose a part without a word.
        let twice = truck_with(BED, |p| p.id = CAB);
        match load(wrap(twice)) {
            Err(FormatError::Malformed(why)) => {
                assert!(
                    why.contains("vehicle part 4") && why.contains("used twice"),
                    "{kind}: {why}"
                );
            }
            other => panic!("{kind}: a repeated id gave {other:?}"),
        }
    }
}

/// A version 2 document takes another path through the loader, and is checked there too.
#[test]
fn an_older_document_is_checked() {
    let written = |craft: VoxelCraft| {
        let now = SavedDocument::new(Payload::Craft(subgraph(craft)));
        let json = now.to_json().expect("writes");
        let version = format!("\"format_version\": {}", crate::persist::FORMAT_VERSION);
        assert_eq!(json.matches(&version).count(), 1);
        json.replace(&version, "\"format_version\": 2")
    };
    let mut shuffled = truck();
    shuffled.vehicle_parts.reverse();
    let read = SavedDocument::from_json(&written(shuffled)).expect("loads");
    assert!(matches!(read.payload, Payload::Craft(c) if c.craft == truck()));
    let twice = truck_with(BED, |p| p.id = CAB);
    match SavedDocument::from_json(&written(twice)) {
        Err(FormatError::Malformed(why)) => assert!(why.contains("used twice"), "{why}"),
        other => panic!("a repeated id gave {other:?}"),
    }
}

// ---- mass ------------------------------------------------------------------------------------------

fn block(id: u32, on: Option<u32>, mass: f64, boxes: Vec<BoxShape>) -> VehiclePart {
    part(
        id,
        "block",
        on.map(|on| (on, None)),
        mass,
        boxes,
        Job::Structure,
    )
}

#[test]
fn a_part_resists_turning_as_a_solid_box() {
    let craft = craft_of(vec![block(
        1,
        None,
        12.0,
        vec![solid(v(3.0, 0.0, 0.0), v(1.0, 0.5, 0.25))],
    )]);
    let (mass, com, inertia) = mass_of(&craft);
    assert!(close(mass, 12.0) && com.distance(v(3.0, 0.0, 0.0)) < 1.0e-12);
    let wanted = glam::DMat3::from_diagonal(v(1.25, 4.25, 5.0));
    assert!(inertia.abs_diff_eq(wanted, 1.0e-9), "{inertia}");
}

/// Two boxes, 1 m³ at the origin and 2 m³ centred 2 m along x, 3 kg between them: 1 kg and 2 kg.
/// Centre: 2·2/3 = 4/3. About x: 1/6 + 1/3 = 1/2. About y and z: 1/6 + 5/6 for the boxes themselves,
/// and 1·(4/3)² + 2·(2/3)² = 8/3 for their distances from the centre, 11/3 in all.
#[test]
fn a_parts_mass_is_shared_by_volume() {
    let small = solid(DVec3::ZERO, DVec3::splat(0.5));
    let large = solid(v(2.0, 0.0, 0.0), v(1.0, 0.5, 0.5));
    let one = craft_of(vec![block(1, None, 3.0, vec![small, large])]);
    let two = craft_of(vec![
        block(1, None, 1.0, vec![small]),
        block(2, Some(1), 2.0, vec![large]),
    ]);
    for craft in [one, two] {
        let (mass, com, inertia) = mass_of(&craft);
        assert!(close(mass, 3.0));
        assert!(com.distance(v(4.0 / 3.0, 0.0, 0.0)) < 1.0e-9, "{com}");
        let wanted = glam::DMat3::from_diagonal(v(0.5, 11.0 / 3.0, 11.0 / 3.0));
        assert!(inertia.abs_diff_eq(wanted, 1.0e-9), "{inertia}");
    }
}

/// Two 1 m cubes of 2 kg at ±(1, 2, 3), so the centre is at the origin. Each cube's own inertia is
/// 2·(1 + 1)/12 = 1/3 about each axis. About x: 2·(1/3 + 2·(4 + 9)) = 2/3 + 52, about y 2/3 + 40, about
/// z 2/3 + 20. Off the diagonal: −2·2·1·2 = −8 for xy, −12 for xz and −24 for yz.
#[test]
fn boxes_off_every_axis_couple_the_turns() {
    let cube = |side: f64| solid(side * v(1.0, 2.0, 3.0), DVec3::splat(0.5));
    let craft = craft_of(vec![block(1, None, 4.0, vec![cube(1.0), cube(-1.0)])]);
    let (_, com, inertia) = mass_of(&craft);
    assert!(com.length() < 1.0e-12);
    let own = 2.0 / 3.0;
    let wanted = glam::DMat3::from_cols(
        v(own + 52.0, -8.0, -12.0),
        v(-8.0, own + 40.0, -24.0),
        v(-12.0, -24.0, own + 20.0),
    );
    assert!(inertia.abs_diff_eq(wanted, 1.0e-9), "{inertia}");
}

/// A craft that was never checked, with boxes of no size or of a size past measuring, still has a mass,
/// and its ground points end.
#[test]
fn unchecked_boxes_do_no_harm() {
    for half in [0.0, 1.0e-120, 1.0e120, 1.0e300] {
        let sized = |x: f64| solid(v(x, 0.0, 0.0), DVec3::splat(half));
        let craft = craft_of(vec![block(1, None, 6.0, vec![sized(1.0), sized(3.0)])]);
        assert!(craft.check_vehicle_parts().is_err());
        let mp = craft.mass_properties().expect("a mass");
        assert!(close(mp.mass, 6.0), "half-size {half}: {} kg", mp.mass);
        assert!(close(mp.center_of_mass.x, 2.0), "half-size {half}");
        assert!(ground_points(&craft, mp.center_of_mass, 96).len() <= 96);
        // The largest box that passes has 41 points along each side.
        assert!(face_grid(&sized(0.0)).len() <= 41_usize.pow(3) - 39_usize.pow(3));
    }
}

// ---- shape -----------------------------------------------------------------------------------------

fn boxes_of(shape: CollisionShape) -> Vec<BoxShape> {
    match shape {
        CollisionShape::CuboidCompound(boxes) | CollisionShape::Compound { boxes, .. } => boxes,
        other => panic!("not a compound: {other:?}"),
    }
}

#[test]
fn the_body_is_the_whole_shape_less_the_wheels() {
    let mut craft = truck();
    // With a shaped cell too, the shape is built another way.
    for shaped in [false, true] {
        if shaped {
            let cell = IVec3::new(0, 30, 0);
            craft.voxels.push(Voxel {
                cell,
                material: Material::ALUMINIUM,
            });
            craft.set_shape(ShapedCell {
                cell,
                form: Form::Wedge,
                orientation: 0,
                fill: FillMode::Solid,
            });
        }
        let mut body = boxes_of(craft_body_shape(&craft));
        let part_boxes = |wheels: bool| -> Vec<BoxShape> {
            let chosen = craft
                .vehicle_parts
                .iter()
                .filter(|p| p.is_wheel() == wheels);
            chosen.flat_map(|p| p.boxes.clone()).collect()
        };
        assert_eq!(body, part_boxes(false), "shaped {shaped}");
        body.extend(part_boxes(true));
        let whole = boxes_of(craft_collision_shape(&craft));
        assert_eq!(whole.len(), body.len());
        assert!(body.iter().all(|b| whole.contains(b)), "shaped {shaped}");
    }
}

#[test]
fn the_bounds_reach_the_parts() {
    let craft = truck();
    let bounds = craft_bounds(&craft).expect("bounds");
    let reaches = |a: DVec3, b: DVec3| a.distance(b) < 1.0e-9;
    assert!(reaches(bounds.aabb_min, v(-0.94, 0.0, -2.90)), "{bounds:?}");
    assert!(reaches(bounds.aabb_max, v(0.94, 2.30, 2.18)), "{bounds:?}");

    let (_, com, _) = mass_of(&craft);
    let farthest = craft
        .vehicle_parts
        .iter()
        .flat_map(|p| p.boxes.iter().flat_map(corners))
        .map(|c| c.distance(com))
        .fold(0.0, f64::max);
    let radius = craft_bounding_radius(&craft).expect("a radius");
    assert!(close(radius, farthest), "{radius} against {farthest}");
}

fn corners(b: &BoxShape) -> impl Iterator<Item = DVec3> + '_ {
    (0..8).map(|n| {
        let side = |bit: i32| if n & bit == 0 { -1.0 } else { 1.0 };
        b.center + b.half_extents * v(side(1), side(2), side(4))
    })
}

// ---- breaking --------------------------------------------------------------------------------------

fn voxel(x: i32, y: i32, z: i32) -> Voxel {
    Voxel {
        cell: IVec3::new(x, y, z),
        material: Material::ALUMINIUM,
    }
}

#[test]
fn the_vehicle_parts_stay_with_the_piece_nearest_their_root() {
    let whole = HashSet::new();
    let alone = truck();
    assert_eq!(
        connected_components(&alone, &whole),
        std::slice::from_ref(&alone)
    );

    let mut one_piece = truck();
    one_piece.voxels = vec![voxel(0, 40, 0), voxel(0, 41, 0)];
    assert_eq!(
        connected_components(&one_piece, &whole),
        [one_piece.clone()]
    );

    // The frame is at y 0.78, z −0.36: the second piece is the nearer.
    let mut two_pieces = truck();
    two_pieces.voxels = vec![voxel(0, 40, 0), voxel(0, 30, 0)];
    let pieces = connected_components(&two_pieces, &whole);
    assert_eq!(pieces.len(), 2);
    let holds: Vec<(i32, usize)> = pieces
        .iter()
        .map(|c| (c.voxels[0].cell.y, c.vehicle_parts.len()))
        .collect();
    assert_eq!(holds, [(40, 0), (30, 22)]);

    // Equally near: the first in the store.
    let mut equal = truck_with(FRAME, |p| p.place = v(0.25, 17.5, 0.25));
    equal.cell_size = 0.5;
    equal.voxels = vec![voxel(0, 39, 0), voxel(0, 30, 0)];
    let pieces = connected_components(&equal, &whole);
    assert_eq!(pieces[0].voxels[0].cell.y, 39);
    assert_eq!(
        (pieces[0].vehicle_parts.len(), pieces[1].vehicle_parts.len()),
        (22, 0)
    );

    // A panel nearer than any voxel does not count.
    let mut skinned = one_piece.clone();
    skinned.set_face_panel(IVec3::new(0, 10, 0), IVec3::Y, Some(Material::ALUMINIUM));
    let pieces = connected_components(&skinned, &whole);
    assert_eq!(pieces.len(), 2);
    for piece in pieces {
        let wanted = if piece.voxels.is_empty() { 0 } else { 22 };
        assert_eq!(piece.vehicle_parts.len(), wanted);
    }

    // Panels when there are no voxels, and the lowest id when there is no root.
    let mut plated = truck_with(FRAME, |p| {
        p.mounting = Some(Mounting {
            on: CAB,
            point: String::new(),
            strength: None,
        });
    });
    plated.set_face_panel(IVec3::new(0, 40, 0), IVec3::Y, Some(Material::ALUMINIUM));
    plated.set_face_panel(IVec3::new(0, 30, 0), IVec3::Y, Some(Material::ALUMINIUM));
    let pieces = connected_components(&plated, &whole);
    let holds: Vec<(i32, usize)> = pieces
        .iter()
        .map(|c| (c.face_panels[0].cell.y, c.vehicle_parts.len()))
        .collect();
    assert_eq!(holds.len(), 2);
    assert!(
        holds.contains(&(30, 22)) && holds.contains(&(40, 0)),
        "{holds:?}"
    );
}

// ---- assembly --------------------------------------------------------------------------------------

fn flat() -> Terrain {
    Terrain {
        amplitude: 0.0,
        ..Default::default()
    }
}

/// The craft assembled and set on flat ground as it is drawn, with its centre of mass.
fn standing(craft: &VoxelCraft) -> (RoverAssembly, DVec3) {
    let (_, com, _) = mass_of(craft);
    let assembly = assemble_rover(craft, com, GRAVITY).expect("wheels make a rover");
    (assembly, com)
}

/// The parts the wheels at these places in the list came from.
fn parts_at(assembly: &RoverAssembly, wheels: &[usize]) -> Vec<Option<u32>> {
    wheels.iter().map(|&i| assembly.wheel_parts[i]).collect()
}

#[test]
fn each_wheel_does_what_its_axle_and_part_say() {
    let mut craft = truck_without(&[REAR_LEFT_SPRING]);
    // A station's wheel comes before the parts' wheels, and a voxel too weak to hold a wheel, beside
    // one of them, does not set its shear speed.
    let mount = v(0.0, 0.6, 0.0);
    let on_station = |mass, kind| Part {
        mount,
        mass,
        kind,
        station: Some(0),
    };
    let rim = RimSpec {
        radius: 0.27,
        drive: false,
        steer: false,
    };
    craft.parts = vec![
        on_station(40.0, PartKind::Rim(rim)),
        on_station(35.0, PartKind::Tire(TireSpec::new(0.18))),
    ];
    craft.voxels.push(Voxel {
        cell: IVec3::new(8, 6, 14),
        material: Material::ABLATOR,
    });
    // The order the parts are stored in does not matter.
    craft.vehicle_parts.reverse();

    let (a, _) = standing(&craft);
    let wanted = [
        None,
        Some(FRONT_LEFT),
        Some(FRONT_RIGHT),
        Some(REAR_LEFT),
        Some(REAR_RIGHT),
    ];
    assert_eq!(a.wheel_parts, wanted);
    assert_eq!(parts_at(&a, &a.steer), wanted[1..3]);
    assert_eq!(parts_at(&a, &a.drive), wanted[1..]);
    for (w, id) in a.rover.wheels.iter().zip(&a.wheel_parts).skip(1) {
        let id = id.expect("a part's wheel");
        assert!(
            close(w.shear_speed, 18.0 + f64::from(id - FRONT_LEFT)),
            "wheel {id}"
        );
        assert_eq!(w.rigid_suspension, id == REAR_LEFT, "wheel {id}");
        assert!(
            close(w.radius, TYRE) && close(w.rim_radius, 0.27),
            "wheel {id}"
        );
        let rest = match id {
            FRONT_LEFT | FRONT_RIGHT => 0.105,
            // With no spring, the strut a station without one gets.
            REAR_LEFT => 0.3 * TYRE,
            _ => 0.14,
        };
        assert!(close(w.rest_length, rest), "wheel {id}: {}", w.rest_length);
    }
}

/// A wheel's unsprung mass is its part's, where the corner's share of the weight allows it.
#[test]
fn a_wheels_unsprung_mass_is_its_parts() {
    let (a, _) = standing(&truck_with(REAR_LEFT, |p| p.mass = 60.0));
    let unsprung: Vec<f64> = a.rover.wheels.iter().map(|w| w.unsprung_mass).collect();
    assert_eq!(unsprung, [75.0, 75.0, 60.0, 75.0]);
}

/// The first spring by id on the wheel's own side is its suspension, and the middle counts as left.
#[test]
fn a_wheel_takes_the_first_spring_on_its_side() {
    let mut craft = truck();
    let mut second = craft.vehicle_part(REAR_LEFT_SPRING).unwrap().clone();
    second.id = 30;
    spring(&mut second).rest_length = 0.3;
    craft.vehicle_parts.insert(0, second);
    changed(&mut craft, REAR_LEFT_SPRING).place.x = 0.0;
    let rest = |craft: &VoxelCraft| {
        let (a, _) = standing(craft);
        [2, 3].map(|i| a.rover.wheels[i].rest_length)
    };
    assert_eq!(rest(&craft), [0.14, 0.14]);
    changed(&mut craft, REAR_LEFT_SPRING).place.x = -0.1;
    changed(&mut craft, 18).place.x = 0.4;
    assert_eq!(
        rest(&craft),
        [0.14, 0.14],
        "18 is on the left now, before 30"
    );
    craft.vehicle_parts.retain(|p| p.id != 18);
    assert_eq!(rest(&craft), [0.3, 0.14], "30 is the only one on the left");

    // Left and right are of the axle, wherever it is.
    let mut aside = truck();
    for p in &mut aside.vehicle_parts {
        p.place.x += 5.0;
        p.boxes.iter_mut().for_each(|b| b.center.x += 5.0);
    }
    spring(changed(&mut aside, REAR_LEFT_SPRING)).rest_length = 0.3;
    assert_eq!(rest(&aside), [0.3, 0.14]);
}

#[test]
fn a_wheels_obstacle_box_is_centred_on_its_part() {
    for craft in [truck(), truck_without(&[15, 16, 17, 18])] {
        let (a, com) = standing(&craft);
        let boxes = a.rover.wheel_collider_boxes(com);
        assert_eq!(boxes.len(), 4);
        for (i, b) in boxes.iter().enumerate() {
            let place = craft.vehicle_part(a.wheel_parts[i].unwrap()).unwrap().place;
            assert!(b.center.distance(place) < 1.0e-3, "wheel {i}: {}", b.center);
            // A hit 3 cm from the tread's lowest point is on the tyre, and one just above it is not.
            let site = |y: f64| a.rover.classify_contact_site(place + v(0.0, y, 0.0), com);
            let tyre = crate::rover::ContactSite::Tire(i);
            assert_eq!(site(0.03 - TYRE), tyre, "wheel {i}");
            assert_ne!(site(0.03 + TYRE), tyre, "wheel {i}");
        }
    }
}

/// Set down as it is drawn, the truck stays: its springs were sized to hold it there.
#[test]
fn a_truck_stands_as_it_is_drawn() {
    let ground = flat();
    for (label, craft) in [
        ("on springs", truck()),
        ("without springs", truck_without(&[15, 16, 17, 18])),
    ] {
        let (mut a, com) = standing(&craft);
        let hub = |w: &Wheel| w.mount - DVec3::Y * w.axle_drop + com;
        let place = |a: &RoverAssembly, i: usize| {
            let part = craft.vehicle_part(a.wheel_parts[i].expect("a part"));
            part.expect("in the craft").place
        };
        for (i, w) in a.rover.wheels.iter().enumerate() {
            let off = hub(w).distance(place(&a, i));
            assert!(off < 1.0e-9, "{label}: wheel {i} starts {off} m off");
        }
        for _ in 0..(2.0 / SUBSTEP_DT) as usize {
            a.rover.step(&ground, SUBSTEP_DT);
            assert!(a.rover.hull_penetration <= 0.0, "{label}: the body touches");
        }
        let body = &a.rover.body;
        for (i, w) in a.rover.wheels.iter().enumerate() {
            assert!(w.tire_contact, "{label}: wheel {i} carries no load");
            let off = hub(w).distance(place(&a, i));
            assert!(
                off < 0.01,
                "{label}: wheel {i} is {off:.4} m from its place"
            );
            let at = body.position + body.orientation * (hub(w) - com);
            let sunk = TYRE - (at.y - ground.height(at.x, at.z));
            assert!(
                (0.0..0.01).contains(&sunk),
                "{label}: wheel {i} sinks {sunk:.4} m"
            );
        }
    }
}

/// How far the craft goes in three seconds at full throttle from where it stands (m).
fn driven(craft: &VoxelCraft) -> f64 {
    let ground = flat();
    let (mut a, com) = standing(craft);
    for _ in 0..(3.0 / SUBSTEP_DT) as usize {
        let torque = a.powertrain.drive_torque(1.0, SUBSTEP_DT);
        for &i in &a.drive {
            a.rover.wheels[i].drive_torque = torque;
        }
        a.rover.step(&ground, SUBSTEP_DT);
    }
    let moved = a.rover.body.position - com;
    assert!(moved.is_finite());
    moved.z
}

#[test]
fn a_truck_needs_its_engine_its_fuel_and_a_shaft() {
    let far = driven(&truck());
    assert!(far > 5.0, "the whole truck went {far:.2} m");
    for (missing, ids) in [
        ("engine", &[ENGINE][..]),
        ("tank", &[TANK]),
        ("shafts", &[FRONT_SHAFT, REAR_SHAFT]),
    ] {
        let went = driven(&truck_without(ids));
        assert!(
            went.abs() < 0.1,
            "without its {missing} it went {went:.2} m"
        );
    }
}

#[test]
fn what_is_left_off_is_absent() {
    let (a, _) = standing(&truck_without(&[FRONT_SHAFT]));
    assert_eq!(parts_at(&a, &a.drive), [Some(REAR_LEFT), Some(REAR_RIGHT)]);
    let (a, _) = standing(&truck_without(&[FRONT_RIGHT]));
    assert_eq!(
        a.wheel_parts,
        [Some(FRONT_LEFT), Some(REAR_LEFT), Some(REAR_RIGHT)]
    );
    // A wheel that is not on an axle is skipped, as the check would have refused it.
    let (a, _) = standing(&truck_with(FRONT_RIGHT, |p| mounting(p).on = FRAME));
    assert_eq!(
        a.wheel_parts,
        [Some(FRONT_LEFT), Some(REAR_LEFT), Some(REAR_RIGHT)]
    );
    let none = truck_without(&[FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT]);
    assert!(assemble_rover(&none, DVec3::ZERO, GRAVITY).is_none());
}

/// Seconds of full throttle until the drive gives nothing.
fn runs_for(craft: &VoxelCraft) -> f64 {
    let mut train = standing(craft).0.powertrain;
    let mut steps = 0;
    while train.drive_torque(1.0, 0.01) > 0.0 {
        steps += 1;
        assert!(steps < 100_000, "it never runs dry");
    }
    f64::from(steps) * 0.01
}

#[test]
fn fuel_and_thirst_set_how_long_it_runs() {
    let fuel = |fuel| truck_with(TANK, |p| p.job = Job::Tank { fuel });
    let once = runs_for(&truck());
    // 800 units at 0.004 a N·m·s, from four wheels at 9600 N·m.
    assert!(
        (once - 800.0 / (4.0 * 9600.0 * 0.004)).abs() < 0.02,
        "{once} s"
    );
    assert!((runs_for(&fuel(1600.0)) - 2.0 * once).abs() < 0.03);
    assert!((runs_for(&truck_with(ENGINE, |p| engine(p).thirst = 2.0)) - 0.5 * once).abs() < 0.03);
    assert_eq!(runs_for(&fuel(0.0)), 0.0);
    // An engine that burns nothing still needs a tank with something in it.
    let mut frugal = fuel(0.0);
    engine(changed(&mut frugal, ENGINE)).thirst = 0.0;
    assert_eq!(runs_for(&frugal), 0.0);
}

#[test]
fn engines_and_fuel_add_up_across_parts_and_devices() {
    let mut craft = truck();
    let mut second = craft.vehicle_part(ENGINE).unwrap().clone();
    second.id = 30;
    *engine(&mut second) = EngineSpec {
        max_torque: 1000.0,
        top_speed: 100.0,
        thirst: 3.0,
    };
    // Stored first, but not the first by id.
    craft.vehicle_parts.insert(0, second);
    let train = |c: &VoxelCraft| standing(c).0.powertrain;
    assert!(close(train(&craft).max_torque, 10_600.0));
    assert!(close(train(&craft).top_speed, 850.0));
    assert!(close(
        train(&craft).consumption,
        train(&truck()).consumption
    ));
    let (a, _) = standing(&craft);
    assert!(a.rover.wheels.iter().all(|w| close(w.max_spin, 850.0)));

    let cell = IVec3::new(0, 8, 0);
    craft.devices = vec![
        Device::engine(cell, MotorTier::Heavy),
        Device::structural(cell, 5.0, DeviceKind::Tank),
    ];
    let both = train(&craft);
    assert!(close(both.max_torque, 16_600.0), "{}", both.max_torque);
    assert!(close(both.top_speed, 850.0));
    assert!(close(both.reservoir.amount, 1600.0));
    // An engine device with no motor counts as the default for the craft's mass.
    craft.devices[0].motor = None;
    let (mass, ..) = mass_of(&craft);
    let default = crate::powertrain::DRIVE_TORQUE_PER_KG * mass;
    assert!(close(train(&craft).max_torque, 10_600.0 + default));

    // Devices alone, on wheels that are parts, drive as they do in any craft.
    let mut devices_only = truck_without(&[ENGINE, TANK]);
    for motor in [Some(MotorTier::Economy), None] {
        devices_only.devices = craft.devices.clone();
        devices_only.devices[0].motor = motor;
        let (mass, ..) = mass_of(&devices_only);
        let wanted = crate::powertrain::build_powertrain(motor, 1, 1, 0, 0, mass, 4);
        assert_eq!(format!("{:?}", train(&devices_only)), format!("{wanted:?}"));
    }
}

#[test]
fn a_battery_drives_only_what_cannot_burn_fuel() {
    let battery = |mut craft: VoxelCraft| {
        let cell = IVec3::new(0, 8, 0);
        craft.devices = vec![Device::structural(cell, 5.0, DeviceKind::Battery)];
        standing(&craft).0.powertrain
    };
    assert_eq!(battery(truck()).source, PowerSource::Combustion);
    let dry = battery(truck_without(&[TANK]));
    assert_eq!(dry.source, PowerSource::Electric { solar_per_s: 0.0 });
    assert!(close(dry.max_torque, 9600.0) && close(dry.reservoir.amount, 300.0));
    assert!(close(dry.top_speed, 850.0));

    // With no engine part it is the battery drive that any craft of its mass and devices gets.
    let cell = IVec3::new(0, 8, 0);
    let mut craft = truck_without(&[ENGINE]);
    craft.devices = vec![Device::structural(cell, 5.0, DeviceKind::Battery); 2];
    craft.parts = vec![Part {
        mount: v(0.0, 2.4, 0.0),
        mass: 5.0,
        kind: PartKind::SolarPanel,
        station: None,
    }];
    for motor in [None, Some(MotorTier::Economy)] {
        if let Some(motor) = motor {
            craft.devices.push(Device::engine(cell, motor));
            // No fuel, or the motor would burn it.
            changed(&mut craft, TANK).job = Job::Structure;
        }
        let (mass, ..) = mass_of(&craft);
        let engines = usize::from(motor.is_some());
        let wanted = crate::powertrain::build_powertrain(motor, engines, 0, 2, 1, mass, 4);
        let got = standing(&craft).0.powertrain;
        assert_eq!(format!("{got:?}"), format!("{wanted:?}"));
        assert!(matches!(got.source, PowerSource::Electric { solar_per_s } if solar_per_s > 0.0));
    }
}

// ---- ground points ---------------------------------------------------------------------------------

fn body_boxes(craft: &VoxelCraft) -> Vec<BoxShape> {
    boxes_of(craft_body_shape(craft))
}

/// How far outside a box a point is on the axis where it is farthest out; negative inside.
fn outside(p: DVec3, b: &BoxShape) -> f64 {
    ((p - b.center).abs() - b.half_extents).max_element()
}

#[test]
fn the_ground_points_cover_the_body() {
    let craft = truck();
    let (_, com, _) = mass_of(&craft);
    let points: Vec<DVec3> = ground_points(&craft, com, 96)
        .into_iter()
        .map(|p| p + com)
        .collect();
    let (a, _) = standing(&craft);
    assert_eq!((points.len(), a.rover.hull_point_count()), (96, 96));

    let boxes = body_boxes(&craft);
    for &p in &points {
        assert!(
            boxes.iter().any(|b| outside(p, b).abs() < 1.0e-9),
            "{p} is on no box"
        );
        let buried = boxes
            .iter()
            .map(|b| -outside(p, b))
            .fold(f64::MIN, f64::max);
        assert!(buried <= BURIED + 1.0e-9, "{p} is {buried} m inside a box");
    }

    // Under each third of the frame, a point at its underside or on what hangs below it.
    let frame = boxes[0];
    let under: Vec<f64> = points
        .iter()
        .filter(|p| p.y < 0.68 + 1.0e-9 && p.x.abs() <= frame.half_extents.x + 1.0e-9)
        .map(|p| (p.z - frame.center.z) / frame.half_extents.z)
        .collect();
    let third = |from: f64, to: f64| under.iter().any(|z| (from..=to).contains(z));
    assert!(
        third(-1.0, -1.0 / 3.0) && third(-1.0 / 3.0, 1.0 / 3.0) && third(1.0 / 3.0, 1.0),
        "{under:?}"
    );

    let widest = |points: &[DVec3]| {
        let from = |a: &DVec3| points.iter().map(|b| a.distance(*b)).fold(0.0, f64::max);
        points.iter().map(from).fold(0.0, f64::max)
    };
    let all_corners: Vec<DVec3> = boxes.iter().flat_map(corners).collect();
    assert!(close(widest(&points), widest(&all_corners)));
}

/// Few enough points are all kept, corners and all, no farther than half a metre apart on a face.
#[test]
fn a_boxs_points_are_a_grid_with_its_corners() {
    let lone = solid(v(1.0, 2.0, 3.0), v(0.6, 0.2, 0.25));
    let points = face_grid(&lone);
    for c in corners(&lone) {
        assert!(
            points.iter().any(|p| p.distance(c) < 1.0e-9),
            "no point at {c}"
        );
    }
    // 4 × 2 × 2 points: 1.2 m in three steps, 0.4 and 0.5 m in one.
    assert_eq!(points.len(), 16);
    for p in &points {
        let step = |to: &DVec3| p.distance(*to) > 1.0e-9 && p.distance(*to) <= 0.5 + 1.0e-9;
        assert!(points.iter().filter(|q| step(q)).count() >= 2, "{p}");
    }
    let craft = craft_of(vec![block(1, None, 1.0, vec![lone])]);
    assert_eq!(ground_points(&craft, DVec3::ZERO, 96).len(), 16);
    assert_eq!(ground_points(&craft, DVec3::ZERO, 9).len(), 9);
}

/// A point goes when it is more than a millimetre inside another solid, and stays on a shared face.
#[test]
fn buried_points_are_left_out() {
    let lower = solid(v(0.05, 0.05, 0.05), DVec3::splat(0.05));
    let points = |craft: &VoxelCraft| ground_points(craft, DVec3::ZERO, 96);
    let on_top = |lift: f64| {
        let upper = solid(v(0.05, 0.15 + lift, 0.05), v(0.2, 0.05, 0.2));
        let craft = craft_of(vec![block(1, None, 1.0, vec![lower, upper])]);
        points(&craft).iter().filter(|p| close(p.y, 0.1)).count()
    };
    assert_eq!(
        on_top(0.0),
        8,
        "four of the lower box and four of the upper on the shared face"
    );
    assert_eq!(
        on_top(-0.002),
        0,
        "the lower box's top corners are 2 mm inside the upper"
    );

    // A voxel in the box's place buries nothing of a box beside it, and all of a box within it.
    let mut craft = craft_of(vec![block(1, None, 1.0, vec![lower])]);
    craft.voxels.push(voxel(0, 0, 0));
    assert_eq!(points(&craft).len(), 8 + 6, "the same faces: all kept");
    craft.vehicle_parts[0].boxes[0].half_extents = DVec3::splat(0.04);
    assert_eq!(points(&craft).len(), 6, "only the voxel's own");
    craft.vehicle_parts[0].boxes[0].half_extents = DVec3::splat(0.06);
    assert_eq!(points(&craft).len(), 8, "only the box's own");
}

/// Two voxels side by side on the roof, whose top is at 2.3 m, are the truck's highest points: each
/// keeps one, near as they are to each other.
#[test]
fn a_truck_with_voxels_counts_both() {
    let mut craft = truck();
    craft.voxels = vec![voxel(0, 23, 0), voxel(1, 23, 0)];
    let (mass, com, _) = mass_of(&craft);
    let (alone, ..) = mass_of(&truck());
    let own = 2.0 * Material::ALUMINIUM.density * 0.001;
    assert!(close(mass, alone + own), "{mass}");
    let points = ground_points(&craft, com, 96);
    assert_eq!(points.len(), 96);
    for x in [0.05, 0.15] {
        let centre = v(x, 2.35, 0.05);
        let same = |b: &&BoxShape| b.center.distance(centre) < 1.0e-9;
        assert_eq!(body_boxes(&craft).iter().filter(same).count(), 1);
        let top = centre + v(0.0, 0.05, 0.0) - com;
        assert!(
            points.iter().any(|p| p.distance(top) < 1.0e-9),
            "none at {x}"
        );
    }
}

/// Turned over and set down, the truck rests on its body without sinking in. It lies on its sides with
/// its wheels off: the core's wheels push up from the ground whichever way they face, so with them on it
/// is propped off its side.
#[test]
fn a_truck_rests_on_its_roof_and_on_its_sides() {
    let ground = flat();
    let craft = truck();
    let boxes = body_boxes(&craft);
    let quarter = std::f64::consts::FRAC_PI_2;
    for (label, roll, wheels_off) in [
        ("roof", 2.0 * quarter, false),
        ("left", -quarter, true),
        ("right", quarter, true),
    ] {
        let (mut a, com) = standing(&craft);
        a.rover.wheels.iter_mut().for_each(|w| w.inert = wheels_off);
        let lowest = |rover: &crate::rover::Rover| {
            let body = &rover.body;
            boxes
                .iter()
                .flat_map(corners)
                .map(|c| (body.position + body.orientation * (c - com)).y)
                .fold(f64::INFINITY, f64::min)
        };
        a.rover.body.orientation = DQuat::from_rotation_z(roll);
        a.rover.body.position = DVec3::ZERO;
        a.rover.body.position.y = 0.01 - lowest(&a.rover);
        let mut fastest = 0.0_f64;
        for step in 0..(12.0 / SUBSTEP_DT) as usize {
            a.rover.step(&ground, SUBSTEP_DT);
            if step as f64 * SUBSTEP_DT > 11.0 {
                fastest = fastest.max(a.rover.body.velocity.length());
            }
        }
        let sunk = -lowest(&a.rover);
        assert!(
            sunk < 0.05,
            "{label}: a corner is {sunk:.4} m under the ground"
        );
        assert!(fastest < 0.05, "{label}: still moving at {fastest:.4} m/s");
        let up = a.rover.body.orientation * DVec3::Y;
        let set_down = DQuat::from_rotation_z(roll) * DVec3::Y;
        assert!(
            up.dot(set_down) > 0.99,
            "{label}: it rolled over, up is {up}"
        );
    }
}

#[test]
fn the_trucks_contacts_pass_the_coupling_audit() {
    for craft in [truck(), truck_without(&[15, 16, 17, 18])] {
        let (a, _) = standing(&craft);
        let c = a.rover.couplings(SUBSTEP_DT);
        assert_eq!(c.wheels.len(), 4);
        let mut all: Vec<(&str, Coupling)> = vec![("grip", c.grip), ("hold", c.hold)];
        all.push(("hull", c.hull.expect("ground points")));
        for w in &c.wheels {
            all.extend([("strut", w.chassis), ("slope", w.slope), ("spin", w.spin)]);
            all.push((
                "hop",
                Coupling {
                    h_omega: SUBSTEP_DT * w.quarter_car.hop,
                    damping: 0.0,
                    slip: 0.0,
                    stick: 0.0,
                },
            ));
            let zeta = w.quarter_car.heave_zeta;
            assert!(zeta >= HEAVE_ZETA_MIN, "heave damping {zeta}");
        }
        for (what, coupling) in all {
            assert!(coupling.passes(), "{what}: {coupling}");
        }
    }
}
