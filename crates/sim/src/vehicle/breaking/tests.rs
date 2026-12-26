use super::*;
use crate::vehicle::tests::shipped_truck;
use crate::vehicle::{Mounting, WheelSpec};
use crate::voxel::{Device, DeviceKind, Material, TireSpec, Voxel};
use glam::{DQuat, IVec3};

const ROOT: u32 = 1;
const ARM: u32 = 2;
const LEAF: u32 = 3;
const SIDE: u32 = 4;

/// A part whose one box is 20 cm wide at `x`, on another by a joint of the given strength.
fn part(id: u32, mass: f64, on: Option<(u32, Option<f64>)>, x: f64, job: Job) -> VehiclePart {
    let place = DVec3::new(x, 0.0, 0.0);
    VehiclePart {
        id,
        name: format!("part {id}"),
        mounting: on.map(|(on, strength)| Mounting {
            on,
            point: format!("at {id}"),
            strength,
        }),
        place,
        turn: DQuat::IDENTITY,
        mirrored: false,
        mass,
        boxes: vec![BoxShape {
            center: place,
            half_extents: DVec3::splat(0.1),
        }],
        job,
    }
}

fn craft_of(vehicle_parts: Vec<VehiclePart>) -> VoxelCraft {
    VoxelCraft {
        vehicle_parts,
        ..VoxelCraft::new(0.1)
    }
}

/// A root of 100 kg with an arm of 10 kg, a leaf of 2 kg on the arm, and a side part of 20 kg whose joint
/// holds 4,000 N.
fn tree(arm: Option<f64>, leaf: Option<f64>) -> VoxelCraft {
    let trim = Job::Trim;
    craft_of(vec![
        part(ROOT, 100.0, None, 0.0, trim),
        part(ARM, 10.0, Some((ROOT, arm)), 1.0, trim),
        part(LEAF, 2.0, Some((ARM, leaf)), 2.0, trim),
        part(SIDE, 20.0, Some((ROOT, Some(4000.0))), -1.0, trim),
    ])
}

/// A root of 100 kg with an axle of 10 kg, a wheel of 4 kg on it that is knocked off at 6 m/s, and a seat
/// of 20 kg.
fn wheeled(axle: f64, seat: f64) -> VoxelCraft {
    let wheel = Job::Wheel(WheelSpec {
        rim_radius: 0.2,
        tire: TireSpec::new(0.1),
        shear_speed: 6.0,
    });
    craft_of(vec![
        part(ROOT, 100.0, None, 0.0, Job::Structure),
        part(
            ARM,
            10.0,
            Some((ROOT, Some(axle))),
            1.0,
            Job::Axle { steers: false },
        ),
        part(LEAF, 4.0, Some((ARM, Some(1.0e6))), 2.0, wheel),
        part(SIDE, 20.0, Some((ROOT, Some(seat))), -1.0, Job::Trim),
    ])
}

/// Each piece's top part, its parts and the speed it has left; then what is kept and its speed.
type Outcome = (Vec<(u32, Vec<u32>, f64)>, Vec<u32>, Option<f64>);

fn outcome(hit: &Hit) -> Outcome {
    let pieces = hit.pieces.iter();
    (
        pieces.map(|p| (p.top, p.parts.clone(), p.left)).collect(),
        hit.kept.clone(),
        hit.left,
    )
}

fn assert_outcome(craft: &VoxelCraft, struck: u32, closing: f64, want: Outcome) {
    let hit = judge(craft, struck, closing);
    let what = format!("part {struck} at {closing} m/s");
    let near = |a: f64, b: f64| (a - b).abs() < 1.0e-9;
    assert_eq!(hit.struck, struck, "{what}");
    let (pieces, kept, left) = outcome(&hit);
    assert_eq!(kept, want.1, "{what}: kept");
    match (left, want.2) {
        (Some(a), Some(b)) => assert!(near(a, b), "{what}: {a} m/s left, not {b}"),
        (a, b) => assert_eq!(a, b, "{what}: speed left"),
    }
    let ids = |all: &[(u32, Vec<u32>, f64)]| -> Vec<(u32, Vec<u32>)> {
        all.iter().map(|(t, p, _)| (*t, p.clone())).collect()
    };
    assert_eq!(ids(&pieces), ids(&want.0), "{what}: pieces");
    for (a, b) in pieces.iter().zip(&want.0) {
        assert!(near(a.2, b.2), "{what}: part {} has {} m/s", a.0, a.2);
    }
}

#[test]
fn the_joint_that_holds_least_on_the_way_fails() {
    let all = vec![ROOT, ARM, LEAF, SIDE];
    // The leaf's joint stops 130 kg and holds 10 m/s², the arm's 120 kg and 20.
    let craft = tree(Some(2400.0), Some(1300.0));
    assert_outcome(&craft, LEAF, 2.0, (vec![], all.clone(), None));
    assert_outcome(
        &craft,
        LEAF,
        3.0,
        (
            vec![(LEAF, vec![LEAF], 0.0)],
            vec![ROOT, ARM, SIDE],
            Some(2.0),
        ),
    );
    // The arm's holds 10 and the leaf's 20, or 260 once there is only the arm for it to stop.
    let craft = tree(Some(1200.0), Some(2600.0));
    let off = (ARM, vec![ARM, LEAF], 0.0);
    assert_outcome(&craft, LEAF, 3.0, (vec![off], vec![ROOT, SIDE], Some(2.0)));
    assert_outcome(
        &craft,
        LEAF,
        12.0,
        (
            vec![(LEAF, vec![LEAF], 0.0), (ARM, vec![ARM], 14_f64.sqrt())],
            vec![ROOT, SIDE],
            Some(139_f64.sqrt()),
        ),
    );
}

#[test]
fn a_joint_holds_up_to_its_strength() {
    // Both are exact in floating point: 10 m/s² is asked at √5 m/s, 8 at 2 m/s.
    let craft = tree(None, Some(1040.0));
    assert!(judge(&craft, LEAF, 2.0).pieces.is_empty());
    let craft = tree(None, Some(1039.0));
    assert_eq!(judge(&craft, LEAF, 2.0).pieces.len(), 1);
    // The side part's joint holds 200 m/s², which is asked at 10 m/s.
    let craft = tree(None, None);
    assert!(judge(&craft, ROOT, 10.0).pieces.is_empty());
    assert_eq!(judge(&craft, ROOT, 10.01).pieces.len(), 1);
}

#[test]
fn a_joint_with_no_strength_never_fails() {
    let craft = tree(None, Some(2600.0));
    let kept = vec![ROOT, ARM, SIDE];
    let leaf = (LEAF, vec![LEAF], 0.0);
    assert_outcome(&craft, LEAF, 4.0, (vec![leaf], kept, Some(6_f64.sqrt())));
    let craft = tree(Some(1200.0), None);
    let arm = (ARM, vec![ARM, LEAF], 0.0);
    assert_outcome(&craft, LEAF, 3.0, (vec![arm], vec![ROOT, SIDE], Some(2.0)));
    // Nor is it shaken loose.
    let craft = tree(None, None);
    assert_outcome(
        &craft,
        ROOT,
        30.0,
        (
            vec![(SIDE, vec![SIDE], 800_f64.sqrt())],
            vec![ROOT, ARM, LEAF],
            None,
        ),
    );
}

#[test]
fn what_is_shaken_loose_feels_no_more_than_its_joint_passed_on() {
    // At 12 m/s, 288 m/s². The arm's joint holds 200 with the leaf on it, the side part's 200.
    let left = 44_f64.sqrt();
    let side = (SIDE, vec![SIDE], left);
    // The leaf's joint holds 250, less than the hit and more than the arm felt.
    assert_outcome(
        &tree(Some(2400.0), Some(500.0)),
        ROOT,
        12.0,
        (
            vec![(ARM, vec![ARM, LEAF], left), side.clone()],
            vec![ROOT],
            None,
        ),
    );
    // It holds 150.
    assert_outcome(
        &tree(Some(2400.0), Some(300.0)),
        ROOT,
        12.0,
        (
            vec![
                (LEAF, vec![LEAF], 69_f64.sqrt()),
                (ARM, vec![ARM], left),
                side,
            ],
            vec![ROOT],
            None,
        ),
    );
    // The arm holds, so its leaf feels what the root does.
    assert_outcome(
        &tree(None, Some(500.0)),
        ROOT,
        12.0,
        (
            vec![(SIDE, vec![SIDE], left), (LEAF, vec![LEAF], 19_f64.sqrt())],
            vec![ROOT, ARM],
            None,
        ),
    );
}

#[test]
fn a_struck_wheel_goes_by_its_shear_speed() {
    let all = vec![ROOT, ARM, LEAF, SIDE];
    let wheel = (LEAF, vec![LEAF], 0.0);
    let rest = Some(13_f64.sqrt());
    // The seat's joint holds 100 m/s²; a wheel knocked off at 6 m/s slows the rest at 72.
    let craft = wheeled(1.0e6, 2000.0);
    assert_outcome(&craft, LEAF, 5.0, (vec![], all.clone(), None));
    assert_outcome(&craft, LEAF, 6.0, (vec![], all, None));
    let kept = vec![ROOT, ARM, SIDE];
    assert_outcome(&craft, LEAF, 7.0, (vec![wheel.clone()], kept, rest));
    // The seat's holds 50, so it is shaken loose.
    let seat = (SIDE, vec![SIDE], 24_f64.sqrt());
    assert_outcome(
        &wheeled(1.0e6, 1000.0),
        LEAF,
        7.0,
        (vec![wheel.clone(), seat], vec![ROOT, ARM], rest),
    );
    // The axle's holds 50, less than the wheel. Loose, it meets the obstacle by its wheel.
    assert_outcome(
        &wheeled(6000.0, 2000.0),
        LEAF,
        7.0,
        (
            vec![wheel, (ARM, vec![ARM], 13_f64.sqrt())],
            vec![ROOT, SIDE],
            Some(24_f64.sqrt()),
        ),
    );
    // A wheel that is not struck goes by its joint.
    assert!(judge(&craft, ROOT, 7.0).pieces.is_empty());
}

#[test]
fn a_piece_names_the_load_and_the_strength_of_its_joint() {
    let joints = |hit: Hit| -> Vec<(u32, f64, f64)> {
        hit.pieces
            .iter()
            .map(|p| (p.top, p.load, p.strength))
            .collect()
    };
    // 130 kg to stop at 18 m/s².
    let hit = judge(&tree(Some(2400.0), Some(1300.0)), LEAF, 3.0);
    assert_eq!(joints(hit), [(LEAF, 2340.0, 1300.0)]);
    // 12 kg and 20 kg to hold back at 288, and the leaf's 2 kg at the 200 the arm felt.
    let hit = judge(&tree(Some(2400.0), Some(300.0)), ROOT, 12.0);
    assert_eq!(
        joints(hit),
        [
            (LEAF, 400.0, 300.0),
            (ARM, 3456.0, 2400.0),
            (SIDE, 5760.0, 4000.0)
        ]
    );
    // A wheel's is the force that would have stopped the 130 kg from its shear speed.
    let hit = judge(&wheeled(1.0e6, 2000.0), LEAF, 7.0);
    assert_eq!(joints(hit), [(LEAF, 130.0 * 98.0, 130.0 * 72.0)]);
}

#[test]
fn the_root_carries_what_is_not_a_vehicle_part() {
    let mut craft = tree(None, Some(1300.0));
    assert!(judge(&craft, LEAF, 2.0).pieces.is_empty());
    // With 130 kg more to stop, the leaf's joint holds 5 m/s².
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 130.0, DeviceKind::Tank));
    let kept = vec![ROOT, ARM, SIDE];
    let left = Some(1.5_f64.sqrt());
    let leaf = (LEAF, vec![LEAF], 0.0);
    assert_outcome(&craft, LEAF, 2.0, (vec![leaf], kept, left));
    // It weighs on no other part's joint.
    assert!(judge(&craft, ROOT, 10.0).pieces.is_empty());
}

/// A joint between the struck part and the root is not asked to hold back what is beyond it, which the
/// obstacle stops.
#[test]
fn a_joint_on_the_way_holds_back_the_roots_side_alone() {
    let mut craft = tree(Some(2700.0), Some(1.0e6));
    craft.vehicle_parts[1].mass = 200.0;
    // 18 m/s² on the 120 kg of the root and the side part.
    assert_outcome(
        &craft,
        ARM,
        3.0,
        (vec![], vec![ROOT, ARM, LEAF, SIDE], None),
    );
}

#[test]
fn a_frame_alone_has_nothing_to_fail() {
    let craft = craft_of(vec![part(ROOT, 100.0, None, 0.0, Job::Structure)]);
    assert_outcome(&craft, ROOT, 30.0, (vec![], vec![ROOT], None));
    let hit = judge(&craft, ROOT, 30.0);
    assert_eq!(hit.split(&craft), (craft.clone(), vec![]));
    // A part that is not there, and a craft with none.
    assert_outcome(&craft, 9, 30.0, (vec![], vec![ROOT], None));
    let none = VoxelCraft::new(0.1);
    assert_outcome(&none, ROOT, 30.0, (vec![], vec![], None));
    assert_eq!(part_at(&none, DVec3::ZERO), None);
}

#[test]
fn the_struck_part_holds_the_point_or_is_nearest_it() {
    let at = |craft: &VoxelCraft, x: f64| part_at(craft, DVec3::new(x, 0.0, 0.0));
    let mut craft = tree(None, None);
    assert_eq!(at(&craft, 1.05), Some(ARM));
    assert_eq!(at(&craft, 1.2), Some(ARM));
    assert_eq!(at(&craft, 1.49), Some(ARM));
    assert_eq!(at(&craft, 1.51), Some(LEAF));
    // In two boxes at once, whichever comes first in the craft.
    craft.vehicle_parts[2].boxes[0].center.x = 1.0;
    assert_eq!(at(&craft, 1.0), Some(ARM));
    craft.vehicle_parts.reverse();
    assert_eq!(at(&craft, 1.0), Some(ARM));
    // Each of a part's boxes counts, and a cell is the root's.
    craft.vehicle_parts[0].boxes.push(BoxShape {
        center: DVec3::new(5.0, 0.0, 0.0),
        half_extents: DVec3::splat(0.1),
    });
    assert_eq!(at(&craft, 4.5), Some(SIDE));
    craft.voxels.push(Voxel {
        cell: IVec3::new(45, 0, 0),
        material: Material::ALUMINIUM,
    });
    assert_eq!(at(&craft, 4.55), Some(ROOT));
    // A box that holds the point is nearer than one beside it, however deep in the box the point is.
    let of = |half: f64, x: f64| BoxShape {
        center: DVec3::new(x, 0.0, 0.0),
        half_extents: DVec3::splat(half),
    };
    craft.vehicle_parts[0].boxes.push(of(1.0, 8.0));
    craft.vehicle_parts[1].boxes.push(of(0.1, 8.3));
    assert_eq!(at(&craft, 8.0), Some(SIDE));
    // A wheel is struck only when the contact is on it.
    assert_eq!(at(&wheeled(1.0, 1.0), 2.0), Some(ARM));
}

/// The pieces and speeds `evidence/joint_rule.py` of WI 3633 prints, to the millimetre a second.
#[test]
fn the_shipped_truck_breaks_as_worked_out() {
    let craft = shipped_truck();
    let id = |name: &str| {
        let found = craft.vehicle_parts.iter().find(|p| p.name == name);
        found.unwrap_or_else(|| panic!("a {name}")).id
    };
    type Off<'a> = &'a [(&'a str, usize, f64)];
    let cases: [(&str, f64, Off, usize, Option<f64>); 11] = [
        ("bumper_front", 3.0, &[], 37, None),
        ("bumper_front", 7.0, &[], 37, None),
        (
            "bumper_front",
            7.5,
            &[("bumper_front", 1, 0.0)],
            36,
            Some(1.812),
        ),
        (
            "bumper_front",
            18.0,
            &[("bumper_front", 1, 0.0)],
            36,
            Some(16.463),
        ),
        ("frame", 3.0, &[], 37, None),
        ("frame", 9.0, &[], 37, None),
        ("frame", 11.0, &[("bed", 1, 4.724)], 36, None),
        (
            "frame",
            16.46,
            &[
                ("side_tank", 1, 11.510),
                ("exhaust", 1, 11.317),
                ("cab_interior", 4, 9.219),
                ("mirror", 1, 10.997),
                ("mirror", 1, 10.997),
                ("cab", 1, 10.651),
                ("front", 1, 10.632),
                ("bed", 1, 13.124),
                ("step", 1, 9.610),
                ("step", 1, 9.610),
                ("mudguard", 1, 10.211),
                ("mudguard", 1, 10.211),
                ("mudflap", 1, 11.730),
                ("mudflap", 1, 11.730),
            ],
            20,
            None,
        ),
        ("mirror", 0.3, &[], 37, None),
        ("mirror", 2.0, &[("mirror", 1, 0.0)], 36, Some(1.968)),
        (
            "front_axle",
            11.49,
            &[("front_axle", 8, 0.0)],
            29,
            Some(6.908),
        ),
    ];
    for (struck, closing, off, kept, left) in cases {
        let what = format!("{struck} at {closing}");
        let hit = judge(&craft, id(struck), closing);
        assert_eq!(hit, judge(&craft, id(struck), closing), "{what}: again");
        let name = |id| craft.vehicle_part(id).unwrap().name.as_str();
        let milli = |v: f64| (v * 1000.0).round();
        let got: Vec<_> = hit
            .pieces
            .iter()
            .map(|p| (name(p.top), p.parts.len(), milli(p.left)))
            .collect();
        let want: Vec<_> = off.iter().map(|&(n, k, v)| (n, k, milli(v))).collect();
        assert_eq!(got, want, "{what}");
        assert_eq!(hit.kept.len(), kept, "{what}");
        assert_eq!(hit.left.map(milli), left.map(milli), "{what}");
    }
}

#[test]
fn a_harder_hit_breaks_every_joint_a_gentler_one_does() {
    let weaker: [&[(&str, f64)]; 6] = [
        &[],
        &[("front_axle", 250.0e3)],
        &[("front_axle", 60.0e3)],
        &[("cab_interior", 5.0e3)],
        &[("cab", 1.2e3)],
        &[("cab", 700.0), ("mirror", 9.0e3)],
    ];
    for changes in weaker {
        let mut craft = shipped_truck();
        for p in &mut craft.vehicle_parts {
            for (name, strength) in changes {
                if p.name == *name {
                    p.mounting.as_mut().unwrap().strength = Some(*strength);
                }
            }
        }
        let mut broke = 0;
        for struck in craft.vehicle_parts.iter().map(|p| p.id) {
            let mut before: Vec<u32> = Vec::new();
            for tenths in 1..=300 {
                let closing = f64::from(tenths) * 0.1;
                let hit = judge(&craft, struck, closing);
                let failed: Vec<u32> = hit.pieces.iter().map(|p| p.top).collect();
                assert!(
                    before.iter().all(|id| failed.contains(id)),
                    "{changes:?}: part {struck} at {closing}: {before:?} then {failed:?}"
                );
                before = failed;
            }
            broke += before.len();
        }
        assert!(broke > 0);
    }
}

/// Splits off the truck the first part of this name, as a hit would.
fn without(craft: &VoxelCraft, name: &str) -> (VoxelCraft, Vec<VoxelCraft>) {
    let top = craft
        .vehicle_parts
        .iter()
        .find(|p| p.name == name)
        .unwrap()
        .id;
    let parts = craft.vehicle_subtree(top);
    let ids = craft.vehicle_parts.iter().map(|p| p.id);
    let hit = Hit {
        struck: top,
        kept: ids.filter(|id| !parts.contains(id)).collect(),
        pieces: vec![Piece {
            top,
            parts,
            load: 1.0,
            strength: 1.0,
            left: 0.0,
        }],
        left: Some(1.0),
    };
    hit.split(craft)
}

#[test]
fn splitting_puts_each_part_in_one_craft() {
    let mut whole = shipped_truck();
    let cell = IVec3::new(0, 9, 0);
    whole.voxels.push(Voxel {
        cell,
        material: Material::ALUMINIUM,
    });
    whole
        .devices
        .push(Device::structural(cell, 5.0, DeviceKind::Tank));
    for name in ["front_axle", "cab"] {
        let (rest, pieces) = without(&whole, name);
        let [off] = &pieces[..] else {
            panic!("{} pieces", pieces.len())
        };
        rest.check_vehicle_parts().unwrap();
        off.check_vehicle_parts().unwrap();
        let root = off.vehicle_root().unwrap();
        assert_eq!((root.name.as_str(), &root.mounting), (name, &None));
        assert_eq!(off.cell_size, whole.cell_size);
        assert_eq!((off.voxels.len(), off.devices.len()), (0, 0));
        assert_eq!((rest.voxels.len(), rest.devices.len()), (1, 1));
        // The parts are as they were but for the top one's mounting.
        let expected = whole.vehicle_subtree(root.id);
        for p in &whole.vehicle_parts {
            let (there, elsewhere) = if expected.contains(&p.id) {
                (off, &rest)
            } else {
                (&rest, off)
            };
            let mut found = there.vehicle_part(p.id).unwrap().clone();
            assert_eq!(elsewhere.vehicle_part(p.id), None);
            if p.id == root.id {
                found.mounting = p.mounting.clone();
            }
            assert_eq!(&found, p);
        }
        let count = rest.vehicle_parts.len() + off.vehicle_parts.len();
        assert_eq!(count, whole.vehicle_parts.len());
    }
    // A wheel is a craft of its own, though none that could be saved.
    let (_, pieces) = without(&whole, "wheel");
    assert_eq!(pieces[0].vehicle_parts.len(), 1);
    assert!(pieces[0].mass_properties().is_some());
}
