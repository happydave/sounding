use super::*;
use crate::vehicle_render::pieces;
use crate::vehicle_render::tests::{content, shipped_catalogue, shipped_truck};
use bevy::ecs::system::RunSystemOnce;
use sounding_sim::vehicle::catalogue::VehicleCatalogue;

/// The rise (m) the parts leave each end's wheels: to the front end's wheel arch, and to the mudguard.
const ARCH_GAP: [f32; 2] = [0.112, 0.062];
const TIRE_RADIUS: f64 = 0.45;
const TIRE_HALF_WIDTH: f64 = 0.124;

/// Where the parts were built for each hub: front left, front right, rear left, rear right.
const BUILT_HUBS: [Vec3; 4] = [
    Vec3::new(0.8, 0.45, 1.418),
    Vec3::new(-0.8, 0.45, 1.418),
    Vec3::new(0.8, 0.45, -1.6),
    Vec3::new(-0.8, 0.45, -1.6),
];

fn flat() -> Terrain {
    Terrain {
        amplitude: 0.0,
        ..default()
    }
}

fn standing_as(craft: VoxelCraft, terrain: Terrain) -> Truck {
    let mut truck = Truck::new(craft, terrain, 0.7).unwrap();
    for _ in 0..240 {
        truck.advance(1.0 / 60.0);
    }
    truck
}

fn standing(terrain: Terrain) -> Truck {
    standing_as(shipped_truck(), terrain)
}

/// Where each wheel is drawn, in the truck's axes.
fn drawn_wheels(truck: &Truck, catalogue: &VehicleCatalogue) -> [Transform; 4] {
    let gear = truck.gear();
    let placer = Placer::new(&truck.craft, &gear);
    let wheels: Vec<Transform> = pieces(&truck.craft, catalogue)
        .iter()
        .filter(|p| truck.craft.vehicle_part(p.part).unwrap().is_wheel())
        .map(|p| placer.place(p).unwrap())
        .collect();
    wheels.try_into().expect("four wheels, a model each")
}

/// The least height above the ground of the tyre drawn at `wheel` (in the truck's axes).
fn tire_clearance(truck: &Truck, wheel: Transform) -> f64 {
    let q = truck.rover.body.orientation;
    let mut least = f64::INFINITY;
    for i in 0..360 {
        let (s, c) = (i as f64).to_radians().sin_cos();
        for x in [-TIRE_HALF_WIDTH, TIRE_HALF_WIDTH] {
            let local = DVec3::new(x, c * TIRE_RADIUS, s * TIRE_RADIUS);
            let drawn = wheel.translation.as_dvec3() + wheel.rotation.as_dquat() * local;
            let p = truck.rover.body.position + q * (drawn - truck.com);
            least = least.min(p.y - truck.terrain.height(p.x, p.z));
        }
    }
    least
}

#[test]
fn it_stands_with_its_hubs_where_the_parts_were_built_for_them() {
    let truck = standing(flat());
    println!(
        "mass {:.0} com {:.3?} drops {:?}",
        truck.rover.body.mass,
        truck.com,
        truck
            .rover
            .wheels
            .iter()
            .map(|w| w.axle_drop)
            .collect::<Vec<_>>()
    );
    let wheels = drawn_wheels(&truck, &shipped_catalogue());
    for (corner, (wheel, built)) in wheels.iter().zip(BUILT_HUBS).enumerate() {
        let hub = wheel.translation;
        println!("corner {corner}: hub {hub:.4} built {built:.4}");
        assert!(
            hub.distance(built) < 0.02,
            "corner {corner}: {hub} against {built}"
        );
    }
}

/// A wheel with no spring rides on a rigid strut, and is drawn by its length.
#[test]
fn without_springs_its_tyres_still_stand_on_the_ground() {
    let mut craft = shipped_truck();
    craft.vehicle_parts.retain(|p| p.name != "leaf_spring");
    let truck = standing_as(craft, flat());
    let wheels = drawn_wheels(&truck, &shipped_catalogue());
    for (corner, wheel) in wheels.into_iter().enumerate() {
        let clear = tire_clearance(&truck, wheel);
        println!("corner {corner}: {clear:.4} above the ground");
        assert!(clear.abs() < 0.01, "corner {corner}: {clear}");
    }
}

/// The most the drive test saw go wrong.
#[derive(Debug, Default)]
struct Worst {
    sunk: f64,
    floating: f64,
    /// The highest rise above standing at each end.
    rise: [f32; 2],
    /// The largest twist between the two axles (degrees).
    twist: f32,
    speed: f64,
    tilt: f64,
}

/// Drives the demo and measures the drawn wheels in every frame; `still` draws them where they stand.
fn demo_drive(still: bool) -> Worst {
    let mut truck = standing(Truck::ground());
    let catalogue = shipped_catalogue();
    let rest = drawn_wheels(&truck, &catalogue);
    let mut worst = Worst::default();
    for frame in 0..(DEMO_STOPPED * 60.0) as u32 {
        truck.controls = demo_controls(frame as f64 / 60.0, truck.rover.body.velocity.length());
        truck.advance(1.0 / 60.0);
        let wheels = if still {
            rest
        } else {
            drawn_wheels(&truck, &catalogue)
        };
        for (corner, drawn) in wheels.into_iter().enumerate() {
            if truck.rover.wheels[corner].tire_contact {
                let clear = tire_clearance(&truck, drawn);
                worst.sunk = worst.sunk.max(-clear);
                worst.floating = worst.floating.max(clear);
            }
            let rise = drawn.translation.y - BUILT_HUBS[corner].y;
            worst.rise[corner / 2] = worst.rise[corner / 2].max(rise);
        }
        let hubs = truck.gear().wheels;
        let axles = [0, 2].map(|left| (hubs[left].hub - hubs[left + 1].hub).as_vec3());
        worst.twist = worst
            .twist
            .max(axles[0].angle_between(axles[1]).to_degrees());
        let up = truck.rover.body.orientation * DVec3::Y;
        worst.tilt = worst.tilt.max(up.angle_between(DVec3::Y).to_degrees());
        worst.speed = worst.speed.max(truck.rover.body.velocity.length());
    }
    println!("still {still}: {worst:.3?}");
    worst
}

#[test]
fn the_drawn_wheels_follow_the_ground_and_stay_in_their_arches() {
    let worst = demo_drive(false);
    assert!(worst.sunk < 0.05 && worst.floating < 0.05, "{worst:?}");
    assert!(
        worst.rise[0] < ARCH_GAP[0] && worst.rise[1] < ARCH_GAP[1],
        "{worst:?}"
    );
}

/// The control: wheels that do not follow the simulation fail the ground check.
#[test]
fn wheels_drawn_where_they_stand_do_not_follow_the_ground() {
    let worst = demo_drive(true);
    assert!(worst.sunk > 0.05 || worst.floating > 0.05, "{worst:?}");
}

#[test]
fn the_wheels_roll_as_far_as_the_truck_drives() {
    let mut truck = standing(flat());
    truck.controls.throttle = 0.1;
    for _ in 0..180 {
        truck.advance(1.0 / 60.0);
    }
    // Coasting, since a driven wheel slips.
    truck.controls.throttle = 0.0;
    for _ in 0..30 {
        truck.advance(1.0 / 60.0);
    }
    let (start, turned) = (truck.rover.body.position, truck.spin.clone());
    for _ in 0..90 {
        truck.advance(1.0 / 60.0);
    }
    let ahead = truck.rover.body.orientation * DVec3::Z;
    let driven = (truck.rover.body.position - start).dot(ahead);
    for (c, before) in turned.iter().enumerate() {
        let rolled = (truck.spin[c] - before) * TIRE_RADIUS;
        println!("corner {c}: rolled {rolled:.2} driven {driven:.2}");
        assert!(driven > 1.0 && (rolled / driven - 1.0).abs() < 0.05);
    }
    // A drawn wheel turns its top forward.
    let catalogue = shipped_catalogue();
    let before = drawn_wheels(&truck, &catalogue)[0].rotation;
    truck.advance(1.0 / 60.0);
    let top = drawn_wheels(&truck, &catalogue)[0].rotation * before.inverse() * Vec3::Y;
    assert!(top.z > 0.0, "the top of the wheel went {top}");
}

#[test]
fn steering_left_turns_the_drawn_wheels_and_the_truck_left() {
    let mut truck = standing(flat());
    let before = truck.rover.body.orientation;
    truck.controls = Controls {
        throttle: 0.2,
        steer: 1.0,
        brake: false,
    };
    for _ in 0..180 {
        truck.advance(1.0 / 60.0);
    }
    // The axle's direction, which the wheel's own roll leaves alone.
    let axle = drawn_wheels(&truck, &shipped_catalogue())[0].rotation * Vec3::X;
    let heading = axle.cross(Vec3::Y);
    assert!(heading.x > 0.05, "the front wheel heads {heading}");
    let turned = before.inverse() * (truck.rover.body.orientation * DVec3::Z);
    assert!(turned.x > 0.1, "the truck turned to {turned}");
}

#[test]
fn a_truck_that_does_not_load_says_which_file() {
    let e = load_craft(Path::new("no/such/folder")).unwrap_err();
    assert!(e.contains("no/such/folder/blueprints/truck.json"), "{e}");
}

#[test]
#[should_panic(expected = "no/such/folder/blueprints/truck.json")]
fn the_scene_stops_without_its_truck() {
    let mut world = World::new();
    world.insert_resource(VehicleParts::from_folder("no/such/folder".into()));
    let _ = world.run_system_once(load_truck);
}

#[test]
fn a_craft_that_is_no_rover_is_refused() {
    let refused = |craft| Truck::new(craft, flat(), 0.0).err().unwrap();
    assert_eq!(refused(VoxelCraft::new(0.1)), "the truck is empty");
    let mut craft = shipped_truck();
    craft.vehicle_parts.retain(|p| !p.is_wheel());
    assert_eq!(refused(craft), "the truck has no wheels");
}

/// The whole scene, driving itself, without a window or a renderer.
#[test]
fn the_scene_draws_the_truck_where_it_is_simulated() {
    let mut app = crate::ui_layout::headless_scene_app();
    app.insert_resource(VehicleParts::from_folder(content()));
    app.add_plugins(TruckScenePlugin { demo: true });
    for _ in 0..(60.0 * (DEMO_START + 2.0)) as usize {
        app.update();
    }
    let world = app.world_mut();
    let mut roots = world.query_filtered::<&Transform, With<VehicleRoot>>();
    let root = *roots.single(world).unwrap();
    let mut pieces = world.query::<(&Piece, &Transform)>();
    let drawn: Vec<(u32, Transform)> = pieces.iter(world).map(|(p, t)| (p.part, *t)).collect();
    assert_eq!(drawn.len(), 41);
    let truck = world.resource::<Truck>();
    assert!(truck.rover.body.velocity.length() > 2.0);
    for (w, part) in truck.rover.wheels.iter().zip(&truck.wheel_parts) {
        let hub = truck.rover.body.orientation * w.mount - DVec3::Y * w.axle_drop;
        let its = drawn.iter().find(|(p, _)| Some(*p) == *part).unwrap();
        let at = root.transform_point(its.1.translation).as_dvec3();
        assert!(at.distance(hub) < 1e-3, "drawn {at}, simulated {hub}");
    }
}
