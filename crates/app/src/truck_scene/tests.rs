use super::*;

/// The rise (m) the parts leave each end's wheels: to the front end's wheel arch, and to the mudguard.
const ARCH_GAP: [f32; 2] = [0.112, 0.062];
const TIRE_RADIUS: f64 = 0.45;
const TIRE_HALF_WIDTH: f64 = 0.124;

fn standing(terrain: Terrain) -> Truck {
    let mut truck = Truck::new(terrain, 0.7);
    for _ in 0..240 {
        truck.advance(1.0 / 60.0);
    }
    truck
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
    let truck = standing(Terrain {
        amplitude: 0.0,
        ..default()
    });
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
    for corner in 0..4 {
        let hub = truck.hub(corner);
        let a = &truck.layout.axles;
        let z = [a.front, a.rear][corner / 2];
        let built = Vec3::new(side(corner) * a.track, a.hub_height, z);
        println!("corner {corner}: hub {hub:.4} built {built:.4}");
        assert!(
            hub.distance(built) < 0.02,
            "corner {corner}: {hub} against {built}"
        );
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
    let rest: Vec<Transform> = (0..4).map(|c| truck.pose(Gear::Wheel(c))).collect();
    let mut worst = Worst::default();
    for frame in 0..(DEMO_STOPPED * 60.0) as u32 {
        truck.controls = demo_controls(frame as f64 / 60.0, truck.rover.body.velocity.length());
        truck.advance(1.0 / 60.0);
        for (corner, &at_rest) in rest.iter().enumerate() {
            let drawn = if still {
                at_rest
            } else {
                truck.pose(Gear::Wheel(corner))
            };
            if truck.rover.wheels[corner].tire_contact {
                let clear = tire_clearance(&truck, drawn);
                worst.sunk = worst.sunk.max(-clear);
                worst.floating = worst.floating.max(clear);
            }
            let rise = drawn.translation.y - truck.layout.axles.hub_height;
            worst.rise[corner / 2] = worst.rise[corner / 2].max(rise);
        }
        let axles = [0, 1].map(|end| truck.axle(end).1 * Vec3::X);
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
    let mut truck = standing(Terrain {
        amplitude: 0.0,
        ..default()
    });
    truck.controls.throttle = 0.1;
    for _ in 0..180 {
        truck.advance(1.0 / 60.0);
    }
    // Coasting, since a driven wheel slips.
    truck.controls.throttle = 0.0;
    for _ in 0..30 {
        truck.advance(1.0 / 60.0);
    }
    let (start, turned) = (truck.rover.body.position, truck.spin);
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
    let c = 0;
    let before = truck.pose(Gear::Wheel(c)).rotation;
    truck.advance(1.0 / 60.0);
    let top = truck.pose(Gear::Wheel(c)).rotation * before.inverse() * Vec3::Y;
    assert!(top.z > 0.0, "the top of the wheel went {top}");
}

#[test]
fn steering_left_turns_the_drawn_wheels_and_the_truck_left() {
    let mut truck = standing(Terrain {
        amplitude: 0.0,
        ..default()
    });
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
    let axle = truck.pose(Gear::Wheel(0)).rotation * Vec3::X;
    let heading = axle.cross(Vec3::Y);
    assert!(heading.x > 0.05, "the front wheel heads {heading}");
    let turned = before.inverse() * (truck.rover.body.orientation * DVec3::Z);
    assert!(turned.x > 0.1, "the truck turned to {turned}");
}

#[test]
fn every_part_has_a_shipped_file() {
    let truck = Truck::new(Truck::ground(), 0.0);
    let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
    let gear = ["wheel", "axle", "leaf_spring", "shock", "drive_shaft"];
    let parts = truck.layout.parts.iter();
    for name in parts
        .map(|p| p.scripted.as_deref().unwrap_or(&p.name))
        .chain(gear)
    {
        let file = assets.join(part_path(name));
        assert!(file.exists(), "missing {}", file.display());
    }
}
