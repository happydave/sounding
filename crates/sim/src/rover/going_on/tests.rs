use super::*;
use crate::rover::SUBSTEP_DT;
use crate::terrain::Terrain;
use crate::vehicle::gear::{RunningGear, Stance};
use crate::vehicle::tests::shipped_truck;
use glam::DQuat;

const GRAVITY: f64 = 9.81;
/// The shipped truck's parts.
const POWERTRAIN: u32 = 2;
const TANK: u32 = 3;
const CAB: u32 = 11;
const MUDFLAP: u32 = 20;
const FRONT_AXLE: u32 = 22;

fn com_of(craft: &VoxelCraft) -> DVec3 {
    craft.mass_properties().unwrap().center_of_mass
}

fn without(craft: &VoxelCraft, id: u32) -> VoxelCraft {
    let mut rest = craft.clone();
    rest.remove_vehicle_part(id);
    rest
}

/// `craft` at full throttle on rough ground, steering, a tenth of its fuel gone, with one wheel's tyre
/// blown, another's rim bent and a third's damper blown, `seconds` after it was set down.
fn on_rough_ground(craft: &VoxelCraft, seconds: f64) -> (RoverAssembly, Terrain) {
    let ground = Terrain::default();
    let at = com_of(craft) + DVec3::Y * (ground.height(0.0, 0.0) + 0.3);
    let mut a = assemble_rover(craft, at, GRAVITY).unwrap();
    a.rover.body.velocity = DVec3::Z * 6.0;
    a.rover.wheels[0].blow_tire();
    a.rover.wheels[1].bend_rim();
    a.rover.wheels[2].blow_damper();
    a.powertrain.reservoir.amount *= 0.9;
    a.rover.set_steer(0.5, 0.1, &a.steer);
    drive(&mut a, &ground, seconds);
    (a, ground)
}

fn drive(a: &mut RoverAssembly, ground: &Terrain, seconds: f64) {
    for _ in 0..(seconds / SUBSTEP_DT).round() as usize {
        let torque = a.powertrain.drive_torque(1.0, SUBSTEP_DT);
        for &i in &a.drive {
            a.rover.wheels[i].drive_torque = torque;
        }
        a.rover.step(ground, SUBSTEP_DT);
    }
}

fn origin(a: &RoverAssembly, craft: &VoxelCraft) -> DVec3 {
    a.rover.body.position - a.rover.body.orientation * com_of(craft)
}

fn origin_speed(a: &RoverAssembly, craft: &VoxelCraft) -> DVec3 {
    let arm = origin(a, craft) - a.rover.body.position;
    a.rover.body.velocity + a.rover.body.angular_velocity().cross(arm)
}

fn hubs(a: &RoverAssembly) -> Vec<DVec3> {
    let b = &a.rover.body;
    let hub = |w: &Wheel| b.position + b.orientation * w.mount - DVec3::Y * w.axle_drop;
    a.rover.wheels.iter().map(hub).collect()
}

fn turn_between(a: DQuat, b: DQuat) -> f64 {
    a.angle_between(b)
}

#[test]
fn a_part_of_next_to_no_mass_changes_nothing_by_going() {
    let mut craft = shipped_truck();
    let flap = craft.vehicle_parts.iter_mut().find(|p| p.id == MUDFLAP);
    flap.unwrap().mass = 1.0e-6;
    let rest = without(&craft, MUDFLAP);
    let (mut whole, ground) = on_rough_ground(&craft, 1.0);
    let mut less = whole.going_on(&craft, &rest).unwrap();
    for (a, b) in hubs(&whole).iter().zip(hubs(&less)) {
        assert!(a.distance(b) < 1.0e-6, "a hub jumped from {a} to {b}");
    }
    drive(&mut whole, &ground, 2.0);
    drive(&mut less, &ground, 2.0);

    let (a, b) = (&whole.rover, &less.rover);
    assert!(a.body.velocity.length() > 5.0);
    let apart = origin(&whole, &craft).distance(origin(&less, &rest));
    assert!(apart < 1.0e-3, "{apart} m apart");
    let faster = a.body.velocity.distance(b.body.velocity);
    assert!(faster < 1.0e-3, "{faster} m/s apart");
    let spin = a
        .body
        .angular_velocity()
        .distance(b.body.angular_velocity());
    assert!(spin < 1.0e-3, "{spin} rad/s apart");
    let damage = |r: &Rover| -> Vec<[bool; 4]> {
        let of = |w: &Wheel| [w.tire_blown, w.rim_bent, w.damper_blown, w.inert];
        r.wheels.iter().map(of).collect()
    };
    let [no, yes] = [false, true];
    let want = [
        [yes, no, no, no],
        [no, yes, no, no],
        [no, no, yes, no],
        [no, no, no, no],
    ];
    assert_eq!(damage(a), want);
    assert_eq!(damage(b), want);
    for (a, b) in a.wheels.iter().zip(&b.wheels) {
        let pairs = [
            (a.radius, b.radius),
            (a.grip_scale, b.grip_scale),
            (a.rolling_scale, b.rolling_scale),
            (a.steer_bias, b.steer_bias),
            (a.steer, b.steer),
            (a.wheel_inertia, b.wheel_inertia),
        ];
        assert!(pairs.iter().all(|(a, b)| a == b), "{pairs:?}");
        assert!((a.damping / b.damping - 1.0).abs() < 1.0e-6);
        assert!((a.spin - b.spin).abs() < 1.0e-2, "{} {}", a.spin, b.spin);
    }
    let fuel = [&whole, &less].map(|a| a.powertrain.fraction());
    assert!(
        fuel[0] < 0.9 && (fuel[0] - fuel[1]).abs() < 1.0e-9,
        "{fuel:?}"
    );
}

#[test]
fn the_rest_is_where_it_was_and_moving_as_it_was() {
    let craft = shipped_truck();
    let rest = without(&craft, CAB);
    let (mut whole, _) = on_rough_ground(&craft, 1.3);
    whole
        .rover
        .apply_external(DVec3::new(50.0, 0.0, -300.0), DVec3::X * 20.0);
    whole.rover.wheels[3].brake = 12.0;
    whole.rover.hull_penetration = 0.02;
    whole.rover.wheels[3].hold_anchor = Some(DVec3::new(0.1, 0.0, 0.2));
    let less = whole.going_on(&craft, &rest).unwrap();
    let (a, b) = (&whole.rover, &less.rover);
    assert!(a.body.position.distance(b.body.position) > 0.05);
    assert!(a.body.angular_velocity().length() > 0.05);
    assert!(origin(&whole, &craft).distance(origin(&less, &rest)) < 1.0e-9);
    let faster = origin_speed(&whole, &craft).distance(origin_speed(&less, &rest));
    assert!(faster < 1.0e-9, "{faster} m/s");
    assert_eq!(a.body.orientation, b.body.orientation);
    let spin = a
        .body
        .angular_velocity()
        .distance(b.body.angular_velocity());
    assert!(spin < 1.0e-9, "{spin} rad/s");
    assert_eq!(
        (a.contact_jitter, a.last_total_normal, a.hull_penetration),
        (b.contact_jitter, b.last_total_normal, b.hull_penetration),
    );
    // A push that was waiting turns the origin as it would have.
    let about = |a: &RoverAssembly, craft| {
        let arm = a.rover.body.position - origin(a, craft);
        a.rover.external_torque + arm.cross(a.rover.external_force)
    };
    assert_eq!(a.external_force, b.external_force);
    assert!(about(&whole, &craft).distance(about(&less, &rest)) < 1.0e-9);
    for (i, (a, b)) in hubs(&whole).iter().zip(hubs(&less)).enumerate() {
        assert!((a.y - b.y).abs() < 1.0e-9, "hub {i}: {a} {b}");
        assert!(a.distance(b) < 1.0e-3, "hub {i}: {a} {b}");
    }
    for (a, b) in a.wheels.iter().zip(&b.wheels) {
        assert_eq!(
            (a.spin, a.steer, a.drive_torque, a.axle_drop_vel),
            (b.spin, b.steer, b.drive_torque, b.axle_drop_vel),
        );
        assert_eq!(a.brake, b.brake);
        assert_eq!(
            (a.grip_anchor, a.hold_anchor, a.tire_contact, a.slip_ratio),
            (b.grip_anchor, b.hold_anchor, b.tire_contact, b.slip_ratio),
        );
        assert!(b.stiffness < a.stiffness, "sized to what is left");
    }
}

#[test]
fn it_drives_with_what_it_still_has() {
    let craft = shipped_truck();
    let (mut whole, _) = on_rough_ground(&craft, 0.5);
    assert!(whole.powertrain.drive_torque(1.0, 0.01) > 1000.0);
    for (part, what) in [(TANK, "tank"), (POWERTRAIN, "engine")] {
        let mut less = whole.going_on(&craft, &without(&craft, part)).unwrap();
        let torque = less.powertrain.drive_torque(1.0, 0.01);
        assert_eq!(torque, 0.0, "without its {what}");
    }
    let rest = without(&craft, FRONT_AXLE);
    let less = whole.going_on(&craft, &rest).unwrap();
    assert_eq!(less.wheel_parts, [Some(31), Some(32)]);
    assert_eq!((less.steer.len(), less.drive.len()), (0, 2));
    // The wheels that are left were the third and the fourth.
    assert_eq!(less.rover.wheels[0].spin, whole.rover.wheels[2].spin);
    assert!(less.rover.wheels[0].damper_blown && !less.rover.wheels[1].damper_blown);
    let axles = [FRONT_AXLE, 30];
    let none = axles.iter().fold(craft.clone(), |c, &id| without(&c, id));
    assert!(whole.going_on(&craft, &none).is_none());
}

#[test]
fn a_stations_lost_wheel_stays_lost() {
    use crate::rover::tests::chassis_with_stations;
    let mut craft = chassis_with_stations();
    craft.vehicle_parts = shipped_truck().vehicle_parts;
    let mut a = assemble_rover(&craft, DVec3::Y * 2.0, GRAVITY).unwrap();
    let stations = a.wheel_parts.iter().filter(|p| p.is_none()).count();
    assert!(stations >= 2);
    let lost_one = a.steer[0];
    assert!(lost_one < stations && a.drive.contains(&lost_one));
    a.rover.wheels[lost_one].inert = true;
    let other = usize::from(lost_one == 0);
    a.rover.wheels[other].spin = 3.0;
    let less = a.going_on(&craft, &without(&craft, FRONT_AXLE)).unwrap();
    let wheels = &less.rover.wheels;
    let lost: Vec<bool> = wheels.iter().map(|w| w.inert).collect();
    assert_eq!(lost.iter().filter(|l| **l).count(), 1);
    assert!(lost[lost_one] && wheels[other].spin == 3.0);
    assert!(!less.steer.contains(&lost_one) && !less.drive.contains(&lost_one));
    assert!(less.drive.contains(&other));
    // With no wheel but lost ones there is nothing to go on on.
    for w in &mut a.rover.wheels[..stations] {
        w.inert = true;
    }
    let mut bare = without(&craft, FRONT_AXLE);
    bare.remove_vehicle_part(30);
    assert!(a.going_on(&craft, &bare).is_none());
}

/// The place and speed that [`Stance`] gives a part are those of the simulated wheels.
#[test]
fn a_parts_speed_is_how_its_place_changes() {
    let craft = shipped_truck();
    let (mut a, ground) = on_rough_ground(&craft, 1.3);
    let com = com_of(&craft);
    let mut rolled = [0.3; 4];
    let world = |a: &RoverAssembly, rolled: &[f64; 4]| {
        let gear = RunningGear::of(&craft, &a.rover, com, &a.wheel_parts, rolled);
        let stance = Stance::new(&craft, &gear);
        let b = a.rover.body;
        let of = |id: u32| {
            let part = craft.vehicle_part(id).unwrap();
            // A point off every axis of the part.
            let built = part.place + DVec3::new(0.1, 0.2, 0.3);
            let (at, (speed, turning)) = (stance.part(part), stance.speed(part, built));
            let arm = b.orientation * (at.point(built) - com);
            (
                b.position + arm,
                b.orientation * at.turn,
                b.velocity + b.angular_velocity().cross(arm) + b.orientation * speed,
                b.angular_velocity() + b.orientation * turning,
            )
        };
        [23, FRONT_AXLE, 27, CAB].map(of)
    };
    let before = world(&a, &rolled);
    a.rover.step(&ground, SUBSTEP_DT);
    for (r, w) in rolled.iter_mut().zip(&a.rover.wheels) {
        *r += w.spin * SUBSTEP_DT;
    }
    let after = world(&a, &rolled);
    for (i, (was, is)) in before.iter().zip(&after).enumerate() {
        let speed = (is.0 - was.0) / SUBSTEP_DT;
        let told = (was.2 + is.2) / 2.0;
        assert!(speed.distance(told) < 0.05, "{i}: {speed} against {told}");
        let turned = (is.1 * was.1.inverse()).normalize();
        let turned = if turned.w < 0.0 { -turned } else { turned };
        let spin = turned.to_scaled_axis() / SUBSTEP_DT;
        let told = (was.3 + is.3) / 2.0;
        assert!(spin.distance(told) < 0.1, "{i}: {spin} against {told}");
    }
    let wheel = &after[0];
    assert!(wheel.3.length() > 10.0, "it rolls at {} rad/s", wheel.3);
    assert!(
        turn_between(after[1].1, after[3].1) > 1.0e-3,
        "the axle tilts"
    );
}
