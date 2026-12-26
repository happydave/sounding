use std::io::Write;
use std::sync::{Arc, LazyLock, Mutex};

use bevy::log::tracing::subscriber::with_default;
use bevy::math::{DQuat, DVec3};

use sounding_sim::debris::{Loose, Shape};
use sounding_sim::rover::{assemble_rover, Rover, SUBSTEP_DT};
use sounding_sim::terrain::Terrain;
use sounding_sim::vehicle::breaking::{judge, Hit};
use sounding_sim::vehicle::catalogue::{VehicleCatalogue, SHIPPED_CATALOGUE_ID};
use sounding_sim::voxel::VoxelCraft;

use crate::vehicle_render::tests::{content, shipped_truck};
use crate::workshop_scene::ground::{TestGround, ROVER_GRAVITY, ROVER_TEST_RAMP};
use crate::workshop_scene::obstacles::{rover_obstacle_contact, vehicle_obstacles, Obstacle};
use crate::workshop_scene::tests::{on_the_pad, wheeled_lattice};
use crate::workshop_scene::world::WorkshopWorld;

use super::*;

static CATALOGUE: LazyLock<VehicleCatalogue> =
    LazyLock::new(|| VehicleCatalogue::load(&content(), SHIPPED_CATALOGUE_ID).unwrap());

const FRAME: u32 = 1;
const FUEL_TANK: u32 = 3;
const FRONT_BUMPER: u32 = 5;
const REAR_BUMPER: u32 = 6;
const CAB: u32 = 11;
const MIRROR_LEFT: u32 = 12;
const BED: u32 = 15;
const FRONT_AXLE: u32 = 22;
const FRONT_LEFT: u32 = 23;
const FRONT_RIGHT: u32 = 24;
const REAR_LEFT: u32 = 31;
const REAR_RIGHT: u32 = 32;

/// Where the wall's near face is, ahead of the truck's nose, in the crashes below (m).
const GAP: f64 = 0.5;

fn step(rs: &mut RoverState) {
    rs.advance(SUBSTEP_DT, &CATALOGUE);
}

fn run(rs: &mut RoverState, seconds: f64) {
    for _ in 0..(seconds / SUBSTEP_DT).round() as usize {
        step(rs);
    }
}

/// Blows a wheel's tyre and nothing else of it.
fn blow(rover: &mut Rover, wheel: usize) {
    let speed = 0.75 * rover.wheels[wheel].shear_speed;
    let done = rover.impact_at_site(speed, DVec3::Z, ContactSite::Tire(wheel));
    assert_eq!(done.blown_tires, [wheel]);
    assert!(done.sheared.is_empty() && done.bent_rims.is_empty());
}

fn driven(rs: &RoverState) -> &Driven {
    rs.driven.as_ref().expect("it still drives")
}

fn driven_mut(rs: &mut RoverState) -> &mut Driven {
    rs.driven.as_mut().expect("it still drives")
}

/// The truck standing on the pad with `obstacles` about it.
fn truck_with(obstacles: Vec<Obstacle>) -> RoverState {
    let mut rs = on_the_pad(shipped_truck());
    rs.in_hit = vec![false; obstacles.len()];
    rs.obstacles = obstacles;
    run(&mut rs, 1.0);
    rs
}

/// Sets it going ahead at `speed`, its wheels rolling.
fn go(rs: &mut RoverState, speed: f64) {
    let rover = &mut driven_mut(rs).asm.rover;
    rover.body.velocity = DVec3::Z * speed;
    for w in &mut rover.wheels {
        w.spin = speed / w.radius;
    }
}

fn nose(rs: &RoverState) -> f64 {
    let craft = shipped_truck();
    let ahead = craft.vehicle_parts.iter().flat_map(|p| &p.boxes);
    let ahead = ahead.map(|b| b.center.z + b.half_extents.z);
    ahead.fold(f64::NEG_INFINITY, f64::max) - rs.com.z
}

/// A wall wider than the truck, its near face `gap` ahead of the truck's nose.
fn wall(rs: &RoverState, gap: f64) -> Obstacle {
    let z = driven(rs).asm.rover.body.position.z + nose(rs) + gap + 0.25;
    Obstacle::new(DVec3::new(0.0, 0.5, z), DVec3::new(2.0, 0.5, 0.25))
}

/// A rock 0.45 m high in the way of the left front wheel and of nothing beside it, `gap` ahead of the
/// wheel.
fn rock(rs: &RoverState, gap: f64) -> Obstacle {
    let craft = shipped_truck();
    let tyre = craft.vehicle_part(FRONT_LEFT).unwrap().boxes[0];
    let front = tyre.center.z + tyre.half_extents.z - rs.com.z;
    let z = driven(rs).asm.rover.body.position.z + front + gap + 0.21;
    Obstacle::new(DVec3::new(0.71, 0.225, z), DVec3::new(0.21, 0.225, 0.21))
}

/// The truck at `speed`, with what `obstacles` gives for where it stands.
fn truck_at(speed: f64, obstacles: impl FnOnce(&RoverState) -> Vec<Obstacle>) -> RoverState {
    let mut rs = truck_with(Vec::new());
    rs.obstacles = obstacles(&rs);
    rs.in_hit = vec![false; rs.obstacles.len()];
    go(&mut rs, speed);
    rs
}

fn at_the_wall(speed: f64) -> RoverState {
    truck_at(speed, |rs| vec![wall(rs, GAP)])
}

fn at_the_rock(speed: f64) -> RoverState {
    truck_at(speed, |rs| vec![rock(rs, GAP)])
}

/// What came off in one substep.
struct Break {
    /// Which substep it was.
    at: usize,
    /// The craft before it, and its speed ahead before and after.
    craft: VoxelCraft,
    before: f64,
    after: Option<f64>,
    /// The top part of each new piece, and its speed ahead.
    pieces: Vec<(u32, f64)>,
}

impl Break {
    fn tops(&self) -> Vec<u32> {
        self.pieces.iter().map(|(top, _)| *top).collect()
    }

    /// Asserts that what came off, and the speeds left, are the rule's for a hit on `struck`.
    fn assert_judged(&self, struck: u32) {
        let hit = judge(&self.craft, struck, self.before);
        let tops: Vec<u32> = hit.pieces.iter().map(|p| p.top).collect();
        assert_eq!(self.tops(), tops);
        for (p, (_, speed)) in hit.pieces.iter().zip(&self.pieces) {
            assert!((speed - p.left).abs() < 0.01, "{}: {speed}, {p:?}", p.top);
        }
        let after = self.after.expect("it still drives");
        let left = hit.left.unwrap_or(self.before);
        assert!((after - left).abs() < 0.01, "{after}, {hit:?}");
    }
}

fn top(piece: &Loose) -> u32 {
    piece.craft.vehicle_root().unwrap().id
}

fn breaks(rs: &mut RoverState, seconds: f64) -> Vec<Break> {
    let mut found = Vec::new();
    for at in 0..(seconds / SUBSTEP_DT).round() as usize {
        let had = rs.debris.pieces.len();
        let Some(was) = &rs.driven else { break };
        let (craft, before) = (was.craft.clone(), was.asm.rover.body.velocity.z);
        // As `step` does, but for a look at the pieces before anything pushes them.
        rs.step_rover(&CATALOGUE);
        let new = rs.debris.pieces[had..].iter();
        let pieces: Vec<_> = new.map(|p| (top(p), p.body.velocity.z)).collect();
        rs.with_debris(|debris, around| debris.step(around, SUBSTEP_DT));
        if !pieces.is_empty() {
            let after = rs.driven.as_ref().map(|d| d.asm.rover.body.velocity.z);
            println!("substep {at}: {before:.3} -> {after:.3?}, {pieces:.3?}");
            found.push(Break {
                at,
                craft,
                before,
                after,
                pieces,
            });
        }
    }
    found
}

fn line(rs: &RoverState) -> String {
    rs.last_impact
        .as_ref()
        .map_or(String::new(), |l| l.line.clone())
}

#[test]
fn a_gentle_hit_takes_nothing_off_and_the_wall_holds_the_truck() {
    for speed in [3.0, 7.0] {
        let mut rs = at_the_wall(speed);
        let face = rs.obstacles[0].body.position.z - 0.25;
        assert_eq!(breaks(&mut rs, 5.0).len(), 0);
        let d = driven(&rs);
        assert_eq!(d.craft, shipped_truck());
        assert!(d.asm.rover.wheels.iter().all(|w| !w.inert));
        let ahead = d.asm.rover.body.position.z + nose(&rs) - face;
        let going = d.asm.rover.body.velocity.length();
        println!("{speed} m/s: {ahead:.4} m into the wall, at {going:.4} m/s");
        assert!(ahead < 0.01 && going < 0.05);
        assert!(
            line(&rs).ends_with("(Front bumper) · intact"),
            "{}",
            line(&rs)
        );
    }
}

#[test]
fn a_crash_at_full_speed_takes_the_bumper_and_then_what_the_frame_shakes_loose() {
    let mut rs = at_the_wall(18.0);
    let found = breaks(&mut rs, 0.2);
    assert_eq!(found.len(), 2);
    assert_eq!(found[0].tops(), [FRONT_BUMPER]);
    found[0].assert_judged(FRONT_BUMPER);
    found[1].assert_judged(FRAME);
    assert!(found[1].tops().contains(&CAB) && found[1].before > 16.0);
    let mut fastest = 0.0_f64;
    for _ in 0..(2.0 / SUBSTEP_DT) as usize {
        step(&mut rs);
        let speeds = rs.debris.pieces.iter().map(|p| p.body.velocity.length());
        fastest = speeds.fold(fastest, f64::max);
    }
    println!("the fastest piece: {fastest:.2} m/s");
    assert!(fastest < 19.0);
    // Its fuel tank went with the rest.
    rs.throttle = -1.0;
    run(&mut rs, 3.0);
    let going = driven(&rs).asm.rover.body.velocity.length();
    assert!(going < 0.05, "{going}");
    assert_eq!(driven(&rs).asm.rover.wheels.len(), 4);
}

#[test]
fn a_rock_takes_a_wheel_and_at_more_speed_its_axle() {
    let mut rs = at_the_rock(9.0);
    let found = breaks(&mut rs, 0.1);
    assert_eq!(found[0].tops(), [FRONT_LEFT]);
    found[0].assert_judged(FRONT_LEFT);
    assert!(line(&rs).ends_with("(Wheel) · lost Wheel"), "{}", line(&rs));

    let mut rs = at_the_rock(14.0);
    let found = breaks(&mut rs, 0.1);
    assert_eq!(found[0].tops(), [FRONT_LEFT]);
    assert_eq!(found[1].tops(), [FRONT_AXLE]);
    found[0].assert_judged(FRONT_LEFT);
    found[1].assert_judged(FRONT_AXLE);
    let axle = &rs.debris.pieces[1].craft;
    assert!(axle.vehicle_part(FRONT_RIGHT).is_some());
    assert_eq!(driven(&rs).asm.rover.wheels.len(), 2);
}

/// A hit that takes these parts off, each a piece of its own, and no speed.
fn takes(rs: &RoverState, tops: &[u32]) -> Hit {
    let craft = &driven(rs).craft;
    let mut hit = nothing(craft);
    for &top in tops {
        let parts = craft.vehicle_subtree(top);
        hit.kept.retain(|id| !parts.contains(id));
        hit.pieces.push(Piece {
            top,
            parts,
            load: 0.0,
            strength: 0.0,
            left: 0.0,
        });
    }
    hit
}

fn take_off(rs: &mut RoverState, tops: &[u32]) {
    let hit = takes(rs, tops);
    rs.come_off(&hit, DVec3::ZERO, 0.0);
}

#[test]
fn a_truck_without_a_front_wheel_drives_on_and_pulls_to_that_side() {
    let turned = |lost: &[u32]| {
        let mut rs = truck_with(Vec::new());
        go(&mut rs, 4.0);
        if !lost.is_empty() {
            take_off(&mut rs, lost);
        }
        rs.throttle = 1.0;
        run(&mut rs, 2.0);
        let body = &driven(&rs).asm.rover.body;
        let ahead = body.orientation * DVec3::Z;
        println!(
            "less {lost:?}: {:.2} at {:.2} m/s",
            ahead.x,
            body.velocity.length()
        );
        assert!(body.velocity.length() > 2.0);
        ahead.x
    };
    assert!(turned(&[]).abs() < 0.01);
    assert!(turned(&[FRONT_LEFT]) > 0.05);
    assert!(turned(&[FRONT_RIGHT]) < -0.05);
}

#[test]
fn a_lost_wheel_leaves_its_end_of_the_axle_where_it_was() {
    let mut rs = truck_with(Vec::new());
    driven_mut(&mut rs).asm.rover.body.position.y += 0.3;
    go(&mut rs, 4.0);
    run(&mut rs, 0.2);
    let wheel = |rs: &RoverState| *rs.gear().wheel(FRONT_LEFT).unwrap();
    let was = wheel(&rs);
    assert!(was.hub_speed.length() > 0.01 && was.spin > 1.0, "{was:?}");
    take_off(&mut rs, &[FRONT_LEFT]);
    let left = WheelState {
        lost: true,
        hub_speed: DVec3::ZERO,
        spin: 0.0,
        ..was
    };
    assert_eq!(wheel(&rs), left);
    run(&mut rs, 0.2);
    assert_eq!(wheel(&rs), left);
}

#[test]
fn a_mirror_comes_off_at_the_post() {
    let mut rs = truck_with(vehicle_obstacles(&shipped_truck()));
    let post = rs.obstacles[3].body.position;
    // The mirror reaches 1.17 m to the side, and the rest of the truck 0.96.
    let mirror = shipped_truck().vehicle_part(MIRROR_LEFT).unwrap().place.z - rs.com.z;
    let at = post.z - 0.15 - mirror - 0.3;
    let body = &mut driven_mut(&mut rs).asm.rover.body;
    (body.position.x, body.position.z) = (post.x - 0.15 - 1.07, at);
    go(&mut rs, 2.0);
    let found = breaks(&mut rs, 2.0);
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].tops(), [MIRROR_LEFT]);
    found[0].assert_judged(MIRROR_LEFT);
    let left = found[0].after.unwrap() / found[0].before;
    assert!((left - 1.97 / 2.0).abs() < 0.005, "{left}");
}

#[test]
fn rough_ground_and_a_jump_off_the_ramp_take_nothing_off() {
    let ramp = Terrain {
        amplitude: 0.0,
        ramp: Some(ROVER_TEST_RAMP),
        ..Default::default()
    };
    let before_ramp = DVec3::new(ROVER_TEST_RAMP.center_x, 0.0, -2.5);
    for (what, ground, at, speed, throttle, seconds) in [
        ("rough", Terrain::default(), DVec3::Y * 1.5, 8.0, 1.0, 30.0),
        ("the ramp", ramp, before_ramp, 6.0, 0.5, 4.0),
    ] {
        let mut rs = truck_with(Vec::new());
        rs.ground = TestGround::Flat(ground);
        driven_mut(&mut rs).asm.rover.body.position += at;
        go(&mut rs, speed);
        rs.throttle = throttle;
        let (mut hardest, mut went) = (0.0_f64, 0.0);
        for _ in 0..(seconds / SUBSTEP_DT) as usize {
            step(&mut rs);
            hardest = hardest.max(driven(&rs).fall_peak);
            went += driven(&rs).asm.rover.body.velocity.length() * SUBSTEP_DT;
        }
        println!(
            "{what}: {went:.0} m, the hardest landing {hardest:.2} m/s: {}",
            line(&rs)
        );
        assert!(rs.debris.pieces.is_empty());
        assert_eq!(driven(&rs).craft, shipped_truck());
        assert!(hardest > 3.0 && line(&rs).contains("(landing)"));
    }
}

#[test]
fn a_hit_is_judged_once_and_leaning_on_the_wall_is_none() {
    let mut rs = at_the_wall(7.0);
    for _ in 0..(GAP / 7.0 / SUBSTEP_DT) as usize + 20 {
        step(&mut rs);
    }
    assert!(line(&rs).starts_with("impact: "));
    // Another hit would be written here.
    (rs.last_impact, rs.watch) = (None, None);
    run(&mut rs, 2.0);
    assert_eq!(line(&rs), "");
    // It has rolled back from the wall. Now it stands against it.
    rs.obstacles = vec![wall(&rs, 0.001)];
    rs.throttle = 1.0;
    run(&mut rs, 10.0);
    assert_eq!(line(&rs), "");
    assert_eq!(driven(&rs).craft, shipped_truck());
}

#[test]
fn a_truck_dropped_from_four_metres_loses_its_wheels() {
    let mut rs = truck_with(Vec::new());
    driven_mut(&mut rs).asm.rover.body.position.y += 4.0;
    run(&mut rs, 1.5);
    assert!(rs.driven.is_none());
    let tops: Vec<u32> = rs.debris.pieces.iter().map(top).collect();
    assert_eq!(
        tops,
        [FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT, FRAME]
    );
    assert!(
        line(&rs).ends_with("(landing) · lost 4 parts"),
        "{}",
        line(&rs)
    );
    run(&mut rs, 10.0);
    for p in &rs.debris.pieces {
        let (at, speed) = (p.body.position, p.body.velocity.length());
        println!("{} at {at:.2}, {speed:.3} m/s", top(p));
        assert!(speed < 0.1 && at.y < 1.5);
    }
}

#[test]
fn the_obstacles_touched_in_one_substep_are_judged_in_turn() {
    for rock_first in [false, true] {
        let mut rs = truck_at(14.0, |rs| {
            let both = [wall(rs, GAP), rock(rs, GAP)];
            let mut both = Vec::from(both);
            if rock_first {
                both.reverse();
            }
            both
        });
        let found = breaks(&mut rs, 0.045);
        let mut struck = [FRONT_BUMPER, FRONT_LEFT];
        if rock_first {
            struck.reverse();
        }
        assert_eq!(found.len(), 2);
        assert_eq!(found[1].at, found[0].at + 1);
        for (b, struck) in found.iter().zip(struck) {
            assert_eq!(b.tops(), [struck]);
            b.assert_judged(struck);
        }
    }
}

#[test]
fn a_frame_and_wheels_alone_lose_nothing_but_wheels() {
    let mut craft = shipped_truck();
    let axle_or_wheel = |id: u32| [FRAME, FRONT_AXLE, 30].contains(&id);
    craft
        .vehicle_parts
        .retain(|p| axle_or_wheel(p.id) || p.is_wheel());
    let mut rs = on_the_pad(craft);
    run(&mut rs, 1.0);
    let z = driven(&rs).asm.rover.body.position.z;
    rs.obstacles = vec![Obstacle::new(
        DVec3::new(0.0, 0.7, z + 2.6),
        DVec3::new(0.4, 0.2, 0.05),
    )];
    rs.in_hit = vec![false];
    go(&mut rs, 9.0);
    assert_eq!(breaks(&mut rs, 0.5).len(), 0);
    assert!(line(&rs).contains("(Frame)"), "{}", line(&rs));
}

/// A part the catalogue does not name comes off, and is told of, under the name it has.
#[test]
fn an_unknown_part_comes_off_as_its_boxes() {
    let mut craft = shipped_truck();
    let cab = craft.vehicle_parts.iter_mut().find(|p| p.id == CAB);
    cab.unwrap().name = "tray".into();
    let boxes = craft.vehicle_part(CAB).unwrap().boxes.clone();
    let hit = judge(&craft, FRAME, 16.5);
    let mut rs = on_the_pad(craft);
    rs.come_off(&hit, DVec3::ZERO, 16.5);
    let mut pieces = rs.debris.pieces.iter();
    let tray = pieces.find(|p| top(p) == CAB).expect("it came off");
    assert_eq!(tray.craft.vehicle_part(CAB).unwrap().boxes, boxes);
    let report = Report {
        craft: &rs.lattice,
        catalogue: &CATALOGUE,
        struck: Some(FRAME),
        closing: 16.5,
        pieces: &hit.pieces,
        outcome: &ImpactOutcome::default(),
    };
    assert!(report.log().contains("came off:      tray and "));
}

/// The left front wheel goes in the first of the 32 substeps of a frame.
#[test]
fn a_frame_goes_on_with_what_is_left() {
    let mut rs = truck_with(Vec::new());
    rs.obstacles = vec![rock(&rs, -0.004)];
    rs.in_hit = vec![false];
    go(&mut rs, 9.0);
    rs.throttle = 1.0;
    let d = driven_mut(&mut rs);
    for (i, w) in d.asm.rover.wheels.iter_mut().enumerate() {
        d.spin_angle[i] = 10.0 * i as f64;
        if d.asm.steer.contains(&i) {
            w.steer = 0.1;
        }
    }
    let rolled: Vec<_> = d
        .asm
        .wheel_parts
        .iter()
        .copied()
        .zip(d.spin_angle.clone())
        .collect();
    let going = d.asm.rover.wheels[0].spin;
    rs.advance(32.0 * SUBSTEP_DT, &CATALOGUE);

    assert_eq!(
        rs.debris.pieces.iter().map(top).collect::<Vec<_>>(),
        [FRONT_LEFT]
    );
    let d = driven(&rs);
    let parts: Vec<_> = d.asm.wheel_parts.iter().flatten().copied().collect();
    assert_eq!(parts, [FRONT_RIGHT, REAR_LEFT, REAR_RIGHT]);
    for (part, now) in d.asm.wheel_parts.iter().zip(&d.spin_angle) {
        let was = rolled.iter().find(|(p, _)| p == part).unwrap().1;
        let on = now - was - going * 32.0 * SUBSTEP_DT;
        assert!(on.abs() < 0.1, "{part:?} rolled {on} rad more");
    }
    assert_eq!(d.asm.steer, [0]);
    assert_eq!(d.asm.rover.wheels[0].steer, 0.1);
    assert!(d.asm.rover.wheels[1].drive_torque > 0.0);
    // The rock is in the lost wheel's place, and holds nothing back. The wheels still turn as fast as at
    // 9 m/s, and pull.
    let left = judge(&shipped_truck(), FRONT_LEFT, 9.0).left.unwrap();
    let speed = d.asm.rover.body.velocity.z;
    assert!(speed > left && speed < left + 0.2, "{speed}, {left}");
}

#[test]
fn a_loose_part_does_not_push_the_truck() {
    let pushing = |bumper: bool| {
        let mut rs = truck_with(Vec::new());
        if bumper {
            take_off(&mut rs, &[FRONT_BUMPER]);
            rs.driven = truck_with(Vec::new()).driven;
        }
        go(&mut rs, 3.0);
        rs.throttle = 0.5;
        run(&mut rs, 3.0);
        rs
    };
    let (alone, with) = (pushing(false), pushing(true));
    let (a, b) = (&driven(&alone).asm.rover, &driven(&with).asm.rover);
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
    let (bumper, truck) = (with.debris.pieces[0].body, b.body);
    println!(
        "the bumper at {}, the truck at {}",
        bumper.position, truck.position
    );
    assert!(bumper.position.z > truck.position.z, "it is pushed ahead");
}

/// Steps the truck, and asserts that the point everything is drawn from goes no farther in any substep than
/// its speed takes it.
fn runs_steadily(rs: &mut RoverState, seconds: f64) {
    let speed = |rs: &RoverState| match (&rs.driven, rs.root_piece()) {
        (Some(d), _) => {
            let b = &d.asm.rover.body;
            b.velocity.length() + b.angular_velocity().length() * (rs.com - d.com).length()
        }
        (None, Some(p)) => {
            let b = &p.body;
            b.velocity.length() + b.angular_velocity().length() * (rs.com - p.com()).length()
        }
        (None, None) => panic!("no root part"),
    };
    for _ in 0..(seconds / SUBSTEP_DT).round() as usize {
        let (at, before) = (rs.render_anchor(), speed(rs));
        step(rs);
        let moved = rs.render_anchor().distance(at);
        let most = before.max(speed(rs)) * SUBSTEP_DT;
        assert!(moved < most + 1.0e-4, "{moved} m where {most} was due");
    }
}

#[test]
fn the_view_goes_on_with_the_root_through_every_break() {
    let mut rs = at_the_wall(18.0);
    runs_steadily(&mut rs, 0.5);
    assert!(rs.debris.pieces.len() > 10);
    for wheel in [FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT] {
        let at = rs.render_anchor();
        take_off(&mut rs, &[wheel]);
        let moved = rs.render_anchor().distance(at);
        assert!(moved < 1.0e-9, "{wheel}: {moved}");
        runs_steadily(&mut rs, 0.1);
    }
    assert!(rs.driven.is_none());
    runs_steadily(&mut rs, 1.0);

    let mut rs = truck_with(Vec::new());
    driven_mut(&mut rs).asm.rover.body.position.y += 4.0;
    runs_steadily(&mut rs, 3.0);
    assert!(rs.driven.is_none());
}

/// Collects what is logged while `f` runs.
fn logged(f: impl FnOnce()) -> String {
    #[derive(Clone, Default)]
    struct Kept(Arc<Mutex<Vec<u8>>>);
    impl Write for Kept {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().write(buf)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let kept = Kept::default();
    let to = kept.clone();
    let subscriber = bevy::log::tracing_subscriber::fmt()
        .with_writer(move || to.clone())
        .with_ansi(false)
        .without_time()
        .with_target(false)
        .with_level(false)
        .finish();
    with_default(subscriber, f);
    let text = kept.0.lock().unwrap().clone();
    String::from_utf8(text).unwrap()
}

#[test]
fn the_log_says_what_a_break_was() {
    let mut rs = at_the_wall(18.0);
    let text = logged(|| {
        while rs.debris.pieces.is_empty() {
            step(&mut rs);
        }
    });
    let block = "\
===== VEHICLE IMPACT (WI 3633) =====
struck:        Front bumper
closing speed: 17.97 m/s
result:        lost Front bumper
came off:      Front bumper and 0 on it: 1524.7 kN on a joint of 250.0 kN, 0.00 m/s left
====================================";
    assert_eq!(text.trim(), block);
}

/// It meets the wall with its other end, turned right round.
#[test]
fn a_truck_turned_round_loses_what_is_in_front_of_the_wall() {
    let mut rs = truck_with(Vec::new());
    let body = &mut driven_mut(&mut rs).asm.rover.body;
    body.orientation = DQuat::from_rotation_y(std::f64::consts::PI);
    rs.obstacles = vec![wall(&rs, GAP)];
    rs.in_hit = vec![false];
    go(&mut rs, 9.0);
    for w in &mut driven_mut(&mut rs).asm.rover.wheels {
        w.spin = -w.spin;
    }
    let found = breaks(&mut rs, 0.5);
    assert_eq!(found[0].tops(), [REAR_BUMPER]);
    found[0].assert_judged(REAR_BUMPER);
}

#[test]
fn a_struck_wheel_that_stays_on_is_damaged() {
    let mut rs = at_the_rock(7.0);
    let found = breaks(&mut rs, 0.1);
    assert!(found.is_empty());
    let wheels = &driven(&rs).asm.rover.wheels;
    let blown: Vec<bool> = wheels.iter().map(|w| w.tire_blown).collect();
    assert_eq!(blown, [true, false, false, false]);
    assert!(line(&rs).contains("(Wheel) · blew a tire"), "{}", line(&rs));
    // One that comes off is gone, not damaged.
    let mut rs = at_the_rock(9.0);
    breaks(&mut rs, 0.1);
    let wheels = &driven(&rs).asm.rover.wheels;
    assert!(wheels.iter().all(|w| !w.tire_blown));
}

/// With nothing to come off, a craft whose last wheel is sheared is a wreck in one piece.
#[test]
fn a_craft_on_stations_alone_is_a_wreck_without_them() {
    let mut craft = wheeled_lattice();
    craft.vehicle_parts = vec![shipped_truck().vehicle_root().unwrap().clone()];
    let mut rs = on_the_pad(craft);
    let mut shear = |wheels: std::ops::Range<usize>| {
        for i in wheels.clone() {
            driven_mut(&mut rs).asm.rover.wheels[i].inert = true;
        }
        let outcome = ImpactOutcome {
            sheared: wheels.collect(),
            ..Default::default()
        };
        rs.lose_landed(9.0, &outcome, &CATALOGUE);
        (rs.driven.is_some(), rs.debris.pieces.len())
    };
    assert_eq!(shear(0..3), (true, 0));
    assert_eq!(shear(3..4), (false, 1));
}

#[test]
fn a_hit_on_a_rim_is_on_its_wheel() {
    let mut rs = truck_with(Vec::new());
    let (body, w) = (
        &driven(&rs).asm.rover.body,
        &driven(&rs).asm.rover.wheels[0],
    );
    let hub = body.position + body.orientation * w.mount - DVec3::Y * w.collider_drop;
    let rim = hub + DVec3::Z * w.rim_radius * 0.5;
    assert!(!rs.hit(rim, DVec3::Z, 2.0, &CATALOGUE));
    assert!(line(&rs).contains("(Wheel)"), "{}", line(&rs));
}

/// What is left still touches the wall when its bumper goes, and that is a new hit.
#[test]
fn a_break_ends_the_hit() {
    let mut rs = truck_at(18.0, |rs| vec![wall(rs, -0.2)]);
    let found = breaks(&mut rs, 0.02);
    assert_eq!(found[0].tops(), [FRONT_BUMPER]);
    assert_eq!(found[1].at, found[0].at + 1);
    // So it is with whatever else the truck was in a hit on.
    let mut rs = truck_at(18.0, |rs| vec![wall(rs, -0.2), wall(rs, -0.2)]);
    rs.in_hit = vec![false, true];
    rs.step_rover(&CATALOGUE);
    assert_eq!(rs.debris.pieces.len(), 1);
    assert_eq!(rs.in_hit, [false, false]);
}

/// A truck with a voxel station at each corner as well, and a landing that shears a wheel of each kind.
#[test]
fn a_landing_is_told_and_slows_nothing() {
    let mut craft = wheeled_lattice();
    craft.vehicle_parts = shipped_truck().vehicle_parts;
    let mut rs = on_the_pad(craft);
    let speed = DVec3::new(1.0, -2.0, 3.0);
    let d = driven_mut(&mut rs);
    d.asm.rover.body.velocity = speed;
    let mut parts = d.asm.wheel_parts.iter();
    let wheel = parts.position(|p| *p == Some(FRONT_LEFT)).unwrap();
    for i in [0, wheel] {
        d.asm.rover.wheels[i].inert = true;
    }
    let holds = d.asm.rover.wheels[wheel].shear_speed;
    let mass = d.craft.vehicle_part(FRONT_LEFT).unwrap().mass;
    let outcome = ImpactOutcome {
        sheared: vec![0, wheel],
        ..Default::default()
    };
    let text = logged(|| rs.lose_landed(9.0, &outcome, &CATALOGUE));
    let [load, strength] = [9.0, holds].map(|v| mass * v * v / (2.0 * CRUSH) / 1.0e3);
    assert!(driven(&rs).craft.vehicle_part(FRONT_LEFT).is_none());
    let told = format!("Wheel and 0 on it: {load:.1} kN on a joint of {strength:.1} kN\n");
    assert!(text.contains(&told), "{text}");
    assert!(
        line(&rs).ends_with("lost Wheel, sheared a wheel"),
        "{}",
        line(&rs)
    );
    for v in [
        driven(&rs).asm.rover.body.velocity,
        rs.debris.pieces[0].body.velocity,
    ] {
        assert!(v.distance(speed) < 1.0e-6, "{v}");
    }
}

/// What pushes the loose pieces has the wheels as a hit or a landing left them.
#[test]
fn damaged_wheels_push_as_they_are() {
    let bare = |rs: &RoverState| {
        let d = driven(rs);
        format!(
            "{:?}",
            Shape::of_rover(&d.craft, &d.asm.rover, &d.asm.wheel_parts, d.com)
        )
    };
    let mut rs = at_the_rock(7.0);
    let whole = bare(&rs);
    assert_eq!(format!("{:?}", driven(&rs).pusher), whole);
    breaks(&mut rs, 0.1);
    assert!(driven(&rs).asm.rover.wheels[0].tire_blown);
    assert_ne!(bare(&rs), whole);
    assert_eq!(format!("{:?}", driven(&rs).pusher), bare(&rs));

    let mut rs = truck_with(Vec::new());
    blow(&mut driven_mut(&mut rs).asm.rover, 1);
    rs.lose_landed(4.0, &ImpactOutcome::default(), &CATALOGUE);
    assert_eq!(format!("{:?}", driven(&rs).pusher), bare(&rs));
}

/// A wheel of a voxel station has no joint. It is lost as a voxel rover's is, and the truck's parts stay on.
#[test]
fn a_stations_wheel_goes_by_its_shear_speed() {
    let struck = |share: f64| {
        let mut craft = wheeled_lattice();
        craft.vehicle_parts = shipped_truck().vehicle_parts;
        let mut rs = on_the_pad(craft);
        let d = driven(&rs);
        assert_eq!(d.asm.wheel_parts[0], None);
        let (body, w) = (&d.asm.rover.body, &d.asm.rover.wheels[0]);
        let hub = body.position + body.orientation * w.mount - DVec3::Y * w.collider_drop;
        let (tread, fails) = (hub + DVec3::Z * w.radius, w.shear_speed);
        assert!(!rs.hit(tread, DVec3::Z, fails * share, &CATALOGUE));
        rs
    };
    assert!(!driven(&struck(0.9)).asm.rover.wheels[0].inert);
    let rs = struck(1.1);
    let d = driven(&rs);
    assert!(d.asm.rover.wheels[0].inert && !d.asm.drive.contains(&0));
    assert_eq!(d.craft.vehicle_parts, shipped_truck().vehicle_parts);
    assert!(line(&rs).contains("sheared a wheel"), "{}", line(&rs));
}

#[test]
fn a_new_hit_starts_when_the_last_has_ended() {
    let mut rs = at_the_wall(5.0);
    let again = |rs: &mut RoverState| {
        (rs.last_impact, rs.watch) = (None, None);
        go(rs, 5.0);
        run(rs, 0.4);
        line(rs)
    };
    run(&mut rs, 1.0);
    assert!(line(&rs).contains("(Front bumper)"), "{}", line(&rs));
    // It was thrown back, and is off the wall.
    let told = again(&mut rs);
    assert!(told.contains("(Front bumper)"), "{told}");
    // It is off the wall, at whatever speed it was there.
    rs.in_hit = vec![true];
    rs.obstacles = vec![wall(&rs, 5.0)];
    step(&mut rs);
    assert!(!rs.in_hit[0]);
    // It slowed down against the wall without leaving it.
    rs.obstacles = vec![wall(&rs, -0.01)];
    rs.in_hit = vec![true];
    go(&mut rs, 0.5);
    step(&mut rs);
    let told = again(&mut rs);
    assert!(told.contains("(Front bumper)"), "{told}");
}

/// What the read-out says of a crash stays while the rover is watched, whatever it leans on next.
#[test]
fn a_hit_that_does_nothing_waits_for_the_watch_to_end() {
    let mut rs = truck_with(Vec::new());
    let ahead = driven(&rs).asm.rover.body.position + DVec3::Z * nose(&rs);
    assert!(rs.hit(ahead, DVec3::Z, 9.0, &CATALOGUE));
    rs.hit(ahead, DVec3::Z, 2.0, &CATALOGUE);
    rs.lose_landed(4.0, &ImpactOutcome::default(), &CATALOGUE);
    assert!(line(&rs).contains("lost Front bumper"), "{}", line(&rs));
    run(&mut rs, 3.0);
    assert!(rs.last_impact.as_ref().unwrap().watch.is_some());
    rs.hit(ahead, DVec3::Z, 2.0, &CATALOGUE);
    assert!(line(&rs).contains("2.0 m/s"), "{}", line(&rs));
    // One harmless hit takes the place of another at once.
    rs.hit(ahead, DVec3::Z, 2.5, &CATALOGUE);
    assert!(line(&rs).contains("2.5 m/s"), "{}", line(&rs));
}

#[test]
fn a_fall_goes_on_when_a_part_comes_off_in_the_air() {
    let mut rs = truck_with(Vec::new());
    driven_mut(&mut rs).asm.rover.body.position.y += 4.0;
    run(&mut rs, 0.75);
    let fell = driven(&rs).fall_peak;
    assert!(fell > 6.0);
    take_off(&mut rs, &[MIRROR_LEFT]);
    // A landing as hard, though it has no time to fall as fast again.
    driven_mut(&mut rs).asm.rover.body.velocity.y = 0.0;
    driven_mut(&mut rs).asm.rover.body.position.y = truck_with(Vec::new()).render_anchor().y;
    run(&mut rs, 0.2);
    assert!(
        line(&rs).contains(&format!("{fell:.1} m/s (landing)")),
        "{}",
        line(&rs)
    );
}

#[test]
fn what_drives_is_worked_out_again_at_a_break() {
    let mut rs = truck_with(Vec::new());
    (rs.throttle, rs.brake) = (1.0, 50.0);
    step(&mut rs);
    let braked = |rs: &RoverState| {
        let mut wheels = driven(rs).asm.rover.wheels.iter();
        wheels.all(|w| w.brake == 50.0)
    };
    assert!(braked(&rs));
    let pull = |rs: &RoverState| {
        let wheels = driven(rs).asm.rover.wheels.iter();
        wheels.map(|w| w.drive_torque).fold(0.0, f64::max)
    };
    assert!(pull(&rs) > 0.0);
    take_off(&mut rs, &[FUEL_TANK]);
    assert_eq!(pull(&rs), 0.0);
    assert!(braked(&rs));
    let d = driven(&rs);
    let sized = rover_obstacle_contact(&d.craft, &d.asm.rover, d.com);
    assert_eq!(format!("{:?}", d.obstacle_contact), format!("{sized:?}"));
}

/// The bed lies on the frame as deep in it as it was, also when that comes loose in its turn.
#[test]
fn a_piece_keeps_to_what_it_was_built_into_when_that_comes_loose_too() {
    let mut rs = truck_with(Vec::new());
    take_off(&mut rs, &[BED]);
    // The fastest it rises in so long.
    let rises = |rs: &mut RoverState, seconds: f64| {
        let mut fastest = 0.0_f64;
        for _ in 0..(seconds / SUBSTEP_DT) as usize {
            step(rs);
            fastest = fastest.max(rs.debris.pieces[0].body.velocity.y);
        }
        println!("{fastest:.3} m/s");
        fastest
    };
    // The truck rises on its springs without the bed, which is lifted with it.
    assert!(rises(&mut rs, 1.0) < 0.3);
    take_off(&mut rs, &[FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT]);
    assert!(rs.driven.is_none());
    assert!(rises(&mut rs, 0.1) < 0.1);
}

/// What comes off a vehicle lies on the ground there is; a voxel wreck on the level it broke at.
#[test]
fn a_piece_lies_on_the_ground_under_it() {
    let terrain = Terrain {
        amplitude: 0.0,
        ramp: Some(ROVER_TEST_RAMP),
        ..Default::default()
    };
    let r = ROVER_TEST_RAMP;
    let up_the_ramp = DVec3::new(r.center_x, 0.0, r.start_z + 0.6 * r.run);
    let height = 0.6 * r.run * r.angle.tan();

    let mut rs = truck_with(Vec::new());
    rs.ground = TestGround::Flat(terrain);
    take_off(&mut rs, &[FRONT_BUMPER]);
    rs.debris.pieces[0].body.position = up_the_ramp + DVec3::Y * (height + 0.5);
    run(&mut rs, 1.0);
    let at = rs.debris.pieces[0].body.position;
    println!("the bumper at {at}, the ramp at {height}");
    assert!(at.y > 0.5 * height && at.z > r.start_z);

    let mut rs = on_the_pad(wheeled_lattice());
    rs.ground = TestGround::Flat(terrain);
    let body = &mut driven_mut(&mut rs).asm.rover.body;
    body.position = up_the_ramp + DVec3::Y * (height + 1.0);
    let (body, load) = (*body, DVec3::X * 2.0e4 * body.mass);
    let pieces = sounding_sim::breakage::fracture_on_impact(&rs.lattice, &body, load);
    rs.shatter(pieces.unwrap());
    // Beside the ramp, where the pad is a good way below.
    rs.debris.pieces[0].body.position.x += 6.0;
    run(&mut rs, 2.0);
    let at = rs.debris.pieces[0].body.position;
    println!("the fragment at {at}");
    assert!(at.y > height && at.y < height + 1.0);
}

#[test]
fn a_report_names_up_to_three_things() {
    let craft = shipped_truck();
    let piece = |top: u32| Piece {
        top,
        parts: craft.vehicle_subtree(top),
        load: 0.0,
        strength: 0.0,
        left: 0.0,
    };
    let says = |tops: &[u32], outcome: &ImpactOutcome| {
        let pieces: Vec<Piece> = tops.iter().map(|&top| piece(top)).collect();
        let report = Report {
            craft: &craft,
            catalogue: &CATALOGUE,
            struck: None,
            closing: 5.0,
            pieces: &pieces,
            outcome,
        };
        report.result()
    };
    let none = ImpactOutcome::default();
    assert_eq!(says(&[], &none), "intact");
    let three = [FRONT_BUMPER, MIRROR_LEFT, BED];
    assert_eq!(says(&three, &none), "lost Front bumper, Mirror, Cargo bed");
    // The axle has eight on it, itself included.
    let four = [FRONT_BUMPER, MIRROR_LEFT, BED, FRONT_AXLE];
    assert_eq!(says(&four, &none), "lost 11 parts");
    let damaged = ImpactOutcome {
        sheared: vec![0, 1],
        blown_tires: vec![2],
        bent_rims: vec![2, 3],
        blown_dampers: vec![2],
        ..Default::default()
    };
    assert_eq!(
        says(&[BED], &damaged),
        "lost Cargo bed, 2 wheels sheared, blew a tire, 2 rims bent, blew a damper"
    );
}

#[test]
fn a_vehicles_course_stands_farther_out() {
    let craft = shipped_truck();
    let on = |craft: &VoxelCraft| {
        let asm = assemble_rover(craft, DVec3::ZERO, ROVER_GRAVITY).unwrap();
        let ground = TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        });
        let rs = WorkshopWorld::rover(asm, craft.clone(), ground)
            .rover
            .unwrap();
        let boxes = rs.obstacles.iter().map(|o| (o.body.position, o.half));
        boxes.collect::<Vec<_>>()
    };
    let small = [
        (DVec3::new(0.0, 0.5, 4.0), DVec3::new(2.0, 0.5, 0.25)),
        (DVec3::new(2.2, 0.4, 2.0), DVec3::splat(0.4)),
        (DVec3::new(-2.0, 0.35, 2.8), DVec3::splat(0.35)),
    ];
    assert_eq!(on(&wheeled_lattice()), small);
    let nose = nose(&on_the_pad(craft.clone()));
    let wall = nose + 30.0 + 0.25;
    let mut far = small
        .map(|(at, half)| (at + DVec3::Z * (wall - 4.0), half))
        .to_vec();
    far.push((
        DVec3::new(3.0, 1.5, nose + 15.0),
        DVec3::new(0.15, 1.5, 0.15),
    ));
    for ((at, half), (want, size)) in on(&craft).iter().zip(&far) {
        assert!(at.distance(*want) < 1e-9 && half == size, "{at}, {want}");
    }
    assert_eq!(on(&craft).len(), far.len());
}

/// Prints what a frame of 32 substeps takes, over the second after each start: the truck whole on its
/// course, after its first break at the wall at two speeds, and with every joint failed at once, on open
/// ground and at the wall. Run it by name, in a release build.
#[test]
#[ignore = "a measurement"]
fn the_time_of_a_frame() {
    let apart = |mut rs: RoverState| {
        let parts = shipped_truck().vehicle_parts.into_iter();
        let joined = parts.filter(|p| p.mounting.as_ref().is_some_and(|m| m.strength.is_some()));
        let tops: Vec<u32> = joined.map(|p| p.id).collect();
        let mut hit = takes(&rs, &tops);
        for p in &mut hit.pieces {
            p.parts.retain(|&id| id == p.top || !tops.contains(&id));
        }
        rs.come_off(&hit, DVec3::ZERO, 0.0);
        rs
    };
    let broken = |speed| {
        let mut rs = at_the_wall(speed);
        while rs.debris.pieces.is_empty() {
            step(&mut rs);
        }
        rs
    };
    let starts: [(&str, &dyn Fn() -> RoverState); 5] = [
        ("whole", &|| truck_with(vehicle_obstacles(&shipped_truck()))),
        ("the wall at 18 m/s", &|| broken(18.0)),
        ("the wall at 25 m/s", &|| broken(25.0)),
        ("apart", &|| apart(truck_at(18.0, |_| Vec::new()))),
        ("apart at the wall", &|| apart(at_the_wall(18.0))),
    ];
    for (what, start) in starts {
        for run in 0..5 {
            let mut rs = start();
            let mut frames = Vec::new();
            for _ in 0..60 {
                let start = std::time::Instant::now();
                rs.advance(32.0 * SUBSTEP_DT, &CATALOGUE);
                frames.push(start.elapsed().as_secs_f64() * 1.0e3);
            }
            let mean = frames.iter().sum::<f64>() / 60.0;
            let worst = frames.iter().copied().fold(0.0, f64::max);
            let pieces = rs.debris.pieces.len();
            println!("{what}, run {run}: {mean:.3} ms, {worst:.3} at worst, {pieces} pieces");
        }
    }
}

mod seen;

mod built;
