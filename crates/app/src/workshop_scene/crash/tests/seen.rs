//! What the drive Test draws, says and publishes of a crash.

use std::collections::HashMap;
use std::time::Duration;

use bevy::input::keyboard::Key;
use bevy::math::DQuat;
use bevy::time::TimeUpdateStrategy;

use super::*;
use crate::bus::GroundedRover;
use crate::replay::{ReplayCam, ReplayCommand, Replayable};
use crate::vehicle_render::{Piece as Drawn, VehicleRoot};
use crate::workshop_scene::markers::{
    RoverChassisMesh, RoverDeviceMesh, RoverFragmentMesh, RoverObstacleMesh, RoverRampMesh,
};
use crate::workshop_scene::mode::WorkshopMode;
use crate::workshop_scene::step::tests::read_out;
use crate::workshop_scene::vehicle::tests::{count, press, rover, rover_mut, toggle, workshop};
use sounding_sim::telemetry::RoverTelemetry;
use sounding_sim::voxel::{Device, DeviceKind, Material, Voxel};

/// The craft in the drive Test, standing on the pad.
pub(super) fn scene(craft: VoxelCraft) -> App {
    let mut app = workshop(craft);
    toggle(&mut app);
    for _ in 0..60 {
        app.update();
    }
    app
}

pub(super) fn state(app: &mut App) -> Mut<'_, RoverState> {
    rover_mut(app).map_unchanged(|world| world.rover.as_mut().expect("the craft is a rover"))
}

/// The truck at `speed`, its nose [`GAP`] short of the wall of the course.
fn scene_at_the_wall(speed: f64) -> App {
    let mut app = scene(shipped_truck());
    let rs = &mut *state(&mut app);
    let z = rs.obstacles[0].body.position.z - 0.25 - GAP - nose(rs);
    driven_mut(rs).asm.rover.body.position.z = z;
    go(rs, speed);
    app
}

/// The angle (rad) between two turns that are close. `angle_between` loses it in the rounding of an `f32`.
fn between(a: DQuat, b: DQuat) -> f64 {
    2.0 * (a.inverse() * b).xyz().length()
}

/// Where each drawn piece of the vehicle is in the world, by entity.
fn drawn(app: &mut App) -> HashMap<Entity, (u32, DVec3, DQuat)> {
    let anchor = rover(app).render_anchor();
    let world = app.world_mut();
    let mut roots = world.query_filtered::<&Transform, With<VehicleRoot>>();
    let root = *roots.single(world).unwrap();
    let mut pieces = world.query::<(Entity, &Drawn, &Transform)>();
    let place = |(e, piece, tf): (Entity, &Drawn, &Transform)| {
        let at = root.transform_point(tf.translation).as_dvec3() + anchor;
        (
            e,
            (piece.part, at, (root.rotation * tf.rotation).as_dquat()),
        )
    };
    pieces.iter(world).map(place).collect()
}

/// The speed (m/s) of a point `at` of a part, and how fast the part turns (rad/s).
fn moving(rs: &RoverState, part: u32, at: DVec3) -> (DVec3, DVec3) {
    let of = |b: &sounding_sim::active::ActiveBody| {
        let spin = b.angular_velocity();
        (b.velocity + spin.cross(at - b.position), spin)
    };
    let mut loose = rs.debris.pieces.iter();
    if let Some(p) = loose.find(|p| p.craft.vehicle_part(part).is_some()) {
        return of(&p.body);
    }
    let gear = rs.gear();
    let part = rs.lattice.vehicle_part(part).unwrap();
    let (speed, turning) = Stance::new(&rs.lattice, &gear).speed(part, part.place);
    let body = &driven(rs).asm.rover.body;
    let (whole, spin) = of(body);
    (
        whole + body.orientation * speed,
        spin + body.orientation * turning,
    )
}

#[test]
fn nothing_drawn_jumps_when_parts_come_off() {
    let taken = nothing_jumps(scene_at_the_wall(18.0));
    assert_eq!(taken.len(), 2);
    // Parts that had moved on the truck: a wheel that rolls and steers, and its axle.
    let mut app = scene(shipped_truck());
    let rs = &mut *state(&mut app);
    rs.obstacles = vec![rock(rs, GAP)];
    rs.in_hit = vec![false];
    go(rs, 14.0);
    let taken = nothing_jumps(app);
    assert_eq!(taken, [vec![FRONT_LEFT], vec![FRONT_AXLE]]);
}

/// Follows a crash a substep a frame, and asserts that each piece drawn moves as its part does. Gives the top
/// parts that each break took off.
fn nothing_jumps(mut app: App) -> Vec<Vec<u32>> {
    {
        let rs = &mut *state(&mut app);
        let d = driven_mut(rs);
        for (i, w) in d.asm.rover.wheels.iter_mut().enumerate() {
            d.spin_angle[i] = 0.7 * (i + 1) as f64;
            if d.asm.steer.contains(&i) {
                w.steer = 0.2;
            }
        }
        blow(&mut d.asm.rover, 1);
    }
    app.update();
    // A frame for each substep.
    let tick = Duration::from_secs_f64(SUBSTEP_DT);
    app.insert_resource(TimeUpdateStrategy::ManualDuration(tick));
    let first = drawn(&mut app);
    let (mut breaks, mut were) = (Vec::new(), first);
    let entities: Vec<Entity> = were.keys().copied().collect();
    let sizes = wheel_sizes(&mut app);
    assert!(sizes.windows(2).any(|w| w[0].1.y != w[1].1.y));
    for _ in 0..240 {
        let loose = rover(&app).debris.pieces.len();
        // Half a substep in hand, so that a tick of rounded nanoseconds is one.
        state(&mut app).accumulator = 0.5 * SUBSTEP_DT;
        app.update();
        let now = drawn(&mut app);
        let rs = rover(&app);
        let new = &rs.debris.pieces[loose..];
        if !new.is_empty() {
            breaks.push(new.iter().map(top).collect());
        }
        assert_eq!(now.len(), entities.len());
        for e in &entities {
            let ((part, was, turned), (_, at, turn)) = (were[e], now[e]);
            let (speed, spin) = moving(rs, part, at);
            let off = (at - was - speed * SUBSTEP_DT).length();
            assert!(off < 1.0e-3, "{part} moved {off} m more than its speed");
            let due = DQuat::from_scaled_axis(spin * SUBSTEP_DT) * turned;
            let off = between(turn, due);
            assert!(off < 1.0e-3, "{part} turned {off} rad more than its spin");
        }
        were = now;
    }
    assert_eq!(wheel_sizes(&mut app), sizes);
    breaks
}

/// The size of each piece drawn of a wheel.
fn wheel_sizes(app: &mut App) -> Vec<(Entity, Vec3)> {
    let craft = rover(app).lattice.clone();
    let world = app.world_mut();
    let mut q = world.query::<(Entity, &Drawn, &Transform)>();
    let all = q.iter(world);
    let mut sizes: Vec<_> = all
        .filter(|(_, p, _)| craft.vehicle_part(p.part).is_some_and(|p| p.is_wheel()))
        .map(|(e, _, tf)| (e, tf.scale))
        .collect();
    sizes.sort_by_key(|(e, _)| *e);
    sizes
}

#[test]
fn a_loose_part_stays_fixed_to_what_it_came_off_with() {
    let mut app = scene_at_the_wall(18.0);
    for _ in 0..6 {
        app.update();
    }
    let on_pieces = |app: &mut App| {
        let now = drawn(app);
        let mut fixed = HashMap::new();
        for p in &rover(app).debris.pieces {
            let back = p.body.orientation.inverse();
            for (e, (part, at, turn)) in &now {
                if p.craft.vehicle_part(*part).is_some() {
                    fixed.insert(*e, (back * (*at - p.body.position), back * *turn));
                }
            }
        }
        fixed
    };
    let then = on_pieces(&mut app);
    assert!(then.len() > 14);
    for _ in 0..60 {
        app.update();
    }
    let now = on_pieces(&mut app);
    for (e, (at, turn)) in &then {
        let (at_now, turn_now) = now[e];
        println!(
            "{:.1e} m, {:.1e} rad",
            at.distance(at_now),
            between(*turn, turn_now)
        );
        assert!(at.distance(at_now) < 1.0e-5 && between(*turn, turn_now) < 1.0e-5);
    }
}

/// A wheel that has come off is drawn at the size it had, and so is what it came off.
#[test]
fn a_lost_wheel_is_drawn_whole() {
    let mut app = scene(shipped_truck());
    let sizes = |app: &mut App| {
        let world = app.world_mut();
        let mut q = world.query_filtered::<(Entity, &Transform), With<Drawn>>();
        let mut all: Vec<_> = q.iter(world).map(|(e, tf)| (e, tf.scale)).collect();
        all.sort_by_key(|(e, _)| *e);
        all
    };
    // The springs are stretched to where the axle is, so the truck is not moved.
    let was = sizes(&mut app);
    // As in a landing, which shears it first.
    driven_mut(&mut state(&mut app)).asm.rover.wheels[0].inert = true;
    take_off(&mut state(&mut app), &[FRONT_LEFT]);
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
    app.update();
    for ((_, was), (_, now)) in was.iter().zip(sizes(&mut app)) {
        assert!(was.distance(now) < 0.01, "{was} and then {now}");
    }
}

/// Every recorded entity where it is.
fn recorded(app: &mut App) -> Vec<(Entity, Transform)> {
    let world = app.world_mut();
    let mut q = world.query_filtered::<(Entity, &Transform), With<Replayable>>();
    let mut all: Vec<_> = q.iter(world).map(|(e, tf)| (e, *tf)).collect();
    all.sort_by_key(|(e, _)| *e);
    all
}

/// How far ahead of the truck's root the wall and the ramp are drawn.
fn ahead(app: &mut App) -> [f32; 2] {
    let world = app.world_mut();
    let mut walls = world.query::<(&RoverObstacleMesh, &Transform)>();
    let wall = walls.iter(world).find(|(o, _)| o.0 == 0);
    let wall = wall.unwrap().1.translation.z;
    let mut ramps = world.query_filtered::<&Transform, With<RoverRampMesh>>();
    let ramp = ramps.single(world).unwrap().translation.z;
    let mut roots = world.query_filtered::<&Transform, With<VehicleRoot>>();
    let truck = roots.single(world).unwrap().translation.z;
    [wall - truck, ramp - truck]
}

#[test]
fn a_replay_shows_the_truck_whole_before_the_crash() {
    let mut app = scene_at_the_wall(18.0);
    let mut frames = vec![(recorded(&mut app), ahead(&mut app))];
    for _ in 0..40 {
        app.update();
        frames.push((recorded(&mut app), ahead(&mut app)));
    }
    assert!(rover(&app).debris.pieces.len() > 10);
    app.world_mut().write_message(ReplayCommand::Enter);
    for back in [39, 38, 20, 0] {
        let cam = app.world().resource::<ReplayCam>();
        let to = cam.len() as i32 - 1 - back;
        let by = if cam.is_playback() {
            to - cam.cursor() as i32
        } else {
            -back
        };
        app.world_mut().write_message(ReplayCommand::Scrub(by));
        app.update();
        let (poses, stood) = &frames[frames.len() - 1 - back as usize];
        assert_eq!(&recorded(&mut app), poses, "{back} frames back");
        assert_eq!(ahead(&mut app), *stood);
    }
    let nearest = frames
        .iter()
        .map(|(_, stood)| stood[0])
        .fold(f32::MAX, f32::min);
    assert!(frames[1].1[0] > nearest + 0.5);
}

#[test]
fn the_read_out_says_what_came_off() {
    let mut app = scene(shipped_truck());
    assert!(!read_out(&mut app).contains("parts:"));
    app = scene_at_the_wall(9.0);
    for _ in 0..10 {
        app.update();
    }
    let text = read_out(&mut app);
    for line in [
        "\nwheels: 4/4\nparts:  36 on, 1 off\n",
        "\nimpact: 9.0 m/s (Front bumper) · lost Front bumper",
    ] {
        assert!(text.contains(line), "{text}");
    }
    let mut lose = |tops: &[u32]| {
        take_off(&mut state(&mut app), tops);
        app.update();
        read_out(&mut app)
    };
    let text = lose(&[FRONT_LEFT]);
    assert!(
        text.contains("\nwheels: 3/4\nparts:  35 on, 2 off\n"),
        "{text}"
    );
    let text = lose(&[FRONT_RIGHT, REAR_LEFT, REAR_RIGHT]);
    assert!(
        text.contains("\nWRECKED — 6 piece(s)\ndriving ended · Backspace starts again"),
        "{text}"
    );
}

#[test]
fn the_bus_is_told_of_the_rover_and_the_pieces() {
    let told = |app: &App| -> RoverTelemetry {
        let told = &app.world().resource::<GroundedRover>().0;
        told.clone().expect("it is published")
    };
    let mut app = scene(shipped_truck());
    let whole = told(&app);
    assert_eq!((whole.vehicle_parts, whole.fractured), (Some(37), false));
    take_off(&mut state(&mut app), &[FRONT_BUMPER, CAB]);
    app.update();
    let off = told(&app);
    assert!(off.vehicle_parts.unwrap() < 36 && !off.fractured);
    assert_eq!(off.fragment_count, 2);
    take_off(
        &mut state(&mut app),
        &[FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT],
    );
    app.update();
    let wreck = told(&app);
    assert_eq!((wreck.vehicle_parts, wreck.fractured), (Some(0), true));
    assert_eq!(wreck.fragment_count, 7);
}

#[test]
fn a_reset_gives_the_whole_craft_back() {
    let whole = |app: &mut App, start: DVec3| {
        press(app, KeyCode::Backspace, Key::Backspace);
        app.update();
        let rs = rover(app);
        assert!(rs.debris.pieces.is_empty() && rs.lost.is_empty() && rs.last_impact.is_none());
        assert_eq!(driven(rs).craft, shipped_truck());
        let at = driven(rs).asm.rover.body.position;
        assert!(at.distance(start) < 0.1, "{at}");
        assert_eq!(count::<With<Drawn>>(app), 41);
        assert_eq!(count::<With<VehicleRoot>>(app), 1);
        let mode = app.world().resource::<State<WorkshopMode>>();
        assert_eq!(*mode.get(), WorkshopMode::Test);
    };
    let start = driven(rover(&scene(shipped_truck())))
        .asm
        .rover
        .body
        .position;
    let mut app = scene_at_the_wall(18.0);
    for _ in 0..30 {
        app.update();
    }
    assert!(rover(&app).debris.pieces.len() > 10);
    let entities = |app: &mut App| drawn(app).into_keys().collect::<Vec<_>>();
    let mut before = entities(&mut app);
    whole(&mut app, start);
    let mut after = entities(&mut app);
    before.sort();
    after.sort();
    assert_eq!(before, after);

    take_off(
        &mut state(&mut app),
        &[FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT],
    );
    app.update();
    assert!(rover(&app).driven.is_none());
    whole(&mut app, start);
}

/// Voxels go with the root part, on the rover and off it.
#[test]
fn voxels_stay_with_the_frame_in_a_wreck() {
    let mut craft = shipped_truck();
    craft.cell_size = 0.1;
    let voxel = |x| Voxel {
        cell: IVec3::new(x, 8, -12),
        material: Material::ALUMINIUM,
    };
    craft.voxels = (-2..2).map(voxel).collect();
    let cell = IVec3::new(0, 8, -12);
    let tank = Device::structural(cell, 5.0, DeviceKind::Tank);
    craft.devices = vec![tank];
    let mut app = scene(craft);
    let device = |app: &mut App| {
        let anchor = rover(app).render_anchor();
        let world = app.world_mut();
        let mut q = world.query_filtered::<&Transform, With<RoverDeviceMesh>>();
        let tf = q.iter(world).next().expect("the tank is drawn");
        tf.translation.as_dvec3() + anchor
    };
    let chassis = |app: &mut App| {
        let anchor = rover(app).render_anchor();
        let world = app.world_mut();
        let mut q = world.query_filtered::<&Transform, With<RoverChassisMesh>>();
        let tf = *q.iter(world).next().expect("the voxels are drawn");
        (tf.translation.as_dvec3() + anchor, tf.rotation.as_dquat())
    };
    let was = chassis(&mut app);
    let tank_was = device(&mut app) - was.0;
    let middle = (cell.as_dvec3() + DVec3::splat(0.5)) * 0.1;
    let off = (was.1.inverse() * tank_was).distance(middle);
    assert!(off < 0.051, "{off} m from the middle of its cell");
    take_off(
        &mut state(&mut app),
        &[FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT],
    );
    let rs = rover(&app);
    assert!(rs.driven.is_none() && !rs.shattered());
    assert_eq!(rs.root_piece().unwrap().craft.voxels.len(), 4);
    app.update();
    let now = chassis(&mut app);
    assert!(was.0.distance(now.0) < 0.01 && between(was.1, now.1) < 0.01);
    for _ in 0..60 {
        app.update();
    }
    let (at, turn) = rover(&app).root_piece().unwrap().craft_frame();
    let now = chassis(&mut app);
    println!(
        "{:.1e} m, {:.1e} rad",
        at.distance(now.0),
        between(turn, now.1)
    );
    assert!(at.distance(now.0) < 1.0e-5 && between(turn, now.1) < 1.0e-5);
    let tank = now.1.inverse() * (device(&mut app) - now.0);
    let tank_was = was.1.inverse() * tank_was;
    assert!(tank.distance(tank_was) < 1.0e-5, "{tank} not {tank_was}");
}

#[test]
fn a_voxel_wreck_is_drawn_where_its_pieces_are() {
    let mut app = shattered_lattice();
    for _ in 0..30 {
        app.update();
    }
    let rs = rover(&app);
    let pieces = &rs.debris.pieces;
    let sum: DVec3 = pieces.iter().map(|p| p.body.position).sum();
    let middle = rs.render_anchor();
    assert!(middle.distance(sum / pieces.len() as f64) < 1.0e-9);
    let are: Vec<_> = pieces.iter().map(Loose::craft_frame).collect();
    assert!(are.len() > 1);
    let world = app.world_mut();
    let mut q = world.query::<(&RoverFragmentMesh, &Transform)>();
    let mut seen = 0;
    for (tag, tf) in q.iter(world) {
        let (at, turn) = are[tag.0];
        let off = (tf.translation.as_dvec3() + middle).distance(at);
        assert!(off < 1.0e-5, "{off} m");
        assert!(between(turn, tf.rotation.as_dquat()) < 1.0e-5);
        seen += 1;
    }
    assert!(seen >= are.len());
}

#[test]
fn a_voxel_wreck_goes_back_to_build() {
    let mut app = shattered_lattice();
    press(&mut app, KeyCode::Backspace, Key::Backspace);
    app.update();
    let mode = app.world().resource::<State<WorkshopMode>>();
    assert_eq!(*mode.get(), WorkshopMode::Build);
}

/// A voxel rover in pieces, in the drive Test.
fn shattered_lattice() -> App {
    let mut app = scene(wheeled_lattice());
    let rs = &mut *state(&mut app);
    let body = driven(rs).asm.rover.body;
    let load = DVec3::X * 2.0e4 * body.mass;
    let pieces = sounding_sim::breakage::fracture_on_impact(&rs.lattice, &body, load);
    rs.shatter(pieces.unwrap());
    app.update();
    app
}
