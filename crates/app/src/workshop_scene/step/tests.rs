use super::*;
use crate::workshop_scene::markers::TestHud;
use crate::workshop_scene::tests::wheeled_lattice;
use crate::workshop_scene::vehicle::tests::{rover, toggle, workshop};

pub(in crate::workshop_scene) fn read_out(app: &mut App) -> String {
    let world = app.world_mut();
    let mut q = world.query_filtered::<&Text, With<TestHud>>();
    q.single(world).unwrap().0.clone()
}

/// The wheeled lattice in the drive Test, going ahead at `speed`, its wheels rolling.
fn lattice_at(speed: f64, strength: f64) -> App {
    let mut craft = wheeled_lattice();
    for v in &mut craft.voxels {
        v.material.strength *= strength;
    }
    let mut app = workshop(craft);
    toggle(&mut app);
    for _ in 0..30 {
        app.update();
    }
    let mut world = app.world_mut().resource_mut::<WorkshopWorld>();
    let rover = &mut world
        .rover
        .as_mut()
        .unwrap()
        .driven
        .as_mut()
        .unwrap()
        .asm
        .rover;
    rover.body.velocity = DVec3::Z * speed;
    for w in &mut rover.wheels {
        w.spin = speed / w.radius;
    }
    app
}

/// What a voxel rover's crash came to after each of these frames.
fn crash(speed: f64, strength: f64) -> String {
    let mut app = lattice_at(speed, strength);
    let mut text = String::new();
    for frame in 1..=60 {
        app.update();
        if ![10, 20, 60].contains(&frame) {
            continue;
        }
        let told = app.world().resource::<GroundedRover>().0.clone();
        let told = serde_json::to_string(&told).unwrap();
        let hud = read_out(&mut app).replace('\n', " / ");
        text += &format!("{speed} m/s, strength {strength}, frame {frame}\n{told}\n{hud}\n");
        let rs = rover(&app);
        // A wreck drives and steers nothing.
        let groups = rs.driven.as_ref();
        let groups = groups.map(|d| (d.asm.drive.clone(), d.asm.steer.clone()));
        let (drive, steer) = groups.unwrap_or_default();
        text += &format!("drives {drive:?}, steers {steer:?}\n");
        for p in &rs.debris.pieces {
            text += &pose(&p.body);
        }
    }
    text
}

fn pose(b: &ActiveBody) -> String {
    let (p, v, q, w) = (b.position, b.velocity, b.orientation, b.angular_velocity());
    format!("piece {p:?} {v:?} {q:?} {w:?}\n")
}

/// The wheeled lattice split by a 20,000 m/s² load, and its debris 4 s later.
fn split() -> String {
    let mut app = lattice_at(0.0, 1.0);
    let mut world = app.world_mut().resource_mut::<WorkshopWorld>();
    let rs = world.rover.as_mut().unwrap();
    let body = rs.driven.as_ref().unwrap().asm.rover.body;
    let load = DVec3::new(2.0e4 * body.mass, 0.0, 0.0);
    let pieces = fracture_on_impact(&rs.lattice, &body, load).unwrap();
    // As they were split, before the break takes its share of their speed.
    let speeds: Vec<DVec3> = pieces.iter().map(|(_, b)| b.velocity).collect();
    rs.shatter(pieces);
    for (p, speed) in rs.debris.pieces.iter_mut().zip(speeds) {
        p.body.velocity = speed;
    }
    for _ in 0..4 * 1920 {
        rs.with_debris(|debris, around| debris.step(around, ROVER_SUBSTEP_DT));
    }
    rs.debris.pieces.iter().map(|p| pose(&p.body)).collect()
}

/// Splits a text into its numbers and what is between them.
fn numbers(text: &str) -> (String, Vec<f64>) {
    let digit = |c: char| c.is_ascii_digit() || ".-+e".contains(c);
    let (mut words, mut found, mut rest) = (String::new(), Vec::new(), text);
    while let Some(c) = rest.chars().next() {
        let end = rest.find(|c| !digit(c)).unwrap_or(rest.len());
        match rest[..end].parse() {
            Ok(n) => {
                found.push(n);
                words.push('#');
                rest = &rest[end..];
            }
            Err(_) => {
                words.push(c);
                rest = &rest[c.len_utf8()..];
            }
        }
    }
    (words, found)
}

/// Voxel rovers crash as they did before vehicle parts came off (WI 3633). The record was taken at
/// `e58dce0`, and holds the telemetry, the read-out and the pieces.
#[test]
fn a_voxel_rover_crashes_as_it_did() {
    let mut now = String::new();
    for (speed, strength) in [
        (6.0, 1.0),
        (12.0, 1.0),
        (25.0, 1.0),
        (12.0, 0.01),
        (25.0, 0.01),
    ] {
        now += &crash(speed, strength);
    }
    now += &split();
    let then = include_str!("tests/voxel_crashes.txt");
    for (now, then) in now.lines().zip(then.lines()) {
        let ((words, a), (were, b)) = (numbers(now), numbers(then));
        assert_eq!(words, were);
        for (a, b) in a.iter().zip(&b) {
            assert!((a - b).abs() <= 1e-9 * b.abs().max(1.0), "{now}\n{then}");
        }
    }
    assert_eq!(now.lines().count(), then.lines().count());
}
