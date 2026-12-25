use bevy::math::{DMat3, DVec3};
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::breakage::fracture_on_impact;
use sounding_sim::collision::{craft_bounding_radius, craft_collision_shape, CollisionShape};
use sounding_sim::command::Command;
use sounding_sim::contact::{body_contact, shape_vertices, ContactParams};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::rover::{assemble_rover, Rover, SUBSTEP_DT as ROVER_SUBSTEP_DT};
use sounding_sim::terrain::{Ramp, Terrain};
use sounding_sim::voxel::{device_mass, DeviceKind, Material, Voxel, VoxelCraft};

use crate::build::BuildHud;
use crate::floating_origin::{AnchorCamera, WorldPlacement};
use crate::gamepad::ChaseLook;

use super::build_mode::enter_build;
use super::camera::{chase_distance, follow_camera, rover_chase_camera};
use super::controls::ROVER_BRAKE_PER_KG;
use super::ground::{TestGround, ROVER_GRAVITY};
use super::lattice::{
    assemble_from_lattice, default_lattice, BODY, FRAME, MANUAL_ANGULAR_ACCEL, WHEEL_ANGULAR_ACCEL,
};
use super::markers::RoverTestCam;
use super::mode::{start_mode, WorkshopMode};
use super::obstacles::{
    chassis_parts, obstacle_push, rover_collision_shape, rover_obstacles, OBSTACLE_CONTACT_DAMP,
};
use super::world::{
    fragment_contact, fragment_pair, CraftState, RoverState, WorkshopWorld, SUBSTEP_DT,
};

/// The default lattice assembles into a flyable craft: controllable, with an engine and
/// propellant, mass/inertia from the voxels.
#[test]
fn default_lattice_assembles_a_flyable_craft() {
    let (craft, _body, _pad) =
        assemble_from_lattice(&default_lattice()).expect("default lattice is non-empty");
    assert!(
        craft.resolve_control().allows_manual(),
        "a control point makes it controllable"
    );
    assert_eq!(
        craft.propulsion.engines.len(),
        1,
        "one engine device → one engine"
    );
    assert!(
        craft.propulsion.propellant() > 0.0,
        "a tank device gives it propellant"
    );
    let mp = default_lattice().mass_properties().unwrap();
    assert!(
        (craft.dry_mass - mp.mass).abs() < 1e-9,
        "mass from the lattice"
    );
}

/// A bare lattice (no devices) assembles into an **uncontrolled**, engineless craft — control
/// reflects what was built (the WI 604 acceptance case).
#[test]
fn deviceless_build_is_uncontrolled() {
    let mut v = VoxelCraft::new(1.0);
    for x in 0..2 {
        for z in 0..2 {
            v.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::ALUMINIUM,
            });
        }
    }
    let (craft, _, _) = assemble_from_lattice(&v).expect("non-empty");
    assert!(
        !craft.resolve_control().allows_manual(),
        "no control point → uncontrolled"
    );
    assert!(
        craft.propulsion.engines.is_empty(),
        "no engine device → no engine"
    );
}

/// An empty lattice has no mass, so it can't be assembled (the scene falls back to default).
#[test]
fn empty_lattice_does_not_assemble() {
    assert!(assemble_from_lattice(&VoxelCraft::new(1.0)).is_none());
}

/// A lattice with wheel stations is a rover: `assemble_rover` returns Some, and the rover Test
/// world places it resting on the pad with its drivetrain groups intact.
#[test]
fn wheeled_lattice_drives_as_a_rover() {
    let v = wheeled_lattice();
    let asm = assemble_rover(&v, DVec3::ZERO, ROVER_GRAVITY).expect("wheels ⇒ rover");
    assert_eq!(asm.rover.wheels.len(), 4);
    assert_eq!(asm.steer.len(), 2);

    let world = WorkshopWorld::rover(
        asm,
        v,
        TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        }),
    );
    let rs = world.rover.as_ref().expect("rover world");
    // Rests on the pad: the CoM sits above the flat surface (height 0), finite.
    let asm = &rs.driven.as_ref().expect("whole").asm;
    let height = asm.rover.body.position.y;
    assert!(height > 0.0 && height.is_finite());
    assert_eq!(asm.drive.len(), 4);
}

/// The default lattice with a wheel station at each corner.
pub(super) fn wheeled_lattice() -> VoxelCraft {
    use sounding_sim::voxel::{Part, PartKind, RimSpec, SuspensionSpec, TireSpec};
    let mut v = default_lattice();
    for (id, (x, z, steer)) in [(0, 0, false), (1, 0, false), (0, 1, true), (1, 1, true)]
        .into_iter()
        .enumerate()
    {
        // One complete component station per corner (WI 847 — the retired legacy
        // wheel's 0.35 m radius split as rim 0.245 + tire profile 0.105).
        let mount = DVec3::new(x as f64, -0.3, z as f64);
        let id = Some(id as u32);
        v.parts.push(Part {
            mount,
            mass: 0.0,
            kind: PartKind::Suspension(SuspensionSpec {
                rest_length: 0.35,
                travel: 0.35,
                rigid: false,
            }),
            station: id,
        });
        v.parts.push(Part {
            mount,
            mass: 30.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.245,
                drive: true,
                steer,
            }),
            station: id,
        });
        v.parts.push(Part {
            mount,
            mass: 30.0,
            kind: PartKind::Tire(TireSpec::new(0.105)),
            station: id,
        });
    }
    v
}

/// A fractured rover's debris keeps still on the pad (WI 3070): the wheeled lattice split by
/// `fracture_on_impact` into two light 4-cell fragments, stepped as the rover Test steps its debris.
#[test]
fn a_fractured_rovers_debris_keeps_still_on_the_pad() {
    use crate::rest_probe::RestProbe;
    let v = wheeled_lattice();
    let asm = assemble_rover(&v, DVec3::ZERO, ROVER_GRAVITY).expect("wheels ⇒ rover");
    let world = WorkshopWorld::rover(
        asm,
        v,
        TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        }),
    );
    let mut rs = world.rover.expect("rover world");
    let body = rs.driven.as_ref().expect("whole").asm.rover.body;
    let frags = fracture_on_impact(&rs.lattice, &body, DVec3::new(2.0e4 * body.mass, 0.0, 0.0))
        .expect("a 20,000 m/s² load splits the lattice");
    assert_eq!(frags.len(), 2);
    rs.shatter(frags);
    let pieces = rs.debris.pieces.len();
    let mut probes: Vec<RestProbe> = (0..pieces).map(|_| RestProbe::from(4.0)).collect();
    for k in 0..(12.0 / ROVER_SUBSTEP_DT).round() as usize {
        rs.with_debris(|debris, around| debris.step(around, ROVER_SUBSTEP_DT));
        let t = (k + 1) as f64 * ROVER_SUBSTEP_DT;
        for (p, piece) in probes.iter_mut().zip(&rs.debris.pieces) {
            p.sample(t, &piece.body);
        }
    }
    for (i, p) in probes.iter().enumerate() {
        assert!(
            p.speed <= 1e-3,
            "fragment {i}: horizontal speed {} m/s",
            p.speed
        );
        let spin = p.spin.max_element();
        assert!(spin <= 0.05, "fragment {i}: angular velocity {spin} rad/s");
    }
}

/// The workshop's default wheeled lattice on the flat pad (WI 3178).
fn pad_rover() -> RoverState {
    on_the_pad(wheeled_lattice())
}

pub(super) fn on_the_pad(v: VoxelCraft) -> RoverState {
    let asm = assemble_rover(&v, DVec3::ZERO, ROVER_GRAVITY).expect("wheels ⇒ rover");
    WorkshopWorld::rover(
        asm,
        v,
        TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        }),
    )
    .rover
    .expect("rover world")
}

/// A rover driven into the pad wall keeps still once it is there (WI 3178): the default wheeled lattice at
/// 40 N·m on every wheel, stepped as `step_workshop` steps it (each obstacle's push, then the rover), moves
/// at most 1 mm/s along, across and into the wall, drifts at most 1 mm, and turns at most 0.005 rad/s on
/// each axis, from 4 s to 12 s after it first touches.
#[test]
fn a_rover_pressed_against_the_wall_keeps_still() {
    keeps_still_at_the_wall(pad_rover(), 40.0);
}

/// So does a craft of vehicle parts (WI 3630), whose boxes stand millimetres apart at the nose, driven by
/// 0.15 of its weight.
#[test]
fn a_craft_of_vehicle_parts_pressed_against_the_wall_keeps_still() {
    let mut rs = on_the_pad(cart(0.0));
    rs.obstacles = rover_obstacles();
    let mass = rs.driven.as_ref().expect("whole").asm.rover.body.mass;
    let torque = 0.15 * mass * ROVER_GRAVITY * 0.45 / 4.0;
    keeps_still_at_the_wall(rs, torque);
}

fn keeps_still_at_the_wall(mut rs: RoverState, wheel_torque: f64) {
    use crate::rest_probe::RestProbe;
    let terrain = rs.ground;
    let (boxes, convexes) = chassis_parts(&rs.lattice);
    let com = rs.com;
    let d = rs.driven.as_mut().expect("whole");
    let (contact, rover) = (d.obstacle_contact, &mut d.asm.rover);
    for w in rover.wheels.iter_mut() {
        w.drive_torque = wheel_torque;
    }
    let mut touch: Option<f64> = None;
    let mut probe: Option<RestProbe> = None;
    let mut vertical = 0.0_f64;
    let mut k = 0;
    loop {
        let shape = rover_collision_shape(&boxes, &convexes, rover, com);
        for obs in &rs.obstacles {
            let ((force, torque), raw) = obstacle_push(&rover.body, &shape, com, obs, &contact);
            if raw.length_squared() > 1e-9 {
                touch.get_or_insert(k as f64 * ROVER_SUBSTEP_DT);
            }
            rover.apply_external(force, torque);
        }
        rover.step(&terrain, ROVER_SUBSTEP_DT);
        k += 1;
        let t = k as f64 * ROVER_SUBSTEP_DT;
        let Some(t0) = touch else {
            assert!(t < 10.0, "the rover reaches the wall");
            continue;
        };
        let p = probe.get_or_insert_with(|| RestProbe::from(t0 + 4.0));
        p.sample(t, &rover.body);
        if t >= t0 + 4.0 {
            vertical = vertical.max(rover.body.velocity.y.abs());
        }
        if t >= t0 + 12.0 {
            break;
        }
    }
    probe
        .expect("touched")
        .assert_still("the rover at the wall");
    assert!(
        vertical <= 1e-3,
        "the rover at the wall: vertical speed {vertical} m/s"
    );
}

/// The obstacle push damps the rover only while it moves into the obstacle (WIs 672, 3178): at the first
/// touch of a rover driven into the pad wall, the push is the contact force plus `OBSTACLE_CONTACT_DAMP·m`
/// times the closing speed along the contact normal; with the rover stopped, it is the contact force alone.
#[test]
fn the_obstacle_push_damps_only_motion_into_the_obstacle() {
    let mut rs = pad_rover();
    let terrain = rs.ground;
    let (boxes, convexes) = chassis_parts(&rs.lattice);
    let com = rs.com;
    let d = rs.driven.as_mut().expect("whole");
    let (contact, rover) = (d.obstacle_contact, &mut d.asm.rover);
    for w in rover.wheels.iter_mut() {
        w.drive_torque = 40.0;
    }
    for _ in 0..(10.0 / ROVER_SUBSTEP_DT).round() as usize {
        let shape = rover_collision_shape(&boxes, &convexes, rover, com);
        for obs in &rs.obstacles {
            let ((force, _), raw) = obstacle_push(&rover.body, &shape, com, obs, &contact);
            if raw.length_squared() > 1e-9 {
                let n = raw.normalize();
                let vn = rover.body.velocity.dot(n);
                assert!(vn < 0.0, "the first touch closes");
                let damp = OBSTACLE_CONTACT_DAMP * rover.body.mass * -vn;
                assert!(
                    (force - raw - n * damp).length() <= 1e-9 * damp,
                    "moving in: {force} against {raw} + {damp} N"
                );
                let mut still = rover.body;
                still.velocity = DVec3::ZERO;
                let ((out, _), raw_still) = obstacle_push(&still, &shape, com, obs, &contact);
                assert_eq!(out, raw_still, "not moving in: the contact force alone");
                return;
            }
        }
        rover.step(&terrain, ROVER_SUBSTEP_DT);
    }
    panic!("the rover reaches the wall");
}

/// A rover holds a steady sideways push inside its grip (WI 3178): the default wheeled lattice, pushed
/// sideways at its CoM by a fifth of its weight, keeps still from 2 s to 8 s. A damper alone would let it
/// creep at the push over the patches' damping.
#[test]
fn a_rover_holds_a_sideways_push_inside_its_grip() {
    use crate::rest_probe::RestProbe;
    let mut rs = pad_rover();
    let terrain = rs.ground;
    let rover = &mut rs.driven.as_mut().expect("whole").asm.rover;
    let push = DVec3::X * 0.2 * rover.body.mass * ROVER_GRAVITY;
    let mut probe = RestProbe::from(2.0);
    for k in 0..(8.0 / ROVER_SUBSTEP_DT).round() as usize {
        rover.apply_external(push, DVec3::ZERO);
        rover.step(&terrain, ROVER_SUBSTEP_DT);
        probe.sample((k + 1) as f64 * ROVER_SUBSTEP_DT, &rover.body);
    }
    probe.assert_still("the rover pushed sideways");
}

/// A rover standing alone on the pad keeps still, free and braked (WI 3178): from 2 s to 10 s it moves at
/// most 1 mm/s, drifts at most 1 mm, and turns at most 0.005 rad/s on each axis.
#[test]
fn a_rover_alone_keeps_still_on_the_pad() {
    use crate::rest_probe::RestProbe;
    for brake in [0.0, 1.0e4] {
        let mut rs = pad_rover();
        let terrain = rs.ground;
        let rover = &mut rs.driven.as_mut().expect("whole").asm.rover;
        for w in rover.wheels.iter_mut() {
            w.brake = brake;
        }
        let mut probe = RestProbe::from(2.0);
        let mut vertical = 0.0_f64;
        for k in 0..(10.0 / ROVER_SUBSTEP_DT).round() as usize {
            rover.step(&terrain, ROVER_SUBSTEP_DT);
            let t = (k + 1) as f64 * ROVER_SUBSTEP_DT;
            probe.sample(t, &rover.body);
            if t >= 2.0 {
                vertical = vertical.max(rover.body.velocity.y.abs());
            }
        }
        let label = format!("the rover alone, brake {brake} N·m");
        probe.assert_still(&label);
        assert!(vertical <= 1e-3, "{label}: vertical speed {vertical} m/s");
    }
}

/// The default (wheel-less) lattice is a rocket: `assemble_rover` is None, so the Test path
/// flies it (the discriminator).
#[test]
fn default_lattice_is_not_a_rover() {
    assert!(assemble_rover(&default_lattice(), DVec3::ZERO, ROVER_GRAVITY).is_none());
}

/// The rocket Test sized to its build (WI 3065): the shipping 0.1 m default craft beside the same
/// lattice at 1 m cells, stepped through `advance_rocket` as `step_workshop` steps it.
mod rocket_test {
    use super::*;
    use sounding_sim::contact::{face_inverse_mass, SLIP_BOUND};

    const FRAME_DT: f64 = 1.0 / 60.0;

    /// The default lattice at cell size `s`, its devices massed for that cell.
    fn lattice_at(s: f64) -> VoxelCraft {
        let mut v = default_lattice();
        v.cell_size = s;
        for d in &mut v.devices {
            d.mass = device_mass(d.kind, s);
        }
        v
    }

    fn altitude(world: &WorkshopWorld) -> f64 {
        world.body.position.y - BODY.radius
    }

    fn up_tilt(body: &ActiveBody) -> f64 {
        (body.orientation * DVec3::Y).angle_between(DVec3::Y)
    }

    /// Steps `secs` of 60 Hz frames, applying `(throttle, attitude)` from `input(t)` as
    /// `workshop_input` does, and calls `each(world, t)` after every frame.
    fn run(
        world: &mut WorkshopWorld,
        secs: f64,
        input: impl Fn(f64) -> (f64, DVec3),
        mut each: impl FnMut(&WorkshopWorld, f64),
    ) {
        let frames = (secs / FRAME_DT).round() as usize;
        for f in 0..frames {
            let t = f as f64 * FRAME_DT;
            if world.state == CraftState::Intact {
                let (throttle, attitude) = input(t);
                let orientation = world.body.orientation;
                world.throttle = throttle;
                world
                    .craft
                    .apply_command(&Command::SetThrottle(throttle), orientation);
                world
                    .craft
                    .apply_command(&Command::SetAttitude(attitude), orientation);
            }
            world.advance_rocket(FRAME_DT);
            each(world, t + FRAME_DT);
        }
    }

    fn idle(_: f64) -> (f64, DVec3) {
        (0.0, DVec3::ZERO)
    }

    /// Asserts the craft rests on the pad through 10 s of idle frames.
    fn assert_rests(mut world: WorkshopWorld, label: &str) {
        let rest = altitude(&world);
        run(&mut world, 10.0, idle, |w, t| {
            assert!(
                w.state == CraftState::Intact,
                "{label}: fractured at t = {t:.3} s"
            );
            if t < 1.0 {
                return;
            }
            let om = w.body.angular_velocity();
            for (axis, v) in [("x", om.x), ("y", om.y), ("z", om.z)] {
                assert!(
                    v.abs() <= 0.5,
                    "{label}: ω.{axis} = {v:.4} rad/s at t = {t:.3} s"
                );
            }
            let alt = altitude(w);
            assert!(
                alt >= rest - 0.005 && alt <= rest + 0.0005,
                "{label}: CoM altitude {alt:.5} m, rest {rest:.5} m, at t = {t:.3} s"
            );
            assert!(
                w.body.velocity.y.abs() <= 0.05,
                "{label}: v.y = {:.4} m/s at t = {t:.3} s",
                w.body.velocity.y
            );
        });
        let tilt = up_tilt(&world.body);
        assert!(
            tilt <= 0.01,
            "{label}: up vector {tilt:.5} rad off vertical"
        );
    }

    #[test]
    fn the_default_craft_rests_on_the_pad() {
        assert_rests(WorkshopWorld::new(), "0.1 m default");
    }

    #[test]
    fn the_default_lattice_at_one_metre_cells_rests() {
        assert_rests(WorkshopWorld::from_lattice(&lattice_at(1.0)), "1 m");
    }

    /// No engine, so no propellant: a light body held only by the sized contact.
    #[test]
    fn an_engineless_build_rests() {
        let mut v = default_lattice();
        v.devices.retain(|d| d.kind != DeviceKind::Engine);
        let world = WorkshopWorld::from_lattice(&v);
        assert_eq!(world.craft.propulsion.propellant(), 0.0);
        assert_rests(world, "engineless");
    }

    fn horizontal(v: DVec3) -> DVec3 {
        DVec3::new(v.x, 0.0, v.z)
    }

    fn engineless() -> WorkshopWorld {
        let mut v = default_lattice();
        v.devices.retain(|d| d.kind != DeviceKind::Engine);
        WorkshopWorld::from_lattice(&v)
    }

    fn assert_axes(om: DVec3, limit: f64, label: &str, t: f64) {
        for (axis, v) in [("x", om.x), ("y", om.y), ("z", om.z)] {
            assert!(
                v.abs() <= limit,
                "{label}: ω.{axis} = {v:.5} rad/s at t = {t:.3} s"
            );
        }
    }

    /// Asserts the craft keeps still on the pad through 10 s of idle frames (WI 3067): after the
    /// first second, no axis turns, nothing slides, and the craft does not creep. Unbounded
    /// friction slope chatters here, reversing the slip every substep at about 2 cm/s.
    fn assert_still(mut world: WorkshopWorld, label: &str) {
        let mut settled = None;
        run(&mut world, 10.0, idle, |w, t| {
            if t < 1.0 {
                return;
            }
            let at = *settled.get_or_insert(w.body.position);
            assert_axes(w.body.angular_velocity(), 0.005, label, t);
            let speed = horizontal(w.body.velocity).length();
            assert!(
                speed <= 0.001,
                "{label}: sliding at {speed:.5} m/s at t = {t:.3} s"
            );
            let crept = horizontal(w.body.position - at).length();
            assert!(
                crept <= 0.001,
                "{label}: crept {crept:.5} m since t = 1 s, at t = {t:.3} s"
            );
        });
    }

    #[test]
    fn the_default_craft_keeps_still_on_the_pad() {
        assert_still(WorkshopWorld::new(), "0.1 m default");
    }

    #[test]
    fn the_default_lattice_at_one_metre_cells_keeps_still() {
        assert_still(WorkshopWorld::from_lattice(&lattice_at(1.0)), "1 m");
    }

    #[test]
    fn an_engineless_build_keeps_still() {
        assert_still(engineless(), "engineless");
    }

    /// Rests the craft 2 s, slides it at 1 m/s, and asserts friction stops it within 0.5 s and then
    /// holds it still, intact and with every axis bounded.
    fn assert_slide_stops(mut world: WorkshopWorld, label: &str) {
        run(&mut world, 2.0, idle, |_, _| {});
        world.body.velocity.x += 1.0;
        let mut stopped = false;
        let mut held = None;
        run(&mut world, 3.0, idle, |w, t| {
            assert!(
                w.state == CraftState::Intact,
                "{label}: fractured {t:.3} s after the kick"
            );
            assert_axes(w.body.angular_velocity(), 5.0, label, t);
            if horizontal(w.body.velocity).length() < 0.01 {
                stopped = true;
            }
            if t >= 0.5 {
                assert!(
                    stopped,
                    "{label}: still sliding at {:.4} m/s {t:.3} s after the kick",
                    horizontal(w.body.velocity).length()
                );
                let at = *held.get_or_insert(w.body.position);
                let moved = horizontal(w.body.position - at).length();
                assert!(
                    moved <= 0.001,
                    "{label}: moved {moved:.5} m since 0.5 s after the kick, at {t:.3} s"
                );
            }
        });
    }

    #[test]
    fn friction_stops_a_sliding_default_craft() {
        assert_slide_stops(WorkshopWorld::new(), "0.1 m default");
    }

    #[test]
    fn friction_stops_a_sliding_craft_at_one_metre_cells() {
        assert_slide_stops(WorkshopWorld::from_lattice(&lattice_at(1.0)), "1 m");
    }

    /// The friction cap is finite and lets a face correct `SLIP_BOUND` of its slip per substep, on the
    /// tangential inverse mass of the dry craft.
    #[test]
    fn the_sized_contact_caps_friction_at_the_face_bound() {
        for (world, label) in [
            (WorkshopWorld::new(), "0.1 m default"),
            (WorkshopWorld::from_lattice(&lattice_at(1.0)), "1 m"),
        ] {
            let c = world.params.ground.expect("the Test has a ground").contact;
            let inverse =
                face_inverse_mass(world.craft.dry_mass, &world.craft.voxels).expect("sizable");
            assert!(
                c.slip_damping.is_finite(),
                "{label}: friction slope uncapped"
            );
            let correction = c.slip_damping * inverse.tangential * SUBSTEP_DT;
            assert!(
                (correction - SLIP_BOUND).abs() <= 1e-12 * SLIP_BOUND,
                "{label}: a face corrects {correction} of its slip per substep, not {SLIP_BOUND}"
            );
        }
    }

    /// The craft's contact is the shared per-face sizing of its dry mass, to the bit, and a fragment's is
    /// the fragment's own.
    #[test]
    fn the_rocket_and_its_debris_take_the_shared_body_contact() {
        let same = |got: ContactParams, want: ContactParams, label: &str| {
            for (name, g, w) in [
                ("stiffness", got.normal_stiffness, want.normal_stiffness),
                ("damping", got.normal_damping, want.normal_damping),
                ("friction", got.friction, want.friction),
                ("slip damping", got.slip_damping, want.slip_damping),
            ] {
                assert_eq!(g.to_bits(), w.to_bits(), "{label}: {name} {g}, sized {w}");
            }
        };
        let mut v = default_lattice();
        v.devices.retain(|d| d.kind != DeviceKind::Engine);
        for (world, label) in [
            (WorkshopWorld::new(), "0.1 m default"),
            (WorkshopWorld::from_lattice(&lattice_at(1.0)), "1 m"),
            (WorkshopWorld::from_lattice(&v), "engineless"),
        ] {
            let contact = world.params.ground.expect("the Test has a ground").contact;
            let want = body_contact(world.craft.dry_mass, &world.craft.voxels, SUBSTEP_DT);
            same(contact, want, label);
        }
        let world = WorkshopWorld::new();
        let frags = sounding_sim::breakage::fracture(
            &world.craft.voxels,
            &world.body,
            DVec3::new(0.0, 1.0e6, 0.0),
        )
        .expect("a 10⁵ g load breaks the craft");
        for (i, (lattice, body)) in frags.iter().enumerate() {
            same(
                fragment_contact(lattice, body),
                body_contact(body.mass, lattice, SUBSTEP_DT),
                &format!("fragment {i}"),
            );
        }
    }

    #[test]
    fn propellant_and_flow_scale_with_cell_volume() {
        let small = WorkshopWorld::new();
        let large = WorkshopWorld::from_lattice(&lattice_at(1.0));
        let flow = |w: &WorkshopWorld| w.craft.propulsion.engines[0].max_mass_flow;
        assert!((small.craft.propulsion.propellant() - 1.5).abs() < 1e-9);
        assert!((flow(&small) - 0.09).abs() < 1e-12);
        assert!((large.craft.propulsion.propellant() - 1_500.0).abs() < 1e-6);
        assert!((flow(&large) - 90.0).abs() < 1e-9);
        // Thrust over wet weight, equal at both scales.
        let twr = |w: &WorkshopWorld| {
            let e = &w.craft.propulsion.engines[0];
            e.exhaust_velocity * e.max_mass_flow / (w.body.mass * 9.81)
        };
        let (a, b) = (twr(&small), twr(&large));
        assert!((a - b).abs() <= 1e-9 * b, "T/W {a} at 0.1 m, {b} at 1 m");
    }

    #[test]
    fn attitude_authority_is_an_inertia_rate() {
        for w in [
            WorkshopWorld::new(),
            WorkshopWorld::from_lattice(&lattice_at(1.0)),
        ] {
            let mp = w.craft.voxels.mass_properties().unwrap();
            let moment = mp.principal_moments.element_sum() / 3.0;
            let att = &w.craft.attitude;
            assert!((att.authority / moment - MANUAL_ANGULAR_ACCEL).abs() < 1e-9);
            let wheels = att.actuators.wheels.as_ref().expect("reaction wheels");
            assert!((wheels.max_torque / moment - WHEEL_ANGULAR_ACCEL).abs() < 1e-9);
        }
    }

    /// W held for half a second on the pad pitches the craft gently; it does not spin it apart.
    #[test]
    fn an_attitude_key_on_the_pad_does_not_shatter_the_craft() {
        let mut world = WorkshopWorld::new();
        run(
            &mut world,
            2.0,
            |t| (0.0, if t < 0.5 { DVec3::X } else { DVec3::ZERO }),
            |w, t| {
                assert!(w.state == CraftState::Intact, "fractured at t = {t:.3} s");
                let om = w.body.angular_velocity();
                for (axis, v) in [("x", om.x), ("y", om.y), ("z", om.z)] {
                    assert!(v.abs() <= 1.0, "ω.{axis} = {v:.4} rad/s at t = {t:.3} s");
                }
            },
        );
    }

    /// The largest normal-mode `ω²` of a face with every one of `vertices` touching, on penalty springs of
    /// stiffness `k` per point: the generalised eigenvalue of the face's stiffness over the body's mass in
    /// its four coordinates (travel along `n`, rotation), by power iteration.
    fn face_mode(
        k: f64,
        mass: f64,
        inertia: DMat3,
        com: DVec3,
        n: DVec3,
        vertices: &[DVec3],
    ) -> f64 {
        let rows: Vec<[f64; 4]> = vertices
            .iter()
            .map(|v| {
                let a = (*v - com).cross(n);
                [1.0, a.x, a.y, a.z]
            })
            .collect();
        let stiffness = |x: [f64; 4]| {
            let mut out = [0.0; 4];
            for g in &rows {
                let s: f64 = (0..4).map(|i| g[i] * x[i]).sum();
                for i in 0..4 {
                    out[i] += k * s * g[i];
                }
            }
            out
        };
        let inv = inertia.inverse();
        let solve = |f: [f64; 4]| {
            let r = inv * DVec3::new(f[1], f[2], f[3]);
            [f[0] / mass, r.x, r.y, r.z]
        };
        let dot = |a: [f64; 4], b: [f64; 4]| (0..4).map(|i| a[i] * b[i]).sum::<f64>();
        let mass_dot = |x: [f64; 4]| {
            let r = inertia * DVec3::new(x[1], x[2], x[3]);
            mass * x[0] * x[0] + x[1] * r.x + x[2] * r.y + x[3] * r.z
        };
        let mut x = [1.0, 0.3, 0.5, 0.7];
        let mut lambda = 0.0;
        for _ in 0..500 {
            let y = solve(stiffness(x));
            let norm = mass_dot(y).sqrt();
            x = y.map(|c| c / norm);
            lambda = dot(x, stiffness(x)) / mass_dot(x);
        }
        lambda
    }

    /// The contact puts each face's stiffest mode at or below `ω_c`, critically damped: `k·Λ_n = ω_c²` and
    /// `c·Λ_n = 2ω_c` on the dry craft, and each extreme face's largest mode, computed from the shape
    /// without Λ, is at most `ω_c²` and, on the face that sets Λ_n, at least `ω_c²/3` (the face's coupling
    /// has rank at most three, so its trace is at most three times its largest eigenvalue).
    #[test]
    fn the_contact_bounds_the_stiffest_mode() {
        let mut column = VoxelCraft::new(0.1);
        for x in 0..6 {
            column.voxels.push(Voxel {
                cell: IVec3::new(x, 0, 0),
                material: FRAME,
            });
        }
        let omega = sounding_sim::contact::CONTACT_OMEGA;
        for (voxels, label) in [
            (default_lattice(), "0.1 m default"),
            (lattice_at(1.0), "1 m"),
            (column, "column"),
        ] {
            let world = WorkshopWorld::from_lattice(&voxels);
            assert_eq!(
                world.craft.voxels.voxels, voxels.voxels,
                "{label} assembles"
            );
            let mass = world.craft.dry_mass;
            let contact = world.params.ground.expect("the Test has a ground").contact;
            let inverse = face_inverse_mass(mass, &voxels).expect("sizable");
            let mode = contact.normal_stiffness * inverse.normal;
            assert!(
                (mode - omega * omega).abs() <= 1e-12 * omega * omega,
                "{label}: k·Λ_n {mode}, not ω_c² {}",
                omega * omega
            );
            let damping = contact.normal_damping * inverse.normal;
            assert!(
                (damping - 2.0 * omega).abs() <= 1e-12 * omega,
                "{label}: c·Λ_n {damping}, not 2ω_c"
            );
            let mp = voxels.mass_properties().unwrap();
            let vertices = shape_vertices(&craft_collision_shape(&voxels));
            let tol = 1e-6 * voxels.cell_size;
            let mut faces = Vec::new();
            for axis in 0..3 {
                let n = DVec3::AXES[axis];
                let lo = vertices
                    .iter()
                    .map(|v| v[axis])
                    .fold(f64::INFINITY, f64::min);
                let hi = vertices
                    .iter()
                    .map(|v| v[axis])
                    .fold(f64::NEG_INFINITY, f64::max);
                for extreme in [lo, hi] {
                    let on: Vec<DVec3> = vertices
                        .iter()
                        .copied()
                        .filter(|v| (v[axis] - extreme).abs() <= tol)
                        .collect();
                    let trace: f64 = on
                        .iter()
                        .map(|v| {
                            let a = (*v - mp.center_of_mass).cross(n);
                            1.0 / mass + a.dot(mp.inertia.inverse() * a)
                        })
                        .sum();
                    let largest = face_mode(
                        contact.normal_stiffness,
                        mass,
                        mp.inertia,
                        mp.center_of_mass,
                        n,
                        &on,
                    );
                    faces.push((trace, largest));
                }
            }
            for (i, (_, largest)) in faces.iter().enumerate() {
                assert!(
                    *largest <= omega * omega * (1.0 + 1e-9),
                    "{label}: face {i}'s stiffest mode ω² {largest} past ω_c² {}",
                    omega * omega
                );
            }
            let (_, setting) = faces
                .iter()
                .copied()
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .expect("six faces");
            assert!(
                setting >= omega * omega / 3.0,
                "{label}: the sizing face's stiffest mode ω² {setting} under ω_c²/3"
            );
        }
    }

    /// A drop at 10 m/s, which the 1 m design survives, leaves the 0.1 m craft intact: the fracture
    /// check reads the force the flight applied.
    #[test]
    fn a_ten_metre_per_second_drop_leaves_the_small_craft_intact() {
        let mut world = WorkshopWorld::new();
        world.body.position.y += 0.002;
        world.body.velocity = DVec3::new(0.0, -10.0, 0.0);
        run(&mut world, 2.0, idle, |w, t| {
            assert!(w.state == CraftState::Intact, "fractured at t = {t:.3} s");
        });
    }

    /// A flat drop at 25 m/s shatters the 1 m craft. A vertical drop carries next to no sideways
    /// friction, so at 22 m/s the craft survives.
    #[test]
    fn a_twenty_five_metre_per_second_crash_shatters_the_one_metre_craft() {
        let mut world = WorkshopWorld::from_lattice(&lattice_at(1.0));
        world.body.position.y += 0.02;
        world.body.velocity = DVec3::new(0.0, -25.0, 0.0);
        run(&mut world, 2.0, idle, |_, _| {});
        assert!(world.state == CraftState::Fractured);
    }

    /// The debris of a 0.1 m craft, broken where it rests, settles on the pad: each fragment's
    /// contact is sized to it.
    #[test]
    fn small_debris_settles_on_the_pad() {
        let mut world = WorkshopWorld::new();
        let frags = sounding_sim::breakage::fracture(
            &world.craft.voxels,
            &world.body,
            DVec3::new(0.0, 1.0e6, 0.0),
        )
        .expect("a 10⁵ g load breaks the craft");
        assert!(frags.len() > 1);
        world.fragments = frags;
        world.state = CraftState::Fractured;
        run(&mut world, 5.0, idle, |_, _| {});
        let s = world.craft.voxels.cell_size;
        for (i, (_, b)) in world.fragments.iter().enumerate() {
            assert!(
                b.position.is_finite() && b.velocity.is_finite(),
                "fragment {i} not finite"
            );
            assert!(
                b.position.y >= BODY.radius - s,
                "fragment {i} {:.4} m below the pad",
                BODY.radius - b.position.y
            );
            let speed = b.velocity.length();
            assert!(speed <= 1.0, "fragment {i} still moving at {speed:.3} m/s");
        }
    }

    /// A one-cell fragment resting on a 16×16×16 one settles: their contact is the series value of the
    /// two fragments' sizings. The heavier one's alone is far stiffer, past the pebble's stable step.
    #[test]
    fn a_small_fragment_on_a_large_one_settles() {
        let s = 0.1;
        let cube = |n: i32| {
            let mut v = VoxelCraft::new(s);
            for x in 0..n {
                for y in 0..n {
                    for z in 0..n {
                        v.voxels.push(Voxel {
                            cell: IVec3::new(x, y, z),
                            material: FRAME,
                        });
                    }
                }
            }
            v
        };
        let resting = |v: &VoxelCraft, bottom: f64| {
            let mp = v.mass_properties().unwrap();
            let centre = DVec3::new(0.0, BODY.radius + bottom, 0.0) + mp.center_of_mass;
            ActiveBody::new(centre, DVec3::ZERO, mp.mass, mp.inertia)
        };
        let (block, pebble) = (cube(16), cube(1));
        let fragments = vec![
            (block.clone(), resting(&block, 0.0)),
            (pebble.clone(), resting(&pebble, 16.0 * s)),
        ];
        let mut world = WorkshopWorld::new();
        world.fragments = fragments;
        world.state = CraftState::Fractured;
        run(&mut world, 5.0, idle, |_, _| {});
        for (i, (_, b)) in world.fragments.iter().enumerate() {
            let speed = b.velocity.length();
            assert!(
                b.position.is_finite() && speed <= 0.1,
                "fragment {i} moving at {speed:.3} m/s"
            );
        }
        let (_, pebble_body) = &world.fragments[1];
        assert!(
            pebble_body.position.y > BODY.radius + 16.0 * s,
            "the pebble left the block's top"
        );
    }

    /// Full throttle for 3 s lifts the craft above 1 m but under 50 m (thrust-to-weight ≈ 1.2), and it
    /// comes back down intact.
    #[test]
    fn a_throttle_flight_lifts_and_comes_back() {
        let mut world = WorkshopWorld::new();
        let mut top = 0.0_f64;
        run(
            &mut world,
            20.0,
            |t| (if t < 3.0 { 1.0 } else { 0.0 }, DVec3::ZERO),
            |w, t| {
                assert!(w.state == CraftState::Intact, "fractured at t = {t:.3} s");
                top = top.max(altitude(w));
            },
        );
        assert!(top > 1.0 && top < 50.0, "top altitude {top:.2} m");
        assert!(
            altitude(&world) < 0.5,
            "still {:.2} m up at 20 s",
            altitude(&world)
        );
    }

    #[test]
    fn workshop_test_starts_in_test() {
        let args = |list: &[&str]| list.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        assert_eq!(
            start_mode(&args(&["sounding", "workshop", "test"])),
            WorkshopMode::Test
        );
        assert_eq!(
            start_mode(&args(&["sounding", "workshop"])),
            WorkshopMode::Build
        );
        assert_eq!(
            start_mode(&args(&["sounding", "workshop", "moon"])),
            WorkshopMode::Build
        );
    }
}

/// The Build UI laid out headless at 1280×720 (WI 2991, the WI 2986 stacking class).
mod build_ui_layout {
    use super::*;
    use crate::build::PaletteRoot;
    use crate::editor::EditorState;
    use crate::gamepad::GamepadMap;
    use crate::ui_layout::{fits, headless_ui_app, overlap, rect, stack_index};
    use crate::vehicle_render::tests::{content, shipped_truck};
    use crate::vehicle_render::{load_catalogue, VehicleParts};
    use crate::workshop_scene::build_mode::{update_build_help, update_build_hud};
    use crate::workshop_scene::mode::TestRefused;
    use crate::workshop_scene::vehicle_build::{VehicleAim, VehicleTool};
    use crate::workshop_scene::vehicle_page::{
        show_page, sync_parts_page, update_vehicle_page, Page, VehicleButton,
    };

    const W: u32 = 1280;
    const H: u32 = 720;

    /// Build with the page of vehicle parts open, or the other, and the longest lines the read-out has:
    /// the tabs, the open page, the help line, the HUD and the modal.
    fn build_ui(vehicle: bool) -> (App, [Entity; 5]) {
        let mut app = headless_ui_app(W, H);
        app.insert_resource(VehicleParts::from_folder(content()))
            .insert_resource(VehicleTool {
                open: vehicle,
                ..default()
            })
            .init_resource::<VehicleAim>()
            .insert_resource(EditorState {
                craft: shipped_truck(),
                ..default()
            })
            .insert_resource(TestRefused(true))
            .init_resource::<GamepadMap>()
            .add_systems(Startup, (enter_build, load_catalogue))
            .add_systems(
                Update,
                (
                    sync_parts_page,
                    show_page,
                    update_vehicle_page,
                    update_build_help,
                    update_build_hud,
                )
                    .chain(),
            );
        app.update();
        let entries = app.world().resource::<VehicleParts>().catalogue.entries();
        let longest = entries.iter().max_by_key(|e| e.display_name.len()).unwrap();
        let name = longest.name.clone();
        let craft = &app.world().resource::<EditorState>().craft;
        let mut parts = craft.vehicle_parts.iter();
        let under = parts.find(|p| p.name == name).map(|p| p.id);
        assert!(under.is_some());
        app.world_mut().resource_mut::<VehicleTool>().chosen = Some(name);
        app.world_mut().resource_mut::<VehicleAim>().under = under;
        for _ in 0..3 {
            app.update();
        }
        let world = app.world_mut();
        let mut pages = world.query_filtered::<(Entity, &Node), With<Page>>();
        let open = pages
            .iter(world)
            .filter(|(_, n)| n.display != Display::None);
        let open: Vec<Entity> = open.map(|(e, _)| e).collect();
        assert_eq!(open.len(), 1);
        let mut tabs = world.query_filtered::<Entity, (With<PaletteRoot>, Without<Page>)>();
        let tabs = tabs.single(world).expect("the tabs");
        let hud = world
            .query_filtered::<Entity, With<BuildHud>>()
            .single(world)
            .expect("the Build HUD");
        let by_z = |world: &mut World, z: GlobalZIndex| {
            world
                .query::<(Entity, &GlobalZIndex)>()
                .iter(world)
                .find(|(_, g)| **g == z)
                .map(|(e, _)| e)
                .expect("a root at that z")
        };
        let help = by_z(world, crate::build::BUILD_HELP_Z);
        let modal = by_z(world, crate::build::MODAL_Z);
        (app, [tabs, open[0], help, hud, modal])
    }

    #[test]
    fn the_help_line_draws_over_the_palette_and_the_modal_over_both() {
        for vehicle in [false, true] {
            let (app, [tabs, page, help, _, modal]) = build_ui(vehicle);
            for palette in [tabs, page] {
                assert!(
                    stack_index(&app, help) > stack_index(&app, palette),
                    "help line under the palette"
                );
                assert!(stack_index(&app, modal) > stack_index(&app, palette));
            }
            assert!(stack_index(&app, modal) > stack_index(&app, help));
        }
    }

    #[test]
    fn each_part_of_the_build_ui_fits_the_window() {
        for vehicle in [false, true] {
            let (app, [tabs, page, help, hud, _]) = build_ui(vehicle);
            for (name, e) in [
                ("tabs", tabs),
                ("page", page),
                ("help line", help),
                ("HUD", hud),
            ] {
                let r = rect(&app, e);
                assert!(
                    r.width() > 0.0 && r.height() > 0.0,
                    "{name} laid out: {r:?}"
                );
                assert!(fits(r, W, H), "{name} {r:?} leaves the {W}x{H} window");
            }
        }
    }

    #[test]
    fn the_palette_ends_above_the_help_line_and_below_its_tabs() {
        for vehicle in [false, true] {
            let (app, [tabs, page, help, ..]) = build_ui(vehicle);
            let [t, p, h] = [tabs, page, help].map(|e| rect(&app, e));
            println!("vehicle {vehicle}: tabs {t:?}, page {p:?}, help {h:?}");
            assert!(!overlap(p, h), "palette {p:?} under the help line {h:?}");
            assert!(!overlap(p, t), "palette {p:?} under its tabs {t:?}");
        }
    }

    /// The components of one kind under an entity from top to bottom, column by column.
    fn under<B: Component + Clone>(app: &App, root: Entity) -> Vec<B> {
        let world = app.world();
        let mut found = Vec::new();
        let mut stack = vec![root];
        while let Some(e) = stack.pop() {
            found.extend(world.get::<B>(e).cloned());
            if let Some(children) = world.get::<Children>(e) {
                stack.extend(children.iter().rev());
            }
        }
        found
    }

    /// Each palette entry is one button, in `PALETTE_GROUPS` order down the left column, then the right.
    #[test]
    fn the_palette_holds_every_entry_once_in_order() {
        let (app, [_, palette, ..]) = build_ui(false);
        let found: Vec<_> = under::<crate::build::PaletteButton>(&app, palette)
            .into_iter()
            .map(|b| b.0)
            .collect();
        let expected: Vec<_> = crate::editor::PALETTE_GROUPS
            .iter()
            .flat_map(|(_, entries)| entries.iter().copied())
            .collect();
        let labels =
            |v: &[crate::editor::PaletteEntry]| v.iter().map(|e| e.label()).collect::<Vec<_>>();
        assert!(
            found == expected,
            "palette {:?}, groups {:?}",
            labels(&found),
            labels(&expected)
        );
    }

    #[test]
    fn the_vehicle_page_lists_the_frame_then_every_part_by_name() {
        let (app, [_, page, ..]) = build_ui(true);
        let found = under::<VehicleButton>(&app, page);
        let (last, parts) = found.split_last().unwrap();
        assert_eq!(*last, VehicleButton::BothSides);
        let catalogue = &app.world().resource::<VehicleParts>().catalogue;
        let shown = |b: &VehicleButton| match b {
            VehicleButton::Pick(name) => catalogue.entry(name).unwrap().display_name.clone(),
            other => panic!("{other:?}"),
        };
        let names: Vec<String> = parts.iter().map(shown).collect();
        assert_eq!(names[0], "Frame");
        let mut rest: Vec<String> = catalogue
            .entries()
            .iter()
            .map(|e| e.display_name.clone())
            .filter(|name| name != "Frame")
            .collect();
        rest.sort();
        assert_eq!(rest.len(), 22);
        assert_eq!(names[1..], rest);
        let texts = under::<Text>(&app, page);
        let texts: Vec<&str> = texts.iter().map(|t| t.0.as_str()).collect();
        assert_eq!(texts[..3], ["START WITH", "Frame", "THEN ADD"]);
    }

    #[test]
    fn the_help_line_is_the_open_pages() {
        let says = |vehicle| {
            let (app, [_, _, help, ..]) = build_ui(vehicle);
            app.world().get::<Text>(help).unwrap().0.clone()
        };
        let (cells, vehicle) = (says(false), says(true));
        // Compared whole: the page of vehicle parts leaves this text alone.
        assert_eq!(cells, "left-click place · right-click remove · middle-drag orbit · scroll zoom · pad: right-stick orbit / bumpers zoom · Tab material · X rotate shape · H solid/shell fill · T panel mode (thin plates on faces) · K save vehicle · O load vehicle · P pause · Enter → TEST (4 wheels → drive it)");
        assert!(vehicle.contains("Y both sides") && !vehicle.contains("T panel mode"));
    }

    #[test]
    fn the_hud_overlaps_neither_the_palette_nor_the_help_line() {
        for vehicle in [false, true] {
            let (app, [tabs, page, help, hud, _]) = build_ui(vehicle);
            let h = rect(&app, hud);
            for (name, e) in [("tabs", tabs), ("palette", page), ("help line", help)] {
                assert!(!overlap(h, rect(&app, e)), "HUD {h:?} on the {name}");
            }
        }
    }
}

/// The Test chase cameras framed by the build's size (WI 3122): each camera system runs once in a
/// headless app, and the build's corners are projected through its pose at 1280×720.
mod chase_framing {
    use super::*;
    use crate::editor::WheelPreset;
    use crate::peer_marker::{project, ScreenPos};
    use bevy::camera::PerspectiveProjection;
    use sounding_sim::voxel::{Part, PartKind, SuspensionSpec};

    const SIZE: Vec2 = Vec2::new(1280.0, 720.0);
    /// The share of the frame a build may span, as the larger of its height and width fractions.
    const SHARE: std::ops::RangeInclusive<f32> = 0.15..=0.6;

    /// The share of the frame `points` (render space) span from a camera at `eye` with `rotation`,
    /// or the first point that lands off screen.
    fn share(points: &[DVec3], eye: DVec3, rotation: Quat) -> Result<f32, String> {
        let fov = PerspectiveProjection::default().fov;
        let mut lo = Vec2::splat(f32::INFINITY);
        let mut hi = Vec2::splat(f32::NEG_INFINITY);
        for p in points {
            match project(rotation.inverse() * (*p - eye).as_vec3(), fov, SIZE) {
                ScreenPos::On(px) => {
                    lo = lo.min(px);
                    hi = hi.max(px);
                }
                ScreenPos::Off(_) => return Err(format!("{p:?} off screen")),
            }
        }
        let span = hi - lo;
        Ok((span.y / SIZE.y).max(span.x / SIZE.x))
    }

    /// Asserts every case's share lies in [`SHARE`], listing them all on failure.
    fn assert_framed(results: &[(String, Result<f32, String>)]) {
        let bad = results
            .iter()
            .any(|(_, r)| !r.as_ref().is_ok_and(|s| SHARE.contains(s)));
        assert!(!bad, "shares outside {SHARE:?}: {results:?}");
    }

    /// The eight corners of every cell, in the lattice frame.
    fn corners(v: &VoxelCraft) -> Vec<DVec3> {
        let s = v.cell_size;
        let mut out = Vec::new();
        for vox in &v.voxels {
            let lo = vox.cell.as_dvec3() * s;
            for c in 0..8 {
                let d = DVec3::new((c & 1) as f64, ((c >> 1) & 1) as f64, ((c >> 2) & 1) as f64);
                out.push(lo + d * s);
            }
        }
        out
    }

    /// The default lattice at cell size `s`, its devices massed for that cell.
    fn default_at(s: f64) -> VoxelCraft {
        let mut v = default_lattice();
        v.cell_size = s;
        for d in &mut v.devices {
            d.mass = device_mass(d.kind, s);
        }
        v
    }

    /// The default lattice with frame cells added over `x × y × z`.
    fn grown(x: i32, y: i32, z: i32) -> VoxelCraft {
        let mut v = default_lattice();
        for cx in 0..x {
            for cy in 0..y {
                for cz in 0..z {
                    let cell = IVec3::new(cx, cy, cz);
                    if !v.voxels.iter().any(|vox| vox.cell == cell) {
                        v.voxels.push(Voxel {
                            cell,
                            material: FRAME,
                        });
                    }
                }
            }
        }
        v
    }

    /// Runs `follow_camera` once for a Test world built from `lattice`, returning the world and
    /// the camera's eye and rotation.
    fn rocket_view(lattice: &VoxelCraft, look: ChaseLook) -> (WorkshopWorld, DVec3, Quat) {
        let mut app = App::new();
        app.insert_resource(WorkshopWorld::from_lattice(lattice))
            .insert_resource(look)
            .add_systems(Update, follow_camera);
        let cam = app
            .world_mut()
            .spawn((
                Transform::default(),
                WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO)),
                AnchorCamera,
            ))
            .id();
        app.update();
        let eye = app
            .world()
            .get::<WorldPlacement>(cam)
            .expect("placed")
            .0
            .pos;
        let rotation = app.world().get::<Transform>(cam).expect("posed").rotation;
        let world = app
            .world_mut()
            .remove_resource::<WorkshopWorld>()
            .expect("world");
        (world, eye, rotation)
    }

    /// The share of the frame the resting rocket built from `lattice` spans.
    fn rocket_share(lattice: &VoxelCraft) -> Result<f32, String> {
        let (world, eye, rotation) = rocket_view(lattice, ChaseLook::default());
        let origin = world.mesh_origin(&world.body, world.craft.dry_com);
        let q = world.body.orientation;
        let points: Vec<DVec3> = corners(&world.craft.voxels)
            .into_iter()
            .map(|c| origin + q * c)
            .collect();
        share(&points, eye, rotation)
    }

    #[test]
    fn the_chase_distance_is_proportional_with_a_floor() {
        let ratio = chase_distance(10.0) / chase_distance(0.1);
        assert!((ratio - 100.0).abs() < 1e-9 * 100.0, "ratio {ratio}");
        let tiny = chase_distance(0.01);
        assert!(tiny >= 0.31, "a 0.01 m build's distance {tiny}");
    }

    #[test]
    fn the_free_look_keeps_the_chase_distance() {
        let v = default_lattice();
        let (world, still, _) = rocket_view(&v, ChaseLook::default());
        let (_, looked, _) = rocket_view(
            &v,
            ChaseLook {
                yaw: 1.0,
                pitch: 0.3,
            },
        );
        let focus = world.focus();
        let (d0, d1) = ((still - focus).length(), (looked - focus).length());
        assert!(
            still.distance(looked) > 0.1 * d0,
            "the look moved the eye: {still:?} → {looked:?}"
        );
        assert!((d1 - d0).abs() < 1e-4 * d0, "distance {d0} → {d1}");
    }

    #[test]
    fn the_rocket_camera_frames_the_build_at_every_scale() {
        let cases = [
            ("default 0.05 m", default_at(0.05)),
            ("default 0.1 m", default_at(0.1)),
            ("default 1 m", default_at(1.0)),
            ("tower 2×16×2 0.1 m", grown(2, 16, 2)),
            ("slab 16×1×4 0.1 m", grown(16, 1, 4)),
        ];
        let results: Vec<_> = cases
            .iter()
            .map(|(label, v)| (label.to_string(), rocket_share(v)))
            .collect();
        assert_framed(&results);
    }

    /// A rover as `-- rover` builds it: a 3×1×5 slab with an OffRoad wheel station at each bottom
    /// corner, at cell size `cell`.
    fn rover_at(cell: f64) -> VoxelCraft {
        rover_of(cell, 3, 5)
    }

    /// A `w × 1 × l` slab of cells with an OffRoad wheel station at each bottom corner.
    fn rover_of(cell: f64, w: i32, l: i32) -> VoxelCraft {
        let mut craft = VoxelCraft::new(cell);
        for x in 0..w {
            for z in 0..l {
                craft.voxels.push(Voxel {
                    cell: IVec3::new(x, 0, z),
                    material: Material::COMPOSITE,
                });
            }
        }
        let preset = WheelPreset::OffRoad;
        let (fx, fz, drop) = (w as f64 * cell, l as f64 * cell, 0.2 * cell);
        for (id, (x, z, steer)) in [
            (0.0, 0.0, false),
            (fx, 0.0, false),
            (0.0, fz, true),
            (fx, fz, true),
        ]
        .into_iter()
        .enumerate()
        {
            let mount = DVec3::new(x, -drop, z);
            let station = Some(id as u32);
            let wheel_mass = (8.0 * cell).max(0.5);
            craft.parts.push(Part {
                mount,
                mass: wheel_mass,
                kind: PartKind::Rim(preset.rim(cell, steer)),
                station,
            });
            craft.parts.push(Part {
                mount,
                mass: wheel_mass,
                kind: PartKind::Tire(preset.tire(cell)),
                station,
            });
            craft.parts.push(Part {
                mount,
                mass: (4.0 * cell).max(0.3),
                kind: PartKind::Suspension(SuspensionSpec::for_cell_size(cell)),
                station,
            });
        }
        craft
    }

    /// The share of the frame the resting rover built from `lattice` spans under `rover_chase_camera`:
    /// its cell corners and each wheel's top, bottom, front and back.
    fn rover_share(lattice: &VoxelCraft) -> Result<f32, String> {
        let asm = assemble_rover(lattice, DVec3::ZERO, ROVER_GRAVITY).expect("a rover");
        let world = WorkshopWorld::rover(
            asm,
            lattice.clone(),
            TestGround::Flat(Terrain {
                amplitude: 0.0,
                ..Default::default()
            }),
        );
        let mut app = App::new();
        app.insert_resource(world)
            .insert_resource(ChaseLook::default())
            .add_systems(Update, rover_chase_camera);
        let cam = app
            .world_mut()
            .spawn((Transform::default(), RoverTestCam))
            .id();
        app.update();
        let tf = *app.world().get::<Transform>(cam).expect("posed");
        let world = app.world().resource::<WorkshopWorld>();
        let rs = world.rover.as_ref().expect("rover world");
        let rover = &rs.driven.as_ref().expect("whole").asm.rover;
        let q = rover.body.orientation;
        let (up, fwd) = (q * DVec3::Y, q * DVec3::Z);
        let mut points: Vec<DVec3> = corners(&rs.lattice)
            .into_iter()
            .map(|c| q * (c - rs.com))
            .collect();
        for w in &rover.wheels {
            let centre = q * w.mount - up * w.rest_length;
            for d in [up, -up, fwd, -fwd] {
                points.push(centre + d * w.radius);
            }
        }
        share(&points, tf.translation.as_dvec3(), tf.rotation)
    }

    #[test]
    fn the_rover_radius_reaches_past_its_wheels() {
        let lattice = rover_of(0.1, 1, 1);
        let asm = assemble_rover(&lattice, DVec3::ZERO, ROVER_GRAVITY).expect("a rover");
        let reach = asm
            .rover
            .wheels
            .iter()
            .map(|w| w.mount.length() + w.rest_length + w.radius)
            .fold(0.0, f64::max);
        let chassis = craft_bounding_radius(&lattice).expect("cells");
        assert!(
            reach > chassis,
            "the fixture's wheels reach {reach} m, chassis {chassis} m"
        );
        let world = WorkshopWorld::rover(
            asm,
            lattice,
            TestGround::Flat(Terrain {
                amplitude: 0.0,
                ..Default::default()
            }),
        );
        let radius = world.rover.expect("rover world").view_radius;
        assert!(
            radius >= reach,
            "view radius {radius} m, wheel reach {reach} m"
        );
    }

    #[test]
    fn the_rover_camera_frames_the_build_at_every_scale() {
        let mut results: Vec<_> = [0.1, 1.0]
            .iter()
            .map(|&cell| (format!("rover {cell} m"), rover_share(&rover_at(cell))))
            .collect();
        // One cell of chassis: the wheels (1.5 cells in radius) reach well past it.
        results.push((
            "rover 1×1×1 0.1 m".into(),
            rover_share(&rover_of(0.1, 1, 1)),
        ));
        assert_framed(&results);
    }
}

/// The coupling audit (WI 3121): every contact and wheel the workshop's Test steps, over builds scaled
/// from 1 kg to 10 t.
mod coupling_audit {
    use super::*;
    use crate::coupling_sweep::{scaled, Audit, SWEEP_KG};
    use crate::editor::WheelPreset;
    use crate::rest_probe::RestProbe;
    use sounding_sim::bodygen::{generate, Archetype};
    use sounding_sim::contact::{face_inverse_mass, shape_vertices, vertices_inverse_mass};
    use sounding_sim::coupling::{body_coupling, pair_coupling, Coupling, HEAVE_ZETA_MIN};
    use sounding_sim::rover::tire_sag_share;
    use sounding_sim::voxel::{Part, PartKind, SuspensionSpec};

    /// The default lattice at cell size `s`, its devices massed for that cell.
    fn lattice_at(s: f64) -> VoxelCraft {
        let mut v = default_lattice();
        v.cell_size = s;
        for d in &mut v.devices {
            d.mass = device_mass(d.kind, s);
        }
        v
    }

    /// A one-cell fragment of the workshop's frame at cell size `s`.
    fn cell_at(s: f64) -> VoxelCraft {
        let mut v = VoxelCraft::new(s);
        v.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: FRAME,
        });
        v
    }

    /// A 3×1×5 slab with an OffRoad wheel station at each bottom corner, at cell size `cell`, as
    /// `-- rover` builds it; `rigid` leaves out the suspension parts.
    fn rover_at(cell: f64, rigid: bool) -> VoxelCraft {
        rover_with(cell, rigid, WheelPreset::OffRoad)
    }

    /// [`rover_at`] on `preset`'s wheels.
    fn rover_with(cell: f64, rigid: bool, preset: WheelPreset) -> VoxelCraft {
        let (w, l) = (3, 5);
        let mut craft = VoxelCraft::new(cell);
        for x in 0..w {
            for z in 0..l {
                craft.voxels.push(Voxel {
                    cell: IVec3::new(x, 0, z),
                    material: Material::COMPOSITE,
                });
            }
        }
        let (fx, fz, drop) = (w as f64 * cell, l as f64 * cell, 0.2 * cell);
        for (id, (x, z, steer)) in [
            (0.0, 0.0, false),
            (fx, 0.0, false),
            (0.0, fz, true),
            (fx, fz, true),
        ]
        .into_iter()
        .enumerate()
        {
            let mount = DVec3::new(x, -drop, z);
            let station = Some(id as u32);
            let wheel_mass = (8.0 * cell).max(0.5);
            craft.parts.push(Part {
                mount,
                mass: wheel_mass,
                kind: PartKind::Rim(preset.rim(cell, steer)),
                station,
            });
            craft.parts.push(Part {
                mount,
                mass: wheel_mass,
                kind: PartKind::Tire(preset.tire(cell)),
                station,
            });
            if !rigid {
                craft.parts.push(Part {
                    mount,
                    mass: (4.0 * cell).max(0.3),
                    kind: PartKind::Suspension(SuspensionSpec::for_cell_size(cell)),
                    station,
                });
            }
        }
        craft
    }

    fn gravity() -> f64 {
        BODY.mu / (BODY.radius * BODY.radius)
    }

    /// The rocket's ground contact (its fracture check reads the same) for the default lattice scaled
    /// with its devices, full and with its tanks empty.
    #[test]
    fn the_rockets_ground_contact_passes() {
        let mut audit = Audit::default();
        for kg in SWEEP_KG {
            let v = scaled(&lattice_at, 0.1, kg);
            let world = WorkshopWorld::from_lattice(&v);
            let contact = world.params.ground.expect("a ground plane").contact;
            for (m, label) in [
                (world.body.mass, "full rocket on the pad"),
                (world.craft.dry_mass, "empty rocket on the pad"),
            ] {
                let inverse = face_inverse_mass(m, &v).expect("sizable");
                audit.check(
                    label,
                    m,
                    body_coupling(&contact, &inverse, m, gravity(), SUBSTEP_DT),
                );
            }
        }
        audit.finish(2 * SWEEP_KG.len());
    }

    /// Two equal one-cell fragments of the rocket's debris, as `step_fragments` pairs them.
    #[test]
    fn a_fragment_pair_passes() {
        let mut audit = Audit::default();
        for kg in SWEEP_KG {
            let v = scaled(&cell_at, 0.1, kg);
            let mp = v.mass_properties().expect("mass");
            let m = mp.mass;
            let inverse = face_inverse_mass(m, &v).expect("sizable");
            let own = fragment_contact(
                &v,
                &ActiveBody::new(DVec3::ZERO, DVec3::ZERO, m, mp.inertia),
            );
            audit.check(
                "fragment pair",
                m,
                pair_coupling(
                    &fragment_pair(&own, &own),
                    &inverse,
                    &inverse,
                    m,
                    gravity(),
                    SUBSTEP_DT,
                ),
            );
        }
        audit.finish(SWEEP_KG.len());
    }

    /// The rover branch: its obstacle contact on the rover's whole collision shape, each wheel's strut
    /// on the chassis, its slope transfer, its spin law, hop and heave damping, and the hull contact — sprung and
    /// rigid struts. The rover's part masses floor its mass near 4 kg.
    #[test]
    fn the_rover_passes() {
        let mut audit = Audit::default();
        let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0_f64);
        for rigid in [false, true] {
            for kg in SWEEP_KG {
                let v = scaled(&|s| rover_at(s, rigid), 0.3, kg);
                let label = if rigid { "rigid rover" } else { "rover" };
                let m = check_rover(&mut audit, label, &v, 1e-6 * v.cell_size);
                lightest = lightest.min(m);
                heaviest = heaviest.max(m);
            }
        }
        assert!(
            lightest < 5.0 && heaviest > 9.0e3,
            "swept {lightest:.2} to {heaviest:.0} kg"
        );
        audit.finish(2 * SWEEP_KG.len() * 20);
    }

    /// A craft of vehicle parts passes too (WI 3630), with every corner within 5 cm of an outermost plane
    /// taken to touch an obstacle at once: the contact is sized to the outermost corners alone, and parts
    /// can stand any distance apart.
    #[test]
    fn a_craft_of_vehicle_parts_passes() {
        let mut audit = Audit::default();
        check_rover(&mut audit, "cart", &super::cart(0.0), 0.05);
        audit.finish(20);
    }

    /// Audits the contacts of the rover `v` makes, its obstacle contact with all the corners within `level`
    /// metres of an outermost plane, and gives its mass.
    fn check_rover(audit: &mut Audit, label: &str, v: &VoxelCraft, level: f64) -> f64 {
        let rs = super::on_the_pad(v.clone());
        let d = rs.driven.as_ref().expect("whole");
        let body = d.asm.rover.body;
        let m = body.mass;
        let inverse = vertices_inverse_mass(
            m,
            body.inertia,
            rs.com,
            &shape_vertices(&d.collision_shape()),
            level,
        )
        .expect("sizable");
        audit.check(
            &format!("{label} on an obstacle"),
            m,
            body_coupling(
                &d.obstacle_contact,
                &inverse,
                m,
                ROVER_GRAVITY,
                ROVER_SUBSTEP_DT,
            ),
        );
        let couplings = d.asm.rover.couplings(ROVER_SUBSTEP_DT);
        for (i, wheel) in couplings.wheels.iter().enumerate() {
            audit.check(&format!("{label} wheel {i} strut"), m, wheel.chassis);
            audit.check(&format!("{label} wheel {i} slope"), m, wheel.slope);
            audit.check(&format!("{label} wheel {i} spin"), m, wheel.spin);
            let hop = Coupling {
                h_omega: ROVER_SUBSTEP_DT * wheel.quarter_car.hop,
                damping: 0.0,
                slip: 0.0,
                stick: 0.0,
            };
            audit.check(&format!("{label} wheel {i} hop"), m, hop);
            let zeta = wheel.quarter_car.heave_zeta;
            if zeta.is_nan() || zeta < HEAVE_ZETA_MIN {
                audit.fail(format!(
                    "{label} wheel {i} at {m:.3} kg: heave ζ {zeta} (≥ {HEAVE_ZETA_MIN})"
                ));
            }
        }
        audit.check(
            &format!("{label} hull"),
            m,
            couplings.hull.expect("hull points"),
        );
        audit.check(&format!("{label} tire grip"), m, couplings.grip);
        audit.check(&format!("{label} brake hold"), m, couplings.hold);
        m
    }

    /// A grade of `g` (rise over run) rising along +Z, wide and long enough for every swept build.
    fn grade(g: f64) -> Terrain {
        Terrain {
            amplitude: 0.0,
            ramp: Some(Ramp {
                center_x: 0.0,
                half_width: 1.0e3,
                start_z: -1.0e3,
                run: 2.0e3,
                angle: g.atan(),
            }),
            ..Default::default()
        }
    }

    /// How [`on_a_grade`] runs a rover.
    #[derive(Clone, Copy, PartialEq)]
    enum Run {
        Free,
        Braked,
        Climb,
    }

    /// The rover `v` builds under `gravity`, set down on [`grade`] `g` with its highest-standing wheel a
    /// thousandth of a cell clear and stepped 12 s: free, every wheel braked at the workshop's brake, or
    /// at full throttle on its drive wheels. `each` sees the time and the rover at the start and after
    /// every substep.
    fn on_a_grade(
        v: &VoxelCraft,
        g: f64,
        gravity: f64,
        run: Run,
        mut each: impl FnMut(f64, &Rover),
    ) {
        let terrain = grade(g);
        let mut asm = assemble_rover(v, DVec3::ZERO, gravity).expect("a rover");
        let y = asm
            .rover
            .wheels
            .iter()
            .map(|w| terrain.height(w.mount.x, w.mount.z) - (w.mount.y - w.rest_length - w.radius))
            .fold(f64::NEG_INFINITY, f64::max);
        asm.rover.body.position = DVec3::new(0.0, y + 1e-3 * v.cell_size, 0.0);
        let brake = if run == Run::Braked {
            asm.rover.body.mass * ROVER_BRAKE_PER_KG
        } else {
            0.0
        };
        for w in asm.rover.wheels.iter_mut() {
            w.brake = brake;
        }
        each(0.0, &asm.rover);
        for k in 0..(12.0 / ROVER_SUBSTEP_DT).round() as usize {
            if run == Run::Climb {
                let torque = asm.powertrain.drive_torque(1.0, ROVER_SUBSTEP_DT);
                for (i, w) in asm.rover.wheels.iter_mut().enumerate() {
                    w.drive_torque = if asm.drive.contains(&i) { torque } else { 0.0 };
                }
            }
            asm.rover.step(&terrain, ROVER_SUBSTEP_DT);
            each((k + 1) as f64 * ROVER_SUBSTEP_DT, &asm.rover);
        }
    }

    /// [`on_a_grade`] on a 2 % grade, free or braked: the probe from 4 s and the body's Z at 4 s and at
    /// 12 s.
    fn on_the_slope(v: &VoxelCraft, braked: bool) -> (RestProbe, f64, f64) {
        let mut probe = RestProbe::from(4.0);
        let (mut z4, mut z12) = (f64::NAN, f64::NAN);
        let run = if braked { Run::Braked } else { Run::Free };
        on_a_grade(v, 0.02, ROVER_GRAVITY, run, |t, rover| {
            probe.sample(t, &rover.body);
            if z4.is_nan() && t >= 4.0 {
                z4 = rover.body.position.z;
            }
            z12 = rover.body.position.z;
        });
        (probe, z4, z12)
    }

    /// The shipping sprung rovers: the `-- rover` slab, the workshop's lattice and the moon buggy.
    fn shipping_rovers() -> [(&'static str, VoxelCraft); 3] {
        [
            ("sprung slab", rover_at(0.3, false)),
            ("workshop lattice", wheeled_lattice()),
            ("moon buggy", crate::moon_scene::build_buggy()),
        ]
    }

    /// A braked rover keeps still on a 2 % grade at every swept size, sprung and rigid, and as the
    /// workshop's lattice and the moon buggy (WI 3241): from 4 s to 12 s it moves at most 1 mm/s, drifts
    /// at most 1 mm and turns at most 0.005 rad/s on each axis. A locked wheel's slip law alone lets a
    /// rover creep downhill.
    #[test]
    fn a_braked_rover_holds_on_a_gentle_slope() {
        let mut builds: Vec<(String, VoxelCraft)> = Vec::new();
        for rigid in [false, true] {
            let strut = if rigid { "rigid" } else { "sprung" };
            // The sprung 1 kg build, a 4.4 kg rover on 8 µm cells, spins up on any slope, braked or not.
            for kg in SWEEP_KG.into_iter().filter(|&kg| rigid || kg > 1.0) {
                builds.push((
                    format!("{strut} {kg} kg"),
                    scaled(&|s| rover_at(s, rigid), 0.3, kg),
                ));
            }
        }
        builds.push(("workshop lattice".to_string(), wheeled_lattice()));
        builds.push(("moon buggy".to_string(), crate::moon_scene::build_buggy()));
        let mut failures = Vec::new();
        for (label, v) in builds {
            let (probe, _, _) = on_the_slope(&v, true);
            let (speed, spin, drift) = (probe.speed, probe.spin.max_element(), probe.drift());
            if speed > 1e-3 || spin > 5e-3 || drift > 1e-3 {
                failures.push(format!(
                    "{label}: speed {speed:.2e} m/s, spin {spin:.2e} rad/s, drift {drift:.2e} m"
                ));
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// The moon buggy with its struts made rigid.
    fn rigid_buggy() -> VoxelCraft {
        let mut v = crate::moon_scene::build_buggy();
        for p in v.parts.iter_mut() {
            if let PartKind::Suspension(s) = &mut p.kind {
                *s = SuspensionSpec::rigid(s.rest_length);
            }
        }
        v
    }

    /// A braked rover keeps still on 20 % and 30 % grades at moon gravity, as at Earth gravity (WI 3288):
    /// the moon buggy sprung and rigid at the moon scene's gravity, and the slab, the workshop lattice and
    /// both buggies at Earth gravity. From 4 s to 12 s it moves at most 1 mm/s, drifts at most 1 mm and
    /// turns at most 0.005 rad/s on each axis.
    #[test]
    fn a_braked_rover_holds_on_a_steep_grade_at_moon_gravity() {
        let asset = generate(918_273_645, Archetype::Moon);
        let moon = (asset.mu / (asset.radius * asset.radius)).max(0.5);
        let rows: Vec<(&str, VoxelCraft, f64)> = vec![
            ("moon buggy, moon", crate::moon_scene::build_buggy(), moon),
            ("rigid buggy, moon", rigid_buggy(), moon),
            ("sprung slab, Earth", rover_at(0.3, false), ROVER_GRAVITY),
            ("workshop lattice, Earth", wheeled_lattice(), ROVER_GRAVITY),
            (
                "moon buggy, Earth",
                crate::moon_scene::build_buggy(),
                ROVER_GRAVITY,
            ),
            ("rigid buggy, Earth", rigid_buggy(), ROVER_GRAVITY),
        ];
        let mut failures = Vec::new();
        for (label, v, gravity) in &rows {
            for g in [0.2, 0.3] {
                let mut probe = RestProbe::from(4.0);
                on_a_grade(v, g, *gravity, Run::Braked, |t, rover| {
                    probe.sample(t, &rover.body)
                });
                let (speed, spin, drift) = (probe.speed, probe.spin.max_element(), probe.drift());
                if !(speed <= 1e-3 && spin <= 5e-3 && drift <= 1e-3) {
                    failures.push(format!(
                        "{label} on {g}: speed {speed:.2e} m/s, spin {spin:.2e} rad/s, drift \
                         {drift:.2e} m"
                    ));
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// A free sprung rover rolls down the 2 % grade as the rigid-strut one does (WI 3262): from 4 s to
    /// 12 s its mean downhill speed is within 1 % of the 0.3 m rigid slab's, which is above 1 mm/s, so
    /// the hold engages only under the brake. The sweep runs from 10 kg up: the sprung 1 kg build spins
    /// up on any slope and the 3 kg one rolls more slowly.
    #[test]
    fn a_free_sprung_rover_rolls_down_a_gentle_slope_as_a_rigid_one_does() {
        let downhill = |v: &VoxelCraft| {
            let (_, z4, z12) = on_the_slope(v, false);
            (z4 - z12) / 8.0
        };
        let rigid = downhill(&rover_at(0.3, true));
        assert!(rigid > 1e-3, "the rigid slab downhill at {rigid:.3e} m/s");
        let mut builds: Vec<(String, VoxelCraft)> = shipping_rovers()
            .into_iter()
            .map(|(label, v)| (label.to_string(), v))
            .collect();
        for kg in SWEEP_KG.into_iter().filter(|&kg| kg >= 10.0) {
            builds.push((
                format!("sprung {kg} kg"),
                scaled(&|s| rover_at(s, false), 0.3, kg),
            ));
        }
        let mut failures = Vec::new();
        for (label, v) in builds {
            let speed = downhill(&v);
            if (speed - rigid).abs() > 0.01 * rigid {
                failures.push(format!(
                    "{label}: downhill at {speed:.4e} m/s against the rigid slab's {rigid:.4e}"
                ));
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// A heavy rover's wheels settle on a 2 % grade without ringing at the substep (WI 3279): the 3 t
    /// and 10 t builds, sprung and rigid, set down free. From 11 s to 12 s each wheel's spin changes by
    /// at most 1e-6 rad/s and its slip ratio by at most 1e-6 between consecutive substeps, and the body's
    /// angular velocity by at most 1e-9 rad/s on each axis.
    #[test]
    fn a_heavy_rovers_wheels_settle_without_ringing() {
        let mut failures = Vec::new();
        for rigid in [false, true] {
            for kg in [3e3, 1e4] {
                let label = format!("{} {kg} kg", if rigid { "rigid" } else { "sprung" });
                let v = scaled(&|s| rover_at(s, rigid), 0.3, kg);
                let (mut spin, mut slip, mut omega) = (0.0_f64, 0.0_f64, DVec3::ZERO);
                let mut finite = true;
                let mut last: Option<(Vec<(f64, f64)>, DVec3)> = None;
                on_a_grade(&v, 0.02, ROVER_GRAVITY, Run::Free, |t, rover| {
                    let wheels: Vec<(f64, f64)> = rover
                        .wheels
                        .iter()
                        .map(|w| (w.spin, w.slip_ratio))
                        .collect();
                    let w = rover.body.angular_velocity();
                    finite &=
                        w.is_finite() && wheels.iter().all(|(s, r)| s.is_finite() && r.is_finite());
                    if t > 11.0 {
                        if let Some((before, w0)) = &last {
                            for ((s0, r0), (s1, r1)) in before.iter().zip(&wheels) {
                                spin = spin.max((s1 - s0).abs());
                                slip = slip.max((r1 - r0).abs());
                            }
                            omega = omega.max((w - *w0).abs());
                        }
                    }
                    last = Some((wheels, w));
                });
                if !(finite && spin <= 1e-6 && slip <= 1e-6 && omega.max_element() <= 1e-9) {
                    failures.push(format!(
                        "{label}: spin {spin:.3e} rad/s, slip {slip:.3e}, body rate {:.3e} \
                         rad/s between substeps, finite {finite}",
                        omega.max_element()
                    ));
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// A free sprung rover runs down a 30 % grade without tumbling (WI 3262): from 1 s on it turns at
    /// most 0.5 rad/s on each axis, and at 12 s it moves faster than 5 m/s but no faster than the height
    /// it lost could make it with nothing dissipated.
    #[test]
    fn a_free_rover_runs_down_a_steep_grade_upright() {
        let mut failures = Vec::new();
        for (label, v) in shipping_rovers() {
            let (mut y0, mut spin, mut speed, mut drop) = (f64::NAN, DVec3::ZERO, 0.0, 0.0);
            on_a_grade(&v, 0.3, ROVER_GRAVITY, Run::Free, |t, rover| {
                let b = &rover.body;
                if y0.is_nan() {
                    y0 = b.position.y;
                }
                if t >= 1.0 {
                    spin = spin.max(b.angular_velocity().abs());
                }
                speed = b.velocity.length();
                drop = y0 - b.position.y;
            });
            let most = (2.0 * ROVER_GRAVITY * drop).sqrt();
            if spin.max_element() > 0.5 || speed > most || speed <= 5.0 {
                failures.push(format!(
                    "{label}: spin {:.3e} rad/s, at {speed:.3} m/s against {most:.3} m/s from a \
                     {drop:.3} m drop",
                    spin.max_element()
                ));
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// A sprung rover's struts stay loaded rolling down a 30 % grade (WI 3262): from 8 s to 12 s each
    /// axle hangs above its free length by at least a quarter of the static sag (0.25 of the rest
    /// length). An axle drop stored against the start-of-step hub tops the struts out here.
    #[test]
    fn the_struts_stay_loaded_rolling_down_a_steep_grade() {
        let mut wheels: Vec<(f64, f64)> = Vec::new();
        on_a_grade(
            &rover_at(0.3, false),
            0.3,
            ROVER_GRAVITY,
            Run::Free,
            |t, rover| {
                if wheels.is_empty() {
                    wheels = rover
                        .wheels
                        .iter()
                        .map(|w| (f64::NEG_INFINITY, w.rest_length))
                        .collect();
                }
                if t >= 8.0 {
                    for (most, w) in wheels.iter_mut().zip(&rover.wheels) {
                        most.0 = most.0.max(w.axle_drop);
                    }
                }
            },
        );
        for (i, &(most, rest)) in wheels.iter().enumerate() {
            let limit = rest - 0.25 * 0.25 * rest;
            assert!(
                most < limit,
                "wheel {i}: axle drop up to {most:.4} m (rest {rest:.4} m, limit {limit:.4} m)"
            );
        }
    }

    /// A rover at full throttle climbs less far up a steeper grade (WI 3262): in 12 s each shipping
    /// rover's distance up the grade falls strictly from flat to 10 % to 30 %.
    #[test]
    fn a_full_throttle_climb_slows_with_the_grade() {
        let mut failures = Vec::new();
        for (label, v) in shipping_rovers() {
            let climbs = [0.0, 0.1, 0.3].map(|g| {
                let (mut z0, mut z) = (f64::NAN, f64::NAN);
                on_a_grade(&v, g, ROVER_GRAVITY, Run::Climb, |_, rover| {
                    if z0.is_nan() {
                        z0 = rover.body.position.z;
                    }
                    z = rover.body.position.z;
                });
                z - z0
            });
            if !(climbs[0] > climbs[1] && climbs[1] > climbs[2]) {
                failures.push(format!(
                    "{label}: {:.1} m flat, {:.1} m at 10 %, {:.1} m at 30 %",
                    climbs[0], climbs[1], climbs[2]
                ));
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// The builds the ride tests read (WI 3179): the coupling sweep, each preset's slab across cell
    /// sizes, and the shipping rovers.
    fn ride_builds() -> Vec<(String, VoxelCraft)> {
        let mut builds = Vec::new();
        for rigid in [false, true] {
            let strut = if rigid { "rigid" } else { "sprung" };
            for kg in SWEEP_KG {
                builds.push((
                    format!("sweep {strut} {kg} kg"),
                    scaled(&|s| rover_at(s, rigid), 0.3, kg),
                ));
            }
            for (name, preset) in [
                ("OffRoad", WheelPreset::OffRoad),
                ("Road", WheelPreset::Road),
                ("Slick", WheelPreset::Slick),
            ] {
                for cell in [0.05, 0.1, 0.25, 0.3, 0.5, 1.0] {
                    builds.push((
                        format!("{name} {strut} {cell} m"),
                        rover_with(cell, rigid, preset),
                    ));
                }
            }
        }
        builds.push(("workshop lattice".to_string(), wheeled_lattice()));
        builds.push(("moon buggy".to_string(), crate::moon_scene::build_buggy()));
        builds
    }

    /// Every rover rides at its geometric frequency with heave ζ 0.7 (WI 3179): a sprung corner at
    /// `√(g/(0.25·rest_length))`, a rigid strut's at `√(g/(share·profile))`. The builds the substep's
    /// margins hold are named.
    #[test]
    fn the_rover_rides_at_its_geometric_frequency() {
        let expected_bound = [
            "sweep sprung 1 kg",
            "sweep sprung 3 kg",
            "sweep rigid 1 kg",
            "Slick rigid 0.05 m",
            "Slick rigid 0.1 m",
            "Slick rigid 0.25 m",
            "Slick rigid 0.3 m",
        ];
        let g = ROVER_GRAVITY;
        let mut bound = Vec::new();
        let mut failures = Vec::new();
        for (label, v) in ride_builds() {
            let authored = v
                .parts
                .iter()
                .find_map(|p| match p.kind {
                    PartKind::Tire(t) => Some(t.stiffness),
                    _ => None,
                })
                .expect("a tire");
            let rover = assemble_rover(&v, DVec3::ZERO, g).expect("a rover").rover;
            let couplings = rover.couplings(ROVER_SUBSTEP_DT);
            let live = rover.wheels.iter().filter(|w| !w.inert);
            let mut any_bound = false;
            for (i, (w, c)) in live.zip(&couplings.wheels).enumerate() {
                if w.ride_bound {
                    any_bound = true;
                    continue;
                }
                let sag = if w.rigid_suspension {
                    tire_sag_share(authored) * (w.radius - w.rim_radius)
                } else {
                    0.25 * w.rest_length
                };
                let ratio = c.quarter_car.ride / (g / sag).sqrt();
                let zeta = c.quarter_car.heave_zeta;
                if (ratio - 1.0).abs() > 0.05 || (zeta - 0.7).abs() > 0.05 {
                    failures.push(format!(
                        "{label} wheel {i}: ride {ratio:.4} of its law, heave ζ {zeta:.4}"
                    ));
                }
            }
            if any_bound {
                bound.push(label);
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
        assert_eq!(bound, expected_bound, "the ride-bound builds");
    }

    /// Settled on flat ground, a sprung rover's body sags a quarter of its strut and a rigid one's
    /// tires 2 % of their profile, the OffRoad share (`TIRE_REFERENCE_LOADING` over 5×10⁴ N/m), at
    /// every size (WI 3179).
    #[test]
    fn the_rover_sags_the_same_share_at_every_size() {
        let terrain = Terrain {
            amplitude: 0.0,
            ..Default::default()
        };
        let mut failures = Vec::new();
        for rigid in [false, true] {
            for cell in [0.05, 0.1, 0.3, 1.0] {
                let v = rover_at(cell, rigid);
                let mut rover = assemble_rover(&v, DVec3::ZERO, ROVER_GRAVITY)
                    .expect("a rover")
                    .rover;
                let ground = terrain.height(0.0, 0.0);
                let low = rover
                    .wheels
                    .iter()
                    .map(|w| w.mount.y - w.rest_length - w.radius)
                    .fold(f64::INFINITY, f64::min);
                rover.body.position = DVec3::new(0.0, ground - low + 1e-3 * cell, 0.0);
                for _ in 0..(4.0 / ROVER_SUBSTEP_DT) as usize {
                    rover.step(&terrain, ROVER_SUBSTEP_DT);
                }
                let speed = rover.body.velocity.length();
                assert!(speed < 1e-3, "{cell} m still moving at {speed:e} m/s");
                for (i, w) in rover.wheels.iter().enumerate() {
                    let hub = rover.body.position + rover.body.orientation * w.mount;
                    let under = terrain.height(hub.x, hub.z);
                    let (share, target) = if rigid {
                        let tire = w.rest_length + w.radius - (hub.y - under);
                        (tire / (w.radius - w.rim_radius), 0.02)
                    } else {
                        let strut = w.rest_length - w.axle_drop;
                        let tire = under + w.radius - (hub.y - w.axle_drop);
                        ((strut + tire) / w.rest_length, 0.25)
                    };
                    if (share / target - 1.0).abs() > 0.05 {
                        failures.push(format!(
                            "{} {cell} m wheel {i}: sags {share:.4}, not {target}",
                            if rigid { "rigid" } else { "sprung" }
                        ));
                    }
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }
}

/// Four wheels on long springs and two axles, under a frame with a bumper that stands 5 mm behind its
/// nose, all vehicle parts, with the ground `depth` metres below the origin (WI 3630).
fn cart(depth: f64) -> VoxelCraft {
    use bevy::math::DQuat;
    use sounding_sim::collision::BoxShape;
    use sounding_sim::vehicle::{Job, Mounting, VehiclePart, WheelSpec};
    use sounding_sim::voxel::{SuspensionSpec, TireSpec};
    let part = |id, on: Option<u32>, at: [f64; 3], half: [f64; 3], mass, job| {
        let place = DVec3::from_array(at) - DVec3::Y * depth;
        VehiclePart {
            id,
            name: format!("part {id}"),
            mounting: on.map(|on| Mounting {
                on,
                point: "there".into(),
                strength: None,
            }),
            place,
            turn: DQuat::IDENTITY,
            mirrored: false,
            mass,
            boxes: vec![BoxShape {
                center: place,
                half_extents: DVec3::from_array(half),
            }],
            job,
        }
    };
    let wheel = Job::Wheel(WheelSpec {
        rim_radius: 0.27,
        tire: TireSpec {
            stiffness: 5.0e4,
            ..TireSpec::new(0.18)
        },
        shear_speed: 18.0,
    });
    let mut cart = VoxelCraft::new(0.5);
    let parts = &mut cart.vehicle_parts;
    parts.push(part(
        1,
        None,
        [0.0, 0.8, 0.0],
        [0.4, 0.1, 2.0],
        800.0,
        Job::Structure,
    ));
    parts.push(part(
        20,
        Some(1),
        [0.0, 0.8, 1.895],
        [0.8, 0.15, 0.1],
        40.0,
        Job::Trim,
    ));
    let spring = Job::Spring(SuspensionSpec {
        rest_length: 0.3,
        travel: 0.2,
        rigid: false,
    });
    for (axle, z) in [(2, 1.5), (3, -1.5)] {
        let steers = Job::Axle { steers: axle == 2 };
        parts.push(part(
            axle,
            Some(1),
            [0.0, 0.45, z],
            [0.6, 0.06, 0.06],
            100.0,
            steers,
        ));
        for (id, x) in [(2 * axle, 0.8), (2 * axle + 1, -0.8)] {
            parts.push(part(
                id,
                Some(axle),
                [x, 0.45, z],
                [0.14, 0.45, 0.45],
                60.0,
                wheel,
            ));
            parts.push(part(
                10 + id,
                Some(axle),
                [0.5 * x, 0.6, z],
                [0.05, 0.1, 0.05],
                10.0,
                spring,
            ));
        }
    }
    cart.normalize_vehicle_parts();
    assert_eq!(cart.check_vehicle_parts(), Ok(()));
    cart
}

/// A craft of vehicle parts starts its drive test just above the ground, wherever it was built.
#[test]
fn a_craft_of_vehicle_parts_starts_on_its_wheels() {
    for depth in [0.0, 1.8, -0.2] {
        let cart = cart(depth);
        let asm = assemble_rover(&cart, DVec3::ZERO, ROVER_GRAVITY).expect("wheels");
        let ground = TestGround::Flat(Terrain {
            amplitude: 0.0,
            ..Default::default()
        });
        let world = WorkshopWorld::rover(asm, cart, ground);
        let rs = world.rover.as_ref().expect("rover world");
        let rover = &rs.driven.as_ref().expect("whole").asm.rover;
        for w in &rover.wheels {
            let bottom = rover.body.position.y + w.mount.y - w.axle_drop - w.radius;
            assert!(
                (0.0..0.1).contains(&bottom),
                "built {depth} m down: a tyre starts {bottom:.3} m above the ground"
            );
        }
    }
}

/// A rover's collision shape has each part's wheel once: from the rover, not from the craft as well.
#[test]
fn a_rovers_shape_has_each_vehicle_wheel_once() {
    let cart = cart(0.0);
    let com = cart.mass_properties().expect("a mass").center_of_mass;
    let rover = assemble_rover(&cart, DVec3::ZERO, ROVER_GRAVITY)
        .expect("wheels")
        .rover;
    let (boxes, convexes) = chassis_parts(&cart);
    let CollisionShape::CuboidCompound(boxes) =
        rover_collision_shape(&boxes, &convexes, &rover, com)
    else {
        panic!("boxes only");
    };
    assert_eq!(boxes.len(), 8 + 4);
    for p in cart.vehicle_parts.iter().filter(|p| p.is_wheel()) {
        let here = boxes.iter().filter(|b| b.center.distance(p.place) < 1.0e-3);
        assert_eq!(here.count(), 1, "wheel {}", p.id);
    }
}
