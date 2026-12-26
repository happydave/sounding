use super::*;
use crate::contact_surface::ContactSurface;
use crate::rover::{assemble_rover, RoverAssembly, SUBSTEP_DT};
use crate::shape::{FillMode, Form, ShapedCell};
use crate::terrain::{Ramp, Terrain};
use crate::vehicle::gear::RunningGear;
use crate::vehicle::tests::shipped_truck;
use crate::voxel::{Material, Voxel};
use glam::{DQuat, IVec3};

const GRAVITY: DVec3 = DVec3::new(0.0, -9.81, 0.0);

/// A unit cell's piece at `at`, at a substep of `dt`.
fn cube(at: DVec3, speed: DVec3, dt: f64) -> Loose {
    cube_of(1.0, at, speed, dt)
}

fn cube_of(size: f64, at: DVec3, speed: DVec3, dt: f64) -> Loose {
    let mut c = VoxelCraft::new(size);
    c.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mp = c.mass_properties().expect("one voxel has mass");
    let body = ActiveBody::new(at, speed, mp.mass, mp.inertia);
    Loose::new(c, body, dt)
}

fn level(height: f64) -> impl Fn(DVec3) -> Plane {
    move |_| Plane {
        normal: DVec3::Y,
        offset: height,
    }
}

fn wall(center: DVec3, half: DVec3) -> (ActiveBody, Shape) {
    let body = ActiveBody::new(center, DVec3::ZERO, 1.0e12, DMat3::IDENTITY);
    let shape = CollisionShape::CuboidCompound(vec![BoxShape {
        center: DVec3::ZERO,
        half_extents: half,
    }]);
    (body, Shape::of_obstacle(&shape))
}

/// Steps the pieces `steps` times on the ground alone.
fn run(pieces: Vec<Loose>, ground: f64, gravity: DVec3, dt: f64, steps: usize) -> Vec<Loose> {
    let ground = level(ground);
    let around = Around {
        ground: &ground,
        obstacles: &[],
        rover: None,
        gravity,
    };
    let mut debris = Debris {
        pieces,
        ..Default::default()
    };
    for _ in 0..steps {
        debris.step(&around, dt);
    }
    debris.pieces
}

#[test]
fn debris_fragment_falls_and_comes_to_rest() {
    let cube = cube(DVec3::new(0.0, 5.0, 0.0), DVec3::ZERO, 0.004);
    let b = &run(vec![cube], 0.0, GRAVITY, 0.004, 3000)[0].body;
    // Its middle rests half a cell above the ground.
    assert!((0.4..0.6).contains(&b.position.y), "at {}", b.position);
    assert!(b.velocity.length() < 0.1, "still at {}", b.velocity);
}

#[test]
fn debris_overlapping_fragments_separate_without_sinking() {
    let cubes = [0.0, 0.5].map(|x| cube(DVec3::X * x, DVec3::ZERO, 0.004));
    let after = run(cubes.into(), -1000.0, DVec3::ZERO, 0.004, 50);
    let apart = after[1].body.position.distance(after[0].body.position);
    assert!(apart > 0.6, "{apart} m apart, from 0.5");
    for p in &after {
        assert!(p.body.position.y.abs() < 0.1, "at {}", p.body.position);
    }
}

#[test]
fn debris_free_fall_is_gravity_impulse_and_finite() {
    let dt = 0.01;
    let after = run(
        vec![cube(DVec3::ZERO, DVec3::ZERO, dt)],
        -1000.0,
        GRAVITY,
        dt,
        1,
    );
    let v = after[0].body.velocity;
    assert!(v.distance(GRAVITY * dt) < 1.0e-12, "{v}");
}

#[test]
fn debris_is_stopped_by_a_static_obstacle() {
    let mut debris = Debris {
        pieces: vec![cube(DVec3::Y * 0.5, DVec3::X * 8.0, 0.004)],
        ..Default::default()
    };
    let (body, shape) = wall(DVec3::new(3.0, 0.5, 0.0), DVec3::new(0.5, 1.0, 1.0));
    let around = Around {
        ground: &level(-1000.0),
        obstacles: &[Obstacle {
            body: &body,
            shape: &shape,
        }],
        rover: None,
        gravity: DVec3::ZERO,
    };
    for _ in 0..400 {
        debris.step(&around, 0.004);
    }
    let x = debris.pieces[0].body.position.x;
    assert!(x < 2.0, "through the wall's face at 2.5, to {x}");
}

/// A wheel is a hull and the wall a box.
#[test]
fn a_loose_wheel_is_stopped_by_a_wall() {
    let wheel = alone(&shipped_truck(), FRONT_LEFT);
    let at = DVec3::Y * standing(&wheel);
    let wheel = set_down(wheel, at, DQuat::IDENTITY, DVec3::Z * 5.0);
    let mut debris = Debris {
        pieces: vec![wheel],
        ..Default::default()
    };
    let (body, shape) = wall(DVec3::Z * 3.0, DVec3::new(2.0, 2.0, 0.5));
    let around = Around {
        ground: &level(0.0),
        obstacles: &[Obstacle {
            body: &body,
            shape: &shape,
        }],
        rover: None,
        gravity: GRAVITY,
    };
    let mut farthest = 0.0_f64;
    for _ in 0..seconds(2.0) {
        debris.step(&around, SUBSTEP_DT);
        farthest = farthest.max(debris.pieces[0].body.position.z);
    }
    assert!(
        (1.5..2.5).contains(&farthest),
        "{farthest} m, to a wall at 2.5"
    );
}

/// A cube that meets a wall with its left half is turned to the left by it.
#[test]
fn debris_is_turned_by_an_obstacle_beside_its_middle() {
    let mut debris = Debris {
        pieces: vec![cube(DVec3::ZERO, DVec3::Z * 8.0, 0.004)],
        ..Default::default()
    };
    let (body, shape) = wall(DVec3::new(1.0, 0.0, 2.0), DVec3::new(0.9, 1.0, 0.5));
    let around = Around {
        ground: &level(-1000.0),
        obstacles: &[Obstacle {
            body: &body,
            shape: &shape,
        }],
        rover: None,
        gravity: DVec3::ZERO,
    };
    for _ in 0..100 {
        debris.step(&around, 0.004);
    }
    let spin = debris.pieces[0].body.angular_velocity();
    assert!(spin.y > 1.0, "{spin} rad/s");
}

/// A pair's friction is capped at the pair's series value (WI 3070): two 1 m cubes pressed 1 mm together,
/// the top one slipping at 0.1 mm/s, keep the sign of their slip over one substep.
#[test]
fn a_fragment_pairs_friction_does_not_reverse_their_slip() {
    let slip = 1.0e-4;
    let cubes = vec![
        cube(DVec3::ZERO, DVec3::ZERO, 0.004),
        cube(DVec3::Y * (1.0 - 1.0e-3), DVec3::X * slip, 0.004),
    ];
    let after = run(cubes, -100.0, DVec3::ZERO, 0.004, 1);
    let after = after[1].body.velocity.x - after[0].body.velocity.x;
    assert!(
        after > 0.0 && after < slip,
        "relative slip {after} m/s after one substep, from {slip}"
    );
}

/// The coupling audit (WI 3121): a piece's ground contact and a pair's, at the rover's substep, for a
/// one-cell aluminium piece scaled from 1 kg to 10 t.
#[test]
fn debris_contacts_pass_the_coupling_audit() {
    use crate::contact::face_inverse_mass;
    use crate::coupling::sweep::{scaled, Audit, SWEEP_KG};
    use crate::coupling::{body_coupling, pair_coupling};
    let dt = SUBSTEP_DT;
    let at = |s: f64| {
        let mut c = VoxelCraft::new(s);
        c.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        c
    };
    let mut audit = Audit::default();
    for kg in SWEEP_KG {
        let v = scaled(&at, 1.0, kg);
        let m = v.mass_properties().expect("mass").mass;
        let inverse = face_inverse_mass(m, &v).expect("sizable");
        let own = debris_contact(m, &v, dt);
        audit.check(
            "piece on the ground",
            m,
            body_coupling(&own, &inverse, m, 9.81, dt),
        );
        let pair = debris_pair(&own, &own);
        audit.check(
            "pair of pieces",
            m,
            pair_coupling(&pair, &inverse, &inverse, m, 9.81, dt),
        );
    }
    audit.finish(2 * SWEEP_KG.len());
}

/// A lone 0.1 m aluminium piece (2.7 kg), released 1 mm above the ground against a wall it touches, keeps
/// still at the rover's substep and is never thrown above its release (WI 3121).
#[test]
fn a_lone_light_fragment_rests_against_a_wall() {
    let dt = SUBSTEP_DT;
    let mut debris = Debris {
        pieces: vec![cube_of(0.1, DVec3::Y * 0.051, DVec3::ZERO, dt)],
        ..Default::default()
    };
    // The wall's face is the cube's, x = 0.05.
    let (body, shape) = wall(DVec3::new(0.3, 0.25, 0.0), DVec3::splat(0.25));
    let around = Around {
        ground: &level(0.0),
        obstacles: &[Obstacle {
            body: &body,
            shape: &shape,
        }],
        rover: None,
        gravity: GRAVITY,
    };
    let (mut start, mut speed, mut spin, mut top) = (None, 0.0_f64, DVec3::ZERO, f64::NEG_INFINITY);
    for k in 0..(10.0 / dt).round() as usize {
        debris.step(&around, dt);
        let b = &debris.pieces[0].body;
        top = top.max(b.position.y);
        if (k + 1) as f64 * dt >= 4.0 {
            start.get_or_insert(b.position);
            speed = speed.max(DVec3::new(b.velocity.x, 0.0, b.velocity.z).length());
            spin = spin.max(b.angular_velocity().abs());
        }
    }
    let d = debris.pieces[0].body.position - start.expect("stepped past 4 s");
    let drift = DVec3::new(d.x, 0.0, d.z).length();
    assert!(d.is_finite());
    assert!(top <= 0.052, "the piece rose to {top} m");
    assert!(speed <= 1e-3, "horizontal speed {speed} m/s at rest");
    assert!(
        spin.max_element() <= 5e-3,
        "angular velocity {spin} rad/s at rest"
    );
    assert!(drift <= 1e-3, "crept {drift} m");
}

// The parts of a vehicle.

const BUMPER: u32 = 5;
const SEAT: u32 = 8;
const CAB: u32 = 11;
const BED: u32 = 15;
const FRONT_AXLE: u32 = 22;
const FRONT_LEFT: u32 = 23;

const RAMP_RUN: f64 = 3.0;
const RAMP_ANGLE: f64 = std::f64::consts::FRAC_PI_6;

/// The part `top` of a craft with what is on it, as a craft of its own.
fn piece_of(craft: &VoxelCraft, top: u32) -> VoxelCraft {
    let on = craft.vehicle_subtree(top);
    let mut piece = craft.clone();
    piece.vehicle_parts.retain(|p| on.contains(&p.id));
    for p in &mut piece.vehicle_parts {
        if p.id == top {
            p.mounting = None;
        }
    }
    piece
}

/// One part of a craft by itself.
fn alone(craft: &VoxelCraft, id: u32) -> VoxelCraft {
    let mut piece = piece_of(craft, id);
    piece.vehicle_parts.retain(|p| p.id == id);
    piece
}

fn com_of(craft: &VoxelCraft) -> DVec3 {
    craft.mass_properties().unwrap().center_of_mass
}

/// A truck, and what has come off it, on some ground.
struct Scene<G> {
    ground: G,
    craft: VoxelCraft,
    truck: RoverAssembly,
    shape: Shape,
    rolled: Vec<f64>,
    debris: Debris,
}

impl<G: ContactSurface> Scene<G> {
    fn new(ground: G, height: f64, speed: f64) -> Self {
        let craft = shipped_truck();
        let at = com_of(&craft) + DVec3::Y * height;
        let mut truck = assemble_rover(&craft, at, -GRAVITY.y).unwrap();
        truck.rover.body.velocity = DVec3::Z * speed;
        for w in &mut truck.rover.wheels {
            w.spin = speed / w.radius;
        }
        Self {
            shape: Shape::of_rover(&craft, &truck.rover, &truck.wheel_parts, com_of(&craft)),
            rolled: vec![0.0; truck.rover.wheels.len()],
            debris: Debris::default(),
            ground,
            craft,
            truck,
        }
    }

    fn gear(&self) -> RunningGear {
        let (rover, parts) = (&self.truck.rover, &self.truck.wheel_parts);
        RunningGear::of(&self.craft, rover, com_of(&self.craft), parts, &self.rolled)
    }

    /// Takes the part off with what is on it, and lets it go.
    fn take_off(&mut self, id: u32) {
        let gear = self.gear();
        let (com, body) = (com_of(&self.craft), &self.truck.rover.body);
        let stance = Stance::new(&self.craft, &gear);
        let piece = piece_of(&self.craft, id);
        let piece = Loose::off(&stance, piece, id, body, com, SUBSTEP_DT).unwrap();
        let mut rest = self.craft.clone();
        rest.remove_vehicle_part(id);
        self.truck = self.truck.going_on(&self.craft, &rest).unwrap();
        self.craft = rest;
        let (rover, parts) = (&self.truck.rover, &self.truck.wheel_parts);
        self.shape = Shape::of_rover(&self.craft, rover, parts, com_of(&self.craft));
        self.rolled = vec![0.0; rover.wheels.len()];
        let ground = |at| plane(&self.ground, at);
        let around = Around {
            ground: &ground,
            obstacles: &[],
            rover: Some(Pusher {
                body: &rover.body,
                shape: &self.shape,
            }),
            gravity: GRAVITY,
        };
        self.debris.let_go(vec![piece], &around);
    }

    fn step(&mut self, throttle: f64) {
        let torque = self.truck.powertrain.drive_torque(throttle, SUBSTEP_DT);
        for &i in &self.truck.drive {
            self.truck.rover.wheels[i].drive_torque = torque;
        }
        self.truck.rover.step(&self.ground, SUBSTEP_DT);
        for (rolled, w) in self.rolled.iter_mut().zip(&self.truck.rover.wheels) {
            *rolled += w.spin * SUBSTEP_DT;
        }
        let ground = |at| plane(&self.ground, at);
        let around = Around {
            ground: &ground,
            obstacles: &[],
            rover: Some(Pusher {
                body: &self.truck.rover.body,
                shape: &self.shape,
            }),
            gravity: GRAVITY,
        };
        self.debris.step(&around, SUBSTEP_DT);
    }
}

fn plane(ground: &impl ContactSurface, at: DVec3) -> Plane {
    let height = ground.height(at.x, at.z);
    Plane::through(DVec3::new(at.x, height, at.z), ground.normal(at.x, at.z))
}

fn seconds(s: f64) -> usize {
    (s / SUBSTEP_DT).round() as usize
}

/// How deep a piece is in the ground.
fn sunk(p: &Loose, ground: &impl ContactSurface) -> f64 {
    let deep = in_ground(p, &plane(ground, p.body.position));
    deep.iter().map(|(_, depth)| *depth).fold(0.0, f64::max)
}

#[test]
fn a_part_comes_off_where_it_was_and_as_it_moved() {
    let mut s = Scene::new(Terrain::default(), 0.4, 6.0);
    s.truck.rover.wheels[1].radius *= 0.8;
    s.truck.rover.set_steer(0.5, 0.1, &s.truck.steer);
    for _ in 0..seconds(1.2) {
        s.step(1.0);
    }
    for id in [FRONT_LEFT, FRONT_AXLE, CAB] {
        let piece = piece_of(&s.craft, id);
        let place = |s: &Scene<Terrain>| {
            let gear = s.gear();
            let moved = Stance::new(&s.craft, &gear).part(s.craft.vehicle_part(id).unwrap());
            let b = &s.truck.rover.body;
            let at = moved.point(com_of(&piece)) - com_of(&s.craft);
            (b.position + b.orientation * at, b.orientation * moved.turn)
        };
        let before = place(&s);
        s.step(1.0);
        let now = place(&s);
        s.take_off(id);
        let body = s.debris.pieces.pop().unwrap().body;
        assert!(body.position.distance(now.0) < 1.0e-3, "{id}");
        assert!(body.orientation.angle_between(now.1) < 1.0e-3, "{id}");
        let speed = (now.0 - before.0) / SUBSTEP_DT;
        assert!(speed.length() > 3.0, "{speed}");
        let off = body.velocity.distance(speed);
        assert!(off < 0.05, "{id}: {} against {speed}", body.velocity);
        let turned = (now.1 * before.1.inverse()).to_scaled_axis() / SUBSTEP_DT;
        let off = body.angular_velocity().distance(turned);
        assert!(
            off < 0.1,
            "{id}: {} against {turned}",
            body.angular_velocity()
        );
    }
}

#[test]
fn no_part_is_thrown_by_what_it_was_built_into() {
    let craft = shipped_truck();
    let gear = RunningGear::default();
    let stance = Stance::new(&craft, &gear);
    let com = com_of(&craft);
    let mp = craft.mass_properties().unwrap();
    let truck = ActiveBody::new(com, DVec3::ZERO, mp.mass, mp.inertia);
    let around = Around {
        ground: &level(-1000.0),
        obstacles: &[],
        rover: None,
        gravity: DVec3::ZERO,
    };
    let every = craft
        .vehicle_parts
        .iter()
        .map(|p| Loose::off(&stance, alone(&craft, p.id), p.id, &truck, com, SUBSTEP_DT).unwrap());
    let mut debris = Debris::default();
    debris.let_go(every.collect(), &around);
    assert!(debris.given.len() > 40, "{} overlap", debris.given.len());
    for _ in 0..seconds(1.0) {
        debris.step(&around, SUBSTEP_DT);
    }
    for p in &debris.pieces {
        let (v, id) = (p.body.velocity.length(), p.craft.vehicle_parts[0].id);
        assert!(v < 0.05, "part {id} at {v} m/s");
    }
}

/// What does not count of a pair is never more than it was last in, however deep that could have been by
/// their boxes.
#[test]
fn what_does_not_count_is_the_least_there_has_been() {
    let key = ((None, 0), Within::Ground);
    let given = Given::from([(key, 0.3)]);
    let mut allowed = Allowance {
        given: Some(&given),
        kept: Vec::new(),
    };
    let at = |depth| ContactPoint {
        point: DVec3::ZERO,
        normal: DVec3::Y,
        depth,
    };
    let mut contacts = vec![at(0.1), at(0.05)];
    allowed.count(key, &mut contacts);
    assert!(contacts.is_empty());
    assert_eq!(allowed.kept, [(key, 0.1)]);
}

/// A piece let go with some of itself in the ground and in a wall is pushed out of neither.
#[test]
fn a_piece_is_not_thrown_by_what_it_starts_in() {
    let bumper = alone(&shipped_truck(), BUMPER);
    let up = standing(&bumper);
    let ahead = &bumper.vehicle_parts[0].boxes[0];
    let ahead = ahead.center.z + ahead.half_extents.z - com_of(&bumper).z;
    let (wall_body, wall_shape) = wall(DVec3::Z, DVec3::new(2.0, 1.0, 0.5));
    let around = Around {
        ground: &level(0.0),
        obstacles: &[Obstacle {
            body: &wall_body,
            shape: &wall_shape,
        }],
        rover: None,
        gravity: GRAVITY,
    };
    // 10 cm into each.
    let at = DVec3::new(0.0, up - 0.1, 0.5 - ahead + 0.1);
    let mut debris = Debris::default();
    let piece = set_down(bumper, at, DQuat::IDENTITY, DVec3::ZERO);
    debris.let_go(vec![piece], &around);
    let mut fastest = 0.0_f64;
    for _ in 0..seconds(1.0) {
        debris.step(&around, SUBSTEP_DT);
        fastest = fastest.max(debris.pieces[0].body.velocity.length());
    }
    let moved = debris.pieces[0].body.position - at;
    assert!(fastest < 0.1, "{fastest} m/s");
    assert!(moved.length() < 0.01, "moved by {moved}");
}

/// A loose wheel is as big as it was on the truck.
#[test]
fn a_blown_wheel_comes_off_on_its_rim() {
    let mut s = Scene::new(flat(), 0.0, 0.0);
    let radius = s.truck.rover.wheels[0].radius;
    s.truck.rover.wheels[0].radius *= 0.8;
    s.take_off(FRONT_LEFT);
    let half = s.debris.pieces[0].shape.extent.half_extents;
    assert!((half.y - 0.8 * radius).abs() < 1.0e-9, "{half}");
}

/// A cube on the ground with the rover 30 cm into it from above is not pushed, nor when the ground is gone.
#[test]
fn a_pinned_piece_is_not_thrown_once_it_is_free() {
    let mut debris = Debris {
        pieces: vec![cube(DVec3::Y * 0.4999, DVec3::ZERO, SUBSTEP_DT)],
        ..Default::default()
    };
    let (body, shape) = wall(DVec3::Y * 1.7, DVec3::new(1.0, 1.0, 1.0));
    for height in [0.0, -1000.0] {
        let around = Around {
            ground: &level(height),
            obstacles: &[],
            rover: Some(Pusher {
                body: &body,
                shape: &shape,
            }),
            gravity: DVec3::ZERO,
        };
        debris.step(&around, SUBSTEP_DT);
        let speed = debris.pieces[0].body.velocity.length();
        assert!(speed < 0.01, "{speed} m/s over ground at {height}");
    }
}

/// A piece with a wedge cell stands on the wedge's own corners.
#[test]
fn a_fragment_with_a_wedge_lies_on_its_slope() {
    let mut craft = VoxelCraft::new(1.0);
    for y in 0..2 {
        craft.voxels.push(Voxel {
            cell: IVec3::Y * y,
            material: Material::ALUMINIUM,
        });
    }
    let block = Loose::new(
        craft.clone(),
        cube(DVec3::ZERO, DVec3::ZERO, 0.004).body,
        0.004,
    );
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let wedge = Loose::new(craft, cube(DVec3::ZERO, DVec3::ZERO, 0.004).body, 0.004);
    let corners = |p: &Loose| {
        let mut found = Vec::new();
        for (_, s) in &p.shape.solids {
            s.on_plane((DVec3::ZERO, DQuat::IDENTITY), DVec3::Y, 10.0, &mut found);
        }
        found.len()
    };
    assert_eq!(corners(&block), 8 + 8);
    assert_eq!(corners(&wedge), 8 + 6);
}

#[test]
fn a_loose_bed_stays_on_the_frame() {
    let mut s = Scene::new(flat(), 0.0, 0.0);
    for _ in 0..seconds(2.0) {
        s.step(0.0);
    }
    s.take_off(BED);
    let above = |s: &Scene<Terrain>| {
        let b = &s.truck.rover.body;
        let frame = b.position - b.orientation * com_of(&s.craft);
        let bed = &s.debris.pieces[0];
        bed.body.position - bed.body.orientation * bed.com() - frame
    };
    let (mut lowest, mut rises) = (0.0_f64, 0.0_f64);
    for _ in 0..seconds(5.0) {
        s.step(0.0);
        lowest = lowest.min(above(&s).y);
        let speeds = [&s.debris.pieces[0].body, &s.truck.rover.body].map(|b| b.velocity.y);
        rises = rises.max(speeds[0] - speeds[1]);
    }
    let at = above(&s);
    // The frame rises on its springs without the bed's mass, and lifts it.
    assert!(rises < 0.3, "off the frame at {rises} m/s");
    assert!(lowest > -0.06, "{lowest} m");
    assert!(at.x.abs() < 0.1 && at.z.abs() < 0.1, "slid by {at}");
}

#[test]
fn what_has_come_apart_meets_again() {
    let craft = shipped_truck();
    let gear = RunningGear::default();
    let stance = Stance::new(&craft, &gear);
    let com = com_of(&craft);
    let mp = craft.mass_properties().unwrap();
    let truck = ActiveBody::new(com, DVec3::ZERO, mp.mass, mp.inertia);
    let around = Around {
        ground: &level(0.0),
        obstacles: &[],
        rover: None,
        gravity: GRAVITY,
    };
    let off = |id| Loose::off(&stance, alone(&craft, id), id, &truck, com, SUBSTEP_DT).unwrap();
    let mut debris = Debris::default();
    debris.let_go(vec![off(CAB), off(SEAT)], &around);
    for _ in 0..seconds(1.0) {
        debris.step(&around, SUBSTEP_DT);
    }
    debris.pieces[1].body.position.y += 3.0;
    let boxes = &craft.vehicle_part(CAB).unwrap().boxes;
    let tops = boxes.iter().map(|b| b.center.y + b.half_extents.y);
    let roof = tops.fold(0.0, f64::max);
    let above_roof = |debris: &Debris| {
        let [cab, seat] = [0, 1].map(|i| &debris.pieces[i]);
        let in_cab = cab.body.orientation.inverse() * (seat.body.position - cab.body.position);
        in_cab.y + cab.com().y - roof
    };
    assert!(above_roof(&debris) > 0.5);
    let mut lowest = f64::INFINITY;
    for _ in 0..seconds(1.5) {
        debris.step(&around, SUBSTEP_DT);
        lowest = lowest.min(above_roof(&debris));
    }
    assert!((0.0..0.5).contains(&lowest), "{lowest} m above the roof");
}

fn flat() -> Terrain {
    Terrain {
        amplitude: 0.0,
        ..Default::default()
    }
}

/// The workshop's ramp, on level ground. It rises along z from 0, and its sides are at x = ±1.8.
fn ramp() -> Terrain {
    let ramp = Ramp {
        center_x: 0.0,
        half_width: 1.8,
        start_z: 0.0,
        run: RAMP_RUN,
        angle: RAMP_ANGLE,
    };
    Terrain {
        ramp: Some(ramp),
        ..flat()
    }
}

/// How high the middle of a part by itself is when it stands on the ground.
fn standing(piece: &VoxelCraft) -> f64 {
    let low = piece.vehicle_parts.iter().flat_map(|p| &p.boxes);
    let low = low.map(|b| b.center.y - b.half_extents.y);
    com_of(piece).y - low.fold(f64::INFINITY, f64::min)
}

/// A part by itself, not from a truck, in motion.
fn set_down(piece: VoxelCraft, at: DVec3, turn: DQuat, speed: DVec3) -> Loose {
    let mp = piece.mass_properties().unwrap();
    let mut body = ActiveBody::new(at, speed, mp.mass, mp.inertia);
    body.orientation = turn;
    Loose::new(piece, body, SUBSTEP_DT)
}

#[test]
fn the_ramps_side_throws_nothing() {
    let craft = shipped_truck();
    let ground = ramp();
    let under = |at| plane(&ground, at);
    let around = Around {
        ground: &under,
        obstacles: &[],
        rover: None,
        gravity: GRAVITY,
    };
    // At the low end and near the lip; the wheel sliding along its axle, and rolling.
    let quarter = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2);
    for z in [0.3, RAMP_RUN - 0.6] {
        for (id, turn) in [
            (BUMPER, DQuat::IDENTITY),
            (BUMPER, quarter),
            (FRONT_LEFT, DQuat::IDENTITY),
            (FRONT_LEFT, quarter),
        ] {
            let piece = alone(&craft, id);
            let up = standing(&piece);
            let at = DVec3::new(-3.2, up, z);
            let mut debris = Debris::default();
            let piece = set_down(piece, at, turn, DVec3::X * 5.0);
            debris.pieces.push(piece);
            let (mut top, mut fastest) = (up, 0.0_f64);
            for _ in 0..seconds(1.0) {
                debris.step(&around, SUBSTEP_DT);
                let b = &debris.pieces[0].body;
                top = top.max(b.position.y);
                fastest = fastest.max(b.velocity.length());
            }
            assert!(top - up < 0.2, "part {id} rose to {top} m at z = {z}");
            assert!(fastest < 5.05, "part {id} went {fastest} m/s");
        }
    }
}

#[test]
fn a_loose_wheel_rolls_down_the_ramp_and_not_across_it() {
    let craft = shipped_truck();
    let ground = ramp();
    let under = |at| plane(&ground, at);
    let around = Around {
        ground: &under,
        obstacles: &[],
        rover: None,
        gravity: GRAVITY,
    };
    let normal = ground.normal(0.0, 1.5);
    let tilt = DQuat::from_rotation_arc(DVec3::Y, normal);
    let went = [0.0, std::f64::consts::FRAC_PI_2].map(|turned| {
        let wheel = alone(&craft, FRONT_LEFT);
        let at = DVec3::new(0.0, ground.height(0.0, 1.5), 1.5) + normal * standing(&wheel);
        let turn = tilt * DQuat::from_rotation_y(turned);
        let mut debris = Debris::default();
        debris.pieces.push(set_down(wheel, at, turn, DVec3::ZERO));
        let mut path = vec![at];
        for _ in 0..8 {
            for _ in 0..seconds(1.0) {
                debris.step(&around, SUBSTEP_DT);
            }
            path.push(debris.pieces[0].body.position);
        }
        path
    });
    let down = went[0][3].z - went[0][0].z;
    assert!(down < -3.0, "rolled {down} m along the ramp in 3 s");
    // It falls on its side first. The ramp is near the steepest its grip holds on, and it creeps.
    let crept = went[1][8].distance(went[1][3]);
    assert!(went[1][8].z > 0.2, "off the ramp, at {}", went[1][8]);
    assert!(crept < 0.12, "crept {crept} m in 5 s");
}

/// The truck coasts at 8 m/s over each of its parts, laid in its way in the middle, under a side and under
/// its left wheels.
#[test]
fn the_truck_drives_over_what_is_loose() {
    let mut alone_there = Scene::new(flat(), 0.0, 8.0);
    for _ in 0..seconds(3.0) {
        alone_there.step(0.0);
    }
    let craft = shipped_truck();
    let mut pushed = 0;
    for id in craft.vehicle_parts.iter().map(|p| p.id) {
        for x in [0.0, 0.5, 0.8] {
            let mut s = Scene::new(flat(), 0.0, 8.0);
            let piece = piece_of(&craft, id);
            let at = DVec3::new(x, standing(&piece), 6.0);
            let piece = set_down(piece, at, DQuat::IDENTITY, DVec3::ZERO);
            s.debris.pieces.push(piece);
            for _ in 0..seconds(3.0) {
                s.step(0.0);
                let piece = &s.debris.pieces[0];
                let (v, deep) = (piece.body.velocity.length(), sunk(piece, &s.ground));
                assert!(v < 16.0, "part {id} at x = {x} went {v} m/s");
                assert!(deep < 0.1, "part {id} at x = {x} was {deep} m deep");
            }
            let end = s.debris.pieces[0].body.position;
            pushed += usize::from(end.distance(at) > 1.0);
            let (a, b) = (&s.truck.rover.body, &alone_there.truck.rover.body);
            assert_eq!((a.position, a.velocity), (b.position, b.velocity));
        }
    }
    assert!(pushed > 60, "{pushed} were pushed");
}
