//! What has come off, and what the world does to it (WIs 629, 3633): the fragments of a broken voxel
//! craft, and the parts a crash takes off a vehicle.
//!
//! A piece is a rigid body under a constant gravity, pushed out of the ground, the obstacles and the other
//! pieces. The rover it came off pushes it too, and is not pushed back.
//!
//! **A vehicle's parts overlap as they are built.** So nothing is thrown by its own overlap, a pair of
//! solids that overlap when a piece comes off counts only the depth beyond the least that pair has had
//! since ([`Debris::let_go`]). A bed set loose rests as deep in its frame as it stood, and a pair that has
//! come apart meets as any other.

use crate::active::ActiveBody;
use crate::collision::{craft_body_shape, BoxShape, CollisionShape, ConvexShape};
use crate::collision_detect::{ContactPoint, Pose6, Solid};
use crate::contact::{
    body_contact, pair_contact, penalty_contact_force, point_velocity, shape_pose, ContactParams,
};
use crate::rover::Rover;
use crate::vehicle::gear::{Moved, RunningGear, Stance};
use crate::voxel::VoxelCraft;
use glam::{DMat3, DQuat, DVec3};
use std::collections::HashMap;

/// The sides a loose wheel rolls on the ground with, and those it meets anything else with.
const WHEEL_SIDES: [usize; 2] = [24, 12];
/// How far (m) the ground under a piece may rise from one substep to the next beyond its slope. Any more is
/// a sheer step.
const SHEER_STEP: f64 = 0.02;
/// How squarely (the cosine) the rover's push has to be against the world's for a piece to be pinned.
const PINNED: f64 = 0.2;

/// A solid by the craft it was built into: a vehicle part's, by the part's id, or one of the others. It
/// keeps its name when the craft comes apart.
type Name = (Option<u32>, usize);

/// What a solid can be found inside.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Within {
    Ground,
    Obstacle(usize),
    Solid(Name),
}

/// The solids of a body, in the frame it was built in.
#[derive(Clone, Debug)]
pub struct Shape {
    solids: Vec<(Name, Solid)>,
    /// The box, square to the body's axes, that holds them all.
    extent: BoxShape,
    /// The body's centre of mass.
    com: DVec3,
}

impl Shape {
    fn new(solids: Vec<(Name, Solid)>, com: DVec3) -> Self {
        let (low, high) = solids.iter().map(|(_, s)| s.extent()).fold(
            (DVec3::INFINITY, DVec3::NEG_INFINITY),
            |(low, high), b| {
                (
                    low.min(b.center - b.half_extents),
                    high.max(b.center + b.half_extents),
                )
            },
        );
        Self {
            solids,
            extent: BoxShape {
                center: (low + high) / 2.0,
                half_extents: (high - low) / 2.0,
            },
            com,
        }
    }

    /// The whole of `craft`, its wheels round and at the size `stance` has them.
    fn of_craft(craft: &VoxelCraft, com: DVec3, stance: Option<&Stance>) -> Self {
        let mut solids = cells(craft);
        for p in &craft.vehicle_parts {
            let size = stance.and_then(|s| s.hub(p).2).map_or(1.0, |w| w.size);
            for (i, b) in p.boxes.iter().enumerate() {
                let solid = if p.is_wheel() {
                    round(b, size)
                } else {
                    Solid::of_box(*b)
                };
                solids.push(((Some(p.id), i), solid));
            }
        }
        Self::new(solids, com)
    }

    /// The rover made from `craft`, with the boxes its wheels meet obstacles with.
    pub fn of_rover(craft: &VoxelCraft, rover: &Rover, parts: &[Option<u32>], com: DVec3) -> Self {
        let mut solids = cells(craft);
        for p in craft.vehicle_parts.iter().filter(|p| !p.is_wheel()) {
            let boxes = p.boxes.iter().enumerate();
            solids.extend(boxes.map(|(i, b)| ((Some(p.id), i), Solid::of_box(*b))));
        }
        let live = rover.wheels.iter().zip(parts).enumerate();
        let live = live.filter(|(_, (w, _))| !w.inert);
        for ((i, (_, part)), b) in live.zip(rover.wheel_collider_boxes(com)) {
            // A station's wheel is named after the cells.
            let name = part.map_or((None, usize::MAX - i), |id| (Some(id), 0));
            solids.push((name, Solid::of_box(b)));
        }
        Self::new(solids, com)
    }

    pub fn of_obstacle(shape: &CollisionShape) -> Self {
        Self::new(of_shape(shape), DVec3::ZERO)
    }
}

/// The solids of what is not a vehicle part.
fn cells(craft: &VoxelCraft) -> Vec<(Name, Solid)> {
    if craft.voxels.is_empty() && craft.face_panels.is_empty() {
        return Vec::new();
    }
    of_shape(&craft_body_shape(&VoxelCraft {
        vehicle_parts: Vec::new(),
        ..craft.clone()
    }))
}

fn of_shape(shape: &CollisionShape) -> Vec<(Name, Solid)> {
    let (boxes, convexes): (&[BoxShape], &[ConvexShape]) = match shape {
        CollisionShape::CuboidCompound(boxes) => (boxes, &[]),
        CollisionShape::Compound { boxes, convexes } => (boxes, convexes),
        CollisionShape::HalfSpace { .. } => (&[], &[]),
    };
    let boxes = boxes.iter().map(|b| Solid::of_box(*b));
    let convexes = convexes.iter().map(|c| Solid::convex(c.clone()));
    let named = boxes.chain(convexes).enumerate();
    named.map(|(i, s)| ((None, i), s)).collect()
}

/// A wheel about its axle, as wide as its box and of `size` times its radius.
fn round(b: &BoxShape, size: f64) -> Solid {
    let half = b.half_extents;
    Solid::wheel(
        b.center,
        half.x,
        half.y * size,
        WHEEL_SIDES[0],
        WHEEL_SIDES[1],
    )
}

/// A plane: the points with `p·normal = offset`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub normal: DVec3,
    pub offset: f64,
}

impl Plane {
    pub fn through(at: DVec3, normal: DVec3) -> Self {
        Self {
            normal,
            offset: at.dot(normal),
        }
    }

    /// Its height at a place.
    fn height(&self, at: DVec3) -> f64 {
        (self.offset - at.x * self.normal.x - at.z * self.normal.z) / self.normal.y
    }
}

/// Something that does not move, for pieces to come up against.
pub struct Obstacle<'a> {
    pub body: &'a ActiveBody,
    pub shape: &'a Shape,
}

/// The rover the pieces came off.
#[derive(Clone, Copy)]
pub struct Pusher<'a> {
    pub body: &'a ActiveBody,
    pub shape: &'a Shape,
}

/// The world around the pieces.
pub struct Around<'a> {
    /// The ground under a point.
    pub ground: &'a dyn Fn(DVec3) -> Plane,
    pub obstacles: &'a [Obstacle<'a>],
    pub rover: Option<Pusher<'a>>,
    pub gravity: DVec3,
}

/// A piece that has come off.
pub struct Loose {
    /// What it is made of, in the frame it was built in.
    pub craft: VoxelCraft,
    pub body: ActiveBody,
    shape: Shape,
    /// Its contact with the ground and the obstacles, sized to it.
    contact: ContactParams,
    /// The ground under it a substep ago.
    ground: Option<Plane>,
    /// How the craft it came off stood when it did. Its own parts stand so for good.
    pub gear: RunningGear,
    /// How its top part had moved on that craft.
    top: Moved,
}

impl Loose {
    /// A piece of a craft with its body, for substeps of `dt`.
    pub fn new(craft: VoxelCraft, body: ActiveBody, dt: f64) -> Self {
        Self::shaped(craft, body, None, dt)
    }

    /// The `piece` that comes off a vehicle on `body` with its centre of mass at `com`: where its `top` part
    /// stands, turned, moving and spinning as that is. Nothing if the piece has no mass.
    pub fn off(
        stance: &Stance,
        piece: VoxelCraft,
        top: u32,
        body: &ActiveBody,
        com: DVec3,
        dt: f64,
    ) -> Option<Self> {
        let part = stance.craft().vehicle_part(top)?;
        let mp = piece.mass_properties()?;
        let moved = stance.part(part);
        let (speed, turning) = stance.speed(part, mp.center_of_mass);
        let (q, spin) = (body.orientation, body.angular_velocity());
        let arm = q * (moved.point(mp.center_of_mass) - com);
        let mut own = ActiveBody::from_mass_properties(
            body.position + arm,
            body.velocity + spin.cross(arm) + q * speed,
            &mp,
        );
        own.orientation = (q * moved.turn).normalize();
        let own = own.with_angular_velocity(spin + q * turning);
        Some(Self {
            gear: stance.gear().clone(),
            top: moved,
            ..Self::shaped(piece, own, Some(stance), dt)
        })
    }

    fn shaped(craft: VoxelCraft, body: ActiveBody, stance: Option<&Stance>, dt: f64) -> Self {
        let com = craft
            .mass_properties()
            .map_or(DVec3::ZERO, |mp| mp.center_of_mass);
        Self {
            shape: Shape::of_craft(&craft, com, stance),
            contact: debris_contact(body.mass, &craft, dt),
            craft,
            body,
            ground: None,
            gear: RunningGear::default(),
            top: Moved::STILL,
        }
    }

    /// Where the frame of the craft it came off would be, and how turned, had it stayed fixed to this piece.
    /// In that frame the piece's parts are where [`Loose::gear`] has them.
    pub fn craft_frame(&self) -> (DVec3, DQuat) {
        let (at, turn) = self.pose();
        let turn_was = turn * self.top.turn.inverse();
        (at + turn * self.top.from - turn_was * self.top.to, turn_was)
    }

    /// Its centre of mass, in the frame it was built in.
    pub fn com(&self) -> DVec3 {
        self.shape.com
    }

    fn pose(&self) -> Pose6 {
        shape_pose(&self.body, self.shape.com)
    }
}

/// The ground and obstacle contact of a piece of `mass` made of `craft` at substep `dt`.
pub fn debris_contact(mass: f64, craft: &VoxelCraft, dt: f64) -> ContactParams {
    body_contact(mass, craft, dt)
}

/// The contact between two pieces with contacts `a` and `b`.
pub fn debris_pair(a: &ContactParams, b: &ContactParams) -> ContactParams {
    pair_contact(a, b)
}

/// A force and its torque about a body's centre of mass.
type Wrench = (DVec3, DVec3);

fn push(total: &mut Wrench, body: &ActiveBody, at: DVec3, force: DVec3) {
    total.0 += force;
    total.1 += (at - body.position).cross(force);
}

/// Every piece that has come off.
#[derive(Default)]
pub struct Debris {
    pub pieces: Vec<Loose>,
    given: Given,
}

/// Two things that can be in each other.
type Key = (Name, Within);

/// The depth (m) that does not count, for the pairs that have one.
type Given = HashMap<Key, f64>;

/// The key of a pair of solids, the same either way round.
fn pair(a: Name, b: Name) -> Key {
    if a <= b {
        (a, Within::Solid(b))
    } else {
        (b, Within::Solid(a))
    }
}

/// How deep the deepest contact is.
fn deepest(contacts: &[ContactPoint]) -> f64 {
    contacts.iter().map(|c| c.depth).fold(0.0, f64::max)
}

/// What does not count in a substep.
#[derive(Default)]
struct Allowance<'a> {
    given: Option<&'a Given>,
    /// What is still given after it: the least each pair has been in.
    kept: Vec<(Key, f64)>,
}

impl Allowance<'_> {
    fn given(&self, key: Key) -> Option<f64> {
        self.given?.get(&key).copied()
    }

    /// Whether nothing counts of a pair that is no more than `depth` deep, which it then keeps.
    fn covers(&mut self, key: Key, depth: f64) -> bool {
        let covers = self.given(key).is_some_and(|given| depth <= given);
        if covers {
            self.kept.push((key, depth));
        }
        covers
    }

    /// Takes what does not count off the depth of the contacts of a pair, and drops the contacts that leaves
    /// nothing of.
    fn count(&mut self, key: Key, contacts: &mut Vec<ContactPoint>) {
        let Some(given) = self.given(key) else {
            return;
        };
        let least = given.min(deepest(contacts));
        if least > 0.0 {
            self.kept.push((key, least));
            contacts.retain_mut(|c| {
                c.depth -= least;
                c.depth > 0.0
            });
        }
    }
}

/// How body B is placed and turned in body A's frame, to tell which of their boxes are clear of each other.
struct Facing {
    offset: DVec3,
    turn: DMat3,
    /// The sizes of the turn's entries.
    spread: DMat3,
}

impl Facing {
    fn new(a: Pose6, b: Pose6) -> Self {
        let back = a.1.inverse();
        let turn = DMat3::from_quat(back * b.1);
        Self {
            offset: back * (b.0 - a.0),
            spread: DMat3::from_cols(turn.x_axis.abs(), turn.y_axis.abs(), turn.z_axis.abs()),
            turn,
        }
    }

    /// How far one box is into the other through the nearest face of either, which is no less than the least
    /// it would have to move to be clear. Nothing if a face has the other box all on its far side.
    fn depth(&self, a: &BoxShape, b: &BoxShape) -> Option<f64> {
        const SLACK: f64 = 1.0e-9;
        let (a_half, b_half) = (a.half_extents, b.half_extents);
        let apart = self.offset + self.turn * b.center - a.center;
        let gap = apart.abs() - a_half - self.spread * b_half;
        let back =
            (self.turn.transpose() * apart).abs() - b_half - self.spread.transpose() * a_half;
        let gap = gap.max(back).max_element();
        (gap <= SLACK).then_some(-gap)
    }
}

/// Calls `found` with the contacts that count of each pair of solids of two bodies that touch, and how deep
/// the pair is in all.
fn touching(
    (a, a_pose): (&Shape, Pose6),
    (b, b_pose): (&Shape, Pose6),
    key: impl Fn(Name, Name) -> Key,
    allowed: &mut Allowance,
    mut found: impl FnMut(&mut Allowance, Key, &[ContactPoint], f64),
) {
    if a.solids.is_empty() || b.solids.is_empty() {
        return;
    }
    let middle = |s: &Shape, pose: Pose6| pose.0 + pose.1 * s.extent.center;
    let reach = a.extent.half_extents.length() + b.extent.half_extents.length();
    if middle(a, a_pose).distance_squared(middle(b, b_pose)) > reach * reach {
        return;
    }
    let facing = Facing::new(a_pose, b_pose);
    if facing.depth(&a.extent, &b.extent).is_none() {
        return;
    }
    // The solids of B that A as a whole reaches.
    let near = b.solids.iter();
    let near: Vec<_> = near
        .filter(|(_, s)| facing.depth(&a.extent, &s.extent()).is_some())
        .collect();
    let mut contacts = Vec::new();
    for (name_a, solid_a) in &a.solids {
        for (name_b, solid_b) in &near {
            let Some(at_most) = facing.depth(&solid_a.extent(), &solid_b.extent()) else {
                continue;
            };
            let key = key(*name_a, *name_b);
            if allowed.covers(key, at_most) {
                continue;
            }
            contacts.clear();
            solid_a.against(a_pose, solid_b, b_pose, &mut contacts);
            let whole = deepest(&contacts);
            allowed.count(key, &mut contacts);
            if !contacts.is_empty() {
                found(allowed, key, &contacts, whole);
            }
        }
    }
}

impl Debris {
    /// Lets `new` pieces go, at once, off the `rover`, or with nothing left behind. What each of them
    /// overlaps now, of each other, of the rover, of the ground and of the obstacles, does not count until
    /// it has come out of it. The pieces already loose keep what they had.
    pub fn let_go(&mut self, new: Vec<Loose>, around: &Around) {
        let mut given: Vec<(Key, f64)> = Vec::new();
        let mut none = Allowance::default();
        let mut inside = |_: &mut Allowance, key: Key, _: &[ContactPoint], depth: f64| {
            given.push((key, depth));
        };
        for (i, a) in new.iter().enumerate() {
            let a = (&a.shape, a.pose());
            for b in &new[i + 1..] {
                touching(a, (&b.shape, b.pose()), pair, &mut none, &mut inside);
            }
            if let Some(r) = around.rover {
                let of_rover = (r.shape, shape_pose(r.body, r.shape.com));
                touching(a, of_rover, pair, &mut none, &mut inside);
            }
            for (k, o) in around.obstacles.iter().enumerate() {
                let of_obstacle = (o.shape, shape_pose(o.body, o.shape.com));
                let key = |x, _| (x, Within::Obstacle(k));
                touching(a, of_obstacle, key, &mut none, &mut inside);
            }
        }
        for a in &new {
            let ground = (around.ground)(a.body.position);
            given.extend(in_ground(a, &ground));
        }
        self.given.extend(given);
        self.pieces.extend(new);
    }

    /// Advances every piece by a substep of `dt`, the one its contact was sized for.
    pub fn step(&mut self, around: &Around, dt: f64) {
        let n = self.pieces.len();
        let mut acc: Vec<Wrench> = vec![(DVec3::ZERO, DVec3::ZERO); n];
        let poses: Vec<Pose6> = self.pieces.iter().map(Loose::pose).collect();
        let mut grounds = Vec::with_capacity(n);
        for i in 0..n {
            let ground = (around.ground)(self.pieces[i].body.position);
            self.meet_ground(i, ground);
            grounds.push(ground);
        }
        let mut allowed = Allowance {
            given: Some(&self.given),
            kept: Vec::with_capacity(self.given.len()),
        };
        for (i, total) in acc.iter_mut().enumerate() {
            let (p, ground) = (&self.pieces[i], grounds[i]);
            total.0 += around.gravity * p.body.mass;

            // Which way the world pushes it.
            let mut held: Vec<DVec3> = Vec::new();
            let mut on_ground = (DVec3::ZERO, DVec3::ZERO);
            let mut contacts = Vec::new();
            for (name, s) in &p.shape.solids {
                contacts.clear();
                s.on_plane(poses[i], ground.normal, ground.offset, &mut contacts);
                allowed.count((*name, Within::Ground), &mut contacts);
                for c in &contacts {
                    let speed = point_velocity(&p.body, c.point);
                    if let Some(f) = penalty_contact_force(c.normal, c.depth, speed, &p.contact) {
                        push(&mut on_ground, &p.body, c.point, f);
                        held.push(c.normal);
                    }
                }
            }
            total.0 += on_ground.0;
            total.1 += on_ground.1;
            for (k, o) in around.obstacles.iter().enumerate() {
                let mut on_it = (DVec3::ZERO, DVec3::ZERO);
                let of_obstacle = (o.shape, shape_pose(o.body, o.shape.com));
                let key = |x, _| (x, Within::Obstacle(k));
                let this = (&p.shape, poses[i]);
                touching(this, of_obstacle, key, &mut allowed, |_, _, contacts, _| {
                    for c in contacts {
                        let speed = point_velocity(&p.body, c.point);
                        if let Some(f) = penalty_contact_force(c.normal, c.depth, speed, &p.contact)
                        {
                            push(&mut on_it, &p.body, c.point, f);
                            held.push(c.normal);
                        }
                    }
                });
                total.0 += on_it.0;
                total.1 += on_it.1;
            }
            if let Some(r) = around.rover {
                let of_rover = (r.shape, shape_pose(r.body, r.shape.com));
                let this = (&p.shape, poses[i]);
                touching(
                    this,
                    of_rover,
                    pair,
                    &mut allowed,
                    |allowed, key, contacts, whole| {
                        // What the world holds on the other side is not pushed through it.
                        if held.iter().any(|n| n.dot(contacts[0].normal) < -PINNED) {
                            allowed.kept.retain(|(k, _)| *k != key);
                            allowed.kept.push((key, whole));
                            return;
                        }
                        for c in contacts {
                            let speed =
                                point_velocity(&p.body, c.point) - point_velocity(r.body, c.point);
                            if let Some(f) =
                                penalty_contact_force(c.normal, c.depth, speed, &p.contact)
                            {
                                push(total, &p.body, c.point, f);
                            }
                        }
                    },
                );
            }
        }
        for i in 0..n {
            for j in (i + 1)..n {
                let (a, b) = (&self.pieces[i], &self.pieces[j]);
                let params = debris_pair(&a.contact, &b.contact);
                let mut on_a = (DVec3::ZERO, DVec3::ZERO);
                let mut on_b = (DVec3::ZERO, DVec3::ZERO);
                let (of_a, of_b) = ((&a.shape, poses[i]), (&b.shape, poses[j]));
                touching(of_a, of_b, pair, &mut allowed, |_, _, contacts, _| {
                    for c in contacts {
                        let speed =
                            point_velocity(&a.body, c.point) - point_velocity(&b.body, c.point);
                        if let Some(f) = penalty_contact_force(c.normal, c.depth, speed, &params) {
                            push(&mut on_a, &a.body, c.point, f);
                            push(&mut on_b, &b.body, c.point, -f);
                        }
                    }
                });
                acc[i].0 += on_a.0;
                acc[i].1 += on_a.1;
                acc[j].0 += on_b.0;
                acc[j].1 += on_b.1;
            }
        }
        self.given = allowed.kept.into_iter().collect();
        for (p, (force, torque)) in self.pieces.iter_mut().zip(acc) {
            p.body.integrate_wrench(force, torque, dt);
        }
    }

    /// Takes note of the ground under a piece. If it has stepped up, how deep that puts the piece in it does
    /// not count.
    fn meet_ground(&mut self, i: usize, ground: Plane) {
        let p = &mut self.pieces[i];
        let was = p.ground.replace(ground);
        let at = p.body.position;
        if was.is_some_and(|was| ground.height(at) - was.height(at) > SHEER_STEP) {
            let given = in_ground(p, &ground);
            self.given.extend(given);
        }
    }
}

/// How deep each solid of a piece is in the ground, for those that are.
fn in_ground(p: &Loose, ground: &Plane) -> Vec<(Key, f64)> {
    let mut contacts = Vec::new();
    let mut deep = Vec::new();
    for (name, s) in &p.shape.solids {
        contacts.clear();
        s.on_plane(p.pose(), ground.normal, ground.offset, &mut contacts);
        if !contacts.is_empty() {
            deep.push(((*name, Within::Ground), deepest(&contacts)));
        }
    }
    deep
}

#[cfg(test)]
mod tests;
