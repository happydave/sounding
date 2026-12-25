//! Vehicle parts (WI 3630): the modelled parts a craft is built from beside its voxels.
//!
//! The parts form a tree. One part is the root, such as a truck's frame, and every other part is
//! mounted on a named point of another. A part carries every number the sim needs, so a saved craft
//! drives without the catalogue its parts were picked from.
//!
//! What a part does is its [`Job`], read each time a rover is assembled ([`crate::rover::assemble_rover`]).
//! A part that was never fitted and one that was torn off are the same: absent.
//!
//! Positions are in the craft's frame, in metres: +X left, +Y up, +Z forward. They do not depend on
//! the craft's cell size.

use crate::collision::BoxShape;
use crate::voxel::{RimSpec, SuspensionSpec, TireSpec, VoxelCraft};
use glam::{DQuat, DVec3, IVec3};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

pub mod breaking;
pub mod catalogue;
pub mod gear;

/// How far from 1 a part's turn may be in length.
const UNIT_TURN_TOLERANCE: f64 = 1.0e-6;
/// How far from the craft's origin a part and its boxes may be on each axis (m).
const REACH: f64 = 1000.0;
/// The half-sizes a box may have (m). The upper end bounds the ground points sampled on it.
const BOX_HALF_SIZES: std::ops::RangeInclusive<f64> = 1.0e-3..=10.0;

/// One part of a vehicle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehiclePart {
    /// Unique in the craft.
    pub id: u32,
    /// Its name in the catalogue, which finds its models.
    pub name: String,
    /// What it is mounted on; `None` for the root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mounting: Option<Mounting>,
    /// Where its origin is. A wheel's origin is its hub, as the vehicle stands.
    pub place: DVec3,
    /// Its turn from the way it was modelled.
    pub turn: DQuat,
    /// Whether it is drawn as its own mirror image, left for right.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub mirrored: bool,
    /// Mass (kg), spread evenly through [`VehiclePart::boxes`].
    pub mass: f64,
    /// Its solid shape: boxes square to the craft's axes, in the craft's frame.
    pub boxes: Vec<BoxShape>,
    /// What it does.
    pub job: Job,
}

/// How a part is fixed to another.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mounting {
    /// The id of the part it is on.
    pub on: u32,
    /// The name of the mounting point there.
    pub point: String,
    /// The force (N) the joint holds; `None` for a joint that does not fail by itself.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strength: Option<f64>,
}

/// What a part does, with the numbers that takes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Job {
    /// Holds the vehicle together: mass, shape and strength.
    Structure,
    /// Looks: mass and shape only.
    Trim,
    /// Drives the wheels of every driven axle.
    Engine(EngineSpec),
    /// Holds fuel, in the units [`crate::powertrain`] burns.
    Tank { fuel: f64 },
    /// Carries wheels, springs and a shaft.
    Axle { steers: bool },
    /// A rim and tyre, on an axle.
    Wheel(WheelSpec),
    /// The suspension of the wheel on its side of the axle it is on.
    Spring(SuspensionSpec),
    /// Drives the axle it is on.
    Shaft,
}

/// An engine's numbers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngineSpec {
    /// Torque at each driven wheel at full throttle (N·m).
    pub max_torque: f64,
    /// Top wheel speed (rad/s).
    pub top_speed: f64,
    /// Fuel use, as a multiple of the standard rate.
    pub thirst: f64,
}

/// A wheel's numbers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct WheelSpec {
    /// Rim radius (m); the tyre's profile is added to it.
    pub rim_radius: f64,
    pub tire: TireSpec,
    /// The impact speed (m/s) that knocks it off.
    pub shear_speed: f64,
}

impl VehiclePart {
    /// Whether it is a wheel.
    pub fn is_wheel(&self) -> bool {
        matches!(self.job, Job::Wheel(_))
    }

    /// Each box with its share of the part's mass (kg), by volume. Boxes that were never checked and have
    /// no volume to go by share it equally.
    pub fn box_masses(&self) -> impl Iterator<Item = (&BoxShape, f64)> {
        let volume = |b: &BoxShape| 8.0 * b.half_extents.element_product();
        let total: f64 = self.boxes.iter().map(volume).sum();
        let equal = self.mass / self.boxes.len() as f64;
        self.boxes.iter().map(move |b| {
            let share = if total.is_normal() {
                self.mass * volume(b) / total
            } else {
                equal
            };
            (b, share)
        })
    }
}

/// A wheel as the rover assembler takes it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FittedWheel {
    /// The part it came from.
    pub part: u32,
    /// Its spring's suspension, if it has a spring.
    pub suspension: Option<SuspensionSpec>,
    pub rim: RimSpec,
    pub tire: TireSpec,
    /// Its hub as the vehicle stands.
    pub hub: DVec3,
    pub mass: f64,
    pub shear_speed: f64,
}

impl VoxelCraft {
    /// The part with this id.
    pub fn vehicle_part(&self, id: u32) -> Option<&VehiclePart> {
        self.vehicle_parts.iter().find(|p| p.id == id)
    }

    /// The part the others are mounted on, the lowest id first if a craft that was never checked has
    /// several.
    pub fn vehicle_root(&self) -> Option<&VehiclePart> {
        self.vehicle_parts
            .iter()
            .filter(|p| p.mounting.is_none())
            .min_by_key(|p| p.id)
    }

    /// The ids of a part and of everything mounted on it, directly or through other parts, in order.
    pub fn vehicle_subtree(&self, id: u32) -> Vec<u32> {
        let mut found: Vec<u32> = self.vehicle_part(id).map(|p| p.id).into_iter().collect();
        let mut next = 0;
        while next < found.len() {
            for p in &self.vehicle_parts {
                let on_it = p.mounting.as_ref().is_some_and(|m| m.on == found[next]);
                if on_it && !found.contains(&p.id) {
                    found.push(p.id);
                }
            }
            next += 1;
        }
        found.sort_unstable();
        found
    }

    /// Removes a part and everything mounted on it, directly or through other parts.
    pub fn remove_vehicle_part(&mut self, id: u32) {
        let gone = self.vehicle_subtree(id);
        self.vehicle_parts.retain(|p| !gone.contains(&p.id));
    }

    /// Put the parts in id order, removing none.
    pub fn normalize_vehicle_parts(&mut self) {
        self.vehicle_parts.sort_by_key(|p| p.id);
    }

    /// Whether the vehicle parts make sense together, or what is wrong and with which part.
    pub fn check_vehicle_parts(&self) -> Result<(), String> {
        let mut ids = HashSet::new();
        for p in &self.vehicle_parts {
            let fault = |what: &str| Err(format!("vehicle part {} ({}): {what}", p.id, p.name));
            if !ids.insert(p.id) {
                return fault("its id is used twice");
            }
            if let Some(what) = part_fault(p) {
                return fault(what);
            }
            let Some(m) = &p.mounting else {
                if self.vehicle_root().is_some_and(|root| root.id != p.id) {
                    return fault("it is a second root: it is mounted on nothing");
                }
                if needs_axle(&p.job) {
                    return fault("it must be on an axle");
                }
                continue;
            };
            let Some(on) = self.vehicle_part(m.on) else {
                return fault(&format!(
                    "it is mounted on part {}, which is not there",
                    m.on
                ));
            };
            if needs_axle(&p.job) && !matches!(on.job, Job::Axle { .. }) {
                return fault("it must be on an axle");
            }
        }
        // Each part has one mounting, so a part the root does not reach hangs from a loop.
        let reached: HashSet<u32> = self
            .vehicle_root()
            .map(|root| self.vehicle_subtree(root.id))
            .unwrap_or_default()
            .into_iter()
            .collect();
        match self.vehicle_parts.iter().find(|p| !reached.contains(&p.id)) {
            Some(p) => Err(format!(
                "vehicle part {} ({}): its mountings go round in a loop and never reach a root",
                p.id, p.name
            )),
            None => Ok(()),
        }
    }

    /// The wheels that are on axles, in id order. An axle steers its wheels if it is a steering axle,
    /// and drives them if a shaft is on it.
    pub(crate) fn fitted_wheels(&self) -> Vec<FittedWheel> {
        let mut parts: Vec<&VehiclePart> = self.vehicle_parts.iter().collect();
        parts.sort_by_key(|p| p.id);
        let on_axle =
            |p: &VehiclePart, axle: u32| p.mounting.as_ref().is_some_and(|m| m.on == axle);
        parts
            .iter()
            .filter_map(|p| {
                let Job::Wheel(wheel) = p.job else {
                    return None;
                };
                let axle = self.vehicle_part(p.mounting.as_ref()?.on)?;
                let Job::Axle { steers } = axle.job else {
                    return None;
                };
                let left = |q: &VehiclePart| q.place.x >= axle.place.x;
                let suspension = parts.iter().find_map(|q| match q.job {
                    Job::Spring(s) if on_axle(q, axle.id) && left(q) == left(p) => Some(s),
                    _ => None,
                });
                let driven = parts
                    .iter()
                    .any(|q| q.job == Job::Shaft && on_axle(q, axle.id));
                Some(FittedWheel {
                    part: p.id,
                    suspension,
                    rim: RimSpec {
                        radius: wheel.rim_radius,
                        drive: driven,
                        steer: steers,
                    },
                    tire: wheel.tire,
                    hub: p.place,
                    mass: p.mass,
                    shear_speed: wheel.shear_speed,
                })
            })
            .collect()
    }
}

/// Whether a part with this job works only on an axle.
fn needs_axle(job: &Job) -> bool {
    matches!(job, Job::Wheel(_) | Job::Spring(_) | Job::Shaft)
}

/// What is wrong with a part's own numbers, if anything.
fn part_fault(p: &VehiclePart) -> Option<&'static str> {
    let above_zero = |v: f64| v.is_finite() && v > 0.0;
    let not_below_zero = |v: f64| v.is_finite() && v >= 0.0;
    let within_reach = |at: DVec3| at.is_finite() && at.abs().max_element() <= REACH;
    if !within_reach(p.place) {
        return Some("its place must be within 1 km of the craft's origin");
    }
    if !p.turn.is_finite() || (p.turn.length() - 1.0).abs() > UNIT_TURN_TOLERANCE {
        return Some("its turn is not a rotation");
    }
    if !above_zero(p.mass) {
        return Some("its mass must be above zero");
    }
    if p.boxes.is_empty() {
        return Some("it has no boxes");
    }
    for b in &p.boxes {
        if !within_reach(b.center) {
            return Some("a box must be within 1 km of the craft's origin");
        }
        let sizes = b.half_extents.to_array();
        if !sizes.iter().all(|half| BOX_HALF_SIZES.contains(half)) {
            return Some("a box must be from 2 mm to 20 m long on each side");
        }
    }
    let strength = p.mounting.as_ref().and_then(|m| m.strength);
    if strength.is_some_and(|s| !above_zero(s)) {
        return Some("its joint's strength must be above zero");
    }
    match p.job {
        Job::Engine(e) if !above_zero(e.top_speed) => {
            Some("its top wheel speed must be above zero")
        }
        Job::Engine(e) if !not_below_zero(e.max_torque) || !not_below_zero(e.thirst) => {
            Some("its torque and thirst must not be below zero")
        }
        Job::Tank { fuel } if !not_below_zero(fuel) => Some("its fuel must not be below zero"),
        Job::Wheel(w) => {
            let t = w.tire;
            let sizes = [
                w.rim_radius,
                t.profile,
                t.grip_scale,
                t.stiffness,
                w.shear_speed,
            ];
            if !sizes.into_iter().all(above_zero) {
                Some("its rim, profile, grip, tyre rate and shear speed must be above zero")
            } else if !not_below_zero(t.slip_long) || !not_below_zero(t.slip_lat) {
                Some("its slip stiffness must not be below zero")
            } else {
                None
            }
        }
        Job::Spring(s) if !above_zero(s.rest_length) => Some("its length must be above zero"),
        Job::Spring(s) if !not_below_zero(s.travel) => Some("its travel must not be below zero"),
        _ => None,
    }
}

/// The farthest apart two neighbouring ground points on a box's face are, before thinning (m).
const POINT_SPACING: f64 = 0.5;
/// How deep in another solid a point must be to be left out (m).
const BURIED: f64 = 1.0e-3;
/// How far apart two points may be and still be equally far out on a side (m).
const LEVEL: f64 = 1.0e-3;

/// The points where a craft with vehicle parts can touch the ground without its wheels, relative to
/// `com`, at most `limit` of them.
///
/// They are a grid over the faces of the parts' boxes, corners included, and the middles of the
/// voxels' open faces, less those buried in another box or voxel, thinned as [`spread_out`] says.
pub(crate) fn ground_points(craft: &VoxelCraft, com: DVec3, limit: usize) -> Vec<DVec3> {
    let boxes: Vec<&BoxShape> = craft
        .vehicle_parts
        .iter()
        .filter(|p| !p.is_wheel())
        .flat_map(|p| &p.boxes)
        .collect();
    let cells: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    let s = craft.cell_size;
    let in_box = |p: DVec3| {
        boxes
            .iter()
            .any(|b| ((p - b.center).abs() + BURIED).cmplt(b.half_extents).all())
    };
    let in_cell = |p: DVec3| {
        let cell = (p / s).floor();
        cells.contains(&cell.as_ivec3())
            && ((p - (cell + 0.5) * s).abs() + BURIED)
                .cmplt(DVec3::splat(0.5 * s))
                .all()
    };

    let mut points: Vec<DVec3> = Vec::new();
    for b in &boxes {
        points.extend(
            face_grid(b)
                .into_iter()
                .filter(|&p| !in_box(p) && !in_cell(p)),
        );
    }
    for v in &craft.voxels {
        let centre = (v.cell.as_dvec3() + 0.5) * s;
        for step in [IVec3::X, IVec3::Y, IVec3::Z] {
            for face in [step, -step] {
                let p = centre + face.as_dvec3() * (0.5 * s);
                if !cells.contains(&(v.cell + face)) && !in_box(p) {
                    points.push(p);
                }
            }
        }
    }
    spread_out(points, com, limit)
        .into_iter()
        .map(|p| p - com)
        .collect()
}

/// A grid over a box's six faces, corners included, with steps of at most [`POINT_SPACING`]. A box too
/// large to pass the check gets as many steps as the largest that does.
fn face_grid(b: &BoxShape) -> Vec<DVec3> {
    let most = (2.0 * BOX_HALF_SIZES.end() / POINT_SPACING) as usize;
    let steps = |half: f64| ((2.0 * half / POINT_SPACING).ceil() as usize).clamp(1, most);
    let n = b.half_extents.to_array().map(steps);
    let mut points = Vec::new();
    for i in 0..=n[0] {
        for j in 0..=n[1] {
            for k in 0..=n[2] {
                let on_face = [i, j, k].iter().zip(&n).any(|(&a, &n)| a == 0 || a == n);
                if on_face {
                    let along = DVec3::new(
                        i as f64 / n[0] as f64,
                        j as f64 / n[1] as f64,
                        k as f64 / n[2] as f64,
                    );
                    points.push(b.center + (2.0 * along - 1.0) * b.half_extents);
                }
            }
        }
    }
    points
}

/// At most `limit` of `points`, for a craft balanced at `com`.
///
/// Each of the six sides gets its outermost points up to an eighth of `limit`, balanced about `com`
/// where they are equally far out. The rover's contact lets a point carry `HULL_MAX_G / limit` of the
/// weight, so a craft lying on that many has half as much again as holds it up, and unbalanced ones
/// would tip it over. The rest go wherever is farthest from those already taken.
fn spread_out(points: Vec<DVec3>, com: DVec3, limit: usize) -> Vec<DVec3> {
    if points.len() <= limit {
        return points;
    }
    let everywhere: Vec<usize> = (0..points.len()).collect();
    let mut taken: Vec<usize> = Vec::new();
    let mut nearest = vec![f64::INFINITY; points.len()];
    // Takes the farthest point from those taken until `wanted` of `among` are, each time from the points
    // that bring the middle of those it has back towards `com`, along the axes `balanced` is 1 on.
    let mut take = |wanted: usize, among: &[usize], balanced: DVec3| {
        let arm = |i: usize| (points[i] - com) * balanced;
        let (had, mut left): (Vec<usize>, Vec<usize>) =
            among.iter().partition(|i| taken.contains(i));
        let mut lean: DVec3 = had.iter().map(|&i| arm(i)).sum();
        for _ in had.len()..wanted.min(among.len()) {
            let back: Vec<usize> = left
                .iter()
                .copied()
                .filter(|&i| arm(i).dot(lean) <= 0.0)
                .collect();
            let next = farthest(if back.is_empty() { &left } else { &back }, &nearest);
            taken.push(next);
            left.retain(|&i| i != next);
            lean += arm(next);
            for (d, p) in nearest.iter_mut().zip(&points) {
                *d = d.min(p.distance_squared(points[next]));
            }
        }
    };
    let share = limit / 8;
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        for side in [axis, -axis] {
            let out = |i: &usize| points[*i].dot(side);
            let mut outermost = everywhere.clone();
            outermost.sort_by(|a, b| out(b).total_cmp(&out(a)));
            let last = outermost.get(share.max(1) - 1).map_or(0.0, out);
            let farther = outermost.partition_point(|i| out(i) > last + LEVEL);
            let level = outermost.partition_point(|i| out(i) >= last - LEVEL);
            take(farther, &outermost[..farther], DVec3::ZERO);
            take(share, &outermost[..level], DVec3::ONE - axis);
        }
    }
    take(limit, &everywhere, DVec3::ZERO);
    taken.into_iter().map(|i| points[i]).collect()
}

/// Which of the points `among` has the largest of `distances`; the first of them if several do.
fn farthest(among: &[usize], distances: &[f64]) -> usize {
    let mut best = among[0];
    for &i in among {
        if distances[i] > distances[best] {
            best = i;
        }
    }
    best
}

#[cfg(test)]
pub(crate) mod tests;
