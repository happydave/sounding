//! What a hit takes off a vehicle (WI 3633).
//!
//! A hit is a stop from the closing speed over [`CRUSH`]. The joints from the struck part to the root have
//! to stop what is on the root's side of them, and the one that holds least fails first. Every other joint
//! holds back what is mounted beyond it. Which joints fail is a function of the craft, the part struck and
//! the closing speed alone.

use super::{Job, VehiclePart};
use crate::collision::{craft_body_shape, BoxShape, CollisionShape};
use crate::voxel::VoxelCraft;
use glam::DVec3;
use std::collections::VecDeque;

/// The distance a hit is taken to stop a vehicle over (m). An estimate.
pub const CRUSH: f64 = 0.25;

/// What a hit does to a vehicle.
#[derive(Clone, Debug, PartialEq)]
pub struct Hit {
    /// The part that was struck.
    pub struck: u32,
    /// What comes off; empty if every joint holds.
    pub pieces: Vec<Piece>,
    /// The parts still joined to the root, in id order.
    pub kept: Vec<u32>,
    /// The speed (m/s) the kept parts have left into the obstacle, if a joint between the struck part and
    /// them failed. Otherwise the obstacle still has to stop them.
    pub left: Option<f64>,
}

/// A part whose joint failed, with what stayed on it.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    /// The part whose joint failed.
    pub top: u32,
    /// It and the parts still joined to it, in id order.
    pub parts: Vec<u32>,
    /// The force (N) asked of the joint.
    pub load: f64,
    /// The force (N) it holds.
    pub strength: f64,
    /// The speed (m/s) the piece has left into the obstacle.
    pub left: f64,
}

/// The part other than a wheel that holds a point of the craft's frame, or the nearest to it; of two as
/// near, the one with the lower id. The craft's cells and panels are the root's.
pub fn part_at(craft: &VoxelCraft, point: DVec3) -> Option<u32> {
    let away = |b: &BoxShape| {
        ((point - b.center).abs() - b.half_extents)
            .max(DVec3::ZERO)
            .length()
    };
    let cells = VoxelCraft {
        vehicle_parts: Vec::new(),
        shapes: Vec::new(),
        ..craft.clone()
    };
    let root = craft.vehicle_root()?.id;
    let of_root = match craft_body_shape(&cells) {
        CollisionShape::CuboidCompound(boxes) => boxes,
        _ => Vec::new(),
    };
    craft
        .vehicle_parts
        .iter()
        .filter(|p| !p.is_wheel())
        .flat_map(|p| p.boxes.iter().map(|b| (away(b), p.id)))
        .chain(of_root.iter().map(|b| (away(b), root)))
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
        .map(|(_, id)| id)
}

/// Judges a hit on the part `struck` at `closing` m/s.
pub fn judge(craft: &VoxelCraft, struck: u32, closing: f64) -> Hit {
    let all = craft
        .vehicle_root()
        .map(|root| craft.vehicle_subtree(root.id))
        .unwrap_or_default();
    let mut pieces = Vec::new();
    let (kept, left) = if all.contains(&struck) {
        let parts: f64 = craft.vehicle_parts.iter().map(|p| p.mass).sum();
        let whole = craft.mass_properties().map_or(0.0, |mp| mp.mass);
        let vehicle = Vehicle {
            craft,
            closing,
            root: craft.vehicle_root().map(|root| root.id),
            others: (whole - parts).max(0.0),
        };
        vehicle.strike(&all, struck, &mut pieces)
    } else {
        (all, None)
    };
    Hit {
        struck,
        pieces,
        kept,
        left,
    }
}

/// A vehicle meeting an obstacle.
struct Vehicle<'a> {
    craft: &'a VoxelCraft,
    closing: f64,
    root: Option<u32>,
    /// The mass of what is not a vehicle part, which the root carries.
    others: f64,
}

impl Vehicle<'_> {
    fn part(&self, id: u32) -> &VehiclePart {
        self.craft.vehicle_part(id).expect("a part of the craft")
    }

    fn on(&self, id: u32) -> Option<u32> {
        self.part(id).mounting.as_ref().map(|m| m.on)
    }

    fn strength(&self, id: u32) -> Option<f64> {
        self.part(id).mounting.as_ref().and_then(|m| m.strength)
    }

    fn mass(&self, ids: &[u32]) -> f64 {
        let others = if ids.iter().any(|&id| Some(id) == self.root) {
            self.others
        } else {
            0.0
        };
        ids.iter().map(|&id| self.part(id).mass).sum::<f64>() + others
    }

    /// Splits `ids` into a part with what is on it, and the rest.
    fn split(&self, ids: &[u32], at: u32) -> (Vec<u32>, Vec<u32>) {
        let beyond = self.craft.vehicle_subtree(at);
        ids.iter().partition(|id| beyond.contains(id))
    }

    /// The speed left after slowing at `rate` over [`CRUSH`].
    fn left(&self, rate: f64) -> f64 {
        (self.closing * self.closing - 2.0 * rate * CRUSH)
            .max(0.0)
            .sqrt()
    }

    /// The deceleration at which a joint between the struck part and the root of `ids` fails.
    fn holds(&self, ids: &[u32], id: u32, struck: u32) -> f64 {
        match (self.part(id).job, self.strength(id)) {
            (Job::Wheel(w), _) if id == struck => w.shear_speed * w.shear_speed / (2.0 * CRUSH),
            (_, Some(strength)) => strength / self.mass(&self.split(ids, id).1),
            (_, None) => f64::INFINITY,
        }
    }

    /// The hit on `struck` of a vehicle, or a piece of one, made of `ids`. Adds what comes off to `pieces`,
    /// and gives what stays with the root of `ids` and the speed that has left.
    fn strike(&self, ids: &[u32], struck: u32, pieces: &mut Vec<Piece>) -> (Vec<u32>, Option<f64>) {
        let asked = self.closing * self.closing / (2.0 * CRUSH);
        let mut walk = vec![struck];
        while let Some(on) = self
            .on(walk[walk.len() - 1])
            .filter(|on| ids.contains(on) && !walk.contains(on))
        {
            walk.push(on);
        }
        let weakest = walk[..walk.len() - 1]
            .iter()
            .map(|&id| (self.holds(ids, id, struck), id))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|(holds, _)| *holds < asked);
        let Some((holds, id)) = weakest else {
            return (self.shake(ids, &walk, asked, pieces), None);
        };
        let (off, rest) = self.split(ids, id);
        let stopped = self.mass(&rest);
        // What comes off meets the obstacle as a vehicle of its own.
        let (parts, left) = self.strike(&off, struck, pieces);
        pieces.push(Piece {
            top: id,
            parts,
            load: stopped * asked,
            strength: stopped * holds,
            left: left.unwrap_or(0.0),
        });
        (
            self.shake(&rest, &walk, holds, pieces),
            Some(self.left(holds)),
        )
    }

    /// Judges the joints of `ids` outward from the parts that are `held` and slow at `rate`. Adds what comes
    /// off to `pieces` and gives what stays.
    fn shake(&self, ids: &[u32], held: &[u32], rate: f64, pieces: &mut Vec<Piece>) -> Vec<u32> {
        let mut kept = ids.to_vec();
        let mut waiting: VecDeque<u32> =
            held.iter().copied().filter(|id| ids.contains(id)).collect();
        while let Some(on) = waiting.pop_front() {
            for &id in ids {
                if self.on(id) != Some(on) || held.contains(&id) {
                    continue;
                }
                let (beyond, rest) = self.split(&kept, id);
                let mass = self.mass(&beyond);
                match self.strength(id) {
                    Some(strength) if mass * rate > strength => {
                        // The joint slowed the piece no harder than this, so its own joints feel no more.
                        let felt = strength / mass;
                        let parts = self.shake(&beyond, &[id], felt, pieces);
                        pieces.push(Piece {
                            top: id,
                            parts,
                            load: mass * rate,
                            strength,
                            left: self.left(felt),
                        });
                        kept = rest;
                    }
                    _ => waiting.push_back(id),
                }
            }
        }
        kept
    }
}

impl Hit {
    /// The craft less what came off, and each piece as a craft of its own, whose top part is mounted on
    /// nothing. Both are in the frame of the craft as built. What is not a vehicle part stays with the
    /// root.
    pub fn split(&self, craft: &VoxelCraft) -> (VoxelCraft, Vec<VoxelCraft>) {
        let of = |ids: &[u32]| -> Vec<VehiclePart> {
            let parts = craft.vehicle_parts.iter();
            parts.filter(|p| ids.contains(&p.id)).cloned().collect()
        };
        let rest = VoxelCraft {
            vehicle_parts: of(&self.kept),
            ..craft.clone()
        };
        let pieces = self.pieces.iter().map(|piece| {
            let mut vehicle_parts = of(&piece.parts);
            for p in &mut vehicle_parts {
                if p.id == piece.top {
                    p.mounting = None;
                }
            }
            VoxelCraft {
                vehicle_parts,
                ..VoxelCraft::new(craft.cell_size)
            }
        });
        (rest, pieces.collect())
    }
}

#[cfg(test)]
mod tests;
