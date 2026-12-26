//! What an obstacle or a landing takes off a craft with vehicle parts (WI 3633).
//!
//! [`breaking`](sounding_sim::vehicle::breaking) says which joints fail. Here the rover meets the
//! obstacles, and what comes off goes from it to the loose pieces.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::debris::Loose;
use sounding_sim::rover::{ContactSite, ImpactOutcome, SUBSTEP_DT};
use sounding_sim::vehicle::breaking::{judge, part_at, Hit, Piece, CRUSH};
use sounding_sim::vehicle::catalogue::VehicleCatalogue;
use sounding_sim::vehicle::gear::{Stance, WheelState};
use sounding_sim::voxel::VoxelCraft;

use super::impact::{ImpactWatch, LastImpact};
use super::obstacles::obstacle_push;
use super::step::{deepest_contact, IMPACT_MIN_CLOSING};
use super::world::{Driven, RoverState};

/// The most things that came off that the read-out names one by one.
const NAMED: usize = 3;

/// What a hit or a landing did, for the log and the read-out.
struct Report<'a> {
    craft: &'a VoxelCraft,
    catalogue: &'a VehicleCatalogue,
    /// The part struck; nothing for a landing.
    struck: Option<u32>,
    /// The speed (m/s) into the obstacle or the ground.
    closing: f64,
    pieces: &'a [Piece],
    outcome: &'a ImpactOutcome,
}

impl Report<'_> {
    fn name(&self, id: u32) -> String {
        let name = self.craft.vehicle_part(id).map_or("", |p| p.name.as_str());
        let entry = self.catalogue.entry(name);
        entry.map_or_else(|| name.to_owned(), |e| e.display_name.clone())
    }

    fn struck(&self) -> String {
        self.struck
            .map_or_else(|| "landing".to_owned(), |id| self.name(id))
    }

    /// What came off, by name if that is few, and the wheels that were damaged and stay. Nothing if it did
    /// nothing.
    fn damage(&self) -> Option<String> {
        let mut said = Vec::new();
        if self.pieces.len() > NAMED {
            let parts: usize = self.pieces.iter().map(|p| p.parts.len()).sum();
            said.push(format!("lost {parts} parts"));
        } else if !self.pieces.is_empty() {
            let names: Vec<String> = self.pieces.iter().map(|p| self.name(p.top)).collect();
            said.push(format!("lost {}", names.join(", ")));
        }
        let lost_stations = self.outcome.sheared.len();
        for (n, one, many) in [
            (lost_stations, "sheared a wheel", "wheels sheared"),
            (self.outcome.blown_tires.len(), "blew a tire", "tires blown"),
            (self.outcome.bent_rims.len(), "bent a rim", "rims bent"),
            (
                self.outcome.blown_dampers.len(),
                "blew a damper",
                "dampers blown",
            ),
        ] {
            match n {
                0 => {}
                1 => said.push(one.to_owned()),
                _ => said.push(format!("{n} {many}")),
            }
        }
        (!said.is_empty()).then(|| said.join(", "))
    }

    fn result(&self) -> String {
        self.damage().unwrap_or_else(|| "intact".to_owned())
    }

    fn last(&self) -> LastImpact {
        let (closing, struck, result) = (self.closing, self.struck(), self.result());
        let line = format!("impact: {closing:.1} m/s ({struck}) · {result}");
        LastImpact::new(line, self.damage().is_some())
    }

    fn log(&self) -> String {
        let mut log = format!(
            "===== VEHICLE IMPACT (WI 3633) =====\n\
             struck:        {}\n\
             closing speed: {:.2} m/s\n\
             result:        {}\n",
            self.struck(),
            self.closing,
            self.result(),
        );
        for p in self.pieces {
            // A landing slows nothing.
            let left = self.struck.map(|_| format!(", {:.2} m/s left", p.left));
            log += &format!(
                "came off:      {} and {} on it: {:.1} kN on a joint of {:.1} kN{}\n",
                self.name(p.top),
                p.parts.len() - 1,
                p.load / 1.0e3,
                p.strength / 1.0e3,
                left.unwrap_or_default(),
            );
        }
        log + "===================================="
    }
}

impl RoverState {
    /// Pushes a craft with vehicle parts out of the obstacles for a substep, and judges each hit as it
    /// starts.
    pub(super) fn crash(&mut self, catalogue: &VehicleCatalogue) {
        let Some(d) = &self.driven else { return };
        let shape = d.collision_shape();
        for k in 0..self.obstacles.len() {
            let Some(d) = &self.driven else { return };
            let (obs, body) = (&self.obstacles[k], &d.asm.rover.body);
            let near = obs.bounds.is_none_or(|b| {
                let reach = self.view_radius + b.sphere_radius;
                self.render_anchor().distance(obs.body.position) < reach
            });
            let contact = near.then(|| deepest_contact(d, &shape, obs)).flatten();
            let Some(contact) = contact else {
                self.in_hit[k] = false;
                continue;
            };
            let ((force, torque), _) = obstacle_push(body, &shape, d.com, obs, &d.obstacle_contact);
            let into = -contact.normal;
            let closing = body.velocity.dot(into);
            if closing <= IMPACT_MIN_CLOSING {
                self.in_hit[k] = false;
            } else if !self.in_hit[k] {
                self.in_hit[k] = true;
                if self.hit(contact.point, into, closing, catalogue) {
                    // The speeds are those the hit leaves. What is left meets the obstacles in the next
                    // substep, each in a new hit.
                    self.in_hit.fill(false);
                    return;
                }
            }
            if let Some(d) = &mut self.driven {
                d.asm.rover.apply_external(force, torque);
            }
        }
    }

    /// A hit at `closing` m/s on what is at `point`, going `into` an obstacle. Says whether anything came
    /// off.
    fn hit(
        &mut self,
        point: DVec3,
        into: DVec3,
        closing: f64,
        catalogue: &VehicleCatalogue,
    ) -> bool {
        let Some(d) = &mut self.driven else {
            return false;
        };
        let rover = &mut d.asm.rover;
        let site = rover.classify_contact_site(point, d.com);
        let wheel = match site {
            ContactSite::Tire(i) | ContactSite::Rim(i) => Some(i),
            ContactSite::Chassis => None,
        };
        let of_craft = d.com + rover.body.orientation.inverse() * (point - rover.body.position);
        let struck = match wheel {
            Some(i) => d.asm.wheel_parts[i],
            None => part_at(&d.craft, of_craft),
        };
        // A station's wheel has no joint, and goes by its own shear speed.
        let hit = match struck {
            Some(id) => judge(&d.craft, id, closing),
            None => nothing(&d.craft),
        };
        let mut outcome = ImpactOutcome::default();
        if hit.pieces.is_empty() && wheel.is_some() {
            outcome = rover.impact_at_site(closing, into, site);
            d.drop_wheels(&outcome.sheared);
            d.reshape();
        }
        let report = Report {
            craft: &self.lattice,
            catalogue,
            struck,
            closing,
            pieces: &hit.pieces,
            outcome: &outcome,
        };
        info!("{}", report.log());
        let last = report.last();
        self.show(last);
        self.come_off(&hit, into, closing);
        !hit.pieces.is_empty()
    }

    /// Lets go the wheels that are vehicle parts and sheared off in a landing at `speed` m/s, and says what
    /// the landing did.
    pub(super) fn lose_landed(
        &mut self,
        speed: f64,
        outcome: &ImpactOutcome,
        catalogue: &VehicleCatalogue,
    ) {
        let Some(d) = &mut self.driven else { return };
        d.reshape();
        let mut hit = nothing(&d.craft);
        let mut outcome = outcome.clone();
        outcome.sheared.retain(|&i| {
            let Some(id) = d.asm.wheel_parts[i] else {
                return true;
            };
            // What stops the wheel from a speed over the crush distance.
            let mass = d.craft.vehicle_part(id).map_or(0.0, |p| p.mass);
            let stops = |speed: f64| mass * speed * speed / (2.0 * CRUSH);
            hit.kept.retain(|&kept| kept != id);
            hit.pieces.push(Piece {
                top: id,
                parts: vec![id],
                load: stops(speed),
                strength: stops(d.asm.rover.wheels[i].shear_speed),
                left: speed,
            });
            false
        });
        let report = Report {
            craft: &self.lattice,
            catalogue,
            struck: None,
            closing: speed,
            pieces: &hit.pieces,
            outcome: &outcome,
        };
        info!("{}", report.log());
        let last = report.last();
        self.show(last);
        self.come_off(&hit, DVec3::ZERO, speed);
    }

    /// Shows what a hit or a landing did, and starts watching what the truck does. After a crash what is left
    /// hits the obstacle again at once, or lands: if that does nothing, the read-out goes on saying what the
    /// crash did.
    fn show(&mut self, last: LastImpact) {
        let shown = self.last_impact.as_ref().filter(|_| self.watch.is_some());
        if last.damage || shown.is_none_or(|shown| !shown.damage) {
            self.watch = Some(ImpactWatch::start());
            self.last_impact = Some(last);
        }
    }

    /// Lets go what a hit at `closing` m/s takes off, each piece with the speed the hit leaves it `into` the
    /// obstacle, and goes on with the rest. A rest with no wheel to drive on is one more piece, whether or
    /// not anything else came off.
    pub(super) fn come_off(&mut self, hit: &Hit, into: DVec3, closing: f64) {
        let mut gear = self.gear();
        let stranded = |d: &mut Driven| d.asm.rover.wheels.iter().all(|w| w.inert);
        let changed = |d: &mut Driven| !hit.pieces.is_empty() || stranded(d);
        let Some(was) = self.driven.take_if(changed) else {
            return;
        };
        let goes = |id| hit.pieces.iter().any(|p| p.parts.contains(&id));
        // A wheel is lost from the rover, and whole on its piece.
        for w in gear.wheels.iter_mut().filter(|w| goes(w.part)) {
            w.lost = false;
        }
        let stance = Stance::new(&self.lattice, &gear);
        let (rest, crafts) = hit.split(&was.craft);
        let taken = |left: f64| into * (closing - left);
        let body = &was.asm.rover.body;
        let loose = |craft, top, left| {
            let mut piece = Loose::off(&stance, craft, top, body, was.com, SUBSTEP_DT)?;
            piece.body.velocity -= taken(left);
            Some(piece)
        };
        let off = hit.pieces.iter().zip(crafts);
        let mut new: Vec<Loose> = off.filter_map(|(p, c)| loose(c, p.top, p.left)).collect();
        let left = hit.left.unwrap_or(closing);
        self.driven = was.going_on(&rest);
        match &mut self.driven {
            Some(d) => {
                d.asm.rover.body.velocity -= taken(left);
                // The rest of the frame is driven by what is left.
                d.power(self.throttle, self.brake, SUBSTEP_DT);
            }
            None => {
                new.extend(rest.vehicle_root().and_then(|root| {
                    let top = root.id;
                    loose(rest.clone(), top, left)
                }));
            }
        }
        let lost = gear.wheels.iter().filter(|w| goes(w.part));
        self.lost.extend(lost.map(|w| WheelState {
            lost: true,
            hub_speed: DVec3::ZERO,
            spin: 0.0,
            ..*w
        }));
        self.with_debris(|debris, around| debris.let_go(new, around));
    }
}

/// A hit that takes nothing off.
fn nothing(craft: &VoxelCraft) -> Hit {
    Hit {
        struck: 0,
        pieces: Vec::new(),
        kept: craft.vehicle_parts.iter().map(|p| p.id).collect(),
        left: None,
    }
}

#[cfg(test)]
mod tests;
