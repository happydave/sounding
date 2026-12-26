//! The Test step, and the rover telemetry it publishes.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::breakage::fracture_on_impact;
use sounding_sim::collision::CollisionShape;
use sounding_sim::collision_detect::{contacts, ContactPoint};
use sounding_sim::contact_surface::ContactSurface;
use sounding_sim::debris::{self, Around, Debris, Loose, Plane, Pusher};
use sounding_sim::rover::{ContactSite, SUBSTEP_DT as ROVER_SUBSTEP_DT};
use sounding_sim::sim::SimClock;
use sounding_sim::telemetry::RoverTelemetry;
use sounding_sim::vehicle::catalogue::VehicleCatalogue;
use sounding_sim::voxel::VoxelCraft;

use crate::bus::GroundedRover;
use crate::vehicle_render::VehicleParts;

use super::ground::MoonRender;
use super::impact::{ImpactReport, ImpactWatch, LastImpact};
use super::obstacles::{obstacle_push, Obstacle};
use super::world::{Driven, RoverState, WorkshopWorld};

/// Max rover physics substeps per frame (the rover sub-steps far finer than the rocket path).
const ROVER_MAX_SUBSTEPS: u32 = 64;

/// Minimum closing speed (m/s) for an obstacle contact to count as an "impact" for the diagnostic
/// (WI 618) — filters out resting/leaning/sliding contact so only real knocks are reported.
pub(super) const IMPACT_MIN_CLOSING: f64 = 1.0;

/// Chassis fracture (WI 629/672) requires a closing speed above this multiple of the build's toughest
/// wheel shear rating, so the chassis only fractures on a hit clearly harder than any wheel's shear —
/// wheels stay the fuse at any build scale/material. Scale-relative (tied to `Wheel::shear_speed`),
/// not an absolute constant. Tunable by feel.
const ROVER_FRACTURE_SHEAR_FACTOR: f64 = 1.5;

/// Fraction of the rover's impact velocity the debris keeps at the moment of fracture (WI 674): the
/// break absorbs energy, so the pieces don't rocket off at the full ram speed. Tunable by feel.
const FRACTURE_MOMENTUM_KEEP: f64 = 0.4;

/// Minimum landing (downward) speed (m/s) for a touchdown to count as a fall worth reporting / damaging
/// (WI 630) — normal driving over bumps stays below this, so only real drops register. The actual wheel
/// shear is still gated per-wheel by the rated shear speed.
const FALL_MIN_SPEED: f64 = 3.0;

/// Publishes the Test rover's live state onto the bus bridge each frame (WI 640), so
/// `GET /telemetry` and the dev-MCP bridge can introspect a workshop rover. Carries `None`
/// when Test is flying a rocket (no assembled rover); cleared on leaving Test.
pub(super) fn publish_rover(world: Res<WorkshopWorld>, mut grounded: ResMut<GroundedRover>) {
    // Keep reporting through a wreck (WI 671): debris telemetry once there is no rover.
    grounded.0 = world.rover.as_ref().map(|rs| {
        let loose = &rs.debris.pieces;
        let (told, on) = match &rs.driven {
            Some(d) => (
                RoverTelemetry::from_rover(&d.asm.rover),
                d.craft.vehicle_parts.len(),
            ),
            None => (RoverTelemetry::from_debris(loose), 0),
        };
        if rs.lattice.vehicle_parts.is_empty() {
            told
        } else {
            told.with_vehicle_parts(on, loose)
        }
    });
}

/// Clears the rover bridge when leaving Test (WI 640) so Build mode publishes no stale rover.
pub(super) fn clear_rover_telemetry(mut grounded: ResMut<GroundedRover>) {
    grounded.0 = None;
}

pub(super) fn step_workshop(
    time: Res<Time>,
    mut clock: ResMut<SimClock>,
    moon: Option<Res<MoonRender>>,
    parts: Res<VehicleParts>,
    mut world: ResMut<WorkshopWorld>,
) {
    // Hold the rover frozen while the moon terrain streams in (WI 777): it rests on the analytic
    // surface regardless, but freezing avoids it sitting/settling on not-yet-rendered ground.
    if moon.as_ref().is_some_and(|m| m.loading) {
        return;
    }
    // Paused (WI 638): freeze the active physics. Camera, HUD, and inspection stay live. While paused,
    // a step (WI 643) advances a bounded chunk; `frame_step_dt` returns `None` to stay frozen.
    let Some(frame_dt) = crate::pause::frame_step_dt(&mut clock, &time) else {
        return;
    };
    match &mut world.rover {
        Some(rs) => rs.advance(frame_dt, &parts.catalogue),
        None => world.advance_rocket(frame_dt),
    }
}

impl RoverState {
    /// Advances the rover, if there is one, and then what has come off it, by one frame. `catalogue` names
    /// the vehicle parts in the reports.
    pub(super) fn advance(&mut self, frame_dt: f64, catalogue: &VehicleCatalogue) {
        // Route throttle through the powertrain (consumes fuel/charge over the frame); the realized
        // torque drives the drive-group wheels, brake applies to all.
        if let Some(d) = &mut self.driven {
            d.power(self.throttle, self.brake, frame_dt);
        }
        self.accumulator += frame_dt;
        let mut n = 0;
        while self.accumulator >= ROVER_SUBSTEP_DT && n < ROVER_MAX_SUBSTEPS {
            if self.driven.is_some() {
                self.step_rover(catalogue);
                if self.shattered() {
                    return;
                }
            }
            if !self.debris.pieces.is_empty() {
                self.with_debris(|debris, around| debris.step(around, ROVER_SUBSTEP_DT));
            }
            self.accumulator -= ROVER_SUBSTEP_DT;
            n += 1;
        }
    }

    /// Calls `f` with the loose pieces and the world around them.
    pub(super) fn with_debris(&mut self, f: impl FnOnce(&mut Debris, &Around)) {
        // The wreck of a voxel rover lies on one level plane, the pad under it.
        let level = Plane {
            normal: DVec3::Y,
            offset: self.debris_ground_y,
        };
        let (of_voxels, surface) = (self.lattice.vehicle_parts.is_empty(), self.ground);
        let ground = |at: DVec3| {
            if of_voxels {
                return level;
            }
            let height = ContactSurface::height(&surface, at.x, at.z);
            let normal = ContactSurface::normal(&surface, at.x, at.z);
            Plane::through(DVec3::new(at.x, height, at.z), normal)
        };
        // The pad obstacles are static colliders the debris stops against (WI 674).
        let obstacles = self.obstacles.iter().map(|o| debris::Obstacle {
            body: &o.body,
            shape: &o.solid,
        });
        let obstacles: Vec<_> = obstacles.collect();
        let around = Around {
            ground: &ground,
            obstacles: &obstacles,
            rover: self.driven.as_ref().map(|d| Pusher {
                body: &d.asm.rover.body,
                shape: &d.pusher,
            }),
            gravity: DVec3::NEG_Y * self.gravity,
        };
        f(&mut self.debris, &around);
    }

    /// Advances the rover by one substep: what the landing it has made does to it, its obstacles, itself.
    /// What comes off does so before the rover moves, and moves with the loose pieces.
    pub(super) fn step_rover(&mut self, catalogue: &VehicleCatalogue) {
        self.touch_down(catalogue);
        if self.lattice.vehicle_parts.is_empty() {
            self.meet_obstacles();
        } else {
            self.crash(catalogue);
        }
        let Some(d) = &mut self.driven else { return };
        let (rover, ground) = (&mut d.asm.rover, &self.ground);
        rover.step(ground, ROVER_SUBSTEP_DT);
        // Post-impact watch (WI 618): tally kraken / fall-through signs for a few seconds after an
        // impact, then write the verdict onto the last impact (console + HUD).
        if let Some(w) = self.watch.as_mut() {
            w.max_speed = w.max_speed.max(rover.body.velocity.length());
            w.max_omega = w.max_omega.max(rover.body.angular_velocity().length());
            w.max_bounce = w.max_bounce.max(rover.body.velocity.y.abs());
            w.min_height = w.min_height.min(rover.height_above_terrain(ground));
            w.steps_left = w.steps_left.saturating_sub(1);
            if w.steps_left == 0 {
                let result = w.finish();
                info!("{}", ImpactReport::watch_block(&result));
                if let Some(last) = self.last_impact.as_mut() {
                    last.watch = Some(result);
                }
                self.watch = None;
            }
        }
        // Accumulate each wheel's spin angle for the rolling-wheel render.
        for (angle, w) in d.spin_angle.iter_mut().zip(&rover.wheels) {
            *angle += w.spin * ROVER_SUBSTEP_DT;
        }
        // Drop a breadcrumb under the rover every so often (motion reference).
        self.record += 1;
        if self.record.is_multiple_of(48) {
            let p = rover.body.position;
            let height = ContactSurface::height(ground, p.x, p.z);
            self.track.push(DVec3::new(p.x, height, p.z));
            if self.track.len() > 400 {
                self.track.remove(0);
            }
        }
    }

    /// Fall damage (WI 630): accumulates downward speed while airborne; on touchdown, a hard enough landing
    /// shears wheels (graded by their rated shear speed) and reports like an impact. Normal bump-hopping
    /// stays below [`FALL_MIN_SPEED`] and is ignored.
    fn touch_down(&mut self, catalogue: &VehicleCatalogue) {
        let Some(d) = &mut self.driven else { return };
        let rover = &d.asm.rover;
        let vy = rover.body.velocity.y;
        if rover.airborne(&self.ground) {
            d.airborne = true;
            if vy < 0.0 {
                d.fall_peak = d.fall_peak.max(-vy);
            }
        } else if d.airborne {
            d.airborne = false;
            let landing = d.fall_peak;
            d.fall_peak = 0.0;
            if landing > FALL_MIN_SPEED {
                self.land(landing, catalogue);
            }
        }
    }

    /// Damages the wheels in a landing at `speed` m/s downward.
    fn land(&mut self, speed: f64, catalogue: &VehicleCatalogue) {
        let Some(d) = &mut self.driven else { return };
        let outcome = d.asm.rover.shear_on_landing(speed);
        d.drop_wheels(&outcome.sheared);
        if !self.lattice.vehicle_parts.is_empty() {
            self.lose_landed(speed, &outcome, catalogue);
            return;
        }
        let going = d.asm.rover.body.velocity.length();
        let report = ImpactReport::new(going, speed, "landing", &outcome);
        self.report(&report);
    }

    /// Logs a report, shows it, and starts watching what the rover does.
    fn report(&mut self, report: &ImpactReport) {
        info!("{}", report.log_block());
        self.watch = Some(ImpactWatch::start());
        self.last_impact = Some(LastImpact::new(report.hud_line(), report.damaged()));
    }

    /// Pushes a voxel rover out of the obstacles for a substep (WI 610), shears its wheels, and fractures
    /// its chassis.
    fn meet_obstacles(&mut self) {
        let Some(d) = &mut self.driven else { return };
        // A closing speed above this — clearly harder than the toughest wheel's shear rating — is what
        // fractures the chassis (WI 672), so wheels shear first and a gentle/leaning contact never
        // fractures.
        let wheels = d.asm.rover.wheels.iter();
        let toughest = wheels.map(|w| w.shear_speed).fold(0.0_f64, f64::max);
        let fracture_closing = ROVER_FRACTURE_SHEAR_FACTOR * toughest;
        // The chassis hull with the live wheels' proxies (WI 631c), so a tire pushes off an obstacle and
        // the contact can be attributed to tire/rim/chassis.
        let shape = d.collision_shape();
        let mut any_contact = false;
        let mut fracture_pending = None;
        let mut damage = None;
        for obs in &self.obstacles {
            let ((force, torque), raw_force) =
                obstacle_push(&d.asm.rover.body, &shape, d.com, obs, &d.obstacle_contact);
            // Impact damage (WI 618): keyed to the *closing speed* into the obstacle (not the
            // sustained contact force, so leaning never shears). A hit shears the wheels facing it
            // when their effective impact speed exceeds their material-rated speed.
            let mut closing = 0.0;
            let mut into = DVec3::ZERO;
            if force.length_squared() > 1e-9 {
                let nrm = force.normalize();
                closing = (-d.asm.rover.body.velocity.dot(nrm)).max(0.0);
                into = -nrm; // toward the obstacle
            }
            let site = deepest_contact(d, &shape, obs).map_or(ContactSite::Chassis, |c| {
                d.asm.rover.classify_contact_site(c.point, d.com)
            });
            let impacted = match site {
                ContactSite::Tire(_) => "tire",
                ContactSite::Rim(_) => "rim",
                ContactSite::Chassis => "chassis",
            };
            let outcome = d.asm.rover.impact_at_site(closing, into, site);
            d.drop_wheels(&outcome.sheared);
            // Chassis fracture (WI 629, gated WI 672): only a hit clearly harder than the wheels'
            // shear rating runs the chassis through the material-strength proxy — keyed on closing
            // speed (so leaning/slow contact never fractures) with the *raw* contact load.
            if closing > fracture_closing && fracture_pending.is_none() {
                fracture_pending = fracture_on_impact(&self.lattice, &d.asm.rover.body, raw_force);
            }
            // Diagnostic: build a report for a notable impact; log shears immediately (so a
            // sustained square-on hit still reports), and remember a non-shearing episode's peak
            // to emit a "survived" report when it ends.
            if closing > IMPACT_MIN_CLOSING {
                any_contact = true;
                let going = d.asm.rover.body.velocity.length();
                let report = ImpactReport::new(going, closing, impacted, &outcome);
                if report.damaged() {
                    info!("{}", report.log_block());
                    damage = Some(LastImpact::new(report.hud_line(), report.damaged()));
                } else if self.episode.as_ref().is_none_or(|(c, _)| closing > *c) {
                    self.episode = Some((closing, report));
                }
            }
            d.asm.rover.apply_external(force, torque);
        }
        if damage.is_some() {
            self.watch = Some(ImpactWatch::start());
            self.last_impact = damage;
            self.episode_reported = true;
        }
        if let Some(pieces) = fracture_pending {
            self.shatter(pieces);
            return;
        }
        // Episode ended this sub-step: if a notable hit didn't shear anything, emit it now.
        if !any_contact {
            if let Some((_, report)) = self.episode.take() {
                if !self.episode_reported {
                    self.report(&report);
                }
            }
            self.episode_reported = false;
        }
    }

    /// Leaves a voxel rover as the pieces its chassis fractured into (WI 629), on the flat pad under it.
    pub(super) fn shatter(&mut self, pieces: Vec<(VoxelCraft, ActiveBody)>) {
        let Some(d) = self.driven.take() else { return };
        let at = d.asm.rover.body.position;
        self.debris_ground_y = ContactSurface::height(&self.ground, at.x, at.z);
        // Bleed momentum (WI 674): the break absorbs energy, so the pieces keep only a
        // fraction of the impact velocity rather than rocketing off at the full ram speed.
        let piece = |(craft, mut body): (VoxelCraft, ActiveBody)| {
            body.velocity *= FRACTURE_MOMENTUM_KEEP;
            Loose::new(craft, body, ROVER_SUBSTEP_DT)
        };
        self.debris.pieces = pieces.into_iter().map(piece).collect();
        self.throttle = 0.0;
        self.brake = 0.0;
        info!(
            "chassis fractured into {} piece(s)",
            self.debris.pieces.len()
        );
    }
}

/// The deepest contact between the rover and an obstacle.
pub(super) fn deepest_contact(
    d: &Driven,
    shape: &CollisionShape,
    obs: &Obstacle,
) -> Option<ContactPoint> {
    let body = &d.asm.rover.body;
    let pose = (body.position - body.orientation * d.com, body.orientation);
    let of_obstacle = (obs.body.position, obs.body.orientation);
    contacts(shape, pose, None, &obs.shape, of_obstacle, obs.bounds, 0.0)
        .into_iter()
        .max_by(|a, b| a.depth.total_cmp(&b.depth))
}

#[cfg(test)]
pub(super) mod tests;
