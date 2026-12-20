//! The Test step, and the rover telemetry it publishes.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::breakage::{fracture_on_impact, step_debris, StaticCollider};
use sounding_sim::collision::CollisionShape;
use sounding_sim::collision_detect::contacts;
use sounding_sim::contact_surface::ContactSurface;
use sounding_sim::rover::{ContactSite, SUBSTEP_DT as ROVER_SUBSTEP_DT};
use sounding_sim::sim::SimClock;
use sounding_sim::telemetry::RoverTelemetry;
use sounding_sim::voxel::VoxelCraft;

use crate::bus::GroundedRover;

use super::ground::{MoonRender, ROVER_GRAVITY};
use super::impact::{ImpactReport, ImpactWatch};
use super::obstacles::{chassis_parts, obstacle_push, rover_collision_shape};
use super::world::WorkshopWorld;

/// Max rover physics substeps per frame (the rover sub-steps far finer than the rocket path).
const ROVER_MAX_SUBSTEPS: u32 = 64;

/// Minimum closing speed (m/s) for an obstacle contact to count as an "impact" for the diagnostic
/// (WI 618) — filters out resting/leaning/sliding contact so only real knocks are reported.
const IMPACT_MIN_CLOSING: f64 = 1.0;

/// Chassis fracture (WI 629/672) requires a closing speed above this multiple of the build's toughest
/// wheel shear rating, so the chassis only fractures on a hit clearly harder than any wheel's shear —
/// wheels stay the fuse at any build scale/material. Scale-relative (tied to `Wheel::shear_speed`),
/// not an absolute constant. Tunable by feel.
const ROVER_FRACTURE_SHEAR_FACTOR: f64 = 1.5;

/// Fraction of the rover's impact velocity the debris keeps at the moment of fracture (WI 674): the
/// break absorbs energy, so the pieces don't rocket off at the full ram speed. Tunable by feel.
pub(super) const FRACTURE_MOMENTUM_KEEP: f64 = 0.4;

/// Minimum landing (downward) speed (m/s) for a touchdown to count as a fall worth reporting / damaging
/// (WI 630) — normal driving over bumps stays below this, so only real drops register. The actual wheel
/// shear is still gated per-wheel by the rated shear speed.
const FALL_MIN_SPEED: f64 = 3.0;

/// Publishes the Test rover's live state onto the bus bridge each frame (WI 640), so
/// `GET /telemetry` and the dev-MCP bridge can introspect a workshop rover. Carries `None`
/// when Test is flying a rocket (no assembled rover); cleared on leaving Test.
pub(super) fn publish_rover(world: Res<WorkshopWorld>, mut grounded: ResMut<GroundedRover>) {
    // Keep reporting through a wreck (WI 671): debris telemetry while fractured, live rover otherwise.
    grounded.0 = world.rover.as_ref().map(|rs| {
        if rs.fractured {
            RoverTelemetry::from_debris(&rs.fragments)
        } else {
            RoverTelemetry::from_rover(&rs.rover)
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
    if world.rover.is_some() {
        let rs = world.rover.as_mut().expect("rover present");
        // Chassis fractured (WI 629): the rover is gone — step the tumbling debris in the rover's
        // local frame (constant gravity + flat pad ground + pairwise contact) and stop driving.
        if rs.fractured {
            rs.accumulator += frame_dt;
            let ground = CollisionShape::HalfSpace {
                normal: DVec3::Y,
                offset: rs.debris_ground_y,
            };
            let gravity = DVec3::new(0.0, -ROVER_GRAVITY, 0.0);
            // The pad obstacles are static colliders the debris stops against (WI 674) — no more
            // ghosting through the wall.
            let colliders: Vec<StaticCollider> = rs
                .obstacles
                .iter()
                .map(|o| StaticCollider {
                    body: &o.body,
                    shape: &o.shape,
                    bounds: o.bounds,
                })
                .collect();
            let mut n = 0;
            while rs.accumulator >= ROVER_SUBSTEP_DT && n < ROVER_MAX_SUBSTEPS {
                step_debris(
                    &mut rs.fragments,
                    &ground,
                    &colliders,
                    gravity,
                    ROVER_SUBSTEP_DT,
                );
                rs.accumulator -= ROVER_SUBSTEP_DT;
                n += 1;
            }
            return;
        }
        // Route throttle through the powertrain (consumes fuel/charge over the frame); the realized
        // torque drives the drive-group wheels, brake applies to all.
        let torque = rs.powertrain.drive_torque(rs.throttle, frame_dt);
        let brake = rs.brake;
        for (i, w) in rs.rover.wheels.iter_mut().enumerate() {
            w.drive_torque = if rs.drive.contains(&i) { torque } else { 0.0 };
            w.brake = brake;
        }
        rs.accumulator += frame_dt;
        let terrain = rs.ground;
        // Rover↔obstacle contact (WI 610): the rover collision shape vs. each static obstacle,
        // injected as an external wrench per sub-step (the seam — `rover.step` integrates it). The
        // shape is the chassis hull ∪ the live wheels' swept proxies (WI 631c), so a tire pushes off
        // an obstacle and the contact can be attributed to tire/rim/chassis (rebuilt below per sub-step
        // so a sheared wheel loses its collider). Chassis boxes are the static base.
        // A shaped chassis carries its convex form hulls too (WI 837); wheels stay boxes.
        let (chassis_boxes, chassis_convexes) = chassis_parts(&rs.lattice);
        let com = rs.com;
        let contact = rs.obstacle_contact();
        // Chassis fracture gate (WI 672): a closing speed above this — clearly harder than the
        // toughest wheel's shear rating — is what fractures the chassis, so wheels shear first and a
        // gentle/leaning contact never fractures.
        let fracture_closing = ROVER_FRACTURE_SHEAR_FACTOR
            * rs.rover
                .wheels
                .iter()
                .map(|w| w.shear_speed)
                .fold(0.0_f64, f64::max);
        let mut n = 0;
        while rs.accumulator >= ROVER_SUBSTEP_DT && n < ROVER_MAX_SUBSTEPS {
            let mut any_contact = false;
            // Chassis fracture (WI 629): a transmitted contact force above the chassis material
            // strength splits it into debris. Decided per sub-step from the hardest obstacle contact;
            // applied after the obstacle loop to keep the borrow of `rs.obstacles` immutable.
            let mut fracture_pending: Option<Vec<(VoxelCraft, ActiveBody)>> = None;
            // Combined rover collision shape this sub-step (WI 631c): chassis hull ∪ live-wheel proxies.
            // Bounds `None` so the wheel proxies (outside the chassis AABB) are never broad-phase culled.
            let rover_shape =
                rover_collision_shape(&chassis_boxes, &chassis_convexes, &rs.rover, com);
            // The shape's world pose (the convention `body_contact_wrench` uses internally), so we can
            // fetch the contact points to attribute the impact site.
            let a_pose = (
                rs.rover.body.position - rs.rover.body.orientation * com,
                rs.rover.body.orientation,
            );
            for obs in &rs.obstacles {
                let ((force, torque), raw_force) =
                    obstacle_push(&rs.rover.body, &rover_shape, com, obs, &contact);
                // Impact damage (WI 618): keyed to the *closing speed* into the obstacle (not the
                // sustained contact force, so leaning never shears). A hit shears the wheels facing it
                // when their effective impact speed exceeds their material-rated speed; sheared wheels
                // drop from the drive/steer groups and their tyres hide.
                let mut closing = 0.0;
                let mut into = DVec3::ZERO;
                if force.length_squared() > 1e-9 {
                    let nrm = force.normalize();
                    closing = (-rs.rover.body.velocity.dot(nrm)).max(0.0);
                    into = -nrm; // toward the obstacle
                }
                // Attribute the impact site (WI 631c): the deepest contact between the combined rover
                // shape and this obstacle decides tire / rim / chassis.
                let site = contacts(
                    &rover_shape,
                    a_pose,
                    None,
                    &obs.shape,
                    (obs.body.position, obs.body.orientation),
                    obs.bounds,
                    0.0,
                )
                .iter()
                .max_by(|x, y| x.depth.total_cmp(&y.depth))
                .map(|cp| rs.rover.classify_contact_site(cp.point, com))
                .unwrap_or(ContactSite::Chassis);
                let impacted = match site {
                    ContactSite::Tire(_) => "tire",
                    ContactSite::Rim(_) => "rim",
                    ContactSite::Chassis => "chassis",
                };
                let outcome = rs.rover.impact_at_site(closing, into, site);
                for &idx in &outcome.sheared {
                    rs.drive.retain(|&x| x != idx);
                    rs.steer.retain(|&x| x != idx);
                }
                // Chassis fracture (WI 629, gated WI 672): only a hit clearly harder than the wheels'
                // shear rating runs the chassis through the material-strength proxy — keyed on closing
                // speed (so leaning/slow contact never fractures) with the *raw* contact load. Recorded
                // here, applied after the obstacle loop (keeps `&rs.obstacles` borrowed immutably).
                if closing > fracture_closing && fracture_pending.is_none() {
                    fracture_pending = fracture_on_impact(&rs.lattice, &rs.rover.body, raw_force);
                }
                // Diagnostic: build a report for a notable impact; log shears immediately (so a
                // sustained square-on hit still reports), and remember a non-shearing episode's peak
                // to emit a "survived" report when it ends.
                if closing > IMPACT_MIN_CLOSING {
                    any_contact = true;
                    let report = ImpactReport {
                        speed: rs.rover.body.velocity.length(),
                        closing,
                        impacted,
                        peak_wheel: outcome.peak_wheel,
                        demand: outcome.peak_demand,
                        capacity: outcome.peak_capacity,
                        sheared: outcome.sheared.clone(),
                        blown_tires: outcome.blown_tires.clone(),
                        bent_rims: outcome.bent_rims.clone(),
                        blown_dampers: outcome.blown_dampers.clone(),
                        watch: None,
                    };
                    // Any component failure (not just a clean shear) is a notable, loggable event.
                    let damaged = !outcome.sheared.is_empty()
                        || !outcome.blown_tires.is_empty()
                        || !outcome.bent_rims.is_empty()
                        || !outcome.blown_dampers.is_empty();
                    if damaged {
                        info!("{}", report.log_block());
                        rs.watch = Some(ImpactWatch::start());
                        rs.last_impact = Some(report);
                        rs.episode_reported = true;
                    } else if rs.episode.as_ref().is_none_or(|(c, _)| closing > *c) {
                        rs.episode = Some((closing, report));
                    }
                }
                rs.rover.apply_external(force, torque);
            }
            // Apply a pending chassis fracture (WI 629): switch to debris on the flat pad ground under
            // the rover, end driving, and stop stepping the (now-gone) rover this frame.
            if let Some(mut frags) = fracture_pending.take() {
                let bp = rs.rover.body.position;
                rs.debris_ground_y = ContactSurface::height(&rs.ground, bp.x, bp.z);
                // Bleed momentum (WI 674): the break absorbs energy, so the pieces keep only a
                // fraction of the impact velocity rather than rocketing off at the full ram speed.
                for (_, b) in &mut frags {
                    b.velocity *= FRACTURE_MOMENTUM_KEEP;
                }
                rs.fragments = frags;
                rs.fractured = true;
                rs.throttle = 0.0;
                rs.brake = 0.0;
                info!("chassis fractured into {} piece(s)", rs.fragments.len());
                break;
            }
            // Episode ended this sub-step: if a notable hit didn't shear anything, emit it now.
            if !any_contact {
                if let Some((_, report)) = rs.episode.take() {
                    if !rs.episode_reported {
                        info!("{}", report.log_block());
                        rs.watch = Some(ImpactWatch::start());
                        rs.last_impact = Some(report);
                    }
                }
                rs.episode_reported = false;
            }
            rs.rover.step(&terrain, ROVER_SUBSTEP_DT);
            // Post-impact watch (WI 618): tally kraken / fall-through signs for a few seconds after an
            // impact, then write the verdict onto the last impact (console + HUD).
            if let Some(w) = rs.watch.as_mut() {
                w.max_speed = w.max_speed.max(rs.rover.body.velocity.length());
                w.max_omega = w.max_omega.max(rs.rover.body.angular_velocity().length());
                w.max_bounce = w.max_bounce.max(rs.rover.body.velocity.y.abs());
                w.min_height = w.min_height.min(rs.rover.height_above_terrain(&terrain));
                w.steps_left = w.steps_left.saturating_sub(1);
                if w.steps_left == 0 {
                    let result = w.finish();
                    info!("{}", ImpactReport::watch_block(&result));
                    if let Some(last) = rs.last_impact.as_mut() {
                        last.watch = Some(result);
                    }
                    rs.watch = None;
                }
            }
            // Fall damage (WI 630): accumulate downward speed while airborne; on touchdown, a hard
            // enough landing shears wheels (graded by their rated shear speed) and reports like an
            // impact. Normal bump-hopping stays below FALL_MIN_SPEED and is ignored.
            let vy = rs.rover.body.velocity.y;
            if rs.rover.airborne(&terrain) {
                rs.airborne = true;
                if vy < 0.0 {
                    rs.fall_peak = rs.fall_peak.max(-vy);
                }
            } else if rs.airborne {
                rs.airborne = false;
                let landing = rs.fall_peak;
                rs.fall_peak = 0.0;
                if landing > FALL_MIN_SPEED {
                    let outcome = rs.rover.shear_on_landing(landing);
                    for &idx in &outcome.sheared {
                        rs.drive.retain(|&x| x != idx);
                        rs.steer.retain(|&x| x != idx);
                    }
                    let report = ImpactReport {
                        speed: rs.rover.body.velocity.length(),
                        closing: landing,
                        impacted: "landing",
                        peak_wheel: outcome.peak_wheel,
                        demand: outcome.peak_demand,
                        capacity: outcome.peak_capacity,
                        sheared: outcome.sheared.clone(),
                        blown_tires: outcome.blown_tires.clone(),
                        bent_rims: outcome.bent_rims.clone(),
                        blown_dampers: outcome.blown_dampers.clone(),
                        watch: None,
                    };
                    info!("{}", report.log_block());
                    rs.watch = Some(ImpactWatch::start());
                    rs.last_impact = Some(report);
                }
            }
            rs.accumulator -= ROVER_SUBSTEP_DT;
            n += 1;
            // Accumulate each wheel's spin angle for the rolling-wheel render.
            for (i, w) in rs.rover.wheels.iter().enumerate() {
                rs.spin_angle[i] += w.spin * ROVER_SUBSTEP_DT;
            }
            // Drop a breadcrumb under the rover every so often (motion reference).
            rs.record += 1;
            if rs.record.is_multiple_of(48) {
                let p = rs.rover.body.position;
                rs.track.push(DVec3::new(
                    p.x,
                    ContactSurface::height(&rs.ground, p.x, p.z),
                    p.z,
                ));
                if rs.track.len() > 400 {
                    rs.track.remove(0);
                }
            }
        }
        return;
    }
    world.advance_rocket(frame_dt);
}
