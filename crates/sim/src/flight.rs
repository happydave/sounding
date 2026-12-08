//! Unified active-flight step (WI 534).
//!
//! One place that composes **every** active-flight force and torque — gravity,
//! atmospheric/hydro drag, buoyancy, engine thrust (WI 531), attitude control
//! (WI 533), and optional aero lift + transonic wave drag (WI 526) — into a single
//! net wrench applied through the launch-pad gate (WI 532) and `integrate_wrench`.
//! Before this, the dive and launch scenes each hand-assembled these forces; this
//! is the consolidation those reflections kept asking for, and the substrate the
//! game session (`session.rs`) and the `-- play` scene run on.
//!
//! Headless. (The dive/launch scenes keep their own assembly for now to preserve
//! their confirmed visuals; migrating them onto this step is a follow-up.)

use crate::active::ActiveBody;
use crate::aero;
use crate::attitude::AttitudePilot;
use crate::autopilot::Autopilot;
use crate::collision::{craft_bounds, craft_collision_shape, CollisionShape};
use crate::contact::{ground_contact_wrench, ContactParams};
use crate::control::{ControlSystem, ControlTier};
use crate::fluid::{FluidMedium, FluidSample};
use crate::launch::LaunchPad;
use crate::medium::{core_active_wrench, GlideParams};
use crate::propulsion::Propulsion;
use crate::voxel::VoxelCraft;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// A flyable craft: geometry + propulsion + attitude, sharing one resource graph
/// (the propulsion graph) for main-engine and RCS propellant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlightCraft {
    /// Voxel geometry (drag reference, submerged volume, dry mass/inertia).
    pub voxels: VoxelCraft,
    /// Dry mass, kg (cached from `voxels`).
    pub dry_mass: f64,
    /// Dry centre of mass, body frame, m (cached from `voxels`).
    pub dry_com: DVec3,
    /// Engines + propellant tanks (the shared resource graph).
    pub propulsion: Propulsion,
    /// Attitude actuators + SAS (RCS draws from `propulsion.graph`).
    pub attitude: AttitudePilot,
    /// Control devices + the autonomy-tier gate (WI 562). The battery, if any, is a
    /// reservoir in `propulsion.graph`.
    pub control: ControlSystem,
    /// Engaged Tier-1 canned autopilot, if any (WI 565). Requires a powered `Canned`
    /// computer to engage and to act; drives SAS target + throttle each step.
    #[serde(default)]
    pub autopilot: Option<Autopilot>,
}

impl FlightCraft {
    /// The craft's current **effective** control tier — what is operating given power,
    /// resolved from its control devices and the power in its (shared) resource graph
    /// (WI 562). This is the tier the executor gates on.
    pub fn resolve_control(&self) -> ControlTier {
        self.control.resolve(&self.propulsion.graph)
    }

    /// The craft's **available** (installed) control tier — charge-independent (WI 570).
    /// A HUD shows this as the craft's capability; it does not change when the battery
    /// drains (only [`Self::resolve_control`] does).
    pub fn available_control(&self) -> ControlTier {
        self.control.available_tier()
    }

    /// Whether powered assistance is currently offline because of low power (WI 570):
    /// the effective tier has fallen below the available tier due to the battery
    /// reaching its low-power reserve.
    pub fn assist_offline(&self) -> bool {
        self.control.assist_offline(&self.propulsion.graph)
    }

    /// Apply a manual command, **gated by the resolved control tier** (WI 562). An
    /// uncontrolled craft rejects every manual command (returns `false`, no state
    /// change); a controllable craft routes throttle/gimbal to propulsion and
    /// attitude/SAS to the attitude pilot. `current` is the craft orientation,
    /// captured as the SAS hold target. Returns whether the command was applied.
    ///
    /// Note: the *gate* governs whether a command is accepted. Engaging an active SAS
    /// mode additionally requires `Stabilized` (a powered command core, WI 564) — at
    /// Direct it is refused, not silently accepted-then-suppressed; `SetSas(Off)` is
    /// always allowed. Whether SAS produces torque is still enforced in [`flight_step`].
    pub fn apply_command(&mut self, cmd: &crate::command::Command, current: DQuat) -> bool {
        use crate::command::{Command, SasMode};
        let tier = self.resolve_control();
        if !tier.allows_manual() {
            return false;
        }
        match cmd {
            Command::SetThrottle(_) | Command::SetGimbal(_) => self.propulsion.apply_command(cmd),
            // Engaging an active SAS mode needs a powered command core (WI 564).
            Command::SetSas(mode) if *mode != SasMode::Off && !tier.allows_stabilization() => false,
            Command::SetAttitude(_) | Command::SetSas(_) | Command::SetSasRecapture(_) => {
                self.attitude.apply_command(cmd, current)
            }
            // Live controller tuning needs a powered Tier-2 computer (WI 566).
            Command::SetSasGains(..) if !tier.allows_tuning() => false,
            Command::SetSasGains(..) => self.attitude.apply_command(cmd, current),
            // Engaging a canned autopilot needs a powered Tier-1 computer (WI 565);
            // disengaging (None) is always allowed.
            Command::SetAutopilot(ap) => {
                if ap.is_some() && !tier.allows_canned() {
                    false
                } else {
                    self.autopilot = *ap;
                    true
                }
            }
            // Select a control-tier cap (WI 571). Always permitted on a controllable
            // craft (the `allows_manual` gate above already rejected uncontrolled): the
            // cap can only lower the operating tier, never exceed capability.
            Command::SetControlTier(sel) => {
                self.control.selected = *sel;
                true
            }
            _ => false,
        }
    }
}

/// A flat-ground collision plane for the active step (WI 592): an upward plane (`normal`,
/// `offset`) the craft collides with, plus the penalty [`ContactParams`]. Copy (no `Vec`),
/// so [`FlightParams`] stays `Copy`; the craft's own collision shape is derived from its
/// voxels each step.
#[derive(Clone, Copy, Debug)]
pub struct GroundContact {
    pub normal: DVec3,
    pub offset: f64,
    pub contact: ContactParams,
}

/// The fixed environment of an active flight. (Not serialized — reconstructed from
/// the body/medium constants; only the craft state, [`FlightCraft`], is persisted.)
#[derive(Clone, Copy, Debug)]
pub struct FlightParams {
    /// Central-body gravitational parameter, m³/s².
    pub mu: f64,
    /// Surface (sea-level) radius, m.
    pub surface_radius: f64,
    /// The unified fluid-medium field (atmosphere + ocean).
    pub medium: FluidMedium,
    /// Drag reference area, m².
    pub drag_area: f64,
    /// Drag coefficient.
    pub drag_coefficient: f64,
    /// Optional aero lift / wave drag (a winged craft); `None` for a ballistic body.
    pub lift: Option<GlideParams>,
    /// Optional ground-collision plane (WI 592); `None` ⇒ no collision (existing behaviour).
    pub ground: Option<GroundContact>,
}

/// Advance one active-flight sub-step: compose all forces/torques into one wrench
/// and apply it through the launch-pad gate (which holds the craft at rest until
/// thrust > weight, then integrates). Returns the medium sample at the craft.
pub fn flight_step(
    body: &mut ActiveBody,
    craft: &mut FlightCraft,
    params: &FlightParams,
    pad: &mut LaunchPad,
    dt: f64,
) -> FluidSample {
    // Resolve the control tier before borrowing the fields mutably: it gates how
    // much of the attitude demand is applied (WI 562).
    let tier = craft.resolve_control();

    // Canned autopilot (WI 565): if engaged and the tier permits, drive the SAS
    // target (and throttle, for an ascent autopilot) the same way a player would —
    // command arbitration (563) then lets manual input override it per axis.
    if tier.allows_canned() {
        if let Some(out) = craft.autopilot.map(|ap| {
            ap.evaluate(
                body.position,
                body.velocity,
                params.surface_radius,
                params.mu,
            )
        }) {
            if let Some(dir) = out.attitude_target {
                craft
                    .attitude
                    .sas
                    .set_mode(crate::command::SasMode::Point(dir), body.orientation);
            }
            if let Some(th) = out.throttle {
                craft
                    .propulsion
                    .apply_command(&crate::command::Command::SetThrottle(th));
            }
        }
    }

    let FlightCraft {
        voxels,
        dry_mass,
        dry_com,
        propulsion,
        attitude,
        control: _,
        autopilot: _,
    } = craft;

    // Wet mass + CoM (propellant folds into mass/CoM in real time, WI 531).
    let wet = propulsion.wet_mass(*dry_mass, *dry_com);
    body.mass = wet.mass;
    let com = wet.center_of_mass;

    // Shared core (WI 737): gravity + drag + distributed righting buoyancy + free-surface damping —
    // the same engine the dive/harbor use (WI 712 B1). Enclosed-compartment air is empty here (D1): no
    // flight scene floats a hollow hull yet, so this is identical to the old central force for every
    // current craft (a solid body in air/on land has zero submerged displacement).
    let core = core_active_wrench(
        voxels,
        com,
        body,
        &params.medium,
        params.surface_radius,
        params.mu,
        params.drag_area,
        params.drag_coefficient,
        &[],
    );
    let sample = core.sample;

    // Thrust (force + moment about the CoM).
    let (thrust, thrust_torque) = propulsion.thrust_step(body.orientation, com, dt);

    // Optional aero lift + transonic wave drag (winged craft), with the
    // restoring/damping pitching moment — the same terms `glide_step` applies.
    let (lift, lift_torque) = match &params.lift {
        Some(g) => {
            let forward = body.orientation * g.forward_local;
            let lift = aero::lift_force(&sample, body.velocity, forward, g.lift_area);
            let wave =
                aero::wave_drag_force(&sample, body.velocity, g.area_ruling_factor, g.lift_area);
            let cop = body.orientation * g.cop_offset_local;
            let restoring = aero::pitching_moment(cop, lift);
            let damping = aero::pitch_damping_moment(
                &sample,
                body.velocity.length(),
                body.angular_velocity(),
                g.lift_area,
                g.damping_length,
                g.pitch_damping,
            );
            (lift + wave, restoring + damping)
        }
        None => (DVec3::ZERO, DVec3::ZERO),
    };

    // Attitude control torque (RCS draws from the shared propellant graph), gated by
    // the resolved tier: an uncontrolled craft actuates nothing; a Direct craft
    // applies manual only (no stabilization); Stabilized applies SAS too (WI 562).
    let att_torque = attitude.control_torque_gated(
        body,
        &mut propulsion.graph,
        dt,
        tier.allows_manual(),
        tier.allows_stabilization(),
    );

    // Drain the control computer's electrical battery over the step (the standing
    // electricity consumer in the shared graph). Analytic catch-up; the only standing
    // graph consumer (thrust/RCS deduct propellant directly), so this touches only
    // the battery reservoir (WI 562).
    let g = &mut propulsion.graph;
    g.integrate(g.time + dt);

    let mut force = core.wrench.force + thrust + lift;
    let mut torque = core.wrench.torque + thrust_torque + lift_torque + att_torque;

    // Ground collision (WI 592): when a scene supplies a ground plane, add the penalty
    // contact wrench (craft shape derived from the voxels, placed at the CoM). `None`
    // leaves the wrench untouched — existing scenes are unaffected.
    if let Some(gc) = params.ground {
        let shape = craft_collision_shape(voxels);
        let bounds = craft_bounds(voxels);
        let ground = CollisionShape::HalfSpace {
            normal: gc.normal,
            offset: gc.offset,
        };
        let (cf, ct) = ground_contact_wrench(body, &shape, bounds, *dry_com, &ground, &gc.contact);
        force += cf;
        torque += ct;
    }

    pad.step(body, force, torque, dt);
    sample
}

#[cfg(test)]
mod tests;
