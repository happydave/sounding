//! Marine propulsion — a screw / ducted thruster (WI 708).
//!
//! The water-side counterpart to the rocket [`crate::propulsion::Engine`]. A
//! **screw** develops thrust by pushing against the **surrounding fluid**, so —
//! unlike a rocket (mass expelled from a tank, thrust independent of the medium,
//! works in vacuum) — its thrust **scales with the density of the medium it sits
//! in**: full in water, a negligible fraction in air (the air/water density ratio,
//! ~0.1 %), and **exactly zero in vacuum**. This falls out of a single density
//! factor — there is **no branch on medium identity**, the same discipline
//! [`crate::medium::drag_force`] and [`crate::medium::buoyancy_force`] follow.
//!
//! A thruster draws fuel/charge from a [`ResourceGraph`] reservoir while commanded
//! (the screw spins whatever medium it is in — running it clear of the water
//! wastes fuel for ~no thrust), rationed per tank exactly as [`crate::propulsion`]
//! does. Thrust enters the simulation as a **wrench** (force along the mounted axis
//! at the device's position → force + moment about the centre of mass) through
//! [`crate::active::ActiveBody::integrate_wrench`] — the one force path. Low-speed
//! steering emerges from geometry — **differential thrust** between laterally-offset
//! thrusters makes a yaw moment — and the primary underway control is the [`Rudder`]
//! (WI 725): a hydrodynamic surface aft of the CoM whose yaw scales with speed.
//!
//! Headless: the per-sub-step driver that reads throttle and applies the wrench is
//! [`crate::medium::advance_descent`] (the harbor/dive share it); this module is the
//! model + the command applicator.

use crate::fluid::FluidMedium;
use crate::resource::{ReservoirId, ResourceGraph};
use bevy_ecs::prelude::Component;
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// A marine thruster profile — content (a new thruster is new data, not new code).
/// Thrust acts along [`axis`](Self::axis) at [`mount`](Self::mount), both body-frame.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MarineThruster {
    /// Reservoir this thruster draws (within the [`MarinePropulsion`] graph).
    pub tank: ReservoirId,
    /// Thrust at full throttle and the reference density, N.
    pub max_thrust: f64,
    /// The medium density at which `max_thrust` is delivered, kg/m³ (water surface,
    /// ~1025). Thrust scales linearly with the *local* density up to this value.
    pub reference_density: f64,
    /// Resource drawn per second at full throttle (independent of medium — the screw
    /// spins regardless).
    pub max_draw: f64,
    /// Mount position in the craft body frame, metres.
    pub mount: DVec3,
    /// Forward thrust direction in the body frame; normalised on use.
    pub axis: DVec3,
}

impl MarineThruster {
    /// Signed thrust magnitude, N, at a `throttle` (clamped `[-1, 1]`; negative =
    /// reverse) and the local `ambient_density`. Zero at zero density (vacuum) and
    /// negligible in air, by the density factor `min(ρ/ρ_ref, 1)`.
    pub fn thrust(&self, throttle: f64, ambient_density: f64) -> f64 {
        if self.reference_density <= 0.0 {
            return 0.0;
        }
        let factor = (ambient_density / self.reference_density).clamp(0.0, 1.0);
        throttle.clamp(-1.0, 1.0) * self.max_thrust * factor
    }
}

/// Per-thruster command: a throttle in `[-1, 1]` (negative reverses).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ThrusterCommand {
    /// Throttle setting, clamped to `[-1, 1]` on use.
    pub throttle: f64,
}

/// A craft's marine propulsion: fuel/charge tanks (a [`ResourceGraph`]), the
/// thrusters, and their per-thruster command state. An optional ECS component on a
/// floating craft; absent ⇒ no marine thrust (the dive path is unaffected).
#[derive(Component, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MarinePropulsion {
    /// Fuel/charge tanks (`graph.reservoirs[i]` is the i-th tank).
    pub graph: ResourceGraph,
    /// The thrusters.
    pub thrusters: Vec<MarineThruster>,
    /// Per-thruster command state, aligned with `thrusters`.
    pub commands: Vec<ThrusterCommand>,
    /// Last net thrust magnitude (N) from [`Self::thrust_step`] — a HUD/telemetry
    /// readout, not persisted.
    #[serde(skip)]
    pub last_thrust: f64,
}

impl MarinePropulsion {
    /// Advance one active sub-step: draw fuel/charge (throttle-scaled, rationed per
    /// tank when over-demanded, zero on an empty tank) and return the net thrust
    /// **wrench** `(force, torque)` in the **world** frame about the centre of mass
    /// `com` (body frame), given the body pose and the [`FluidMedium`] sampled at
    /// each thruster's own world position (so a screw at the surface and one deep
    /// under the keel are scaled by their own local density). Deducts the drawn
    /// resource; updates [`Self::last_thrust`].
    pub fn thrust_step(
        &mut self,
        medium: &FluidMedium,
        surface_radius: f64,
        body_position: DVec3,
        orientation: DQuat,
        com: DVec3,
        dt: f64,
    ) -> (DVec3, DVec3) {
        if dt <= 0.0 || self.thrusters.is_empty() {
            self.last_thrust = 0.0;
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let n_tanks = self.graph.reservoirs.len();

        // Per-tank demand this step (|throttle|-scaled), then a ration factor so the
        // total draw never exceeds what the tank holds (shared tanks ration
        // proportionally — the resource-graph contention rule, as `Propulsion` does).
        let mut demand = vec![0.0_f64; n_tanks];
        for (t, c) in self.thrusters.iter().zip(&self.commands) {
            if let Some(d) = demand.get_mut(t.tank.0) {
                *d += c.throttle.clamp(-1.0, 1.0).abs() * t.max_draw.max(0.0) * dt;
            }
        }
        let ration: Vec<f64> = (0..n_tanks)
            .map(|i| {
                let avail = self.graph.reservoirs[i].amount;
                if demand[i] > avail && demand[i] > 0.0 {
                    (avail / demand[i]).clamp(0.0, 1.0)
                } else {
                    1.0
                }
            })
            .collect();

        let mut force = DVec3::ZERO;
        let mut torque = DVec3::ZERO;
        for (t, c) in self.thrusters.iter().zip(&self.commands) {
            let Some(&r) = ration.get(t.tank.0) else {
                continue;
            };
            let throttle = c.throttle.clamp(-1.0, 1.0);
            // Draw the rationed resource (the screw spins regardless of medium).
            let draw = throttle.abs() * t.max_draw.max(0.0) * r * dt;
            if draw > 0.0 {
                let res = &mut self.graph.reservoirs[t.tank.0];
                res.amount = (res.amount - draw).max(0.0);
            }
            // Thrust scales with the resource fraction actually delivered (an empty
            // tank, r = 0, makes no thrust) and with the local medium density.
            let arm = orientation * (t.mount - com);
            let world = body_position + arm;
            let altitude = world.length() - surface_radius;
            let density = medium.sample_altitude(altitude).density;
            let mag = t.thrust(throttle * r, density);
            if mag == 0.0 {
                continue;
            }
            let dir = (orientation * t.axis).normalize_or_zero();
            let f = mag * dir;
            force += f;
            torque += arm.cross(f);
        }
        self.last_thrust = force.length();
        (force, torque)
    }

    /// Set every thruster's throttle for a `forward` drive plus a `turn`
    /// (differential): a thruster to **starboard** (`mount.x > 0`) gets `forward +
    /// turn`, one to **port** (`mount.x < 0`) gets `forward - turn`, so a nonzero
    /// `turn` makes a yaw couple. Both inputs are taken in `[-1, 1]`; the result is
    /// clamped to `[-1, 1]`.
    pub fn drive(&mut self, forward: f64, turn: f64) {
        for (t, c) in self.thrusters.iter().zip(&mut self.commands) {
            let side = if t.mount.x >= 0.0 { 1.0 } else { -1.0 };
            c.throttle = (forward + side * turn).clamp(-1.0, 1.0);
        }
    }

    /// Total remaining fuel/charge across all tanks, in resource units.
    pub fn fuel(&self) -> f64 {
        self.graph.reservoirs.iter().map(|r| r.amount).sum()
    }

    /// Fuel/charge fill fraction in `[0, 1]` (for the HUD); zero with no capacity.
    pub fn fuel_fraction(&self) -> f64 {
        let cap: f64 = self.graph.reservoirs.iter().map(|r| r.capacity).sum();
        if cap > 0.0 {
            (self.fuel() / cap).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }
}

/// A **rudder** — a hydrodynamic steering surface aft of the centre of mass (WI 725).
///
/// Unlike the screw (a powered actuator), the rudder develops a **side force** purely from the water
/// flowing past it: `½·ρ·v_fwd² · area · slope · δ` along the hull's lateral axis, where `v_fwd` is the
/// **forward** speed (the dynamic pressure on the surface) and `δ` the deflection. Acting aft of the
/// CoM it makes a **yaw moment** that scales with speed — nil at rest, sharper when faster — and
/// **reverses in reverse** (the flow hits the other face). Zero out of the water (ρ = 0). It needs no
/// power and no engine: a coasting or single-screw boat still steers. The same `½ρv²·C·area`
/// medium-agnostic shape as [`crate::aero::lift_force`].
#[derive(Component, Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rudder {
    /// Mount in the body frame, metres — **aft of the CoM** (along `−forward`) so the side force yaws.
    pub mount: DVec3,
    /// Forward (nose) unit axis in the body frame; the lateral force is ⟂ to this and to up.
    pub forward: DVec3,
    /// Plan area of the surface, m².
    pub area: f64,
    /// Lift-curve slope (side-force coefficient per radian of deflection).
    pub slope: f64,
    /// Maximum deflection, radians.
    pub max_angle: f64,
    /// Current commanded deflection, radians (signed; clamped to `±max_angle` on use).
    pub angle: f64,
}

impl Rudder {
    /// Set the deflection from a `turn` command in `[-1, 1]` (scaled to `±max_angle`).
    pub fn set_turn(&mut self, turn: f64) {
        self.angle = turn.clamp(-1.0, 1.0) * self.max_angle;
    }

    /// The rudder's steering **wrench** `(force, torque about the CoM)` in the **world** frame, given
    /// the body pose + `velocity` and the [`FluidMedium`] sampled at the rudder's own world position.
    /// Zero at rest, out of the water, or undeflected; reverses with reverse motion.
    pub fn wrench(
        &self,
        medium: &FluidMedium,
        surface_radius: f64,
        body_position: DVec3,
        orientation: DQuat,
        velocity: DVec3,
        com: DVec3,
    ) -> (DVec3, DVec3) {
        let angle = self.angle.clamp(-self.max_angle, self.max_angle);
        if angle == 0.0 || self.area <= 0.0 {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let arm = orientation * (self.mount - com);
        let world = body_position + arm;
        let density = medium
            .sample_altitude(world.length() - surface_radius)
            .density;
        if density <= 0.0 {
            return (DVec3::ZERO, DVec3::ZERO); // out of the water
        }
        let forward_world = (orientation * self.forward).normalize_or_zero();
        let v_fwd = velocity.dot(forward_world); // signed forward speed
        if v_fwd == 0.0 {
            return (DVec3::ZERO, DVec3::ZERO); // no flow over the surface ⇒ no steering
        }
        // Side force ∝ forward dynamic pressure · area · slope · deflection, reversing with reverse
        // motion (`v_fwd·|v_fwd|` is `v²` in magnitude and carries the sign of travel).
        let q_signed = 0.5 * density * v_fwd * v_fwd.abs();
        let up = if world.length() > 0.0 {
            world / world.length()
        } else {
            DVec3::Y
        };
        // The hull's lateral (starboard) axis: forward × up.
        let lateral = forward_world.cross(up).normalize_or_zero();
        let force = lateral * (q_signed * self.area * self.slope * angle);
        let torque = arm.cross(force);
        (force, torque)
    }
}

#[cfg(test)]
mod tests;
