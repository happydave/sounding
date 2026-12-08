//! The active gear: numerical rigid-body integration (WI 515).
//!
//! The counterpart to the analytic on-rails gear (`orbit.rs`). A single focused
//! [`ActiveBody`] is integrated under the dominant attractor's point-mass gravity
//! at a fixed timestep, using a **symplectic** scheme (velocity Verlet) so energy
//! and angular momentum stay bounded — the property the design demands of the
//! propagator. Rotation is torque-free: the rotational state is the **angular
//! momentum** (world frame), which is constant when no torque acts, so its
//! conservation is exact by construction; angular velocity is derived from it and
//! the current orientation each step.
//!
//! This gear is built standalone (validated against the analytic Kepler orbit and
//! the WI 499 drift pattern); it does not switch a craft between gears — that
//! hand-off is WI 508. Mass and inertia come from the voxel craft (WI 505).

use crate::sim::SimClock;
use crate::voxel::MassProperties;
use bevy_app::prelude::*;
use bevy_ecs::prelude::*;
use bevy_time::prelude::*;
use glam::{DMat3, DQuat, DVec3};

/// Fixed integration timestep, in simulated seconds (normalised units).
pub const FIXED_DT: f64 = 1.0 / 64.0;
/// Maximum fixed sub-steps integrated per frame — the active-vehicle warp cap.
pub const MAX_SUBSTEPS: u32 = 8;

/// A numerically-integrated rigid body: the active gear's state.
#[derive(Component, Clone, Copy, Debug)]
pub struct ActiveBody {
    /// Position relative to the attractor, normalised units.
    pub position: DVec3,
    /// Velocity, normalised units per second.
    pub velocity: DVec3,
    /// Orientation (body → world).
    pub orientation: DQuat,
    /// Angular momentum in the world frame. Constant under no torque, so its
    /// conservation is exact; angular velocity is derived from it.
    pub angular_momentum: DVec3,
    /// Total mass.
    pub mass: f64,
    /// Inertia tensor about the centre of mass, body frame.
    pub inertia: DMat3,
    /// Cached body-frame inverse inertia (`ZERO` if the inertia is singular).
    inertia_inv: DMat3,
}

impl ActiveBody {
    /// A body at rest orientation with the given linear state and mass/inertia.
    pub fn new(position: DVec3, velocity: DVec3, mass: f64, inertia: DMat3) -> Self {
        let inv = inertia.inverse();
        let inertia_inv = if inv.is_finite() { inv } else { DMat3::ZERO };
        Self {
            position,
            velocity,
            orientation: DQuat::IDENTITY,
            angular_momentum: DVec3::ZERO,
            mass,
            inertia,
            inertia_inv,
        }
    }

    /// Builds a body from a voxel craft's derived mass properties (WI 505).
    pub fn from_mass_properties(position: DVec3, velocity: DVec3, mp: &MassProperties) -> Self {
        Self::new(position, velocity, mp.mass, mp.inertia)
    }

    /// Sets the spin by specifying angular velocity (world frame), storing the
    /// corresponding world-frame angular momentum `L = I_world · ω`.
    pub fn with_angular_velocity(mut self, omega: DVec3) -> Self {
        let r = DMat3::from_quat(self.orientation);
        let i_world = r * self.inertia * r.transpose();
        self.angular_momentum = i_world * omega;
        self
    }

    /// Angular velocity (world frame), derived from the angular momentum and the
    /// current orientation: `ω = R · I_body⁻¹ · Rᵀ · L`.
    pub fn angular_velocity(&self) -> DVec3 {
        let r = DMat3::from_quat(self.orientation);
        let inv_world = r * self.inertia_inv * r.transpose();
        inv_world * self.angular_momentum
    }

    /// Specific orbital energy of the current state (per unit mass).
    pub fn specific_energy(&self, mu: f64) -> f64 {
        0.5 * self.velocity.length_squared() - mu / self.position.length()
    }

    /// Specific orbital angular momentum of the current state (`r × v`).
    pub fn specific_angular_momentum(&self) -> DVec3 {
        self.position.cross(self.velocity)
    }

    /// Deviation of the current specific energy from a reference value (WI 499 style).
    pub fn energy_drift(&self, mu: f64, reference: f64) -> f64 {
        (self.specific_energy(mu) - reference).abs()
    }

    /// Deviation of the current specific angular momentum from a reference value.
    pub fn angular_momentum_drift(&self, reference: DVec3) -> f64 {
        (self.specific_angular_momentum() - reference).length()
    }

    /// Advances the body by one fixed step `dt` under gravity `mu` (velocity
    /// Verlet for translation; torque-free quaternion integration for rotation).
    pub fn step(&mut self, mu: f64, dt: f64) {
        // Velocity Verlet: half kick, drift, half kick.
        let a0 = gravity_accel(self.position, mu);
        self.velocity += 0.5 * dt * a0;
        self.position += dt * self.velocity;
        let a1 = gravity_accel(self.position, mu);
        self.velocity += 0.5 * dt * a1;

        // Torque-free rotation: angular momentum is constant; integrate the
        // orientation quaternion with the derived angular velocity.
        self.integrate_orientation(dt);
    }

    /// Advances the body by `dt` under an external **force and torque** (world
    /// frame), using semi-implicit Euler. This is the integrator for dissipative,
    /// state-dependent contact forces (wheels, WI 506) — distinct from the
    /// conservative-gravity velocity-Verlet [`ActiveBody::step`]. The caller adds
    /// gravity into `force`.
    pub fn integrate_wrench(&mut self, force: DVec3, torque: DVec3, dt: f64) {
        if self.mass > 0.0 {
            self.velocity += (force / self.mass) * dt;
        }
        self.position += self.velocity * dt;
        self.angular_momentum += torque * dt;
        self.integrate_orientation(dt);
    }

    /// Integrates the orientation quaternion by `dt` from the derived angular
    /// velocity (`q̇ = ½ ω ⊗ q`), renormalising.
    fn integrate_orientation(&mut self, dt: f64) {
        let omega = self.angular_velocity();
        if omega != DVec3::ZERO {
            let omega_q = DQuat::from_xyzw(omega.x, omega.y, omega.z, 0.0);
            let q = self.orientation;
            let q_dot = omega_q * q;
            self.orientation = DQuat::from_xyzw(
                q.x + 0.5 * dt * q_dot.x,
                q.y + 0.5 * dt * q_dot.y,
                q.z + 0.5 * dt * q_dot.z,
                q.w + 0.5 * dt * q_dot.w,
            )
            .normalize();
        }
    }

    /// Integrates `sim_seconds` of simulated time in fixed `dt` sub-steps, capped
    /// at `max_substeps` (the warp cap). Returns the number of sub-steps taken.
    pub fn advance(&mut self, mu: f64, sim_seconds: f64, dt: f64, max_substeps: u32) -> u32 {
        if dt <= 0.0 || !sim_seconds.is_finite() || sim_seconds <= 0.0 {
            return 0;
        }
        let want = (sim_seconds / dt).floor().max(0.0);
        let n = (want as u32).min(max_substeps);
        for _ in 0..n {
            self.step(mu, dt);
        }
        n
    }
}

/// Point-mass gravitational acceleration toward the attractor at the origin.
/// Returns zero at the singularity (`|r| = 0`) rather than producing a non-finite.
fn gravity_accel(position: DVec3, mu: f64) -> DVec3 {
    let r2 = position.length_squared();
    if r2 <= 0.0 || !r2.is_finite() {
        return DVec3::ZERO;
    }
    let r = r2.sqrt();
    -mu * position / (r2 * r)
}

/// The dominant attractor's gravitational parameter, for the active integrator.
#[derive(Resource, Clone, Copy, Debug)]
pub struct Gravity {
    pub mu: f64,
}

/// Drives the active gear: advances every [`ActiveBody`] from the clock each frame,
/// capped sub-stepping. Wired by an app once a scene hosts an active body.
pub struct ActivePlugin {
    pub mu: f64,
}

impl Plugin for ActivePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(Gravity { mu: self.mu })
            .add_systems(Update, advance_active_bodies);
    }
}

fn advance_active_bodies(
    time: Res<Time>,
    clock: Res<SimClock>,
    gravity: Res<Gravity>,
    mut bodies: Query<&mut ActiveBody>,
) {
    if clock.paused {
        return;
    }
    let sim_seconds = time.delta_secs_f64() * clock.warp;
    for mut body in &mut bodies {
        body.advance(gravity.mu, sim_seconds, FIXED_DT, MAX_SUBSTEPS);
    }
}

#[cfg(test)]
mod tests;
