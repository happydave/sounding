//! Engine thrust and propellant — devices-as-active (WI 531).
//!
//! The one new mechanic that lets a craft leave the pad. An **engine** draws
//! propellant from a [`ResourceGraph`] reservoir at a throttle-scaled rate and
//! emits a **thrust wrench** (force along its mounted, gimballed axis at the
//! device's position → force + moment about the centre of mass) into
//! [`crate::active::ActiveBody::integrate_wrench`] — the same force path drag, lift,
//! and the rover already use. Thrust is `effective_mass_flow · exhaust_velocity`;
//! when a tank empties the flow (and thrust) go to zero — flame-out. As propellant
//! drains, the wet mass and centre of mass shift in real time (the
//! [`crate::flooding`] mass-fold pattern).
//!
//! This is a **headless capability**: the ECS systems that read throttle/gimbal
//! commands and call [`Propulsion::thrust_step`] each active sub-step live in the
//! game-session / control items; here is the model + the command applicator.
//! Thrust is an **active-gear, real-time** effect (per-sub-step draw) — it forces a
//! drop out of warp; on-rails analytic (low-thrust) burns are deferred.

use crate::command::Command;
use crate::resource::{ReservoirId, ResourceGraph};
use glam::{DQuat, DVec2, DVec3};
use serde::{Deserialize, Serialize};

/// Mass threshold below which a body is treated as massless.
const EPS_M: f64 = 1e-12;

/// An engine: a propellant draw plus a thrust wrench. A *device profile* — content,
/// per the governing discipline (new engines are new data, not new code).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Engine {
    /// Propellant reservoir this engine draws (within the [`Propulsion`] graph).
    pub tank: ReservoirId,
    /// Exhaust velocity, m/s (`= Isp · g₀`). Thrust = mass-flow · this.
    pub exhaust_velocity: f64,
    /// Propellant mass-flow at full throttle, kg/s.
    pub max_mass_flow: f64,
    /// Mount position in the craft's body frame, metres.
    pub mount: DVec3,
    /// Thrust direction (the force direction) in the body frame; normalised on use.
    pub axis: DVec3,
    /// Maximum gimbal deflection, radians (`0` = fixed nozzle).
    pub max_gimbal: f64,
}

impl Engine {
    /// Maximum thrust, N (`max_mass_flow · exhaust_velocity`).
    pub fn max_thrust(&self) -> f64 {
        self.max_mass_flow * self.exhaust_velocity
    }
}

/// Per-engine command state: throttle in `[0, 1]` and a gimbal deflection (clamped
/// to the engine's `max_gimbal` on use).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct EngineCommand {
    /// Throttle setting, clamped to `[0, 1]`.
    pub throttle: f64,
    /// Gimbal deflection (radians, per the two axes ⟂ to thrust).
    pub gimbal: DVec2,
}

impl Default for EngineCommand {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            gimbal: DVec2::ZERO,
        }
    }
}

/// The propellant centre of mass after folding tank contents into the dry craft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WetMass {
    /// Total (dry + propellant) mass, kg.
    pub mass: f64,
    /// Wet centre of mass, body frame, metres.
    pub center_of_mass: DVec3,
    /// Propellant mass folded in, kg.
    pub propellant_mass: f64,
}

/// A craft's propulsion: propellant tanks (reservoirs in a [`ResourceGraph`], each
/// with a body-frame mount for the mass fold), engines, and per-engine command
/// state. Tanks reuse the resource graph's bounded `[0, capacity]` semantics;
/// propellant quantity is measured in **kg** (mass-per-unit 1), and every mass
/// fold weighs a reservoir through its explicit `mass_per_unit` model (WI 810),
/// so non-material stores in the shared graph (electric charge) carry no mass.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Propulsion {
    /// Propellant tanks (`graph.reservoirs[i]` is the i-th tank).
    pub graph: ResourceGraph,
    /// Body-frame mount of each reservoir, aligned with `graph.reservoirs`.
    pub tank_mounts: Vec<DVec3>,
    /// Engines.
    pub engines: Vec<Engine>,
    /// Per-engine command state, aligned with `engines`.
    pub commands: Vec<EngineCommand>,
}

impl Propulsion {
    /// Advance propulsion one active sub-step: draw propellant (throttle-scaled,
    /// rationed per tank when over-demanded, zero on an empty tank), and return the
    /// net thrust **wrench** `(force, torque)` in the **world** frame about the
    /// centre of mass `com` (body frame), given the body `orientation`. Deducts the
    /// drawn propellant from the tanks.
    pub fn thrust_step(&mut self, orientation: DQuat, com: DVec3, dt: f64) -> (DVec3, DVec3) {
        if dt <= 0.0 || self.engines.is_empty() {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let n_tanks = self.graph.reservoirs.len();

        // Per-tank propellant demand this step (throttle-scaled), then a ration
        // factor so total draw never exceeds what the tank holds (shared tanks
        // ration proportionally — the resource graph's contention rule).
        let mut demand = vec![0.0_f64; n_tanks];
        for (e, c) in self.engines.iter().zip(&self.commands) {
            if let Some(d) = demand.get_mut(e.tank.0) {
                *d += c.throttle.clamp(0.0, 1.0) * e.max_mass_flow.max(0.0) * dt;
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
        for (e, c) in self.engines.iter().zip(&self.commands) {
            let Some(&r) = ration.get(e.tank.0) else {
                continue;
            };
            let mdot = c.throttle.clamp(0.0, 1.0) * e.max_mass_flow.max(0.0) * r;
            if mdot <= 0.0 || e.exhaust_velocity <= 0.0 {
                continue;
            }
            // Draw propellant.
            let drawn = mdot * dt;
            let res = &mut self.graph.reservoirs[e.tank.0];
            res.amount = (res.amount - drawn).max(0.0);

            // Thrust wrench: force along the gimballed body axis at the mount.
            let thrust = mdot * e.exhaust_velocity;
            let axis_world = orientation * deflect(e.axis, c.gimbal, e.max_gimbal);
            let f = thrust * axis_world;
            let arm = orientation * (e.mount - com);
            force += f;
            torque += arm.cross(f);
        }
        (force, torque)
    }

    /// Fold tank propellant (each tank's mass at its mount) into the dry mass/CoM —
    /// so a draining craft's wet mass falls and its CoM shifts (the
    /// [`crate::flooding::flooded_mass_properties`] pattern; mass + CoM, inertia
    /// held constant within a burn as a first approximation). Each reservoir
    /// weighs `amount × mass_per_unit` (WI 810), so a massless store (electric
    /// charge) contributes nothing; a reservoir without a `tank_mounts` entry
    /// masses at the **dry CoM** — the physically neutral default — never the
    /// lattice origin.
    pub fn wet_mass(&self, dry_mass: f64, dry_com: DVec3) -> WetMass {
        let mut mass = dry_mass;
        let mut moment = dry_mass * dry_com;
        let mut propellant_mass = 0.0;
        for (i, res) in self.graph.reservoirs.iter().enumerate() {
            let m = res.amount * res.mass_per_unit;
            let mount = self.tank_mounts.get(i).copied().unwrap_or(dry_com);
            propellant_mass += m;
            mass += m;
            moment += m * mount;
        }
        let center_of_mass = if mass > EPS_M { moment / mass } else { dry_com };
        WetMass {
            mass,
            center_of_mass,
            propellant_mass,
        }
    }

    /// Total remaining propellant **mass** across all tanks, kg — each reservoir
    /// counted at `amount × mass_per_unit` (WI 810), so a massless store (the
    /// control battery's electric charge) never inflates the fuel figure.
    pub fn propellant(&self) -> f64 {
        self.graph
            .reservoirs
            .iter()
            .map(|r| r.amount * r.mass_per_unit)
            .sum()
    }

    /// The craft's remaining **Δv**, m/s — the rocket equation `v_e · ln(m_wet/m_dry)`
    /// (WI 535). Uses the first engine's exhaust velocity (single representative
    /// engine; staged Δv is later) and the total propellant. Zero with no
    /// propellant, no engine, or no dry mass.
    pub fn delta_v(&self, dry_mass: f64) -> f64 {
        let propellant = self.propellant();
        let v_e = self
            .engines
            .first()
            .map(|e| e.exhaust_velocity)
            .unwrap_or(0.0);
        if dry_mass <= EPS_M || propellant <= 0.0 || v_e <= 0.0 {
            return 0.0;
        }
        v_e * ((dry_mass + propellant) / dry_mass).ln()
    }

    /// Applies a propulsion [`Command`] to engine command state. `SetThrottle` sets
    /// every engine's throttle; `SetGimbal` sets every gimbal-capable engine's
    /// gimbal. Other commands are ignored (returns `false`). The structural analogue
    /// of `SetGear`: applied here, not by the pure `apply_command`.
    pub fn apply_command(&mut self, cmd: &Command) -> bool {
        match *cmd {
            Command::SetThrottle(t) => {
                let t = t.clamp(0.0, 1.0);
                for c in &mut self.commands {
                    c.throttle = t;
                }
                true
            }
            Command::SetGimbal(g) => {
                for (e, c) in self.engines.iter().zip(&mut self.commands) {
                    c.gimbal = if e.max_gimbal > 0.0 {
                        g.clamp_length_max(e.max_gimbal)
                    } else {
                        DVec2::ZERO
                    };
                }
                true
            }
            _ => false,
        }
    }
}

/// Deflects a thrust `axis` by a `gimbal` deflection (clamped to `max`), rotating
/// about the two axes perpendicular to it. A zero gimbal limit or zero axis leaves
/// the (normalised) axis unchanged.
fn deflect(axis: DVec3, gimbal: DVec2, max: f64) -> DVec3 {
    let a = axis.normalize_or_zero();
    if a == DVec3::ZERO || max <= 0.0 {
        return a;
    }
    let g = gimbal.clamp_length_max(max);
    if g == DVec2::ZERO {
        return a;
    }
    let reference = if a.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let p1 = a.cross(reference).normalize_or_zero();
    let p2 = a.cross(p1).normalize_or_zero();
    let rot = DQuat::from_axis_angle(p1, g.x) * DQuat::from_axis_angle(p2, g.y);
    (rot * a).normalize_or_zero()
}

#[cfg(test)]
mod tests;
