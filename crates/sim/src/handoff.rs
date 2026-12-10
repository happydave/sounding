//! The warp-gearbox hand-off (Toy 8, WI 508).
//!
//! The project's trickiest interface: switching a craft between the analytic
//! **on-rails** gear (a Kepler [`Orbit`]) and the numerical **active** gear (an
//! [`ActiveBody`]). Both gears describe the same physical thing as an
//! instantaneous **(position, velocity)** state in the central body's frame, and
//! the two halves of the bridge are **mutual inverses**:
//!
//! - [`wake`] evaluates the orbit's (r, v) at the switch time and builds the
//!   active body from exactly that state — zero injected jump by construction.
//! - [`sleep`] fits a bound conic *through* the active body's current (r, v) — the
//!   conic passes through that state, so again zero injected jump.
//!
//! So the hand-off is clean by construction; a discontinuity arises only from
//! representation mismatch (an out-of-plane state a 2D orbit cannot hold) or
//! non-representability (an unbound state has no bound conic). The
//! [`HandoffDiscontinuity`] metric surfaces exactly those, filling the WI 499
//! `sim/handoff_discontinuity` placeholder.
//!
//! **Planar bridge:** the orbital plane is `z = 0`, so 2D `(x, y)` ↔ 3D
//! `(x, y, 0)` (the convention the active-gear tests already use). Central
//! point-mass gravity preserves the plane, so an in-plane woken body stays
//! in-plane and round-trips losslessly. Headless.

use crate::active::{ActiveBody, Gravity};
use crate::command::Command;
use crate::diagnostics::HANDOFF_DISCONTINUITY;
use crate::orbit::Orbit;
use crate::sim::{Craft, SimClock};
use crate::voxel::MassProperties;
use bevy_app::prelude::*;
use bevy_diagnostic::{Diagnostic, Diagnostics, RegisterDiagnostic};
use bevy_ecs::prelude::*;
use glam::{DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// Which gear a craft should be in — the payload of a gear-switch [`Command`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GearKind {
    /// The analytic on-rails gear (a Kepler [`Orbit`], component [`Craft`]).
    OnRails,
    /// The numerical active gear (an [`ActiveBody`]).
    Active,
}

/// Per-craft configuration that persists across a gear sojourn. The mass and
/// inertia are needed to wake an active body; the orientation and angular
/// momentum are the rotational state, which the on-rails gear does not carry and
/// which is therefore parked here while on rails and restored on wake.
#[derive(Component, Clone, Copy, Debug)]
pub struct GearState {
    /// Total mass.
    pub mass: f64,
    /// Inertia tensor about the centre of mass, body frame.
    pub inertia: DMat3,
    /// Orientation parked across a rails sojourn (body → world).
    pub orientation: DQuat,
    /// Angular momentum parked across a rails sojourn (world frame).
    pub angular_momentum: DVec3,
}

impl GearState {
    /// A gear-state with the given mass/inertia, at rest orientation and no spin.
    pub fn new(mass: f64, inertia: DMat3) -> Self {
        Self {
            mass,
            inertia,
            orientation: DQuat::IDENTITY,
            angular_momentum: DVec3::ZERO,
        }
    }

    /// A gear-state from a voxel craft's derived mass properties (WI 505).
    pub fn from_mass_properties(mp: &MassProperties) -> Self {
        Self::new(mp.mass, mp.inertia)
    }
}

/// The position and velocity discontinuity injected at a gear transition: the
/// difference between the state in the gear being left and the gear being
/// entered, both evaluated at the switch time. ≈0 for a clean in-plane
/// transition; strictly positive when a real discontinuity exists (out-of-plane
/// projection loss, or a corrupted state).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HandoffDiscontinuity {
    /// Position jump (world units).
    pub position: f64,
    /// Velocity jump (world units per second).
    pub velocity: f64,
}

impl HandoffDiscontinuity {
    /// The larger of the two jumps — a single scalar to threshold/alarm on.
    pub fn magnitude(&self) -> f64 {
        self.position.max(self.velocity)
    }
}

/// Lifts a planar orbit's state at time `t` into 3D world coordinates, with the
/// orbital plane as `z = 0`.
pub fn orbit_state_3d(orbit: &Orbit, t: f64) -> (DVec3, DVec3) {
    let (p, v) = orbit.position_velocity(t);
    (DVec3::new(p.x, p.y, 0.0), DVec3::new(v.x, v.y, 0.0))
}

/// Wake (rails → active): build the active body from the orbit's (r, v) at `t`,
/// embedded in the `z = 0` plane, carrying the parked mass/inertia and rotational
/// state. Continuous by construction — its (r, v) equals the orbit's at `t`.
pub fn wake(orbit: &Orbit, t: f64, gear: &GearState) -> ActiveBody {
    let (pos, vel) = orbit_state_3d(orbit, t);
    let mut body = ActiveBody::new(pos, vel, gear.mass, gear.inertia);
    body.orientation = gear.orientation;
    body.angular_momentum = gear.angular_momentum;
    body
}

/// Sleep (active → rails): fit a bound conic through the active body's (r, v) at
/// `t`, projected to the `z = 0` plane. `None` if the state is unbound
/// (parabolic/hyperbolic) and so cannot be put on rails.
pub fn sleep(body: &ActiveBody, mu: f64, t: f64) -> Option<Orbit> {
    Orbit::from_state(mu, body.position.truncate(), body.velocity.truncate(), t)
}

/// The discontinuity between an `old` (pos, vel) state and a `new` (pos, vel)
/// state — used at a transition with both evaluated at the switch time.
pub fn discontinuity(old: (DVec3, DVec3), new: (DVec3, DVec3)) -> HandoffDiscontinuity {
    HandoffDiscontinuity {
        position: (new.0 - old.0).length(),
        velocity: (new.1 - old.1).length(),
    }
}

/// The most recent gear transition's discontinuity, for the diagnostic readout.
#[derive(Resource, Default, Debug)]
pub struct LastHandoff(pub Option<HandoffDiscontinuity>);

/// Drives the gear hand-off: a [`Command::SetGear`] switches the craft between
/// gears at the clock time (component swap), records the injected discontinuity,
/// and publishes it to the `sim/handoff_discontinuity` diagnostic. Compose
/// alongside [`crate::active::ActivePlugin`] (the woken body is advanced by it)
/// and [`crate::command::FlightControlPlugin`] (the command stream).
pub struct HandoffPlugin;

impl Plugin for HandoffPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<LastHandoff>()
            .register_diagnostic(Diagnostic::new(HANDOFF_DISCONTINUITY))
            .add_systems(
                Update,
                (apply_gear_switch, record_handoff_diagnostic)
                    .chain()
                    .in_set(crate::sim::SimSystems::Gear),
            );
        crate::sim::order_sim_systems(app);
    }
}

/// Applies gear-switch commands by swapping the on-rails [`Craft`] and active
/// [`ActiveBody`] components on the craft entity, recording each transition's
/// discontinuity into [`LastHandoff`].
fn apply_gear_switch(
    mut commands: Commands,
    mut reader: MessageReader<Command>,
    clock: Res<SimClock>,
    gravity: Res<Gravity>,
    mut last: ResMut<LastHandoff>,
    mut crafts: Query<(Entity, &mut GearState, Option<&Craft>, Option<&ActiveBody>)>,
) {
    for cmd in reader.read() {
        let Command::SetGear(target) = cmd else {
            continue;
        };
        let t = clock.time;
        for (entity, mut gear, craft, body) in &mut crafts {
            match (target, craft, body) {
                // Wake: rails → active.
                (GearKind::Active, Some(craft), None) => {
                    let old = orbit_state_3d(&craft.orbit, t);
                    let woken = wake(&craft.orbit, t, &gear);
                    last.0 = Some(discontinuity(old, (woken.position, woken.velocity)));
                    commands.entity(entity).remove::<Craft>().insert(woken);
                }
                // Sleep: active → rails (only if the state is bound, I3).
                (GearKind::OnRails, None, Some(body)) => {
                    if let Some(orbit) = sleep(body, gravity.mu, t) {
                        let new = orbit_state_3d(&orbit, t);
                        last.0 = Some(discontinuity((body.position, body.velocity), new));
                        // Park the rotational state the rails gear cannot hold.
                        gear.orientation = body.orientation;
                        gear.angular_momentum = body.angular_momentum;
                        commands
                            .entity(entity)
                            .remove::<ActiveBody>()
                            .insert(Craft { orbit });
                    }
                    // Unbound: stays active.
                }
                // Already in the target gear (or mid-swap this frame): no-op.
                _ => {}
            }
        }
    }
}

/// Publishes the last transition's discontinuity magnitude to the diagnostic.
fn record_handoff_diagnostic(mut diagnostics: Diagnostics, last: Res<LastHandoff>) {
    if let Some(h) = last.0 {
        diagnostics.add_measurement(&HANDOFF_DISCONTINUITY, || h.magnitude());
    }
}

#[cfg(test)]
mod tests;
