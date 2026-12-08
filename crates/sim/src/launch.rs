//! Launch-pad rest and release — surface launch (WI 532).
//!
//! The ground for a launching craft, modelled as a **unilateral vertical support**
//! — *not* the wheel-contact problem (no rolling, slip, or LOD), and *not* a stiff
//! spring contact. A craft on the pad is held at exact rest (zero velocity, clamped
//! to the pad) until the net force along the local up turns positive — i.e. thrust
//! exceeds weight — at which point it **releases** into pure active physics
//! ([`ActiveBody::integrate_wrench`], WI 515; the thrust comes from
//! [`crate::propulsion`], WI 531). Because a held craft is exactly still, this is
//! kraken-proof by construction — no contact stiffness, no sub-step tuning.
//!
//! The support is unilateral: while held it provides whatever upward force is
//! needed (implicitly), but the instant it would have to *pull down* (net force
//! already upward) it releases. A [`LaunchPad`] also surfaces a launch-stability
//! diagnostic (lift-off acceleration, max surface penetration). Headless.

use crate::active::ActiveBody;
use glam::DVec3;
use serde::{Deserialize, Serialize};

/// A launch pad holding a craft at the surface until thrust overcomes weight.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LaunchPad {
    /// Pad radius from the body centre (the craft's CoM rests here; altitude 0), m.
    pub surface_radius: f64,
    /// Whether the craft has lifted off (one-way: a released craft is not re-held).
    pub released: bool,
    /// Net upward acceleration recorded at the release instant, m/s² (diagnostic).
    pub liftoff_acceleration: f64,
    /// Worst sub-pad penetration ever seen, m — the kraken detector (≈ 0 expected).
    pub max_penetration: f64,
}

impl LaunchPad {
    /// A pad holding a craft at rest at `surface_radius`.
    pub fn resting(surface_radius: f64) -> Self {
        Self {
            surface_radius,
            released: false,
            liftoff_acceleration: 0.0,
            max_penetration: 0.0,
        }
    }

    /// Advance one step under the net world-frame wrench `(force, torque)` the caller
    /// assembles (gravity + thrust + drag). While held, the unilateral support keeps
    /// the craft at exact rest and clamps it to the pad (never pulling it down). When
    /// the net force along local up turns positive, release and integrate freely
    /// thereafter. Updates the launch-stability diagnostic.
    pub fn step(&mut self, body: &mut ActiveBody, force: DVec3, torque: DVec3, dt: f64) {
        let r = body.position.length();
        let up = if r > 0.0 { body.position / r } else { DVec3::Y };

        if !self.released {
            let net_up = force.dot(up);
            if net_up > 0.0 && body.mass > 0.0 {
                // Thrust overcomes weight: release into active physics.
                self.released = true;
                self.liftoff_acceleration = net_up / body.mass;
            } else {
                // Held: exact rest, clamped to the pad (no integration → no jitter,
                // no penetration). The support force is implicit and non-negative.
                body.velocity = DVec3::ZERO;
                let altitude = r - self.surface_radius;
                if altitude < 0.0 {
                    self.max_penetration = self.max_penetration.max(-altitude);
                    body.position = up * self.surface_radius;
                }
                return;
            }
        }

        body.integrate_wrench(force, torque, dt);
        let altitude = body.position.length() - self.surface_radius;
        if altitude < 0.0 {
            self.max_penetration = self.max_penetration.max(-altitude);
        }
    }

    /// Altitude of the craft above the pad, m.
    pub fn altitude(&self, body: &ActiveBody) -> f64 {
        body.position.length() - self.surface_radius
    }
}

#[cfg(test)]
mod tests;
