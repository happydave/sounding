//! The cockpit block on the bus (WI 3326): what the flight screen shows of the own craft and the peer
//! markers, as data, so a scripted pilot can fly from the bus as a player flies from the screen.

use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use sounding_sim::command::SasMode;
use sounding_sim::director::ScenarioFlight;
use sounding_sim::telemetry::{CockpitTarget, CockpitTelemetry};

use super::camera::FlightCamera;
use crate::bus::FlightCockpit;
use crate::net::{PeerTarget, PeerTargets};
use crate::peer_marker::range_line;

/// The own craft's state the cockpit block reads, in the central-body frame.
pub struct OwnCraft {
    /// Centre of mass.
    pub position: DVec3,
    pub velocity: DVec3,
    /// Body → world.
    pub orientation: DQuat,
    pub angular_velocity: DVec3,
    /// The first engine's throttle command, `None` with no engine.
    pub throttle: Option<f64>,
    pub propellant_kg: f64,
    pub sas: SasMode,
}

fn arr(v: DVec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn sas_name(mode: SasMode) -> &'static str {
    match mode {
        SasMode::Off => "off",
        SasMode::Hold => "hold",
        SasMode::KillRotation => "kill_rotation",
        SasMode::Point(_) => "point",
    }
}

/// The cockpit block (pure): the own craft moved into the pad-local frame the markers use, and one row
/// per marker with the range line it draws.
pub fn cockpit(
    own: &OwnCraft,
    surface_radius: f64,
    target_view: bool,
    targets: &[PeerTarget],
) -> CockpitTelemetry {
    let q = own.orientation;
    CockpitTelemetry {
        position: arr(own.position - DVec3::new(0.0, surface_radius, 0.0)),
        velocity: arr(own.velocity),
        orientation: [q.x, q.y, q.z, q.w],
        angular_velocity: arr(own.angular_velocity),
        throttle: own.throttle.unwrap_or(0.0),
        propellant_kg: own.propellant_kg,
        sas: sas_name(own.sas).to_string(),
        view: if target_view { "target" } else { "chase" }.to_string(),
        targets: targets
            .iter()
            .map(|t| CockpitTarget {
                vessel_id: t.vessel_id.clone(),
                player: t.player.clone(),
                position: arr(t.position),
                velocity: arr(t.velocity),
                range: t.range,
                closing: t.closing,
                label: range_line(t.range, t.closing),
            })
            .collect(),
    }
}

/// Hands this frame's cockpit to the bus publisher; `None` while there is no flight.
pub fn publish_cockpit(
    flight: Option<Res<ScenarioFlight>>,
    camera: Res<FlightCamera>,
    targets: Res<PeerTargets>,
    mut out: ResMut<FlightCockpit>,
) {
    out.0 = flight.map(|flight| {
        let own = OwnCraft {
            position: flight.body.position,
            velocity: flight.body.velocity,
            orientation: flight.body.orientation,
            angular_velocity: flight.body.angular_velocity(),
            throttle: flight.craft.propulsion.commands.first().map(|c| c.throttle),
            propellant_kg: flight.craft.propulsion.propellant(),
            sas: flight.craft.attitude.sas.mode,
        };
        cockpit(
            &own,
            flight.params.surface_radius,
            camera.target_view,
            &targets.0,
        )
    });
}

#[cfg(test)]
mod tests;
