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
            throttle: flight
                .craft
                .propulsion
                .commands
                .first()
                .map(|c| c.throttle),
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
mod tests {
    use super::*;

    const R: f64 = 6_360_000.0;

    fn own() -> OwnCraft {
        OwnCraft {
            position: DVec3::new(3.0, R + 10.0, -4.0),
            velocity: DVec3::new(0.5, -1.0, 0.0),
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::new(0.01, 0.0, -0.02),
            throttle: Some(0.62),
            propellant_kg: 4400.0,
            sas: SasMode::Hold,
        }
    }

    fn target(id: &str, player: &str, range: f64, closing: f64) -> PeerTarget {
        PeerTarget {
            vessel_id: id.into(),
            player: player.into(),
            who: String::new(),
            state: String::new(),
            position: DVec3::new(25.0, 30.0, 20.0),
            velocity: DVec3::new(0.0, 0.5, 0.0),
            range,
            closing,
        }
    }

    #[test]
    fn the_position_is_pad_local() {
        let c = cockpit(&own(), R, false, &[]);
        assert_eq!(c.position, [3.0, 10.0, -4.0], "the pad offset is taken off");
        assert_eq!(c.velocity, [0.5, -1.0, 0.0]);
        assert_eq!(c.angular_velocity, [0.01, 0.0, -0.02]);
        assert_eq!(c.propellant_kg, 4400.0);
        assert_eq!(c.throttle, 0.62);
    }

    #[test]
    fn the_orientation_is_x_y_z_w() {
        let mut o = own();
        o.orientation = DQuat::from_rotation_x(30f64.to_radians());
        let q = cockpit(&o, R, false, &[]).orientation;
        let want = [0.258_819_045_102_520_7, 0.0, 0.0, 0.965_925_826_289_068_3];
        for (got, want) in q.iter().zip(want) {
            assert!((got - want).abs() < 1e-12, "{q:?} is not [x, y, z, w]");
        }
    }

    #[test]
    fn each_sas_mode_has_its_own_name() {
        let names: Vec<String> = [
            SasMode::Off,
            SasMode::Hold,
            SasMode::KillRotation,
            SasMode::Point(DVec3::Y),
        ]
        .into_iter()
        .map(|mode| {
            let mut o = own();
            o.sas = mode;
            cockpit(&o, R, false, &[]).sas
        })
        .collect();
        assert_eq!(names, ["off", "hold", "kill_rotation", "point"]);
    }

    #[test]
    fn the_view_follows_the_target_view() {
        assert_eq!(cockpit(&own(), R, true, &[]).view, "target");
        assert_eq!(cockpit(&own(), R, false, &[]).view, "chase");
    }

    #[test]
    fn each_marker_is_a_row_in_order_with_its_range_line() {
        let rows = cockpit(
            &own(),
            R,
            true,
            &[
                target("v-a", "alpha", 1_234.0, -3.0),
                target("v-b", "bravo", 40.0, 2.0),
            ],
        )
        .targets;
        assert_eq!(rows.len(), 2);
        assert_eq!(
            (rows[0].vessel_id.as_str(), rows[0].player.as_str()),
            ("v-a", "alpha")
        );
        assert_eq!(rows[0].label, "1.23 km · opening 3 m/s");
        assert_eq!((rows[0].range, rows[0].closing), (1_234.0, -3.0));
        assert_eq!(rows[0].position, [25.0, 30.0, 20.0]);
        assert_eq!(rows[0].velocity, [0.0, 0.5, 0.0]);
        assert_eq!(rows[1].player, "bravo");
        assert_eq!(rows[1].label, "40 m · closing 2 m/s");
    }

    #[test]
    fn a_craft_without_an_engine_reads_throttle_zero() {
        let mut o = own();
        o.throttle = None;
        assert_eq!(cockpit(&o, R, false, &[]).throttle, 0.0);
    }
}
