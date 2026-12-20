//! The default Build lattice, and the flight craft the rocket Test assembles from a lattice.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::active::ActiveBody;
use sounding_sim::attitude::{AttitudeControl, AttitudePilot, ReactionWheels, Sas};
use sounding_sim::control::{assemble_control, BatterySpec, ControlComputer};
use sounding_sim::flight::FlightCraft;
use sounding_sim::launch::LaunchPad;
use sounding_sim::propulsion::{Engine, EngineCommand, Propulsion};
use sounding_sim::resource::{Reservoir, ReservoirId, ResourceGraph, ResourceType};
use sounding_sim::sim::CentralBody;
use sounding_sim::voxel::{device_mass, Device, DeviceKind, Material, Thermal, Voxel, VoxelCraft};

pub(super) const BODY: CentralBody = CentralBody::EARTHLIKE;

const PROPELLANT: ResourceType = ResourceType(0);

/// Propellant per tank, kg per m³ of cell volume (1,500 kg in a 1 m cell), sized by volume as device
/// masses are: it sits at the CoM and adds no inertia, so a fixed mass outweighs a small build's.
const PROPELLANT_PER_M3: f64 = 1_500.0;

/// Engine mass flow, kg/s per m³ of cell volume: with [`PROPELLANT_PER_M3`] it keeps the burn time and
/// the thrust-to-weight the same at every cell size.
const ENGINE_FLOW_PER_M3: f64 = 90.0;

/// Manual attitude authority as an angular acceleration, rad/s², times the mean principal moment.
pub(super) const MANUAL_ANGULAR_ACCEL: f64 = 0.4;

/// Reaction-wheel torque limit as an angular acceleration, rad/s², times the mean principal moment.
pub(super) const WHEEL_ANGULAR_ACCEL: f64 = 0.64;

/// A lightweight test frame: flies and lands fine, but a hard crash overruns its bonds.
pub(super) const FRAME: Material = Material {
    density: 1_600.0,
    strength: 3.0e6,
    thermal: Thermal::INERT,
};

/// The default workshop craft as an **editable lattice**: a 2×2×2 "test frame" with a control
/// point, a computer, a battery, an engine, and a tank — so it assembles into a flyable craft and
/// the player can edit it in Build mode. Seeds the workshop's `EditorState`.
pub(super) fn default_lattice() -> VoxelCraft {
    // 0.1 m cells — fine enough to build vehicles, not castles (WI 612 feedback).
    let mut v = VoxelCraft::new(0.1);
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                v.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: FRAME,
                });
            }
        }
    }
    // Device masses scale with cell volume (WI 615) so the seed craft isn't device-mass-dominated.
    let s = v.cell_size;
    v.devices.push(Device::control_point(
        IVec3::new(0, 0, 0),
        device_mass(DeviceKind::Command, s),
        true,
    ));
    v.devices.push(Device::computer(
        IVec3::new(1, 1, 1),
        device_mass(DeviceKind::Computer, s),
        ControlComputer::tuning_computer(0.4),
    ));
    v.devices.push(Device::battery(
        IVec3::new(0, 1, 0),
        device_mass(DeviceKind::Battery, s),
        BatterySpec::full(120.0),
    ));
    v.devices.push(Device::structural(
        IVec3::new(1, 0, 1),
        device_mass(DeviceKind::Engine, s),
        DeviceKind::Engine,
    ));
    v.devices.push(Device::structural(
        IVec3::new(0, 0, 1),
        device_mass(DeviceKind::Tank, s),
        DeviceKind::Tank,
    ));
    v
}

/// Assemble a flyable `FlightCraft` (+ its resting body and a released pad) **from a built
/// lattice** (WI 604). Mass/inertia/CoM and the skin come from the voxels; **engines** are
/// derived from the placed `Engine` devices (thrust through the CoM, +Y), with propellant from
/// the `Tank` devices (or a default if engines but no tanks); **control** comes from
/// `assemble_control` (so a build with no control point is uncontrolled). `None` for an empty
/// lattice (no mass).
pub(super) fn assemble_from_lattice(
    voxels: &VoxelCraft,
) -> Option<(FlightCraft, ActiveBody, LaunchPad)> {
    let mp = voxels.mass_properties()?;
    let s = voxels.cell_size;
    let com = mp.center_of_mass;

    let engine_cells: Vec<IVec3> = voxels
        .devices
        .iter()
        .filter(|d| d.kind == DeviceKind::Engine)
        .map(|d| d.cell)
        .collect();
    let tanks = voxels
        .devices
        .iter()
        .filter(|d| d.kind == DeviceKind::Tank)
        .count();
    let cell_volume = s * s * s;
    let propellant = if engine_cells.is_empty() {
        0.0
    } else {
        tanks.max(1) as f64 * PROPELLANT_PER_M3 * cell_volume
    };

    let mut propulsion = Propulsion {
        graph: ResourceGraph {
            reservoirs: vec![Reservoir::new(PROPELLANT, propellant, propellant)],
            ..Default::default()
        },
        tank_mounts: vec![com],
        // Thrust along +Y, passed through the CoM in X/Z (the engine sits at the bottom of its
        // cell) so a built craft flies straight without a surprise spin.
        engines: engine_cells
            .iter()
            .map(|c| Engine {
                tank: ReservoirId(0),
                exhaust_velocity: 3_000.0,
                max_mass_flow: ENGINE_FLOW_PER_M3 * cell_volume,
                mount: DVec3::new(com.x, c.y as f64 * s, com.z),
                axis: DVec3::Y,
                max_gimbal: 0.0,
            })
            .collect(),
        commands: vec![EngineCommand::default(); engine_cells.len()],
    };
    let mut control = assemble_control(voxels, &mut propulsion.graph);
    control.low_power_reserve = 6.0;
    let moment = mp.principal_moments.element_sum() / 3.0;
    let attitude = AttitudePilot {
        sas: Sas::default(),
        manual: DVec3::ZERO,
        authority: MANUAL_ANGULAR_ACCEL * moment,
        recapture_on_release: true,
        actuators: AttitudeControl {
            wheels: Some(ReactionWheels::new(WHEEL_ANGULAR_ACCEL * moment, 1e9)),
            rcs: None,
        },
    };

    let rest_radius = BODY.radius + com.y;
    let body = ActiveBody::new(
        DVec3::new(0.0, rest_radius, 0.0),
        DVec3::ZERO,
        mp.mass + propellant,
        mp.inertia,
    );
    let mut pad = LaunchPad::resting(rest_radius);
    pad.released = true;

    let craft = FlightCraft {
        dry_mass: mp.mass,
        dry_com: com,
        voxels: voxels.clone(),
        propulsion,
        attitude,
        control,
        autopilot: None,
    };
    Some((craft, body, pad))
}
