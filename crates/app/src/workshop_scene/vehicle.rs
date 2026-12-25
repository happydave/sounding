//! The craft's vehicle parts in Build and in the drive Test (WI 3631).

use bevy::prelude::*;

use sounding_sim::vehicle::VehiclePart;

use crate::build::BuildEntity;
use crate::editor::EditorState;
use crate::replay::Replayable;
use crate::vehicle_render::{Piece, Placer, RunningGear, VehicleDrawer, VehicleRoot};

use super::markers::TestEntity;
use super::world::{RoverState, WorkshopWorld};

/// Draws the vehicle parts in Build as they were built, and again when one of them changes.
pub(super) fn sync_build_vehicle(
    mut commands: Commands,
    mut drawer: VehicleDrawer,
    editor: Res<EditorState>,
    mut drawn: Local<Vec<VehiclePart>>,
    root: Query<Entity, With<VehicleRoot>>,
) {
    let parts = &editor.craft.vehicle_parts;
    // Every edit marks the editor changed, a moved cursor included.
    if *parts == *drawn && root.is_empty() == parts.is_empty() {
        return;
    }
    for e in &root {
        commands.entity(e).despawn();
    }
    drawer.draw(
        &editor.craft,
        &RunningGear::default(),
        Transform::default(),
        BuildEntity,
        (),
    );
    drawn.clone_from(parts);
}

/// Where the simulated wheels are, for drawing the parts they came from.
fn running_gear(rs: &RoverState) -> RunningGear {
    RunningGear::of(
        &rs.lattice,
        &rs.rover,
        rs.com,
        &rs.wheel_parts,
        &rs.spin_angle,
    )
}

/// The craft's frame, drawn relative to the rover's centre of mass.
fn craft_frame(rs: &RoverState) -> Transform {
    let q = rs.rover.body.orientation;
    Transform::from_translation(-(q * rs.com).as_vec3()).with_rotation(q.as_quat())
}

/// Draws the vehicle parts of the rover under Test when they are not there. A wreck has none.
pub(super) fn sync_test_vehicle(
    mut drawer: VehicleDrawer,
    world: Res<WorkshopWorld>,
    root: Query<(), With<VehicleRoot>>,
) {
    let Some(rs) = &world.rover else { return };
    if rs.fractured || !root.is_empty() {
        return;
    }
    drawer.draw(
        &rs.lattice,
        &running_gear(rs),
        craft_frame(rs),
        (Replayable, TestEntity),
        Replayable,
    );
}

/// Places the vehicle parts from the simulated body and wheels. A replay places them after this.
pub(super) fn track_test_vehicle(
    world: Res<WorkshopWorld>,
    mut root: Query<&mut Transform, With<VehicleRoot>>,
    mut pieces: Query<(&Piece, &mut Transform), Without<VehicleRoot>>,
) {
    let Some(rs) = &world.rover else { return };
    for mut tf in &mut root {
        *tf = craft_frame(rs);
    }
    let gear = running_gear(rs);
    let placer = Placer::new(&rs.lattice, &gear);
    for (piece, mut tf) in &mut pieces {
        if let Some(at) = placer.place(piece) {
            *tf = at;
        }
    }
}

#[cfg(test)]
pub(super) mod tests;
