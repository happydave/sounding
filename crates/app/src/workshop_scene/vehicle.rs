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

/// The craft's frame as its root part has it, drawn relative to the point the view centres on.
fn root_transform(rs: &RoverState) -> Option<Transform> {
    let f = rs.frame()?;
    let at = (f.at - rs.render_anchor()).as_vec3();
    Some(Transform::from_translation(at).with_rotation(f.turn.as_quat()))
}

/// Draws the vehicle parts of the craft under Test when they are not there, all of them once.
pub(super) fn sync_test_vehicle(
    mut drawer: VehicleDrawer,
    world: Res<WorkshopWorld>,
    root: Query<(), With<VehicleRoot>>,
) {
    let Some(rs) = &world.rover else { return };
    let Some(at) = root_transform(rs).filter(|_| root.is_empty()) else {
        return;
    };
    drawer.draw(
        &rs.lattice,
        &rs.gear(),
        at,
        (Replayable, TestEntity),
        Replayable,
    );
}

/// Places the vehicle parts from the simulated body and wheels, and those that have come off (WI 3633) as
/// they stood then, fixed to their piece. A replay places them after this.
pub(super) fn track_test_vehicle(
    world: Res<WorkshopWorld>,
    mut root: Query<&mut Transform, With<VehicleRoot>>,
    mut pieces: Query<(&Piece, &mut Transform), Without<VehicleRoot>>,
) {
    let Some(rs) = &world.rover else { return };
    let (Some(frame), Some(at)) = (rs.frame(), root_transform(rs)) else {
        return;
    };
    for mut tf in &mut root {
        *tf = at;
    }
    let gear = rs.gear();
    let on_rover = Placer::new(&rs.lattice, &gear);
    let back = frame.turn.inverse();
    let loose: Vec<_> = rs
        .debris
        .pieces
        .iter()
        .map(|p| {
            let (at, turn) = p.craft_frame();
            let to_root = Transform::from_translation((back * (at - frame.at)).as_vec3())
                .with_rotation((back * turn).as_quat());
            (p, to_root, Placer::new(&rs.lattice, &p.gear))
        })
        .collect();
    for (piece, mut tf) in &mut pieces {
        let off = loose
            .iter()
            .find(|(p, ..)| p.craft.vehicle_part(piece.part).is_some());
        let at = match off {
            Some((_, to_root, placer)) => placer.place(piece).map(|at| *to_root * at),
            None => on_rover.place(piece),
        };
        if let Some(at) = at {
            *tf = at;
        }
    }
}

#[cfg(test)]
pub(super) mod tests;
