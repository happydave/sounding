//! Test support: which simulation data an app's `Update` leaves to the executor's
//! timing. A conflicting pair with no order runs in either order, so the frame
//! it produces can differ from one launch to the next.

use bevy::ecs::component::ComponentId;
use bevy::prelude::*;

/// Builds `app`'s `Update` schedule without running it and returns the data each
/// unordered conflicting pair conflicts on. Building registers the components
/// the systems use, so look their ids up afterwards.
pub fn unordered_conflicts(app: &mut App) -> Vec<Box<[ComponentId]>> {
    app.world_mut().schedule_scope(Update, |world, update| {
        update.initialize(world).expect("Update builds");
        update
            .graph()
            .conflicting_systems()
            .iter()
            .map(|(_, _, on)| on.clone())
            .collect()
    })
}

/// For each conflict that touches watched data, the labels of the watched data
/// it touches.
pub fn on_watched(
    conflicts: &[Box<[ComponentId]>],
    watched: &[(Option<ComponentId>, &'static str)],
) -> Vec<Vec<&'static str>> {
    conflicts
        .iter()
        .map(|on| {
            watched
                .iter()
                .filter(|(id, _)| id.is_some_and(|id| on.contains(&id)))
                .map(|(_, label)| *label)
                .collect::<Vec<_>>()
        })
        .filter(|labels| !labels.is_empty())
        .collect()
}
