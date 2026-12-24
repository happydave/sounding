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

/// Each unordered conflicting pair in `app`'s `Update` as one line: the two systems
/// and the data they conflict on. Names print only when Bevy's `debug` feature is on
/// (`cargo test -p sounding --features bevy/debug`).
pub fn describe_unordered_conflicts(app: &mut App) -> Vec<String> {
    app.world_mut().schedule_scope(Update, |world, update| {
        update.initialize(world).expect("Update builds");
        let names: std::collections::HashMap<_, String> = update
            .systems()
            .expect("Update is initialized")
            .map(|(key, system)| (key, system.name().to_string()))
            .collect();
        update
            .graph()
            .conflicting_systems()
            .iter()
            .map(|(a, b, on)| {
                let data: Vec<String> = on
                    .iter()
                    .map(|id| {
                        world
                            .components()
                            .get_name(*id)
                            .map_or_else(|| format!("{id:?}"), |n| n.to_string())
                    })
                    .collect();
                format!("{} | {} | {}", names[a], names[b], data.join(", "))
            })
            .collect()
    })
}

/// The systems in `app`'s `Update` that sit in no [`SimSystems`] set, by name (see
/// [`describe_unordered_conflicts`] for when names print).
pub fn unplaced_systems(app: &mut App) -> Vec<String> {
    use bevy::ecs::schedule::graph::Direction;
    use bevy::ecs::schedule::{ApplyDeferred, NodeId, SystemSet};
    use sounding_sim::sim::SimSystems;
    use std::any::TypeId;
    app.world_mut().schedule_scope(Update, |world, update| {
        update.initialize(world).expect("Update builds");
        let graph = update.graph();
        let frame: Vec<NodeId> = [
            SimSystems::Input,
            SimSystems::Clock,
            SimSystems::Trigger,
            SimSystems::Command,
            SimSystems::Director,
            SimSystems::Gear,
            SimSystems::Step,
            SimSystems::Present,
            SimSystems::Report,
        ]
        .iter()
        .filter_map(|set| graph.system_sets.get_key(set.intern()))
        .map(NodeId::Set)
        .collect();
        let hierarchy = graph.hierarchy().graph();
        let placed = |system: NodeId| {
            let mut stack = vec![system];
            let mut seen = Vec::new();
            while let Some(node) = stack.pop() {
                if frame.contains(&node) {
                    return true;
                }
                for parent in hierarchy.neighbors_directed(node, Direction::Incoming) {
                    if !seen.contains(&parent) {
                        seen.push(parent);
                        stack.push(parent);
                    }
                }
            }
            false
        };
        update
            .systems()
            .expect("Update is initialized")
            // The executor's own sync points are inserted where commands must apply.
            .filter(|(_, system)| system.system_type() != TypeId::of::<ApplyDeferred>())
            .filter(|(key, _)| !placed(NodeId::System(*key)))
            .map(|(_, system)| system.name().to_string())
            .collect()
    })
}

#[cfg(test)]
mod tests;
