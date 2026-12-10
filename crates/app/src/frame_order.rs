//! The app's slots in the frame order of [`SimSystems`]. Each slot runs before
//! the next, so every `Update` system in a scene has a fixed place relative to
//! every other one it conflicts with.

use bevy::prelude::*;
use sounding_sim::sim::{order_sim_systems, SimSystems};

/// Where an app system runs in `Update`. Receive, Controls and SceneInput sit in
/// [`SimSystems::Input`]; Scene and Follow in [`SimSystems::Present`]. Readers
/// that report the frame go in [`SimSystems::Report`].
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrameSystems {
    /// Messages from outside the process: the bus's queues.
    Receive,
    /// The shared controls: replay keys and commands, debug-camera commands.
    Controls,
    /// A scene's systems that write `Command` messages (pause, step, flight input).
    SceneInput,
    /// The scene's own work after the step.
    Scene,
    /// Shared systems that act on what the scene placed: replay, the sun rig, the
    /// star sky, the debug camera's published pose.
    Follow,
}

/// Orders the [`FrameSystems`] slots inside [`SimSystems`]. Every plugin that
/// places a system in a slot calls it; the edges are idempotent.
pub fn order_frame_systems(app: &mut App) {
    order_sim_systems(app);
    app.configure_sets(
        Update,
        (
            FrameSystems::Receive,
            FrameSystems::Controls,
            FrameSystems::SceneInput,
        )
            .chain()
            .in_set(SimSystems::Input),
    )
    .configure_sets(
        Update,
        (FrameSystems::Scene, FrameSystems::Follow)
            .chain()
            .in_set(SimSystems::Present),
    );
}
