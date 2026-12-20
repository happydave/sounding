//! The moon Test's surface streaming, and its readiness report to the capture mode.

use bevy::prelude::*;

use crate::surface_stream::{self, ChunkCenter, StreamedChunk};

use super::ground::MoonRender;
use super::world::WorkshopWorld;

/// Reports the moon Test's streaming to the capture mode's readiness signal (WI 2991).
pub(super) fn publish_moon_readiness(
    moon: Option<Res<MoonRender>>,
    mut readiness: ResMut<crate::capture::Readiness>,
) {
    if let Some(moon) = moon {
        readiness.report(
            "workshop-moon-stream",
            moon.streamer.unsettled_count() as u32,
        );
    }
}

/// Stream the textured moon surface (WI 775): advance the WI 764 CDLOD streamer with the rover as the
/// LOD anchor. Runs only while a moon Test is active (the `MoonRender` resource exists).
pub(super) fn moon_stream(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut moon: ResMut<MoonRender>,
    world: Res<WorkshopWorld>,
) {
    let Some(rs) = &world.rover else {
        return;
    };
    let anchor_body = moon.patch.local_to_world(rs.rover.body.position);
    {
        let MoonRender {
            field,
            streamer,
            material,
            ..
        } = &mut *moon;
        surface_stream::stream(
            streamer,
            &mut commands,
            &mut meshes,
            field,
            anchor_body,
            material,
        );
    }
    // Release the load gate (WI 777) once the near ground is resident: all pending builds drained with
    // at least one chunk up, or a safety timeout (~15 s at 60 fps) so it never hangs.
    if moon.loading {
        moon.load_frames += 1;
        let ready = moon.streamer.pending_count() == 0 && moon.streamer.live_count() > 0;
        if ready || moon.load_frames > 900 {
            moon.loading = false;
        }
    }
}

/// Position the streamed moon chunks in the rover-anchored render frame each frame (WI 775), so they
/// share the frame the rover meshes render in (rover at the render origin, world scrolling beneath).
pub(super) fn moon_reposition_chunks(
    moon: Res<MoonRender>,
    world: Res<WorkshopWorld>,
    mut chunks: Query<(&ChunkCenter, &mut Transform), With<StreamedChunk>>,
) {
    let Some(rs) = &world.rover else {
        return;
    };
    let anchor_world = moon.rover_world(rs.rover.body.position);
    surface_stream::reposition(moon.body_center, anchor_world, &mut chunks);
}

/// Whether a moon Test is active (its render state exists).
pub(super) fn moon_active(moon: Option<Res<MoonRender>>) -> bool {
    moon.is_some()
}
