use super::*;
use bevy::tasks::TaskPool;
use sounding_sim::bodygen::{generate, Archetype};

/// A chunk build that never finishes, so it stays in flight.
fn in_flight() -> Task<ChunkMesh> {
    AsyncComputeTaskPool::get_or_init(TaskPool::default).spawn(std::future::pending())
}

#[test]
fn unsettled_counts_in_flight_ready_and_missing_work() {
    let field = SurfaceField::from_asset(&generate(7, Archetype::Moon));
    let node = QuadNode::roots()[0];
    let mut streamer = ChunkStreamer::default();
    assert_eq!(streamer.unsettled_count(), 0);
    streamer.meshing.insert(node, in_flight());
    assert_eq!(streamer.unsettled_count(), 1);
    streamer.ready.push((node, build_chunk(&field, node, 2)));
    assert_eq!(streamer.unsettled_count(), 2);
    streamer.missing = 3;
    assert_eq!(streamer.unsettled_count(), 5);
    // `pending_count` (the moon Test's load gate) stays in-flight + ready only.
    assert_eq!(streamer.pending_count(), 2);
}
