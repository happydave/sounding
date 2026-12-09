use super::*;
use bevy::tasks::TaskPool;
use sounding_sim::bodygen::{generate, Archetype};
use sounding_sim::surface_mesh::build_chunk;

#[test]
fn unsettled_counts_in_flight_ready_and_missing_work() {
    let field = SurfaceField::from_asset(&generate(7, Archetype::Moon));
    let node = QuadNode::roots()[0];
    let mut streamer = ChunkStreamer::default();
    assert_eq!(streamer.unsettled_count(), 0);
    streamer.meshing.insert(
        node,
        AsyncComputeTaskPool::get_or_init(TaskPool::default).spawn(std::future::pending()),
    );
    streamer.ready.push((node, build_chunk(&field, node, 2)));
    streamer.missing = 4;
    assert_eq!(streamer.unsettled_count(), 6);
}
