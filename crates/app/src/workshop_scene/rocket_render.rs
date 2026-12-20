//! The rocket Test's meshes.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::frame::{FrameId, WorldPos};

use crate::floating_origin::WorldPlacement;
use crate::voxel_skin::{panel_render_pieces, pbr_material, skin_submeshes, VoxelSkin};

use super::markers::{CraftMarker, FragmentMarker, TestEntity};
use super::world::{CraftState, WorkshopWorld};

/// Rebuilds the rendered craft/debris entities when the Test world changes (enter, fracture,
/// reset). Cheap: only on `dirty` frames.
pub(super) fn reconcile_meshes(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut world: ResMut<WorkshopWorld>,
    craft_q: Query<Entity, With<CraftMarker>>,
    frag_q: Query<Entity, With<FragmentMarker>>,
) {
    // The rover path renders with gizmos (`draw_rover`); no skin meshes to reconcile.
    if world.rover.is_some() {
        world.dirty = false;
        return;
    }
    if !world.dirty {
        return;
    }
    for e in &craft_q {
        commands.entity(e).despawn();
    }
    for e in &frag_q {
        commands.entity(e).despawn();
    }

    // One sub-mesh per material so the hull renders as the materials it's made of (WI 614).
    match world.state {
        CraftState::Intact => {
            let render = world.mesh_origin(&world.body, world.craft.dry_com);
            for (material, mesh) in skin_submeshes(&world.craft.voxels, VoxelSkin::Hull) {
                let mat = pbr_material(material, &asset_server, &mut materials);
                commands.spawn((
                    Mesh3d(meshes.add(mesh)),
                    MeshMaterial3d(mat),
                    Transform::default(),
                    WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, render)),
                    CraftMarker,
                    TestEntity,
                ));
            }
            // Face panels — plates + trim from the shared seam (WI 825).
            for (mesh, mat) in panel_render_pieces(
                &world.craft.voxels,
                &asset_server,
                &mut materials,
                &mut meshes,
            ) {
                commands.spawn((
                    Mesh3d(mesh),
                    MeshMaterial3d(mat),
                    Transform::default(),
                    WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, render)),
                    CraftMarker,
                    TestEntity,
                ));
            }
        }
        CraftState::Fractured => {
            for (i, (voxels, body)) in world.fragments.iter().enumerate() {
                let com = voxels
                    .mass_properties()
                    .map(|mp| mp.center_of_mass)
                    .unwrap_or(DVec3::ZERO);
                let render = world.mesh_origin(body, com);
                for (material, mesh) in skin_submeshes(voxels, VoxelSkin::Hull) {
                    let mat = pbr_material(material, &asset_server, &mut materials);
                    commands.spawn((
                        Mesh3d(meshes.add(mesh)),
                        MeshMaterial3d(mat),
                        Transform::default(),
                        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, render)),
                        FragmentMarker(i),
                        TestEntity,
                    ));
                }
                // Fragment panels: none today (plates are outside the breakage graph
                // until WI 828), but the site is seam-correct when they arrive.
                for (mesh, mat) in
                    panel_render_pieces(voxels, &asset_server, &mut materials, &mut meshes)
                {
                    commands.spawn((
                        Mesh3d(mesh),
                        MeshMaterial3d(mat),
                        Transform::default(),
                        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, render)),
                        FragmentMarker(i),
                        TestEntity,
                    ));
                }
            }
        }
    }
    world.dirty = false;
}

#[allow(clippy::type_complexity)]
pub(super) fn track_meshes(
    world: Res<WorkshopWorld>,
    mut sets: ParamSet<(
        Query<(&mut WorldPlacement, &mut Transform), With<CraftMarker>>,
        Query<(&FragmentMarker, &mut WorldPlacement, &mut Transform)>,
    )>,
) {
    if world.rover.is_some() {
        return; // rover meshes are gizmos, not tracked entities
    }
    match world.state {
        CraftState::Intact => {
            // Per-material sub-meshes (WI 614) all carry CraftMarker; place them together.
            for (mut wp, mut tf) in &mut sets.p0() {
                wp.0 = WorldPos::new(
                    FrameId::CENTRAL_BODY,
                    world.mesh_origin(&world.body, world.craft.dry_com),
                );
                tf.rotation = world.body.orientation.as_quat();
            }
        }
        CraftState::Fractured => {
            for (tag, mut wp, mut tf) in &mut sets.p1() {
                if let Some((voxels, body)) = world.fragments.get(tag.0) {
                    let com = voxels
                        .mass_properties()
                        .map(|mp| mp.center_of_mass)
                        .unwrap_or(DVec3::ZERO);
                    wp.0 = WorldPos::new(FrameId::CENTRAL_BODY, world.mesh_origin(body, com));
                    tf.rotation = body.orientation.as_quat();
                }
            }
        }
    }
}
