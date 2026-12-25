//! Test mode's enter and exit systems.

use bevy::camera::Exposure;
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::light::atmosphere::ScatteringMedium;
use bevy::light::light_consts::lux;
use bevy::light::{Atmosphere, AtmosphereEnvironmentMapLight};
use bevy::math::DVec3;
use bevy::pbr::AtmosphereSettings;
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;

use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::rover::assemble_rover;
use sounding_sim::voxel::PartKind;

use crate::editor::EditorState;
use crate::floating_origin::{AnchorCamera, WorldPlacement};
use crate::gamepad::ChaseLook;
use crate::overlay::{spawn_overlay, CockpitOverlay};
use crate::parts::{device_part_name, part_kind_name, spawn_part_mesh, REFERENCE_CELL};
use crate::replay::Replayable;
use crate::surface_stream::StreamedChunk;
use crate::voxel_skin::{panel_render_pieces, pbr_material, skin_submeshes, VoxelSkin};

use super::camera::{rocket_chase_offset, rover_chase_pose};
use super::ground::{build_test_ground, MoonMode, MoonRender, ROVER_GRAVITY, ROVER_TEST_RAMP};
use super::markers::{
    CraftMarker, FragmentMarker, RoverChassisMesh, RoverDeviceMesh, RoverObstacleMesh,
    RoverPartMesh, RoverRampMesh, RoverTestCam, RoverWheelMesh, TestEntity, TestHud,
};
use super::world::{Driven, WorkshopWorld};

#[allow(clippy::too_many_arguments)]
pub(super) fn enter_test(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut scattering: ResMut<Assets<ScatteringMedium>>,
    mut world: ResMut<WorkshopWorld>,
    editor: Res<EditorState>,
    moon_mode: Res<MoonMode>,
) {
    // Drive **what was built** if it is a rover (the build has wheel parts): assemble a rover and
    // run the rover Test path. On the flat pad this is rover-anchored gizmos + a fixed chase camera
    // (the proven `-- rover` rendering); on a moon (`-- workshop moon`, WI 775) it is the WI 764
    // streamer + a floating-origin chase camera. The rover-vs-rocket discriminator is `assemble_rover`
    // returning Some.
    if assemble_rover(&editor.craft, DVec3::ZERO, ROVER_GRAVITY).is_some() {
        // The Test ground: flat pad, or a generated moon `SurfacePatch` + its render state.
        let (ground, gravity, moon) = build_test_ground(&moon_mode, &mut materials);
        let asm = assemble_rover(&editor.craft, DVec3::ZERO, gravity)
            .expect("rover discriminator already matched");
        *world = WorkshopWorld::rover(asm, editor.craft.clone(), ground);
        // The rover renders **rover-anchored** (meshes at `local − body.position`, fixed chase camera)
        // in both modes; the moon streams textured chunks in that same anchor frame (WI 775), so the
        // camera + rover-mesh pipeline are unchanged. On the moon we only brighten the sun + add camera
        // ambient (airless: no atmosphere) and insert the render state.
        // On the moon: brighter sun + a low ambient (airless, no atmosphere), and **cast shadows** so
        // relief and the rover read against the surface (WI 776 — a shadowless flat grey looked like
        // void). Flat pad keeps its original lighting.
        let is_moon = moon.is_some();
        let (illum, ambient) = if is_moon {
            (14_000.0, 90.0)
        } else {
            (8_000.0, 0.0)
        };
        let radius = world.rover.as_ref().map_or(0.0, |rs| rs.view_radius);
        let (target, eye) = rover_chase_pose(radius, &ChaseLook::default());
        commands.spawn((
            Camera3d::default(),
            Transform::from_translation(eye).looking_at(target, Vec3::Y),
            AmbientLight {
                brightness: ambient,
                ..default()
            },
            RoverTestCam,
            TestEntity,
        ));
        commands.spawn((
            DirectionalLight {
                illuminance: illum,
                shadow_maps_enabled: is_moon,
                ..default()
            },
            Transform::from_xyz(6.0, 14.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
            TestEntity,
        ));
        if let Some(mr) = moon {
            commands.insert_resource(mr);
        }
        commands.spawn((
            Text::new("workshop · TEST (rover)"),
            TextFont {
                font_size: FontSize::Px(18.0),
                ..default()
            },
            TextColor(Color::srgb(0.9, 0.95, 1.0)),
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(10.0),
                left: Val::Px(12.0),
                ..default()
            },
            TestHud,
            TestEntity,
        ));
        commands.spawn((
            Text::new(
                "W/S drive · A/D steer · Space brake · pad: stick steer / triggers throttle / LB brake / right-stick look / Start pause / Back → BUILD · P pause · R replay [/] scrub · G cockpit · Backspace reset · Enter → BUILD",
            ),
            TextFont {
                font_size: FontSize::Px(14.0),
                ..default()
            },
            TextColor(Color::srgb(0.7, 0.75, 0.8)),
            Node {
                position_type: PositionType::Absolute,
                bottom: Val::Px(10.0),
                left: Val::Px(12.0),
                ..default()
            },
            TestEntity,
        ));
        // Cockpit overlay (WI 646), fresh each Test session; TestEntity-tagged so it is cleaned up on
        // exit (recursive despawn covers its panels). `G` toggles it.
        commands.insert_resource(CockpitOverlay::default());
        let overlay = spawn_overlay(&mut commands);
        commands.entity(overlay).insert(TestEntity);

        // Solid render (WI 608): chassis skin mesh + a tyre mesh per wheel + cosmetic part meshes,
        // all positioned each frame by `track_rover_meshes`. Replaces the gizmo cuboid + spheres.
        // Chassis skin, one sub-mesh per material (WI 614); all positioned by `track_rover_meshes`.
        for (material, mesh) in skin_submeshes(&editor.craft, VoxelSkin::Hull) {
            let chassis_mat = pbr_material(material, &asset_server, &mut materials);
            commands.spawn((
                Mesh3d(meshes.add(mesh)),
                MeshMaterial3d(chassis_mat),
                Transform::default(),
                RoverChassisMesh,
                Replayable,
                TestEntity,
            ));
        }
        // Chassis face panels — plates + trim from the shared seam (WI 825), tracked
        // with the chassis like any other chassis sub-mesh.
        for (mesh, mat) in
            panel_render_pieces(&editor.craft, &asset_server, &mut materials, &mut meshes)
        {
            commands.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(mat),
                Transform::default(),
                RoverChassisMesh,
                Replayable,
                TestEntity,
            ));
        }
        let tyre_mat = materials.add(StandardMaterial {
            base_color: Color::srgb(0.07, 0.07, 0.09),
            perceptual_roughness: 0.95,
            ..default()
        });
        if let Some(rs) = &world.rover {
            for (i, w) in rs.driven.iter().flat_map(Driven::plain_wheels) {
                let r = w.radius as f32;
                commands.spawn((
                    Mesh3d(meshes.add(Mesh::from(Cylinder::new(r, r * 0.5)))),
                    MeshMaterial3d(tyre_mat.clone()),
                    Transform::default(),
                    RoverWheelMesh(i, r),
                    Replayable,
                    TestEntity,
                ));
            }
            for (j, part) in rs.lattice.parts.iter().enumerate() {
                if matches!(part.kind, PartKind::Rim(_) | PartKind::Tire(_)) {
                    continue; // wheels are rendered by the dedicated slip-spoke wheel render
                }
                // Render the part as its mechanical-kit mesh (WI 654); `track_rover_meshes` poses it
                // each frame (the scale set here is preserved).
                let e = spawn_part_mesh(
                    &mut commands,
                    &asset_server,
                    part_kind_name(part.kind),
                    (rs.lattice.cell_size / REFERENCE_CELL) as f32,
                    Vec3::ZERO,
                    Quat::IDENTITY,
                );
                commands
                    .entity(e)
                    .insert((RoverPartMesh(j), Replayable, TestEntity));
            }
            // Devices that have a mesh (motor/battery/tank/…) render too (WI 655), posed each frame by
            // `track_device_meshes`; the scale set here is preserved.
            for (k, dev) in rs.lattice.devices.iter().enumerate() {
                if let Some(name) = device_part_name(dev.kind) {
                    let e = spawn_part_mesh(
                        &mut commands,
                        &asset_server,
                        name,
                        (rs.lattice.cell_size / REFERENCE_CELL) as f32,
                        Vec3::ZERO,
                        Quat::IDENTITY,
                    );
                    commands
                        .entity(e)
                        .insert((RoverDeviceMesh(k), Replayable, TestEntity));
                }
            }
            // Obstacles (WI 610): solid boxes to drive into.
            let obs_mat = materials.add(StandardMaterial {
                base_color: Color::srgb(0.42, 0.36, 0.30),
                perceptual_roughness: 1.0,
                ..default()
            });
            for (k, obs) in rs.obstacles.iter().enumerate() {
                let m = meshes.add(Mesh::from(Cuboid::new(
                    (obs.half.x * 2.0) as f32,
                    (obs.half.y * 2.0) as f32,
                    (obs.half.z * 2.0) as f32,
                )));
                commands.spawn((
                    Mesh3d(m),
                    MeshMaterial3d(obs_mat.clone()),
                    Transform::default(),
                    RoverObstacleMesh(k),
                    Replayable,
                    TestEntity,
                ));
            }
            // Test ramp (WI 630): a wedge to drive up and launch off the lip — flat pad only (the moon
            // has no ramp, WI 775).
            if rs.ground.flat().is_some() {
                let r = ROVER_TEST_RAMP;
                let slope_len = (r.run / r.angle.cos()) as f32;
                let ramp_mesh = meshes.add(Mesh::from(Cuboid::new(
                    (r.half_width * 2.0) as f32,
                    0.15,
                    slope_len,
                )));
                commands.spawn((
                    Mesh3d(ramp_mesh),
                    MeshMaterial3d(materials.add(StandardMaterial {
                        base_color: Color::srgb(0.50, 0.45, 0.30),
                        perceptual_roughness: 1.0,
                        ..default()
                    })),
                    Transform::default(),
                    RoverRampMesh,
                    Replayable,
                    TestEntity,
                ));
            }
        }
        return;
    }

    // Otherwise fly **what was built**: assemble the editor's lattice into a fresh craft on the
    // pad (WI 604). An empty/unassemblable build falls back to the default craft.
    *world = WorkshopWorld::from_lattice(&editor.craft);

    let ground =
        crate::ground::spawn_ground(&mut commands, &mut meshes, &mut materials, &asset_server);
    commands.entity(ground).insert(TestEntity); // so it's cleaned up on exit
    commands.spawn((
        DirectionalLight {
            illuminance: lux::RAW_SUNLIGHT,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_rotation(Quat::from_rotation_x(-0.5) * Quat::from_rotation_y(0.6)),
        TestEntity,
    ));
    commands.spawn((
        Text::new("workshop · TEST"),
        TextFont {
            font_size: FontSize::Px(18.0),
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.95, 1.0)),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
        TestHud,
        TestEntity,
    ));
    commands.spawn((
        Text::new(
            "Shift/Ctrl throttle · Z/X full/cut · WSAD QE attitude · T SAS  F off · pad: stick pitch-roll / bumpers yaw / triggers throttle / Y SAS / right-stick look / Start pause / Back → BUILD · ,/. warp · Backspace reset · Enter → BUILD",
        ),
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.7, 0.75, 0.8)),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
        TestEntity,
    ));

    let cam =
        world.focus() + rocket_chase_offset(world.view_radius, &ChaseLook::default()).as_dvec3();
    // No `Transform` on the atmosphere: Bevy then puts the planet centre `inner_radius` below
    // the render origin.
    commands.spawn((
        Atmosphere::earth(scattering.add(ScatteringMedium::default())),
        TestEntity,
    ));
    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(cam.as_vec3()).looking_at(world.focus().as_vec3(), Vec3::Y),
        AtmosphereSettings::default(),
        Exposure { ev100: 13.0 },
        Tonemapping::AcesFitted,
        Bloom::NATURAL,
        AtmosphereEnvironmentMapLight::default(),
        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, cam)),
        AnchorCamera,
        TestEntity,
    ));
}

#[allow(clippy::type_complexity)]
pub(super) fn exit_test(
    mut commands: Commands,
    q: Query<
        Entity,
        Or<(
            With<TestEntity>,
            With<CraftMarker>,
            With<FragmentMarker>,
            With<StreamedChunk>,
        )>,
    >,
) {
    // Also drops the moon render state (streamed chunks are despawned above via StreamedChunk, WI 775).
    commands.remove_resource::<MoonRender>();
    for e in &q {
        commands.entity(e).despawn();
    }
}
