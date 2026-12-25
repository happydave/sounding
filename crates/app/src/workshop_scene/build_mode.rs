//! Build mode's enter system, HUD and craft meshes.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::vehicle::catalogue::VehicleCatalogue;
use sounding_sim::voxel::VoxelCraft;

use crate::build::{self, BuildEntity, BuildHud, BuildMesh};
use crate::editor::{material_label, Brush, EditorState};
use crate::gamepad::GamepadMap;
use crate::parts::{
    device_face_normal, device_part_name, part_build_pose, part_face_normal, part_glb_scale,
    part_kind_name, spawn_part_mesh, REFERENCE_CELL,
};
use crate::vehicle_render::VehicleParts;
use crate::voxel_skin::{panel_render_pieces, pbr_material, skin_submeshes, VoxelSkin};

use super::mode::TestRefused;
use super::vehicle_build::{VehicleAim, VehicleTool};
use super::vehicle_page::spawn_pages;

/// The help line on the palette's page of cells.
const CELLS_HELP: &str = "left-click place · right-click remove · middle-drag orbit · scroll zoom · pad: right-stick orbit / bumpers zoom · Tab material · X rotate shape · H solid/shell fill · T panel mode (thin plates on faces) · K save vehicle · O load vehicle · P pause · Enter → TEST (4 wheels → drive it)";

/// The help line on its page of vehicle parts.
const VEHICLE_HELP: &str = "pick a part on the left (again to put it down) · left-click place it · right-click remove the part under the pointer and what is on it · Y both sides · middle-drag orbit · scroll zoom · K save vehicle · O load vehicle · P pause · Enter → TEST (it needs wheels)";

#[derive(Component)]
pub(super) struct BuildHelp;

pub(super) fn enter_build(mut commands: Commands) {
    // The editor's orbit camera (positioned each frame by `orbit_camera`). An ambient term on the
    // camera (Bevy 0.18 makes AmbientLight per-camera) fills shadowed faces of the solid build mesh.
    commands.spawn((
        Camera3d::default(),
        Transform::default(),
        AmbientLight {
            brightness: 250.0,
            ..default()
        },
        BuildEntity,
    ));
    // A sun so the solid (PBR) build meshes are lit.
    commands.spawn((
        DirectionalLight {
            illuminance: 8_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(6.0, 14.0, 8.0).looking_at(Vec3::ZERO, Vec3::Y),
        BuildEntity,
    ));
    // Status HUD moved to the top-right (WI 613) to clear the left-edge palette.
    commands.spawn((
        Text::new("workshop · BUILD"),
        TextFont {
            font_size: FontSize::Px(18.0),
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.95, 1.0)),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            right: Val::Px(12.0),
            ..default()
        },
        BuildHud,
        BuildEntity,
    ));
    commands.spawn((
        Text::new(CELLS_HELP),
        BuildHelp,
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.7, 0.75, 0.8)),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(10.0),
            left: Val::Px(12.0),
            right: Val::Px(12.0),
            ..default()
        },
        build::BUILD_HELP_Z,
        BuildEntity,
    ));
    spawn_pages(&mut commands);
    // The craft-library modal overlay (WI 675), hidden until K/O opens it. Tagged so it
    // tears down when leaving Build.
    let overlay = crate::craft_library::spawn_craft_library_overlay(&mut commands);
    commands.entity(overlay).insert(BuildEntity);
}

/// Gives the help line of the palette's open page.
pub(super) fn update_build_help(
    tool: Res<VehicleTool>,
    mut help: Query<&mut Text, With<BuildHelp>>,
) {
    let says = if tool.open { VEHICLE_HELP } else { CELLS_HELP };
    for mut text in &mut help {
        if text.0 != says {
            text.0 = says.into();
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn update_build_hud(
    editor: Res<EditorState>,
    tool: Res<VehicleTool>,
    aim: Res<VehicleAim>,
    parts: Res<VehicleParts>,
    refused: Res<TestRefused>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    mut hud: Query<&mut Text, With<BuildHud>>,
) {
    if let Ok(mut text) = hud.single_mut() {
        let mass = editor
            .craft
            .mass_properties()
            .map(|mp| mp.mass)
            .unwrap_or(0.0);
        let brush = match editor.brush {
            Brush::Voxel => format!("voxel ({})", material_label(editor.material)),
            other => other.label().to_string(),
        };
        let m = editor.motor.spec();
        // Controller indicator (WI 617): confirms a pad is detected; input is additive over kb/mouse.
        let pad = if pad_map.sample(&gamepads).connected {
            "\ngamepad: connected"
        } else {
            ""
        };
        let refused = if refused.0 {
            "\ncannot be driven: it has no wheels"
        } else {
            ""
        };
        if tool.open {
            let lines = vehicle_lines(&editor.craft, &tool, &aim, &parts.catalogue);
            text.0 = format!("workshop · BUILD\n{lines}\nmass:    {mass:.0} kg{pad}{refused}");
            return;
        }
        // Place-mode line (WI 826): the same panel-mode read-out the harbor Build
        // shows, so the shared editor's `T` toggle is visible here too.
        let mode = if editor.panel_mode {
            "PANEL (thin)"
        } else {
            "solid"
        };
        let vehicle = vehicle_line(&editor.craft);
        // Shape read-out (WI 833): form · orientation (auto = context default) · fill.
        let shape = crate::editor::shape_hud_label(&editor);
        text.0 = format!(
            "workshop · BUILD\nbrush:   {brush}\nshape:   {shape}\nplace:   {mode} [T]\nvoxels:  {}\npanels:  {}\ndevices: {}\nwheels:  {}{vehicle}\nmass:    {mass:.0} kg\nmotor:   {} ({:.0} N·m, top {:.0}) [M]{pad}{refused}",
            editor.craft.voxels.len(),
            editor.craft.face_panels.len(),
            editor.craft.devices.len(),
            editor.craft.parts.len(),
            editor.motor.label(),
            m.max_torque,
            m.top_speed,
        );
    }
}

/// The read-out's line for the craft's vehicle parts, if it has any (WI 3631).
pub(super) fn vehicle_line(craft: &VoxelCraft) -> String {
    let parts = &craft.vehicle_parts;
    if parts.is_empty() {
        return String::new();
    }
    let wheels = parts.iter().filter(|p| p.is_wheel()).count();
    format!("\nvehicle: {} parts, {wheels} wheels", parts.len())
}

/// The read-out's lines on the page of vehicle parts, down to the count of parts (WI 3632).
fn vehicle_lines(
    craft: &VoxelCraft,
    tool: &VehicleTool,
    aim: &VehicleAim,
    catalogue: &VehicleCatalogue,
) -> String {
    let shown = |name: &str| {
        let entry = catalogue.entry(name);
        entry.map_or_else(|| name.to_owned(), |e| e.display_name.clone())
    };
    let part = match (tool.chosen.as_deref(), aim.places.len()) {
        (None, _) => "none picked".to_owned(),
        (Some(name), 0) if craft.vehicle_root().is_none() => {
            let roots = catalogue.entries().iter().filter(|e| e.fits.is_none());
            let roots: Vec<&str> = roots.map(|e| e.display_name.as_str()).collect();
            format!("{}: start with {}", shown(name), roots.join(" or "))
        }
        (Some(name), 0) => format!("{}: no place is free", shown(name)),
        (Some(name), 1) => format!("{}: 1 place is free", shown(name)),
        (Some(name), n) => format!("{}: {n} places are free", shown(name)),
    };
    let sides = if tool.both_sides { "both" } else { "one" };
    let under = aim.under.and_then(|id| craft.vehicle_part(id));
    let under = under.map_or_else(String::new, |p| {
        match craft.vehicle_subtree(p.id).len() - 1 {
            0 => shown(&p.name),
            n => format!("{} and {n} on it", shown(&p.name)),
        }
    });
    let wheels = craft.vehicle_parts.iter().filter(|p| p.is_wheel()).count();
    let count = craft.vehicle_parts.len();
    format!(
        "part:    {part}\nsides:   {sides} [Y]\nremove:  {under}\nvehicle: {count} parts, {wheels} wheels"
    )
}

/// Rebuilds the **solid** Build meshes when the lattice changes (WI 612): the hull via the skin
/// pipeline (the same one the rocket Test uses), devices as small cubes, wheel parts as cylinders.
/// Replaces the old wireframe-cuboid gizmos; overlays (CoM / axes / cursor) stay gizmos.
pub(super) fn sync_build_meshes(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    editor: Res<EditorState>,
    existing: Query<Entity, With<BuildMesh>>,
) {
    // Rebuild on edit, and whenever the meshes are missing (e.g. after re-entering Build).
    let c = &editor.craft;
    let none_to_draw = c.voxels.is_empty()
        && c.face_panels.is_empty()
        && c.devices.is_empty()
        && c.parts.is_empty();
    if !editor.is_changed() && (none_to_draw || !existing.is_empty()) {
        return;
    }
    for e in &existing {
        commands.entity(e).despawn();
    }

    let s = editor.craft.cell_size as f32;
    // Solid hull from the voxels, one sub-mesh per material so each renders with its own appearance
    // (WI 614; same skin + PBR pipeline as the rocket Test).
    for (material, mesh) in skin_submeshes(&editor.craft, VoxelSkin::Hull) {
        let hull = pbr_material(material, &asset_server, &mut materials);
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(hull),
            Transform::default(),
            BuildMesh,
            BuildEntity,
        ));
    }
    // Face panels render from their records through the shared seam — plates + trim
    // (WI 825): a plate boat opened in the workshop shows its hull.
    for (mesh, mat) in
        panel_render_pieces(&editor.craft, &asset_server, &mut materials, &mut meshes)
    {
        commands.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(mat),
            Transform::default(),
            BuildMesh,
            BuildEntity,
        ));
    }
    // Devices render as their mechanical-kit mesh (motor/battery/fuel-tank/…, WI 653) at the cell
    // centre; a device kind with no mapped part falls back to an orange cube.
    let dev_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.55, 0.0),
        perceptual_roughness: 0.8,
        ..default()
    });
    for d in &editor.craft.devices {
        let c = ((d.cell.as_dvec3() + DVec3::splat(0.5)) * editor.craft.cell_size).as_vec3();
        if let Some(name) = device_part_name(d.kind) {
            // The device sits on an exposed face of its chassis cell, protruding outward (WI 655), so
            // it reads as mounted on the block instead of buried in it.
            let normal = device_face_normal(&editor.craft, d.cell);
            let anchor = c + normal * (s * 0.5);
            let rot = Quat::from_rotation_arc(Vec3::Y, normal);
            let e = spawn_part_mesh(
                &mut commands,
                &asset_server,
                name,
                (editor.craft.cell_size / REFERENCE_CELL) as f32,
                anchor,
                rot,
            );
            commands.entity(e).insert((BuildMesh, BuildEntity));
        } else {
            let m = meshes.add(Mesh::from(Cuboid::new(s * 0.55, s * 0.55, s * 0.55)));
            commands.spawn((
                Mesh3d(m),
                MeshMaterial3d(dev_mat.clone()),
                Transform::from_translation(c),
                BuildMesh,
                BuildEntity,
            ));
        }
    }
    // Parts render as their mechanical-kit mesh, seated on the clicked chassis face and oriented to it
    // (WI 654): cosmetic parts/suspension sit on the face with +Y along the normal; wheel components
    // sit at the hub with their axle along the normal.
    for p in &editor.craft.parts {
        let normal = part_face_normal(&editor.craft, p.mount);
        let (t, r) = part_build_pose(p.kind, p.mount.as_vec3(), normal, s);
        let scale = part_glb_scale(p.kind, &editor.craft, p.mount, editor.craft.cell_size);
        let e = spawn_part_mesh(
            &mut commands,
            &asset_server,
            part_kind_name(p.kind),
            scale,
            t,
            r,
        );
        commands.entity(e).insert((BuildMesh, BuildEntity));
    }
}
