//! Putting a vehicle together in Build with the mouse (WI 3632).
//!
//! [`VehicleTool`] is what the player has picked on the palette's vehicle page (`vehicle_page`).
//! [`aim`] works out each frame where the picked part could go, where a click would put it and which
//! part is under the pointer; [`click`] does it; [`draw_copy`] and [`draw_marks`] show it. Where a part
//! goes, and how it is turned, is the catalogue's to say.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::vehicle::catalogue::VehicleCatalogue;
use sounding_sim::vehicle::VehiclePart;
use sounding_sim::voxel::VoxelCraft;

use crate::build::BuildEntity;
use crate::craft_library::CraftLibraryModal;
use crate::editor::{ray_aabb, EditorState, HoverState, OrbitCam, PointerOnPalette};
use crate::vehicle_render::{VehicleCopy, VehicleDrawer, VehicleParts};

use super::camera::frame_build;
use super::lattice::default_lattice;

/// What the mouse does to the vehicle in Build. It outlasts a visit to Test.
#[derive(Resource)]
pub(super) struct VehicleTool {
    /// Whether the palette's vehicle page is open. The mouse then works on vehicle parts and not on cells.
    pub open: bool,
    /// The catalogue name of the part to place.
    pub chosen: Option<String>,
    /// Whether a click fills the point on the other side as well.
    pub both_sides: bool,
}

impl Default for VehicleTool {
    fn default() -> Self {
        Self {
            open: false,
            chosen: None,
            both_sides: true,
        }
    }
}

impl VehicleTool {
    /// Picks a part, or puts it down if it is the one picked. A root is far larger than what the camera
    /// starts in front of, so picking one that can go down moves the camera back.
    pub fn pick(
        &mut self,
        name: &str,
        catalogue: &VehicleCatalogue,
        craft: &VoxelCraft,
        cam: &mut OrbitCam,
    ) {
        if self.chosen.as_deref() == Some(name) {
            self.chosen = None;
            return;
        }
        self.chosen = Some(name.to_owned());
        let mut with_it = craft.clone();
        if put(catalogue, &mut with_it, name, None, false).is_ok() {
            frame_build(cam, &with_it);
        }
    }
}

/// The run condition of the systems that edit cells.
pub(super) fn cells_page(tool: Res<VehicleTool>) -> bool {
    !tool.open
}

/// The run condition of the systems that edit the vehicle.
pub(super) fn vehicle_page(tool: Res<VehicleTool>) -> bool {
    tool.open
}

/// Where the picked part could go and what is under the pointer.
#[derive(Resource, Default)]
#[cfg_attr(test, derive(Debug, PartialEq))]
pub(super) struct VehicleAim {
    /// The picked part at every place that is free for it.
    pub places: Vec<VehiclePart>,
    /// The parts a left click would add, the one aimed at first.
    pub filled: Vec<VehiclePart>,
    /// The part under the pointer, by id.
    pub under: Option<u32>,
}

/// Puts a part on the craft: on a point, or as the root. The craft the workshop opens with stands where
/// a vehicle goes, so a root takes its place.
fn put(
    catalogue: &VehicleCatalogue,
    craft: &mut VoxelCraft,
    name: &str,
    on: Option<(u32, &str)>,
    both_sides: bool,
) -> Result<Vec<u32>, String> {
    if *craft == default_lattice() {
        let mut empty = VoxelCraft::new(craft.cell_size);
        let added = catalogue.fit_sides(&mut empty, name, on, both_sides)?;
        *craft = empty;
        return Ok(added);
    }
    catalogue.fit_sides(craft, name, on, both_sides)
}

/// The point a part is on, as the catalogue's functions take it.
fn point(part: &VehiclePart) -> Option<(u32, &str)> {
    part.mounting.as_ref().map(|m| (m.on, m.point.as_str()))
}

/// The corners of the box, square to the craft's axes, that encloses a part.
fn enclosing(part: &VehiclePart) -> (DVec3, DVec3) {
    let empty = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    part.boxes.iter().fold(empty, |(low, high), b| {
        let (from, to) = (b.center - b.half_extents, b.center + b.half_extents);
        (low.min(from), high.max(to))
    })
}

/// A point's place in the window and its distance, or nothing if it is behind the camera.
fn on_screen(camera: &Camera, eye: &GlobalTransform, at: Vec3) -> Option<Vec3> {
    camera.world_to_viewport_with_depth(eye, at).ok()
}

/// The part whose middle is nearest the pointer on the screen, or the nearer to the camera of two as
/// near. `to_screen` is [`on_screen`].
fn nearest(
    parts: &[VehiclePart],
    pointer: Vec2,
    to_screen: impl Fn(Vec3) -> Option<Vec3>,
) -> Option<&VehiclePart> {
    let far = |part: &VehiclePart| {
        let (low, high) = enclosing(part);
        let at = to_screen(((low + high) / 2.0).as_vec3())?;
        Some((at.truncate().distance_squared(pointer), at.z))
    };
    let seen = parts.iter().filter_map(|p| Some((p, far(p)?)));
    seen.min_by(|(_, a), (_, b)| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)))
        .map(|(p, _)| p)
}

/// The part whose box the ray enters first.
fn under(craft: &VoxelCraft, ray: Ray3d) -> Option<u32> {
    let enters = |p: &VehiclePart| {
        let boxes = p.boxes.iter().filter_map(|b| {
            let (from, to) = (b.center - b.half_extents, b.center + b.half_extents);
            ray_aabb(ray.origin, *ray.direction, from.as_vec3(), to.as_vec3())
        });
        boxes.map(|(at, _)| at).min_by(f32::total_cmp)
    };
    let hits = craft
        .vehicle_parts
        .iter()
        .filter_map(|p| Some((p.id, enters(p)?)));
    hits.min_by(|(_, a), (_, b)| a.total_cmp(b))
        .map(|(id, _)| id)
}

/// Works out where the picked part could go, where a click would put it, and what is under the pointer.
#[allow(clippy::too_many_arguments)]
pub(super) fn aim(
    windows: Query<&Window>,
    cameras: Query<(&Camera, &GlobalTransform)>,
    editor: Res<EditorState>,
    parts: Res<VehicleParts>,
    tool: Res<VehicleTool>,
    on_palette: Res<PointerOnPalette>,
    modal: Res<CraftLibraryModal>,
    mut aim: ResMut<VehicleAim>,
) {
    let mut now = VehicleAim::default();
    let picked = tool.chosen.as_deref().filter(|_| tool.open);
    if let Some(name) = picked {
        now.places = parts.catalogue.places(&editor.craft, name);
    }
    let pointer = windows.single().ok().and_then(Window::cursor_position);
    let free = tool.open && !on_palette.0 && !modal.is_open();
    if let (true, Some(pointer), Ok((camera, eye))) = (free, pointer, cameras.single()) {
        let ray = camera.viewport_to_world(eye, pointer);
        now.under = ray.ok().and_then(|ray| under(&editor.craft, ray));
        let at = nearest(&now.places, pointer, |at| on_screen(camera, eye, at));
        if let (Some(name), Some(at)) = (picked, at) {
            // The vehicle alone says what goes where; the cells would only be copied.
            let mut vehicle = VoxelCraft::new(editor.craft.cell_size);
            vehicle
                .vehicle_parts
                .clone_from(&editor.craft.vehicle_parts);
            let catalogue = &parts.catalogue;
            let added = catalogue.fit_sides(&mut vehicle, name, point(at), tool.both_sides);
            let added = added.unwrap_or_default().into_iter();
            now.filled = added
                .filter_map(|id| vehicle.vehicle_part(id).cloned())
                .collect();
        }
    }
    *aim = now;
}

/// A left click puts the picked part where it is aimed; a right click removes the part under the pointer
/// and what is mounted on it.
pub(super) fn click(
    buttons: Res<ButtonInput<MouseButton>>,
    aim: Res<VehicleAim>,
    tool: Res<VehicleTool>,
    parts: Res<VehicleParts>,
    mut editor: ResMut<EditorState>,
) {
    if buttons.just_pressed(MouseButton::Left) {
        if let Some(at) = aim.filled.first() {
            let craft = &mut editor.craft;
            if let Err(e) = put(
                &parts.catalogue,
                craft,
                &at.name,
                point(at),
                tool.both_sides,
            ) {
                warn!("{e}");
            }
        }
    } else if buttons.just_pressed(MouseButton::Right) {
        if let Some(id) = aim.under {
            editor.craft.remove_vehicle_part(id);
        }
    }
}

/// Clears what the voxel page's hover left.
pub(super) fn clear_hover(mut hover: ResMut<HoverState>) {
    hover.0 = None;
}

/// Draws the parts a click would add, see-through, and again when they change.
pub(super) fn draw_copy(
    mut commands: Commands,
    mut drawer: VehicleDrawer,
    aim: Res<VehicleAim>,
    mut drawn: Local<Vec<VehiclePart>>,
    copy: Query<Entity, With<VehicleCopy>>,
) {
    if aim.filled == *drawn && copy.is_empty() == aim.filled.is_empty() {
        return;
    }
    for e in &copy {
        commands.entity(e).despawn();
    }
    drawn.clone_from(&aim.filled);
    if !aim.filled.is_empty() {
        drawer.draw_copy(&aim.filled, BuildEntity);
    }
}

/// The marks on the vehicle in Build. They show through what is in front of them.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub(super) struct VehicleMarks;

/// What a marked box says.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Mark {
    /// The picked part could go here.
    Free,
    /// A left click puts it here.
    Filled,
    /// A right click removes the part here.
    Under,
}

impl Mark {
    fn colour(self) -> Color {
        match self {
            Mark::Free => Color::srgba(0.35, 0.80, 1.0, 0.45),
            Mark::Filled => Color::srgb(0.55, 1.0, 0.65),
            Mark::Under => Color::srgb(1.0, 0.45, 0.30),
        }
    }
}

/// What is marked: each place for the picked part, then the part under the pointer.
fn marks<'a>(
    aim: &'a VehicleAim,
    craft: &'a VoxelCraft,
) -> impl Iterator<Item = (Mark, &'a VehiclePart)> {
    let places = aim.places.iter().map(|p| {
        let filled = aim.filled.iter().any(|f| f.mounting == p.mounting);
        (if filled { Mark::Filled } else { Mark::Free }, p)
    });
    let under = aim.under.and_then(|id| craft.vehicle_part(id));
    places.chain(under.map(|p| (Mark::Under, p)))
}

/// Draws a box round each marked part.
pub(super) fn draw_marks(
    mut gizmos: Gizmos<VehicleMarks>,
    aim: Res<VehicleAim>,
    editor: Res<EditorState>,
) {
    for (mark, part) in marks(&aim, &editor.craft) {
        let (low, high) = enclosing(part);
        let at = Transform::from_translation(((low + high) / 2.0).as_vec3())
            .with_scale((high - low).as_vec3());
        gizmos.cube(at, mark.colour());
    }
}

#[cfg(test)]
pub(super) mod tests;
