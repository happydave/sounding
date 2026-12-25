//! The palette's two pages in the workshop, and the page of vehicle parts (WI 3632).

use bevy::picking::hover::Hovered;
use bevy::prelude::*;
use bevy::ui::Pressed;

use sounding_sim::vehicle::catalogue::{CatalogueEntry, VehicleCatalogue};
use sounding_sim::vehicle::VehiclePart;

use crate::build::{
    palette_background, palette_column, palette_panel, spawn_palette, spawn_palette_button,
    spawn_palette_header, PALETTE_LABEL, PALETTE_TOP,
};
use crate::craft_library::CraftLibraryModal;
use crate::editor::{EditorState, OrbitCam};
use crate::vehicle_render::VehicleParts;

use super::vehicle_build::VehicleTool;

/// A page's distance from the window's top edge: the tabs are above it.
const PAGE_TOP: f32 = PALETTE_TOP + 44.0;

/// The label of an entry that has nowhere to go now.
const DIMMED: Color = Color::srgb(0.45, 0.47, 0.51);

/// A page of the palette: the vehicle parts, or the cells and what goes on them.
#[derive(Component)]
pub(super) struct Page {
    vehicle: bool,
}

/// The page of vehicle parts, and the entries it was made from.
#[derive(Component)]
pub(super) struct PartsPage(Vec<String>);

/// What a click on one of these buttons does.
#[derive(Component, Clone, Debug, PartialEq)]
pub(super) enum VehicleButton {
    /// Opens the page of vehicle parts, or the other.
    Open { vehicle: bool },
    /// Picks the part with this catalogue name.
    Pick(String),
    /// Fills both sides, or one.
    BothSides,
}

/// Spawns the tabs and the page of cells. The page of parts needs the catalogue, which Build can be
/// entered before.
pub(super) fn spawn_pages(commands: &mut Commands) {
    commands
        .spawn(palette_panel(PALETTE_TOP))
        .with_children(|tabs| {
            // Nothing to see: it makes the space down to the page part of the palette, so that a click
            // there does not build. It ends inside the page, as neither would have a shared edge.
            tabs.spawn(Node {
                position_type: PositionType::Absolute,
                top: Val::Px(0.0),
                left: Val::Px(0.0),
                right: Val::Px(0.0),
                height: Val::Px(PAGE_TOP - PALETTE_TOP + 1.0),
                ..default()
            });
            for (label, vehicle) in [("Blocks", false), ("Vehicle", true)] {
                tabs.spawn(palette_column()).with_children(|tab| {
                    spawn_palette_button(tab, label, None, VehicleButton::Open { vehicle });
                });
            }
        });
    let cells = spawn_palette(commands, PAGE_TOP);
    commands.entity(cells).insert(Page { vehicle: false });
}

/// The entries as the page lists them: the roots, then the rest by display name.
fn listed(catalogue: &VehicleCatalogue) -> (Vec<&CatalogueEntry>, Vec<&CatalogueEntry>) {
    let by_name = |a: &&CatalogueEntry, b: &&CatalogueEntry| a.display_name.cmp(&b.display_name);
    let entries = catalogue.entries().iter();
    let (mut roots, mut rest): (Vec<_>, Vec<_>) = entries.partition(|e| e.fits.is_none());
    roots.sort_by(by_name);
    rest.sort_by(by_name);
    (roots, rest)
}

/// Makes the page of vehicle parts when there is none, and again when the catalogue has changed.
pub(super) fn sync_parts_page(
    mut commands: Commands,
    parts: Res<VehicleParts>,
    page: Query<(Entity, &PartsPage)>,
) {
    let names = || parts.catalogue.entries().iter().map(|e| &e.name);
    if page.iter().any(|(_, made)| made.0.iter().eq(names())) {
        return;
    }
    for (e, _) in &page {
        commands.entity(e).despawn();
    }
    let (roots, rest) = listed(&parts.catalogue);
    let pick = |column: &mut ChildSpawnerCommands, e: &CatalogueEntry| {
        let does = VehicleButton::Pick(e.name.clone());
        spawn_palette_button(column, &e.display_name, None, does);
    };
    // Two columns of the same height: headers and the switch are rows too.
    let rows = roots.len() + rest.len() + 3;
    let (first, second) = rest.split_at(
        rows.div_ceil(2)
            .saturating_sub(roots.len() + 2)
            .min(rest.len()),
    );
    commands
        .spawn((
            palette_panel(PAGE_TOP),
            Page { vehicle: true },
            PartsPage(names().cloned().collect()),
        ))
        .with_children(|page| {
            page.spawn(palette_column()).with_children(|column| {
                if roots.is_empty() {
                    spawn_palette_header(column, "NO CATALOGUE OF PARTS");
                    return;
                }
                spawn_palette_header(column, "START WITH");
                roots.iter().for_each(|e| pick(column, e));
                spawn_palette_header(column, "THEN ADD");
                first.iter().for_each(|e| pick(column, e));
            });
            page.spawn(palette_column()).with_children(|column| {
                second.iter().for_each(|e| pick(column, e));
                if !roots.is_empty() {
                    spawn_palette_button(column, "", None, VehicleButton::BothSides);
                }
            });
        });
}

/// Shows the open page and hides the other.
pub(super) fn show_page(tool: Res<VehicleTool>, mut pages: Query<(&Page, &mut Node)>) {
    for (page, mut node) in &mut pages {
        let display = if page.vehicle == tool.open {
            Display::Flex
        } else {
            Display::None
        };
        if node.display != display {
            node.display = display;
        }
    }
}

/// Does what a clicked button says, and turns both sides on or off with `Y`.
#[allow(clippy::too_many_arguments)]
pub(super) fn vehicle_page_input(
    clicked: Query<&VehicleButton, Added<Pressed>>,
    keys: Res<ButtonInput<KeyCode>>,
    modal: Res<CraftLibraryModal>,
    editor: Res<EditorState>,
    parts: Res<VehicleParts>,
    mut tool: ResMut<VehicleTool>,
    mut cam: ResMut<OrbitCam>,
) {
    // The library owns input while it is open.
    if modal.is_open() {
        return;
    }
    if tool.open && keys.just_pressed(KeyCode::KeyY) {
        tool.both_sides = !tool.both_sides;
    }
    for button in &clicked {
        match button {
            VehicleButton::Open { vehicle } => tool.open = *vehicle,
            VehicleButton::Pick(name) => {
                tool.pick(name, &parts.catalogue, &editor.craft, &mut cam);
            }
            VehicleButton::BothSides => tool.both_sides = !tool.both_sides,
        }
    }
}

/// Highlights what is open, picked and on, dims the parts with nowhere to go, and says whether both
/// sides are filled.
#[allow(clippy::type_complexity)]
pub(super) fn update_vehicle_page(
    editor: Res<EditorState>,
    parts: Res<VehicleParts>,
    tool: Res<VehicleTool>,
    mut buttons: Query<(
        Ref<VehicleButton>,
        &Hovered,
        Has<Pressed>,
        &mut BackgroundColor,
        &Children,
    )>,
    mut labels: Query<(&mut Text, &mut TextColor)>,
    mut seen: Local<Option<Vec<VehiclePart>>>,
) {
    let craft = &editor.craft;
    let changed = seen.as_ref() != Some(&craft.vehicle_parts);
    for (button, hovered, pressed, mut background, children) in &mut buttons {
        let active = match &*button {
            VehicleButton::Open { vehicle } => tool.open == *vehicle,
            VehicleButton::Pick(name) => tool.chosen.as_ref() == Some(name),
            VehicleButton::BothSides => tool.both_sides,
        };
        *background = palette_background(active, hovered.get(), pressed);
        let Some(&label) = children.last() else {
            continue;
        };
        let Ok((mut text, mut colour)) = labels.get_mut(label) else {
            continue;
        };
        match &*button {
            VehicleButton::Pick(name) if changed || button.is_added() => {
                let nowhere = parts.catalogue.places(craft, name).is_empty();
                colour.0 = if nowhere { DIMMED } else { PALETTE_LABEL };
            }
            VehicleButton::BothSides => {
                let says = if active { "on" } else { "off" };
                let says = format!("both sides: {says} [Y]");
                if text.0 != says {
                    text.0 = says;
                }
            }
            _ => {}
        }
    }
    if changed {
        *seen = Some(craft.vehicle_parts.clone());
    }
}

#[cfg(test)]
mod tests;
