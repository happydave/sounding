//! The workshop's Build ↔ Test state and its toggle.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::rover::assemble_rover;
use sounding_sim::voxel::VoxelCraft;

use crate::craft_library::CurrentCraftName;
use crate::editor::{EditorState, OrbitCam};
use crate::gamepad::GamepadMap;

use super::camera::frame_build;
use super::ground::ROVER_GRAVITY;
use super::lattice::default_lattice;

/// Which half of the build-and-test loop is active.
#[derive(States, Default, Debug, Clone, PartialEq, Eq, Hash)]
pub(super) enum WorkshopMode {
    #[default]
    Build,
    Test,
}

/// The mode the workshop starts in: Test when the first argument after `workshop` is `test`
/// (`-- workshop test`), Build otherwise.
pub(super) fn start_mode(args: &[String]) -> WorkshopMode {
    let after = args.iter().skip_while(|a| *a != "workshop").nth(1);
    if after.map(String::as_str) == Some("test") {
        WorkshopMode::Test
    } else {
        WorkshopMode::Build
    }
}

/// Set when Test refuses the craft in Build, until it no longer would (WI 3632).
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct TestRefused(pub bool);

/// Whether Test refuses a craft: it has vehicle parts and no wheels to drive on. Any other craft without
/// wheels is flown.
pub(super) fn refuses(craft: &VoxelCraft) -> bool {
    !craft.vehicle_parts.is_empty() && assemble_rover(craft, DVec3::ZERO, ROVER_GRAVITY).is_none()
}

/// The mode the workshop starts in with this craft.
pub(super) fn opening_mode(args: &[String], craft: &VoxelCraft) -> (WorkshopMode, TestRefused) {
    match start_mode(args) {
        WorkshopMode::Test if refuses(craft) => (WorkshopMode::Build, TestRefused(true)),
        mode => (mode, TestRefused(false)),
    }
}

/// Forgets a refusal once the craft would no longer be refused.
pub(super) fn lift_refusal(editor: Res<EditorState>, mut refused: ResMut<TestRefused>) {
    if refused.0 && editor.is_changed() && !refuses(&editor.craft) {
        refused.0 = false;
    }
}

/// The craft named by `--craft <name>` after `workshop`, and the arguments without the two (WI 3631).
pub(super) fn take_craft(args: &[String]) -> Result<(Option<String>, Vec<String>), String> {
    let mut rest = args.to_vec();
    let scene = args.iter().take_while(|a| *a != "workshop").count();
    let option = args.iter().skip(scene).position(|a| a == "--craft");
    let Some(at) = option.map(|i| scene + i) else {
        return Ok((None, rest));
    };
    if at + 1 == args.len() {
        return Err("`--craft` needs the name of a craft".into());
    }
    let name = rest.drain(at..at + 2).nth(1);
    Ok((name, rest))
}

/// What Build opens with: the craft `--craft` names, with its name and the camera far enough back, or the
/// default flyable lattice (a control point + engine + battery + tank), which can be Tested at once.
pub(super) fn opening(
    craft: Option<&str>,
) -> Result<(CurrentCraftName, VoxelCraft, OrbitCam), String> {
    let mut cam = OrbitCam::default();
    let Some(arg) = craft else {
        return Ok((CurrentCraftName::default(), default_lattice(), cam));
    };
    let named = crate::harness_fixture::named_craft(arg);
    let (name, craft) = named.map_err(|e| format!("--craft `{arg}`: {e}"))?;
    frame_build(&mut cam, &craft);
    Ok((CurrentCraftName(name), craft, cam))
}

/// `Enter` toggles between Build and Test (from either mode), unless Test refuses the craft.
#[allow(clippy::too_many_arguments)]
pub(super) fn toggle_mode(
    keys: Res<ButtonInput<KeyCode>>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    state: Res<State<WorkshopMode>>,
    mut next: ResMut<NextState<WorkshopMode>>,
    editor: Res<EditorState>,
    mut refused: ResMut<TestRefused>,
    modal: Res<crate::craft_library::CraftLibraryModal>,
) {
    // Enter confirms in the library modal (WI 675), so it must not also flip Build/Test.
    if modal.is_open() {
        return;
    }
    let pad = pad_map.sample(&gamepads);
    if keys.just_pressed(KeyCode::Enter) {
        match state.get() {
            WorkshopMode::Build if refuses(&editor.craft) => refused.0 = true,
            WorkshopMode::Build => next.set(WorkshopMode::Test),
            WorkshopMode::Test => next.set(WorkshopMode::Build),
        }
    }
    // Gamepad Back returns to the workshop build view from Test (WI 617).
    if pad.back && *state.get() == WorkshopMode::Test {
        next.set(WorkshopMode::Build);
    }
}
