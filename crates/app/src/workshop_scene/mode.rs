//! The workshop's Build ↔ Test state and its toggle.

use bevy::prelude::*;

use sounding_sim::voxel::VoxelCraft;

use crate::craft_library::CurrentCraftName;
use crate::editor::OrbitCam;
use crate::gamepad::GamepadMap;

use super::camera::frame_build;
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

/// `Enter` toggles between Build and Test (from either mode).
pub(super) fn toggle_mode(
    keys: Res<ButtonInput<KeyCode>>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    state: Res<State<WorkshopMode>>,
    mut next: ResMut<NextState<WorkshopMode>>,
    modal: Res<crate::craft_library::CraftLibraryModal>,
) {
    // Enter confirms in the library modal (WI 675), so it must not also flip Build/Test.
    if modal.is_open() {
        return;
    }
    let pad = pad_map.sample(&gamepads);
    if keys.just_pressed(KeyCode::Enter) {
        next.set(match state.get() {
            WorkshopMode::Build => WorkshopMode::Test,
            WorkshopMode::Test => WorkshopMode::Build,
        });
    }
    // Gamepad Back returns to the workshop build view from Test (WI 617).
    if pad.back && *state.get() == WorkshopMode::Test {
        next.set(WorkshopMode::Build);
    }
}
