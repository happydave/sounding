//! The workshop's Build ↔ Test state and its toggle.

use bevy::prelude::*;

use crate::gamepad::GamepadMap;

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
