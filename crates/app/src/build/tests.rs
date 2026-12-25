use super::*;

/// The shipped groups (5, 6, 5, 7, 4 entries) split after the third: 19 against 13. The split after the second ties
/// at 19 and loses to the left-heavy rule.
#[test]
fn the_shipped_groups_split_after_the_third() {
    assert_eq!(palette_column_split(&[5, 6, 5, 7, 4]), 3);
}

/// The split weighs groups, not counts them: one heavy group first goes left alone (11 against 4).
#[test]
fn a_heavy_first_group_goes_left_alone() {
    assert_eq!(palette_column_split(&[10, 1, 1]), 1);
}

/// Headers count: 4, 1, 1, 1, 1, 1, 1 splits after the third (9 against 8); by entries alone it would split after the
/// second (5 against 5).
#[test]
fn a_header_weighs_one_entry() {
    assert_eq!(palette_column_split(&[4, 1, 1, 1, 1, 1, 1]), 3);
}

/// One group stays whole in the left column; no groups split nowhere.
#[test]
fn a_single_group_stays_whole() {
    assert_eq!(palette_column_split(&[7]), 1);
    assert_eq!(palette_column_split(&[]), 0);
}

/// The palette driven by injected input (WI 3005): the dev drain writes the window events
/// picking reads, and the palette runs on `ui_widgets::Button`, `Hovered` and `Pressed`.
mod scripted_input {
    use super::*;
    use crate::craft_library::CraftLibraryModal;
    use crate::input_inject::{add_input_drain, InputCommand};
    use crate::ui_layout::{headless_ui_app, rect};
    use std::sync::mpsc::{self, Sender};

    fn palette_app() -> (App, Sender<InputCommand>) {
        let mut app = headless_ui_app(1280, 720);
        let (tx, rx) = mpsc::channel();
        add_input_drain(&mut app, rx);
        app.init_resource::<EditorState>()
            .init_resource::<CraftLibraryModal>()
            .init_resource::<PointerOnPalette>()
            .add_systems(Startup, |mut commands: Commands| {
                spawn_palette(&mut commands, PALETTE_TOP);
            })
            .add_systems(
                Update,
                (
                    track_pointer_over_palette,
                    palette_click,
                    update_palette_highlight,
                )
                    .chain(),
            );
        for _ in 0..3 {
            app.update();
        }
        (app, tx)
    }

    /// The first two entries not active in the editor, with their centres in window pixels.
    fn two_inactive(app: &mut App) -> [(Entity, PaletteEntry, Vec2); 2] {
        let world = app.world_mut();
        let buttons: Vec<(Entity, PaletteEntry)> = world
            .query::<(Entity, &PaletteButton)>()
            .iter(world)
            .map(|(e, b)| (e, b.0))
            .collect();
        let editor = app.world().resource::<EditorState>();
        let inactive: Vec<(Entity, PaletteEntry)> = buttons
            .into_iter()
            .filter(|(_, entry)| !entry.is_active(editor))
            .take(2)
            .collect();
        assert_eq!(inactive.len(), 2, "two inactive entries");
        [0, 1].map(|i| {
            let (e, entry) = inactive[i];
            (e, entry, rect(app, e).center())
        })
    }

    fn colour(app: &App, e: Entity) -> Color {
        app.world().get::<BackgroundColor>(e).expect("a button").0
    }

    fn over_palette(app: &App) -> bool {
        app.world().resource::<PointerOnPalette>().0
    }

    /// Which entries the editor holds active, in palette order.
    fn active_entries(app: &App) -> Vec<bool> {
        let editor = app.world().resource::<EditorState>();
        PALETTE_GROUPS
            .iter()
            .flat_map(|(_, entries)| entries.iter())
            .map(|entry| entry.is_active(editor))
            .collect()
    }

    #[test]
    fn a_scripted_click_selects_the_entry_and_hover_follows_the_cursor() {
        let (mut app, tx) = palette_app();
        let [(a, entry_a, at_a), (b, entry_b, at_b)] = two_inactive(&mut app);

        tx.send(InputCommand::Click {
            x: at_a.x,
            y: at_a.y,
            button: None,
        })
        .unwrap();
        app.update();
        assert!(
            app.world()
                .resource::<ButtonInput<MouseButton>>()
                .just_pressed(MouseButton::Left),
            "the press frame"
        );
        assert!(
            entry_a.is_active(app.world().resource::<EditorState>()),
            "the clicked entry is selected on the press frame"
        );
        assert!(
            over_palette(&app),
            "the build click guard holds on the press frame"
        );
        assert_eq!(colour(&app, a), PALETTE_ACTIVE);

        tx.send(InputCommand::CursorMove {
            x: at_b.x,
            y: at_b.y,
        })
        .unwrap();
        app.update();
        app.update();
        assert!(!entry_b.is_active(app.world().resource::<EditorState>()));
        assert_eq!(colour(&app, b), PALETTE_HOVER, "the entry under the cursor");
        assert_eq!(colour(&app, a), PALETTE_ACTIVE, "the selected entry stays");
        assert!(over_palette(&app));

        tx.send(InputCommand::CursorMove { x: 900.0, y: 400.0 })
            .unwrap();
        app.update();
        app.update();
        assert!(!over_palette(&app), "off the palette");
        assert_eq!(colour(&app, b), PALETTE_IDLE);
    }

    #[test]
    fn a_click_off_the_palette_or_under_the_modal_selects_nothing() {
        let (mut app, tx) = palette_app();
        let [_, (b, entry_b, at_b)] = two_inactive(&mut app);
        let before = active_entries(&app);
        assert!(before.contains(&true), "some entry starts active");

        tx.send(InputCommand::Click {
            x: 900.0,
            y: 400.0,
            button: None,
        })
        .unwrap();
        app.update();
        assert!(app
            .world()
            .resource::<ButtonInput<MouseButton>>()
            .just_pressed(MouseButton::Left));
        assert!(!over_palette(&app));
        assert_eq!(active_entries(&app), before, "a click off the palette");
        app.update();

        *app.world_mut().resource_mut::<CraftLibraryModal>() = CraftLibraryModal::Naming {
            buffer: String::new(),
            rejected: false,
        };
        tx.send(InputCommand::Click {
            x: at_b.x,
            y: at_b.y,
            button: None,
        })
        .unwrap();
        app.update();
        assert!(app
            .world()
            .resource::<ButtonInput<MouseButton>>()
            .just_pressed(MouseButton::Left));
        assert!(
            !entry_b.is_active(app.world().resource::<EditorState>()),
            "the modal owns input"
        );
        assert_eq!(
            colour(&app, b),
            PALETTE_IDLE,
            "a pressed entry that is not selected shows no hover"
        );
    }
}
