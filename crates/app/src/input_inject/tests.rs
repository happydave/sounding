use super::*;
use bevy::input::mouse::AccumulatedMouseScroll;
use std::sync::mpsc::{self, Sender};

/// A headless app with the real input plugin, a primary window, and the drain as
/// [`add_input_drain`] registers it — the shipped wiring, minus the HTTP thread.
fn test_app() -> (App, Sender<InputCommand>) {
    let (tx, rx) = mpsc::channel();
    let mut app = App::new();
    app.add_plugins(bevy::input::InputPlugin);
    add_input_drain(&mut app, rx);
    app.world_mut().spawn((Window::default(), PrimaryWindow));
    (app, tx)
}

#[test]
fn key_names_parse_and_unknown_is_an_error() {
    assert_eq!(parse_key("t").unwrap().0, KeyCode::KeyT);
    assert_eq!(parse_key("T").unwrap().0, KeyCode::KeyT, "case-insensitive");
    assert_eq!(parse_key("7").unwrap().0, KeyCode::Digit7);
    assert_eq!(parse_key("enter").unwrap(), (KeyCode::Enter, Key::Enter));
    assert_eq!(parse_key("space").unwrap().0, KeyCode::Space);
    assert_eq!(parse_key("f3").unwrap().0, KeyCode::F3);
    assert!(parse_key("hyperspace").is_err());
    assert!(parse_button("left").is_ok());
    assert!(parse_button("fourth").is_err());
    // validate() surfaces the same errors for the route's 400.
    assert!(validate(&InputCommand::Key {
        key: "enter".into(),
        action: KeyAction::Tap
    })
    .is_ok());
    assert!(validate(&InputCommand::Key {
        key: "hyperspace".into(),
        action: KeyAction::Tap
    })
    .is_err());
    assert!(validate(&InputCommand::Click {
        x: 1.0,
        y: 1.0,
        button: Some("fourth".into())
    })
    .is_err());
}

#[test]
fn command_json_round_trips_and_action_defaults_to_tap() {
    let cmds = vec![
        InputCommand::Key {
            key: "enter".into(),
            action: KeyAction::Tap,
        },
        InputCommand::CursorMove { x: 12.0, y: 34.0 },
        InputCommand::MouseButton {
            button: "left".into(),
            action: KeyAction::Press,
        },
        InputCommand::Click {
            x: 40.0,
            y: 300.0,
            button: None,
        },
        InputCommand::Scroll { lines: -2.0 },
    ];
    for c in cmds {
        let j = serde_json::to_string(&c).unwrap();
        assert_eq!(c, serde_json::from_str(&j).unwrap(), "{j}");
    }
    // Omitted action ⇒ tap (the common script form: {"key":{"key":"enter"}}).
    let c: InputCommand = serde_json::from_str(r#"{"key":{"key":"enter"}}"#).unwrap();
    assert_eq!(
        c,
        InputCommand::Key {
            key: "enter".into(),
            action: KeyAction::Tap
        }
    );
}

#[test]
fn tap_is_just_pressed_then_just_released_across_frames() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Key {
        key: "enter".into(),
        action: KeyAction::Tap,
    })
    .unwrap();
    app.update();
    let keys = app.world().resource::<ButtonInput<KeyCode>>();
    assert!(
        keys.just_pressed(KeyCode::Enter),
        "pressed on the tap frame"
    );
    app.update();
    let keys = app.world().resource::<ButtonInput<KeyCode>>();
    assert!(
        keys.just_released(KeyCode::Enter),
        "auto-released next frame"
    );
    app.update();
    let keys = app.world().resource::<ButtonInput<KeyCode>>();
    assert!(!keys.pressed(KeyCode::Enter));
}

#[test]
fn press_holds_until_release() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Key {
        key: "w".into(),
        action: KeyAction::Press,
    })
    .unwrap();
    app.update();
    app.update();
    assert!(
        app.world()
            .resource::<ButtonInput<KeyCode>>()
            .pressed(KeyCode::KeyW),
        "held across frames"
    );
    tx.send(InputCommand::Key {
        key: "w".into(),
        action: KeyAction::Release,
    })
    .unwrap();
    app.update();
    assert!(app
        .world()
        .resource::<ButtonInput<KeyCode>>()
        .just_released(KeyCode::KeyW));
}

#[test]
fn character_keys_carry_logical_text_for_the_name_prompt_path() {
    // The craft-library prompt reads logical `Key::Character` values from
    // `KeyboardInput` events (WI 675) — injected characters must feed it.
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Key {
        key: "k".into(),
        action: KeyAction::Tap,
    })
    .unwrap();
    app.update();
    let events = app.world().resource::<Messages<KeyboardInput>>();
    let pressed: Vec<&KeyboardInput> = events
        .iter_current_update_messages()
        .filter(|e| e.state == ButtonState::Pressed)
        .collect();
    assert_eq!(pressed.len(), 1);
    assert_eq!(pressed[0].logical_key, Key::Character("k".into()));
    assert_eq!(pressed[0].text.as_deref(), Some("k"));
    assert!(!pressed[0].repeat);
}

#[test]
fn click_moves_the_cursor_and_taps_the_button() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Click {
        x: 40.0,
        y: 300.0,
        button: None,
    })
    .unwrap();
    app.update();
    let window = app
        .world_mut()
        .query_filtered::<&Window, With<PrimaryWindow>>()
        .single(app.world())
        .unwrap();
    assert_eq!(window.cursor_position(), Some(Vec2::new(40.0, 300.0)));
    assert!(app
        .world()
        .resource::<ButtonInput<MouseButton>>()
        .just_pressed(MouseButton::Left));
    app.update();
    assert!(app
        .world()
        .resource::<ButtonInput<MouseButton>>()
        .just_released(MouseButton::Left));
}

#[test]
fn scroll_accumulates_wheel_lines() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Scroll { lines: -2.5 }).unwrap();
    app.update();
    let scroll = app.world().resource::<AccumulatedMouseScroll>();
    assert_eq!(scroll.delta.y, -2.5);
}

#[test]
fn same_batch_double_tap_does_not_collapse() {
    // Two taps of one key in a single drained batch: the pending release is
    // flushed between the presses, so both taps register.
    let (mut app, tx) = test_app();
    for _ in 0..2 {
        tx.send(InputCommand::Key {
            key: "t".into(),
            action: KeyAction::Tap,
        })
        .unwrap();
    }
    app.update();
    let events = app.world().resource::<Messages<KeyboardInput>>();
    let states: Vec<ButtonState> = events
        .iter_current_update_messages()
        .map(|e| e.state)
        .collect();
    assert_eq!(
        states,
        vec![
            ButtonState::Pressed,
            ButtonState::Released,
            ButtonState::Pressed
        ],
        "press / flushed release / press"
    );
    app.update();
    assert!(app
        .world()
        .resource::<ButtonInput<KeyCode>>()
        .just_released(KeyCode::KeyT));
}

#[test]
fn no_primary_window_drops_input_safely() {
    let (tx, rx) = mpsc::channel();
    let mut app = App::new();
    app.add_plugins(bevy::input::InputPlugin);
    add_input_drain(&mut app, rx);
    tx.send(InputCommand::Key {
        key: "enter".into(),
        action: KeyAction::Tap,
    })
    .unwrap();
    app.update(); // must not panic
    assert!(!app
        .world()
        .resource::<ButtonInput<KeyCode>>()
        .pressed(KeyCode::Enter));
}

/// The window events written in the current update, in order.
fn window_events(app: &App) -> Vec<WindowEvent> {
    app.world()
        .resource::<Messages<WindowEvent>>()
        .iter_current_update_messages()
        .cloned()
        .collect()
}

/// Picking reads only `WindowEvent`s, and places a press at the last cursor move: a click
/// writes the move, then the press, then the release in the next update.
#[test]
fn click_writes_the_window_events_picking_reads() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Click {
        x: 40.0,
        y: 300.0,
        button: None,
    })
    .unwrap();
    app.update();
    let window = app
        .world_mut()
        .query_filtered::<Entity, With<PrimaryWindow>>()
        .single(app.world())
        .unwrap();
    assert_eq!(
        window_events(&app),
        vec![
            WindowEvent::CursorMoved(CursorMoved {
                window,
                position: Vec2::new(40.0, 300.0),
                delta: None,
            }),
            WindowEvent::MouseButtonInput(MouseButtonInput {
                button: MouseButton::Left,
                state: ButtonState::Pressed,
                window,
            }),
        ]
    );
    let moved: Vec<&CursorMoved> = app
        .world()
        .resource::<Messages<CursorMoved>>()
        .iter_current_update_messages()
        .collect();
    assert_eq!(moved.len(), 1, "one CursorMoved beside the WindowEvent");
    app.update();
    assert_eq!(
        window_events(&app),
        vec![WindowEvent::MouseButtonInput(MouseButtonInput {
            button: MouseButton::Left,
            state: ButtonState::Released,
            window,
        })]
    );
}

#[test]
fn keys_and_scrolls_are_window_events_too() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::Key {
        key: "k".into(),
        action: KeyAction::Press,
    })
    .unwrap();
    tx.send(InputCommand::Scroll { lines: -2.0 }).unwrap();
    app.update();
    let events = window_events(&app);
    assert_eq!(events.len(), 2, "{events:?}");
    assert!(
        matches!(&events[0], WindowEvent::KeyboardInput(k) if k.key_code == KeyCode::KeyK && k.state == ButtonState::Pressed),
        "{events:?}"
    );
    assert!(
        matches!(&events[1], WindowEvent::MouseWheel(w) if w.y == -2.0),
        "{events:?}"
    );
}

/// `CursorMoved::delta` is the move from the previous cursor position, as winit reports it,
/// and none for a window with no cursor yet.
#[test]
fn a_cursor_move_carries_its_delta() {
    let (mut app, tx) = test_app();
    tx.send(InputCommand::CursorMove { x: 10.0, y: 20.0 })
        .unwrap();
    tx.send(InputCommand::CursorMove { x: 13.0, y: 16.0 })
        .unwrap();
    app.update();
    let deltas: Vec<Option<Vec2>> = app
        .world()
        .resource::<Messages<CursorMoved>>()
        .iter_current_update_messages()
        .map(|m| m.delta)
        .collect();
    assert_eq!(deltas, vec![None, Some(Vec2::new(3.0, -4.0))]);
}

/// The drain writes `Messages<WindowEvent>`, which picking's `mouse_pick_events` reads: every
/// pair the drain makes in `First` or `PreUpdate` has an order, so those schedules hold as many
/// unordered conflicting pairs with it as without it.
#[test]
fn the_drain_leaves_no_order_to_the_executor() {
    use bevy::ecs::schedule::ScheduleLabel;
    fn pairs(app: &mut App, label: impl ScheduleLabel + Clone) -> usize {
        app.world_mut().schedule_scope(label, |world, schedule| {
            schedule.initialize(world).expect("the schedule builds");
            schedule.graph().conflicting_systems().len()
        })
    }
    let mut counts = Vec::new();
    for with_drain in [false, true] {
        let mut app = crate::ui_layout::headless_ui_app(320, 240);
        if with_drain {
            add_input_drain(&mut app, mpsc::channel().1);
        }
        app.finish();
        app.cleanup();
        counts.push((pairs(&mut app, First), pairs(&mut app, PreUpdate)));
    }
    assert_eq!(
        counts[1], counts[0],
        "(First, PreUpdate) unordered conflicting pairs, with the drain against without"
    );
}
