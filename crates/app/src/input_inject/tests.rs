use super::*;
use bevy::input::mouse::AccumulatedMouseScroll;
use bevy::input::InputSystems;
use std::sync::mpsc::{self, Sender};

/// A headless app with the real input plugin, a primary window, and the drain
/// ordered before [`InputSystems`] — the shipped wiring, minus the HTTP thread.
fn test_app() -> (App, Sender<InputCommand>) {
    let (tx, rx) = mpsc::channel();
    let mut app = App::new();
    app.add_plugins(bevy::input::InputPlugin)
        .insert_resource(InputInjectRx(Mutex::new(rx)))
        .init_resource::<PendingReleases>()
        .add_systems(PreUpdate, drain_input.before(InputSystems));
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
    app.add_plugins(bevy::input::InputPlugin)
        .insert_resource(InputInjectRx(Mutex::new(rx)))
        .init_resource::<PendingReleases>()
        .add_systems(PreUpdate, drain_input.before(InputSystems));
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
