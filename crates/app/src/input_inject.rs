//! Dev-bridge **input injection** (WI 830): lets a bridge script drive the game's
//! keyboard- and mouse-bound controls (`POST /input`) so scene-interaction checks —
//! mode toggles, brushes, palette clicks, place/remove — become scripted screenshot
//! anchors with no human at the keyboard.
//!
//! **Injection is event-level only** (the load-bearing invariant): the drain
//! synthesizes the same raw Bevy input events winit produces (`KeyboardInput`,
//! `MouseButtonInput`, `MouseWheel`, `CursorMoved`), each also as the `WindowEvent`
//! picking reads, plus the one piece of window state winit itself writes (the stored
//! cursor position). It runs in `First`, before picking reads the window events and
//! before Bevy's `InputSystems` fold the rest into `ButtonInput` in `PreUpdate`, so
//! picking and `ButtonInput` see an injected event in the same frame, as they see
//! winit's, which arrive before the frame. Nothing writes `ButtonInput`, picking or
//! app state directly, so every consumer — `just_pressed` toggles, the hover raycast,
//! the picking-driven palette, the input-isolation guards (`PointerOnPalette`, the
//! library modal) — sees injected input exactly as it sees real input.
//!
//! The envelope + parser compile unconditionally (inert data, unit-testable); the
//! bus route, channel, and drain registration are **`dev`-feature-gated** in
//! [`crate::bus`] (the WI 496 BRP pattern) — a default/release build serves 404 for
//! `/input` and runs no drain.

#[cfg(any(test, feature = "dev"))]
use bevy::ecs::{message::MessageUpdateSystems, system::SystemParam};
use bevy::input::keyboard::Key;
#[cfg(any(test, feature = "dev"))]
use bevy::input::keyboard::KeyboardInput;
#[cfg(any(test, feature = "dev"))]
use bevy::input::mouse::{MouseButtonInput, MouseScrollUnit, MouseWheel};
#[cfg(any(test, feature = "dev"))]
use bevy::input::ButtonState;
#[cfg(any(test, feature = "dev"))]
use bevy::picking::PickingSystems;
use bevy::prelude::*;
#[cfg(any(test, feature = "dev"))]
use bevy::window::{CursorMoved, PrimaryWindow, WindowEvent};
use serde::{Deserialize, Serialize};
#[cfg(any(test, feature = "dev"))]
use std::sync::mpsc::Receiver;
#[cfg(any(test, feature = "dev"))]
use std::sync::Mutex;

/// What to do with a key or mouse button.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum KeyAction {
    /// Press and hold (until an explicit `release`).
    Press,
    /// Release a held key/button.
    Release,
    /// Press this frame, auto-release the next — one `just_pressed` +
    /// `just_released` cycle, the shape every toggle consumes.
    #[default]
    Tap,
}

/// One injected input action — the `POST /input` envelope (WI 830). Coordinates are
/// **logical** window pixels, origin top-left (the `Window::cursor_position`
/// convention the hover raycast and bevy_ui read).
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Message)]
#[serde(rename_all = "snake_case")]
pub enum InputCommand {
    /// A named key (see [`parse_key`]): single characters (`"a"`–`"z"`, `"0"`–`"9"`)
    /// or named specials (`"enter"`, `"tab"`, `"escape"`, `"space"`, `"backspace"`,
    /// `"shift"`, `"ctrl"`, arrows, `"comma"`, `"period"`, `"minus"`, `"f1"`–`"f12"`).
    Key {
        key: String,
        #[serde(default)]
        action: KeyAction,
    },
    /// Move the cursor to logical window coordinates.
    CursorMove { x: f32, y: f32 },
    /// A mouse button (`"left"`, `"right"`, `"middle"`).
    MouseButton {
        button: String,
        #[serde(default)]
        action: KeyAction,
    },
    /// Convenience: move the cursor **and** tap a button (default left) — the
    /// "place a block here / pick this palette entry" primitive.
    Click {
        x: f32,
        y: f32,
        #[serde(default)]
        button: Option<String>,
    },
    /// Vertical wheel scroll in lines (positive = away/zoom-in, the wheel
    /// convention).
    Scroll { lines: f32 },
}

/// Validate a command's key/button names — used by the bus route so an unknown name
/// is a 400 to the caller, never a silent no-op in the drain.
pub fn validate(cmd: &InputCommand) -> Result<(), String> {
    match cmd {
        InputCommand::Key { key, .. } => parse_key(key).map(|_| ()),
        InputCommand::MouseButton { button, .. } => parse_button(button).map(|_| ()),
        InputCommand::Click {
            button: Some(b), ..
        } => parse_button(b).map(|_| ()),
        _ => Ok(()),
    }
}

/// Parse a key name into its physical [`KeyCode`] + logical [`Key`] pair (layout
/// assumed US/QWERTY — the injection convention, matching the physical bindings the
/// app documents). Pure; unknown names are an `Err` naming the offender.
pub fn parse_key(name: &str) -> Result<(KeyCode, Key), String> {
    let lower = name.to_ascii_lowercase();
    let mut chars = lower.chars();
    if let (Some(c), None) = (chars.next(), chars.next()) {
        if let Some(code) = char_code(c) {
            return Ok((code, Key::Character(c.to_string().into())));
        }
    }
    let named = match lower.as_str() {
        "enter" | "return" => (KeyCode::Enter, Key::Enter),
        "tab" => (KeyCode::Tab, Key::Tab),
        "escape" | "esc" => (KeyCode::Escape, Key::Escape),
        "space" => (KeyCode::Space, Key::Space),
        "backspace" => (KeyCode::Backspace, Key::Backspace),
        "shift" => (KeyCode::ShiftLeft, Key::Shift),
        "ctrl" | "control" => (KeyCode::ControlLeft, Key::Control),
        "up" => (KeyCode::ArrowUp, Key::ArrowUp),
        "down" => (KeyCode::ArrowDown, Key::ArrowDown),
        "left" => (KeyCode::ArrowLeft, Key::ArrowLeft),
        "right" => (KeyCode::ArrowRight, Key::ArrowRight),
        "comma" => (KeyCode::Comma, Key::Character(",".into())),
        "period" => (KeyCode::Period, Key::Character(".".into())),
        "minus" => (KeyCode::Minus, Key::Character("-".into())),
        "f1" => (KeyCode::F1, Key::F1),
        "f2" => (KeyCode::F2, Key::F2),
        "f3" => (KeyCode::F3, Key::F3),
        "f4" => (KeyCode::F4, Key::F4),
        "f5" => (KeyCode::F5, Key::F5),
        "f6" => (KeyCode::F6, Key::F6),
        "f7" => (KeyCode::F7, Key::F7),
        "f8" => (KeyCode::F8, Key::F8),
        "f9" => (KeyCode::F9, Key::F9),
        "f10" => (KeyCode::F10, Key::F10),
        "f11" => (KeyCode::F11, Key::F11),
        "f12" => (KeyCode::F12, Key::F12),
        _ => return Err(format!("unknown key: {name}")),
    };
    Ok(named)
}

/// The physical key code for a single character, if it is a letter or digit.
fn char_code(c: char) -> Option<KeyCode> {
    Some(match c {
        'a' => KeyCode::KeyA,
        'b' => KeyCode::KeyB,
        'c' => KeyCode::KeyC,
        'd' => KeyCode::KeyD,
        'e' => KeyCode::KeyE,
        'f' => KeyCode::KeyF,
        'g' => KeyCode::KeyG,
        'h' => KeyCode::KeyH,
        'i' => KeyCode::KeyI,
        'j' => KeyCode::KeyJ,
        'k' => KeyCode::KeyK,
        'l' => KeyCode::KeyL,
        'm' => KeyCode::KeyM,
        'n' => KeyCode::KeyN,
        'o' => KeyCode::KeyO,
        'p' => KeyCode::KeyP,
        'q' => KeyCode::KeyQ,
        'r' => KeyCode::KeyR,
        's' => KeyCode::KeyS,
        't' => KeyCode::KeyT,
        'u' => KeyCode::KeyU,
        'v' => KeyCode::KeyV,
        'w' => KeyCode::KeyW,
        'x' => KeyCode::KeyX,
        'y' => KeyCode::KeyY,
        'z' => KeyCode::KeyZ,
        '0' => KeyCode::Digit0,
        '1' => KeyCode::Digit1,
        '2' => KeyCode::Digit2,
        '3' => KeyCode::Digit3,
        '4' => KeyCode::Digit4,
        '5' => KeyCode::Digit5,
        '6' => KeyCode::Digit6,
        '7' => KeyCode::Digit7,
        '8' => KeyCode::Digit8,
        '9' => KeyCode::Digit9,
        _ => return None,
    })
}

/// Parse a mouse-button name. Pure.
pub fn parse_button(name: &str) -> Result<MouseButton, String> {
    match name.to_ascii_lowercase().as_str() {
        "left" => Ok(MouseButton::Left),
        "right" => Ok(MouseButton::Right),
        "middle" => Ok(MouseButton::Middle),
        _ => Err(format!("unknown mouse button: {name}")),
    }
}

/// Registers [`drain_input`] on `rx` with what it writes to: in `First`, after the message
/// buffers swap and before picking reads the window events (`PickingSystems::Input`).
#[cfg(any(test, feature = "dev"))]
pub fn add_input_drain(app: &mut App, rx: Receiver<InputCommand>) {
    app.add_message::<KeyboardInput>()
        .add_message::<MouseButtonInput>()
        .add_message::<MouseWheel>()
        .add_message::<CursorMoved>()
        .add_message::<WindowEvent>()
        .insert_resource(InputInjectRx(Mutex::new(rx)))
        .init_resource::<PendingReleases>()
        .add_systems(
            First,
            drain_input
                .after(MessageUpdateSystems)
                .before(PickingSystems::Input),
        );
}

/// Injected commands received by the bus server thread, drained by [`drain_input`].
/// The drain machinery below compiles only for dev builds (and tests) — a default or
/// release build carries no injection capability at all (the workitem's gate).
#[cfg(any(test, feature = "dev"))]
#[derive(Resource)]
pub struct InputInjectRx(pub Mutex<Receiver<InputCommand>>);

/// Auto-releases queued by `tap` actions, emitted at the start of the **next** drain
/// run so a tap yields one full `just_pressed` → `just_released` cycle.
#[cfg(any(test, feature = "dev"))]
#[derive(Resource, Default)]
pub struct PendingReleases {
    keys: Vec<(KeyCode, Key)>,
    buttons: Vec<MouseButton>,
}

/// The `KeyboardInput` event for a parsed key: on press, character keys (and space)
/// carry their produced text, exactly as winit reports them.
#[cfg(any(test, feature = "dev"))]
fn key_event(code: KeyCode, logical: Key, state: ButtonState, window: Entity) -> KeyboardInput {
    let text = match (&state, &logical) {
        (ButtonState::Pressed, Key::Character(s)) => Some(s.clone()),
        (ButtonState::Pressed, Key::Space) => Some(" ".into()),
        _ => None,
    };
    KeyboardInput {
        key_code: code,
        logical_key: logical,
        state,
        text,
        repeat: false,
        window,
    }
}

/// The messages an injected event is written to: its own, and the `WindowEvent` that carries
/// it, as winit writes both.
#[cfg(any(test, feature = "dev"))]
#[derive(SystemParam)]
pub struct InjectWriters<'w> {
    keys: MessageWriter<'w, KeyboardInput>,
    mouse: MessageWriter<'w, MouseButtonInput>,
    wheel: MessageWriter<'w, MouseWheel>,
    cursor: MessageWriter<'w, CursorMoved>,
    window: MessageWriter<'w, WindowEvent>,
}

#[cfg(any(test, feature = "dev"))]
impl InjectWriters<'_> {
    fn key(&mut self, event: KeyboardInput) {
        self.window.write(WindowEvent::KeyboardInput(event.clone()));
        self.keys.write(event);
    }

    fn button(&mut self, button: MouseButton, state: ButtonState, window: Entity) {
        let event = MouseButtonInput {
            button,
            state,
            window,
        };
        self.window.write(WindowEvent::MouseButtonInput(event));
        self.mouse.write(event);
    }

    fn wheel(&mut self, event: MouseWheel) {
        self.window.write(WindowEvent::MouseWheel(event));
        self.wheel.write(event);
    }

    /// Moves the cursor as winit does: the stored position, then `CursorMoved` with the move
    /// from the previous position (none when the window had none), all in logical pixels.
    fn cursor(&mut self, win: &mut Window, window: Entity, position: Vec2) {
        let delta = win.cursor_position().map(|last| position - last);
        win.set_cursor_position(Some(position));
        let event = CursorMoved {
            window,
            position,
            delta,
        };
        self.window.write(WindowEvent::CursorMoved(event.clone()));
        self.cursor.write(event);
    }
}

/// Drains injected commands into **real input events** on the primary window.
/// Registered (dev builds only) by [`add_input_drain`], so picking and Bevy's own
/// folding systems process the events this same frame. Pending tap releases flush
/// first; a re-press of a still-pending key/button flushes its release inline so
/// back-to-back taps in one batch don't collapse.
#[cfg(any(test, feature = "dev"))]
pub fn drain_input(
    rx: Res<InputInjectRx>,
    mut pending: ResMut<PendingReleases>,
    mut out: InjectWriters,
    mut windows: Query<(Entity, &mut Window), With<PrimaryWindow>>,
) {
    let Ok((window, mut win)) = windows.single_mut() else {
        return; // no primary window: drop injected input safely
    };
    for (code, logical) in pending.keys.drain(..) {
        out.key(key_event(code, logical, ButtonState::Released, window));
    }
    for button in pending.buttons.drain(..) {
        out.button(button, ButtonState::Released, window);
    }
    let Ok(rx) = rx.0.lock() else { return };
    while let Ok(cmd) = rx.try_recv() {
        match cmd {
            InputCommand::Key { key, action } => {
                // Route-validated, so parse cannot fail; skip defensively if it does.
                let Ok((code, logical)) = parse_key(&key) else {
                    continue;
                };
                match action {
                    KeyAction::Press => {
                        out.key(key_event(code, logical, ButtonState::Pressed, window));
                    }
                    KeyAction::Release => {
                        out.key(key_event(code, logical, ButtonState::Released, window));
                    }
                    KeyAction::Tap => {
                        // A same-batch re-tap flushes the pending release first.
                        if let Some(i) = pending.keys.iter().position(|(c, _)| *c == code) {
                            let (c, l) = pending.keys.remove(i);
                            out.key(key_event(c, l, ButtonState::Released, window));
                        }
                        out.key(key_event(
                            code,
                            logical.clone(),
                            ButtonState::Pressed,
                            window,
                        ));
                        pending.keys.push((code, logical));
                    }
                }
            }
            InputCommand::CursorMove { x, y } => {
                out.cursor(&mut win, window, Vec2::new(x, y));
            }
            InputCommand::MouseButton { button, action } => {
                let Ok(button) = parse_button(&button) else {
                    continue;
                };
                write_button(&mut out, &mut pending, button, action, window);
            }
            InputCommand::Click { x, y, button } => {
                out.cursor(&mut win, window, Vec2::new(x, y));
                let button = button
                    .as_deref()
                    .map(parse_button)
                    .transpose()
                    .unwrap_or(Some(MouseButton::Left)) // route-validated
                    .unwrap_or(MouseButton::Left);
                write_button(&mut out, &mut pending, button, KeyAction::Tap, window);
            }
            InputCommand::Scroll { lines } => {
                out.wheel(MouseWheel {
                    unit: MouseScrollUnit::Line,
                    x: 0.0,
                    y: lines,
                    window,
                    phase: bevy::input::touch::TouchPhase::Moved,
                });
            }
        }
    }
}

/// Emits a mouse-button action (shared by `MouseButton` and `Click`), with the same
/// tap bookkeeping as keys.
#[cfg(any(test, feature = "dev"))]
fn write_button(
    out: &mut InjectWriters,
    pending: &mut PendingReleases,
    button: MouseButton,
    action: KeyAction,
    window: Entity,
) {
    match action {
        KeyAction::Press => out.button(button, ButtonState::Pressed, window),
        KeyAction::Release => out.button(button, ButtonState::Released, window),
        KeyAction::Tap => {
            if let Some(i) = pending.buttons.iter().position(|b| *b == button) {
                pending.buttons.remove(i);
                out.button(button, ButtonState::Released, window);
            }
            out.button(button, ButtonState::Pressed, window);
            pending.buttons.push(button);
        }
    }
}

#[cfg(test)]
mod tests;
