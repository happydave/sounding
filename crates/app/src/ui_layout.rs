//! Headless UI layout for tests (WI 2991): `bevy_ui` lays out text and nodes with no render
//! backend, against a handle-less primary window, so stacking, overlap and fit can be asserted
//! without a GPU.

use bevy::log::LogPlugin;
use bevy::prelude::*;
use bevy::render::settings::{RenderCreation, WgpuSettings};
use bevy::render::RenderPlugin;
use bevy::ui::{ComputedNode, UiGlobalTransform, UiStack};
use bevy::window::WindowResolution;
use bevy::winit::WinitPlugin;

/// [`headless_app`] with the app's UI font and a `Camera2d`.
pub fn headless_ui_app(w: u32, h: u32) -> App {
    let mut app = headless_app(w, h);
    app.add_plugins(crate::ui_font::UiFontPlugin);
    app.world_mut().spawn(Camera2d);
    app
}

/// [`headless_app`] with what `main` gives every scene, and a clock that ticks 1/60 s a frame. Add the scene.
pub fn headless_scene_app() -> App {
    let mut app = headless_app(1280, 720);
    let tick = std::time::Duration::from_secs_f64(1.0 / 60.0);
    app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(tick))
        .init_resource::<crate::capture::VersionLabel>()
        .init_resource::<crate::gamepad::GamepadMap>()
        .init_resource::<crate::gamepad::ChaseLook>()
        .init_resource::<crate::craft_library::CraftLibraryModal>()
        .init_resource::<crate::craft_library::CurrentCraftName>();
    crate::add_shared_plugins(&mut app, 0);
    app
}

/// An app with the app's plugins (`crate::app_plugins`) and no render backend, and a `w`×`h` primary window
/// at scale 1. Logging is left out: it installs a process-wide subscriber, and tests share a process.
pub fn headless_app(w: u32, h: u32) -> App {
    let mut app = App::new();
    app.add_plugins(
        crate::app_plugins()
            .set(RenderPlugin {
                render_creation: RenderCreation::Automatic(Box::new(WgpuSettings {
                    backends: None,
                    ..default()
                })),
                ..default()
            })
            .set(WindowPlugin {
                primary_window: Some(Window {
                    resolution: WindowResolution::new(w, h).with_scale_factor_override(1.0),
                    ..default()
                }),
                ..default()
            })
            .disable::<WinitPlugin>()
            .disable::<LogPlugin>(),
    );
    app
}

/// A laid-out node's rectangle in window pixels.
pub fn rect(app: &App, e: Entity) -> Rect {
    let size = app
        .world()
        .get::<ComputedNode>(e)
        .expect("a laid-out node")
        .size();
    let centre = app
        .world()
        .get::<UiGlobalTransform>(e)
        .expect("a placed node")
        .translation;
    Rect::from_center_size(centre, size)
}

/// A node's place in the back-to-front stack.
pub fn stack_index(app: &App, e: Entity) -> usize {
    app.world()
        .resource::<UiStack>()
        .uinodes
        .iter()
        .position(|&n| n == e)
        .expect("a node in the UI stack")
}

/// Whether `inner` lies inside a `w`×`h` window.
pub fn fits(inner: Rect, w: u32, h: u32) -> bool {
    inner.min.x >= 0.0 && inner.min.y >= 0.0 && inner.max.x <= w as f32 && inner.max.y <= h as f32
}

/// Whether two rectangles share area (touching edges do not).
pub fn overlap(a: Rect, b: Rect) -> bool {
    !a.intersect(b).is_empty()
}
