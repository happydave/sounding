//! Workshop — grounded build-and-test sandbox (`-- workshop`).
//!
//! The build-and-test loop in one scene with a **Build ↔ Test** toggle (`Enter`):
//!
//! - **Build** (WI 603): the voxel editor runs on the workshop's editable craft (reusing the
//!   `editor` module's systems under a state run-condition) — place/remove cells, materials,
//!   devices, the live mass/inertia gizmos. The edited lattice persists across toggles.
//! - **Test** (WI 599 / 602): a controllable craft on the textured ground, hand-flown through
//!   `flight::flight_step` with **live collision** — it lands, rests, drives, and shatters on a
//!   hard crash (`breakage::fracture_on_impact`), substep-capped near the surface
//!   (`warp::safe_substep_dt`). `Backspace` rebuilds the test craft. `-- workshop test` starts in
//!   Test, and `--craft <name>` opens a saved or shipped craft in place of the default one.
//!
//! **Test drives what you built if it's a rover** (WI 607): when the craft carries wheel parts
//! (placed with `6`/`7`) or a vehicle's wheels (WI 3631), entering Test assembles a `rover::Rover`
//! (mass/inertia from the voxels + parts, wheels from those parts, drive/steer groups from their
//! flags) and drives it on a flat pad via `rover::Rover::step` — rendered rover-anchored with gizmos
//! and a fixed chase camera, like `-- rover`. A craft with vehicle parts
//! and no wheels is refused, and stays in Build (WI 3632). Any other is **flown** as a `FlightCraft`
//! (WI 604). The rover-vs-rocket discriminator is `rover::assemble_rover` returning Some (wheels ⇒ rover).
//!
//! Build and Test are different coordinate worlds (the editor works near the origin; the rocket
//! Test runs in planetary coordinates with floating origin; the rover Test is rover-anchored), so
//! each mode spawns and despawns its own entities on transition — they never coexist.
//!
//! Test controls (rocket): Shift/Ctrl throttle · Z/X full/cut · W/S/A/D/Q/E attitude · T SAS ·
//! F off · `,`/`.` warp · Backspace reset. Test controls (rover): W/S drive · A/D steer ·
//! Space brake · Backspace reset. `P` pauses/resumes either mode (WI 638). `K` saves the build into
//! the named craft library (a naming prompt), `O` opens the load browser to pick a saved or shipped
//! vehicle (WI 637, 675). Build controls (WI 612): **mouse** — left-click places the active
//! brush on the hovered face, right-click removes, middle-drag orbits, scroll zooms. The brush is
//! chosen with Tab (material) and 1-7 (1 control · 2 computer · 3 battery · 4 engine · 5 tank ·
//! 6/7 wheel drive / drive+steer); the craft renders as a **solid** mesh, gizmos only overlay the
//! CoM / inertia axes / hover. Arrows + Space remain a keyboard fallback. The palette's second page
//! puts a vehicle together from its parts (WI 3632, `vehicle_build`).

mod build_mode;
mod camera;
mod controls;
mod crash;
mod ground;
mod impact;
mod lattice;
mod markers;
mod mode;
mod moon;
mod obstacles;
mod rocket_render;
mod rover_render;
mod step;
mod test_hud;
mod test_mode;
mod vehicle;
mod vehicle_build;
mod vehicle_page;
mod world;

use bevy::camera::visibility::VisibilitySystems;
use bevy::prelude::*;
use sounding_sim::scenario::ScenarioRoots;

use crate::build;
use crate::craft_library::{CraftFolders, CraftLoaded};
use crate::editor::{
    editor_input, mouse_build, mouse_orbit_input, orbit_camera, update_hover, Brush, EditorState,
    HoverState, PointerOnPalette,
};
use crate::floating_origin::FloatingOriginPlugin;
use crate::gamepad::accumulate_chase_look;
use crate::overlay::{update_overlay, CockpitOverlay};
use crate::vehicle_render::{
    fill_meshes, load_catalogue, make_copies_see_through, VehicleCopy, VehicleParts,
};

use build_mode::{enter_build, sync_build_meshes, update_build_help, update_build_hud};
use camera::{follow_camera, frame_loaded_craft, reset_chase_look, rover_chase_camera};
use controls::workshop_input;
use ground::parse_moon_mode;
use mode::{lift_refusal, opening, opening_mode, take_craft, toggle_mode, WorkshopMode};
use moon::{moon_active, moon_reposition_chunks, moon_stream, publish_moon_readiness};
use rocket_render::{reconcile_meshes, track_meshes};
use rover_render::{
    draw_rover, reconcile_rover_debris, track_device_meshes, track_ramp_mesh, track_rover_debris,
    track_rover_meshes,
};
use step::{clear_rover_telemetry, publish_rover, step_workshop};
use test_hud::update_test_hud;
use test_mode::{enter_test, exit_test};
use vehicle::{sync_build_vehicle, sync_test_vehicle, track_test_vehicle};
use vehicle_build::{
    aim, cells_page, clear_hover, click, draw_copy, draw_marks, vehicle_page, VehicleAim,
    VehicleMarks, VehicleTool,
};
use vehicle_page::{show_page, sync_parts_page, update_vehicle_page, vehicle_page_input};
use world::WorkshopWorld;

/// The grounded build-and-test workshop scene.
pub struct WorkshopScenePlugin;

impl Plugin for WorkshopScenePlugin {
    fn build(&self, app: &mut App) {
        let args: Vec<String> = std::env::args().collect();
        let (craft, args) = take_craft(&args).unwrap_or_else(|e| panic!("{e}"));
        let (name, craft, cam) = opening(craft.as_deref()).unwrap_or_else(|e| panic!("{e}"));
        let (mode, refused) = opening_mode(&args, &craft);
        app.add_plugins(FloatingOriginPlugin)
            .insert_state(mode)
            .insert_resource(refused)
            .insert_resource(parse_moon_mode(&args))
            .insert_resource(WorkshopWorld::new())
            .insert_resource(EditorState {
                craft,
                cursor: IVec3::new(0, 2, 0),
                material: 0,
                brush: Brush::default(),
                subassembly: None,
                motor: sounding_sim::powertrain::MotorTier::Standard,
                panel_mode: false,
                form: sounding_sim::shape::Form::Cube,
                orientation_pick: None,
                fill: sounding_sim::shape::FillMode::Solid,
            })
            .insert_resource(cam)
            .insert_resource(name)
            .init_resource::<VehicleParts>()
            .init_resource::<VehicleTool>()
            .init_resource::<VehicleAim>()
            .insert_gizmo_config(
                VehicleMarks,
                GizmoConfig {
                    // In front of everything.
                    depth_bias: -1.0,
                    ..default()
                },
            )
            .insert_resource(CraftFolders {
                shipped: Some(ScenarioRoots::default().content.join("blueprints")),
                ..default()
            })
            .add_message::<CraftLoaded>()
            .add_systems(Startup, load_catalogue)
            .init_resource::<HoverState>()
            .init_resource::<PointerOnPalette>()
            .init_resource::<CockpitOverlay>()
            .add_systems(OnEnter(WorkshopMode::Build), enter_build)
            .add_systems(OnExit(WorkshopMode::Build), build::exit_build)
            .add_systems(OnEnter(WorkshopMode::Test), (enter_test, reset_chase_look))
            .add_systems(
                OnExit(WorkshopMode::Test),
                (exit_test, clear_rover_telemetry),
            )
            .add_systems(
                Update,
                (crate::pause::toggle_pause, crate::pause::step_scene)
                    .chain()
                    .in_set(crate::frame_order::FrameSystems::SceneInput),
            )
            .add_systems(
                Update,
                (
                    (
                        crate::craft_library::craft_library_input,
                        frame_loaded_craft,
                        editor_input.run_if(cells_page),
                        mouse_orbit_input,
                        update_hover.run_if(cells_page),
                        clear_hover.run_if(vehicle_page),
                        build::track_pointer_over_palette,
                        build::palette_click,
                        (sync_parts_page, vehicle_page_input, show_page).chain(),
                        mouse_build.run_if(cells_page),
                        (aim, click).chain(),
                        orbit_camera,
                        (
                            // After what a click changed.
                            aim.run_if(resource_changed::<EditorState>),
                            sync_build_meshes,
                            sync_build_vehicle,
                            draw_copy,
                            draw_marks,
                        )
                            .chain(),
                        build::draw_cell_overlays.run_if(cells_page),
                        build::draw_mass_axes,
                        (build::update_palette_highlight, update_vehicle_page).chain(),
                        (lift_refusal, update_build_hud, update_build_help).chain(),
                        crate::craft_library::draw_craft_library_overlay,
                    )
                        .chain()
                        .run_if(in_state(WorkshopMode::Build)),
                    // After the library modal, which consumes the Enter that confirms a name.
                    toggle_mode,
                    (
                        workshop_input,
                        step_workshop,
                        publish_rover,
                        reconcile_meshes,
                        track_meshes,
                        track_rover_meshes,
                        track_device_meshes,
                        (sync_test_vehicle, track_test_vehicle).chain(),
                        reconcile_rover_debris,
                        track_rover_debris,
                        track_ramp_mesh,
                        accumulate_chase_look,
                        follow_camera,
                        rover_chase_camera,
                        draw_rover,
                        moon_stream.run_if(moon_active),
                        moon_reposition_chunks.run_if(moon_active),
                        update_test_hud,
                        update_overlay,
                    )
                        .chain()
                        .run_if(in_state(WorkshopMode::Test)),
                    fill_meshes,
                    publish_moon_readiness.run_if(resource_exists::<crate::capture::Readiness>),
                )
                    .chain()
                    .in_set(crate::frame_order::FrameSystems::Scene),
            )
            .add_systems(
                PostUpdate,
                make_copies_see_through
                    .run_if(any_with_component::<VehicleCopy>)
                    .before(VisibilitySystems::CheckVisibility),
            );
        crate::frame_order::order_frame_systems(app);
    }
}

#[cfg(test)]
mod tests;
