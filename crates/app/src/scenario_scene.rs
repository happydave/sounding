//! Scenario — a scenario played from pure data (`-- scenario [path]`, WI 550;
//! flight-family presentation parity WI 739).
//!
//! The content-driven flight scene: everything it shows comes from a scenario
//! document — the world, the packs/settings/overrides composition, the
//! starting blueprint, the catalog-resolved device physics, and the missions.
//! The scene itself only loads + stages the validated payload, posts
//! `Command::SpawnScenario`, and renders/routes input; the sim-side director
//! (`sounding_sim::director`) owns the spawn and the flight stepping. All
//! input is written to the **command message** envelope (never applied
//! directly), so the bus/MCP can fly this craft exactly as the keyboard does.
//!
//! WI 739 folded the `-- play`/`-- launch`/`-- autopilot` scenes into this
//! presentation: those flags now alias this scene with their shipped scenario
//! documents (`content/scenarios/{play,launch,autopilot}.ron`), and the HUD/
//! controls match the old play scene — throttle ramp, manual attitude, SAS,
//! canned autopilots, gain tuning, control-tier select, time-warp, gamepad.
//!
//! Controls: Shift/Ctrl throttle up/down, Z/X full/cutoff · W/S/A/D/Q/E
//! attitude · T SAS hold toggle, R kill-rotation, F off, G recapture policy ·
//! 1/2/3/0 canned autopilots · [ ] − = SAS gains · C/V control tier · ,/.
//! warp · P pause, `.` step while paused · F5 world quicksave (WI 553).
//! Camera (WI 2975): right- or middle-drag look, wheel zoom, Tab target view
//! (pad: right-stick click), Home reset.

mod camera;
mod cockpit;

use bevy::camera::Exposure;
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::light::{atmosphere::ScatteringMedium, light_consts::lux, AtmosphereEnvironmentMapLight};
use bevy::math::DVec3;
use bevy::pbr::AtmosphereSettings;
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use sounding_sim::autopilot::{Autopilot, GravityTurn};
use sounding_sim::command::{Command, SasMode};
use sounding_sim::control::ControlTier;
use sounding_sim::director::{DirectorPlugin, PendingSpawn, ScenarioFlight, ScenarioSpawn};
use sounding_sim::fluid::MediumKind;
use sounding_sim::scenario::{load_scenario, ScenarioRoots};
use sounding_sim::session::{Outcome, Phase};
use sounding_sim::sim::{SimClock, SimSystems};
use sounding_sim::surface_mesh::AtmosphereParams;
use sounding_sim::telemetry::ActiveFlightTelemetry;

use crate::bus::ActiveFlight;
use crate::debug_control::{DebugCameraContext, DebugCameraHeld, DebugControllable};
use crate::floating_origin::{AnchorCamera, FloatingOriginPlugin, WorldPlacement};
use crate::frame_order::FrameSystems;
use crate::gamepad::{accumulate_chase_look, ChaseLook, GamepadMap, PadSample};
use crate::net::PeerTargets;
use crate::voxel_skin::{panel_render_pieces, pbr_material, skin_submeshes, VoxelSkin};
use camera::{apply_input, camera_line, camera_pose, CameraInput, FlightCamera};
use sounding_sim::frame::{FrameId, WorldPos};

/// The default scenario document when the alias gives no path.
const DEFAULT_SCENARIO: &str = "content/scenarios/first-flight.ron";
/// Throttle ramp rate (per second) for Shift/Ctrl and the gamepad triggers.
const THROTTLE_RATE: f64 = 1.0;
/// Scene warp bounds (the play scene's range; the envelope clamps wider).
const MIN_WARP: f64 = 1.0;
const MAX_WARP: f64 = 16.0;

#[derive(Component)]
struct CraftMarker;
#[derive(Component)]
struct Hud;
/// The camera line above the help line (WI 2975).
#[derive(Component)]
struct CameraLine;
/// The controls help line.
#[derive(Component)]
struct HelpLine;

/// The help and camera lines' colour; the camera line takes the marker teal in the target view.
const HELP_COLOR: Color = Color::srgb(0.7, 0.75, 0.8);
const TARGET_COLOR: Color = Color::srgb(0.45, 0.95, 0.9);

/// The scenario document this scene loads when no explicit path is given —
/// set per launch alias (`-- play`, `-- launch`, `-- autopilot`, `-- scenario`).
#[derive(Resource)]
struct DefaultDoc(&'static str);

/// Whether this launch resumes a world save (`-- resume [slug]`, WI 553)
/// instead of starting the default document fresh.
#[derive(Resource)]
struct ResumeMode(bool);

/// The loaded world save's vessel table, carried **uninterpreted** so the
/// next quicksave writes it back (the multiplayer J1 table survives an
/// edit-resume-save cycle). Empty for a fresh session.
#[derive(Resource, Default)]
struct CarriedVessels(Vec<sounding_sim::vessel::VesselRecord>);

/// The scenario scene: data in, flight out.
pub struct ScenarioScenePlugin {
    /// The alias's shipped scenario document.
    pub default_doc: &'static str,
    /// Resume a world save instead of starting fresh (WI 553).
    pub resume: bool,
}

impl Default for ScenarioScenePlugin {
    fn default() -> Self {
        Self {
            default_doc: DEFAULT_SCENARIO,
            resume: false,
        }
    }
}

impl Plugin for ScenarioScenePlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(FloatingOriginPlugin)
            .add_plugins(DirectorPlugin)
            .add_plugins(crate::star_sky::StarSkyPlugin)
            .insert_resource(DefaultDoc(self.default_doc))
            .insert_resource(ResumeMode(self.resume))
            .init_resource::<CarriedVessels>()
            .init_resource::<FlightCamera>()
            .init_resource::<PeerTargets>()
            .add_systems(Startup, load_and_stage)
            .add_systems(
                Update,
                (
                    scenario_input,
                    world_quicksave,
                    crate::pause::toggle_pause,
                    crate::pause::step_scene,
                )
                    .chain()
                    .in_set(FrameSystems::SceneInput),
            )
            // Presentation reads this frame's step: the craft, the camera and the HUD agree.
            .add_systems(
                Update,
                (
                    spawn_visuals.run_if(resource_added::<ScenarioFlight>),
                    publish_active_flight,
                    track_craft,
                    accumulate_chase_look,
                    flight_camera_input,
                    follow_camera,
                    update_hud,
                    update_camera_line,
                    draw_attitude_gizmo,
                )
                    .chain()
                    .in_set(FrameSystems::Scene),
            )
            // After the step, the camera and the markers (`FrameSystems::Follow`), before the publish.
            .add_systems(
                Update,
                cockpit::publish_cockpit
                    .in_set(SimSystems::Report)
                    .before(crate::bus::PublishTelemetry),
            );
        crate::frame_order::order_frame_systems(app);
    }
}

/// Loads + validates the scenario document (arg 2 or the alias's default),
/// stages the resolved payload, and posts the spawn command. A bad document
/// fails fast with the loader's message — no half-built world.
fn load_and_stage(
    default_doc: Res<DefaultDoc>,
    resume: Res<ResumeMode>,
    mut carried: ResMut<CarriedVessels>,
    mut pending: ResMut<PendingSpawn>,
    mut commands: MessageWriter<Command>,
    mut cmd: Commands,
) {
    let mut spawn;
    let star_catalog;
    if resume.0 {
        // `-- resume [slug]`: load the world save, re-resolve the recorded
        // scenario through the content build pass (the design's migration
        // posture — current content stands), report any drift by name, and
        // stage the spawn with the saved state riding it.
        let dir = worlds_dir();
        let path = match std::env::args().nth(2) {
            Some(slug) => dir.join(format!("{slug}.json")),
            None => match sounding_sim::world_save::latest_world(&dir) {
                Some(entry) => entry.path,
                None => panic!("no world saves found in {}", dir.display()),
            },
        };
        let world = match sounding_sim::world_save::load_world(&path) {
            Ok(w) => w,
            Err(e) => panic!("world save `{}` failed to load: {e}", path.display()),
        };
        let Some(saved) = world.scenario else {
            panic!(
                "world save `{}` has no scenario state (a vessels-only world save is not resumable)",
                path.display()
            );
        };
        // Re-resolve with the save's per-body records applied (WI 891):
        // snapshot-tier bodies load pinned (bypassing derive), digest-tier
        // bodies regenerate and verify — drift is warned by name, like the
        // content drift below.
        let doc_path = format!("content/scenarios/{}.ron", saved.content.scenario_id);
        let (scenario, body_drift) = match sounding_sim::scenario::load_scenario_resumed(
            std::path::Path::new(&doc_path),
            &ScenarioRoots::default(),
            &saved.bodies,
        ) {
            Ok(x) => x,
            Err(e) => panic!("scenario `{doc_path}` failed to load: {e}"),
        };
        for line in body_drift {
            warn!("body drift since save: {line}");
        }
        let current = sounding_sim::world_save::ContentIdentity::from_scenario(&scenario);
        for line in sounding_sim::world_save::drift_report(&saved.content, &current) {
            warn!("content drift since save: {line}");
        }
        carried.0 = world.vessels;
        info!("resuming `{}` from {}", scenario.id, path.display());
        spawn = ScenarioSpawn::from_scenario(&scenario);
        spawn.resume = Some(saved);
        star_catalog = scenario.star_catalog.clone();
    } else {
        let path = std::env::args()
            .nth(2)
            .unwrap_or_else(|| default_doc.0.to_string());
        let scenario = load(&path);
        star_catalog = scenario.star_catalog.clone();
        spawn = ScenarioSpawn::from_scenario(&scenario);
    }
    pending.0 = Some(spawn);
    // The star sky (WI 1138): the scenario's `star_catalog:` document (or
    // the procedural sky when the scenario names none), observer HOME.
    cmd.insert_resource(crate::star_sky::StarSkySpec::new(
        star_catalog,
        sounding_sim::galaxy::HOME,
    ));
    commands.write(Command::SpawnScenario);
}

/// Loads + validates a scenario document, failing fast with the loader's
/// message (no half-built world).
fn load(path: &str) -> sounding_sim::scenario::Scenario {
    let roots = ScenarioRoots::default();
    let scenario = match load_scenario(std::path::Path::new(path), &roots) {
        Ok(s) => s,
        Err(e) => panic!("scenario `{path}` failed to load: {e}"),
    };
    info!(
        "scenario `{}` ({}) loaded: {} catalog records, {} settings, {} missions",
        scenario.id,
        scenario.name,
        scenario.catalog.ids().count(),
        scenario.catalog.settings.len(),
        scenario.missions.len(),
    );
    scenario
}

/// The world-save directory (the persistence family's fourth member).
fn worlds_dir() -> std::path::PathBuf {
    ScenarioRoots::default().saves.join("worlds")
}

/// F5 quicksave (WI 553): captures the running flight + the carried vessel
/// table into `saves/worlds/<scenario-id>.json` — one slot per scenario,
/// overwrite is the quicksave semantics. Inert (with a log) before the
/// flight exists; a terminal Recovery save is a valid save of a finished run.
fn world_quicksave(
    keys: Res<ButtonInput<KeyCode>>,
    flight: Option<Res<ScenarioFlight>>,
    carried: Res<CarriedVessels>,
) {
    if !keys.just_pressed(KeyCode::F5) {
        return;
    }
    let Some(flight) = flight else {
        info!("quicksave: no flight to save yet");
        return;
    };
    let payload = sounding_sim::world_save::capture(&flight, carried.0.clone());
    match sounding_sim::world_save::save_world(&worlds_dir(), &flight.id, &payload) {
        Ok(path) => info!("world saved: {}", path.display()),
        Err(e) => warn!("world save failed: {e}"),
    }
}

/// Once the director has spawned the flight, dress the scene: ground, the
/// craft's real skin, light, camera, HUD.
#[allow(clippy::too_many_arguments)] // a Bevy system's parameter list (the bus.rs precedent)
fn spawn_visuals(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut scattering: ResMut<Assets<ScatteringMedium>>,
    mut look: ResMut<ChaseLook>,
    mut flight_camera: ResMut<FlightCamera>,
    flight: Res<ScenarioFlight>,
) {
    look.reset(); // start each session at the default view (WI 665)
    *flight_camera = FlightCamera::default();
    crate::ground::spawn_ground(&mut commands, &mut meshes, &mut materials, &asset_server);
    // The planet: an opaque sphere whose surface is sea level (Y = 0).
    commands.spawn((
        Mesh3d(meshes.add(Mesh::from(Sphere {
            radius: flight.params.surface_radius as f32,
        }))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.30, 0.27, 0.22),
            perceptual_roughness: 1.0,
            ..default()
        })),
        Transform::default(),
        WorldPlacement(WorldPos::new(
            FrameId::CENTRAL_BODY,
            DVec3::new(0.0, -flight.params.surface_radius, 0.0),
        )),
    ));

    // One submesh per distinct material, each bound to its own PBR appearance
    // (WI 821) — so a multi-material craft renders honestly in flight (previously
    // the whole hull bound the composite set) and glass cells draw translucent.
    for (material, mesh) in skin_submeshes(&flight.craft.voxels, VoxelSkin::Hull) {
        let mat = pbr_material(material, &asset_server, &mut materials);
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(mat),
            Transform::default(),
            WorldPlacement(mesh_origin(&flight)),
            CraftMarker,
        ));
    }
    // Face panels — plates + trim from the shared seam (WI 825): a saved plate
    // boat flown in a scenario renders its hull.
    for (mesh, mat) in panel_render_pieces(
        &flight.craft.voxels,
        &asset_server,
        &mut materials,
        &mut meshes,
    ) {
        commands.spawn((
            Mesh3d(mesh),
            MeshMaterial3d(mat),
            Transform::default(),
            WorldPlacement(mesh_origin(&flight)),
            CraftMarker,
        ));
    }

    commands.spawn((
        DirectionalLight {
            illuminance: lux::RAW_SUNLIGHT,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_rotation(Quat::from_rotation_x(-0.5) * Quat::from_rotation_y(0.6)),
        // Sun rig (WI 1200): `N` / bus `SetSun` bring out the stars.
        crate::sun_rig::SceneSun,
    ));

    spawn_hud_text(&mut commands, &flight.name);

    let cam = render_world(&flight) + camera::CHASE_OFFSET.as_dvec3();
    let radius = flight.params.surface_radius;
    let centre = DVec3::new(0.0, -radius, 0.0);
    commands.insert_resource(DebugCameraContext(Some((centre, radius))));
    let mut camera = commands.spawn((
        Camera3d::default(),
        Transform::from_translation(cam.as_vec3()).looking_at(Vec3::new(0.0, 4.0, 0.0), Vec3::Y),
        Exposure { ev100: 13.0 },
        Tonemapping::AcesFitted,
        Bloom::NATURAL,
        WorldPlacement(WorldPos::new(FrameId::CENTRAL_BODY, cam)),
        AnchorCamera,
        // Drivable over the bus (`POST /camera`); the chase camera then stays where it was put.
        DebugControllable,
        // The star sky attaches here (WI 1138); the atmosphere composites
        // over it, so the stars fade with daylight.
        crate::star_sky::StarSkyCamera,
    ));
    // The world's atmosphere, centred on the body; an airless world has none.
    if let Some(atmosphere) = AtmosphereParams::from_medium(radius, &flight.params.medium) {
        crate::body_atmosphere::spawn_body_atmosphere(
            &mut camera.commands(),
            &atmosphere,
            centre,
            &mut scattering,
        );
        camera.insert((
            AtmosphereSettings::default(),
            AtmosphereEnvironmentMapLight::default(),
        ));
    }
}

/// The telemetry block (top-left), and the camera line over the help line (bottom-left, one column so
/// a help line that wraps in a narrow window pushes the camera line up).
fn spawn_hud_text(commands: &mut Commands, name: &str) {
    commands.spawn((
        Text::new(format!("scenario: {name}")),
        TextFont {
            font_size: FontSize::Px(18.0),
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.95, 1.0)),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(12.0),
            ..default()
        },
        Hud,
    ));

    let line_font = TextFont {
        font_size: FontSize::Px(14.0),
        ..default()
    };
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(10.0),
            left: Val::Px(12.0),
            right: Val::Px(12.0),
            flex_direction: FlexDirection::Column,
            align_items: AlignItems::FlexStart,
            ..default()
        })
        .with_children(|column| {
            column.spawn((
                Text::new(camera_line(&FlightCamera::default(), None)),
                line_font.clone(),
                TextColor(HELP_COLOR),
                CameraLine,
            ));
            column.spawn((
                Text::new(
                    "Shift/Ctrl throttle · Z/X full/cut · WSAD QE attitude · T hold  R kill  F off · 1/2/3/0 autopilot · C/V tier · ,/. warp · P pause",
                ),
                line_font,
                TextColor(HELP_COLOR),
                HelpLine,
            ));
        });
}

/// The craft's render-frame position (pad-local: the world minus the surface
/// radius along +Y).
fn render_world(flight: &ScenarioFlight) -> DVec3 {
    flight.body.position - DVec3::new(0.0, flight.params.surface_radius, 0.0)
}

/// Mesh origin for the skin: the lattice origin (`position − orientation·dry_com`),
/// the same alignment every skinned scene uses (v0.1.51 fix).
fn mesh_origin(flight: &ScenarioFlight) -> WorldPos {
    let p = render_world(flight) - flight.body.orientation * flight.craft.dry_com;
    WorldPos::new(FrameId::CENTRAL_BODY, p)
}

/// Keyboard + gamepad → the command envelope (WI 739, the play scene's control
/// map). Everything goes through messages: the executor and the director's
/// applicator do the rest (and the bus/MCP shares this exact path).
#[allow(clippy::too_many_arguments)]
fn scenario_input(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    clock: Res<SimClock>,
    flight: Option<Res<ScenarioFlight>>,
    mut commands: MessageWriter<Command>,
    mut attitude_active: Local<bool>,
) {
    let Some(flight) = flight else { return };
    let dt = time.delta_secs_f64();
    let pad = pad_map.sample(&gamepads);

    // Throttle: Shift/Ctrl or the triggers ramp the current value; Z/X or the
    // pad buttons snap it. The current value is read from the spawned craft
    // (the director applied the last command), so the ramp is stateless here.
    let current = flight
        .craft
        .propulsion
        .commands
        .first()
        .map(|c| c.throttle)
        .unwrap_or(0.0);
    let mut ramp = 0.0;
    if keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight) {
        ramp += 1.0;
    }
    if keys.pressed(KeyCode::ControlLeft) || keys.pressed(KeyCode::ControlRight) {
        ramp -= 1.0;
    }
    ramp += (pad.throttle_fwd - pad.throttle_rev) as f64;
    if ramp != 0.0 {
        commands.write(Command::SetThrottle(
            (current + THROTTLE_RATE * dt * ramp).clamp(0.0, 1.0),
        ));
    }
    if keys.just_pressed(KeyCode::KeyZ) || pad.throttle_max {
        commands.write(Command::SetThrottle(1.0));
    }
    if keys.just_pressed(KeyCode::KeyX) || pad.throttle_zero {
        commands.write(Command::SetThrottle(0.0));
    }

    // Manual attitude intent (pitch/yaw/roll about the body axes): WSAD/QE
    // while held, gamepad wins per-axis past the deadzone (WI 617); one zero
    // on release so SAS re-captures.
    let mut manual = DVec3::ZERO;
    if keys.pressed(KeyCode::KeyW) {
        manual.x += 1.0;
    }
    if keys.pressed(KeyCode::KeyS) {
        manual.x -= 1.0;
    }
    if keys.pressed(KeyCode::KeyA) {
        manual.z += 1.0;
    }
    if keys.pressed(KeyCode::KeyD) {
        manual.z -= 1.0;
    }
    if keys.pressed(KeyCode::KeyQ) {
        manual.y += 1.0;
    }
    if keys.pressed(KeyCode::KeyE) {
        manual.y -= 1.0;
    }
    if PadSample::active(pad.pitch) {
        manual.x = -pad.pitch as f64;
    }
    if PadSample::active(pad.roll) {
        manual.z = -pad.roll as f64;
    }
    if PadSample::active(pad.yaw) {
        manual.y = pad.yaw as f64;
    }
    if manual != DVec3::ZERO {
        commands.write(Command::SetAttitude(manual));
        *attitude_active = true;
    } else if *attitude_active {
        commands.write(Command::SetAttitude(DVec3::ZERO));
        *attitude_active = false;
    }

    // SAS mode.
    if keys.just_pressed(KeyCode::KeyT) || pad.sas_toggle {
        let mode = if flight.craft.attitude.sas.mode == SasMode::Hold {
            SasMode::Off
        } else {
            SasMode::Hold
        };
        commands.write(Command::SetSas(mode));
    }
    if keys.just_pressed(KeyCode::KeyR) {
        commands.write(Command::SetSas(SasMode::KillRotation));
    }
    if keys.just_pressed(KeyCode::KeyF) {
        commands.write(Command::SetSas(SasMode::Off));
    }
    // SAS hold-target re-capture policy (WI 564).
    if keys.just_pressed(KeyCode::KeyG) {
        commands.write(Command::SetSasRecapture(
            !flight.craft.attitude.recapture_on_release,
        ));
    }
    // Canned autopilots (WI 565): 1 prograde · 2 retrograde · 3 gravity-turn · 0 off.
    if keys.just_pressed(KeyCode::Digit1) {
        commands.write(Command::SetAutopilot(Some(Autopilot::Prograde)));
    }
    if keys.just_pressed(KeyCode::Digit2) {
        commands.write(Command::SetAutopilot(Some(Autopilot::Retrograde)));
    }
    if keys.just_pressed(KeyCode::Digit3) {
        commands.write(Command::SetAutopilot(Some(Autopilot::GravityTurn(
            GravityTurn::to_apoapsis(120_000.0),
        ))));
    }
    if keys.just_pressed(KeyCode::Digit0) {
        commands.write(Command::SetAutopilot(None));
    }
    // Live PID-gain tuning (WI 566, Tier 2): [ ] tune kp, - = tune kd.
    {
        let (kp, kd) = (flight.craft.attitude.sas.kp, flight.craft.attitude.sas.kd);
        let mut nkp = kp;
        let mut nkd = kd;
        if keys.just_pressed(KeyCode::BracketRight) {
            nkp += 1.0;
        }
        if keys.just_pressed(KeyCode::BracketLeft) {
            nkp -= 1.0;
        }
        if keys.just_pressed(KeyCode::Equal) {
            nkd += 1.0;
        }
        if keys.just_pressed(KeyCode::Minus) {
            nkd -= 1.0;
        }
        if (nkp, nkd) != (kp, kd) {
            commands.write(Command::SetSasGains(nkp.max(0.0), nkd.max(0.0)));
        }
    }

    // Player-selectable control tier (WI 571): C downshifts one rung (toward
    // Direct), V clears the downshift. Never selects below Direct.
    if keys.just_pressed(KeyCode::KeyC) {
        let avail = flight.craft.available_control();
        let current = flight.craft.control.selected.unwrap_or(avail);
        let lower = match current {
            ControlTier::Tunable => ControlTier::Canned,
            ControlTier::Canned => ControlTier::Stabilized,
            ControlTier::Stabilized => ControlTier::Direct,
            ControlTier::Direct | ControlTier::Uncontrolled => ControlTier::Direct,
        };
        commands.write(Command::SetControlTier(Some(lower)));
    }
    if keys.just_pressed(KeyCode::KeyV) {
        commands.write(Command::SetControlTier(None));
    }

    // Time-warp, via the envelope (the executor owns the clock). Scene-side
    // bounds are the play scene's 1–16×; `.` while paused is the step key.
    if !clock.paused {
        if keys.just_pressed(KeyCode::Period) {
            commands.write(Command::SetWarp(
                (clock.warp * 2.0).clamp(MIN_WARP, MAX_WARP),
            ));
        }
        if keys.just_pressed(KeyCode::Comma) {
            commands.write(Command::SetWarp(
                (clock.warp / 2.0).clamp(MIN_WARP, MAX_WARP),
            ));
        }
    }
}

/// Publishes the craft's autonomy state onto the bus bridge each frame
/// (WI 569 via WI 739), so an external client sees the live control tier —
/// exactly what the play scene published.
fn publish_active_flight(flight: Option<Res<ScenarioFlight>>, mut active: ResMut<ActiveFlight>) {
    if let Some(flight) = flight {
        active.0 = Some(ActiveFlightTelemetry::from_flight(&flight.craft));
    }
}

fn track_craft(
    flight: Option<Res<ScenarioFlight>>,
    mut craft: Query<(&mut WorldPlacement, &mut Transform), With<CraftMarker>>,
) {
    let Some(flight) = flight else { return };
    // One entity per material submesh (WI 821) — all share the craft's pose.
    for (mut wp, mut tf) in craft.iter_mut() {
        wp.0 = mesh_origin(&flight);
        tf.rotation = flight.body.orientation.as_quat();
    }
}

/// Mouse, keyboard and pad camera input (WI 2975): a right or middle drag turns the chase view, the
/// wheel zooms, Tab or the pad's target button toggles the target view, Home resets.
#[allow(clippy::too_many_arguments)] // a Bevy system's parameter list (the bus.rs precedent)
fn flight_camera_input(
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    mut flight_camera: ResMut<FlightCamera>,
    mut look: ResMut<ChaseLook>,
) {
    let looking = buttons.pressed(MouseButton::Right) || buttons.pressed(MouseButton::Middle);
    let input = CameraInput {
        toggle: keys.just_pressed(KeyCode::Tab) || pad_map.sample(&gamepads).target_toggle,
        reset: keys.just_pressed(KeyCode::Home),
        drag: if looking { motion.delta } else { Vec2::ZERO },
        scroll: scroll.delta.y,
    };
    apply_input(&mut flight_camera, &mut look, input);
}

fn follow_camera(
    flight: Option<Res<ScenarioFlight>>,
    look: Res<ChaseLook>,
    mut flight_camera: ResMut<FlightCamera>,
    peers: Res<PeerTargets>,
    held: Res<DebugCameraHeld>,
    mut camera: Query<(&mut Transform, &mut WorldPlacement), With<AnchorCamera>>,
) {
    let Some(flight) = flight else { return };
    if held.0 {
        return;
    }
    if let Ok((mut tf, mut placement)) = camera.single_mut() {
        // `PeerTargets` is written in `FrameSystems::Follow`: the target view aims at last frame's peer.
        let peer = peers.nearest().map(|p| p.position);
        let (eye, rotation) = camera_pose(render_world(&flight), &look, &mut flight_camera, peer);
        placement.0 = WorldPos::new(FrameId::CENTRAL_BODY, eye);
        if let Some(rotation) = rotation {
            tf.rotation = rotation;
        }
    }
}

/// The camera line follows the mode and the nearest peer.
fn update_camera_line(
    flight_camera: Res<FlightCamera>,
    peers: Res<PeerTargets>,
    mut line: Query<(&mut Text, &mut TextColor), With<CameraLine>>,
) {
    let Ok((mut text, mut color)) = line.single_mut() else {
        return;
    };
    let nearest = peers.nearest().map(|p| (p.player.as_str(), p.range));
    let wanted = camera_line(&flight_camera, nearest);
    if text.0 != wanted {
        text.0 = wanted;
    }
    let wanted_color = if flight_camera.target_view {
        TARGET_COLOR
    } else {
        HELP_COLOR
    };
    if color.0 != wanted_color {
        color.0 = wanted_color;
    }
}

fn draw_attitude_gizmo(
    flight: Option<Res<ScenarioFlight>>,
    mut gizmos: Gizmos,
    craft: Query<&Transform, With<CraftMarker>>,
) {
    let Some(flight) = flight else { return };
    // Submesh entities share one pose (WI 821) — any one anchors the gizmo.
    if let Some(tf) = craft.iter().next() {
        let pos = tf.translation;
        let nose = (flight.body.orientation.as_quat() * Vec3::Y).normalize_or_zero();
        gizmos.line(pos, pos + nose * 6.0, Color::srgb(0.3, 1.0, 0.3));
        let vel = flight.body.velocity.as_vec3();
        if vel.length() > 1.0 {
            gizmos.line(pos, pos + vel.normalize() * 5.0, Color::srgb(1.0, 0.6, 0.2));
        }
    }
}

/// Short HUD label for a control tier (WI 571).
fn tier_name(tier: ControlTier) -> &'static str {
    match tier {
        ControlTier::Uncontrolled => "UNCONTROLLED",
        ControlTier::Direct => "direct",
        ControlTier::Stabilized => "stabilized",
        ControlTier::Canned => "canned",
        ControlTier::Tunable => "tunable",
    }
}

fn gauge(fraction: f64) -> String {
    let filled = (fraction * 10.0).round().clamp(0.0, 10.0) as usize;
    format!("[{}{}]", "#".repeat(filled), "-".repeat(10 - filled))
}

/// Altitude/distance in km if large, else m.
fn fmt_alt(m: f64) -> String {
    if m.abs() >= 10_000.0 {
        format!("{:.0} km", m / 1_000.0)
    } else {
        format!("{m:.0} m")
    }
}

/// Specific orbital energy, J/kg.
fn specific_energy(flight: &ScenarioFlight) -> f64 {
    let r = flight.body.position.length();
    if r <= 0.0 {
        return 0.0;
    }
    0.5 * flight.body.velocity.length_squared() - flight.params.mu / r
}

/// (apoapsis_alt, periapsis_alt) above the surface in metres if the orbit is
/// bound, else `None`. Derived from the current 3D state.
fn apsides(flight: &ScenarioFlight) -> Option<(f64, f64)> {
    let r = flight.body.position.length();
    let energy = specific_energy(flight);
    if energy >= 0.0 || r <= 0.0 {
        return None; // unbound (escape)
    }
    let mu = flight.params.mu;
    let a = -mu / (2.0 * energy);
    let h = flight.body.position.cross(flight.body.velocity).length();
    let e = (1.0 + 2.0 * energy * h * h / (mu * mu)).max(0.0).sqrt();
    let apo = a * (1.0 + e) - flight.params.surface_radius;
    let peri = a * (1.0 - e) - flight.params.surface_radius;
    Some((apo, peri))
}

fn tilt_degrees(flight: &ScenarioFlight) -> f64 {
    let r = flight.body.position.length();
    if r <= 0.0 {
        return 0.0;
    }
    let up = flight.body.position / r;
    let nose = (flight.body.orientation * DVec3::Y).normalize_or_zero();
    nose.dot(up).clamp(-1.0, 1.0).acos().to_degrees()
}

fn update_hud(
    flight: Option<Res<ScenarioFlight>>,
    clock: Res<SimClock>,
    mut hud: Query<&mut Text, With<Hud>>,
) {
    let (Some(flight), Ok(mut text)) = (flight, hud.single_mut()) else {
        return;
    };
    let paused = crate::pause::paused_banner(&clock);
    let phase = match flight.session.phase {
        Phase::Build => "BUILD",
        Phase::Launch => "LAUNCH",
        Phase::Flight => "FLIGHT",
        Phase::Recovery => match flight.session.outcome {
            Outcome::Landed => "RECOVERY (landed)",
            Outcome::Crashed => "RECOVERY (crashed)",
            Outcome::None => "RECOVERY",
        },
    };
    let throttle = flight
        .craft
        .propulsion
        .commands
        .first()
        .map(|c| c.throttle)
        .unwrap_or(0.0);
    let fuel = flight.craft.propulsion.propellant();
    let fuel_cap = flight
        .craft
        .propulsion
        .graph
        .reservoirs
        .first()
        .map(|r| r.capacity)
        .unwrap_or(1.0);
    let flameout = throttle > 0.0 && fuel <= 1.0;
    let dv = flight.craft.propulsion.delta_v(flight.craft.dry_mass);
    let altitude = flight.pad.altitude(&flight.body);
    let medium = match flight.params.medium.sample_altitude(altitude).medium {
        MediumKind::Vacuum => "vacuum",
        MediumKind::Atmosphere => "atmosphere",
        MediumKind::Liquid => "ocean",
    };
    let r = flight.body.position.length();
    let up = if r > 0.0 {
        flight.body.position / r
    } else {
        DVec3::Y
    };
    let v_speed = flight.body.velocity.dot(up);
    let orbit_line = match apsides(&flight) {
        Some((apo, peri)) if peri >= 0.0 => {
            format!(
                "orbit:    ORBIT  apo {} / peri {}",
                fmt_alt(apo),
                fmt_alt(peri)
            )
        }
        Some((apo, _)) => format!("orbit:    suborbital  apoapsis {}", fmt_alt(apo)),
        None => "orbit:    escape".to_string(),
    };
    let tier = flight.craft.resolve_control();
    let sas = if !tier.allows_stabilization() {
        "unavail"
    } else {
        match flight.craft.attitude.sas.mode {
            SasMode::Off => "off",
            SasMode::KillRotation => "kill-rot",
            SasMode::Hold => "hold",
            SasMode::Point(_) => "point",
        }
    };
    let recap = if flight.craft.attitude.recapture_on_release {
        "recap"
    } else {
        "return"
    };
    let ctrl = tier_name(flight.craft.available_control());
    let sel = match flight.craft.control.selected {
        None => "auto",
        Some(t) => tier_name(t),
    };
    let eff = tier_name(tier);
    let assist = if flight.craft.assist_offline() {
        "  ASSIST OFFLINE (low power)"
    } else {
        ""
    };
    let (elec, elec_cap) = flight
        .craft
        .control
        .battery
        .and_then(|id| flight.craft.propulsion.graph.reservoirs.get(id.0))
        .map(|r| (r.amount, r.capacity))
        .unwrap_or((0.0, 0.0));
    let (kp, kd) = (flight.craft.attitude.sas.kp, flight.craft.attitude.sas.kd);
    let ap = match flight.craft.autopilot {
        None => "off".to_string(),
        Some(Autopilot::GravityTurn(_)) => "grav-turn".to_string(),
        Some(a) => format!("{a:?}").to_lowercase(),
    };
    let settings: String = flight
        .settings
        .iter()
        .map(|(name, s)| match &s.rationale {
            Some(r) => format!("\n  {name} ×{} — {r}", s.factor),
            None => format!("\n  {name} ×{}", s.factor),
        })
        .collect();
    let settings = if settings.is_empty() {
        String::new()
    } else {
        format!("\nsettings:{settings}")
    };
    // Mission lines (WI 551): name, state, and latched progress; plus the
    // most recent lore beat once one surfaces.
    let missions: String = flight
        .missions
        .iter()
        .map(|m| {
            format!(
                "\n  {} — {} ({:.0}%)",
                m.def.name,
                m.state,
                m.nodes.progress(&m.def.objective) * 100.0
            )
        })
        .collect();
    let missions = if missions.is_empty() {
        String::new()
    } else {
        format!("\nmissions:{missions}")
    };
    let lore = match &flight.lore {
        Some(beat) => format!("\n» {beat}"),
        None => String::new(),
    };
    text.0 = format!(
        "scenario: {name}\nphase:    {phase}{paused}\nthrottle: {tbar} {pct:3.0}%{note}\nfuel:     {fbar} {fuel:6.0} kg\npower:    {pbar} {elec:5.0} / {elec_cap:.0}\n\u{0394}v:       {dv:6.0} m/s\nG-force:  {g:5.1} g\naltitude: {alt}\nv-speed:  {v_speed:+7.0} m/s\nspeed:    {speed:7.1} m/s\n{orbit_line}\nenergy:   {energy:8.2} MJ/kg\nmedium:   {medium}   tilt {tilt:.0}\u{00b0}   SAS {sas} ({recap})\ncontrol:  avail {ctrl}  sel {sel}  eff {eff}   autopilot {ap}   gains kp={kp:.0}/kd={kd:.0}{assist}{settings}{missions}{lore}",
        name = flight.name,
        tbar = gauge(throttle),
        pct = throttle * 100.0,
        note = if flameout { "  FLAMEOUT" } else { "" },
        fbar = gauge(fuel / fuel_cap),
        pbar = gauge(if elec_cap > 0.0 { elec / elec_cap } else { 0.0 }),
        g = flight.g_force,
        alt = fmt_alt(altitude),
        speed = flight.body.velocity.length(),
        energy = specific_energy(&flight) / 1.0e6,
        tilt = tilt_degrees(&flight),
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use sounding_sim::sim::CentralBody;

    /// The flight's frame is the same in every launch only if nothing that reads
    /// or writes the flight runs in an order left to the executor.
    #[test]
    fn the_scenario_scene_leaves_no_flight_data_to_system_order() {
        let body = CentralBody::EARTHLIKE;
        let mut app = App::new();
        app.init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .add_plugins(sounding_sim::sim::OrbitPlugin {
                central_body: body,
                initial_orbit: sounding_sim::orbit::Orbit::from_state(
                    body.mu,
                    bevy::math::DVec2::new(body.radius + 200_000.0, 0.0),
                    bevy::math::DVec2::new(0.0, 8_200.0),
                    0.0,
                )
                .unwrap(),
            })
            .add_plugins(sounding_sim::command::FlightControlPlugin)
            .add_plugins(ScenarioScenePlugin::default());
        let conflicts = crate::schedule_check::unordered_conflicts(&mut app);
        let c = app.world().components();
        let watched = [
            (c.component_id::<SimClock>(), "SimClock"),
            (
                c.component_id::<bevy::ecs::message::Messages<Command>>(),
                "Messages<Command>",
            ),
            (c.component_id::<ScenarioFlight>(), "ScenarioFlight"),
        ];
        assert!(watched.iter().all(|(id, _)| id.is_some()), "{watched:?}");
        let pairs = crate::schedule_check::on_watched(&conflicts, &watched);
        assert!(pairs.is_empty(), "unordered pairs on {pairs:?}");
    }

    /// The camera input system reads the devices: a right drag turns the chase view, Tab toggles the
    /// target view.
    #[test]
    fn camera_input_reads_the_mouse_and_keys() {
        use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
        let mut app = App::new();
        app.init_resource::<ButtonInput<KeyCode>>()
            .init_resource::<ButtonInput<MouseButton>>()
            .init_resource::<AccumulatedMouseMotion>()
            .init_resource::<AccumulatedMouseScroll>()
            .init_resource::<GamepadMap>()
            .init_resource::<ChaseLook>()
            .init_resource::<FlightCamera>()
            .add_systems(Update, flight_camera_input);
        app.world_mut()
            .resource_mut::<ButtonInput<MouseButton>>()
            .press(MouseButton::Right);
        app.world_mut()
            .resource_mut::<AccumulatedMouseMotion>()
            .delta = Vec2::new(50.0, 0.0);
        app.update();
        assert!((app.world().resource::<ChaseLook>().yaw - 0.5).abs() < 1e-6);
        assert!(!app.world().resource::<FlightCamera>().target_view);
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .press(KeyCode::Tab);
        app.update();
        assert!(app.world().resource::<FlightCamera>().target_view);
        app.world_mut()
            .resource_mut::<ButtonInput<MouseButton>>()
            .release(MouseButton::Right);
        app.world_mut()
            .resource_mut::<ButtonInput<MouseButton>>()
            .clear();
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .clear();
        app.world_mut().resource_mut::<FlightCamera>().target_view = false;
        app.update();
        let yaw = app.world().resource::<ChaseLook>().yaw;
        assert!((yaw - 0.5).abs() < 1e-6, "no button held, no turn: {yaw}");
        app.world_mut()
            .resource_mut::<ButtonInput<MouseButton>>()
            .press(MouseButton::Middle);
        app.update();
        let yaw = app.world().resource::<ChaseLook>().yaw;
        assert!((yaw - 1.0).abs() < 1e-6, "middle drag turns too: {yaw}");
    }

    /// The camera line follows the mode and names the nearest peer, in the target colour.
    #[test]
    fn the_camera_line_follows_the_mode() {
        let mut app = App::new();
        app.init_resource::<FlightCamera>()
            .init_resource::<PeerTargets>()
            .add_systems(Update, update_camera_line);
        let line = app
            .world_mut()
            .spawn((Text::new(String::new()), TextColor(HELP_COLOR), CameraLine))
            .id();
        app.update();
        let read = |app: &App| {
            let world = app.world();
            (
                world.get::<Text>(line).unwrap().0.clone(),
                world.get::<TextColor>(line).unwrap().0,
            )
        };
        assert!(read(&app).0.starts_with("camera: chase"));
        assert_eq!(read(&app).1, HELP_COLOR);
        app.world_mut().resource_mut::<FlightCamera>().target_view = true;
        app.world_mut()
            .resource_mut::<PeerTargets>()
            .0
            .push(crate::net::PeerTarget {
                vessel_id: "v".into(),
                player: "bravo".into(),
                who: "bravo · bob".into(),
                state: "parked".into(),
                position: DVec3::ZERO,
                velocity: DVec3::ZERO,
                range: 850.0,
                closing: 0.0,
            });
        app.update();
        let (text, color) = read(&app);
        assert!(text.starts_with("camera: TARGET bravo 850 m"), "{text}");
        assert_eq!(color, TARGET_COLOR);
    }

    /// The HUD laid out headless: the camera line sits over the help line in the bottom-left, both
    /// inside the window and clear of each other and of the telemetry block, the help line where it
    /// was before the camera line (bottom 10 px, left 12 px).
    #[test]
    fn the_camera_and_help_lines_fit_and_keep_the_help_line_in_place() {
        use crate::ui_layout::{fits, headless_ui_app, overlap, rect};
        // A full telemetry block, as `update_hud` writes it with two missions.
        let telemetry = [
            "scenario: Play — fly by hand",
            "phase:    FLIGHT",
            "throttle: [##########] 100%",
            "fuel:     [##########]   4858 kg",
            "power:    [##########]   116 / 120",
            "\u{0394}v:          1366 m/s",
            "G-force:    1.6 g",
            "altitude: 12 m",
            "v-speed:      +12 m/s",
            "speed:       12.0 m/s",
            "orbit:    suborbital  apoapsis 22 m",
            "energy:     -62.67 MJ/kg",
            "medium:   atmosphere   tilt 0\u{00b0}   SAS hold (recap)",
            "control:  avail tunable  sel auto  eff tunable   autopilot off   gains kp=8/kd=6",
            "missions:",
            "  Reach space — active (40%)",
            "  Land safely — pending (0%)",
        ]
        .join("\n");
        for (w, h) in [(1280_u32, 720_u32), (1080, 720)] {
            let mut app = headless_ui_app(w, h);
            app.add_systems(Startup, |mut commands: Commands| {
                spawn_hud_text(&mut commands, "Play — fly by hand");
            });
            app.update();
            let world = app.world_mut();
            let hud = world
                .query_filtered::<Entity, With<Hud>>()
                .single(world)
                .expect("the telemetry block");
            world.get_mut::<Text>(hud).unwrap().0 = telemetry.clone();
            for _ in 0..2 {
                app.update();
            }
            let world = app.world_mut();
            let camera = world
                .query_filtered::<Entity, With<CameraLine>>()
                .single(world)
                .expect("the camera line");
            let help = world
                .query_filtered::<Entity, With<HelpLine>>()
                .single(world)
                .expect("the help line");
            let (c, hl, t) = (rect(&app, camera), rect(&app, help), rect(&app, hud));
            for (name, r) in [("camera line", c), ("help line", hl), ("telemetry", t)] {
                assert!(
                    r.width() > 0.0 && r.height() > 0.0,
                    "{name} laid out: {r:?}"
                );
                assert!(fits(r, w, h), "{w}x{h}: {name} {r:?}");
            }
            assert!(
                !overlap(c, hl),
                "{w}x{h}: camera line {c:?} on help line {hl:?}"
            );
            assert!(
                !overlap(c, t),
                "{w}x{h}: camera line {c:?} on telemetry {t:?}"
            );
            assert!(
                c.max.y <= hl.min.y,
                "{w}x{h}: camera line {c:?} above help {hl:?}"
            );
            assert!(
                (hl.max.y - (h as f32 - 10.0)).abs() < 0.5 && (hl.min.x - 12.0).abs() < 0.5,
                "{w}x{h}: help line {hl:?}"
            );
        }
    }
}
