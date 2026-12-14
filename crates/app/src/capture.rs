//! Off-screen capture mode for the visual-test lane (WI 2991, from spike WI 2989).
//!
//! `SOUNDING_CAPTURE=<plan.json>` runs the app with no OS window: winit is disabled, a schedule
//! runner drives the loop at 60 Hz, `Time` advances exactly 1/60 s per frame, pipelines compile
//! synchronously, and every camera that would draw to the primary window draws to one shared
//! image instead. A primary `Window` entity still exists (with no raw handle, so the renderer
//! makes no surface for it), so systems that read the window's resolution see the target's size.
//!
//! The plan names debug commands to apply at fixed frames (the `POST /debug` body form) and shots
//! to take at fixed frames. A shot is taken only when every [`Readiness`] source has reported
//! nothing pending for the plan's readiness window; otherwise it is refused and recorded as not
//! ready. Each shot writes `<name>.png` and `<name>.json` (the sidecar) into the plan's output
//! directory, each under a temporary name first, and the app exits once every shot is resolved.
//!
//! Without the variable none of this is added; scene systems that publish readiness run only
//! while a [`Readiness`] resource exists.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use bevy::app::{PluginGroupBuilder, ScheduleRunnerPlugin};
use bevy::asset::{LoadState, UntypedAssetId};
use bevy::camera::{CameraUpdateSystems, RenderTarget};
use bevy::diagnostic::{update_frame_count, FrameCount};
use bevy::ecs::message::message_update_system;
use bevy::prelude::*;
use bevy::render::render_resource::{TextureFormat, TextureUsages};
use bevy::render::view::screenshot::{Screenshot, ScreenshotCaptured};
use bevy::render::RenderPlugin;
use bevy::time::TimeUpdateStrategy;
use bevy::ui::{IsDefaultUiCamera, UiSystems};
use bevy::window::{exit_on_all_closed, PrimaryWindow, WindowRef, WindowResolution};
use bevy::winit::WinitPlugin;
use serde::Deserialize;
use sounding_sim::sim::SimSystems;

use crate::debug_control::DebugCommand;

/// The environment variable naming the capture plan file.
pub const ENV: &str = "SOUNDING_CAPTURE";
/// Exit code when the plan cannot be used (nothing ran).
pub const EXIT_PLAN_ERROR: i32 = 64;
/// Exit code when at least one shot was refused as not ready.
pub const EXIT_NOT_READY: i32 = 3;
/// Exit code when a requested shot's image never arrived.
pub const EXIT_WRITE_TIMEOUT: i32 = 4;
/// Frames to wait for the last requested image before giving up.
const WRITE_TIMEOUT_FRAMES: u32 = 600;
/// The fixed frame period of the capture runner and clock.
const FRAME: Duration = Duration::from_nanos(1_000_000_000 / 60);

/// The version a HUD shows: the crate's own, or in capture mode [`CAPTURE_VERSION_LABEL`], so a
/// version bump alone moves no captured frame.
#[derive(Resource, Clone, Copy, Debug, PartialEq)]
pub struct VersionLabel(pub &'static str);

impl Default for VersionLabel {
    fn default() -> Self {
        Self(env!("CARGO_PKG_VERSION"))
    }
}

/// The version label in capture mode.
pub const CAPTURE_VERSION_LABEL: &str = "0.0.0-capture";

/// The plan file as written.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PlanFile {
    size: [u32; 2],
    out_dir: PathBuf,
    #[serde(default)]
    actions: Vec<ActionSpec>,
    shots: Vec<ShotSpec>,
    #[serde(default = "default_window")]
    ready_window: u32,
}

fn default_window() -> u32 {
    300
}

/// One debug command applied at a frame.
#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ActionSpec {
    pub frame: u32,
    pub debug: DebugCommand,
}

/// One named shot taken at a frame.
#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ShotSpec {
    pub frame: u32,
    pub name: String,
}

/// A validated capture plan.
#[derive(Clone, Debug, PartialEq)]
pub struct CapturePlan {
    pub size: (u32, u32),
    pub out_dir: PathBuf,
    pub actions: Vec<ActionSpec>,
    pub shots: Vec<ShotSpec>,
    pub ready_window: u32,
}

/// Why a plan cannot be used.
#[derive(Debug, PartialEq)]
pub enum PlanError {
    Read(String),
    Json(String),
    ZeroSize,
    NoShots,
    FrameZero(String),
    DuplicateShot(String),
}

impl std::fmt::Display for PlanError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PlanError::Read(e) => write!(f, "cannot read the plan: {e}"),
            PlanError::Json(e) => write!(f, "the plan is not valid: {e}"),
            PlanError::ZeroSize => write!(f, "the plan's size has a zero side"),
            PlanError::NoShots => write!(f, "the plan has no shots"),
            PlanError::FrameZero(what) => write!(f, "{what} is at frame 0; frames start at 1"),
            PlanError::DuplicateShot(name) => write!(f, "two shots are named {name:?}"),
        }
    }
}

/// Parses and validates a plan's JSON text.
pub fn parse_plan(text: &str) -> Result<CapturePlan, PlanError> {
    let file: PlanFile = serde_json::from_str(text).map_err(|e| PlanError::Json(e.to_string()))?;
    if file.size[0] == 0 || file.size[1] == 0 {
        return Err(PlanError::ZeroSize);
    }
    if file.shots.is_empty() {
        return Err(PlanError::NoShots);
    }
    if let Some(i) = file.actions.iter().position(|a| a.frame == 0) {
        return Err(PlanError::FrameZero(format!("action {i}")));
    }
    let mut names = BTreeSet::new();
    for shot in &file.shots {
        if shot.frame == 0 {
            return Err(PlanError::FrameZero(format!("shot {:?}", shot.name)));
        }
        if !names.insert(shot.name.as_str()) {
            return Err(PlanError::DuplicateShot(shot.name.clone()));
        }
    }
    Ok(CapturePlan {
        size: (file.size[0], file.size[1]),
        out_dir: file.out_dir,
        actions: file.actions,
        shots: file.shots,
        ready_window: file.ready_window,
    })
}

/// The plan named by [`ENV`], or `None` when the variable is unset.
pub fn plan_from_env() -> Option<Result<CapturePlan, PlanError>> {
    let path = std::env::var_os(ENV)?;
    Some(
        std::fs::read_to_string(&path)
            .map_err(|e| PlanError::Read(format!("{}: {e}", Path::new(&path).display())))
            .and_then(|text| parse_plan(&text)),
    )
}

/// The app's plugins (`crate::app_plugins`) with winit disabled, a handle-less primary window of
/// `size`, and synchronous pipeline compilation.
pub fn default_plugins(size: (u32, u32)) -> PluginGroupBuilder {
    crate::app_plugins()
        .set(WindowPlugin {
            primary_window: Some(Window {
                resolution: WindowResolution::new(size.0, size.1).with_scale_factor_override(1.0),
                ..default()
            }),
            ..default()
        })
        .set(RenderPlugin {
            synchronous_pipeline_compilation: true,
            ..default()
        })
        .disable::<WinitPlugin>()
}

/// Pending work reported by the scene's sources this frame. A source reports every frame while
/// it has a count to give; one that does not report counts as nothing pending.
#[derive(Resource, Default, Debug)]
pub struct Readiness {
    pending: BTreeMap<&'static str, u32>,
    errors: BTreeSet<String>,
}

impl Readiness {
    /// Adds `count` pending items for `source` this frame.
    pub fn report(&mut self, source: &'static str, count: u32) {
        *self.pending.entry(source).or_default() += count;
    }

    /// Records an error that a shot's sidecar carries (a failed load, a failed bake).
    pub fn error(&mut self, message: impl Into<String>) {
        self.errors.insert(message.into());
    }
}

/// The last frame on which each source reported pending work.
#[derive(Resource, Default, Debug)]
struct ReadyTrack {
    last_pending: BTreeMap<&'static str, u32>,
}

/// Whether a shot at `frame` may be taken: every source reported nothing pending on each of the
/// `window` frames ending at `frame`, and at least `window` frames have run. Otherwise the
/// sources that were pending inside the window, each with the last frame it was.
pub fn gate(
    frame: u32,
    window: u32,
    last_pending: &BTreeMap<&'static str, u32>,
) -> Result<(), Vec<(String, u32)>> {
    if frame < window {
        return Err(vec![(format!("fewer than {window} frames run"), frame)]);
    }
    let first = frame + 1 - window;
    let pending: Vec<(String, u32)> = last_pending
        .iter()
        .filter(|(_, &last)| last >= first)
        .map(|(s, &last)| (s.to_string(), last))
        .collect();
    if pending.is_empty() {
        Ok(())
    } else {
        Err(pending)
    }
}

/// How each shot of the plan ended.
#[derive(Clone, Debug, PartialEq)]
pub enum ShotState {
    Waiting,
    Requested,
    Written,
    NotReady,
}

/// What the app does once nothing more is due: keep running, or exit with a code.
pub fn exit_decision(states: &[ShotState], frame: u32, last_shot_frame: u32) -> Option<i32> {
    let unresolved = states
        .iter()
        .any(|s| matches!(s, ShotState::Waiting | ShotState::Requested));
    if unresolved {
        if frame > last_shot_frame + WRITE_TIMEOUT_FRAMES {
            return Some(EXIT_WRITE_TIMEOUT);
        }
        return None;
    }
    if states.contains(&ShotState::NotReady) {
        Some(EXIT_NOT_READY)
    } else {
        Some(0)
    }
}

/// The image every primary-window camera draws to.
#[derive(Resource, Clone)]
pub struct CaptureTarget(pub Handle<Image>);

#[derive(Component)]
struct Retargeted;

/// The plan and each shot's progress.
#[derive(Resource)]
struct CaptureRun {
    plan: CapturePlan,
    states: Vec<ShotState>,
    first_ready_streak: Option<u32>,
}

/// Adds the capture mode. Pair with [`default_plugins`].
pub struct CapturePlugin {
    pub plan: CapturePlan,
}

impl Plugin for CapturePlugin {
    fn build(&self, app: &mut App) {
        let plan = self.plan.clone();
        app.add_plugins(ScheduleRunnerPlugin::run_loop(FRAME))
            .insert_resource(TimeUpdateStrategy::ManualDuration(FRAME));
        let mut image = Image::new_target_texture(
            plan.size.0,
            plan.size.1,
            TextureFormat::Rgba8UnormSrgb,
            None,
        );
        image.texture_descriptor.usage |= TextureUsages::COPY_SRC;
        let handle = app.world_mut().resource_mut::<Assets<Image>>().add(image);
        if let Err(e) = std::fs::create_dir_all(&plan.out_dir) {
            error!(
                "capture: cannot make {}: {e}",
                plan.out_dir.as_path().display()
            );
        }
        info!(
            "capture: {}x{}, {} actions, {} shots, ready window {} frames, out {}",
            plan.size.0,
            plan.size.1,
            plan.actions.len(),
            plan.shots.len(),
            plan.ready_window,
            plan.out_dir.as_path().display()
        );
        let states = vec![ShotState::Waiting; plan.shots.len()];
        app.insert_resource(CaptureTarget(handle))
            .insert_resource(VersionLabel(CAPTURE_VERSION_LABEL))
            .insert_resource(CaptureRun {
                plan,
                states,
                first_ready_streak: None,
            })
            .init_resource::<Readiness>()
            .init_resource::<ReadyTrack>();
        add_frame_systems(app);
    }
}

/// Capture's systems in the frame, apart from the runner and the render target, so a
/// test can build a scene's schedules with them.
pub(crate) fn add_frame_systems(app: &mut App) {
    app.add_systems(First, clear_readiness.after(message_update_system))
        .add_systems(PreUpdate, apply_actions)
        .add_systems(
            Update,
            (
                publish_material_deps::<StandardMaterial>,
                publish_world_roots,
            )
                .chain()
                .in_set(SimSystems::Report),
        )
        .add_systems(
            PostUpdate,
            (retarget_cameras, pick_default_ui_camera)
                .chain()
                .before(CameraUpdateSystems)
                .before(UiSystems::Prepare),
        )
        .add_systems(PostUpdate, (track_readiness, take_shots).chain())
        // Before the count moves on, so they read the frame `take_shots` read.
        .add_systems(
            Last,
            (exit_when_done.before(exit_on_all_closed), log_frames).before(update_frame_count),
        );
    sounding_sim::sim::order_sim_systems(app);
}

fn clear_readiness(mut readiness: ResMut<Readiness>) {
    readiness.pending.clear();
}

fn apply_actions(
    run: Res<CaptureRun>,
    frame: Res<FrameCount>,
    mut out: MessageWriter<DebugCommand>,
) {
    for action in run.plan.actions.iter().filter(|a| a.frame == frame.0) {
        info!("capture: frame {} applies {:?}", frame.0, action.debug);
        out.write(action.debug.clone());
    }
}

/// Counts the dependencies of every `M` material that the asset server is still loading;
/// a failed load is recorded as an error. Ids the server does not track count as loaded.
pub fn publish_material_deps<M: Asset>(
    materials: Res<Assets<M>>,
    server: Res<AssetServer>,
    mut readiness: ResMut<Readiness>,
) {
    let mut pending = 0;
    for (_, material) in materials.iter() {
        material.visit_dependencies(&mut |id| {
            count_dependency(&server, id, &mut pending, &mut readiness)
        });
    }
    readiness.report("assets", pending);
}

fn count_dependency(
    server: &AssetServer,
    id: UntypedAssetId,
    pending: &mut u32,
    readiness: &mut Readiness,
) {
    match classify_load(server.get_load_state(id).as_ref()) {
        DepState::Done => {}
        DepState::Pending => *pending += 1,
        DepState::Failed(e) => readiness.error(format!("asset load failed: {e}")),
    }
}

/// How a dependency counts toward readiness.
#[derive(Debug, PartialEq)]
pub enum DepState {
    Done,
    Pending,
    Failed(String),
}

/// A dependency's load state as readiness counts it: an id the server does not track (an asset
/// added in code) and a loaded one are done; one not yet loaded or loading is pending.
pub fn classify_load(state: Option<&LoadState>) -> DepState {
    match state {
        None | Some(LoadState::Loaded) => DepState::Done,
        Some(LoadState::NotLoaded | LoadState::Loading) => DepState::Pending,
        Some(LoadState::Failed(e)) => DepState::Failed(e.to_string()),
    }
}

/// Counts scene roots (`WorldAssetRoot`, glTF scenes) not yet loaded with their dependencies.
fn publish_world_roots(
    roots: Query<&WorldAssetRoot>,
    server: Res<AssetServer>,
    mut readiness: ResMut<Readiness>,
) {
    let mut pending = 0;
    for root in &roots {
        let id = root.0.id();
        match server.get_load_state(id) {
            None => {}
            Some(LoadState::Failed(e)) => readiness.error(format!("scene load failed: {e}")),
            Some(_) if !server.is_loaded_with_dependencies(id) => pending += 1,
            Some(_) => {}
        }
    }
    readiness.report("assets", pending);
}

fn track_readiness(
    frame: Res<FrameCount>,
    readiness: Res<Readiness>,
    mut track: ResMut<ReadyTrack>,
    mut run: ResMut<CaptureRun>,
) {
    let mut any = false;
    for (&source, &count) in &readiness.pending {
        if count > 0 {
            track.last_pending.insert(source, frame.0);
            any = true;
        }
    }
    if any {
        run.first_ready_streak = None;
    } else if run.first_ready_streak.is_none() {
        run.first_ready_streak = Some(frame.0);
    }
}

#[allow(clippy::too_many_arguments)]
fn take_shots(
    frame: Res<FrameCount>,
    target: Res<CaptureTarget>,
    readiness: Res<Readiness>,
    track: Res<ReadyTrack>,
    mut run: ResMut<CaptureRun>,
    sky: Res<crate::bus::BusSky>,
    camera: Res<crate::bus::BusCamera>,
    mut commands: Commands,
) {
    let due: Vec<usize> = (0..run.plan.shots.len())
        .filter(|&i| run.plan.shots[i].frame == frame.0 && run.states[i] == ShotState::Waiting)
        .collect();
    for i in due {
        let shot = run.plan.shots[i].clone();
        let verdict = gate(frame.0, run.plan.ready_window, &track.last_pending);
        let sidecar = serde_json::json!({
            "name": shot.name,
            "frame": frame.0,
            "ready": verdict.is_ok(),
            "not_ready": verdict.as_ref().err().map(|p| p
                .iter()
                .map(|(s, f)| serde_json::json!({"source": s, "last_pending_frame": f}))
                .collect::<Vec<_>>()),
            "ready_window": run.plan.ready_window,
            "first_ready_streak": run.first_ready_streak,
            "pending_now": &readiness.pending,
            "last_pending": &track.last_pending,
            "errors": &readiness.errors,
            "sky": json_or_string(&sky.current()),
            "camera": json_or_string(&camera.current()),
        });
        let dir = run.plan.out_dir.clone();
        if let Err(e) = write_atomic(&dir, &format!("{}.json", shot.name), |p| {
            std::fs::write(p, serde_json::to_vec_pretty(&sidecar).unwrap_or_default())
        }) {
            error!("capture: cannot write the sidecar for {}: {e}", shot.name);
        }
        match verdict {
            Ok(()) => {
                info!("capture: frame {} shot {}", frame.0, shot.name);
                run.states[i] = ShotState::Requested;
                let name = shot.name.clone();
                commands.spawn(Screenshot::image(target.0.clone())).observe(
                    move |captured: On<ScreenshotCaptured>, mut run: ResMut<CaptureRun>| {
                        let file = format!("{name}.png");
                        let result = captured
                            .image
                            .clone()
                            .try_into_dynamic()
                            .map_err(|e| e.to_string())
                            .and_then(|img| {
                                write_atomic(&dir, &file, |p| {
                                    img.to_rgb8()
                                        .save(p)
                                        .map_err(|e| std::io::Error::other(e.to_string()))
                                })
                                .map_err(|e| e.to_string())
                            });
                        match result {
                            Ok(()) => {
                                info!("capture: wrote {file}");
                                run.states[i] = ShotState::Written;
                            }
                            Err(e) => error!("capture: cannot write {file}: {e}"),
                        }
                    },
                );
            }
            Err(pending) => {
                warn!(
                    "capture: frame {} shot {} refused, not ready: {pending:?}",
                    frame.0, shot.name
                );
                run.states[i] = ShotState::NotReady;
            }
        }
    }
}

/// Writes `name` in `dir` through `write` on a temporary name (`.tmp-<name>`, keeping the
/// extension last so an image encoder still sees it), then renames it into place.
fn write_atomic(
    dir: &Path,
    name: &str,
    write: impl FnOnce(&Path) -> std::io::Result<()>,
) -> std::io::Result<()> {
    let tmp = dir.join(format!(".tmp-{name}"));
    write(&tmp)?;
    std::fs::rename(&tmp, dir.join(name))
}

fn json_or_string(text: &str) -> serde_json::Value {
    serde_json::from_str(text).unwrap_or_else(|_| serde_json::Value::String(text.to_owned()))
}

fn exit_when_done(frame: Res<FrameCount>, run: Res<CaptureRun>, mut exit: MessageWriter<AppExit>) {
    let last = run.plan.shots.iter().map(|s| s.frame).max().unwrap_or(0);
    if let Some(code) = exit_decision(&run.states, frame.0, last) {
        info!("capture: done at frame {}, exit {code}", frame.0);
        exit.write(match std::num::NonZero::new(code as u8) {
            None => AppExit::Success,
            Some(c) => AppExit::Error(c),
        });
    }
}

fn log_frames(frame: Res<FrameCount>, mut start: Local<Option<Instant>>) {
    let t0 = *start.get_or_insert_with(Instant::now);
    if frame.0.is_multiple_of(300) {
        info!(
            "capture: frame {} wall {:.3} s",
            frame.0,
            t0.elapsed().as_secs_f64()
        );
    }
}

/// Cameras not yet moved to the capture target.
type UnretargetedCameras<'w, 's> =
    Query<'w, 's, (Entity, &'static mut RenderTarget), (With<Camera>, Without<Retargeted>)>;

fn retarget_cameras(
    target: Res<CaptureTarget>,
    primary: Query<Entity, With<PrimaryWindow>>,
    mut cams: UnretargetedCameras,
    mut commands: Commands,
) {
    let primary = primary.single().ok();
    for (e, mut rt) in &mut cams {
        let to_primary = match &*rt {
            RenderTarget::Window(WindowRef::Primary) => true,
            RenderTarget::Window(WindowRef::Entity(w)) => Some(*w) == primary,
            _ => false,
        };
        if to_primary {
            *rt = RenderTarget::Image(target.0.clone().into());
            commands.entity(e).insert(Retargeted);
            info!("capture: camera {e} retargeted to the image");
        }
    }
}

/// `bevy_ui` falls back only to cameras that target the primary window, so mark the camera it
/// would have picked: the highest `(order, entity)` among the retargeted.
fn pick_default_ui_camera(
    cams: Query<(Entity, &Camera), With<Retargeted>>,
    marked: Query<Entity, With<IsDefaultUiCamera>>,
    mut commands: Commands,
) {
    let best = cams
        .iter()
        .max_by_key(|(e, c)| (c.order, *e))
        .map(|(e, _)| e);
    for e in &marked {
        if Some(e) != best {
            commands.entity(e).remove::<IsDefaultUiCamera>();
        }
    }
    if let Some(b) = best {
        if !marked.contains(b) {
            commands.entity(b).insert(IsDefaultUiCamera);
        }
    }
}

#[cfg(test)]
mod tests;
