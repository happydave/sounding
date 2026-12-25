use bevy::input::keyboard::{Key, KeyboardInput};
use bevy::input::ButtonState;
use bevy::math::DVec3;
use std::path::{Path, PathBuf};

use sounding_sim::collision::craft_bounding_radius;
use sounding_sim::library;
use sounding_sim::voxel::VoxelCraft;

use super::*;
use crate::build::BuildHud;
use crate::craft_library::{CraftFolders, CraftLibraryHud, CraftLibraryModal, CurrentCraftName};
use crate::editor::{Brush, OrbitCam};
use crate::replay::ReplayCommand;
use crate::vehicle_render::tests::{content, shipped_truck};
use crate::vehicle_render::VehicleParts;
use crate::workshop_scene::build_mode::vehicle_line;
use crate::workshop_scene::camera::{chase_distance, frame_build};
use crate::workshop_scene::ground::parse_moon_mode;
use crate::workshop_scene::lattice::default_lattice;
use crate::workshop_scene::markers::*;
use crate::workshop_scene::mode::{opening, opening_mode, start_mode, take_craft, WorkshopMode};
use crate::workshop_scene::tests::wheeled_lattice;
use crate::workshop_scene::vehicle_build::VehicleTool;

/// The whole workshop scene with this craft in Build, without a window or a renderer.
pub(in crate::workshop_scene) fn workshop(craft: VoxelCraft) -> App {
    workshop_in(WorkshopMode::Build, craft)
}

/// The scene started in `mode`, after its first frame.
pub(in crate::workshop_scene) fn workshop_in(mode: WorkshopMode, craft: VoxelCraft) -> App {
    let mut app = crate::ui_layout::headless_scene_app();
    app.insert_resource(VehicleParts::from_folder(content()));
    crate::add_scene(&mut app, crate::Scene::Workshop, false);
    app.insert_state(mode);
    app.world_mut().resource_mut::<EditorState>().craft = craft;
    app.update();
    app
}

/// A key going down and up again, seen by one frame.
pub(in crate::workshop_scene) fn press(app: &mut App, key_code: KeyCode, logical_key: Key) {
    for state in [ButtonState::Pressed, ButtonState::Released] {
        app.world_mut().write_message(KeyboardInput {
            key_code,
            logical_key: logical_key.clone(),
            state,
            text: None,
            repeat: false,
            window: Entity::PLACEHOLDER,
        });
    }
    app.update();
}

/// Presses Enter and lets the change of mode take effect.
pub(in crate::workshop_scene) fn toggle(app: &mut App) {
    press(app, KeyCode::Enter, Key::Enter);
    app.update();
}

pub(in crate::workshop_scene) fn count<F: bevy::ecs::query::QueryFilter>(app: &mut App) -> usize {
    let world = app.world_mut();
    let mut q = world.query_filtered::<(), F>();
    q.iter(world).count()
}

/// What a craft of voxels alone spawns. Nothing here comes from the vehicle drawing.
#[test]
fn a_craft_with_no_vehicle_parts_enters_the_drive_test_as_before() {
    let mut app = workshop(wheeled_lattice());
    toggle(&mut app);
    let counts = [
        count::<With<RoverChassisMesh>>(&mut app),
        count::<With<RoverWheelMesh>>(&mut app),
        count::<With<RoverPartMesh>>(&mut app),
        count::<With<RoverDeviceMesh>>(&mut app),
        count::<With<RoverObstacleMesh>>(&mut app),
        count::<With<RoverRampMesh>>(&mut app),
        count::<With<Replayable>>(&mut app),
        count::<With<TestEntity>>(&mut app),
        count::<With<Camera3d>>(&mut app),
        count::<With<DirectionalLight>>(&mut app),
    ];
    assert_eq!(counts, [1, 4, 4, 5, 3, 1, 14, 23, 1, 1]);
}

/// A key held from now on.
pub(in crate::workshop_scene) fn hold(app: &mut App, key_code: KeyCode) {
    app.world_mut().write_message(KeyboardInput {
        key_code,
        logical_key: Key::Unidentified(bevy::input::keyboard::NativeKey::Unidentified),
        state: ButtonState::Pressed,
        text: None,
        repeat: false,
        window: Entity::PLACEHOLDER,
    });
}

pub(in crate::workshop_scene) fn rover(app: &App) -> &RoverState {
    let world = app.world().resource::<WorkshopWorld>();
    world.rover.as_ref().expect("the craft is a rover")
}

fn rover_mut(app: &mut App) -> Mut<'_, WorkshopWorld> {
    app.world_mut().resource_mut::<WorkshopWorld>()
}

/// Where the vehicle's root and its pieces are.
fn vehicle_poses(app: &mut App) -> Vec<(Entity, Transform)> {
    let world = app.world_mut();
    let mut q =
        world.query_filtered::<(Entity, &Transform), Or<(With<Piece>, With<VehicleRoot>)>>();
    let mut poses: Vec<_> = q.iter(world).map(|(e, tf)| (e, *tf)).collect();
    poses.sort_by_key(|(e, _)| *e);
    poses
}

/// Where the wheel that came from this part is drawn.
fn wheel(app: &mut App, part: u32) -> Transform {
    let world = app.world_mut();
    let mut q = world.query::<(&Piece, &Transform)>();
    let mut its = q.iter(world).filter(|(p, _)| p.part == part);
    *its.next().expect("the wheel is drawn").1
}

fn wheel_scale(app: &mut App, part: u32) -> Vec3 {
    wheel(app, part).scale
}

#[test]
fn voxels_and_vehicle_parts_are_both_drawn_in_the_drive_test() {
    let mut craft = wheeled_lattice();
    craft.vehicle_parts = shipped_truck().vehicle_parts;
    let mut app = workshop(craft);
    toggle(&mut app);
    assert_eq!(rover(&app).rover.wheels.len(), 8);
    let counts = [
        count::<With<RoverChassisMesh>>(&mut app),
        count::<With<RoverWheelMesh>>(&mut app),
        count::<With<Piece>>(&mut app),
        // The craft's other 14, the root and the pieces.
        count::<With<Replayable>>(&mut app),
    ];
    assert_eq!(counts, [1, 4, 41, 14 + 1 + 41]);
}

#[test]
fn the_truck_is_drawn_from_its_simulated_wheels_and_replayed() {
    let mut app = workshop(shipped_truck());
    assert_eq!(count::<With<Piece>>(&mut app), 41);
    let poses = |app: &mut App| {
        let poses = vehicle_poses(app).into_iter();
        let mut poses: Vec<String> = poses.map(|(_, tf)| format!("{tf:?}")).collect();
        poses.sort();
        poses
    };
    let as_built = poses(&mut app);
    toggle(&mut app);
    let counts = [
        count::<With<RoverWheelMesh>>(&mut app),
        count::<With<Piece>>(&mut app),
        count::<With<VehicleRoot>>(&mut app),
        count::<With<Replayable>>(&mut app),
    ];
    assert_eq!(counts, [0, 41, 1, 42]);

    // Backwards: the pad's wall is 1.6 m ahead of its nose.
    hold(&mut app, KeyCode::KeyS);
    let mut recorded = Vec::new();
    for _ in 0..90 {
        app.update();
        recorded.push(vehicle_poses(&mut app));
        let rs = rover(&app);
        let w = &rs.rover.wheels[0];
        let hub = rs.rover.body.orientation * w.mount - DVec3::Y * w.axle_drop;
        let part = rs.wheel_parts[0].expect("a vehicle part's wheel");
        let world = app.world_mut();
        let mut roots = world.query_filtered::<&Transform, With<VehicleRoot>>();
        let root = *roots.single(world).unwrap();
        let mut pieces = world.query::<(&Piece, &Transform)>();
        let mut its = pieces.iter(world).filter(|(p, _)| p.part == part);
        let drawn = root.transform_point(its.next().unwrap().1.translation);
        let apart = drawn.as_dvec3().distance(hub);
        assert!(apart < 1e-3, "drawn {drawn}, simulated {hub}");
        let rolled = rover(&app).spin_angle[0];
        let top = wheel(&mut app, part).rotation.as_dquat() * DVec3::Y;
        let turned = DVec3::new(0.0, rolled.cos(), rolled.sin());
        assert!(top.distance(turned) < 0.05, "{top}, rolled {rolled}");
    }
    assert!(rover(&app).spin_angle[0] < -1.0);
    let speed = rover(&app).rover.body.velocity.length();
    assert!(speed > 1.0, "it drives at {speed} m/s");

    // Lose a wheel, then go back to before it went.
    let part = rover(&app).wheel_parts[2].unwrap();
    assert_eq!(wheel_scale(&mut app, part), Vec3::ONE);
    rover_mut(&mut app).rover.as_mut().unwrap().rover.wheels[2].inert = true;
    app.update();
    recorded.push(vehicle_poses(&mut app));
    assert_eq!(wheel_scale(&mut app, part), Vec3::ZERO);
    app.world_mut().write_message(ReplayCommand::Enter);
    app.world_mut().write_message(ReplayCommand::Scrub(-40));
    app.update();
    let then = &recorded[recorded.len() - 1 - 40];
    assert_eq!(&vehicle_poses(&mut app), then);
    assert_ne!(then, recorded.last().unwrap());
    assert_eq!(wheel_scale(&mut app, part), Vec3::ONE);

    app.world_mut().write_message(ReplayCommand::Exit);
    app.update();
    app.update();
    assert_eq!(wheel_scale(&mut app, part), Vec3::ZERO);
    press(&mut app, KeyCode::Backspace, Key::Backspace);
    app.update();
    assert_eq!(wheel_scale(&mut app, part), Vec3::ONE);
    assert_eq!(rover(&app).wheel_parts[2], Some(part));

    toggle(&mut app);
    assert_eq!(count::<With<TestEntity>>(&mut app), 0);
    assert_eq!(poses(&mut app), as_built);
}

/// The state is entered before the startup systems load the catalogue.
#[test]
fn a_workshop_that_starts_in_test_draws_the_truck_from_its_models() {
    let mut app = workshop_in(WorkshopMode::Test, shipped_truck());
    assert_eq!(rover(&app).rover.wheels.len(), 4);
    assert_eq!(count::<With<BuildHud>>(&mut app), 0);
    let counts = [
        count::<With<Piece>>(&mut app),
        count::<(With<Piece>, With<Mesh3d>)>(&mut app),
        count::<With<VehicleRoot>>(&mut app),
    ];
    assert_eq!(counts, [41, 0, 1]);
}

#[test]
fn a_wrecked_rovers_vehicle_parts_go_and_a_reset_shows_the_build() {
    let mut craft = wheeled_lattice();
    craft.vehicle_parts = shipped_truck().vehicle_parts;
    let mut app = workshop(craft);
    toggle(&mut app);
    let mut world = rover_mut(&mut app);
    let rs = world.rover.as_mut().unwrap();
    rs.fragments = vec![(rs.lattice.clone(), rs.rover.body)];
    rs.fractured = true;
    app.update();
    app.update();
    assert_eq!(count::<With<Piece>>(&mut app), 0);
    press(&mut app, KeyCode::Backspace, Key::Backspace);
    app.update();
    let mode = app.world().resource::<State<WorkshopMode>>();
    assert_eq!(*mode.get(), WorkshopMode::Build);
    assert_eq!(count::<With<Piece>>(&mut app), 41);
}

// ---- Build --------------------------------------------------------------------------------------

fn piece_entities(app: &mut App) -> Vec<Entity> {
    let world = app.world_mut();
    let mut q = world.query_filtered::<Entity, With<Piece>>();
    q.iter(world).collect()
}

pub(in crate::workshop_scene) fn edit(app: &mut App, change: impl FnOnce(&mut EditorState)) {
    change(&mut app.world_mut().resource_mut::<EditorState>());
    app.update();
}

#[test]
fn build_draws_the_parts_again_only_when_they_change() {
    let mut app = workshop(shipped_truck());
    let first = piece_entities(&mut app);
    assert_eq!(first.len(), 41);
    assert_eq!(count::<With<VehicleRoot>>(&mut app), 1);

    edit(&mut app, |e| e.cursor.x += 1);
    edit(&mut app, |e| e.brush = Brush::Seat);
    edit(&mut app, |e| e.craft.voxels = default_lattice().voxels);
    assert_eq!(piece_entities(&mut app), first);

    edit(&mut app, |e| e.craft.vehicle_parts[3].place.y += 0.1);
    let second = piece_entities(&mut app);
    assert_eq!(second.len(), 41);
    assert!(second.iter().all(|e| !first.contains(e)));
    assert_eq!(count::<With<VehicleRoot>>(&mut app), 1);

    edit(&mut app, |e| e.craft.vehicle_parts.clear());
    assert_eq!(count::<With<Piece>>(&mut app), 0);
    assert_eq!(count::<With<VehicleRoot>>(&mut app), 0);
}

/// A vehicle opened between two drawings of another: its parts are named again.
#[test]
fn a_craft_with_no_vehicle_parts_lets_the_next_warning_through() {
    let odd = || {
        let mut craft = shipped_truck();
        craft.vehicle_parts[14].name = "tray".into();
        craft
    };
    let named = |app: &mut App| {
        let mut parts = app.world_mut().resource_mut::<VehicleParts>();
        parts.warning(&odd()).is_some()
    };
    let mut app = workshop(odd());
    assert!(!named(&mut app));
    edit(&mut app, |e| e.craft = default_lattice());
    assert!(named(&mut app));
}

#[test]
fn a_craft_of_vehicle_parts_alone_adds_no_materials_while_nothing_changes() {
    let mut app = workshop(shipped_truck());
    app.update();
    let mut added = 0;
    for _ in 0..3 {
        let mut events = app
            .world_mut()
            .resource_mut::<Messages<AssetEvent<StandardMaterial>>>();
        events.clear();
        app.update();
        let events = app
            .world()
            .resource::<Messages<AssetEvent<StandardMaterial>>>();
        let new = |e: &&AssetEvent<StandardMaterial>| matches!(e, AssetEvent::Added { .. });
        added += events.iter_current_update_messages().filter(new).count();
    }
    assert_eq!(added, 0);
}

pub(in crate::workshop_scene) fn hud(app: &mut App) -> String {
    let world = app.world_mut();
    let mut q = world.query_filtered::<&Text, With<BuildHud>>();
    q.single(world).expect("the Build HUD").0.clone()
}

#[test]
fn the_build_hud_counts_vehicle_parts_when_there_are_any() {
    assert_eq!(vehicle_line(&default_lattice()), "");
    let mut app = workshop(default_lattice());
    assert!(!hud(&mut app).contains("vehicle"));
    edit(&mut app, |e| e.craft = shipped_truck());
    let text = hud(&mut app);
    assert!(text.contains("\nvehicle: 37 parts, 4 wheels\n"), "{text}");
}

// ---- opening a craft ----------------------------------------------------------------------------

/// A folder for one test, removed when it ends.
pub(in crate::workshop_scene) struct Folder(pub(in crate::workshop_scene) PathBuf);

impl Folder {
    pub(in crate::workshop_scene) fn new(name: &str) -> Self {
        let dir = format!("sounding-workshop-{name}-{}", std::process::id());
        Self(std::env::temp_dir().join(dir))
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[test]
fn a_shipped_craft_opens_from_the_list_and_saves_as_the_players() {
    let folder = Folder::new("list");
    let (saves, shipped) = (folder.0.join("saves"), folder.0.join("shipped"));
    library::save_craft(&saves, "Buggy", &wheeled_lattice()).unwrap();
    library::save_craft(&saves, "Truck", &default_lattice()).unwrap();
    library::save_blueprint(&shipped, "Truck", &shipped_truck()).unwrap();
    library::save_blueprint(&shipped, "Aardvark", &default_lattice()).unwrap();
    let shipped_file = shipped.join("truck.json");
    let as_shipped = std::fs::read(&shipped_file).unwrap();

    let mut app = workshop(default_lattice());
    let near = app.world().resource::<OrbitCam>().dist();
    *app.world_mut().resource_mut::<CraftFolders>() = CraftFolders {
        saves: saves.clone(),
        shipped: Some(shipped),
    };
    press(&mut app, KeyCode::KeyO, Key::Character("o".into()));
    let world = app.world_mut();
    let mut overlay = world.query_filtered::<&Text, With<CraftLibraryHud>>();
    let text = &overlay.single(world).unwrap().0;
    let listed = "> Buggy\n  Truck\n  Aardvark  (shipped)\n  Truck  (shipped)\n";
    assert!(text.contains(listed), "{text}");

    for _ in 0..3 {
        press(&mut app, KeyCode::ArrowDown, Key::ArrowDown);
    }
    press(&mut app, KeyCode::Enter, Key::Enter);
    let world = app.world();
    assert!(!world.resource::<CraftLibraryModal>().is_open());
    assert_eq!(world.resource::<EditorState>().craft, shipped_truck());
    assert_eq!(world.resource::<CurrentCraftName>().0, "Truck");
    let radius = craft_bounding_radius(&shipped_truck()).unwrap();
    let far = world.resource::<OrbitCam>().dist();
    assert!(near == 3.0 && far == chase_distance(radius) as f32, "{far}");

    press(&mut app, KeyCode::KeyK, Key::Character("k".into()));
    match app.world().resource::<CraftLibraryModal>() {
        CraftLibraryModal::Naming { buffer, .. } => assert_eq!(buffer, "Truck"),
        _ => panic!("no save prompt"),
    }
    press(&mut app, KeyCode::Enter, Key::Enter);
    let saved = library::load_craft(&saves.join("truck.json")).unwrap();
    assert_eq!(saved.vehicle_parts, shipped_truck().vehicle_parts);
    assert_eq!(std::fs::read(&shipped_file).unwrap(), as_shipped);
}

#[test]
fn the_workshop_lists_the_shipped_blueprints() {
    let app = workshop(default_lattice());
    let folders = app.world().resource::<CraftFolders>();
    assert_eq!(folders.saves, Path::new("saves/crafts"));
    let shipped = folders.shipped.as_deref();
    assert_eq!(shipped, Some(Path::new("content/blueprints")));
}

#[test]
fn a_craft_is_named_before_or_after_the_workshops_other_arguments() {
    let parse = |list: &str| {
        let args: Vec<String> = list.split(' ').map(Into::into).collect();
        let (craft, rest) = take_craft(&args)?;
        let moon = parse_moon_mode(&rest);
        let seed = moon.on.then_some(moon.seed);
        Ok::<_, String>((craft, start_mode(&rest) == WorkshopMode::Test, seed))
    };
    let truck = Some("truck".to_owned());
    let usual = parse("sounding workshop moon").unwrap().2;
    assert!(usual.is_some());
    for (args, want) in [
        ("workshop", (None, false, None)),
        ("workshop test", (None, true, None)),
        ("workshop moon 7", (None, false, Some(7))),
        ("workshop --craft truck", (truck.clone(), false, None)),
        ("workshop --craft truck test", (truck.clone(), true, None)),
        ("workshop test --craft truck", (truck.clone(), true, None)),
        ("workshop --craft truck moon", (truck.clone(), false, usual)),
        ("workshop moon --craft truck", (truck.clone(), false, usual)),
        (
            "workshop --craft truck moon 7",
            (truck.clone(), false, Some(7)),
        ),
        (
            "workshop moon 7 --craft truck",
            (truck.clone(), false, Some(7)),
        ),
        ("crash --craft truck", (None, false, None)),
    ] {
        assert_eq!(parse(&format!("sounding {args}")), Ok(want), "{args}");
    }
    for args in ["workshop --craft", "workshop test --craft"] {
        let e = parse(&format!("sounding {args}")).unwrap_err();
        assert!(e.contains("needs the name of a craft"), "{args}: {e}");
    }
}

#[test]
fn the_craft_named_at_the_start_opens_with_its_name_and_in_view() {
    let path = content().join("blueprints/truck.json");
    let (name, craft, cam) = opening(path.to_str()).unwrap();
    assert_eq!(name.0, "Truck");
    assert_eq!(craft, shipped_truck());
    let radius = craft_bounding_radius(&craft).unwrap();
    assert_eq!(cam.dist(), chase_distance(radius) as f32);

    let (name, craft, cam) = opening(None).unwrap();
    assert_eq!(name.0, CurrentCraftName::default().0);
    assert_eq!(craft, default_lattice());
    assert_eq!(cam.dist(), OrbitCam::default().dist());

    let e = opening(Some("no-such-craft")).err().unwrap();
    assert!(
        e.contains("--craft `no-such-craft`: not found (tried:"),
        "{e}"
    );
}

#[test]
fn opening_a_craft_moves_the_build_camera_back_and_never_nearer() {
    let truck = shipped_truck();
    let fits = chase_distance(craft_bounding_radius(&truck).unwrap()) as f32;
    let framed = |from: f32, craft: &VoxelCraft| {
        let mut cam = OrbitCam::default();
        cam.back_to(from);
        frame_build(&mut cam, craft);
        cam.dist()
    };
    println!("the truck fits from {fits} m");
    assert!(fits > 3.0 && fits < 80.0);
    assert_eq!(framed(3.0, &truck), fits);
    assert_eq!(framed(40.0, &truck), 40.0);
    let mut small = default_lattice();
    small.cell_size = 0.1;
    assert_eq!(framed(3.0, &small), 3.0);
    let mut large = default_lattice();
    large.cell_size = 10.0;
    assert_eq!(framed(3.0, &large), 80.0);
}

// ---- Test refuses -------------------------------------------------------------------------------

const REFUSED: &str = "cannot be driven: it has no wheels";

fn mode(app: &App) -> WorkshopMode {
    app.world().resource::<State<WorkshopMode>>().get().clone()
}

#[test]
fn test_refuses_a_vehicle_with_no_wheels_and_says_so() {
    let on_wheels = shipped_truck();
    let mut wheelless = on_wheels.clone();
    wheelless.vehicle_parts.retain(|p| !p.is_wheel());
    let mut seated = wheelless.clone();
    seated.parts.push(sounding_sim::voxel::Part {
        mount: DVec3::new(0.0, 1.0, 0.0),
        mass: 10.0,
        kind: sounding_sim::voxel::PartKind::Seat,
        station: None,
    });
    for craft in [wheelless, seated] {
        for open in [false, true] {
            let mut app = workshop(craft.clone());
            app.world_mut().resource_mut::<VehicleTool>().open = open;
            app.update();
            assert!(!hud(&mut app).contains(REFUSED));
            toggle(&mut app);
            assert_eq!(mode(&app), WorkshopMode::Build);
            assert!(hud(&mut app).ends_with(REFUSED), "{}", hud(&mut app));
            app.update();
            assert!(hud(&mut app).contains(REFUSED));
            edit(&mut app, |e| e.cursor.x += 1);
            assert!(hud(&mut app).contains(REFUSED));
            let wheel = on_wheels.vehicle_parts.iter().find(|p| p.is_wheel());
            let wheel = wheel.unwrap().clone();
            edit(&mut app, |e| e.craft.vehicle_parts.push(wheel));
            assert!(!hud(&mut app).contains(REFUSED));
            toggle(&mut app);
            assert_eq!(mode(&app), WorkshopMode::Test);
            assert_eq!(rover(&app).rover.wheels.len(), 1);
        }
    }
}

#[test]
fn test_takes_a_vehicle_on_voxel_wheels_and_a_craft_with_no_vehicle() {
    let mut on_voxel_wheels = wheeled_lattice();
    on_voxel_wheels.vehicle_parts = shipped_truck().vehicle_parts[..1].to_vec();
    for craft in [on_voxel_wheels, default_lattice(), VoxelCraft::new(0.1)] {
        let mut app = workshop(craft);
        toggle(&mut app);
        assert_eq!(mode(&app), WorkshopMode::Test);
    }
}

#[test]
fn a_start_in_test_opens_build_for_a_craft_that_test_refuses() {
    let start = |args: &str, craft: &VoxelCraft| {
        let args: Vec<String> = args.split(' ').map(Into::into).collect();
        let (mode, refused) = opening_mode(&args, craft);
        (mode, refused.0)
    };
    let truck = shipped_truck();
    let mut wheelless = truck.clone();
    wheelless.vehicle_parts.retain(|p| !p.is_wheel());
    use WorkshopMode::{Build, Test};
    assert_eq!(start("sounding workshop test", &truck), (Test, false));
    assert_eq!(start("sounding workshop test", &wheelless), (Build, true));
    assert_eq!(start("sounding workshop", &wheelless), (Build, false));
    assert_eq!(start("sounding workshop", &truck), (Build, false));
    assert_eq!(
        start("sounding workshop test", &default_lattice()),
        (Test, false)
    );
}
