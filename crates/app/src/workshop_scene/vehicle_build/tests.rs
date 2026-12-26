use bevy::input::keyboard::Key;
use std::collections::BTreeMap;
use std::sync::mpsc::{self, Sender};
use std::sync::LazyLock;

use bevy::camera::visibility::VisibilitySystems;
use sounding_sim::collision::{craft_bounding_radius, BoxShape};
use sounding_sim::library;
use sounding_sim::vehicle::{Job, Mounting};

use super::*;
use crate::craft_library::CraftFolders;
use crate::input_inject::{add_input_drain, InputCommand};
use crate::ui_layout::rect;
use crate::vehicle_render::tests::shipped_truck;
use crate::vehicle_render::{Piece, VehicleRoot};
use crate::workshop_scene::camera::{chase_distance, frame_build};
use crate::workshop_scene::markers::TestEntity;
use crate::workshop_scene::tests::wheeled_lattice;
use crate::workshop_scene::vehicle::tests::{
    count, driven, edit, hold, hud, press, toggle, workshop, Folder,
};
use crate::workshop_scene::vehicle_page::VehicleButton;

// ---- the workshop with a mouse ------------------------------------------------------------------

/// The whole workshop scene with this craft in Build, driven by injected input.
pub(in crate::workshop_scene) struct Bench {
    pub app: App,
    tx: Sender<InputCommand>,
}

impl Bench {
    pub fn new(craft: VoxelCraft) -> Self {
        let mut app = workshop(craft);
        let (tx, rx) = mpsc::channel();
        add_input_drain(&mut app, rx);
        let mut bench = Self { app, tx };
        bench.settle();
        bench
    }

    /// The same, with the page of vehicle parts open.
    pub fn open(craft: VoxelCraft) -> Self {
        let mut bench = Self::new(craft);
        bench.click_button(&VehicleButton::Open { vehicle: true });
        assert!(bench.tool().open);
        bench
    }

    /// Lets the page be laid out, and the camera come to where it is going.
    pub fn settle(&mut self) {
        for _ in 0..3 {
            self.app.update();
        }
    }

    pub fn click(&mut self, at: Vec2, button: &str) {
        let button = Some(button.to_owned());
        let click = InputCommand::Click {
            x: at.x,
            y: at.y,
            button,
        };
        self.tx.send(click).unwrap();
        self.app.update();
        self.settle();
    }

    pub fn point_at(&mut self, at: Vec2) {
        self.tx
            .send(InputCommand::CursorMove { x: at.x, y: at.y })
            .unwrap();
        self.settle();
    }

    /// Moves the camera back until the whole craft is in view.
    pub fn stand_back(&mut self) {
        let craft = self.craft().clone();
        frame_build(&mut self.app.world_mut().resource_mut(), &craft);
        self.settle();
    }

    pub fn button(&mut self, does: &VehicleButton) -> Entity {
        let world = self.app.world_mut();
        let mut buttons = world.query::<(Entity, &VehicleButton)>();
        let mut found = buttons.iter(world).filter(|(_, b)| *b == does);
        found.next().unwrap_or_else(|| panic!("no {does:?}")).0
    }

    pub fn click_button(&mut self, does: &VehicleButton) {
        let button = self.button(does);
        self.click(rect(&self.app, button).center(), "left");
    }

    pub fn pick(&mut self, name: &str) {
        self.click_button(&VehicleButton::Pick(name.into()));
    }

    pub fn tool(&self) -> &VehicleTool {
        self.app.world().resource()
    }

    pub fn aim(&self) -> &VehicleAim {
        self.app.world().resource()
    }

    pub fn craft(&self) -> &VoxelCraft {
        &self.app.world().resource::<EditorState>().craft
    }

    fn eye(&mut self) -> (Camera, GlobalTransform) {
        let world = self.app.world_mut();
        let mut cameras = world.query::<(&Camera, &GlobalTransform)>();
        let (camera, eye) = cameras.single(world).expect("one camera");
        (camera.clone(), *eye)
    }

    /// Where the middle of a part is in the window.
    pub fn middle(&mut self, part: &VehiclePart) -> Vec2 {
        let (low, high) = enclosing(part);
        let (camera, eye) = self.eye();
        let at = camera.world_to_viewport(&eye, ((low + high) / 2.0).as_vec3());
        at.expect("in front of the camera")
    }

    /// A place in the window, off the palette, where the pointer is on this part.
    pub fn pixel_on(&mut self, id: u32) -> Vec2 {
        let (camera, eye) = self.eye();
        let craft = self.craft();
        let rows =
            (0..90).flat_map(|y| (50..160).map(move |x| Vec2::new(x as f32, y as f32) * 8.0));
        let mut on_it = rows.filter(|at| {
            let ray = camera.viewport_to_world(&eye, *at).unwrap();
            under(craft, ray) == Some(id)
        });
        on_it
            .next()
            .unwrap_or_else(|| panic!("part {id} is not in view"))
    }

    /// Takes off a part, and what is on it, with a right click.
    fn take_off(&mut self, name: &str) {
        let craft = self.craft().clone();
        let id = id_of(&craft, name);
        let at = self.pixel_on(id);
        self.click(at, "right");
        let gone = craft.vehicle_subtree(id);
        let left = only(craft, |p| !gone.contains(&p.id));
        assert_eq!(self.craft(), &left, "{name}");
    }

    /// Picks a part and clicks at the middle of each of its places until none is free.
    fn place_all(&mut self, name: &str) {
        self.pick(name);
        while let Some(place) = self.aim().places.first().cloned() {
            let before = self.craft().vehicle_parts.len();
            let at = self.middle(&place);
            self.click(at, "left");
            let craft = self.craft();
            assert!(craft.vehicle_parts.len() > before, "{name} did not go on");
        }
        self.pick(name);
        assert_eq!(self.tool().chosen, None);
    }
}

/// A place in the window with neither the truck nor the palette under it.
const OFF_THE_TRUCK: Vec2 = Vec2::new(1270.0, 650.0);

/// The craft with only the parts that are `kept`.
fn only(mut craft: VoxelCraft, kept: impl Fn(&VehiclePart) -> bool) -> VoxelCraft {
    craft.vehicle_parts.retain(kept);
    craft
}

/// The truck without the parts of this name.
pub(in crate::workshop_scene) fn truck_without(name: &str) -> VoxelCraft {
    only(shipped_truck(), |p| p.name != name)
}

fn id_of(craft: &VoxelCraft, name: &str) -> u32 {
    let mut named = craft.vehicle_parts.iter().filter(|p| p.name == name);
    named.next().unwrap().id
}

// ---- building it --------------------------------------------------------------------------------

/// The names of the mounting points from the root to a part.
pub(in crate::workshop_scene) fn path_of(craft: &VoxelCraft, id: u32) -> String {
    let mut path = String::new();
    let mut part = craft.vehicle_part(id).unwrap();
    while let Some(m) = &part.mounting {
        path = format!("/{}{path}", m.point);
        part = craft.vehicle_part(m.on).unwrap();
    }
    path
}

/// Each part by its path, without its id and the one it is on.
fn by_path(craft: &VoxelCraft) -> BTreeMap<String, VehiclePart> {
    let without_ids = |p: &VehiclePart| {
        let mounting = p.mounting.clone().map(|m| Mounting { on: 0, ..m });
        let p = p.clone();
        VehiclePart {
            id: 0,
            mounting,
            ..p
        }
    };
    let parts = craft.vehicle_parts.iter();
    let paths: BTreeMap<_, _> = parts
        .map(|p| (path_of(craft, p.id), without_ids(p)))
        .collect();
    assert_eq!(paths.len(), craft.vehicle_parts.len(), "two on one point");
    paths
}

/// Asserts that two crafts have the same parts, their numbers equal within 1e-9.
fn assert_same_parts(got: &VoxelCraft, want: &VoxelCraft) {
    let (got, want) = (by_path(got), by_path(want));
    let paths = |of: &BTreeMap<String, VehiclePart>| of.keys().cloned().collect::<Vec<_>>();
    assert_eq!(paths(&got), paths(&want));
    let near = |a: DVec3, b: DVec3| a.distance(b) < 1e-9;
    let near_box = |a: &BoxShape, b: &BoxShape| {
        near(a.center, b.center) && near(a.half_extents, b.half_extents)
    };
    for (path, g) in &got {
        let w = &want[path];
        assert_eq!(
            (&g.name, g.mirrored, g.mass, g.job, &g.mounting),
            (&w.name, w.mirrored, w.mass, w.job, &w.mounting),
            "{path}"
        );
        assert!(
            near(g.place, w.place) && g.turn.dot(w.turn).abs() > 1.0 - 1e-12,
            "{path}"
        );
        let boxes = g.boxes.iter().zip(&w.boxes).all(|(a, b)| near_box(a, b));
        assert!(boxes && g.boxes.len() == w.boxes.len(), "{path}");
    }
}

/// The truck put together with the mouse, some of it twice, and saved and opened again. Its ids have gaps,
/// and its front wheels come after the rear ones.
pub(in crate::workshop_scene) fn built_truck() -> VoxelCraft {
    static BUILT: LazyLock<VoxelCraft> = LazyLock::new(put_together);
    BUILT.clone()
}

fn put_together() -> VoxelCraft {
    let folder = Folder::new("by-mouse");
    let mut bench = Bench::open(default_lattice());
    bench.app.world_mut().resource_mut::<CraftFolders>().saves = folder.0.clone();

    let save_empty_and_load = |bench: &mut Bench, name: &str| {
        press(&mut bench.app, KeyCode::KeyK, Key::Character("k".into()));
        for _ in 0..40 {
            press(&mut bench.app, KeyCode::Backspace, Key::Backspace);
        }
        for c in name.chars() {
            let key = Key::Character(c.to_string().into());
            press(&mut bench.app, KeyCode::KeyA, key);
        }
        press(&mut bench.app, KeyCode::Enter, Key::Enter);
        bench.settle();
        let built = bench.craft().clone();
        let saved = library::load_craft(&folder.0.join(format!("{name}.json"))).unwrap();
        assert_eq!(saved.vehicle_parts, built.vehicle_parts);

        let frame = bench.pixel_on(id_of(&built, "frame"));
        bench.click(frame, "right");
        assert_eq!(bench.craft(), &VoxelCraft::new(0.1));
        press(&mut bench.app, KeyCode::KeyO, Key::Character("o".into()));
        press(&mut bench.app, KeyCode::Enter, Key::Enter);
        bench.settle();
        assert_eq!(bench.craft().vehicle_parts, built.vehicle_parts);
    };

    let body = [
        "frame",
        "powertrain",
        "side_tank",
        "exhaust",
        "bumper_front",
        "bumper_rear",
        "cab_interior",
        "seat",
        "steering_wheel",
        "cab",
        "mirror",
        "front",
        "bed",
    ];
    body.iter().for_each(|name| bench.place_all(name));
    for name in ["bumper_rear", "cab"] {
        bench.take_off(name);
        bench.place_all(name);
    }
    bench.place_all("mirror");
    // The only file in the folder is the first in the list.
    save_empty_and_load(&mut bench, "half");
    std::fs::remove_file(folder.0.join("half.json")).unwrap();
    let running = [
        "step",
        "mudguard",
        "mudflap",
        "front_axle",
        "rear_axle",
        "wheel",
        "leaf_spring",
        "shock",
        "front_shaft",
        "rear_shaft",
    ];
    running.iter().for_each(|name| bench.place_all(name));
    // The front wheels hide the axle.
    for name in ["wheel", "wheel", "front_axle"] {
        bench.take_off(name);
    }
    for name in ["front_axle", "wheel", "leaf_spring", "shock", "front_shaft"] {
        bench.place_all(name);
    }
    save_empty_and_load(&mut bench, "whole");
    let craft = bench.craft().clone();
    toggle(&mut bench.app);
    assert_eq!(driven(&bench.app).asm.rover.wheels.len(), 4);
    craft
}

#[test]
fn the_truck_can_be_put_together_with_the_mouse() {
    let craft = built_truck();
    assert_same_parts(&craft, &shipped_truck());
    let wheels = craft.vehicle_parts.iter().filter(|p| p.is_wheel());
    let wheels: Vec<_> = wheels.map(|p| (path_of(&craft, p.id), p.id)).collect();
    assert_eq!(wheels[0].0, "/rear_axle/hub_left");
    assert!(wheels[3].1 > 37, "{wheels:?}");
    assert_eq!((craft.voxels.len(), craft.devices.len()), (0, 0));

    let app = &mut workshop(craft);
    toggle(app);
    assert_eq!(driven(app).asm.rover.wheels.len(), 4);
    hold(app, KeyCode::KeyS);
    (0..90).for_each(|_| app.update());
    let speed = driven(app).asm.rover.body.velocity.length();
    assert!(speed > 1.0, "it drives at {speed} m/s");
}

/// A frame needs room, and the craft the scene opens with is in it. Any other craft is the player's.
#[test]
fn a_root_replaces_the_opening_craft_alone() {
    let frame_on = |craft: VoxelCraft| {
        let mut bench = Bench::open(craft);
        bench.pick("frame");
        assert_eq!(bench.aim().places.len(), 1);
        let at = Vec2::new(900.0, 300.0);
        bench.point_at(at);
        let copy = pieces_under::<With<VehicleCopy>>(&mut bench.app);
        bench.click(at, "left");
        assert_eq!(bench.craft().vehicle_parts.len(), 1);
        assert_eq!(copy.len(), 1);
        assert_eq!(copy, pieces_under::<With<VehicleRoot>>(&mut bench.app));
        let mut left = bench.craft().clone();
        left.vehicle_parts.clear();
        left
    };
    assert_eq!(frame_on(default_lattice()), VoxelCraft::new(0.1));
    let mut edited = default_lattice();
    edited.voxels.pop();
    assert_eq!(frame_on(edited.clone()), edited);
    assert_eq!(frame_on(wheeled_lattice()), wheeled_lattice());
}

#[test]
fn a_craft_has_one_root() {
    let mut bench = Bench::open(only(shipped_truck(), |p| p.name == "frame"));
    bench.pick("frame");
    assert_eq!(
        *bench.aim(),
        VehicleAim {
            under: bench.aim().under,
            ..default()
        }
    );
    let before = bench.craft().clone();
    bench.click(Vec2::new(900.0, 300.0), "left");
    assert_eq!(*bench.craft(), before);
}

#[test]
fn picking_a_root_moves_the_camera_back_to_see_it() {
    let dist = |bench: &Bench| bench.app.world().resource::<OrbitCam>().dist();
    let frame = only(shipped_truck(), |p| p.name == "frame");
    let fits = chase_distance(craft_bounding_radius(&frame).unwrap()) as f32;
    let mut bench = Bench::open(default_lattice());
    assert_eq!(dist(&bench), 3.0);
    bench.pick("cab");
    assert_eq!(dist(&bench), 3.0);
    bench.pick("frame");
    assert_eq!(dist(&bench), fits);
    bench
        .app
        .world_mut()
        .resource_mut::<OrbitCam>()
        .back_to(40.0);
    bench.pick("frame");
    bench.pick("frame");
    assert_eq!(dist(&bench), 40.0);
    // Nowhere to put it: the view stays.
    let mut bench = Bench::open(frame);
    bench.pick("frame");
    assert_eq!(dist(&bench), 3.0);
}

// ---- aiming -------------------------------------------------------------------------------------

/// A part 20 cm wide at a point of the screen test below.
fn block(id: u32, at: DVec3) -> VehiclePart {
    let half_extents = DVec3::splat(0.1);
    VehiclePart {
        id,
        name: "block".into(),
        mounting: None,
        place: DVec3::ZERO,
        turn: default(),
        mirrored: false,
        mass: 1.0,
        boxes: vec![BoxShape {
            center: at,
            half_extents,
        }],
        job: Job::Structure,
    }
}

#[test]
fn the_place_nearest_the_pointer_on_the_screen_is_aimed_at() {
    // Seen along -Z from z = 10, 100 pixels to the metre.
    let to_screen = |at: Vec3| (at.z < 10.0).then(|| (at.truncate() * 100.0).extend(10.0 - at.z));
    let at = |parts: &[VehiclePart], x: f32, y: f32| {
        nearest(parts, Vec2::new(x, y), to_screen).map(|p| p.id)
    };
    let two = [
        block(1, DVec3::new(-1.0, 0.0, 0.0)),
        block(2, DVec3::new(1.0, 0.0, 5.0)),
    ];
    assert_eq!(at(&two, -90.0, 0.0), Some(1));
    assert_eq!(at(&two, 90.0, 0.0), Some(2));
    // Over neither, and far off.
    assert_eq!(at(&two, -5_000.0, 900.0), Some(1));
    // The height counts, not only the side.
    let above = [
        block(1, DVec3::new(0.2, 3.0, 0.0)),
        block(2, DVec3::new(1.0, 0.0, 0.0)),
    ];
    assert_eq!(at(&above, 0.0, 0.0), Some(2));
    // As near on the screen: the one nearer the camera, in either order.
    assert_eq!(at(&two, 0.0, 0.0), Some(2));
    let [first, second] = two;
    assert_eq!(at(&[second, first], 0.0, 0.0), Some(2));
    // Behind the camera.
    let behind = [
        block(1, DVec3::new(0.0, 0.0, 11.0)),
        block(2, DVec3::new(9.0, 0.0, 0.0)),
    ];
    assert_eq!(at(&behind, 0.0, 0.0), Some(2));
    assert_eq!(at(&behind[..1], 0.0, 0.0), None);
    // The middle of all its boxes together.
    let mut long = block(3, DVec3::new(-3.0, 0.0, 0.0));
    long.boxes
        .push(block(0, DVec3::new(1.0, 0.0, 0.0)).boxes[0]);
    let near = [long, block(4, DVec3::new(-2.0, 0.0, 0.0))];
    assert_eq!(at(&near, -110.0, 0.0), Some(3));
}

/// A mouse button clicked where the pointer is.
fn button_down(button: &str) -> InputCommand {
    InputCommand::MouseButton {
        button: button.into(),
        action: default(),
    }
}

#[test]
fn a_point_behind_the_camera_is_not_on_the_screen() {
    let mut bench = Bench::open(default_lattice());
    let (camera, eye) = bench.eye();
    let at = |far: f32| on_screen(&camera, &eye, eye.translation() + eye.forward() * far);
    let ahead = at(5.0).unwrap();
    assert!((ahead.truncate() - Vec2::new(640.0, 360.0)).length() < 0.1);
    assert!((ahead.z - 5.0).abs() < 1e-2, "{ahead}");
    assert_eq!(at(-5.0), None);
}

/// What an aim comes to: how many places, how many parts a click adds, and how many copies are drawn.
fn aimed(bench: &mut Bench) -> [usize; 3] {
    let aim = bench.aim();
    let (places, filled) = (aim.places.len(), aim.filled.len());
    [places, filled, count::<With<VehicleCopy>>(&mut bench.app)]
}

#[test]
fn nothing_is_aimed_at_or_placed_without_a_pointer_on_the_open_page() {
    let clear = Vec2::new(900.0, 300.0);
    let mut bench = Bench::open(truck_without("wheel"));
    bench.point_at(clear);
    assert_eq!(aimed(&mut bench), [0, 0, 0], "none picked");
    bench.pick("wheel");
    // The pointer is still on the button.
    assert_eq!(aimed(&mut bench), [4, 0, 0], "on the palette");
    bench.point_at(clear);
    assert_eq!(aimed(&mut bench), [4, 2, 1]);

    let refused = |bench: &mut Bench, why: &str, want: [usize; 3]| {
        assert_eq!(aimed(bench), want, "{why}");
        let before = bench.craft().clone();
        for button in ["left", "right"] {
            bench.tx.send(button_down(button)).unwrap();
            bench.app.update();
            let input = bench.app.world().resource::<ButtonInput<MouseButton>>();
            assert!(input.any_just_pressed([MouseButton::Left, MouseButton::Right]));
            bench.settle();
        }
        assert_eq!(*bench.craft(), before, "{why}");
    };
    let truck = bench.pixel_on(id_of(bench.craft(), "bed"));
    bench.point_at(truck);
    assert!(bench.aim().under.is_some());
    *bench.app.world_mut().resource_mut::<CraftLibraryModal>() = CraftLibraryModal::Naming {
        buffer: String::new(),
        rejected: false,
    };
    bench.settle();
    refused(&mut bench, "under the library", [4, 0, 0]);
    *bench.app.world_mut().resource_mut::<CraftLibraryModal>() = CraftLibraryModal::Closed;
    bench.settle();
    assert_eq!(aimed(&mut bench), [4, 2, 1]);

    let world = bench.app.world_mut();
    let mut windows = world.query::<&mut Window>();
    windows.single_mut(world).unwrap().set_cursor_position(None);
    bench.settle();
    refused(&mut bench, "out of the window", [4, 0, 0]);
    bench.point_at(truck);

    bench.app.world_mut().resource_mut::<VehicleTool>().open = false;
    bench.settle();
    assert_eq!(aimed(&mut bench), [0, 0, 0], "the page is closed");
    assert_eq!(bench.aim().under, None);

    let mut bench = Bench::open(truck_without("wheel"));
    bench.pick("cab");
    bench.point_at(OFF_THE_TRUCK);
    refused(&mut bench, "nowhere free", [0, 0, 0]);
}

/// The truck is behind the palette too.
#[test]
fn a_click_on_the_palette_neither_removes_nor_places() {
    let mut bench = Bench::open(truck_without("wheel"));
    bench.pick("wheel");
    let (camera, eye) = bench.eye();
    let world = bench.app.world_mut();
    let mut buttons = world.query_filtered::<Entity, With<VehicleButton>>();
    let buttons: Vec<Entity> = buttons.iter(world).collect();
    let mut centers = buttons.iter().map(|b| rect(&bench.app, *b).center());
    let over_a_part = |at: &Vec2| {
        let ray = camera.viewport_to_world(&eye, *at).unwrap();
        under(bench.craft(), ray).is_some()
    };
    let at = centers.find(over_a_part).expect("a button over a part");
    let before = bench.craft().clone();
    bench.click_button(&VehicleButton::BothSides);
    assert!(!bench.tool().both_sides);
    assert_eq!(aimed(&mut bench), [4, 0, 0]);
    assert_eq!(*bench.craft(), before);
    bench.point_at(at);
    assert_eq!(bench.aim().under, None);
    bench.click(at, "right");
    assert_eq!(*bench.craft(), before);
}

/// A frame with a click shows what is left to do after it.
#[test]
fn a_click_is_aimed_after_and_drawn_in_its_own_frame() {
    let mut bench = Bench::open(truck_without("wheel"));
    bench.pick("wheel");
    bench.point_at(Vec2::new(900.0, 300.0));
    let aimed_at = bench.aim().filled.clone();
    bench.tx.send(button_down("left")).unwrap();
    bench.app.update();
    assert_eq!(bench.craft().vehicle_parts.len(), 35);
    assert_eq!(aimed(&mut bench), [2, 2, 1]);
    assert_ne!(bench.aim().filled, aimed_at);
    let copy = pieces_under::<With<VehicleCopy>>(&mut bench.app);
    let ids: Vec<u32> = copy.iter().map(|(id, _)| *id).collect();
    let new: Vec<u32> = bench.aim().filled.iter().map(|p| p.id).collect();
    assert_eq!(ids, new);
    assert_eq!(
        pieces_under::<With<VehicleRoot>>(&mut bench.app).len(),
        41 - 2
    );
}

/// What saves, reads out and draws the craft goes by its being changed.
#[test]
fn aiming_does_not_count_as_an_edit() {
    let edited = |bench: &Bench| {
        let world = bench.app.world();
        world
            .get_resource_ref::<EditorState>()
            .unwrap()
            .last_changed()
    };
    let mut bench = Bench::open(truck_without("wheel"));
    let before = edited(&bench);
    bench.pick("wheel");
    for x in [700.0, 900.0, 1100.0] {
        bench.point_at(Vec2::new(x, 300.0));
        assert_eq!(aimed(&mut bench), [4, 2, 1]);
    }
    assert_eq!(edited(&bench), before);
    bench.click(Vec2::new(900.0, 300.0), "left");
    assert_ne!(edited(&bench), before);
}

#[test]
fn another_craft_opened_with_a_part_picked_is_aimed_at_afresh() {
    let mut bench = Bench::open(truck_without("wheel"));
    bench.pick("wheel");
    bench.point_at(Vec2::new(900.0, 300.0));
    assert_eq!(aimed(&mut bench), [4, 2, 1]);
    edit(&mut bench.app, |e| e.craft = shipped_truck());
    assert_eq!(aimed(&mut bench), [0, 0, 0]);
    edit(&mut bench.app, |e| {
        e.craft = only(shipped_truck(), |p| p.id < 23)
    });
    assert_eq!(aimed(&mut bench), [2, 2, 1]);
}

/// A part the catalogue no longer has.
#[test]
fn an_unknown_part_takes_nothing_and_can_be_removed() {
    let mut craft = truck_without("mirror");
    let cab = id_of(&craft, "cab");
    craft
        .vehicle_parts
        .iter_mut()
        .find(|p| p.id == cab)
        .unwrap()
        .name = "cabin".into();
    let mut bench = Bench::open(craft);
    bench.pick("mirror");
    assert_eq!(bench.aim().places, []);
    let at = bench.pixel_on(cab);
    bench.point_at(at);
    let says = hud(&mut bench.app);
    assert!(says.contains("\nremove:  cabin\n"), "{says}");
    bench.click(at, "right");
    assert_eq!(bench.craft().vehicle_parts.len(), 34);
    assert!(bench.craft().vehicle_part(cab).is_none());
}

// ---- the see-through copy -----------------------------------------------------------------------

/// The pieces drawn under each entity with `F`: the part, what it is and where.
fn pieces_under<F: bevy::ecs::query::QueryFilter>(app: &mut App) -> Vec<(u32, String)> {
    let world = app.world_mut();
    let mut roots = world.query_filtered::<&Children, F>();
    let children: Vec<Entity> = roots.iter(world).flatten().copied().collect();
    let mut pieces = world.query::<(&Piece, &Transform)>();
    let found = children.iter().filter_map(|e| pieces.get(world, *e).ok());
    let mut found: Vec<_> = found
        .map(|(piece, at)| (piece.part, format!("{:?} {at:?}", piece.shape)))
        .collect();
    found.sort();
    found
}

#[test]
fn the_copy_shows_what_the_click_places() {
    // The part, the side already there, both sides, and how many pieces are shown.
    for (name, there, both, shown) in [
        ("wheel", None, true, 2),
        ("wheel", None, false, 1),
        ("wheel", Some("hub_left"), true, 1),
        ("shock", None, true, 4),
        ("seat", None, true, 2),
        ("front_axle", None, true, 1),
    ] {
        let front = id_of(&shipped_truck(), "front_axle");
        let craft = only(shipped_truck(), |p| {
            let m = p.mounting.as_ref();
            let kept = there.is_some()
                && m.is_some_and(|m| m.on == front && Some(m.point.as_str()) == there);
            let on_it = name == "front_axle" && m.is_some_and(|m| m.on == front);
            (p.name != name || kept) && !on_it
        });
        let mut bench = Bench::open(craft);
        bench
            .app
            .world_mut()
            .resource_mut::<VehicleTool>()
            .both_sides = both;
        bench.stand_back();
        bench.pick(name);
        let place = bench.aim().places[0].clone();
        let at = bench.middle(&place);
        bench.point_at(at);
        let copy = pieces_under::<With<VehicleCopy>>(&mut bench.app);
        assert_eq!(copy.len(), shown, "{name}, {there:?}, {both}");
        let before = bench.craft().vehicle_parts.clone();
        bench.click(at, "left");
        let new = |id: u32| before.iter().all(|p| p.id != id);
        let mut placed = pieces_under::<With<VehicleRoot>>(&mut bench.app);
        placed.retain(|(id, _)| new(*id));
        assert_eq!(copy, placed, "{name}, {there:?}, {both}");
    }
}

fn copies(app: &mut App) -> Vec<Entity> {
    let world = app.world_mut();
    let mut q = world.query_filtered::<Entity, With<VehicleCopy>>();
    q.iter(world).collect()
}

#[test]
fn the_copy_is_drawn_again_only_when_the_aim_changes() {
    let mut bench = Bench::open(truck_without("wheel"));
    bench.stand_back();
    bench.pick("wheel");
    let places = bench.aim().places.clone();
    let front = bench.middle(&places[0]);
    bench.point_at(front);
    let first = copies(&mut bench.app);
    assert_eq!(first.len(), 1);
    bench.point_at(front + Vec2::new(6.0, -4.0));
    assert_eq!(copies(&mut bench.app), first);
    let rear = bench.middle(&places[2]);
    bench.point_at(rear);
    let second = copies(&mut bench.app);
    assert!(second.len() == 1 && second != first);

    // The craft's own parts are drawn once, under their own root.
    assert_eq!(count::<With<VehicleRoot>>(&mut bench.app), 1);
    let own = pieces_under::<With<VehicleRoot>>(&mut bench.app);
    assert_eq!(own.len(), 41 - 4);

    // Drawn again if it is gone, whatever the aim was.
    bench.app.world_mut().entity_mut(second[0]).despawn();
    bench.app.update();
    assert_eq!(copies(&mut bench.app).len(), 1);

    toggle_page(&mut bench, false);
    assert_eq!(copies(&mut bench.app), []);
    toggle_page(&mut bench, true);
    bench.point_at(rear);
    assert_eq!(copies(&mut bench.app).len(), 1);
}

fn toggle_page(bench: &mut Bench, vehicle: bool) {
    bench.click_button(&VehicleButton::Open { vehicle });
}

#[test]
fn the_copy_goes_in_test_and_is_back_in_build() {
    let mut bench = Bench::open(truck_without("seat"));
    bench.pick("seat");
    bench.point_at(Vec2::new(900.0, 300.0));
    assert_eq!(copies(&mut bench.app).len(), 1);
    toggle(&mut bench.app);
    assert!(count::<With<TestEntity>>(&mut bench.app) > 0);
    assert_eq!(copies(&mut bench.app), []);
    toggle(&mut bench.app);
    bench.settle();
    assert_eq!(copies(&mut bench.app).len(), 1);
}

#[test]
fn a_frame_is_shown_on_an_empty_craft_and_stays() {
    let mut bench = Bench::open(VoxelCraft::new(0.1));
    bench.pick("frame");
    bench.point_at(Vec2::new(900.0, 300.0));
    let shown = copies(&mut bench.app);
    assert_eq!(shown.len(), 1);
    for _ in 0..5 {
        bench.app.update();
        assert_eq!(copies(&mut bench.app), shown);
    }
}

/// How many meshes of a copy were there when a frame's visibility was worked out and still cast a shadow.
#[derive(Resource, Default)]
struct SolidCopies(usize);

fn count_solid(
    copies: Query<Entity, With<VehicleCopy>>,
    children: Query<&Children>,
    solid: Query<(), (With<Mesh3d>, Without<bevy::light::NotShadowCaster>)>,
    mut found: ResMut<SolidCopies>,
) {
    let under = copies.iter().flat_map(|e| children.iter_descendants(e));
    found.0 += under.filter(|e| solid.contains(*e)).count();
}

/// A wheel's model is a scene, and a shock absorber's are single meshes that come by `fill_meshes`.
#[test]
fn every_mesh_of_a_copy_is_see_through_and_casts_no_shadow() {
    use bevy::light::NotShadowCaster;
    for name in ["wheel", "shock"] {
        // One is still on the truck, and has the copy's model.
        let truck = shipped_truck();
        let mut of_its_kind = truck.vehicle_parts.iter().filter(|p| p.name == name);
        let (off, on) = (
            of_its_kind.next().unwrap().id,
            of_its_kind.next().unwrap().id,
        );
        let mut bench = Bench::open(only(truck, |p| p.id != off));
        bench.pick(name);
        bench.point_at(Vec2::new(900.0, 300.0));
        let app = &mut bench.app;
        app.init_resource::<SolidCopies>().add_systems(
            PostUpdate,
            count_solid.in_set(VisibilitySystems::CheckVisibility),
        );
        // The glTF loader is added when the plugins finish.
        app.finish();
        app.cleanup();
        let start = std::time::Instant::now();
        let meshes = |app: &mut App,
                      under: Entity|
         -> Vec<(bool, bool, AssetId<StandardMaterial>)> {
            let world = app.world_mut();
            let mut q = world.query::<(
                Entity,
                &MeshMaterial3d<StandardMaterial>,
                Has<NotShadowCaster>,
            )>();
            let mut parents = world.query::<&ChildOf>();
            let materials = world.resource::<Assets<StandardMaterial>>();
            let mut is_under = |mut e: Entity| loop {
                match parents.get(world, e) {
                    Ok(p) if p.parent() == under => break true,
                    Ok(p) => e = p.parent(),
                    Err(_) => break false,
                }
            };
            let of = q.iter(world).filter(|(e, ..)| is_under(*e));
            let blend = |m: &MeshMaterial3d<StandardMaterial>| {
                let m = materials.get(&m.0);
                m.is_some_and(|m| m.alpha_mode == AlphaMode::Blend && m.base_color.alpha() < 0.9)
            };
            of.map(|(_, m, unlit)| (blend(m), unlit, m.id())).collect()
        };
        let copy = copies(app)[0];
        let world = app.world_mut();
        let mut roots = world.query_filtered::<&Children, With<VehicleRoot>>();
        let drawn: Vec<Entity> = roots.single(world).unwrap().to_vec();
        let mut pieces = world.query::<&Piece>();
        let is_on = |e: &Entity| pieces.get(world, *e).is_ok_and(|p| p.part == on);
        let own = drawn.into_iter().find(is_on).unwrap();
        while meshes(app, copy).is_empty() || meshes(app, own).is_empty() {
            app.update();
            let waited = start.elapsed().as_secs();
            assert!(waited < 60, "{name}: no mesh after {waited} s");
        }
        let (copy, own) = (meshes(app, copy), meshes(app, own));
        assert!(copy.iter().all(|m| m.0 && m.1), "{name}");
        // The craft's own parts have none of the copy's materials.
        let shared = |m: AssetId<StandardMaterial>| copy.iter().any(|c| c.2 == m);
        assert!(own.iter().all(|m| !m.1 && !shared(m.2)), "{name}");
        assert_eq!(app.world().resource::<SolidCopies>().0, 0, "{name}");
    }
}

// ---- marks --------------------------------------------------------------------------------------

#[test]
fn places_and_the_part_under_the_pointer_are_marked() {
    let mut bench = Bench::open(truck_without("wheel"));
    let marked = |bench: &Bench| -> Vec<(Mark, String)> {
        let marks = marks(bench.aim(), bench.craft());
        let name = |p: &VehiclePart| {
            p.mounting
                .as_ref()
                .map_or("root".into(), |m| m.point.clone())
        };
        marks.map(|(mark, p)| (mark, name(p))).collect()
    };
    let bed = id_of(bench.craft(), "bed");
    let on_bed = bench.pixel_on(bed);
    bench.point_at(on_bed);
    let under = (Mark::Under, "bed".to_owned());
    assert_eq!(marked(&bench), std::slice::from_ref(&under));
    bench.pick("wheel");
    bench.point_at(on_bed);
    use Mark::{Filled, Free};
    let mut want = Vec::new();
    // The rear wheels are the nearest to the bed.
    for (mark, point) in [
        (Free, "hub_left"),
        (Free, "hub_right"),
        (Filled, "hub_left"),
        (Filled, "hub_right"),
    ] {
        want.push((mark, point.to_owned()));
    }
    want.push(under);
    assert_eq!(marked(&bench), want);
    bench
        .app
        .world_mut()
        .resource_mut::<VehicleTool>()
        .both_sides = false;
    bench.settle();
    let filled = marked(&bench).iter().filter(|(m, _)| *m == Filled).count();
    assert_eq!(filled, 1);
    bench.point_at(OFF_THE_TRUCK);
    assert!(marked(&bench).iter().all(|(m, _)| *m != Mark::Under));
}

/// The points of the group's gizmo lines in the last frame.
fn drawn_points<G: GizmoConfigGroup>(app: &App) -> Vec<Vec3> {
    let handles = app
        .world()
        .resource::<bevy::gizmos::GizmoHandles>()
        .handles();
    let handle = handles.get(&std::any::TypeId::of::<G>()).cloned().flatten();
    let assets = app.world().resource::<Assets<GizmoAsset>>();
    let lines = handle.and_then(|h| assets.get(&h));
    let points = lines.map(|a| {
        let (list, strip) = (&a.buffer().list_positions, &a.buffer().strip_positions);
        list.iter().chain(strip).copied().collect()
    });
    points.unwrap_or_default()
}

/// How many points the group's gizmo lines had in the last frame.
pub(in crate::workshop_scene) fn drawn_lines<G: GizmoConfigGroup>(app: &App) -> usize {
    drawn_points::<G>(app).len()
}

/// The one place for the bed is boxed in.
#[test]
fn a_mark_encloses_its_part() {
    let mut bench = Bench::open(truck_without("bed"));
    bench.pick("bed");
    let boxes = &bench.aim().places[0].boxes;
    assert!(boxes.len() > 1);
    let low = boxes.iter().map(|b| b.center - b.half_extents);
    let low = low.reduce(DVec3::min).unwrap();
    let high = boxes.iter().map(|b| b.center + b.half_extents);
    let high = high.reduce(DVec3::max).unwrap();
    let points = drawn_points::<VehicleMarks>(&bench.app);
    let points = points.iter().filter(|p| p.is_finite());
    let (from, to) = points.fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(from, to), p| {
        (from.min(*p), to.max(*p))
    });
    assert!(from.distance(low.as_vec3()) < 1e-4, "{from} for {low}");
    assert!(to.distance(high.as_vec3()) < 1e-4, "{to} for {high}");
}

#[test]
fn the_place_aimed_at_is_marked_more_strongly() {
    let [free, filled, under] = [Mark::Free, Mark::Filled, Mark::Under].map(Mark::colour);
    assert!(free.alpha() < 0.6 && filled.alpha() == 1.0 && under.alpha() == 1.0);
    assert!(filled != under);
}

#[test]
fn the_marks_are_in_front_and_nothing_else_is() {
    let mut bench = Bench::open(truck_without("wheel"));
    let store = bench.app.world().resource::<GizmoConfigStore>();
    assert_eq!(store.config::<VehicleMarks>().0.depth_bias, -1.0);
    assert_eq!(store.config::<DefaultGizmoConfigGroup>().0.depth_bias, 0.0);
    bench.point_at(OFF_THE_TRUCK);
    assert_eq!(drawn_lines::<VehicleMarks>(&bench.app), 0);
    bench.pick("wheel");
    let four = drawn_lines::<VehicleMarks>(&bench.app);
    assert!(four > 0 && four.is_multiple_of(4), "{four}");
}

// ---- removing -----------------------------------------------------------------------------------

#[test]
fn a_right_click_removes_the_part_under_the_pointer_and_what_is_on_it() {
    let mut bench = Bench::open(shipped_truck());
    let gone = |bench: &Bench| -> Vec<String> {
        let truck = shipped_truck();
        let gone = truck.vehicle_parts.iter();
        let gone = gone.filter(|p| bench.craft().vehicle_part(p.id).is_none());
        gone.map(|p| p.name.clone()).collect()
    };
    let wheels = shipped_truck().vehicle_parts.into_iter();
    let mut near = wheels.filter(|p| p.name == "wheel" && p.place.x > 0.0 && p.place.z > 0.0);
    let wheel = near.next_back().unwrap();
    let at = bench.pixel_on(wheel.id);
    bench.click(at, "right");
    assert_eq!(gone(&bench), ["wheel"]);
    assert!(bench.craft().vehicle_part(wheel.id).is_none());
    let at = bench.pixel_on(id_of(bench.craft(), "bed"));
    bench.click(at, "right");
    assert_eq!(gone(&bench), ["bed", "wheel"]);
    let at = bench.pixel_on(id_of(bench.craft(), "cab"));
    bench.click(at, "right");
    assert_eq!(gone(&bench), ["cab", "mirror", "mirror", "bed", "wheel"]);
    let before = bench.craft().clone();
    bench.click(OFF_THE_TRUCK, "right");
    assert_eq!(*bench.craft(), before);
}

#[test]
fn the_part_whose_box_the_ray_enters_first_is_under_the_pointer() {
    let mut craft = VoxelCraft::new(0.1);
    craft.voxels = default_lattice().voxels;
    let at = |z: f64| DVec3::new(0.05, 0.05, z);
    craft.vehicle_parts = vec![block(1, at(-3.0)), block(2, at(-1.0)), block(3, at(2.0))];
    // One part's far box is listed before its near one.
    craft.vehicle_parts[0]
        .boxes
        .push(block(0, at(1.0)).boxes[0]);
    let from = |z: f32, to: Vec3| {
        let origin = Vec3::new(0.06, 0.04, z);
        under(&craft, Ray3d::new(origin, Dir3::new(to).unwrap()))
    };
    let ahead = Vec3::new(0.001, 0.001, -1.0);
    assert_eq!(from(5.0, ahead), Some(3));
    // From inside a part's box, what is in front of it. The voxels at the origin do not count.
    assert_eq!(from(2.0, ahead), Some(1));
    assert_eq!(from(0.0, ahead), Some(2));
    assert_eq!(from(5.0, Vec3::X), None);
    assert_eq!(from(5.0, -ahead), None);
}
