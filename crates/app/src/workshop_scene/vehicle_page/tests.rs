use bevy::input::keyboard::Key;

use super::*;
use crate::build::{PaletteRoot, PALETTE_ACTIVE};
use crate::editor::PointerOnPalette;
use crate::ui_layout::rect;
use crate::vehicle_render::tests::{content, shipped_truck};
use crate::workshop_scene::lattice::default_lattice;
use crate::workshop_scene::vehicle::tests::{count, edit, hud, press, toggle, workshop};
use crate::workshop_scene::vehicle_build::tests::{drawn_lines, truck_without, Bench};

const OPEN: VehicleButton = VehicleButton::Open { vehicle: true };
const CLOSE: VehicleButton = VehicleButton::Open { vehicle: false };
const CLEAR: Vec2 = Vec2::new(900.0, 300.0);

fn pick(name: &str) -> VehicleButton {
    VehicleButton::Pick(name.into())
}

fn background(bench: &mut Bench, does: &VehicleButton) -> Color {
    let button = bench.button(does);
    bench.app.world().get::<BackgroundColor>(button).unwrap().0
}

/// The colour and the text of a button's label.
fn label(bench: &mut Bench, does: &VehicleButton) -> (Color, String) {
    let button = bench.button(does);
    let world = bench.app.world();
    let label = *world.get::<Children>(button).unwrap().last().unwrap();
    let colour = world.get::<TextColor>(label).unwrap().0;
    (colour, world.get::<Text>(label).unwrap().0.clone())
}

/// The names of the parts whose entries are dimmed.
fn dimmed(bench: &mut Bench) -> Vec<String> {
    let world = bench.app.world();
    let parts = world.resource::<VehicleParts>();
    let names: Vec<String> = parts
        .catalogue
        .entries()
        .iter()
        .map(|e| e.name.clone())
        .collect();
    let mut dimmed = names;
    dimmed.retain(|name| label(bench, &pick(name)).0 == DIMMED);
    dimmed
}

#[test]
fn a_click_opens_a_page_and_picks_a_part() {
    let mut bench = Bench::new(default_lattice());
    assert!(!bench.tool().open && bench.tool().chosen.is_none());
    assert_eq!(background(&mut bench, &CLOSE), PALETTE_ACTIVE);
    bench.click_button(&OPEN);
    assert!(bench.tool().open);
    assert_eq!(background(&mut bench, &OPEN), PALETTE_ACTIVE);
    assert_ne!(background(&mut bench, &CLOSE), PALETTE_ACTIVE);
    bench.pick("cab");
    assert_eq!(bench.tool().chosen.as_deref(), Some("cab"));
    assert_eq!(background(&mut bench, &pick("cab")), PALETTE_ACTIVE);
    bench.pick("bed");
    assert_eq!(bench.tool().chosen.as_deref(), Some("bed"));
    assert_ne!(background(&mut bench, &pick("cab")), PALETTE_ACTIVE);
    bench.pick("bed");
    assert_eq!(bench.tool().chosen, None);
    // Nothing was built on the way.
    assert_eq!(*bench.craft(), default_lattice());
    bench.click_button(&CLOSE);
    assert!(!bench.tool().open);
}

#[test]
fn a_click_between_the_tabs_and_the_page_does_nothing() {
    for vehicle in [false, true] {
        let mut bench = Bench::new(truck_without("wheel"));
        bench.click_button(if vehicle { &OPEN } else { &CLOSE });
        if vehicle {
            bench.pick("wheel");
            assert_eq!(bench.aim().places.len(), 4);
        }
        let world = bench.app.world_mut();
        let mut pages = world.query::<(Entity, &Page)>();
        let (page, _) = pages
            .iter(world)
            .find(|(_, p)| p.vehicle == vehicle)
            .unwrap();
        let page = rect(&bench.app, page);
        let open = bench.button(&OPEN);
        let tab = rect(&bench.app, open);
        let before = bench.craft().clone();
        assert!(tab.max.y < page.min.y);
        for y in tab.max.y as i32 + 1..page.min.y as i32 + 4 {
            let at = Vec2::new(100.0, y as f32);
            bench.point_at(at);
            assert!(bench.app.world().resource::<PointerOnPalette>().0, "{at}");
            bench.click(at, "left");
            bench.click(at, "right");
            assert_eq!(*bench.craft(), before, "{at}");
        }
    }
}

#[test]
fn a_part_with_nowhere_to_go_is_dimmed() {
    let mut bench = Bench::open(default_lattice());
    let all = dimmed(&mut bench);
    assert!(
        all.len() == 22 && !all.contains(&"frame".to_owned()),
        "{all:?}"
    );
    edit(&mut bench.app, |e| e.craft = shipped_truck());
    assert_eq!(dimmed(&mut bench).len(), 23);
    edit(&mut bench.app, |e| e.craft = truck_without("cab"));
    let free = dimmed(&mut bench);
    assert!(
        free.len() == 22 && !free.contains(&"cab".to_owned()),
        "{free:?}"
    );
}

#[test]
fn both_sides_is_on_until_the_key_or_the_switch_turns_it_off() {
    let mut bench = Bench::open(default_lattice());
    let says = |bench: &mut Bench| {
        let on = background(bench, &VehicleButton::BothSides) == PALETTE_ACTIVE;
        (
            bench.tool().both_sides,
            on,
            label(bench, &VehicleButton::BothSides).1,
        )
    };
    let on = (true, true, "both sides: on [Y]".to_owned());
    let off = (false, false, "both sides: off [Y]".to_owned());
    assert_eq!(says(&mut bench), on);
    let y = |bench: &mut Bench| {
        press(&mut bench.app, KeyCode::KeyY, Key::Character("y".into()));
        bench.settle();
    };
    y(&mut bench);
    assert_eq!(says(&mut bench), off);
    y(&mut bench);
    assert_eq!(says(&mut bench), on);
    for want in [&off, &on] {
        bench.click_button(&VehicleButton::BothSides);
        bench.point_at(CLEAR);
        assert_eq!(says(&mut bench), *want);
    }
    bench.click_button(&CLOSE);
    y(&mut bench);
    assert!(bench.tool().both_sides, "the key is the vehicle page's");
}

#[test]
fn the_library_keeps_the_page_from_the_keys_and_the_mouse() {
    let mut bench = Bench::open(default_lattice());
    press(&mut bench.app, KeyCode::KeyK, Key::Character("k".into()));
    press(&mut bench.app, KeyCode::KeyY, Key::Character("y".into()));
    bench.click_button(&pick("frame"));
    bench.click_button(&VehicleButton::BothSides);
    bench.click_button(&CLOSE);
    let modal = bench.app.world().resource::<CraftLibraryModal>();
    let CraftLibraryModal::Naming { buffer, .. } = modal else {
        panic!("the prompt is open");
    };
    assert_eq!(buffer, "rovery");
    let tool = bench.tool();
    assert!(tool.open && tool.both_sides && tool.chosen.is_none());
}

#[test]
fn the_page_and_the_part_outlast_a_visit_to_test() {
    let mut bench = Bench::open(shipped_truck());
    bench.pick("wheel");
    toggle(&mut bench.app);
    assert_eq!(count::<With<PaletteRoot>>(&mut bench.app), 0);
    toggle(&mut bench.app);
    bench.settle();
    assert!(bench.tool().open);
    assert_eq!(background(&mut bench, &pick("wheel")), PALETTE_ACTIVE);
    assert_eq!(dimmed(&mut bench).len(), 23);
    let world = bench.app.world_mut();
    let mut pages = world.query::<(&Page, &Node)>();
    let mut shown: Vec<_> = pages
        .iter(world)
        .map(|(p, n)| (p.vehicle, n.display))
        .collect();
    shown.sort_by_key(|(vehicle, _)| *vehicle);
    assert_eq!(shown, [(false, Display::None), (true, Display::Flex)]);
}

/// Build is entered before the catalogue has loaded.
#[test]
fn the_page_is_made_again_when_the_catalogue_loads() {
    let mut bench = Bench::open(default_lattice());
    let texts = |bench: &mut Bench| -> Vec<String> {
        let world = bench.app.world_mut();
        let mut q = world.query::<&Text>();
        q.iter(world).map(|t| t.0.clone()).collect()
    };
    let none = "NO CATALOGUE OF PARTS".to_owned();
    assert!(!texts(&mut bench).contains(&none));
    assert_eq!(count::<With<VehicleButton>>(&mut bench.app), 2 + 23 + 1);
    let shipped = {
        let mut parts = bench.app.world_mut().resource_mut::<VehicleParts>();
        std::mem::take(&mut parts.catalogue)
    };
    bench.settle();
    assert!(texts(&mut bench).contains(&none));
    assert_eq!(count::<With<VehicleButton>>(&mut bench.app), 2);
    assert_eq!(count::<With<PartsPage>>(&mut bench.app), 1);
    bench
        .app
        .world_mut()
        .resource_mut::<VehicleParts>()
        .catalogue = shipped;
    bench.settle();
    assert_eq!(count::<With<VehicleButton>>(&mut bench.app), 2 + 23 + 1);
    assert_eq!(count::<With<PartsPage>>(&mut bench.app), 1);

    // A catalogue that is not there: the page says so from the start.
    let mut app = crate::ui_layout::headless_scene_app();
    app.insert_resource(VehicleParts::from_folder(content().join("nowhere")));
    crate::add_scene(&mut app, crate::Scene::Workshop, false);
    app.update();
    app.update();
    assert_eq!(count::<With<PartsPage>>(&mut app), 1);
    assert_eq!(count::<With<VehicleButton>>(&mut app), 2);
}

// ---- which page the mouse and the keys work on --------------------------------------------------

/// The same keys and clicks on each page, over a truck.
#[test]
fn cells_are_edited_on_their_page_and_nowhere_else() {
    for vehicle in [false, true] {
        let mut craft = shipped_truck();
        craft.voxels = default_lattice().voxels;
        let mut bench = Bench::new(craft.clone());
        bench.click_button(if vehicle { &OPEN } else { &CLOSE });
        let key = |bench: &mut Bench, code| {
            press(
                &mut bench.app,
                code,
                Key::Unidentified(bevy::input::keyboard::NativeKey::Unidentified),
            );
        };
        let state = |bench: &Bench| {
            let e = bench.app.world().resource::<EditorState>();
            let c = &e.craft;
            (
                e.brush.label(),
                e.material,
                e.cursor,
                c.voxels.len(),
                c.devices.len(),
                c.parts.len(),
            )
        };
        let before = state(&bench);
        assert_eq!(before.0, "voxel");
        // Off the truck and on the floor.
        let floor = Vec2::new(1000.0, 640.0);
        assert_eq!(
            {
                bench.point_at(floor);
                bench.aim().under
            },
            None
        );
        let mut after = Vec::new();
        key(&mut bench, KeyCode::Tab);
        after.push(state(&bench));
        key(&mut bench, KeyCode::Space);
        after.push(state(&bench));
        key(&mut bench, KeyCode::Backspace);
        after.push(state(&bench));
        key(&mut bench, KeyCode::PageUp);
        after.push(state(&bench));
        key(&mut bench, KeyCode::Digit3);
        after.push(state(&bench));
        key(&mut bench, KeyCode::Space);
        after.push(state(&bench));
        key(&mut bench, KeyCode::Tab);
        bench.click(floor, "left");
        after.push(state(&bench));
        bench.click(floor, "right");
        after.push(state(&bench));
        assert_eq!(bench.craft().vehicle_parts, craft.vehicle_parts);
        if vehicle {
            assert!(after.iter().all(|s| *s == before), "{after:?}");
            assert_eq!(*bench.craft(), craft);
            continue;
        }
        let (at, up) = (before.2, before.2 + IVec3::Y);
        let want = [
            ("voxel", 1, at, 8, 0, 0),
            ("voxel", 1, at, 9, 0, 0),
            ("voxel", 1, at, 8, 0, 0),
            ("voxel", 1, up, 8, 0, 0),
            ("battery", 1, up, 8, 0, 0),
            ("battery", 1, up, 8, 1, 0),
            ("voxel", 2, up, 9, 1, 0),
            ("voxel", 2, up, 8, 1, 0),
        ];
        assert_eq!(after, want);
    }
}

/// The cursor and the hover are the cells' page's; the axes of the mass are on both.
#[test]
fn the_cursor_is_drawn_on_the_cells_page_and_the_axes_on_both() {
    let lines = |bench: &Bench| drawn_lines::<DefaultGizmoConfigGroup>(&bench.app);
    let mut bench = Bench::new(sounding_sim::voxel::VoxelCraft::new(0.1));
    bench.point_at(CLEAR);
    let with_hover = lines(&bench);
    assert!(with_hover > 0);
    bench.click_button(&OPEN);
    bench.point_at(CLEAR);
    assert_eq!(lines(&bench), 0, "nothing to draw axes for");
    let hover = bench.app.world().resource::<crate::editor::HoverState>();
    assert!(hover.0.is_none());
    edit(&mut bench.app, |e| e.craft = shipped_truck());
    let axes = lines(&bench);
    assert!(axes > 0);
    bench.click_button(&CLOSE);
    bench.point_at(CLEAR);
    assert_eq!(lines(&bench), axes + with_hover);
}

// ---- the read-out -------------------------------------------------------------------------------

#[test]
fn the_read_out_says_what_the_mouse_would_do() {
    let mut bench = Bench::open(default_lattice());
    bench.point_at(CLEAR);
    let mass = default_lattice().mass_properties().unwrap().mass;
    let says = |bench: &mut Bench, lines: &str, mass: f64| {
        bench.settle();
        let want = format!("workshop · BUILD\n{lines}\nmass:    {mass:.0} kg");
        assert_eq!(hud(&mut bench.app), want);
    };
    let none = "vehicle: 0 parts, 0 wheels";
    says(
        &mut bench,
        &format!("part:    none picked\nsides:   both [Y]\nremove:  \n{none}"),
        mass,
    );
    bench.pick("cab");
    says(
        &mut bench,
        &format!("part:    Cab: start with Frame\nsides:   both [Y]\nremove:  \n{none}"),
        mass,
    );
    bench.pick("frame");
    says(
        &mut bench,
        &format!("part:    Frame: 1 place is free\nsides:   both [Y]\nremove:  \n{none}"),
        mass,
    );

    let whole = shipped_truck();
    edit(&mut bench.app, |e| e.craft = whole.clone());
    let cab = whole
        .vehicle_parts
        .iter()
        .find(|p| p.name == "cab")
        .unwrap()
        .id;
    let on_cab = bench.pixel_on(cab);
    bench.point_at(on_cab);
    bench.pick("wheel");
    press(&mut bench.app, KeyCode::KeyY, Key::Character("y".into()));
    let all = "vehicle: 37 parts, 4 wheels";
    says(
        &mut bench,
        &format!("part:    Wheel: no place is free\nsides:   one [Y]\nremove:  \n{all}"),
        2_400.0,
    );
    bench.point_at(on_cab);
    says(
        &mut bench,
        &format!(
            "part:    Wheel: no place is free\nsides:   one [Y]\nremove:  Cab and 2 on it\n{all}"
        ),
        2_400.0,
    );
    edit(&mut bench.app, |e| e.craft = truck_without("wheel"));
    let mirror = whole
        .vehicle_parts
        .iter()
        .find(|p| p.name == "mirror")
        .unwrap()
        .id;
    let on_mirror = bench.pixel_on(mirror);
    bench.point_at(on_mirror);
    says(
        &mut bench,
        "part:    Wheel: 4 places are free\nsides:   one [Y]\nremove:  Mirror\nvehicle: 33 parts, 0 wheels",
        2_100.0,
    );
    bench.app.world_mut().spawn(Gamepad::default());
    bench.settle();
    assert!(hud(&mut bench.app).ends_with(" kg\ngamepad: connected"));
}

/// Compared whole: the page of vehicle parts leaves this text alone.
#[test]
fn the_cells_page_reads_out_as_before() {
    let mut app = workshop(default_lattice());
    assert_eq!(
        hud(&mut app),
        "workshop · BUILD\nbrush:   voxel (aluminium)\nshape:   cube · auto/1 · solid [X/H]\nplace:   solid [T]\nvoxels:  8\npanels:  0\ndevices: 5\nwheels:  0\nmass:    21 kg\nmotor:   Standard (2500 N·m, top 850) [M]"
    );
}
