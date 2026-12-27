use super::*;
use crate::ui_layout::{fits, headless_ui_app, overlap, rect};

/// The part list and the inspector, laid out headless at 1280×720 with each catalog part
/// selected in turn (WI 2991).
#[test]
fn the_list_and_the_inspector_fit_and_stay_apart_for_every_part() {
    let (w, h) = (1280, 720);
    let mut app = headless_ui_app(w, h);
    app.insert_resource(Selected(None))
        .add_systems(Startup, setup)
        .add_systems(Update, update_inspector);
    app.update();
    let world = app.world_mut();
    let inspector = world
        .query_filtered::<Entity, With<InspectorText>>()
        .single(world)
        .expect("the inspector");
    let list = world
        .query_filtered::<Entity, (With<Text>, Without<InspectorText>)>()
        .single(world)
        .expect("the part list");
    for (i, part) in CATALOG.iter().enumerate() {
        app.world_mut().resource_mut::<Selected>().0 = Some(i);
        app.update();
        app.update();
        let (l, r) = (rect(&app, list), rect(&app, inspector));
        let name = part.name;
        assert!(r.width() > 0.0, "{name}: inspector laid out");
        assert!(fits(l, w, h), "{name}: list {l:?} leaves the window");
        assert!(fits(r, w, h), "{name}: inspector {r:?} leaves the window");
        assert!(
            !overlap(l, r),
            "{name}: list {l:?} and inspector {r:?} overlap"
        );
    }
}

#[test]
fn the_inspector_says_what_the_kits_manifest_says_of_each_part() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("assets/models/rover-parts/manifest.json");
    let manifest: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let mut app = App::new();
    app.insert_resource(Selected(None))
        .add_systems(Update, update_inspector);
    let text = app.world_mut().spawn((Text::default(), InspectorText)).id();
    for (i, part) in CATALOG.iter().enumerate() {
        app.world_mut().resource_mut::<Selected>().0 = Some(i);
        app.update();
        let shown = &app.world().get::<Text>(text).unwrap().0;
        let kit = &manifest["parts"][part.name];
        for line in [
            format!("material: {}", kit["material_set"].as_str().unwrap()),
            format!("orientation: {}", kit["orientation"].as_str().unwrap()),
            format!("verts: {}", kit["verts"]),
        ] {
            assert!(
                shown.lines().any(|l| l == line),
                "{}: {line:?} is not in {shown:?}",
                part.name
            );
        }
    }
}
