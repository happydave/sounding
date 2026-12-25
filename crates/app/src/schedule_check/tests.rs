use super::*;
use crate::{add_scene, add_shared_plugins, Scene};

/// Every scene `main` can select. The scenario aliases differ only by document.
const SCENES: [Scene; 23] = [
    Scene::Editor,
    Scene::Bodies,
    Scene::Planet,
    Scene::Rover,
    Scene::Dive,
    Scene::Break,
    Scene::Compartments,
    Scene::Flooding,
    Scene::WindTunnel,
    Scene::Materials,
    Scene::Skins,
    Scene::Land,
    Scene::Collide,
    Scene::Crash,
    Scene::Workshop,
    Scene::TerrainMesh,
    Scene::Gallery,
    Scene::Harbor,
    Scene::Surface,
    Scene::Moon,
    Scene::Scenario("content/scenarios/first-flight.ron"),
    Scene::Resume,
    Scene::Truck,
];

/// A distinct number per variant; a new variant does not compile until it has one.
fn variant(scene: Scene) -> usize {
    match scene {
        Scene::Editor => 0,
        Scene::Bodies => 1,
        Scene::Planet => 2,
        Scene::Rover => 3,
        Scene::Dive => 4,
        Scene::Break => 5,
        Scene::Compartments => 6,
        Scene::Flooding => 7,
        Scene::WindTunnel => 8,
        Scene::Materials => 9,
        Scene::Skins => 10,
        Scene::Land => 11,
        Scene::Collide => 12,
        Scene::Crash => 13,
        Scene::Workshop => 14,
        Scene::TerrainMesh => 15,
        Scene::Gallery => 16,
        Scene::Harbor => 17,
        Scene::Surface => 18,
        Scene::Moon => 19,
        Scene::Scenario(_) => 20,
        Scene::Resume => 21,
        Scene::Truck => 22,
    }
}

/// `scene` as `main` composes it, in capture mode, without the window, the
/// renderer or the capture runner.
fn scene_app(scene: Scene) -> App {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        bevy::asset::AssetPlugin::default(),
        bevy::state::app::StatesPlugin,
    ))
    .init_asset::<Mesh>()
    .init_asset::<Image>()
    .init_asset::<StandardMaterial>()
    .init_asset::<Font>();
    crate::capture::add_frame_systems(&mut app);
    // Port 0: an ephemeral loopback port, never the app's.
    add_shared_plugins(&mut app, 0);
    add_scene(&mut app, scene, false);
    app
}

#[test]
fn the_scene_list_holds_every_scene() {
    let mut seen: Vec<usize> = SCENES.iter().map(|s| variant(*s)).collect();
    seen.sort_unstable();
    assert_eq!(seen, (0..SCENES.len()).collect::<Vec<_>>());
}

/// The multi-threaded executor runs two conflicting systems with no order between
/// them in whichever order thread timing allows, so a frame can differ from one
/// launch to the next. Every scene's `Update` leaves no such pair.
#[test]
fn every_scene_leaves_no_update_system_order_to_the_executor() {
    let mut failures = Vec::new();
    for scene in SCENES {
        let mut app = scene_app(scene);
        let pairs = describe_unordered_conflicts(&mut app);
        if !pairs.is_empty() {
            failures.push(format!(
                "{scene:?}: {} unordered conflicting pairs\n  {}",
                pairs.len(),
                pairs.join("\n  ")
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "{}\n(system and data names print with `--features bevy/debug`)",
        failures.join("\n")
    );
}

/// The net adapter's systems, which `NetPlugin` adds only when the environment configures it, run
/// beside the scenario scene: the pair leaves no order to the executor and every system has a place.
#[test]
fn the_scenario_scene_with_the_net_adapter_leaves_no_order_to_the_executor() {
    let scenario = Scene::Scenario("content/scenarios/play.ron");
    let mut app = scene_app(scenario);
    crate::net::add_net_systems(&mut app);
    let pairs = describe_unordered_conflicts(&mut app);
    assert!(
        pairs.is_empty(),
        "{} unordered conflicting pairs\n  {}\n(names print with `--features bevy/debug`)",
        pairs.len(),
        pairs.join("\n  ")
    );
    let mut app = scene_app(scenario);
    crate::net::add_net_systems(&mut app);
    let unplaced = unplaced_systems(&mut app);
    assert!(
        unplaced.is_empty(),
        "outside `SimSystems`: {}",
        unplaced.join(", ")
    );
}

/// Every `Update` system has a place in the frame order, including one that
/// shares no data yet, which the conflict test cannot see.
#[test]
fn every_scene_update_system_has_a_place_in_the_frame() {
    let mut failures = Vec::new();
    for scene in SCENES {
        let mut app = scene_app(scene);
        let unplaced = unplaced_systems(&mut app);
        if !unplaced.is_empty() {
            failures.push(format!(
                "{scene:?}: {} systems outside `SimSystems`: {}",
                unplaced.len(),
                unplaced.join(", ")
            ));
        }
    }
    assert!(
        failures.is_empty(),
        "{}\n(system names print with `--features bevy/debug`)",
        failures.join("\n")
    );
}
