use super::*;

#[test]
fn clock_advances_scaled_by_warp() {
    let mut clock = SimClock {
        warp: 10.0,
        ..Default::default()
    };
    clock.advance(0.5);
    assert_eq!(clock.time, 5.0);
}

/// The sim plugins the scenes run share one `Update` frame. No
/// two of their systems that conflict may be left unordered, or the executor
/// picks their order by thread timing and a launch's frames are not repeatable.
#[test]
fn the_simulation_frame_has_no_unordered_conflicting_systems() {
    use crate::command::FlightControlPlugin;
    use crate::director::DirectorPlugin;
    use crate::handoff::HandoffPlugin;
    use crate::medium::{DescentPlugin, DiveTriggerPlugin, EntryInterface};
    use glam::DVec2;

    let body = CentralBody::EARTHLIKE;
    let orbit = Orbit::from_state(
        body.mu,
        DVec2::new(body.radius + 200_000.0, 0.0),
        DVec2::new(0.0, 8_200.0),
        0.0,
    )
    .unwrap();
    let mut app = App::new();
    app.insert_resource(Time::<()>::default());
    app.insert_resource(crate::active::Gravity { mu: body.mu });
    app.add_plugins(OrbitPlugin {
        central_body: body,
        initial_orbit: orbit,
    });
    app.add_plugins(FlightControlPlugin);
    app.add_plugins(DirectorPlugin);
    app.add_plugins(HandoffPlugin);
    app.add_plugins(DiveTriggerPlugin {
        interface: EntryInterface {
            surface_radius: body.radius,
            altitude: 100_000.0,
        },
    });
    app.add_plugins(DescentPlugin {
        substep_dt: 0.002,
        max_substeps: 4_000,
    });
    app.add_plugins(crate::diagnostics::SimDiagnosticsPlugin);
    app.world_mut().schedule_scope(Update, |world, update| {
        update.initialize(world).expect("Update builds");
        let pairs = update.graph().conflicting_systems();
        let on: Vec<Vec<String>> = pairs
            .iter()
            .map(|(_, _, ids)| ids.iter().map(|id| sim_data_name(world, *id)).collect())
            .collect();
        assert!(
            pairs.is_empty(),
            "{} unordered conflicting pairs, conflicting on {on:?}",
            pairs.len()
        );
    });
}

/// A readable name for the simulation data a conflict can be on (Bevy prints
/// names only with its `debug` feature).
fn sim_data_name(world: &World, id: bevy_ecs::component::ComponentId) -> String {
    use crate::active::ActiveBody;
    use crate::command::Command;
    use crate::director::{PendingSpawn, ScenarioFlight};
    use crate::handoff::LastHandoff;
    use bevy_ecs::message::Messages;
    let c = world.components();
    let named = [
        (c.component_id::<SimClock>(), "SimClock"),
        (c.component_id::<Messages<Command>>(), "Messages<Command>"),
        (c.component_id::<ScenarioFlight>(), "ScenarioFlight"),
        (c.component_id::<PendingSpawn>(), "PendingSpawn"),
        (c.component_id::<LastHandoff>(), "LastHandoff"),
        (c.component_id::<ActiveBody>(), "ActiveBody"),
        (c.component_id::<Craft>(), "Craft"),
        (c.component_id::<GearState>(), "GearState"),
    ];
    named
        .iter()
        .find(|(k, _)| *k == Some(id))
        .map_or_else(|| format!("{id:?}"), |(_, n)| n.to_string())
}

#[test]
fn paused_clock_does_not_advance() {
    let mut clock = SimClock {
        time: 3.0,
        warp: 4.0,
        paused: true,
        ..Default::default()
    };
    clock.advance(1.0);
    assert_eq!(clock.time, 3.0);
}
