use super::*;

fn circular() -> Orbit {
    Orbit::from_state(1.0, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.0), 0.0).unwrap()
}

#[test]
fn set_warp_clamps_to_bounds() {
    let mut clock = SimClock::default();
    apply_command(&Command::SetWarp(1000.0), &mut clock, None);
    assert_eq!(clock.warp, MAX_WARP);
    apply_command(&Command::SetWarp(0.001), &mut clock, None);
    assert_eq!(clock.warp, MIN_WARP);
}

#[test]
fn set_paused_applies() {
    let mut clock = SimClock::default();
    apply_command(&Command::SetPaused(true), &mut clock, None);
    assert!(clock.paused);
}

#[test]
fn maneuver_applies_including_to_a_hyperbolic_escape() {
    let mut clock = SimClock::default();

    let mut orbit = circular();
    let apo_before = orbit.apoapsis_radius();
    let ok = apply_command(
        &Command::ExecuteManeuver {
            delta_v: DVec2::new(0.0, 0.1),
        },
        &mut clock,
        Some(&mut orbit),
    );
    assert!(ok);
    assert!(orbit.apoapsis_radius() > apo_before + 1e-3);

    // A large prograde burn now escapes onto a represented hyperbolic conic
    // (WI 528) — the maneuver applies and the orbit becomes unbound.
    let mut orbit2 = circular();
    let escaped = apply_command(
        &Command::ExecuteManeuver {
            delta_v: DVec2::new(0.0, 5.0),
        },
        &mut clock,
        Some(&mut orbit2),
    );
    assert!(escaped, "escape maneuver applies (hyperbolic conic)");
    assert!(!orbit2.is_bound(), "the resulting orbit is hyperbolic");
    assert!(orbit2.eccentricity > 1.0);
}

#[test]
fn maneuver_keeps_position_continuous() {
    // Applied at the current instant, an impulsive burn changes velocity, not
    // position — so the craft does not jump.
    let mut clock = SimClock {
        time: 2.3,
        warp: 1.0,
        paused: false,
        ..Default::default()
    };
    let mut orbit = circular();
    let before = orbit.position(clock.time);
    apply_command(
        &Command::ExecuteManeuver {
            delta_v: DVec2::new(0.05, 0.1),
        },
        &mut clock,
        Some(&mut orbit),
    );
    let after = orbit.position(clock.time);
    assert!(
        (after - before).length() < 1e-9,
        "position must be continuous across a burn"
    );
}

#[test]
fn maneuver_without_craft_is_noop() {
    let mut clock = SimClock::default();
    let applied = apply_command(
        &Command::ExecuteManeuver {
            delta_v: DVec2::ZERO,
        },
        &mut clock,
        None,
    );
    assert!(!applied);
}

#[test]
fn step_accrues_clamps_and_clears_on_pause_toggle() {
    let mut clock = SimClock::default();
    // Accrues and clamps to MAX_STEP_BUDGET.
    apply_command(&Command::Step { seconds: 0.1 }, &mut clock, None);
    apply_command(&Command::Step { seconds: 0.2 }, &mut clock, None);
    assert!((clock.step_budget - 0.3).abs() < 1e-12);
    apply_command(&Command::Step { seconds: 100.0 }, &mut clock, None);
    assert_eq!(clock.step_budget, MAX_STEP_BUDGET);
    // A negative request never reduces the budget below the accrued value.
    apply_command(&Command::Step { seconds: -10.0 }, &mut clock, None);
    assert_eq!(clock.step_budget, MAX_STEP_BUDGET);
    // Toggling pause clears the pending budget.
    apply_command(&Command::SetPaused(true), &mut clock, None);
    assert_eq!(clock.step_budget, 0.0);
}

#[test]
fn command_json_round_trips() {
    for cmd in [
        Command::SetWarp(4.0),
        Command::SetPaused(true),
        Command::Step { seconds: 0.25 },
        Command::ExecuteManeuver {
            delta_v: DVec2::new(0.1, -0.2),
        },
    ] {
        let json = serde_json::to_string(&cmd).unwrap();
        let back: Command = serde_json::from_str(&json).unwrap();
        assert_eq!(cmd, back, "round-trip failed via {json}");
    }
}

#[test]
fn executor_applies_a_queued_command() {
    let mut app = App::new();
    app.insert_resource(SimClock::default());
    app.add_plugins(FlightControlPlugin);
    app.world_mut().write_message(Command::SetWarp(8.0));
    app.update();
    assert_eq!(app.world().resource::<SimClock>().warp, 8.0);
}
