use super::*;
use crate::sim::SimClock;
use crate::telemetry::ScenarioTelemetry;

/// A snapshot whose scenario block reports the given flight readout.
fn snap(altitude: f64, speed: f64, airborne: bool) -> Telemetry {
    let block = ScenarioTelemetry {
        id: "s".into(),
        name: "S".into(),
        altitude,
        speed,
        airborne,
        ..Default::default()
    };
    Telemetry::capture(&SimClock::default(), None, 1.0, None).with_scenario(block)
}

#[test]
fn leaves_query_the_snapshot() {
    let alt = Condition::AltitudeAbove(100.0);
    let mut st = NodeState::for_condition(&alt);
    assert!(!st.poll(&alt, &snap(50.0, 0.0, true)));
    assert!(st.poll(&alt, &snap(150.0, 0.0, true)));
    // No scenario block ⇒ leaves are false (nothing to query).
    let bare = Telemetry::capture(&SimClock::default(), None, 1.0, None);
    let mut st2 = NodeState::for_condition(&alt);
    assert!(!st2.poll(&alt, &bare));
}

#[test]
fn latching_is_monotone() {
    let alt = Condition::AltitudeAbove(100.0);
    let mut st = NodeState::for_condition(&alt);
    assert!(st.poll(&alt, &snap(150.0, 0.0, true)));
    // The state regressing below the threshold does not un-satisfy.
    assert!(st.poll(&alt, &snap(10.0, 0.0, false)));
    assert_eq!(st.progress(&alt), 1.0);
}

#[test]
fn all_and_any_compose() {
    let both = Condition::All(vec![
        Condition::AltitudeAbove(100.0),
        Condition::SpeedAbove(50.0),
    ]);
    let mut st = NodeState::for_condition(&both);
    // Children latch independently across polls (warp-coarse polling).
    assert!(!st.poll(&both, &snap(150.0, 10.0, true)));
    assert_eq!(st.progress(&both), 0.5);
    assert!(
        st.poll(&both, &snap(10.0, 80.0, true)),
        "second leaf latches; first stayed latched"
    );

    let either = Condition::Any(vec![
        Condition::AltitudeAbove(100.0),
        Condition::SpeedAbove(50.0),
    ]);
    let mut st = NodeState::for_condition(&either);
    assert!(st.poll(&either, &snap(150.0, 0.0, true)));
}

#[test]
fn sequence_requires_order() {
    let seq = Condition::Sequence(vec![Condition::Airborne, Condition::AltitudeAbove(100.0)]);
    let mut st = NodeState::for_condition(&seq);
    // Second leaf's state holds first — but it may not latch before the
    // first: still incomplete, and progress shows only what's legal.
    assert!(!st.poll(&seq, &snap(150.0, 0.0, false)));
    assert_eq!(st.progress(&seq), 0.0);
    // First leaf latches; second begins on a later poll.
    assert!(!st.poll(&seq, &snap(150.0, 0.0, true)));
    assert_eq!(st.progress(&seq), 0.5);
    assert!(
        st.poll(&seq, &snap(150.0, 0.0, false)),
        "ordered completion"
    );
}

/// WI 739: the timed-event leaf queries elapsed flight time; T ≤ 0 is
/// satisfied at the first poll (documented, not an error).
#[test]
fn elapsed_leaf_queries_flight_time() {
    let timed = Condition::ElapsedAbove(2.0);
    let mut st = NodeState::for_condition(&timed);
    let at = |elapsed: f64| {
        let block = ScenarioTelemetry {
            id: "s".into(),
            name: "S".into(),
            elapsed,
            ..Default::default()
        };
        Telemetry::capture(&SimClock::default(), None, 1.0, None).with_scenario(block)
    };
    assert!(!st.poll(&timed, &at(1.0)));
    assert!(st.poll(&timed, &at(2.5)));

    let immediate = Condition::ElapsedAbove(0.0);
    let mut st = NodeState::for_condition(&immediate);
    assert!(st.poll(&immediate, &at(0.1)), "T ≤ 0 holds at first poll");
}

#[test]
fn parse_validates_format_and_vacuousness() {
    let good = r#"(format: 2, id: "m", name: "M",
            objective: AltitudeAbove(100.0),
            effects: [Lore("nice hop")])"#;
    let m = parse_mission(good).unwrap();
    assert_eq!(m.offer, Offer::Immediate);
    assert_eq!(m.effects.len(), 1);

    assert!(matches!(
        parse_mission(r#"(format: 9, id: "m", name: "M", objective: Airborne)"#),
        Err(MissionError::Format { found: 9 })
    ));
    assert!(matches!(
        parse_mission(r#"(format: 2, id: "m", name: "M", objective: All([]))"#),
        Err(MissionError::VacuousObjective)
    ));
    assert!(matches!(
        parse_mission(r#"(format: 2, id: "m", name: "M", objective: Airborne, surprise: 1)"#),
        Err(MissionError::Parse(_))
    ));
}

#[test]
fn command_effects_are_the_envelope() {
    // An effect carrying a real Command round-trips through serde (the
    // document is data; the command is the same envelope the bus uses).
    let text = r#"(format: 2, id: "m", name: "M",
            objective: Airborne,
            effects: [Command(SetWarp(4.0)), Lore("go")])"#;
    let m = parse_mission(text).unwrap();
    assert_eq!(m.effects[0], Effect::Command(Command::SetWarp(4.0)));
}
