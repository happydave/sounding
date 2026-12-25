use super::*;
use glam::DVec2;

/// WI 1202: the subspaces block is additive (absent deserializes to None)
/// and round-trips with sparse fields.
#[test]
fn subspaces_block_is_additive_and_round_trips() {
    let row = SubspaceTelemetry {
        subspace_id: "sub-1".into(),
        universe_time: Some(1500.0),
        rate: Some(100.0),
        ahead_s: Some(320.5),
        members: vec!["alice".into(), "bob".into()],
        ours: true,
        member_drift: None,
        engagement_id: None,
    };
    let bare = SubspaceTelemetry {
        subspace_id: "sub-2".into(),
        universe_time: None,
        rate: None,
        ahead_s: None,
        members: vec![],
        ours: false,
        member_drift: None,
        engagement_id: None,
    };
    let json = serde_json::to_string(&vec![row.clone(), bare.clone()]).unwrap();
    assert!(!json.contains("universe_time") || json.matches("universe_time").count() == 1);
    let back: Vec<SubspaceTelemetry> = serde_json::from_str(&json).unwrap();
    assert_eq!(back, vec![row, bare]);
    // A pre-1202 snapshot (no field) deserializes with None.
    let old: Telemetry = serde_json::from_str(
        r#"{"time":1.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#,
    )
    .unwrap();
    assert!(old.subspaces.is_none());
}

/// A unit-cell fragment + a body at `pos` with velocity `vel` (WI 671 debris telemetry test).
fn debris_fragment(pos: DVec3, vel: DVec3) -> Loose {
    use crate::active::ActiveBody;
    use crate::voxel::{Material, Voxel, VoxelCraft};
    use glam::IVec3;
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mp = c.mass_properties().expect("one voxel has mass");
    let body = ActiveBody::new(pos, vel, mp.mass, mp.inertia);
    Loose::new(c, body, 0.004)
}

#[test]
fn from_debris_reports_count_centroid_and_rest() {
    // Two equal-mass fragments: centroid is their midpoint; one moving ⇒ not at rest.
    let frags = vec![
        debris_fragment(DVec3::new(0.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 0.0)),
        debris_fragment(DVec3::new(4.0, 0.0, 0.0), DVec3::new(2.0, 0.0, 0.0)),
    ];
    let t = RoverTelemetry::from_debris(&frags);
    assert!(t.fractured);
    assert_eq!(t.fragment_count, 2);
    assert!(
        (t.position[0] - 2.0).abs() < 1e-9,
        "centroid x={}",
        t.position[0]
    );
    assert!(
        !t.debris_at_rest && !t.grounded,
        "a moving piece ⇒ not at rest"
    );
    assert!(t.wheels.is_empty());

    // Both slow ⇒ settled.
    let settled = vec![
        debris_fragment(DVec3::new(0.0, 0.0, 0.0), DVec3::ZERO),
        debris_fragment(DVec3::new(4.0, 0.0, 0.0), DVec3::new(0.01, 0.0, 0.0)),
    ];
    let t2 = RoverTelemetry::from_debris(&settled);
    assert!(t2.debris_at_rest && t2.grounded);
}

#[test]
fn from_debris_handles_no_fragments() {
    let t = RoverTelemetry::from_debris(&[]);
    assert!(t.fractured && t.fragment_count == 0 && t.debris_at_rest);
    assert_eq!(t.position, [0.0, 0.0, 0.0]);
}

/// A truck with parts off reports both; one built without vehicle parts says nothing of them (WI 3633).
#[test]
fn a_rover_with_parts_off_reports_the_pieces_too() {
    let whole = RoverTelemetry::from_rover(&test_rover());
    let json = serde_json::to_string(&whole).unwrap();
    assert!(!json.contains("vehicle_parts"), "{json}");

    let none = whole.clone().with_vehicle_parts(37, &[]);
    let told = |t: &RoverTelemetry| {
        (
            t.vehicle_parts,
            t.fragment_count,
            t.debris_at_rest,
            t.fractured,
        )
    };
    assert_eq!(told(&none), (Some(37), 0, false, false));
    let moving = debris_fragment(DVec3::X, DVec3::X * 0.2);
    let still = debris_fragment(DVec3::ZERO, DVec3::X * 0.05);
    let one = whole.clone().with_vehicle_parts(30, &[still]);
    assert_eq!(told(&one), (Some(30), 1, true, false));
    let still = debris_fragment(DVec3::ZERO, DVec3::X * 0.05);
    let two = whole.clone().with_vehicle_parts(29, &[still, moving]);
    assert_eq!(told(&two), (Some(29), 2, false, false));
    assert_eq!((two.position, &two.wheels), (whole.position, &whole.wheels));
    let json = serde_json::to_string(&two).unwrap();
    assert!(json.contains("\"vehicle_parts\":29"), "{json}");
    assert_eq!(serde_json::from_str::<RoverTelemetry>(&json).unwrap(), two);
}

#[test]
fn from_rover_is_not_fractured() {
    let t = RoverTelemetry::from_rover(&test_rover());
    assert!(!t.fractured && t.fragment_count == 0);
}

#[test]
fn capture_reflects_state_and_serializes() {
    let clock = SimClock {
        time: 0.0,
        warp: 8.0,
        paused: true,
        ..Default::default()
    };
    let orbit = Orbit::from_state(1.0, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.0), 0.0).unwrap();

    let snap = Telemetry::capture(&clock, Some(&orbit), 1.0, Some(1e-12));
    assert_eq!(snap.warp, 8.0);
    assert!(snap.paused);
    let craft = snap.craft.as_ref().unwrap();
    assert!((craft.semi_major_axis - 1.0).abs() < 1e-9);
    // At t=0 the craft is at (1, 0).
    assert!((craft.position[0] - 1.0).abs() < 1e-9 && craft.position[1].abs() < 1e-9);

    let json = serde_json::to_value(&snap).unwrap();
    assert_eq!(json["warp"], 8.0);
    assert_eq!(json["craft"]["eccentricity"], 0.0);
    assert!(json["craft"]["position"].is_array());
}

#[test]
fn capture_without_craft_is_none() {
    let clock = SimClock::default();
    let snap = Telemetry::capture(&clock, None, 1.0, None);
    assert!(snap.craft.is_none());
    assert!(snap.energy_drift.is_none());
    assert!(snap.active.is_none(), "no active block by default (WI 569)");
}

// --- WI 569: flight-aware active block ---

#[test]
fn active_block_derives_from_flight_and_attaches() {
    use crate::control::{assemble_control, BatterySpec, ControlComputer};
    use crate::voxel::{Device, VoxelCraft};
    use glam::IVec3;
    // A device-assembled craft: crewed point + Tier-2 computer + battery → Tunable.
    let mut voxels = VoxelCraft::new(1.0);
    voxels
        .devices
        .push(Device::control_point(IVec3::ZERO, 50.0, true));
    voxels.devices.push(Device::computer(
        IVec3::new(0, 1, 0),
        10.0,
        ControlComputer::tuning_computer(0.5),
    ));
    voxels.devices.push(Device::battery(
        IVec3::new(0, 2, 0),
        20.0,
        BatterySpec::full(100.0),
    ));
    let mut craft = FlightCraft {
        voxels: voxels.clone(),
        dry_mass: 1.0,
        dry_com: glam::DVec3::ZERO,
        propulsion: crate::propulsion::Propulsion {
            graph: crate::resource::ResourceGraph::default(),
            tank_mounts: vec![],
            engines: vec![],
            commands: vec![],
        },
        attitude: crate::attitude::AttitudePilot {
            sas: crate::attitude::Sas::default(),
            manual: glam::DVec3::ZERO,
            authority: 1.0,
            recapture_on_release: true,
            actuators: crate::attitude::AttitudeControl {
                wheels: None,
                rcs: None,
            },
        },
        control: crate::control::ControlSystem::default(),
        autopilot: None,
    };
    craft.control = assemble_control(&voxels, &mut craft.propulsion.graph);

    let active = ActiveFlightTelemetry::from_flight(&craft);
    assert_eq!(active.control_tier, ControlTier::Tunable);
    assert_eq!(active.available_tier, ControlTier::Tunable);
    assert!(!active.assist_offline);

    // Attaching to an orbit-bearing snapshot fills the top-level active block; the
    // orbit `craft` block is a distinct craft and carries no tier (WI 579).
    let clock = SimClock::default();
    let orbit = Orbit::from_state(1.0, DVec2::new(1.0, 0.0), DVec2::new(0.0, 1.0), 0.0).unwrap();
    let snap = Telemetry::capture(&clock, Some(&orbit), 1.0, None).with_active_flight(active);
    assert!(snap.craft.is_some());
    assert_eq!(snap.active.unwrap().control_tier, ControlTier::Tunable);
}

#[test]
fn active_block_attaches_without_an_orbit_craft() {
    // The orbit-less case (e.g. -- play): no `craft` block, but the active block is
    // still published at the top level so a client can read the tier.
    let clock = SimClock::default();
    let active = ActiveFlightTelemetry {
        control_tier: ControlTier::Direct,
        available_tier: ControlTier::Stabilized,
        assist_offline: true,
    };
    let snap = Telemetry::capture(&clock, None, 1.0, None).with_active_flight(active);
    assert!(snap.craft.is_none());
    assert_eq!(snap.active.unwrap().control_tier, ControlTier::Direct);
    assert!(snap.active.unwrap().assist_offline);
}

#[test]
fn active_block_is_backward_compatible_over_json() {
    // A legacy snapshot (no `active`) deserializes to None; a snapshot with it
    // round-trips and a client can read the tier.
    let legacy =
        r#"{"time":0.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#;
    let snap: Telemetry = serde_json::from_str(legacy).unwrap();
    assert!(snap.active.is_none());

    let active = ActiveFlightTelemetry {
        control_tier: ControlTier::Canned,
        available_tier: ControlTier::Canned,
        assist_offline: false,
    };
    let snap = Telemetry::capture(&SimClock::default(), None, 1.0, None).with_active_flight(active);
    let json = serde_json::to_string(&snap).unwrap();
    let back: Telemetry = serde_json::from_str(&json).unwrap();
    assert_eq!(back.active.unwrap().control_tier, ControlTier::Canned);
}

// --- WI 640: grounded/rover block ---

fn test_rover() -> crate::rover::Rover {
    use crate::active::ActiveBody;
    use crate::rover::{Rover, Wheel};
    use glam::{DMat3, DVec3};
    let body = ActiveBody::new(
        DVec3::new(1.0, 2.0, 3.0),
        DVec3::new(0.5, 0.0, -0.5),
        1000.0,
        DMat3::IDENTITY,
    )
    .with_angular_velocity(DVec3::new(0.0, 0.1, 0.0));
    let wheels = vec![
        Wheel::new(DVec3::new(1.0, 0.0, 1.0)),
        Wheel::new(DVec3::new(-1.0, 0.0, 1.0)),
    ];
    Rover::new(body, wheels, 9.81)
}

#[test]
fn rover_block_derives_from_rover_and_attaches() {
    let mut rover = test_rover();
    rover.hull_penetration = 0.04;
    rover.wheels[1].tire_blown = true;
    rover.wheels[1].inert = true;

    rover.wheels[0].tire_contact = true;
    let rt = RoverTelemetry::from_rover(&rover);
    assert_eq!(rt.position, [1.0, 2.0, 3.0]);
    assert_eq!(rt.velocity, [0.5, 0.0, -0.5]);
    assert!((rt.hull_penetration - 0.04).abs() < 1e-12);
    assert_eq!(rt.wheels.len(), 2);
    assert!(!rt.wheels[0].tire_blown);
    assert!(rt.wheels[1].tire_blown && rt.wheels[1].inert);
    // Contact flags (WI 642): wheel 0 carries load, wheel 1 doesn't; the rover is grounded
    // (a wheel in contact, and the hull penetrating).
    assert!(rt.wheels[0].tire_contact && !rt.wheels[1].tire_contact);
    assert!(rt.grounded);
    // The angular-velocity y-component reflects the imposed spin.
    assert!((rt.angular_velocity[1] - 0.1).abs() < 1e-9);

    // Attaches alongside the orbit-less case (a rover scene has no orbit `craft`).
    let snap = Telemetry::capture(&SimClock::default(), None, 1.0, None).with_rover(rt);
    assert!(snap.craft.is_none());
    assert!(snap.active.is_none());
    let attached = snap.rover.as_ref().unwrap();
    assert_eq!(attached.wheels.len(), 2);
}

#[test]
fn rover_block_is_backward_compatible_over_json() {
    // A legacy snapshot (no `rover`, no `active`) deserializes to None for both.
    let legacy =
        r#"{"time":0.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#;
    let snap: Telemetry = serde_json::from_str(legacy).unwrap();
    assert!(snap.rover.is_none());
    assert!(snap.active.is_none());
}

#[test]
fn rover_block_round_trips_over_json() {
    let rt = RoverTelemetry::from_rover(&test_rover());
    let snap = Telemetry::capture(&SimClock::default(), None, 1.0, None).with_rover(rt);
    let json = serde_json::to_string(&snap).unwrap();
    let back: Telemetry = serde_json::from_str(&json).unwrap();
    assert_eq!(back, snap);
}

// --- WI 691: thermal block ---

#[test]
fn thermal_block_attaches_and_round_trips() {
    let thermal = ThermalTelemetry {
        max_skin_temp: 1234.5,
        over_limit: true,
        ablator_remaining: Some(0.42),
    };
    let snap = Telemetry::capture(&SimClock::default(), None, 1.0, None).with_thermal(thermal);
    assert_eq!(snap.thermal.unwrap().max_skin_temp, 1234.5);
    assert!(snap.thermal.unwrap().over_limit);
    assert_eq!(snap.thermal.unwrap().ablator_remaining, Some(0.42));

    let json = serde_json::to_string(&snap).unwrap();
    let back: Telemetry = serde_json::from_str(&json).unwrap();
    assert_eq!(back, snap);
    let value = serde_json::to_value(&snap).unwrap();
    assert_eq!(value["thermal"]["max_skin_temp"], 1234.5);
}

#[test]
fn thermal_block_is_backward_compatible_over_json() {
    // A legacy snapshot (no `thermal`) deserializes to None.
    let legacy =
        r#"{"time":0.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#;
    let snap: Telemetry = serde_json::from_str(legacy).unwrap();
    assert!(snap.thermal.is_none());
}

#[test]
fn peers_block_is_additive_and_round_trips() {
    // WI 857: absent by default (single-player snapshots unchanged), and a
    // legacy snapshot without it deserializes to None.
    let clock = SimClock::default();
    let snap = Telemetry::capture(&clock, None, 1.0, None);
    assert!(snap.peers.is_none());
    // House convention for additive blocks: absent = JSON null on encode
    // (additivity is the *decode* discipline — see the sibling blocks).
    let value = serde_json::to_value(&snap).unwrap();
    assert!(value["peers"].is_null());
    let legacy =
        r#"{"time":0.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#;
    let back: Telemetry = serde_json::from_str(legacy).unwrap();
    assert!(back.peers.is_none());

    // Attached, the ghost rows round-trip exactly.
    let snap = snap.with_peers(vec![PeerTelemetry {
        vessel_id: "v-1".into(),
        name: "Ranger".into(),
        player: "alice".into(),
        live: true,
        stamp: 120.0,
        stale: 4.5,
        authority: Some("sess-1".into()),
    }]);
    let json = serde_json::to_string(&snap).unwrap();
    let back: Telemetry = serde_json::from_str(&json).unwrap();
    let peers = back.peers.expect("peers attached");
    assert_eq!(peers.len(), 1);
    assert_eq!(peers[0].vessel_id, "v-1");
    assert_eq!(peers[0].player, "alice");
    assert!(peers[0].live);
    assert_eq!(peers[0].stale, 4.5);
}

/// WI 1333: the membership-event log is additive — absent deserializes to
/// None, None is not serialized (goldens and old readers unchanged), and a
/// set log round-trips in order.
#[test]
fn engagement_events_are_additive_and_round_trip() {
    let bare = Telemetry::capture(&SimClock::default(), None, 1.0, None);
    let json = serde_json::to_string(&bare).unwrap();
    assert!(
        !json.contains("engagement_events"),
        "None is omitted: {json}"
    );
    let old: Telemetry = serde_json::from_str(
        r#"{"time":1.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#,
    )
    .unwrap();
    assert!(old.engagement_events.is_none());
    let lines = vec![
        "formed".to_string(),
        "demoted (+3.4s) — over the drift budget".to_string(),
    ];
    let set = bare.with_engagement_events(lines.clone());
    let back: Telemetry = serde_json::from_str(&serde_json::to_string(&set).unwrap()).unwrap();
    assert_eq!(back.engagement_events, Some(lines));
}

fn cockpit_fixture() -> CockpitTelemetry {
    CockpitTelemetry {
        position: [3.0, 10.0, -4.0],
        velocity: [0.5, -1.0, 0.0],
        orientation: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.01, 0.0, -0.02],
        throttle: 0.62,
        propellant_kg: 4400.0,
        sas: "hold".into(),
        view: "target".into(),
        targets: vec![CockpitTarget {
            vessel_id: "v-alpha".into(),
            player: "alpha".into(),
            position: [25.0, 30.0, 20.0],
            velocity: [0.0, 0.0, 0.0],
            range: 34.4,
            closing: 1.5,
            label: "34 m · closing 2 m/s".into(),
        }],
    }
}

/// WI 3326: the cockpit block's keys are the harness's contract, so a rename fails
/// here; it round-trips, and a snapshot without it carries no `cockpit` key.
#[test]
fn cockpit_block_keys_are_the_contract_and_round_trip() {
    let set =
        Telemetry::capture(&SimClock::default(), None, 1.0, None).with_cockpit(cockpit_fixture());
    let value = serde_json::to_value(&set).unwrap();
    let cockpit = value["cockpit"].as_object().expect("cockpit is an object");
    let mut keys: Vec<&str> = cockpit.keys().map(String::as_str).collect();
    keys.sort_unstable();
    assert_eq!(
        keys,
        [
            "angular_velocity",
            "orientation",
            "position",
            "propellant_kg",
            "sas",
            "targets",
            "throttle",
            "velocity",
            "view"
        ]
    );
    let row = cockpit["targets"][0].as_object().expect("a target row");
    let mut row_keys: Vec<&str> = row.keys().map(String::as_str).collect();
    row_keys.sort_unstable();
    assert_eq!(
        row_keys,
        [
            "closing",
            "label",
            "player",
            "position",
            "range",
            "velocity",
            "vessel_id"
        ]
    );
    let back: Telemetry = serde_json::from_value(value).unwrap();
    assert_eq!(back.cockpit, Some(cockpit_fixture()));

    let bare = Telemetry::capture(&SimClock::default(), None, 1.0, None);
    let json = serde_json::to_value(&bare).unwrap();
    assert!(
        json.as_object().unwrap().get("cockpit").is_none(),
        "no cockpit key at all, not null: {json}"
    );
    let old: Telemetry = serde_json::from_str(
        r#"{"time":1.0,"warp":1.0,"paused":false,"mu":1.0,"craft":null,"energy_drift":null}"#,
    )
    .unwrap();
    assert!(old.cockpit.is_none());
}
