use super::*;
use crate::resource::Reservoir;

fn graph_with_battery(amount: f64) -> (ResourceGraph, ReservoirId) {
    let g = ResourceGraph {
        reservoirs: vec![Reservoir::massless(ELECTRICITY, amount, 100.0)],
        ..Default::default()
    };
    (g, ReservoirId(0))
}

#[test]
fn no_control_point_is_uncontrolled() {
    let sys = ControlSystem::default();
    let g = ResourceGraph::default();
    assert_eq!(sys.resolve(&g), ControlTier::Uncontrolled);
}

#[test]
fn crewed_point_resolves_direct_without_power() {
    let sys = ControlSystem::crewed_manual();
    let g = ResourceGraph::default();
    assert_eq!(sys.resolve(&g), ControlTier::Direct);
    assert!(ControlTier::Direct.allows_manual());
    assert!(!ControlTier::Direct.allows_stabilization());
}

#[test]
fn uncrewed_point_needs_power() {
    let (g_full, bat) = graph_with_battery(50.0);
    let sys = ControlSystem {
        points: vec![ControlPoint::uncrewed()],
        battery: Some(bat),
        ..Default::default()
    };
    assert_eq!(sys.resolve(&g_full), ControlTier::Direct);

    let (g_empty, _) = graph_with_battery(0.0);
    assert_eq!(sys.resolve(&g_empty), ControlTier::Uncontrolled);
}

#[test]
fn self_powered_computer_needs_no_battery() {
    // A crewed craft with a self-powered (zero-draw) core resolves Stabilized
    // without any battery — the convenient default for unmodelled power.
    let sys = ControlSystem::crewed_stabilized();
    let g = ResourceGraph::default();
    assert_eq!(sys.resolve(&g), ControlTier::Stabilized);
    assert!(
        sys.power_consumer().is_none(),
        "zero-draw core adds no consumer"
    );
}

#[test]
fn powered_computer_grants_stabilized() {
    let (g_full, bat) = graph_with_battery(50.0);
    let sys = ControlSystem {
        points: vec![ControlPoint::uncrewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        ..Default::default()
    };
    assert_eq!(sys.resolve(&g_full), ControlTier::Stabilized);
}

#[test]
fn autopilot_computer_grants_canned_tier() {
    let sys = ControlSystem::crewed_canned();
    let g = ResourceGraph::default();
    let tier = sys.resolve(&g);
    assert_eq!(tier, ControlTier::Canned);
    assert!(tier.allows_canned() && tier.allows_stabilization() && tier.allows_manual());
    // A Tier-0 command core does not grant canned autopilots.
    assert!(!ControlSystem::crewed_stabilized()
        .resolve(&g)
        .allows_canned());
}

#[test]
fn tuning_computer_grants_tunable_tier() {
    let g = ResourceGraph::default();
    let tier = ControlSystem::crewed_tunable().resolve(&g);
    assert_eq!(tier, ControlTier::Tunable);
    assert!(tier.allows_tuning() && tier.allows_canned() && tier.allows_stabilization());
    // A Tier-1 autopilot computer does not grant tuning.
    assert!(!ControlSystem::crewed_canned().resolve(&g).allows_tuning());
}

#[test]
fn power_loss_degrades_down_the_ladder() {
    // Crewed craft with a computer: powered → Stabilized; unpowered → Direct
    // (crew still flies). Never rises with loss (monotonic).
    let (g_full, bat) = graph_with_battery(50.0);
    let sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        ..Default::default()
    };
    let powered = sys.resolve(&g_full);
    let (g_empty, _) = graph_with_battery(0.0);
    let unpowered = sys.resolve(&g_empty);
    assert_eq!(powered, ControlTier::Stabilized);
    assert_eq!(unpowered, ControlTier::Direct);
    assert!(unpowered <= powered, "loss must not raise the tier");
}

#[test]
fn uncrewed_computer_craft_goes_uncontrolled_on_power_loss() {
    let sys = ControlSystem {
        points: vec![ControlPoint::uncrewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(ReservoirId(0)),
        ..Default::default()
    };
    let (g_empty, _) = graph_with_battery(0.0);
    assert_eq!(sys.resolve(&g_empty), ControlTier::Uncontrolled);
}

#[test]
fn battery_drains_analytically_then_tier_drops() {
    // An uncrewed computer craft: integrate the graph to drain the battery via
    // the standing consumer; once empty the tier drops to Uncontrolled.
    let (mut g, bat) = graph_with_battery(10.0);
    let sys = ControlSystem {
        points: vec![ControlPoint::uncrewed()],
        computers: vec![ControlComputer::command_core(2.0)],
        battery: Some(bat),
        ..Default::default()
    };
    g.consumers.push(sys.power_consumer().expect("consumer"));
    assert_eq!(sys.resolve(&g), ControlTier::Stabilized);
    // 10 units at 2/s drains in 5 s; integrate past that.
    g.integrate(10.0);
    assert!(
        g.reservoirs[0].amount <= EPS_POWER,
        "battery should be empty"
    );
    assert_eq!(sys.resolve(&g), ControlTier::Uncontrolled);
}

// --- WI 570: assembly + available-vs-effective power model ---

#[test]
fn assemble_builds_control_system_from_placed_devices() {
    use crate::voxel::{Device, VoxelCraft};
    use glam::IVec3;
    let mut craft = VoxelCraft::new(1.0);
    craft
        .devices
        .push(Device::control_point(IVec3::ZERO, 80.0, true));
    craft.devices.push(Device::computer(
        IVec3::new(0, 1, 0),
        20.0,
        ControlComputer::command_core(0.5),
    ));
    craft.devices.push(Device::battery(
        IVec3::new(0, 2, 0),
        40.0,
        BatterySpec::full(100.0),
    ));
    // A structural-only device is ignored by assembly (mass only).
    craft.devices.push(Device::structural(
        IVec3::new(0, 3, 0),
        5.0,
        crate::voxel::DeviceKind::Engine,
    ));

    let mut graph = ResourceGraph::default();
    let sys = assemble_control(&craft, &mut graph);

    assert_eq!(sys.points.len(), 1);
    assert_eq!(sys.computers.len(), 1);
    assert!(sys.battery.is_some(), "battery wired");
    assert_eq!(
        graph.reservoirs.len(),
        1,
        "battery injected as an electricity reservoir"
    );
    assert_eq!(graph.reservoirs[0].resource, ELECTRICITY);
    assert_eq!(graph.consumers.len(), 1, "standing power consumer added");
    assert_eq!(sys.available_tier(), ControlTier::Stabilized);
    assert_eq!(sys.effective_tier(&graph), ControlTier::Stabilized);
    assert!(!sys.assist_offline(&graph));
}

#[test]
fn assemble_with_no_functional_devices_is_uncontrolled() {
    use crate::voxel::{Device, DeviceKind, VoxelCraft};
    use glam::IVec3;
    let mut craft = VoxelCraft::new(1.0);
    craft
        .devices
        .push(Device::structural(IVec3::ZERO, 10.0, DeviceKind::Tank));
    let mut graph = ResourceGraph::default();
    let sys = assemble_control(&craft, &mut graph);
    assert!(sys.points.is_empty() && sys.computers.is_empty());
    assert!(sys.battery.is_none());
    assert!(graph.reservoirs.is_empty() && graph.consumers.is_empty());
    assert_eq!(sys.available_tier(), ControlTier::Uncontrolled);
    assert_eq!(sys.effective_tier(&graph), ControlTier::Uncontrolled);
}

#[test]
fn available_tier_is_charge_independent_while_effective_drops() {
    // A crewed, stabilized craft on a battery: available stays Stabilized as the
    // battery drains; effective falls to Direct (crew still flies). Then recovers.
    let (mut g, bat) = graph_with_battery(50.0);
    let sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        ..Default::default()
    };
    assert_eq!(sys.available_tier(), ControlTier::Stabilized);
    assert_eq!(sys.effective_tier(&g), ControlTier::Stabilized);
    assert!(!sys.assist_offline(&g));

    // Drain below the cutoff: available unchanged, effective drops, assist offline.
    g.reservoirs[bat.0].amount = 0.0;
    assert_eq!(
        sys.available_tier(),
        ControlTier::Stabilized,
        "installed capability is charge-independent"
    );
    assert_eq!(sys.effective_tier(&g), ControlTier::Direct);
    assert!(sys.assist_offline(&g), "assist offline due to low power");

    // Recharge: effective recovers to available.
    g.reservoirs[bat.0].amount = 50.0;
    assert_eq!(sys.effective_tier(&g), ControlTier::Stabilized);
    assert!(!sys.assist_offline(&g));
}

#[test]
fn low_power_reserve_cuts_assist_before_zero() {
    // A configured reserve makes assist fail at a small reserve, not only at zero.
    let (mut g, bat) = graph_with_battery(100.0);
    let reserve = 5.0;
    let sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        low_power_reserve: reserve,
        ..Default::default()
    };
    // Just above the reserve → powered.
    g.reservoirs[bat.0].amount = reserve + 0.5;
    assert_eq!(sys.effective_tier(&g), ControlTier::Stabilized);
    // At the reserve → not powered (strict cutoff), assist offline, but charge > 0.
    g.reservoirs[bat.0].amount = reserve;
    assert_eq!(sys.effective_tier(&g), ControlTier::Direct);
    assert!(g.reservoirs[bat.0].amount > 0.0, "fails before empty");
    assert!(sys.assist_offline(&g));
}

// --- WI 571: player-selectable tier (downshift cap) ---

#[test]
fn selected_tier_caps_the_operating_tier() {
    // A powered, crewed Stabilized craft. Selecting Direct caps the operating tier;
    // selecting above capability is a no-op; clearing restores full available.
    let (g, bat) = graph_with_battery(50.0);
    let mut sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        ..Default::default()
    };
    assert_eq!(sys.available_tier(), ControlTier::Stabilized);
    assert_eq!(
        sys.resolve(&g),
        ControlTier::Stabilized,
        "no selection ⇒ full"
    );

    sys.selected = Some(ControlTier::Direct);
    assert_eq!(
        sys.resolve(&g),
        ControlTier::Direct,
        "downshift caps to Direct"
    );
    assert_eq!(
        sys.available_tier(),
        ControlTier::Stabilized,
        "available unchanged by selection"
    );
    assert!(
        !sys.assist_offline(&g),
        "a deliberate downshift is not low-power assist-offline"
    );

    sys.selected = Some(ControlTier::Tunable);
    assert_eq!(
        sys.resolve(&g),
        ControlTier::Stabilized,
        "selection cannot exceed capability"
    );

    sys.selected = None;
    assert_eq!(
        sys.resolve(&g),
        ControlTier::Stabilized,
        "cleared ⇒ full again"
    );
}

#[test]
fn selection_composes_with_low_power_floor() {
    // Both caps apply: when power has already floored the tier, a higher selection
    // cannot lift it; a lower selection still caps further.
    let (mut g, bat) = graph_with_battery(50.0);
    let mut sys = ControlSystem {
        points: vec![ControlPoint::crewed()],
        computers: vec![ControlComputer::command_core(1.0)],
        battery: Some(bat),
        ..Default::default()
    };
    g.reservoirs[bat.0].amount = 0.0; // unpowered → effective floor Direct (crewed)
    sys.selected = Some(ControlTier::Tunable);
    assert_eq!(
        sys.resolve(&g),
        ControlTier::Direct,
        "selecting high cannot lift the power floor"
    );
}
