use super::*;

// Resource tags (content, not code).
const ORE: ResourceType = ResourceType(0);
const FUEL: ResourceType = ResourceType(1);
const O2: ResourceType = ResourceType(2);
const WATER: ResourceType = ResourceType(3);

/// A reservoir at a known amount with capacity.
fn res(r: ResourceType, amount: f64, cap: f64) -> Reservoir {
    Reservoir::new(r, amount, cap)
}

fn assert_bounds(g: &ResourceGraph) {
    for r in &g.reservoirs {
        assert!(
            r.amount >= -EPS_Q && r.amount <= r.capacity + EPS_Q,
            "reservoir out of bounds: {} not in [0, {}]",
            r.amount,
            r.capacity
        );
    }
    for n in &g.nodes {
        assert!(n.remaining >= -EPS_Q, "node went negative: {}", n.remaining);
    }
}

// --- Per-element isolation tests (the "test every DOF" discipline) ---

#[test]
fn miner_depletes_node_and_fills_reservoir() {
    // Node (100) --extractor (rate 2)--> ore reservoir (cap 1000).
    let mut g = ResourceGraph {
        reservoirs: vec![res(ORE, 0.0, 1000.0)],
        nodes: vec![ResourceNode::new(ORE, 100.0)],
        converters: vec![Converter {
            inputs: vec![Flow::new(Source::Node(NodeId(0)), 2.0)],
            outputs: vec![Flow::new(ReservoirId(0), 2.0)],
        }],
        ..Default::default()
    };
    // Past depletion time (100 / 2 = 50).
    g.integrate(80.0);
    assert!(g.nodes[0].is_depleted(), "node should be depleted");
    assert!(
        (g.reservoirs[0].amount - 100.0).abs() < 1e-6,
        "reservoir should hold exactly the node's yield"
    );
    assert_bounds(&g);
}

#[test]
fn converter_throttles_on_empty_input() {
    // Ore reservoir (10, draining), refinery ore->fuel at rate 5, no resupply.
    let mut g = ResourceGraph {
        reservoirs: vec![res(ORE, 10.0, 100.0), res(FUEL, 0.0, 100.0)],
        converters: vec![Converter {
            inputs: vec![Flow::new(Source::Reservoir(ReservoirId(0)), 5.0)],
            outputs: vec![Flow::new(ReservoirId(1), 5.0)],
        }],
        ..Default::default()
    };
    g.integrate(100.0);
    assert!(g.reservoirs[0].is_empty(), "input drains to empty");
    assert!(
        (g.reservoirs[1].amount - 10.0).abs() < 1e-6,
        "all input converted to output"
    );
    assert_bounds(&g);
}

#[test]
fn converter_throttles_on_full_output() {
    // Plenty of input, output reservoir small (cap 4) -> converter stalls at full.
    let mut g = ResourceGraph {
        reservoirs: vec![res(ORE, 1000.0, 1000.0), res(FUEL, 0.0, 4.0)],
        converters: vec![Converter {
            inputs: vec![Flow::new(Source::Reservoir(ReservoirId(0)), 5.0)],
            outputs: vec![Flow::new(ReservoirId(1), 5.0)],
        }],
        ..Default::default()
    };
    g.integrate(100.0);
    assert!(g.reservoirs[1].is_full(), "output fills to capacity");
    // Exactly 4 drawn from input (recipe-conservation), not 500.
    assert!(
        (g.reservoirs[0].amount - 996.0).abs() < 1e-6,
        "only what fit the output was drawn"
    );
    assert_bounds(&g);
}

#[test]
fn conduit_moves_between_reservoirs_conserving_total() {
    // A (100) --conduit rate 3--> B (cap 100), total conserved.
    let mut g = ResourceGraph {
        reservoirs: vec![res(WATER, 100.0, 100.0), res(WATER, 0.0, 100.0)],
        conduits: vec![Conduit {
            from: ReservoirId(0),
            to: ReservoirId(1),
            rate: 3.0,
        }],
        ..Default::default()
    };
    g.integrate(10.0);
    let total = g.reservoirs[0].amount + g.reservoirs[1].amount;
    assert!(
        (total - 100.0).abs() < 1e-9,
        "conduit conserves total: {total}"
    );
    assert!((g.reservoirs[1].amount - 30.0).abs() < 1e-6);
    // Past full transfer the destination cannot exceed capacity.
    g.integrate(1000.0);
    assert!((g.reservoirs[1].amount - 100.0).abs() < 1e-6);
    assert!(g.reservoirs[0].is_empty());
    assert_bounds(&g);
}

#[test]
fn consumer_drains_then_throttles() {
    // Oxygen reservoir (20), crew consumer rate 1, no resupply.
    let mut g = ResourceGraph {
        reservoirs: vec![res(O2, 20.0, 100.0)],
        consumers: vec![Consumer {
            from: ReservoirId(0),
            rate: 1.0,
        }],
        ..Default::default()
    };
    g.integrate(15.0);
    assert!((g.reservoirs[0].amount - 5.0).abs() < 1e-6);
    g.integrate(100.0);
    assert!(g.reservoirs[0].is_empty(), "drains to empty, no negative");
    assert_bounds(&g);
}

#[test]
fn life_support_is_content_on_the_same_system() {
    // O2 + Water consumers plus a recycler converting water->O2: no bespoke
    // life-support code, just graph content. Recycler keeps O2 from emptying
    // as fast as raw consumption would.
    let mut g = ResourceGraph {
        reservoirs: vec![res(O2, 50.0, 100.0), res(WATER, 50.0, 100.0)],
        converters: vec![Converter {
            inputs: vec![Flow::new(Source::Reservoir(ReservoirId(1)), 0.5)],
            outputs: vec![Flow::new(ReservoirId(0), 0.5)],
        }],
        consumers: vec![
            Consumer {
                from: ReservoirId(0),
                rate: 1.0,
            },
            Consumer {
                from: ReservoirId(1),
                rate: 0.2,
            },
        ],
        ..Default::default()
    };
    g.integrate(40.0);
    assert_bounds(&g);
    // Nothing exploded; O2 declined (net consumption) but recycler slowed it.
    assert!(g.reservoirs[0].amount < 50.0 && g.reservoirs[0].amount > 0.0);
}

// --- The defining tests: analytic catch-up ---

/// Build the canonical mining→refining chain used by the catch-up tests.
fn mining_chain() -> ResourceGraph {
    // Node(500) -extractor r2-> ore(cap 100) -refinery r3-> fuel(cap 200)
    ResourceGraph {
        reservoirs: vec![res(ORE, 0.0, 100.0), res(FUEL, 0.0, 200.0)],
        nodes: vec![ResourceNode::new(ORE, 500.0)],
        converters: vec![
            Converter {
                inputs: vec![Flow::new(Source::Node(NodeId(0)), 2.0)],
                outputs: vec![Flow::new(ReservoirId(0), 2.0)],
            },
            Converter {
                inputs: vec![Flow::new(Source::Reservoir(ReservoirId(0)), 3.0)],
                outputs: vec![Flow::new(ReservoirId(1), 3.0)],
            },
        ],
        ..Default::default()
    }
}

#[test]
fn catch_up_equals_tick_by_tick() {
    // One analytic jump must match many small fixed ticks (acceptance #2).
    let target = 300.0;
    let mut analytic = mining_chain();
    analytic.integrate(target);

    let mut reference = mining_chain();
    reference.integrate_fixed(target, 0.01);

    for (a, r) in analytic.reservoirs.iter().zip(&reference.reservoirs) {
        assert!(
            (a.amount - r.amount).abs() < 1e-2,
            "reservoir mismatch: analytic {} vs tick {}",
            a.amount,
            r.amount
        );
    }
    for (a, r) in analytic.nodes.iter().zip(&reference.nodes) {
        assert!((a.remaining - r.remaining).abs() < 1e-2);
    }
    assert_bounds(&analytic);
}

#[test]
fn catch_up_cost_is_event_bounded_not_interval_bounded() {
    // The warp-filter property: a huge interval with no new saturation costs
    // the same as a small one. The step count is bounded by graph events,
    // independent of the interval / warp factor.
    let mut short = mining_chain();
    let short_steps = short.integrate(50.0);

    let mut long = mining_chain();
    let long_steps = long.integrate(1_000_000.0);

    let bound = 4 * (long.reservoirs.len() + long.nodes.len()) + 16;
    assert!(
        long_steps <= bound,
        "event count {long_steps} exceeded bound {bound}"
    );
    // A million-second catch-up is not meaningfully costlier than a short one.
    assert!(
        long_steps <= short_steps + 4,
        "long {long_steps} vs short {short_steps}"
    );
}

#[test]
fn empty_graph_and_no_saturation_take_one_step() {
    // No elements: a single trivial step, regardless of interval.
    let mut g = ResourceGraph::default();
    assert_eq!(g.integrate(1e9), 1);
    assert_eq!(g.time, 1e9);

    // A reservoir nowhere near a boundary with a slow conduit: still O(1).
    let mut g2 = ResourceGraph {
        reservoirs: vec![res(WATER, 50.0, 1e12), res(WATER, 50.0, 1e12)],
        conduits: vec![Conduit {
            from: ReservoirId(0),
            to: ReservoirId(1),
            rate: 1e-6,
        }],
        ..Default::default()
    };
    let steps = g2.integrate(1000.0);
    assert!(steps <= 2, "no saturation should be ~1 step, got {steps}");
    assert_bounds(&g2);
}

// --- Edge cases ---

#[test]
fn integrate_is_noop_when_target_in_past() {
    let mut g = mining_chain();
    g.time = 100.0;
    let steps = g.integrate(50.0);
    assert_eq!(steps, 0);
    assert_eq!(g.time, 100.0);
    assert_eq!(g.reservoirs[0].amount, 0.0);
}

#[test]
fn contention_two_consumers_on_one_empty_reservoir_stays_bounded() {
    // Two consumers draining one small reservoir faster than refill; the
    // rationing keeps it non-negative and bounded (no equivalence claim here,
    // contention is supported-not-required).
    let mut g = ResourceGraph {
        reservoirs: vec![res(WATER, 5.0, 100.0)],
        conduits: vec![],
        consumers: vec![
            Consumer {
                from: ReservoirId(0),
                rate: 3.0,
            },
            Consumer {
                from: ReservoirId(0),
                rate: 4.0,
            },
        ],
        ..Default::default()
    };
    g.integrate(100.0);
    assert!(g.reservoirs[0].is_empty());
    assert_bounds(&g);
}

#[test]
fn degenerate_zero_rate_and_zero_capacity_are_inert() {
    let mut g = ResourceGraph {
        reservoirs: vec![res(ORE, 0.0, 0.0), res(FUEL, 5.0, 10.0)],
        converters: vec![Converter {
            inputs: vec![Flow::new(Source::Reservoir(ReservoirId(1)), 0.0)],
            outputs: vec![Flow::new(ReservoirId(0), 0.0)],
        }],
        ..Default::default()
    };
    let steps = g.integrate(1000.0);
    assert!(steps >= 1);
    assert_eq!(g.reservoirs[1].amount, 5.0);
    assert_bounds(&g);
}

#[test]
fn graph_round_trips_through_serde() {
    let g = mining_chain();
    let json = serde_json::to_string(&g).expect("serialize");
    let back: ResourceGraph = serde_json::from_str(&json).expect("deserialize");
    assert_eq!(g, back);
}
