use super::*;
use glam::DVec2;

const SUN: FrameId = FrameId(0);
const PLANET: FrameId = FrameId(1);
const MOON: FrameId = FrameId(2);

fn asset(id: &str, mu: f64, radius: f64) -> BodyAsset {
    let mut a = BodyAsset::earthlike();
    a.id = id.to_string();
    a.name = id.to_string();
    a.mu = mu;
    a.radius = radius;
    a
}

fn planet_orbit() -> Orbit {
    // Planet about the sun: circular-ish, r = 100, v = sqrt(mu_sun/r).
    Orbit::from_state(
        1000.0,
        DVec2::new(100.0, 0.0),
        DVec2::new(0.0, 3.162_277_66),
        0.0,
    )
    .unwrap()
}
fn moon_orbit() -> Orbit {
    // Moon about the planet: r = 10, v = sqrt(mu_planet/r).
    Orbit::from_state(
        1.0,
        DVec2::new(10.0, 0.0),
        DVec2::new(0.0, 0.316_227_766),
        0.0,
    )
    .unwrap()
}

fn sun_planet_moon_assets() -> Vec<BodyAsset> {
    vec![
        asset("sun", 1000.0, 50.0),
        asset("planet", 1.0, 5.0),
        asset("moon", 0.01, 1.0),
    ]
}

fn sun_planet_moon_system() -> System {
    System {
        id: "sol".to_string(),
        name: "Toy System".to_string(),
        bodies: vec![
            SystemBody {
                frame: SUN,
                asset_id: "sun".to_string(),
                placement: Placement::Root,
            },
            SystemBody {
                frame: PLANET,
                asset_id: "planet".to_string(),
                placement: Placement::Orbiting {
                    parent: SUN,
                    orbit: planet_orbit(),
                },
            },
            SystemBody {
                frame: MOON,
                asset_id: "moon".to_string(),
                placement: Placement::Orbiting {
                    parent: PLANET,
                    orbit: moon_orbit(),
                },
            },
        ],
        primary: None,
    }
}

/// The hand-built equivalent of `sun_planet_moon_system()`.
fn hand_built() -> Universe {
    Universe::new()
        .with_body(Body::root(SUN, 1000.0, 50.0))
        .with_body(Body::child(PLANET, 1.0, 5.0, SUN, 1000.0, planet_orbit()))
        .with_body(Body::child(MOON, 0.01, 1.0, PLANET, 1.0, moon_orbit()))
}

#[test]
fn compiles_to_the_hand_built_equivalent() {
    let u = sun_planet_moon_system()
        .compile(&sun_planet_moon_assets())
        .unwrap();
    let expect = hand_built();
    for frame in [SUN, PLANET, MOON] {
        let a = u.body(frame).unwrap();
        let b = expect.body(frame).unwrap();
        assert_eq!(a.frame, b.frame);
        assert_eq!(a.mu, b.mu);
        assert_eq!(a.radius, b.radius);
        assert_eq!(a.parent, b.parent);
        assert_eq!(a.orbit, b.orbit);
        // Same formula, same inputs → bit-identical (and INF for the root).
        assert_eq!(a.soi_radius, b.soi_radius);
        // Positions agree at a non-zero time (walks the tree the same way).
        let (pa, va) = u.body_state(frame, 3.0).unwrap();
        let (pb, vb) = expect.body_state(frame, 3.0).unwrap();
        assert!((pa - pb).length() < 1e-9 && (va - vb).length() < 1e-9);
    }
}

#[test]
fn single_body_system_compiles_to_one_root() {
    let sys = System::single_body("earth-only", "Earth Only", "earthlike");
    let u = sys.compile(&[BodyAsset::earthlike()]).unwrap();
    let root = u.body(FrameId::CENTRAL_BODY).unwrap();
    assert_eq!(root.parent, None);
    assert_eq!(root.soi_radius, f64::INFINITY);
    assert_eq!(root.mu, BodyAsset::earthlike().mu);
}

#[test]
fn unknown_asset_is_rejected() {
    let mut assets = sun_planet_moon_assets();
    assets.retain(|a| a.id != "moon"); // moon asset missing
    assert_eq!(
        sun_planet_moon_system().compile(&assets).unwrap_err(),
        CompileError::UnknownAsset("moon".to_string())
    );
}

#[test]
fn unknown_parent_is_rejected() {
    let mut sys = sun_planet_moon_system();
    // Point the moon at a non-existent parent frame.
    sys.bodies[2].placement = Placement::Orbiting {
        parent: FrameId(99),
        orbit: moon_orbit(),
    };
    assert_eq!(
        sys.compile(&sun_planet_moon_assets()).unwrap_err(),
        CompileError::UnknownParent(FrameId(99))
    );
}

#[test]
fn duplicate_frame_is_rejected() {
    let mut sys = sun_planet_moon_system();
    sys.bodies[2].frame = PLANET; // moon reuses the planet's frame
    assert_eq!(
        sys.compile(&sun_planet_moon_assets()).unwrap_err(),
        CompileError::DuplicateFrame(PLANET)
    );
}

#[test]
fn no_root_and_multiple_roots_are_rejected() {
    let mut none = sun_planet_moon_system();
    none.bodies[0].placement = Placement::Orbiting {
        parent: MOON,
        orbit: planet_orbit(),
    };
    assert_eq!(
        none.compile(&sun_planet_moon_assets()).unwrap_err(),
        CompileError::NoRoot
    );

    let mut many = sun_planet_moon_system();
    many.bodies[1].placement = Placement::Root;
    assert_eq!(
        many.compile(&sun_planet_moon_assets()).unwrap_err(),
        CompileError::MultipleRoots
    );
}

#[test]
fn parent_cycle_is_rejected_as_unreachable() {
    // Two non-root bodies pointing at each other, plus a real root, so the
    // root count is 1 but the cycle can't reach it.
    let sys = System {
        id: "cyc".to_string(),
        name: "Cycle".to_string(),
        bodies: vec![
            SystemBody {
                frame: SUN,
                asset_id: "sun".to_string(),
                placement: Placement::Root,
            },
            SystemBody {
                frame: PLANET,
                asset_id: "planet".to_string(),
                placement: Placement::Orbiting {
                    parent: MOON,
                    orbit: moon_orbit(),
                },
            },
            SystemBody {
                frame: MOON,
                asset_id: "moon".to_string(),
                placement: Placement::Orbiting {
                    parent: PLANET,
                    orbit: moon_orbit(),
                },
            },
        ],
        primary: None,
    };
    assert!(matches!(
        sys.compile(&sun_planet_moon_assets()),
        Err(CompileError::Unreachable(_))
    ));
}

/// §A (WI 944): a pre-944 document (no `primary` member) loads with the
/// primary absent, compiles exactly as today, and — because an absent
/// optional member serializes as *absent* — re-saves byte-identical.
#[test]
fn legacy_system_document_round_trips_byte_identical_with_primary_absent() {
    let sys = sun_planet_moon_system();
    let legacy_json = serde_json::to_string(&sys).unwrap();
    // The serialized form carries no `primary` key at all — this string
    // is byte-for-byte what a pre-944 build wrote (same declaration-order
    // fields, the new member skipped).
    assert!(
        !legacy_json.contains("primary"),
        "an absent primary must not be encoded"
    );
    let back: System = serde_json::from_str(&legacy_json).unwrap();
    assert_eq!(back.primary, None);
    // Compiles as today (same structure as the serde round-trip test).
    let a = back.compile(&sun_planet_moon_assets()).unwrap();
    let b = sys.compile(&sun_planet_moon_assets()).unwrap();
    for frame in [SUN, PLANET, MOON] {
        assert_eq!(a.body(frame).unwrap().parent, b.body(frame).unwrap().parent);
    }
    // Load → re-save is byte-identical (the Objective's persistence pin).
    assert_eq!(serde_json::to_string(&back).unwrap(), legacy_json);
}

/// §A (WI 944): a primary + companion survives the serde round trip
/// field-for-field (the companion is an entity: star ref + `Orbit`
/// elements — dormant data, consumed by nothing this slice).
#[test]
fn primary_and_companion_round_trip_field_for_field() {
    let mut sys = sun_planet_moon_system();
    sys.primary = Some(StellarPrimary {
        star: "sol".to_string(),
        companions: vec![StellarCompanion {
            star: "m_dwarf".to_string(),
            // Authored element literals (never `from_state` on any
            // persisted/digested path).
            orbit: Orbit {
                mu: 1000.0,
                semi_major_axis: 250.0,
                eccentricity: 0.125,
                arg_periapsis: 0.5,
                mean_anomaly_at_epoch: 1.0,
                epoch: 0.0,
                sense: 1.0,
            },
        }],
    });
    let json = serde_json::to_string(&sys).unwrap();
    let back: System = serde_json::from_str(&json).unwrap();
    let p = back.primary.as_ref().unwrap();
    let q = sys.primary.as_ref().unwrap();
    assert_eq!(p.star, q.star);
    assert_eq!(p.companions.len(), 1);
    let (co, cq) = (&p.companions[0], &q.companions[0]);
    assert_eq!(co.star, cq.star);
    // Float tolerance per the serde_json round-trip convention.
    for (a, b) in [
        (co.orbit.mu, cq.orbit.mu),
        (co.orbit.semi_major_axis, cq.orbit.semi_major_axis),
        (co.orbit.eccentricity, cq.orbit.eccentricity),
        (co.orbit.arg_periapsis, cq.orbit.arg_periapsis),
        (
            co.orbit.mean_anomaly_at_epoch,
            cq.orbit.mean_anomaly_at_epoch,
        ),
        (co.orbit.epoch, cq.orbit.epoch),
        (co.orbit.sense, cq.orbit.sense),
    ] {
        assert!((a - b).abs() <= 1e-12 * a.abs().max(1.0), "{a} !~ {b}");
    }
}

#[test]
fn system_serde_round_trips_within_tolerance() {
    let sys = sun_planet_moon_system();
    let json = serde_json::to_string(&sys).unwrap();
    let back: System = serde_json::from_str(&json).unwrap();
    assert_eq!(back.id, sys.id);
    assert_eq!(back.name, sys.name);
    assert_eq!(back.bodies.len(), sys.bodies.len());
    // Both compile to equivalent universes — the meaningful structural equality.
    let a = back.compile(&sun_planet_moon_assets()).unwrap();
    let b = sys.compile(&sun_planet_moon_assets()).unwrap();
    for frame in [SUN, PLANET, MOON] {
        let ba = a.body(frame).unwrap();
        let bb = b.body(frame).unwrap();
        assert_eq!(ba.parent, bb.parent);
        assert_eq!(ba.soi_radius, bb.soi_radius);
    }
}
