use super::*;

const PLANET: FrameId = FrameId(0);
const MOON: FrameId = FrameId(1);

// A planet (root) with a moon on a circular orbit. Normalised-ish units (the
// machinery is unit-agnostic): planet μ = 1, moon orbit radius 10, moon μ = 0.01.
fn planet_moon() -> Universe {
    let moon_orbit = Orbit::from_state(
        1.0,
        DVec2::new(10.0, 0.0),
        DVec2::new(0.0, 0.316_227_766),
        0.0,
    )
    .unwrap(); // ~circular: v = sqrt(mu/r) = sqrt(0.1)
    Universe::new()
        .with_body(Body::root(PLANET, 1.0, 1.0))
        .with_body(Body::child(MOON, 0.01, 0.2, PLANET, 1.0, moon_orbit))
}

#[test]
fn moon_soi_radius_matches_patched_conic_formula() {
    let u = planet_moon();
    // a·(μ_m/μ_p)^0.4 = 10·(0.01)^0.4 ≈ 1.585.
    let soi = u.soi_radius(MOON).unwrap();
    assert!((soi - 10.0 * 0.01_f64.powf(0.4)).abs() < 1e-9);
    assert!((soi - 1.585).abs() < 0.01, "soi = {soi}");
    assert_eq!(u.soi_radius(PLANET), Some(f64::INFINITY));
}

#[test]
fn body_state_walks_the_tree() {
    let u = planet_moon();
    // Planet (root) origin is always the world origin.
    assert_eq!(u.body_state(PLANET, 0.0), Some((DVec3::ZERO, DVec3::ZERO)));
    // Moon starts at (10, 0) and moves; magnitude stays ~10 (circular).
    let (p0, _) = u.body_state(MOON, 0.0).unwrap();
    assert!((p0 - DVec3::new(10.0, 0.0, 0.0)).length() < 1e-6);
    let (pt, _) = u.body_state(MOON, 5.0).unwrap();
    assert!(
        (pt.length() - 10.0).abs() < 1e-6,
        "moon stays on its circle"
    );
}

#[test]
fn transform_between_frames_via_universe() {
    let u = planet_moon();
    // A point at the moon's centre: ZERO in the moon frame, the moon's position
    // in the planet frame.
    let at_moon = WorldPos::new(MOON, DVec3::ZERO);
    let (moon_pos, _) = u.body_state(MOON, 3.0).unwrap();
    assert!((at_moon.transform_to(PLANET, &u, 3.0).unwrap() - moon_pos).length() < 1e-9);
}

// --- SOI transitions (the headline) ---

#[test]
fn craft_exits_moon_soi_into_a_bound_planet_orbit_continuously() {
    let u = planet_moon();
    // A craft in the moon's frame beyond the moon's SOI (dist 2.0 > ~1.585) and
    // slow relative to the moon → its planet-frame orbit is bound.
    let craft = Orbit::from_state(0.01, DVec2::new(2.0, 0.0), DVec2::new(0.0, 0.05), 0.0).unwrap();
    let trans = u
        .soi_transition(MOON, &craft, 0.0)
        .expect("craft should exit the moon SOI");
    assert_eq!(trans.new_frame, PLANET, "re-based into the parent frame");
    assert!(trans.new_orbit.is_bound(), "planet-frame orbit is bound");
    assert!(
        trans.discontinuity < 1e-9,
        "re-base continuous in the root frame: {}",
        trans.discontinuity
    );
}

#[test]
fn craft_enters_moon_soi_on_a_hyperbolic_flyby_continuously() {
    let u = planet_moon();
    // A craft on a bound planet orbit that passes through the moon's SOI fast
    // relative to the moon → hyperbolic about the moon (a flyby / gravity assist).
    let craft = Orbit::from_state(1.0, DVec2::new(11.0, 0.0), DVec2::new(0.0, -0.3), 0.0).unwrap();
    assert!(craft.is_bound(), "approach is a bound planet orbit");
    let trans = u
        .soi_transition(PLANET, &craft, 0.0)
        .expect("craft should enter the moon SOI");
    assert_eq!(trans.new_frame, MOON, "re-based into the moon's frame");
    assert!(
        !trans.new_orbit.is_bound() && trans.new_orbit.eccentricity > 1.0,
        "the flyby is hyperbolic about the moon (e = {})",
        trans.new_orbit.eccentricity
    );
    assert!(
        trans.discontinuity < 1e-9,
        "re-base continuous in the root frame: {}",
        trans.discontinuity
    );
}

#[test]
fn parabolic_degenerate_rebase_is_rejected() {
    let u = planet_moon();
    // Entering the moon SOI at exactly moon-escape speed (energy ≈ 0 about the
    // moon) → the re-based conic is parabolic-degenerate → no transition.
    // Derive the craft's planet-frame velocity from the moon's *actual* state so
    // the moon-relative velocity is exactly radial escape (energy ≈ 0).
    let (moon_p, moon_v) = u.body_state(MOON, 0.0).unwrap();
    let r = 1.0;
    let v_esc = (2.0_f64 * 0.01 / r).sqrt(); // escape speed at r about the moon
    let craft = Orbit::from_state(
        1.0,
        moon_p.truncate() + DVec2::new(r, 0.0),
        moon_v.truncate() + DVec2::new(v_esc, 0.0),
        0.0,
    )
    .unwrap();
    assert!(
        u.soi_transition(PLANET, &craft, 0.0).is_none(),
        "a parabolic-degenerate re-base must not transition"
    );
}

#[test]
fn no_transition_when_comfortably_within_the_primary() {
    let u = planet_moon();
    // A low planet orbit, far from the moon and well inside the (infinite)
    // planet SOI → no transition.
    let craft = Orbit::from_state(1.0, DVec2::new(2.0, 0.0), DVec2::new(0.0, 0.7), 0.0).unwrap();
    assert!(u.soi_transition(PLANET, &craft, 0.0).is_none());
}
