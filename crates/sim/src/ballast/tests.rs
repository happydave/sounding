use super::*;

const WATER_RHO: f64 = 1025.0;

fn one_tank(capacity: f64, mount: DVec3) -> Ballast {
    Ballast {
        tanks: vec![BallastTank {
            capacity,
            mount,
            fill: 0.0,
            fill_rate: 1.0,
            blow_rate: 1.0,
        }],
        command: BallastCommand::Hold,
        dry_mass: 1_000.0,
    }
}

#[test]
fn fill_blow_hold_are_rate_limited_and_clamped() {
    let mut b = one_tank(2.0, DVec3::ZERO); // 2 m³, 1 m³/s each way
    b.command = BallastCommand::Fill;
    b.step(1.0);
    assert!((b.tanks[0].fill - 1.0).abs() < 1e-9, "filled 1 m³ in 1 s");
    b.step(10.0);
    assert!((b.tanks[0].fill - 2.0).abs() < 1e-9, "clamped at capacity");
    // Hold freezes it.
    b.command = BallastCommand::Hold;
    b.step(5.0);
    assert!((b.tanks[0].fill - 2.0).abs() < 1e-9);
    // Blow empties it, clamped at 0.
    b.command = BallastCommand::Blow;
    b.step(1.0);
    assert!((b.tanks[0].fill - 1.0).abs() < 1e-9);
    b.step(10.0);
    assert!(b.tanks[0].fill.abs() < 1e-9, "clamped at empty");
}

#[test]
fn wet_mass_adds_water_and_shifts_com_toward_the_tank() {
    let mut b = one_tank(3.0, DVec3::new(0.0, -1.5, 0.0)); // tank low in the hull
                                                           // Empty: wet mass == dry, CoM unchanged.
    let dry = b.wet_mass(DVec3::ZERO, WATER_RHO);
    assert!((dry.mass - 1_000.0).abs() < 1e-9);
    assert_eq!(dry.ballast_mass, 0.0);
    assert_eq!(dry.center_of_mass, DVec3::ZERO);
    // Fill it: mass rises by capacity·ρ, CoM sinks toward the tank.
    b.command = BallastCommand::Fill;
    b.step(10.0);
    let wet = b.wet_mass(DVec3::ZERO, WATER_RHO);
    assert!((wet.ballast_mass - 3.0 * WATER_RHO).abs() < 1e-6);
    assert!((wet.mass - (1_000.0 + 3.0 * WATER_RHO)).abs() < 1e-6);
    assert!(
        wet.center_of_mass.y < 0.0,
        "CoM shifted toward the low tank"
    );
}

/// Invariant 2/4: ballast water mass folds **additively** through the same shape as
/// floodwater — no interaction term. (Composition with flooding is then free: both
/// add point masses into the body mass.)
#[test]
fn ballast_mass_is_additive_like_floodwater() {
    let mut b = one_tank(4.0, DVec3::new(0.0, -1.0, 0.0));
    b.command = BallastCommand::Fill;
    b.step(10.0); // full
    let wet = b.wet_mass(DVec3::ZERO, WATER_RHO);
    // The increment over dry is exactly the water mass — nothing else.
    assert!((wet.mass - b.dry_mass - b.water_mass(WATER_RHO)).abs() < 1e-9);
    // A hypothetical 5 m³ of floodwater would add 5·ρ on top, independently.
    let flood = 5.0 * WATER_RHO;
    let combined = wet.mass + flood;
    assert!((combined - (b.dry_mass + 4.0 * WATER_RHO + flood)).abs() < 1e-6);
}

#[test]
fn fill_fraction_tracks_the_tanks() {
    let mut b = one_tank(2.0, DVec3::ZERO);
    assert_eq!(b.fill_fraction(), 0.0);
    b.command = BallastCommand::Fill;
    b.step(1.0); // 1 of 2 m³
    assert!((b.fill_fraction() - 0.5).abs() < 1e-9);
    // No-capacity tank ⇒ inert, no panic.
    let inert = one_tank(0.0, DVec3::ZERO);
    assert_eq!(inert.fill_fraction(), 0.0);
}

#[test]
fn zero_water_density_admits_no_mass() {
    let mut b = one_tank(3.0, DVec3::ZERO);
    b.command = BallastCommand::Fill;
    b.step(10.0);
    // Above the surface / vacuum: no water to weigh.
    assert_eq!(b.water_mass(0.0), 0.0);
    assert!((b.wet_mass(DVec3::ZERO, 0.0).mass - b.dry_mass).abs() < 1e-9);
}

#[test]
fn ballast_round_trips_through_serde() {
    let mut b = one_tank(3.0, DVec3::new(0.1, -1.0, 0.2));
    b.command = BallastCommand::Fill;
    b.step(0.5);
    let json = serde_json::to_string(&b).unwrap();
    let back: Ballast = serde_json::from_str(&json).unwrap();
    assert_eq!(b, back);
}
