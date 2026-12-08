use super::*;

fn close(x: f64, y: f64, tol: f64) {
    assert!((x - y).abs() <= tol, "{x} !~ {y} (tol {tol})");
}

#[test]
fn fixed_inputs_retain_every_cascade_vocabulary_name() {
    // WI 948 weld (the WI 944 gap's guard): every fixed-mode vocabulary
    // name the cascade can read has a retained slot. The one exclusion is
    // `rotation_period` — a fixed independent the fixed arm consumes
    // directly into `Rotation`; the medium cascade never reads it.
    use crate::content::{BODY_DERIVATION_INPUTS, BODY_FIXED_DERIVED, BODY_FIXED_INDEPENDENTS};
    let inputs = FixedBodyInputs::default();
    for name in BODY_FIXED_INDEPENDENTS
        .iter()
        .chain(BODY_DERIVATION_INPUTS.iter())
        .chain(BODY_FIXED_DERIVED.iter())
    {
        if *name == "rotation_period" {
            continue;
        }
        assert!(
            inputs.by_name(name).is_some(),
            "vocabulary name `{name}` has no FixedBodyInputs slot"
        );
    }
    assert!(inputs.by_name("rotation_period").is_none());
    assert!(inputs.by_name("phantom").is_none());
}

#[test]
fn earth_isa_density_reproduces_the_canonical_value() {
    // The earthlike medium's 1.225 kg/m³ is real ISA: this relation at ISA
    // inputs must land on it (the one derived field that is exactly honest).
    close(
        atmosphere_surface_density(101_325.0, 0.028_964_4, 288.15),
        1.2250,
        1e-4,
    );
}

#[test]
fn earth_equilibrium_and_surface_temperatures_are_physical() {
    // S=1361 W/m², A=0.306 → T_eq ≈ 254 K; +34 K greenhouse ≈ 288 K.
    let t_eq = equilibrium_temperature(1361.0, 0.306);
    close(t_eq, 254.0, 1.5);
    close(surface_temperature(t_eq, 34.0), 288.0, 1.5);
}

#[test]
fn earth_scale_height_and_gravity_expose_the_legacy_incoherence() {
    // The derived values earthlike **now carries** (WI 887 removed its
    // gravity/scale-height pins): g = μ/R² ≈ 9.854 (the legacy authored
    // value was 9.81) and H ≈ 8395 m at that g (legacy 8500; 8433 is what
    // the legacy 9.81 would have given). Kept as the record of the
    // deliberate one-time value change.
    let g = surface_gravity(3.986e14, 6.36e6);
    close(g, 9.854, 2e-3);
    close(scale_height(288.15, 0.028_964_4, g), 8395.0, 15.0);
    close(scale_height(288.15, 0.028_964_4, 9.81), 8433.0, 15.0);
}

#[test]
fn gate_ocean_boil_branch_zeroes_the_trio() {
    // At/above the boil bound: no liquid, regardless of pressure (WI 944).
    assert_eq!(
        gate_ocean(373.0, 101_325.0, 1025.0, 101_325.0, 0.5),
        (0.0, 0.0, 0.0),
        "exactly at the bound is boiled (at/above semantics)"
    );
    assert_eq!(
        gate_ocean(450.0, 101_325.0, 1025.0, 101_325.0, 0.5),
        (0.0, 0.0, 0.0)
    );
    // Just below the bound (and above freeze, with air): passes through.
    assert_eq!(
        gate_ocean(372.9, 101_325.0, 1025.0, 101_325.0, 0.5),
        (1025.0, 101_325.0, 0.5)
    );
    // Absent ocean stays absent — the gate only ever *removes* liquid.
    assert_eq!(gate_ocean(450.0, 101_325.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    // The pre-existing branches are unchanged: frozen and airless.
    assert_eq!(
        gate_ocean(254.0, 101_325.0, 1025.0, 101_325.0, 0.0),
        (0.0, 0.0, 0.0)
    );
    assert_eq!(gate_ocean(300.0, 0.0, 1025.0, 0.0, 0.0), (0.0, 0.0, 0.0));
}

#[test]
fn fourth_root_matches_powf_to_ulp_scale_but_is_sqrt_based() {
    // sqrt(sqrt(x)) is the deterministic spelling; sanity that it agrees
    // with the mathematical fourth root on a known case.
    let t = equilibrium_temperature(1361.0, 0.0);
    close(t, (1361.0f64 / (4.0 * STEFAN_BOLTZMANN)).powf(0.25), 1e-9);
}
