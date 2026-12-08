use super::*;
use crate::frame::FrameId;
use glam::DVec3;
use std::f64::consts::LN_2;

const TOL: f64 = 1e-9;

#[test]
fn vacuum_is_zero_everywhere() {
    for &h in &[-10_000.0, -1.0, 0.0, 1.0, 1.0e6] {
        let s = FluidMedium::VACUUM.sample_altitude(h);
        assert_eq!(s.density, 0.0);
        assert_eq!(s.pressure, 0.0);
        assert_eq!(s.medium, MediumKind::Vacuum);
    }
}

#[test]
fn atmosphere_surface_values_at_zero_altitude() {
    let s = FluidMedium::EARTHLIKE.sample_altitude(0.0);
    assert!((s.density - 1.225).abs() < TOL);
    assert!((s.pressure - 101_325.0).abs() < 1e-3);
    assert_eq!(s.medium, MediumKind::Atmosphere);
}

#[test]
fn atmosphere_halves_at_scale_height_times_ln2() {
    let m = FluidMedium::EARTHLIKE;
    let h = m.atmosphere_scale_height * LN_2;
    let s = m.sample_altitude(h);
    assert!((s.density - m.atmosphere_surface_density * 0.5).abs() < 1e-6);
}

#[test]
fn atmosphere_decreases_monotonically_and_approaches_zero() {
    let m = FluidMedium::EARTHLIKE;
    let mut prev = f64::INFINITY;
    for k in 0..50 {
        let s = m.sample_altitude(k as f64 * 2_000.0);
        assert!(
            s.density < prev,
            "density must strictly decrease with altitude"
        );
        prev = s.density;
    }
    // Far above the surface, density is essentially zero.
    assert!(m.sample_altitude(200_000.0).density < 1e-3);
}

#[test]
fn ocean_surface_density_and_rising_pressure() {
    let m = FluidMedium::EARTHLIKE;
    let surf = m.sample_altitude(-1e-9); // just below the surface
                                         // Just below the surface we are in the liquid.
    assert_eq!(surf.medium, MediumKind::Liquid);
    assert!((surf.density - 1_025.0).abs() < TOL);

    let deep = m.sample_altitude(-100.0); // 100 m depth
    assert_eq!(deep.medium, MediumKind::Liquid);
    // Pressure rises ~ ρ·g·d above the surface pressure — with the medium's
    // own g, which since WI 887 is the derived μ/R² (≈ 9.854), not 9.81.
    let expected = 101_325.0 + 1_025.0 * m.gravity * 100.0;
    assert!((deep.pressure - expected).abs() < 1e-3);
    assert!(deep.pressure > surf.pressure);
}

#[test]
fn ocean_density_non_decreasing_with_depth() {
    let m = FluidMedium::EARTHLIKE;
    let shallow = m.sample_altitude(-10.0);
    let deep = m.sample_altitude(-1_000.0);
    assert!(deep.density >= shallow.density);
}

#[test]
fn pressure_is_continuous_across_the_surface() {
    let m = FluidMedium::EARTHLIKE;
    let above = m.sample_altitude(1e-9);
    let below = m.sample_altitude(-1e-9);
    // Pressure continuous (both ≈ 1 atm); density jumps air → water.
    assert!((above.pressure - below.pressure).abs() < 1e-2);
    assert!(below.density > above.density);
    assert_eq!(above.medium, MediumKind::Atmosphere);
    assert_eq!(below.medium, MediumKind::Liquid);
}

#[test]
fn all_samples_finite_and_non_negative() {
    for m in [FluidMedium::VACUUM, FluidMedium::EARTHLIKE] {
        for k in -200..200 {
            let s = m.sample_altitude(k as f64 * 1_000.0);
            assert!(s.density.is_finite() && s.density >= 0.0);
            assert!(s.pressure.is_finite() && s.pressure >= 0.0);
        }
    }
}

#[test]
fn sample_at_derives_altitude_from_position() {
    let surface_radius = 600_000.0;
    let pos = WorldPos::new(
        FrameId::CENTRAL_BODY,
        DVec3::new(surface_radius + 8_500.0, 0.0, 0.0),
    );
    let by_pos = FluidMedium::EARTHLIKE.sample_at(&pos, surface_radius);
    let by_alt = FluidMedium::EARTHLIKE.sample_altitude(8_500.0);
    assert_eq!(by_pos, by_alt);
}

#[test]
fn ad_hoc_medium_from_data_is_data_driven() {
    // A new medium is new constants, no new code path (I3). An "exotic ocean":
    // denser, compressible (nonzero gradient), no atmosphere above.
    let exotic = FluidMedium {
        atmosphere_surface_density: 0.0,
        atmosphere_surface_pressure: 0.0,
        atmosphere_scale_height: 1.0,
        ocean_surface_density: 1_300.0,
        ocean_surface_pressure: 50_000.0,
        ocean_density_gradient: 0.01,
        gravity: 12.0,
        atmosphere_temperature: 200.0,
        ocean_temperature: 320.0,
    };
    assert_eq!(exotic.sample_altitude(10.0).medium, MediumKind::Vacuum); // vacuum above
    let d = exotic.sample_altitude(-500.0);
    assert_eq!(d.medium, MediumKind::Liquid);
    assert!((d.density - (1_300.0 + 0.01 * 500.0)).abs() < TOL);
    assert!(d.density.is_finite() && d.pressure > 50_000.0);
}
