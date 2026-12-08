use super::*;

/// Earth's shell (the `Atmosphere::earthlike` geometry) from sea level.
fn earth() -> ShellGeometry {
    ShellGeometry::new(6_360_000.0, 6_460_000.0, 0.0)
}

fn earth_medium() -> ScatteringMedium {
    // Resolutions only matter for GPU LUT creation; the CPU reads terms.
    ScatteringMedium::earthlike(16, 16)
}

/// Plan B1: 40-sample vs 400-sample quadrature agree within 1 % per
/// channel (the count is cost, not correctness). Independent of every
/// tunable constant.
#[test]
fn quadrature_is_self_consistent() {
    let (geo, medium) = (earth(), earth_medium());
    for mu in [1.0, 0.5, 0.1, 0.0] {
        let (a, ga) = optical_depth(&geo, &medium, mu, 40);
        let (b, gb) = optical_depth(&geo, &medium, mu, 400);
        assert_eq!(ga, gb);
        for c in 0..3 {
            let (x, y) = (a[c], b[c]);
            assert!(
                (x - y).abs() <= 0.01 * y.max(1e-6),
                "mu {mu} channel {c}: {x} vs {y}"
            );
        }
    }
}

/// Plan B1: reddening ordering (blue extinguished most), strict
/// monotonicity in elevation, horizon ≪ zenith, and the banded
/// sea-level zenith anchors (generous — the falloff is Bevy's normalised
/// exponential, not the textbook one). Independent of the veil/twinkle
/// constants.
#[test]
fn earthlike_transmittance_reddens_and_orders() {
    let (geo, medium) = (earth(), earth_medium());
    let zenith = transmittance(&geo, &medium, Vec3::Y);
    assert!(zenith.x > zenith.y && zenith.y > zenith.z, "{zenith:?}");
    assert!((0.5..=0.85).contains(&zenith.z), "blue {}", zenith.z);
    assert!((0.85..=0.995).contains(&zenith.x), "red {}", zenith.x);
    // Strictly more sky survives the higher you look.
    let mut last = Vec3::ZERO;
    for elev_deg in [1.0_f32, 5.0, 15.0, 45.0, 90.0] {
        let (s, c) = elev_deg.to_radians().sin_cos();
        let t = transmittance(&geo, &medium, Vec3::new(c, s, 0.0));
        assert!(
            t.x > last.x && t.y > last.y && t.z > last.z,
            "elev {elev_deg}: {t:?} !> {last:?}"
        );
        last = t;
    }
    // Horizon ≪ zenith (mean).
    let horizon = transmittance(&geo, &medium, Vec3::X);
    assert!(horizon.element_sum() < 0.25 * zenith.element_sum());
}

/// Plan B1 edge cases: a ray that misses the shell is exactly 1; no
/// medium terms ⇒ exactly 1; below-surface camera clamps to the surface
/// value; a downward ray from altitude is grounded ⇒ 0.
#[test]
fn edges_miss_airless_clamp_ground() {
    let medium = earth_medium();
    // Camera 500 km up (above the 100 km shell), looking up: miss.
    let high = ShellGeometry::new(6_360_000.0, 6_460_000.0, 500_000.0);
    assert_eq!(transmittance(&high, &medium, Vec3::Y), Vec3::ONE);
    // Looking down from up there: grounded ⇒ occluded.
    assert_eq!(transmittance(&high, &medium, -Vec3::Y), Vec3::ZERO);
    // A medium with no terms extinguishes nothing.
    let empty = ScatteringMedium::new(16, 16, []);
    assert_eq!(transmittance(&earth(), &empty, Vec3::Y), Vec3::ONE);
    // Below the surface = at the surface (the shader's clamp).
    let sunk = ShellGeometry::new(6_360_000.0, 6_460_000.0, -5_000.0);
    assert_eq!(
        transmittance(&sunk, &medium, Vec3::Y),
        transmittance(&earth(), &medium, Vec3::Y)
    );
    // Slightly above the horizon from sea level still escapes (not
    // grounded): tangent geometry.
    let grazing = transmittance(&earth(), &medium, Vec3::new(1.0, 0.01, 0.0));
    assert!(grazing.element_sum() > 0.0);
}

/// Plan B1: airmass is 1 at the zenith, monotonic to the horizon, finite;
/// grounded rays report 0.
#[test]
fn airmass_grows_toward_horizon() {
    let (geo, medium) = (earth(), earth_medium());
    assert!((airmass(&geo, &medium, Vec3::Y) - 1.0).abs() < 1e-3);
    let mut last = 0.0;
    for elev_deg in [90.0_f32, 45.0, 15.0, 5.0, 1.0] {
        let (s, c) = elev_deg.to_radians().sin_cos();
        let x = airmass(&geo, &medium, Vec3::new(c, s, 0.0));
        assert!(x.is_finite() && x > last, "elev {elev_deg}: {x} !> {last}");
        last = x;
    }
    assert!(last > 5.0, "horizon-ward airmass should be large: {last}");
    let high = ShellGeometry::new(6_360_000.0, 6_460_000.0, 500_000.0);
    assert_eq!(airmass(&high, &medium, -Vec3::Y), 0.0);
}

/// Plan B1: the veil is 1 (invisible-effect) below the dark ramp end,
/// falls toward 0 as background swamps the sprite, and is monotonic in
/// sun elevation. Depends deliberately on the *shape* (ramp endpoints,
/// contrast law), not on `VEIL_B_DAY`/`VEIL_K` magnitudes.
#[test]
fn veil_follows_the_sun() {
    // Night: sun well below the ramp.
    assert_eq!(veil(-0.5, 0.5, 3.0), 1.0);
    // Day beats night for the same sprite and path.
    let day = veil(1.0, 0.5, 3.0);
    assert!(day < veil(0.0, 0.5, 3.0));
    // Monotonic in sun elevation.
    let mut last = 1.1;
    for sun in [-0.2_f32, 0.0, 0.1, 0.2, 0.5, 1.0] {
        let v = veil(sun, 0.5, 3.0);
        assert!(v <= last, "sun {sun}: {v} !<= {last}");
        last = v;
    }
    // A clear path (t_mean → 1) scatters nothing into the eye: no veil.
    assert_eq!(veil(1.0, 1.0, 3.0), 1.0);
    // A brighter sprite survives longer than a dim one at midday.
    assert!(veil(1.0, 0.5, 3.0) > veil(1.0, 0.5, 0.05));
}

/// Plan B5: the per-frame optics bound, measured (run with
/// `cargo test -p sounding report_optics -- --ignored --nocapture`).
/// 256 sprites × one shared-quadrature `ray_optics` each — the whole
/// per-frame math load of `apply_sprite_optics` minus the material writes.
#[test]
#[ignore]
fn report_optics_performance() {
    let (geo, medium) = (earth(), earth_medium());
    let zenith = zenith_tau_mean(&geo, &medium);
    let dirs: Vec<Vec3> = (0..256)
        .map(|i| {
            let a = i as f32 * 0.3;
            Vec3::new(
                a.cos() * 0.8,
                (i as f32 / 256.0) * 0.9 + 0.05,
                a.sin() * 0.8,
            )
        })
        .collect();
    let t0 = std::time::Instant::now();
    let frames = 100;
    let mut acc = 0.0f32;
    for f in 0..frames {
        for d in &dirs {
            let (t, x) = ray_optics(&geo, &medium, *d, zenith);
            acc += t.x + x + f as f32 * 0.0;
        }
    }
    let per_frame = t0.elapsed().as_secs_f64() * 1e3 / frames as f64;
    println!("optics: 256 sprites/frame = {per_frame:.3} ms (accumulator {acc:.1})");
}

/// Plan B1: twinkle is bounded by its amplitude, exactly 1 at amplitude
/// 0, deterministic in (seed, t), and mean ≈ 1 over a long window.
#[test]
fn twinkle_is_bounded_fair_and_deterministic() {
    assert_eq!(twinkle(42, 1.23, 0.0), 1.0);
    assert_eq!(twinkle_amplitude(0.0), 0.0);
    assert!(twinkle_amplitude(50.0) <= SCINT_A_MAX + 1e-6);
    let seed = sprite_seed("g:1/2/3/hyg/32349");
    let a = 0.2;
    let mut sum = 0.0;
    let n = 10_000;
    for i in 0..n {
        let t = i as f32 * 0.0173; // incommensurate with the frequencies
        let w = twinkle(seed, t, a);
        assert!((1.0 - a - 1e-4..=1.0 + a + 1e-4).contains(&w), "{w}");
        assert_eq!(w, twinkle(seed, t, a));
        sum += w;
    }
    let mean = sum / n as f32;
    assert!((mean - 1.0).abs() < 0.01, "mean {mean}");
    // Different sprites flicker on different schedules.
    assert_ne!(
        twinkle(sprite_seed("a"), 1.0, a),
        twinkle(sprite_seed("b"), 1.0, a)
    );
}
