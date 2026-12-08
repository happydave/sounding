use super::*;

#[test]
fn terrain_delegation_is_exact() {
    let t = Terrain::default();
    for (x, z) in [(0.0, 0.0), (3.7, -8.2), (120.0, 55.0)] {
        assert_eq!(ContactSurface::height(&t, x, z), t.height(x, z));
        assert_eq!(ContactSurface::normal(&t, x, z), t.normal(x, z));
        assert_eq!(
            ContactSurface::material_at(&t, x, z).friction,
            t.material_at(x, z).friction
        );
    }
}

#[test]
fn patch_agrees_with_the_field_at_the_origin() {
    let field = SurfaceField::new(4242, 800_000.0);
    let up0 = DVec3::new(0.3, 0.8, -0.5);
    let patch = SurfacePatch::new(field, up0);
    let up = patch.up();
    // Height at the origin equals the field elevation along `up`.
    assert!((patch.height(0.0, 0.0) - field.elevation(up)).abs() < 1e-6);
    // Material at the origin equals the field material along `up` (within
    // float tolerance: the patch renormalizes `up · radius`, which can move
    // the direction by an ulp, and the WI 868 blended material is
    // value-continuous rather than piecewise-constant, so bit-equality no
    // longer holds by construction).
    assert!((patch.material_at(0.0, 0.0).friction - field.material(up).friction).abs() < 1e-9);
    // Local normal at the origin is ~+Y (radial), tilted only by local slope.
    let n = patch.normal(0.0, 0.0);
    assert!(n.y > 0.9, "origin normal should be near local up: {n:?}");
    assert!((n.length() - 1.0).abs() < 1e-9);
}

#[test]
fn patch_curves_away_from_the_origin() {
    // The ground drops away with horizontal distance d — the sphere curving
    // under the tangent plane (a flat-plane patch would show no such drop).
    // Asserted in the regime where curvature *provably* dominates terrain:
    // with the exact spherical drop D(d) = R·(1 − 1/√(1+(d/R)²)) and
    // |elevation| ≤ relief_bound everywhere, observed ≥ D − 2·relief_bound
    // holds for any relief whatsoever, and the in-test regime guard
    // D > 4·relief_bound makes that bound strictly beyond anything a flat
    // patch could show (≤ 2·relief_bound). (The original small-d fixture rode
    // on seed-0 luck — 1 km of curvature on this body is 0.5 m, far below
    // ordinary relief slopes — and died when WI 782 reshaped the terrain.
    // The small-angle d²/2R form overstates D by ~10% at these offsets, so
    // the exact form is used.)
    let field = SurfaceField::new(0, 1_000_000.0);
    let patch = SurfacePatch::new(field, DVec3::Y);
    let r = field.radius();
    let rb = field.relief_bound();
    let d_regime = 1.25 * (2.0 * r * 4.0 * rb).sqrt();
    for d in [d_regime, 2.0 * d_regime] {
        let exact_drop = r * (1.0 - 1.0 / (1.0 + (d / r).powi(2)).sqrt());
        assert!(
            exact_drop > 4.0 * rb,
            "d={d} is below the provable regime (drop {exact_drop} ≤ 4·{rb})"
        );
        let observed_drop = patch.height(0.0, 0.0) - patch.height(d, 0.0);
        assert!(
            observed_drop > exact_drop - 2.0 * rb,
            "d={d}: expected ≥ {} drop, got {observed_drop}",
            exact_drop - 2.0 * rb
        );
    }
}

#[test]
fn local_world_round_trips() {
    let field = SurfaceField::new(9, 500_000.0);
    let patch = SurfacePatch::new(field, DVec3::new(-0.2, 0.9, 0.3));
    for p in [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(120.0, 3.0, -45.0),
        DVec3::new(-800.0, -12.0, 600.0),
    ] {
        let back = patch.world_to_local(patch.local_to_world(p));
        assert!(
            (back - p).length() < 1e-6,
            "round-trip failed: {p:?} → {back:?}"
        );
    }
}

#[test]
fn all_queries_finite_over_a_patch() {
    let field = SurfaceField::new(7, 300_000.0);
    let patch = SurfacePatch::new(field, DVec3::new(0.5, 0.5, 0.5));
    for x in [-2_000.0, 0.0, 2_000.0] {
        for z in [-2_000.0, 0.0, 2_000.0] {
            assert!(patch.height(x, z).is_finite());
            let n = patch.normal(x, z);
            assert!(n.is_finite() && (n.length() - 1.0).abs() < 1e-9);
            assert!(patch.material_at(x, z).friction.is_finite());
        }
    }
}
