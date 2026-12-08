use super::*;

const R: f64 = 730_000.0;

fn field() -> SurfaceField {
    SurfaceField::new(7, R)
}

// Camera at radial distance `alt` above the surface point in direction `d`.
fn cam(d: DVec3, alt: f64) -> DVec3 {
    d.normalize() * (R + alt)
}

#[test]
fn resident_leaves_split_with_proximity() {
    let f = field();
    // Far away: the six face roots.
    let far = resident_leaves(&f, cam(DVec3::Z, R * 10.0), DEFAULT_MAX_LEVEL);
    assert_eq!(far.len(), 6, "far camera keeps the six roots");
    // Close: many more leaves, and they partition (no duplicates).
    let near = resident_leaves(&f, cam(DVec3::Z, 20_000.0), 8);
    assert!(near.len() > 6, "near camera subdivides");
}

#[test]
fn point_location_finds_the_owning_leaf() {
    let f = field();
    let leaves = resident_leaves(&f, cam(DVec3::Z, 50_000.0), 6);
    for &l in &leaves {
        // A node's own centre locates back to itself.
        assert_eq!(leaf_containing(l.center_dir(), &leaves), Some(l));
    }
}

#[test]
fn far_view_is_watertight_including_cross_face() {
    // Six root leaves meeting at cube edges: same level, continuous field ⇒ the
    // cross-face boundaries must agree (this exercises point-location + neighbour
    // edge evaluation across faces).
    let f = field();
    let report = scan_seams(
        &f,
        cam(DVec3::new(1.0, 1.0, 1.0), R * 8.0),
        DEFAULT_RESOLUTION,
        3,
    );
    assert_eq!(report.leaf_count, 6);
    assert!(
        report.boundary_samples > 0,
        "cross-face boundaries were compared"
    );
    // Same-level neighbours share vertices; gaps are only f32 + interpolation noise.
    assert!(
        report.worst_gap < 5.0,
        "far same-level view should be ~watertight, got {} m",
        report.worst_gap
    );
}

#[test]
fn scan_is_finite_and_deterministic() {
    let f = field();
    let c = cam(DVec3::new(0.2, 0.1, 1.0), 30_000.0);
    let a = scan_seams(&f, c, DEFAULT_RESOLUTION, 9);
    let b = scan_seams(&f, c, DEFAULT_RESOLUTION, 9);
    assert!(a.worst_gap.is_finite());
    assert_eq!(a.worst_gap, b.worst_gap, "scan is deterministic");
    assert!(a.leaf_count > 6 && a.boundary_samples > 0);
}

/// WI 791's known-bad grazing pose: the camera where the zippering rings stood
/// while the blind (even-vertex) oracle read ~2 m. Every WI 795 validation
/// anchors here.
fn known_bad_camera() -> DVec3 {
    cam(DVec3::new(0.3, -0.9, 0.2), 1_500.0)
}

#[test]
fn tjunction_known_bad_pose_regression_guard() {
    // WI 795 AC-1 + the post-fix regression guard. Pre-fix (0.1.182 geometry)
    // this pose read **833.34 m / 185.08 px** worst with 4 samples above 1 px
    // (recorded in the WI 795 code.md/test.md); the blind WI 791 oracle read
    // ~2 m at the same pose. With the surface-consistent nearest-point
    // selection + the corner-aware edge weld, every fine/coarser boundary
    // sample must render **sub-visible** on the 1080p reference projection.
    let f = field();
    let report = scan_tjunctions(&f, known_bad_camera(), TJunctionScanParams::default());
    assert!(
        !report.samples.is_empty(),
        "known-bad pose must realize fine/coarse boundaries (no samples = blind oracle)"
    );
    assert_eq!(
        report.unbalanced_samples(),
        0,
        "selection stays 2:1-balanced at the known-bad pose"
    );
    let worst = report.worst_pixels().expect("samples exist");
    println!(
        "known-bad pose: {} samples, worst {:.2} px ({:.2} m, level {}->{})",
        report.samples.len(),
        worst.pixels,
        worst.gap_m,
        worst.fine.level,
        worst.coarse.level
    );
    assert!(
        worst.pixels < 1.0,
        "worst boundary step {:.2} px must stay sub-visible (pre-fix: 185.08 px)",
        worst.pixels
    );
}

#[test]
fn tjunction_oracle_is_sensitive_to_odd_vertices() {
    // Oracle validation (WI 795 Phase A, the WI 791 blind-spot proof): with the
    // morph forced OFF (factor 0, bypassing the weld), the raw geometry has a
    // real odd-vertex step that the oracle must read — and the reading must
    // match an independent computation of that step (direct field sampling:
    // odd-direction surface point vs the midpoint of its two even-neighbour
    // surface points, which for a one-level jump is the coarse rendered chord).
    let f = field();
    let raw = TJunctionScanParams {
        factor_override: Some(0.0),
        max_level: 12,
        ..Default::default()
    };
    let report = scan_tjunctions(&f, known_bad_camera(), raw);
    // Restrict to fine levels, where the chord midpoint and the ray-intersection
    // point agree to well under a percent (long coarse edges bend more).
    let w = report
        .samples
        .iter()
        .filter(|s| s.fine.level >= 8 && s.level_delta == 1)
        .max_by(|a, b| a.gap_m.total_cmp(&b.gap_m))
        .expect("fine-level fine/coarse samples exist at the known-bad pose");
    // Magnitude floor re-anchored by WI 866: the original 10 m gate rode on a
    // ~1 360 m raw step that was really a crater-cliff *field discontinuity*
    // (WI 866's defect), not LOD geometry. On the continuous field the raw
    // fine-level odd-vertex step at this pose is ~1.6 m — still well above the
    // oracle's numeric noise, and the relative-agreement check below is the
    // real sensitivity assertion.
    assert!(
        w.gap_m > 1.0,
        "un-morphed odd-vertex step must be non-trivial; got {:.2} m",
        w.gap_m
    );
    // Independent recompute: find the odd vertex's grid position on its edge,
    // then measure |surface(dir) − midpoint(even-neighbour surface points)|.
    let res = raw.res + (raw.res & 1);
    let (u0, u1, v0, v1) = w.fine.uv_rect();
    let mut expected = None;
    for edge_k in 0..4u32 {
        for k in (1..res).step_by(2) {
            let (a, b) = match edge_k {
                0 => (k, 0),
                1 => (res, k),
                2 => (k, res),
                _ => (0, k),
            };
            let at = |a: u32, b: u32| {
                direction(
                    w.fine.face,
                    lerp(u0, u1, a as f64 / res as f64),
                    lerp(v0, v1, b as f64 / res as f64),
                )
            };
            if angle(at(a, b), w.dir) > 1e-12 {
                continue;
            }
            // Even neighbours along the edge direction.
            let (pa, pb, na, nb) = match edge_k {
                0 => (a - 1, 0, a + 1, 0),
                1 => (res, b - 1, res, b + 1),
                2 => (a - 1, res, a + 1, res),
                _ => (0, b - 1, 0, b + 1),
            };
            let surf = |d: DVec3| d * (f.radius() + f.elevation(d));
            let v = surf(at(a, b));
            let chord = 0.5 * (surf(at(pa, pb)) + surf(at(na, nb)));
            expected = Some((v - chord).length());
        }
    }
    let expected = expected.expect("worst sample's odd vertex found on its edge");
    let rel = (w.gap_m - expected).abs() / expected.max(1.0);
    println!(
        "sensitivity: oracle {:.2} m vs independent {:.2} m (rel {:.4})",
        w.gap_m, expected, rel
    );
    assert!(
        rel < 0.02,
        "oracle gap {:.2} m must match the independent field computation {:.2} m",
        w.gap_m,
        expected
    );
}

#[test]
fn tjunction_pose_sweep_stays_subvisible() {
    // The WI 791 6-pose sweep through the corrected oracle, welded geometry.
    // Every pose — including the two grazing/steep poses — must render every
    // fine/coarser boundary below 1 px on the 1080p reference projection.
    let f = field();
    let poses = [
        (DVec3::new(0.15, 0.05, 1.0), 8_000.0),
        (DVec3::new(1.0, 0.0, 0.0), 3_000.0),
        (DVec3::new(1.0, 1.0, 1.0), 20_000.0),
        (DVec3::new(-0.5, 0.2, 0.8), 50_000.0),
        (DVec3::new(0.7, 0.7, 0.05), 500.0),
        (DVec3::new(0.3, -0.9, 0.2), 1_500.0),
    ];
    for (dir, alt) in poses {
        let report = scan_tjunctions(&f, cam(dir, alt), TJunctionScanParams::default());
        let px = report.worst_pixels().map(|w| w.pixels).unwrap_or(0.0);
        let unbalanced = report.unbalanced_samples();
        println!(
            "pose {dir:?} @ {alt} m: {} samples, worst {px:.3} px, unbalanced {unbalanced}",
            report.samples.len()
        );
        assert!(
            px < 1.0,
            "pose {dir:?} @ {alt} m: worst step {px:.2} px must stay sub-visible"
        );
        assert_eq!(unbalanced, 0, "pose {dir:?} @ {alt} m: 2:1 balance holds");
    }
}

#[test]
fn same_level_edges_match_exactly_under_weld() {
    // The weld must not break same-level edges (the WI 795 corner hazard: a
    // falloff band crossing a corner made two same-level chunks disagree by up
    // to ~1.1 km before the corner-aware masks). Exact co-located comparison.
    let f = field();
    for (dir, alt) in [
        (DVec3::new(0.3, -0.9, 0.2), 1_500.0),
        (DVec3::new(0.15, 0.05, 1.0), 8_000.0),
    ] {
        let params = TJunctionScanParams {
            max_level: 12,
            ..Default::default()
        };
        let (worst, pairs) = scan_same_level_exact(&f, cam(dir, alt), params);
        println!("same-level exact {dir:?} @ {alt} m: worst {worst:.3} m over {pairs} pairs");
        assert!(pairs > 1_000, "pose realizes plenty of same-level pairs");
        assert!(
            worst < 0.1,
            "same-level shared edges must render identically (worst {worst:.3} m)"
        );
    }
}

#[test]
fn descent_lookup_agrees_with_linear_point_location() {
    // `leaf_containing_in` (quadtree descent, the renderer's per-frame path)
    // must find the same leaf the linear scan finds.
    let f = field();
    let leaves = resident_leaves(&f, cam(DVec3::new(0.2, 0.5, 0.8), 40_000.0), 9);
    let set: std::collections::HashSet<QuadNode> = leaves.iter().copied().collect();
    for &l in &leaves {
        assert_eq!(
            leaf_containing_in(l.center_dir(), &set, 9),
            Some(l),
            "descent finds each leaf from its own centre"
        );
    }
}

#[test]
fn no_samples_is_distinct_from_no_gap() {
    // Far orbit: six equal roots, no cross-level boundary anywhere — the report
    // must say "no samples" (empty), not a misleading zero-gap pass.
    let f = field();
    let report = scan_tjunctions(&f, cam(DVec3::Z, R * 10.0), TJunctionScanParams::default());
    assert_eq!(report.leaf_count, 6);
    assert!(report.samples.is_empty());
    assert!(report.worst_gap().is_none());
}

#[test]
fn lod_boundary_is_seamless_at_low_altitude() {
    // Regression guard (WI 783): this low pose with deep T-junctions had a ~3248 m
    // boundary tear before the quiet-zone morph ramp; it is now down to the coarsest
    // level's scan floor. The residual is scan *interpolation* error at level-1 edges
    // (~500 km): O(1/res²) — ~150 m at res 24, ~40 m at res 48 — not a render step, so
    // the tolerance sits above that floor and far below the pre-fix tear. If this ever
    // fails, the CDLOD morph ramp regressed.
    const SEAM_TOL: f64 = 250.0; // metres; > ~150 m coarse-level scan floor, ≪ 3248 m tear
    let f = field();
    let report = scan_seams(
        &f,
        cam(DVec3::new(0.15, 0.05, 1.0), 8_000.0),
        DEFAULT_RESOLUTION,
        12,
    );
    assert!(report.leaf_count > 20, "low pose subdivides deeply");
    assert!(
        report.worst_gap < SEAM_TOL,
        "LOD boundary should be seamless (WI 783); worst_gap = {} m exceeds {} m",
        report.worst_gap,
        SEAM_TOL
    );
}
