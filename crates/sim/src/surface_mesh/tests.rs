use super::*;
use crate::biome::{BiomeFamily, BiomeParams, BodyClimate};
use crate::body_asset::BodyAsset;
use crate::surface_field::CraterParams;

const R: f64 = 1_000_000.0;

fn field() -> SurfaceField {
    SurfaceField::new(1234, R)
}

/// A temperate ocean-bearing atmospheric body — real tint variation for the
/// color tests (the default airless climate is mostly regolith-grey).
fn temperate_field() -> SurfaceField {
    SurfaceField::with_params(
        21,
        2_000_000.0,
        CraterParams::default(),
        BodyClimate {
            family: BiomeFamily::Atmospheric,
            base_temperature: 288.0,
            sea_level: Some(0.0),
            axis: DVec3::Z,
            params: BiomeParams::default(),
        },
    )
}

/// WI 872: the splat vertex data holds the same continuity contract the
/// tint does. (a) Coincident parent/child vertices carry near-identical
/// slot weights; (b) two same-level adjacent chunks reconstruct the same
/// world terrain UV along the shared border (attributes differ by exact
/// [`TERRAIN_UV_PERIOD`] multiples at most) and identical slot weights;
/// (c) skirt duplicates inherit their border vertex's splat data verbatim.
#[test]
fn splat_attributes_are_lod_and_border_consistent_and_skirts_inherit() {
    let f = temperate_field();
    let radius = f.radius();
    let res = DEFAULT_RESOLUTION;
    let n = (res + 1) as usize;

    // World terrain-UV reconstruction: attribute + the builder's anchor.
    let tiles_per_face = radius * std::f64::consts::FRAC_PI_2 / TERRAIN_TILE_METRES;
    let anchor = |t0: f64| TERRAIN_UV_PERIOD * (t0 * tiles_per_face / TERRAIN_UV_PERIOD).floor();
    let world_uv = |node: QuadNode, m: &ChunkMesh, k: usize| {
        let (u0, _, v0, _) = node.uv_rect();
        [
            m.terrain_uvs[k][0] as f64 + anchor(u0),
            m.terrain_uvs[k][1] as f64 + anchor(v0),
        ]
    };

    // (a) Parent/child even vertices: coincident directions ⇒ same weights.
    // Self-siting probe: scan candidate nodes for one whose child actually
    // spans splat variation (a frontier), so the agreement asserts are
    // never vacuous however the tables are tuned.
    let splat_spread = |m: &ChunkMesh| {
        (0..4)
            .map(|k| {
                let lo = m
                    .splat_a
                    .iter()
                    .chain(m.splat_b.iter())
                    .map(|v| v[k])
                    .fold(f32::MAX, f32::min);
                let hi = m
                    .splat_a
                    .iter()
                    .chain(m.splat_b.iter())
                    .map(|v| v[k])
                    .fold(f32::MIN, f32::max);
                hi - lo
            })
            .fold(0.0, f32::max)
    };
    let mut sited = None;
    'site: for face in [CubeFace::PosX, CubeFace::NegZ, CubeFace::PosY] {
        for (i, j) in [(5, 9), (3, 4), (9, 2), (12, 12), (7, 14)] {
            let parent = QuadNode {
                face,
                level: 4,
                i,
                j,
            };
            let child = parent.children()[0];
            let c = build_chunk_view(&f, child, res, false, SurfaceView::Biome);
            if splat_spread(&c) > 0.05 {
                sited = Some((parent, child, c));
                break 'site;
            }
        }
    }
    let (parent, _child, c) =
        sited.expect("no candidate chunk spans a biome frontier — re-site the probe list");
    let p = build_chunk_view(&f, parent, res, false, SurfaceView::Biome);
    let mut max_even = 0.0_f32;
    for b in (0..=res as usize).step_by(2) {
        for a in (0..=res as usize).step_by(2) {
            let ci = b * n + a;
            let pi = (b / 2) * n + (a / 2);
            for k in 0..4 {
                max_even = max_even
                    .max((c.splat_a[ci][k] - p.splat_a[pi][k]).abs())
                    .max((c.splat_b[ci][k] - p.splat_b[pi][k]).abs());
            }
        }
    }
    assert!(
        max_even < 1e-4,
        "coincident LOD splat weights disagree: {max_even}"
    );

    // (b) Same-level neighbours: the shared border column carries the same
    // world UV and weights on both sides.
    let right = QuadNode {
        i: parent.i + 1,
        ..parent
    };
    let r = build_chunk_view(&f, right, res, false, SurfaceView::Biome);
    let mut max_uv = 0.0_f64;
    let mut max_w = 0.0_f32;
    for b in 0..=res as usize {
        let left_k = b * n + res as usize; // parent's u = 1 column
        let right_k = b * n; // neighbour's u = 0 column
        let wu_l = world_uv(parent, &p, left_k);
        let wu_r = world_uv(right, &r, right_k);
        max_uv = max_uv
            .max((wu_l[0] - wu_r[0]).abs())
            .max((wu_l[1] - wu_r[1]).abs());
        for k in 0..4 {
            max_w = max_w
                .max((p.splat_a[left_k][k] - r.splat_a[right_k][k]).abs())
                .max((p.splat_b[left_k][k] - r.splat_b[right_k][k]).abs());
        }
    }
    // f32 attribute ULP at ≤ period+span is ~2.4e-4 tiles (≤ 1/4 texel).
    assert!(
        max_uv < 1e-3,
        "border world-UV reconstruction differs: {max_uv}"
    );
    assert!(max_w < 1e-4, "border splat weights differ: {max_w}");

    // (c) Skirts inherit splat data (the WI 786 pattern).
    let s = build_chunk_view(&f, parent, res, true, SurfaceView::Biome);
    let surface_count = n * n;
    assert_eq!(s.splat_a.len(), s.positions.len());
    assert_eq!(s.terrain_uvs.len(), s.positions.len());
    let ring: Vec<usize> = {
        let gi = |a: usize, b: usize| b * n + a;
        let r = res as usize;
        let mut v: Vec<usize> = (0..=r).map(|a| gi(a, 0)).collect();
        v.extend((1..=r).map(|b| gi(r, b)));
        v.extend((0..r).rev().map(|a| gi(a, r)));
        v.extend((1..r).rev().map(|b| gi(0, b)));
        v
    };
    for (k, &gi) in ring.iter().enumerate() {
        let sk = surface_count + k;
        assert_eq!(s.splat_a[sk], s.splat_a[gi], "skirt splat_a not inherited");
        assert_eq!(s.splat_b[sk], s.splat_b[gi], "skirt splat_b not inherited");
        assert_eq!(
            s.terrain_uvs[sk], s.terrain_uvs[gi],
            "skirt terrain_uv not inherited"
        );
    }
}

#[test]
fn chunk_colors_match_the_field_tint_and_skirts_inherit() {
    // WI 869: the Biome view's per-vertex color is exactly the field's
    // blended tint at that vertex's direction (all color math lives here,
    // headless — the shader only passes it through), and skirt duplicates
    // inherit their source border vertex's color (the WI 786 pattern).
    for f in [field(), temperate_field()] {
        let node = QuadNode {
            face: CubeFace::PosX,
            level: 3,
            i: 3,
            j: 5,
        };
        let res = 8u32;
        let chunk = build_chunk(&f, node, res);
        assert_eq!(chunk.colors.len(), chunk.positions.len());
        let n = (res + 1) as usize;
        let (u0, u1, v0, v1) = node.uv_rect();
        let lerp = |a: f64, b: f64, t: f64| a + (b - a) * t;
        for b in 0..=res {
            for a in 0..=res {
                let dir = direction(
                    node.face,
                    lerp(u0, u1, a as f64 / res as f64),
                    lerp(v0, v1, b as f64 / res as f64),
                );
                let t = f.biome_weights(dir).tint();
                let expected = srgb_to_linear([t[0] as f32, t[1] as f32, t[2] as f32, 1.0]);
                let c = chunk.colors[b as usize * n + a as usize];
                for k in 0..3 {
                    assert_eq!(
                        c[k], expected[k],
                        "grid color ≠ linearized field tint at ({a},{b})"
                    );
                    assert!((0.0..=1.0).contains(&c[k]));
                }
                assert_eq!(c[3], 1.0);
            }
        }
        // Skirt ring duplicates (same ring order as add_skirt).
        let grid_idx = |a: u32, b: u32| (b * (res + 1) + a) as usize;
        let mut ring: Vec<usize> = Vec::new();
        for a in 0..=res {
            ring.push(grid_idx(a, 0));
        }
        for b in 1..=res {
            ring.push(grid_idx(res, b));
        }
        for a in (0..res).rev() {
            ring.push(grid_idx(a, res));
        }
        for b in (1..res).rev() {
            ring.push(grid_idx(0, b));
        }
        let skirt_base = n * n;
        assert_eq!(chunk.colors.len(), skirt_base + ring.len());
        for (k, &gi) in ring.iter().enumerate() {
            assert_eq!(
                chunk.colors[skirt_base + k],
                chunk.colors[gi],
                "skirt vertex {k} must inherit its border color"
            );
        }
        // Purity: a rebuild is bit-identical.
        let again = build_chunk(&f, node, res);
        assert_eq!(chunk.colors, again.colors);
    }
}

#[test]
fn geometry_is_identical_across_color_views() {
    // WI 869 invariant: colors are an additional buffer — the view changes
    // nothing about positions/normals/uvs/morph targets/indices, so the
    // WI 795 seam/weld guarantees are untouched by construction.
    let f = temperate_field();
    let node = QuadNode {
        face: CubeFace::NegZ,
        level: 2,
        i: 1,
        j: 2,
    };
    let base = build_chunk_with(&f, node, 8, true);
    for view in SurfaceView::ALL {
        let c = build_chunk_view(&f, node, 8, true, view);
        assert_eq!(c.positions, base.positions, "{view:?}");
        assert_eq!(c.normals, base.normals, "{view:?}");
        assert_eq!(c.uvs, base.uvs, "{view:?}");
        assert_eq!(c.morph_targets, base.morph_targets, "{view:?}");
        assert_eq!(c.indices, base.indices, "{view:?}");
        assert_eq!(c.colors.len(), base.colors.len(), "{view:?}");
    }
    // And the default build (build_chunk_with) is the Biome view.
    let biome = build_chunk_view(&f, node, 8, true, SurfaceView::Biome);
    assert_eq!(base.colors, biome.colors);
}

#[test]
fn debug_ramps_are_bounded_monotone_and_palette_distinct() {
    // Temperature: bounded for any input, red rises / blue falls with heat.
    let mut prev = temperature_ramp(100.0);
    for k in 0..=60 {
        let t = 100.0 + k as f64 * 5.0; // 100 → 400 K
        let c = temperature_ramp(t);
        for v in c {
            assert!((0.0..=1.0).contains(&v));
        }
        assert!(c[0] >= prev[0] - 1e-6, "red must not decrease with heat");
        assert!(c[2] <= prev[2] + 1e-6, "blue must not increase with heat");
        prev = c;
    }
    // Moisture: bounded, blue rises with wetness.
    let mut prev = moisture_ramp(-1.0);
    for k in 0..=40 {
        let m = -1.0 + k as f64 * 0.1; // clamps outside [0,1]
        let c = moisture_ramp(m);
        for v in c {
            assert!((0.0..=1.0).contains(&v));
        }
        assert!(
            c[2] >= prev[2] - 1e-6,
            "blue must not decrease with moisture"
        );
        prev = c;
    }
    // Dominant palette: distinct colors across any table-sized index range.
    for i in 0..16 {
        for j in (i + 1)..16 {
            let (a, b) = (dominant_palette(i), dominant_palette(j));
            let d: f32 = (0..3).map(|k| (a[k] - b[k]).abs()).sum();
            assert!(d > 0.05, "palette indices {i}/{j} too similar");
        }
    }
    // View cycle covers all views and wraps.
    let mut v = SurfaceView::Biome;
    for _ in 0..SurfaceView::ALL.len() {
        v = v.next();
    }
    assert_eq!(v, SurfaceView::Biome);
}

#[test]
fn lod_vertex_colors_agree_across_levels() {
    // WI 869 §LOD: verify the design's claim instead of assuming it. A
    // parent chunk and its child sample coincident directions at the
    // child's even grid points — colors there must agree to float-path
    // tolerance. At the child's odd points the parent's triangles show the
    // linear interpolation of its adjacent vertex colors; the biome fields
    // are low-frequency relative to vertex spacing, so the deviation is
    // small — measured: even = 0.0 (bit-identical), odd max ≈ 0.018 on a
    // chunk whose own tint spread is 0.13; asserted at 0.05 (≈3× headroom,
    // still far below the spread a vertex-scale tint field would show).
    let f = temperate_field();
    let parent = QuadNode {
        face: CubeFace::PosX,
        level: 4,
        i: 5,
        j: 9,
    };
    let child = parent.children()[0]; // low-u/low-v quadrant
    let res = DEFAULT_RESOLUTION;
    let n = (res + 1) as usize;
    let p = build_chunk_view(&f, parent, res, false, SurfaceView::Biome);
    let c = build_chunk_view(&f, child, res, false, SurfaceView::Biome);

    // Coverage guard: the probed chunk must actually span tint variation,
    // or the agreement asserts are vacuous.
    let mut spread = 0.0_f32;
    for k in 0..3 {
        let lo = c.colors.iter().map(|v| v[k]).fold(f32::MAX, f32::min);
        let hi = c.colors.iter().map(|v| v[k]).fold(f32::MIN, f32::max);
        spread = spread.max(hi - lo);
    }
    assert!(
        spread > 0.05,
        "probe chunk shows no tint variation ({spread}) — re-site it"
    );

    let mut max_even = 0.0_f32;
    let mut max_odd = 0.0_f32;
    let pc = |a: usize, b: usize| p.colors[b * n + a];
    for b in 0..=res as usize {
        for a in 0..=res as usize {
            let cc = c.colors[b * n + a];
            let expected = match (a % 2, b % 2) {
                (0, 0) => pc(a / 2, b / 2),
                (1, 0) => avg2(pc(a / 2, b / 2), pc(a / 2 + 1, b / 2)),
                (0, 1) => avg2(pc(a / 2, b / 2), pc(a / 2, b / 2 + 1)),
                _ => avg4(
                    pc(a / 2, b / 2),
                    pc(a / 2 + 1, b / 2),
                    pc(a / 2, b / 2 + 1),
                    pc(a / 2 + 1, b / 2 + 1),
                ),
            };
            let d = (0..3)
                .map(|k| (cc[k] - expected[k]).abs())
                .fold(0.0, f32::max);
            if a % 2 == 0 && b % 2 == 0 {
                max_even = max_even.max(d);
            } else {
                max_odd = max_odd.max(d);
            }
        }
    }
    // Even (coincident-direction) vertices: identical up to the uv float
    // path (the parent lerps its own rect).
    assert!(
        max_even < 1e-4,
        "coincident LOD vertices disagree on tint: {max_even}"
    );
    // Odd vertices vs the parent's on-screen interpolation: the level-pop
    // bound. Calibrated: measured max recorded below; a tint field varying
    // at vertex scale (the claim's failure mode) would push this toward the
    // chunk's own spread (>0.05).
    assert!(
        max_odd < 0.05,
        "LOD tint deviation at odd vertices too large: {max_odd}"
    );
}

/// WI 873: the LOD tint-agreement contract holds *over an ejecta ray
/// system* — the highest-angular-frequency biome input. Self-siting: scan
/// level-4 nodes on the (airless) default body for one whose chunk actually
/// contains strong ejecta, then run the same even/odd analysis and bounds
/// as [`lod_vertex_colors_agree_across_levels`]. This is the check that ray
/// frequency content stays legible under vertex sampling; if tuning ever
/// pushes it over, widen the streak core / lower ray counts / soften the
/// ejecta band — not the bound. (Calibration at authoring: even = 0.0
/// bit-identical; odd ≈ 0.025 after the WI 873 tune — the first-cut
/// 6–12-ray, 0.15-core shape measured 0.18 here and was retuned.)
#[test]
fn lod_vertex_colors_agree_over_ejecta_rays() {
    let f = field();
    let res = DEFAULT_RESOLUTION;
    let n = (res + 1) as usize;
    let mut sited = None;
    let mut best = 0.0_f64;
    for face in CubeFace::ALL {
        for i in 0..16 {
            for j in 0..16 {
                let node = QuadNode {
                    face,
                    level: 4,
                    i,
                    j,
                };
                let (u0, u1, v0, v1) = node.uv_rect();
                // Peak ejecta over the node's centre + quarter points.
                let peak = [
                    (0.5, 0.5),
                    (0.25, 0.25),
                    (0.75, 0.25),
                    (0.25, 0.75),
                    (0.75, 0.75),
                ]
                .iter()
                .map(|&(a, b)| f.ejecta(direction(face, u0 + a * (u1 - u0), v0 + b * (v1 - v0))))
                .fold(0.0, f64::max);
                if peak > best {
                    best = peak;
                    sited = Some(node);
                }
            }
        }
    }
    let parent = sited.expect("no level-4 node sees ejecta — re-seed the probe");
    assert!(
        best > 0.35,
        "strongest sited ejecta is only {best} — re-seed the probe"
    );
    // The child quadrant that sees the rays strongest.
    let child = *parent
        .children()
        .iter()
        .max_by(|a, b| {
            let peak = |q: &QuadNode| {
                let (u0, u1, v0, v1) = q.uv_rect();
                f.ejecta(direction(q.face, 0.5 * (u0 + u1), 0.5 * (v0 + v1)))
            };
            peak(a).total_cmp(&peak(b))
        })
        .unwrap();
    let p = build_chunk_view(&f, parent, res, false, SurfaceView::Biome);
    let c = build_chunk_view(&f, child, res, false, SurfaceView::Biome);
    let pc = |a: usize, b: usize| {
        let (ci, cj) = (child.i as usize % 2, child.j as usize % 2);
        p.colors[(b / 2 + cj * (res as usize / 2)) * n + (a / 2 + ci * (res as usize / 2))]
    };
    let mut max_even = 0.0_f32;
    let mut max_odd = 0.0_f32;
    for b in 0..=res as usize {
        for a in 0..=res as usize {
            let cc = c.colors[b * n + a];
            let expected = match (a % 2, b % 2) {
                (0, 0) => pc(a, b),
                (1, 0) => avg2(pc(a, b), pc(a + 2, b)),
                (0, 1) => avg2(pc(a, b), pc(a, b + 2)),
                _ => avg4(pc(a, b), pc(a + 2, b), pc(a, b + 2), pc(a + 2, b + 2)),
            };
            let d = (0..3)
                .map(|k| (cc[k] - expected[k]).abs())
                .fold(0.0, f32::max);
            if a % 2 == 0 && b % 2 == 0 {
                max_even = max_even.max(d);
            } else {
                max_odd = max_odd.max(d);
            }
        }
    }
    // The sited chunk must also carry its ray system(s) for the shader
    // (WI 873 gate iteration): the strongest-halo chunk overlaps at least
    // one young crater by construction.
    assert!(
        c.ejecta.1 >= 1 && c.ejecta.1 <= c.ejecta.0.len(),
        "sited chunk gathered no ejecta systems"
    );
    assert!(
        max_even < 1e-4,
        "coincident LOD vertices disagree over rays: {max_even}"
    );
    assert!(
        max_odd < 0.05,
        "LOD tint deviation over rays too large: {max_odd}"
    );
}

fn avg2(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    std::array::from_fn(|k| 0.5 * (a[k] + b[k]))
}

fn avg4(a: [f32; 4], b: [f32; 4], c: [f32; 4], d: [f32; 4]) -> [f32; 4] {
    std::array::from_fn(|k| 0.25 * (a[k] + b[k] + c[k] + d[k]))
}

#[test]
fn spherify_returns_unit_directions() {
    for face in CubeFace::ALL {
        for &(u, v) in &[(-1.0, -1.0), (0.0, 0.0), (1.0, 1.0), (0.3, -0.7)] {
            let d = direction(face, u, v);
            assert!((d.length() - 1.0).abs() < 1e-12, "not unit: {d:?}");
        }
    }
}

#[test]
fn faces_cover_all_octants() {
    // Every face-centre points along its own axis; together the six span the
    // sphere (one direction per axis sign).
    let centers: Vec<DVec3> = CubeFace::ALL
        .iter()
        .map(|&f| direction(f, 0.0, 0.0))
        .collect();
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        assert!(centers.iter().any(|c| c.dot(axis) > 0.99));
        assert!(centers.iter().any(|c| c.dot(axis) < -0.99));
    }
}

#[test]
fn cross_face_edges_are_continuous() {
    // The +X/+Z shared edge: +X at v=1 and +Z at u=1 must map to the same
    // locus for a matching parameter t (no parameterization seam).
    for k in 0..=10 {
        let t = -1.0 + 2.0 * k as f64 / 10.0;
        let a = direction(CubeFace::PosX, t, 1.0);
        let b = direction(CubeFace::PosZ, 1.0, t);
        assert!((a - b).length() < 1e-12, "seam at t={t}: {a:?} vs {b:?}");
    }
}

#[test]
fn child_nodes_tile_the_parent() {
    let parent = QuadNode::root(CubeFace::PosZ);
    let (pu0, pu1, pv0, pv1) = parent.uv_rect();
    for child in parent.children() {
        let (cu0, cu1, cv0, cv1) = child.uv_rect();
        assert!(cu0 >= pu0 - 1e-12 && cu1 <= pu1 + 1e-12);
        assert!(cv0 >= pv0 - 1e-12 && cv1 <= pv1 + 1e-12);
    }
    // The four children exactly partition the parent's area (each is a quarter).
    let child = parent.children()[0];
    let (cu0, cu1, _, _) = child.uv_rect();
    assert!(((cu1 - cu0) - (pu1 - pu0) / 2.0).abs() < 1e-12);
}

#[test]
fn node_containment_and_overlap() {
    let parent = QuadNode {
        face: CubeFace::PosZ,
        level: 2,
        i: 1,
        j: 2,
    };
    // A node contains itself and each of its descendants.
    assert!(parent.contains(parent));
    for child in parent.children() {
        assert!(parent.contains(child), "parent must contain its child");
        assert!(child.overlaps(parent) && parent.overlaps(child));
        // The child does not contain the parent (finer can't cover coarser).
        assert!(!child.contains(parent));
    }
    // A grandchild is still contained.
    let grandchild = parent.children()[3].children()[0];
    assert!(parent.contains(grandchild));
    // Different face never overlaps.
    let other_face = QuadNode {
        face: CubeFace::NegZ,
        level: 2,
        i: 1,
        j: 2,
    };
    assert!(!parent.overlaps(other_face));
    // A sibling (same level, different index) does not overlap.
    let sibling = QuadNode {
        face: CubeFace::PosZ,
        level: 2,
        i: 0,
        j: 2,
    };
    assert!(!parent.overlaps(sibling));
}

#[test]
fn chunk_build_is_deterministic() {
    let f = field();
    let node = QuadNode {
        face: CubeFace::PosY,
        level: 3,
        i: 2,
        j: 5,
    };
    let a = build_chunk(&f, node, 8);
    let b = build_chunk(&f, node, 8);
    assert_eq!(a.positions, b.positions);
    assert_eq!(a.normals, b.normals);
    assert_eq!(a.morph_targets, b.morph_targets);
    assert_eq!(a.indices, b.indices);
    assert_eq!(a.center, b.center);
}

#[test]
fn morph_ramp_sits_in_the_quiet_zone_between_transitions() {
    // WI 783: the ramp must complete before the nearest coarser-neighbour boundary
    // (`end`) and not start until past the farthest finer-neighbour boundary of this
    // level (`start`), so a chunk is fully morphed against a coarser neighbour and
    // un-morphed against a finer one. Verify the ramp is well-formed (start < end) at
    // every non-root level and that the anchors match the geometric definition.
    for level in 1..18u32 {
        let (start, end) = morph_range(level, R);
        let (start, end) = (start as f64, end as f64);
        assert!(
            start < end,
            "level {level}: start ({start}) precedes end ({end})"
        );
        let expect_start = (SPLIT_RANGE_FACTOR + EDGE_OFFSET_FACTOR) * max_edge_len(level, R);
        let expect_end = (SPLIT_RANGE_FACTOR - EDGE_OFFSET_FACTOR) * min_edge_len(level - 1, R);
        assert!(
            (start - expect_start).abs() < 1.0,
            "level {level}: start anchor"
        );
        assert!((end - expect_end).abs() < 1.0, "level {level}: end anchor");
    }
    // Level 0 never morphs: the range is beyond any real distance, so factor is 0.
    let (s0, e0) = morph_range(0, R);
    assert!(
        s0 < e0 && s0 as f64 > 1.0e9,
        "root is effectively un-morphed"
    );
}

#[test]
fn max_and_min_edge_len_bracket_the_face() {
    // min = face-corner node; max in the last column/row. Both bracket every node.
    for level in 1..7u32 {
        let side = 1u32 << level;
        let (mn, mx) = (min_edge_len(level, R), max_edge_len(level, R));
        for i in 0..side {
            for j in 0..side {
                let e = QuadNode {
                    face: CubeFace::PosZ,
                    level,
                    i,
                    j,
                }
                .edge_len(R);
                assert!(
                    e >= mn - 1.0 && e <= mx + 1.0,
                    "edge {e} outside [{mn},{mx}]"
                );
            }
        }
    }
}

#[test]
fn nominal_edge_len_matches_a_mid_face_node() {
    for level in 0..6u32 {
        let e = nominal_edge_len(level, R);
        assert!(e > 0.0 && e.is_finite());
        // Coarser levels have longer edges.
        if level > 0 {
            assert!(e < nominal_edge_len(level - 1, R));
        }
    }
}

#[test]
fn morph_targets_are_the_parent_grid_interpolation() {
    // Even/even vertices morph to themselves (they coincide with parent samples);
    // odd vertices morph to the average of their even neighbours (the coarse
    // chord). On a sphere that average sits below the surface, so an odd vertex
    // actually moves inward under morph.
    let f = field();
    let node = QuadNode {
        face: CubeFace::PosX,
        level: 3,
        i: 3,
        j: 2,
    };
    let res = 8u32;
    let m = build_chunk(&f, node, res);
    assert_eq!(m.morph_targets.len(), m.positions.len());
    let gi = |a: u32, b: u32| (b * (res + 1) + a) as usize;
    let pos = |a: u32, b: u32| Vec3::from_array(m.positions[gi(a, b)]).as_dvec3();
    let tgt = |a: u32, b: u32| Vec3::from_array(m.morph_targets[gi(a, b)]).as_dvec3();
    let mut moved = false;
    for b in 0..=res {
        for a in 0..=res {
            let expected = match (a & 1, b & 1) {
                (0, 0) => pos(a, b),
                (1, 0) => 0.5 * (pos(a - 1, b) + pos(a + 1, b)),
                (0, 1) => 0.5 * (pos(a, b - 1) + pos(a, b + 1)),
                _ => {
                    0.25 * (pos(a - 1, b - 1)
                        + pos(a + 1, b - 1)
                        + pos(a - 1, b + 1)
                        + pos(a + 1, b + 1))
                }
            };
            assert!(
                (tgt(a, b) - expected).length() < 0.5,
                "morph target ({a},{b}) off parent-grid interpolation"
            );
            if (a & 1, b & 1) == (0, 0) {
                assert_eq!(m.morph_targets[gi(a, b)], m.positions[gi(a, b)]);
            } else if (tgt(a, b) - pos(a, b)).length() > 1.0 {
                moved = true;
            }
        }
    }
    assert!(
        moved,
        "odd vertices should morph away from the true surface"
    );
}

#[test]
fn fully_morphed_child_edge_matches_the_parent_edge() {
    // The seam-matching property: a child chunk fully morphed to its parent grid
    // reproduces the parent's rendered edge exactly, so at a LOD boundary the
    // fine (fully-morphed) edge coincides with the coarse neighbour — no step.
    let f = field();
    let parent = QuadNode {
        face: CubeFace::PosZ,
        level: 3,
        i: 2,
        j: 5,
    };
    let child = parent.children()[0]; // shares the parent's u0/v0 corner + edges
    let res = 8u32;
    let p = build_chunk(&f, parent, res);
    let c = build_chunk(&f, child, res);
    let gi = |a: u32, b: u32| (b * (res + 1) + a) as usize;
    // World point of a parent surface vertex on its b=0 edge.
    let parent_edge = |ci: u32| p.center + Vec3::from_array(p.positions[gi(ci, 0)]).as_dvec3();
    // World point of the child's fully-morphed b=0 edge vertex.
    let child_morphed = |a: u32| c.center + Vec3::from_array(c.morph_targets[gi(a, 0)]).as_dvec3();
    for a in 0..=res {
        let expected = if a & 1 == 0 {
            parent_edge(a / 2)
        } else {
            0.5 * (parent_edge((a - 1) / 2) + parent_edge(a.div_ceil(2)))
        };
        assert!(
            (child_morphed(a) - expected).length() < 1.0,
            "child morphed edge vertex {a} does not lie on the parent edge"
        );
    }
}

#[test]
fn lod_independent_shared_vertices_are_bit_identical() {
    // A coarse node's corner direction equals the same corner of one of its
    // children; the field is a pure function of direction, so the world point
    // at that shared direction must be bit-identical whichever LOD produced it.
    let f = field();
    let parent = QuadNode {
        face: CubeFace::NegX,
        level: 2,
        i: 1,
        j: 1,
    };
    let child = parent.children()[0]; // shares the parent's u0v0 corner
    let pc = parent.corner_dirs()[0];
    let cc = child.corner_dirs()[0];
    assert_eq!(pc, cc, "shared corner directions must be identical");
    let wp = pc * (f.radius() + f.elevation(pc));
    let wc = cc * (f.radius() + f.elevation(cc));
    assert_eq!(wp, wc, "shared-direction world point must be bit-identical");
}

#[test]
fn skirt_covers_the_coarse_neighbour_gap() {
    // A coarse node's skirt must be deep enough to cover the worst deviation of
    // the true surface from the straight line between its edge endpoints — the
    // gap its own coarseness can create against a finer neighbour.
    let f = field();
    let coarse = QuadNode {
        face: CubeFace::PosZ,
        level: 3,
        i: 3,
        j: 4,
    };
    let skirt_depth = skirt_depth_for(chunk_relief(&f, coarse, 24), coarse.edge_len(R), R);
    // Sample the surface along one edge; measure max radial dip below the chord
    // between the edge endpoints (a fine neighbour would resolve this dip).
    let (u0, u1, v0, _v1) = coarse.uv_rect();
    let p0 = {
        let d = direction(coarse.face, u0, v0);
        d * (R + f.elevation(d))
    };
    let p1 = {
        let d = direction(coarse.face, u1, v0);
        d * (R + f.elevation(d))
    };
    let mut max_dip = 0.0f64;
    for k in 1..32 {
        let t = k as f64 / 32.0;
        let uu = u0 + (u1 - u0) * t;
        let d = direction(coarse.face, uu, v0);
        let surf = d * (R + f.elevation(d));
        let chord = p0.lerp(p1, t);
        // Radial (below-chord) component of the deviation.
        let dip = (chord.length() - surf.length()).max(0.0);
        max_dip = max_dip.max(dip);
    }
    assert!(
        skirt_depth >= max_dip,
        "skirt {skirt_depth} must cover edge dip {max_dip}"
    );
}

#[test]
fn skirt_covers_a_coarser_neighbours_curvature_sagitta() {
    // On a large body the dominant LOD seam is curvature, not relief: a coarse
    // neighbour renders a shared edge as a chord that sinks below the sphere by
    // its sagitta, so the FINE chunk (edge on the true surface) must reach down
    // past that chord. A relief-only skirt (WI 773) misses this and cracks open
    // into the concentric "cliffs" of WI 779. Verify the fine chunk's skirt
    // covers the sagitta of a one-level-coarser neighbour (twice the edge span).
    let radius = 730_000.0;
    let f = SurfaceField::new(7, radius);
    let fine = QuadNode {
        face: CubeFace::PosZ,
        level: 6,
        i: 20,
        j: 20,
    };
    let edge_len = fine.edge_len(radius);
    let relief = chunk_relief(&f, fine, DEFAULT_RESOLUTION);
    let depth = skirt_depth_for(relief, edge_len, radius);
    let coarse_sagitta = edge_sagitta(2.0 * edge_len, radius);
    assert!(
        depth >= coarse_sagitta,
        "skirt {depth} must cover coarse-neighbour sagitta {coarse_sagitta}"
    );
    // And the term is negligible at max LOD (tiny edges near the surface) so it
    // cannot revive the WI 773 waffle: a metre-scale edge yields a sub-metre
    // curvature contribution.
    assert!(
        edge_sagitta(4.0, radius) < 0.01,
        "curvature term must vanish for tiny edges (no WI 773 waffle regression)"
    );
}

#[test]
fn skirt_vertices_inherit_border_normal_and_uv() {
    // WI 786: each skirt (dropped-ring) vertex takes its border vertex's normal + UV,
    // so an exposed wall shades like the surface (not a dark inward `-radial` band).
    let f = field();
    let node = QuadNode {
        face: CubeFace::PosZ,
        level: 4,
        i: 5,
        j: 6,
    };
    let res = 8u32; // even (build_chunk forces even; already even here)
    let m = build_chunk(&f, node, res);
    let n = res + 1;
    let vert_count = (n * n) as usize;
    let grid_idx = |a: u32, b: u32| (b * n + a) as usize;
    // Rebuild the border ring in add_skirt's order (bottom → right → top → left).
    let mut ring: Vec<usize> = Vec::new();
    for a in 0..=res {
        ring.push(grid_idx(a, 0));
    }
    for b in 1..=res {
        ring.push(grid_idx(res, b));
    }
    for a in (0..res).rev() {
        ring.push(grid_idx(a, res));
    }
    for b in (1..res).rev() {
        ring.push(grid_idx(0, b));
    }
    assert_eq!(
        m.normals.len(),
        vert_count + ring.len(),
        "grid + one skirt vertex per ring vertex"
    );
    for (k, &gi) in ring.iter().enumerate() {
        let sk = vert_count + k;
        assert_eq!(m.normals[sk], m.normals[gi], "skirt normal inherits border");
        assert_eq!(m.uvs[sk], m.uvs[gi], "skirt uv inherits border");
        // Sanity: border normals point outward (not the old inward `-dir`).
        let dir = direction(
            node.face,
            {
                let (u0, u1, _, _) = node.uv_rect();
                u0 + (u1 - u0) * (gi as u32 % n) as f64 / res as f64
            },
            {
                let (_, _, v0, v1) = node.uv_rect();
                v0 + (v1 - v0) * (gi as u32 / n) as f64 / res as f64
            },
        );
        let normal = Vec3::from_array(m.normals[sk]).as_dvec3();
        assert!(
            normal.dot(dir) > 0.0,
            "skirt normal faces outward like the surface"
        );
    }
}

#[test]
fn chunk_has_no_degenerate_triangles_and_finite_verts() {
    let f = field();
    let node = QuadNode {
        face: CubeFace::PosX,
        level: 4,
        i: 3,
        j: 7,
    };
    let m = build_chunk(&f, node, 12);
    assert!(m.center.is_finite());
    for p in &m.positions {
        assert!(p.iter().all(|c| c.is_finite()));
    }
    for n in &m.normals {
        let v = Vec3::from_array(*n);
        assert!((v.length() - 1.0).abs() < 1e-3, "normal not unit: {v:?}");
    }
    assert_eq!(m.indices.len() % 3, 0);
    for tri in m.indices.chunks(3) {
        let a = Vec3::from_array(m.positions[tri[0] as usize]);
        let b = Vec3::from_array(m.positions[tri[1] as usize]);
        let c = Vec3::from_array(m.positions[tri[2] as usize]);
        let area2 = (b - a).cross(c - a).length();
        assert!(area2 > 0.0, "degenerate triangle: {a:?} {b:?} {c:?}");
    }
}

#[test]
fn positions_are_small_relative_to_center() {
    // Node-centre-relative positions stay f32-safe even at planetary radius.
    let f = SurfaceField::new(9, 6_360_000.0);
    let node = QuadNode {
        face: CubeFace::NegY,
        level: 10,
        i: 200,
        j: 511,
    };
    let m = build_chunk(&f, node, 16);
    for p in &m.positions {
        let mag = Vec3::from_array(*p).length();
        assert!(mag < 1.0e5, "position too large for f32 precision: {mag}");
    }
}

#[test]
fn split_near_camera_true_far_camera_false() {
    let f = field();
    let root = QuadNode::root(CubeFace::PosX);
    // Camera hovering just above the node centre → split.
    let near = root.center_dir() * (R + 1_000.0);
    assert!(should_split(&f, root, near, DEFAULT_MAX_LEVEL));
    // Camera far out in orbit → keep (root).
    let far = root.center_dir() * (R * 20.0);
    assert!(!should_split(&f, root, far, DEFAULT_MAX_LEVEL));
    // At the max level, never split.
    let leaf = QuadNode {
        face: CubeFace::PosX,
        level: 2,
        i: 1,
        j: 1,
    };
    assert!(!should_split(&f, leaf, leaf.center_dir() * (R + 1.0), 2));
}

#[test]
fn weld_factor_forces_edges_and_fades_over_the_band() {
    let res = 24u32;
    // No masks: the distance factor passes through untouched.
    assert_eq!(weld_factor(0.37, 5, 7, res, 0, 0), 0.37);
    // A coarser edge (bit 0 = v0, b = 0) forces its boundary vertices to 1
    // regardless of the distance factor, fading out over the band.
    assert_eq!(weld_factor(0.37, 5, 0, res, 1, 0), 1.0);
    let mid = weld_factor(0.0, 5, 3, res, 1, 0);
    assert!(mid > 0.0 && mid < 1.0, "inside the band: partial ({mid})");
    assert_eq!(
        weld_factor(0.37, 5, WELD_BAND_ROWS as u32 + 1, res, 1, 0),
        0.37,
        "beyond the band: untouched"
    );
    // A finer edge forces to 0 on the boundary.
    assert_eq!(weld_factor(0.83, 5, 0, res, 0, 1), 0.0);
    // Coarser wins where both constrain the same vertex.
    assert_eq!(weld_factor(0.5, 0, 0, res, 0b1000, 0b0001), 1.0);
}

#[test]
fn weld_corner_profile_matches_the_edge_profile_on_a_shared_edge() {
    // The cross-chunk consistency property behind the corner bits: for vertices
    // on the v0 edge (b = 0), a chunk whose u0 edge (bit 3) is flagged and its
    // same-level neighbour whose only knowledge is the diagonal corner c00
    // (bit 4) must compute identical factors — otherwise the weld would break
    // the shared edge it exists to protect.
    let res = 24u32;
    for a in 0..=res {
        let via_edge = weld_factor(0.42, a, 0, res, 0b0000_1000, 0);
        let via_corner = weld_factor(0.42, a, 0, res, 0b0001_0000, 0);
        assert!(
            (via_edge - via_corner).abs() < 1e-12,
            "a={a}: edge profile {via_edge} != corner profile {via_corner}"
        );
    }
}

#[test]
fn atmosphere_params_airless_is_none_atmo_maps_radius() {
    // Earth-like (has atmosphere) → Some with bottom_radius = body radius.
    let earth = BodyAsset::earthlike();
    let p = AtmosphereParams::from_asset(&earth).expect("earthlike has atmosphere");
    assert_eq!(p.bottom_radius, earth.radius as f32);
    assert!(p.top_radius > p.bottom_radius);
    let h = earth.fluid_medium.atmosphere_scale_height;
    assert_eq!(p.scale_height, h as f32);
    assert!(
        ((p.top_radius - p.bottom_radius) as f64 - ATMO_TOP_SCALE_HEIGHTS * h).abs() <= 1.0,
        "the shell is {} m, not 12 scale heights of {h} m",
        p.top_radius - p.bottom_radius
    );
    // An airless body → None.
    let mut airless = BodyAsset::earthlike();
    airless.fluid_medium.atmosphere_surface_density = 0.0;
    assert!(AtmosphereParams::from_asset(&airless).is_none());
}

#[test]
fn atmosphere_params_from_a_medium_follow_the_body_rule() {
    use crate::fluid::FluidMedium;
    let m = FluidMedium::EARTHLIKE;
    let p = AtmosphereParams::from_medium(6_360_000.0, &m).expect("earthlike has atmosphere");
    assert_eq!(p.bottom_radius, 6_360_000.0);
    assert_eq!(p.scale_height, m.atmosphere_scale_height as f32);
    let shell = (p.top_radius - p.bottom_radius) as f64;
    assert!(
        (shell - ATMO_TOP_SCALE_HEIGHTS * m.atmosphere_scale_height).abs() <= 1.0,
        "the shell is {shell} m, not 12 scale heights of {} m",
        m.atmosphere_scale_height
    );
    assert_eq!(
        p.ground_albedo,
        [0.10, 0.20, 0.40],
        "an ocean body's albedo"
    );
    assert!(AtmosphereParams::from_medium(6_360_000.0, &FluidMedium::VACUUM).is_none());
}
