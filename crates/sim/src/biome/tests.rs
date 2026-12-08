use super::*;

fn neutral() -> ClimateSample {
    ClimateSample {
        temperature: 288.0,
        moisture: 0.5,
        elevation: 0.1,
        slope: 0.0,
        latitude: 0.3,
        albedo: 0.5,
        roughness: 0.5,
        bowl: 0.0,
        ejecta: 0.0,
    }
}

#[test]
fn band_kernel_is_bounded_smooth_and_any_is_one() {
    let b = Band {
        lo: 10.0,
        hi: 20.0,
        ramp: 2.0,
    };
    let mut prev = b.kernel(0.0);
    for i in 1..=3000 {
        let x = i as f64 * 0.01; // 0 → 30 in steps of 0.01
        let k = b.kernel(x);
        assert!((0.0..=1.0).contains(&k));
        // Smooth: a step of 0.01 over a ramp of 2.0 moves the kernel < 1%.
        assert!((k - prev).abs() < 0.01, "kernel stepped at x={x}");
        prev = k;
    }
    assert_eq!(b.kernel(9.9), 0.0);
    assert_eq!(b.kernel(15.0), 1.0);
    assert_eq!(b.kernel(20.1), 0.0);
    for x in [-1.0e6, -3.0, 0.0, 0.5, 288.0, 1.0e6] {
        assert_eq!(Band::ANY.kernel(x), 1.0);
    }
}

#[test]
fn tables_are_valid() {
    for family in [BiomeFamily::Atmospheric, BiomeFamily::Airless] {
        let table = biome_table(family);
        assert!(
            table.len() >= BIOME_BLEND_K && table.len() <= 16,
            "table size out of range"
        );
        let mut floored = 0;
        for row in table {
            assert!(!row.name.is_empty());
            for b in &row.bands {
                assert!(b.lo < b.hi, "{}: malformed band", row.name);
                assert!(b.ramp > 0.0, "{}: non-positive ramp", row.name);
            }
            assert!(
                row.material.friction.is_finite() && (0.0..=2.0).contains(&row.material.friction),
                "{}: friction out of range",
                row.name
            );
            assert!(
                row.material.rolling_resistance.is_finite()
                    && row.material.rolling_resistance >= 0.0,
                "{}: rolling resistance out of range",
                row.name
            );
            for c in row.tint {
                assert!((0.0..=1.0).contains(&c), "{}: tint out of range", row.name);
            }
            assert!(row.floor >= 0.0);
            assert!(row.gain > 0.0, "{}: non-positive gain", row.name);
            if row.floor > 0.0 {
                floored += 1;
                // The floor row must be reachable everywhere it matters:
                // its own kernels may close, but the floor is unconditional.
            }
        }
        assert!(
            floored >= 1,
            "{family:?}: a fallback row with a positive floor is required (zero-sum guard)"
        );
        // The existing three named materials survive as row values.
        let has = |m: SurfaceMaterial| table.iter().any(|r| r.material == m);
        assert!(has(SurfaceMaterial::BEDROCK), "{family:?}: bedrock row");
        assert!(has(SurfaceMaterial::ICE), "{family:?}: ice row");
    }
    assert!(AIRLESS_BIOMES
        .iter()
        .any(|r| r.material == SurfaceMaterial::REGOLITH));
}

/// WI 872: the texture-slot machinery is table-derived and budget-bound.
/// The canonical layer list is exactly the alphabetically-sorted union of
/// both families' `texture_set` names (the KTX2 packer derives the same
/// order by sorting — this test is the cross-repo contract's Rust half);
/// each family's slot list is its table's first-appearance order, fits the
/// two-attribute budget, and maps into the canonical list; anchors are
/// means of in-range tints, so they are in range.
#[test]
fn texture_slots_match_the_tables_and_fit_the_budget() {
    let mut union: Vec<&str> = [BiomeFamily::Atmospheric, BiomeFamily::Airless]
        .iter()
        .flat_map(|&f| biome_table(f).iter().filter_map(|r| r.texture_set))
        .collect();
    union.sort_unstable();
    union.dedup();
    assert_eq!(union, TERRAIN_TEXTURE_LAYERS, "canonical layer list drift");

    for family in [BiomeFamily::Atmospheric, BiomeFamily::Airless] {
        let mut first_appearance: Vec<&str> = Vec::new();
        for row in biome_table(family) {
            if let Some(set) = row.texture_set {
                if !first_appearance.contains(&set) {
                    first_appearance.push(set);
                }
            }
        }
        assert_eq!(
            first_appearance,
            texture_slot_names(family),
            "{family:?}: slot list drift"
        );
        assert!(
            first_appearance.len() <= MAX_TEXTURE_SLOTS,
            "{family:?}: more textured sets than slot budget"
        );
        let layers = slot_layer_indices(family);
        for (slot, name) in texture_slot_names(family).iter().enumerate() {
            assert_eq!(
                TERRAIN_TEXTURE_LAYERS[layers[slot] as usize], *name,
                "{family:?}: slot {slot} layer mapping"
            );
        }
        let anchors = slot_anchor_tints(family);
        for (slot, _) in texture_slot_names(family).iter().enumerate() {
            for c in anchors[slot] {
                assert!((0.0..=1.0).contains(&c), "{family:?}: anchor out of range");
            }
            assert!(
                anchors[slot].iter().any(|&c| c > 0.0),
                "{family:?}: slot {slot} anchor is black (no consuming row?)"
            );
        }
    }
}

/// WI 872: the slot fold is a fixed linear map of the kept weights — the
/// slot sum equals 1 minus the untextured-row weight, and a marine-only
/// blend folds to all-zero slots (the shader's pure-tint case).
#[test]
fn slot_weights_fold_conserves_textured_weight() {
    let sample = ClimateSample {
        temperature: 288.0,
        moisture: 0.6,
        elevation: 0.1,
        slope: 0.005,
        latitude: 0.3,
        albedo: 0.5,
        roughness: 0.5,
        bowl: 0.0,
        ejecta: 0.0,
    };
    for family in [BiomeFamily::Atmospheric, BiomeFamily::Airless] {
        let w = classify(family, &sample);
        let untextured: f64 = w
            .iter()
            .filter(|(row, _)| row.texture_set.is_none())
            .map(|(_, wt)| wt)
            .sum();
        let slot_sum: f32 = w.slot_weights().iter().sum();
        assert!(
            (slot_sum as f64 - (1.0 - untextured)).abs() < 1e-6,
            "{family:?}: slot sum {slot_sum} vs textured weight {}",
            1.0 - untextured
        );
    }
    // Deep ocean: the marine rows dominate and carry no texture.
    let deep = ClimateSample {
        temperature: 290.0,
        moisture: 0.7,
        elevation: -0.5,
        slope: 0.001,
        latitude: 0.1,
        albedo: 0.5,
        roughness: 0.5,
        bowl: 0.0,
        ejecta: 0.0,
    };
    let w = classify(BiomeFamily::Atmospheric, &deep);
    let slot_sum: f32 = w.slot_weights().iter().sum();
    assert!(
        slot_sum < 0.15,
        "deep ocean should be nearly untextured (got {slot_sum})"
    );
}

#[test]
fn classify_returns_normalized_descending_topk() {
    // Sweep a grid of samples (both families) far wider than any climate
    // box: weights are finite, non-negative, ≤ k entries, descending, and
    // sum to 1 — including in "off-grid" corners where only a floor row
    // fires (the zero-sum guard).
    for family in [BiomeFamily::Atmospheric, BiomeFamily::Airless] {
        for t in [80.0, 250.0, 288.0, 320.0, 500.0] {
            for m in [0.0, 0.5, 1.0] {
                for e in [-1.5, -0.05, 0.1, 0.8, 1.5] {
                    for s in [0.0, 0.03, 0.2] {
                        let sample = ClimateSample {
                            temperature: t,
                            moisture: m,
                            elevation: e,
                            slope: s,
                            latitude: 0.4,
                            albedo: 0.5,
                            roughness: 0.5,
                            bowl: 0.0,
                            ejecta: 0.0,
                        };
                        let w = classify(family, &sample);
                        let mut sum = 0.0;
                        let mut prev = f64::INFINITY;
                        let mut n = 0;
                        for (_, wi) in w.iter() {
                            assert!(wi.is_finite() && wi >= 0.0);
                            assert!(wi <= prev, "weights must be descending");
                            prev = wi;
                            sum += wi;
                            n += 1;
                        }
                        assert!((1..=BIOME_BLEND_K).contains(&n));
                        assert!(
                                (sum - 1.0).abs() < 1e-12,
                                "weights must normalize (family {family:?}, T={t}, M={m}, E={e}, S={s}): sum {sum}"
                            );
                    }
                }
            }
        }
    }
}

#[test]
fn classification_matches_the_intended_climate_boxes() {
    // Spot checks that the tables encode the design's taxonomy (dominant
    // biome only — this is the discrete debug view of the tables, not a
    // physical consumer).
    let cases = [
        (
            "ocean",
            ClimateSample {
                elevation: -0.5,
                ..neutral()
            },
        ),
        (
            "beach",
            ClimateSample {
                elevation: 0.005,
                ..neutral()
            },
        ),
        (
            "desert",
            ClimateSample {
                temperature: 310.0,
                moisture: 0.05,
                ..neutral()
            },
        ),
        (
            "forest",
            ClimateSample {
                temperature: 288.0,
                moisture: 0.8,
                ..neutral()
            },
        ),
        (
            "ice cap",
            ClimateSample {
                temperature: 210.0,
                ..neutral()
            },
        ),
        (
            "bedrock",
            ClimateSample {
                slope: 0.2,
                ..neutral()
            },
        ),
        (
            "alpine",
            ClimateSample {
                elevation: 0.95,
                ..neutral()
            },
        ),
    ];
    for (name, sample) in cases {
        let w = classify(BiomeFamily::Atmospheric, &sample);
        assert_eq!(w.dominant().name, name, "sample {sample:?}");
    }
    let cold_trap = ClimateSample {
        temperature: 120.0,
        latitude: 0.97,
        bowl: 0.9,
        ..neutral()
    };
    assert_eq!(
        classify(BiomeFamily::Airless, &cold_trap).dominant().name,
        "cold-trap ice"
    );
    let maria = ClimateSample {
        temperature: 200.0,
        elevation: -0.4,
        albedo: 0.1,
        ..neutral()
    };
    assert_eq!(
        classify(BiomeFamily::Airless, &maria).dominant().name,
        "maria"
    );
}

/// WI 873: a fired ejecta channel classifies "ejecta blanket" dominant on
/// the airless family; zero (or sub-band) ejecta never does; and the
/// atmospheric family is structurally indifferent to the channel (every
/// row "don't care"), so its classifications cannot have changed.
#[test]
fn ejecta_channel_fires_the_blanket_and_atmospheric_rows_ignore_it() {
    let cold = ClimateSample {
        temperature: 200.0,
        ..neutral()
    };
    let rayed = ClimateSample {
        ejecta: 0.8,
        ..cold
    };
    assert_eq!(
        classify(BiomeFamily::Airless, &rayed).dominant().name,
        "ejecta blanket"
    );
    for e in [0.0, 0.1] {
        let faint = ClimateSample { ejecta: e, ..cold };
        assert_ne!(
            classify(BiomeFamily::Airless, &faint).dominant().name,
            "ejecta blanket",
            "sub-band ejecta {e} must not fire the blanket"
        );
    }
    // The ejecta channel is the last in the vector (CHANNELS − 1).
    for row in ATMOSPHERIC_BIOMES {
        let b = row.bands[CHANNELS - 1];
        assert!(
            b.lo <= Band::ANY.lo && b.hi >= Band::ANY.hi,
            "{}: atmospheric rows must be don't-care on ejecta",
            row.name
        );
    }
    // Data intent guard: fresh rays are the brightest airless surface
    // short of ice — brighter than the highlands they overlay.
    let tint_of = |name: &str| {
        AIRLESS_BIOMES
            .iter()
            .find(|r| r.name == name)
            .map(|r| r.tint.iter().sum::<f64>())
            .expect("row present")
    };
    assert!(tint_of("ejecta blanket") > tint_of("bright highlands"));
}

#[test]
fn blended_outputs_stay_in_the_row_hull() {
    for family in [BiomeFamily::Atmospheric, BiomeFamily::Airless] {
        let table = biome_table(family);
        let fmin = table
            .iter()
            .map(|r| r.material.friction)
            .fold(f64::MAX, f64::min);
        let fmax = table
            .iter()
            .map(|r| r.material.friction)
            .fold(f64::MIN, f64::max);
        for e in [-0.8, -0.02, 0.0, 0.3, 0.9] {
            for s in [0.0, 0.03, 0.1] {
                let sample = ClimateSample {
                    elevation: e,
                    slope: s,
                    ..neutral()
                };
                let m = classify(family, &sample).material();
                assert!(
                    m.friction >= fmin - 1e-12 && m.friction <= fmax + 1e-12,
                    "blend must stay in the hull"
                );
                assert!(m.rolling_resistance >= 0.0);
                let tint = classify(family, &sample).tint();
                for c in tint {
                    assert!((0.0..=1.0).contains(&c));
                }
            }
        }
    }
}

#[test]
fn biome_params_parse_leniently_and_clamp() {
    // The CraterParams contract (WI 782/870): absent / null / garbage /
    // partial all yield per-key defaults; recognized keys clamp.
    assert_eq!(
        BiomeParams::from_value(&serde_json::Value::Null),
        BiomeParams::default()
    );
    assert_eq!(
        BiomeParams::from_value(&serde_json::json!("weather")),
        BiomeParams::default()
    );
    assert_eq!(
        BiomeParams::from_value(&serde_json::json!({"bogus": 1, "temperature": "x"})),
        BiomeParams::default()
    );
    assert_eq!(
        BiomeParams::from_value(&serde_json::json!({"temperature": 38.15})),
        BiomeParams {
            temperature: 38.15,
            ..BiomeParams::default()
        }
    );
    assert_eq!(
        BiomeParams::from_value(&serde_json::json!({
            "temperature": 500.0, "moisture": -9.0, "moisture_scale": 99.0
        })),
        BiomeParams {
            temperature: 100.0,
            moisture: -1.0,
            moisture_scale: 4.0,
        }
    );
    // Unknown keys coexist with known ones (the reserved palette selector).
    assert_eq!(
        BiomeParams::from_value(&serde_json::json!({"palette": "lush", "moisture": 0.2})),
        BiomeParams {
            moisture: 0.2,
            ..BiomeParams::default()
        }
    );
}

#[test]
fn body_climate_reads_the_asset_family_rules() {
    use crate::bodygen::{generate, Archetype};
    let moon = BodyClimate::from_asset(&generate(7, Archetype::Moon));
    assert_eq!(moon.family, BiomeFamily::Airless);
    assert_eq!(moon.sea_level, None);

    let rocky = BodyClimate::from_asset(&generate(7, Archetype::RockyPlanet));
    assert_eq!(rocky.family, BiomeFamily::Atmospheric);
    assert_eq!(rocky.sea_level, None);

    let ocean = BodyClimate::from_asset(&generate(7, Archetype::OceanWorld));
    assert_eq!(ocean.family, BiomeFamily::Atmospheric);
    assert_eq!(ocean.sea_level, Some(0.0));
    // bodygen rotates about +Z; the axis must flow through (the polar fix).
    assert_eq!(ocean.axis, DVec3::Z);

    // Degenerate axis falls back to +Z, never NaN.
    let mut broken = generate(7, Archetype::Moon);
    broken.rotation.axis = DVec3::ZERO;
    assert_eq!(BodyClimate::from_asset(&broken).axis, DVec3::Z);
}
