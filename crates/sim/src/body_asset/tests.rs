use super::*;

/// Relative-tolerance float comparison for round-trip assertions (serde_json
/// is not guaranteed bit-identical for all f64; assert structure + tolerance).
fn approx(a: f64, b: f64) {
    let scale = a.abs().max(b.abs()).max(1.0);
    assert!(
        (a - b).abs() <= 1e-9 * scale,
        "expected {a} ≈ {b} (rel 1e-9)"
    );
}

fn assert_medium_approx(a: &FluidMedium, b: &FluidMedium) {
    approx(a.atmosphere_surface_density, b.atmosphere_surface_density);
    approx(a.atmosphere_surface_pressure, b.atmosphere_surface_pressure);
    approx(a.atmosphere_scale_height, b.atmosphere_scale_height);
    approx(a.ocean_surface_density, b.ocean_surface_density);
    approx(a.ocean_surface_pressure, b.ocean_surface_pressure);
    approx(a.ocean_density_gradient, b.ocean_density_gradient);
    approx(a.gravity, b.gravity);
    approx(a.atmosphere_temperature, b.atmosphere_temperature);
    approx(a.ocean_temperature, b.ocean_temperature);
}

#[test]
fn earthlike_asset_reproduces_the_central_body_constant() {
    // Characterization test (designreview R6): the Earth-like asset's derived
    // central body must match the canonical constant field-for-field.
    let cb = BodyAsset::earthlike().central_body();
    assert_eq!(cb.mu, CentralBody::EARTHLIKE.mu);
    assert_eq!(cb.radius, CentralBody::EARTHLIKE.radius);
}

#[test]
fn earthlike_asset_reproduces_the_fluid_medium_constant() {
    assert_eq!(
        BodyAsset::earthlike().fluid_medium(),
        FluidMedium::EARTHLIKE
    );
}

#[test]
fn asset_carries_no_placement_only_intrinsics() {
    // The type has no parent/orbit/soi fields — a compile-time guarantee of the
    // asset ⊕ placement split. This test documents the intent and exercises the
    // intrinsic accessors.
    let a = BodyAsset::earthlike();
    assert_eq!(a.central_body().mu, a.mu);
    assert_eq!(a.central_body().radius, a.radius);
}

#[test]
fn body_asset_serde_round_trips_within_tolerance() {
    let asset = BodyAsset::earthlike();
    let json = serde_json::to_string(&asset).unwrap();
    let back: BodyAsset = serde_json::from_str(&json).unwrap();
    assert_eq!(back.id, asset.id);
    assert_eq!(back.name, asset.name);
    approx(back.mu, asset.mu);
    approx(back.radius, asset.radius);
    approx(
        back.rotation.sidereal_period,
        asset.rotation.sidereal_period,
    );
    assert_eq!(back.rotation.axis, asset.rotation.axis);
    assert_medium_approx(&back.fluid_medium, &asset.fluid_medium);
    assert_eq!(back.surface.seed, asset.surface.seed);
}

#[test]
fn non_rotating_sentinel_is_zero_period_not_infinity() {
    // JSON cannot represent infinities; a non-rotating body must round-trip.
    let json = serde_json::to_string(&Rotation::NONE).unwrap();
    let back: Rotation = serde_json::from_str(&json).unwrap();
    assert_eq!(back.sidereal_period, 0.0);
}

#[test]
fn reserved_recipe_and_render_areas_default_when_absent() {
    // A document without the reserved areas still loads (forward extensibility
    // for WI 763/764): only `seed` is required in the recipe.
    let minimal = r#"{
            "id": "m", "name": "Minimal", "mu": 1.0, "radius": 2.0,
            "rotation": { "axis": [0.0, 0.0, 1.0], "sidereal_period": 0.0 },
            "fluid_medium": {
                "atmosphere_surface_density": 0.0, "atmosphere_surface_pressure": 0.0,
                "atmosphere_scale_height": 1.0, "ocean_surface_density": 0.0,
                "ocean_surface_pressure": 0.0, "ocean_density_gradient": 0.0, "gravity": 0.0
            },
            "surface": { "seed": 42 }
        }"#;
    let back: BodyAsset = serde_json::from_str(minimal).unwrap();
    assert_eq!(back.surface.seed, 42);
    assert!(back.surface.layers.is_empty(), "absent stack ⇒ empty");
    assert!(back.render.is_null());
}

/// WI 892: the one consumer contract — `params_of` returns the first
/// **enabled** layer of the type; disabled layers read as absent, an
/// absent type means `Null` (the lenient readers' defaults).
#[test]
fn params_of_is_first_enabled_of_type() {
    use serde_json::json;
    let mut s = SurfaceRecipe::from_seed(1);
    assert!(s.params_of(SurfaceLayerType::Crater).is_null(), "empty");
    s.layers = vec![
        SurfaceLayer {
            id: "dead".into(),
            layer_type: SurfaceLayerType::Crater,
            enabled: false,
            params: json!({"density": 9.0}),
        },
        SurfaceLayer::well_known(SurfaceLayerType::Crater, json!({"density": 2.0})),
        SurfaceLayer {
            id: "later".into(),
            layer_type: SurfaceLayerType::Crater,
            enabled: true,
            params: json!({"density": 3.0}),
        },
    ];
    assert_eq!(
        s.params_of(SurfaceLayerType::Crater)["density"].as_f64(),
        Some(2.0),
        "first ENABLED of type wins; disabled skipped"
    );
    assert!(
        s.params_of(SurfaceLayerType::Material).is_null(),
        "absent type ⇒ Null"
    );
}
