use super::*;
use crate::body_derive;
use crate::content;
use crate::orbit::Orbit;
use crate::system::{StellarCompanion, StellarPrimary};

/// IAU 2012 astronomical unit, metres (exact) — test-side constant; the
/// production relation takes metres directly.
const AU_M: f64 = 1.495978707e11;

/// An authored circular-ish orbit literal at semi-major axis `a` (never
/// `Orbit::from_state` — element values must be plain data on any
/// digested/asserted path).
fn orbit(a: f64) -> Orbit {
    Orbit {
        mu: 1.327e20,
        semi_major_axis: a,
        eccentricity: 0.0,
        arg_periapsis: 0.0,
        mean_anomaly_at_epoch: 0.0,
        epoch: 0.0,
        sense: 1.0,
    }
}

fn record_body(catalog: &Catalog, id: &str) -> BodyAsset {
    match &catalog.get(id).unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        other => panic!("record `{id}` is not a body recipe: {other:?}"),
    }
}

/// A star-bearing fixture over the embedded canonical catalog: `sol`
/// (L = 1) as primary, earthlike at root (the primary's seat), and the
/// given placements.
fn system_with(bodies: Vec<SystemBody>) -> System {
    let mut all = vec![SystemBody {
        frame: FrameId(0),
        asset_id: "earthlike".to_string(),
        placement: Placement::Root,
    }];
    all.extend(bodies);
    System {
        id: "placed-test".to_string(),
        name: "Placed Test".to_string(),
        bodies: all,
        primary: Some(StellarPrimary {
            star: "sol".to_string(),
            companions: Vec::new(),
        }),
    }
}

fn placed(asset_id: &str, frame: u32, a: f64) -> SystemBody {
    SystemBody {
        frame: FrameId(frame),
        asset_id: asset_id.to_string(),
        placement: Placement::Orbiting {
            parent: FrameId(0),
            orbit: orbit(a),
        },
    }
}

fn embedded_assets(ids: &[&str]) -> Vec<BodyAsset> {
    let catalog = content::embedded_catalog();
    ids.iter().map(|id| record_body(catalog, id)).collect()
}

/// B1: the solar-anchor cross-check — sol (L = 1) at 1 AU lands on the
/// `bodies.ron` Earth anchor (S ≈ 1361 W/m²).
#[test]
fn flux_at_one_au_matches_the_earth_anchor() {
    let s = stellar_flux(1.0, AU_M);
    assert!((s - 1361.2).abs() < 0.5, "S(1 AU) = {s}");
}

/// Star-less identity: no primary ⇒ zero views and a universe
/// field-for-field bit-equal to `System::compile`'s (including the SOI
/// bits — same formula, same inputs).
#[test]
fn star_less_system_compiles_bit_identical_with_no_views() {
    let assets = embedded_assets(&["earthlike", "rocky"]);
    let mut sys = system_with(vec![placed("rocky", 1, AU_M)]);
    sys.primary = None;
    let compiled = compile_system(
        &sys,
        &assets,
        content::embedded_catalog(),
        &StarCatalog::none(),
    )
    .unwrap();
    assert!(compiled.views.is_empty());
    let direct = sys.compile(&assets).unwrap();
    for frame in [FrameId(0), FrameId(1)] {
        let a = compiled.universe.body(frame).unwrap();
        let b = direct.body(frame).unwrap();
        assert_eq!(a.mu.to_bits(), b.mu.to_bits());
        assert_eq!(a.radius.to_bits(), b.radius.to_bits());
        assert_eq!(a.soi_radius.to_bits(), b.soi_radius.to_bits());
        assert_eq!(a.parent, b.parent);
    }
}

/// B1+B3 (the C3 emitter-contract receiving end): a fixed recipe that
/// authors `nominal_insolation` equal to its true placed flux derives
/// placed == intrinsic **bit-identically** — substituting an equal S
/// through the same relations is the identity.
#[test]
fn authored_insolation_equal_to_placed_flux_is_bit_identical() {
    let d = 1.1 * AU_M;
    let s = stellar_flux(1.0, d);
    // `{s:?}` is the shortest round-trip f64 spelling — RON re-parses it
    // to the same bits.
    let pack = format!(
        r#"#![enable(implicit_some)]
            (format: 2, id: "t", version: "1", records: [
                BodyRecipe((
                    id: "emitted",
                    name: "Emitted",
                    mu: 4.0e14,
                    radius: 6.0e6,
                    rotation_period: 90000.0,
                    atmosphere_surface_pressure: 90000.0,
                    nominal_insolation: {s:?},
                    bond_albedo: 0.25,
                    greenhouse_delta_t: 20.0,
                    mean_molar_mass: 0.029,
                    ocean_surface_density: 1020.0,
                    ocean_density_gradient: 0.0,
                    ocean_temperature: 285.0,
                    surface_seed: 7,
                )),
            ])"#
    );
    let catalog = Catalog::merge(&[content::embedded_pack_source(), &pack], &[]).unwrap();
    let assets = vec![
        record_body(&catalog, "earthlike"),
        record_body(&catalog, "emitted"),
    ];
    let sys = system_with(vec![placed("emitted", 1, d)]);
    let compiled = compile_system(&sys, &assets, &catalog, &StarCatalog::none()).unwrap();
    let view = compiled.view(FrameId(1)).unwrap();
    assert_eq!(view.flux.to_bits(), s.to_bits());
    assert_eq!(
        view.medium, assets[1].fluid_medium,
        "placed == intrinsic bit-identically"
    );
}

/// B3 (whole-cascade divergence): a fixed body with **unpinned**
/// temperature placed close-in derives a placed T_surf strictly above
/// intrinsic, and the whole cascade moves coherently — each placed field
/// equals the same named relation evaluated at S′.
#[test]
fn placed_cascade_diverges_coherently_at_close_orbit() {
    let pack = r#"#![enable(implicit_some)]
            (format: 2, id: "t", version: "1", records: [
                BodyRecipe((
                    id: "hot-rock",
                    name: "Hot Rock",
                    mu: 4.0e14,
                    radius: 6.0e6,
                    rotation_period: 90000.0,
                    atmosphere_surface_pressure: 90000.0,
                    nominal_insolation: 1000.0,
                    bond_albedo: 0.3,
                    greenhouse_delta_t: 10.0,
                    mean_molar_mass: 0.029,
                    ocean_surface_density: 0.0,
                    ocean_density_gradient: 0.0,
                    ocean_temperature: 280.0,
                    surface_seed: 3,
                )),
            ])"#;
    let catalog = Catalog::merge(&[content::embedded_pack_source(), pack], &[]).unwrap();
    let assets = vec![
        record_body(&catalog, "earthlike"),
        record_body(&catalog, "hot-rock"),
    ];
    let d = 0.5 * AU_M;
    let sys = system_with(vec![placed("hot-rock", 1, d)]);
    let compiled = compile_system(&sys, &assets, &catalog, &StarCatalog::none()).unwrap();
    let view = compiled.view(FrameId(1)).unwrap();
    let intrinsic = &assets[1].fluid_medium;

    // The same relations, evaluated at S′ = the true flux.
    let s_prime = stellar_flux(1.0, d);
    assert_eq!(view.flux.to_bits(), s_prime.to_bits());
    let t_prime =
        body_derive::surface_temperature(body_derive::equilibrium_temperature(s_prime, 0.3), 10.0);
    let g = body_derive::surface_gravity(4.0e14, 6.0e6);
    assert_eq!(
        view.medium.atmosphere_temperature.to_bits(),
        t_prime.to_bits()
    );
    assert_eq!(
        view.medium.atmosphere_surface_density.to_bits(),
        body_derive::atmosphere_surface_density(90000.0, 0.029, t_prime).to_bits()
    );
    assert_eq!(
        view.medium.atmosphere_scale_height.to_bits(),
        body_derive::scale_height(t_prime, 0.029, g).to_bits()
    );
    assert_eq!(view.medium.gravity.to_bits(), intrinsic.gravity.to_bits());

    // Coherent direction: hotter ⇒ puffier and thinner at the surface.
    assert!(view.medium.atmosphere_temperature > intrinsic.atmosphere_temperature);
    assert!(view.medium.atmosphere_scale_height > intrinsic.atmosphere_scale_height);
    assert!(view.medium.atmosphere_surface_density < intrinsic.atmosphere_surface_density);
}

/// B4 (boiled-ocean coherence): the canonical ocean archetype placed
/// close-in boils — the placed trio is zero and the placed classifier
/// base has no sea level — while the intrinsic asset keeps its liquid
/// ocean and its digest.
#[test]
fn close_in_ocean_world_is_coherently_boiled() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike", "ocean"]);
    let intrinsic_digest = crate::body_digest::digest_hex(&assets[1]);
    let sys = system_with(vec![placed("ocean", 1, 0.3 * AU_M)]);
    let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
    let view = compiled.view(FrameId(1)).unwrap();
    // Boiled: above the bound, the shared gate zeroes the trio.
    assert!(view.medium.atmosphere_temperature >= crate::biome::OCEAN_BOIL_THRESHOLD_K);
    assert_eq!(view.medium.ocean_surface_density, 0.0);
    assert_eq!(view.medium.ocean_surface_pressure, 0.0);
    assert_eq!(view.medium.ocean_density_gradient, 0.0);
    // The classifier base built from the placed medium is ocean-free.
    let climate = crate::biome::BodyClimate::from_parts(&assets[1], &view.medium);
    assert_eq!(climate.sea_level, None);
    // The intrinsic asset still has its ocean, and its digest is unmoved.
    assert!(assets[1].fluid_medium.ocean_surface_density > 0.0);
    assert_eq!(crate::body_digest::digest_hex(&assets[1]), intrinsic_digest);
}

/// B4 (frozen counterpart): the same body placed far out gates frozen —
/// both gate directions from one fixture family.
#[test]
fn far_out_ocean_world_is_coherently_frozen() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike", "ocean"]);
    let sys = system_with(vec![placed("ocean", 1, 20.0 * AU_M)]);
    let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
    let view = compiled.view(FrameId(1)).unwrap();
    assert!(view.medium.atmosphere_temperature <= crate::biome::OCEAN_FREEZE_THRESHOLD_K);
    assert_eq!(view.medium.ocean_surface_density, 0.0);
    assert_eq!(view.medium.ocean_surface_pressure, 0.0);
    assert_eq!(view.medium.ocean_density_gradient, 0.0);
    assert!(assets[1].fluid_medium.ocean_surface_density > 0.0);
}

/// B3 (pin-hold): earthlike (pinned temperature + density) placed at any
/// distance derives a placed medium identical to its intrinsic medium —
/// pins hold under placement by the same semantics.
#[test]
fn pinned_earthlike_medium_holds_at_any_distance() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike"]);
    for d in [0.2 * AU_M, AU_M, 30.0 * AU_M] {
        let sys = system_with(vec![placed("earthlike", 1, d)]);
        let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
        let view = compiled.view(FrameId(1)).unwrap();
        assert_eq!(
            view.medium, assets[0].fluid_medium,
            "pins must hold at d = {d}"
        );
    }
}

/// B3 (frame-keyed views): one asset instanced at two orbits yields two
/// distinct views; the root never gets one.
#[test]
fn same_asset_at_two_orbits_gets_two_distinct_views() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike", "ocean"]);
    let sys = system_with(vec![
        placed("ocean", 1, 0.3 * AU_M),
        placed("ocean", 2, 20.0 * AU_M),
    ]);
    let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
    assert_eq!(compiled.views.len(), 2);
    assert!(compiled.view(FrameId(0)).is_none(), "the root has no view");
    let (hot, cold) = (
        compiled.view(FrameId(1)).unwrap(),
        compiled.view(FrameId(2)).unwrap(),
    );
    assert_eq!(hot.asset_id, cold.asset_id);
    assert!(hot.flux > cold.flux);
    assert_ne!(
        hot.medium.atmosphere_temperature,
        cold.medium.atmosphere_temperature
    );
}

/// B2 (moon inheritance): a moon of a placed planet derives from the
/// planet's semi-major axis — the outermost-ancestor rule.
#[test]
fn moon_inherits_its_planets_stellar_distance() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike", "rocky", "moon"]);
    let mut bodies = vec![placed("rocky", 1, AU_M)];
    bodies.push(SystemBody {
        frame: FrameId(2),
        asset_id: "moon".to_string(),
        placement: Placement::Orbiting {
            parent: FrameId(1),
            orbit: orbit(4.0e8),
        },
    });
    let sys = system_with(bodies);
    let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
    let (planet, moon) = (
        compiled.view(FrameId(1)).unwrap(),
        compiled.view(FrameId(2)).unwrap(),
    );
    assert_eq!(moon.distance.to_bits(), AU_M.to_bits());
    assert_eq!(moon.flux.to_bits(), planet.flux.to_bits());
}

/// §A / edge cases: unknown or non-star references (primary and
/// companion) are typed refusals naming the offender.
#[test]
fn unknown_and_non_star_references_are_refused() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike"]);
    let mut sys = system_with(vec![]);
    sys.primary.as_mut().unwrap().star = "nope".to_string();
    assert_eq!(
        compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
        PlacedError::UnknownStar {
            reference: "nope".to_string()
        }
    );
    let mut sys = system_with(vec![]);
    sys.primary.as_mut().unwrap().star = "earthlike".to_string();
    assert_eq!(
        compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
        PlacedError::NotAStar {
            reference: "earthlike".to_string()
        }
    );
    // Companion references get the same validation (all they get this
    // slice — the record is dormant data).
    let mut sys = system_with(vec![]);
    sys.primary.as_mut().unwrap().companions = vec![StellarCompanion {
        star: "rocky".to_string(),
        orbit: orbit(1.0e13),
    }];
    assert_eq!(
        compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
        PlacedError::NotAStar {
            reference: "rocky".to_string()
        }
    );
    // A valid companion validates and stays dormant (no view, no flux).
    let mut sys = system_with(vec![]);
    sys.primary.as_mut().unwrap().companions = vec![StellarCompanion {
        star: "m_dwarf".to_string(),
        orbit: orbit(1.0e13),
    }];
    let compiled = compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap();
    assert!(compiled.views.is_empty());
}

/// B5 edge cases: a star-placed body that is not recipe-backed, or whose
/// placed asset digest drifted from its record, is refused by name.
#[test]
fn non_recipe_backed_and_drifted_assets_are_refused_under_a_star() {
    let catalog = content::embedded_catalog();
    // Not recipe-backed: an asset id with no catalog record.
    let mut foreign = BodyAsset::earthlike();
    foreign.id = "foreign".to_string();
    let assets = vec![record_body(catalog, "earthlike"), foreign];
    let sys = system_with(vec![placed("foreign", 1, AU_M)]);
    assert_eq!(
        compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
        PlacedError::NotRecipeBacked {
            frame: FrameId(1),
            asset_id: "foreign".to_string()
        }
    );
    // Digest drift: the record id with a mutated asset (the WI 891
    // snapshot-substitution shape) — refused this slice by decision.
    let mut drifted = record_body(catalog, "ocean");
    drifted.mu += 1.0;
    let assets = vec![record_body(catalog, "earthlike"), drifted];
    let sys = system_with(vec![placed("ocean", 1, AU_M)]);
    assert_eq!(
        compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
        PlacedError::DigestMismatch {
            frame: FrameId(1),
            asset_id: "ocean".to_string()
        }
    );
}

/// B2 edge case: a non-positive or non-finite governing semi-major axis
/// under a primary is a typed refusal naming the body.
#[test]
fn invalid_stellar_distance_is_refused() {
    let catalog = content::embedded_catalog();
    let assets = embedded_assets(&["earthlike", "rocky"]);
    for bad in [-1.0, 0.0, f64::NAN, f64::INFINITY] {
        let sys = system_with(vec![placed("rocky", 1, bad)]);
        assert_eq!(
            compile_system(&sys, &assets, catalog, &StarCatalog::none()).unwrap_err(),
            PlacedError::InvalidStellarDistance { frame: FrameId(1) },
            "a = {bad}"
        );
    }
}
