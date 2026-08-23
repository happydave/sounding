//! Placement-time flux + the placed-body view (WI 944, universe-gen slice 2).
//!
//! When a [`System`] carries a stellar primary, compiling it produces — per
//! placed (non-root) body — a [`PlacedBodyView`]: the full derived climate
//! cascade re-run through the **same** derivation relations the intrinsic
//! resolution uses (design review C1.1 — never temperature alone), with true
//! stellar flux substituted for the recipe's intent-level
//! `nominal_insolation`. The intrinsic [`BodyAsset`] placed in the
//! [`Universe`] is untouched (design U4): the view is a compile product,
//! never written back, and the body's digest does not move.
//!
//! **The flux relation (B1):** `S = (L★ · L☉) / (4 · π · d²)` in W/m², where
//! `L★` is the primary's resolved luminosity in nominal solar luminosities
//! (the WI 943 unit), [`SOLAR_LUMINOSITY_W`] is the IAU nominal solar
//! luminosity, and `d` is the body's characteristic stellar distance in
//! metres (the Universe's unit). This lands `S` directly in
//! `body_derive::equilibrium_temperature`'s verified W/m² unit (Earth anchor
//! S ≈ 1361). Spelling: multiply/divide + the π constant only —
//! IEEE-primitive-clean, cross-platform bit-stable (I1/C2; enforced by the
//! source-scan test in `placed_digest.rs`).
//!
//! **The distance rule (B2):** `d` = the `semi_major_axis` of the orbit of
//! the body's outermost ancestor — the ancestor (or the body itself) that
//! directly orbits the **root** frame. A moon inherits its planet's stellar
//! distance. The root body itself gets **no** view (it is the primary's
//! seat; d = 0 is out of domain — documented, not an error). Eccentricity is
//! deliberately ignored this slice: `d` is the mean distance, one spelling;
//! a time-averaged `(1−e²)^(−½)` refinement is a future **deliberate**
//! `PLACED_OUTPUT_VERSION` change, never a silent one.
//!
//! **The re-derivation source (B3):** the body's catalog **recipe record**,
//! not the resolved asset (the asset does not carry the derivation inputs).
//! Sampled records re-run the sampler with `nominal_insolation` pinned to
//! `S` (the WI 889 shift-free pin: every other stream is bit-unchanged);
//! fixed records re-run the one shared pin-or-derive cascade
//! (`body_derive::resolve_fixed_medium`) with `S` substituted. A pinned
//! derived field **holds exactly** in the placed view too (the shipped pin
//! semantics) — a fully-pinned body like `earthlike` derives placed ==
//! intrinsic at any orbit, by construction and by test.
//!
//! **Star-placed bodies are recipe-backed (B5):** under a primary, every
//! placed body must resolve to a `BodyRecipe` record whose regenerated
//! intrinsic digest equals the digest of the asset actually placed —
//! otherwise a loud typed refusal naming the body. A WI 891 snapshot
//! substitution under a star is out of slice-2 scope **by decision** (refused
//! here; revisit with the first star-bearing save).
//!
//! A star-less system compiles **byte-identically** to [`System::compile`]
//! (it literally is that call), returns no views, and every consumer reads
//! intrinsic values — the backward-compatibility invariant, pinned by test.

use crate::body_asset::BodyAsset;
use crate::body_digest::digest_body;
use crate::content::{Catalog, ContentError, Record, StarRecord};
use crate::fluid::FluidMedium;
use crate::frame::FrameId;
use crate::galaxy_hyg::StarCatalog;
use crate::system::{Placement, System, SystemBody};
use crate::universe::Universe;
use std::collections::BTreeMap;

/// The IAU 2015 Resolution B3 **nominal solar luminosity**, watts — exact by
/// definition (a conversion constant, not a measurement). Converts the star
/// domain's solar-unit luminosity (WI 943) into the W/m² flux the body
/// derivation consumes.
pub const SOLAR_LUMINOSITY_W: f64 = 3.828e26;

/// True stellar flux at distance `distance_m` (metres) from a star of
/// `luminosity_solar` nominal solar luminosities: `S = L·L☉ / (4πd²)`, W/m²
/// (module docs, B1). Multiply/divide + the π constant only — no libm
/// transcendental enters the placed derivation (I1/C2).
pub fn stellar_flux(luminosity_solar: f64, distance_m: f64) -> f64 {
    luminosity_solar * SOLAR_LUMINOSITY_W / (4.0 * std::f64::consts::PI * distance_m * distance_m)
}

/// The placed-body view (design review C1): the placement-time derivation
/// product for one placed body — keyed by **frame** (two system bodies may
/// instance one asset at different orbits and get different views). Carries
/// the governing stellar distance, the derived flux, and the full effective
/// medium (the whole re-derived cascade — all nine fields). Read by
/// consumers when placed; the intrinsic asset stays untouched.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedBodyView {
    /// The placed body's frame in the compiled universe (the view key).
    pub frame: FrameId,
    /// The asset (= recipe record) id this body is an instance of.
    pub asset_id: String,
    /// Governing stellar distance `d`, metres (the distance rule, B2).
    pub distance: f64,
    /// True stellar flux `S` at `d`, W/m² (B1).
    pub flux: f64,
    /// The effective fluid medium: the full climate cascade re-derived at
    /// `S` through the same relations as intrinsic resolution (C1.1).
    pub medium: FluidMedium,
}

/// A compiled system: the [`Universe`] (exactly [`System::compile`]'s
/// product) plus the placed-body views — empty for a star-less system.
#[derive(Clone, Debug)]
pub struct CompiledSystem {
    /// The compiled body tree (bit-identical to `System::compile`).
    pub universe: Universe,
    /// Per placed body views, sorted by frame id (deterministic order); the
    /// root body never has one. Empty when the system has no primary.
    pub views: Vec<PlacedBodyView>,
}

impl CompiledSystem {
    /// The placed view of the body at `frame`, if one exists (the root and
    /// every body of a star-less system have none).
    pub fn view(&self, frame: FrameId) -> Option<&PlacedBodyView> {
        self.views.iter().find(|v| v.frame == frame)
    }
}

/// Why a placed compile failed. Typed and non-panicking (the
/// [`crate::system::CompileError`] posture, extended over the stellar
/// surface); every stellar variant names its offender.
#[derive(Clone, Debug, PartialEq)]
pub enum PlacedError {
    /// The underlying structural compile failed (star-less semantics).
    Compile(crate::system::CompileError),
    /// A primary or companion references a record id absent from the catalog.
    UnknownStar { reference: String },
    /// A primary or companion references a record that is not `Star`-kind.
    NotAStar { reference: String },
    /// A primary or companion references a real star by catalog address
    /// (`g:…/hyg/<id>`) that the star catalog context cannot resolve — the
    /// document is absent or does not hold the id (WI 1138 plan B.1, a
    /// [`ContentError::UnresolvedReference`] carried in its own shape so the
    /// error stays `Clone + PartialEq`).
    Unresolved { record: String, reference: String },
    /// Under a primary, a placed body's asset id has no `BodyRecipe` record
    /// in the catalog ("a star-placed body must be recipe-backed" — the
    /// WI 891 snapshot substitution is refused this slice, by decision).
    NotRecipeBacked { frame: FrameId, asset_id: String },
    /// The recipe record's regenerated intrinsic digest does not equal the
    /// digest of the asset actually placed (a snapshot/drifted asset under a
    /// star — refused loudly).
    DigestMismatch { frame: FrameId, asset_id: String },
    /// Under a primary, the body's governing `semi_major_axis` is non-finite
    /// or ≤ 0 — out of the flux relation's domain.
    InvalidStellarDistance { frame: FrameId },
    /// The placed re-derivation refused (unreachable for a record that
    /// resolved intrinsically; typed rather than panicking, naming the
    /// offending input field).
    Derivation { frame: FrameId, field: &'static str },
}

impl std::fmt::Display for PlacedError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PlacedError::Compile(e) => write!(f, "system compile failed: {e}"),
            PlacedError::UnknownStar { reference } => {
                write!(f, "unknown star record: {reference}")
            }
            PlacedError::Unresolved { record, reference } => write!(
                f,
                "{}",
                ContentError::UnresolvedReference {
                    record: record.clone(),
                    reference: reference.clone(),
                }
            ),
            PlacedError::NotAStar { reference } => {
                write!(f, "record `{reference}` is not a star")
            }
            PlacedError::NotRecipeBacked { frame, asset_id } => write!(
                f,
                "star-placed body {} (asset `{asset_id}`) must be recipe-backed: no \
                 BodyRecipe record in the catalog",
                frame.0
            ),
            PlacedError::DigestMismatch { frame, asset_id } => write!(
                f,
                "star-placed body {} (asset `{asset_id}`): placed asset digest does not \
                 match its recipe record's regenerated digest",
                frame.0
            ),
            PlacedError::InvalidStellarDistance { frame } => write!(
                f,
                "body {}: governing semi-major axis must be finite and > 0 under a \
                 stellar primary",
                frame.0
            ),
            PlacedError::Derivation { frame, field } => write!(
                f,
                "body {}: placed re-derivation refused on input `{field}`",
                frame.0
            ),
        }
    }
}

impl std::error::Error for PlacedError {}

/// Resolves `reference` to a `Star`-kind record in `catalog`, loudly.
fn star_record<'a>(catalog: &'a Catalog, reference: &str) -> Result<&'a StarRecord, PlacedError> {
    match catalog.get(reference).map(|e| &e.record) {
        Some(Record::Star(s)) => Ok(s),
        Some(_) => Err(PlacedError::NotAStar {
            reference: reference.to_string(),
        }),
        None => Err(PlacedError::UnknownStar {
            reference: reference.to_string(),
        }),
    }
}

/// The cross-boundary check (WI 1138 plan B.1) in the placed error shape.
fn check_catalog_reference(
    stars: &StarCatalog,
    record: &str,
    reference: &str,
) -> Result<(), PlacedError> {
    stars
        .check_reference(record, reference)
        .map_err(|e| match e {
            ContentError::UnresolvedReference { record, reference } => {
                PlacedError::Unresolved { record, reference }
            }
            other => PlacedError::Unresolved {
                record: record.to_string(),
                reference: other.to_string(),
            },
        })
}

/// The governing stellar distance of `body` (the distance rule, B2): the
/// `semi_major_axis` of the orbit of the outermost ancestor — the one that
/// directly orbits the root frame. The caller never passes a root body, and
/// `System::compile` already validated reachability, so the walk terminates.
fn governing_semi_major_axis(
    by_frame: &BTreeMap<u32, &SystemBody>,
    body: &SystemBody,
    root_frame: FrameId,
) -> f64 {
    let mut cur = body;
    loop {
        match &cur.placement {
            Placement::Orbiting { parent, orbit } if *parent == root_frame => {
                return orbit.semi_major_axis;
            }
            Placement::Orbiting { parent, .. } => {
                cur = by_frame[&parent.0];
            }
            Placement::Root => unreachable!("the root body never gets a view"),
        }
    }
}

/// Re-derives one placed body's effective medium from its recipe record at
/// true flux `s` (B3): the sampled arm re-runs the sampler with
/// `nominal_insolation` pinned (shift-free — literally the same code path as
/// intrinsic resolution, WI 889); the fixed arm re-runs the one shared
/// pin-or-derive cascade with `S` substituted. Pins hold exactly.
fn derive_placed_medium(
    rec: &crate::content::BodyRecipeRecord,
    s: f64,
) -> Result<FluidMedium, &'static str> {
    if let (Some(shape), Some(bands)) = (rec.shape, rec.bands.as_ref()) {
        // Sampled: the record's retained suppress pins + the flux pin.
        let mut pins: BTreeMap<&str, f64> = rec
            .derivation_inputs
            .iter()
            .map(|(k, v)| (*k, *v))
            .collect();
        pins.insert("nominal_insolation", s);
        let seed = rec.body.surface.seed;
        return Ok(crate::bodygen::sample(seed, shape, bands, &pins).fluid_medium);
    }
    // Fixed: the retained full input set, with the flux substituted for the
    // intent-level nominal insolation. A pinned `atmosphere_temperature`
    // (e.g. earthlike's ISA anchor) makes the substitution inert — the pin
    // holds, by the same semantics as intrinsic resolution.
    let fixed = rec
        .fixed_inputs
        .as_ref()
        .expect("a resolved fixed record retains its derivation inputs (WI 944)");
    let mut inputs = fixed.clone();
    inputs.nominal_insolation = Some(s);
    match crate::body_derive::resolve_fixed_medium(&inputs) {
        Ok((_, _, medium)) => Ok(medium),
        Err(crate::body_derive::CascadeError::Missing(f))
        | Err(crate::body_derive::CascadeError::Unphysical(f)) => Err(f),
    }
}

/// Compiles `system` into a [`CompiledSystem`] (B5 — the placed compile
/// entry). With no primary this **is** [`System::compile`] (bit-identical
/// universe, zero views — the star-less backward-compatibility invariant).
/// With a primary it additionally: resolves the primary's star record from
/// `catalog` (typed refusal if unknown / not a star), validates the
/// companions the same way (§A — validation is all the dormant multiplicity
/// record gets this slice), and computes one [`PlacedBodyView`] per placed
/// non-root body (B1–B4), each of which must be recipe-backed with a
/// digest-matching record. `stars` is the star catalog context (WI 1138):
/// a primary or companion whose record id is a catalog address must resolve
/// in it (the cross-boundary check), else `PlacedError::Unresolved`.
pub fn compile_system(
    system: &System,
    assets: &[BodyAsset],
    catalog: &Catalog,
    stars: &StarCatalog,
) -> Result<CompiledSystem, PlacedError> {
    let universe = system.compile(assets).map_err(PlacedError::Compile)?;
    let Some(primary) = &system.primary else {
        // Star-less: exactly today's compile, no views, nothing validated on
        // absent members.
        return Ok(CompiledSystem {
            universe,
            views: Vec::new(),
        });
    };

    // The primary must resolve to a star; companions are validated (only).
    let star = star_record(catalog, &primary.star)?;
    check_catalog_reference(stars, &system.id, &primary.star)?;
    for companion in &primary.companions {
        star_record(catalog, &companion.star)?;
        check_catalog_reference(stars, &system.id, &companion.star)?;
    }

    // Compile validated exactly one root and full reachability.
    let root_frame = system
        .bodies
        .iter()
        .find(|b| matches!(b.placement, Placement::Root))
        .expect("compile validated exactly one root")
        .frame;
    let by_frame: BTreeMap<u32, &SystemBody> =
        system.bodies.iter().map(|b| (b.frame.0, b)).collect();

    let mut views = Vec::new();
    for body in &system.bodies {
        if matches!(body.placement, Placement::Root) {
            // The root is the primary's seat: no view, by design (B2).
            continue;
        }
        let distance = governing_semi_major_axis(&by_frame, body, root_frame);
        if !(distance.is_finite() && distance > 0.0) {
            return Err(PlacedError::InvalidStellarDistance { frame: body.frame });
        }
        let flux = stellar_flux(star.star.luminosity, distance);

        // Star-placed bodies are recipe-backed, digest-verified (B5).
        let asset = assets
            .iter()
            .find(|a| a.id == body.asset_id)
            .expect("compile validated known assets");
        let rec = match catalog.get(&body.asset_id).map(|e| &e.record) {
            Some(Record::BodyRecipe(r)) => r,
            _ => {
                return Err(PlacedError::NotRecipeBacked {
                    frame: body.frame,
                    asset_id: body.asset_id.clone(),
                })
            }
        };
        if digest_body(&rec.body) != digest_body(asset) {
            return Err(PlacedError::DigestMismatch {
                frame: body.frame,
                asset_id: body.asset_id.clone(),
            });
        }

        let medium = derive_placed_medium(rec, flux).map_err(|field| PlacedError::Derivation {
            frame: body.frame,
            field,
        })?;
        views.push(PlacedBodyView {
            frame: body.frame,
            asset_id: body.asset_id.clone(),
            distance,
            flux,
            medium,
        });
    }
    // Deterministic order (the golden's order): sorted by frame id.
    views.sort_by_key(|v| v.frame.0);
    Ok(CompiledSystem { universe, views })
}

#[cfg(test)]
mod tests {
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
        let t_prime = body_derive::surface_temperature(
            body_derive::equilibrium_temperature(s_prime, 0.3),
            10.0,
        );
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
}
