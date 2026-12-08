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
mod tests;
