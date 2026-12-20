//! Star resolution + validation: the pin-or-derive arm for stars.

use super::catalog::{Record, StarBands, StarDefinition, StarRecord, StellarStage};
use super::error::ContentError;
use super::fields::authored;
use super::raw::{RawRecord, RawStar};
use super::vocabulary::{STAR_WALL_BAND_FIELDS, STAR_WALL_FIXED_SCALARS};
use super::MAX_AUTHORED_SEED;
use crate::bodygen;
use crate::star_derive;

/// The derived-name pin set of a fixed star record (WI 943): pin-or-derive
/// per field, exactly the WI 886 semantics shared per design review C4.
#[derive(Default)]
struct StarPins {
    luminosity: Option<f64>,
    effective_temperature: Option<f64>,
    radius: Option<f64>,
    main_sequence_lifetime: Option<f64>,
    habitable_zone_inner: Option<f64>,
    habitable_zone_outer: Option<f64>,
}

/// The one stellar derivation spine (WI 943), shared by both resolve arms: an
/// authored pin holds exactly; an absent field derives by its `star_derive`
/// relation; downstream relations consume the **effective** (pinned-or-
/// derived) upstream values, so pins re-flow. Stage is a classification
/// applied last (age vs. effective lifetime), never pinnable.
fn resolve_star_definition(
    name: String,
    mass: f64,
    age: f64,
    metallicity: f64,
    seed: Option<u64>,
    pins: &StarPins,
) -> StarDefinition {
    let luminosity = pins
        .luminosity
        .unwrap_or_else(|| star_derive::luminosity_from_mass(mass));
    let radius = pins
        .radius
        .unwrap_or_else(|| star_derive::radius_from_mass(mass));
    let effective_temperature = pins
        .effective_temperature
        .unwrap_or_else(|| star_derive::effective_temperature(luminosity, radius));
    let main_sequence_lifetime = pins
        .main_sequence_lifetime
        .unwrap_or_else(|| star_derive::main_sequence_lifetime(mass, luminosity));
    let stage = if age >= main_sequence_lifetime {
        StellarStage::PostMainSequence
    } else {
        StellarStage::MainSequence
    };
    let habitable_zone_inner = pins
        .habitable_zone_inner
        .unwrap_or_else(|| star_derive::habitable_zone_inner(luminosity));
    let habitable_zone_outer = pins
        .habitable_zone_outer
        .unwrap_or_else(|| star_derive::habitable_zone_outer(luminosity));
    StarDefinition {
        name,
        mass,
        age,
        metallicity,
        seed,
        luminosity,
        effective_temperature,
        radius,
        main_sequence_lifetime,
        stage,
        habitable_zone_inner,
        habitable_zone_outer,
    }
}

/// The galaxy layer's fixed-star entry (WI 1129, plan C.1): resolve a star
/// from explicit independents through **the one derivation spine** — no
/// pins, no seed — exactly as a fixed `Star` record authoring the same
/// `mass`/`age`/`metallicity` resolves (the sampler's star and its emitted
/// one-record pack are therefore digest-equal by construction).
pub(crate) fn fixed_star_from_independents(
    name: String,
    mass: f64,
    age: f64,
    metallicity: f64,
) -> StarDefinition {
    resolve_star_definition(name, mass, age, metallicity, None, &StarPins::default())
}

/// The sampled resolve arm (WI 943), shared by `validate_star` and
/// [`StarRecord::resample`] so the record's own resolution and the slice-5
/// re-sampling seam cannot drift apart: draw the independent trio from the
/// `"star/<field>"` streams, then run the same derivation as the fixed arm
/// (no pins — the sampled mode wall rejects them).
pub(super) fn resolve_sampled_star(name: &str, bands: &StarBands, seed: u64) -> StarDefinition {
    let mass = bodygen::star_field_draw(seed, "mass", bands.mass);
    let age = bodygen::star_field_draw(seed, "age", bands.age);
    let metallicity = bodygen::star_field_draw(seed, "metallicity", bands.metallicity);
    resolve_star_definition(
        name.to_string(),
        mass,
        age,
        metallicity,
        Some(seed),
        &StarPins::default(),
    )
}

/// Validate a fully-merged concrete star record (WI 943). Mode selection
/// resolves plan-review finding #1 deterministically: presence of **any**
/// band field selects sampled mode FIRST; the mode wall then reports the
/// first present off-mode field **relative to the selected mode**, in fixed
/// table order (independents before pins) — so `mass` + `mass_min` is a
/// sampled record and the error names `mass`.
pub(super) fn validate_star(s: &RawStar) -> Result<Record, ContentError> {
    let missing = |field: &'static str| ContentError::MissingField {
        id: s.id.clone(),
        field,
    };
    let unphysical = |field: &'static str| ContentError::UnphysicalValue {
        id: s.id.clone(),
        field,
    };
    let inapplicable = |field: &'static str| ContentError::InapplicableField {
        id: s.id.clone(),
        field,
    };
    let req = |v: Option<f64>, field: &'static str| v.ok_or_else(|| missing(field));

    // The wall's tables are the vocabulary-welded name arrays (WI 948);
    // presence is read by name through the ladder's own `slot` table.
    let mut probe = RawRecord::Star(s.clone());
    let sampled = STAR_WALL_BAND_FIELDS
        .iter()
        .any(|&name| authored(&mut probe, name));

    // The mode wall (the WI 884 posture; no suppress-style admission — stars
    // have no `suppress`, design review C4).
    let off_mode: &[&'static str] = if sampled {
        &STAR_WALL_FIXED_SCALARS
    } else {
        &STAR_WALL_BAND_FIELDS
    };
    if let Some(&field) = off_mode.iter().find(|&&name| authored(&mut probe, name)) {
        return Err(inapplicable(field));
    }
    if !sampled && s.seed.is_some() {
        return Err(inapplicable("seed"));
    }

    // The authored-seed rule verbatim (WI 891): whole, ≥ 0, ≤ 2^53.
    let authored_seed = || -> Result<u64, ContentError> {
        let raw = req(s.seed, "seed")?;
        let valid = raw.is_finite() && raw >= 0.0 && raw.fract() == 0.0 && raw <= MAX_AUTHORED_SEED;
        if !valid {
            return Err(unphysical("seed"));
        }
        Ok(raw as u64)
    };

    let name = s.name.clone().ok_or_else(|| missing("name"))?;
    // The independents' physical domains (the relations' input domains).
    let mass_ok = |v: f64| v.is_finite() && v > 0.0;
    let age_ok = |v: f64| v.is_finite() && v >= 0.0;
    let metallicity_ok = |v: f64| v.is_finite();

    let star = if sampled {
        // A used band requires both bounds; both finite, min ≤ max (a
        // violating band names the min bound — the verified body posture),
        // each bound in its scalar's domain.
        let band = |lo: Option<f64>,
                    hi: Option<f64>,
                    ok: &dyn Fn(f64) -> bool,
                    fmin: &'static str,
                    fmax: &'static str| {
            let lo = req(lo, fmin)?;
            let hi = req(hi, fmax)?;
            if !ok(lo) {
                return Err(unphysical(fmin));
            }
            if !ok(hi) {
                return Err(unphysical(fmax));
            }
            if lo > hi {
                return Err(unphysical(fmin));
            }
            Ok::<(f64, f64), ContentError>((lo, hi))
        };
        let bands = StarBands {
            mass: band(s.mass_min, s.mass_max, &mass_ok, "mass_min", "mass_max")?,
            age: band(s.age_min, s.age_max, &age_ok, "age_min", "age_max")?,
            metallicity: band(
                s.metallicity_min,
                s.metallicity_max,
                &metallicity_ok,
                "metallicity_min",
                "metallicity_max",
            )?,
        };
        let seed = authored_seed()?;
        let star = resolve_sampled_star(&name, &bands, seed);
        return Ok(Record::Star(StarRecord {
            id: s.id.clone(),
            star,
            bands: Some(bands),
            tags: s.tags.clone().unwrap_or_default(),
        }));
    } else {
        let mass = req(s.mass, "mass")?;
        if !mass_ok(mass) {
            return Err(unphysical("mass"));
        }
        let age = req(s.age, "age")?;
        if !age_ok(age) {
            return Err(unphysical("age"));
        }
        let metallicity = req(s.metallicity, "metallicity")?;
        if !metallicity_ok(metallicity) {
            return Err(unphysical("metallicity"));
        }
        // Stellar pins are validated finite and strictly positive — stricter
        // than body pins (accepted verbatim), deliberately: a non-positive
        // pinned luminosity/radius would poison the downstream sqrt chains
        // with NaN on a digested path (plan-review uncertain finding #2,
        // endorsed).
        let pin = |v: Option<f64>, field: &'static str| match v {
            Some(p) if p.is_finite() && p > 0.0 => Ok(Some(p)),
            Some(_) => Err(unphysical(field)),
            None => Ok(None),
        };
        let pins = StarPins {
            luminosity: pin(s.luminosity, "luminosity")?,
            effective_temperature: pin(s.effective_temperature, "effective_temperature")?,
            radius: pin(s.radius, "radius")?,
            main_sequence_lifetime: pin(s.main_sequence_lifetime, "main_sequence_lifetime")?,
            habitable_zone_inner: pin(s.habitable_zone_inner, "habitable_zone_inner")?,
            habitable_zone_outer: pin(s.habitable_zone_outer, "habitable_zone_outer")?,
        };
        resolve_star_definition(name, mass, age, metallicity, None, &pins)
    };
    Ok(Record::Star(StarRecord {
        id: s.id.clone(),
        star,
        bands: None,
        tags: s.tags.clone().unwrap_or_default(),
    }))
}
