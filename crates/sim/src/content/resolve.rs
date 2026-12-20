//! Inheritance resolution and record validation (WI 547): `merge_chain`
//! folds each record's ancestors into it, and `validate` turns the merged
//! raw form into a typed record, handing stars to `super::star`.

use super::catalog::{
    BodyRecipeRecord, BodyRefRecord, DeviceRecord, DeviceSpec, MaterialRecord, Record,
    ResourceRecord, SurfaceLayerRecord,
};
use super::error::ContentError;
use super::fields::{authored, authored_number};
use super::raw::{DeviceClass, RawBodyRecipe, RawDevice, RawRecord, RawSurfaceLayer};
use super::star::validate_star;
use super::vocabulary::{BODY_DERIVATION_INPUTS, BODY_WALL_BAND_FIELDS, BODY_WALL_FIXED_SCALARS};
use super::MAX_AUTHORED_SEED;
use crate::body_asset::{BodyAsset, Rotation, SurfaceRecipe};
use crate::body_derive;
use crate::bodygen::{self, Archetype, ArchetypeBands};
use crate::voxel::{Material, Thermal};
use glam::DVec3;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

/// Compute the fully-merged raw form of `id` (its fields with every ancestor
/// folded in), memoizing results and detecting cycles/unknown parents.
pub(super) fn merge_chain(
    id: &str,
    ordered: &BTreeMap<String, RawRecord>,
    merged: &mut HashMap<String, RawRecord>,
    visiting: &mut HashSet<String>,
) -> Result<(), ContentError> {
    if merged.contains_key(id) {
        return Ok(());
    }
    if !visiting.insert(id.to_string()) {
        return Err(ContentError::Cycle { id: id.to_string() });
    }
    let record = ordered
        .get(id)
        .expect("merge_chain called only with known ids")
        .clone();
    let result = match record.parent() {
        None => record,
        Some(parent_id) => {
            let parent_id = parent_id.to_string();
            if !ordered.contains_key(&parent_id) {
                return Err(ContentError::UnknownParent {
                    child: id.to_string(),
                    parent: parent_id,
                });
            }
            merge_chain(&parent_id, ordered, merged, visiting)?;
            record.merge_over(&merged[&parent_id])?
        }
    };
    visiting.remove(id);
    merged.insert(id.to_string(), result);
    Ok(())
}

/// Validate a fully-merged concrete record into its resolved, fully-typed form.
/// Resolves one raw surface-layer record into its stack element (WI 892):
/// `layer_type` is required and must be a known slug; off-type params are
/// loud (`InapplicableField`); params JSON carries exactly the authored
/// keys (none authored ⇒ `Null`, the lenient readers' defaults spelling).
fn resolve_surface_layer(
    l: &RawSurfaceLayer,
) -> Result<crate::body_asset::SurfaceLayer, ContentError> {
    use crate::body_asset::SurfaceLayerType;
    let slug = l.layer_type.clone().ok_or(ContentError::MissingField {
        id: l.id.clone(),
        field: "layer_type",
    })?;
    let layer_type =
        SurfaceLayerType::from_slug(&slug).ok_or_else(|| ContentError::UnknownLayerType {
            id: l.id.clone(),
            layer_type: slug,
        })?;
    // Off-type params are loud, per-key (the WI 884 mode-exclusivity posture).
    let keys: [(&'static str, Option<f64>, SurfaceLayerType); 5] = [
        ("density", l.density, SurfaceLayerType::Crater),
        ("depth", l.depth, SurfaceLayerType::Crater),
        ("temperature", l.temperature, SurfaceLayerType::Material),
        ("moisture", l.moisture, SurfaceLayerType::Material),
        (
            "moisture_scale",
            l.moisture_scale,
            SurfaceLayerType::Material,
        ),
    ];
    let mut params = serde_json::Map::new();
    for (field, value, applies_to) in keys {
        if let Some(v) = value {
            if layer_type != applies_to {
                return Err(ContentError::InapplicableField {
                    id: l.id.clone(),
                    field,
                });
            }
            params.insert(field.to_string(), serde_json::json!(v));
        }
    }
    Ok(crate::body_asset::SurfaceLayer {
        id: l.id.clone(),
        layer_type,
        enabled: l.enabled.unwrap_or(true),
        params: if params.is_empty() {
            serde_json::Value::Null
        } else {
            serde_json::Value::Object(params)
        },
    })
}

pub(super) fn validate(
    m: &RawRecord,
    merged: &HashMap<String, RawRecord>,
) -> Result<Record, ContentError> {
    let missing = |id: &str, field: &'static str| ContentError::MissingField {
        id: id.to_string(),
        field,
    };
    match m {
        RawRecord::Device(d) => {
            let class = d.class.ok_or_else(|| missing(&d.id, "class"))?;
            let density = d.density.ok_or_else(|| missing(&d.id, "density"))?;
            let spec = device_spec(d, class)?;
            Ok(Record::Device(DeviceRecord {
                id: d.id.clone(),
                density,
                spec,
                tags: d.tags.clone().unwrap_or_default(),
            }))
        }
        RawRecord::Material(mt) => {
            let material = Material {
                density: mt.density.ok_or_else(|| missing(&mt.id, "density"))?,
                strength: mt.strength.ok_or_else(|| missing(&mt.id, "strength"))?,
                thermal: Thermal {
                    specific_heat: mt
                        .specific_heat
                        .ok_or_else(|| missing(&mt.id, "specific_heat"))?,
                    conductivity: mt
                        .conductivity
                        .ok_or_else(|| missing(&mt.id, "conductivity"))?,
                    emissivity: mt.emissivity.ok_or_else(|| missing(&mt.id, "emissivity"))?,
                    max_temp: mt.max_temp.ok_or_else(|| missing(&mt.id, "max_temp"))?,
                    ablation_temp: mt.ablation_temp.unwrap_or(0.0),
                    latent_heat: mt.latent_heat.unwrap_or(0.0),
                    ablator_fraction: mt.ablator_fraction.unwrap_or(0.0),
                },
            };
            Ok(Record::Material(MaterialRecord {
                id: mt.id.clone(),
                material,
                tags: mt.tags.clone().unwrap_or_default(),
            }))
        }
        RawRecord::Resource(r) => Ok(Record::Resource(ResourceRecord {
            id: r.id.clone(),
            density: r.density,
            tradable: r.tradable.unwrap_or(false),
            tags: r.tags.clone().unwrap_or_default(),
        })),
        RawRecord::Body(b) => Ok(Record::Body(BodyRefRecord {
            id: b.id.clone(),
            body_slug: b.body.clone().ok_or_else(|| missing(&b.id, "body"))?,
            tags: b.tags.clone().unwrap_or_default(),
        })),
        RawRecord::SurfaceLayer(l) => Ok(Record::SurfaceLayer(SurfaceLayerRecord {
            id: l.id.clone(),
            layer: resolve_surface_layer(l)?,
            tags: l.tags.clone().unwrap_or_default(),
        })),
        RawRecord::BodyRecipe(b) => {
            let req = |v: Option<f64>, field: &'static str| v.ok_or_else(|| missing(&b.id, field));
            // WI 891 (parked decision (b)): the authored seed is a Num slot
            // cast to u64 — validate the cast instead of letting a negative
            // saturate, a fraction truncate, or a value above 2^53 silently
            // lose integer precision. Full-width u64 seeds travel only through
            // persisted refs / `bodygen::generate`, never through this slot.
            let surface_seed = || -> Result<u64, ContentError> {
                let raw = req(b.surface_seed, "surface_seed")?;
                let valid =
                    raw.is_finite() && raw >= 0.0 && raw.fract() == 0.0 && raw <= MAX_AUTHORED_SEED;
                if !valid {
                    return Err(ContentError::UnphysicalValue {
                        id: b.id.clone(),
                        field: "surface_seed",
                    });
                }
                Ok(raw as u64)
            };
            // WI 884: a recipe is either **sampled** (`shape` + band fields) or
            // **fixed** (scalar fields) — authoring the other mode's fields is a
            // loud error, mirroring `device_spec`'s class-dependent rejection
            // (previously the off-mode fields were silently ignored). Inheritance
            // cannot mix the modes indirectly: `shape` inherits together with the
            // bands, so a child of a shaped parent is itself shaped.
            let inapplicable = |field: &'static str| ContentError::InapplicableField {
                id: b.id.clone(),
                field,
            };
            // WI 880: the resolved suppress set (BTreeSet — deterministic
            // iteration, duplicates idempotent). Only shaped recipes have a
            // generator to veto; the fixed path is pin-or-derive-or-loud
            // (WI 886), so any suppression there is inapplicable.
            let suppressed: BTreeSet<&str> =
                b.suppress.iter().flatten().map(String::as_str).collect();
            if b.shape.is_none() && !suppressed.is_empty() {
                return Err(inapplicable("suppress"));
            }
            // The wall's tables are the vocabulary-welded name arrays (WI 948);
            // presence is read by name through the ladder's own `slot` table
            // on one cloned record. A suppressed field's same-name scalar is
            // the sanctioned explicit source (WI 880) — the mode wall admits
            // exactly those names; every other off-mode field stays as loud
            // as it was (WI 884).
            let mut probe = m.clone();
            let off_mode: &[&'static str] = if b.shape.is_some() {
                &BODY_WALL_FIXED_SCALARS
            } else {
                &BODY_WALL_BAND_FIELDS
            };
            if let Some(&field) = off_mode
                .iter()
                .find(|&&name| authored(&mut probe, name) && !suppressed.contains(name))
            {
                return Err(inapplicable(field));
            }
            // The surface-layer stack (WI 892). The stack starts from the
            // recipe's resolved `surface_stack` (Phase B — empty until then),
            // and the `surface_temperature_offset` sugar composes onto it per
            // the pinned rule (see `apply_temperature_sugar`): absent offset +
            // empty stack ⇒ no layers, matching a body that reads its medium
            // directly (WI 875); a bare offset ⇒ one synthesized material
            // layer carrying the JSON the biome classifier reads.
            let mut surface_layers: Vec<crate::body_asset::SurfaceLayer> = Vec::new();
            if let Some(stack) = &b.surface_stack {
                let mut seen: BTreeSet<&str> = BTreeSet::new();
                for layer_id in stack {
                    if !seen.insert(layer_id) {
                        return Err(ContentError::DuplicateStackLayer {
                            body: b.id.clone(),
                            layer: layer_id.clone(),
                        });
                    }
                    match merged.get(layer_id) {
                        Some(RawRecord::SurfaceLayer(l)) if !l.is_abstract => {
                            surface_layers.push(resolve_surface_layer(l)?);
                        }
                        // An abstract layer is an inheritance target, not
                        // content — same refusal as an absent record.
                        Some(RawRecord::SurfaceLayer(_)) | None => {
                            return Err(ContentError::UnknownStackLayer {
                                body: b.id.clone(),
                                layer: layer_id.clone(),
                            });
                        }
                        Some(_) => {
                            return Err(ContentError::StackLayerWrongKind {
                                body: b.id.clone(),
                                layer: layer_id.clone(),
                            });
                        }
                    }
                }
            }
            apply_temperature_sugar(&mut surface_layers, b.surface_temperature_offset);
            let (body, bands, derivation_inputs, fixed_inputs) = match b.shape {
                // Sampled (WI 883): an archetype. Draw the shape's bands at the
                // seed via the shared sampler, reproducing `bodygen::generate`.
                // The scalar fields are unused here; identity + classifier offset
                // come from the recipe, everything else from the seeded draw.
                Some(shape) => {
                    let unphysical = |field: &'static str| ContentError::UnphysicalValue {
                        id: b.id.clone(),
                        field,
                    };
                    // A used band requires both bounds; every used band must be
                    // finite and ordered (min ≤ max), and the drawn-independent
                    // bands respect their physical domains (WI 889 — the WI 886
                    // `UnphysicalValue` posture extended to bounds; a violating
                    // band names the record and the offending bound).
                    let band = |lo: Option<f64>,
                                hi: Option<f64>,
                                fmin: &'static str,
                                fmax: &'static str| {
                        let lo = req(lo, fmin)?;
                        let hi = req(hi, fmax)?;
                        if !lo.is_finite() {
                            return Err(unphysical(fmin));
                        }
                        if !hi.is_finite() {
                            return Err(unphysical(fmax));
                        }
                        if lo > hi {
                            return Err(unphysical(fmin));
                        }
                        Ok::<(f64, f64), ContentError>((lo, hi))
                    };
                    let physical = |(lo, hi): (f64, f64),
                                    ok: &dyn Fn(f64) -> bool,
                                    fmin: &'static str,
                                    fmax: &'static str| {
                        if !ok(lo) {
                            return Err(unphysical(fmin));
                        }
                        if !ok(hi) {
                            return Err(unphysical(fmax));
                        }
                        Ok(())
                    };
                    // The drawn independents every shape needs (the medium
                    // derives from them, WI 889): insolation ≥ 0, albedo in
                    // [0, 1) — `1 − A` must stay positive for T_eq.
                    let insolation = band(
                        b.nominal_insolation_min,
                        b.nominal_insolation_max,
                        "nominal_insolation_min",
                        "nominal_insolation_max",
                    )?;
                    physical(
                        insolation,
                        &|v| v >= 0.0,
                        "nominal_insolation_min",
                        "nominal_insolation_max",
                    )?;
                    let albedo = band(
                        b.bond_albedo_min,
                        b.bond_albedo_max,
                        "bond_albedo_min",
                        "bond_albedo_max",
                    )?;
                    physical(
                        albedo,
                        &|v| (0.0..1.0).contains(&v),
                        "bond_albedo_min",
                        "bond_albedo_max",
                    )?;
                    // The atmosphere trio (Rocky/Ocean): greenhouse ≥ 0,
                    // molar mass > 0.
                    let atmosphere = |b: &RawBodyRecipe| {
                        let pressure = band(
                            b.atmosphere_surface_pressure_min,
                            b.atmosphere_surface_pressure_max,
                            "atmosphere_surface_pressure_min",
                            "atmosphere_surface_pressure_max",
                        )?;
                        let greenhouse = band(
                            b.greenhouse_delta_t_min,
                            b.greenhouse_delta_t_max,
                            "greenhouse_delta_t_min",
                            "greenhouse_delta_t_max",
                        )?;
                        physical(
                            greenhouse,
                            &|v| v >= 0.0,
                            "greenhouse_delta_t_min",
                            "greenhouse_delta_t_max",
                        )?;
                        let molar_mass = band(
                            b.mean_molar_mass_min,
                            b.mean_molar_mass_max,
                            "mean_molar_mass_min",
                            "mean_molar_mass_max",
                        )?;
                        physical(
                            molar_mass,
                            &|v| v > 0.0,
                            "mean_molar_mass_min",
                            "mean_molar_mass_max",
                        )?;
                        Ok::<_, ContentError>((pressure, greenhouse, molar_mass))
                    };
                    let common = ArchetypeBands {
                        radius: band(b.radius_min, b.radius_max, "radius_min", "radius_max")?,
                        gravity: band(b.gravity_min, b.gravity_max, "gravity_min", "gravity_max")?,
                        sidereal_period: band(
                            b.rotation_period_min,
                            b.rotation_period_max,
                            "rotation_period_min",
                            "rotation_period_max",
                        )?,
                        nominal_insolation: insolation,
                        bond_albedo: albedo,
                        ..ArchetypeBands::default()
                    };
                    let bands = match shape {
                        Archetype::Moon => common,
                        Archetype::RockyPlanet => {
                            let (pressure, greenhouse, molar_mass) = atmosphere(b)?;
                            ArchetypeBands {
                                atmosphere_surface_pressure: pressure,
                                greenhouse_delta_t: greenhouse,
                                mean_molar_mass: molar_mass,
                                ..common
                            }
                        }
                        Archetype::OceanWorld => {
                            let (pressure, greenhouse, molar_mass) = atmosphere(b)?;
                            ArchetypeBands {
                                atmosphere_surface_pressure: pressure,
                                greenhouse_delta_t: greenhouse,
                                mean_molar_mass: molar_mass,
                                ocean_surface_density: band(
                                    b.ocean_surface_density_min,
                                    b.ocean_surface_density_max,
                                    "ocean_surface_density_min",
                                    "ocean_surface_density_max",
                                )?,
                                ocean_temperature: band(
                                    b.ocean_temperature_min,
                                    b.ocean_temperature_max,
                                    "ocean_temperature_min",
                                    "ocean_temperature_max",
                                )?,
                                ..common
                            }
                        }
                    };
                    // WI 880: suppressed fields — validate each name against
                    // the drawn vocabulary (all shapes, then this shape),
                    // require its same-name explicit scalar, hold the scalar
                    // to the same physical domain its band bounds obey, and
                    // pin it into the sample (that field's stream is never
                    // opened; every other draw is bit-unchanged, WI 889).
                    let mut pins: BTreeMap<&str, f64> = BTreeMap::new();
                    for &name in &suppressed {
                        let Some(&stat) = bodygen::SUPPRESSIBLE_FIELDS.iter().find(|&&f| f == name)
                        else {
                            return Err(ContentError::NotSuppressible {
                                record: b.id.clone(),
                                field: name.to_string(),
                            });
                        };
                        if !bodygen::suppressible_fields(shape).contains(&stat) {
                            return Err(inapplicable(stat));
                        }
                        let scalar = match stat {
                            "radius" => b.radius,
                            "gravity" => b.gravity,
                            "rotation_period" => b.rotation_period,
                            "nominal_insolation" => b.nominal_insolation,
                            "bond_albedo" => b.bond_albedo,
                            "atmosphere_surface_pressure" => b.atmosphere_surface_pressure,
                            "greenhouse_delta_t" => b.greenhouse_delta_t,
                            "mean_molar_mass" => b.mean_molar_mass,
                            "ocean_surface_density" => b.ocean_surface_density,
                            "ocean_temperature" => b.ocean_temperature,
                            other => unreachable!("suppressible field {other} has no scalar"),
                        };
                        let v = req(scalar, stat)?;
                        let in_domain = v.is_finite()
                            && match stat {
                                "nominal_insolation" | "greenhouse_delta_t" => v >= 0.0,
                                "bond_albedo" => (0.0..1.0).contains(&v),
                                "mean_molar_mass" => v > 0.0,
                                _ => true,
                            };
                        if !in_domain {
                            return Err(unphysical(stat));
                        }
                        pins.insert(stat, v);
                    }
                    let seed = surface_seed()?;
                    let mut body = bodygen::sample(seed, shape, &bands, &pins);
                    // Identity + classifier offset are the recipe's, not the
                    // generator's synthesized ones; the physics is the draw's.
                    body.id = b.id.clone();
                    body.name = b.name.clone().ok_or_else(|| missing(&b.id, "name"))?;
                    body.surface.layers = surface_layers;
                    // Retain the resolved bands (WI 884) so consumers can
                    // re-sample the family at other seeds; the suppress pins
                    // double as the record's retained explicit inputs (WI 896).
                    (body, Some(bands), pins, None)
                }
                // Fixed (WI 881/886): independents are authored; each derived
                // medium field is **pin-or-derive** — an authored value holds
                // exactly (the design's `pin:`, keyed by the derived field's
                // own name), an absent one is computed by its named relation
                // (`body_derive`), and neither-pin-nor-inputs is loud. Since
                // WI 944 the chain lives in the ONE shared cascade
                // (`body_derive::resolve_fixed_medium`) that the placed-body
                // derivation also runs (with true stellar flux substituted) —
                // same relations, same order, bit-identical intrinsic output
                // (the body goldens gate the factoring).
                None => {
                    let inputs = body_derive::FixedBodyInputs {
                        mu: b.mu,
                        radius: b.radius,
                        atmosphere_surface_pressure: b.atmosphere_surface_pressure,
                        ocean_surface_density: b.ocean_surface_density,
                        ocean_density_gradient: b.ocean_density_gradient,
                        ocean_temperature: b.ocean_temperature,
                        nominal_insolation: b.nominal_insolation,
                        bond_albedo: b.bond_albedo,
                        greenhouse_delta_t: b.greenhouse_delta_t,
                        mean_molar_mass: b.mean_molar_mass,
                        pin_gravity: b.gravity,
                        pin_atmosphere_temperature: b.atmosphere_temperature,
                        pin_atmosphere_surface_density: b.atmosphere_surface_density,
                        pin_atmosphere_scale_height: b.atmosphere_scale_height,
                        pin_ocean_surface_pressure: b.ocean_surface_pressure,
                    };
                    let (mu, radius, fluid_medium) = body_derive::resolve_fixed_medium(&inputs)
                        .map_err(|e| match e {
                            body_derive::CascadeError::Missing(field) => missing(&b.id, field),
                            body_derive::CascadeError::Unphysical(field) => {
                                ContentError::UnphysicalValue {
                                    id: b.id.clone(),
                                    field,
                                }
                            }
                        })?;

                    let body = BodyAsset {
                        id: b.id.clone(),
                        name: b.name.clone().ok_or_else(|| missing(&b.id, "name"))?,
                        mu,
                        radius,
                        rotation: Rotation {
                            axis: DVec3::Z,
                            sidereal_period: req(b.rotation_period, "rotation_period")?,
                        },
                        fluid_medium,
                        surface: SurfaceRecipe {
                            layers: surface_layers,
                            ..SurfaceRecipe::from_seed(surface_seed()?)
                        },
                        render: serde_json::Value::Null,
                    };
                    // Retain the authored derivation inputs for reporting
                    // (WI 896) — the raw record is dropped after validation.
                    let mut report_inputs: BTreeMap<&'static str, f64> = BTreeMap::new();
                    // The derivation inputs, by vocabulary (WI 948): a new
                    // input is retained here without touching this site.
                    for name in BODY_DERIVATION_INPUTS {
                        if let Some(v) = authored_number(&mut probe, name) {
                            report_inputs.insert(name, v);
                        }
                    }
                    // Ocean intent (WI 896 report 3): gating zeroes the
                    // body's trio last — even over pins — so the authored
                    // values survive only here.
                    for (v, name) in [
                        (b.ocean_surface_density, "ocean_surface_density"),
                        (b.ocean_surface_pressure, "ocean_surface_pressure"),
                    ] {
                        if let Some(v) = v {
                            report_inputs.insert(name, v);
                        }
                    }
                    (body, None, report_inputs, Some(inputs))
                }
            };
            Ok(Record::BodyRecipe(Box::new(BodyRecipeRecord {
                id: b.id.clone(),
                body,
                shape: b.shape,
                bands,
                derivation_inputs,
                fixed_inputs,
                suppress: suppressed.iter().map(|s| s.to_string()).collect(),
                tags: b.tags.clone().unwrap_or_default(),
            })))
        }
        RawRecord::Star(s) => validate_star(s),
    }
}

/// Build the class-specific spec, requiring the class's fields and rejecting
/// fields that do not apply to it (loud authoring-typo detection).
fn device_spec(d: &RawDevice, class: DeviceClass) -> Result<DeviceSpec, ContentError> {
    let missing = |field: &'static str| ContentError::MissingField {
        id: d.id.clone(),
        field,
    };
    let inapplicable = |field: &'static str| ContentError::InapplicableField {
        id: d.id.clone(),
        field,
    };
    let engine = matches!(class, DeviceClass::Engine);
    let tanklike = matches!(class, DeviceClass::Tank | DeviceClass::Battery);
    let motor = matches!(class, DeviceClass::Motor);
    if d.exhaust_velocity.is_some() && !engine {
        return Err(inapplicable("exhaust_velocity"));
    }
    if d.max_mass_flow.is_some() && !engine {
        return Err(inapplicable("max_mass_flow"));
    }
    if d.capacity.is_some() && !tanklike {
        return Err(inapplicable("capacity"));
    }
    if d.max_torque.is_some() && !motor {
        return Err(inapplicable("max_torque"));
    }
    if d.top_speed.is_some() && !motor {
        return Err(inapplicable("top_speed"));
    }
    if d.motor_mass.is_some() && !motor {
        return Err(inapplicable("motor_mass"));
    }
    if d.draw.is_some() && !motor {
        return Err(inapplicable("draw"));
    }
    Ok(match class {
        DeviceClass::Engine => DeviceSpec::Engine {
            exhaust_velocity: d
                .exhaust_velocity
                .ok_or_else(|| missing("exhaust_velocity"))?,
            max_mass_flow: d.max_mass_flow.ok_or_else(|| missing("max_mass_flow"))?,
        },
        DeviceClass::Tank => DeviceSpec::Tank {
            capacity: d.capacity.ok_or_else(|| missing("capacity"))?,
        },
        DeviceClass::Battery => DeviceSpec::Battery {
            capacity: d.capacity.ok_or_else(|| missing("capacity"))?,
        },
        DeviceClass::Motor => DeviceSpec::Motor {
            max_torque: d.max_torque.ok_or_else(|| missing("max_torque"))?,
            top_speed: d.top_speed.ok_or_else(|| missing("top_speed"))?,
            mass: d.motor_mass.ok_or_else(|| missing("motor_mass"))?,
            draw: d.draw.ok_or_else(|| missing("draw"))?,
        },
    })
}

/// The `surface_temperature_offset` sugar composed onto a resolved layer
/// stack (WI 892, plan-pinned rule): the offset applies to the **first
/// enabled material layer** in stack order, overwriting that layer's own
/// `temperature` param (body-local authoring is the more specific); if
/// material layers exist but **none is enabled**, the sugar is **discarded**
/// (an explicit disable is the stronger authoring — the kill switch keeps its
/// teeth); if **no material layer exists** (the pre-stack universal case), a
/// synthesized enabled layer with the well-known id `material` is appended at
/// the tail. Non-object params on the receiving layer are replaced by the
/// offset object (they were unreadable to the classifier anyway).
fn apply_temperature_sugar(layers: &mut Vec<crate::body_asset::SurfaceLayer>, offset: Option<f64>) {
    use crate::body_asset::{SurfaceLayer, SurfaceLayerType};
    let Some(offset) = offset else {
        return;
    };
    if let Some(layer) = layers
        .iter_mut()
        .find(|l| l.enabled && l.layer_type == SurfaceLayerType::Material)
    {
        match &mut layer.params {
            serde_json::Value::Object(map) => {
                map.insert("temperature".to_string(), serde_json::json!(offset));
            }
            other => *other = serde_json::json!({ "temperature": offset }),
        }
    } else if layers
        .iter()
        .any(|l| l.layer_type == SurfaceLayerType::Material)
    {
        // Material layers exist but every one is disabled: discarded.
    } else {
        layers.push(SurfaceLayer::well_known(
            SurfaceLayerType::Material,
            serde_json::json!({ "temperature": offset }),
        ));
    }
}
