//! Field access — one table drives ops, shadow capture, and provenance walks.

use super::catalog::ProvValue;
use super::raw::{RawRecord, RecordKind};

/// A mutable, typed view of one raw-record field.
pub(super) enum Slot<'a> {
    Num(&'a mut Option<f64>),
    Flag(&'a mut Option<bool>),
    Text(&'a mut Option<String>),
    List(&'a mut Option<Vec<String>>),
}

impl Slot<'_> {
    pub(super) fn value(&self) -> Option<ProvValue> {
        match self {
            Slot::Num(v) => v.map(ProvValue::Number),
            Slot::Flag(v) => v.map(ProvValue::Bool),
            Slot::Text(v) => (**v).clone().map(ProvValue::Text),
            Slot::List(v) => (**v).clone().map(ProvValue::List),
        }
    }
}

/// The overridable fields of a record, as `(name, slot)` accessors. One table
/// per kind; drives op application and the per-field provenance walk alike.
pub(super) fn slot<'a>(rec: &'a mut RawRecord, field: &str) -> Option<Slot<'a>> {
    match rec {
        RawRecord::Device(d) => match field {
            "density" => Some(Slot::Num(&mut d.density)),
            "exhaust_velocity" => Some(Slot::Num(&mut d.exhaust_velocity)),
            "max_mass_flow" => Some(Slot::Num(&mut d.max_mass_flow)),
            "capacity" => Some(Slot::Num(&mut d.capacity)),
            "max_torque" => Some(Slot::Num(&mut d.max_torque)),
            "top_speed" => Some(Slot::Num(&mut d.top_speed)),
            "motor_mass" => Some(Slot::Num(&mut d.motor_mass)),
            "draw" => Some(Slot::Num(&mut d.draw)),
            "tags" => Some(Slot::List(&mut d.tags)),
            _ => None,
        },
        RawRecord::Material(m) => match field {
            "density" => Some(Slot::Num(&mut m.density)),
            "strength" => Some(Slot::Num(&mut m.strength)),
            "specific_heat" => Some(Slot::Num(&mut m.specific_heat)),
            "conductivity" => Some(Slot::Num(&mut m.conductivity)),
            "emissivity" => Some(Slot::Num(&mut m.emissivity)),
            "max_temp" => Some(Slot::Num(&mut m.max_temp)),
            "ablation_temp" => Some(Slot::Num(&mut m.ablation_temp)),
            "latent_heat" => Some(Slot::Num(&mut m.latent_heat)),
            "ablator_fraction" => Some(Slot::Num(&mut m.ablator_fraction)),
            "tags" => Some(Slot::List(&mut m.tags)),
            _ => None,
        },
        RawRecord::Resource(r) => match field {
            "density" => Some(Slot::Num(&mut r.density)),
            "tradable" => Some(Slot::Flag(&mut r.tradable)),
            "tags" => Some(Slot::List(&mut r.tags)),
            _ => None,
        },
        RawRecord::Body(b) => match field {
            "body" => Some(Slot::Text(&mut b.body)),
            "tags" => Some(Slot::List(&mut b.tags)),
            _ => None,
        },
        RawRecord::BodyRecipe(b) => match field {
            "name" => Some(Slot::Text(&mut b.name)),
            "mu" => Some(Slot::Num(&mut b.mu)),
            "radius" => Some(Slot::Num(&mut b.radius)),
            "rotation_period" => Some(Slot::Num(&mut b.rotation_period)),
            "atmosphere_surface_density" => Some(Slot::Num(&mut b.atmosphere_surface_density)),
            "atmosphere_surface_pressure" => Some(Slot::Num(&mut b.atmosphere_surface_pressure)),
            "atmosphere_scale_height" => Some(Slot::Num(&mut b.atmosphere_scale_height)),
            "ocean_surface_density" => Some(Slot::Num(&mut b.ocean_surface_density)),
            "ocean_surface_pressure" => Some(Slot::Num(&mut b.ocean_surface_pressure)),
            "ocean_density_gradient" => Some(Slot::Num(&mut b.ocean_density_gradient)),
            "gravity" => Some(Slot::Num(&mut b.gravity)),
            "atmosphere_temperature" => Some(Slot::Num(&mut b.atmosphere_temperature)),
            "ocean_temperature" => Some(Slot::Num(&mut b.ocean_temperature)),
            "surface_seed" => Some(Slot::Num(&mut b.surface_seed)),
            "surface_temperature_offset" => Some(Slot::Num(&mut b.surface_temperature_offset)),
            "surface_stack" => Some(Slot::List(&mut b.surface_stack)),
            "suppress" => Some(Slot::List(&mut b.suppress)),
            "nominal_insolation" => Some(Slot::Num(&mut b.nominal_insolation)),
            "bond_albedo" => Some(Slot::Num(&mut b.bond_albedo)),
            "greenhouse_delta_t" => Some(Slot::Num(&mut b.greenhouse_delta_t)),
            "mean_molar_mass" => Some(Slot::Num(&mut b.mean_molar_mass)),
            "radius_min" => Some(Slot::Num(&mut b.radius_min)),
            "radius_max" => Some(Slot::Num(&mut b.radius_max)),
            "gravity_min" => Some(Slot::Num(&mut b.gravity_min)),
            "gravity_max" => Some(Slot::Num(&mut b.gravity_max)),
            "rotation_period_min" => Some(Slot::Num(&mut b.rotation_period_min)),
            "rotation_period_max" => Some(Slot::Num(&mut b.rotation_period_max)),
            "atmosphere_surface_pressure_min" => {
                Some(Slot::Num(&mut b.atmosphere_surface_pressure_min))
            }
            "atmosphere_surface_pressure_max" => {
                Some(Slot::Num(&mut b.atmosphere_surface_pressure_max))
            }
            "nominal_insolation_min" => Some(Slot::Num(&mut b.nominal_insolation_min)),
            "nominal_insolation_max" => Some(Slot::Num(&mut b.nominal_insolation_max)),
            "bond_albedo_min" => Some(Slot::Num(&mut b.bond_albedo_min)),
            "bond_albedo_max" => Some(Slot::Num(&mut b.bond_albedo_max)),
            "greenhouse_delta_t_min" => Some(Slot::Num(&mut b.greenhouse_delta_t_min)),
            "greenhouse_delta_t_max" => Some(Slot::Num(&mut b.greenhouse_delta_t_max)),
            "mean_molar_mass_min" => Some(Slot::Num(&mut b.mean_molar_mass_min)),
            "mean_molar_mass_max" => Some(Slot::Num(&mut b.mean_molar_mass_max)),
            "ocean_surface_density_min" => Some(Slot::Num(&mut b.ocean_surface_density_min)),
            "ocean_surface_density_max" => Some(Slot::Num(&mut b.ocean_surface_density_max)),
            "ocean_temperature_min" => Some(Slot::Num(&mut b.ocean_temperature_min)),
            "ocean_temperature_max" => Some(Slot::Num(&mut b.ocean_temperature_max)),
            "tags" => Some(Slot::List(&mut b.tags)),
            _ => None,
        },
        RawRecord::SurfaceLayer(l) => match field {
            "enabled" => Some(Slot::Flag(&mut l.enabled)),
            "density" => Some(Slot::Num(&mut l.density)),
            "depth" => Some(Slot::Num(&mut l.depth)),
            "temperature" => Some(Slot::Num(&mut l.temperature)),
            "moisture" => Some(Slot::Num(&mut l.moisture)),
            "moisture_scale" => Some(Slot::Num(&mut l.moisture_scale)),
            "tags" => Some(Slot::List(&mut l.tags)),
            _ => None,
        },
        RawRecord::Star(s) => match field {
            "name" => Some(Slot::Text(&mut s.name)),
            "mass" => Some(Slot::Num(&mut s.mass)),
            "age" => Some(Slot::Num(&mut s.age)),
            "metallicity" => Some(Slot::Num(&mut s.metallicity)),
            "luminosity" => Some(Slot::Num(&mut s.luminosity)),
            "effective_temperature" => Some(Slot::Num(&mut s.effective_temperature)),
            "radius" => Some(Slot::Num(&mut s.radius)),
            "main_sequence_lifetime" => Some(Slot::Num(&mut s.main_sequence_lifetime)),
            "habitable_zone_inner" => Some(Slot::Num(&mut s.habitable_zone_inner)),
            "habitable_zone_outer" => Some(Slot::Num(&mut s.habitable_zone_outer)),
            "mass_min" => Some(Slot::Num(&mut s.mass_min)),
            "mass_max" => Some(Slot::Num(&mut s.mass_max)),
            "age_min" => Some(Slot::Num(&mut s.age_min)),
            "age_max" => Some(Slot::Num(&mut s.age_max)),
            "metallicity_min" => Some(Slot::Num(&mut s.metallicity_min)),
            "metallicity_max" => Some(Slot::Num(&mut s.metallicity_max)),
            "seed" => Some(Slot::Num(&mut s.seed)),
            "tags" => Some(Slot::List(&mut s.tags)),
            _ => None,
        },
    }
}

/// The overridable field names of a kind (drives the provenance walk).
pub(super) fn field_names(kind: RecordKind) -> &'static [&'static str] {
    match kind {
        RecordKind::Device => &[
            "density",
            "exhaust_velocity",
            "max_mass_flow",
            "capacity",
            "max_torque",
            "top_speed",
            "motor_mass",
            "draw",
            "tags",
        ],
        RecordKind::Material => &[
            "density",
            "strength",
            "specific_heat",
            "conductivity",
            "emissivity",
            "max_temp",
            "ablation_temp",
            "latent_heat",
            "ablator_fraction",
            "tags",
        ],
        RecordKind::Resource => &["density", "tradable", "tags"],
        RecordKind::Body => &["body", "tags"],
        RecordKind::BodyRecipe => &[
            "name",
            "mu",
            "radius",
            "rotation_period",
            "atmosphere_surface_density",
            "atmosphere_surface_pressure",
            "atmosphere_scale_height",
            "ocean_surface_density",
            "ocean_surface_pressure",
            "ocean_density_gradient",
            "gravity",
            "atmosphere_temperature",
            "ocean_temperature",
            "surface_seed",
            "surface_temperature_offset",
            "nominal_insolation",
            "bond_albedo",
            "greenhouse_delta_t",
            "mean_molar_mass",
            "radius_min",
            "radius_max",
            "gravity_min",
            "gravity_max",
            "rotation_period_min",
            "rotation_period_max",
            "atmosphere_surface_pressure_min",
            "atmosphere_surface_pressure_max",
            "nominal_insolation_min",
            "nominal_insolation_max",
            "bond_albedo_min",
            "bond_albedo_max",
            "greenhouse_delta_t_min",
            "greenhouse_delta_t_max",
            "mean_molar_mass_min",
            "mean_molar_mass_max",
            "ocean_surface_density_min",
            "ocean_surface_density_max",
            "ocean_temperature_min",
            "ocean_temperature_max",
            "surface_stack",
            "suppress",
            "tags",
        ],
        RecordKind::SurfaceLayer => &[
            "enabled",
            "density",
            "depth",
            "temperature",
            "moisture",
            "moisture_scale",
            "tags",
        ],
        RecordKind::Star => &[
            "name",
            "mass",
            "age",
            "metallicity",
            "luminosity",
            "effective_temperature",
            "radius",
            "main_sequence_lifetime",
            "habitable_zone_inner",
            "habitable_zone_outer",
            "mass_min",
            "mass_max",
            "age_min",
            "age_max",
            "metallicity_min",
            "metallicity_max",
            "seed",
            "tags",
        ],
    }
}

/// Read a field's current raw value without mutating (provenance walk).
pub(super) fn peek(rec: &RawRecord, field: &str) -> Option<Option<ProvValue>> {
    // Safe: `slot` only hands out references; we clone the value and drop it.
    let mut clone = rec.clone();
    slot(&mut clone, field).map(|s| s.value())
}

/// Whether `field` is authored (present) on a raw record — the mode walls'
/// presence probe (WI 948), by name through the same `slot` table the
/// ladder uses. Takes the caller's one clone so a wall scan clones once.
pub(super) fn authored(rec: &mut RawRecord, field: &str) -> bool {
    slot(rec, field).is_some_and(|s| s.value().is_some())
}

/// An authored numeric field's value, by name (`None` = absent, or not a
/// numeric slot).
pub(super) fn authored_number(rec: &mut RawRecord, field: &str) -> Option<f64> {
    match slot(rec, field) {
        Some(Slot::Num(v)) => *v,
        _ => None,
    }
}
