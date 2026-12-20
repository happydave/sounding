//! Raw (authored) forms — permissive all-`Option` shapes the loader reads.

use super::error::ContentError;
use crate::bodygen::Archetype;
use serde::{Deserialize, Serialize};

/// The pack document as authored: manifest + record definitions.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawPack {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    pub(super) format: u32,
    /// The pack's identity.
    pub(super) id: String,
    /// The pack's own version — an opaque identity string in this slice.
    pub(super) version: String,
    /// Other pack ids this pack orders after (intra-phase determinism).
    #[serde(default)]
    pub(super) depends: Vec<String>,
    /// The authored records, any order (resolution is order-independent).
    pub(super) records: Vec<RawRecord>,
}

/// One authored record. The RON kind tag is the enum variant name.
#[derive(Debug, Clone, Deserialize)]
pub(super) enum RawRecord {
    Device(RawDevice),
    Material(RawMaterial),
    Resource(RawResource),
    Body(RawBody),
    /// Boxed — the flattened body recipe carries many more fields than the other
    /// raw records (fixed scalars + WI 883 archetype bands), so an unboxed variant
    /// would bloat every `RawRecord`.
    BodyRecipe(Box<RawBodyRecipe>),
    /// One element definition of a body's surface-layer stack (WI 892).
    SurfaceLayer(RawSurfaceLayer),
    /// A stellar definition (WI 943, universe-gen slice 1) — a **distinct**
    /// kind beside `BodyRecipe` (design review C4), never the body kind with
    /// a discriminator. Shares the ladder/`pin:`/provenance machinery.
    Star(RawStar),
}

/// A record kind — the override target-selector vocabulary.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum RecordKind {
    Device,
    Material,
    Resource,
    Body,
    BodyRecipe,
    SurfaceLayer,
    Star,
}

impl RawRecord {
    pub(super) fn id(&self) -> &str {
        match self {
            RawRecord::Device(r) => &r.id,
            RawRecord::Material(r) => &r.id,
            RawRecord::Resource(r) => &r.id,
            RawRecord::Body(r) => &r.id,
            RawRecord::BodyRecipe(r) => &r.id,
            RawRecord::SurfaceLayer(r) => &r.id,
            RawRecord::Star(r) => &r.id,
        }
    }
    pub(super) fn parent(&self) -> Option<&str> {
        match self {
            RawRecord::Device(r) => r.parent.as_deref(),
            RawRecord::Material(r) => r.parent.as_deref(),
            RawRecord::Resource(r) => r.parent.as_deref(),
            RawRecord::Body(r) => r.parent.as_deref(),
            RawRecord::BodyRecipe(r) => r.parent.as_deref(),
            RawRecord::SurfaceLayer(r) => r.parent.as_deref(),
            RawRecord::Star(r) => r.parent.as_deref(),
        }
    }
    pub(super) fn is_abstract(&self) -> bool {
        match self {
            RawRecord::Device(r) => r.is_abstract,
            RawRecord::Material(r) => r.is_abstract,
            RawRecord::Resource(r) => r.is_abstract,
            RawRecord::Body(r) => r.is_abstract,
            RawRecord::BodyRecipe(r) => r.is_abstract,
            RawRecord::SurfaceLayer(r) => r.is_abstract,
            RawRecord::Star(r) => r.is_abstract,
        }
    }
    pub(super) fn kind(&self) -> RecordKind {
        match self {
            RawRecord::Device(_) => RecordKind::Device,
            RawRecord::Material(_) => RecordKind::Material,
            RawRecord::Resource(_) => RecordKind::Resource,
            RawRecord::Body(_) => RecordKind::Body,
            RawRecord::BodyRecipe(_) => RecordKind::BodyRecipe,
            RawRecord::SurfaceLayer(_) => RecordKind::SurfaceLayer,
            RawRecord::Star(_) => RecordKind::Star,
        }
    }

    /// Child-over-parent field merge. `parent` must already be fully merged.
    /// Fails with [`ContentError::KindMismatch`] when the kinds differ.
    pub(super) fn merge_over(self, parent: &RawRecord) -> Result<RawRecord, ContentError> {
        match (self, parent) {
            (RawRecord::Device(c), RawRecord::Device(p)) => Ok(RawRecord::Device(c.merge_over(p))),
            (RawRecord::Material(c), RawRecord::Material(p)) => {
                Ok(RawRecord::Material(c.merge_over(p)))
            }
            (RawRecord::Resource(c), RawRecord::Resource(p)) => {
                Ok(RawRecord::Resource(c.merge_over(p)))
            }
            (RawRecord::Body(c), RawRecord::Body(p)) => Ok(RawRecord::Body(c.merge_over(p))),
            (RawRecord::BodyRecipe(c), RawRecord::BodyRecipe(p)) => {
                Ok(RawRecord::BodyRecipe(Box::new(c.merge_over(p))))
            }
            (RawRecord::SurfaceLayer(c), RawRecord::SurfaceLayer(p)) => {
                Ok(RawRecord::SurfaceLayer(c.merge_over(p)))
            }
            (RawRecord::Star(c), RawRecord::Star(p)) => Ok(RawRecord::Star(c.merge_over(p))),
            (c, p) => Err(ContentError::KindMismatch {
                child: c.id().to_string(),
                parent: p.id().to_string(),
            }),
        }
    }
}

/// The functional class a device record describes — the discriminator that
/// decides which physical fields apply. Ordered/hashable so it can key a
/// scenario's device-binding map (WI 550).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum DeviceClass {
    Engine,
    Tank,
    Battery,
    Motor,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawDevice {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    #[serde(default)]
    pub(super) class: Option<DeviceClass>,
    /// Bulk density, kg/m³ — cell-scaled mass, the WI 615 shape.
    #[serde(default)]
    pub(super) density: Option<f64>,
    // Engine (mirrors `propulsion::Engine`).
    #[serde(default)]
    pub(super) exhaust_velocity: Option<f64>,
    #[serde(default)]
    pub(super) max_mass_flow: Option<f64>,
    // Tank (kg) / Battery (J).
    #[serde(default)]
    pub(super) capacity: Option<f64>,
    // Motor (mirrors `powertrain::MotorSpec`).
    #[serde(default)]
    pub(super) max_torque: Option<f64>,
    #[serde(default)]
    pub(super) top_speed: Option<f64>,
    #[serde(default)]
    pub(super) motor_mass: Option<f64>,
    #[serde(default)]
    pub(super) draw: Option<f64>,
    /// Inert metadata tags (WI 548) — the first list field; a content-filter
    /// hook for later work. `None` inherits; an authored list replaces.
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawDevice {
    fn merge_over(self, p: &RawDevice) -> RawDevice {
        RawDevice {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            class: self.class.or(p.class),
            density: self.density.or(p.density),
            exhaust_velocity: self.exhaust_velocity.or(p.exhaust_velocity),
            max_mass_flow: self.max_mass_flow.or(p.max_mass_flow),
            capacity: self.capacity.or(p.capacity),
            max_torque: self.max_torque.or(p.max_torque),
            top_speed: self.top_speed.or(p.top_speed),
            motor_mass: self.motor_mass.or(p.motor_mass),
            draw: self.draw.or(p.draw),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawMaterial {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// kg/m³.
    #[serde(default)]
    pub(super) density: Option<f64>,
    /// Tensile strength, Pa.
    #[serde(default)]
    pub(super) strength: Option<f64>,
    // The thermal quad (required for concrete materials)…
    #[serde(default)]
    pub(super) specific_heat: Option<f64>,
    #[serde(default)]
    pub(super) conductivity: Option<f64>,
    #[serde(default)]
    pub(super) emissivity: Option<f64>,
    #[serde(default)]
    pub(super) max_temp: Option<f64>,
    // …plus the optional ablation trio (default 0 = non-ablative).
    #[serde(default)]
    pub(super) ablation_temp: Option<f64>,
    #[serde(default)]
    pub(super) latent_heat: Option<f64>,
    #[serde(default)]
    pub(super) ablator_fraction: Option<f64>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawMaterial {
    fn merge_over(self, p: &RawMaterial) -> RawMaterial {
        RawMaterial {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            density: self.density.or(p.density),
            strength: self.strength.or(p.strength),
            specific_heat: self.specific_heat.or(p.specific_heat),
            conductivity: self.conductivity.or(p.conductivity),
            emissivity: self.emissivity.or(p.emissivity),
            max_temp: self.max_temp.or(p.max_temp),
            ablation_temp: self.ablation_temp.or(p.ablation_temp),
            latent_heat: self.latent_heat.or(p.latent_heat),
            ablator_fraction: self.ablator_fraction.or(p.ablator_fraction),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawResource {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// kg/m³ where meaningful (a massless resource like charge omits it).
    #[serde(default)]
    pub(super) density: Option<f64>,
    /// Economy-facing tradability (inert until the economy sibling lands).
    #[serde(default)]
    pub(super) tradable: Option<bool>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawResource {
    fn merge_over(self, p: &RawResource) -> RawResource {
        RawResource {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            density: self.density.or(p.density),
            tradable: self.tradable.or(p.tradable),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawBody {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// World-building body-library slug this record points at. A body record
    /// **references** a library asset; it never defines body physical data.
    #[serde(default)]
    pub(super) body: Option<String>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawBody {
    fn merge_over(self, p: &RawBody) -> RawBody {
        RawBody {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            body: self.body.or_else(|| p.body.clone()),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

/// One element definition of a body's **surface-layer stack** (WI 892): a
/// stable-id, typed, switchable parameter carrier the ladder tunes like any
/// record. `layer_type` is **structural** (like `class`/`shape` — a
/// definition, not a tunable); `enabled` is the design's `disable` op
/// expressed as an ordinary Flag field (`set enabled=false` via the ladder);
/// the param fields are the union of the well-known types' keys, and
/// authoring an off-type param is loud (`InapplicableField`, the WI 884
/// posture). Bodies reference these records by id from `surface_stack`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawSurfaceLayer {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    pub(super) is_abstract: bool,
    /// Structural: which well-known type this layer is (`terrain`/`crater`/
    /// `material`).
    #[serde(default)]
    pub(super) layer_type: Option<String>,
    /// Default true; `false` = carried but read as absent (the kill switch).
    #[serde(default)]
    pub(super) enabled: Option<bool>,
    /// Crater: global density multiplier.
    #[serde(default)]
    pub(super) density: Option<f64>,
    /// Crater: global depth multiplier.
    #[serde(default)]
    pub(super) depth: Option<f64>,
    /// Material: classifier base-temperature offset, K.
    #[serde(default)]
    pub(super) temperature: Option<f64>,
    /// Material: moisture midpoint offset.
    #[serde(default)]
    pub(super) moisture: Option<f64>,
    /// Material: moisture deviation multiplier.
    #[serde(default)]
    pub(super) moisture_scale: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawSurfaceLayer {
    fn merge_over(self, p: &RawSurfaceLayer) -> RawSurfaceLayer {
        RawSurfaceLayer {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            layer_type: self.layer_type.or_else(|| p.layer_type.clone()),
            enabled: self.enabled.or(p.enabled),
            density: self.density.or(p.density),
            depth: self.depth.or(p.depth),
            temperature: self.temperature.or(p.temperature),
            moisture: self.moisture.or(p.moisture),
            moisture_scale: self.moisture_scale.or(p.moisture_scale),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

/// A **body recipe** (WI 881): the *intrinsic* definition of a celestial body as
/// composable content data — the flattened, ladder-tunable form of a
/// [`BodyAsset`]. Distinct from [`RawBody`], which is a placement-side *reference*
/// to a `body_library` slug (the asset ⊕ placement split, in the content layer).
/// Nested `BodyAsset` structure is flattened onto scalar slots so the ladder can
/// inherit/override each field; `validate` reassembles a `BodyAsset`. Axis is
/// fixed to +Z this slice (both `bodygen` and `earthlike` rotate about +Z);
/// axial tilt, moisture, and the ordered surface-layer stack are later slices.
///
/// Two resolve modes, discriminated by `shape` (WI 883):
/// - **Fixed** (no `shape`): the scalar fields below are the body directly (the
///   WI-881 path — `earthlike`, `earthlike_ice_age`).
/// - **Sampled** (`shape` set): an archetype. The `*_min`/`*_max` **band** fields
///   carry the parameter ranges; `validate` samples them at `surface_seed` via
///   [`bodygen::sample`], reproducing `bodygen::generate` for that shape. The
///   scalar fields are unused in this mode; only `name`, `surface_seed`, and the
///   shape's drawn bands are required. `shape` is structural (not an override
///   target) and inherits — so a concrete body `parent`-ing an archetype base
///   inherits its shape + bands and adds a seed.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawBodyRecipe {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// Archetype shape (WI 883). Absent ⇒ fixed body (scalar fields); present ⇒
    /// sampled body (band fields). Structural: selects the sampler branch and is
    /// never an override target.
    #[serde(default)]
    pub(super) shape: Option<Archetype>,
    /// Human-facing display name.
    #[serde(default)]
    pub(super) name: Option<String>,
    /// Gravitational parameter μ = G·M, m³/s².
    #[serde(default)]
    pub(super) mu: Option<f64>,
    /// Surface (sea-level) radius, metres.
    #[serde(default)]
    pub(super) radius: Option<f64>,
    /// Sidereal rotation period, seconds (`0.0` ⇒ non-rotating); axis is +Z.
    #[serde(default)]
    pub(super) rotation_period: Option<f64>,
    // Fluid medium (flattened) — see `fluid::FluidMedium`.
    #[serde(default)]
    pub(super) atmosphere_surface_density: Option<f64>,
    #[serde(default)]
    pub(super) atmosphere_surface_pressure: Option<f64>,
    #[serde(default)]
    pub(super) atmosphere_scale_height: Option<f64>,
    #[serde(default)]
    pub(super) ocean_surface_density: Option<f64>,
    #[serde(default)]
    pub(super) ocean_surface_pressure: Option<f64>,
    #[serde(default)]
    pub(super) ocean_density_gradient: Option<f64>,
    #[serde(default)]
    pub(super) gravity: Option<f64>,
    #[serde(default)]
    pub(super) atmosphere_temperature: Option<f64>,
    #[serde(default)]
    pub(super) ocean_temperature: Option<f64>,
    /// Master surface seed. A non-negative whole number (named-body seeds are
    /// small; stored as a number, cast to `u64` at validate).
    #[serde(default)]
    pub(super) surface_seed: Option<f64>,
    /// Biome classifier base-temperature offset, K (WI 870/875). Absent ⇒ the
    /// surface `material` resolves to JSON `null` (no override), matching a body
    /// with no per-asset offset; present ⇒ `{"temperature": offset}`.
    #[serde(default)]
    pub(super) surface_temperature_offset: Option<f64>,
    /// The ordered surface-layer stack, as `SurfaceLayer` record ids (WI 892).
    /// Application order is list order; the WI 879 id-keyed list ops splice it.
    #[serde(default)]
    pub(super) surface_stack: Option<Vec<String>>,
    /// Suppressed generator-drawn fields (WI 880, design I4 "do-not-generate"):
    /// recipe-vocabulary names from [`bodygen::SUPPRESSIBLE_FIELDS`]. Shaped
    /// recipes only. Each listed field is not drawn; its same-name scalar —
    /// admitted through the WI 884 mode wall for exactly these names — supplies
    /// the value. Inherits whole-value like every field; the `Suppress` ladder
    /// op appends to it (generic list ops cannot touch it).
    #[serde(default)]
    pub(super) suppress: Option<Vec<String>>,
    // Derivation inputs (WI 886) — the independent thermal/gas intent a fixed
    // recipe may author *instead of* pinning the derived medium fields:
    // T_surf = T_eq(nominal_insolation, bond_albedo) + greenhouse_delta_t;
    // density/scale-height follow by ideal gas / hydrostatics with
    // mean_molar_mass. Inapplicable on shaped recipes (bands own the medium).
    /// Intent-level insolation, W/m² ("as if at nominal orbit", design C1).
    #[serde(default)]
    pub(super) nominal_insolation: Option<f64>,
    /// Bond albedo, in `[0, 1)` — `1 − A` must stay positive for T_eq.
    #[serde(default)]
    pub(super) bond_albedo: Option<f64>,
    /// Greenhouse warming above equilibrium, K — finite, ≥ 0.
    #[serde(default)]
    pub(super) greenhouse_delta_t: Option<f64>,
    /// Mean molar mass of the atmosphere, kg/mol.
    #[serde(default)]
    pub(super) mean_molar_mass: Option<f64>,
    // Archetype bands (WI 883, re-vocabularied WI 889) — the `[min, max)`
    // ranges the sampler draws when `shape` is set. Each bound is an
    // independent, ladder-tunable field; a shape requires only the bounds it
    // draws (Moon: radius/gravity/rotation + insolation/albedo; Rocky adds
    // pressure/greenhouse/molar-mass; Ocean adds the two ocean bands). The
    // medium is **derived** from the drawn independents via `body_derive` —
    // there are no direct temperature/density/scale-height bands.
    #[serde(default)]
    pub(super) radius_min: Option<f64>,
    #[serde(default)]
    pub(super) radius_max: Option<f64>,
    #[serde(default)]
    pub(super) gravity_min: Option<f64>,
    #[serde(default)]
    pub(super) gravity_max: Option<f64>,
    #[serde(default)]
    pub(super) rotation_period_min: Option<f64>,
    #[serde(default)]
    pub(super) rotation_period_max: Option<f64>,
    #[serde(default)]
    pub(super) atmosphere_surface_pressure_min: Option<f64>,
    #[serde(default)]
    pub(super) atmosphere_surface_pressure_max: Option<f64>,
    #[serde(default)]
    pub(super) nominal_insolation_min: Option<f64>,
    #[serde(default)]
    pub(super) nominal_insolation_max: Option<f64>,
    #[serde(default)]
    pub(super) bond_albedo_min: Option<f64>,
    #[serde(default)]
    pub(super) bond_albedo_max: Option<f64>,
    #[serde(default)]
    pub(super) greenhouse_delta_t_min: Option<f64>,
    #[serde(default)]
    pub(super) greenhouse_delta_t_max: Option<f64>,
    #[serde(default)]
    pub(super) mean_molar_mass_min: Option<f64>,
    #[serde(default)]
    pub(super) mean_molar_mass_max: Option<f64>,
    #[serde(default)]
    pub(super) ocean_surface_density_min: Option<f64>,
    #[serde(default)]
    pub(super) ocean_surface_density_max: Option<f64>,
    #[serde(default)]
    pub(super) ocean_temperature_min: Option<f64>,
    #[serde(default)]
    pub(super) ocean_temperature_max: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawBodyRecipe {
    fn merge_over(self, p: &RawBodyRecipe) -> RawBodyRecipe {
        RawBodyRecipe {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            shape: self.shape.or(p.shape),
            name: self.name.or_else(|| p.name.clone()),
            mu: self.mu.or(p.mu),
            radius: self.radius.or(p.radius),
            rotation_period: self.rotation_period.or(p.rotation_period),
            atmosphere_surface_density: self
                .atmosphere_surface_density
                .or(p.atmosphere_surface_density),
            atmosphere_surface_pressure: self
                .atmosphere_surface_pressure
                .or(p.atmosphere_surface_pressure),
            atmosphere_scale_height: self.atmosphere_scale_height.or(p.atmosphere_scale_height),
            ocean_surface_density: self.ocean_surface_density.or(p.ocean_surface_density),
            ocean_surface_pressure: self.ocean_surface_pressure.or(p.ocean_surface_pressure),
            ocean_density_gradient: self.ocean_density_gradient.or(p.ocean_density_gradient),
            gravity: self.gravity.or(p.gravity),
            atmosphere_temperature: self.atmosphere_temperature.or(p.atmosphere_temperature),
            ocean_temperature: self.ocean_temperature.or(p.ocean_temperature),
            surface_seed: self.surface_seed.or(p.surface_seed),
            surface_temperature_offset: self
                .surface_temperature_offset
                .or(p.surface_temperature_offset),
            surface_stack: self.surface_stack.or_else(|| p.surface_stack.clone()),
            suppress: self.suppress.or_else(|| p.suppress.clone()),
            nominal_insolation: self.nominal_insolation.or(p.nominal_insolation),
            bond_albedo: self.bond_albedo.or(p.bond_albedo),
            greenhouse_delta_t: self.greenhouse_delta_t.or(p.greenhouse_delta_t),
            mean_molar_mass: self.mean_molar_mass.or(p.mean_molar_mass),
            radius_min: self.radius_min.or(p.radius_min),
            radius_max: self.radius_max.or(p.radius_max),
            gravity_min: self.gravity_min.or(p.gravity_min),
            gravity_max: self.gravity_max.or(p.gravity_max),
            rotation_period_min: self.rotation_period_min.or(p.rotation_period_min),
            rotation_period_max: self.rotation_period_max.or(p.rotation_period_max),
            atmosphere_surface_pressure_min: self
                .atmosphere_surface_pressure_min
                .or(p.atmosphere_surface_pressure_min),
            atmosphere_surface_pressure_max: self
                .atmosphere_surface_pressure_max
                .or(p.atmosphere_surface_pressure_max),
            nominal_insolation_min: self.nominal_insolation_min.or(p.nominal_insolation_min),
            nominal_insolation_max: self.nominal_insolation_max.or(p.nominal_insolation_max),
            bond_albedo_min: self.bond_albedo_min.or(p.bond_albedo_min),
            bond_albedo_max: self.bond_albedo_max.or(p.bond_albedo_max),
            greenhouse_delta_t_min: self.greenhouse_delta_t_min.or(p.greenhouse_delta_t_min),
            greenhouse_delta_t_max: self.greenhouse_delta_t_max.or(p.greenhouse_delta_t_max),
            mean_molar_mass_min: self.mean_molar_mass_min.or(p.mean_molar_mass_min),
            mean_molar_mass_max: self.mean_molar_mass_max.or(p.mean_molar_mass_max),
            ocean_surface_density_min: self
                .ocean_surface_density_min
                .or(p.ocean_surface_density_min),
            ocean_surface_density_max: self
                .ocean_surface_density_max
                .or(p.ocean_surface_density_max),
            ocean_temperature_min: self.ocean_temperature_min.or(p.ocean_temperature_min),
            ocean_temperature_max: self.ocean_temperature_max.or(p.ocean_temperature_max),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}

/// A **stellar record** (WI 943, universe-gen slice 1): the intrinsic
/// definition of a star as composable content. A distinct kind beside
/// [`RawBodyRecipe`] (design review C4) sharing the merge ladder, `pin:`
/// (pin-or-derive, the WI 886 semantics), and provenance machinery — with
/// **no surface-layer stack** and **no `suppress`** vocabulary.
///
/// Two resolve modes, mirroring the body fixed/sampled split but *without* a
/// `shape` discriminator (all stellar archetypes draw the same independent
/// trio, so there is exactly one sampled structure). Presence of **any** band
/// field selects sampled mode:
/// - **Fixed**: authors the scalar independents `mass`, `age`, `metallicity`
///   (+ optional derived-name pins). No `seed`.
/// - **Sampled**: authors the six band bounds plus a required `seed`; the
///   independents are drawn from the `"star/<field>"` streams
///   ([`bodygen::star_field_draw`]) and derivation runs on the drawn values
///   exactly as on fixed ones — one physics for both arms.
///
/// Independent (authored/override-targetable): mass (solar masses), age
/// (Gyr), metallicity ([Fe/H] dex), + the seed on sampled records. Derived
/// (pin-or-derive only): luminosity, effective temperature, radius,
/// main-sequence lifetime, habitable-zone bounds. Evolutionary stage is a
/// classification (age vs lifetime), not a field, and not pinnable.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawStar {
    pub(super) id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// Human-facing display name.
    #[serde(default)]
    pub(super) name: Option<String>,
    // Independents (fixed mode).
    /// Nominal solar masses; finite, strictly positive.
    #[serde(default)]
    pub(super) mass: Option<f64>,
    /// Age, Gyr; finite, ≥ 0.
    #[serde(default)]
    pub(super) age: Option<f64>,
    /// Metallicity [Fe/H], dex (0.0 = solar); finite (negative is legal — a
    /// signed log quantity).
    #[serde(default)]
    pub(super) metallicity: Option<f64>,
    // Derived-name pins (fixed mode only; each finite and strictly positive —
    // stricter than body pins, deliberately: a non-positive pin would poison
    // the downstream sqrt chains with NaN on a digested path).
    /// Pin: luminosity, nominal solar luminosities.
    #[serde(default)]
    pub(super) luminosity: Option<f64>,
    /// Pin: effective temperature, K.
    #[serde(default)]
    pub(super) effective_temperature: Option<f64>,
    /// Pin: radius, nominal solar radii.
    #[serde(default)]
    pub(super) radius: Option<f64>,
    /// Pin: main-sequence lifetime, Gyr.
    #[serde(default)]
    pub(super) main_sequence_lifetime: Option<f64>,
    /// Pin: habitable-zone inner bound, AU.
    #[serde(default)]
    pub(super) habitable_zone_inner: Option<f64>,
    /// Pin: habitable-zone outer bound, AU.
    #[serde(default)]
    pub(super) habitable_zone_outer: Option<f64>,
    // Bands (sampled mode) — all six required once any is present.
    #[serde(default)]
    pub(super) mass_min: Option<f64>,
    #[serde(default)]
    pub(super) mass_max: Option<f64>,
    #[serde(default)]
    pub(super) age_min: Option<f64>,
    #[serde(default)]
    pub(super) age_max: Option<f64>,
    #[serde(default)]
    pub(super) metallicity_min: Option<f64>,
    #[serde(default)]
    pub(super) metallicity_max: Option<f64>,
    /// Variation seed (sampled mode; the authored-seed rule verbatim: whole,
    /// ≥ 0, ≤ 2^53 — hard error outside).
    #[serde(default)]
    pub(super) seed: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    pub(super) tags: Option<Vec<String>>,
}

impl RawStar {
    fn merge_over(self, p: &RawStar) -> RawStar {
        RawStar {
            id: self.id,
            parent: self.parent,
            is_abstract: self.is_abstract,
            name: self.name.or_else(|| p.name.clone()),
            mass: self.mass.or(p.mass),
            age: self.age.or(p.age),
            metallicity: self.metallicity.or(p.metallicity),
            luminosity: self.luminosity.or(p.luminosity),
            effective_temperature: self.effective_temperature.or(p.effective_temperature),
            radius: self.radius.or(p.radius),
            main_sequence_lifetime: self.main_sequence_lifetime.or(p.main_sequence_lifetime),
            habitable_zone_inner: self.habitable_zone_inner.or(p.habitable_zone_inner),
            habitable_zone_outer: self.habitable_zone_outer.or(p.habitable_zone_outer),
            mass_min: self.mass_min.or(p.mass_min),
            mass_max: self.mass_max.or(p.mass_max),
            age_min: self.age_min.or(p.age_min),
            age_max: self.age_max.or(p.age_max),
            metallicity_min: self.metallicity_min.or(p.metallicity_min),
            metallicity_max: self.metallicity_max.or(p.metallicity_max),
            seed: self.seed.or(p.seed),
            tags: self.tags.or_else(|| p.tags.clone()),
        }
    }
}
