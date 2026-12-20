//! The recipe field vocabulary (WI 948): the independent/derived partition,
//! named once per record kind so every consumer that enumerates these names
//! (the mode walls, the override vocabulary, `FixedBodyInputs` retention, the
//! `check` report tables, the system_emit U1 scan) welds to one source. A
//! name added here without extending a welded consumer fails a test naming
//! it (`content/vocabulary_tests.rs`, plus the consumers' own).

use crate::bodygen;

/// The fixed-mode **independents** a `BodyRecipe` must author: the six the
/// medium cascade (`body_derive::resolve_fixed_medium`) requires, plus
/// `rotation_period` (consumed directly into `Rotation`, not by the
/// cascade). Mode-relative: in sampled mode five of these are drawn (see
/// [`BODY_SAMPLED_DRAWN`]) and `mu` / `ocean_density_gradient` are determined.
pub const BODY_FIXED_INDEPENDENTS: [&str; 7] = [
    "mu",
    "radius",
    "rotation_period",
    "atmosphere_surface_pressure",
    "ocean_surface_density",
    "ocean_density_gradient",
    "ocean_temperature",
];

/// The thermal/gas **derivation inputs** (WI 886) a fixed recipe may author
/// instead of pinning the derived medium — required only where an unpinned
/// derived field consumes them. In sampled mode all four are drawn.
pub const BODY_DERIVATION_INPUTS: [&str; 4] = [
    "nominal_insolation",
    "bond_albedo",
    "greenhouse_delta_t",
    "mean_molar_mass",
];

/// The fixed-mode **derived** set — pin-or-derive (WI 886): an authored
/// value holds exactly, an absent one is computed by its named relation.
/// Mode-relative: `gravity` is derived here but *drawn* in sampled mode.
pub const BODY_FIXED_DERIVED: [&str; 5] = [
    "gravity",
    "atmosphere_temperature",
    "atmosphere_surface_density",
    "atmosphere_scale_height",
    "ocean_surface_pressure",
];

/// The sampled-mode **drawn** set, recipe vocabulary — the archetype *union*
/// (Moon draws the first five, RockyPlanet eight, OceanWorld all ten:
/// `bodygen::suppressible_fields`); these are the names `suppress` may veto.
/// Named from the draw side, never copied — the draw-side list is welded to
/// `bodygen::sample` by its own test.
pub const BODY_SAMPLED_DRAWN: &[&str] = &bodygen::SUPPRESSIBLE_FIELDS;

/// The sampled-mode **determined** set — never drawn, never authorable on a
/// shaped record: `mu` (= g·r²), the four medium relations, and
/// `ocean_density_gradient` (archetype-fixed / `gate_ocean`). Exactly the
/// complement of [`BODY_SAMPLED_DRAWN`] within the sixteen fixed scalars
/// (pinned by test).
pub const BODY_SAMPLED_DERIVED: [&str; 6] = [
    "mu",
    "atmosphere_temperature",
    "atmosphere_surface_density",
    "atmosphere_scale_height",
    "ocean_surface_pressure",
    "ocean_density_gradient",
];

/// The band-bound suffixes: every drawn name `f` has bands `f_min` / `f_max`.
pub const BAND_SUFFIXES: [&str; 2] = ["_min", "_max"];

/// The `BodyRecipe` override-vocabulary names that are neither physical
/// scalars nor bands: identity, seed, the classifier sugar, the layer
/// stack, the suppress marks, tags.
pub const BODY_NON_PHYSICAL_FIELDS: [&str; 6] = [
    "name",
    "surface_seed",
    "surface_temperature_offset",
    "surface_stack",
    "suppress",
    "tags",
];

/// The stellar **independents** (mass, age, metallicity) — named from the
/// draw side (`bodygen::STAR_DRAWN_FIELDS`; draw order = report order).
pub const STAR_INDEPENDENTS: &[&str] = &bodygen::STAR_DRAWN_FIELDS;

/// The stellar **derived** set — pin-or-derive on fixed stars, never
/// authorable on sampled ones.
pub const STAR_DERIVED: [&str; 6] = [
    "luminosity",
    "effective_temperature",
    "radius",
    "main_sequence_lifetime",
    "habitable_zone_inner",
    "habitable_zone_outer",
];

/// The `Star` override-vocabulary names that are neither physical scalars
/// nor bands.
pub const STAR_NON_PHYSICAL_FIELDS: [&str; 3] = ["name", "seed", "tags"];

/// The band-bound names of a drawn set: `f_min`, `f_max` per name, in
/// drawn order.
pub fn band_names(drawn: &[&str]) -> Vec<String> {
    drawn
        .iter()
        .flat_map(|f| BAND_SUFFIXES.iter().map(move |s| format!("{f}{s}")))
        .collect()
}

/// The body mode wall's fixed-mode scalars (WI 884), in the order an
/// authoring error names them. Its *set* is pinned to
/// `BODY_FIXED_INDEPENDENTS ∪ BODY_DERIVATION_INPUTS ∪ BODY_FIXED_DERIVED`
/// by test (WI 948) — the order is the wall's own.
pub(super) const BODY_WALL_FIXED_SCALARS: [&str; 16] = [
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
    "nominal_insolation",
    "bond_albedo",
    "greenhouse_delta_t",
    "mean_molar_mass",
];

/// The body mode wall's band bounds, in table order; set pinned to
/// `band_names(BODY_SAMPLED_DRAWN)` by test.
pub(super) const BODY_WALL_BAND_FIELDS: [&str; 20] = [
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
];

/// The star mode wall's fixed-mode scalars (independents, then the derived
/// pins), in the order an authoring error names them; set pinned to
/// `STAR_INDEPENDENTS ∪ STAR_DERIVED` by test.
pub(super) const STAR_WALL_FIXED_SCALARS: [&str; 9] = [
    "mass",
    "age",
    "metallicity",
    "luminosity",
    "effective_temperature",
    "radius",
    "main_sequence_lifetime",
    "habitable_zone_inner",
    "habitable_zone_outer",
];

/// The star mode wall's band bounds; set pinned to
/// `band_names(STAR_INDEPENDENTS)` by test.
pub(super) const STAR_WALL_BAND_FIELDS: [&str; 6] = [
    "mass_min",
    "mass_max",
    "age_min",
    "age_max",
    "metallicity_min",
    "metallicity_max",
];
