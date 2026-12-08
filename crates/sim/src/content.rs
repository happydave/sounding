//! Content catalog + RON asset packs: loader, override model, merge ladder (WIs 547/548).
//!
//! The foundation of the content layer (content aspect, Slice 0): a flat
//! namespace of **typed, identified records** — devices, materials, resources,
//! and body *references* — that the simulation will look up by id instead of
//! hardcoding instances. Records carry **real physical parameters only** (the
//! quantities the sim already consumes: a material *is* a [`Material`], an
//! engine spec mirrors [`crate::propulsion::Engine`], a motor spec mirrors
//! [`crate::powertrain::MotorSpec`]); balance scalars arrive with WI 549 and
//! are **never** stored here.
//!
//! An **asset pack** is a versioned, hand-authored RON document: a manifest
//! (id + version + content-format version + optional `depends`) plus records.
//! Records support ParentName-style **abstract-base inheritance** (the
//! CDDA/RimWorld pattern): a record may name a `parent` of the same kind;
//! unset fields inherit the parent's resolved values, declared fields
//! override, and resolution happens **after** the whole composition is read,
//! so declaration order never matters. A parent may be abstract *or* concrete
//! — `abstract: true` controls only whether the record appears in the
//! resolved catalog.
//!
//! **The override model + merge ladder (WI 548).** Every tunable field is
//! reachable by one field-operation mechanism — **set / multiply / extend /
//! delete** over an inherited base, with the proportional **multiply** as the
//! first-class tuning primitive; **suppress** (WI 880, design I4) is the
//! body-recipe-specific "do not generate" marker, distinct from delete in
//! both semantics and provenance (a suppressed drawn field is supplied by its
//! same-name explicit scalar instead of its seeded draw). Overrides live in **override sets** (RON
//! documents declaring a source id + a **phase**) and resolve through the
//! deterministic **named-phase ladder**: settings (reserved for WI 549) →
//! base packs (record *definitions*) → pack-to-pack patches → scenario →
//! player/local — never by file-discovery or input order. Within a phase,
//! sources order by declared dependencies (topological) then stable id;
//! later writes win and every displaced value is recorded. **The ladder runs
//! on raw (pre-inheritance) records**, so an override targeting an abstract
//! base *re-flows to every variant* (the design's bulk-tuning-by-one-line
//! property); inheritance then resolves, then validation. Structural fields
//! (`id`, `parent`, `abstract`, `class`) are not override targets — overrides
//! tune values, never topology.
//!
//! **Per-value provenance:** every resolved value traces to the source +
//! phase that produced it, with the ordered chain of values it shadowed
//! (newest displaced first, down to the pack-authored original or an explicit
//! `Unset`). Inherited fields carry the provenance of the value they
//! inherited, so a variant tuned via its base still traces to that override.
//!
//! **Content is data, never code** (untrusted-pack safety): the loader
//! deserializes and validates; nothing in a pack can execute. Failures are
//! **loud and typed** — parse errors, an unknown format version, duplicate
//! ids/sources, unknown dependencies or dependency cycles, unknown or cyclic
//! or kind-mismatched parents, unknown/structural/type-mismatched override
//! targets, and missing or inapplicable fields all fail the load naming the
//! offender; records are never silently skipped. Unknown fields and unknown
//! record kinds are rejected (authored artifacts deserve typo-loudness;
//! forward-compat relaxation is a deliberate later migration decision, unlike
//! the reserved-container idiom of [`crate::persist`], which serves
//! machine-written saves).
//!
//! The pack **format version** ([`CONTENT_FORMAT_VERSION`]) is a separate
//! line from [`crate::persist::FORMAT_VERSION`]: authored packs and
//! machine-written saves are different artifact classes with different
//! migration pressure. Adding the override-set document type followed
//! `persist`'s additive rule (existing pack files are unchanged). A pack's
//! own `version` field is an opaque identity string in this slice.
//!
//! **Body records reference, never define** (content design Currency Addendum
//! 2026-07-02): a body record carries the identity of a world-building
//! library asset ([`crate::body_library`] slug); world-building owns body
//! data, content composes it.
//!
//! Merging is **deterministic**: ordering is a function of declared phases,
//! dependencies, and ids only, and the catalog is ordered storage — the same
//! documents produce the same catalog in any input order (asserted in test).
//! Headless and rendering-free. The sim does not consume the catalog yet
//! (WI 550's scope).

use crate::body_asset::{BodyAsset, Rotation, SurfaceRecipe};
use crate::body_derive;
use crate::bodygen::{self, Archetype, ArchetypeBands};
use crate::star_derive;
use crate::voxel::{Material, Thermal};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::fmt;
use std::path::Path;
use std::sync::OnceLock;

/// Version of the authored content-document *format* (packs and override
/// sets; not of any pack's content). Rejected loudly when a document declares
/// anything else. Increments only on a schema change to the document shapes.
///
/// History: 1 = through WI 892. 2 = WI 889 — the archetype band vocabulary
/// swapped to the drawn independent set (`nominal_insolation` / `bond_albedo`
/// / `greenhouse_delta_t` / `mean_molar_mass` band pairs replace the direct
/// `atmosphere_surface_density`/`_scale_height`/`_temperature` pairs), the
/// project's first non-additive pack-grammar change. Stale packs are refused
/// **by version** via the header-first probe in `merge_composition` (the
/// [`crate::persist`] two-stage-probe pattern) — never by an incidental
/// unknown-field parse error. WI 880 (the `suppress` op + record field) was
/// **additive** — every format-2 document resolves unchanged — so the
/// version did not move.
pub const CONTENT_FORMAT_VERSION: u32 = 2;

/// Field names that overrides may never target: record identity and
/// inheritance topology are definitions, not tunables.
const STRUCTURAL_FIELDS: [&str; 6] = ["id", "parent", "abstract", "class", "shape", "layer_type"];

/// The largest integer an authored (f64 Num) `surface_seed` may carry: 2^53,
/// the ceiling of exact integer representation in an f64. Above it the slot
/// silently loses precision, so validation rejects it loudly instead (WI 891,
/// parked decision (b) from WIs 881/883).
pub(crate) const MAX_AUTHORED_SEED: f64 = 9_007_199_254_740_992.0;

// ---------------------------------------------------------------------------
// The recipe field vocabulary (WI 948): the independent/derived partition,
// named once per record kind so every consumer that enumerates these names
// (the mode walls, the override vocabulary, `FixedBodyInputs` retention, the
// `check` report tables, the system_emit U1 scan) welds to one source. A
// name added here without extending a welded consumer fails a test naming
// it (`vocabulary_tests` at the end of this file, plus the consumers' own).
// ---------------------------------------------------------------------------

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
const BODY_WALL_FIXED_SCALARS: [&str; 16] = [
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
const BODY_WALL_BAND_FIELDS: [&str; 20] = [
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
const STAR_WALL_FIXED_SCALARS: [&str; 9] = [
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
const STAR_WALL_BAND_FIELDS: [&str; 6] = [
    "mass_min",
    "mass_max",
    "age_min",
    "age_max",
    "metallicity_min",
    "metallicity_max",
];

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

/// Why a composition failed to load. Every variant names its offender — a
/// merge never completes partially and records are never silently dropped.
#[derive(Debug)]
pub enum ContentError {
    /// A document file could not be read.
    Io(std::io::Error),
    /// RON text failed to parse (includes position context from `ron`).
    Parse(String),
    /// A document declares a content-format version this build does not know.
    Format { found: u32 },
    /// Two records share an id (the namespace is flat across kinds and packs).
    DuplicateId { id: String },
    /// Two source documents (packs / override sets) share an id.
    DuplicateSource { id: String },
    /// A source names a dependency that is not among the supplied documents
    /// (packs depend on packs; override sets on same-phase sets).
    UnknownDependency { source: String, depends_on: String },
    /// Source dependencies form a cycle.
    DependencyCycle { source: String },
    /// A record names a parent id that does not exist in the composition.
    UnknownParent { child: String, parent: String },
    /// A record names a parent of a different record kind.
    KindMismatch { child: String, parent: String },
    /// A record's inheritance chain loops (including naming itself).
    Cycle { id: String },
    /// A concrete (non-abstract) record is missing a required physical field
    /// after inheritance resolution.
    MissingField { id: String, field: &'static str },
    /// A device record carries a field that does not apply to its class
    /// (an authoring error caught loudly, like unknown fields).
    InapplicableField { id: String, field: &'static str },
    /// A derivation input is outside its physical domain (WI 886: a bond
    /// albedo above 1, a non-positive molar mass/radius, a negative
    /// insolation, a non-positive surface temperature feeding the gas
    /// relations) — no non-finite or unphysical value may enter a resolved
    /// body.
    UnphysicalValue { id: String, field: &'static str },
    /// A body recipe's `surface_stack` names a record that does not exist as
    /// a concrete record (unknown id, or an abstract base — those are
    /// inheritance targets, not content) (WI 892).
    UnknownStackLayer { body: String, layer: String },
    /// A body recipe's `surface_stack` names a record of another kind.
    StackLayerWrongKind { body: String, layer: String },
    /// A body recipe's `surface_stack` names the same layer twice — by-id
    /// addressing would be ambiguous.
    DuplicateStackLayer { body: String, layer: String },
    /// A surface layer declares a `layer_type` this build does not know.
    UnknownLayerType { id: String, layer_type: String },
    /// A `suppress` names a field that is not generator-drawn (WI 880) —
    /// suppression applies to the drawn independents only (design I2);
    /// derived quantities and non-body fields have nothing to suppress.
    NotSuppressible { record: String, field: String },
    /// An override's target matches nothing (unknown record id or base id).
    UnknownTarget { target: String },
    /// An override names a field the targeted record's kind does not have.
    UnknownField { record: String, field: String },
    /// An override targets a structural field (identity/topology — not tunable).
    StructuralField { record: String, field: String },
    /// An override's operation does not fit the field's type.
    TypeMismatch {
        record: String,
        field: String,
        op: &'static str,
    },
    /// `multiply`/`extend`/`delete` hit a field with no value at that point in
    /// the ladder (the value flows from a parent later — target the defining
    /// base instead, which re-flows to every variant).
    UnsetField { record: String, field: String },
    /// `delete` named a list element that is not present.
    AbsentElement {
        record: String,
        field: String,
        element: String,
    },
    /// Two settings scalars share a name (one frozen value per name; the
    /// scenario is a *source of* settings documents and same-phase name
    /// collisions stay a loud authoring error — design doctrine, WI 800).
    DuplicateScalar { name: String },
    /// A settings scalar's factor is not finite and strictly positive — ×0
    /// and negatives cannot express a physical modification in a
    /// multiply-only grammar (WI 550).
    InvalidScalarFactor { name: String, factor: f64 },
    /// A balance scalar's bound field has no content-defined value when the
    /// settings bake applies — the scalar would *originate* a physical
    /// quantity rather than modify one (the physical-truth seam, WI 549).
    SeamViolation {
        scalar: String,
        record: String,
        field: String,
    },
    /// A record references something outside the catalog that does not
    /// resolve (today: a body record's world-building library slug; WI 550
    /// extends this to scenario → pack/blueprint references).
    UnresolvedReference { record: String, reference: String },
}

impl fmt::Display for ContentError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ContentError::Io(e) => write!(f, "content document io error: {e}"),
            ContentError::Parse(msg) => write!(f, "content document parse error: {msg}"),
            ContentError::Format { found } => write!(
                f,
                "unsupported content format version {found} (this build reads {CONTENT_FORMAT_VERSION})"
            ),
            ContentError::DuplicateId { id } => write!(f, "duplicate record id `{id}`"),
            ContentError::DuplicateSource { id } => write!(f, "duplicate source id `{id}`"),
            ContentError::UnknownDependency { source, depends_on } => {
                write!(f, "source `{source}` depends on unknown source `{depends_on}`")
            }
            ContentError::DependencyCycle { source } => {
                write!(f, "dependency cycle through source `{source}`")
            }
            ContentError::UnknownParent { child, parent } => {
                write!(f, "record `{child}` names unknown parent `{parent}`")
            }
            ContentError::KindMismatch { child, parent } => {
                write!(f, "record `{child}` names parent `{parent}` of a different kind")
            }
            ContentError::Cycle { id } => write!(f, "inheritance cycle through record `{id}`"),
            ContentError::MissingField { id, field } => {
                write!(f, "record `{id}` is missing required field `{field}`")
            }
            ContentError::InapplicableField { id, field } => {
                write!(f, "record `{id}` carries field `{field}` inapplicable to its class")
            }
            ContentError::UnknownStackLayer { body, layer } => write!(
                f,
                "body recipe `{body}` surface_stack names `{layer}`, which is not a concrete \
                 record of the composition (abstract bases are inheritance targets, not content)"
            ),
            ContentError::StackLayerWrongKind { body, layer } => write!(
                f,
                "body recipe `{body}` surface_stack names `{layer}`, which is not a SurfaceLayer \
                 record"
            ),
            ContentError::DuplicateStackLayer { body, layer } => write!(
                f,
                "body recipe `{body}` surface_stack names `{layer}` twice — by-id addressing \
                 would be ambiguous"
            ),
            ContentError::UnknownLayerType { id, layer_type } => write!(
                f,
                "surface layer `{id}` declares unknown layer_type `{layer_type}` \
                 (known: terrain, crater, material)"
            ),
            ContentError::UnphysicalValue { id, field } => {
                write!(
                    f,
                    "record `{id}` field `{field}` is outside its physical domain for derivation"
                )
            }
            ContentError::NotSuppressible { record, field } => write!(
                f,
                "suppress on record `{record}` names `{field}`, which is not a generator-drawn \
                 field — suppression applies to drawn independents only"
            ),
            ContentError::UnknownTarget { target } => {
                write!(f, "override targets unknown {target}")
            }
            ContentError::UnknownField { record, field } => {
                write!(f, "override on record `{record}` names unknown field `{field}`")
            }
            ContentError::StructuralField { record, field } => write!(
                f,
                "override on record `{record}` targets structural field `{field}` (identity/topology is not tunable)"
            ),
            ContentError::TypeMismatch { record, field, op } => {
                write!(f, "override op `{op}` does not fit field `{field}` of record `{record}`")
            }
            ContentError::UnsetField { record, field } => write!(
                f,
                "override on record `{record}` field `{field}` has no value at this point in the ladder \
                 (it flows from a parent; target the defining base instead — a base override re-flows to every variant)"
            ),
            ContentError::AbsentElement { record, field, element } => write!(
                f,
                "override delete on record `{record}` field `{field}`: element `{element}` is not present"
            ),
            ContentError::DuplicateScalar { name } => {
                write!(f, "duplicate balance-scalar name `{name}`")
            }
            ContentError::InvalidScalarFactor { name, factor } => write!(
                f,
                "balance scalar `{name}` has factor {factor}: a factor must be finite and \
                 strictly positive (a multiply-only grammar cannot express ×0 or negatives)"
            ),
            ContentError::SeamViolation { scalar, record, field } => write!(
                f,
                "balance scalar `{scalar}` would originate (not modify) record `{record}` field `{field}`: \
                 no content record defines that quantity — a scalar may only multiply a physically-defined value"
            ),
            ContentError::UnresolvedReference { record, reference } => {
                write!(f, "record `{record}` references unresolved `{reference}`")
            }
        }
    }
}

impl std::error::Error for ContentError {}

// ---------------------------------------------------------------------------
// Raw (authored) forms — permissive all-`Option` shapes the loader reads.
// ---------------------------------------------------------------------------

/// The pack document as authored: manifest + record definitions.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawPack {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    format: u32,
    /// The pack's identity.
    id: String,
    /// The pack's own version — an opaque identity string in this slice.
    version: String,
    /// Other pack ids this pack orders after (intra-phase determinism).
    #[serde(default)]
    depends: Vec<String>,
    /// The authored records, any order (resolution is order-independent).
    records: Vec<RawRecord>,
}

/// One authored record. The RON kind tag is the enum variant name.
#[derive(Debug, Clone, Deserialize)]
enum RawRecord {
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
    fn id(&self) -> &str {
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
    fn parent(&self) -> Option<&str> {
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
    fn is_abstract(&self) -> bool {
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
    fn kind(&self) -> RecordKind {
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
    fn merge_over(self, parent: &RawRecord) -> Result<RawRecord, ContentError> {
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
struct RawDevice {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    #[serde(default)]
    class: Option<DeviceClass>,
    /// Bulk density, kg/m³ — cell-scaled mass, the WI 615 shape.
    #[serde(default)]
    density: Option<f64>,
    // Engine (mirrors `propulsion::Engine`).
    #[serde(default)]
    exhaust_velocity: Option<f64>,
    #[serde(default)]
    max_mass_flow: Option<f64>,
    // Tank (kg) / Battery (J).
    #[serde(default)]
    capacity: Option<f64>,
    // Motor (mirrors `powertrain::MotorSpec`).
    #[serde(default)]
    max_torque: Option<f64>,
    #[serde(default)]
    top_speed: Option<f64>,
    #[serde(default)]
    motor_mass: Option<f64>,
    #[serde(default)]
    draw: Option<f64>,
    /// Inert metadata tags (WI 548) — the first list field; a content-filter
    /// hook for later work. `None` inherits; an authored list replaces.
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawMaterial {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// kg/m³.
    #[serde(default)]
    density: Option<f64>,
    /// Tensile strength, Pa.
    #[serde(default)]
    strength: Option<f64>,
    // The thermal quad (required for concrete materials)…
    #[serde(default)]
    specific_heat: Option<f64>,
    #[serde(default)]
    conductivity: Option<f64>,
    #[serde(default)]
    emissivity: Option<f64>,
    #[serde(default)]
    max_temp: Option<f64>,
    // …plus the optional ablation trio (default 0 = non-ablative).
    #[serde(default)]
    ablation_temp: Option<f64>,
    #[serde(default)]
    latent_heat: Option<f64>,
    #[serde(default)]
    ablator_fraction: Option<f64>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawResource {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// kg/m³ where meaningful (a massless resource like charge omits it).
    #[serde(default)]
    density: Option<f64>,
    /// Economy-facing tradability (inert until the economy sibling lands).
    #[serde(default)]
    tradable: Option<bool>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawBody {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// World-building body-library slug this record points at. A body record
    /// **references** a library asset; it never defines body physical data.
    #[serde(default)]
    body: Option<String>,
    /// Inert metadata tags (WI 548).
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawSurfaceLayer {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// Structural: which well-known type this layer is (`terrain`/`crater`/
    /// `material`).
    #[serde(default)]
    layer_type: Option<String>,
    /// Default true; `false` = carried but read as absent (the kill switch).
    #[serde(default)]
    enabled: Option<bool>,
    /// Crater: global density multiplier.
    #[serde(default)]
    density: Option<f64>,
    /// Crater: global depth multiplier.
    #[serde(default)]
    depth: Option<f64>,
    /// Material: classifier base-temperature offset, K.
    #[serde(default)]
    temperature: Option<f64>,
    /// Material: moisture midpoint offset.
    #[serde(default)]
    moisture: Option<f64>,
    /// Material: moisture deviation multiplier.
    #[serde(default)]
    moisture_scale: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawBodyRecipe {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// Archetype shape (WI 883). Absent ⇒ fixed body (scalar fields); present ⇒
    /// sampled body (band fields). Structural: selects the sampler branch and is
    /// never an override target.
    #[serde(default)]
    shape: Option<Archetype>,
    /// Human-facing display name.
    #[serde(default)]
    name: Option<String>,
    /// Gravitational parameter μ = G·M, m³/s².
    #[serde(default)]
    mu: Option<f64>,
    /// Surface (sea-level) radius, metres.
    #[serde(default)]
    radius: Option<f64>,
    /// Sidereal rotation period, seconds (`0.0` ⇒ non-rotating); axis is +Z.
    #[serde(default)]
    rotation_period: Option<f64>,
    // Fluid medium (flattened) — see `fluid::FluidMedium`.
    #[serde(default)]
    atmosphere_surface_density: Option<f64>,
    #[serde(default)]
    atmosphere_surface_pressure: Option<f64>,
    #[serde(default)]
    atmosphere_scale_height: Option<f64>,
    #[serde(default)]
    ocean_surface_density: Option<f64>,
    #[serde(default)]
    ocean_surface_pressure: Option<f64>,
    #[serde(default)]
    ocean_density_gradient: Option<f64>,
    #[serde(default)]
    gravity: Option<f64>,
    #[serde(default)]
    atmosphere_temperature: Option<f64>,
    #[serde(default)]
    ocean_temperature: Option<f64>,
    /// Master surface seed. A non-negative whole number (named-body seeds are
    /// small; stored as a number, cast to `u64` at validate).
    #[serde(default)]
    surface_seed: Option<f64>,
    /// Biome classifier base-temperature offset, K (WI 870/875). Absent ⇒ the
    /// surface `material` resolves to JSON `null` (no override), matching a body
    /// with no per-asset offset; present ⇒ `{"temperature": offset}`.
    #[serde(default)]
    surface_temperature_offset: Option<f64>,
    /// The ordered surface-layer stack, as `SurfaceLayer` record ids (WI 892).
    /// Application order is list order; the WI 879 id-keyed list ops splice it.
    #[serde(default)]
    surface_stack: Option<Vec<String>>,
    /// Suppressed generator-drawn fields (WI 880, design I4 "do-not-generate"):
    /// recipe-vocabulary names from [`bodygen::SUPPRESSIBLE_FIELDS`]. Shaped
    /// recipes only. Each listed field is not drawn; its same-name scalar —
    /// admitted through the WI 884 mode wall for exactly these names — supplies
    /// the value. Inherits whole-value like every field; the `Suppress` ladder
    /// op appends to it (generic list ops cannot touch it).
    #[serde(default)]
    suppress: Option<Vec<String>>,
    // Derivation inputs (WI 886) — the independent thermal/gas intent a fixed
    // recipe may author *instead of* pinning the derived medium fields:
    // T_surf = T_eq(nominal_insolation, bond_albedo) + greenhouse_delta_t;
    // density/scale-height follow by ideal gas / hydrostatics with
    // mean_molar_mass. Inapplicable on shaped recipes (bands own the medium).
    /// Intent-level insolation, W/m² ("as if at nominal orbit", design C1).
    #[serde(default)]
    nominal_insolation: Option<f64>,
    /// Bond albedo, in `[0, 1)` — `1 − A` must stay positive for T_eq.
    #[serde(default)]
    bond_albedo: Option<f64>,
    /// Greenhouse warming above equilibrium, K — finite, ≥ 0.
    #[serde(default)]
    greenhouse_delta_t: Option<f64>,
    /// Mean molar mass of the atmosphere, kg/mol.
    #[serde(default)]
    mean_molar_mass: Option<f64>,
    // Archetype bands (WI 883, re-vocabularied WI 889) — the `[min, max)`
    // ranges the sampler draws when `shape` is set. Each bound is an
    // independent, ladder-tunable field; a shape requires only the bounds it
    // draws (Moon: radius/gravity/rotation + insolation/albedo; Rocky adds
    // pressure/greenhouse/molar-mass; Ocean adds the two ocean bands). The
    // medium is **derived** from the drawn independents via `body_derive` —
    // there are no direct temperature/density/scale-height bands.
    #[serde(default)]
    radius_min: Option<f64>,
    #[serde(default)]
    radius_max: Option<f64>,
    #[serde(default)]
    gravity_min: Option<f64>,
    #[serde(default)]
    gravity_max: Option<f64>,
    #[serde(default)]
    rotation_period_min: Option<f64>,
    #[serde(default)]
    rotation_period_max: Option<f64>,
    #[serde(default)]
    atmosphere_surface_pressure_min: Option<f64>,
    #[serde(default)]
    atmosphere_surface_pressure_max: Option<f64>,
    #[serde(default)]
    nominal_insolation_min: Option<f64>,
    #[serde(default)]
    nominal_insolation_max: Option<f64>,
    #[serde(default)]
    bond_albedo_min: Option<f64>,
    #[serde(default)]
    bond_albedo_max: Option<f64>,
    #[serde(default)]
    greenhouse_delta_t_min: Option<f64>,
    #[serde(default)]
    greenhouse_delta_t_max: Option<f64>,
    #[serde(default)]
    mean_molar_mass_min: Option<f64>,
    #[serde(default)]
    mean_molar_mass_max: Option<f64>,
    #[serde(default)]
    ocean_surface_density_min: Option<f64>,
    #[serde(default)]
    ocean_surface_density_max: Option<f64>,
    #[serde(default)]
    ocean_temperature_min: Option<f64>,
    #[serde(default)]
    ocean_temperature_max: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    tags: Option<Vec<String>>,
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
struct RawStar {
    id: String,
    #[serde(default)]
    parent: Option<String>,
    #[serde(default, rename = "abstract")]
    is_abstract: bool,
    /// Human-facing display name.
    #[serde(default)]
    name: Option<String>,
    // Independents (fixed mode).
    /// Nominal solar masses; finite, strictly positive.
    #[serde(default)]
    mass: Option<f64>,
    /// Age, Gyr; finite, ≥ 0.
    #[serde(default)]
    age: Option<f64>,
    /// Metallicity [Fe/H], dex (0.0 = solar); finite (negative is legal — a
    /// signed log quantity).
    #[serde(default)]
    metallicity: Option<f64>,
    // Derived-name pins (fixed mode only; each finite and strictly positive —
    // stricter than body pins, deliberately: a non-positive pin would poison
    // the downstream sqrt chains with NaN on a digested path).
    /// Pin: luminosity, nominal solar luminosities.
    #[serde(default)]
    luminosity: Option<f64>,
    /// Pin: effective temperature, K.
    #[serde(default)]
    effective_temperature: Option<f64>,
    /// Pin: radius, nominal solar radii.
    #[serde(default)]
    radius: Option<f64>,
    /// Pin: main-sequence lifetime, Gyr.
    #[serde(default)]
    main_sequence_lifetime: Option<f64>,
    /// Pin: habitable-zone inner bound, AU.
    #[serde(default)]
    habitable_zone_inner: Option<f64>,
    /// Pin: habitable-zone outer bound, AU.
    #[serde(default)]
    habitable_zone_outer: Option<f64>,
    // Bands (sampled mode) — all six required once any is present.
    #[serde(default)]
    mass_min: Option<f64>,
    #[serde(default)]
    mass_max: Option<f64>,
    #[serde(default)]
    age_min: Option<f64>,
    #[serde(default)]
    age_max: Option<f64>,
    #[serde(default)]
    metallicity_min: Option<f64>,
    #[serde(default)]
    metallicity_max: Option<f64>,
    /// Variation seed (sampled mode; the authored-seed rule verbatim: whole,
    /// ≥ 0, ≤ 2^53 — hard error outside).
    #[serde(default)]
    seed: Option<f64>,
    /// Inert metadata tags.
    #[serde(default)]
    tags: Option<Vec<String>>,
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

// ---------------------------------------------------------------------------
// Override sets (WI 548) — authored tuning documents on the merge ladder.
// ---------------------------------------------------------------------------

/// The ladder phase an override set belongs to. Settings (WI 549) precedes
/// these; base packs (definitions) sit between settings and `Patch`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum OverridePhase {
    /// Pack-to-pack adjustments (a compatibility pack tuning another pack).
    Patch,
    /// A scenario's tuning of the packs it enables.
    Scenario,
    /// House rules — reserved last; local edits win and are never depended on.
    Local,
}

/// An override-set document as authored.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawOverrideSet {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    format: u32,
    /// The source's identity (shares one namespace with pack ids).
    id: String,
    /// Which ladder phase this set applies in.
    phase: OverridePhase,
    /// Same-phase set ids this source orders after.
    #[serde(default)]
    depends: Vec<String>,
    /// The overrides, applied in authored order.
    overrides: Vec<RawOverride>,
}

/// One field operation.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawOverride {
    target: Target,
    field: String,
    op: Op,
}

/// What an override applies to.
#[derive(Debug, Deserialize)]
enum Target {
    /// One record by id (abstract bases are legal targets — the canonical
    /// family-tuning move: a base write re-flows to every variant).
    Id(String),
    /// Every record of a kind (zero matches is legal).
    Kind(RecordKind),
    /// Every record whose inheritance chain reaches the named base
    /// (the base itself excluded; zero inheritors is legal).
    Base(String),
}

impl Target {
    fn describe(&self) -> String {
        match self {
            Target::Id(id) => format!("record id `{id}`"),
            Target::Kind(k) => format!("kind {k:?}"),
            Target::Base(id) => format!("base `{id}`"),
        }
    }
}

/// The field operations. `Set` operands are explicitly typed (RON-safe). List
/// fields carry ordered, **id-keyed** ops (WI 879): `Extend` appends, `Delete`
/// removes by id, and `InsertAfter`/`Replace` splice relative to a named element
/// so an ordered list (e.g. a body's surface-layer stack) composes across the
/// ladder by element identity, never by index. `Suppress` (WI 880, design I4)
/// marks a shaped `BodyRecipe`'s generator-drawn field "do not generate" —
/// `field` names the *drawn field* (recipe vocabulary), and the mark lands in
/// the record's `suppress` list; the field's value must then come from the
/// same-name explicit scalar. Distinct from `Delete` in semantics (a positive
/// marker, never an absence trick) and in provenance (ledgered under the
/// `suppress` key). The dedicated op is the **only** ladder spelling: generic
/// ops aimed at the `suppress` list itself are rejected.
#[derive(Debug, Deserialize)]
enum Op {
    Set(SetValue),
    Multiply(f64),
    Extend(Vec<String>),
    Delete(String),
    /// Mark `field` suppressed on the target `BodyRecipe` (WI 880).
    Suppress,
    /// Insert `items` immediately after the first element equal to `anchor`.
    InsertAfter {
        anchor: String,
        items: Vec<String>,
    },
    /// Replace the first element equal to `target` with `items` (splice in place).
    Replace {
        target: String,
        items: Vec<String>,
    },
}

/// A typed `set` operand.
#[derive(Debug, Deserialize)]
enum SetValue {
    Number(f64),
    Bool(bool),
    Text(String),
    List(Vec<String>),
}

// ---------------------------------------------------------------------------
// Settings (WI 549) — named balance scalars, frozen first, baked at merge.
// ---------------------------------------------------------------------------

/// A settings document as authored: named balance scalars. Its grammar can
/// express **only multiplication factors** — the physical-truth seam in
/// structural form (a scalar cannot set, extend, or delete; it can only
/// modify a physically-defined quantity, and baking rejects the residual
/// originate-by-multiplying-nothing case as a [`ContentError::SeamViolation`]).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawSettings {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    format: u32,
    /// The source's identity (shares one namespace with pack/set ids).
    id: String,
    /// The named scalars, applied in declaration order (documents in id order).
    scalars: Vec<RawScalar>,
}

/// One named balance scalar: a proportional factor bound to a target field.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawScalar {
    /// The scalar's name — frozen once per composition, surfaced in
    /// provenance and [`Catalog::settings`] for telemetry ("real × modifier").
    ///
    /// Naming convention (WI 550): names are a **semi-public contract** — they
    /// appear in telemetry and will be recorded in saves (WI 553). Use
    /// lowercase `snake_case`; renaming a scalar is an outward-facing change.
    name: String,
    /// The proportional factor. Must be finite and strictly positive (×0 and
    /// negatives are nonsense in a multiply-only grammar); 1.0 is a legal
    /// identity knob.
    factor: f64,
    /// What it multiplies: the 548 target vocabulary plus a field name.
    target: Target,
    field: String,
    /// Optional human-readable justification, surfaced with the factor in
    /// [`Catalog::settings`] → telemetry (WI 550) — the educational trust
    /// line beside "real × modifier" ("×50 — fuel logistics isn't this
    /// lesson's focus").
    rationale: Option<String>,
}

/// A frozen balance scalar as exposed on [`Catalog::settings`]: the factor
/// plus its optional authored rationale (WI 550). Serde-able so telemetry can
/// carry the composed settings (names are a semi-public contract).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Setting {
    /// The frozen proportional factor.
    pub factor: f64,
    /// Optional authored justification for telemetry/UI.
    pub rationale: Option<String>,
}

// ---------------------------------------------------------------------------
// Provenance — where every resolved value came from, and what it displaced.
// ---------------------------------------------------------------------------

/// A value source: the defining pack, an override set at a phase, or a
/// settings scalar.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SourceRef {
    /// Authored in a pack's record definition.
    Pack { id: String },
    /// Written by an override set.
    Override {
        source: String,
        phase: OverridePhase,
    },
    /// Multiplied by a named balance scalar during the settings bake (WI 549).
    Setting { source: String, scalar: String },
}

/// A value as recorded in provenance shadows.
#[derive(Debug, Clone, PartialEq)]
pub enum ProvValue {
    Number(f64),
    Bool(bool),
    Text(String),
    List(Vec<String>),
    /// The field had no value (it was defined by the shadowing write).
    Unset,
}

/// A displaced value and the source that had produced it.
#[derive(Debug, Clone, PartialEq)]
pub struct Shadow {
    pub value: ProvValue,
    pub source: SourceRef,
}

/// Per-field provenance: the winning source plus the ordered chain of
/// displaced values (newest displaced first, ending at the pack-authored
/// original or an [`ProvValue::Unset`]).
#[derive(Debug, Clone, PartialEq)]
pub struct FieldProvenance {
    pub source: SourceRef,
    pub shadows: Vec<Shadow>,
}

// ---------------------------------------------------------------------------
// Resolved records — fully-typed, real physical parameters.
// ---------------------------------------------------------------------------

/// Where a resolved record was defined — the record-level origin (per-field
/// detail lives in [`Entry::field_provenance`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Provenance {
    /// Id of the pack that defined the record.
    pub pack_id: String,
    /// That pack's (opaque) version string.
    pub pack_version: String,
}

/// A device's class-specific physical spec. Real quantities only — the shapes
/// the sim already consumes.
#[derive(Debug, Clone, PartialEq)]
pub enum DeviceSpec {
    /// Mirrors [`crate::propulsion::Engine`]: thrust = mass-flow × exhaust velocity.
    Engine {
        /// Exhaust velocity, m/s (`= Isp · g₀`).
        exhaust_velocity: f64,
        /// Maximum propellant mass flow, kg/s.
        max_mass_flow: f64,
    },
    /// A propellant tank: capacity in kg.
    Tank { capacity: f64 },
    /// A battery: capacity in J.
    Battery { capacity: f64 },
    /// Mirrors [`crate::powertrain::MotorSpec`].
    Motor {
        /// Per-drive-wheel torque at full throttle, N·m.
        max_torque: f64,
        /// Wheel-spin top-speed cap, rad/s.
        top_speed: f64,
        /// Motor mass, kg.
        mass: f64,
        /// Consumption multiplier on the source's base draw.
        draw: f64,
    },
}

/// A resolved device record.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceRecord {
    pub id: String,
    /// Bulk density, kg/m³ — mass is `density × cell³` (WI 615 shape).
    pub density: f64,
    pub spec: DeviceSpec,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// A resolved material record — the payload is the *actual* sim material type.
#[derive(Debug, Clone, PartialEq)]
pub struct MaterialRecord {
    pub id: String,
    pub material: Material,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// A resolved resource record.
#[derive(Debug, Clone, PartialEq)]
pub struct ResourceRecord {
    pub id: String,
    /// kg/m³ where meaningful; `None` for massless resources (e.g. charge).
    pub density: Option<f64>,
    /// Economy-facing flag; inert until the economy sibling (WI 552).
    pub tradable: bool,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// A resolved body-reference record: identity linkage into the world-building
/// body library — no physical body data (world-building owns that).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BodyRefRecord {
    pub id: String,
    /// [`crate::body_library`] slug of the referenced body asset.
    pub body_slug: String,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// A resolved surface-layer record (WI 892): the stack element bodies
/// reference by id from `surface_stack`. The embedded element's `id` equals
/// the record id (one namespace — the ladder's and the stack's addressing
/// key are the same string).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceLayerRecord {
    pub id: String,
    /// The resolved element, ready to join a body's stack.
    pub layer: crate::body_asset::SurfaceLayer,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// A resolved body-recipe record (WI 881): the intrinsic body definition,
/// reassembled from the flattened recipe fields into a [`BodyAsset`] the sim
/// reads. Contrast [`BodyRefRecord`], which only links to a library slug.
///
/// A **shaped** record (WI 883/884) additionally retains its archetype `shape`
/// and its ladder-resolved parameter bands, so a consumer can re-sample the
/// family at arbitrary seeds (`bodygen::generate` reads the canonical archetype
/// records' bands this way); `body` is then the record's own-`surface_seed`
/// sample. Fixed records carry `None` for both.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyRecipeRecord {
    pub id: String,
    /// The resolved intrinsic body.
    pub body: BodyAsset,
    /// The archetype shape, for sampled records (WI 883); `None` = fixed.
    pub shape: Option<Archetype>,
    /// The ladder-resolved bands a shaped record was sampled from (WI 884).
    pub(crate) bands: Option<ArchetypeBands>,
    /// Authored derivation inputs retained for reporting (WI 896): the fixed
    /// arm's thermal/gas scalars (insolation / albedo / greenhouse ΔT / molar
    /// mass, when authored) or a shaped record's suppress-admitted explicit
    /// scalars, keyed by field name. In-memory only — the raw record these
    /// came from is otherwise dropped after validation, and `sounding check`
    /// needs them to recompute relations beside pins.
    pub derivation_inputs: BTreeMap<&'static str, f64>,
    /// The fixed arm's complete derivation input set — independents, thermal/
    /// gas inputs, and the derived-field **pin set** — retained for the
    /// placed-body derivation (WI 944): `crate::placed` re-runs the same
    /// shared cascade with `nominal_insolation` := true stellar flux, and
    /// pins hold exactly under placement (WI 886 semantics). `None` for
    /// sampled records (their placed re-derivation runs the sampler with the
    /// flux pinned instead). In-memory only — never persisted or digested, so
    /// invisible to every format surface.
    pub(crate) fixed_inputs: Option<crate::body_derive::FixedBodyInputs>,
    /// The resolved suppress list (WI 880), sorted; empty when none.
    pub suppress: Vec<String>,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

/// The evolutionary stage of a resolved star (WI 943): a **classification**
/// computed from age vs. main-sequence lifetime — applied last, never a field,
/// never an override target (the ocean-gating analogy). Two states only; a
/// finer taxonomy is additive later if ever designed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StellarStage {
    /// Age below the main-sequence lifetime.
    MainSequence,
    /// Age at/above the main-sequence lifetime ("relations assume main
    /// sequence" — `check` warns).
    PostMainSequence,
}

impl StellarStage {
    /// A stable, human-facing slug (also the digest spelling).
    pub fn label(self) -> &'static str {
        match self {
            StellarStage::MainSequence => "main-sequence",
            StellarStage::PostMainSequence => "post-main-sequence",
        }
    }
}

/// The resolved intrinsic definition of a star (WI 943): the independents
/// (authored or drawn) plus every derived quantity. One spelling per
/// redundant quantity (design N3): mass is independent; luminosity,
/// temperature, and radius are always derived-or-pinned — no μ, no
/// bolometric magnitude, no second mass spelling.
#[derive(Debug, Clone, PartialEq)]
pub struct StarDefinition {
    /// Human-facing display name.
    pub name: String,
    /// Nominal solar masses (independent).
    pub mass: f64,
    /// Age, Gyr (independent).
    pub age: f64,
    /// Metallicity [Fe/H], dex (independent; feeds no slice-1 relation —
    /// carried for formation [WI 945] and the galaxy fields [slice 5]).
    pub metallicity: f64,
    /// The seed the independents were drawn at (sampled records); `None` on
    /// fixed records.
    pub seed: Option<u64>,
    /// Nominal solar luminosities (derived / pinned).
    pub luminosity: f64,
    /// Effective temperature, K (derived / pinned).
    pub effective_temperature: f64,
    /// Nominal solar radii (derived / pinned).
    pub radius: f64,
    /// Main-sequence lifetime, Gyr (derived / pinned).
    pub main_sequence_lifetime: f64,
    /// Age vs. lifetime classification (computed, never pinned).
    pub stage: StellarStage,
    /// Habitable-zone inner bound, AU (derived / pinned).
    pub habitable_zone_inner: f64,
    /// Habitable-zone outer bound, AU (derived / pinned).
    pub habitable_zone_outer: f64,
}

/// The ladder-resolved independent bands of a sampled star record (WI 943) —
/// retained so consumers can re-sample the family at other seeds (the
/// slice-5 seam, mirroring [`BodyRecipeRecord::bands`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct StarBands {
    pub mass: (f64, f64),
    pub age: (f64, f64),
    pub metallicity: (f64, f64),
}

/// A resolved star record (WI 943): id + the resolved stellar definition,
/// with the resolved bands retained on sampled records. No surface stack, no
/// suppress list (design review C4). The independents and pins all live on
/// the [`StarDefinition`] itself, so — unlike [`BodyRecipeRecord`] — there
/// are no separate retained derivation inputs: `check` recomputes relations
/// directly from the definition.
#[derive(Debug, Clone, PartialEq)]
pub struct StarRecord {
    pub id: String,
    /// The resolved intrinsic star.
    pub star: StarDefinition,
    /// The bands a sampled record drew from (`None` = fixed).
    pub(crate) bands: Option<StarBands>,
    /// Inert metadata tags.
    pub tags: Vec<String>,
}

impl StarRecord {
    /// Re-sample this record's family at another `seed` (WI 943, the slice-5
    /// seam): the same draw + derivation path the record itself resolved
    /// through, at a different seed. `None` for fixed records (no bands).
    #[allow(dead_code)] // the slice-5 seam; exercised/pinned from the golden matrix + tests
    pub(crate) fn resample(&self, seed: u64) -> Option<StarDefinition> {
        let bands = self.bands.as_ref()?;
        Some(resolve_sampled_star(&self.star.name, bands, seed))
    }
}

/// A resolved, concrete content record.
#[derive(Debug, Clone, PartialEq)]
pub enum Record {
    Device(DeviceRecord),
    Material(MaterialRecord),
    Resource(ResourceRecord),
    Body(BodyRefRecord),
    /// Boxed — a resolved body is much larger than the other records.
    BodyRecipe(Box<BodyRecipeRecord>),
    /// A resolved surface-layer element (WI 892).
    SurfaceLayer(SurfaceLayerRecord),
    /// A resolved star (WI 943).
    Star(StarRecord),
}

/// A catalog entry: the record, its defining pack, and per-field provenance
/// (each authored-or-overridden value's winning source + shadow chain;
/// inherited fields carry the provenance of the value they inherited).
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub record: Record,
    pub provenance: Provenance,
    pub field_provenance: BTreeMap<String, FieldProvenance>,
}

/// The resolved catalog of a merged composition: concrete records by id, in
/// deterministic (ordered) storage. Abstract bases are resolution inputs, not
/// content — they do not appear here.
///
/// `pack_id`/`pack_version` carry the single pack on the 547 single-pack
/// path; on a multi-pack merge they carry the **first base pack in resolution
/// order** (compat surface). `sources` lists every source id in ladder order.
#[derive(Debug, Clone, PartialEq)]
pub struct Catalog {
    pub pack_id: String,
    pub pack_version: String,
    /// The composed base packs as (id, version) pairs in resolution order —
    /// the save-recordable half of the catalog's identity (WI 553; the
    /// content design's "resolved-catalog identity"). `sources` names every
    /// ladder input; this names the versioned pack artifacts specifically.
    pub packs: Vec<(String, String)>,
    /// All source ids (settings, then packs, then override sets — the
    /// design's ladder numbering) in resolution order.
    pub sources: Vec<String>,
    /// The frozen balance scalars (name → factor + rationale, WI 549/550):
    /// resolved before any data phase, immutable, readable by later
    /// layers/telemetry. The records below already have them baked in — the
    /// sim never sees these.
    pub settings: BTreeMap<String, Setting>,
    records: BTreeMap<String, Entry>,
}

impl Catalog {
    /// Load a single pack from RON text (no overrides — the WI 547 path).
    pub fn from_ron_str(source: &str) -> Result<Catalog, ContentError> {
        Catalog::merge(&[source], &[])
    }

    /// Load a single pack from a RON file on disk.
    pub fn load(path: &Path) -> Result<Catalog, ContentError> {
        let text = std::fs::read_to_string(path).map_err(ContentError::Io)?;
        Catalog::from_ron_str(&text)
    }

    /// Merge a composition: pack documents (record definitions) plus override
    /// sets, resolved through the named-phase ladder. Input order of either
    /// slice is irrelevant — ordering is derived from declared phases,
    /// dependencies, and ids only.
    pub fn merge(pack_texts: &[&str], override_texts: &[&str]) -> Result<Catalog, ContentError> {
        merge_composition(pack_texts, &[], override_texts)
    }

    /// Merge a full composition: packs, **settings documents** (named balance
    /// scalars, WI 549), and override sets. Scalar values freeze before any
    /// data phase; their baked multiplies apply right after definitions,
    /// before every override phase (the design's ladder order). Input order
    /// of any slice is irrelevant.
    pub fn compose(
        pack_texts: &[&str],
        settings_texts: &[&str],
        override_texts: &[&str],
    ) -> Result<Catalog, ContentError> {
        merge_composition(pack_texts, settings_texts, override_texts)
    }

    /// Detector (WI 549): every body record's world-building library slug
    /// must be among `known_slugs` (the caller lists the library — the merge
    /// itself stays filesystem-free). Fails loudly naming record + slug.
    pub fn validate_body_refs(
        &self,
        known_slugs: &std::collections::BTreeSet<String>,
    ) -> Result<(), ContentError> {
        for (id, entry) in &self.records {
            if let Record::Body(b) = &entry.record {
                if !known_slugs.contains(&b.body_slug) {
                    return Err(ContentError::UnresolvedReference {
                        record: id.clone(),
                        reference: b.body_slug.clone(),
                    });
                }
            }
        }
        Ok(())
    }

    /// Look up a concrete record by id.
    pub fn get(&self, id: &str) -> Option<&Entry> {
        self.records.get(id)
    }

    /// All concrete record ids, in deterministic (sorted) order.
    pub fn ids(&self) -> impl Iterator<Item = &str> {
        self.records.keys().map(String::as_str)
    }

    /// Number of concrete records.
    pub fn len(&self) -> usize {
        self.records.len()
    }

    /// Whether the catalog holds no concrete records.
    pub fn is_empty(&self) -> bool {
        self.records.is_empty()
    }
}

// ---------------------------------------------------------------------------
// Field access — one table drives ops, shadow capture, and provenance walks.
// ---------------------------------------------------------------------------

/// A mutable, typed view of one raw-record field.
enum Slot<'a> {
    Num(&'a mut Option<f64>),
    Flag(&'a mut Option<bool>),
    Text(&'a mut Option<String>),
    List(&'a mut Option<Vec<String>>),
}

impl Slot<'_> {
    fn value(&self) -> Option<ProvValue> {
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
fn slot<'a>(rec: &'a mut RawRecord, field: &str) -> Option<Slot<'a>> {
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
fn field_names(kind: RecordKind) -> &'static [&'static str] {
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
fn peek(rec: &RawRecord, field: &str) -> Option<Option<ProvValue>> {
    // Safe: `slot` only hands out references; we clone the value and drop it.
    let mut clone = rec.clone();
    slot(&mut clone, field).map(|s| s.value())
}

/// Whether `field` is authored (present) on a raw record — the mode walls'
/// presence probe (WI 948), by name through the same `slot` table the
/// ladder uses. Takes the caller's one clone so a wall scan clones once.
fn authored(rec: &mut RawRecord, field: &str) -> bool {
    slot(rec, field).is_some_and(|s| s.value().is_some())
}

/// An authored numeric field's value, by name (`None` = absent, or not a
/// numeric slot).
fn authored_number(rec: &mut RawRecord, field: &str) -> Option<f64> {
    match slot(rec, field) {
        Some(Slot::Num(v)) => *v,
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// The merge ladder (WI 548).
// ---------------------------------------------------------------------------

/// Order a set of sources topologically by their declared dependencies,
/// smallest-id-first among ready nodes (deterministic Kahn).
fn topo_order(
    deps: &BTreeMap<String, Vec<String>>, // source id -> depends-on ids
) -> Result<Vec<String>, ContentError> {
    for (source, ds) in deps {
        for d in ds {
            if !deps.contains_key(d) {
                return Err(ContentError::UnknownDependency {
                    source: source.clone(),
                    depends_on: d.clone(),
                });
            }
        }
    }
    let mut remaining: BTreeMap<String, HashSet<String>> = deps
        .iter()
        .map(|(id, ds)| (id.clone(), ds.iter().cloned().collect()))
        .collect();
    let mut order = Vec::with_capacity(deps.len());
    while !remaining.is_empty() {
        // Smallest id whose dependencies are all placed.
        let ready = remaining
            .iter()
            .find(|(_, ds)| ds.is_empty())
            .map(|(id, _)| id.clone());
        let Some(id) = ready else {
            // Every remaining node waits on another: a cycle exists. Name the
            // smallest still-blocked source for determinism (it is either a
            // cycle member or depends on one).
            let source = remaining.keys().next().expect("non-empty").clone();
            return Err(ContentError::DependencyCycle { source });
        };
        remaining.remove(&id);
        for ds in remaining.values_mut() {
            ds.remove(&id);
        }
        order.push(id);
    }
    Ok(order)
}

/// Does `id`'s inheritance chain reach `base`? (Existence of all parents has
/// been validated; a visited set guards against cycles, which error later.)
fn chain_reaches(id: &str, base: &str, raws: &BTreeMap<String, RawRecord>) -> bool {
    let mut seen = HashSet::new();
    let mut cur = id;
    while let Some(parent) = raws.get(cur).and_then(|r| r.parent()) {
        if !seen.insert(parent.to_string()) {
            return false; // cycle — reported by inheritance resolution
        }
        if parent == base {
            return true;
        }
        cur = parent;
    }
    false
}

/// Expand an override/scalar target to concrete record ids, deterministically
/// (sorted-id order — `raws` is an ordered map). Shared by the settings bake
/// and the override ladder so selector semantics cannot drift apart.
fn expand_target(
    target: &Target,
    raws: &BTreeMap<String, RawRecord>,
) -> Result<Vec<String>, ContentError> {
    Ok(match target {
        Target::Id(id) => {
            if !raws.contains_key(id) {
                return Err(ContentError::UnknownTarget {
                    target: target.describe(),
                });
            }
            vec![id.clone()]
        }
        Target::Kind(kind) => raws
            .iter()
            .filter(|(_, r)| r.kind() == *kind)
            .map(|(id, _)| id.clone())
            .collect(),
        Target::Base(base) => {
            if !raws.contains_key(base) {
                return Err(ContentError::UnknownTarget {
                    target: target.describe(),
                });
            }
            raws.keys()
                .filter(|id| chain_reaches(id, base, raws))
                .cloned()
                .collect()
        }
    })
}

/// Apply one op to one record's field, updating the provenance ledger.
fn apply_op(
    rec: &mut RawRecord,
    field: &str,
    op: &Op,
    source: &SourceRef,
    defining_pack: &str,
    prov: &mut HashMap<(String, String), FieldProvenance>,
) -> Result<(), ContentError> {
    let record_id = rec.id().to_string();
    if STRUCTURAL_FIELDS.contains(&field) {
        return Err(ContentError::StructuralField {
            record: record_id,
            field: field.to_string(),
        });
    }
    // WI 880: the `suppress` list composes only through the dedicated op —
    // its `field` names the *drawn field to suppress*, and the mark lands in
    // the record's suppress list with its own provenance key. Generic ops
    // aimed at the list itself are rejected below (design I4: the marker is
    // never an ordinary list edit, so it cannot be conflated with `delete`).
    if let Op::Suppress = op {
        let RawRecord::BodyRecipe(b) = rec else {
            return Err(ContentError::UnknownField {
                record: record_id,
                field: field.to_string(),
            });
        };
        if !bodygen::SUPPRESSIBLE_FIELDS.contains(&field) {
            return Err(ContentError::NotSuppressible {
                record: record_id,
                field: field.to_string(),
            });
        }
        let old = b
            .suppress
            .clone()
            .map(ProvValue::List)
            .unwrap_or(ProvValue::Unset);
        let list = b.suppress.get_or_insert_with(Vec::new);
        if !list.iter().any(|e| e == field) {
            list.push(field.to_string());
        }
        // Same ledger discipline as every op, keyed under `suppress` (the
        // list the mark lives in), so the marker's chain is queryable and
        // distinct from any drawn field's value provenance.
        let key = (record_id, "suppress".to_string());
        let prior_source = prov
            .get(&key)
            .map(|p| p.source.clone())
            .unwrap_or(SourceRef::Pack {
                id: defining_pack.to_string(),
            });
        let entry = prov.entry(key).or_insert_with(|| FieldProvenance {
            source: prior_source.clone(),
            shadows: Vec::new(),
        });
        entry.shadows.insert(
            0,
            Shadow {
                value: old,
                source: prior_source,
            },
        );
        entry.source = source.clone();
        return Ok(());
    }
    if field == "suppress" {
        let op_name = match op {
            Op::Set(_) => "set",
            Op::Multiply(_) => "multiply",
            Op::Extend(_) => "extend",
            Op::Delete(_) => "delete",
            Op::InsertAfter { .. } => "insert_after",
            Op::Replace { .. } => "replace",
            Op::Suppress => "suppress",
        };
        return Err(ContentError::TypeMismatch {
            record: record_id,
            field: field.to_string(),
            op: op_name,
        });
    }
    let parentless = rec.parent().is_none();
    let Some(mut s) = slot(rec, field) else {
        return Err(ContentError::UnknownField {
            record: record_id,
            field: field.to_string(),
        });
    };
    let old = s.value();
    let mismatch = |op: &'static str| ContentError::TypeMismatch {
        record: record_id.clone(),
        field: field.to_string(),
        op,
    };
    let unset = || ContentError::UnsetField {
        record: record_id.clone(),
        field: field.to_string(),
    };
    match (&mut s, op) {
        (Slot::Num(v), Op::Set(SetValue::Number(n))) => **v = Some(*n),
        (Slot::Flag(v), Op::Set(SetValue::Bool(b))) => **v = Some(*b),
        (Slot::Text(v), Op::Set(SetValue::Text(t))) => **v = Some(t.clone()),
        (Slot::List(v), Op::Set(SetValue::List(l))) => **v = Some(l.clone()),
        (_, Op::Set(_)) => return Err(mismatch("set")),
        (Slot::Num(v), Op::Multiply(factor)) => match **v {
            Some(cur) => **v = Some(cur * factor),
            None => return Err(unset()),
        },
        (_, Op::Multiply(_)) => return Err(mismatch("multiply")),
        (Slot::List(v), Op::Extend(items)) => match v {
            Some(list) => list.extend(items.iter().cloned()),
            None if parentless => **v = Some(items.clone()),
            None => return Err(unset()),
        },
        (_, Op::Extend(_)) => return Err(mismatch("extend")),
        (Slot::List(v), Op::Delete(item)) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: item.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == item) {
                Some(i) => {
                    list.remove(i);
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: item.clone(),
                    })
                }
            }
        }
        (_, Op::Delete(_)) => return Err(mismatch("delete")),
        (Slot::List(v), Op::InsertAfter { anchor, items }) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: anchor.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == anchor) {
                Some(i) => {
                    for (k, item) in items.iter().enumerate() {
                        list.insert(i + 1 + k, item.clone());
                    }
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: anchor.clone(),
                    })
                }
            }
        }
        (_, Op::InsertAfter { .. }) => return Err(mismatch("insert_after")),
        (Slot::List(v), Op::Replace { target, items }) => {
            let list = match v {
                Some(list) => list,
                None if parentless => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: target.clone(),
                    })
                }
                None => return Err(unset()),
            };
            match list.iter().position(|e| e == target) {
                Some(i) => {
                    list.remove(i);
                    for (k, item) in items.iter().enumerate() {
                        list.insert(i + k, item.clone());
                    }
                }
                None => {
                    return Err(ContentError::AbsentElement {
                        record: record_id,
                        field: field.to_string(),
                        element: target.clone(),
                    })
                }
            }
        }
        (_, Op::Replace { .. }) => return Err(mismatch("replace")),
        // Handled by the early arm above (never reaches the slot machinery).
        (_, Op::Suppress) => unreachable!("suppress is applied before slot dispatch"),
    }
    // Provenance: the displaced value's source is whoever last wrote it (or
    // the defining pack for an authored/unset original).
    let key = (record_id, field.to_string());
    let prior_source = prov
        .get(&key)
        .map(|p| p.source.clone())
        .unwrap_or(SourceRef::Pack {
            id: defining_pack.to_string(),
        });
    let entry = prov.entry(key).or_insert_with(|| FieldProvenance {
        source: prior_source.clone(),
        shadows: Vec::new(),
    });
    entry.shadows.insert(
        0,
        Shadow {
            value: old.unwrap_or(ProvValue::Unset),
            source: prior_source,
        },
    );
    entry.source = source.clone();
    Ok(())
}

/// The full merge pipeline: parse → freeze settings → order sources →
/// collect definitions → bake settings scalars → apply the override ladder
/// (on raw records) → resolve inheritance → validate → build per-field
/// provenance.
fn merge_composition(
    pack_texts: &[&str],
    settings_texts: &[&str],
    override_texts: &[&str],
) -> Result<Catalog, ContentError> {
    // Parse + format-check every document. Packs get a **header-first**
    // format probe (WI 889): the typed `RawPack` parse is `deny_unknown_fields`
    // over the record grammar, so a stale-format pack authoring since-retired
    // fields would otherwise die as an incidental unknown-field parse error
    // without ever reaching the version gate — for exactly the document class
    // the version exists to refuse. The lenient probe reads only `format`
    // (the `persist` two-stage-probe pattern), so refusal is by version,
    // loud and named, regardless of what fields the document authors.
    #[derive(Deserialize)]
    struct FormatProbe {
        format: u32,
    }
    let mut packs = Vec::with_capacity(pack_texts.len());
    for text in pack_texts {
        let probe: FormatProbe =
            ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if probe.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format {
                found: probe.format,
            });
        }
        let p: RawPack = ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        // The typed gate stays authoritative (the probe read the same bytes,
        // so this can only agree — it exists so the typed field is the one
        // the contract hangs on).
        if p.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: p.format });
        }
        packs.push(p);
    }
    let mut settings_docs = Vec::with_capacity(settings_texts.len());
    for text in settings_texts {
        let s: RawSettings = ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if s.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: s.format });
        }
        settings_docs.push(s);
    }
    let mut sets = Vec::with_capacity(override_texts.len());
    for text in override_texts {
        let s: RawOverrideSet =
            ron::from_str(text).map_err(|e| ContentError::Parse(e.to_string()))?;
        if s.format != CONTENT_FORMAT_VERSION {
            return Err(ContentError::Format { found: s.format });
        }
        sets.push(s);
    }

    // One source-id namespace across settings, packs, and override sets.
    let mut source_ids = HashSet::new();
    for id in settings_docs
        .iter()
        .map(|s| &s.id)
        .chain(packs.iter().map(|p| &p.id))
        .chain(sets.iter().map(|s| &s.id))
    {
        if !source_ids.insert(id.clone()) {
            return Err(ContentError::DuplicateSource { id: id.clone() });
        }
    }

    // Ladder step 1 — settings: resolve and FREEZE scalar values before any
    // data phase (documents in id order; duplicate names are an error — one
    // frozen value per name).
    settings_docs.sort_by(|a, b| a.id.cmp(&b.id));
    let mut settings: BTreeMap<String, Setting> = BTreeMap::new();
    for doc in &settings_docs {
        for scalar in &doc.scalars {
            // WI 550: a factor must be finite and strictly positive — ×0 and
            // negatives are nonsense in a multiply-only grammar (extreme
            // values belong in packs, as deliberate physical truths).
            if !(scalar.factor.is_finite() && scalar.factor > 0.0) {
                return Err(ContentError::InvalidScalarFactor {
                    name: scalar.name.clone(),
                    factor: scalar.factor,
                });
            }
            if settings
                .insert(
                    scalar.name.clone(),
                    Setting {
                        factor: scalar.factor,
                        rationale: scalar.rationale.clone(),
                    },
                )
                .is_some()
            {
                return Err(ContentError::DuplicateScalar {
                    name: scalar.name.clone(),
                });
            }
        }
    }

    // Phase: base packs. Order by declared dependencies, then id.
    let pack_deps: BTreeMap<String, Vec<String>> = packs
        .iter()
        .map(|p| (p.id.clone(), p.depends.clone()))
        .collect();
    let pack_order = topo_order(&pack_deps)?;
    let mut packs_by_id: HashMap<String, RawPack> =
        packs.into_iter().map(|p| (p.id.clone(), p)).collect();

    // Collect record definitions (defined once, anywhere).
    let mut raws: BTreeMap<String, RawRecord> = BTreeMap::new();
    let mut defining: HashMap<String, Provenance> = HashMap::new();
    let mut first_pack: Option<(String, String)> = None;
    let mut pack_identities: Vec<(String, String)> = Vec::with_capacity(pack_order.len());
    for pack_id in &pack_order {
        let pack = packs_by_id.remove(pack_id).expect("ordered from this set");
        if first_pack.is_none() {
            first_pack = Some((pack.id.clone(), pack.version.clone()));
        }
        pack_identities.push((pack.id.clone(), pack.version.clone()));
        for r in pack.records {
            let id = r.id().to_string();
            if raws.insert(id.clone(), r).is_some() {
                return Err(ContentError::DuplicateId { id });
            }
            defining.insert(
                id,
                Provenance {
                    pack_id: pack.id.clone(),
                    pack_version: pack.version.clone(),
                },
            );
        }
    }

    // Parent existence is needed before base-selector expansion.
    for (id, r) in &raws {
        if let Some(parent) = r.parent() {
            if !raws.contains_key(parent) {
                return Err(ContentError::UnknownParent {
                    child: id.clone(),
                    parent: parent.to_string(),
                });
            }
        }
    }

    // Settings BAKE (WI 549): the frozen scalars multiply physical content as
    // the first writes after definitions — before every override phase — on
    // raw records, so a base binding re-flows like any 548 override. The
    // grammar admits only multiplication; the residual seam case (a scalar
    // multiplying a field no content record defines = originating) is
    // rejected here with the scalar's name attached.
    let mut prov: HashMap<(String, String), FieldProvenance> = HashMap::new();
    for doc in &settings_docs {
        for scalar in &doc.scalars {
            let source = SourceRef::Setting {
                source: doc.id.clone(),
                scalar: scalar.name.clone(),
            };
            let op = Op::Multiply(scalar.factor);
            for id in expand_target(&scalar.target, &raws)? {
                let defining_pack = defining[&id].pack_id.clone();
                let rec = raws.get_mut(&id).expect("expanded from this map");
                apply_op(rec, &scalar.field, &op, &source, &defining_pack, &mut prov).map_err(
                    |e| match e {
                        ContentError::UnsetField { record, field } => ContentError::SeamViolation {
                            scalar: scalar.name.clone(),
                            record,
                            field,
                        },
                        other => other,
                    },
                )?;
            }
        }
    }

    // Phases: patches → scenario → local. Within a phase: topo by declared
    // same-phase depends, then id.
    let mut set_order: Vec<usize> = Vec::with_capacity(sets.len());
    for phase in [
        OverridePhase::Patch,
        OverridePhase::Scenario,
        OverridePhase::Local,
    ] {
        let phase_deps: BTreeMap<String, Vec<String>> = sets
            .iter()
            .filter(|s| s.phase == phase)
            .map(|s| (s.id.clone(), s.depends.clone()))
            .collect();
        for id in topo_order(&phase_deps)? {
            let idx = sets
                .iter()
                .position(|s| s.id == id)
                .expect("ordered from this set");
            set_order.push(idx);
        }
    }
    // Every set has one of the three phases, so every set was ordered.
    debug_assert_eq!(set_order.len(), sets.len());

    // Apply the override ladder on raw (pre-inheritance) records.
    for &idx in &set_order {
        let set = &sets[idx];
        let source = SourceRef::Override {
            source: set.id.clone(),
            phase: set.phase,
        };
        for ov in &set.overrides {
            for id in expand_target(&ov.target, &raws)? {
                let defining_pack = defining[&id].pack_id.clone();
                let rec = raws.get_mut(&id).expect("expanded from this map");
                apply_op(rec, &ov.field, &ov.op, &source, &defining_pack, &mut prov)?;
            }
        }
    }

    // Resolve inheritance (after the ladder — base writes re-flow), validate.
    let mut merged: HashMap<String, RawRecord> = HashMap::new();
    for id in raws.keys() {
        let mut visiting = HashSet::new();
        merge_chain(id, &raws, &mut merged, &mut visiting)?;
    }

    let mut records = BTreeMap::new();
    for id in raws.keys() {
        let m = &merged[id];
        if m.is_abstract() {
            continue; // bases are inheritance targets, not content
        }
        let record = validate(m, &merged)?;
        // Per-field provenance: each present field traces to the chain member
        // whose (post-ladder) raw value supplied it.
        let mut field_provenance = BTreeMap::new();
        for &field in field_names(m.kind()) {
            let mut cur = id.as_str();
            loop {
                let raw = &raws[cur];
                match peek(raw, field) {
                    Some(Some(_)) => {
                        let fp = prov
                            .get(&(cur.to_string(), field.to_string()))
                            .cloned()
                            .unwrap_or_else(|| FieldProvenance {
                                source: SourceRef::Pack {
                                    id: defining[cur].pack_id.clone(),
                                },
                                shadows: Vec::new(),
                            });
                        field_provenance.insert(field.to_string(), fp);
                        break;
                    }
                    _ => match raw.parent() {
                        Some(p) => cur = p,
                        None => break, // unset everywhere (optional field)
                    },
                }
            }
        }
        records.insert(
            id.clone(),
            Entry {
                record,
                provenance: defining[id].clone(),
                field_provenance,
            },
        );
    }

    let (pack_id, pack_version) = first_pack.unwrap_or_default();
    // Ladder numbering: settings, then packs, then override sets.
    let mut sources: Vec<String> = settings_docs.iter().map(|s| s.id.clone()).collect();
    sources.extend(pack_order);
    sources.extend(set_order.iter().map(|&i| sets[i].id.clone()));
    Ok(Catalog {
        pack_id,
        pack_version,
        packs: pack_identities,
        sources,
        settings,
        records,
    })
}

// ---------------------------------------------------------------------------
// Inheritance resolution + validation (WI 547).
// ---------------------------------------------------------------------------

/// Compute the fully-merged raw form of `id` (its fields with every ancestor
/// folded in), memoizing results and detecting cycles/unknown parents.
fn merge_chain(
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

fn validate(m: &RawRecord, merged: &HashMap<String, RawRecord>) -> Result<Record, ContentError> {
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
fn resolve_sampled_star(name: &str, bands: &StarBands, seed: u64) -> StarDefinition {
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
fn validate_star(s: &RawStar) -> Result<Record, ContentError> {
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

// ---------------------------------------------------------------------------
// The canonical bodies (WI 884) — the embedded recipe pack.
// ---------------------------------------------------------------------------

/// The canonical bodies pack, embedded at compile time (WI 884): the single
/// authored source of the canonical fixed bodies (`earthlike`,
/// `earthlike-ice-age`) and the archetype band records (`moon`, `rocky`,
/// `ocean`). `BodyAsset::earthlike`/`earthlike_ice_age` and `bodygen::generate`
/// resolve from here — the hardcoded constructor assemblies and generator band
/// literals they replaced are gone.
const CANONICAL_BODIES_RON: &str = include_str!("../content/bodies.ron");

/// The embedded canonical catalog, resolved once (WI 896: the `sounding
/// check` default input — the same parse-once catalog `generate`/constructor
/// paths read).
pub fn embedded_catalog() -> &'static Catalog {
    canonical_catalog()
}

/// The embedded canonical pack's RON source (WI 896): `sounding check
/// --pack` compositions prepend it so external packs can parent from the
/// canonical bases (`rocky`, `earthlike`, ...) they tune.
pub fn embedded_pack_source() -> &'static str {
    CANONICAL_BODIES_RON
}

/// The resolved canonical-bodies catalog, parsed once per process. The embedded
/// pack is a compile-time asset gated by a unit test, so the `expect`s here are
/// build-integrity assertions, never reachable input failures.
fn canonical_catalog() -> &'static Catalog {
    static CATALOG: OnceLock<Catalog> = OnceLock::new();
    CATALOG.get_or_init(|| {
        Catalog::from_ron_str(CANONICAL_BODIES_RON)
            .expect("embedded canonical bodies pack (crates/sim/content/bodies.ron) must resolve")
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

/// Resolve a canonical body by record id from the embedded pack (WI 884).
/// Panics if the id is absent or not a body recipe — a build-integrity error
/// (the embedded pack is fixed at compile time and covered by a unit test).
pub(crate) fn canonical_body(id: &str) -> BodyAsset {
    let entry = canonical_catalog()
        .get(id)
        .unwrap_or_else(|| panic!("canonical body `{id}` missing from the embedded bodies pack"));
    match &entry.record {
        Record::BodyRecipe(r) => r.body.clone(),
        other => panic!("canonical record `{id}` is not a body recipe: {other:?}"),
    }
}

/// Non-panicking sibling of [`canonical_body`] for **persisted input** (WI 891):
/// a saved catalog ref names a recipe id this build may simply not have, which
/// is a load error to report, never a build-integrity panic. `None` when the id
/// is absent from the embedded pack or is not a body recipe.
pub(crate) fn try_canonical_body(id: &str) -> Option<BodyAsset> {
    match &canonical_catalog().get(id)?.record {
        Record::BodyRecipe(r) => Some(r.body.clone()),
        _ => None,
    }
}

/// The embedded canonical pack's identity — `(pack id, pack version)` — for
/// recording provenance into persisted catalog refs (WI 891). The embedded
/// pack is exactly one pack by construction; covered by the build-integrity
/// tests over `canonical_catalog`.
pub(crate) fn canonical_pack_identity() -> (String, String) {
    canonical_catalog()
        .packs
        .first()
        .cloned()
        .expect("embedded canonical bodies pack records its identity")
}

/// The ladder-resolved parameter bands of the canonical archetype record for
/// `archetype` (record id = its slug), from the embedded pack (WI 884). Drives
/// [`crate::bodygen::generate`]. Same build-integrity panic contract as
/// [`canonical_body`].
pub(crate) fn canonical_bands(archetype: Archetype) -> ArchetypeBands {
    let id = archetype.slug();
    let entry = canonical_catalog().get(id).unwrap_or_else(|| {
        panic!("canonical archetype `{id}` missing from the embedded bodies pack")
    });
    match &entry.record {
        Record::BodyRecipe(r) => r
            .bands
            .unwrap_or_else(|| panic!("canonical archetype `{id}` retains no bands (not shaped?)")),
        other => panic!("canonical record `{id}` is not a body recipe: {other:?}"),
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests;

#[cfg(test)]
mod vocabulary_tests;
