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

mod canonical;
mod catalog;
mod error;
mod fields;
mod merge;
mod overrides;
mod raw;
mod resolve;
mod star;
mod vocabulary;

pub(crate) use canonical::{
    canonical_bands, canonical_body, canonical_pack_identity, try_canonical_body,
};
pub use canonical::{embedded_catalog, embedded_pack_source};
pub use catalog::{
    BodyRecipeRecord, BodyRefRecord, Catalog, DeviceRecord, DeviceSpec, Entry, FieldProvenance,
    MaterialRecord, ProvValue, Provenance, Record, ResourceRecord, Shadow, SourceRef,
    StarDefinition, StarRecord, StellarStage, SurfaceLayerRecord,
};
pub use error::ContentError;
pub use overrides::{OverridePhase, Setting};
pub use raw::{DeviceClass, RecordKind};
pub(crate) use star::fixed_star_from_independents;
pub use vocabulary::{
    band_names, BAND_SUFFIXES, BODY_DERIVATION_INPUTS, BODY_FIXED_DERIVED, BODY_FIXED_INDEPENDENTS,
    BODY_NON_PHYSICAL_FIELDS, BODY_SAMPLED_DERIVED, BODY_SAMPLED_DRAWN, STAR_DERIVED,
    STAR_INDEPENDENTS, STAR_NON_PHYSICAL_FIELDS,
};

#[cfg(doc)]
use crate::voxel::Material;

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

/// The largest integer an authored (f64 Num) `surface_seed` may carry: 2^53,
/// the ceiling of exact integer representation in an f64. Above it the slot
/// silently loses precision, so validation rejects it loudly instead (WI 891,
/// parked decision (b) from WIs 881/883).
pub(crate) const MAX_AUTHORED_SEED: f64 = 9_007_199_254_740_992.0;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod vocabulary_tests;
