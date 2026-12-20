//! Override sets (WI 548) — authored tuning documents on the merge ladder —
//! and settings (WI 549) — named balance scalars, frozen first, baked at merge.

use super::raw::RecordKind;
use serde::{Deserialize, Serialize};

#[cfg(doc)]
use super::catalog::Catalog;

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
pub(super) struct RawOverrideSet {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    pub(super) format: u32,
    /// The source's identity (shares one namespace with pack ids).
    pub(super) id: String,
    /// Which ladder phase this set applies in.
    pub(super) phase: OverridePhase,
    /// Same-phase set ids this source orders after.
    #[serde(default)]
    pub(super) depends: Vec<String>,
    /// The overrides, applied in authored order.
    pub(super) overrides: Vec<RawOverride>,
}

/// One field operation.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawOverride {
    pub(super) target: Target,
    pub(super) field: String,
    pub(super) op: Op,
}

/// What an override applies to.
#[derive(Debug, Deserialize)]
pub(super) enum Target {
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
    pub(super) fn describe(&self) -> String {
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
pub(super) enum Op {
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
pub(super) enum SetValue {
    Number(f64),
    Bool(bool),
    Text(String),
    List(Vec<String>),
}

/// A settings document as authored: named balance scalars. Its grammar can
/// express **only multiplication factors** — the physical-truth seam in
/// structural form (a scalar cannot set, extend, or delete; it can only
/// modify a physically-defined quantity, and baking rejects the residual
/// originate-by-multiplying-nothing case as a [`ContentError::SeamViolation`]).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawSettings {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    pub(super) format: u32,
    /// The source's identity (shares one namespace with pack/set ids).
    pub(super) id: String,
    /// The named scalars, applied in declaration order (documents in id order).
    pub(super) scalars: Vec<RawScalar>,
}

/// One named balance scalar: a proportional factor bound to a target field.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawScalar {
    /// The scalar's name — frozen once per composition, surfaced in
    /// provenance and [`Catalog::settings`] for telemetry ("real × modifier").
    ///
    /// Naming convention (WI 550): names are a **semi-public contract** — they
    /// appear in telemetry and will be recorded in saves (WI 553). Use
    /// lowercase `snake_case`; renaming a scalar is an outward-facing change.
    pub(super) name: String,
    /// The proportional factor. Must be finite and strictly positive (×0 and
    /// negatives are nonsense in a multiply-only grammar); 1.0 is a legal
    /// identity knob.
    pub(super) factor: f64,
    /// What it multiplies: the 548 target vocabulary plus a field name.
    pub(super) target: Target,
    pub(super) field: String,
    /// Optional human-readable justification, surfaced with the factor in
    /// [`Catalog::settings`] → telemetry (WI 550) — the educational trust
    /// line beside "real × modifier" ("×50 — fuel logistics isn't this
    /// lesson's focus").
    pub(super) rationale: Option<String>,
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
