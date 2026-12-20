//! Errors: why a composition failed to load.

use super::CONTENT_FORMAT_VERSION;
use std::fmt;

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
