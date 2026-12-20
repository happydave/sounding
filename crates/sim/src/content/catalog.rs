//! The resolved catalog: provenance (where every resolved value came from, and
//! what it displaced), the fully-typed resolved records, and the catalog itself.

use super::error::ContentError;
use super::merge::merge_composition;
use super::overrides::{OverridePhase, Setting};
use super::star::resolve_sampled_star;
use crate::body_asset::BodyAsset;
use crate::bodygen::{Archetype, ArchetypeBands};
use crate::voxel::Material;
use std::collections::BTreeMap;
use std::path::Path;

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
    pub(super) records: BTreeMap<String, Entry>,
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
