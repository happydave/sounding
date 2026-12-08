//! Scenario document + loader (WI 550, content Slice 1).
//!
//! A **scenario** is the top-level authored content record that composes a
//! playthrough from things that already exist, owning none of them: the world
//! (world-building's [`System`] of [`BodyAsset`]s, by reference), the enabled
//! asset packs, the balance-settings documents (a scenario is a *source of*
//! settings documents — design doctrine, WI 800), its override sets, and the
//! starting state (a craft blueprint by slug, a placement, and the device
//! bindings that map the blueprint's device classes onto catalog records).
//!
//! Loading is validation: every reference must resolve or the load fails with
//! a typed error naming the offender — packs, settings docs, override sets,
//! the blueprint, the system, its body assets, and the device bindings, plus
//! the WI 549 detectors (`validate_body_refs`, seam violation, factor rules)
//! via [`Catalog::compose`]. The document is data; nothing here executes it.
//!
//! Missions (WI 551) are referenced by id like every other document
//! (`content/missions/<id>.ron`), parsed/validated at load, and carried on
//! the loaded scenario for the director's evaluator. The lore payload is
//! opaque.

use crate::body_asset::BodyAsset;
use crate::body_library;
use crate::content::{Catalog, ContentError, DeviceClass, DeviceSpec, OverridePhase, Record};
use crate::frame::FrameId;
use crate::galaxy_hyg::{StarCatalog, StarCatalogError};
use crate::library::{self, LibraryError};
use crate::mission::{parse_mission, Mission, MissionError, Offer};
use crate::system::{CompileError, Placement, System};
use crate::system_library;
use crate::universe::Universe;
use crate::voxel::{DeviceKind, VoxelCraft};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::path::{Path, PathBuf};

/// Scenario documents share the content document family's format version.
pub use crate::content::CONTENT_FORMAT_VERSION;

/// The slug of the built-in canonical body ([`BodyAsset::earthlike`]) — always
/// a known body reference even with an empty body library.
pub const EARTHLIKE_SLUG: &str = "earthlike";

// ---------------------------------------------------------------------------
// The document as authored (RON, `deny_unknown_fields` like all content).
// ---------------------------------------------------------------------------

/// A scenario document as authored.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioDoc {
    /// Document *format* version — must equal [`CONTENT_FORMAT_VERSION`].
    pub format: u32,
    /// Stable identifier; when loaded by reference it must match the file stem.
    pub id: String,
    /// The scenario's own version — an opaque identity string like a pack's
    /// (WI 553: recorded into world saves so a save can be re-resolved
    /// against a drifted document). Optional/additive: absent means
    /// unversioned and is recorded as such.
    #[serde(default)]
    pub version: Option<String>,
    /// Human-facing display name.
    pub name: String,
    /// The world this scenario plays in (referenced, never defined here).
    pub world: WorldRef,
    /// Enabled asset packs, by id (`content/packs/<id>.ron`). List order is
    /// not semantic — composition order comes from the merge ladder.
    pub packs: Vec<String>,
    /// Balance-settings documents, by id (`content/settings/<id>.ron`).
    #[serde(default)]
    pub settings: Vec<String>,
    /// Override sets, by id (`content/overrides/<id>.ron`). Must declare
    /// phase `Patch` or `Scenario` — `Local` is reserved for the player.
    #[serde(default)]
    pub overrides: Vec<String>,
    /// The starting state.
    pub start: StartSpec,
    /// Mission documents, by id (`content/missions/<id>.ron`, WI 551) —
    /// resolved and validated at load like every other reference; offered in
    /// declared order (an `AfterMission` offer must name an earlier-or-any id
    /// in this list).
    #[serde(default)]
    pub missions: Vec<String>,
    /// Opaque narrative payload (the lore store arrives at WI 554).
    #[serde(default)]
    pub lore: Option<String>,
    /// The real-star catalog document, by id (`content/catalogs/<id>.ron`,
    /// WI 1138): the sky's HYG layer and the document a kept System's
    /// catalog-address star must resolve in. Absent ⇒ the procedural-only
    /// galaxy (WI 1129's population).
    #[serde(default)]
    pub star_catalog: Option<String>,
}

/// The scenario's world: consumed by reference from world-building.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
pub enum WorldRef {
    /// The built-in canonical single-body world ([`BodyAsset::earthlike`]).
    Earthlike,
    /// A saved [`System`] by slug (`saves/systems/<slug>.json`), its body
    /// assets resolved from the body library.
    System(String),
}

/// The starting state: one craft, where it starts, and how its device classes
/// bind to catalog records.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StartSpec {
    /// Craft blueprint slug, resolved against `content/blueprints/` then
    /// `saves/crafts/` (both are persist craft-scope documents).
    pub blueprint: String,
    /// Where the craft starts. Extensible; only `Pad` exists in this slice.
    pub placement: StartPlacement,
    /// Device-class → catalog-record-id bindings. Each binding must resolve
    /// to a concrete device record of that class; bindings for classes the
    /// blueprint lacks are permitted (inert — scenarios may over-specify for
    /// reuse across blueprints). Engine and Tank are consumed this slice.
    #[serde(default)]
    pub bindings: BTreeMap<DeviceClass, String>,
}

/// Start placements. Additive by design: new variants arrive with the scenes
/// that need them (convergence A2), never by reshaping `Pad`. Serialize
/// because the placement rides the staged spawn payload.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum StartPlacement {
    /// At rest on the root body's launch pad (surface radius + craft CoM).
    Pad,
    /// On a Kepler orbit about the root body, coasting on rails toward
    /// atmospheric entry (WI 739, the dive): the craft starts at `altitude`
    /// with tangential `speed` (an entry trajectory when the resulting
    /// periapsis falls into the atmosphere) and wakes into active descent
    /// physics when it falls below the `interface` altitude (the automatic
    /// warp-drop + gear hand-off).
    Orbit {
        /// Start altitude above the surface, m.
        altitude: f64,
        /// Tangential start speed, m/s.
        speed: f64,
        /// Entry-interface altitude, m (rails → active wake).
        interface: f64,
    },
    /// At rest afloat on the root body's ocean surface at the scenario
    /// origin (WI 739, the harbor): the craft assembles at its real material
    /// mass and floats — or sinks — on the shared descent/hydro step.
    ///
    /// SCAFFOLD: carries no location — "the origin" stands in for a world
    /// position (a harbor) that world-building's data should supply.
    Afloat,
}

// ---------------------------------------------------------------------------
// Errors — every failure names its offender.
// ---------------------------------------------------------------------------

/// Why a scenario failed to load. Loud and typed, per the content layer's
/// correctness-detector obligation.
#[derive(Debug)]
pub enum ScenarioError {
    /// The scenario file (or a referenced document file) could not be read.
    Io { path: PathBuf, error: String },
    /// The scenario document failed to parse.
    Parse(String),
    /// The scenario declares an unknown format version.
    Format { found: u32 },
    /// The document's internal id does not match the requested reference.
    IdMismatch { expected: String, found: String },
    /// A referenced content document does not exist where its kind lives.
    MissingDocument { kind: &'static str, id: String },
    /// A scenario-referenced override set declares the reserved `Local` phase.
    LocalPhaseReserved { set: String },
    /// The composition failed (parse/merge/seam/detector errors from Slice 0).
    Content(ContentError),
    /// The referenced system does not exist in the system library.
    UnknownSystem { slug: String },
    /// The referenced star catalog document exists but could not be read or
    /// did not validate (a missing one is [`ScenarioError::MissingDocument`]).
    StarCatalog { id: String, error: String },
    /// The system references body assets the body library cannot supply.
    Compile(CompileError),
    /// The placed compile refused (WI 944): a stellar reference did not
    /// resolve, a star-placed body is not recipe-backed / drifted from its
    /// record, or a governing distance is out of domain. Structural compile
    /// errors keep surfacing as [`ScenarioError::Compile`].
    Placed(crate::placed::PlacedError),
    /// A library document failed to load (blueprint / system / body asset).
    Library {
        what: &'static str,
        error: LibraryError,
    },
    /// The starting blueprint was not found in any blueprint location.
    MissingBlueprint { slug: String },
    /// A device binding names a record the catalog does not have (or an
    /// abstract base — those are not content).
    BindingUnknown { class: DeviceClass, id: String },
    /// A device binding resolves to a record of the wrong kind or class.
    BindingWrongClass { class: DeviceClass, id: String },
    /// The blueprint carries a device class this slice consumes, but the
    /// scenario binds no catalog record for it (no silent hardcodes).
    BindingMissing { class: DeviceClass },
    /// The scenario lists the same mission twice.
    DuplicateMission { id: String },
    /// A mission document failed to parse/validate (WI 551).
    Mission { id: String, error: MissionError },
    /// A mission's `AfterMission` offer names a mission not in this scenario.
    UnknownMissionRef { mission: String, after: String },
    /// A world-save per-body record failed at load (WI 891): a snapshot's
    /// integrity digest mismatched, or the record list is malformed.
    BodyRecord(crate::world_save::BodyRecordError),
}

impl fmt::Display for ScenarioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ScenarioError::Io { path, error } => {
                write!(f, "could not read `{}`: {error}", path.display())
            }
            ScenarioError::Parse(e) => write!(f, "scenario parse error: {e}"),
            ScenarioError::Format { found } => write!(
                f,
                "unsupported scenario format version {found} (this build reads {CONTENT_FORMAT_VERSION})"
            ),
            ScenarioError::IdMismatch { expected, found } => write!(
                f,
                "document id `{found}` does not match its reference `{expected}`"
            ),
            ScenarioError::MissingDocument { kind, id } => {
                write!(f, "referenced {kind} `{id}` not found")
            }
            ScenarioError::LocalPhaseReserved { set } => write!(
                f,
                "override set `{set}` declares phase Local — reserved for the player; \
                 a scenario ships Patch or Scenario sets"
            ),
            ScenarioError::Content(e) => write!(f, "content composition failed: {e}"),
            ScenarioError::StarCatalog { id, error } => {
                write!(f, "star catalog `{id}`: {error}")
            }
            ScenarioError::UnknownSystem { slug } => {
                write!(f, "system `{slug}` not found in the system library")
            }
            ScenarioError::Compile(e) => write!(f, "system compile failed: {e:?}"),
            ScenarioError::Placed(e) => write!(f, "placed compile failed: {e}"),
            ScenarioError::Library { what, error } => {
                write!(f, "could not load {what}: {error:?}")
            }
            ScenarioError::MissingBlueprint { slug } => write!(
                f,
                "blueprint `{slug}` not found (looked in content/blueprints/ and saves/crafts/)"
            ),
            ScenarioError::BindingUnknown { class, id } => write!(
                f,
                "device binding {class:?} → `{id}`: no such concrete record in the catalog \
                 (abstract bases are inheritance targets, not content)"
            ),
            ScenarioError::BindingWrongClass { class, id } => write!(
                f,
                "device binding {class:?} → `{id}`: record exists but is not a {class:?} device"
            ),
            ScenarioError::BindingMissing { class } => write!(
                f,
                "blueprint carries {class:?} devices but the scenario binds no catalog record \
                 for {class:?} — assembly takes physical values from content, never hardcodes"
            ),
            ScenarioError::DuplicateMission { id } => {
                write!(f, "mission `{id}` is listed more than once")
            }
            ScenarioError::Mission { id, error } => write!(f, "mission `{id}`: {error}"),
            ScenarioError::UnknownMissionRef { mission, after } => write!(
                f,
                "mission `{mission}` offers after `{after}`, which is not a mission of this \
                 scenario"
            ),
            ScenarioError::BodyRecord(e) => write!(f, "world-save body record: {e}"),
        }
    }
}

impl std::error::Error for ScenarioError {}

impl From<ContentError> for ScenarioError {
    fn from(e: ContentError) -> Self {
        ScenarioError::Content(e)
    }
}

// ---------------------------------------------------------------------------
// Roots — where documents live.
// ---------------------------------------------------------------------------

/// The directory roots a scenario resolves its references against.
#[derive(Debug, Clone)]
pub struct ScenarioRoots {
    /// Authored content root (holds `packs/`, `settings/`, `overrides/`,
    /// `scenarios/`, `blueprints/`).
    pub content: PathBuf,
    /// Player-library root (holds `crafts/`, `bodies/`, `systems/`).
    pub saves: PathBuf,
}

impl Default for ScenarioRoots {
    /// The repository/app convention: `content/` and `saves/` relative to the
    /// working directory (matches the existing app scenes' `saves/…` usage).
    fn default() -> Self {
        ScenarioRoots {
            content: PathBuf::from("content"),
            saves: PathBuf::from("saves"),
        }
    }
}

// ---------------------------------------------------------------------------
// The loaded scenario.
// ---------------------------------------------------------------------------

/// A loaded, fully-validated scenario: every reference resolved.
#[derive(Debug)]
pub struct Scenario {
    /// Stable identifier (matches the document).
    pub id: String,
    /// The document's own (opaque) version string, if authored (WI 553).
    pub version: Option<String>,
    /// Display name.
    pub name: String,
    /// The composed, resolved content catalog (settings baked in).
    pub catalog: Catalog,
    /// The compiled world.
    pub universe: Universe,
    /// The root body's asset (surface constants + fluid medium).
    pub root_asset: BodyAsset,
    /// Every body asset of the compiled world, in system order and
    /// deduplicated (WI 891) — what per-body world-save records are built
    /// over. Includes the root; one entry per asset id even when several
    /// system bodies instance the same asset (per-body records are keyed by
    /// asset id, and a duplicate id in a save is malformed). Always the
    /// **intrinsic** assets — placed views never write back (WI 944, U4).
    pub assets: Vec<BodyAsset>,
    /// The compiled world's root frame (the flight body's frame today).
    pub root_frame: FrameId,
    /// Placed-body views (WI 944): the placement-time re-derived climate per
    /// placed body when the system carries a stellar primary; empty for every
    /// star-less world (all current content). Consumers go through
    /// [`Scenario::effective_medium`] — placed view when one exists,
    /// intrinsic otherwise.
    pub views: Vec<crate::placed::PlacedBodyView>,
    /// The starting craft's lattice, loaded from its blueprint.
    pub blueprint: VoxelCraft,
    /// The starting placement.
    pub placement: StartPlacement,
    /// Validated device bindings (class → concrete catalog record id).
    pub bindings: BTreeMap<DeviceClass, String>,
    /// Opaque lore payload (carried, not interpreted).
    pub lore: Option<String>,
    /// Resolved mission definitions, in the scenario's declared order (WI 551).
    pub missions: Vec<Mission>,
    /// The star catalog context (WI 1138): the loaded document named by
    /// `star_catalog:`, or `none`.
    pub star_catalog: StarCatalog,
}

impl Scenario {
    /// The placed-body view of the body at `frame`, if one exists (WI 944).
    /// The root body and every body of a star-less world have none.
    pub fn view_for(&self, frame: FrameId) -> Option<&crate::placed::PlacedBodyView> {
        self.views.iter().find(|v| v.frame == frame)
    }

    /// The ONE consumer seam (WI 944, §C): the effective fluid medium of the
    /// body at `frame` — the **placed view's re-derived medium when one
    /// exists, the intrinsic asset's otherwise**. Thermal rest-quench, ocean
    /// gating, and the biome-classifier base all read through here when
    /// placed. Today's flight body is the root, which never has a view, so
    /// every shipping scene's medium is bit-unchanged (the star-less
    /// compatibility invariant, pinned by test).
    pub fn effective_medium(
        &self,
        frame: FrameId,
        intrinsic: &BodyAsset,
    ) -> crate::fluid::FluidMedium {
        self.view_for(frame)
            .map(|v| v.medium)
            .unwrap_or(intrinsic.fluid_medium)
    }
}

/// A minimal probe for an override set's declared phase (the full document is
/// parsed again inside the composition; this only enforces the reserved-Local
/// rule with the set's name attached). Unknown fields are ignored here — the
/// strict `deny_unknown_fields` parse happens in [`Catalog::compose`].
#[derive(Debug, Deserialize)]
struct PhaseProbe {
    #[allow(dead_code)]
    format: u32,
    id: String,
    phase: OverridePhase,
}

/// Loads and fully validates the scenario document at `path` against `roots`.
///
/// The returned [`Scenario`] has every reference resolved: composing the
/// catalog (WI 547–549 detectors included), compiling the world, loading the
/// blueprint, and checking the device bindings. Any failure is a typed
/// [`ScenarioError`] naming the offending reference.
pub fn load_scenario(path: &Path, roots: &ScenarioRoots) -> Result<Scenario, ScenarioError> {
    // With no saved body records there is nothing to substitute or verify —
    // the drift list is empty by construction.
    let (scenario, _drift) = load_scenario_resumed(path, roots, &[])?;
    Ok(scenario)
}

/// [`load_scenario`] with a world save's per-body records applied (WI 891):
/// snapshot-tier bodies substitute their pinned assets **before**
/// `System::compile` (load bypasses resolve/derive for them), digest-tier
/// bodies verify against the regenerated assets. Returns the body drift
/// lines alongside the scenario (empty = silent resume); a snapshot
/// integrity failure or malformed record list is a typed error.
pub fn load_scenario_resumed(
    path: &Path,
    roots: &ScenarioRoots,
    saved_bodies: &[crate::world_save::SavedBodyRecord],
) -> Result<(Scenario, Vec<String>), ScenarioError> {
    let text = read(path)?;
    let doc: ScenarioDoc = ron::from_str(&text).map_err(|e| ScenarioError::Parse(e.to_string()))?;
    if doc.format != CONTENT_FORMAT_VERSION {
        return Err(ScenarioError::Format { found: doc.format });
    }
    // Loaded by path: the id must match the file stem (id-based addressing).
    if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
        if stem != doc.id {
            return Err(ScenarioError::IdMismatch {
                expected: stem.to_string(),
                found: doc.id.clone(),
            });
        }
    }
    load_doc_resumed(doc, roots, saved_bodies)
}

/// Loads and validates an already-parsed scenario document (the path-id check
/// is the caller's when a path exists).
pub fn load_doc(doc: ScenarioDoc, roots: &ScenarioRoots) -> Result<Scenario, ScenarioError> {
    let (scenario, _drift) = load_doc_resumed(doc, roots, &[])?;
    Ok(scenario)
}

/// [`load_doc`] with a world save's per-body records applied — see
/// [`load_scenario_resumed`].
pub fn load_doc_resumed(
    doc: ScenarioDoc,
    roots: &ScenarioRoots,
    saved_bodies: &[crate::world_save::SavedBodyRecord],
) -> Result<(Scenario, Vec<String>), ScenarioError> {
    // Missions (WI 551): resolve each referenced document, loudly.
    let mut missions: Vec<Mission> = Vec::with_capacity(doc.missions.len());
    for id in &doc.missions {
        if missions.iter().any(|m| &m.id == id) {
            return Err(ScenarioError::DuplicateMission { id: id.clone() });
        }
        let path = roots.content.join("missions").join(format!("{id}.ron"));
        if !path.exists() {
            return Err(ScenarioError::MissingDocument {
                kind: "mission",
                id: id.clone(),
            });
        }
        let m = parse_mission(&read(&path)?).map_err(|error| ScenarioError::Mission {
            id: id.clone(),
            error,
        })?;
        if m.id != *id {
            return Err(ScenarioError::IdMismatch {
                expected: id.clone(),
                found: m.id,
            });
        }
        missions.push(m);
    }
    // AfterMission offers must reference missions of this scenario.
    for m in &missions {
        if let Offer::AfterMission(after) = &m.offer {
            if !missions.iter().any(|o| &o.id == after) {
                return Err(ScenarioError::UnknownMissionRef {
                    mission: m.id.clone(),
                    after: after.clone(),
                });
            }
        }
    }

    // Gather referenced content documents (missing file = loud, by kind + id).
    let pack_texts = read_docs(&roots.content.join("packs"), &doc.packs, "pack")?;
    let settings_texts = read_docs(
        &roots.content.join("settings"),
        &doc.settings,
        "settings document",
    )?;
    let override_texts = read_docs(
        &roots.content.join("overrides"),
        &doc.overrides,
        "override set",
    )?;

    // Reserved-phase rule: a scenario ships Patch/Scenario sets, never Local.
    for (id, text) in doc.overrides.iter().zip(&override_texts) {
        let probe: PhaseProbe = ron::from_str(text)
            .map_err(|e| ScenarioError::Parse(format!("override set `{id}`: {e}")))?;
        if probe.id != *id {
            return Err(ScenarioError::IdMismatch {
                expected: id.clone(),
                found: probe.id,
            });
        }
        if probe.phase == OverridePhase::Local {
            return Err(ScenarioError::LocalPhaseReserved { set: id.clone() });
        }
    }

    // Compose the catalog (Slice 0 owns parse/merge/bake/detector errors).
    let packs: Vec<&str> = pack_texts.iter().map(String::as_str).collect();
    let settings: Vec<&str> = settings_texts.iter().map(String::as_str).collect();
    let overrides: Vec<&str> = override_texts.iter().map(String::as_str).collect();
    let catalog = Catalog::compose(&packs, &settings, &overrides)?;

    // Composition sources must include each requested id (a file whose
    // internal id differs from its stem would otherwise slip through).
    for id in doc.packs.iter().chain(&doc.settings).chain(&doc.overrides) {
        if !catalog.sources.iter().any(|s| s == id) {
            return Err(ScenarioError::IdMismatch {
                expected: id.clone(),
                found: "(absent from composition sources)".to_string(),
            });
        }
    }

    // Cross-boundary body references: pack body records against the body
    // library (plus the built-in earthlike).
    let mut known: BTreeSet<String> = body_library::list_bodies(&roots.saves.join("bodies"))
        .into_iter()
        .map(|e| e.slug)
        .collect();
    known.insert(EARTHLIKE_SLUG.to_string());
    catalog.validate_body_refs(&known)?;

    // The world, by reference. Saved per-body records apply to the resolved
    // asset list before compile (WI 891): pinned snapshots substitute in,
    // digest fingerprints verify — the drift lines carry out to the caller.
    // Both arms route through the placed compile seam (WI 944): a star-less
    // system takes the identical `System::compile` path inside it (zero
    // views, bit-identical universe); a system with a stellar primary
    // additionally yields the placed-body views.
    // The star catalog context (WI 1138): the named document or `none`.
    let star_catalog = match &doc.star_catalog {
        None => StarCatalog::none(),
        Some(id) => StarCatalog::load(&roots.content, id).map_err(|e| match e {
            StarCatalogError::Missing { .. } => ScenarioError::MissingDocument {
                kind: "star catalog",
                id: id.clone(),
            },
            other => ScenarioError::StarCatalog {
                id: id.clone(),
                error: other.to_string(),
            },
        })?,
    };
    let placed_compile = |system: &System, assets: &[BodyAsset], catalog: &Catalog| {
        crate::placed::compile_system(system, assets, catalog, &star_catalog).map_err(|e| match e {
            // Structural failures keep their historical spelling.
            crate::placed::PlacedError::Compile(c) => ScenarioError::Compile(c),
            other => ScenarioError::Placed(other),
        })
    };
    let (compiled, root_frame, root_asset, assets, body_drift) = match &doc.world {
        WorldRef::Earthlike => {
            let mut assets = vec![BodyAsset::earthlike()];
            let body_drift = crate::world_save::apply_body_records(saved_bodies, &mut assets)
                .map_err(ScenarioError::BodyRecord)?;
            let asset = assets[0].clone();
            let system = System::single_body(EARTHLIKE_SLUG, "Earthlike", &asset.id);
            let compiled = placed_compile(&system, std::slice::from_ref(&asset), &catalog)?;
            (compiled, FrameId::CENTRAL_BODY, asset, assets, body_drift)
        }
        WorldRef::System(slug) => {
            let sys_path = system_library::system_path(&roots.saves.join("systems"), slug);
            if !sys_path.exists() {
                return Err(ScenarioError::UnknownSystem { slug: slug.clone() });
            }
            let system =
                system_library::load_system(&sys_path).map_err(|error| ScenarioError::Library {
                    what: "system",
                    error,
                })?;
            let mut assets = Vec::new();
            for entry in body_library::list_bodies(&roots.saves.join("bodies")) {
                let asset = body_library::load_body(&entry.path).map_err(|error| {
                    ScenarioError::Library {
                        what: "body asset",
                        error,
                    }
                })?;
                assets.push(asset);
            }
            assets.push(BodyAsset::earthlike());
            // The world's assets, in system order and deduplicated (two
            // system bodies may instance one asset): what saved records apply
            // to, what compile reads, and what per-body records are built
            // over. Library bodies the system does not reference are not part
            // of this world — a saved record naming one is "not in the
            // resolved world" drift, not a silent apply.
            let mut world_assets: Vec<BodyAsset> = Vec::new();
            for b in &system.bodies {
                if world_assets.iter().all(|a| a.id != b.asset_id) {
                    if let Some(a) = assets.iter().find(|a| a.id == b.asset_id) {
                        world_assets.push(a.clone());
                    }
                }
            }
            let body_drift = crate::world_save::apply_body_records(saved_bodies, &mut world_assets)
                .map_err(ScenarioError::BodyRecord)?;
            let compiled = placed_compile(&system, &world_assets, &catalog)?;
            let root = system
                .bodies
                .iter()
                .find(|b| matches!(b.placement, Placement::Root))
                .expect("compile validated exactly one root");
            let root_asset = world_assets
                .iter()
                .find(|a| a.id == root.asset_id)
                .expect("compile validated known assets")
                .clone();
            (compiled, root.frame, root_asset, world_assets, body_drift)
        }
    };

    // The starting blueprint: authored location first, then the player library.
    let blueprint = load_blueprint(&doc.start.blueprint, roots)?;

    // Device bindings: every binding resolves to a concrete record of its
    // class; classes this slice consumes are required when the blueprint
    // carries such devices.
    for (class, id) in &doc.start.bindings {
        match catalog.get(id).map(|e| &e.record) {
            None => {
                return Err(ScenarioError::BindingUnknown {
                    class: *class,
                    id: id.clone(),
                })
            }
            Some(Record::Device(d)) if spec_class(&d.spec) == *class => {}
            Some(_) => {
                return Err(ScenarioError::BindingWrongClass {
                    class: *class,
                    id: id.clone(),
                })
            }
        }
    }
    for (kind, class) in [
        (DeviceKind::Engine, DeviceClass::Engine),
        (DeviceKind::Tank, DeviceClass::Tank),
    ] {
        let present = blueprint.devices.iter().any(|d| d.kind == kind);
        if present && !doc.start.bindings.contains_key(&class) {
            return Err(ScenarioError::BindingMissing { class });
        }
    }

    Ok((
        Scenario {
            id: doc.id,
            version: doc.version,
            name: doc.name,
            catalog,
            universe: compiled.universe,
            root_asset,
            assets,
            root_frame,
            views: compiled.views,
            blueprint,
            placement: doc.start.placement,
            bindings: doc.start.bindings,
            lore: doc.lore,
            missions,
            star_catalog,
        },
        body_drift,
    ))
}

/// The device class a resolved spec belongs to.
fn spec_class(spec: &DeviceSpec) -> DeviceClass {
    match spec {
        DeviceSpec::Engine { .. } => DeviceClass::Engine,
        DeviceSpec::Tank { .. } => DeviceClass::Tank,
        DeviceSpec::Battery { .. } => DeviceClass::Battery,
        DeviceSpec::Motor { .. } => DeviceClass::Motor,
    }
}

fn read(path: &Path) -> Result<String, ScenarioError> {
    std::fs::read_to_string(path).map_err(|e| ScenarioError::Io {
        path: path.to_path_buf(),
        error: e.to_string(),
    })
}

/// Reads `<dir>/<id>.ron` for each id, mapping a missing file to a
/// [`ScenarioError::MissingDocument`] naming the kind and id.
fn read_docs(dir: &Path, ids: &[String], kind: &'static str) -> Result<Vec<String>, ScenarioError> {
    let mut texts = Vec::with_capacity(ids.len());
    for id in ids {
        let path = dir.join(format!("{id}.ron"));
        if !path.exists() {
            return Err(ScenarioError::MissingDocument {
                kind,
                id: id.clone(),
            });
        }
        texts.push(read(&path)?);
    }
    Ok(texts)
}

/// Resolves a blueprint slug: `content/blueprints/<slug>.json`, then
/// `saves/crafts/<slug>.json`. Both are versioned persist craft documents.
fn load_blueprint(slug: &str, roots: &ScenarioRoots) -> Result<VoxelCraft, ScenarioError> {
    let candidates = [
        roots
            .content
            .join("blueprints")
            .join(format!("{slug}.json")),
        roots.saves.join("crafts").join(format!("{slug}.json")),
    ];
    for path in &candidates {
        if path.exists() {
            return library::load_craft(path).map_err(|error| ScenarioError::Library {
                what: "blueprint",
                error,
            });
        }
    }
    Err(ScenarioError::MissingBlueprint {
        slug: slug.to_string(),
    })
}

#[cfg(test)]
mod tests;
