//! Versioned persistence format (WI 498).
//!
//! The single, explicitly versioned serialization format for a craft, a
//! subassembly, a blueprint, or (scaled up) a whole-world save — **one envelope,
//! one version line, several uses.** It is versioned *from the first commit*
//! because every saved artifact becomes a migration liability the moment the
//! schema drifts.
//!
//! This is **durable persistence**, deliberately distinct from the ephemeral
//! runtime bus (`Command`/`Telemetry`, WI 502): those are unversioned wire shapes
//! for live clients; these are versioned saves. Do not route saves through the
//! telemetry types.
//!
//! At format version 1 the content model does not exist yet — the structural
//! lattice, devices, resource graph, and crew arrive with later toys. So the
//! payload here is **skeletal and extensible**: it embeds the real WI 497
//! world-coordinate types plus metadata, and reserves empty, opaque containers
//! that later toys fill in. Filling a reserved container that has **never had a
//! producer** is treated like the additive-variant rule (no format bump — zero
//! documents exist whose meaning changes; see `WorldPayload::vessels`, WI 856);
//! a bump remains reserved for reshaping a payload that real documents carry.

use crate::body_asset::BodyAsset;
use crate::frame::WorldPos;
use crate::system::System;
use crate::vessel::VesselRecord;
use crate::voxel::VoxelCraft;
use serde::{Deserialize, Serialize};
use std::fmt;

/// Current on-disk format version. Increments **only** on a schema change — it is
/// deliberately independent of the crate's semantic version (which bumps one
/// patch per work item). A monotonic integer is what makes it a migration signal.
///
/// **Additive-variant rule:** adding a new [`Payload`]/[`Kind`] variant does **not**
/// bump this. Existing documents are byte-unchanged by a new variant, and an older
/// build meeting the new kind rejects it as an unknown kind (`Malformed`). A version
/// bump is reserved for changes to an *existing* payload's shape (which would require
/// a migration arm). `BodyAsset` (WI 760) and `System` (WI 761) were added additively.
///
/// History: 2 = WI 824 face panels (v1 retired at WI 820, body-asset kind
/// re-widened at WI 891); 3 = WI 892 surface-layer stack (`SurfaceRecipe`'s
/// flat areas → the ordered layer list; the v2 arm migrates on load).
pub const FORMAT_VERSION: u32 = 3;

/// What a serialized artifact is used as. One format, several uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Craft,
    Subassembly,
    Blueprint,
    WorldSave,
    /// A celestial body asset (WI 760) — added additively; the format version is
    /// unchanged because existing documents are untouched by a new payload variant.
    BodyAsset,
    /// A star system (WI 761): body-asset references + placements. Added additively.
    System,
    /// A vessel record (WI 855, multiplayer arc): a vessel's identity + time-stamped
    /// semantic state — the sync unit and world-save element. Added additively.
    VesselRecord,
    /// A body catalog reference (WI 891): recipe/archetype + seed + output
    /// version + digest — regenerates instead of snapshotting. Added additively.
    BodyRef,
}

/// A craft-scope serialized subgraph. A craft, a subassembly, and a blueprint are
/// the **same shape** at different scopes; the [`Payload`] kind distinguishes them.
///
/// At format version 1 the voxel/device contents are real (WI 505), filled in
/// place over WI 498's previously-opaque placeholders. The `resources` and `crew`
/// containers remain reserved (opaque `Value`s, empty) until their toys.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CraftSubgraph {
    /// Stable identifier. **Document/slug identity** (a blueprint's name-derived
    /// id, the library slot) — *not* instance identity: two spawns of one
    /// blueprint share this but are different vessels (see `vessel_id`).
    pub id: String,
    /// Human-facing display name.
    pub name: String,
    /// Durable vessel **instance** identity (WI 855, multiplayer arc): minted by
    /// [`crate::vessel::mint_vessel_id`] when a craft first becomes a shareable
    /// universe instance, kept for the vessel's life. Absent (and not encoded)
    /// for blueprints/templates and pre-855 documents — additive, no format bump.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vessel_id: Option<String>,
    /// A WI 497 world-coordinate value — the craft's reference placement.
    pub reference_position: WorldPos,
    /// The voxel lattice + devices + attachment interface (WI 505).
    #[serde(default)]
    pub craft: VoxelCraft,
    /// Reserved: resource reservoirs / converters / conduits (Toy 7).
    #[serde(default)]
    pub resources: Vec<serde_json::Value>,
    /// Reserved: assigned crew (later).
    #[serde(default)]
    pub crew: Vec<serde_json::Value>,
}

impl CraftSubgraph {
    /// Builds a craft subgraph carrying `craft`.
    pub fn new(
        id: impl Into<String>,
        name: impl Into<String>,
        reference_position: WorldPos,
        craft: VoxelCraft,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            vessel_id: None,
            reference_position,
            craft,
            resources: Vec::new(),
            crew: Vec::new(),
        }
    }
}

/// World-save payload — the same machinery scaled to the universe, **distinct**
/// from a craft subgraph. Skeletal until its reserved containers are consumed.
#[derive(Clone, Debug, PartialEq, Default, Serialize, Deserialize)]
pub struct WorldPayload {
    /// The universe's vessels as [`VesselRecord`]s (WI 856: the universe
    /// server's table serialized — the multiplayer design's "world-save as the
    /// snapshot substrate"; content WI 553 composes on this same shape, seam J1).
    ///
    /// Typed from the reserved opaque stub **without a format bump**: the
    /// container never had a producer (verified at WI 856 — no constructor
    /// outside tests existed), every prior document holds `[]`/absent, which
    /// decodes identically under both types, so the migration liability is
    /// exactly zero. Converter timestamps / terrain patches remain future
    /// world-persistence concerns.
    #[serde(default)]
    pub vessels: Vec<VesselRecord>,
    /// The played scenario's savable state (WI 553): content identity
    /// (scenario + packs + the frozen settings map), mission/session
    /// progress, and the flight state. Additive/optional — absent in every
    /// pre-553 document (and in the multiplayer server's vessels-only world
    /// saves), so `FORMAT_VERSION` is unchanged per the additive rule above.
    /// Economy state joins this member additively with WI 552.
    /// Boxed so the rarely-present member does not inflate every
    /// [`Payload`] (the same discipline as the netclient's boxed publish).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scenario: Option<Box<crate::world_save::ScenarioSaveState>>,
}

/// The payload, internally tagged by `kind`. The three craft-scope kinds share
/// [`CraftSubgraph`]; world-save carries its own [`WorldPayload`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Payload {
    Craft(CraftSubgraph),
    Subassembly(CraftSubgraph),
    Blueprint(CraftSubgraph),
    WorldSave(WorldPayload),
    /// A celestial body asset (WI 760): the intrinsic, reusable definition of a
    /// planet/moon (no placement). Carried by its own [`BodyAsset`] payload.
    BodyAsset(BodyAsset),
    /// A star system (WI 761): body-asset references + placements that compile to a
    /// `Universe`.
    System(System),
    /// A vessel record (WI 855, multiplayer arc): identity + ownership + a
    /// universe-time-stamped craft subgraph and rails motion — the multiplayer
    /// sync unit and the world-save vessel element. Added additively; the format
    /// version is unchanged per the additive-variant rule.
    VesselRecord(VesselRecord),
    /// A body catalog reference (WI 891): the persisted "recipe+seed is truth"
    /// spelling — the body regenerates through resolve/derive on load and is
    /// digest-verified. Added additively per the additive-variant rule.
    BodyRef(crate::body_ref::BodyRef),
}

impl Payload {
    /// The kind tag for this payload.
    pub fn kind(&self) -> Kind {
        match self {
            Payload::Craft(_) => Kind::Craft,
            Payload::Subassembly(_) => Kind::Subassembly,
            Payload::Blueprint(_) => Kind::Blueprint,
            Payload::WorldSave(_) => Kind::WorldSave,
            Payload::BodyAsset(_) => Kind::BodyAsset,
            Payload::System(_) => Kind::System,
            Payload::VesselRecord(_) => Kind::VesselRecord,
            Payload::BodyRef(_) => Kind::BodyRef,
        }
    }
}

/// A complete versioned document: the format envelope.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SavedDocument {
    /// The format version this document was written at.
    pub format_version: u32,
    /// The payload (and, via its tag, the kind).
    pub payload: Payload,
}

impl SavedDocument {
    /// Wraps a payload at the current [`FORMAT_VERSION`].
    pub fn new(payload: Payload) -> Self {
        Self {
            format_version: FORMAT_VERSION,
            payload,
        }
    }

    /// The kind of this document.
    pub fn kind(&self) -> Kind {
        self.payload.kind()
    }

    /// Serializes to pretty JSON (human-inspectable).
    pub fn to_json(&self) -> Result<String, FormatError> {
        serde_json::to_string_pretty(self).map_err(|e| FormatError::Malformed(e.to_string()))
    }

    /// Loads from JSON with a **two-stage parse**: a version-stable [`VersionProbe`]
    /// reads the format version *first* and rejects an unsupported one, so a newer
    /// file is rejected by version rather than by an incidental payload-shape
    /// mismatch. The `match` below is the **migration seam** — call sites do not
    /// change when future migrations are added; new arms attach here.
    pub fn from_json(s: &str) -> Result<SavedDocument, FormatError> {
        let probe: VersionProbe =
            serde_json::from_str(s).map_err(|e| FormatError::Malformed(e.to_string()))?;
        match probe.format_version {
            FORMAT_VERSION => {
                let mut doc: SavedDocument =
                    serde_json::from_str(s).map_err(|e| FormatError::Malformed(e.to_string()))?;
                doc.normalize_craft();
                doc.validate_craft_shapes()?;
                doc.validate_vehicle_parts()?;
                Ok(doc)
            }
            // v2 → v3 (WI 892): the only reshape is `SurfaceRecipe` (flat
            // `terrain`/`crater`/`material` areas → the ordered layer stack),
            // which real documents carry in exactly two places — a body-asset
            // payload's `surface`, and the embedded bodies of a world-save's
            // snapshot-tier records (whose recorded digests are then restored
            // over the migrated body; the recorded output_version is left
            // untouched, so an old snapshot stays an old-generator pin and
            // WI 891's drift line reports it). Every other kind is
            // shape-unchanged and re-tags through the direct parse.
            2 => {
                let kind: KindProbe =
                    serde_json::from_str(s).map_err(|e| FormatError::Malformed(e.to_string()))?;
                let mut doc = match kind.payload.kind {
                    Kind::BodyAsset | Kind::WorldSave => {
                        let mut root: serde_json::Value = serde_json::from_str(s)
                            .map_err(|e| FormatError::Malformed(e.to_string()))?;
                        if let Some(surface) = root.pointer_mut("/payload/surface") {
                            migrate_flat_surface(surface);
                        }
                        if let Some(records) = root
                            .pointer_mut("/payload/scenario/bodies")
                            .and_then(|v| v.as_array_mut())
                        {
                            for record in records {
                                if let Some(surface) = record.pointer_mut("/body/surface") {
                                    migrate_flat_surface(surface);
                                }
                            }
                        }
                        serde_json::from_value::<SavedDocument>(root)
                            .map_err(|e| FormatError::Malformed(e.to_string()))?
                    }
                    _ => serde_json::from_str::<SavedDocument>(s)
                        .map_err(|e| FormatError::Malformed(e.to_string()))?,
                };
                doc.format_version = FORMAT_VERSION;
                if let Payload::WorldSave(w) = &mut doc.payload {
                    if let Some(scenario) = &mut w.scenario {
                        for record in &mut scenario.bodies {
                            if let crate::world_save::SavedBodyRecord::Snapshot {
                                digest,
                                body,
                                ..
                            } = record
                            {
                                *digest = crate::body_digest::digest_hex(body);
                            }
                        }
                    }
                }
                doc.normalize_craft();
                doc.validate_craft_shapes()?;
                doc.validate_vehicle_parts()?;
                Ok(doc)
            }
            // Format v1 (pre-WI-824 legacy cell-panel flags) was retired at
            // WI 820 (pre-release, owner direction): its migration is gone and
            // v1 files are rejected by version — **except the body-asset
            // kind** (WI 891): the v1→v2 reshape was craft-scope only, and
            // real pre-recipe body files exist on disk (`saves/bodies/`).
            // Those migrate in memory, chaining through the WI 892 surface
            // conversion (a re-save writes the current version); every other
            // v1 kind keeps the WI 820 rejection.
            1 => {
                let kind: KindProbe =
                    serde_json::from_str(s).map_err(|_| FormatError::UnsupportedVersion(1))?;
                if kind.payload.kind != Kind::BodyAsset {
                    return Err(FormatError::UnsupportedVersion(1));
                }
                let mut root: serde_json::Value =
                    serde_json::from_str(s).map_err(|e| FormatError::Malformed(e.to_string()))?;
                if let Some(surface) = root.pointer_mut("/payload/surface") {
                    migrate_flat_surface(surface);
                }
                let mut doc = serde_json::from_value::<SavedDocument>(root)
                    .map_err(|e| FormatError::Malformed(e.to_string()))?;
                doc.format_version = FORMAT_VERSION;
                doc.normalize_craft();
                doc.validate_craft_shapes()?;
                doc.validate_vehicle_parts()?;
                Ok(doc)
            }
            other => Err(FormatError::UnsupportedVersion(other)),
        }
    }

    /// Restore the sorted-store invariants on a craft-scope payload (defensive,
    /// for documents whose producer did not order the stores — the WI 820
    /// determinism discipline).
    fn normalize_craft(&mut self) {
        let craft = match &mut self.payload {
            Payload::Craft(c) | Payload::Subassembly(c) | Payload::Blueprint(c) => &mut c.craft,
            // A vessel record embeds a full craft subgraph — it gets the same
            // load hygiene as the craft-scope kinds (WI 855).
            Payload::VesselRecord(r) => &mut r.structure.craft,
            Payload::WorldSave(w) => {
                for vessel in &mut w.vessels {
                    vessel.structure.craft.normalize_vehicle_parts();
                }
                if let Some(scenario) = &mut w.scenario {
                    scenario.craft.voxels.normalize_vehicle_parts();
                }
                return;
            }
            Payload::BodyAsset(_) | Payload::System(_) | Payload::BodyRef(_) => return,
        };
        craft.normalize_shapes();
        craft.normalize_face_panels();
        craft.normalize_vehicle_parts();
    }

    /// Refuse a document that holds a craft whose vehicle parts do not make sense (WI 3630), the
    /// crafts inside a world save included.
    fn validate_vehicle_parts(&self) -> Result<(), FormatError> {
        let crafts: Vec<&VoxelCraft> = match &self.payload {
            Payload::Craft(c) | Payload::Subassembly(c) | Payload::Blueprint(c) => vec![&c.craft],
            Payload::VesselRecord(r) => vec![&r.structure.craft],
            Payload::WorldSave(w) => w
                .vessels
                .iter()
                .map(|v| &v.structure.craft)
                .chain(w.scenario.iter().map(|s| &s.craft.voxels))
                .collect(),
            Payload::BodyAsset(_) | Payload::System(_) | Payload::BodyRef(_) => Vec::new(),
        };
        crafts
            .into_iter()
            .try_for_each(|c| c.check_vehicle_parts().map_err(FormatError::Malformed))
    }

    /// Validate shaped-cell data on a craft-scope payload (WI 831): the
    /// orientation is an index into the frozen 24-entry rotation table — an
    /// out-of-range value is malformed input, rejected at the boundary (never a
    /// panic or a silent modulo). Unknown form names are already rejected by the
    /// enum decode itself.
    fn validate_craft_shapes(&self) -> Result<(), FormatError> {
        let craft = match &self.payload {
            Payload::Craft(c) | Payload::Subassembly(c) | Payload::Blueprint(c) => &c.craft,
            // Same boundary validation for the subgraph a vessel record embeds.
            Payload::VesselRecord(r) => &r.structure.craft,
            Payload::WorldSave(_)
            | Payload::BodyAsset(_)
            | Payload::System(_)
            | Payload::BodyRef(_) => return Ok(()),
        };
        for s in &craft.shapes {
            if s.orientation as usize >= crate::shape::rotations().len() {
                return Err(FormatError::Malformed(format!(
                    "shaped cell ({}, {}, {}): orientation {} out of range (0..24)",
                    s.cell.x, s.cell.y, s.cell.z, s.orientation
                )));
            }
        }
        Ok(())
    }
}

/// Version-stable header for the first load stage. Deserializes only the format
/// version, ignoring the payload, so it parses regardless of how a future
/// version's payload is shaped. **Its fields must not change across versions.**
#[derive(Deserialize)]
struct VersionProbe {
    format_version: u32,
}

/// Kind-only probe for the v1 compatibility arm (WI 891): reads just the
/// payload's `kind` tag, so a v1 craft document (whose payload shape no longer
/// parses) is still classified — and rejected by version — without a payload
/// decode.
#[derive(Deserialize)]
struct KindProbe {
    payload: KindOnly,
}

/// See [`KindProbe`].
#[derive(Deserialize)]
struct KindOnly {
    kind: Kind,
}

/// v2 → v3 surface conversion (WI 892), at the JSON level so the pre-stack
/// shape needs no legacy struct: the flat `terrain`/`crater`/`material` areas
/// become one layer each — **in that canonical order** — carrying their blob
/// as the layer's params; a null area produces no layer (exactly the lenient
/// readers' "absent = defaults"), and each converted layer takes its type's
/// slug as its well-known id. Unrecognized keys inside a blob are carried
/// verbatim (the readers ignored them before; no new data loss). A surface
/// already carrying `layers` is left untouched (defensive idempotence).
fn migrate_flat_surface(surface: &mut serde_json::Value) {
    let Some(obj) = surface.as_object_mut() else {
        return;
    };
    if obj.contains_key("layers") {
        return;
    }
    let mut layers = Vec::new();
    for layer_type in crate::body_asset::SurfaceLayerType::ALL {
        if let Some(params) = obj.remove(layer_type.slug()) {
            if !params.is_null() {
                layers.push(serde_json::json!({
                    "id": layer_type.slug(),
                    "layer_type": layer_type.slug(),
                    "enabled": true,
                    "params": params,
                }));
            }
        }
    }
    obj.insert("layers".to_string(), serde_json::Value::Array(layers));
}

/// A persistence-format error. Typed and non-panicking, so malformed or foreign
/// input is rejected cleanly at the boundary.
#[derive(Debug, Clone, PartialEq)]
pub enum FormatError {
    /// Malformed/truncated input, a missing required field (including a missing
    /// version), or an unknown kind — and, on save, a serialize failure.
    Malformed(String),
    /// The document declares a format version this build does not support.
    UnsupportedVersion(u32),
}

impl fmt::Display for FormatError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FormatError::Malformed(m) => write!(f, "malformed serialized document: {m}"),
            FormatError::UnsupportedVersion(v) => write!(
                f,
                "unsupported format version {v} (this build supports {FORMAT_VERSION})"
            ),
        }
    }
}

impl std::error::Error for FormatError {}

#[cfg(test)]
mod tests;
