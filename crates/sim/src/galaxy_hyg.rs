//! The HYG real-star override pack (WI 1137, universe-gen slice 6 — design
//! item 6; U6 the sky is real data, U7 clean licensing, I5 untrusted-pack
//! rules): the RON **pack document** of real stars converted from
//! the HYG catalog (Hipparcos / Yale Bright Star / Gliese — CC BY-SA 4.0,
//! no Gaia-derived column) — a **runtime-loaded content document**
//! (`content/catalogs/<id>.ron`, WI 1138: nothing is compiled in) held by the
//! galaxy layer's [`StarCatalog`] context — its loader + validator + leaf index, the
//! **converter** (HYG CSV → pack text, a pure function), the colour /
//! spectral-type → temperature rules, the **census class** a real star
//! takes in the procedural merge, and the fixed star **recipe** (explicit
//! independents + three pins) a main-sequence real star can be emitted as
//! so `generate-system` forms a system around it.
//!
//! **Content is data, never code.** Loading deserializes (header-first
//! format probe, `deny_unknown_fields`) and validates; every failure is a
//! typed [`HygError`] naming the record or field. There is no process
//! global: a [`StarCatalog`] is `None` (WI 1129's pure procedural galaxy)
//! or one loaded document, passed explicitly to every galaxy function.
//!
//! **Determinism.** No libm: the only transcendental need is `det_log10`
//! (the distance modulus) and `det_pow10` (the recipe's pinned luminosity);
//! the galaxy no-libm source scan covers this file. The converter writes
//! records in id order with shortest-round-trip floats, so the same CSV and
//! parameters always yield a byte-identical pack (plan I5).
//!
//! **Evidence.** Every constant cites its row in the WI's `research-hyg.md`
//! (§A catalog facts, §B/§R.1 the rotation matrix, §R.2 temperatures,
//! §R.3 completeness) or WI 1129's `research-galaxy-constants.md` §G.2 (the
//! Pecaut–Mamajek dwarf rows), with that row's label.

use crate::content::ContentError;
use crate::formation_math::{det_log10, det_pow10};
use crate::galaxy::{
    class_age_band, star_pack_id, GalaxyError, SectorId, StarAddress, StarClass, StarKind, HOME,
};
use crate::galaxy_sky::{apparent_magnitude, bolometric_correction_v, M_BOL_SUN};
use crate::star_derive::SOLAR_EFFECTIVE_TEMPERATURE;
use glam::DVec3;
use serde::Deserialize;
use std::collections::HashMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;

// ---------------------------------------------------------------------------
// The pack document (plan A.1)
// ---------------------------------------------------------------------------

/// Version of the HYG pack *document format* (its own line, distinct from
/// `content::CONTENT_FORMAT_VERSION` and from `GALAXY_OUTPUT_VERSION`). A
/// pack declaring another value is refused by version, never by an
/// incidental unknown-field error. History: 1 = WI 1137.
pub const HYG_PACK_FORMAT_VERSION: u32 = 1;

/// The content-root subdirectory star catalog documents resolve from:
/// `<content>/catalogs/<id>.ron` (WI 1138 plan A.2 — the `<kind>/<id>.ron`
/// rule packs, settings, overrides and missions already follow).
pub const STAR_CATALOG_DIR: &str = "catalogs";

/// The shipped document's id (`content/catalogs/hyg.ron`).
pub const SHIPPED_STAR_CATALOG_ID: &str = "hyg";

/// Where a record's effective temperature came from (plan A.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum TemperatureSource {
    /// Ballesteros 2012 from the catalog's B−V.
    ColourIndex,
    /// The spectral-letter × luminosity-class table (no B−V).
    SpectralType,
    /// Neither available: the G-dwarf value.
    Default,
}

impl TemperatureSource {
    /// The RON spelling (the unit-variant name).
    pub fn label(self) -> &'static str {
        match self {
            TemperatureSource::ColourIndex => "ColourIndex",
            TemperatureSource::SpectralType => "SpectralType",
            TemperatureSource::Default => "Default",
        }
    }
}

/// Whether the record's distance is the catalog's or the nominal
/// placeholder (plan "Placeholder distances").
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum DistanceQuality {
    Measured,
    Nominal,
}

impl DistanceQuality {
    /// The RON spelling.
    pub fn label(self) -> &'static str {
        match self {
            DistanceQuality::Measured => "Measured",
            DistanceQuality::Nominal => "Nominal",
        }
    }
}

/// The authored pack header + records, exactly as written (serde; unknown
/// fields refused — data never code).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawPack {
    format: u32,
    catalog: String,
    catalog_version: String,
    source_url: String,
    source_file: String,
    licence: String,
    licence_url: String,
    attribution: String,
    bright_limit: f64,
    nearby_radius_pc: f64,
    nominal_distance_pc: f64,
    count: usize,
    stars: Vec<RawStar>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawStar {
    id: u32,
    #[serde(default)]
    hip: Option<u32>,
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    con: Option<String>,
    /// Galaxy-frame position, pc (the converter owns the rotation).
    position: (f64, f64, f64),
    /// Absolute V magnitude (apparent V from HOME = this + the distance
    /// modulus; the apparent value is not stored — one spelling).
    absolute_v: f64,
    temperature: f64,
    temperature_source: TemperatureSource,
    #[serde(default)]
    colour_index: Option<f64>,
    #[serde(default)]
    spectral_type: Option<String>,
    distance: DistanceQuality,
}

/// Typed failures of the pack loader and the converter (plan I3/A.2).
#[derive(Clone, Debug, PartialEq)]
pub enum HygError {
    /// The document did not parse as RON of the expected shape.
    Parse(String),
    /// The document declares another format version.
    Format { found: u32 },
    /// A header field is missing, empty or unphysical.
    BadHeader { field: &'static str },
    /// `count` disagrees with the record list.
    CountMismatch { declared: usize, found: usize },
    /// Two records share a HYG id.
    DuplicateId(u32),
    /// A numeric field is NaN or infinite.
    NonFinite { id: u32, field: &'static str },
    /// A field is outside its physical domain (e.g. temperature ≤ 0).
    Unphysical { id: u32, field: &'static str },
    /// A string field carries a control character.
    BadString { id: u32, field: &'static str },
    /// A record's position lies outside the root octree cube.
    OutsideGalaxy { id: u32 },
    /// The CSV is malformed at `line` (1-based).
    Csv { line: usize, reason: String },
    /// The CSV header lacks a required column.
    MissingColumn(String),
    /// The star cannot be spelled as a main-sequence recipe.
    NotEligible { id: u32, reason: String },
}

impl fmt::Display for HygError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            HygError::Parse(e) => write!(f, "HYG pack does not parse: {e}"),
            HygError::Format { found } => write!(
                f,
                "HYG pack format {found} is not the supported {HYG_PACK_FORMAT_VERSION}"
            ),
            HygError::BadHeader { field } => {
                write!(f, "HYG pack header field `{field}` is invalid")
            }
            HygError::CountMismatch { declared, found } => {
                write!(f, "HYG pack declares {declared} records but holds {found}")
            }
            HygError::DuplicateId(id) => write!(f, "HYG pack holds id {id} twice"),
            HygError::NonFinite { id, field } => {
                write!(f, "HYG record {id}: `{field}` is not finite")
            }
            HygError::Unphysical { id, field } => {
                write!(f, "HYG record {id}: `{field}` is outside its domain")
            }
            HygError::BadString { id, field } => {
                write!(f, "HYG record {id}: `{field}` carries a control character")
            }
            HygError::OutsideGalaxy { id } => {
                write!(f, "HYG record {id}: position is outside the galaxy cube")
            }
            HygError::Csv { line, reason } => write!(f, "HYG CSV line {line}: {reason}"),
            HygError::MissingColumn(c) => write!(f, "HYG CSV header lacks column `{c}`"),
            HygError::NotEligible { id, reason } => {
                write!(f, "HYG record {id} has no main-sequence recipe: {reason}")
            }
        }
    }
}

impl std::error::Error for HygError {}

// ---------------------------------------------------------------------------
// The resolved records and the pack (plan B)
// ---------------------------------------------------------------------------

/// One real star as the galaxy layer sees it: an addressed, positioned sky
/// entity with the catalog's truth (absolute V, temperature, spectral
/// type) and its derived **census class** — the procedural class it stands
/// in for in the merge (`None` for white dwarfs, evolved stars, masses
/// outside the five archetype bands and placeholder distances).
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogStar {
    /// `g:<sector>/hyg/<HYG id>`.
    pub address: StarAddress,
    pub hip: Option<u32>,
    pub name: Option<String>,
    pub constellation: Option<String>,
    /// Galaxy-frame position, pc.
    pub position: DVec3,
    pub absolute_v: f64,
    /// Effective temperature, K (the colour source).
    pub temperature: f64,
    pub temperature_source: TemperatureSource,
    pub colour_index: Option<f64>,
    pub spectral_type: Option<String>,
    pub distance: DistanceQuality,
    pub census_class: Option<StarClass>,
}

impl CatalogStar {
    /// The HYG id (the address index).
    pub fn id(&self) -> u32 {
        self.address.index
    }

    /// Apparent V magnitude from an observer (galaxy frame, pc).
    pub fn apparent_v_from(&self, observer: DVec3) -> f64 {
        apparent_magnitude(self.absolute_v, (self.position - observer).length())
    }

    /// Apparent V magnitude from HOME (the merge rules' quantity).
    pub fn apparent_v_home(&self) -> f64 {
        self.apparent_v_from(HOME)
    }

    /// Whether a main-sequence recipe can be emitted (plan E.1): exactly
    /// "has a census class".
    pub fn recipe_eligible(&self) -> bool {
        self.census_class.is_some()
    }

    /// A display label: the name, else `HIP n`, else `HYG n`.
    pub fn label(&self) -> String {
        match (&self.name, self.hip) {
            (Some(n), _) => n.clone(),
            (None, Some(h)) => format!("HIP {h}"),
            (None, None) => format!("HYG {}", self.id()),
        }
    }
}

/// The loaded pack: header, records (id order) and the leaf / id indexes.
#[derive(Debug)]
pub struct HygPack {
    /// The document id it was loaded as (the file stem; `inline` for text).
    pub id: String,
    /// FNV-1a 64 of the document text — the identity golden headers print
    /// (WI 1138 plan A.1): a pack change is a visible header change.
    pub digest: u64,
    pub catalog: String,
    pub catalog_version: String,
    pub source_url: String,
    pub source_file: String,
    pub licence: String,
    pub licence_url: String,
    pub attribution: String,
    /// The naked-eye cut the converter applied (apparent V from HOME): the
    /// merge's R1 threshold.
    pub bright_limit: f64,
    pub nearby_radius_pc: f64,
    pub nominal_distance_pc: f64,
    pub stars: Vec<CatalogStar>,
    by_id: HashMap<u32, usize>,
    by_sector: HashMap<SectorId, Vec<usize>>,
}

/// FNV-1a 64 over the document bytes (integer-only, platform-independent).
pub fn document_digest(text: &str) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in text.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

impl HygPack {
    /// Parse + validate a pack document given as text (plan B.1/B.3); the
    /// document id is `inline`.
    pub fn from_ron_str(text: &str) -> Result<HygPack, HygError> {
        Self::from_ron_named("inline", text)
    }

    /// The identity a golden header prints: catalog, version, document id,
    /// digest, record count.
    pub fn identity(&self) -> String {
        format!(
            "{} {} {} {:016x} {}",
            self.catalog,
            self.catalog_version,
            self.id,
            self.digest,
            self.len()
        )
    }

    /// Parse + validate a pack document loaded as `id`.
    pub fn from_ron_named(id: &str, text: &str) -> Result<HygPack, HygError> {
        #[derive(Deserialize)]
        struct FormatProbe {
            format: u32,
        }
        let probe: FormatProbe = ron::from_str(text).map_err(|e| HygError::Parse(e.to_string()))?;
        if probe.format != HYG_PACK_FORMAT_VERSION {
            return Err(HygError::Format {
                found: probe.format,
            });
        }
        let raw: RawPack = ron::from_str(text).map_err(|e| HygError::Parse(e.to_string()))?;
        if raw.format != HYG_PACK_FORMAT_VERSION {
            return Err(HygError::Format { found: raw.format });
        }
        let header = |ok: bool, field: &'static str| {
            if ok {
                Ok(())
            } else {
                Err(HygError::BadHeader { field })
            }
        };
        header(!raw.catalog.is_empty(), "catalog")?;
        header(!raw.catalog_version.is_empty(), "catalog_version")?;
        header(!raw.licence.is_empty(), "licence")?;
        header(!raw.attribution.is_empty(), "attribution")?;
        header(
            raw.bright_limit.is_finite() && raw.bright_limit > 0.0,
            "bright_limit",
        )?;
        header(
            raw.nearby_radius_pc.is_finite() && raw.nearby_radius_pc >= 0.0,
            "nearby_radius_pc",
        )?;
        header(
            raw.nominal_distance_pc.is_finite() && raw.nominal_distance_pc > 0.0,
            "nominal_distance_pc",
        )?;
        if raw.count != raw.stars.len() {
            return Err(HygError::CountMismatch {
                declared: raw.count,
                found: raw.stars.len(),
            });
        }
        let mut stars = Vec::with_capacity(raw.stars.len());
        let mut by_id = HashMap::with_capacity(raw.stars.len());
        let mut by_sector: HashMap<SectorId, Vec<usize>> = HashMap::new();
        for r in raw.stars {
            let id = r.id;
            let finite = |v: f64, field: &'static str| {
                if v.is_finite() {
                    Ok(v)
                } else {
                    Err(HygError::NonFinite { id, field })
                }
            };
            let (x, y, z) = r.position;
            let position = DVec3::new(
                finite(x, "position")?,
                finite(y, "position")?,
                finite(z, "position")?,
            );
            let absolute_v = finite(r.absolute_v, "absolute_v")?;
            let temperature = finite(r.temperature, "temperature")?;
            if temperature <= 0.0 {
                return Err(HygError::Unphysical {
                    id,
                    field: "temperature",
                });
            }
            let colour_index = match r.colour_index {
                Some(c) => Some(finite(c, "colour_index")?),
                None => None,
            };
            for (s, field) in [
                (&r.name, "name"),
                (&r.con, "con"),
                (&r.spectral_type, "spectral_type"),
            ] {
                if let Some(s) = s {
                    if s.chars().any(char::is_control) {
                        return Err(HygError::BadString { id, field });
                    }
                }
            }
            let sector = SectorId::from_position(position).ok_or(HygError::OutsideGalaxy { id })?;
            let address = StarAddress {
                sector,
                kind: StarKind::Catalog,
                index: id,
                companion: false,
            };
            let spectral = SpectralParse::of(r.spectral_type.as_deref());
            let census_class = census_class(absolute_v, r.distance, &spectral);
            let idx = stars.len();
            if by_id.insert(id, idx).is_some() {
                return Err(HygError::DuplicateId(id));
            }
            by_sector.entry(sector).or_default().push(idx);
            stars.push(CatalogStar {
                address,
                hip: r.hip,
                name: r.name,
                constellation: r.con,
                position,
                absolute_v,
                temperature,
                temperature_source: r.temperature_source,
                colour_index,
                spectral_type: r.spectral_type,
                distance: r.distance,
                census_class,
            });
        }
        Ok(HygPack {
            id: id.to_string(),
            digest: document_digest(text),
            catalog: raw.catalog,
            catalog_version: raw.catalog_version,
            source_url: raw.source_url,
            source_file: raw.source_file,
            licence: raw.licence,
            licence_url: raw.licence_url,
            attribution: raw.attribution,
            bright_limit: raw.bright_limit,
            nearby_radius_pc: raw.nearby_radius_pc,
            nominal_distance_pc: raw.nominal_distance_pc,
            stars,
            by_id,
            by_sector,
        })
    }

    /// The record with a HYG id.
    pub fn get(&self, id: u32) -> Option<&CatalogStar> {
        self.by_id.get(&id).map(|&i| &self.stars[i])
    }

    /// The records inside a leaf, in pack (id) order.
    pub fn in_sector(&self, sector: SectorId) -> Vec<&CatalogStar> {
        self.by_sector
            .get(&sector)
            .map(|v| v.iter().map(|&i| &self.stars[i]).collect())
            .unwrap_or_default()
    }

    /// Record count.
    pub fn len(&self) -> usize {
        self.stars.len()
    }

    /// Whether the pack holds no records.
    pub fn is_empty(&self) -> bool {
        self.stars.is_empty()
    }
}

// ---------------------------------------------------------------------------
// The star catalog context (WI 1138 plan A.1–A.2)
// ---------------------------------------------------------------------------

/// The galaxy layer's **star catalog context**: `None` — the pure procedural
/// galaxy, WI 1129's population bit for bit — or a shared, immutable handle
/// to one loaded HYG document. Cloning is an `Arc` clone; `Send + Sync`, so
/// a bake thread holds its own. Every galaxy function that can see real
/// stars takes one explicitly; there is no global and no second source.
#[derive(Clone, Debug, Default)]
pub struct StarCatalog(Option<Arc<HygPack>>);

/// Why a star catalog document could not be loaded (typed, names the path).
#[derive(Clone, Debug, PartialEq)]
pub enum StarCatalogError {
    /// No file at the resolved path.
    Missing { path: PathBuf },
    /// The file exists but could not be read.
    Io { path: PathBuf, error: String },
    /// The file read but did not validate as a pack document.
    Invalid { path: PathBuf, error: HygError },
}

impl fmt::Display for StarCatalogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StarCatalogError::Missing { path } => {
                write!(f, "star catalog document {} is missing", path.display())
            }
            StarCatalogError::Io { path, error } => {
                write!(f, "star catalog document {}: {error}", path.display())
            }
            StarCatalogError::Invalid { path, error } => {
                write!(f, "star catalog document {}: {error}", path.display())
            }
        }
    }
}

impl std::error::Error for StarCatalogError {}

impl StarCatalog {
    /// The procedural-only context.
    pub fn none() -> Self {
        StarCatalog(None)
    }

    /// A context over an already-validated pack.
    pub fn from_pack(pack: HygPack) -> Self {
        StarCatalog(Some(Arc::new(pack)))
    }

    /// Where `id` resolves under a content root: `<root>/catalogs/<id>.ron`.
    pub fn path_of(content_root: &Path, id: &str) -> PathBuf {
        content_root
            .join(STAR_CATALOG_DIR)
            .join(format!("{id}.ron"))
    }

    /// Load `<content_root>/catalogs/<id>.ron` — missing, unreadable and
    /// invalid documents are each a typed [`StarCatalogError`] naming the
    /// path (plan I4: loud, never a silent fallback).
    pub fn load(content_root: &Path, id: &str) -> Result<Self, StarCatalogError> {
        Self::load_file(&Self::path_of(content_root, id), id)
    }

    /// Load a document from an explicit path as document id `id`.
    pub fn load_file(path: &Path, id: &str) -> Result<Self, StarCatalogError> {
        if !path.exists() {
            return Err(StarCatalogError::Missing {
                path: path.to_path_buf(),
            });
        }
        let text = std::fs::read_to_string(path).map_err(|e| StarCatalogError::Io {
            path: path.to_path_buf(),
            error: e.to_string(),
        })?;
        let pack =
            HygPack::from_ron_named(id, &text).map_err(|error| StarCatalogError::Invalid {
                path: path.to_path_buf(),
                error,
            })?;
        Ok(Self::from_pack(pack))
    }

    /// The loaded document, if any.
    pub fn pack(&self) -> Option<&HygPack> {
        self.0.as_deref()
    }

    /// Whether this is the procedural-only context.
    pub fn is_none(&self) -> bool {
        self.0.is_none()
    }

    /// `none`, or the pack's identity line (golden headers, the overlay).
    pub fn identity(&self) -> String {
        match &self.0 {
            None => "none".to_string(),
            Some(p) => p.identity(),
        }
    }

    /// Whether two contexts are the same document (or both `none`).
    pub fn same_document(&self, other: &StarCatalog) -> bool {
        match (&self.0, &other.0) {
            (None, None) => true,
            (Some(a), Some(b)) => Arc::ptr_eq(a, b) || a.digest == b.digest,
            _ => false,
        }
    }

    /// Resolve a catalog address (WI 1137 plan C.2): the sibling of
    /// `galaxy::star_at` for the catalog kind. With no document every
    /// catalog address is `NoSuchStar` (count 0).
    pub fn star(&self, address: StarAddress) -> Result<&CatalogStar, GalaxyError> {
        if address.kind != StarKind::Catalog || address.companion {
            // HYG components are separate rows: a companion mark never names a
            // catalog record (the parser refuses it; this guards a built one).
            return Err(GalaxyError::WrongKind {
                address: address.to_string(),
                expected: "catalog",
            });
        }
        let Some(pack) = self.pack() else {
            return Err(GalaxyError::NoSuchStar {
                address: address.to_string(),
                count: 0,
            });
        };
        match pack.get(address.index) {
            Some(s) if s.address.sector == address.sector => Ok(s),
            _ => Err(GalaxyError::NoSuchStar {
                address: address.to_string(),
                count: pack.len() as u32,
            }),
        }
    }

    /// The catalog stars inside a leaf (the merge's and the CLI's seam);
    /// empty with no document.
    pub fn stars_in(&self, sector: SectorId) -> Vec<&CatalogStar> {
        match self.pack() {
            Some(p) => p.in_sector(sector),
            None => Vec::new(),
        }
    }

    /// The document's bright limit (the merge's R1 threshold); `None` with
    /// no document — no R1, no R2.
    pub fn bright_limit(&self) -> Option<f64> {
        self.pack().map(|p| p.bright_limit)
    }

    /// The cross-boundary check (WI 1138 plan B.1): a star `reference`
    /// (a content record id) that parses as a catalog-kind address must
    /// resolve in this context; any other id is not this context's concern.
    /// `record` names the referencing System in the error.
    pub fn check_reference(&self, record: &str, reference: &str) -> Result<(), ContentError> {
        match reference.parse::<StarAddress>() {
            Ok(addr) if addr.kind == StarKind::Catalog => match self.star(addr) {
                Ok(_) => Ok(()),
                Err(_) => Err(ContentError::UnresolvedReference {
                    record: record.to_string(),
                    reference: reference.to_string(),
                }),
            },
            _ => Ok(()),
        }
    }
}

// ---------------------------------------------------------------------------
// Temperatures and spectral types (plan "Temperature", research §R.2)
// ---------------------------------------------------------------------------

/// Effective temperature from B−V — Ballesteros 2012, EPL 97, 34008, Eq. 14
/// as printed (research §R.2, **Confirmed**): a black-body relation, used
/// for colour only (it over-estimates cool M dwarfs by a few hundred K).
pub fn ballesteros_temperature(b_v: f64) -> f64 {
    4600.0 * (1.0 / (0.92 * b_v + 1.7) + 1.0 / (0.92 * b_v + 0.62))
}

/// The range outside which a Ballesteros value is not trusted and the
/// spectral table is used instead (an **Inference** — the paper gives no
/// validity range).
const BALLESTEROS_TRUST_K: (f64, f64) = (1000.0, 60_000.0);

/// The fallback when neither B−V nor a spectral letter is available: the
/// G5V value (research §R.2 Pecaut–Mamajek, **Confirmed** as a row; its
/// *use* as a default is a choice).
const DEFAULT_TEMPERATURE_K: f64 = 5660.0;

/// White-dwarf fallback temperature, K — **Hypothesis** (a typical DA
/// value; colour only, and only when the row lacks B−V).
const WHITE_DWARF_TEMPERATURE_K: f64 = 10_000.0;

/// Luminosity class parsed from a spectral-type string.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LuminosityClass {
    Unknown,
    Dwarf,
    Subgiant,
    Giant,
    Supergiant,
    WhiteDwarf,
}

/// What the converter and the census rule read from `spect`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SpectralParse {
    /// The Harvard letter (O B A F G K M), upper-cased, if one leads the
    /// type.
    pub letter: Option<char>,
    pub luminosity: LuminosityClass,
}

impl SpectralParse {
    /// Parse HYG's free-form `spect` strings: `A0Vvar`, `F7:Ib-IIv SB`,
    /// `K0III`, `M5Ve`, `sdM4`, `dM3`, `gK0`, `k2`, `m`, `DA`, `DC9`.
    /// Rules: a leading upper-case `D` (followed by an upper-case letter,
    /// a digit or the end) is a white dwarf; `sd`/`esd`/`d` prefixes are
    /// dwarfs, `g` giants, `c` supergiants; a lower-case Gliese letter
    /// (`m`, `k2`) is a dwarf of that letter; otherwise the first maximal
    /// run of `I`/`V` after the letter and subtype decides (`V`/`VI` dwarf,
    /// `IV` subgiant, `II`/`III` giant, `I` supergiant).
    pub fn of(spect: Option<&str>) -> SpectralParse {
        let s = spect.map(str::trim).unwrap_or("");
        if s.is_empty() {
            return SpectralParse {
                letter: None,
                luminosity: LuminosityClass::Unknown,
            };
        }
        let bytes = s.as_bytes();
        // White dwarfs: `D`, `DA`, `DC9`, `DZ…`.
        if bytes[0] == b'D'
            && bytes
                .get(1)
                .is_none_or(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
        {
            return SpectralParse {
                letter: None,
                luminosity: LuminosityClass::WhiteDwarf,
            };
        }
        let mut rest = s;
        let mut hint = LuminosityClass::Unknown;
        for (prefix, class) in [
            ("esd", LuminosityClass::Dwarf),
            ("sd", LuminosityClass::Dwarf),
            ("d", LuminosityClass::Dwarf),
            ("g", LuminosityClass::Giant),
            ("c", LuminosityClass::Supergiant),
        ] {
            if let Some(r) = rest.strip_prefix(prefix) {
                if r.starts_with(|c: char| c.is_ascii_uppercase()) {
                    rest = r;
                    hint = class;
                    break;
                }
            }
        }
        let first = rest.chars().next().unwrap_or(' ');
        let letter = match first {
            'O' | 'B' | 'A' | 'F' | 'G' | 'K' | 'M' => Some(first),
            'o' | 'b' | 'a' | 'f' | 'g' | 'k' | 'm' => {
                hint = LuminosityClass::Dwarf;
                Some(first.to_ascii_uppercase())
            }
            _ => None,
        };
        let Some(_) = letter else {
            return SpectralParse {
                letter: None,
                luminosity: hint,
            };
        };
        // Skip the letter and the subtype (`0`–`9`, `.5`, `:`), then read
        // the first run of I/V characters.
        let after: &str = &rest[1..];
        let body = after.trim_start_matches(|c: char| c.is_ascii_digit() || c == '.' || c == ':');
        let run: String = body
            .chars()
            .skip_while(|c| *c != 'I' && *c != 'V')
            .take_while(|c| *c == 'I' || *c == 'V')
            .collect();
        // Only a run that starts right at the class position counts; a
        // stray `I`/`V` later in a peculiarity note (e.g. `SB`) is ignored
        // by requiring the run to begin within the first three characters.
        let start = body.find(['I', 'V']).unwrap_or(usize::MAX);
        let luminosity = if run.is_empty() || start > 2 {
            hint
        } else {
            match run.as_str() {
                "V" | "VI" => LuminosityClass::Dwarf,
                "IV" => LuminosityClass::Subgiant,
                "II" | "III" => LuminosityClass::Giant,
                _ => LuminosityClass::Supergiant, // "I" (Ia, Iab, Ib)
            }
        };
        SpectralParse { letter, luminosity }
    }

    /// Subgiant, giant or supergiant — no main-sequence recipe, no census
    /// class.
    pub fn evolved(&self) -> bool {
        matches!(
            self.luminosity,
            LuminosityClass::Subgiant | LuminosityClass::Giant | LuminosityClass::Supergiant
        )
    }
}

/// Representative T_eff per Harvard letter by luminosity class
/// `[dwarf, giant, supergiant]` — dwarfs: Pecaut & Mamajek 2013 (v2022.04.16)
/// subtype-5 rows (**Confirmed**, research §R.2); giants/supergiants: Cox
/// 2000 "Allen's Astrophysical Quantities" Table 15.7 via the NOT mirror
/// (**Supported**); where the table has no row the neighbouring value is
/// used (**Inference**, marked). Colour only.
const LETTER_TEMPERATURES: [(char, [f64; 3]); 7] = [
    ('O', [41_400.0, 41_400.0, 41_400.0]), // O5V; giants/supergiants = dwarf (Inference)
    ('B', [15_700.0, 15_700.0, 13_400.0]), // B5V; B III = dwarf (Inference); B5 I 13 400
    ('A', [8_100.0, 8_160.0, 8_510.0]),    // A5V; A5 III = Cox A5 V 8 160 (Inference); A5 I
    ('F', [6_550.0, 6_530.0, 6_640.0]),    // F5V; F5 III = Cox F5 V (Inference); F5 I
    ('G', [5_660.0, 5_360.0, 5_510.0]), // G5V; G5 III midway G0III 5 910 / K0III 4 810 (Inference); G0 I
    ('K', [4_440.0, 3_980.0, 3_850.0]), // K5V; K5 III; K5 I
    ('M', [3_060.0, 3_420.0, 3_650.0]), // M5V; M5 III; M0 I (Inference for M5 I)
];

/// The temperature rule of the plan: Ballesteros from B−V when present and
/// inside the trusted range, else the letter table, else the default.
pub fn temperature_of(b_v: Option<f64>, spectral: &SpectralParse) -> (f64, TemperatureSource) {
    if let Some(ci) = b_v {
        let t = ballesteros_temperature(ci);
        if t.is_finite() && t >= BALLESTEROS_TRUST_K.0 && t <= BALLESTEROS_TRUST_K.1 {
            return (t, TemperatureSource::ColourIndex);
        }
    }
    if spectral.luminosity == LuminosityClass::WhiteDwarf {
        return (WHITE_DWARF_TEMPERATURE_K, TemperatureSource::SpectralType);
    }
    if let Some(letter) = spectral.letter {
        if let Some((_, row)) = LETTER_TEMPERATURES.iter().find(|(l, _)| *l == letter) {
            let t = match spectral.luminosity {
                LuminosityClass::Giant => row[1],
                LuminosityClass::Supergiant => row[2],
                _ => row[0],
            };
            return (t, TemperatureSource::SpectralType);
        }
    }
    (DEFAULT_TEMPERATURE_K, TemperatureSource::Default)
}

// ---------------------------------------------------------------------------
// Census class and the recipe (plan "The override model", E.1)
// ---------------------------------------------------------------------------

/// Pecaut & Mamajek dwarf rows `(M_V, mass M☉)`, B5V … M9V — WI 1129
/// research §G.2 (**Confirmed**; the file flags its mass column as
/// tentative). Used as an M_V → mass proxy for a real star's census class
/// and recipe mass (that *use* is an **Inference**).
const MV_MASS_ROWS: [(f64, f64); 19] = [
    (-0.85, 4.7),   // B5V
    (0.50, 2.75),   // B9V
    (0.99, 2.18),   // A0V
    (2.01, 1.88),   // A5V
    (2.57, 1.61),   // F0V
    (3.37, 1.33),   // F5V
    (4.48, 1.06),   // G0V
    (4.80, 1.00),   // G2V
    (4.98, 0.98),   // G5V
    (5.78, 0.88),   // K0V
    (7.28, 0.70),   // K5V
    (8.16, 0.64),   // K7V
    (8.80, 0.57),   // M0V
    (10.21, 0.44),  // M2V
    (12.61, 0.23),  // M4V
    (14.15, 0.162), // M5V
    (16.32, 0.102), // M6V
    (18.60, 0.085), // M8V
    (19.40, 0.079), // M9V
];

/// Main-sequence mass from absolute V by piecewise-linear interpolation over
/// the dwarf rows; `None` outside the table.
pub fn mass_from_absolute_v(m_v: f64) -> Option<f64> {
    if !m_v.is_finite() || m_v < MV_MASS_ROWS[0].0 || m_v > MV_MASS_ROWS[MV_MASS_ROWS.len() - 1].0 {
        return None;
    }
    for w in MV_MASS_ROWS.windows(2) {
        let (v0, m0) = w[0];
        let (v1, m1) = w[1];
        if m_v <= v1 {
            let f = (m_v - v0) / (v1 - v0);
            return Some(m0 + f * (m1 - m0));
        }
    }
    None
}

/// The procedural class a real star stands in for (plan "census class"):
/// `None` for white dwarfs, evolved classes, placeholder distances and
/// masses outside the archetype bands.
pub fn census_class(
    absolute_v: f64,
    distance: DistanceQuality,
    spectral: &SpectralParse,
) -> Option<StarClass> {
    if distance == DistanceQuality::Nominal
        || spectral.evolved()
        || spectral.luminosity == LuminosityClass::WhiteDwarf
    {
        return None;
    }
    mass_from_absolute_v(absolute_v).and_then(StarClass::of_mass)
}

/// The independents + pins of a real star's recipe (plan E.1).
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogRecipe {
    pub class: StarClass,
    pub mass: f64,
    pub age: f64,
    pub metallicity: f64,
    pub luminosity: f64,
    pub effective_temperature: f64,
    pub radius: f64,
}

/// The recipe values of an eligible star: mass from M_V (the dwarf rows),
/// age = the class band's midpoint (an Inference stated in the pack),
/// metallicity 0.0 (HYG carries none), and the three pins that hold the
/// catalog's truth exactly — L from M_V + BC_V(T), T the pack temperature,
/// R from L and T against the solar 5 772 K (a coherent triple).
pub fn catalog_recipe(star: &CatalogStar) -> Result<CatalogRecipe, HygError> {
    let id = star.id();
    let spectral = SpectralParse::of(star.spectral_type.as_deref());
    let reason = if star.distance == DistanceQuality::Nominal {
        Some("its distance is a nominal placeholder")
    } else if spectral.luminosity == LuminosityClass::WhiteDwarf {
        Some("it is a white dwarf")
    } else if spectral.evolved() {
        Some("its luminosity class is evolved (subgiant/giant/supergiant)")
    } else if mass_from_absolute_v(star.absolute_v).is_none() {
        Some("its absolute magnitude is outside the main-sequence rows")
    } else if star.census_class.is_none() {
        Some("its main-sequence mass is outside the shipped archetype bands (0.08–2.1 M☉)")
    } else {
        None
    };
    if let Some(reason) = reason {
        return Err(HygError::NotEligible {
            id,
            reason: reason.to_string(),
        });
    }
    let class = star.census_class.expect("checked above");
    let mass = mass_from_absolute_v(star.absolute_v).expect("checked above");
    let (lo, hi) = class_age_band(class);
    let age = 0.5 * (lo + hi);
    let t = star.temperature;
    let m_bol = star.absolute_v + bolometric_correction_v(t);
    let luminosity = det_pow10((M_BOL_SUN - m_bol) / 2.5);
    let ratio = SOLAR_EFFECTIVE_TEMPERATURE / t;
    let radius = luminosity.sqrt() * ratio * ratio;
    Ok(CatalogRecipe {
        class,
        mass,
        age,
        metallicity: 0.0,
        luminosity,
        effective_temperature: t,
        radius,
    })
}

/// A one-record fixed `Star` pack for an eligible real star (plan E.1):
/// explicit independents with catalog provenance and three pins; composes
/// over the embedded canonical pack; id = the address.
pub fn catalog_star_pack_text(star: &CatalogStar) -> Result<String, HygError> {
    let r = catalog_recipe(star)?;
    let address = star.address;
    Ok(format!(
        "#![enable(implicit_some)]\n(\n    format: 2,\n    id: {:?},\n    version: \"1\",\n    \
         records: [\n        // A real star from the HYG catalog (WI 1137): mass from its absolute V\n        \
         // through the Pecaut–Mamajek dwarf rows, age = the {} band midpoint (an\n        \
         // inference — HYG carries no age), metallicity solar (HYG carries none);\n        \
         // luminosity / temperature / radius are PINNED to the catalog's values.\n        \
         Star((\n            id: {:?},\n            name: {:?},\n            mass: {},\n            \
         age: {},\n            metallicity: {},\n            luminosity: {},\n            \
         effective_temperature: {},\n            radius: {},\n            \
         tags: [\"catalog\", \"hyg\"],\n        )),\n    ],\n)\n",
        star_pack_id(address),
        r.class.slug(),
        address.to_string(),
        star.label(),
        r.mass,
        r.age,
        r.metallicity,
        r.luminosity,
        r.effective_temperature,
        r.radius,
    ))
}

// ---------------------------------------------------------------------------
// The converter (plan A.2)
// ---------------------------------------------------------------------------

/// Equatorial J2000 → galactic rotation, Gaia DR3 / Hipparcos `A′_G`
/// (research §B + §R.1, **Confirmed** from two primary sources and
/// cross-checked against nine published (l, b) pairs): rows are the galactic
/// x (l = 0, b = 0), y (l = 90°), z (NGP) unit vectors in equatorial
/// components, so `p_gal = A′_G · p_eq`.
#[allow(clippy::excessive_precision)] // the 16 published digits, verbatim (provenance)
pub const EQUATORIAL_TO_GALACTIC: [[f64; 3]; 3] = [
    [
        -0.0548755604162154,
        -0.8734370902348850,
        -0.4838350155487132,
    ],
    [0.4941094278755837, -0.4448296299600112, 0.7469822444972189],
    [-0.8676661490190047, -0.1980763734312015, 0.4559837761750669],
];

/// HYG's placeholder for a missing/dubious parallax (research §A.1:
/// `dist >= 100000`).
const HYG_PLACEHOLDER_DISTANCE_PC: f64 = 100_000.0;

/// A heliocentric equatorial position (pc) to the galaxy frame.
pub fn equatorial_to_galaxy_frame(p_eq: DVec3) -> DVec3 {
    let a = EQUATORIAL_TO_GALACTIC;
    let v = [p_eq.x, p_eq.y, p_eq.z];
    let row = |r: [f64; 3]| r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
    DVec3::new(row(a[0]), row(a[1]), row(a[2])) + HOME
}

/// Converter parameters (recorded in the pack header).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConvertParams {
    /// Naked-eye cut on the catalog's apparent V (the plan's 6.5 — the Yale
    /// Bright Star limit, inside Hipparcos' completeness, research §R.3).
    pub bright_limit: f64,
    /// Nearby-set radius on the catalog's measured distance (the plan's
    /// 25 pc — the Gliese neighbourhood).
    pub nearby_radius_pc: f64,
    /// Where placeholder-distance stars are placed along their true
    /// direction (the plan's 500 pc).
    pub nominal_distance_pc: f64,
}

impl Default for ConvertParams {
    fn default() -> Self {
        ConvertParams {
            bright_limit: 6.5,
            nearby_radius_pc: 25.0,
            nominal_distance_pc: 500.0,
        }
    }
}

/// Provenance the converter writes into the header (research §A).
pub const HYG_CATALOG_NAME: &str = "HYG";
pub const HYG_CATALOG_VERSION: &str = "4.4";
pub const HYG_SOURCE_URL: &str = "https://codeberg.org/astronexus/hyg";
pub const HYG_SOURCE_FILE: &str = "hyg_v44.csv";
pub const HYG_LICENCE: &str = "CC BY-SA 4.0";
pub const HYG_LICENCE_URL: &str = "https://creativecommons.org/licenses/by-sa/4.0/";

/// The converter's result.
#[derive(Clone, Debug, PartialEq)]
pub struct Conversion {
    pub pack_text: String,
    pub count: usize,
    /// Records placed at the nominal distance.
    pub nominal: usize,
    /// Selected-by-distance rows skipped for a blank magnitude.
    pub skipped_no_magnitude: usize,
    /// Rows skipped for a blank coordinate.
    pub skipped_no_position: usize,
}

struct Converted {
    id: u32,
    hip: Option<u32>,
    name: Option<String>,
    con: Option<String>,
    position: DVec3,
    absolute_v: f64,
    temperature: f64,
    source: TemperatureSource,
    colour_index: Option<f64>,
    spectral_type: Option<String>,
    distance: DistanceQuality,
}

/// Convert the HYG CSV text into the pack document (plan A.2). Pure: the
/// same text and parameters always produce the same bytes.
pub fn convert_hyg_csv(csv: &str, params: &ConvertParams) -> Result<Conversion, HygError> {
    let mut lines = csv.lines().enumerate();
    let (_, header_line) = lines.next().ok_or(HygError::Csv {
        line: 1,
        reason: "empty file".into(),
    })?;
    let header = parse_csv_line(header_line, 1)?;
    let col = |name: &str| -> Result<usize, HygError> {
        header
            .iter()
            .position(|h| h == name)
            .ok_or_else(|| HygError::MissingColumn(name.to_string()))
    };
    let c_id = col("id")?;
    let c_hip = col("hip")?;
    let c_proper = col("proper")?;
    let c_bf = col("bf")?;
    let c_con = col("con")?;
    let c_dist = col("dist")?;
    let c_mag = col("mag")?;
    let c_spect = col("spect")?;
    let c_ci = col("ci")?;
    let c_x = col("x")?;
    let c_y = col("y")?;
    let c_z = col("z")?;

    let mut out: Vec<Converted> = Vec::new();
    let mut nominal = 0usize;
    let mut skipped_no_magnitude = 0usize;
    let mut skipped_no_position = 0usize;
    for (i, line) in lines {
        let lineno = i + 1;
        if line.trim().is_empty() {
            continue;
        }
        let fields = parse_csv_line(line, lineno)?;
        if fields.len() != header.len() {
            return Err(HygError::Csv {
                line: lineno,
                reason: format!("{} fields, header has {}", fields.len(), header.len()),
            });
        }
        let num = |idx: usize, name: &str| -> Result<Option<f64>, HygError> {
            let t = fields[idx].trim();
            if t.is_empty() {
                return Ok(None);
            }
            t.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .map(Some)
                .ok_or_else(|| HygError::Csv {
                    line: lineno,
                    reason: format!("`{name}` is not a number: `{t}`"),
                })
        };
        let id: u32 = fields[c_id].trim().parse().map_err(|_| HygError::Csv {
            line: lineno,
            reason: format!("`id` is not an integer: `{}`", fields[c_id]),
        })?;
        if id == 0 {
            continue; // Sol: the home star is the scenario's own.
        }
        let mag = num(c_mag, "mag")?;
        let dist = num(c_dist, "dist")?.unwrap_or(HYG_PLACEHOLDER_DISTANCE_PC);
        let measured = dist < HYG_PLACEHOLDER_DISTANCE_PC;
        let bright = mag.is_some_and(|m| m <= params.bright_limit);
        let near = measured && dist <= params.nearby_radius_pc;
        if !(bright || near) {
            continue;
        }
        let Some(mag) = mag else {
            skipped_no_magnitude += 1;
            continue;
        };
        let (Some(x), Some(y), Some(z)) = (num(c_x, "x")?, num(c_y, "y")?, num(c_z, "z")?) else {
            skipped_no_position += 1;
            continue;
        };
        let raw = DVec3::new(x, y, z);
        let (p_eq, distance) = if measured {
            (raw, DistanceQuality::Measured)
        } else {
            let len = raw.length();
            if len <= 0.0 {
                return Err(HygError::Csv {
                    line: lineno,
                    reason: "placeholder-distance row has no direction".into(),
                });
            }
            nominal += 1;
            (
                raw / len * params.nominal_distance_pc,
                DistanceQuality::Nominal,
            )
        };
        let position = equatorial_to_galaxy_frame(p_eq);
        let d = (position - HOME).length();
        if d < 1e-6 {
            return Err(HygError::Csv {
                line: lineno,
                reason: "star coincides with HOME".into(),
            });
        }
        if SectorId::from_position(position).is_none() {
            return Err(HygError::OutsideGalaxy { id });
        }
        let absolute_v = mag - 5.0 * det_log10(d / 10.0);
        let text = |idx: usize, name: &'static str| -> Result<Option<String>, HygError> {
            let t = fields[idx].trim();
            if t.is_empty() {
                return Ok(None);
            }
            if t.chars().any(char::is_control) {
                return Err(HygError::Csv {
                    line: lineno,
                    reason: format!("`{name}` carries a control character"),
                });
            }
            Ok(Some(t.to_string()))
        };
        let spectral_type = text(c_spect, "spect")?;
        let spectral = SpectralParse::of(spectral_type.as_deref());
        let colour_index = num(c_ci, "ci")?;
        let (temperature, source) = temperature_of(colour_index, &spectral);
        let name = match text(c_proper, "proper")? {
            Some(p) => Some(p),
            None => text(c_bf, "bf")?,
        };
        let hip = match fields[c_hip].trim() {
            "" => None,
            t => Some(t.parse::<u32>().map_err(|_| HygError::Csv {
                line: lineno,
                reason: format!("`hip` is not an integer: `{t}`"),
            })?),
        };
        out.push(Converted {
            id,
            hip,
            name,
            con: text(c_con, "con")?,
            position,
            absolute_v,
            temperature,
            source,
            colour_index,
            spectral_type,
            distance,
        });
    }
    out.sort_by_key(|c| c.id);
    for w in out.windows(2) {
        if w[0].id == w[1].id {
            return Err(HygError::DuplicateId(w[0].id));
        }
    }
    let pack_text = render_pack(&out, params);
    Ok(Conversion {
        count: out.len(),
        pack_text,
        nominal,
        skipped_no_magnitude,
        skipped_no_position,
    })
}

/// A float spelled for RON: Rust's shortest round-trip decimal, always with
/// a fractional part (never exponent notation).
fn ron_float(v: f64) -> String {
    let s = format!("{v}");
    if s.contains('.') {
        s
    } else {
        format!("{s}.0")
    }
}

/// A string spelled for RON: `"` and `\` escaped, everything else verbatim
/// (the converter refuses control characters upstream).
fn ron_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn render_pack(stars: &[Converted], params: &ConvertParams) -> String {
    let attribution = format!(
        "Star data: HYG Database v{HYG_CATALOG_VERSION} by David Nash (astronexus.com), \
         {HYG_LICENCE} ({HYG_LICENCE_URL}), {HYG_SOURCE_URL}. Modified for Sounding: subset \
         (apparent V <= {} or measured distance <= {} pc), positions rotated to the galactic \
         frame and offset to the Sun's galactocentric position, effective temperatures derived \
         from B-V / spectral type, placeholder distances set to {} pc. This file is itself \
         distributed under {HYG_LICENCE}.",
        ron_float(params.bright_limit),
        ron_float(params.nearby_radius_pc),
        ron_float(params.nominal_distance_pc)
    );
    let mut out = String::with_capacity(stars.len() * 200 + 2048);
    out.push_str("// The HYG real-star override pack (WI 1137) — GENERATED by\n");
    out.push_str("// `sounding hyg-pack`; do not edit by hand. Data licence: CC BY-SA 4.0.\n");
    out.push_str("(\n");
    out.push_str(&format!("    format: {HYG_PACK_FORMAT_VERSION},\n"));
    out.push_str(&format!("    catalog: {},\n", ron_string(HYG_CATALOG_NAME)));
    out.push_str(&format!(
        "    catalog_version: {},\n",
        ron_string(HYG_CATALOG_VERSION)
    ));
    out.push_str(&format!(
        "    source_url: {},\n",
        ron_string(HYG_SOURCE_URL)
    ));
    out.push_str(&format!(
        "    source_file: {},\n",
        ron_string(HYG_SOURCE_FILE)
    ));
    out.push_str(&format!("    licence: {},\n", ron_string(HYG_LICENCE)));
    out.push_str(&format!(
        "    licence_url: {},\n",
        ron_string(HYG_LICENCE_URL)
    ));
    out.push_str(&format!("    attribution: {},\n", ron_string(&attribution)));
    out.push_str(&format!(
        "    bright_limit: {},\n",
        ron_float(params.bright_limit)
    ));
    out.push_str(&format!(
        "    nearby_radius_pc: {},\n",
        ron_float(params.nearby_radius_pc)
    ));
    out.push_str(&format!(
        "    nominal_distance_pc: {},\n",
        ron_float(params.nominal_distance_pc)
    ));
    out.push_str(&format!("    count: {},\n", stars.len()));
    out.push_str("    stars: [\n");
    for s in stars {
        out.push_str(&format!("        (id: {}", s.id));
        if let Some(h) = s.hip {
            out.push_str(&format!(", hip: Some({h})"));
        }
        if let Some(n) = &s.name {
            out.push_str(&format!(", name: Some({})", ron_string(n)));
        }
        if let Some(c) = &s.con {
            out.push_str(&format!(", con: Some({})", ron_string(c)));
        }
        out.push_str(&format!(
            ", position: ({}, {}, {}), absolute_v: {}, temperature: {}, temperature_source: {}",
            ron_float(s.position.x),
            ron_float(s.position.y),
            ron_float(s.position.z),
            ron_float(s.absolute_v),
            ron_float(s.temperature),
            s.source.label()
        ));
        if let Some(ci) = s.colour_index {
            out.push_str(&format!(", colour_index: Some({})", ron_float(ci)));
        }
        if let Some(t) = &s.spectral_type {
            out.push_str(&format!(", spectral_type: Some({})", ron_string(t)));
        }
        out.push_str(&format!(", distance: {}),\n", s.distance.label()));
    }
    out.push_str("    ],\n)\n");
    out
}

/// One CSV record (RFC 4180: quoted fields, doubled quotes; no embedded
/// newlines — a line that ends inside quotes is an error).
fn parse_csv_line(line: &str, lineno: usize) -> Result<Vec<String>, HygError> {
    let mut fields = Vec::new();
    let mut cur = String::new();
    let mut in_quotes = false;
    let mut chars = line.trim_end_matches('\r').chars().peekable();
    while let Some(c) = chars.next() {
        if in_quotes {
            match c {
                '"' => {
                    if chars.peek() == Some(&'"') {
                        cur.push('"');
                        chars.next();
                    } else {
                        in_quotes = false;
                    }
                }
                c => cur.push(c),
            }
        } else {
            match c {
                ',' => fields.push(std::mem::take(&mut cur)),
                '"' if cur.is_empty() => in_quotes = true,
                c => cur.push(c),
            }
        }
    }
    if in_quotes {
        return Err(HygError::Csv {
            line: lineno,
            reason: "unterminated quoted field".into(),
        });
    }
    fields.push(cur);
    Ok(fields)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::galaxy::LEAF_SIDE_PC;

    /// Twelve real rows of `hyg_v44.csv` (research §A.3: the nine spot-check
    /// stars, Sol, a placeholder-distance row, a row without `ci`).
    const FIXTURE: &str = include_str!("../tests/fixtures/hyg_fixture.csv");

    fn unit_lb(l_deg: f64, b_deg: f64) -> DVec3 {
        let l = l_deg.to_radians();
        let b = b_deg.to_radians();
        DVec3::new(b.cos() * l.cos(), b.cos() * l.sin(), b.sin())
    }

    fn convert_fixture() -> (Conversion, HygPack) {
        let conv = convert_hyg_csv(FIXTURE, &ConvertParams::default()).expect("fixture converts");
        let pack = HygPack::from_ron_str(&conv.pack_text).expect("fixture pack validates");
        (conv, pack)
    }

    // --- A.3: converter contracts ----------------------------------------

    #[test]
    fn converter_meets_its_contracts_on_the_fixture() {
        let (conv, pack) = convert_fixture();
        assert_eq!(conv.count, 11, "12 rows minus Sol");
        assert_eq!(conv.nominal, 1);
        assert_eq!(conv.skipped_no_magnitude, 0);
        assert_eq!(conv.skipped_no_position, 0);
        assert!(pack.get(0).is_none(), "Sol is excluded");
        assert_eq!(pack.len(), 11);
        // Published galactic coordinates (research §A.3) to 0.01°.
        let published = [
            (32263u32, 227.23, -8.89),
            (90979, 67.45, 19.24),
            (27919, 199.79, -8.96),
            (11734, 123.28, 26.46),
            (71456, 315.73, -0.68),
            (71453, 315.73, -0.68),
            (70666, 313.94, -1.93),
            (101767, 84.28, 2.00),
            (87665, 31.01, 14.06),
        ];
        let cos_tol = 0.01f64.to_radians().cos();
        for (id, l, b) in published {
            let s = pack
                .get(id)
                .unwrap_or_else(|| panic!("id {id} in the pack"));
            let dir = (s.position - HOME).normalize();
            assert!(
                dir.dot(unit_lb(l, b)) >= cos_tol,
                "{id}: direction off the published (l, b) = ({l}, {b})"
            );
        }
        // Sgr A* from the matrix alone: (l, b) ≈ (359.944°, −0.046°).
        let ra = 266.41683f64.to_radians();
        let dec = -29.00781f64.to_radians();
        let p = DVec3::new(dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin());
        let g = equatorial_to_galaxy_frame(p) - HOME;
        assert!(g.dot(unit_lb(359.944, -0.046)) >= cos_tol);
        // Apparent V from HOME reproduces the catalog's `mag` to 1e-6.
        for (id, mag) in [
            (32263u32, -1.44),
            (90979, 0.03),
            (27919, 0.45),
            (11734, 1.97),
            (71456, -0.01),
            (71453, 1.35),
            (70666, 11.01),
            (101767, 1.25),
            (87665, 9.54),
            (208, 5.87),
            (32523, 5.54),
        ] {
            let s = pack.get(id).unwrap();
            assert!(
                (s.apparent_v_home() - mag).abs() < 1e-6,
                "{id}: apparent V {} vs catalog {mag}",
                s.apparent_v_home()
            );
        }
        // Ballesteros spot values (research §R.2 as printed), ±50 K.
        let vega = pack.get(90979).unwrap();
        assert!(
            (vega.temperature - 10_138.0).abs() < 50.0,
            "{}",
            vega.temperature
        );
        assert_eq!(vega.temperature_source, TemperatureSource::ColourIndex);
        let cen_b = pack.get(71453).unwrap();
        assert!(
            (cen_b.temperature - 4_996.0).abs() < 50.0,
            "{}",
            cen_b.temperature
        );
        // The placeholder row lands at the nominal distance, flagged.
        let ph = pack.get(208).unwrap();
        assert_eq!(ph.distance, DistanceQuality::Nominal);
        assert!(((ph.position - HOME).length() - 500.0).abs() < 1e-9);
        assert_eq!(ph.census_class, None);
        // The row without `ci` uses its spectral type (F5V → 6 550 K).
        let no_ci = pack.get(32523).unwrap();
        assert_eq!(no_ci.temperature_source, TemperatureSource::SpectralType);
        assert_eq!(no_ci.temperature, 6550.0);
        assert_eq!(no_ci.colour_index, None);
        // Names: proper first, Bayer/Flamsteed otherwise, HIP/HYG fallbacks.
        assert_eq!(vega.name.as_deref(), Some("Vega"));
        assert_eq!(vega.label(), "Vega");
        assert_eq!(no_ci.name, None);
        assert_eq!(no_ci.label(), "HIP 32609");
        assert_eq!(vega.constellation.as_deref(), Some("Lyr"));
        assert_eq!(vega.hip, Some(91262));
        // Converting twice is byte-identical (I5).
        let again = convert_hyg_csv(FIXTURE, &ConvertParams::default()).unwrap();
        assert_eq!(again.pack_text, conv.pack_text);
        // Every record lies in the leaf its address says.
        for s in &pack.stars {
            assert_eq!(SectorId::from_position(s.position), Some(s.address.sector));
            assert_eq!(s.address.kind, StarKind::Catalog);
            assert!(!s.address.companion);
            let parsed: StarAddress = s.address.to_string().parse().unwrap();
            assert_eq!(parsed, s.address);
        }
        // α Cen A/B and Proxima share a leaf or adjacent leaves.
        let a = pack.get(71456).unwrap().position;
        let p = pack.get(70666).unwrap().position;
        assert!((a - p).length() < 2.0 * LEAF_SIDE_PC);
    }

    #[test]
    fn converter_refuses_malformed_input_by_line() {
        let bad = format!("{FIXTURE}1,2,3\n");
        match convert_hyg_csv(&bad, &ConvertParams::default()) {
            Err(HygError::Csv { line, .. }) => assert_eq!(line, 14),
            other => panic!("expected a CSV error, got {other:?}"),
        }
        let unterminated = format!("{FIXTURE}5,,,,\"\",\"oops,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,\n");
        assert!(matches!(
            convert_hyg_csv(&unterminated, &ConvertParams::default()),
            Err(HygError::Csv { .. })
        ));
        let no_col = FIXTURE.replacen("\"mag\"", "\"magnitude\"", 1);
        assert_eq!(
            convert_hyg_csv(&no_col, &ConvertParams::default()),
            Err(HygError::MissingColumn("mag".into()))
        );
        // A deeper cut keeps more of the fixture; a shallow one fewer.
        let deep = convert_hyg_csv(
            FIXTURE,
            &ConvertParams {
                bright_limit: 12.0,
                nearby_radius_pc: 0.0,
                nominal_distance_pc: 500.0,
            },
        )
        .unwrap();
        assert_eq!(deep.count, 11);
        let shallow = convert_hyg_csv(
            FIXTURE,
            &ConvertParams {
                bright_limit: 1.0,
                nearby_radius_pc: 0.0,
                nominal_distance_pc: 500.0,
            },
        )
        .unwrap();
        assert_eq!(shallow.count, 4, "Sirius, Vega, Betelgeuse, α Cen A");
    }

    // --- B.3: loader negatives ------------------------------------------

    #[test]
    fn loader_refuses_malformed_packs_with_typed_errors() {
        let (conv, _) = convert_fixture();
        let text = conv.pack_text;
        let stale = text.replacen("format: 1,", "format: 7,", 1);
        assert_eq!(
            HygPack::from_ron_str(&stale).err(),
            Some(HygError::Format { found: 7 })
        );
        let unknown = text.replacen("catalog: \"HYG\",", "catalog: \"HYG\", bogus: 1,", 1);
        assert!(matches!(
            HygPack::from_ron_str(&unknown),
            Err(HygError::Parse(_))
        ));
        let dup = text.replacen("(id: 90979,", "(id: 32263,", 1);
        assert_eq!(
            HygPack::from_ron_str(&dup).err(),
            Some(HygError::DuplicateId(32263))
        );
        let nan = text.replacen("absolute_v: 1.45", "absolute_v: NaN", 1);
        assert!(matches!(
            HygPack::from_ron_str(&nan),
            Err(HygError::NonFinite {
                id: 32263,
                field: "absolute_v"
            }) | Err(HygError::Parse(_))
        ));
        let outside = text.replacen("position: (-8", "position: (-800000", 1);
        assert!(matches!(
            HygPack::from_ron_str(&outside),
            Err(HygError::OutsideGalaxy { .. })
        ));
        let cold = text.replacen("temperature: 9", "temperature: -9", 1);
        assert!(matches!(
            HygPack::from_ron_str(&cold),
            Err(HygError::Unphysical {
                field: "temperature",
                ..
            })
        ));
        let miscount = text.replacen("count: 11,", "count: 10,", 1);
        assert_eq!(
            HygPack::from_ron_str(&miscount).err(),
            Some(HygError::CountMismatch {
                declared: 10,
                found: 11
            })
        );
        let no_licence = text.replacen("licence: \"CC BY-SA 4.0\",", "licence: \"\",", 1);
        assert_eq!(
            HygPack::from_ron_str(&no_licence).err(),
            Some(HygError::BadHeader { field: "licence" })
        );
    }

    // --- The shipped document (B.1, I2; runtime-loaded since WI 1138) -----

    /// The shipped document, loaded once per test binary from the content
    /// root (`CARGO_MANIFEST_DIR/../../content/catalogs/hyg.ron`) — a
    /// test-only cache; production code has no global.
    pub(crate) fn shipped_catalog() -> &'static StarCatalog {
        static CAT: std::sync::OnceLock<StarCatalog> = std::sync::OnceLock::new();
        CAT.get_or_init(|| {
            let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
            StarCatalog::load(&root, SHIPPED_STAR_CATALOG_ID)
                .expect("the shipped star catalog document must load")
        })
    }

    #[test]
    fn shipped_document_validates_and_carries_its_licence() {
        let cat = shipped_catalog();
        let pack = cat.pack().unwrap();
        assert_eq!(pack.id, "hyg");
        assert!(
            pack.identity().starts_with("HYG 4.4 hyg "),
            "{}",
            pack.identity()
        );
        assert_eq!(cat.identity(), pack.identity());
        assert_eq!(pack.licence, "CC BY-SA 4.0");
        assert!(pack.attribution.contains("HYG Database v4.4"));
        assert!(pack.attribution.contains("CC BY-SA 4.0"));
        assert_eq!(pack.catalog_version, "4.4");
        assert_eq!(pack.bright_limit, 6.5);
        assert_eq!(pack.count_with_mag_at_most(6.5), pack.naked_eye_count());
        assert!(pack.get(0).is_none());
        // Every record lies where its address says, and every address
        // round-trips (plan C.4, whole pack); ids are unique by construction.
        for s in &pack.stars {
            assert_eq!(SectorId::from_position(s.position), Some(s.address.sector));
            let parsed: StarAddress = s.address.to_string().parse().unwrap();
            assert_eq!(parsed, s.address);
        }
        // A built companion-marked catalog address is refused (review O4).
        let built = StarAddress {
            companion: true,
            ..pack.stars[0].address
        };
        assert!(matches!(
            cat.star(built),
            Err(GalaxyError::WrongKind { .. })
        ));
        assert!(pack.len() >= 11, "bootstrap pack or the real one");
        // A second load is the same document: same digest, `same_document`.
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
        let again = StarCatalog::load(&root, SHIPPED_STAR_CATALOG_ID).unwrap();
        assert_eq!(again.pack().unwrap().digest, pack.digest);
        assert!(again.same_document(cat));
        assert!(!StarCatalog::none().same_document(cat));
        assert!(StarCatalog::none().same_document(&StarCatalog::none()));
        assert_eq!(StarCatalog::none().identity(), "none");
    }

    #[test]
    fn loader_refuses_missing_and_invalid_documents_by_path() {
        let root = std::env::temp_dir().join(format!("snd-1138-{}", std::process::id()));
        let dir = root.join(STAR_CATALOG_DIR);
        std::fs::create_dir_all(&dir).unwrap();
        let missing = StarCatalog::load(&root, "nope").unwrap_err();
        assert!(
            matches!(missing, StarCatalogError::Missing { ref path } if path.ends_with("catalogs/nope.ron"))
        );
        assert!(missing.to_string().contains("nope.ron"));
        std::fs::write(dir.join("stale.ron"), "(format: 99)").unwrap();
        let stale = StarCatalog::load(&root, "stale").unwrap_err();
        assert!(matches!(
            stale,
            StarCatalogError::Invalid {
                error: HygError::Format { found: 99 },
                ..
            }
        ));
        std::fs::write(dir.join("junk.ron"), "(format: 1, bogus: 1)").unwrap();
        assert!(matches!(
            StarCatalog::load(&root, "junk").unwrap_err(),
            StarCatalogError::Invalid {
                error: HygError::Parse(_),
                ..
            }
        ));
        // With no document every catalog address is a typed refusal.
        let none = StarCatalog::none();
        let s = &shipped_catalog().pack().unwrap().stars[0];
        assert!(matches!(
            none.star(s.address),
            Err(GalaxyError::NoSuchStar { count: 0, .. })
        ));
        assert!(none.stars_in(s.address.sector).is_empty());
        assert_eq!(none.bright_limit(), None);
        std::fs::remove_dir_all(&root).ok();
    }

    impl HygPack {
        fn count_with_mag_at_most(&self, m: f64) -> usize {
            self.stars
                .iter()
                .filter(|s| s.apparent_v_home() <= m)
                .count()
        }
        fn naked_eye_count(&self) -> usize {
            self.count_with_mag_at_most(self.bright_limit)
        }
    }

    // --- Spectral parsing, temperatures, census class ---------------------

    #[test]
    fn spectral_types_parse_as_documented() {
        use LuminosityClass::*;
        for (text, letter, class) in [
            ("A0Vvar", Some('A'), Dwarf),
            ("F7:Ib-IIv SB", Some('F'), Supergiant),
            ("K0III", Some('K'), Giant),
            ("K0IV", Some('K'), Subgiant),
            ("G8IV-V", Some('G'), Subgiant),
            ("M5Ve", Some('M'), Dwarf),
            ("M2Ib", Some('M'), Supergiant),
            ("B1Ia", Some('B'), Supergiant),
            ("O9.5Ia", Some('O'), Supergiant),
            ("sdM4", Some('M'), Dwarf),
            ("dM3", Some('M'), Dwarf),
            ("gK0", Some('K'), Giant),
            ("k2", Some('K'), Dwarf),
            ("m", Some('M'), Dwarf),
            ("A0m...", Some('A'), Unknown),
            ("F5V:+...", Some('F'), Dwarf),
            ("DA", None, WhiteDwarf),
            ("DC9", None, WhiteDwarf),
            ("D", None, WhiteDwarf),
            ("", None, Unknown),
            ("C5,4", None, Unknown),
            ("WN6", None, Unknown),
        ] {
            let p = SpectralParse::of(Some(text));
            assert_eq!((p.letter, p.luminosity), (letter, class), "`{text}`");
        }
        assert_eq!(SpectralParse::of(None).luminosity, Unknown);
    }

    #[test]
    fn temperatures_follow_the_rule() {
        let g2 = SpectralParse::of(Some("G2V"));
        let (t, src) = temperature_of(Some(0.65), &g2);
        assert!((t - 5770.0).abs() < 10.0, "{t}");
        assert_eq!(src, TemperatureSource::ColourIndex);
        let (t, src) = temperature_of(None, &g2);
        assert_eq!((t, src), (5660.0, TemperatureSource::SpectralType));
        let (t, src) = temperature_of(None, &SpectralParse::of(Some("K5III")));
        assert_eq!((t, src), (3980.0, TemperatureSource::SpectralType));
        let (t, src) = temperature_of(None, &SpectralParse::of(Some("B1Ia")));
        assert_eq!((t, src), (13_400.0, TemperatureSource::SpectralType));
        let (t, src) = temperature_of(None, &SpectralParse::of(Some("DA")));
        assert_eq!((t, src), (10_000.0, TemperatureSource::SpectralType));
        let (t, src) = temperature_of(None, &SpectralParse::of(None));
        assert_eq!((t, src), (5660.0, TemperatureSource::Default));
        // An absurd colour index falls through to the table.
        let (_, src) = temperature_of(Some(-0.7), &g2);
        assert_eq!(src, TemperatureSource::SpectralType);
    }

    #[test]
    fn census_class_and_recipes_follow_the_override_model() {
        let (_, pack) = convert_fixture();
        // α Cen A (G2V, M_V 4.38 → 1.085 M☉) → F by the shipped archetype
        // bands (the 1129 band-misalignment limitation: G/F splits at
        // 1.05 M☉); B (K1V, 5.74 → 0.885 M☉) → G for the same reason (K/G
        // splits at 0.8); Proxima (M5Ve, 15.45) → M; Barnard's (sdM4,
        // 13.24) → M.
        assert_eq!(pack.get(71456).unwrap().census_class, Some(StarClass::F));
        assert_eq!(pack.get(71453).unwrap().census_class, Some(StarClass::G));
        assert_eq!(pack.get(70666).unwrap().census_class, Some(StarClass::M));
        assert_eq!(pack.get(87665).unwrap().census_class, Some(StarClass::M));
        // Vega (A0V, M_V 0.60 → 2.6 M☉) is above the A band; Betelgeuse,
        // Polaris, Deneb are evolved; Sirius (A0m, M_V 1.45 → 2.0 M☉) fits.
        assert_eq!(pack.get(90979).unwrap().census_class, None);
        assert_eq!(pack.get(27919).unwrap().census_class, None);
        assert_eq!(pack.get(11734).unwrap().census_class, None);
        assert_eq!(pack.get(101767).unwrap().census_class, None);
        assert_eq!(pack.get(32263).unwrap().census_class, Some(StarClass::A));
        let cen_a = pack.get(71456).unwrap();
        let r = catalog_recipe(cen_a).unwrap();
        assert_eq!(r.class, StarClass::F);
        assert!((r.mass - 1.085).abs() < 0.03, "{}", r.mass);
        assert!((r.luminosity - 1.5).abs() < 0.15, "{}", r.luminosity);
        assert!((r.radius - 1.2).abs() < 0.15, "{}", r.radius);
        assert_eq!(r.metallicity, 0.0);
        assert_eq!(r.age, 0.5 * (0.2 + 3.2));
        let text = catalog_star_pack_text(cen_a).unwrap();
        assert!(text.contains("luminosity:") && text.contains("\"catalog\", \"hyg\""));
        for (id, word) in [
            (27919u32, "evolved"),
            (208, "nominal"),
            (90979, "archetype bands"),
        ] {
            match catalog_recipe(pack.get(id).unwrap()) {
                Err(HygError::NotEligible { reason, .. }) => {
                    assert!(reason.contains(word), "{id}: {reason}")
                }
                other => panic!("{id}: expected NotEligible, got {other:?}"),
            }
        }
        assert_eq!(mass_from_absolute_v(4.80), Some(1.0));
        assert_eq!(mass_from_absolute_v(-2.0), None);
        assert_eq!(mass_from_absolute_v(25.0), None);
        let wd = SpectralParse::of(Some("DA"));
        assert_eq!(census_class(11.0, DistanceQuality::Measured, &wd), None);
    }

    #[test]
    fn catalog_addresses_resolve_and_refuse_as_typed() {
        let cat = shipped_catalog();
        let pack = cat.pack().unwrap();
        let s = &pack.stars[0];
        assert_eq!(cat.star(s.address).unwrap(), s);
        let wrong_sector = StarAddress {
            sector: SectorId::from_position(HOME + DVec3::new(3000.0, 0.0, 0.0)).unwrap(),
            ..s.address
        };
        assert!(matches!(
            cat.star(wrong_sector),
            Err(GalaxyError::NoSuchStar { .. })
        ));
        let procedural = StarAddress {
            kind: StarKind::Class(StarClass::M),
            ..s.address
        };
        assert!(matches!(
            cat.star(procedural),
            Err(GalaxyError::WrongKind { .. })
        ));
        let with_c = format!("{}/c", s.address);
        assert!(matches!(
            with_c.parse::<StarAddress>(),
            Err(GalaxyError::BadAddress {
                part: "companion mark",
                ..
            })
        ));
    }

    /// WI 1138 plan A.5 / I3: no crate embeds the catalog document.
    #[test]
    fn no_source_embeds_the_star_catalog_document() {
        fn walk(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
            for e in std::fs::read_dir(dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    walk(&p, out);
                } else if p.extension().is_some_and(|x| x == "rs") {
                    out.push(p);
                }
            }
        }
        let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        let mut files = Vec::new();
        walk(&crates, &mut files);
        assert!(
            files.len() > 50,
            "{} sources found under crates/",
            files.len()
        );
        for f in files {
            let text = std::fs::read_to_string(&f).unwrap();
            for (n, line) in text.lines().enumerate() {
                let embeds = line.contains("include_str!") || line.contains("include_bytes!");
                assert!(
                    !(embeds && line.contains("hyg.ron")),
                    "{}:{}: embeds the star catalog document",
                    f.display(),
                    n + 1
                );
            }
        }
    }

    // --- A.4: the committed pack is the converter's output ----------------

    /// Plan A.4: the committed pack is the converter's output. Asserts
    /// byte-identity by default; set `HYG_REGEN=1` to rewrite the pack
    /// instead (review O5).
    #[test]
    #[ignore = "needs tmp/hyg/hyg_v44.csv; asserts the committed pack (HYG_REGEN=1 rewrites it)"]
    fn regenerate_hyg_pack_from_the_catalog() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .canonicalize()
            .unwrap();
        let csv_path = root.join("tmp/hyg/hyg_v44.csv");
        let Ok(csv) = std::fs::read_to_string(&csv_path) else {
            println!("skipping: {} is absent", csv_path.display());
            return;
        };
        let conv = convert_hyg_csv(&csv, &ConvertParams::default()).expect("converts");
        println!(
            "converted {} records ({} nominal; skipped {} no-mag, {} no-position); {} bytes",
            conv.count,
            conv.nominal,
            conv.skipped_no_magnitude,
            conv.skipped_no_position,
            conv.pack_text.len()
        );
        let path = StarCatalog::path_of(&root.join("content"), SHIPPED_STAR_CATALOG_ID);
        let committed = std::fs::read_to_string(&path).expect("the shipped document exists");
        if conv.pack_text == committed {
            println!("committed pack is byte-identical to a fresh conversion");
        } else if std::env::var_os("HYG_REGEN").is_some() {
            std::fs::write(&path, &conv.pack_text).expect("write pack");
            println!(
                "wrote {} (differed from the committed pack)",
                path.display()
            );
        } else {
            panic!(
                "the committed pack differs from a fresh conversion ({} vs {} bytes); \
                 run with HYG_REGEN=1 to rewrite it deliberately",
                committed.len(),
                conv.pack_text.len()
            );
        }
    }
}
