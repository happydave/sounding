//! The system emitter + system-level keep/export loop (WI 946, universe-gen
//! slice 4): a pure, deterministic mapping from a resolved star + formation
//! output + seed to a **generated content pack** (concrete `BodyRecipe`s as
//! parent-archetype + independent-field overrides — design U1) and a
//! [`System`] document (SI placements around the stellar primary — design I6),
//! under the WI 897 self-verification discipline: nothing is returned until
//! the emitted artifacts re-compose through the real
//! parse→ladder→inherit→validate pipeline and re-compile through
//! [`crate::placed::compile_system`] with digest-converging output.
//!
//! **Units (the emitter owns SI conversion, plan §A):** formation emits AU /
//! M☉ / M⊕–R⊕; this module converts through exact-by-definition IAU nominal
//! constants ([`AU_M`], [`GM_SUN`], [`GM_EARTH`], [`R_EARTH_M`], [`R_SUN_M`])
//! — the `placed.rs` `SOLAR_LUMINOSITY_W` posture. Mass converts directly to
//! μ (the codebase's single spelling of gravitational strength — no Newton
//! `G` exists anywhere in production).
//!
//! **The two C3 emitter rules:**
//! 1. `nominal_insolation` is written from the actual orbit's flux —
//!    [`crate::placed::stellar_flux`] evaluated with the same function, the
//!    same resolved luminosity, and the **same `a_m` f64** written into the
//!    placement orbit, so intrinsic == placed at generation time
//!    **bit-identically**, by construction (verified per emission).
//! 2. Atmosphere stripping is an explicit suppress-admitted
//!    `atmosphere_surface_pressure: 0.0` on the class parent (the
//!    vocabulary's one honest airless spelling — density derives to zero),
//!    never an archetype switch or an omission. Stripped children also author
//!    `greenhouse_delta_t: 0.0` (plan-review NB-1: an airless planet must not
//!    draw greenhouse warming from the rocky band).
//!
//! **Class → archetype mapping (plan §B.2):** `GasGiant` → fixed child of the
//! canonical abstract `gas-giant` base; `Rocky` and `Icy` → sampled child of
//! the `rocky` archetype (no icy archetype exists; `Moon` cannot carry the
//! pressure spelling; `OceanWorld` would warn at honest outer-orbit
//! insolation). Formation class and flags are preserved as inert record
//! `tags` (`generated`, `class:…`, `locked`, `stripped`, `migrated`) — zero
//! physics claim, full provenance.
//!
//! **Determinism (design I1/U2):** all emitter randomness flows from
//! `child_seed(system_seed, tag)` streams under the pinned `emit/…` tag
//! family (`emit/planet/<j>/surface-seed|arg-periapsis|mean-anomaly|
//! bond-albedo` — literal-canary tested); the conversions and orbital
//! arithmetic are IEEE primitives (multiply/divide/sqrt + literals — no libm
//! transcendental, source-scan pinned). Same
//! `(star record, star seed, system seed)` ⇒ byte-identical pack text and
//! system document on every platform. The emitted-output contract has its own
//! [`EMIT_OUTPUT_VERSION`] + committed golden
//! (`crates/sim/golden/emitted_system_digests.txt`); a
//! `FORMATION_OUTPUT_VERSION` bump implies regenerating those goldens too.
//!
//! **The star seat (plan §C):** a [`System`] root must be asset-backed, so
//! each emitted system carries one fixed `BodyRecipe` for the primary's seat —
//! μ★ and R★ as authored independents, airless-skeleton medium at 0 K, no
//! pins, `mean_molar_mass` deliberately not authored (dead on an airless body
//! — authoring it would fire a check warning). `rotation_period: 0.0` is the
//! vocabulary's documented non-rotating spelling; note for future consumers:
//! an angular velocity computed as `2π/period` would divide by zero — the
//! seat gets no view and nothing renders it this slice.

use crate::body_asset::{BodyAsset, Rotation, SurfaceRecipe};
use crate::body_derive::{self, FixedBodyInputs};
use crate::body_digest::{digest_body, Fnv};
use crate::bodygen::{child_seed, Archetype, Rng};
use crate::content::{Catalog, ContentError, Record, StarDefinition};
use crate::formation::{self, CompositionClass, FormationError, ProtoPlanet};
use crate::frame::FrameId;
use crate::galaxy_hyg::StarCatalog;
use crate::orbit::Orbit;
use crate::persist::{Payload, SavedDocument};
use crate::placed::{self, PlacedBodyView, PlacedError};
use crate::placed_digest::digest_placed_view;
use crate::system::{Placement, StellarPrimary, System, SystemBody};
use glam::DVec3;
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::fmt;

/// The bit-level emitted-output version: the emitter's own contract (tag
/// family, class mapping, conversion constants, RON layout, id/name scheme,
/// document serialization) atop `FORMATION_OUTPUT_VERSION`. Bump
/// **deliberately** when emitted output is meant to change, and regenerate
/// `crates/sim/golden/emitted_system_digests.txt` in the same commit (a
/// formation-version bump implies regenerating these goldens too). History:
/// 1 = WI 946 baseline; 2 = WI 947 cascade (luminosity-dependent gas-capture
/// coefficient `B·√L` in formation moved five of the six L ≠ 1 rows
/// (`g_dwarf:s7:42` bit-stable); no emitter logic change, sol rows
/// bit-identical); 3 = WI 949 cascade (mass-scaled disc dust budget
/// `A·min(M^1.5, 1)` in formation moved the M < 1 rows; no emitter logic
/// change, sol and every M ≥ 1 row bit-identical by the capped-factor weld);
/// 4 = WI 953a cascade (honest final-mass classification in formation:
/// sub-90 M⊕ latch bodies re-judged Rocky/Icy, so their emitted archetype
/// flips from the fixed `gas-giant` child to a sampled `rocky` child and
/// class tags/migration eligibility follow; no emitter logic change);
/// 5 = WI 953b cascade (uncapped disc budget + per-system disc-mass
/// scatter stream + recalibrated capture threshold in formation — every
/// system's formation output moves, so every row moves; no emitter logic
/// change); 6 = WI 964 cascade (extent-renormalized disc budget +
/// luminosity-free critical mass + dust-only pebble-drift enrichment +
/// loud recalibrations B ×1.15 / D 0.5 dex in formation — every disc
/// changes, so every row moves; movement confirmed by the pre-bump
/// refusal `emit:sol:0`; no emitter logic change).
pub const EMIT_OUTPUT_VERSION: u32 = 6;

/// IAU 2012 astronomical unit, metres — exact by definition. The same value
/// the `placed.rs` tests pin; the emitter owns the AU→m conversion (plan §A).
pub const AU_M: f64 = 1.495978707e11;

/// IAU 2015 nominal solar mass parameter (GM☉), m³/s²: star μ =
/// `mass_solar · GM_SUN` — the honest μ spelling (no Newton `G` exists).
pub const GM_SUN: f64 = 1.3271244e20;

/// IAU 2015 nominal terrestrial mass parameter (GM⊕), m³/s²: planet μ =
/// `mass_earths · GM_EARTH`. Coherence with
/// `formation::M_SUN_IN_EARTH_MASSES` is test-pinned (≤ 1e-6 relative).
pub const GM_EARTH: f64 = 3.986004e14;

/// IAU nominal terrestrial equatorial radius, metres.
pub const R_EARTH_M: f64 = 6.3781e6;

/// IAU nominal solar radius, metres (the star seat's radius conversion).
pub const R_SUN_M: f64 = 6.957e8;

/// The authored-seed ceiling (2⁵³ — `content::MAX_AUTHORED_SEED`, weld-tested
/// in `export.rs`): star seeds are authored numeric slots and per-planet
/// surface seeds are masked to stay below it.
const MAX_AUTHORED_SEED: u64 = 9_007_199_254_740_992;

/// The 53-bit mask applied to per-planet surface-seed stream draws (plan
/// §B.5): an unmasked u64 would be a composition refusal.
const SEED_MASK: u64 = (1 << 53) - 1;

/// The emitted gas-giant child's bond-albedo class band (plan §B.4): the
/// fixed arm has no sampler, so the emitter draws this one authored
/// independent from its own pinned `emit/…` stream.
const GIANT_ALBEDO_BAND: (f64, f64) = (0.2, 0.5);

// The canonical `gas-giant` base's authored values (plan §D), mirrored here
// as the self-verification expectation for fixed giant children (the base is
// abstract, so it resolves into no catalog entry to read back). A weld test
// pins these against the embedded pack — the two sources cannot drift. A
// user pack that retunes the base makes generation refuse loudly (typed
// round-trip error), the export.rs generate()-anchor posture.
/// 1-bar reference pressure, Pa (a giant's radius is defined at 1 bar).
const GIANT_PRESSURE_PA: f64 = 101325.0;
/// H₂/He envelope mean molar mass, kg/mol.
const GIANT_MOLAR_MASS: f64 = 0.0023;
/// Internal heat is unmodeled (the WI 942 deferral's sibling).
const GIANT_GREENHOUSE: f64 = 0.0;
/// Jupiter-class rotation placeholder for unlocked giants, seconds (10 h).
const GIANT_ROTATION_S: f64 = 36000.0;

/// A verified generated system: the emitted pack document, the [`System`]
/// value, its serialized document (the `SavedDocument` envelope — what
/// `--keep`/`--out-system` write and `check --system` reads), and the
/// verification digest. Nothing of this shape exists until self-verification
/// passed (plan I-F).
#[derive(Debug)]
pub struct GeneratedSystem {
    /// The emitted pack document (RON text; composable via `--pack`).
    pub pack: String,
    /// The emitted system (placements + primary).
    pub system: System,
    /// The versioned system document JSON (deterministic — no timestamps).
    pub system_json: String,
    /// The record id `System.primary.star` references (the given catalog star
    /// or the emitted `parent + seed` child).
    pub star_ref: String,
    /// Every record id the pack defines, in pack order (star child when
    /// present, then the seat, then planets).
    pub emitted_record_ids: Vec<String>,
    /// Emitted planet record count (excludes the seat).
    pub planet_count: usize,
    /// The generation-time placed-view digests, one per planet in frame
    /// order (what a kept system's recompile must reproduce — plan §E's
    /// round-trip oracle).
    pub view_digests: Vec<u64>,
    /// The emitted-output digest (hex16 over pack + document bytes).
    pub digest: String,
}

/// Typed emission failures (design I5 — loud, naming the offender; the
/// export.rs posture).
#[derive(Debug)]
pub enum EmitError {
    /// The star reference is absent from the composed catalog.
    UnknownStar(String),
    /// The star reference resolves to a non-`Star` record.
    NotAStar(String),
    /// `--star-seed` against a fixed star record — no bands to draw (the
    /// export.rs `NotShaped` mirror).
    StarNotSampled(String),
    /// A star seed above the authored 2⁵³ ceiling (the `SeedCeiling` mirror).
    SeedCeiling { seed: u64 },
    /// The resolved star is outside the formation input domain.
    Formation(FormationError),
    /// A verification composition failed (record-id collision, a user pack
    /// that breaks the archetype contract, etc.).
    Content(ContentError),
    /// The emitted system failed the placed compile during verification.
    Placed(PlacedError),
    /// A self-verification comparison did not converge. Nothing was emitted.
    RoundTrip {
        comparison: &'static str,
        expected: String,
        got: String,
    },
}

impl fmt::Display for EmitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EmitError::UnknownStar(id) => write!(f, "unknown star record: {id}"),
            EmitError::NotAStar(id) => write!(f, "record `{id}` is not a star"),
            EmitError::StarNotSampled(id) => write!(
                f,
                "`{id}` is a fixed star record — no bands to draw a --star-seed variant from"
            ),
            EmitError::SeedCeiling { seed } => write!(
                f,
                "star seed {seed} exceeds the authored ceiling (2^53) — an authored star \
                 seed is a numeric slot"
            ),
            EmitError::Formation(e) => write!(f, "formation refused: {e}"),
            EmitError::Content(e) => write!(f, "emission verification composition failed: {e}"),
            EmitError::Placed(e) => write!(f, "emitted system failed the placed compile: {e}"),
            EmitError::RoundTrip {
                comparison,
                expected,
                got,
            } => write!(
                f,
                "self-verification failed ({comparison}): expected {expected}, got {got} — \
                 nothing emitted"
            ),
        }
    }
}

impl std::error::Error for EmitError {}

impl From<ContentError> for EmitError {
    fn from(e: ContentError) -> Self {
        EmitError::Content(e)
    }
}

impl From<FormationError> for EmitError {
    fn from(e: FormationError) -> Self {
        EmitError::Formation(e)
    }
}

impl From<PlacedError> for EmitError {
    fn from(e: PlacedError) -> Self {
        EmitError::Placed(e)
    }
}

/// The emitted-output digest (plan §G.2): the shared Fnv accumulator over the
/// pack text bytes and the serialized system document bytes.
pub fn emit_digest(pack: &str, system_json: &str) -> u64 {
    let mut h = Fnv::new();
    h.str(pack);
    h.str(system_json);
    h.finish()
}

/// One emitted planet's per-field stream tag: `emit/planet/<j>/<field>` —
/// an output contract (literal-canary pinned), distinct by prefix from the
/// `formation/…`, `star/…`, and `<archetype>/…` families.
fn planet_stream_tag(j: usize, field: &str) -> String {
    format!("emit/planet/{j}/{field}")
}

/// The first draw of one emitted planet's `emit/…` stream, uniform `[lo, hi)`.
fn planet_draw(system_seed: u64, j: usize, field: &str, lo: f64, hi: f64) -> f64 {
    Rng::new(child_seed(system_seed, &planet_stream_tag(j, field))).range(lo, hi)
}

/// Planet `j`'s surface seed: the `emit/planet/<j>/surface-seed` stream value
/// masked to 53 bits (the authored numeric-slot bound).
fn planet_surface_seed(system_seed: u64, j: usize) -> u64 {
    child_seed(system_seed, &planet_stream_tag(j, "surface-seed")) & SEED_MASK
}

/// Shortest-round-trip float spelling (`{:?}` — RON re-parses it to the same
/// bits; the placed.rs fixture precedent).
fn num(v: f64) -> String {
    format!("{v:?}")
}

/// One emitted planet's working state: the record + the expected resolved
/// asset + the placement orbit + the expected placed view inputs.
struct EmittedPlanet {
    record_id: String,
    record_text: String,
    expected: BodyAsset,
    orbit: Orbit,
    /// The flux written as `nominal_insolation` (C3 rule 1 — the same f64 the
    /// orbit's `semi_major_axis` fed to `stellar_flux`).
    flux: f64,
}

/// Renders one `BodyRecipe` record: fixed layout, fields in the given order.
fn body_record(id: &str, name: &str, fields: &[(&str, String)], tags: &[String]) -> String {
    let mut out = String::from("    BodyRecipe((\n");
    out.push_str(&format!("        id: {id:?},\n"));
    out.push_str(&format!("        name: {name:?},\n"));
    for (field, value) in fields {
        out.push_str(&format!("        {field}: {value},\n"));
    }
    let tag_list: Vec<String> = tags.iter().map(|t| format!("{t:?}")).collect();
    out.push_str(&format!("        tags: [{}],\n", tag_list.join(", ")));
    out.push_str("    )),\n");
    out
}

/// The inert provenance tags of one planet (plan §B.2): class + flags, zero
/// physics claim.
fn planet_tags(p: &ProtoPlanet) -> Vec<String> {
    let class = match p.class {
        CompositionClass::Rocky => "class:rocky",
        CompositionClass::Icy => "class:icy",
        CompositionClass::GasGiant => "class:gas-giant",
    };
    let mut tags = vec!["generated".to_string(), class.to_string()];
    if p.tidally_locked {
        tags.push("locked".to_string());
    }
    if p.atmosphere_stripped {
        tags.push("stripped".to_string());
    }
    if p.migrated {
        tags.push("migrated".to_string());
    }
    tags
}

/// Generate a system from `star_id` (a `Star`-kind record in the composition)
/// at `system_seed` — the WI 946 emitter entry (plan §A). `pack_texts` is the
/// full source composition (the caller puts the embedded canonical pack
/// first, the CLI precedent); `star_seed` draws a `parent + seed` stellar
/// variant instead of referencing the record directly; `name` overrides the
/// system's display name only (record identities stay seed-derived, so the
/// emitted pack text is name-independent).
///
/// Pure aside from composition: no I/O — the CLI owns files. Nothing is
/// returned until self-verification (plan §G.1) passes: the emitted pack
/// composes through the real pipeline, every record's regenerated digest
/// matches its emission-time value, the system compiles through
/// [`placed::compile_system`], every placed view digest matches, every view
/// medium is bit-identical to its record's intrinsic medium (C3 rule 1), and
/// the document JSON reloads to an equal system.
pub fn generate_system(
    pack_texts: &[&str],
    star_id: &str,
    system_seed: u64,
    star_seed: Option<u64>,
    name: Option<&str>,
    stars: &StarCatalog,
) -> Result<GeneratedSystem, EmitError> {
    // --- Resolve the star (typed refusals — the placed.rs posture). ---
    let base_catalog = Catalog::compose(pack_texts, &[], &[])?;
    let star_record = match base_catalog.get(star_id).map(|e| &e.record) {
        Some(Record::Star(s)) => s,
        Some(_) => return Err(EmitError::NotAStar(star_id.to_string())),
        None => return Err(EmitError::UnknownStar(star_id.to_string())),
    };

    // Identity defaults (deterministic; encode star id + seeds — plan §B.5).
    let mut system_id = format!("gen-sys-{star_id}-{system_seed:016x}");
    let mut default_name = format!("Gen {star_id} {system_seed:X}");
    if let Some(m) = star_seed {
        system_id.push_str(&format!("-s{m:016x}"));
        default_name.push_str(&format!(" s{m:X}"));
    }
    let system_name = name.unwrap_or(&default_name).to_string();

    // --- The star reference + the flux source: the SAME resolved record
    // (plan §B.1). With a star seed, synthesize the child record first and
    // resolve it through the real composition, so the StarDefinition below is
    // exactly what the kept system will re-resolve. ---
    let (star_ref, star_child_text, star): (String, Option<String>, StarDefinition) =
        match star_seed {
            None => (star_id.to_string(), None, star_record.star.clone()),
            Some(m) => {
                if m > MAX_AUTHORED_SEED {
                    return Err(EmitError::SeedCeiling { seed: m });
                }
                if star_record.bands.is_none() {
                    return Err(EmitError::StarNotSampled(star_id.to_string()));
                }
                let child_id = format!("{system_id}-star");
                let record = format!(
                    "    Star((\n        id: {child_id:?},\n        parent: {star_id:?},\n        \
                     seed: {m},\n        tags: [\"generated\"],\n    )),\n"
                );
                // Resolve the child through the real pipeline (a probe
                // composition — same record text the final pack carries).
                let probe = format!(
                    "#![enable(implicit_some)]\n(format: 2, id: {:?}, version: \"1\", records: \
                     [\n{record}])\n",
                    format!("{system_id}-star-probe")
                );
                let mut texts: Vec<&str> = pack_texts.to_vec();
                texts.push(&probe);
                let probe_catalog = Catalog::compose(&texts, &[], &[])?;
                let resolved = match probe_catalog.get(&child_id).map(|e| &e.record) {
                    Some(Record::Star(s)) => s.star.clone(),
                    _ => unreachable!("the probe composition defines the star child"),
                };
                (child_id, Some(record), resolved)
            }
        };

    // --- Formation (AU / M☉ / M⊕–R⊕ — SI conversion happens below). ---
    let output = formation::form_system(&star, system_seed)?;

    // Star μ and seat radius: the one constant `System::compile` feeds every
    // child's SOI AND every placement orbit's `mu` (welded by construction —
    // a single binding used for both).
    let mu_star = star.mass * GM_SUN;
    let r_star_m = star.radius * R_SUN_M;

    // The sampled children's archetype family: the composed `rocky` record's
    // bands (canonical, or ladder-tuned by a user pack — the same bands the
    // kept pack will re-resolve).
    let rocky_bands = match base_catalog.get("rocky").map(|e| &e.record) {
        Some(Record::BodyRecipe(r)) => r.bands.ok_or_else(|| {
            EmitError::Content(ContentError::UnresolvedReference {
                record: "rocky".to_string(),
                reference: "bands (the `rocky` record is not shaped)".to_string(),
            })
        })?,
        _ => {
            return Err(EmitError::Content(ContentError::UnresolvedReference {
                record: system_id.clone(),
                reference: "rocky".to_string(),
            }))
        }
    };

    // --- Map planets (plan §B.3–§B.5, §C). ---
    let mut planets: Vec<EmittedPlanet> = Vec::with_capacity(output.planets.len());
    for (j, p) in output.planets.iter().enumerate() {
        let record_id = format!("{system_id}-p{j}");
        let record_name = format!("{default_name} P{}", j + 1);
        let a_m = p.semi_major_axis * AU_M;
        let radius_m = p.radius * R_EARTH_M;
        let mu_p = p.mass * GM_EARTH;
        // C3 rule 1: ONE `a_m` f64 feeds both the orbit literal and the flux.
        let flux = placed::stellar_flux(star.luminosity, a_m);
        let surface_seed = planet_surface_seed(system_seed, j);
        // Tidally locked ⇒ rotation = the orbital period (the Orbit::period
        // spelling — IEEE primitives).
        let rotation_locked = TAU * (a_m.powi(3) / mu_star).sqrt();
        let tags = planet_tags(p);

        let (record_text, expected) = match p.class {
            CompositionClass::GasGiant => {
                // Never stripped (formation's documented rule) — asserted,
                // not special-cased.
                assert!(
                    !p.atmosphere_stripped,
                    "formation contract: gas giants are never stripped"
                );
                let albedo = planet_draw(
                    system_seed,
                    j,
                    "bond-albedo",
                    GIANT_ALBEDO_BAND.0,
                    GIANT_ALBEDO_BAND.1,
                );
                let mut fields: Vec<(&str, String)> = vec![
                    ("parent", "\"gas-giant\"".to_string()),
                    ("surface_seed", surface_seed.to_string()),
                    ("mu", num(mu_p)),
                    ("radius", num(radius_m)),
                    ("nominal_insolation", num(flux)),
                    ("bond_albedo", num(albedo)),
                ];
                if p.tidally_locked {
                    fields.push(("rotation_period", num(rotation_locked)));
                }
                let text = body_record(&record_id, &record_name, &fields, &tags);
                // The expected resolved asset: the shared fixed cascade over
                // the authored fields + the base's canonical values.
                let rotation = if p.tidally_locked {
                    rotation_locked
                } else {
                    GIANT_ROTATION_S
                };
                let inputs = FixedBodyInputs {
                    mu: Some(mu_p),
                    radius: Some(radius_m),
                    atmosphere_surface_pressure: Some(GIANT_PRESSURE_PA),
                    ocean_surface_density: Some(0.0),
                    ocean_density_gradient: Some(0.0),
                    ocean_temperature: Some(0.0),
                    nominal_insolation: Some(flux),
                    bond_albedo: Some(albedo),
                    greenhouse_delta_t: Some(GIANT_GREENHOUSE),
                    mean_molar_mass: Some(GIANT_MOLAR_MASS),
                    pin_gravity: None,
                    pin_atmosphere_temperature: None,
                    pin_atmosphere_surface_density: None,
                    pin_atmosphere_scale_height: None,
                    pin_ocean_surface_pressure: None,
                };
                let (mu, radius, medium) =
                    body_derive::resolve_fixed_medium(&inputs).map_err(|_| {
                        EmitError::RoundTrip {
                            comparison: "gas-giant expected-medium derivation",
                            expected: "a resolvable medium".to_string(),
                            got: "a cascade refusal".to_string(),
                        }
                    })?;
                let expected = BodyAsset {
                    id: record_id.clone(),
                    name: record_name.clone(),
                    mu,
                    radius,
                    rotation: Rotation {
                        axis: DVec3::Z,
                        sidereal_period: rotation,
                    },
                    fluid_medium: medium,
                    surface: SurfaceRecipe::from_seed(surface_seed),
                    render: serde_json::Value::Null,
                };
                (text, expected)
            }
            CompositionClass::Rocky | CompositionClass::Icy => {
                // Sampled child of `rocky`: the suppress list is exactly the
                // emitted determined set (plan §B.3); every other field draws
                // from the archetype bands at the record's own surface seed.
                let gravity = mu_p / (radius_m * radius_m);
                let mut determined: Vec<(&str, f64)> = vec![
                    ("radius", radius_m),
                    ("gravity", gravity),
                    ("nominal_insolation", flux),
                ];
                if p.tidally_locked {
                    determined.push(("rotation_period", rotation_locked));
                }
                if p.atmosphere_stripped {
                    // C3 rule 2 (+ NB-1): explicit pressure 0.0 AND explicit
                    // greenhouse 0.0 — an airless planet draws no warming.
                    determined.push(("atmosphere_surface_pressure", 0.0));
                    determined.push(("greenhouse_delta_t", 0.0));
                }
                let names: Vec<String> = determined.iter().map(|(n, _)| format!("{n:?}")).collect();
                let mut fields: Vec<(&str, String)> = vec![
                    ("parent", "\"rocky\"".to_string()),
                    ("surface_seed", surface_seed.to_string()),
                ];
                let suppress = format!("[{}]", names.join(", "));
                fields.push(("suppress", suppress));
                for (field, value) in &determined {
                    fields.push((field, num(*value)));
                }
                let text = body_record(&record_id, &record_name, &fields, &tags);
                // The expected resolved asset: the real sampler with exactly
                // the suppressed pins (the same code path composition runs).
                let pins: BTreeMap<&str, f64> = determined.iter().copied().collect();
                let mut expected = crate::bodygen::sample(
                    surface_seed,
                    Archetype::RockyPlanet,
                    &rocky_bands,
                    &pins,
                );
                expected.id = record_id.clone();
                expected.name = record_name.clone();
                (text, expected)
            }
        };

        // The placement orbit (plan §C): authored element literals — full
        // elements, eccentricity verbatim; angles from the planet's own
        // pinned `emit/…` streams; prograde by construction (a co-rotating
        // accretion disc), epoch 0.
        let orbit = Orbit {
            mu: mu_star,
            semi_major_axis: a_m,
            eccentricity: p.eccentricity,
            arg_periapsis: planet_draw(system_seed, j, "arg-periapsis", 0.0, TAU),
            mean_anomaly_at_epoch: planet_draw(system_seed, j, "mean-anomaly", 0.0, TAU),
            epoch: 0.0,
            sense: 1.0,
        };
        planets.push(EmittedPlanet {
            record_id,
            record_text,
            expected,
            orbit,
            flux,
        });
    }

    // --- The star seat (plan §C): one fixed record carrying the star's
    // gravitational presence. All independents, no pins, airless skeleton at
    // 0 K; `mean_molar_mass` deliberately not authored (dead ⇒ warning). ---
    let seat_id = format!("{system_id}-seat");
    let seat_name = format!("{default_name} Seat");
    let seat_fields: Vec<(&str, String)> = vec![
        ("mu", num(mu_star)),
        ("radius", num(r_star_m)),
        ("rotation_period", "0.0".to_string()),
        ("atmosphere_surface_pressure", "0.0".to_string()),
        ("nominal_insolation", "0.0".to_string()),
        ("bond_albedo", "0.0".to_string()),
        ("greenhouse_delta_t", "0.0".to_string()),
        ("ocean_surface_density", "0.0".to_string()),
        ("ocean_density_gradient", "0.0".to_string()),
        ("ocean_temperature", "0.0".to_string()),
        ("surface_seed", "0".to_string()),
    ];
    let seat_tags = vec!["generated".to_string(), "star-seat".to_string()];
    let seat_text = body_record(&seat_id, &seat_name, &seat_fields, &seat_tags);
    let seat_inputs = FixedBodyInputs {
        mu: Some(mu_star),
        radius: Some(r_star_m),
        atmosphere_surface_pressure: Some(0.0),
        ocean_surface_density: Some(0.0),
        ocean_density_gradient: Some(0.0),
        ocean_temperature: Some(0.0),
        nominal_insolation: Some(0.0),
        bond_albedo: Some(0.0),
        greenhouse_delta_t: Some(0.0),
        mean_molar_mass: None,
        pin_gravity: None,
        pin_atmosphere_temperature: None,
        pin_atmosphere_surface_density: None,
        pin_atmosphere_scale_height: None,
        pin_ocean_surface_pressure: None,
    };
    let (seat_mu, seat_radius, seat_medium) = body_derive::resolve_fixed_medium(&seat_inputs)
        .map_err(|_| EmitError::RoundTrip {
            comparison: "star-seat expected-medium derivation",
            expected: "a resolvable airless medium".to_string(),
            got: "a cascade refusal".to_string(),
        })?;
    let seat_expected = BodyAsset {
        id: seat_id.clone(),
        name: seat_name.clone(),
        mu: seat_mu,
        radius: seat_radius,
        rotation: Rotation {
            axis: DVec3::Z,
            sidereal_period: 0.0,
        },
        fluid_medium: seat_medium,
        surface: SurfaceRecipe::from_seed(0),
        render: serde_json::Value::Null,
    };

    // --- Assemble the pack document (deterministic fixed layout). ---
    let mut pack = String::from("#![enable(implicit_some)]\n");
    pack.push_str(
        "// Generated by `sounding generate-system` (WI 946): every record is\n\
         // parent archetype + independent-field overrides + seed (U1) — never a\n\
         // derived field. Placements live in the companion System document (I6).\n",
    );
    pack.push_str(&format!(
        "(format: 2, id: {system_id:?}, version: \"1\", records: [\n"
    ));
    let mut emitted_record_ids = Vec::new();
    if let Some(text) = &star_child_text {
        pack.push_str(text);
        emitted_record_ids.push(star_ref.clone());
    }
    pack.push_str(&seat_text);
    emitted_record_ids.push(seat_id.clone());
    for planet in &planets {
        pack.push_str(&planet.record_text);
        emitted_record_ids.push(planet.record_id.clone());
    }
    pack.push_str("])\n");

    // --- Assemble the System document (plan §C): root = frame 0, planets
    // frames 1..N in a-sorted order, all orbiting the seat. ---
    let mut bodies = vec![SystemBody {
        frame: FrameId(0),
        asset_id: seat_id.clone(),
        placement: Placement::Root,
    }];
    for (j, planet) in planets.iter().enumerate() {
        bodies.push(SystemBody {
            frame: FrameId((j + 1) as u32),
            asset_id: planet.record_id.clone(),
            placement: Placement::Orbiting {
                parent: FrameId(0),
                orbit: planet.orbit,
            },
        });
    }
    let system = System {
        id: system_id.clone(),
        name: system_name,
        bodies,
        primary: Some(StellarPrimary {
            star: star_ref.clone(),
            companions: Vec::new(),
        }),
    };
    let system_json = SavedDocument::new(Payload::System(system.clone()))
        .to_json()
        .map_err(|e| EmitError::RoundTrip {
            comparison: "system document serialization",
            expected: "a serializable document".to_string(),
            got: e.to_string(),
        })?;

    // --- Self-verification (plan §G.1 — the WI 897 mirror). ---
    // (1) Compose canonical + user packs + the emitted pack through the real
    // pipeline; any ContentError (DuplicateId included) is a typed refusal.
    let mut texts: Vec<&str> = pack_texts.to_vec();
    texts.push(&pack);
    let catalog = Catalog::compose(&texts, &[], &[])?;

    // The star the kept system resolves must be the star the flux used.
    let resolved_star = match catalog.get(&star_ref).map(|e| &e.record) {
        Some(Record::Star(s)) => &s.star,
        _ => {
            return Err(EmitError::RoundTrip {
                comparison: "star reference resolution",
                expected: format!("star record `{star_ref}`"),
                got: "absent or non-star".to_string(),
            })
        }
    };
    if *resolved_star != star {
        return Err(EmitError::RoundTrip {
            comparison: "resolved star vs generation-time star",
            expected: format!("{star:?}"),
            got: format!("{resolved_star:?}"),
        });
    }

    // (2) Every emitted body record resolves with the emission-time digest.
    let mut assets: Vec<BodyAsset> = Vec::with_capacity(planets.len() + 1);
    for (record_id, expected) in std::iter::once((&seat_id, &seat_expected))
        .chain(planets.iter().map(|p| (&p.record_id, &p.expected)))
    {
        let resolved = match catalog.get(record_id).map(|e| &e.record) {
            Some(Record::BodyRecipe(r)) => &r.body,
            _ => {
                return Err(EmitError::RoundTrip {
                    comparison: "emitted record resolution",
                    expected: format!("body recipe `{record_id}`"),
                    got: "absent or non-recipe".to_string(),
                })
            }
        };
        let (want, got) = (digest_body(expected), digest_body(resolved));
        if want != got {
            return Err(EmitError::RoundTrip {
                comparison: "emitted record digest vs emission-time digest",
                expected: format!("{want:016x} ({record_id})"),
                got: format!("{got:016x}"),
            });
        }
        assets.push(resolved.clone());
    }

    // (3) + (4) The emitted system compiles; every placed view digest matches
    // the generation-time set, and every view's medium is bit-identical to
    // its record's intrinsic medium (C3 rule 1 as bit-identity).
    let compiled = placed::compile_system(&system, &assets, &catalog, stars)?;
    if compiled.views.len() != planets.len() {
        return Err(EmitError::RoundTrip {
            comparison: "placed view count",
            expected: planets.len().to_string(),
            got: compiled.views.len().to_string(),
        });
    }
    let mut view_digests = Vec::with_capacity(planets.len());
    for (j, planet) in planets.iter().enumerate() {
        let expected_view = PlacedBodyView {
            frame: FrameId((j + 1) as u32),
            asset_id: planet.record_id.clone(),
            distance: planet.orbit.semi_major_axis,
            flux: planet.flux,
            medium: planet.expected.fluid_medium,
        };
        let view = &compiled.views[j];
        let (want, got) = (digest_placed_view(&expected_view), digest_placed_view(view));
        view_digests.push(want);
        if want != got {
            return Err(EmitError::RoundTrip {
                comparison: "placed view digest vs generation-time digest",
                expected: format!("{want:016x} ({})", planet.record_id),
                got: format!("{got:016x}"),
            });
        }
        if view.medium != planet.expected.fluid_medium {
            return Err(EmitError::RoundTrip {
                comparison: "placed medium vs intrinsic medium (C3 bit-identity)",
                expected: format!("{:?}", planet.expected.fluid_medium),
                got: format!("{:?}", view.medium),
            });
        }
    }

    // (5) The document JSON reloads to an equal system (`float_roundtrip` —
    // the keep→reload seam).
    match crate::system_library::system_from_document(&system_json) {
        Ok(back) if back == system => {}
        Ok(_) => {
            return Err(EmitError::RoundTrip {
                comparison: "system document json round-trip",
                expected: "an equal system".to_string(),
                got: "a diverged reload".to_string(),
            })
        }
        Err(e) => {
            return Err(EmitError::RoundTrip {
                comparison: "system document json round-trip",
                expected: "a loadable document".to_string(),
                got: e.to_string(),
            })
        }
    }

    let digest = format!("{:016x}", emit_digest(&pack, &system_json));
    Ok(GeneratedSystem {
        pack,
        system,
        system_json,
        star_ref,
        emitted_record_ids,
        planet_count: planets.len(),
        view_digests,
        digest,
    })
}

#[cfg(test)]
mod tests;
