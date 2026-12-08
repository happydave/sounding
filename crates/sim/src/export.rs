//! `sounding export-body` — re-author a resolved body as `parent + overrides`
//! (WI 897, design item 7's write side — the last bodies-as-recipes item).
//!
//! Turns a sampled body into authored pack content without ever emitting a
//! flat scalar dump (the design's SpaceEngine `snowLevel` guard): the emitted
//! record is `parent` + either `surface_seed` (the **seed spelling** — tracks
//! the family, re-samples under future band tuning) or the WI 880 suppress
//! vocabulary pinning every drawn value (the **freeze spelling** — pins the
//! draws; parent stack/offset/layer tuning still flows to both).
//!
//! **Self-verifying**: nothing is returned until the export proves itself —
//! both spellings are constructed internally with the same identity, each is
//! composed (one composition per spelling) through the real
//! parse→ladder→inherit→validate pipeline, and their digests must agree
//! (cross-spelling equivalence — two maximally different documents converging
//! bit-identically, covering inherited stacks/offsets/pins because both
//! spellings inherit them identically). A generated id additionally anchors
//! against `generate(seed, archetype)` verbatim — the keep-loop contract,
//! self-guarding: if the canonical slug records ever gain a stack, this
//! comparison fails typed rather than passing silently.

use crate::body_digest::digest_body;
use crate::bodygen;
use crate::content::{Catalog, ContentError, Record};
use std::collections::BTreeMap;
use std::fmt;

/// The authored-seed ceiling (WI 891 decision (b), mirrored from the
/// validation bound): `surface_seed` is a numeric slot, exact only through
/// 2⁵³ inclusive. The surface field consumes the seed even under `--freeze`
/// (suppression pins draws, not terrain), so a larger generated seed has no
/// lossless authored spelling at all. Welded to `content::MAX_AUTHORED_SEED`
/// (the f64 validation bound) by test — the two constants cannot drift.
const MAX_AUTHORED_SEED: u64 = 9_007_199_254_740_992;

/// A verified export: the emitted pack document, the record id it defines,
/// and the digest the verification proved.
#[derive(Debug)]
pub struct Export {
    pub pack: String,
    pub record_id: String,
    pub digest: String,
}

/// Typed export failures (design I5 — loud, naming the offender).
#[derive(Debug)]
pub enum ExportError {
    /// The target id is neither a body recipe in the composed catalog nor a
    /// parseable generated id.
    UnknownRecipe(String),
    /// The target is a fixed recipe — already authored content.
    NotShaped(String),
    /// The seed exceeds the authored 2⁵³ ceiling; no lossless authored
    /// spelling exists (the terrain consumes the seed even frozen).
    SeedCeiling { id: String, seed: u64 },
    /// A verification composition failed (bad `--id` collision, etc.).
    Content(ContentError),
    /// The round-trip verification failed: the named comparison did not
    /// converge. Nothing was emitted.
    RoundTrip {
        comparison: &'static str,
        expected: String,
        got: String,
    },
}

impl fmt::Display for ExportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ExportError::UnknownRecipe(id) => {
                write!(f, "no body recipe `{id}` in the composed catalog (and not a generated id)")
            }
            ExportError::NotShaped(id) => write!(
                f,
                "`{id}` is a fixed recipe — already authored content; export re-authors sampled bodies"
            ),
            ExportError::SeedCeiling { id, seed } => write!(
                f,
                "`{id}`: seed {seed} exceeds the authored ceiling (2^53) — a recipe's \
                 surface_seed is numeric and the terrain consumes the seed even frozen, \
                 so no lossless authored spelling exists"
            ),
            ExportError::Content(e) => write!(f, "export verification composition failed: {e}"),
            ExportError::RoundTrip {
                comparison,
                expected,
                got,
            } => write!(
                f,
                "round-trip verification failed ({comparison}): expected digest {expected}, \
                 got {got} — nothing emitted"
            ),
        }
    }
}

impl std::error::Error for ExportError {}

impl From<ContentError> for ExportError {
    fn from(e: ContentError) -> Self {
        ExportError::Content(e)
    }
}

/// Export `target` (a shaped catalog record id, or a generated body id) as a
/// one-record pack. `pack_texts` is the full source composition (the caller
/// puts the embedded canonical pack first); `seed` overrides the default
/// (the record's own seed / the generated id's encoded seed); `freeze`
/// selects the suppress-spelling for the *emitted* document (both spellings
/// are always verified); `new_id` overrides the default record id.
pub fn export_body(
    pack_texts: &[&str],
    target: &str,
    seed: Option<u64>,
    freeze: bool,
    new_id: Option<&str>,
) -> Result<Export, ExportError> {
    let catalog = Catalog::compose(pack_texts, &[], &[])?;

    // Resolve the target: catalog lookup wins (a real record named `gen-…`
    // is addressed as itself); the generated-id parse covers ids that exist
    // nowhere but a save or keep-loop.
    let (parent_id, shape, default_seed, generated) = match catalog.get(target) {
        Some(entry) => match &entry.record {
            Record::BodyRecipe(r) => match r.shape {
                Some(shape) => (target.to_string(), shape, r.body.surface.seed, false),
                None => return Err(ExportError::NotShaped(target.to_string())),
            },
            _ => return Err(ExportError::UnknownRecipe(target.to_string())),
        },
        None => match bodygen::parse_generated_id(target) {
            Some((archetype, encoded_seed)) => {
                (archetype.slug().to_string(), archetype, encoded_seed, true)
            }
            None => return Err(ExportError::UnknownRecipe(target.to_string())),
        },
    };
    let seed = seed.unwrap_or(default_seed);
    if seed > MAX_AUTHORED_SEED {
        return Err(ExportError::SeedCeiling {
            id: target.to_string(),
            seed,
        });
    }

    // The parent record supplies the bands and retained pins the freeze
    // spelling must honor (an inherited suppression freezes at the parent's
    // explicit value, not a phantom draw).
    let parent = match &catalog
        .get(&parent_id)
        .ok_or_else(|| ExportError::UnknownRecipe(parent_id.clone()))?
        .record
    {
        Record::BodyRecipe(r) => r.as_ref().clone(),
        _ => return Err(ExportError::UnknownRecipe(parent_id.clone())),
    };
    // Typed, not a panic: reachable only through the pub API when a caller's
    // composition omits the canonical pack and defines a *fixed* record under
    // an archetype slug — the gen id then has no shaped family to re-author.
    let bands = parent
        .bands
        .ok_or_else(|| ExportError::NotShaped(parent_id.clone()))?;
    let parent_pins: BTreeMap<&str, f64> = parent
        .derivation_inputs
        .iter()
        .map(|(k, v)| (*k, *v))
        .collect();

    // Identity defaults: the synthesized generated identity for this
    // family + seed (for gen ids this makes the export reproduce
    // `generate()` verbatim — id and name included).
    let (default_id, default_name) = bodygen::generated_identity(seed, shape);
    let record_id = new_id.unwrap_or(&default_id).to_string();
    let name = default_name;

    // Both spellings, same identity.
    let seed_spelling = emit(&record_id, &name, &parent_id, seed, None);
    let drawn = bodygen::drawn_independents(seed, shape, &bands, &parent_pins);
    let freeze_fields: Vec<(&str, f64)> = drawn.iter().map(|(n, v, _)| (*n, *v)).collect();
    let freeze_spelling = emit(&record_id, &name, &parent_id, seed, Some(&freeze_fields));

    // Verification: one composition per spelling, digests must converge.
    let resolve = |spelling: &str| -> Result<u64, ExportError> {
        let mut texts: Vec<&str> = pack_texts.to_vec();
        texts.push(spelling);
        let composed = Catalog::compose(&texts, &[], &[])?;
        match &composed
            .get(&record_id)
            .expect("the emitted record composes under its own id")
            .record
        {
            Record::BodyRecipe(r) => Ok(digest_body(&r.body)),
            _ => unreachable!("the emitted record is a body recipe"),
        }
    };
    let via_seed = resolve(&seed_spelling)?;
    let via_freeze = resolve(&freeze_spelling)?;
    if via_seed != via_freeze {
        return Err(ExportError::RoundTrip {
            comparison: "cross-spelling: seed vs freeze",
            expected: format!("{via_seed:016x}"),
            got: format!("{via_freeze:016x}"),
        });
    }
    if generated && record_id == default_id {
        let oracle = digest_body(&bodygen::generate(seed, shape));
        if via_seed != oracle {
            return Err(ExportError::RoundTrip {
                comparison: "generated-body anchor: export vs generate()",
                expected: format!("{oracle:016x}"),
                got: format!("{via_seed:016x}"),
            });
        }
    }

    Ok(Export {
        pack: if freeze {
            freeze_spelling
        } else {
            seed_spelling
        },
        record_id,
        digest: format!("{via_seed:016x}"),
    })
}

/// Render the one-record pack document. `frozen` = the drawn fields to
/// suppress + author explicitly (the freeze spelling); `None` = the seed
/// spelling. Deterministic: fixed layout, `{}` float display
/// (shortest-round-trip exact), fields in the drawn order.
fn emit(
    record_id: &str,
    name: &str,
    parent: &str,
    seed: u64,
    frozen: Option<&[(&str, f64)]>,
) -> String {
    let mut out = String::from("#![enable(implicit_some)]\n");
    out.push_str("// Exported by `sounding export-body` (WI 897): parent + overrides,\n");
    out.push_str("// never a flat dump of derived fields.\n");
    out.push_str(&format!(
        "(format: 2, id: {:?}, version: \"1\", records: [\n    BodyRecipe((\n",
        format!("export-{record_id}")
    ));
    out.push_str(&format!("        id: {record_id:?},\n"));
    out.push_str(&format!("        name: {name:?},\n"));
    out.push_str(&format!("        parent: {parent:?},\n"));
    out.push_str(&format!("        surface_seed: {seed},\n"));
    if let Some(fields) = frozen {
        let names: Vec<String> = fields.iter().map(|(n, _)| format!("{n:?}")).collect();
        out.push_str(&format!("        suppress: [{}],\n", names.join(", ")));
        for (field, value) in fields {
            out.push_str(&format!("        {field}: {value},\n"));
        }
    }
    out.push_str("    )),\n])\n");
    out
}

#[cfg(test)]
mod tests;
