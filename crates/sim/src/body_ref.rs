//! Persisted catalog references — "recipe+seed is truth" (WI 891, design I3/D1).
//!
//! A **body ref** is the catalog's persisted spelling of a body: instead of a
//! resolved [`BodyAsset`] snapshot, the document records *how to regenerate*
//! it — a canonical recipe id (plus the embedded pack's identity, provenance
//! only) or a generator archetype + seed — together with the
//! [`BODY_OUTPUT_VERSION`] and digest recorded at save time. Loading a ref
//! regenerates through the ordinary resolve/derive pipeline and verifies the
//! digest; the WI 888 golden harness is what makes that regeneration
//! bit-identical across builds of one output version.
//!
//! **The digest is the sole verifier.** Pack identity enriches diagnostics,
//! but a pack-version difference is never, by itself, an error — a pack bump
//! that leaves a body byte-identical keeps every ref to it valid. A missing
//! id is refused loudly (no fallback body, no tombstone — the modding story
//! is deferred with parked decision (a)).

use crate::body_asset::BodyAsset;
use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
use crate::bodygen::{generate, Archetype};
use serde::{Deserialize, Serialize};
use std::fmt;

/// How a ref's body regenerates.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum BodyRefSource {
    /// A canonical recipe from the embedded bodies pack, by record id.
    Recipe {
        /// The recipe record id (`content/bodies.ron`).
        recipe_id: String,
        /// Embedded pack id at save time (provenance/diagnostics only).
        pack_id: String,
        /// Embedded pack version at save time (provenance/diagnostics only).
        pack_version: String,
    },
    /// A generated body: [`Archetype`] slug; the seed rides the ref itself.
    Generated {
        /// The archetype slug (`moon`/`rocky`/`ocean`, the WI 888 golden-label
        /// spelling).
        archetype: String,
    },
}

/// A persisted catalog reference: enough to regenerate a body bit-identically
/// and to prove it happened. One new additive [`crate::persist::Payload`]
/// kind — no format bump (the documented additive-variant rule).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BodyRef {
    /// Display name (the regenerated body's name; list/diagnostic surface).
    pub name: String,
    /// Regeneration source.
    pub source: BodyRefSource,
    /// The body's surface seed. For a generated ref this is the `generate`
    /// input; for a recipe ref it is recorded from the resolved body for
    /// diagnostics (the recipe authors its own seed). A true u64 — never the
    /// authored f64 Num slot, so the 2^53 ceiling does not apply here.
    pub seed: u64,
    /// [`BODY_OUTPUT_VERSION`] at save time.
    pub output_version: u32,
    /// FNV-1a 64 digest of the resolved body at save time, as 16 lowercase
    /// hex digits (the golden-file spelling). Compared as a string.
    pub digest: String,
}

/// A typed ref failure — loud, naming the offender (design I5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BodyRefError {
    /// The recipe id is not a canonical body recipe in this build.
    UnknownRecipe {
        /// The unresolvable id.
        recipe_id: String,
        /// Recorded pack identity (the likely-cause diagnostic).
        pack_id: String,
        /// Recorded pack version.
        pack_version: String,
    },
    /// The archetype slug is not one this build's generator knows.
    UnknownArchetype {
        /// The unresolvable slug.
        slug: String,
    },
    /// The ref was recorded under a different [`BODY_OUTPUT_VERSION`] — the
    /// deliberate-reroll case, surfaced distinguishably so the caller decides
    /// (regenerate anyway via [`BodyRef::regenerate`], or keep the old body
    /// from wherever it was snapshotted).
    OutputVersionMoved {
        /// The ref's display name.
        name: String,
        /// Version recorded at save time.
        recorded: u32,
        /// This build's version.
        current: u32,
    },
    /// Same output version, different digest: unintended generator drift or a
    /// corrupt/hand-edited ref.
    DigestMismatch {
        /// The ref's display name.
        name: String,
        /// Digest recorded at save time (hex).
        recorded: String,
        /// Digest of the regenerated body (hex).
        computed: String,
        /// Likely-cause note (pack-version delta), empty when none applies.
        context: String,
    },
}

impl fmt::Display for BodyRefError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BodyRefError::UnknownRecipe {
                recipe_id,
                pack_id,
                pack_version,
            } => write!(
                f,
                "body ref names recipe `{recipe_id}` (recorded from pack `{pack_id}` \
                 version {pack_version}), which this build's canonical pack does not provide"
            ),
            BodyRefError::UnknownArchetype { slug } => {
                write!(f, "body ref names unknown archetype `{slug}`")
            }
            BodyRefError::OutputVersionMoved {
                name,
                recorded,
                current,
            } => write!(
                f,
                "body ref `{name}` was recorded at output version {recorded}; this build \
                 generates version {current} — regenerating would reroll the body"
            ),
            BodyRefError::DigestMismatch {
                name,
                recorded,
                computed,
                context,
            } => {
                write!(
                    f,
                    "body ref `{name}` regenerated with digest {computed}, but {recorded} \
                     was recorded — unintended generator drift or a corrupt ref"
                )?;
                if !context.is_empty() {
                    write!(f, " ({context})")?;
                }
                Ok(())
            }
        }
    }
}

impl BodyRef {
    /// A ref to a canonical recipe body, recorded from this build's resolution
    /// of it. `None` when the id is not a canonical body recipe.
    pub fn for_canonical(recipe_id: &str) -> Option<BodyRef> {
        let asset = crate::content::try_canonical_body(recipe_id)?;
        let (pack_id, pack_version) = crate::content::canonical_pack_identity();
        Some(BodyRef {
            name: asset.name.clone(),
            source: BodyRefSource::Recipe {
                recipe_id: recipe_id.to_string(),
                pack_id,
                pack_version,
            },
            seed: asset.surface.seed,
            output_version: BODY_OUTPUT_VERSION,
            digest: digest_hex(&asset),
        })
    }

    /// A ref to a generated body, recorded from this build's generation of it.
    pub fn for_generated(archetype: Archetype, seed: u64) -> BodyRef {
        let asset = generate(seed, archetype);
        BodyRef {
            name: asset.name.clone(),
            source: BodyRefSource::Generated {
                archetype: archetype.slug().to_string(),
            },
            seed,
            output_version: BODY_OUTPUT_VERSION,
            digest: digest_hex(&asset),
        }
    }

    /// Regenerates the body **without** version/digest verification — the
    /// deliberate-reroll path, for a caller that saw
    /// [`BodyRefError::OutputVersionMoved`] and chose to proceed. Still fails
    /// loudly on an unresolvable source.
    pub fn regenerate(&self) -> Result<BodyAsset, BodyRefError> {
        match &self.source {
            BodyRefSource::Recipe {
                recipe_id,
                pack_id,
                pack_version,
            } => crate::content::try_canonical_body(recipe_id).ok_or_else(|| {
                BodyRefError::UnknownRecipe {
                    recipe_id: recipe_id.clone(),
                    pack_id: pack_id.clone(),
                    pack_version: pack_version.clone(),
                }
            }),
            BodyRefSource::Generated { archetype } => {
                let arch = Archetype::from_slug(archetype).ok_or_else(|| {
                    BodyRefError::UnknownArchetype {
                        slug: archetype.clone(),
                    }
                })?;
                Ok(generate(self.seed, arch))
            }
        }
    }

    /// The load path: regenerates and verifies. Ordered so the outcomes stay
    /// distinguishable — a moved output version is reported as such (digest
    /// mismatch is then *expected*), and only a same-version mismatch reads as
    /// unintended drift.
    pub fn resolve(&self) -> Result<BodyAsset, BodyRefError> {
        if self.output_version != BODY_OUTPUT_VERSION {
            return Err(BodyRefError::OutputVersionMoved {
                name: self.name.clone(),
                recorded: self.output_version,
                current: BODY_OUTPUT_VERSION,
            });
        }
        let asset = self.regenerate()?;
        let computed = digest_hex(&asset);
        if computed != self.digest {
            return Err(BodyRefError::DigestMismatch {
                name: self.name.clone(),
                recorded: self.digest.clone(),
                computed,
                context: self.pack_context(),
            });
        }
        Ok(asset)
    }

    /// The likely-cause diagnostic for a recipe-ref mismatch: the recorded
    /// pack identity against this build's. Empty for generated refs and for
    /// an unchanged pack.
    fn pack_context(&self) -> String {
        match &self.source {
            BodyRefSource::Recipe {
                pack_id,
                pack_version,
                ..
            } => {
                let (cur_id, cur_version) = crate::content::canonical_pack_identity();
                if *pack_id != cur_id || *pack_version != cur_version {
                    format!(
                        "recorded from pack `{pack_id}` version {pack_version}; this build \
                         embeds pack `{cur_id}` version {cur_version}"
                    )
                } else {
                    String::new()
                }
            }
            BodyRefSource::Generated { .. } => String::new(),
        }
    }
}

#[cfg(test)]
mod tests;
