//! Celestial body-asset library (WI 760).
//!
//! A directory of **named** body assets, so the world-builder can generate and
//! keep many planets/moons. It is the celestial parallel of the craft library
//! ([`crate::library`]) and deliberately reuses its filesystem-safe
//! [`slugify`](crate::library::slugify) and [`LibraryError`](crate::library::LibraryError)
//! — same idioms, a different payload scope ([`crate::persist::Payload::BodyAsset`]).
//!
//! The file identity is the slug of the asset's display name; the asset's own
//! fields (including its stable `id`) are written and read back unchanged. The
//! pure pieces (round-trip via the existing versioned format, discovery by
//! scanning) are unit-testable without any rendering.

use crate::body_asset::BodyAsset;
use crate::body_ref::BodyRef;
use crate::library::{slugify, LibraryError};
use crate::persist::{FormatError, Payload, SavedDocument};
use std::path::{Path, PathBuf};

/// On-disk extension for a saved body-asset document.
const BODY_EXT: &str = "json";
/// Slug used when a name reduces to nothing slug-worthy (all punctuation/empty).
const FALLBACK_SLUG: &str = "body";

/// A saved body asset discovered in the library directory: its display name (from
/// the document), its slug (the file stem / identity), and the file path.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyEntry {
    /// Human-facing name read from the document's [`BodyAsset`].
    pub name: String,
    /// The file stem — the slug that identifies this save slot.
    pub slug: String,
    /// Path to the document file.
    pub path: PathBuf,
}

/// The full path a body asset slugged `slug` saves to within `dir`.
fn body_path(dir: &Path, slug: &str) -> PathBuf {
    dir.join(format!("{slug}.{BODY_EXT}"))
}

/// Saves `asset` into `dir`, creating the directory if needed. The file is named by
/// the slug of the asset's display name, so re-saving an asset with the same name
/// updates that one slot and never clobbers an asset under a different slug. The
/// asset is written unchanged (its own `id` is preserved). Returns the written path.
/// A name with no slug-worthy characters falls back to [`FALLBACK_SLUG`].
pub fn save_body(dir: &Path, asset: &BodyAsset) -> Result<PathBuf, LibraryError> {
    let mut slug = slugify(&asset.name);
    if slug.is_empty() {
        slug = FALLBACK_SLUG.to_string();
    }
    std::fs::create_dir_all(dir).map_err(|e| LibraryError::Io(e.to_string()))?;
    let path = body_path(dir, &slug);
    let json = SavedDocument::new(Payload::BodyAsset(asset.clone())).to_json()?;
    std::fs::write(&path, json).map_err(|e| LibraryError::Io(e.to_string()))?;
    Ok(path)
}

/// Saves a body catalog **ref** into `dir` (WI 891): the recipe+seed spelling
/// that regenerates on load instead of snapshotting. Same slot semantics as
/// [`save_body`] — the file is named by the slug of the ref's display name,
/// so a ref and a snapshot of the same name share one slot deliberately (one
/// name, one body, whichever spelling was saved last).
pub fn save_body_ref(dir: &Path, body_ref: &BodyRef) -> Result<PathBuf, LibraryError> {
    let mut slug = slugify(&body_ref.name);
    if slug.is_empty() {
        slug = FALLBACK_SLUG.to_string();
    }
    std::fs::create_dir_all(dir).map_err(|e| LibraryError::Io(e.to_string()))?;
    let path = body_path(dir, &slug);
    let json = SavedDocument::new(Payload::BodyRef(body_ref.clone())).to_json()?;
    std::fs::write(&path, json).map_err(|e| LibraryError::Io(e.to_string()))?;
    Ok(path)
}

/// Reads a saved body document from `path` and returns its asset. A snapshot
/// document yields its asset unchanged; a **ref** document (WI 891)
/// regenerates through resolve/derive and is digest-verified — an
/// unresolvable source, moved output version, or digest mismatch surfaces
/// typed as [`LibraryError::BodyRef`].
pub fn load_body(path: &Path) -> Result<BodyAsset, LibraryError> {
    let bytes = std::fs::read_to_string(path).map_err(|e| LibraryError::Io(e.to_string()))?;
    body_from_document(&bytes)
}

/// Pure decode counterpart to [`load_body`]: parses a document string and extracts
/// the body asset (resolving a ref), mapping any other scope (craft/world) to a
/// format error.
pub fn body_from_document(json: &str) -> Result<BodyAsset, LibraryError> {
    match SavedDocument::from_json(json)?.payload {
        Payload::BodyAsset(a) => Ok(a),
        Payload::BodyRef(r) => r.resolve().map_err(LibraryError::BodyRef),
        _ => Err(LibraryError::Format(FormatError::Malformed(
            "expected a body-asset document, found another scope".to_string(),
        ))),
    }
}

/// Enumerates the saved body assets in `dir`, sorted by display name
/// (case-insensitive). A missing directory yields an empty list. Files that are
/// unreadable, malformed, or not body-asset scope are skipped — discovery never
/// aborts on one bad file. Only `*.json` entries are considered.
pub fn list_bodies(dir: &Path) -> Vec<BodyEntry> {
    let read = match std::fs::read_dir(dir) {
        Ok(r) => r,
        Err(_) => return Vec::new(),
    };
    let mut entries: Vec<BodyEntry> = Vec::new();
    for dent in read.flatten() {
        let path = dent.path();
        if path.extension().and_then(|e| e.to_str()) != Some(BODY_EXT) {
            continue;
        }
        let slug = match path.file_stem().and_then(|s| s.to_str()) {
            Some(s) => s.to_string(),
            None => continue,
        };
        let name = match std::fs::read_to_string(&path) {
            Ok(bytes) => match SavedDocument::from_json(&bytes) {
                Ok(doc) => match doc.payload {
                    Payload::BodyAsset(a) => a.name,
                    // A ref lists by its recorded name — discovery must not
                    // pay (or fail on) a resolve; `load_body` verifies.
                    Payload::BodyRef(r) => r.name,
                    _ => continue, // wrong scope (craft/world) — skip
                },
                Err(_) => continue,
            },
            Err(_) => continue,
        };
        entries.push(BodyEntry { name, slug, path });
    }
    entries.sort_by(|a, b| {
        a.name
            .to_lowercase()
            .cmp(&b.name.to_lowercase())
            .then_with(|| a.slug.cmp(&b.slug))
    });
    entries
}

#[cfg(test)]
mod tests;
