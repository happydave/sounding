//! The canonical bodies (WI 884): the embedded recipe pack and its accessors.

use super::catalog::{Catalog, Record};
use crate::body_asset::BodyAsset;
use crate::bodygen::{Archetype, ArchetypeBands};
use std::sync::OnceLock;

/// The canonical bodies pack, embedded at compile time (WI 884): the single
/// authored source of the canonical fixed bodies (`earthlike`,
/// `earthlike-ice-age`) and the archetype band records (`moon`, `rocky`,
/// `ocean`). `BodyAsset::earthlike`/`earthlike_ice_age` and `bodygen::generate`
/// resolve from here — the hardcoded constructor assemblies and generator band
/// literals they replaced are gone.
const CANONICAL_BODIES_RON: &str = include_str!("../../content/bodies.ron");

/// The embedded canonical catalog, resolved once (WI 896: the `sounding
/// check` default input — the same parse-once catalog `generate`/constructor
/// paths read).
pub fn embedded_catalog() -> &'static Catalog {
    canonical_catalog()
}

/// The embedded canonical pack's RON source (WI 896): `sounding check
/// --pack` compositions prepend it so external packs can parent from the
/// canonical bases (`rocky`, `earthlike`, ...) they tune.
pub fn embedded_pack_source() -> &'static str {
    CANONICAL_BODIES_RON
}

/// The resolved canonical-bodies catalog, parsed once per process. The embedded
/// pack is a compile-time asset gated by a unit test, so the `expect`s here are
/// build-integrity assertions, never reachable input failures.
fn canonical_catalog() -> &'static Catalog {
    static CATALOG: OnceLock<Catalog> = OnceLock::new();
    CATALOG.get_or_init(|| {
        Catalog::from_ron_str(CANONICAL_BODIES_RON)
            .expect("embedded canonical bodies pack (crates/sim/content/bodies.ron) must resolve")
    })
}

/// Resolve a canonical body by record id from the embedded pack (WI 884).
/// Panics if the id is absent or not a body recipe — a build-integrity error
/// (the embedded pack is fixed at compile time and covered by a unit test).
pub(crate) fn canonical_body(id: &str) -> BodyAsset {
    let entry = canonical_catalog()
        .get(id)
        .unwrap_or_else(|| panic!("canonical body `{id}` missing from the embedded bodies pack"));
    match &entry.record {
        Record::BodyRecipe(r) => r.body.clone(),
        other => panic!("canonical record `{id}` is not a body recipe: {other:?}"),
    }
}

/// Non-panicking sibling of [`canonical_body`] for **persisted input** (WI 891):
/// a saved catalog ref names a recipe id this build may simply not have, which
/// is a load error to report, never a build-integrity panic. `None` when the id
/// is absent from the embedded pack or is not a body recipe.
pub(crate) fn try_canonical_body(id: &str) -> Option<BodyAsset> {
    match &canonical_catalog().get(id)?.record {
        Record::BodyRecipe(r) => Some(r.body.clone()),
        _ => None,
    }
}

/// The embedded canonical pack's identity — `(pack id, pack version)` — for
/// recording provenance into persisted catalog refs (WI 891). The embedded
/// pack is exactly one pack by construction; covered by the build-integrity
/// tests over `canonical_catalog`.
pub(crate) fn canonical_pack_identity() -> (String, String) {
    canonical_catalog()
        .packs
        .first()
        .cloned()
        .expect("embedded canonical bodies pack records its identity")
}

/// The ladder-resolved parameter bands of the canonical archetype record for
/// `archetype` (record id = its slug), from the embedded pack (WI 884). Drives
/// [`crate::bodygen::generate`]. Same build-integrity panic contract as
/// [`canonical_body`].
pub(crate) fn canonical_bands(archetype: Archetype) -> ArchetypeBands {
    let id = archetype.slug();
    let entry = canonical_catalog().get(id).unwrap_or_else(|| {
        panic!("canonical archetype `{id}` missing from the embedded bodies pack")
    });
    match &entry.record {
        Record::BodyRecipe(r) => r
            .bands
            .unwrap_or_else(|| panic!("canonical archetype `{id}` retains no bands (not shaped?)")),
        other => panic!("canonical record `{id}` is not a body recipe: {other:?}"),
    }
}
