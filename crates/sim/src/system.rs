//! Star-system composition (WI 761).
//!
//! A [`System`] is the **data** description of a world: a named set of
//! [`BodyAsset`](crate::body_asset::BodyAsset) *references* (by id), each given a
//! **placement** (root, or orbiting a parent on a conic). It compiles into the
//! runtime [`Universe`](crate::universe::Universe) body tree.
//!
//! This realizes the asset ⊕ placement split: the *asset* is the reusable,
//! intrinsic body (WI 760); the *placement* is where it sits in a particular
//! system. The same asset dropped into two systems orbits differently, and a
//! world becomes pure data ("scenario is pure data") rather than inline code.
//!
//! [`System::compile`] resolves each entry's asset (for `mu`/`radius`), wires the
//! parent/orbit tree, and lets [`Body::child`](crate::universe::Body::child)
//! derive each sphere-of-influence by the existing patched-conic formula. It
//! **validates** the system first (exactly one root, no duplicate/unknown frames,
//! no unknown assets, every body reachable from the root — so a cyclic parent
//! graph cannot make the compiled `Universe` recurse forever). Headless, pure.

use crate::body_asset::BodyAsset;
use crate::frame::FrameId;
use crate::orbit::Orbit;
use crate::universe::{Body, Universe};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Where a body sits in a system: at the root, or orbiting a parent body.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Placement {
    /// The system root — no parent, infinite sphere of influence.
    Root,
    /// Orbiting `parent` on `orbit` (a conic expressed in the parent's frame).
    Orbiting {
        /// The parent body's frame.
        parent: FrameId,
        /// The conic about the parent.
        orbit: Orbit,
    },
}

/// One body in a system: a frame identity, the asset it is an instance of (by id),
/// and its placement.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SystemBody {
    /// This body's frame in the compiled universe.
    pub frame: FrameId,
    /// The id of the [`BodyAsset`] this body is an instance of.
    pub asset_id: String,
    /// Where the body sits (root or orbiting).
    pub placement: Placement,
}

/// A star system's stellar primary (WI 944, universe-gen slice 2): a
/// reference to a `Star`-kind content record (by record id) plus the
/// multiplicity record — the system's stellar companions, each stored as an
/// **entity** from day one (design review N1). Optional on [`System`]
/// (serde-defaulted absent), so every pre-944 document loads unchanged and a
/// primary-less system compiles exactly as before.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StellarPrimary {
    /// The `Star` record id in the composed content catalog. Resolved (and
    /// kind-checked, loudly) at placed compile ([`crate::placed`]).
    pub star: String,
    /// Stellar companions — **dormant data** this slice: validated, persisted,
    /// round-tripped, but contributing no flux, no placement, and no
    /// rendering. The local companion's absence from the sky is a deliberate
    /// not-yet (N1), not an oversight.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub companions: Vec<StellarCompanion>,
}

/// One stellar companion (WI 944, review N1): an **entity** — a star recipe
/// reference plus orbital elements — never a bare count. Storing the orbit in
/// the system's one conic spelling ([`Orbit`]) means a later promotion of a
/// companion to a real placement is a *move*, not a schema migration.
///
/// The elements are dormant: nothing consumes them this slice. On a dormant
/// companion record `Orbit.mu` means the gravitational parameter of the
/// **pair's primary** (the body the companion orbits — here the system
/// primary), carried so the elements are self-evaluating when promoted; and
/// the conic is planar (2-D, the `Orbit` type's `DVec2` state plane), so a
/// companion inherits that planarity until the engine grows 3-D conics.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StellarCompanion {
    /// The companion's `Star` record id (validated against the catalog at
    /// placed compile — loud typed refusal for unknown/non-star references).
    pub star: String,
    /// The companion's conic about the primary, in authored elements.
    pub orbit: Orbit,
}

/// A star system: a named set of body placements that compiles to a [`Universe`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct System {
    /// Stable identifier.
    pub id: String,
    /// Human-facing display name.
    pub name: String,
    /// The bodies and their placements. Exactly one must be a [`Placement::Root`].
    pub bodies: Vec<SystemBody>,
    /// The stellar primary + multiplicity record (WI 944). `None` — absent
    /// from the serialized document (`skip_serializing_if`, the persist.rs
    /// Option-member precedent, so a legacy document loaded and re-saved
    /// stays byte-identical) — means a star-less system: compiles exactly as
    /// before, no placed-body views. Additive per the persist additive-member
    /// rule: `persist::FORMAT_VERSION` unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub primary: Option<StellarPrimary>,
}

/// Why a [`System`] failed to compile. Typed and non-panicking, so foreign or
/// malformed system data is rejected cleanly at the boundary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CompileError {
    /// A body references an asset id absent from the provided assets.
    UnknownAsset(String),
    /// An orbiting body names a parent frame that is not a body in the system.
    UnknownParent(FrameId),
    /// Two bodies share the same frame.
    DuplicateFrame(FrameId),
    /// No body is the root.
    NoRoot,
    /// More than one body is the root.
    MultipleRoots,
    /// A body cannot reach the root by following parents (a disconnected body or a
    /// parent cycle).
    Unreachable(FrameId),
}

impl std::fmt::Display for CompileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CompileError::UnknownAsset(id) => write!(f, "unknown asset id: {id}"),
            CompileError::UnknownParent(FrameId(n)) => write!(f, "unknown parent frame: {n}"),
            CompileError::DuplicateFrame(FrameId(n)) => write!(f, "duplicate frame: {n}"),
            CompileError::NoRoot => write!(f, "system has no root body"),
            CompileError::MultipleRoots => write!(f, "system has more than one root body"),
            CompileError::Unreachable(FrameId(n)) => {
                write!(f, "body {n} cannot reach the root (disconnected or cyclic)")
            }
        }
    }
}

impl std::error::Error for CompileError {}

impl System {
    /// A one-body system whose single root references `asset_id`, placed at
    /// [`FrameId::CENTRAL_BODY`] — the data expression of today's implicit single
    /// central body, and the seed a scene or the generator (WI 762) starts from.
    pub fn single_body(
        id: impl Into<String>,
        name: impl Into<String>,
        asset_id: impl Into<String>,
    ) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            bodies: vec![SystemBody {
                frame: FrameId::CENTRAL_BODY,
                asset_id: asset_id.into(),
                placement: Placement::Root,
            }],
            primary: None,
        }
    }

    /// Compiles this system into a [`Universe`], resolving each body's asset from
    /// `assets` (by id) for its `mu`/`radius`. Validates the system first; a
    /// [`CompileError`] is returned (never a panic or a non-terminating tree) for
    /// an unknown asset/parent, a duplicate frame, not-exactly-one root, or a body
    /// unreachable from the root.
    pub fn compile(&self, assets: &[BodyAsset]) -> Result<Universe, CompileError> {
        // Index bodies by frame, rejecting duplicates.
        let mut by_frame: HashMap<FrameId, &SystemBody> = HashMap::with_capacity(self.bodies.len());
        for b in &self.bodies {
            if by_frame.insert(b.frame, b).is_some() {
                return Err(CompileError::DuplicateFrame(b.frame));
            }
        }

        // Exactly one root.
        let roots = self
            .bodies
            .iter()
            .filter(|b| matches!(b.placement, Placement::Root))
            .count();
        match roots {
            0 => return Err(CompileError::NoRoot),
            1 => {}
            _ => return Err(CompileError::MultipleRoots),
        }

        // Every body reaches the root by following parents within `len` steps
        // (else a parent is unknown, or the chain is cyclic/disconnected). This
        // also validates that each named parent is a real body.
        for b in &self.bodies {
            let mut cur = b;
            for _ in 0..=self.bodies.len() {
                match cur.placement {
                    Placement::Root => break,
                    Placement::Orbiting { parent, .. } => {
                        cur = by_frame
                            .get(&parent)
                            .ok_or(CompileError::UnknownParent(parent))?;
                    }
                }
            }
            // If we never hit a root within the bound, the chain is cyclic.
            if !matches!(cur.placement, Placement::Root) {
                return Err(CompileError::Unreachable(b.frame));
            }
        }

        // Resolve assets and build the tree.
        let mu_of = |asset_id: &str| -> Result<f64, CompileError> {
            find_asset(assets, asset_id)
                .map(|a| a.mu)
                .ok_or_else(|| CompileError::UnknownAsset(asset_id.to_string()))
        };
        let mut universe = Universe::new();
        for b in &self.bodies {
            let asset = find_asset(assets, &b.asset_id)
                .ok_or(CompileError::UnknownAsset(b.asset_id.clone()))?;
            let cb = asset.central_body();
            let body = match b.placement {
                Placement::Root => Body::root(b.frame, cb.mu, cb.radius),
                Placement::Orbiting { parent, orbit } => {
                    // Parent existence is guaranteed by the reachability pass; its
                    // asset supplies the μ the SOI formula needs.
                    let parent_body = by_frame[&parent];
                    let parent_mu = mu_of(&parent_body.asset_id)?;
                    Body::child(b.frame, cb.mu, cb.radius, parent, parent_mu, orbit)
                }
            };
            universe = universe.with_body(body);
        }
        Ok(universe)
    }
}

/// Finds a body asset by its `id` within `assets`.
fn find_asset<'a>(assets: &'a [BodyAsset], id: &str) -> Option<&'a BodyAsset> {
    assets.iter().find(|a| a.id == id)
}

#[cfg(test)]
mod tests;
