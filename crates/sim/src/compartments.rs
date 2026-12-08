//! Airtight compartments: the voxel model's fourth role (WI 519).
//!
//! A craft is hollow structure — solid voxels are walls/hull; the empty cells
//! they enclose are air space. A **compartment** is a connected component of
//! *enclosed* empty cells: the empty space the exterior cannot reach. Derived by
//! flood-fill over the lattice, the substrate for decompression/flooding (WI 520).
//!
//! Mechanism: expand the craft's bounding box by one cell; the empty cells on
//! that border are the exterior. Flood the exterior inward through empty cells
//! (open doors are passable; solid voxels and **closed** doors are barriers). The
//! empty cells the exterior cannot reach are enclosed; their face-connected
//! components are the sealed compartments. A solid block has none; a hollow shell
//! has one; an internal wall makes two; an open door in that wall merges them; a
//! hull breach lets the exterior in and removes that compartment from the set.
//!
//! [`CompartmentCache`] holds the set and recomputes **only** when marked dirty
//! (a build/break/door-toggle event), never per frame.

use crate::voxel::VoxelCraft;
use glam::IVec3;
use std::collections::{HashMap, HashSet};

/// One sealed interior volume: its enclosed empty cells and their total volume.
#[derive(Clone, Debug, PartialEq)]
pub struct Compartment {
    /// The enclosed empty cells making up this compartment.
    pub cells: Vec<IVec3>,
    /// Enclosed volume, m³ (`cells.len() × cell_volume`).
    pub volume: f64,
}

/// The set of sealed compartments of a craft.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CompartmentSet {
    /// The sealed compartments (vented/exterior space is not included).
    pub compartments: Vec<Compartment>,
}

impl CompartmentSet {
    /// Number of sealed compartments.
    pub fn count(&self) -> usize {
        self.compartments.len()
    }

    /// Total sealed volume, m³.
    pub fn total_volume(&self) -> f64 {
        self.compartments.iter().map(|c| c.volume).sum()
    }
}

/// The six face-neighbour offsets.
const NEIGHBOURS: [IVec3; 6] = [
    IVec3::new(1, 0, 0),
    IVec3::new(-1, 0, 0),
    IVec3::new(0, 1, 0),
    IVec3::new(0, -1, 0),
    IVec3::new(0, 0, 1),
    IVec3::new(0, 0, -1),
];

/// The air remainders of a craft's shaped **voxel** cells (`1 − form volume`,
/// omitting zero-air forms): the extra nodes the compartment fill walks. Keyed
/// off voxels, so an orphan shape entry (or one on a door cell) contributes
/// nothing.
fn shaped_air_fractions(craft: &VoxelCraft) -> HashMap<IVec3, f64> {
    let mut out = HashMap::new();
    for v in &craft.voxels {
        if let Some(s) = craft.shape_at(v.cell) {
            let air = 1.0 - crate::shape::constants(s.form).volume;
            // Geometric epsilon, not `> 0.0`: derived volumes are float folds
            // (the cube's is 6 × 1/6 ≈ 1 − 1e-16), and a remainder below any
            // physical size must not mint a degenerate air node — surfaced by
            // WI 836's cube shells, the first producer of `Cube` shape records.
            if air > 1e-9 {
                out.insert(v.cell, air);
            }
        }
    }
    out
}

/// The exterior flood-fill shared by compartment derivation and the WI 827 aero
/// **sealed envelope**: the expanded structure bounding box (`lo..=hi`, border all
/// air by construction) and the air cells the exterior can reach through it,
/// crossing a boundary only where **the** per-face coverage predicate
/// ([`VoxelCraft::boundary_sealed`], WI 824/832) says it is not sealed. `solid`
/// is the caller's barrier set (compartments: voxels + *closed* doors; the aero
/// envelope: voxels + *all* doors). **Nodes are cells with any air fraction**
/// (WI 832 → 834, one semantics for both consumers): an unoccupied cell is all
/// air; a shaped solid cell is walkable through its form's remainder
/// (`shaped_air`, keyed off voxels); the WI 832 `NodeMode` staging seam is gone.
struct ExteriorFill {
    /// Expanded bounding-box minimum (inclusive).
    lo: IVec3,
    /// Expanded bounding-box maximum (inclusive).
    hi: IVec3,
    /// The exterior-reachable air cells within the box.
    exterior: HashSet<IVec3>,
}

fn exterior_fill(
    craft: &VoxelCraft,
    solid: &HashSet<IVec3>,
    shaped_air: &HashMap<IVec3, f64>,
) -> ExteriorFill {
    // Bounding box of the structure — solids and paneled boundaries (a craft can
    // be all plates, WI 824) — expanded by one cell so the border is all
    // exterior air.
    let (mut lo, mut hi) = (IVec3::MAX, IVec3::MIN);
    for &c in solid {
        lo = lo.min(c);
        hi = hi.max(c);
    }
    for p in &craft.face_panels {
        lo = lo.min(p.cell);
        hi = hi.max(p.cell + p.axis.unit());
    }
    lo -= IVec3::ONE;
    hi += IVec3::ONE;

    let in_bbox = |c: IVec3| {
        c.x >= lo.x && c.x <= hi.x && c.y >= lo.y && c.y <= hi.y && c.z >= lo.z && c.z <= hi.z
    };
    let is_air = |c: IVec3| {
        in_bbox(c) && (!solid.contains(&c) || shaped_air.get(&c).is_some_and(|f| *f > 0.0))
    };

    // Flood the exterior from the expanded-bbox border (all air there is outside
    // the hull) inward through air cells.
    let mut exterior: HashSet<IVec3> = HashSet::new();
    let mut stack: Vec<IVec3> = Vec::new();
    for x in lo.x..=hi.x {
        for y in lo.y..=hi.y {
            for z in lo.z..=hi.z {
                let c = IVec3::new(x, y, z);
                let on_border =
                    x == lo.x || x == hi.x || y == lo.y || y == hi.y || z == lo.z || z == hi.z;
                if on_border && is_air(c) && exterior.insert(c) {
                    stack.push(c);
                }
            }
        }
    }
    while let Some(c) = stack.pop() {
        for off in NEIGHBOURS {
            let n = c + off;
            if is_air(n) && !craft.boundary_sealed(solid, c, off) && exterior.insert(n) {
                stack.push(n);
            }
        }
    }
    ExteriorFill { lo, hi, exterior }
}

/// The **sealed envelope as per-cell presented fractions** (WI 827 → 834, design
/// review R2): what each cell presents to the flow — the aero cross-section input.
/// A cell the exterior flood-fill cannot reach presents **1** (occupied structure,
/// or enclosed air the flow must go around — including a shaped cell whose air
/// remainder is sealed inside: it *counts fully*). A **shaped solid cell whose
/// remainder the exterior reached** presents only its form's **solid volume
/// fraction** (an exterior-facing wedge presents its solid half). Exterior-reached
/// air presents nothing and is absent from the map. Derived on demand from the
/// same fill machinery compartments use — one flood, one node semantics, so the
/// envelope and the compartment model cannot disagree about what is enclosed.
///
/// **Doors are structure for aero**: every door cell is a barrier presenting 1
/// *regardless of open state* (and never carries a shape fraction — shapes key
/// off voxels), so the area curve is a build-time property — an open hatch does
/// not delete the fuselage's cross-section. (Compartments keep their open/closed
/// door semantics; only the aero input treats doors as fixed.)
pub fn envelope_fractions(craft: &VoxelCraft) -> HashMap<IVec3, f64> {
    let mut solid: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    for d in &craft.doors {
        solid.insert(d.cell);
    }
    if solid.is_empty() && craft.face_panels.is_empty() {
        return HashMap::new();
    }
    let shaped_air = shaped_air_fractions(craft);
    let fill = exterior_fill(craft, &solid, &shaped_air);
    let mut envelope = HashMap::new();
    for x in fill.lo.x..=fill.hi.x {
        for y in fill.lo.y..=fill.hi.y {
            for z in fill.lo.z..=fill.hi.z {
                let c = IVec3::new(x, y, z);
                if fill.exterior.contains(&c) {
                    // Exterior-reached: a shaped solid still presents its solid
                    // fraction; reached air presents nothing.
                    if solid.contains(&c) {
                        let air = shaped_air.get(&c).copied().unwrap_or(0.0);
                        envelope.insert(c, 1.0 - air);
                    }
                } else {
                    // Unreached: structure or enclosed air — presents fully
                    // (the R2 enclosed-remainder term collapses to 1 here).
                    envelope.insert(c, 1.0);
                }
            }
        }
    }
    envelope
}

/// Compute the sealed compartments of `craft` given its current door states.
/// Pure and deterministic. Passability between air cells is decided by **the**
/// per-face coverage predicate ([`VoxelCraft::boundary_sealed`], WI 824/832) —
/// solid occupancy (voxels + closed doors), face panels, and shaped-cell
/// coverage all seal through it; no other seal logic exists here. **Nodes are
/// cells with any air fraction** (WI 832): an empty cell is all air, a shaped
/// solid cell carries its form's remainder (per R1, one region reaching every
/// open face), so air flows *through* a wedge cell where its faces are open,
/// and a compartment's volume sums its members' air fractions.
pub fn compartments(craft: &VoxelCraft) -> CompartmentSet {
    // Solid (air barrier) cells: structural voxels plus closed doors.
    let mut solid: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    for d in &craft.doors {
        if !d.open {
            solid.insert(d.cell);
        }
    }
    if solid.is_empty() && craft.face_panels.is_empty() {
        return CompartmentSet::default();
    }

    let shaped_air = shaped_air_fractions(craft);
    let fill = exterior_fill(craft, &solid, &shaped_air);
    let (lo, hi) = (fill.lo, fill.hi);
    let exterior = &fill.exterior;
    let air_fraction = |c: IVec3| -> f64 {
        if !solid.contains(&c) {
            1.0
        } else {
            shaped_air.get(&c).copied().unwrap_or(0.0)
        }
    };

    // Interior air = air-carrying cells the exterior never reached. Collect in
    // a sorted order for deterministic component numbering.
    let mut interior: Vec<IVec3> = Vec::new();
    for x in lo.x..=hi.x {
        for y in lo.y..=hi.y {
            for z in lo.z..=hi.z {
                let c = IVec3::new(x, y, z);
                if air_fraction(c) > 0.0 && !exterior.contains(&c) {
                    interior.push(c);
                }
            }
        }
    }
    let interior_set: HashSet<IVec3> = interior.iter().copied().collect();

    // Face-connected components of the interior air = the compartments.
    let cell_volume = craft.cell_volume();
    let mut seen: HashSet<IVec3> = HashSet::new();
    let mut compartments = Vec::new();
    for &seed in &interior {
        if seen.contains(&seed) {
            continue;
        }
        let mut cells = Vec::new();
        let mut volume = 0.0;
        let mut stack = vec![seed];
        seen.insert(seed);
        while let Some(c) = stack.pop() {
            cells.push(c);
            volume += air_fraction(c) * cell_volume;
            for off in NEIGHBOURS {
                let n = c + off;
                if interior_set.contains(&n)
                    && !craft.boundary_sealed(&solid, c, off)
                    && seen.insert(n)
                {
                    stack.push(n);
                }
            }
        }
        compartments.push(Compartment { cells, volume });
    }

    CompartmentSet { compartments }
}

/// A cached compartment set that recomputes **only** when marked dirty — the
/// design's "recomputed only on structural-change events, not per frame". Mark it
/// dirty on build/break/door-toggle; `get` recomputes lazily, otherwise reuses.
#[derive(Clone, Debug)]
pub struct CompartmentCache {
    set: CompartmentSet,
    dirty: bool,
    recomputes: u64,
}

impl CompartmentCache {
    /// Build the cache, computing the set once.
    pub fn new(craft: &VoxelCraft) -> Self {
        Self {
            set: compartments(craft),
            dirty: false,
            recomputes: 1,
        }
    }

    /// Signal a structural change; the next [`get`](Self::get) will recompute.
    pub fn mark_dirty(&mut self) {
        self.dirty = true;
    }

    /// The current compartment set, recomputing first iff a structural change was
    /// signalled since the last computation.
    pub fn get(&mut self, craft: &VoxelCraft) -> &CompartmentSet {
        if self.dirty {
            self.set = compartments(craft);
            self.dirty = false;
            self.recomputes += 1;
        }
        &self.set
    }

    /// How many times the set has been (re)computed — for verifying that reuse,
    /// not recomputation, happens when nothing changed.
    pub fn recomputes(&self) -> u64 {
        self.recomputes
    }
}

#[cfg(test)]
mod tests;
