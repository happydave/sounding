//! Voxel-craft surface meshing (WI 582/583): turn a [`VoxelCraft`] lattice into
//! **engine-agnostic** triangle-mesh data so the windowed app can render the craft's
//! real geometry instead of a placeholder.
//!
//! Headless and rendering-free: this module emits plain `Vec`s of positions, normals,
//! texture coordinates, and indices — no Bevy render types — so the meshing algorithms
//! are unit-tested without a display, and the app owns the thin conversion to its mesh
//! type (+ tangents + material). Two skins share one exposed-face determination:
//! - **Blocky** ([`blocky_mesh`], WI 582) — a quad per exposed cell face (Stormworks
//!   style).
//! - **Greedy hull** (WI 583) — coplanar exposed faces merged into panels.
//!
//! The shared rule: a cell face portion is **culled** only where the neighbouring
//! coverage fully mates against it (WI 833 — for a craft with no shaped cells this is
//! exactly the original rule: a face shared with another occupied cell is hidden).
//! **Shaped cells** (WI 831/833) emit their oriented catalog form mesh instead of cube
//! faces — the same canonical polyhedron that derived their physics — with face-plane
//! triangles culled per that rule and oblique triangles always emitted (over-emission
//! before optimization, per the design). The greedy skin treats shaped cells as
//! unmergeable islands; unshaped cells keep merging among themselves.

use crate::shape::{self, FaceMask, ShapedCell, MASK_EMPTY, MASK_FULL};
use crate::voxel::{Material, VoxelCraft};
use glam::{DVec3, IVec3};
use std::collections::{HashMap, HashSet};

/// Engine-agnostic triangle-mesh data for one skin of a craft. Parallel
/// `positions`/`normals`/`uvs` (one entry per vertex) plus a triangle-`indices` list.
/// The app converts this into its own mesh type and generates a tangent basis.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SkinMesh {
    /// Vertex positions in the craft's local frame, metres (cell coordinates × cell size).
    pub positions: Vec<[f32; 3]>,
    /// Per-vertex outward normals (flat per face for the blocky skin).
    pub normals: Vec<[f32; 3]>,
    /// Per-vertex texture coordinates.
    pub uvs: Vec<[f32; 2]>,
    /// Triangle indices into the vertex arrays (CCW front faces).
    pub indices: Vec<u32>,
}

impl SkinMesh {
    /// Number of triangles.
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Number of emitted quad faces (each face is two triangles / four vertices).
    pub fn face_count(&self) -> usize {
        self.positions.len() / 4
    }
}

/// The six axis-aligned cube faces: outward integer normal + the four corner offsets
/// (in `{0,1}³`) wound **counter-clockwise as seen from outside**, so the default
/// back-face culling shows them from the exterior. Winding verified per face by
/// cross-product (`(c1−c0)×(c2−c0)` equals the listed normal).
const FACES: [([i32; 3], [[i32; 3]; 4]); 6] = [
    ([1, 0, 0], [[1, 0, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1]]),
    ([-1, 0, 0], [[0, 0, 1], [0, 1, 1], [0, 1, 0], [0, 0, 0]]),
    ([0, 1, 0], [[0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]]),
    ([0, -1, 0], [[0, 0, 1], [0, 0, 0], [1, 0, 0], [1, 0, 1]]),
    ([0, 0, 1], [[1, 0, 1], [1, 1, 1], [0, 1, 1], [0, 0, 1]]),
    ([0, 0, -1], [[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]]),
];

/// The unit-square texture coordinates for a face's four corners, matching `FACES`
/// corner order.
const FACE_UVS: [[f32; 2]; 4] = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];

/// The set of occupied structural cells (devices are not surfaced here; WI 582).
fn occupied_cells(craft: &VoxelCraft) -> HashSet<IVec3> {
    craft.voxels.iter().map(|v| v.cell).collect()
}

/// The coverage mask a neighbouring cell presents back across a boundary (WI 833):
/// empty when unoccupied, full when an unshaped solid, its form's oriented face mask
/// when shaped. `face` is the neighbour's own face index toward the boundary
/// (the `[x0, x1, y0, y1, z0, z1]` order shared with `boundary_sealed`).
fn neighbour_mask(
    craft: &VoxelCraft,
    occupied: &HashSet<IVec3>,
    cell: IVec3,
    face: usize,
) -> FaceMask {
    if !occupied.contains(&cell) {
        return MASK_EMPTY;
    }
    match craft.shape_at(cell) {
        Some(s) => shape::face_masks(s.form, s.orientation)[face],
        None => MASK_FULL,
    }
}

/// `a ⊆ b` on coverage masks: every covered sample of `a` is covered by `b`.
fn mask_subset(a: &FaceMask, b: &FaceMask) -> bool {
    (0..4).all(|w| a[w] & !b[w] == 0)
}

/// Vertex-position tolerance for face-plane membership of oriented form triangles.
const FACE_EPS: f64 = 1e-9;

/// The unit-cube face (in `[x0, x1, y0, y1, z0, z1]` order) a triangle lies wholly
/// in, if any — oblique triangles (hypotenuses) return `None`.
fn face_plane_of(a: DVec3, b: DVec3, c: DVec3) -> Option<usize> {
    for (face, axis, side) in [
        (0usize, 0usize, 0.0),
        (1, 0, 1.0),
        (2, 1, 0.0),
        (3, 1, 1.0),
        (4, 2, 0.0),
        (5, 2, 1.0),
    ] {
        if (a[axis] - side).abs() < FACE_EPS
            && (b[axis] - side).abs() < FACE_EPS
            && (c[axis] - side).abs() < FACE_EPS
        {
            return Some(face);
        }
    }
    None
}

/// Emit one shaped cell's oriented form mesh (WI 833): triangles from the canonical
/// catalog mesh rotated about the cell centre, translated to the cell, scaled by the
/// cell size. Face-plane triangles are culled only when the cell's own coverage on
/// that face is a subset of the neighbour's opposing coverage (fully mated); oblique
/// triangles always emit. Flat per-triangle normals from the (rotation-preserved)
/// winding; planar-projection UVs in the two tangent axes of the normal's dominant
/// axis (the blocky unit-square-per-cell convention), so tangent generation stays
/// valid downstream.
fn emit_form_cell(
    craft: &VoxelCraft,
    occupied: &HashSet<IVec3>,
    sc: &ShapedCell,
    mesh: &mut SkinMesh,
) {
    let s = craft.cell_size as f32;
    let fm = shape::form_mesh(sc.form);
    let r = shape::rotations()[sc.orientation as usize];
    let oriented: Vec<DVec3> = fm
        .vertices
        .iter()
        .map(|&p| r * (p - DVec3::splat(0.5)) + DVec3::splat(0.5))
        .collect();
    let own = shape::face_masks(sc.form, sc.orientation);
    // Per-face cull decision: own coverage fully mated by the neighbour's.
    let mut cull = [false; 6];
    for (face, c) in cull.iter_mut().enumerate() {
        let axis = face / 2;
        let positive = face % 2 == 1;
        let mut dir = IVec3::ZERO;
        dir[axis] = if positive { 1 } else { -1 };
        // The neighbour's face back toward this boundary.
        let nface = if positive { 2 * axis } else { 2 * axis + 1 };
        let n = neighbour_mask(craft, occupied, sc.cell + dir, nface);
        *c = own[face] != MASK_EMPTY && mask_subset(&own[face], &n);
    }
    for t in &fm.triangles {
        let (a, b, c) = (oriented[t[0]], oriented[t[1]], oriented[t[2]]);
        if let Some(face) = face_plane_of(a, b, c) {
            if cull[face] {
                continue;
            }
        }
        let n = (b - a).cross(c - a).normalize();
        // UV projection axes: the two tangents of the normal's dominant axis.
        let dominant = if n.x.abs() >= n.y.abs() && n.x.abs() >= n.z.abs() {
            0
        } else if n.y.abs() >= n.z.abs() {
            1
        } else {
            2
        };
        let (t1, t2) = match dominant {
            0 => (1, 2),
            1 => (0, 2),
            _ => (0, 1),
        };
        let base = mesh.positions.len() as u32;
        let nf = [n.x as f32, n.y as f32, n.z as f32];
        for p in [a, b, c] {
            mesh.positions.push([
                (sc.cell.x as f64 + p.x) as f32 * s,
                (sc.cell.y as f64 + p.y) as f32 * s,
                (sc.cell.z as f64 + p.z) as f32 * s,
            ]);
            mesh.normals.push(nf);
            mesh.uvs.push([p[t1] as f32, p[t2] as f32]);
        }
        mesh.indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
}

/// Build the **blocky** skin (WI 582): one textured cube per occupied cell, emitting only
/// the faces that border empty space. Each exposed face is an independent quad (four
/// vertices, two triangles) carrying the face's outward normal and unit-square texture
/// coordinates. Pure and deterministic.
pub fn blocky_mesh(craft: &VoxelCraft) -> SkinMesh {
    let occupied = occupied_cells(craft);
    let s = craft.cell_size as f32;
    let mut mesh = SkinMesh::default();
    // The exact pre-833 path when nothing is shaped (structural, not incidental).
    let shaped = !craft.shapes.is_empty();

    for v in &craft.voxels {
        let cell = v.cell;
        if shaped {
            if let Some(sc) = craft.shape_at(cell) {
                emit_form_cell(craft, &occupied, sc, &mut mesh);
                continue;
            }
        }
        for (normal, corners) in FACES.iter() {
            let n = IVec3::new(normal[0], normal[1], normal[2]);
            // Skip interior faces: a face fully mated by the neighbour is hidden
            // (for an unshaped craft: any occupied neighbour, the original rule).
            if shaped {
                let axis = if n.x != 0 {
                    0
                } else if n.y != 0 {
                    1
                } else {
                    2
                };
                let nface = if n[axis] > 0 { 2 * axis } else { 2 * axis + 1 };
                if neighbour_mask(craft, &occupied, cell + n, nface) == MASK_FULL {
                    continue;
                }
            } else if occupied.contains(&(cell + n)) {
                continue;
            }
            let base = mesh.positions.len() as u32;
            let nf = [normal[0] as f32, normal[1] as f32, normal[2] as f32];
            for (corner, uv) in corners.iter().zip(FACE_UVS.iter()) {
                mesh.positions.push([
                    (cell.x + corner[0]) as f32 * s,
                    (cell.y + corner[1]) as f32 * s,
                    (cell.z + corner[2]) as f32 * s,
                ]);
                mesh.normals.push(nf);
                mesh.uvs.push(*uv);
            }
            // Two triangles, CCW: (0,1,2) and (0,2,3).
            mesh.indices
                .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
    mesh
}

/// Integer cell component along axis `i` (0=x, 1=y, 2=z).
fn comp(c: IVec3, i: usize) -> i32 {
    [c.x, c.y, c.z][i]
}

/// In-plane axes `(u, v)` for face-normal axis `a`, chosen so `û × v̂ = â` (used to keep
/// merged-quad winding outward).
const INPLANE: [(usize, usize); 3] = [(1, 2), (2, 0), (0, 1)];

/// One face direction's geometry context: the normal axis `a`, its in-plane axes
/// `(ua, va)`, the face `sign` (±1), and the cell size `s`. Threaded through the greedy
/// merge so the inner functions stay within argument limits.
struct FaceAxis {
    a: usize,
    ua: usize,
    va: usize,
    sign: i32,
    s: f32,
}

/// Build the **greedy hull** skin (WI 583): the same exposed faces as [`blocky_mesh`],
/// but coplanar faces of like material are merged into maximal rectangles (per
/// face-direction and slab), with texture coordinates that **tile** across each rectangle
/// (a w×h-cell quad spans `[0,w]×[0,h]`). Far fewer vertices than blocky for large flat
/// surfaces; pure and deterministic.
pub fn greedy_mesh(craft: &VoxelCraft) -> SkinMesh {
    let occ: HashMap<IVec3, Material> = craft.voxels.iter().map(|v| (v.cell, v.material)).collect();
    let s = craft.cell_size as f32;
    let mut mesh = SkinMesh::default();
    // Shaped cells are unmergeable islands (WI 833): emit each as its oriented form
    // mesh and exclude it from the rectangle-merge layers below. Deterministic order
    // via the sorted shape store. Unshaped crafts skip all of this.
    let shaped = !craft.shapes.is_empty();
    let occupied: HashSet<IVec3> = if shaped {
        occ.keys().copied().collect()
    } else {
        HashSet::new()
    };
    if shaped {
        for sc in &craft.shapes {
            if occ.contains_key(&sc.cell) {
                emit_form_cell(craft, &occupied, sc, &mut mesh);
            }
        }
    }

    for a in 0..3usize {
        let (ua, va) = INPLANE[a];
        for sign in [1i32, -1] {
            let mut off = [0i32; 3];
            off[a] = sign;
            let nrm = IVec3::new(off[0], off[1], off[2]);
            // The neighbour's face back toward this direction's boundary.
            let nface = if sign > 0 { 2 * a } else { 2 * a + 1 };

            // Group exposed faces of this direction by slab (the cell's `a`-coordinate),
            // each slab a sparse (u,v) → material mask. A face is exposed unless the
            // neighbour's coverage fully mates it (for an unshaped craft this is the
            // original "neighbour occupied" rule).
            let mut layers: HashMap<i32, HashMap<(i32, i32), Material>> = HashMap::new();
            for (cell, mat) in &occ {
                if shaped && craft.shape_at(*cell).is_some() {
                    continue; // emitted as a form island above
                }
                let hidden = if shaped {
                    neighbour_mask(craft, &occupied, *cell + nrm, nface) == MASK_FULL
                } else {
                    occ.contains_key(&(*cell + nrm))
                };
                if !hidden {
                    layers
                        .entry(comp(*cell, a))
                        .or_default()
                        .insert((comp(*cell, ua), comp(*cell, va)), *mat);
                }
            }

            let fa = FaceAxis { a, ua, va, sign, s };
            for (k, mask) in &layers {
                greedy_merge_layer(*k, mask, &fa, &mut mesh);
            }
        }
    }
    mesh
}

/// Greedily merge one slab's (u,v) → material mask into maximal rectangles and emit a
/// quad per rectangle.
fn greedy_merge_layer(
    k: i32,
    mask: &HashMap<(i32, i32), Material>,
    fa: &FaceAxis,
    mesh: &mut SkinMesh,
) {
    let umin = mask.keys().map(|&(u, _)| u).min().unwrap_or(0);
    let umax = mask.keys().map(|&(u, _)| u).max().unwrap_or(0);
    let vmin = mask.keys().map(|&(_, v)| v).min().unwrap_or(0);
    let vmax = mask.keys().map(|&(_, v)| v).max().unwrap_or(0);
    let mut visited: HashSet<(i32, i32)> = HashSet::new();

    for v0 in vmin..=vmax {
        for u0 in umin..=umax {
            let Some(&mat) = mask.get(&(u0, v0)) else {
                continue;
            };
            if visited.contains(&(u0, v0)) {
                continue;
            }
            // Extend width along +u while same material, present, unvisited.
            let mut w = 1;
            while mask.get(&(u0 + w, v0)) == Some(&mat) && !visited.contains(&(u0 + w, v0)) {
                w += 1;
            }
            // Extend height along +v while the whole row [u0, u0+w) matches.
            let mut h = 1;
            'rows: loop {
                for du in 0..w {
                    let key = (u0 + du, v0 + h);
                    if mask.get(&key) != Some(&mat) || visited.contains(&key) {
                        break 'rows;
                    }
                }
                h += 1;
            }
            for dv in 0..h {
                for du in 0..w {
                    visited.insert((u0 + du, v0 + dv));
                }
            }
            emit_quad(k, u0, v0, w, h, fa, mesh);
        }
    }
}

/// Emit one merged rectangle as a quad (four vertices, two triangles) with an outward
/// normal, CCW-outward winding, and tiled texture coordinates spanning `[0,w]×[0,h]`.
fn emit_quad(k: i32, u0: i32, v0: i32, w: i32, h: i32, fa: &FaceAxis, mesh: &mut SkinMesh) {
    // The face plane: +faces sit on the high boundary of the cell layer, −faces on the low.
    let ap = if fa.sign > 0 { k + 1 } else { k };
    let xyz = |uv: i32, vv: i32| -> [f32; 3] {
        let mut c = [0i32; 3];
        c[fa.a] = ap;
        c[fa.ua] = uv;
        c[fa.va] = vv;
        [c[0] as f32 * fa.s, c[1] as f32 * fa.s, c[2] as f32 * fa.s]
    };
    let mut n = [0.0f32; 3];
    n[fa.a] = fa.sign as f32;

    // Corner + UV order differs by sign so the winding stays outward (û × v̂ = â).
    let (corners, uvs): ([[f32; 3]; 4], [[f32; 2]; 4]) = if fa.sign > 0 {
        (
            [
                xyz(u0, v0),
                xyz(u0 + w, v0),
                xyz(u0 + w, v0 + h),
                xyz(u0, v0 + h),
            ],
            [
                [0.0, 0.0],
                [w as f32, 0.0],
                [w as f32, h as f32],
                [0.0, h as f32],
            ],
        )
    } else {
        (
            [
                xyz(u0, v0),
                xyz(u0, v0 + h),
                xyz(u0 + w, v0 + h),
                xyz(u0 + w, v0),
            ],
            [
                [0.0, 0.0],
                [0.0, h as f32],
                [w as f32, h as f32],
                [w as f32, 0.0],
            ],
        )
    };

    let base = mesh.positions.len() as u32;
    for (corner, uv) in corners.iter().zip(uvs.iter()) {
        mesh.positions.push(*corner);
        mesh.normals.push(n);
        mesh.uvs.push(*uv);
    }
    mesh.indices
        .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}

#[cfg(test)]
mod tests;
