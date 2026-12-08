//! Collision shapes (WI 590) — the backend-agnostic geometry the collision system runs on.
//!
//! These are `sounding_sim`'s **own** f64/glam shape types, derived from existing data (the
//! voxel lattice, the ground convention). The detection adapter (WI 591) converts them into
//! the detection backend's types (`parry3d-f64`); keeping parry out of this module means the
//! shapes stay pure, headless, and unit-testable, and the backend is swappable.

use crate::voxel::{FacePanel, VoxelCraft, PANEL_FILL};
use glam::DVec3;

/// An axis-aligned box: centre + half-extents, in some frame (a craft's local frame here).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxShape {
    pub center: DVec3,
    pub half_extents: DVec3,
}

/// A convex collision part (WI 837): the hull vertices of a shaped cell's oriented
/// canonical form, in the body's local frame. Pure glam — the parry conversion
/// lives in the detection adapter.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexShape {
    /// The hull vertex set (a form mesh's vertices, oriented, scaled, translated).
    pub points: Vec<DVec3>,
}

/// A collision shape in a body's local frame. The craft is a union of axis-aligned boxes;
/// flat ground is a half-space. (Heightfield / trimesh terrain are future shapes.)
#[derive(Clone, Debug, PartialEq)]
pub enum CollisionShape {
    /// A union of axis-aligned boxes (one per occupied cell plus one thin box per face
    /// panel — WI 828; greedy solid-box merging is a future optimization).
    CuboidCompound(Vec<BoxShape>),
    /// A **mixed** compound (WI 837): unshaped cells + panels as boxes, shaped cells
    /// as their oriented form hulls. Only produced for crafts with shape records —
    /// an unshaped craft stays a [`CollisionShape::CuboidCompound`] (the fast path),
    /// so a mixed compound with zero convex parts never occurs.
    Compound {
        boxes: Vec<BoxShape>,
        convexes: Vec<ConvexShape>,
    },
    /// A flat ground plane: points with `p·normal < offset` are below the surface
    /// (penetrating). `normal` is unit.
    HalfSpace { normal: DVec3, offset: f64 },
}

/// Broad-phase bounds for a body: a local AABB plus an **orientation-invariant** bounding
/// sphere (so broad phase can cull pairs by transforming only the sphere centre, not the
/// box extents).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub aabb_min: DVec3,
    pub aabb_max: DVec3,
    pub sphere_center: DVec3,
    pub sphere_radius: f64,
}

/// A face panel's thin axis-aligned collision box (WI 828): full face span in the
/// tangent axes, plate thickness along the normal, centred on the plate.
fn panel_box(craft: &VoxelCraft, p: &FacePanel) -> BoxShape {
    let s = craft.cell_size;
    let n = p.axis.unit().as_dvec3();
    BoxShape {
        center: craft.face_center(p),
        half_extents: DVec3::splat(0.5 * s) * (DVec3::ONE - n) + n * (0.5 * PANEL_FILL * s),
    }
}

/// The craft's collision shape: one solid cuboid per occupied cell **plus one thin box per
/// face panel** (WI 828 — so a shed plate lands on the pad instead of ghosting through it),
/// in the craft's local frame (the same frame `mass_properties`/the lattice use). Pure and
/// deterministic; voxel geometry is unchanged from pre-828. **WI 837:** a shaped cell
/// contributes its oriented form hull (the same canonical mesh that renders/weighs/seals;
/// a shell collides as its solid form — the outer surface) instead of its cell box; a
/// craft with no shape records keeps the exact pre-837 cuboid compound.
pub fn craft_collision_shape(craft: &VoxelCraft) -> CollisionShape {
    let s = craft.cell_size;
    let half = DVec3::splat(s * 0.5);
    if craft.shapes.is_empty() {
        // Fast path: no shaped cells — the exact pre-837 shape and variant.
        let boxes = craft
            .voxels
            .iter()
            .map(|v| BoxShape {
                center: (v.cell.as_dvec3() + DVec3::splat(0.5)) * s,
                half_extents: half,
            })
            .chain(craft.face_panels.iter().map(|p| panel_box(craft, p)))
            .collect();
        return CollisionShape::CuboidCompound(boxes);
    }
    let mut boxes = Vec::new();
    let mut convexes = Vec::new();
    for v in &craft.voxels {
        match craft.shape_at(v.cell) {
            // A `Cube` record hulls as its full box would — kept a convex part so
            // the fast-path/mixed fork stays the single `shapes.is_empty()` test.
            Some(sh) => convexes.push(ConvexShape {
                points: crate::shape::hull_vertices(sh.form, sh.orientation)
                    .into_iter()
                    .map(|p| (v.cell.as_dvec3() + p) * s)
                    .collect(),
            }),
            None => boxes.push(BoxShape {
                center: (v.cell.as_dvec3() + DVec3::splat(0.5)) * s,
                half_extents: half,
            }),
        }
    }
    boxes.extend(craft.face_panels.iter().map(|p| panel_box(craft, p)));
    CollisionShape::Compound { boxes, convexes }
}

/// The craft's broad-phase bounds (local AABB + bounding sphere), or `None` for an empty
/// craft. Face panels bound by their plate boxes (WI 828).
pub fn craft_bounds(craft: &VoxelCraft) -> Option<Bounds> {
    if craft.voxels.is_empty() && craft.face_panels.is_empty() {
        return None;
    }
    let s = craft.cell_size;
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for v in &craft.voxels {
        let lo = v.cell.as_dvec3() * s;
        min = min.min(lo);
        max = max.max(lo + DVec3::splat(s));
    }
    for p in &craft.face_panels {
        let b = panel_box(craft, p);
        min = min.min(b.center - b.half_extents);
        max = max.max(b.center + b.half_extents);
    }
    let center = 0.5 * (min + max);
    Some(Bounds {
        aabb_min: min,
        aabb_max: max,
        sphere_center: center,
        sphere_radius: 0.5 * (max - min).length(),
    })
}

/// The craft's bounding radius **about its centre of mass**: the farthest cell-corner distance
/// from the CoM, an orientation-invariant conservative sphere (so a rotated craft never reaches
/// past it). `None` for an empty craft. Used by the anti-tunnelling warp cap (WI 595) to bound
/// how close any part of the craft is to a surface from the CoM alone.
pub fn craft_bounding_radius(craft: &VoxelCraft) -> Option<f64> {
    let com = craft.mass_properties()?.center_of_mass;
    let s = craft.cell_size;
    let mut r2 = 0.0_f64;
    for v in &craft.voxels {
        let lo = v.cell.as_dvec3() * s;
        for cx in [0.0, s] {
            for cy in [0.0, s] {
                for cz in [0.0, s] {
                    let corner = lo + DVec3::new(cx, cy, cz);
                    r2 = r2.max((corner - com).length_squared());
                }
            }
        }
    }
    Some(r2.sqrt())
}

/// A flat-ground half-space at height `surface_offset` with an upward (+Y) normal.
pub fn ground_half_space(surface_offset: f64) -> CollisionShape {
    CollisionShape::HalfSpace {
        normal: DVec3::Y,
        offset: surface_offset,
    }
}

#[cfg(test)]
mod tests;
