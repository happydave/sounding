//! Connected-component structural breakage (WI 518).
//!
//! The voxel model's third role (after mass/inertia and the aero cross-section):
//! structural failure splits the connectivity graph into **connected components**,
//! each becoming its own craft. The design's deliberate choice over stress-field
//! FEA — cheap and dramatic, "split along structural lines".
//!
//! Three layers, all headless:
//!
//! - [`connected_components`] — partition a (possibly severed) lattice into
//!   maximal **face-connected** fragment crafts.
//! - [`failing_cut`] / [`break_craft`] — a **stress proxy** (not FEA): a candidate
//!   axis-aligned cut fails when the inertial load across it (the force to keep the
//!   outboard side moving with the rigid body) exceeds the crossing bonds'
//!   strength (cross-section × material tensile strength; since WI 835 a
//!   cell–cell bond scales by the two sides' **coverage overlap**, so a wedge's
//!   half face bonds at ~half strength and zero overlap is no bond). One
//!   cross-section comparison — no stress field, no equilibrium solve.
//! - [`split_active`] / [`fracture`] — a **momentum-conserving** rigid split: each
//!   fragment inherits the parent's linear and angular velocity (`v = v_cm + ω×r`),
//!   re-deriving its own mass/inertia, conserving total momentum.

use crate::active::ActiveBody;
use crate::collision::{craft_bounds, craft_collision_shape, Bounds, CollisionShape};
use crate::contact::{
    body_contact, body_contact_wrench, ground_contact_wrench, pair_contact, ContactParams,
};
use crate::panel_mesh::{edge_cells, panel_edges};
use crate::voxel::{Axis, VoxelCraft, PANEL_FILL};
use glam::{DVec3, IVec3};
use std::collections::{HashMap, HashSet};

/// A node in the structural connectivity graph (WI 828): a solid cell, or a face
/// panel keyed exactly as it is stored (owner cell + normal axis). Pre-828 the
/// graph was cells only; panels join it bonded along their four lattice edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BreakNode {
    /// An occupied structural cell.
    Cell(IVec3),
    /// A face panel on the boundary owned by `(cell, axis)`.
    Panel(IVec3, Axis),
}

impl BreakNode {
    /// Total ordering key (cells before panels, then coordinates), used for the
    /// canonical bond ordering and deterministic bond-list sorting.
    fn key(self) -> (u8, i32, i32, i32, u8) {
        match self {
            BreakNode::Cell(c) => (0, c.x, c.y, c.z, 0),
            BreakNode::Panel(c, a) => (1, c.x, c.y, c.z, a as u8),
        }
    }
}

/// A severed bond: the unordered pair of graph nodes whose connection is cut.
/// Stored canonically (smaller key first) so lookups are order-independent.
pub type Severed = HashSet<(BreakNode, BreakNode)>;

/// Canonical ordering of a node pair, so `(a, b)` and `(b, a)` are the same bond.
fn bond_nodes(a: BreakNode, b: BreakNode) -> (BreakNode, BreakNode) {
    if a.key() <= b.key() {
        (a, b)
    } else {
        (b, a)
    }
}

/// Canonical cell–cell bond (the pre-828 shape, kept for callers/tests that sever
/// between two solid cells).
fn bond(a: IVec3, b: IVec3) -> (BreakNode, BreakNode) {
    bond_nodes(BreakNode::Cell(a), BreakNode::Cell(b))
}

/// One structural bond: an unordered node pair (canonical order) and the tensile
/// strength it withstands, N.
struct StructuralBond {
    a: BreakNode,
    b: BreakNode,
    strength: f64,
}

/// Every structural bond of the craft with its strength, deterministically ordered
/// (WI 828). Three bond kinds:
///
/// - **cell–cell**: face-adjacent occupied cells; strength = the negative-side
///   cell's material × `cell²` (the pre-828 convention, kept so voxel-only crafts
///   evaluate exactly as before), **scaled by the coverage overlap** (WI 835,
///   design R4's second operation): the fraction of the boundary both sides'
///   oriented face masks cover — a wedge bonded on its half face holds at ~half
///   strength, and **zero overlap means no bond** (a form touching only
///   edge-to-edge does not secretly hold; mated *complementary* wedges seal air
///   but carry no bond). Unshaped pairs are full-against-full (fraction 1); a
///   shape-free craft takes the exact pre-835 path.
/// - **panel–cell** and **panel–panel**: a panel bonds along its four lattice
///   edges ([`panel_edges`]) to every occupied cell ([`edge_cells`]) and every
///   other panel sharing an edge. Each shared edge contributes the plate's edge
///   cross-section (`PANEL_FILL × cell²`) × the **weaker** endpoint's material —
///   the WI 716 R2 discipline: a plate joint is never stronger than the solid face
///   bond it stands in for (a skin plate reaches its backing cell through all four
///   edges: 0.2 of a face bond, still 5× weaker). Panel bonds stay *edge*-keyed —
///   the WI 835 fractional rule applies to the face bond, by design.
fn structural_bonds(craft: &VoxelCraft) -> Vec<StructuralBond> {
    let face_area = craft.cell_size * craft.cell_size;
    let edge_area = PANEL_FILL * face_area;
    let material_of: HashMap<IVec3, f64> = craft
        .voxels
        .iter()
        .map(|v| (v.cell, v.material.strength))
        .collect();
    let mut acc: HashMap<(BreakNode, BreakNode), f64> = HashMap::new();

    // Cell–cell face bonds (positive offsets only: each pair once, negative-side
    // cell's material — the pre-828 numbers; coverage-overlap-scaled since 835).
    let shaped = !craft.shapes.is_empty();
    // A cell's coverage mask on the face toward `dir` (face order
    // [x0, x1, y0, y1, z0, z1] — the boundary_sealed/WI 833 convention).
    let face_mask = |c: IVec3, face: usize| -> crate::shape::FaceMask {
        match craft.shape_at(c) {
            Some(s) => crate::shape::face_masks(s.form, s.orientation)[face],
            None => crate::shape::MASK_FULL,
        }
    };
    for v in &craft.voxels {
        for (axis, off) in [IVec3::X, IVec3::Y, IVec3::Z].into_iter().enumerate() {
            let n = v.cell + off;
            if !material_of.contains_key(&n) {
                continue;
            }
            let full = v.material.strength * face_area;
            if shaped {
                // Own face toward +axis, the neighbour's face back toward us.
                let a = face_mask(v.cell, 2 * axis + 1);
                let b = face_mask(n, 2 * axis);
                let overlap = crate::shape::masks_overlap(&a, &b);
                if overlap == 0 {
                    continue; // zero overlap: no bond at all
                }
                *acc.entry(bond(v.cell, n)).or_default() += full * overlap as f64 / 256.0;
            } else {
                *acc.entry(bond(v.cell, n)).or_default() += full;
            }
        }
    }

    // Panel–cell edge bonds.
    for p in &craft.face_panels {
        let node = BreakNode::Panel(p.cell, p.axis);
        for (origin, axis) in panel_edges(p) {
            for c in edge_cells(origin, axis) {
                if let Some(&cell_strength) = material_of.get(&c) {
                    let s = p.material.strength.min(cell_strength);
                    *acc.entry(bond_nodes(node, BreakNode::Cell(c))).or_default() += s * edge_area;
                }
            }
        }
    }

    // Panel–panel edge bonds: pairwise among the panels sharing each lattice edge.
    let mut edge_panels: HashMap<(i32, i32, i32, u8), Vec<usize>> = HashMap::new();
    for (i, p) in craft.face_panels.iter().enumerate() {
        for (origin, axis) in panel_edges(p) {
            edge_panels
                .entry((origin.x, origin.y, origin.z, axis as u8))
                .or_default()
                .push(i);
        }
    }
    for list in edge_panels.values() {
        for (i, &pi) in list.iter().enumerate() {
            for &pj in &list[i + 1..] {
                let (a, b) = (&craft.face_panels[pi], &craft.face_panels[pj]);
                let s = a.material.strength.min(b.material.strength);
                *acc.entry(bond_nodes(
                    BreakNode::Panel(a.cell, a.axis),
                    BreakNode::Panel(b.cell, b.axis),
                ))
                .or_default() += s * edge_area;
            }
        }
    }

    let mut bonds: Vec<StructuralBond> = acc
        .into_iter()
        .map(|((a, b), strength)| StructuralBond { a, b, strength })
        .collect();
    bonds.sort_by_key(|b| (b.a.key(), b.b.key()));
    bonds
}

/// Partition the craft's structural nodes — occupied cells **and face panels**
/// (WI 828) — into maximal connected components, excluding any `severed` bonds
/// from adjacency (cell–cell face bonds; panel edge bonds). Each component becomes
/// a fragment [`VoxelCraft`] (same `cell_size`, its voxels **and panels** plus the
/// devices and attachment points whose cell lies in it). A connected craft yields
/// one fragment; an already-disconnected lattice yields its true components — so a
/// torn-off plate is a fragment like any other, and a plate-only hull partitions
/// by edge adjacency.
///
/// **Vehicle parts** (WI 3630) stay together. They go with the fragment that holds the voxel (or, in a
/// craft with no voxels, the panel) nearest their root; a craft of vehicle parts alone comes back whole.
pub fn connected_components(craft: &VoxelCraft, severed: &Severed) -> Vec<VoxelCraft> {
    // Adjacency from the structural bond list, minus the severed pairs.
    // Bond order is deterministic, so neighbour lists (and thus fragment
    // numbering) are too.
    let mut adjacency: HashMap<BreakNode, Vec<BreakNode>> = HashMap::new();
    for b in structural_bonds(craft) {
        if severed.contains(&(b.a, b.b)) {
            continue;
        }
        adjacency.entry(b.a).or_default().push(b.b);
        adjacency.entry(b.b).or_default().push(b.a);
    }

    // Flood-fill components; seeds in store order (voxels, then panels).
    let seeds: Vec<BreakNode> = craft
        .voxels
        .iter()
        .map(|v| BreakNode::Cell(v.cell))
        .chain(
            craft
                .face_panels
                .iter()
                .map(|p| BreakNode::Panel(p.cell, p.axis)),
        )
        .collect();
    let mut component_of: HashMap<BreakNode, usize> = HashMap::new();
    let mut next_component = 0;
    for &seed in &seeds {
        if component_of.contains_key(&seed) {
            continue;
        }
        let id = next_component;
        next_component += 1;
        let mut stack = vec![seed];
        component_of.insert(seed, id);
        while let Some(node) = stack.pop() {
            if let Some(neighbours) = adjacency.get(&node) {
                for &n in neighbours {
                    if let std::collections::hash_map::Entry::Vacant(e) = component_of.entry(n) {
                        e.insert(id);
                        stack.push(n);
                    }
                }
            }
        }
    }

    if next_component == 0 && !craft.vehicle_parts.is_empty() {
        return vec![craft.clone()];
    }

    // Build one fragment craft per component.
    let mut fragments: Vec<VoxelCraft> = (0..next_component)
        .map(|_| VoxelCraft::new(craft.cell_size))
        .collect();
    for v in &craft.voxels {
        fragments[component_of[&BreakNode::Cell(v.cell)]]
            .voxels
            .push(*v);
    }
    for p in &craft.face_panels {
        fragments[component_of[&BreakNode::Panel(p.cell, p.axis)]]
            .face_panels
            .push(*p);
    }
    // Cell shapes follow their voxel's fragment (WI 831) — a shaped fragment
    // keeps its form; an inert entry with no matching voxel is dropped.
    for s in &craft.shapes {
        if let Some(&id) = component_of.get(&BreakNode::Cell(s.cell)) {
            fragments[id].shapes.push(*s);
        }
    }
    for d in &craft.devices {
        if let Some(&id) = component_of.get(&BreakNode::Cell(d.cell)) {
            fragments[id].devices.push(*d);
        }
    }
    for a in &craft.attachments {
        if let Some(&id) = component_of.get(&BreakNode::Cell(a.cell)) {
            fragments[id].attachments.push(*a);
        }
    }
    let root = craft
        .vehicle_root()
        .or_else(|| craft.vehicle_parts.iter().min_by_key(|p| p.id));
    if let Some(root) = root {
        let nearest = |nodes: Vec<(BreakNode, DVec3)>| {
            nodes
                .into_iter()
                .map(|(node, at)| (node, at.distance_squared(root.place)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(node, _)| component_of[&node])
        };
        let cells = craft.voxels.iter().map(|v| {
            (
                BreakNode::Cell(v.cell),
                cell_center(craft.cell_size, v.cell),
            )
        });
        let panels = craft
            .face_panels
            .iter()
            .map(|p| (BreakNode::Panel(p.cell, p.axis), craft.face_center(p)));
        if let Some(id) = nearest(cells.collect()).or_else(|| nearest(panels.collect())) {
            fragments[id].vehicle_parts = craft.vehicle_parts.clone();
        }
    }
    fragments
}

/// The rigid-body acceleration of a point at world offset `r` from the centre of
/// mass, for a body accelerating its CoM at `a_cm` and spinning at `omega`
/// (torque-free, so no angular-acceleration term): `a = a_cm + ω×(ω×r)`.
fn point_acceleration(a_cm: DVec3, omega: DVec3, r: DVec3) -> DVec3 {
    a_cm + omega.cross(omega.cross(r))
}

/// The world-frame centre of cell `c` in the craft's local lattice frame.
fn cell_center(cell_size: f64, c: IVec3) -> DVec3 {
    (c.as_dvec3() + DVec3::splat(0.5)) * cell_size
}

/// Evaluate axis-aligned cut planes under a rigid-body load (`a_cm` applied
/// acceleration and `omega` angular velocity, both in the craft's **local lattice
/// frame**) and return the [`Severed`] bonds of the **weakest** cut whose inertial
/// load exceeds its bond strength — or `None` if the structure holds. Pure proxy:
/// one cross-section comparison per candidate plane, no stress field. ([`fracture`]
/// converts a world-frame body load into this local frame.)
///
/// **Panels (WI 828)**: plates are graph nodes; their edge bonds cross planes like
/// any other, plate masses load the outboard side at their face centres, and the
/// candidate planes span panel extents (a plate-only hull has planes to fail at).
/// Side rule: a cell sides by its layer, a panel by its owner cell's layer —
/// except a **normal-axis panel lying exactly on the cut plane, which sides
/// outboard** (the skin peels outward; without this a skin plate could never be
/// cut from its backing).
///
/// **Vehicle parts (WI 3630)**: a craft that has them holds. It breaks at its parts' joints, not
/// through its voxels.
pub fn failing_cut(craft: &VoxelCraft, a_cm: DVec3, omega: DVec3) -> Option<Severed> {
    if !craft.vehicle_parts.is_empty() {
        return None;
    }
    let mp = craft.mass_properties()?;
    let com = mp.center_of_mass;
    let cell_size = craft.cell_size;
    let panel_mass = |p: &crate::voxel::FacePanel| p.material.density * craft.panel_volume();
    let bonds = structural_bonds(craft);
    if bonds.is_empty() {
        return None; // a single node cannot be cut apart
    }

    let mut best: Option<(f64, Severed)> = None; // (load/strength ratio, bonds)

    for axis in [Axis::X, Axis::Y, Axis::Z] {
        let coord = |c: IVec3| match axis {
            Axis::X => c.x,
            Axis::Y => c.y,
            Axis::Z => c.z,
        };
        // Candidate planes span the voxel layers and the panel extents (a
        // normal-axis panel touches both boundary layers).
        let range = craft
            .voxels
            .iter()
            .map(|v| coord(v.cell))
            .chain(
                craft
                    .face_panels
                    .iter()
                    .flat_map(|p| [coord(p.cell), coord(p.cell + p.axis.unit())]),
            )
            .fold(None, |acc: Option<(i32, i32)>, k| {
                let (mn, mx) = acc.unwrap_or((k, k));
                Some((mn.min(k), mx.max(k)))
            });
        let Some((lo, hi)) = range else { continue };

        // Each plane sits between layer k and k+1.
        for k in lo..hi {
            // Outboard side = the layers farther from the CoM along this axis.
            let com_layer = match axis {
                Axis::X => com.x,
                Axis::Y => com.y,
                Axis::Z => com.z,
            } / cell_size
                - 0.5;
            let high_is_outboard =
                (k as f64 + 1.0 - com_layer).abs() > (k as f64 - com_layer).abs();

            // Which side of the plane a node is on (`true` = the high side).
            let on_high = |n: BreakNode| -> bool {
                match n {
                    BreakNode::Cell(c) => coord(c) > k,
                    BreakNode::Panel(c, a) => {
                        if a == axis && coord(c) == k {
                            high_is_outboard // on-plane skin peels outward
                        } else {
                            coord(c) > k
                        }
                    }
                }
            };

            // Bonds crossing the plane, and their total strength.
            let mut crossing: Severed = HashSet::new();
            let mut strength = 0.0;
            for b in &bonds {
                if on_high(b.a) != on_high(b.b) {
                    crossing.insert((b.a, b.b));
                    strength += b.strength;
                }
            }
            if crossing.is_empty() {
                continue;
            }

            // Net inertial force the bonds must transmit to the outboard side.
            // A shaped cell loads what it weighs, at its own centroid (WI 831).
            let mut load = DVec3::ZERO;
            for v in &craft.voxels {
                if on_high(BreakNode::Cell(v.cell)) != high_is_outboard {
                    continue;
                }
                let m = craft.voxel_mass(v);
                let r = craft.voxel_centroid(v) - com;
                load += m * point_acceleration(a_cm, omega, r);
            }
            for p in &craft.face_panels {
                if on_high(BreakNode::Panel(p.cell, p.axis)) != high_is_outboard {
                    continue;
                }
                let r = craft.face_center(p) - com;
                load += panel_mass(p) * point_acceleration(a_cm, omega, r);
            }
            for d in &craft.devices {
                if (coord(d.cell) > k) != high_is_outboard {
                    continue;
                }
                let r = cell_center(cell_size, d.cell) - com;
                load += d.mass * point_acceleration(a_cm, omega, r);
            }

            let ratio = load.length() / strength;
            if ratio > 1.0 && best.as_ref().is_none_or(|(b, _)| ratio > *b) {
                best = Some((ratio, crossing));
            }
        }
    }

    best.map(|(_, bonds)| bonds)
}

/// Break the craft under the given load: if it fails, return the connected-
/// component fragment crafts; otherwise `None` (it holds). Geometry only — see
/// [`fracture`] for the active-body kinematics.
pub fn break_craft(craft: &VoxelCraft, a_cm: DVec3, omega: DVec3) -> Option<Vec<VoxelCraft>> {
    let severed = failing_cut(craft, a_cm, omega)?;
    Some(connected_components(craft, &severed))
}

/// Split an active craft's rigid state across a set of fragment crafts (a
/// partition of the parent), producing one momentum-conserving [`ActiveBody`] per
/// fragment: CoM world position from the parent's rigid transform, velocity
/// `v_cm + ω×r`, inherited orientation, and angular momentum `I_world·ω`. Total
/// linear and angular momentum about the parent CoM is conserved.
pub fn split_active(
    parent_craft: &VoxelCraft,
    parent_body: &ActiveBody,
    fragments: &[VoxelCraft],
) -> Vec<ActiveBody> {
    let parent_com = match parent_craft.mass_properties() {
        Some(mp) => mp.center_of_mass,
        None => return Vec::new(),
    };
    let omega = parent_body.angular_velocity();
    fragments
        .iter()
        .filter_map(|frag| {
            let mp = frag.mass_properties()?;
            // Offset of this fragment's CoM from the parent CoM, taken into the
            // world frame through the parent's orientation.
            let r_world = parent_body.orientation * (mp.center_of_mass - parent_com);
            let com_world = parent_body.position + r_world;
            let velocity = parent_body.velocity + omega.cross(r_world);
            let mut body = ActiveBody::new(com_world, velocity, mp.mass, mp.inertia);
            body.orientation = parent_body.orientation;
            Some(body.with_angular_velocity(omega))
        })
        .collect()
}

/// Break an active craft under an applied acceleration (e.g. drag deceleration;
/// `DVec3::ZERO` for a pure-spin break — the spin is read from the body), and
/// return momentum-conserving fragment `(VoxelCraft, ActiveBody)` pairs, or `None`
/// if the craft holds.
pub fn fracture(
    craft: &VoxelCraft,
    body: &ActiveBody,
    applied_accel: DVec3,
) -> Option<Vec<(VoxelCraft, ActiveBody)>> {
    // The stress proxy works in the craft's local frame; bring the world-frame
    // load there. The kinematic split stays in the world frame.
    let to_local = body.orientation.inverse();
    let accel_local = to_local * applied_accel;
    let omega_local = to_local * body.angular_velocity();
    let fragments = break_craft(craft, accel_local, omega_local)?;
    let bodies = split_active(craft, body, &fragments);
    Some(fragments.into_iter().zip(bodies).collect())
}

/// Break an active craft under a **contact force** (WI 594) — the collision→fracture coupling.
/// A contact force `F` transmitted through the structure decelerates the craft's CoM at `F/m`,
/// which is exactly the applied acceleration the [`fracture`] stress proxy consumes; so a hard
/// impact (large contact force) fractures the craft and a gentle touchdown (small force) leaves
/// it intact, using the same material-strength threshold as every other break. Returns
/// momentum-conserving fragment `(VoxelCraft, ActiveBody)` pairs, or `None` if it holds
/// (including a massless body, which cannot transmit a load).
pub fn fracture_on_impact(
    craft: &VoxelCraft,
    body: &ActiveBody,
    contact_force: DVec3,
) -> Option<Vec<(VoxelCraft, ActiveBody)>> {
    if body.mass <= 0.0 {
        return None;
    }
    fracture(craft, body, contact_force / body.mass)
}

/// A static (immovable) collider the debris stepper resolves fragments against — e.g. a pad obstacle
/// (WI 674). Borrows the collider's authoritative body/shape so the caller's own obstacle type need
/// not be visible here; the collider does not move (its contact reaction is discarded).
pub struct StaticCollider<'a> {
    pub body: &'a ActiveBody,
    pub shape: &'a CollisionShape,
    pub bounds: Option<Bounds>,
}

/// The ground and obstacle contact of a debris fragment of `mass` built from `voxels` at substep `dt`.
pub fn debris_contact(mass: f64, voxels: &VoxelCraft, dt: f64) -> ContactParams {
    body_contact(mass, voxels, dt)
}

/// The contact between two debris fragments with contacts `a` and `b`.
pub fn debris_pair(a: &ContactParams, b: &ContactParams) -> ContactParams {
    pair_contact(a, b)
}

/// Advance a set of fracture fragments one substep in a **local frame** (WI 629): each fragment is a
/// rigid body under a constant gravity acceleration, a static `ground`, and pairwise inter-fragment
/// contact, integrated via [`ActiveBody::integrate_wrench`]. This is the headless, rover-frame
/// analogue of the rocket Test's app-side `step_fragments`: the rover Test calls it with
/// `gravity = (0, -g, 0)` and a flat-pad `HalfSpace` ground. Fragments with degenerate mass
/// properties contribute no shape/contact but are still integrated (gravity only), never panicking.
/// Each fragment's contact is sized to it ([`debris_contact`], also against the obstacles) and each
/// pair's is [`debris_pair`] of the two (WI 3121).
pub fn step_debris(
    fragments: &mut [(VoxelCraft, ActiveBody)],
    ground: &CollisionShape,
    obstacles: &[StaticCollider<'_>],
    gravity: DVec3,
    dt: f64,
) {
    let n = fragments.len();
    let shapes: Vec<CollisionShape> = fragments
        .iter()
        .map(|(v, _)| craft_collision_shape(v))
        .collect();
    let bounds: Vec<Option<Bounds>> = fragments.iter().map(|(v, _)| craft_bounds(v)).collect();
    let coms: Vec<DVec3> = fragments
        .iter()
        .map(|(v, _)| {
            v.mass_properties()
                .map(|mp| mp.center_of_mass)
                .unwrap_or(DVec3::ZERO)
        })
        .collect();

    let contact: Vec<ContactParams> = fragments
        .iter()
        .map(|(v, b)| debris_contact(b.mass, v, dt))
        .collect();

    let mut acc = vec![(DVec3::ZERO, DVec3::ZERO); n];
    for (i, item) in acc.iter_mut().enumerate() {
        let (_, b) = &fragments[i];
        let own = contact[i];
        item.0 += gravity * b.mass;
        let (gf, gt) = ground_contact_wrench(b, &shapes[i], bounds[i], coms[i], ground, &own);
        item.0 += gf;
        item.1 += gt;
        // Static obstacle contact (WI 674): each fragment is pushed out of the pad obstacles so the
        // debris piles up against a wall instead of ghosting through it. The obstacle is immovable —
        // its equal-and-opposite reaction is discarded.
        for ob in obstacles {
            let ((f, t), _) = body_contact_wrench(
                b,
                &shapes[i],
                bounds[i],
                coms[i],
                ob.body,
                ob.shape,
                ob.bounds,
                DVec3::ZERO,
                &own,
            );
            item.0 += f;
            item.1 += t;
        }
    }
    for i in 0..n {
        for j in (i + 1)..n {
            let (_, bi) = &fragments[i];
            let (_, bj) = &fragments[j];
            let pair = debris_pair(&contact[i], &contact[j]);
            let ((fa, ta), (fb, tb)) = body_contact_wrench(
                bi, &shapes[i], bounds[i], coms[i], bj, &shapes[j], bounds[j], coms[j], &pair,
            );
            acc[i].0 += fa;
            acc[i].1 += ta;
            acc[j].0 += fb;
            acc[j].1 += tb;
        }
    }
    for (i, (_, b)) in fragments.iter_mut().enumerate() {
        b.integrate_wrench(acc[i].0, acc[i].1, dt);
    }
}

#[cfg(test)]
mod tests;
