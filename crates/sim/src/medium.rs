//! Multi-fluid medium forces and the dive descent (Toy 9, WI 509).
//!
//! The capstone's load-bearing proof: **one fluid module swapping field
//! constants**. `drag_force` and `buoyancy_force` consume only the density a
//! [`FluidMedium`] sample returns — there is **no branch on medium identity**. So
//! the same two functions yield vacuum (ρ=0 → zero), atmospheric (light), and
//! oceanic (heavy) behaviour purely from the sampled constants. That is the
//! governing discipline ("do not hardcode atmosphere") realised as a running
//! descent through vacuum → atmosphere → ocean.
//!
//! [`descent_step`] accumulates gravity + drag + buoyancy and integrates the
//! active body with [`ActiveBody::integrate_wrench`] (the dissipative path the
//! rover uses). [`DiveTriggerPlugin`] composes with WI 508's hand-off: when an
//! on-rails craft's altitude drops below the atmospheric-entry interface it emits
//! `Command::SetGear(Active)`, the design's "atmospheric entry forces a drop out
//! of warp". Headless; the rendered descent scene lives in the app.

use crate::aero;
use crate::command::Command;
use crate::compartments::compartments;
use crate::fluid::{FluidMedium, FluidSample};
use crate::handoff::GearKind;
use crate::orbit::Orbit;
use crate::sim::{Craft, SimClock};
use crate::voxel::{Axis, VoxelCraft};
use bevy_app::prelude::*;
use bevy_ecs::prelude::*;
use bevy_time::prelude::*;
use glam::{DQuat, DVec3, IVec3};
use std::collections::HashSet;

/// Aero/hydro drag: a force opposing the body's velocity relative to the
/// (static) medium, scaling with the sampled density, speed², a reference area,
/// and a drag coefficient. Medium-agnostic — zero when the medium has no density
/// (vacuum) or the body is at rest.
pub fn drag_force(
    sample: &FluidSample,
    velocity: DVec3,
    area: f64,
    drag_coefficient: f64,
) -> DVec3 {
    let speed = velocity.length();
    if speed <= 0.0 || sample.density <= 0.0 {
        return DVec3::ZERO;
    }
    let dir = velocity / speed;
    -0.5 * sample.density * speed * speed * drag_coefficient * area * dir
}

/// Dynamic (ram) pressure of the flow over the craft: `q = ½·ρ·v²` — the
/// aerodynamic pressure increment at the windward/stagnation (leading) face,
/// where the leading-face total is ambient + q (incompressible Bernoulli).
/// Medium-agnostic and zero in vacuum or at rest. Its peak over a descent is
/// "max-Q", the canonical re-entry stress milestone. (A resolved per-face
/// pressure *distribution* — windward high, leeward low — is the deferred
/// FAR-style aero; this is the single scalar.)
pub fn dynamic_pressure(sample: &FluidSample, velocity: DVec3) -> f64 {
    0.5 * sample.density * velocity.length_squared()
}

/// Buoyancy: the weight of displaced medium, directed `up` (radially outward).
/// Equal to `density · submerged_volume · gravity`. Medium-agnostic — the same
/// formula gives a negligible force in air and a large one in water, purely from
/// the density.
pub fn buoyancy_force(density: f64, submerged_volume: f64, gravity: f64, up: DVec3) -> DVec3 {
    density * submerged_volume * gravity * up
}

/// A representative water-entry slamming coefficient (dimensionless, WI 700) — chosen so the
/// transient entry load exceeds the steady drag at the same closing speed (a slam peak above
/// the `½·C_d·ρ·v²` steady drag with `C_d ≈ 1`).
pub const DEFAULT_SLAM_COEFFICIENT: f64 = 3.0;

/// Water-entry **slamming** load (WI 700): the transient impact force as a craft pierces the
/// surface, *beyond* steady drag. Models the momentum flux into the water the craft entrains
/// as it penetrates (the added-mass slam):
/// `F = slam_coefficient · ρ_water · A_entry · v_in² · (1 − submerged_fraction)`, directed
/// along the outward surface normal `up` (opposing penetration), where `v_in` is the closing
/// (into-water) speed — the inward normal component of velocity.
///
/// **Gated to the entry window:** nonzero only while the craft *straddles* the surface
/// (`0 < submerged_fraction < 1`) and is *descending*, and it **decays as it submerges**
/// (peaking near first contact). Zero with no ocean (`water_density = 0`), at rest, when
/// rising or skimming, and once fully in or out of the water — where steady drag + buoyancy
/// govern alone. A `½ρv²`-family form, so it stays finite and bounded.
///
/// `water_density` is the surrounding **liquid** density (not the air the centre of mass may
/// still sit in during entry); `up` is the unit outward surface normal. `water_velocity` is the
/// local velocity of the water surface itself — **zero in calm water** (WI 705 forward hook #2):
/// the closing speed is the *relative* normal speed `(v_hull − v_water)·(−up)`, so a future wave
/// field that heaves the surface re-fires the slam as the hull re-enters, with no edit here.
pub fn entry_impact_force(
    water_density: f64,
    velocity: DVec3,
    water_velocity: DVec3,
    up: DVec3,
    entry_area: f64,
    submerged_fraction: f64,
    slam_coefficient: f64,
) -> DVec3 {
    if water_density <= 0.0
        || entry_area <= 0.0
        || slam_coefficient <= 0.0
        || submerged_fraction <= 0.0
        || submerged_fraction >= 1.0
    {
        return DVec3::ZERO;
    }
    // Closing speed into the surface: the inward (−up) component of the velocity of the hull
    // *relative to the water surface* (calm water ⇒ `water_velocity == 0`).
    let closing = -(velocity - water_velocity).dot(up);
    if closing <= 0.0 {
        return DVec3::ZERO; // rising or skimming the surface: no entry slam
    }
    let decay = 1.0 - submerged_fraction; // peak at first contact, → 0 as it fully submerges
    slam_coefficient * water_density * entry_area * closing * closing * decay * up
}

/// The volume of the craft below the local surface — the voxel lattice
/// intersected with the sub-surface half-space. A cell is submerged when its
/// world position lies inside the planet sphere (`|p| < surface_radius`). For a
/// craft ≪ planet this is the locally-flat "below sea level" test. `com` is the
/// craft's centre of mass (the active body integrates the CoM), so cell offsets
/// are taken relative to it.
pub fn submerged_volume(
    craft: &VoxelCraft,
    com: DVec3,
    body_position: DVec3,
    body_orientation: DQuat,
    surface_radius: f64,
) -> f64 {
    let mut submerged = 0usize;
    for v in &craft.voxels {
        let local = (v.cell.as_dvec3() + DVec3::splat(0.5)) * craft.cell_size - com;
        let world = body_position + body_orientation * local;
        if world.length() < surface_radius {
            submerged += 1;
        }
    }
    submerged as f64 * craft.cell_volume()
}

/// The effective water-surface radius at a world position and time — the single **seam** a
/// future wave field plugs into (WI 705 forward hook #1). Today it returns the flat sea-level
/// datum; a wave implementation will return `surface_radius + wave_height(world, time)` here, and
/// nothing in [`buoyancy_wrench`] or [`entry_impact_force`] changes. `time` is unused in calm
/// water but is part of the contract so a heaving surface needs no signature change later.
#[inline]
fn water_surface_radius(_world: DVec3, _time: f64, surface_radius: f64) -> f64 {
    surface_radius
}

/// The graded submerged fraction of a single cell whose centre sits at world `position`: `1`
/// when the cell is a full cell-height below the local waterline, `0` a full cell-height above,
/// ramping linearly (C0, monotone) through a band ~one cell thick across the surface. This is
/// the **surface-hydrodynamics** smoothing: it removes the binary waterline step so buoyancy is
/// continuous through the surface (and damps the `dF/dz` kink that would otherwise limit-cycle).
#[inline]
fn cell_submerged_fraction(position: DVec3, cell_size: f64, surface_radius: f64, time: f64) -> f64 {
    let depth = water_surface_radius(position, time, surface_radius) - position.length();
    (0.5 + depth / cell_size).clamp(0.0, 1.0)
}

/// The hydrostatic load on a craft: the buoyant **wrench** (force + moment about the centre of
/// mass) plus the readouts a HUD/telemetry wants. The force equals the displaced-medium weight
/// (identical to the central [`buoyancy_force`]); the **moment** — `Σ rᵢ × Fᵢ` over the graded
/// cells — is the righting couple that makes a hull self-right and trim (WI 705).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BuoyancyLoad {
    /// Resultant buoyant force in the world frame (along the local up).
    pub force: DVec3,
    /// Buoyant moment about the centre of mass, world frame — the righting/trim couple.
    pub torque: DVec3,
    /// Graded displaced volume, m³ (`Σ fractionᵢ · cell_volume`).
    pub submerged_volume: f64,
    /// Draft: the maximum depth of any submerged cell below the local waterline, m (0 if dry).
    pub draft: f64,
}

/// Accumulate the buoyant wrench over the craft's cells in **one** O(cells) pass: each cell
/// contributes its graded displaced weight along the local up, applied **at the cell's location**
/// (never lumped at the CoM), and the moment of that force about the centre of mass. Stability
/// (metacentric righting, GM > 0) therefore **emerges** from the geometry — it requires the
/// displaced cells to be spread across the beam; a centreline-only distribution yields ~zero roll
/// stiffness. Returns zero force *and* moment in vacuum (`density == 0`) or fully out of the water.
///
/// `up` is taken once as the radial out-vector at `body_position` (the craft ≪ planet), so the
/// force matches the central [`buoyancy_force`] exactly and only the moment is new. `time` feeds
/// the [`water_surface_radius`] seam (unused in calm water).
///
/// `enclosed` are the **enclosed airtight-compartment cells** (WI 711): a hollow hull floats on the
/// water its hull encloses, not just the shell it is built from. They displace exactly like solid
/// cells (graded, at their own location). Pass an empty slice for solid-only displacement (the WI 705
/// behaviour). Derive them once via [`enclosed_cells`] and cache — do not recompute per sub-step.
#[allow(clippy::too_many_arguments)]
pub fn buoyancy_wrench(
    craft: &VoxelCraft,
    com: DVec3,
    body_position: DVec3,
    body_orientation: DQuat,
    surface_radius: f64,
    time: f64,
    density: f64,
    gravity: f64,
    enclosed: &[IVec3],
) -> BuoyancyLoad {
    if density <= 0.0 || gravity <= 0.0 {
        return BuoyancyLoad::default();
    }
    let r = body_position.length();
    let up = if r > 0.0 { body_position / r } else { DVec3::Y };
    let cell_volume = craft.cell_volume();
    let mut force = DVec3::ZERO;
    let mut torque = DVec3::ZERO;
    let mut submerged_volume = 0.0;
    let mut draft = 0.0_f64;
    // Displacement = solid voxels (the hull; a shaped cell displaces its form's
    // volume fraction at its rotated centroid — WI 831, graded the same way full
    // cells are; a **shell** displaces only its skin volume at the skin centroid,
    // WI 836 — both arrive via `voxel_volume`/`voxel_centroid`) + enclosed
    // compartment cells (the air it encloses) as full cells, plus **face
    // panels** displacing their plate volume at their face centre (WI 824 —
    // cells are cubes; plates live on faces).
    for v in &craft.voxels {
        let local = craft.voxel_centroid(v) - com;
        let world = body_position + body_orientation * local;
        let fraction = cell_submerged_fraction(world, craft.cell_size, surface_radius, time);
        if fraction <= 0.0 {
            continue;
        }
        let displaced = craft.voxel_volume(v) * fraction; // the water this cell displaces
        let f = density * gravity * displaced * up;
        let arm = world - body_position; // offset from the centre of mass (the body integrates the CoM)
        force += f;
        torque += arm.cross(f);
        submerged_volume += displaced;
        draft = draft.max(surface_radius - world.length());
    }
    for &cell in enclosed {
        // An enclosed shaped member contributes its **air remainder** (WI 832) —
        // its solid part already displaced in the voxel loop above, so a fully
        // enclosed shaped *solid* cell totals exactly one cell. A **shell**
        // (WI 836) totals less: the remainder here is still its form's (fill is
        // not consulted — solid-for-topology), but the voxel loop displaced only
        // its skin; the interior is deliberately not a compartment and displaces
        // nothing. Empty members are all air (fraction 1, the pre-832
        // behaviour). Graded at the cell centre, the same approximation full
        // cells make.
        let air = craft
            .shape_at(cell)
            .map(|s| 1.0 - crate::shape::constants(s.form).volume)
            .unwrap_or(1.0);
        if air <= 0.0 {
            continue;
        }
        let local = (cell.as_dvec3() + DVec3::splat(0.5)) * craft.cell_size - com;
        let world = body_position + body_orientation * local;
        let fraction = cell_submerged_fraction(world, craft.cell_size, surface_radius, time);
        if fraction <= 0.0 {
            continue;
        }
        let displaced = cell_volume * air * fraction; // the water this cell displaces
        let f = density * gravity * displaced * up;
        let arm = world - body_position; // offset from the centre of mass (the body integrates the CoM)
        force += f;
        torque += arm.cross(f);
        submerged_volume += displaced;
        draft = draft.max(surface_radius - world.length());
    }
    let panel_volume = craft.panel_volume();
    for p in &craft.face_panels {
        let local = craft.face_center(p) - com;
        let world = body_position + body_orientation * local;
        let fraction = cell_submerged_fraction(world, craft.cell_size, surface_radius, time);
        if fraction <= 0.0 {
            continue;
        }
        let displaced = panel_volume * fraction;
        let f = density * gravity * displaced * up;
        let arm = world - body_position;
        force += f;
        torque += arm.cross(f);
        submerged_volume += displaced;
        draft = draft.max(surface_radius - world.length());
    }
    BuoyancyLoad {
        force,
        torque,
        submerged_volume,
        draft: draft.max(0.0),
    }
}

/// The enclosed airtight-compartment cells of a craft, flattened (WI 711) — the cells a hollow hull
/// displaces in addition to its shell. Computed via [`crate::compartments::compartments`]; cache the
/// result (e.g. on [`DivingCraft`]) rather than recomputing per sub-step.
pub fn enclosed_cells(craft: &VoxelCraft) -> Vec<IVec3> {
    compartments(craft)
        .compartments
        .iter()
        .flat_map(|c| c.cells.iter().copied())
        .collect()
}

/// A hull's **open** (un-sealed) cavity (WI 713): the interior air the hull holds out from the water up
/// to its open **rim**. Unlike a sealed compartment (WI 711, which displaces at *any* depth), an open
/// cavity floods when its rim submerges — an open boat floats on its held-out volume and **swamps** when
/// the gunwale goes under. `cells` are the bucket-interior air cells; `rim_cells` the topmost cavity
/// cells (the opening edge, where water spills in first). Empty for a sealed/solid hull.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OpenCavity {
    /// Interior air cells of the open cavity (the held-out volume).
    pub cells: Vec<IVec3>,
    /// The opening edge — the topmost cavity cells; the lowest of these in world space is where water
    /// first spills in (so a heeled hull ships water on the low side first).
    pub rim_cells: Vec<IVec3>,
}

/// Compute a hull's [`OpenCavity`] (WI 713): exterior-reachable empty cells that sit **inside** the hull
/// — a solid cell below them in their column (a floor), at or below the hull's top (under the gunwale) —
/// i.e. the bucket interior. Empty for a sealed hull (its interior is not exterior-reachable) or a solid
/// block. A first cut for **top-opening** hulls; side-hole openings below the waterline are a later item.
pub fn open_cavity(craft: &VoxelCraft) -> OpenCavity {
    let solid: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    if solid.is_empty() && craft.face_panels.is_empty() {
        return OpenCavity::default();
    }
    // Structure bounds cover solids and paneled boundaries (WI 824 — a hull can
    // be all plates). The **gunwale** is the top structural *cell* row: a
    // Y-normal plate is the ceiling of its owner cell (air resting on top of the
    // deck is outside, not a cavity), so panels contribute `p.cell.y`, never the
    // +unit side.
    let (mut lo, mut hi) = (IVec3::MAX, IVec3::MIN);
    let mut max_solid_y = i32::MIN;
    for &c in &solid {
        lo = lo.min(c);
        hi = hi.max(c);
        max_solid_y = max_solid_y.max(c.y);
    }
    for p in &craft.face_panels {
        lo = lo.min(p.cell);
        hi = hi.max(p.cell + p.axis.unit());
        max_solid_y = max_solid_y.max(p.cell.y);
    }
    let (elo, ehi) = (lo - IVec3::ONE, hi + IVec3::ONE);
    let in_bbox = |c: IVec3| {
        c.x >= elo.x && c.x <= ehi.x && c.y >= elo.y && c.y <= ehi.y && c.z >= elo.z && c.z <= ehi.z
    };
    let is_air = |c: IVec3| in_bbox(c) && !solid.contains(&c);
    let neighbours = [
        IVec3::X,
        IVec3::NEG_X,
        IVec3::Y,
        IVec3::NEG_Y,
        IVec3::Z,
        IVec3::NEG_Z,
    ];
    // Flood-fill the exterior (everything reachable from the border through air).
    let mut exterior = HashSet::new();
    let mut stack = Vec::new();
    for x in elo.x..=ehi.x {
        for y in elo.y..=ehi.y {
            for z in elo.z..=ehi.z {
                let c = IVec3::new(x, y, z);
                let border = x == elo.x
                    || x == ehi.x
                    || y == elo.y
                    || y == ehi.y
                    || z == elo.z
                    || z == ehi.z;
                if border && is_air(c) && exterior.insert(c) {
                    stack.push(c);
                }
            }
        }
    }
    while let Some(c) = stack.pop() {
        for off in neighbours {
            let n = c + off;
            if is_air(n) && !craft.boundary_sealed(&solid, c, off) && exterior.insert(n) {
                stack.push(n);
            }
        }
    }
    // The bucket interior: exterior-reachable air with a floor below it, under the
    // gunwale. A floor is any **sealed downward crossing** in the column — a solid
    // cell or a face panel (the WI 824 coverage predicate), so a plated bilge
    // holds water out exactly as a solid one does.
    let has_floor_below = |c: IVec3| {
        (lo.y..=c.y)
            .rev()
            .any(|y| craft.boundary_sealed(&solid, IVec3::new(c.x, y, c.z), IVec3::NEG_Y))
    };
    let mut cells: Vec<IVec3> = exterior
        .iter()
        .copied()
        .filter(|&c| c.y <= max_solid_y && has_floor_below(c))
        .collect();
    if cells.is_empty() {
        return OpenCavity::default();
    }
    cells.sort_by_key(|c| (c.y, c.x, c.z));
    let rim_y = cells.iter().map(|c| c.y).max().unwrap();
    let rim_cells = cells.iter().copied().filter(|c| c.y == rim_y).collect();
    OpenCavity { cells, rim_cells }
}

/// The buoyant **wrench** from a hull's [`OpenCavity`] (WI 713): each interior cell displaces graded
/// submerged water scaled by a **rim factor** — `clamp(rim_alt / cell, 0, 1)` where `rim_alt` is the
/// lowest rim cell's height above the local waterline. So the cavity displaces fully while the gunwale
/// is a cell above water and **ramps to zero (swamps) as the rim reaches the surface**. Per-cell at its
/// own location (a wrench), so it contributes a righting moment and a heeled hull ships water low-side
/// first. Zero for a sealed/empty cavity, in vacuum, or once swamped. Add to the shell
/// The open cavity's **rim factor** at a pose (WI 713/728): `1` while the gunwale (the **lowest** rim
/// cell) is a cell above the waterline (floating — the cavity holds air), ramping to `0` as the rim
/// submerges (swamped). It scales open-cavity displacement, and `1 - factor` is the share of the cavity
/// that has shipped water — the interior-water level the WI 718 viz raises as an open boat swamps. Zero
/// when there is no rim (no open cavity).
pub fn open_cavity_rim_factor(
    craft: &VoxelCraft,
    com: DVec3,
    body_position: DVec3,
    body_orientation: DQuat,
    surface_radius: f64,
    time: f64,
    open: &OpenCavity,
) -> f64 {
    if open.rim_cells.is_empty() {
        return 0.0;
    }
    let mut rim_alt = f64::INFINITY;
    for &c in &open.rim_cells {
        let local = (c.as_dvec3() + DVec3::splat(0.5)) * craft.cell_size - com;
        let world = body_position + body_orientation * local;
        let alt = world.length() - water_surface_radius(world, time, surface_radius);
        rim_alt = rim_alt.min(alt);
    }
    (rim_alt / craft.cell_size).clamp(0.0, 1.0)
}

/// [`buoyancy_wrench`]; the band-smoothing keeps the swamp continuous (no buoyancy cliff).
#[allow(clippy::too_many_arguments)]
pub fn open_cavity_load(
    craft: &VoxelCraft,
    com: DVec3,
    body_position: DVec3,
    body_orientation: DQuat,
    surface_radius: f64,
    time: f64,
    density: f64,
    gravity: f64,
    open: &OpenCavity,
) -> BuoyancyLoad {
    if density <= 0.0 || gravity <= 0.0 || open.cells.is_empty() {
        return BuoyancyLoad::default();
    }
    let r = body_position.length();
    let up = if r > 0.0 { body_position / r } else { DVec3::Y };
    let cell_volume = craft.cell_volume();
    let rim_factor = open_cavity_rim_factor(
        craft,
        com,
        body_position,
        body_orientation,
        surface_radius,
        time,
        open,
    );
    if rim_factor <= 0.0 {
        return BuoyancyLoad::default(); // swamped: the gunwale is under, the cavity has flooded
    }
    let mut force = DVec3::ZERO;
    let mut torque = DVec3::ZERO;
    let mut submerged_volume = 0.0;
    let mut draft = 0.0_f64;
    for &c in &open.cells {
        let local = (c.as_dvec3() + DVec3::splat(0.5)) * craft.cell_size - com;
        let world = body_position + body_orientation * local;
        let fraction = cell_submerged_fraction(world, craft.cell_size, surface_radius, time);
        if fraction <= 0.0 {
            continue;
        }
        let displaced = cell_volume * rim_factor * fraction;
        let f = density * gravity * displaced * up;
        let arm = world - body_position;
        force += f;
        torque += arm.cross(f);
        submerged_volume += displaced;
        draft = draft.max(surface_radius - world.length());
    }
    BuoyancyLoad {
        force,
        torque,
        submerged_volume,
        draft: draft.max(0.0),
    }
}

/// Heel/tilt angle of a body from upright: the angle (radians) between the craft's body-up axis
/// (`orientation · +Y`) and the local up. Zero when level; `π` when fully inverted. A pure
/// function of pose — the readout a boat HUD/telemetry surfaces (WI 705).
pub fn heel_angle(orientation: DQuat, up: DVec3) -> f64 {
    let body_up = orientation * DVec3::Y;
    body_up
        .normalize_or_zero()
        .dot(up.normalize_or_zero())
        .clamp(-1.0, 1.0)
        .acos()
}

/// Free-surface damping rate (WI 705): the dimensionless coefficient on the dissipative resistance
/// a hull feels working the water. The buoyant spring is conservative and the bulk drag acts on the
/// centre-of-mass velocity only, so heave and (especially) roll about the CoM would otherwise ring;
/// this is the physical loss (radiation + viscous) that settles them. Scale-relative — the force is
/// `∝ density · cell_area`, so it sizes itself to the craft and medium rather than being an absolute.
pub const FREE_SURFACE_DAMPING: f64 = 2.0;

/// The dissipative free-surface damping **wrench** about the centre of mass (WI 705): each submerged
/// cell opposes its **own** velocity component along the local up (heave + roll motion), with a
/// resistance `∝ density · cell_area · fraction`. Kept separate from [`buoyancy_wrench`] so the
/// hydrostatic force/draft/telemetry stay exactly the displaced weight; this only removes energy.
/// Strictly dissipative (power `Σ f·v ≤ 0`) and zero at rest, in vacuum, or out of the water.
///
/// Yaw damping (WI 730): the up-component term alone leaves **yaw** undamped — yaw sweeps cells
/// horizontally in the waterplane, where the up-component is ~zero — so a steered hull would spin in
/// place after the rudder centres. Each cell additionally opposes the **horizontal** part of its
/// *rotational* velocity (`angular_velocity × arm`, up-component removed). It is rotation-only (zero
/// when `angular_velocity` is zero) so it bleeds off yaw and the horizontal sweep of roll/pitch without
/// adding per-cell surge drag that would fight the thruster's forward drive; translation stays the job
/// of the bulk drag. Same scale-relative sizing, still strictly dissipative and zero at rest.
#[allow(clippy::too_many_arguments)]
pub fn free_surface_damping(
    craft: &VoxelCraft,
    com: DVec3,
    body_position: DVec3,
    body_orientation: DQuat,
    body_velocity: DVec3,
    angular_velocity: DVec3,
    surface_radius: f64,
    time: f64,
    density: f64,
    coefficient: f64,
) -> (DVec3, DVec3) {
    if density <= 0.0 || coefficient <= 0.0 {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let r = body_position.length();
    let up = if r > 0.0 { body_position / r } else { DVec3::Y };
    let cell_area = craft.cell_size * craft.cell_size; // a cell's waterplane footprint
    let mut force = DVec3::ZERO;
    let mut torque = DVec3::ZERO;
    for v in &craft.voxels {
        let local = (v.cell.as_dvec3() + DVec3::splat(0.5)) * craft.cell_size - com;
        let world = body_position + body_orientation * local;
        let fraction = cell_submerged_fraction(world, craft.cell_size, surface_radius, time);
        if fraction <= 0.0 {
            continue;
        }
        let arm = world - body_position;
        let v_cell = body_velocity + angular_velocity.cross(arm);
        let resistance = coefficient * density * cell_area * fraction;
        // Heave/roll/pitch: oppose the cell's velocity along local up.
        let v_up = v_cell.dot(up);
        let mut f = -resistance * v_up * up;
        // Yaw (WI 730): oppose the horizontal part of the cell's rotational velocity only, so a
        // steered hull bleeds off its yaw rate instead of spinning in place — without damping surge.
        let v_rot = angular_velocity.cross(arm);
        let v_rot_h = v_rot - v_rot.dot(up) * up;
        f -= resistance * v_rot_h;
        force += f;
        torque += arm.cross(f);
    }
    (force, torque)
}

/// The largest voxel cross-sectional area over the three axes — a conservative
/// frontal area for drag.
pub fn max_cross_section(craft: &VoxelCraft) -> f64 {
    [Axis::X, Axis::Y, Axis::Z]
        .into_iter()
        .flat_map(|axis| craft.area_curve(axis).into_iter().map(|(_, a)| a))
        .fold(0.0_f64, f64::max)
}

/// The fixed constants of a dive: the medium field, the central body, and the
/// craft's aero reference area + drag coefficient. All SI.
#[derive(Clone, Copy, Debug)]
pub struct DescentParams {
    /// The unified fluid-medium field (atmosphere + ocean).
    pub medium: FluidMedium,
    /// Central-body gravitational parameter (μ = G·M), m³/s².
    pub mu: f64,
    /// Reference surface radius (sea level), m.
    pub surface_radius: f64,
    /// Drag reference area, m².
    pub drag_area: f64,
    /// Drag coefficient (dimensionless).
    pub drag_coefficient: f64,
    /// Water-entry slamming coefficient (dimensionless, WI 700) — scales the transient
    /// impact load as the craft pierces the surface, above steady drag. `0.0` disables the
    /// slam (steady drag only).
    pub slam_coefficient: f64,
}

/// Point-mass gravitational force on `mass` at `position` (toward the origin).
fn gravity_force(mass: f64, position: DVec3, mu: f64) -> DVec3 {
    let r2 = position.length_squared();
    if r2 <= 0.0 || !r2.is_finite() {
        return DVec3::ZERO;
    }
    let r = r2.sqrt();
    -mu * mass * position / (r2 * r)
}

/// A net force + torque about the centre of mass — the contract currency of the active force
/// contributors (convergence Split B2, WI 737). Each contributor returns a `Wrench` (zero outside its
/// regime), and an assembly is their additive sum, so a shared force is defined once and felt in every
/// active path. `From<(force, torque)>` lets existing tuple-returning terms compose.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    pub force: DVec3,
    pub torque: DVec3,
}

impl Wrench {
    pub const ZERO: Self = Self {
        force: DVec3::ZERO,
        torque: DVec3::ZERO,
    };
}

impl std::ops::Add for Wrench {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self {
            force: self.force + o.force,
            torque: self.torque + o.torque,
        }
    }
}

impl std::ops::AddAssign for Wrench {
    fn add_assign(&mut self, o: Self) {
        self.force += o.force;
        self.torque += o.torque;
    }
}

impl From<(DVec3, DVec3)> for Wrench {
    fn from((force, torque): (DVec3, DVec3)) -> Self {
        Self { force, torque }
    }
}

/// The output of the shared core contributor: the core wrench, the medium sample at the craft, and the
/// buoyancy load (callers read `submerged_volume` for the slam gate).
#[derive(Clone, Copy, Debug)]
pub struct CoreWrench {
    pub wrench: Wrench,
    pub sample: FluidSample,
    pub buoyancy: BuoyancyLoad,
}

/// The **shared, self-gating core** of every active force path (convergence Split B2, WI 737):
/// gravity + drag + distributed buoyancy (righting wrench) + free-surface damping, all from the one
/// medium field. Each term is zero outside its regime (buoyancy/damping vanish out of water, drag at
/// rest/in vacuum), so this is safe to run on any craft. Returns the core wrench, the medium sample,
/// and the buoyancy load. `descent_step`, `glide_step`, and `flight_step` compose their own terms
/// (slam / lift / thrust / attitude / …) on top of this.
#[allow(clippy::too_many_arguments)]
pub fn core_active_wrench(
    craft: &VoxelCraft,
    com: DVec3,
    body: &crate::active::ActiveBody,
    medium: &FluidMedium,
    surface_radius: f64,
    mu: f64,
    drag_area: f64,
    drag_coefficient: f64,
    enclosed: &[IVec3],
) -> CoreWrench {
    let r = body.position.length();
    let altitude = r - surface_radius;
    let sample = medium.sample_altitude(altitude);
    let g_local = if r > 0.0 { mu / (r * r) } else { 0.0 };

    let gravity = gravity_force(body.mass, body.position, mu);
    let drag = drag_force(&sample, body.velocity, drag_area, drag_coefficient);
    let buoyancy = buoyancy_wrench(
        craft,
        com,
        body.position,
        body.orientation,
        surface_radius,
        0.0, // calm water (WI 705 seam): wave-time threads sim time here
        sample.density,
        g_local,
        enclosed,
    );
    let (damp_f, damp_t) = free_surface_damping(
        craft,
        com,
        body.position,
        body.orientation,
        body.velocity,
        body.angular_velocity(),
        surface_radius,
        0.0,
        sample.density,
        FREE_SURFACE_DAMPING,
    );

    CoreWrench {
        wrench: Wrench {
            force: gravity + drag + buoyancy.force + damp_f,
            torque: buoyancy.torque + damp_t,
        },
        sample,
        buoyancy,
    }
}

/// Advance the active body one step under **gravity + drag + buoyancy**, all
/// drawn from the one medium field, and return the medium sample at the craft
/// (so the caller knows the medium and ambient pressure). `com` is the craft's
/// centre of mass (constant in the body frame; pass it once rather than redoing
/// the eigensolve per sub-step).
pub fn descent_step(
    body: &mut crate::active::ActiveBody,
    craft: &VoxelCraft,
    com: DVec3,
    enclosed: &[IVec3],
    params: &DescentParams,
    dt: f64,
) -> FluidSample {
    let r = body.position.length();
    let up = if r > 0.0 { body.position / r } else { DVec3::Y };

    // Shared core (WI 737): gravity + drag + distributed righting buoyancy + free-surface damping.
    let core = core_active_wrench(
        craft,
        com,
        body,
        &params.medium,
        params.surface_radius,
        params.mu,
        params.drag_area,
        params.drag_coefficient,
        enclosed,
    );
    // Water-entry slam (WI 700): a transient impact while the craft straddles the surface. The gate
    // fraction is over the **total displaceable** volume (solid + enclosed, WI 711), so it stays in
    // [0,1].
    let displaceable = craft.occupied_volume() + enclosed.len() as f64 * craft.cell_volume();
    let submerged_fraction = if displaceable > 0.0 {
        core.buoyancy.submerged_volume / displaceable
    } else {
        0.0
    };
    let water_density = params.medium.sample_altitude(-1.0).density;
    let slam = entry_impact_force(
        water_density,
        body.velocity,
        DVec3::ZERO, // calm water: still surface (WI 705 forward hook #2)
        up,
        params.drag_area,
        submerged_fraction,
        params.slam_coefficient,
    );

    let w = core.wrench + Wrench::from((slam, DVec3::ZERO));
    body.integrate_wrench(w.force, w.torque, dt);
    core.sample
}

/// A unit vector along an [`Axis`].
fn axis_unit(axis: Axis) -> DVec3 {
    match axis {
        Axis::X => DVec3::X,
        Axis::Y => DVec3::Y,
        Axis::Z => DVec3::Z,
    }
}

/// The component of `v` along an [`Axis`].
fn axis_component(v: DVec3, axis: Axis) -> f64 {
    match axis {
        Axis::X => v.x,
        Axis::Y => v.y,
        Axis::Z => v.z,
    }
}

/// The fixed constants of a **gliding** descent: a [`DescentParams`] plus the aero
/// terms that turn a ballistic fall into a glide — lift, the transonic wave drag,
/// the static (weathervaning) pitching moment, and aerodynamic pitch damping. All
/// derived from the **same** voxel `area_curve` the drag uses; medium-agnostic
/// (the [`FluidSample`] parameterises every term), so lift/wave-drag vanish in
/// vacuum and wave drag vanishes in liquid, with no branch on medium identity.
#[derive(Clone, Copy, Debug)]
pub struct GlideParams {
    /// The ballistic descent constants (gravity + drag + buoyancy).
    pub descent: DescentParams,
    /// Lift / wave-drag reference area, m².
    pub lift_area: f64,
    /// Abruptness of the area curve along the forward axis (drives wave drag).
    pub area_ruling_factor: f64,
    /// Body-frame longitudinal ("forward") unit axis — the craft's nose direction.
    pub forward_local: DVec3,
    /// Body-frame offset from the centre of mass to the centre of pressure, m
    /// (along `forward_local`). Aft of the CoM ⇒ statically stable.
    pub cop_offset_local: DVec3,
    /// Aerodynamic pitch-damping coefficient (dimensionless).
    pub pitch_damping: f64,
    /// Characteristic length for the pitch-damping moment, m.
    pub damping_length: f64,
}

impl GlideParams {
    /// Builds glide parameters for a craft, taking `forward` as the longitudinal
    /// axis. Precomputes the lift reference area (the drag reference area), the
    /// area-ruling factor and the centre-of-pressure offset from the craft's own
    /// `area_curve` and centre of mass — so the per-sub-step `glide_step` does no
    /// geometry work. `pitch_damping` and `damping_length` default to mild,
    /// stable values the caller may override.
    pub fn for_craft(descent: DescentParams, craft: &VoxelCraft, forward: Axis) -> Self {
        let curve = craft.area_curve(forward);
        let area_ruling_factor = aero::area_ruling_factor(&curve);
        let cop = aero::center_of_pressure(&curve, craft.cell_size);
        let com = craft
            .mass_properties()
            .map(|mp| axis_component(mp.center_of_mass, forward))
            .unwrap_or(0.0);
        let unit = axis_unit(forward);
        Self {
            lift_area: descent.drag_area,
            area_ruling_factor,
            forward_local: unit,
            cop_offset_local: (cop - com) * unit,
            pitch_damping: 0.5,
            damping_length: 1.0,
            descent,
        }
    }
}

/// Advance the active body one step under **gravity + drag + buoyancy + lift +
/// transonic wave drag**, with a static (weathervaning) pitching moment and
/// aerodynamic pitch damping — the gliding counterpart to [`descent_step`]. At a
/// nonzero angle of attack the lift bends the path away from a pure fall (a glide)
/// and the restoring moment + damping trim the craft toward the flow. Every aero
/// term is drawn from the one medium sample, so all vanish appropriately in
/// vacuum/liquid with no medium-identity branch. Returns the medium sample.
///
/// `external` is a world-frame wrench `(force, torque about the CoM)` summed with the
/// aero/hydro forces **before** the single integration step — the seam through which
/// device forces enter (marine propulsion, WI 708). Pass `(DVec3::ZERO, DVec3::ZERO)`
/// for none; the result is then identical to the pure aero/hydro descent.
#[allow(clippy::too_many_arguments)]
pub fn glide_step(
    body: &mut crate::active::ActiveBody,
    craft: &VoxelCraft,
    com: DVec3,
    enclosed: &[IVec3],
    params: &GlideParams,
    external: (DVec3, DVec3),
    dt: f64,
) -> FluidSample {
    let p = &params.descent;
    let r = body.position.length();
    let up = if r > 0.0 { body.position / r } else { DVec3::Y };

    // Shared core (WI 737): gravity + drag + distributed righting buoyancy + free-surface damping.
    let core = core_active_wrench(
        craft,
        com,
        body,
        &p.medium,
        p.surface_radius,
        p.mu,
        p.drag_area,
        p.drag_coefficient,
        enclosed,
    );
    let sample = core.sample;

    // Aero forces from the one area curve: lift ⊥ to the flow, transonic wave drag.
    let forward_world = body.orientation * params.forward_local;
    let lift = aero::lift_force(&sample, body.velocity, forward_world, params.lift_area);
    let wave = aero::wave_drag_force(
        &sample,
        body.velocity,
        params.area_ruling_factor,
        params.lift_area,
    );

    // Moment: lift acting at the centre of pressure (static stability) + damping.
    let cop_world = body.orientation * params.cop_offset_local;
    let restoring = aero::pitching_moment(cop_world, lift);
    let omega = body.angular_velocity();
    let damping = aero::pitch_damping_moment(
        &sample,
        body.velocity.length(),
        omega,
        params.lift_area,
        params.damping_length,
        params.pitch_damping,
    );

    // Water-entry slam (WI 700): a transient impact while the craft straddles the surface,
    // added to the central forces (same gate as the ballistic descent). The fraction is over the
    // total displaceable volume (solid + enclosed, WI 711).
    let displaceable = craft.occupied_volume() + enclosed.len() as f64 * craft.cell_volume();
    let submerged_fraction = if displaceable > 0.0 {
        core.buoyancy.submerged_volume / displaceable
    } else {
        0.0
    };
    let water_density = p.medium.sample_altitude(-1.0).density;
    let slam = entry_impact_force(
        water_density,
        body.velocity,
        DVec3::ZERO, // calm water: still surface (WI 705 forward hook #2)
        up,
        p.drag_area,
        submerged_fraction,
        p.slam_coefficient,
    );

    // Compose: core + aero (lift/wave force, restoring/damping moment) + slam + the external
    // (marine/ballast/open-cavity) wrench.
    let w = core.wrench
        + Wrench::from((lift + wave + slam, restoring + damping))
        + Wrench::from(external);
    body.integrate_wrench(w.force, w.torque, dt);
    sample
}

/// The signed altitude of an on-rails craft at time `t` (planar orbit embedded in
/// the z=0 plane, per the WI 508 bridge).
pub fn rails_altitude(orbit: &Orbit, t: f64, surface_radius: f64) -> f64 {
    orbit.position(t).length() - surface_radius
}

/// The atmospheric-entry interface: the altitude below which an on-rails craft is
/// dropped into active physics.
#[derive(Resource, Clone, Copy, Debug)]
pub struct EntryInterface {
    /// Reference surface radius, m.
    pub surface_radius: f64,
    /// Entry altitude above the surface, m.
    pub altitude: f64,
}

/// Automatically drops an on-rails craft into the active gear at atmospheric
/// entry, by emitting `Command::SetGear(Active)` when its altitude falls below
/// the [`EntryInterface`]. Composes with WI 508's `HandoffPlugin`, which performs
/// the actual wake. This is the automatic trigger WI 508 deferred.
pub struct DiveTriggerPlugin {
    /// The entry interface to install.
    pub interface: EntryInterface,
}

impl Plugin for DiveTriggerPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(self.interface).add_systems(
            Update,
            auto_drop_to_active.in_set(crate::sim::SimSystems::Trigger),
        );
        crate::sim::order_sim_systems(app);
    }
}

fn auto_drop_to_active(
    clock: Res<SimClock>,
    interface: Res<EntryInterface>,
    mut writer: MessageWriter<Command>,
    crafts: Query<&Craft>,
) {
    for craft in &crafts {
        if rails_altitude(&craft.orbit, clock.time, interface.surface_radius) < interface.altitude {
            // Atmospheric entry forces a drop out of warp (the warp filter): reset
            // to real time so the active descent is not handed a craft deep inside
            // dense air, then switch to the active gear.
            if clock.warp != 1.0 {
                writer.write(Command::SetWarp(1.0));
            }
            writer.write(Command::SetGear(GearKind::Active));
        }
    }
}

/// The craft's physical descent description, carried on the entity **across both
/// gears** so the active-gear descent driver can advance it after a wake (WI 527).
/// Holds the voxel craft, its (constant body-frame) centre of mass, and the glide
/// parameters precomputed once.
#[derive(Component, Clone)]
pub struct DivingCraft {
    /// The voxel craft (drag/buoyancy/lift geometry source).
    pub craft: VoxelCraft,
    /// Centre of mass, body frame (metres).
    pub com: DVec3,
    /// Precomputed gliding-descent parameters.
    pub glide: GlideParams,
    /// Cached enclosed airtight-compartment cells (WI 711) — the hull's enclosed air, displaced for
    /// buoyancy alongside the solid voxels so a hollow hull floats. Computed once (geometry is fixed
    /// across a descent); empty for a solid craft.
    pub enclosed: Vec<IVec3>,
    /// Cached **open** cavity (WI 713) — the interior an *un-sealed* (open-top) hull holds out from the
    /// water up to its rim. Displaced (via [`open_cavity_load`]) until the rim submerges, then swamps.
    /// Empty for a sealed or solid hull. Computed once; geometry is fixed across a descent.
    pub open: OpenCavity,
}

impl DivingCraft {
    /// Build a diving craft, computing and caching its enclosed-compartment cells (WI 711) and open
    /// cavity (WI 713) from the voxel geometry. Prefer this over a struct literal so the caches are
    /// never forgotten.
    pub fn new(craft: VoxelCraft, com: DVec3, glide: GlideParams) -> Self {
        let enclosed = enclosed_cells(&craft);
        let open = open_cavity(&craft);
        Self {
            craft,
            com,
            glide,
            enclosed,
            open,
        }
    }
}

/// The convective heat-scale for the `-- dive` re-entry. **It is now `1.0` — the
/// fully-physical model, no balance fudge.** The journey: WI 691's tame lob needed a
/// 250× scalar to show heat; WI 693 (a genuine ~7 km/s orbital entry, heating ∝ v³)
/// dropped it to ~4; WI 692 (a realistic thin skin, depth from thermal diffusivity)
/// and WI 688 (the ablative nose that survives the thin skin by ablating) retired the
/// rest. Heating is the physical `√ρ·v³`. The calibration test brackets the working
/// window (nose ablates and survives, hull < `max_temp`, ≈[0.55, >1.5]); 1.0 sits
/// comfortably inside. Kept as a knob so a scenario can still dial difficulty.
pub const DIVE_HEAT_SCALE: f64 = 1.0;

/// Re-entry **thermal state** carried on a diving craft (WI 691). When present on
/// an entity alongside [`DivingCraft`], [`advance_descent`] steps the two-node
/// thermal model ([`crate::thermal`]) each sub-step using the same medium sample and
/// body motion the descent uses — so a craft heats through re-entry. The
/// `heat_scale` is a **scenario balance scalar** over the physical heating shape
/// (the `-- dive` uses it to make its tame entry visibly consequential without
/// changing the physical law). Opt-in: a diving craft without this component simply
/// does not heat.
#[derive(Component, Clone)]
pub struct CraftThermal {
    /// The per-voxel two-node thermal state.
    pub state: crate::thermal::ThermalState,
    /// Radiative-sink (environment) temperature, K.
    pub env_temp: f64,
    /// Convective-flux balance scalar (1.0 = pure physical).
    pub heat_scale: f64,
}

impl CraftThermal {
    /// A thermal state initialised to `ambient`, radiating to `env_temp`, with the
    /// given convective `heat_scale`.
    pub fn new(craft: &VoxelCraft, ambient: f64, env_temp: f64, heat_scale: f64) -> Self {
        Self {
            state: crate::thermal::ThermalState::new(craft, ambient),
            env_temp,
            heat_scale,
        }
    }

    /// The hottest skin temperature (K), whether any voxel has reached its material
    /// limit, and the remaining ablative-shield fraction (`None` if no ablator) — the
    /// re-entry gauges for the HUD/telemetry (WI 688).
    pub fn readout(&self, craft: &VoxelCraft) -> (f64, bool, Option<f64>) {
        (
            self.state.max_skin_temp(),
            self.state.any_over_limit(craft),
            self.state.ablator_fraction_remaining(craft),
        )
    }
}

/// Drives the **active gear's aero/descent forces** (WI 527). Each frame it
/// sub-steps [`glide_step`] on every active craft carrying a [`DivingCraft`], so a
/// craft woken into the active gear inside a fluid experiences gravity + drag +
/// buoyancy + lift + the pitching moment **in the shared schedule** — the dive runs
/// on the pipeline instead of a scene hand-driving the integrator. Compose with
/// `HandoffPlugin`/`DiveTriggerPlugin`, and use it **instead of**
/// [`crate::active::ActivePlugin`] for diving craft, since `glide_step` already
/// includes gravity (running both would double-integrate). Fixed sub-step with a
/// per-frame cap (the active-vehicle stability budget); a bounded accumulator
/// avoids a spiral of death under load.
pub struct DescentPlugin {
    /// Fixed integration sub-step, seconds.
    pub substep_dt: f64,
    /// Maximum sub-steps integrated per frame.
    pub max_substeps: u32,
}

#[derive(Resource)]
struct DescentSubstep {
    dt: f64,
    max: u32,
    accumulator: f64,
}

impl Plugin for DescentPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(DescentSubstep {
            dt: self.substep_dt,
            max: self.max_substeps,
            accumulator: 0.0,
        })
        .add_systems(Update, advance_descent.in_set(crate::sim::SimSystems::Step));
        crate::sim::order_sim_systems(app);
    }
}

#[allow(clippy::type_complexity)]
fn advance_descent(
    time: Res<Time>,
    clock: Res<SimClock>,
    mut sub: ResMut<DescentSubstep>,
    mut bodies: Query<(
        &mut crate::active::ActiveBody,
        &DivingCraft,
        Option<&mut CraftThermal>,
        Option<&mut crate::marine::MarinePropulsion>,
        Option<&mut crate::ballast::Ballast>,
        Option<&crate::marine::Rudder>,
    )>,
) {
    if clock.paused {
        return;
    }
    sub.accumulator += time.delta_secs_f64() * clock.warp;
    // Bound the backlog to one frame's worth of sub-steps (no spiral of death).
    let cap = sub.max as f64 * sub.dt;
    if sub.accumulator > cap {
        sub.accumulator = cap;
    }
    let dt = sub.dt;
    let mut n = 0;
    while sub.accumulator >= dt && n < sub.max {
        for (mut body, dc, thermal, marine, ballast, rudder) in &mut bodies {
            // Marine propulsion (WI 708): a screw's thrust wrench, scaled by the medium
            // density at each thruster, drawn from its tanks — the external force into
            // `glide_step`. Absent component ⇒ zero (the dive path is unaffected).
            let mut external = if let Some(mut mp) = marine {
                mp.thrust_step(
                    &dc.glide.descent.medium,
                    dc.glide.descent.surface_radius,
                    body.position,
                    body.orientation,
                    dc.com,
                    dt,
                )
            } else {
                (DVec3::ZERO, DVec3::ZERO)
            };
            // Rudder (WI 725): a hydrodynamic steering wrench from the water flow — speed-
            // dependent yaw, summed into the same external force. Works coasting/unpowered.
            if let Some(r) = rudder {
                let (rf, rt) = r.wrench(
                    &dc.glide.descent.medium,
                    dc.glide.descent.surface_radius,
                    body.position,
                    body.orientation,
                    body.velocity,
                    dc.com,
                );
                external.0 += rf;
                external.1 += rt;
            }
            // Ballast (WI 709): step fill/blow, fold the tank water mass + CoM into the
            // body on the floodwater precedent, and use the **wet** CoM for the descent
            // (so net buoyancy flips sign as it floods and it sits lower / trims). The
            // ballast water is the liquid the tanks sit in (sampled at depth, so it is
            // inert above an ocean / in vacuum). Absent component ⇒ the dry mass/CoM.
            let com = if let Some(mut b) = ballast {
                b.step(dt);
                let water_density = dc.glide.descent.medium.sample_altitude(-1.0).density;
                let wet = b.wet_mass(dc.com, water_density);
                body.mass = wet.mass;
                wet.center_of_mass
            } else {
                dc.com
            };
            // Open-boat displacement (WI 713): an un-sealed hull's held-out volume buoys it until the
            // rim submerges, then swamps. Summed into the external wrench (about the same `com` the
            // glide uses). Empty cavity (sealed/solid hull) ⇒ zero, so sealed buoyancy is unchanged.
            if !dc.open.cells.is_empty() {
                let p = &dc.glide.descent;
                let r = body.position.length();
                let g_local = if r > 0.0 { p.mu / (r * r) } else { 0.0 };
                let density = p.medium.sample_altitude(r - p.surface_radius).density;
                let open = open_cavity_load(
                    &dc.craft,
                    com,
                    body.position,
                    body.orientation,
                    p.surface_radius,
                    0.0,
                    density,
                    g_local,
                    &dc.open,
                );
                external.0 += open.force;
                external.1 += open.torque;
            }
            let sample = glide_step(
                &mut body,
                &dc.craft,
                com,
                &dc.enclosed,
                &dc.glide,
                external,
                dt,
            );
            // A craft carrying thermal state heats from the same medium sample and
            // motion the descent just used (WI 691) — a passive overlay (no force
            // feedback this slice), so the trajectory is unchanged.
            if let Some(mut th) = thermal {
                let env = th.env_temp;
                let scale = th.heat_scale;
                th.state.step_scaled(
                    &dc.craft,
                    &sample,
                    body.velocity,
                    body.orientation,
                    env,
                    dt,
                    scale,
                );
            }
        }
        sub.accumulator -= dt;
        n += 1;
    }
}

#[cfg(test)]
mod tests;
