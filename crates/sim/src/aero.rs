//! FAR-style aerodynamics: lift, stability, and transonic area-ruling (WI 521).
//!
//! Completes the design's cross-section-based aero module. The dive (WI 509)
//! already takes **drag** from the voxel `area_curve`; this adds **lift** and a
//! **pitching/stability** moment (thin-airfoil, validated against the 2π
//! lift-slope) and a **transonic area-ruling** wave drag — all from the *one* area
//! curve and the *one* [`FluidSample`], the medium parameterising them:
//!
//! - vacuum (ρ=0) → no aero;
//! - any dense fluid → lift (hydrodynamic lift works in water too);
//! - a **compressible** medium (gas) → Mach and the transonic wave-drag rise;
//!   water is treated incompressible (the design disables it) so wave drag is
//!   exactly zero there.
//!
//! Parameterized thin-airfoil / area-rule aero — not a panel or CFD solve (those
//! stay quarantined spikes). Headless; the wind-tunnel scene lives in the app.

use crate::fluid::{FluidSample, MediumKind};
use crate::voxel::VoxelCraft;
use glam::{DVec3, IVec3};
use std::collections::HashSet;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The six axis-aligned face offsets / outward normals of a cubic cell.
const FACE_OFFSETS: [IVec3; 6] = [
    IVec3::new(1, 0, 0),
    IVec3::new(-1, 0, 0),
    IVec3::new(0, 1, 0),
    IVec3::new(0, -1, 0),
    IVec3::new(0, 0, 1),
    IVec3::new(0, 0, -1),
];

/// One voxel's exposed-face geometry for a given flow direction (WI 687) — the
/// directional generalization of [`VoxelCraft::area_curve`] /
/// [`crate::medium::max_cross_section`], and the aero-derived output the thermal
/// model consumes for convective heating (so thermal does not re-derive the
/// lattice itself — design resolution T3/T4).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoxelExposure {
    /// The voxel's lattice cell.
    pub cell: IVec3,
    /// Total exposed skin area (faces bordering empty space), m².
    pub exposed_area: f64,
    /// Windward-projected exposed area, m²: `Σ face_area · max(0, n · flow_dir)`
    /// over the voxel's exposed faces. Zero for interior or fully-leeward voxels.
    pub windward_area: f64,
}

/// Per-voxel exposed and windward-projected areas for a flow direction expressed
/// in the craft's **local** frame (the direction the craft moves through the
/// medium). A face is *exposed* when its neighbouring cell is empty, and *windward*
/// in proportion to how directly its outward normal faces the oncoming flow
/// (`n · flow_dir > 0`). `flow_dir` need not be unit; a zero/degenerate direction
/// yields zero windward area everywhere (no convective loading at rest).
///
/// **Windward shadowing (WI 697).** A voxel standing in the aerodynamic shadow of an
/// upstream cell — a shield in front of it, possibly across a gap — has its windward
/// area attenuated by [`OCCLUSION_RESIDUAL`], so a body behind a heat shield is
/// physically cooler rather than reliant on a calibrated heat scale. *Adjacent*
/// shadowing is already handled by face culling (a directly-trailing voxel's leading
/// face is interior, so it carries no windward area); this adds the non-adjacent /
/// standoff case via an upstream ray-march. Pure geometry over the lattice — the
/// cross-section aero already owns this domain.
pub fn windward_faces(craft: &VoxelCraft, flow_dir: DVec3) -> Vec<VoxelExposure> {
    let occupied: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    let cell_area = craft.cell_size * craft.cell_size;
    let f = flow_dir.normalize_or_zero();
    // The occlusion march can cross the craft in at most this many cell steps, so it
    // always terminates.
    let max_steps = lattice_span(&occupied);
    craft
        .voxels
        .iter()
        .map(|v| {
            let mut exposed_area = 0.0;
            let mut windward_area = 0.0;
            for off in FACE_OFFSETS {
                if occupied.contains(&(v.cell + off)) {
                    continue; // interior face between two occupied cells
                }
                exposed_area += cell_area;
                windward_area += cell_area * off.as_dvec3().dot(f).max(0.0);
            }
            // WI 697: attenuate the windward heating of a voxel that sits behind an
            // upstream blocker along the flow (its leading surface is in the wake).
            if windward_area > 0.0 && occluded_upstream(v.cell, f, &occupied, max_steps) {
                windward_area *= OCCLUSION_RESIDUAL;
            }
            VoxelExposure {
                cell: v.cell,
                exposed_area,
                windward_area,
            }
        })
        .collect()
}

/// Residual share of windward heating retained by a fully flow-shadowed voxel (WI 697) —
/// a wake is cooler than the stagnation surface, but not perfectly cold.
const OCCLUSION_RESIDUAL: f64 = 0.1;

/// A safe upper bound (in cell steps) on crossing the occupied lattice along any straight
/// line: the summed bounding-box span over the three axes. Guarantees the occlusion march
/// terminates. Zero for an empty lattice.
fn lattice_span(occupied: &HashSet<IVec3>) -> i32 {
    if occupied.is_empty() {
        return 0;
    }
    let mut lo = IVec3::splat(i32::MAX);
    let mut hi = IVec3::splat(i32::MIN);
    for c in occupied {
        lo = lo.min(*c);
        hi = hi.max(*c);
    }
    let span = hi - lo;
    span.x + span.y + span.z + 3
}

/// Whether an occupied cell lies upstream of `cell` along the flow (the `+f` direction) —
/// i.e. `cell` is in that cell's aerodynamic shadow (WI 697). Marches cell-by-cell toward
/// the oncoming flow with a 3D DDA, bounded by `max_steps`. `f` is assumed normalized;
/// a zero direction (no flow) is never shadowed.
fn occluded_upstream(cell: IVec3, f: DVec3, occupied: &HashSet<IVec3>, max_steps: i32) -> bool {
    let step = IVec3::new(axis_step(f.x), axis_step(f.y), axis_step(f.z));
    if step == IVec3::ZERO {
        return false;
    }
    // Parametric distance to cross one cell on each axis (∞ where the flow has no
    // component); from the cell centre the first boundary is half a cell away.
    let t_delta = DVec3::new(axis_tdelta(f.x), axis_tdelta(f.y), axis_tdelta(f.z));
    let mut t_max = t_delta * 0.5;
    let mut cur = cell;
    for _ in 0..max_steps {
        if t_max.x <= t_max.y && t_max.x <= t_max.z {
            cur.x += step.x;
            t_max.x += t_delta.x;
        } else if t_max.y <= t_max.z {
            cur.y += step.y;
            t_max.y += t_delta.y;
        } else {
            cur.z += step.z;
            t_max.z += t_delta.z;
        }
        if occupied.contains(&cur) {
            return true;
        }
    }
    false
}

/// Integer step direction for a flow component: ±1, or 0 when the component is zero
/// (`f64::signum` returns ±1 even for 0.0, so it cannot be used here).
fn axis_step(c: f64) -> i32 {
    if c > 0.0 {
        1
    } else if c < 0.0 {
        -1
    } else {
        0
    }
}

/// Parametric distance to cross one cell along an axis with flow component `c` (`1/|c|`),
/// or infinity when the flow has no component on that axis.
fn axis_tdelta(c: f64) -> f64 {
    if c != 0.0 {
        1.0 / c.abs()
    } else {
        f64::INFINITY
    }
}

/// Ratio of specific heats for air (diatomic), for the speed of sound.
const GAMMA: f64 = 1.4;
/// Stall angle of attack, radians (~15°).
const STALL: f64 = 0.26;
/// Critical Mach below which there is no wave drag.
const M_CRIT: f64 = 0.8;

/// Thin-airfoil lift coefficient as a function of angle of attack (radians).
/// Odd in `α`, with slope `2π` near zero (the classic thin-airfoil result) and a
/// stall rollover past [`STALL`]. Bounded for all `α`.
pub fn lift_coefficient(alpha: f64) -> f64 {
    let a = alpha.abs().min(FRAC_PI_2);
    let peak = TAU * STALL; // 2π·α at the stall angle
    let cl = if a <= STALL {
        TAU * a
    } else {
        // Post-stall: decline from the peak toward 40% of it by 90°.
        let t = ((a - STALL) / (FRAC_PI_2 - STALL)).clamp(0.0, 1.0);
        peak * (1.0 - 0.6 * t)
    };
    cl * alpha.signum()
}

/// Angle of attack (radians, `[0, π/2]`) between the relative velocity and the
/// body's forward axis — the acute angle, so reversed flow is handled.
fn angle_of_attack(velocity: DVec3, body_forward: DVec3) -> f64 {
    let v = velocity.normalize_or_zero();
    let f = body_forward.normalize_or_zero();
    if v == DVec3::ZERO || f == DVec3::ZERO {
        return 0.0;
    }
    let ang = f.dot(v).clamp(-1.0, 1.0).acos();
    if ang > FRAC_PI_2 {
        PI - ang
    } else {
        ang
    }
}

/// Aero/hydro **lift**: `½ρv²·Cl(α)·A` perpendicular to the relative velocity, in
/// the plane of the velocity and the body axis, toward the body's forward side.
/// Zero in vacuum or at rest; present in any dense fluid (water included).
pub fn lift_force(sample: &FluidSample, velocity: DVec3, body_forward: DVec3, area: f64) -> DVec3 {
    let speed = velocity.length();
    if speed <= 0.0 || sample.density <= 0.0 {
        return DVec3::ZERO;
    }
    let vd = velocity / speed;
    let f = body_forward.normalize_or_zero();
    // Component of the body axis perpendicular to the flow = the lift direction.
    let perp = f - f.dot(vd) * vd;
    let lift_dir = perp.normalize_or_zero();
    if lift_dir == DVec3::ZERO {
        return DVec3::ZERO; // axis aligned with flow: no lift
    }
    let alpha = angle_of_attack(velocity, body_forward);
    let cl = lift_coefficient(alpha);
    0.5 * sample.density * speed * speed * cl * area * lift_dir
}

/// Speed of sound in the medium, m/s — `√(γP/ρ)` for a **compressible gas**
/// (atmosphere). `None` for liquid (incompressible by design) and vacuum, which
/// is what gates wave drag off there.
pub fn sound_speed(sample: &FluidSample) -> Option<f64> {
    match sample.medium {
        MediumKind::Atmosphere if sample.density > 0.0 && sample.pressure > 0.0 => {
            Some((GAMMA * sample.pressure / sample.density).sqrt())
        }
        _ => None,
    }
}

/// Mach number, or `None` in an incompressible/vacuum medium.
pub fn mach(sample: &FluidSample, speed: f64) -> Option<f64> {
    sound_speed(sample).map(|a| speed / a)
}

/// A measure of the area curve's **abruptness** — the normalised squared
/// variation of the cross-sectional area along the body. Small for a smooth
/// (area-ruled) taper, large for an abrupt body. Drives the wave-drag magnitude.
pub fn area_ruling_factor(area_curve: &[(i32, f64)]) -> f64 {
    if area_curve.len() < 2 {
        return 0.0;
    }
    let amax = area_curve.iter().map(|&(_, a)| a).fold(0.0_f64, f64::max);
    if amax <= 0.0 {
        return 0.0;
    }
    let var: f64 = area_curve
        .windows(2)
        .map(|w| (w[1].1 - w[0].1).powi(2))
        .sum();
    var / (amax * amax)
}

/// Transonic wave-drag coefficient: zero below [`M_CRIT`], a bump peaking near
/// Mach 1.1, declining supersonically, scaled by the area-ruling factor.
pub fn wave_drag_coefficient(mach: f64, area_ruling_factor: f64) -> f64 {
    if mach < M_CRIT {
        return 0.0;
    }
    let bump = (-((mach - 1.1) / 0.3).powi(2)).exp();
    area_ruling_factor * bump
}

/// Wave-drag force from transonic area-ruling: opposes the velocity, and is
/// **exactly zero** in an incompressible (water) or vacuum medium (no Mach).
pub fn wave_drag_force(
    sample: &FluidSample,
    velocity: DVec3,
    area_ruling_factor: f64,
    area: f64,
) -> DVec3 {
    let speed = velocity.length();
    if speed <= 0.0 {
        return DVec3::ZERO;
    }
    let Some(m) = mach(sample, speed) else {
        return DVec3::ZERO; // incompressible/vacuum: no wave drag
    };
    let cd = wave_drag_coefficient(m, area_ruling_factor);
    -0.5 * sample.density * speed * speed * cd * area * (velocity / speed)
}

/// Centre of pressure along the body axis, m — the area-weighted centroid of the
/// area curve (`Σ station·area / Σ area`, scaled to metres). The cross-section's
/// "balance point", where the aero force effectively acts.
pub fn center_of_pressure(area_curve: &[(i32, f64)], cell_size: f64) -> f64 {
    let total: f64 = area_curve.iter().map(|&(_, a)| a).sum();
    if total <= 0.0 {
        return 0.0;
    }
    let weighted: f64 = area_curve.iter().map(|&(s, a)| (s as f64 + 0.5) * a).sum();
    (weighted / total) * cell_size
}

/// Pitching moment about the centre of mass from an aero force acting at the
/// centre of pressure: `(cop − com) × force`. Restoring (weathervaning) when the
/// centre of pressure is aft of the centre of mass.
pub fn pitching_moment(cop_offset: DVec3, aero_force: DVec3) -> DVec3 {
    cop_offset.cross(aero_force)
}

/// Aerodynamic **pitch-damping** moment — a torque opposing the body's angular
/// velocity, scaled by the aero loading (`½ρ·v`), a reference area, a
/// characteristic length², and a damping coefficient. This is the `Cm_q`-style
/// damping derivative that makes a statically-stable craft *converge* to trim
/// rather than oscillate about it undamped. Medium-parameterised like every other
/// aero force: **zero in vacuum** (ρ=0) and **zero at rest** (v=0). The product
/// `ρ·v·A·L²` has units of `N·m·s`, so multiplied by `ω` (1/s) it is a torque.
pub fn pitch_damping_moment(
    sample: &FluidSample,
    speed: f64,
    angular_velocity: DVec3,
    area: f64,
    length: f64,
    coeff: f64,
) -> DVec3 {
    if speed <= 0.0 || sample.density <= 0.0 {
        return DVec3::ZERO;
    }
    -coeff * 0.5 * sample.density * speed * area * length * length * angular_velocity
}

#[cfg(test)]
mod tests;
