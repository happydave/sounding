//! Anti-tunnelling time-warp cap (WI 595) — keep a fast active body from passing through a
//! surface under time-warp.
//!
//! The active gear integrates at a fixed substep `FIXED_DT`; time-warp scales how far simulated
//! time advances. The tunnelling risk is a step large enough that a body crosses a surface
//! before the contact stage runs. The defence is a **surface-proximity cap**: near a surface,
//! limit the warp (equivalently, the effective step) so one step advances the body no farther
//! than its current gap to the surface (plus the contact `tolerance`). Far from any surface, or
//! receding from it, warp is untouched.
//!
//! These are **pure policy functions** (no stored state): warp lives in `SimClock`, and the cap
//! is applied as a `min` wherever an active body's warp is resolved, derived from the body's
//! state and the surface — consistent with the existing warp model. CCD/swept tests are
//! deferred (see the work item's recorded decision); the proximity cap covers the project's
//! warp range.

use crate::active::ActiveBody;
use crate::collision::CollisionShape;

/// The largest warp factor for which one warp-scaled step (`base_dt · warp`) moves a body no
/// more than `gap + tolerance` toward a surface — so the fixed-step integrator cannot pass
/// through it before contact is resolved. `approach_speed` is the speed component **toward** the
/// surface (≤ 0 means receding/stationary → the `requested` warp is returned unchanged). The
/// result never exceeds `requested`. When already touching/penetrating (`gap ≤ 0`) the body may
/// still advance up to `tolerance`, so the cap shrinks toward zero rather than locking up.
pub fn max_safe_warp(
    requested: f64,
    gap: f64,
    approach_speed: f64,
    base_dt: f64,
    tolerance: f64,
) -> f64 {
    if approach_speed <= 0.0 || base_dt <= 0.0 {
        return requested; // receding, stationary, or no step → nothing to cap
    }
    let allowed = gap.max(0.0) + tolerance; // how far it may close this step
    let cap = allowed / (approach_speed * base_dt);
    requested.min(cap.max(0.0))
}

/// The largest **substep size** for which a body closing on a surface at `approach_speed` moves
/// no more than `gap + tolerance` — the substep-size view of [`max_safe_warp`] (the two are the
/// same policy: `safe_substep_dt = base_dt · max_safe_warp(1, …)`). Returns `base_dt` when
/// receding.
pub fn safe_substep_dt(gap: f64, approach_speed: f64, base_dt: f64, tolerance: f64) -> f64 {
    if approach_speed <= 0.0 {
        return base_dt;
    }
    let allowed = gap.max(0.0) + tolerance;
    base_dt.min(allowed / approach_speed)
}

/// The warp cap for an active `body` approaching a flat-ground `ground` half-space, given the
/// body's CoM-relative `bounding_radius` (see `collision::craft_bounding_radius`). The gap is
/// the nearest-point distance above the plane (`CoM·n − offset − radius`), conservative for any
/// orientation; the approach speed is the body's closing speed along the plane normal. For a
/// non-half-space ground this returns `requested` unchanged (broader surfaces are future work).
pub fn ground_safe_warp(
    requested: f64,
    body: &ActiveBody,
    bounding_radius: f64,
    ground: &CollisionShape,
    base_dt: f64,
    tolerance: f64,
) -> f64 {
    match ground {
        CollisionShape::HalfSpace { normal, offset } => {
            let gap = body.position.dot(*normal) - offset - bounding_radius;
            let approach = -body.velocity.dot(*normal);
            max_safe_warp(requested, gap, approach, base_dt, tolerance)
        }
        // No proximity model for a compound here; leave warp unchanged.
        CollisionShape::CuboidCompound(_) | CollisionShape::Compound { .. } => requested,
    }
}

#[cfg(test)]
mod tests;
