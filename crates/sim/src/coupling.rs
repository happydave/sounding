//! Assembly-time coupling audit (WI 3121): whether a penalty coupling fits the explicit substep, read
//! off its parameters before any step runs.
//!
//! A coupling of stiffness `k` and damping `c` on inverse mass `Λ` (a [`FaceInverseMass`]) has, at
//! substep `h`, a frequency `ω = √(k·Λ)` and a damping term `c·Λ·h`; semi-implicit Euler is stable while
//! `(h·ω)² + 2·c·Λ·h < 4`. Friction below its knee is a damper of slope `min(slip_damping, μN/ε)` on the
//! tangential inverse mass. The audit holds every coupling to the sized contact's margins:
//! `h·ω ≤ CONTACT_OMEGA_DT_MAX`, `c·Λ·h ≤ DAMPING_H_MAX` and the friction's `slope·Λ_t·h ≤ SLIP_BOUND`,
//! which keep `(h·ω)² + 2·c·Λ·h` at 2.55. A stuck pair's tangential spring (WI 3177) is held to the same
//! `h·ω` on `Λ_t`, so with the friction's damper its mode matches the normal one. Because `Λ` bounds each
//! face's largest eigenvalue from above, a pass is a guarantee for that face; a failure is not proof of
//! divergence.

use crate::contact::{
    ContactParams, FaceInverseMass, CONTACT_DAMPING_RATIO, CONTACT_OMEGA_DT_MAX, FRICTION_V_EPS,
    SLIP_BOUND,
};

/// The most `c·Λ·h` the audit passes: a critically damped contact at `CONTACT_OMEGA_DT_MAX`.
pub const DAMPING_H_MAX: f64 = 2.0 * CONTACT_DAMPING_RATIO * CONTACT_OMEGA_DT_MAX;

/// The smallest heave damping ratio a wheel's quarter-car may have (an under-damped landing wallow, WI 631b).
pub const HEAVE_ZETA_MIN: f64 = 0.4;

/// Relative slack on each bound, for the sized contact that sits on it.
const TOLERANCE: f64 = 1e-9;

/// One coupling's dimensionless groups at a substep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coupling {
    /// `h·ω`.
    pub h_omega: f64,
    /// `c·Λ·h`.
    pub damping: f64,
    /// The friction's `slope·Λ_t·h`.
    pub slip: f64,
    /// The stick's `h·√(k_t·Λ_t)`.
    pub stick: f64,
}

impl Coupling {
    /// `(h·ω)² + 2·c·Λ·h`: the explicit step diverges at 4.
    pub fn stability(&self) -> f64 {
        self.h_omega * self.h_omega + 2.0 * self.damping
    }

    /// Within every margin. NaN fails.
    pub fn passes(&self) -> bool {
        self.h_omega <= CONTACT_OMEGA_DT_MAX * (1.0 + TOLERANCE)
            && self.damping <= DAMPING_H_MAX * (1.0 + TOLERANCE)
            && self.slip <= SLIP_BOUND * (1.0 + TOLERANCE)
            && self.stick <= CONTACT_OMEGA_DT_MAX * (1.0 + TOLERANCE)
    }
}

impl std::fmt::Display for Coupling {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "h·ω {:.4} (≤ {}), c·Λ·h {:.4} (≤ {}), slip {:.4} (≤ {}), stick {:.4} (≤ {}), stability {:.4}",
            self.h_omega,
            CONTACT_OMEGA_DT_MAX,
            self.damping,
            DAMPING_H_MAX,
            self.slip,
            SLIP_BOUND,
            self.stick,
            CONTACT_OMEGA_DT_MAX,
            self.stability()
        )
    }
}

/// The friction slope at a point resting under `load` newtons: the regularised Coulomb slope `μN/ε`,
/// capped by `slip_damping`.
fn slip_slope(params: &ContactParams, load: f64) -> f64 {
    params
        .slip_damping
        .min(params.friction * load / FRICTION_V_EPS)
}

/// A spring-damper of stiffness `k` and damping `c` on inverse masses `normal` and `tangential`, with
/// friction of slope `slope` and no stick, at substep `h`.
pub fn coupling(k: f64, c: f64, slope: f64, normal: f64, tangential: f64, h: f64) -> Coupling {
    Coupling {
        h_omega: h * (k * normal).sqrt(),
        damping: c * normal * h,
        slip: slope * tangential * h,
        stick: 0.0,
    }
}

/// `h·√(k_t·Λ_t)` for a stick of stiffness `k_t` on tangential inverse mass `tangential`.
fn stick(k_t: f64, tangential: f64, h: f64) -> f64 {
    h * (k_t * tangential).sqrt()
}

/// A body of `mass` on a static partner (ground, an obstacle) through `params`, under `gravity`, at
/// substep `h`. The friction slope takes the body's weight shared over the face's points.
pub fn body_coupling(
    params: &ContactParams,
    inverse: &FaceInverseMass,
    mass: f64,
    gravity: f64,
    h: f64,
) -> Coupling {
    let load = mass * gravity / inverse.points.max(1) as f64;
    Coupling {
        stick: stick(params.stick_stiffness, inverse.tangential, h),
        ..coupling(
            params.normal_stiffness,
            params.normal_damping,
            slip_slope(params, load),
            inverse.normal,
            inverse.tangential,
            h,
        )
    }
}

/// Two movable bodies through their pair `params`: the relative motion sees both inverse masses, summed.
/// The friction slope takes the heavier body's weight over the smaller face's points.
pub fn pair_coupling(
    params: &ContactParams,
    a: &FaceInverseMass,
    b: &FaceInverseMass,
    heavier_mass: f64,
    gravity: f64,
    h: f64,
) -> Coupling {
    let points = a.points.min(b.points).max(1) as f64;
    Coupling {
        stick: stick(params.stick_stiffness, a.tangential + b.tangential, h),
        ..coupling(
            params.normal_stiffness,
            params.normal_damping,
            slip_slope(params, heavier_mass * gravity / points),
            a.normal + b.normal,
            a.tangential + b.tangential,
            h,
        )
    }
}

/// A quarter-car's undamped modes and its ride (heave) mode's damping ratio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuarterCar {
    /// The ride mode, rad/s.
    pub ride: f64,
    /// The wheel-hop mode, rad/s.
    pub hop: f64,
    /// The ride mode's damping ratio.
    pub heave_zeta: f64,
}

/// The two-mass quarter-car: a sprung corner `sprung` on a suspension `k_s`, `c_s` above an unsprung
/// `unsprung` on a tire `k_t`, `c_t`. The modes solve `m_s·m_u·λ² − (k_s·m_u + (k_s + k_t)·m_s)·λ +
/// k_s·k_t = 0`; the ride mode's damping ratio is the damping projected on its shape,
/// `φᵀCφ / (2·ω·φᵀMφ)`.
pub fn quarter_car(
    sprung: f64,
    unsprung: f64,
    k_s: f64,
    c_s: f64,
    k_t: f64,
    c_t: f64,
) -> QuarterCar {
    let a = sprung * unsprung;
    let b = k_s * unsprung + (k_s + k_t) * sprung;
    let root = (b * b - 4.0 * a * k_s * k_t).max(0.0).sqrt();
    let ride2 = (b - root) / (2.0 * a);
    let hop2 = (b + root) / (2.0 * a);
    // Ride shape (sprung 1, unsprung u): (k_s − λ·m_s)·1 = k_s·u.
    let u = (k_s - ride2 * sprung) / k_s;
    let damping = c_s * (1.0 - u) * (1.0 - u) + c_t * u * u;
    let inertia = sprung + unsprung * u * u;
    let ride = ride2.sqrt();
    QuarterCar {
        ride,
        hop: hop2.sqrt(),
        heave_zeta: damping / (2.0 * ride * inertia),
    }
}

/// Test support for the mass sweeps (WI 3121): a lattice rescaled to a target mass, and a tally that
/// names every coupling outside its margins.
#[cfg(test)]
pub(crate) mod sweep {
    use super::Coupling;
    use crate::voxel::VoxelCraft;

    /// The swept masses, kg.
    pub const SWEEP_KG: [f64; 9] = [1.0, 3.0, 10.0, 30.0, 100.0, 300.0, 1e3, 3e3, 1e4];

    /// `build(cell)` at the cell size that gives it `target` kg (a fixed point of `s·∛(target/m(s))`).
    pub fn scaled(build: &dyn Fn(f64) -> VoxelCraft, start: f64, target: f64) -> VoxelCraft {
        let mut s = start;
        for _ in 0..16 {
            let m = build(s).mass_properties().expect("a massive lattice").mass;
            s *= (target / m).cbrt();
        }
        build(s)
    }

    /// Every coupling audited, and every failure with its evidence.
    #[derive(Default)]
    pub struct Audit {
        pub audited: usize,
        pub failures: Vec<String>,
    }

    impl Audit {
        pub fn check(&mut self, label: &str, mass: f64, c: Coupling) {
            self.audited += 1;
            if !c.passes() {
                self.failures.push(format!("{label} at {mass:.3} kg: {c}"));
            }
        }

        /// Asserts `expected` couplings were audited and none failed.
        pub fn finish(self, expected: usize) {
            assert_eq!(self.audited, expected, "couplings audited");
            assert!(
                self.failures.is_empty(),
                "{} of {} couplings outside the margins:\n{}",
                self.failures.len(),
                self.audited,
                self.failures.join("\n")
            );
        }
    }
}

#[cfg(test)]
mod tests;
