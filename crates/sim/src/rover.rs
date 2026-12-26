//! Wheels & ground contact — the rover (WI 506).
//!
//! The one genuinely new primitive: a frictional contact force. A [`Rover`] is an
//! active rigid body ([`ActiveBody`], WI 515) carrying [`Wheel`]s. Each wheel has a
//! spring-damper suspension and a simplified slip-based tire (longitudinal from
//! slip ratio, lateral from slip angle, coupled by a friction ellipse, scaled by
//! `μ·N` with `μ`/rolling-resistance from the surface material, WI 497). Each wheel
//! carries a spin DOF so the slip ratio is physical.
//!
//! Stability — not the tire law — is the hard part. The contact surface is the
//! **analytic** terrain (WI 506 `Terrain`), queried in f64, so it never pops under
//! rebasing/LOD; the body is integrated semi-implicitly (`integrate_wrench`) at a
//! capped sub-stepped fixed timestep. The result is validated by the contact-jitter
//! / no-launch test (the design's kraken detector as an automated bound).

use crate::active::ActiveBody;
use crate::collision::BoxShape;
use crate::contact::{contact_omega, vertices_inverse_mass, CONTACT_DAMPING_RATIO, SLIP_BOUND};
use crate::contact_surface::ContactSurface;
use crate::coupling::{coupling, quarter_car, Coupling, QuarterCar, DAMPING_H_MAX};
use crate::powertrain::{build_powertrain, build_vehicle_powertrain, RoverPowertrain};
use crate::surface::SurfaceMaterial;
use crate::vehicle::ground_points;
use crate::voxel::{DeviceKind, PartKind, RimSpec, SuspensionSpec, TireSpec, VoxelCraft};
use glam::{DMat3, DQuat, DVec3, IVec3};

mod going_on;

/// Longitudinal slip stiffness (shape of the slip-ratio → force curve).
const C_LONG: f64 = 5.0;
/// Lateral slip stiffness (shape of the slip-angle → force curve).
const C_LAT: f64 = 4.0;
const EPS: f64 = 1e-3;
/// Speed (m/s) over which rolling resistance fades in from zero at rest (WI 3178): the term is
/// `rr·N·tanh(v_long/ROLLING_FADE_SPEED)`. A sign that flipped with a sub-mm/s creep stepped the load
/// on whatever held the rover. Above 0.2 m/s the tanh is 1 in f64, the shipped `rr·N·sign(v_long)`.
const ROLLING_FADE_SPEED: f64 = 0.01;
/// The largest rolling resistance a surface material in content carries (mud, `biome.rs`): the
/// rover audit sizes the rolling fade's slope at it.
const AUDIT_ROLLING_RESISTANCE: f64 = 0.25;
/// `tan θ · sin θ` at the steepest grade the rover audit holds a tire's slope transfer to (WI 3262):
/// 45°, half again the workshop ramp's 30°. A patch moved `dx` along a grade of angle θ loads the
/// tire by `k·tan θ·dx`, and the chassis takes `sin θ` of that. The tire damps its ground-relative
/// rate, so its damper reaches the chassis as `c·sin²θ`, under the same factor.
const AUDIT_SLOPE_TRANSFER: f64 = std::f64::consts::FRAC_1_SQRT_2;
/// The largest friction a surface material carries (bedrock): the rover audit sizes a wheel's spin
/// law at it (WI 3279).
const AUDIT_FRICTION: f64 = SurfaceMaterial::BEDROCK.friction;
/// Standard gravity (m/s²): the strut force cap holds a corner's weight at no less than this (WI 3288).
const STANDARD_GRAVITY: f64 = 9.80665;
/// The most sub-steps a wheel's spin takes in one substep (WI 3279), which bounds a step's cost. A
/// wheel whose spin law needs more fails its spin coupling in the rover audit.
pub const MAX_SPIN_SUBSTEPS: usize = 64;
/// Aerodynamic drag coefficient (N·s²/m²): gives the rover a finite (but high)
/// top speed of roughly 100 m/s.
const DRAG: f64 = 0.55;
/// Baseline angular-drag **rate** (1/s) under *smooth* contact (WI 611, rate-ified WI 630): a gentle
/// restoring term that keeps nominal driving tidy without preventing an intentional flip. It is scaled
/// by the body's mean moment of inertia so the damping is the same *rate* on a light editor build as on
/// a heavy one — the old absolute coefficient pinned light rovers upright (a "magical force") while
/// being negligible on heavy ones.
const BASELINE_ANGULAR_DRAG_RATE: f64 = 0.022;
/// Jitter-scaled angular-drag rate (1/s) (WI 611): added in proportion to the contact-jitter ratio
/// (per-substep normal-force change ÷ weight), so the numerical "kraken" buzz — which oscillates the
/// normal force every sub-step — is damped hard, while a genuine, smooth-contact rotation (an
/// intentional rollover) passes nearly undamped. Inertia-scaled like the baseline (WI 630).
const JITTER_ANGULAR_DRAG_RATE: f64 = 0.85;
/// Cap on the jitter ratio feeding `JITTER_ANGULAR_DRAG`, so a single hard landing spike can't make
/// the damping unboundedly large.
const JITTER_RATIO_CAP: f64 = 3.0;

/// Quarter-car unsprung mass (WI 631a). Each assembled wheel gains its own vertical degree of freedom
/// and mass (the unsprung mass: rim + tire). The contact normal force then comes from a two-mass
/// system — a suspension spring-damper between the chassis and the axle, and a stiff tire spring
/// between the axle and the ground — instead of the WI 630 single series spring (which was the
/// rigid-unsprung-mass limit of this model). This gives real ride dynamics (wheel hop, bump
/// absorption, dynamic load transfer) and is the one integrator-level change of Phase 2.
///
/// Tire-spring damping ratio: near-critical, so wheel hop settles in roughly one oscillation and the
/// dynamic ground load stays smooth (a ringing tire load would feed grip noise into the body and
/// excite tumbling over rough ground). Real tires are lighter-damped, but the strut+tire pair here is
/// the whole vertical damping path, so it carries the suspension's job too.
const TIRE_DAMPING_RATIO: f64 = 0.7;
/// Shared stability/feel ceiling on the axle springs, expressed as a maximum `ω·dt`
/// (`ω = √(k/m_unsprung)`) (WI 631a). The axle's own DOF is integrated implicitly, but its **coupling
/// to the chassis** (the suspension reaction) and the body integrator are explicit, so a spring on the
/// light unsprung mass still rings the chassis once `ω·dt` approaches ~1. Capping every axle spring
/// (tire and suspension) at this `ω·dt` — i.e. `k ≤ (ω·dt_max / dt)² · m_unsprung`, a mass-relative
/// rate (the project's scale-relative-physics convention) — keeps the contact smooth at **any** build
/// scale. It is what makes a **no-suspension ("rigid") strut** the *stiffest stable* strut: still far
/// above any tire (so the wheel rides on the tire), but smooth rather than a chassis-jolting 1e9.
const TIRE_OMEGA_DT_MAX: f64 = 0.3;
/// Minimum unsprung mass (kg) for the quarter-car path: below this a corner uses the legacy
/// series-spring contact, so a degenerate (near-massless) station never divides by ~zero or rings.
const MIN_UNSPRUNG_MASS: f64 = 0.02;
/// Minimum tire-to-suspension stiffness ratio (WI 631b ride pass). In a real vehicle the tire is
/// several times **stiffer** than the suspension spring, so the body's heave rides on the (well-damped)
/// suspension rather than bobbing on a soft tire. A sprung tire is floored at `RATIO + 1` times the ride
/// rate, which holds it at `RATIO` times the strut solved in series with it.
const TIRE_TO_SUSPENSION_RATIO: f64 = 4.0;
/// The share of its strut's rest length a sprung corner sags at rest, on its strut and tire in series
/// (WI 3179). The ride frequency is then `√(g/(RIDE_SAG_SHARE·rest_length))` at every build size.
const RIDE_SAG_SHARE: f64 = 0.25;
/// The heave damping ratio of every corner's ride mode (WI 3179).
const RIDE_DAMPING_RATIO: f64 = 0.7;
/// The load per metre of tire profile (N/m) at which an authored tire rate is the rate it rides on (WI
/// 3179): the editor's 0.1 m slab's corner (66.7 N on a 0.0675 m profile). An authored rate sets the
/// share of its profile a tire sags, `TIRE_REFERENCE_LOADING / rate`, and that share holds at every
/// build size.
pub const TIRE_REFERENCE_LOADING: f64 = 1.0e3;
/// The most of its profile a tire sags at rest, however soft its authored rate (WI 3179).
const TIRE_SAG_SHARE_MAX: f64 = 0.25;
/// A rigid strut's spring rate (N/m): a lock in series with the tire, so the body rides on the tire.
const RIGID_STRUT_STIFFNESS: f64 = 1.0e9;
/// The most `c·Λ·h` a corner's damper is sized to on the chassis mounts (WI 3179), inside the
/// coupling audit's `DAMPING_H_MAX`.
const RIDE_DAMPING_H_MAX: f64 = 0.9 * DAMPING_H_MAX;
/// Tire load-sensitivity cap (WI 631a): the grip a corner can generate saturates at this multiple of
/// its **static** load. The quarter-car's dynamic ground load spikes on bump/landing impacts; without a
/// cap, those spikes multiply through the friction ellipse (especially with a grippy tire) into force
/// spikes that tumble the rover over rough ground. Real tires have exactly this "load sensitivity"
/// (grip per newton falls at high load), so the cap is physical, not just a kraken guard. It bounds the
/// grip used in the friction limit only; the true dynamic load still drives the axle's vertical motion
/// and the ride feel, and normal cornering/braking load transfer (well under the cap) is unaffected.
const GRIP_LOAD_FACTOR: f64 = 3.5;
/// Cap on each corner's unsprung mass as a fraction of the craft's even per-corner share (WI 631a).
/// Only a fraction of a wheel (the rim/tire contact ring, not the hub/brake/mount) is truly unsprung;
/// real vehicles keep unsprung mass well under the sprung. Capping it keeps the sprung chassis body
/// dominant — so its rotational inertia stays high enough that hard braking/cornering does not pitch
/// or roll it over (a heavy-wheel build would otherwise flip), and the CoM shift off the WI 630 body
/// stays small (as the design intends) — while still giving every corner a real vertical DOF for hop.
/// The rim+tire's **full** mass still sets the wheel's spin inertia; only the *vertical* mass is capped.
const UNSPRUNG_FRACTION: f64 = 0.15;

/// Wheel-mount shear model (WI 618). A mount is **rated for an impact speed**: a wheel shears when the
/// closing speed of an obstacle impact (scaled by how directly the wheel faces it) exceeds its rated
/// speed. Keying off impact *speed* — not sustained contact force — means leaning on a wall (closing
/// speed ≈ 0) never shears, only genuine hits do; and it is mass-independent (a given build shears at a
/// characteristic speed regardless of how heavy it is). The rated speed scales with the chassis
/// material at the wheel: `BASE × sqrt(strength / REFERENCE)`, floored.
const BASE_SHEAR_SPEED: f64 = 8.0;
/// Reference material strength (Pa) at which a mount is rated for [`BASE_SHEAR_SPEED`] (≈ steel).
const REF_SHEAR_STRENGTH: f64 = 5.0e8;
/// Floor on a wheel's rated impact speed (m/s), so a flimsy-material chassis still survives a tap.
const MIN_SHEAR_SPEED: f64 = 3.0;
/// The share of an impact a far-side wheel still feels (WI 618). A near wheel (facing the obstacle)
/// feels ~the full closing speed and shears first; a far wheel feels only this baseline, so it shears
/// only under a much faster hit — making impact damage speed-graded.
const SHEAR_SIDE_BIAS: f64 = 0.25;

/// The mount's rated impact speed (m/s) for a chassis material of tensile `strength` (Pa) (WI 618).
fn rated_shear_speed(strength: f64) -> f64 {
    (BASE_SHEAR_SPEED * (strength / REF_SHEAR_STRENGTH).sqrt()).max(MIN_SHEAR_SPEED)
}

/// Component failure ladder (WI 631b). Each wheel station fails its components in severity order
/// *below* the catastrophic mount shear (WI 618), so a graded impact damages the soft outer parts
/// first and only a hard hit tears the wheel off. The ratings are expressed as fractions of the
/// wheel's own (chassis-material-sourced, mass-independent) shear speed, so the strict ordering
/// `tire_burst < rim_bend < damper_fail < shear` holds automatically at any build scale. (The full
/// "move shear strength onto the components" of the design is a deliberate partial here — only these
/// new sub-shear ratings are component/shear-derived; the mount shear itself is unchanged.)
const TIRE_BURST_FRACTION: f64 = 0.70;
/// Rim-bend impact rating as a fraction of the mount shear speed (WI 631b).
const RIM_BEND_FRACTION: f64 = 0.82;
/// Damper-failure impact rating as a fraction of the mount shear speed (WI 631b).
const DAMPER_FAIL_FRACTION: f64 = 0.92;
/// Residual grip multiplier of a blown tire (WI 631b): grip collapses to this fraction (running on the
/// bare rim has far less traction).
const TIRE_BLOWN_GRIP: f64 = 0.3;
/// Rolling-resistance multiplier added by a blown tire (WI 631b): a rim drags far more than rubber.
const TIRE_BLOWN_ROLLING: f64 = 4.0;
/// Rolling-resistance multiplier added by a bent rim (WI 631b): a buckled rim scrubs as it rolls.
const RIM_BENT_ROLLING: f64 = 2.0;
/// Steer/camber bias (rad) a bent rim adds to its wheel (WI 631b): a persistent pull / visible wobble.
const RIM_BENT_STEER: f64 = 0.04;
/// Remaining suspension damping fraction after a blown damper (WI 631b): that corner becomes bouncy.
const DAMPER_BLOWN_DAMPING: f64 = 0.1;
/// Tire spring rate (N/m) of a blown tire run on the bare rim (WI 631b): effectively rigid — the
/// step caps it at the sub-step-stable ceiling, so the corner stops absorbing/bouncing and thuds.
const RIGID_TIRE_STIFFNESS: f64 = 1.0e9;
/// Hull–terrain contact spring frequency (rad/s) (WI 634): the penalty stiffness is `ω²·mass`, so the
/// chassis penetrates only ~`v/ω` dynamically (a few cm at the ramp lip) and `g/ω²` at rest (sub-mm) —
/// stiff enough not to visibly ghost through the lip, yet `ω·dt ≈ 0.13` stays inside the sub-step
/// stability ceiling (`TIRE_OMEGA_DT_MAX` = 0.3). Mass-relative, so it is the same at any build scale.
const HULL_CONTACT_OMEGA: f64 = 140.0;
/// Hull-contact damping ratio (WI 634): **critical**, so a hard hit on the hull is dissipated rather
/// than stored and flung back (no "toss" off the ramp lip).
const HULL_CONTACT_DAMPING_RATIO: f64 = 1.0;
/// Per-point hull-contact force cap, in multiples of `weight / n_hull` (WI 634). Bounds the **total**
/// hull contact force (spring + damping) to about `HULL_MAX_G·g` so the contact can never explode. The
/// terrain has discontinuities — the ramp lip is a *vertical cliff* — so a hull point still over the
/// tall incline after the chassis pitches off the lip reports a huge penetration *and* a large closing
/// velocity into the incline; the damping `c·closing` then redirects forward motion **upward** (the
/// incline normal points up-and-back) and launches the rover ("toss"). Capping bounds the total to
/// ~`HULL_MAX_G·g` — plenty to catch any real landing, never enough to fully fling. The cap removes the
/// catastrophic kraken but a *mid* approach-speed toss at the sharp lip remains a known, deferred
/// limitation (WI 636, reopened). Mass-relative, so it is the same at any build scale.
const HULL_MAX_G: f64 = 12.0;
/// A wheel's lateral half-width as a fraction of its radius (WI 631c): the obstacle-collider proxy and
/// the contact-site attribution gate. There is no authored wheel-width datum, so the swept proxy is a
/// box of half-extents `(WHEEL_HALF_WIDTH_FRAC·radius, radius, radius)` about the hub. Only the lateral
/// extent depends on this; the tire/rim attribution is radial.
const WHEEL_HALF_WIDTH_FRAC: f64 = 0.35;
/// Motor's maximum wheel speed (rad/s). Drive torque falls off as the wheel nears
/// it, so flooring the throttle cannot spin the wheels up without bound — a burnout
/// would use all the tyre's grip longitudinally and leave none for cornering,
/// making the rover spin out. ≈ top speed / wheel radius, plus slip margin.
const MAX_WHEEL_SPIN: f64 = 850.0;

/// Stable rover physics sub-step (seconds). Stiff spring-damper wheels coupled
/// through the body's moment arm require this small a step for the explicit
/// (semi-implicit) integration to stay stable — the design's "wheel sub-stepping".
/// 1/1920 s ≈ 32 sub-steps per 60 fps frame; the rover scene sub-steps to it.
pub const SUBSTEP_DT: f64 = 1.0 / 1920.0;

/// A wheel mounted on the rover. Body-frame mount; world +Z is the rover's forward.
#[derive(Clone, Copy, Debug)]
pub struct Wheel {
    /// Mount point in the body frame.
    pub mount: DVec3,
    /// Wheel radius (m).
    pub radius: f64,
    /// Suspension free length (m).
    pub rest_length: f64,
    /// Spring stiffness (N/m).
    pub stiffness: f64,
    /// Suspension damping (N·s/m).
    pub damping: f64,
    /// Maximum normal force (N) — clamps the stiff response to a hard landing. Assembled as six times the
    /// corner's sprung weight at the rover's gravity or standard gravity, whichever is greater, at least
    /// 1000 N.
    pub max_force: f64,
    /// Steering angle about the body up axis (rad).
    pub steer: f64,
    /// Wheel spin (rad/s) — the rolling DOF that makes slip ratio physical.
    pub spin: f64,
    /// Wheel rotational inertia (kg·m²).
    pub wheel_inertia: f64,
    /// Applied drive torque (N·m, throttle).
    pub drive_torque: f64,
    /// Applied brake torque magnitude (N·m).
    pub brake: f64,
    /// Sheared off by a hard impact (WI 618): an inert wheel exerts no contact/suspension force, takes
    /// no drive, and does not spin — the rover behaves as if that corner has no wheel.
    pub inert: bool,
    /// Impact speed (m/s) the mount is rated for before shearing (WI 618): set from the chassis
    /// material at the wheel by [`assemble_rover`] via [`rated_shear_speed`]. A stronger material holds
    /// its wheel through faster hits. A vehicle part's wheel has its own (WI 3630).
    pub shear_speed: f64,
    /// Tire grip multiplier over the surface material's friction (WI 630): the friction-ellipse limit
    /// is `surface.friction × grip_scale × normal`. 1.0 reproduces the pre-split surface-only grip.
    pub grip_scale: f64,
    /// Longitudinal slip stiffness (WI 630), per-wheel from the tire. Defaults to [`C_LONG`].
    pub slip_long: f64,
    /// Lateral slip stiffness (WI 630), per-wheel from the tire. Defaults to [`C_LAT`].
    pub slip_lat: f64,
    /// Tire compliance / spring rate (N/m), in **series** with [`Wheel::stiffness`] (WI 630): the
    /// effective contact spring is `stiffness · tire_stiffness / (stiffness + tire_stiffness)`. A high
    /// value is effectively rigid (series ≈ suspension); a low value softens the ride. Lets a
    /// rigid-strut wheel ride on tire compliance alone.
    pub tire_stiffness: f64,
    /// Whether the suspension strut is rigid (WI 630): if so, [`assemble_rover`] does not mass-size its
    /// spring (it stays very stiff) and the wheel rides on the tire's compliance.
    pub rigid_suspension: bool,
    /// Unsprung mass (kg) of this corner — rim + tire (WI 631a). Zero ⇒ the legacy series-spring
    /// contact (the rigid-unsprung-mass limit, used by hand-built fixtures); positive ⇒ the
    /// quarter-car (per-wheel vertical DOF). Set by [`assemble_rover`] from the station's rim+tire mass.
    pub unsprung_mass: f64,
    /// Suspension travel (m) before the droop stop (WI 631a): how far the axle may hang below its free
    /// length when airborne. From the suspension component; a rigid strut has zero travel.
    pub suspension_travel: f64,
    /// Axle (wheel-centre) drop below the chassis mount, measured vertically (m) (WI 631a): the
    /// quarter-car's vertical state. Free length at rest; grows as the wheel droops, shrinks as the
    /// suspension compresses. Maintained only on the quarter-car path; ignored when `unsprung_mass` 0.
    pub axle_drop: f64,
    /// Rate of change of [`Wheel::axle_drop`] (m/s) (WI 631a): the axle's vertical velocity **relative
    /// to the chassis mount**. The axle's absolute vertical velocity is `mount_velocity.y - axle_drop_vel`.
    pub axle_drop_vel: f64,
    /// Static ground load (N) this corner carries at rest (WI 631a): the reference for the tire
    /// load-sensitivity grip cap ([`GRIP_LOAD_FACTOR`]). Set by [`assemble_rover`]; zero on the legacy
    /// path (no cap, so hand-built fixtures are unchanged).
    pub static_load: f64,
    /// Rim radius (m) — the run-on-rim target if the tire blows (WI 631b). The tire profile is
    /// `radius − rim_radius`; a blown tire drops [`Wheel::radius`] to this. Set by [`assemble_rover`]
    /// from the rim component; defaults to the full radius (no drop) for hand-built fixtures.
    pub rim_radius: f64,
    /// Rolling-resistance multiplier (WI 631b): 1.0 normally; raised when the tire blows or the rim
    /// bends so a damaged corner drags more.
    pub rolling_scale: f64,
    /// Steer/camber bias (rad) added to [`Wheel::steer`] (WI 631b): 0 normally; a bent rim adds a small
    /// persistent offset (a pull / wobble).
    pub steer_bias: f64,
    /// Tire blown out (WI 631b): grip has collapsed to a residual and the wheel runs on the rim
    /// (reduced [`Wheel::radius`]). Latched.
    pub tire_blown: bool,
    /// Rim bent (WI 631b): added rolling resistance and a steer/camber bias. Latched.
    pub rim_bent: bool,
    /// Suspension damper blown (WI 631b): this corner's [`Wheel::damping`] has been cut, so it is
    /// bouncy. Latched.
    pub damper_blown: bool,
    /// Whether the tire produced ground normal load on the last [`step`] (WI 642): `n_ground > 0`.
    /// An observability signal (telemetry) that disambiguates `contact_jitter` — airborne vs slamming
    /// vs resting; an inert/sheared or airborne wheel is `false`. Not used by the physics.
    pub tire_contact: bool,
    /// Longitudinal slip ratio on the last [`step`] (WI 650): `(wheel_speed − v_long) / (|v_long| + 1)`.
    /// Large magnitude ⇒ wheelspin (driving) or lock-up (braking). An observability signal; 0 for an
    /// inert/airborne wheel. Surfaced in telemetry and used by the WI 651 traction control.
    pub slip_ratio: f64,
    /// Wheel-spin top-speed cap (rad/s, WI 652): drive torque rolls off toward this in
    /// [`motor_torque`]. Set from the selected motor at [`assemble_rover`]; defaults to the legacy
    /// [`MAX_WHEEL_SPIN`] so hand-built fixtures are unchanged.
    pub max_spin: f64,
    /// The world point the tire patch holds to sideways (WI 3178), for [`patch_grip`]. `None` while the
    /// wheel is off the ground.
    pub grip_anchor: Option<DVec3>,
    /// The world point a braked, locked wheel's patch holds to along its rolling direction (WI 3241),
    /// for [`brake_hold`]. `None` while the wheel is unbraked, turning or off the ground.
    pub hold_anchor: Option<DVec3>,
    /// Whether the substep's margins held this corner's ride below its geometric frequency or its
    /// heave damping below `RIDE_DAMPING_RATIO` (WI 3179). Set by [`assemble_rover`].
    pub ride_bound: bool,
    /// How far below [`Wheel::mount`] the wheel's obstacle box is centred (m) (WI 3630): where the hub of
    /// a vehicle part's wheel stands. 0 for a station's wheel, whose box is centred on its mount.
    pub collider_drop: f64,
}

impl Wheel {
    /// A wheel with sensible suspension defaults at `mount`.
    pub fn new(mount: DVec3) -> Self {
        Self {
            mount,
            radius: 0.35,
            rest_length: 0.35,
            // Stiffer springs ⇒ less droop, so the wheels lose contact over crests
            // and the rover catches air at speed (rather than the chassis floating
            // while long-travel wheels stay glued to the surface).
            stiffness: 4.5e4,
            damping: 8.0e3,
            max_force: 1.0e6,
            steer: 0.0,
            spin: 0.0,
            wheel_inertia: 8.0,
            drive_torque: 0.0,
            brake: 0.0,
            inert: false,
            shear_speed: BASE_SHEAR_SPEED,
            grip_scale: 1.0,
            slip_long: C_LONG,
            slip_lat: C_LAT,
            // Effectively rigid tire by default, so the series spring equals the suspension spring
            // (no behaviour change for the hand-built wheels used by the stability tests).
            tire_stiffness: 1.0e9,
            rigid_suspension: false,
            // Zero unsprung mass ⇒ the legacy series-spring path, so hand-built `Wheel::new` fixtures
            // (and the stability suite built on them) keep the exact WI 630 behaviour (WI 631a).
            unsprung_mass: 0.0,
            suspension_travel: 0.35,
            axle_drop: 0.35,
            axle_drop_vel: 0.0,
            static_load: 0.0,
            // Failure state (WI 631b): undamaged. `rim_radius` defaults to the full radius so a blown
            // tire on a hand-built fixture drops nothing (fixtures never blow in practice — see step);
            // [`assemble_rover`] sets the real rim radius for component-built wheels.
            rim_radius: 0.35,
            rolling_scale: 1.0,
            steer_bias: 0.0,
            tire_blown: false,
            rim_bent: false,
            damper_blown: false,
            tire_contact: false,
            slip_ratio: 0.0,
            max_spin: MAX_WHEEL_SPIN,
            grip_anchor: None,
            hold_anchor: None,
            ride_bound: false,
            collider_drop: 0.0,
        }
    }

    /// Blow this tire out (WI 631b): collapse grip to a residual, run on the rim (drop the rolling
    /// radius to [`Wheel::rim_radius`], rescaling spin inertia for the smaller wheel), add rolling
    /// resistance, and **make the contact rigid** — a flat tire run on the bare rim has essentially no
    /// compliance, so it stops absorbing and stops bouncing on a phantom tire spring (it thuds harshly
    /// instead; the suspension, if any, still does the absorbing). Latched — returns `true` only the
    /// first time (so the impact diagnostic reports a *new* blowout and re-hits don't compound).
    fn blow_tire(&mut self) -> bool {
        if self.tire_blown {
            return false;
        }
        self.tire_blown = true;
        self.grip_scale *= TIRE_BLOWN_GRIP;
        self.rolling_scale *= TIRE_BLOWN_ROLLING;
        // Run on the rim: rigid contact (the step caps this at the sub-step-stable ceiling), no give.
        self.tire_stiffness = RIGID_TIRE_STIFFNESS;
        if self.rim_radius > 0.0 && self.rim_radius < self.radius {
            let scale = self.rim_radius / self.radius;
            self.wheel_inertia = (self.wheel_inertia * scale * scale).max(0.02);
            self.radius = self.rim_radius;
        }
        true
    }

    /// Bend this rim (WI 631b): add rolling resistance and a small persistent steer/camber bias (a
    /// pull / wobble). Latched — returns `true` only the first time.
    fn bend_rim(&mut self) -> bool {
        if self.rim_bent {
            return false;
        }
        self.rim_bent = true;
        self.rolling_scale *= RIM_BENT_ROLLING;
        self.steer_bias += RIM_BENT_STEER;
        true
    }

    /// Blow this corner's damper (WI 631b): cut the suspension damping so the corner becomes bouncy
    /// (the spring rate is untouched). Latched — returns `true` only the first time.
    fn blow_damper(&mut self) -> bool {
        if self.damper_blown {
            return false;
        }
        self.damper_blown = true;
        self.damping *= DAMPER_BLOWN_DAMPING;
        true
    }

    /// Apply the graded impact-failure ladder for an effective impact `demand` speed (m/s) (WI 631b),
    /// recording any *new* component failures into `out` for the wheel at index `i`. A demand above the
    /// mount [`Wheel::shear_speed`] shears the wheel off ([`Wheel::inert`], as WI 618), superseding the
    /// lesser failures; otherwise every milder component whose rating the demand exceeds fails (the
    /// strict fraction ordering makes a damper failure imply a bent rim and a blown tire too).
    fn apply_impact(&mut self, demand: f64, i: usize, out: &mut ImpactOutcome) {
        if demand > self.shear_speed {
            self.inert = true;
            out.sheared.push(i);
            return;
        }
        if demand > DAMPER_FAIL_FRACTION * self.shear_speed && self.blow_damper() {
            out.blown_dampers.push(i);
        }
        if demand > RIM_BEND_FRACTION * self.shear_speed && self.bend_rim() {
            out.bent_rims.push(i);
        }
        if demand > TIRE_BURST_FRACTION * self.shear_speed && self.blow_tire() {
            out.blown_tires.push(i);
        }
    }
}

/// A wheeled rover: an active body plus its wheels and local gravity.
#[derive(Clone, Debug)]
pub struct Rover {
    pub body: ActiveBody,
    pub wheels: Vec<Wheel>,
    /// Downward gravitational acceleration magnitude (m/s²).
    pub gravity: f64,
    /// Last step's peak per-wheel normal-force change — a contact-jitter signal.
    pub contact_jitter: f64,
    last_total_normal: f64,
    /// Body-frame (CoM-relative) contact points sampled over the chassis **hull shell** (WI 634): the
    /// chassis collides with the terrain at these, so it can't ghost through the surface between wheels
    /// (the ramp lip) and a wheel-less / inverted rover rests on its hull. Generalises the WI 618 belly
    /// skids (which were four underside-only points) to a bounded, **orientation-general** set covering
    /// the whole shell (faces in all directions), so it works upside down and on its side. Set densely
    /// from the craft hull by [`assemble_rover`]; hand-built fixtures keep a wheel-corner belly fallback.
    hull_points: Vec<DVec3>,
    /// Deepest hull-point penetration into the terrain last step (m) (WI 634): a debug/observability
    /// signal — zero in nominal driving (the wheels hold the hull clear), positive when the hull is
    /// loaded (cresting the ramp lip, resting wheel-less / inverted).
    pub hull_penetration: f64,
    /// External contact wrench to apply next step (WI 610); accumulated via [`Rover::apply_external`].
    external_force: DVec3,
    external_torque: DVec3,
}

impl Rover {
    /// Builds a rover from an active body, wheels, and gravity. The hull contact points default to a
    /// **belly fallback** — one under each wheel corner at the lowest wheel-mount height (the WI 618
    /// skids) — so hand-built fixtures rest without tunnelling and the stability suite is unchanged;
    /// [`assemble_rover`] overwrites them with the dense craft-hull set (WI 634).
    pub fn new(body: ActiveBody, wheels: Vec<Wheel>, gravity: f64) -> Self {
        let belly_y = wheels
            .iter()
            .map(|w| w.mount.y)
            .fold(f64::INFINITY, f64::min);
        let belly_y = if belly_y.is_finite() { belly_y } else { 0.0 };
        let hull_points = wheels
            .iter()
            .map(|w| DVec3::new(w.mount.x, belly_y, w.mount.z))
            .collect();
        Self {
            body,
            wheels,
            gravity,
            contact_jitter: 0.0,
            last_total_normal: 0.0,
            hull_points,
            hull_penetration: 0.0,
            external_force: DVec3::ZERO,
            external_torque: DVec3::ZERO,
        }
    }

    /// Advances the rover by one sub-step `dt` over `terrain` (semi-implicit). The
    /// surface is any [`ContactSurface`] (WI 765): the flat [`Terrain`] or the
    /// spherical [`SurfacePatch`](crate::contact_surface::SurfacePatch) — a
    /// surface-source swap, not a change to the force law.
    pub fn step<S: ContactSurface>(&mut self, terrain: &S, dt: f64) {
        let r = DMat3::from_quat(self.body.orientation);
        let body_fwd = r * DVec3::Z;
        let body_up = r * DVec3::Y;

        let mut net_force = DVec3::new(0.0, -self.gravity * self.body.mass, 0.0);
        let mut net_torque = DVec3::ZERO;
        let mut total_normal = 0.0;
        let (grip_k, grip_c) = self.grip_rates(dt);
        let (hold_k, hold_c) = self.hold_rates(dt);

        for w in &mut self.wheels {
            // Contact observability (WI 642): reset each step; set true below once the wheel is found to
            // carry ground load. A sheared/airborne wheel leaves it false.
            w.tire_contact = false;
            // Slip observability (WI 650): reset each step; set below for a contacting wheel.
            w.slip_ratio = 0.0;
            // A sheared-off wheel (WI 618) exerts nothing and does not spin.
            if w.inert {
                w.grip_anchor = None;
                w.hold_anchor = None;
                continue;
            }
            let hub = self.body.position + r * w.mount;
            let hub_vel =
                self.body.velocity + self.body.angular_velocity().cross(hub - self.body.position);
            let ground = terrain.height(hub.x, hub.z);
            let normal = terrain.normal(hub.x, hub.z);

            // The ground normal load `n_ground` (which scales tire grip) and the `support` force the
            // chassis receives. One contact model — the unsprung-mass quarter-car (WI 631a) —
            // for every wheel that has mass; the single series spring is its analytic **massless limit**
            // (`m_unsprung → 0`), used only by hand-built test fixtures and degenerate near-massless
            // stations.
            let (n_ground, support) = if w.unsprung_mass < MIN_UNSPRUNG_MASS {
                let clearance = hub.y - ground;
                let target = w.rest_length + w.radius;
                let compression = (target - clearance).clamp(0.0, target);
                if compression <= 0.0 {
                    // Airborne: the wheel spins freely under drive/brake, no contact force.
                    w.grip_anchor = None;
                    w.hold_anchor = None;
                    w.spin += motor_torque(w) / w.wheel_inertia * dt;
                    w.spin = apply_brake(w.spin, w.brake, w.wheel_inertia, dt);
                    continue;
                }
                // The massless-wheel limit: the suspension and tire springs reduce to one series
                // spring on the body (the rigid-unsprung-mass limit of the quarter-car below).
                let compression_rate = -hub_vel.dot(normal);
                let k_eff = series_stiffness(w.stiffness, w.tire_stiffness);
                let n =
                    (k_eff * compression + w.damping * compression_rate).clamp(0.0, w.max_force);
                (n, normal * n)
            } else {
                // Quarter-car (WI 631a): a suspension spring-damper between the chassis mount and the
                // axle (unsprung mass), and a tire spring-damper between the axle and the ground. The
                // tire force is the dynamic ground load (so grip follows load transfer); the chassis
                // receives only the suspension reaction. The axle's 1-D vertical DOF is integrated
                // **implicitly** (backward Euler): the scalar solve below divides by
                // `1 + (dt/m)(C + K·dt) > 1`, so it is **unconditionally stable** — a soft strut, a
                // stiff no-suspension strut (which simply locks the axle to the chassis, riding on the
                // tire), and a zero-travel strut are all the *same* code, no stiffness ever launches.
                // State is stored as a chassis-relative drop so it survives the caller repositioning
                // the body before stepping. The tire's load acts along the ground normal: its vertical
                // share `ny·n_tire` loads the axle, and its horizontal share reaches the chassis through
                // the strut guide, so a sprung rover feels a slope as a rigid one does (WI 3262).
                let m_u = w.unsprung_mass.max(MIN_UNSPRUNG_MASS);
                let ny = normal.y;
                let axle_y = hub.y - w.axle_drop;
                let axle_vy = hub_vel.y - w.axle_drop_vel;
                // The axle is solved to the end of the step, so it meets the ground under the hub's
                // predicted end-of-step position: on a grade the ground under a moving hub shifts by
                // `v·tan θ·dt` a step, more than a stiff tire's static compression.
                let hub_end = hub + hub_vel * dt;
                let hub_y = hub_end.y;
                let g_ground = terrain.height(hub_end.x, hub_end.z) + w.radius;
                // The axle's motion along the ground normal, less its vertical share: the tire damps the
                // ground-relative compression rate, so rolling along a grade is not damped as a hop.
                let h_rate = normal.x * hub_vel.x + normal.z * hub_vel.z;

                // Only compliant (sprung) wheels reach the quarter-car; a no-suspension wheel is the
                // rigid limit handled by the tire-on-body branch above. The tyre damps the unsprung hop
                // (the strut damps the body bounce). Rate capped to a mass-relative feel ceiling.
                let k_tire = w.tire_stiffness.min((TIRE_OMEGA_DT_MAX / dt).powi(2) * m_u);
                let c_tire = 2.0 * TIRE_DAMPING_RATIO * (k_tire * m_u).sqrt();
                // Suspension spring (push-only, preloaded coilover): active only while compressed; a
                // kinematic droop stop (below) holds the wheel when extended, so the spring never pulls.
                let (k_susp, c_susp) = if hub.y - axle_y < w.rest_length {
                    (w.stiffness, w.damping)
                } else {
                    (0.0, 0.0)
                };

                // Backward-Euler solve for the axle's vertical velocity, against the hub's predicted
                // end-of-step height `hub_y`. Up-positive axle forces:
                //   tire    =  ny·(k_tire·(g_ground − y) − c_tire·(ny·v + h_rate))
                //   susp    = −k_susp·(rest − hub_y + y) − c_susp·(v − hub_vy)
                //   gravity = −m_u·g
                // ⇒ F(y,v) = A − K·y − C·v; with y_{n+1} = y + dt·v_{n+1} the solve is scalar. The tire
                // is in contact when the axle solved with it ends inside the ground; otherwise the axle
                // is solved free. Deciding contact on the start-of-step axle instead makes a stiff tire
                // rolling down a grade touch on alternate steps.
                let inv_m = 1.0 / m_u;
                let solve = |big_k: f64, big_c: f64, a_const: f64| {
                    (axle_vy + dt * inv_m * (a_const - big_k * axle_y))
                        / (1.0 + dt * inv_m * (big_c + big_k * dt))
                };
                let a_susp =
                    -k_susp * (w.rest_length - hub_y) + c_susp * hub_vel.y - m_u * self.gravity;
                let mut axle_vy_new = solve(
                    ny * k_tire + k_susp,
                    ny * ny * c_tire + c_susp,
                    a_susp + ny * (k_tire * g_ground - c_tire * h_rate),
                );
                let tire_contact = axle_y + axle_vy_new * dt < g_ground;
                if !tire_contact {
                    axle_vy_new = solve(k_susp, c_susp, a_susp);
                }
                let (k_tire, c_tire) = if tire_contact {
                    (k_tire, c_tire)
                } else {
                    (0.0, 0.0)
                };
                let mut axle_y_new = axle_y + axle_vy_new * dt;
                let mut axle_vy_fin = axle_vy_new;
                // Travel stops bound the axle to `[mount − (rest + travel), mount]`: a droop stop (the
                // strap takes the hanging load — no tension in free fall) and a bump stop (full
                // compression — a violent hit can never drive the axle above the mount), against the
                // hub's predicted end-of-step height, the frame the axle was solved in.
                let max_drop = w.rest_length + w.suspension_travel;
                if hub_y - axle_y_new > max_drop {
                    axle_y_new = hub_y - max_drop;
                    axle_vy_fin = axle_vy_new.max(hub_vel.y); // don't drop faster than the chassis
                } else if axle_y_new > hub_y {
                    axle_y_new = hub_y;
                    axle_vy_fin = axle_vy_new.min(hub_vel.y); // don't rise faster than the chassis
                }
                w.axle_drop = hub_y - axle_y_new;
                w.axle_drop_vel = hub_vel.y - axle_vy_fin;

                // Ground load (tyre force) and chassis support (suspension reaction plus the tire
                // load's horizontal share), both push-only, at the resolved state. The horizontal share
                // is capped as the strut is: a buried or landing tire's spike reaches the chassis no
                // harder than the massless-limit branch lets it.
                let n_tire = (k_tire * (g_ground - axle_y_new)
                    - c_tire * (ny * axle_vy_fin + h_rate))
                    .max(0.0);
                let susp_comp = w.rest_length - w.axle_drop;
                let f_susp =
                    (k_susp * susp_comp + c_susp * (-w.axle_drop_vel)).clamp(0.0, w.max_force);
                let guide = (normal - DVec3::Y * ny) * n_tire.min(w.max_force);
                (n_tire, DVec3::Y * f_susp + guide)
            };

            // The ground (tire) load feeds the contact-jitter signal (WI 611): it carries the bump/
            // landing spikes the jitter-selective angular damper cages. On the legacy path this equals
            // the support magnitude (the single series spring); on the quarter-car path it is the
            // spikier tire load (the suspension would over-smooth it and under-cage the kraken).
            total_normal += n_ground;
            // Contact observability (WI 642): this wheel carries ground load this step.
            w.tire_contact = n_ground > 0.0;

            // Ground tangent basis: steered heading projected perpendicular to the normal. A bent rim
            // adds a small persistent steer bias (WI 631b), so a damaged corner pulls.
            let steer_rot = DQuat::from_axis_angle(body_up, w.steer + w.steer_bias);
            let heading = steer_rot * body_fwd;
            let forward = (heading - normal * heading.dot(normal)).normalize_or_zero();
            let lateral = normal.cross(forward);

            let v_long = hub_vel.dot(forward);
            let v_lat = hub_vel.dot(lateral);
            let wheel_speed = w.spin * w.radius;

            let material = terrain.material_at(hub.x, hub.z);
            // Friction-ellipse limit scaled by the tire's grip multiplier (WI 630) and the dynamic
            // ground load (WI 631a) — so grip follows load transfer — but the load feeding grip
            // saturates at `GRIP_LOAD_FACTOR ×` the corner's static load (tire load-sensitivity), so a
            // bump/landing spike cannot multiply into a tumbling force. On the legacy path
            // (`static_load` 0) the cap is inert, reproducing the pre-split surface-only grip.
            let n_grip = if w.static_load > 0.0 {
                n_ground.min(GRIP_LOAD_FACTOR * w.static_load)
            } else {
                n_ground
            };
            let fmax = material.friction * w.grip_scale * n_grip;
            let slip_ratio = (wheel_speed - v_long) / (v_long.abs() + 1.0);
            w.slip_ratio = slip_ratio; // observability (WI 650)
            let slip_angle = (-v_lat).atan2(v_long.abs() + EPS);
            let (fx, fy_law, spun) = spin_substeps(w, v_long, slip_angle, fmax, dt);
            let (fy, anchor) = patch_grip(
                &Patch {
                    point: DVec3::new(hub.x, ground, hub.z),
                    forward,
                    lateral,
                    v_lat,
                    law_slope: fmax * w.slip_lat / (v_long.abs() + EPS),
                    law_fy: fy_law,
                    grip_left: if n_ground > 0.0 {
                        (fmax * fmax - fx * fx).max(0.0).sqrt()
                    } else {
                        0.0
                    },
                },
                w.grip_anchor,
                grip_k,
                grip_c,
            );
            w.grip_anchor = anchor;
            // Rolling resistance, scaled up for a damaged corner (blown tire / bent rim, WI 631b).
            let rolling = rolling_force(
                material.rolling_resistance * w.rolling_scale * n_ground,
                v_long,
            );
            let (held, anchor) = brake_hold(
                &HoldPatch {
                    point: DVec3::new(hub.x, ground, hub.z),
                    forward,
                    lateral,
                    v_long,
                    spin: w.spin,
                    brake: w.brake,
                    radius: w.radius,
                    grip_left: if n_ground > 0.0 {
                        (fmax * fmax - fy * fy).max(0.0).sqrt()
                    } else {
                        0.0
                    },
                    law: fx + rolling,
                },
                w.hold_anchor,
                hold_k,
                hold_c,
            );
            w.hold_anchor = anchor;
            // A held or sliding locked wheel does not roll: the hold's force replaces the slip law and
            // the rolling resistance both (WI 3288).
            let long = held.unwrap_or(fx + rolling);

            // Wheel forces are **purely geometric** (WI 634): a wheel pushes and grips only when it is
            // actually touching the ground (the quarter-car / series spring already produces zero force
            // when the wheel is clear). No attitude check — a wheel that reaches the ground always
            // works, whatever the body's orientation, so a flipped-but-wheels-down rover can still drive.
            // An *upside-down* rover's wheels point up and so don't reach the ground (zero force); the
            // **hull** catches and rubs the chassis instead (so it rests, doesn't bounce on phantom
            // wheels, and doesn't slide forever). The earlier past-upright force fade is gone — it was a
            // band-aid for the pre-hull era, when inverted wheels (resting on nothing else) had to be
            // suppressed by hand; with the hull contact that suppression is unnecessary and it wrongly
            // stopped a wheels-touching tumbled rover from driving.
            let contact = DVec3::new(hub.x, ground, hub.z);
            let force = support + forward * long + lateral * fy;
            net_force += force;
            net_torque += (contact - self.body.position).cross(force);

            // Wheel spin: a free wheel takes the spin its sub-steps left. A held wheel's patch force is
            // the hold's, so it steps once on that: motor torque accelerates (falling off near the speed
            // limit so it never burns out), the hold's reaction decelerates, and the brake then clamps
            // toward zero (it can lock a wheel, not reverse it).
            if let Some(held) = held {
                // Soft traction control (WI 651): roll off the drive torque once the wheel slips past
                // the grip peak, so a floored launch hooks up instead of spinning to MAX_WHEEL_SPIN.
                let drive = motor_torque(w) * traction_control(slip_ratio);
                w.spin += (drive + -held * w.radius) / w.wheel_inertia * dt;
                w.spin = apply_brake(w.spin, w.brake, w.wheel_inertia, dt);
            } else {
                w.spin = spun;
            }
        }

        // Chassis hull contact (WI 634): keep the chassis from ghosting through terrain between wheels
        // and let a wheel-less / inverted rover rest on its hull at any attitude — a dense set of
        // hull-shell points penalty-probed against the smooth analytic terrain (see
        // [`Rover::hull_terrain_contacts`]). Inert in normal driving (the wheels hold the hull clear).
        let hull_contacts = self.hull_terrain_contacts(terrain);
        // Normalise by the **total** hull-point count (not just the penetrating ones), so total stiffness
        // is `ω²m` only when the whole hull is loaded and softer when just a few points touch (WI 634):
        // keying `k` to the penetrating count would over-stiffen a few-point lip contact and re-toss it.
        let n_hull = self.hull_points.len().max(1) as f64;
        // Hull-contact spring is a **mass-relative rate** at a stiff contact frequency (WI 634), so the
        // resting sag is `g/ω²` (sub-mm) and a normal-speed touch barely penetrates. **Critically
        // damped** so an impact is dissipated, not flung back. The guard is the **per-contact force cap**
        // (`HULL_MAX_G`), kept low so the cliff-lip launch stays modest; the tunnel failure is handled by
        // the analytic backstop, not a higher cap. `n_hull` is the live contact count, so the per-contact
        // stiffness/cap divide to a build-size-independent total.
        let weight = self.body.mass * self.gravity;
        let k = HULL_CONTACT_OMEGA * HULL_CONTACT_OMEGA * self.body.mass / n_hull;
        let c = 2.0 * HULL_CONTACT_DAMPING_RATIO * (k * self.body.mass / n_hull).sqrt();
        let nf_cap = HULL_MAX_G * weight / n_hull;
        let hull_contact = !hull_contacts.is_empty();
        let mut max_pen = 0.0_f64;
        for (p, normal, pen) in hull_contacts {
            max_pen = max_pen.max(pen);
            let arm = p - self.body.position;
            let v = self.body.velocity + self.body.angular_velocity().cross(arm);
            let closing = -v.dot(normal);
            let nf = (k * pen + c * closing).clamp(0.0, nf_cap);
            // Coulomb friction opposing tangential slip (so a wreck slides to a stop), capped at μN
            // and at the impulse that would just arrest this contact's share of the slip this sub-step.
            let v_t = v - normal * v.dot(normal);
            let material = terrain.material_at(p.x, p.z);
            let f_t = if v_t.length() > 1e-6 {
                let cap = (material.friction * nf).min(self.body.mass * v_t.length() / dt / n_hull);
                -v_t.normalize() * cap
            } else {
                DVec3::ZERO
            };
            let force = normal * nf + f_t;
            net_force += force;
            net_torque += arm.cross(force);
        }
        self.hull_penetration = max_pen;

        // Aerodynamic drag → a finite top speed, keeping the rover in the stable band.
        net_force -= DRAG * self.body.velocity * self.body.velocity.length();

        // Jitter-selective angular drag (WI 611): a contact-stabilisation term (it cages the kraken buzz
        // and gently rights the rover), not real aerodynamics. It scales with the contact-jitter signal
        // so the per-substep buzz is caged while a genuine smooth-contact rotation (an intentional flip)
        // passes nearly undamped — and it applies only under substantial contact (see below) so it never
        // arrests a mid-air tumble.
        let jitter = (total_normal - self.last_total_normal).abs();
        // (`weight` is computed above for the hull-contact force cap.)
        // Apply the drag only under **substantial** ground contact — solidly supported (a good fraction
        // of the rover's weight on the wheels) or resting on the hull. A mere graze (a low-hanging
        // wheel brushing the ground while the rover is really airborne, e.g. just off the ramp) does not
        // count, so a tumble keeps spinning until it truly lands (WI 631a). Inverted resting is caged
        // instead by the past-upright tangential-force fade, not by this drag.
        if total_normal > 0.1 * weight || hull_contact {
            let jitter_ratio = if weight > 1e-9 {
                (jitter / weight).min(JITTER_RATIO_CAP)
            } else {
                0.0
            };
            // Scale the drag by the body's mean moment of inertia (trace/3, rotation-invariant) so the
            // damping is a consistent *rate* across build sizes (WI 630): the same gentle restoring on a
            // light editor build as on a heavy test rover, not an absolute torque that pins light ones.
            let i = &self.body.inertia;
            let i_mean = (i.x_axis.x + i.y_axis.y + i.z_axis.z) / 3.0;
            let angular_drag =
                i_mean * (BASELINE_ANGULAR_DRAG_RATE + JITTER_ANGULAR_DRAG_RATE * jitter_ratio);
            net_torque -= angular_drag * self.body.angular_velocity();
        }

        // External contact wrench (WI 610): obstacle contacts accumulated by the caller this step.
        net_force += self.external_force;
        net_torque += self.external_torque;
        self.external_force = DVec3::ZERO;
        self.external_torque = DVec3::ZERO;

        self.contact_jitter = jitter;
        self.last_total_normal = total_normal;
        let before = self.body;
        self.body.integrate_wrench(net_force, net_torque, dt);
        self.rebase_axles(&before, dt);
    }

    /// Moves each quarter-car axle's drop and drop rate onto the chassis as `step` integrated it from
    /// `before` (WI 3262). The solve leaves them against the hub's predicted end-of-step height and its
    /// start-of-step vertical velocity; rebased, the next step reads back the axle's own height and
    /// velocity, without the chassis's motion over the step counted into them.
    fn rebase_axles(&mut self, before: &ActiveBody, dt: f64) {
        let (r0, r1) = (
            DMat3::from_quat(before.orientation),
            DMat3::from_quat(self.body.orientation),
        );
        let (w0, w1) = (before.angular_velocity(), self.body.angular_velocity());
        for w in self
            .wheels
            .iter_mut()
            .filter(|w| !w.inert && w.unsprung_mass >= MIN_UNSPRUNG_MASS)
        {
            let (arm0, arm1) = (r0 * w.mount, r1 * w.mount);
            let v0 = (before.velocity + w0.cross(arm0)).y;
            let v1 = (self.body.velocity + w1.cross(arm1)).y;
            let predicted = before.position.y + arm0.y + v0 * dt;
            w.axle_drop += self.body.position.y + arm1.y - predicted;
            w.axle_drop_vel += v1 - v0;
        }
    }

    /// The hull–terrain contacts this sub-step (WI 634), each `(world_point, unit_normal, penetration)`:
    /// the dense hull-shell points, each penalty-probed against the **analytic** `Terrain` (smooth
    /// `height`/`normal`), so the chassis rests cleanly on slopes and bumps without jitter. Inert in
    /// normal driving (the wheels hold the hull clear). A sharp discontinuity (the ramp-lip cliff) is the
    /// one case point-sampling cannot fully resolve — the mid-speed "toss" is a known, deferred limitation
    /// (WI 636, reopened): point-penalty over the tall incline can redirect forward motion upward.
    fn hull_terrain_contacts<S: ContactSurface>(&self, terrain: &S) -> Vec<(DVec3, DVec3, f64)> {
        let r = DMat3::from_quat(self.body.orientation);
        self.hull_points
            .iter()
            .filter_map(|&hp| {
                let p = self.body.position + r * hp;
                let ground = terrain.height(p.x, p.z);
                (p.y < ground).then(|| (p, terrain.normal(p.x, p.z), ground - p.y))
            })
            .collect()
    }

    /// Accumulate an external contact wrench (force + torque about the CoM, world frame) to apply on
    /// the next [`step`] (WI 610). Multiple obstacle contacts sum; `step` clears it after applying.
    pub fn apply_external(&mut self, force: DVec3, torque: DVec3) {
        self.external_force += force;
        self.external_torque += torque;
    }

    /// Each tire patch's sideways stick stiffness and damper at substep `dt` (WI 3178): the contact
    /// frequency `ω_c` at damping ratio `ζ` on the live patches' summed sideways inverse mass, so the
    /// stick is a rate on the body at every build size.
    pub fn grip_rates(&self, dt: f64) -> (f64, f64) {
        let lateral = self.patch_inverse_mass(DVec3::X);
        let omega = contact_omega(dt);
        (
            omega * omega / lateral,
            2.0 * CONTACT_DAMPING_RATIO * omega / lateral,
        )
    }

    /// Each braked tire patch's longitudinal stick stiffness and damper at substep `dt` (WI 3241):
    /// [`Rover::grip_rates`] on the patches' summed longitudinal inverse mass.
    pub fn hold_rates(&self, dt: f64) -> (f64, f64) {
        let long = self.patch_inverse_mass(DVec3::Z);
        let omega = contact_omega(dt);
        (
            omega * omega / long,
            2.0 * CONTACT_DAMPING_RATIO * omega / long,
        )
    }

    /// The live tire patches' inverse mass along `axis` in the body frame (WI 3178), summed as
    /// [`Rover::couplings`] sums the strut mounts. Each patch is at its nominal place below its mount.
    pub fn patch_inverse_mass(&self, axis: DVec3) -> f64 {
        let inv = self.body.inertia.inverse();
        self.wheels
            .iter()
            .filter(|w| !w.inert)
            .map(|w| {
                let a = (w.mount - DVec3::Y * (w.rest_length + w.radius)).cross(axis);
                1.0 / self.body.mass + a.dot(inv * a)
            })
            .sum()
    }

    /// The rover's couplings at substep `dt` for the assembly-time audit (WI 3121): each live wheel's
    /// coupling to the chassis, its slope transfer, its spin law and its quarter-car, and the hull
    /// contact's coupling (`None` without hull points). Reads the rover's sizing; changes nothing.
    pub fn couplings(&self, dt: f64) -> RoverCouplings {
        let body = &self.body;
        let inv = body.inertia.inverse();
        let live: Vec<&Wheel> = self.wheels.iter().filter(|w| !w.inert).collect();
        // The chassis takes every strut force along its up axis at the wheel mounts: their inverse masses
        // summed, as the contact audit sums a face's vertices.
        let mounts = mounts_inverse_mass(body.mass, inv, live.iter().copied());
        let corner = body.mass / live.len().max(1) as f64;
        // A tire's load on a grade pushes the chassis sideways or along through the patches.
        let patches = self
            .patch_inverse_mass(DVec3::X)
            .max(self.patch_inverse_mass(DVec3::Z));
        let slope = |k: f64, c: f64| {
            coupling(
                k * AUDIT_SLOPE_TRANSFER,
                c * AUDIT_SLOPE_TRANSFER,
                0.0,
                patches,
                patches,
                dt,
            )
        };
        // A wheel's spin law at rest on the grippiest surface, under the grip load's cap: one sub-step's
        // share of `dt` times its rate, as `slip` (WI 3279). A fixture without a static load grips up to
        // its strut's force cap.
        let spin = |w: &Wheel| {
            let load = if w.static_load > 0.0 {
                GRIP_LOAD_FACTOR * w.static_load
            } else {
                w.max_force
            };
            let h_lambda = dt * spin_rate(w, AUDIT_FRICTION * w.grip_scale * load, 0.0);
            Coupling {
                h_omega: 0.0,
                damping: 0.0,
                slip: h_lambda / spin_substep_count(h_lambda) as f64,
                stick: 0.0,
            }
        };
        let wheels = live
            .iter()
            .map(|w| {
                if w.unsprung_mass < MIN_UNSPRUNG_MASS {
                    let k = series_stiffness(w.stiffness, w.tire_stiffness);
                    let ride = (k / corner).sqrt();
                    WheelCoupling {
                        chassis: coupling(k, w.damping, 0.0, mounts, mounts, dt),
                        slope: slope(k, w.damping),
                        spin: spin(w),
                        quarter_car: QuarterCar {
                            ride,
                            hop: 0.0,
                            heave_zeta: w.damping / (2.0 * ride * corner),
                        },
                    }
                } else {
                    let m_u = w.unsprung_mass;
                    let k_t = w.tire_stiffness.min((TIRE_OMEGA_DT_MAX / dt).powi(2) * m_u);
                    let c_t = 2.0 * TIRE_DAMPING_RATIO * (k_t * m_u).sqrt();
                    WheelCoupling {
                        chassis: coupling(w.stiffness, w.damping, 0.0, mounts, mounts, dt),
                        slope: slope(k_t, c_t),
                        spin: spin(w),
                        quarter_car: quarter_car(corner, m_u, w.stiffness, w.damping, k_t, c_t),
                    }
                }
            })
            .collect();
        let n_hull = self.hull_points.len() as f64;
        let reach = self
            .hull_points
            .iter()
            .map(|p| p.length())
            .fold(0.0_f64, f64::max);
        let hull = vertices_inverse_mass(
            body.mass,
            body.inertia,
            DVec3::ZERO,
            &self.hull_points,
            1e-9 * reach,
        )
        .map(|face| {
            let k = HULL_CONTACT_OMEGA * HULL_CONTACT_OMEGA * body.mass / n_hull;
            let c = 2.0 * HULL_CONTACT_DAMPING_RATIO * (k * body.mass / n_hull).sqrt();
            // The hull's friction arrests a point's share of the slip in one substep: slope m/(dt·n).
            let slope = body.mass / (dt * n_hull);
            coupling(k, c, slope, face.normal, face.tangential, dt)
        });
        let (k, c) = self.grip_rates(dt);
        let lateral = self.patch_inverse_mass(DVec3::X);
        // The rolling fade's slope at rest, `rr·N/ROLLING_FADE_SPEED`, at a corner's static load.
        let rolling = AUDIT_ROLLING_RESISTANCE * corner * self.gravity / ROLLING_FADE_SPEED;
        let grip = Coupling {
            h_omega: 0.0,
            damping: c * lateral * dt,
            slip: rolling * self.patch_inverse_mass(DVec3::Z) * dt,
            stick: dt * (k * lateral).sqrt(),
        };
        let (k, c) = self.hold_rates(dt);
        let long = self.patch_inverse_mass(DVec3::Z);
        let hold = Coupling {
            h_omega: 0.0,
            damping: c * long * dt,
            slip: 0.0,
            stick: dt * (k * long).sqrt(),
        };
        RoverCouplings {
            wheels,
            hull,
            grip,
            hold,
        }
    }

    /// Swept obstacle-collision proxies for the **live** wheels (WI 631c): one body-frame axis-aligned
    /// [`BoxShape`] per non-`inert` wheel, sized `(WHEEL_HALF_WIDTH_FRAC·radius, radius, radius)` about
    /// its mount, or [`Wheel::collider_drop`] below it, in the **lattice frame** (the mount plus `dry_com`)
    /// so the caller can union them onto the chassis `craft_body_shape` and run the existing
    /// `body_contact_wrench` against an
    /// obstacle — the wheels then push off obstacles *and* their contacts can be attributed. `dry_com`
    /// is the same lattice-frame CoM the chassis shape is posed with. A sheared wheel contributes
    /// nothing (it has physically left the rover).
    pub fn wheel_collider_boxes(&self, dry_com: DVec3) -> Vec<BoxShape> {
        self.wheels
            .iter()
            .filter(|w| !w.inert)
            .map(|w| BoxShape {
                center: w.mount + dry_com - DVec3::Y * w.collider_drop,
                half_extents: DVec3::new(WHEEL_HALF_WIDTH_FRAC * w.radius, w.radius, w.radius),
            })
            .collect()
    }

    /// Attribute a world-space obstacle contact `point` to a [`ContactSite`] (WI 631c): the **tire** or
    /// **rim** of a specific wheel, or the **chassis**. `dry_com` is the lattice-frame CoM. The point is
    /// taken into the body frame and tested against each live wheel's swept proxy, centred as in
    /// [`Rover::wheel_collider_boxes`] (the wheel axle is body-local X); a point inside a wheel proxy is that
    /// wheel, classified **rim** when its radial distance from the axle is within `rim_radius` else
    /// **tire**; overlaps resolve to the nearest hub. A point in no wheel proxy is the chassis.
    pub fn classify_contact_site(&self, point: DVec3, _dry_com: DVec3) -> ContactSite {
        let r = DMat3::from_quat(self.body.orientation);
        // CoM-relative body-frame point (the frame `Wheel::mount` lives in).
        let local = r.transpose() * (point - self.body.position);
        let tol = 1e-3;
        let mut best: Option<(f64, ContactSite)> = None;
        for (i, w) in self.wheels.iter().enumerate() {
            if w.inert {
                continue;
            }
            let d = local - (w.mount - DVec3::Y * w.collider_drop);
            let hw = WHEEL_HALF_WIDTH_FRAC * w.radius;
            // Inside this wheel's swept proxy box (axle = body X; disc spans Y/Z)?
            if d.x.abs() > hw + tol || d.y.abs() > w.radius + tol || d.z.abs() > w.radius + tol {
                continue;
            }
            let radial = (d.y * d.y + d.z * d.z).sqrt();
            let site = if radial <= w.rim_radius + tol {
                ContactSite::Rim(i)
            } else {
                ContactSite::Tire(i)
            };
            // Nearest hub wins an overlap (the wheel the point is most centred on).
            let key = d.length();
            if best.is_none_or(|(k, _)| key < k) {
                best = Some((key, site));
            }
        }
        best.map_or(ContactSite::Chassis, |(_, s)| s)
    }

    /// Apply an obstacle impact attributed to a [`ContactSite`] (WI 631c). A `Tire`/`Rim` site drives
    /// **that wheel** through the WI 631b failure ladder + WI 618 shear at the full `closing_speed` (a
    /// direct geometric strike on one wheel needs no side-grading); a `Chassis` site keeps the WI 618
    /// side-graded inference across all facing wheels ([`Rover::shear_on_impact`]). Returns the
    /// [`ImpactOutcome`] for the diagnostic.
    pub fn impact_at_site(
        &mut self,
        closing_speed: f64,
        into_obstacle: DVec3,
        site: ContactSite,
    ) -> ImpactOutcome {
        let i = match site {
            ContactSite::Chassis => return self.shear_on_impact(closing_speed, into_obstacle),
            ContactSite::Tire(i) | ContactSite::Rim(i) => i,
        };
        let mut out = ImpactOutcome::default();
        if closing_speed <= 0.0 || i >= self.wheels.len() || self.wheels[i].inert {
            return out;
        }
        out.peak_demand = closing_speed;
        out.peak_wheel = Some(i);
        out.peak_capacity = self.wheels[i].shear_speed;
        self.wheels[i].apply_impact(closing_speed, i, &mut out);
        out
    }

    /// Height of the body origin above the terrain directly beneath it.
    pub fn height_above_terrain<S: ContactSurface>(&self, terrain: &S) -> f64 {
        self.body.position.y - terrain.height(self.body.position.x, self.body.position.z)
    }

    /// Whether the rover is airborne (WI 630): every still-live wheel is clear of the ground (beyond
    /// its full suspension reach). Used by the app to detect a hard landing for fall damage. A rover
    /// with no live wheels is treated as airborne (nothing holds it up).
    pub fn airborne<S: ContactSurface>(&self, terrain: &S) -> bool {
        let r = DMat3::from_quat(self.body.orientation);
        self.wheels.iter().filter(|w| !w.inert).all(|w| {
            let hub = self.body.position + r * w.mount;
            let clearance = hub.y - terrain.height(hub.x, hub.z);
            clearance > w.rest_length + w.radius + 0.02
        })
    }

    /// The number of hull-shell contact points (WI 765): the per-step surface-query count is bounded by
    /// `3·(wheels + hull_points)` — independent of the surface's crater/chunk content (design R8).
    pub fn hull_point_count(&self) -> usize {
        self.hull_points.len()
    }

    /// Coordinated **counter-steer** for the wheels in `steer` (indices). Each steered wheel's angle
    /// is proportional to its longitudinal (body +Z) offset from the CoM (`mount.z`):
    /// `δ_i = atan(κ · mount.z_i)`, with the gain `κ` scaled so the **farthest** steered wheel
    /// reaches `max_angle` at `input = ±1`. Wheels behind the CoM (negative `mount.z`) therefore
    /// steer the **opposite** way to those ahead, a wheel on the CoM barely steers, and the result is
    /// scale-independent (the gain absorbs the build size). Wheels not listed are set straight.
    pub fn set_steer(&mut self, input: f64, max_angle: f64, steer: &[usize]) {
        for w in &mut self.wheels {
            w.steer = 0.0;
        }
        let max_z = steer
            .iter()
            .filter_map(|&i| self.wheels.get(i))
            .map(|w| w.mount.z.abs())
            .fold(0.0_f64, f64::max);
        if max_z <= 1e-9 || max_angle == 0.0 {
            return;
        }
        let kappa = input * max_angle.tan() / max_z;
        let limit = max_angle.abs() + 0.2;
        for &i in steer {
            if let Some(w) = self.wheels.get_mut(i) {
                w.steer = (kappa * w.mount.z).atan().clamp(-limit, limit);
            }
        }
    }

    /// Apply an obstacle impact to the wheels (WI 618). `closing_speed` is the rover's approach speed
    /// into the obstacle (m/s, ≥ 0 — zero when leaning/separating, so leaning never shears) and
    /// `into_obstacle` is the (horizontal, unit) direction toward it. Each still-live wheel feels an
    /// effective impact speed `closing_speed × share`, where a near wheel (facing the obstacle) gets
    /// ~the full speed and a far one only [`SHEAR_SIDE_BIAS`]; it shears (marked [`Wheel::inert`])
    /// when that exceeds its rated [`Wheel::shear_speed`]. So a slow nudge shears nothing, a fast hit
    /// shears the near wheels, and a very fast one can take them all. Returns an [`ImpactOutcome`] for
    /// diagnostics. The caller drops the sheared indices from its drive/steer groups.
    pub fn shear_on_impact(&mut self, closing_speed: f64, into_obstacle: DVec3) -> ImpactOutcome {
        let mut out = ImpactOutcome::default();
        if closing_speed <= 0.0 {
            return out;
        }
        let into = DVec3::new(into_obstacle.x, 0.0, into_obstacle.z).normalize_or_zero();
        let r = DMat3::from_quat(self.body.orientation);
        for i in 0..self.wheels.len() {
            if self.wheels[i].inert {
                continue;
            }
            let m = r * self.wheels[i].mount;
            let dir = DVec3::new(m.x, 0.0, m.z).normalize_or_zero();
            let facing = dir.dot(into).max(0.0);
            let demand = closing_speed * (SHEAR_SIDE_BIAS + (1.0 - SHEAR_SIDE_BIAS) * facing);
            if demand > out.peak_demand {
                out.peak_demand = demand;
                out.peak_wheel = Some(i);
                out.peak_capacity = self.wheels[i].shear_speed;
            }
            // The graded failure ladder (WI 631b): below the mount shear, the soft components fail
            // first (tire, then rim, then damper); at/above it the wheel shears clean off (WI 618).
            self.wheels[i].apply_impact(demand, i, &mut out);
        }
        out
    }

    /// Apply a **hard-landing** impact to the wheels (WI 630). A vertical fall hits every wheel
    /// roughly equally, so — unlike [`Rover::shear_on_impact`], which is horizontal and side-graded —
    /// each still-live wheel feels the full `closing_speed` (the rover's downward speed at touchdown)
    /// and shears when that exceeds its rated [`Wheel::shear_speed`]. A gentle landing shears nothing;
    /// a hard enough drop tears the wheels off. Returns an [`ImpactOutcome`] for the diagnostic.
    pub fn shear_on_landing(&mut self, closing_speed: f64) -> ImpactOutcome {
        let mut out = ImpactOutcome::default();
        if closing_speed <= 0.0 {
            return out;
        }
        for i in 0..self.wheels.len() {
            if self.wheels[i].inert {
                continue;
            }
            // Track the most-stressed (lowest-rated) live wheel for the diagnostic.
            if out.peak_wheel.is_none() || self.wheels[i].shear_speed < out.peak_capacity {
                out.peak_demand = closing_speed;
                out.peak_wheel = Some(i);
                out.peak_capacity = self.wheels[i].shear_speed;
            }
            // A hard landing applies the same graded ladder as a horizontal impact (WI 631b): a heavy
            // touchdown can blow tires / bend rims before the drop is fatal enough to shear the wheels.
            self.wheels[i].apply_impact(closing_speed, i, &mut out);
        }
        out
    }
}

/// Where an obstacle contact landed on the rover (WI 631c): a specific wheel's tire/rim, or the
/// chassis hull. The geometric attribution that replaces the WI 618 hull-only `impacted: chassis`
/// inference, driving the WI 631b failure ladder a real wheel-level trigger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactSite {
    /// The chassis hull (no wheel was the first contact).
    Chassis,
    /// Wheel `i`'s tire (outer rolling surface).
    Tire(usize),
    /// Wheel `i`'s rim (inner radius — e.g. a blown/low tire running on the rim).
    Rim(usize),
}

/// A wheel's audit values (WI 3121).
#[derive(Clone, Copy, Debug)]
pub struct WheelCoupling {
    /// The strut on the chassis, on the summed inverse mass of every live wheel's mount.
    pub chassis: Coupling,
    /// The tire's ground spring through a grade's slope to the chassis's horizontal force (WI 3262),
    /// at the audit's 45° grade, on the larger of the patches' summed inverse masses along X and Z.
    pub slope: Coupling,
    /// The wheel's spin law (WI 3279): `slip` is one spin sub-step's `h·λ` at rest on bedrock, under
    /// the grip load's cap. It fails only where [`MAX_SPIN_SUBSTEPS`] cannot bring it inside the bound.
    pub spin: Coupling,
    /// The corner's quarter-car; a strut without an axle has no hop mode (`hop` 0).
    pub quarter_car: QuarterCar,
}

/// A rover's audit values (WI 3121): one per live wheel, and the hull contact.
#[derive(Clone, Debug)]
pub struct RoverCouplings {
    pub wheels: Vec<WheelCoupling>,
    pub hull: Option<Coupling>,
    /// The tire patches (WI 3178): the sideways stick and its damper on the patches' lateral inverse
    /// mass, and the rolling fade's slope on their longitudinal inverse mass as `slip`.
    pub grip: Coupling,
    /// A braked wheel's hold (WI 3241): its stick and damper on the patches' longitudinal inverse mass.
    pub hold: Coupling,
}

/// What an obstacle impact did to the wheels (WI 618): which wheels sheared, plus the most-stressed
/// live wheel and the effective impact speed it felt vs. its rated speed — the data behind the
/// impact diagnostic. All speeds in m/s.
#[derive(Clone, Debug, Default)]
pub struct ImpactOutcome {
    /// Indices of wheels that sheared off this impact.
    pub sheared: Vec<usize>,
    /// Indices of wheels whose tire newly blew out this impact (WI 631b).
    pub blown_tires: Vec<usize>,
    /// Indices of wheels whose rim newly bent this impact (WI 631b).
    pub bent_rims: Vec<usize>,
    /// Indices of wheels whose damper newly blew this impact (WI 631b).
    pub blown_dampers: Vec<usize>,
    /// The most-stressed still-live wheel at the moment of impact (if any).
    pub peak_wheel: Option<usize>,
    /// The effective impact speed that wheel felt (closing × share), m/s.
    pub peak_demand: f64,
    /// That wheel's rated shear speed, m/s — shears when `peak_demand` exceeds it.
    pub peak_capacity: f64,
}

/// The result of assembling a rover from a built lattice (WI 607): the rover plus
/// its drivetrain binding (which wheels drive / steer, by index into `rover.wheels`)
/// and the powertrain that feeds the drive wheels (WI 609).
#[derive(Clone, Debug)]
pub struct RoverAssembly {
    /// The assembled rover (chassis body + wheels).
    pub rover: Rover,
    /// Indices into `rover.wheels` that receive drive/motor torque.
    pub drive: Vec<usize>,
    /// Indices into `rover.wheels` that turn with steering input.
    pub steer: Vec<usize>,
    /// The drive power source (combustion / electric) derived from the build's devices/parts
    /// (WI 609): an `Engine`+`Tank` build burns fuel, a `Battery` build draws charge (solar from
    /// panels), and a build with neither gets a self-sustaining default. A craft with vehicle parts
    /// (WI 3630) gets no default: see [`build_vehicle_powertrain`].
    pub powertrain: RoverPowertrain,
    /// The vehicle part each wheel came from, by index into `rover.wheels` (WI 3630); `None` for a
    /// station's wheel.
    pub wheel_parts: Vec<Option<u32>>,
}

/// The tensile strength (Pa) of the chassis voxel nearest `point` (craft frame) — the material a
/// wheel mount inherits for its shear strength (WI 618). Zero when the craft has no voxels.
fn nearest_material_strength(craft: &VoxelCraft, point: DVec3) -> f64 {
    let s = craft.cell_size;
    craft
        .voxels
        .iter()
        .map(|v| {
            let center = (v.cell.as_dvec3() + DVec3::splat(0.5)) * s;
            ((center - point).length_squared(), v.material.strength)
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, strength)| strength)
        .unwrap_or(0.0)
}

/// The components of one wheel station gathered during assembly (WI 630): the optional suspension, the
/// rim (with its mass), the tire (with its mass), and the station mount (set by any component, which
/// are co-located). A station is a wheel once it has a rim and a tire.
type StationParts = (
    Option<SuspensionSpec>,
    Option<(RimSpec, f64)>,
    Option<(TireSpec, f64)>,
    DVec3,
);

/// Compose the three wheel-station components into a single runtime [`Wheel`] (WI 630). The effective
/// rolling radius is `rim.radius + tire.profile`; ride height comes from the suspension; spin inertia
/// (½·m·r², solid disk) from the unsprung `inertia_mass` (rim + tire); grip and slip from the tire;
/// and the rated shear speed from the chassis material at `mount_local` (WI 618). The suspension
/// spring / damping / max force are placeholders — [`assemble_rover`] re-sizes them to the assembled
/// mass. Returns `None` for a degenerate component set (non-positive radius or mass), so a bad station
/// is skipped rather than producing a non-physical wheel. With the pre-split tire defaults (grip 1.0,
/// slip = `C_LONG`/`C_LAT`) and a migrated radius split, this reproduces the pre-split wheel exactly.
fn compose_wheel(
    susp: SuspensionSpec,
    rim: RimSpec,
    tire: TireSpec,
    mount_local: DVec3,
    inertia_mass: f64,
    com: DVec3,
    craft: &VoxelCraft,
) -> Option<Wheel> {
    let radius = rim.radius + tire.profile;
    if radius <= 0.0 || inertia_mass <= 0.0 {
        return None;
    }
    // The rover core mounts wheels relative to the body's CoM (`body.position`).
    let mut w = Wheel::new(mount_local - com);
    w.radius = radius;
    // The rim radius is the run-on-rim target if the tire blows (WI 631b).
    w.rim_radius = rim.radius;
    w.rest_length = susp.rest_length;
    w.wheel_inertia = (0.5 * inertia_mass * radius * radius).max(0.02);
    w.shear_speed = rated_shear_speed(nearest_material_strength(craft, mount_local));
    w.grip_scale = tire.grip_scale;
    w.slip_long = tire.slip_long;
    w.slip_lat = tire.slip_lat;
    w.tire_stiffness = tire.stiffness;
    w.rigid_suspension = susp.rigid;
    // Quarter-car unsprung mass (WI 631a): the rim + tire mass becomes this corner's own vertical DOF.
    // The axle starts at the suspension free length and settles under load over the first frames.
    w.unsprung_mass = inertia_mass;
    w.suspension_travel = susp.travel;
    w.axle_drop = susp.rest_length;
    Some(w)
}

/// Assemble a [`Rover`] from a built `craft` (WI 607), placing its centre of mass at
/// world `position` under `gravity`. Mass / inertia / CoM come from the chassis voxels
/// **and** attached parts ([`VoxelCraft::mass_properties`]). Each wheel comes from a **complete
/// component station** (a [`PartKind::Suspension`] + [`PartKind::Rim`] + [`PartKind::Tire`] sharing
/// a station id), with its drive and steer groups from the rim's flags, or from a **vehicle part**
/// that is a wheel on an axle, with them from the axle and its shaft (WI 3630). [`compose_wheel`]
/// makes the [`Wheel`] of either (WI 630).
///
/// Returns `None` when the craft has no mass or **no wheels** of either sort — a lattice
/// without wheels is not a rover (the rocket assembly path handles those). This is the
/// deterministic rocket-vs-rover discriminator: wheels ⇒ rover.
pub fn assemble_rover(craft: &VoxelCraft, position: DVec3, gravity: f64) -> Option<RoverAssembly> {
    let mp = craft.mass_properties()?;

    // The component specs of one wheel gathered before composition (WI 631a): so the unsprung masses
    // can be reclassified off the sprung body before wheels are mounted CoM-relative to it.
    struct RawWheel {
        susp: SuspensionSpec,
        rim: RimSpec,
        tire: TireSpec,
        mount: DVec3,
        unsprung: f64,
        /// The vehicle part it came from and that part's shear speed (WI 3630).
        part: Option<(u32, f64)>,
    }
    // A wheel with no suspension rides on its tire via a strut this long.
    let bare_strut =
        |rim: &RimSpec, tire: &TireSpec| SuspensionSpec::rigid(0.3 * (rim.radius + tire.profile));
    let mut raw: Vec<RawWheel> = Vec::new();

    // Component stations: group the components by station id. A station becomes a wheel when
    // it has a **rim and a tire**; the **suspension is optional** — when absent the wheel rides on the
    // tire via a rigid strut (WI 630). Sorted by id for a deterministic wheel order; incomplete
    // stations are skipped. The unsprung mass of each wheel is its rim + tire mass.
    let mut stations: std::collections::BTreeMap<u32, StationParts> =
        std::collections::BTreeMap::new();
    for part in &craft.parts {
        let Some(id) = part.station else { continue };
        let entry = stations.entry(id).or_default();
        entry.3 = part.mount;
        match part.kind {
            PartKind::Suspension(s) if entry.0.is_none() => entry.0 = Some(s),
            PartKind::Rim(r) if entry.1.is_none() => entry.1 = Some((r, part.mass)),
            PartKind::Tire(t) if entry.2.is_none() => entry.2 = Some((t, part.mass)),
            _ => {}
        }
    }
    for (_, (susp, rim, tire, mount)) in stations {
        let (Some((rim, rim_mass)), Some((tire, tire_mass))) = (rim, tire) else {
            continue; // incomplete station — needs at least a rim and a tire
        };
        let susp = susp.unwrap_or_else(|| bare_strut(&rim, &tire));
        raw.push(RawWheel {
            susp,
            rim,
            tire,
            mount,
            unsprung: rim_mass + tire_mass,
            part: None,
        });
    }
    // Vehicle parts' wheels (WI 3630), after the stations'. Their mounts are their hubs until the
    // corners are sized, which gives the height of their struts.
    raw.extend(craft.fitted_wheels().into_iter().map(|w| RawWheel {
        susp: w.suspension.unwrap_or_else(|| bare_strut(&w.rim, &w.tire)),
        rim: w.rim,
        tire: w.tire,
        mount: w.hub,
        unsprung: w.mass,
        part: Some((w.part, w.shear_speed)),
    }));

    if raw.is_empty() {
        return None; // a lattice without wheels is not a rover (the rocket path handles those)
    }

    // Reclassify the unsprung masses off the sprung chassis body (WI 631a): each corner's (capped)
    // unsprung mass gains its own vertical DOF, so the chassis body's **translational** mass is reduced
    // by the same amount — weight is then conserved (the axles carry their own gravity through the tire)
    // rather than double-counted. The body keeps the **full** CoM and inertia tensor: the wheels are
    // still rigidly mounted horizontally and resist body rotation, so stripping their inertia (they sit
    // far out at the corners, contributing disproportionately) would make a heavy-wheel build tumble.
    // Keeping full inertia is the conservative, stable choice and leaves wheel mounts as in WI 630.
    // A **compliant** (sprung) wheel gets its own axle DOF, so its (capped) rim+tire mass is
    // reclassified onto the axle. A **no-suspension** wheel is the rigid limit (`k_susp → ∞`): the axle
    // is locked to the chassis and the body rides directly on the tyre, so there is no independent axle
    // — its mass stays on the sprung body (contributes 0 unsprung).
    let cap = UNSPRUNG_FRACTION * mp.mass / raw.len() as f64;
    let unsprung: Vec<(f64, DVec3)> = raw
        .iter()
        .map(|r| {
            let m = if r.susp.rigid {
                0.0
            } else {
                r.unsprung.min(cap)
            };
            (m, r.mount)
        })
        .collect();
    let total_unsprung: f64 = unsprung.iter().map(|(m, _)| *m).sum();
    let sprung_mass = (mp.mass - total_unsprung).max(1e-9);
    let com = mp.center_of_mass;
    let sprung_inertia = mp.inertia;

    // Pass 2 — compose each raw wheel into a runtime wheel; drive/steer membership from the rim flags.
    let mut wheels = Vec::new();
    let mut drive = Vec::new();
    let mut steer = Vec::new();
    let mut wheel_parts = Vec::new();
    for (rw, &(u_eff, _)) in raw.iter().zip(&unsprung) {
        if let Some(mut w) =
            compose_wheel(rw.susp, rw.rim, rw.tire, rw.mount, rw.unsprung, com, craft)
        {
            // The capped vertical unsprung mass (the spin inertia keeps the full rim+tire mass).
            w.unsprung_mass = u_eff;
            if let Some((_, shear_speed)) = rw.part {
                w.shear_speed = shear_speed;
            }
            wheel_parts.push(rw.part.map(|(id, _)| id));
            let i = wheels.len();
            if rw.rim.drive {
                drive.push(i);
            }
            if rw.rim.steer {
                steer.push(i);
            }
            wheels.push(w);
        }
    }
    if wheels.is_empty() {
        return None;
    }

    // Size each wheel with [`size_corner`] (WI 3179). A bare fixture (sprung, no unsprung mass) keeps the
    // legacy series contact, uncapped.
    let n = wheels.len() as f64;
    let load = (sprung_mass * gravity / n).max(1.0);
    let m_corner = sprung_mass / n;
    // Total static load each corner's tire carries at rest (the grip load-sensitivity reference).
    let corner_static = (mp.mass * gravity / n).max(1.0);
    // The chassis's inverse mass at the wheel mounts, which the couplings audit reads.
    let mounts = mounts_inverse_mass(sprung_mass, sprung_inertia.inverse(), wheels.iter());
    // Standard gravity at least, so a rigid strut's damper keeps its range at low gravity (WI 3288).
    let cap_load = (sprung_mass * gravity.max(STANDARD_GRAVITY) / n).max(1.0);
    for w in &mut wheels {
        w.max_force = (cap_load * 6.0).max(1.0e3);
        if w.unsprung_mass < MIN_UNSPRUNG_MASS && !w.rigid_suspension {
            w.stiffness = RIGID_STRUT_STIFFNESS;
            let k_eff = series_stiffness(w.stiffness, w.tire_stiffness);
            w.damping = 2.0 * 0.7 * (k_eff * m_corner).sqrt();
            w.static_load = 0.0;
            continue;
        }
        let sized = size_corner(&CornerSpec {
            rigid: w.rigid_suspension,
            corner_mass: m_corner,
            unsprung_mass: w.unsprung_mass,
            corner_load: load,
            static_load: corner_static,
            rest_length: w.rest_length,
            profile: w.radius - w.rim_radius,
            tire_rate: w.tire_stiffness,
            mounts,
            dt: SUBSTEP_DT,
        });
        w.stiffness = sized.stiffness;
        w.damping = sized.damping;
        w.tire_stiffness = sized.tire_stiffness;
        w.ride_bound = sized.ride_bound;
        w.static_load = corner_static;
    }
    // A vehicle part's wheel is placed where its hub stands (WI 3630), so its mount is that place
    // raised by the length its strut stands at under an equal share of the weight.
    for (w, _) in wheels
        .iter_mut()
        .zip(&wheel_parts)
        .filter(|(_, part)| part.is_some())
    {
        let sag = if w.rigid_suspension || w.unsprung_mass < MIN_UNSPRUNG_MASS {
            0.0
        } else {
            load / w.stiffness
        };
        let standing = (w.rest_length - sag).max(0.0);
        w.mount.y += standing;
        w.axle_drop = standing;
        w.collider_drop = standing;
    }

    // Powertrain (WI 609): an `Engine` device is a combustion engine for the rover (drivetrain),
    // not thrust; `Tank` feeds it, `Battery` + `SolarPanel` parts are the electric path. Sized to the
    // total assembled mass (the whole rover the drivetrain has to move), not the sprung fraction.
    let count_dev = |k: DeviceKind| craft.devices.iter().filter(|d| d.kind == k).count();
    let solar = craft
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::SolarPanel))
        .count();
    // The selected motor (WI 652): the first Engine device's tier sizes torque + top-speed; `None`
    // keeps the mass-derived default. Each drive wheel's spin cap follows the motor's top-speed.
    let motor = craft
        .devices
        .iter()
        .find(|d| d.kind == DeviceKind::Engine)
        .and_then(|d| d.motor);
    let powertrain = if craft.vehicle_parts.is_empty() {
        build_powertrain(
            motor,
            count_dev(DeviceKind::Engine),
            count_dev(DeviceKind::Tank),
            count_dev(DeviceKind::Battery),
            solar,
            mp.mass,
            drive.len(),
        )
    } else {
        build_vehicle_powertrain(craft, solar, mp.mass, drive.len())
    };
    for &i in &drive {
        if let Some(w) = wheels.get_mut(i) {
            w.max_spin = powertrain.top_speed;
        }
    }

    let body = ActiveBody::new(position, DVec3::ZERO, sprung_mass, sprung_inertia);
    let mut rover = Rover::new(body, wheels, gravity);
    // Dense, orientation-general hull contact points from the craft shell (WI 634); keep the wheel-corner
    // belly fallback for a degenerate (point-less) hull so the chassis never tunnels. Retained as the
    // fallback when no hull shape is available.
    let hull = if craft.vehicle_parts.is_empty() {
        hull_contact_points(craft, com)
    } else {
        ground_points(craft, com, MAX_HULL_POINTS)
    };
    if !hull.is_empty() {
        rover.hull_points = hull;
    }
    Some(RoverAssembly {
        rover,
        drive,
        steer,
        powertrain,
        wheel_parts,
    })
}

/// Cap on hull contact points; a large build subsamples to this, trading ramp-lip fidelity for a
/// flat cost (the sampling resolution is the lever — see the design's bounded-cost requirement).
const MAX_HULL_POINTS: usize = 96;

/// A bounded, CoM-relative set of hull contact points over the chassis **shell** (WI 634): for each
/// occupied cell, the centre of every face whose neighbour cell is empty (an exposed hull face). The
/// set is **orientation-general** — it has faces pointing in every direction, so an upside-down or
/// on-its-side rover rests on it, not just an upright one — and **bounded** independent of build size
/// (subsampled by a deterministic stride past a cap), so the per-sub-step contact cost stays flat.
fn hull_contact_points(craft: &VoxelCraft, com: DVec3) -> Vec<DVec3> {
    use std::collections::HashSet;
    let s = craft.cell_size;
    let occupied: HashSet<IVec3> = craft.voxels.iter().map(|v| v.cell).collect();
    let faces = [
        IVec3::new(1, 0, 0),
        IVec3::new(-1, 0, 0),
        IVec3::new(0, 1, 0),
        IVec3::new(0, -1, 0),
        IVec3::new(0, 0, 1),
        IVec3::new(0, 0, -1),
    ];
    let mut pts = Vec::new();
    for v in &craft.voxels {
        let center = (v.cell.as_dvec3() + DVec3::splat(0.5)) * s;
        for f in faces {
            if !occupied.contains(&(v.cell + f)) {
                pts.push(center + f.as_dvec3() * (0.5 * s) - com);
            }
        }
    }
    if pts.len() > MAX_HULL_POINTS {
        let stride = pts.len().div_ceil(MAX_HULL_POINTS);
        pts = pts.iter().step_by(stride).copied().collect();
    }
    pts
}

/// The chassis's inverse mass along its up axis at the given wheels' mounts, summed (WI 3121): how the
/// strut forces load the body, as the contact audit sums a face's vertices.
fn mounts_inverse_mass<'a>(
    mass: f64,
    inverse_inertia: DMat3,
    wheels: impl Iterator<Item = &'a Wheel>,
) -> f64 {
    wheels
        .map(|w| {
            let a = w.mount.cross(DVec3::Y);
            1.0 / mass + a.dot(inverse_inertia * a)
        })
        .sum()
}

/// The share of its profile a tire of authored `rate` (N/m) sags at rest (WI 3179):
/// `TIRE_REFERENCE_LOADING / rate`, at most `TIRE_SAG_SHARE_MAX`.
pub fn tire_sag_share(rate: f64) -> f64 {
    if rate > 0.0 {
        (TIRE_REFERENCE_LOADING / rate).min(TIRE_SAG_SHARE_MAX)
    } else {
        TIRE_SAG_SHARE_MAX
    }
}

/// What one corner's ride is sized from (WI 3179).
#[derive(Clone, Copy, Debug)]
struct CornerSpec {
    /// A rigid strut: the body rides on the tire.
    rigid: bool,
    /// The sprung mass the corner carries (kg).
    corner_mass: f64,
    /// The axle's mass (kg); 0 on a rigid strut.
    unsprung_mass: f64,
    /// The sprung corner's weight (N).
    corner_load: f64,
    /// The whole corner's weight on its tire (N).
    static_load: f64,
    /// The strut's rest length (m).
    rest_length: f64,
    /// The tire's profile (m).
    profile: f64,
    /// The tire's authored rate (N/m).
    tire_rate: f64,
    /// The chassis's summed inverse mass at the wheel mounts (1/kg).
    mounts: f64,
    /// The substep (s).
    dt: f64,
}

/// One corner's sized ride (WI 3179).
#[derive(Clone, Copy, Debug, PartialEq)]
struct CornerSizing {
    stiffness: f64,
    damping: f64,
    tire_stiffness: f64,
    ride_bound: bool,
}

/// Size one corner's strut, damper and tire (WI 3179).
///
/// A sprung corner's strut and tire in series carry its weight at a sag of [`RIDE_SAG_SHARE`] of the
/// strut's rest length. Its ride frequency is then `√(g/(RIDE_SAG_SHARE·rest_length))`. The tire sags
/// [`tire_sag_share`] of its profile, floored at `TIRE_TO_SUSPENSION_RATIO + 1` times the ride rate.
/// The strut is solved in series from both, and its damper from the quarter-car's ride mode for heave
/// ζ [`RIDE_DAMPING_RATIO`]. A rigid-strut corner rides on its tire, sagging [`tire_sag_share`] of its
/// profile, damped at the same ζ.
///
/// The substep bounds what the law asks. The axle springs stay under `(TIRE_OMEGA_DT_MAX/dt)²·m_u`, and
/// a rigid corner's series rate under `(TIRE_OMEGA_DT_MAX/dt)²/mounts`. Every damper is held to
/// `c·mounts·dt ≤ RIDE_DAMPING_H_MAX`. A corner any of these hold is `ride_bound`.
fn size_corner(c: &CornerSpec) -> CornerSizing {
    let omega_max = TIRE_OMEGA_DT_MAX / c.dt;
    let damping_max = RIDE_DAMPING_H_MAX / (c.mounts * c.dt);
    let tire_geometric = c.static_load / (tire_sag_share(c.tire_rate) * c.profile);
    if c.rigid {
        // The series rate stays well under the strut's, so the tire solved from it is finite.
        let ceiling = (omega_max * omega_max / c.mounts).min(0.5 * RIGID_STRUT_STIFFNESS);
        let series = tire_geometric.min(ceiling);
        let critical = 2.0 * RIDE_DAMPING_RATIO * (series * c.corner_mass).sqrt();
        return CornerSizing {
            stiffness: RIGID_STRUT_STIFFNESS,
            damping: critical.min(damping_max),
            tire_stiffness: series * RIGID_STRUT_STIFFNESS / (RIGID_STRUT_STIFFNESS - series),
            ride_bound: tire_geometric > ceiling || critical > damping_max,
        };
    }
    let m_s = c.corner_mass;
    let m_u = c.unsprung_mass;
    let ceiling = omega_max * omega_max * m_u;
    let ride_rate = c.corner_load / (RIDE_SAG_SHARE * c.rest_length);
    let tire = tire_geometric
        .max((TIRE_TO_SUSPENSION_RATIO + 1.0) * ride_rate)
        .min(ceiling);
    let strut_law = if tire > ride_rate {
        ride_rate * tire / (tire - ride_rate)
    } else {
        f64::INFINITY
    };
    let strut = strut_law.min(ceiling);
    // The tire's damper as the runtime sizes it; the strut's from the ride mode's shape (1, u):
    // ζ = (c_s·(1−u)² + c_t·u²) / (2·ω·(m_s + m_u·u²)).
    let tire_damping = 2.0 * TIRE_DAMPING_RATIO * (tire * m_u).sqrt();
    let ride = quarter_car(m_s, m_u, strut, 0.0, tire, tire_damping).ride;
    let u = (strut - ride * ride * m_s) / strut;
    let wanted = 2.0 * RIDE_DAMPING_RATIO * ride * (m_s + m_u * u * u) - tire_damping * u * u;
    let strut_damping = (wanted / ((1.0 - u) * (1.0 - u))).max(0.0);
    CornerSizing {
        stiffness: strut,
        damping: strut_damping.min(damping_max),
        tire_stiffness: tire,
        ride_bound: strut_law > ceiling || strut_damping > damping_max,
    }
}

/// Two springs in series (WI 630): the combined rate `ks·kt / (ks + kt)`, always softer than the
/// softer of the two. Used to combine the suspension and tire springs into one effective contact
/// spring, so a no-suspension (rigid-strut) wheel rides on the tire and a soft tire softens the ride.
fn series_stiffness(ks: f64, kt: f64) -> f64 {
    let sum = ks + kt;
    if sum <= 0.0 {
        0.0
    } else {
        ks * kt / sum
    }
}

/// The rate at which a wheel's slip law pulls its spin to the rolling speed (WI 3279): the derivative of
/// the spin's acceleration `−fx·r/I` with respect to spin at zero slip, for a grip limit `fmax` and a
/// patch speed `v_long`.
fn spin_rate(w: &Wheel, fmax: f64, v_long: f64) -> f64 {
    fmax * w.slip_long * w.radius * w.radius / (w.wheel_inertia * (v_long.abs() + 1.0))
}

/// How many sub-steps the spin takes in a substep whose spin law moves it `h_lambda` (`dt` times
/// [`spin_rate`]) (WI 3279): one while that fits [`SLIP_BOUND`], else enough that each sub-step's does,
/// up to [`MAX_SPIN_SUBSTEPS`]. One for a non-finite rate.
pub fn spin_substep_count(h_lambda: f64) -> usize {
    if !h_lambda.is_finite() || h_lambda <= SLIP_BOUND {
        return 1;
    }
    ((h_lambda / SLIP_BOUND).ceil() as usize).min(MAX_SPIN_SUBSTEPS)
}

/// Step a loaded wheel's spin over `dt` at a fixed patch speed `v_long` and slip angle (WI 3279). An
/// explicit step overshoots the rolling speed once `dt` times the spin law's rate passes 1, so the spin
/// takes [`spin_substep_count`] equal sub-steps. Each re-evaluates the slip ratio, the slip law, the
/// drive torque under traction control and the brake. Returns the sub-steps' mean law forces
/// (longitudinal, lateral) and the spin they leave.
fn spin_substeps(w: &Wheel, v_long: f64, slip_angle: f64, fmax: f64, dt: f64) -> (f64, f64, f64) {
    let n = spin_substep_count(dt * spin_rate(w, fmax, v_long));
    let h = dt / n as f64;
    let mut wheel = *w;
    // −0.0 is the exact additive identity, so a single sub-step returns its forces bit for bit.
    let (mut fx, mut fy) = (-0.0, -0.0);
    for _ in 0..n {
        let slip_ratio = (wheel.spin * wheel.radius - v_long) / (v_long.abs() + 1.0);
        let (fx_k, fy_k) = tire_forces(
            slip_ratio,
            slip_angle,
            fmax,
            wheel.slip_long,
            wheel.slip_lat,
        );
        fx += fx_k;
        fy += fy_k;
        let drive = motor_torque(&wheel) * traction_control(slip_ratio);
        wheel.spin += (drive + -fx_k * wheel.radius) / wheel.wheel_inertia * h;
        wheel.spin = apply_brake(wheel.spin, wheel.brake, wheel.wheel_inertia, h);
    }
    (fx / n as f64, fy / n as f64, wheel.spin)
}

/// Drive torque after the motor's speed limit: it falls to zero as the wheel
/// approaches [`MAX_WHEEL_SPIN`], so the wheels cannot spin up without bound.
fn motor_torque(w: &Wheel) -> f64 {
    let scale = (1.0 - w.spin.abs() / w.max_spin).clamp(0.0, 1.0);
    w.drive_torque * scale
}

/// Slip ratio at which traction control begins rolling off the drive torque (WI 651): peak grip is
/// near here, so above it the extra torque only spins the wheel.
const TC_SLIP_TARGET: f64 = 0.10;
/// Roll-off width (WI 651): how quickly the torque factor falls past the target. Smaller ⇒ firmer.
/// Tuned (visual pass) so a floored launch settles near the grip peak (~0.2 slip) rather than ~0.7.
const TC_SLIP_WIDTH: f64 = 0.06;

/// Soft traction-control factor in `(0, 1]` for the applied drive torque (WI 651): `1` at or below the
/// target slip, then a smooth Lorentzian roll-off above it, so a floored throttle settles near the
/// grip limit (hooks up) instead of spinning the wheel out. **Non-increasing** — it never raises
/// torque, so it cannot destabilise the integrator. Below the target it is exactly `1`, leaving the
/// hand-built low-slip stability fixtures unchanged.
fn traction_control(slip_ratio: f64) -> f64 {
    let excess = (slip_ratio.abs() - TC_SLIP_TARGET).max(0.0);
    let x = excess / TC_SLIP_WIDTH;
    1.0 / (1.0 + x * x)
}

/// Apply `brake` torque to a wheel's `spin` over `dt` **without overshooting zero** (WI 618). A brake
/// can stop a wheel, not spin it backwards — clamping at zero avoids the huge-brake / low-inertia
/// chatter (spin flipping sign every sub-step) that made straight-line braking feel mushy. Once the
/// wheel locks (`spin == 0`) the tire brakes at the grip limit via its (large) longitudinal slip.
fn apply_brake(spin: f64, brake: f64, inertia: f64, dt: f64) -> f64 {
    if brake <= 0.0 || spin == 0.0 {
        return spin;
    }
    let delta = brake / inertia * dt; // magnitude the brake would shed this sub-step
    if spin.abs() <= delta {
        0.0
    } else {
        spin - spin.signum() * delta
    }
}

/// Rolling resistance of magnitude `drag` (`rr·N`) on a hub rolling at `v_long` (WI 3178): it fades
/// in over [`ROLLING_FADE_SPEED`], so it is 0 at rest and the full `drag` against the roll above 0.2 m/s.
fn rolling_force(drag: f64, v_long: f64) -> f64 {
    -drag * (v_long / ROLLING_FADE_SPEED).tanh()
}

/// A tire patch's state for [`patch_grip`] (WI 3178).
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    /// The patch's world point: the hub over the ground.
    pub point: DVec3,
    /// The ground-tangent rolling and sideways directions.
    pub forward: DVec3,
    pub lateral: DVec3,
    /// The hub's sideways speed.
    pub v_lat: f64,
    /// The slip-angle law's slope at zero slip, `fmax·C_lat/(|v_long| + EPS)`.
    pub law_slope: f64,
    /// The slip-angle law's sideways force.
    pub law_fy: f64,
    /// The grip the longitudinal force leaves, `√(fmax² − fx²)`; 0 off the ground.
    pub grip_left: f64,
}

/// The tire's sideways force and its anchor out (WI 3178). At crawling speed the slip-angle law is
/// far stiffer than one substep can carry, so at rest it flips at the friction limit every substep.
/// There the patch holds on a stick to its anchor instead, `−k·s − c·v_lat` with `s` the patch's
/// sideways offset from it, while that force is inside the grip left. The stick engages only where the
/// law's slope exceeds `c`; elsewhere, or past the grip, the law's force applies and the anchor moves
/// to the patch. A held anchor follows the wheel along its rolling direction. No grip drops it.
pub fn patch_grip(patch: &Patch, anchor: Option<DVec3>, k: f64, c: f64) -> (f64, Option<DVec3>) {
    if patch.grip_left <= 0.0 {
        return (patch.law_fy, None);
    }
    let held = anchor.unwrap_or(patch.point);
    let offset = patch.point - held;
    let f = -k * offset.dot(patch.lateral) - c * patch.v_lat;
    if patch.law_slope > c && f.abs() <= patch.grip_left {
        (f, Some(held + patch.forward * offset.dot(patch.forward)))
    } else {
        (patch.law_fy, Some(patch.point))
    }
}

/// A braked tire patch's state for [`brake_hold`] (WI 3241).
#[derive(Clone, Copy, Debug)]
pub struct HoldPatch {
    /// The patch's world point: the hub over the ground.
    pub point: DVec3,
    /// The ground-tangent rolling and sideways directions.
    pub forward: DVec3,
    pub lateral: DVec3,
    /// The hub's speed along `forward`.
    pub v_long: f64,
    /// The wheel's spin as the step starts (rad/s); 0 once its brake has locked it.
    pub spin: f64,
    /// The brake's torque (N·m) and the wheel's radius (m).
    pub brake: f64,
    pub radius: f64,
    /// The grip the sideways force leaves, `√(fmax² − fy²)`; 0 off the ground.
    pub grip_left: f64,
    /// The slip law's longitudinal force with the rolling resistance (N), what the patch gets unheld.
    pub law: f64,
}

/// A braked wheel's longitudinal force, when it holds, and its anchor out (WI 3241). A locked wheel's
/// slip law is too soft to stop a creep on a slope, so a braked wheel with no spin holds its patch on a
/// stick to its anchor, `−k·s − c·v_long` with `s` the patch's offset from it along `forward`, while that
/// force is inside both the grip left and the brake's `brake/radius`. Past the grip, while the grip binds
/// before the brake and the slip law gives less than the grip, the patch slides at the grip (WI 3288): at
/// low gravity the grip falls below `c` times a locked wheel's slide speed, so the stick alone never
/// catches it again. Otherwise the slip law applies (`None`). Past either, the anchor moves to the patch.
/// A held anchor follows the wheel sideways. An unbraked or turning wheel has no anchor.
pub fn brake_hold(
    patch: &HoldPatch,
    anchor: Option<DVec3>,
    k: f64,
    c: f64,
) -> (Option<f64>, Option<DVec3>) {
    if patch.brake <= 0.0 || patch.spin != 0.0 || patch.grip_left <= 0.0 {
        return (None, None);
    }
    let held = anchor.unwrap_or(patch.point);
    let offset = patch.point - held;
    let f = -k * offset.dot(patch.forward) - c * patch.v_long;
    if f.abs() <= patch.grip_left.min(patch.brake / patch.radius) {
        (
            Some(f),
            Some(held + patch.lateral * offset.dot(patch.lateral)),
        )
    } else if patch.grip_left <= patch.brake / patch.radius && patch.law.abs() < patch.grip_left {
        (
            Some(f.clamp(-patch.grip_left, patch.grip_left)),
            Some(patch.point),
        )
    } else {
        (None, Some(patch.point))
    }
}

/// Simplified slip-based tire forces (longitudinal, lateral), saturating at the
/// friction-ellipse limit `fmax`. Zero at zero slip; tanh-saturating with slip.
fn tire_forces(slip_ratio: f64, slip_angle: f64, fmax: f64, c_long: f64, c_lat: f64) -> (f64, f64) {
    let fx = fmax * (c_long * slip_ratio).tanh();
    // `slip_angle = atan2(-v_lat, |v_long|)`, so `fy` here points to **oppose** the
    // lateral slip (a restoring force). Getting this sign wrong makes the lateral
    // force amplify sliding → oversteer spin-out.
    let fy = fmax * (c_lat * slip_angle).tanh();
    let mag = (fx * fx + fy * fy).sqrt();
    if mag > fmax && mag > 0.0 {
        let s = fmax / mag;
        (fx * s, fy * s)
    } else {
        (fx, fy)
    }
}

#[cfg(test)]
mod tests;
