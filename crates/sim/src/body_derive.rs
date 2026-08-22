//! Phase-2 body derivation: the named physics relations (WI 886).
//!
//! The independent → derived half of the bodies-as-recipes design: a fixed
//! `BodyRecipe` authors a small **independent** set and these pure relations
//! compute the rest at resolution (`content::validate` orchestrates the
//! pin-or-derive choice per field; this module owns only the physics). Game
//! fidelity: physically-standard approximations — equilibrium temperature,
//! ideal gas at the surface, isothermal hydrostatic atmosphere — not a
//! simulation.
//!
//! **Determinism:** `f64` throughout, and the one would-be transcendental (the
//! fourth root in [`equilibrium_temperature`]) is computed as
//! `sqrt(sqrt(x))` — IEEE-correctly-rounded hardware square roots — so no
//! libm-variant function enters body derivation and the same recipe resolves
//! bit-identically on every platform (stronger than the design's minimum,
//! which only forbids libm on the noise hot path).

/// Stefan–Boltzmann constant, W·m⁻²·K⁻⁴ (2019 SI exact-derived value).
pub(crate) const STEFAN_BOLTZMANN: f64 = 5.670374419e-8;

/// Molar gas constant, J·mol⁻¹·K⁻¹ (2019 SI exact value).
pub(crate) const GAS_CONSTANT: f64 = 8.314462618;

/// Surface gravity `g = μ / R²`, m/s². The single spelling of gravitational
/// strength is `μ` (review N3); the medium's hydrostatic gravity derives here.
/// `const fn` (WI 887) so [`crate::fluid::FluidMedium::EARTHLIKE`] computes its
/// gravity with these *same operations* at const-eval — bit-identical to the
/// recipe resolver by construction, never a transcribed literal.
pub(crate) const fn surface_gravity(mu: f64, radius: f64) -> f64 {
    mu / (radius * radius)
}

/// Equilibrium temperature from intent-level nominal insolation `S` (W/m²) and
/// bond albedo `A`: `T_eq = (S·(1−A) / 4σ)^¼` (design C1 — "as if at nominal
/// orbit"; placement-time flux modulation is deferred by design). Fourth root
/// via nested `sqrt` for cross-platform bit-stability.
pub(crate) fn equilibrium_temperature(nominal_insolation: f64, bond_albedo: f64) -> f64 {
    let absorbed = nominal_insolation * (1.0 - bond_albedo) / (4.0 * STEFAN_BOLTZMANN);
    absorbed.sqrt().sqrt()
}

/// Surface temperature `T_surf = T_eq + ΔT_greenhouse`, K (C1: the WI-875 ISA
/// anchor generalized — the greenhouse offset is authored intent).
pub(crate) fn surface_temperature(t_eq: f64, greenhouse_delta_t: f64) -> f64 {
    t_eq + greenhouse_delta_t
}

/// Ideal-gas surface density `ρ₀ = P₀·M / (R·T_surf)`, kg/m³ (mean molar mass
/// `M` in kg/mol). Earth check: (101325, 0.0289644, 288.15) → 1.2250 — the ISA
/// value the earthlike medium has always carried is *exactly* this relation.
pub(crate) fn atmosphere_surface_density(
    surface_pressure: f64,
    mean_molar_mass: f64,
    t_surf: f64,
) -> f64 {
    surface_pressure * mean_molar_mass / (GAS_CONSTANT * t_surf)
}

/// Isothermal hydrostatic scale height `H = R·T_surf / (M·g)`, metres.
/// `const fn` (WI 887) — see [`surface_gravity`].
pub(crate) const fn scale_height(t_surf: f64, mean_molar_mass: f64, gravity: f64) -> f64 {
    GAS_CONSTANT * t_surf / (mean_molar_mass * gravity)
}

/// Ocean gating — a *presence* decision, applied last, wins over pins/draws
/// (WI 886, shared with the sampled path since WI 889): an authored/drawn
/// ocean (`density > 0`) that is frozen (surface temperature at/below the
/// classifier freeze point — never the WI-875 presentation offset), **boiled**
/// (surface temperature at/above [`crate::biome::OCEAN_BOIL_THRESHOLD_K`],
/// WI 944 — the C1 coherence bound: a close-in placed ocean world is
/// coherently ocean-free, not intrinsically-liquid-but-hot), or airless
/// (`P_atm == 0`) has no liquid — the `(density, pressure, gradient)` trio
/// zeroes; otherwise it passes through. The **single implementation** for
/// both resolve arms and the placed derivation (WI 944); the boil bound is
/// provably inert for all shipped intrinsic content (see the constant's docs).
pub(crate) fn gate_ocean(
    t_surf: f64,
    atmosphere_surface_pressure: f64,
    density: f64,
    pressure: f64,
    gradient: f64,
) -> (f64, f64, f64) {
    let present = density > 0.0;
    let gated_off = present
        && (t_surf <= crate::biome::OCEAN_FREEZE_THRESHOLD_K
            || t_surf >= crate::biome::OCEAN_BOIL_THRESHOLD_K
            || atmosphere_surface_pressure == 0.0);
    if gated_off {
        (0.0, 0.0, 0.0)
    } else {
        (density, pressure, gradient)
    }
}

/// The fixed arm's full derivation input set (WI 944): every raw-record field
/// the fixed pin-or-derive medium chain reads, exactly as authored (`None` =
/// not authored). Retained in-memory on
/// [`crate::content::BodyRecipeRecord::fixed_inputs`] — never persisted or
/// digested — so the placed-body derivation can re-run the *same* cascade
/// with true stellar flux substituted for `nominal_insolation`
/// (`crate::placed`). The first six are the required independents, the next
/// four the thermal/gas inputs (required only where an unpinned derived field
/// consumes them), the last five the derived-field **pins** (an authored
/// value holds exactly — under placement too, the WI 886 pin semantics).
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(test, derive(Default))]
pub(crate) struct FixedBodyInputs {
    pub mu: Option<f64>,
    pub radius: Option<f64>,
    pub atmosphere_surface_pressure: Option<f64>,
    pub ocean_surface_density: Option<f64>,
    pub ocean_density_gradient: Option<f64>,
    pub ocean_temperature: Option<f64>,
    pub nominal_insolation: Option<f64>,
    pub bond_albedo: Option<f64>,
    pub greenhouse_delta_t: Option<f64>,
    pub mean_molar_mass: Option<f64>,
    pub pin_gravity: Option<f64>,
    pub pin_atmosphere_temperature: Option<f64>,
    pub pin_atmosphere_surface_density: Option<f64>,
    pub pin_atmosphere_scale_height: Option<f64>,
    pub pin_ocean_surface_pressure: Option<f64>,
}

/// The vocabulary weld probe (WI 948): test-only name-keyed access so the
/// weld test can ask "does every fixed-mode vocabulary name have a slot?".
#[cfg(test)]
impl FixedBodyInputs {
    /// The retained slot for a recipe-vocabulary name: independents and
    /// derivation inputs under their own name, derived names under their
    /// pin. `None` = the cascade has no slot for that name — the weld test
    /// turns that into a failure naming the gap.
    fn by_name(&self, name: &str) -> Option<Option<f64>> {
        Some(match name {
            "mu" => self.mu,
            "radius" => self.radius,
            "atmosphere_surface_pressure" => self.atmosphere_surface_pressure,
            "ocean_surface_density" => self.ocean_surface_density,
            "ocean_density_gradient" => self.ocean_density_gradient,
            "ocean_temperature" => self.ocean_temperature,
            "nominal_insolation" => self.nominal_insolation,
            "bond_albedo" => self.bond_albedo,
            "greenhouse_delta_t" => self.greenhouse_delta_t,
            "mean_molar_mass" => self.mean_molar_mass,
            "gravity" => self.pin_gravity,
            "atmosphere_temperature" => self.pin_atmosphere_temperature,
            "atmosphere_surface_density" => self.pin_atmosphere_surface_density,
            "atmosphere_scale_height" => self.pin_atmosphere_scale_height,
            "ocean_surface_pressure" => self.pin_ocean_surface_pressure,
            _ => return None,
        })
    }
}

/// Why [`resolve_fixed_medium`] refused: a required input is absent, or an
/// input violates its physical domain. Carries the *input* field name (the
/// WI 886 posture: strictly more actionable than naming the derived field);
/// the caller attaches the record/body identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CascadeError {
    Missing(&'static str),
    Unphysical(&'static str),
}

/// The ONE fixed-arm pin-or-derive medium cascade (WI 944, factoring the
/// chain `content::validate` inlined since WI 886): independents are
/// required; each derived medium field is **pin-or-derive** (an authored pin
/// holds exactly, an absent field derives by its named relation above); ocean
/// gating applies last via [`gate_ocean`]. Returns `(mu, radius, medium)`.
///
/// Both the intrinsic resolve arm (`content::validate`) and the placed
/// derivation (`crate::placed`, with `nominal_insolation` := true stellar
/// flux) call **this same function** — the design-C1 "same relations" spine
/// requirement made structural. The operations and their order are exactly
/// the pre-refactor inline chain, so intrinsic output is bit-identical (the
/// body goldens gate the refactor).
pub(crate) fn resolve_fixed_medium(
    r: &FixedBodyInputs,
) -> Result<(f64, f64, crate::fluid::FluidMedium), CascadeError> {
    let req = |v: Option<f64>, field: &'static str| v.ok_or(CascadeError::Missing(field));
    let unphysical = CascadeError::Unphysical;

    // Independent set (required, as they always were).
    let mu = req(r.mu, "mu")?;
    let radius = req(r.radius, "radius")?;
    let p_atm = req(r.atmosphere_surface_pressure, "atmosphere_surface_pressure")?;
    let ocean_density = req(r.ocean_surface_density, "ocean_surface_density")?;
    let ocean_gradient = req(r.ocean_density_gradient, "ocean_density_gradient")?;
    let ocean_temperature = req(r.ocean_temperature, "ocean_temperature")?;

    // g = μ/R² (pin wins; relation needs a physical radius).
    let gravity = match r.pin_gravity {
        Some(pin) => pin,
        None => {
            if !(radius.is_finite() && radius > 0.0) {
                return Err(unphysical("radius"));
            }
            surface_gravity(mu, radius)
        }
    };
    // T_surf = T_eq(S, A) + ΔT_greenhouse (C1). The relation errors name the
    // missing/unphysical *input* — strictly more actionable than naming the
    // derived field.
    let t_surf = match r.pin_atmosphere_temperature {
        Some(pin) => pin,
        None => {
            let s = req(r.nominal_insolation, "nominal_insolation")?;
            let a = req(r.bond_albedo, "bond_albedo")?;
            let dt = req(r.greenhouse_delta_t, "greenhouse_delta_t")?;
            if !(s.is_finite() && s >= 0.0) {
                return Err(unphysical("nominal_insolation"));
            }
            // Same domain as the band validation: `[0, 1)` — `1 − A` must
            // stay positive for T_eq (WI 893).
            if !(0.0..1.0).contains(&a) {
                return Err(unphysical("bond_albedo"));
            }
            // Same domain as the bands and the suppressed scalar: greenhouse
            // is *warming*, ΔT ≥ 0 (WI 895).
            if !(dt.is_finite() && dt >= 0.0) {
                return Err(unphysical("greenhouse_delta_t"));
            }
            surface_temperature(equilibrium_temperature(s, a), dt)
        }
    };
    // A positive molar mass, where a gas relation needs it.
    let molar_mass = |field: &'static str| {
        let m = req(r.mean_molar_mass, "mean_molar_mass")?;
        if !(m.is_finite() && m > 0.0) {
            return Err(unphysical("mean_molar_mass"));
        }
        if !(t_surf.is_finite() && t_surf > 0.0) {
            return Err(unphysical(field));
        }
        Ok(m)
    };
    // Airless skeleton (P₀ = 0): density 0, the positive placeholder scale
    // height `generate` has always used.
    let atmosphere_surface_density_v = match r.pin_atmosphere_surface_density {
        Some(pin) => pin,
        None if p_atm == 0.0 => 0.0,
        None => atmosphere_surface_density(p_atm, molar_mass("atmosphere_temperature")?, t_surf),
    };
    let atmosphere_scale_height = match r.pin_atmosphere_scale_height {
        Some(pin) => pin,
        None if p_atm == 0.0 => 1.0,
        None => scale_height(t_surf, molar_mass("atmosphere_temperature")?, gravity),
    };
    // Ocean surface pressure: continuous with the atmosphere when an ocean is
    // present (authored density > 0).
    let ocean_present = ocean_density > 0.0;
    let ocean_surface_pressure = match r.pin_ocean_surface_pressure {
        Some(pin) => pin,
        None if ocean_present => p_atm,
        None => 0.0,
    };
    // Ocean gating — a *presence* decision, applied last, wins over pins:
    // frozen, boiled (WI 944), or airless ⇒ no liquid ocean (the trio zeroes;
    // temperatures stay). The decision itself is [`gate_ocean`] — the ONE
    // implementation every derivation path shares (WI 889/944).
    let (ocean_surface_density, ocean_surface_pressure, ocean_density_gradient) = gate_ocean(
        t_surf,
        p_atm,
        ocean_density,
        ocean_surface_pressure,
        ocean_gradient,
    );

    Ok((
        mu,
        radius,
        crate::fluid::FluidMedium {
            atmosphere_surface_density: atmosphere_surface_density_v,
            atmosphere_surface_pressure: p_atm,
            atmosphere_scale_height,
            ocean_surface_density,
            ocean_surface_pressure,
            ocean_density_gradient,
            gravity,
            atmosphere_temperature: t_surf,
            ocean_temperature,
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(x: f64, y: f64, tol: f64) {
        assert!((x - y).abs() <= tol, "{x} !~ {y} (tol {tol})");
    }

    #[test]
    fn fixed_inputs_retain_every_cascade_vocabulary_name() {
        // WI 948 weld (the WI 944 gap's guard): every fixed-mode vocabulary
        // name the cascade can read has a retained slot. The one exclusion is
        // `rotation_period` — a fixed independent the fixed arm consumes
        // directly into `Rotation`; the medium cascade never reads it.
        use crate::content::{BODY_DERIVATION_INPUTS, BODY_FIXED_DERIVED, BODY_FIXED_INDEPENDENTS};
        let inputs = FixedBodyInputs::default();
        for name in BODY_FIXED_INDEPENDENTS
            .iter()
            .chain(BODY_DERIVATION_INPUTS.iter())
            .chain(BODY_FIXED_DERIVED.iter())
        {
            if *name == "rotation_period" {
                continue;
            }
            assert!(
                inputs.by_name(name).is_some(),
                "vocabulary name `{name}` has no FixedBodyInputs slot"
            );
        }
        assert!(inputs.by_name("rotation_period").is_none());
        assert!(inputs.by_name("phantom").is_none());
    }

    #[test]
    fn earth_isa_density_reproduces_the_canonical_value() {
        // The earthlike medium's 1.225 kg/m³ is real ISA: this relation at ISA
        // inputs must land on it (the one derived field that is exactly honest).
        close(
            atmosphere_surface_density(101_325.0, 0.028_964_4, 288.15),
            1.2250,
            1e-4,
        );
    }

    #[test]
    fn earth_equilibrium_and_surface_temperatures_are_physical() {
        // S=1361 W/m², A=0.306 → T_eq ≈ 254 K; +34 K greenhouse ≈ 288 K.
        let t_eq = equilibrium_temperature(1361.0, 0.306);
        close(t_eq, 254.0, 1.5);
        close(surface_temperature(t_eq, 34.0), 288.0, 1.5);
    }

    #[test]
    fn earth_scale_height_and_gravity_expose_the_legacy_incoherence() {
        // The derived values earthlike **now carries** (WI 887 removed its
        // gravity/scale-height pins): g = μ/R² ≈ 9.854 (the legacy authored
        // value was 9.81) and H ≈ 8395 m at that g (legacy 8500; 8433 is what
        // the legacy 9.81 would have given). Kept as the record of the
        // deliberate one-time value change.
        let g = surface_gravity(3.986e14, 6.36e6);
        close(g, 9.854, 2e-3);
        close(scale_height(288.15, 0.028_964_4, g), 8395.0, 15.0);
        close(scale_height(288.15, 0.028_964_4, 9.81), 8433.0, 15.0);
    }

    #[test]
    fn gate_ocean_boil_branch_zeroes_the_trio() {
        // At/above the boil bound: no liquid, regardless of pressure (WI 944).
        assert_eq!(
            gate_ocean(373.0, 101_325.0, 1025.0, 101_325.0, 0.5),
            (0.0, 0.0, 0.0),
            "exactly at the bound is boiled (at/above semantics)"
        );
        assert_eq!(
            gate_ocean(450.0, 101_325.0, 1025.0, 101_325.0, 0.5),
            (0.0, 0.0, 0.0)
        );
        // Just below the bound (and above freeze, with air): passes through.
        assert_eq!(
            gate_ocean(372.9, 101_325.0, 1025.0, 101_325.0, 0.5),
            (1025.0, 101_325.0, 0.5)
        );
        // Absent ocean stays absent — the gate only ever *removes* liquid.
        assert_eq!(gate_ocean(450.0, 101_325.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0));
        // The pre-existing branches are unchanged: frozen and airless.
        assert_eq!(
            gate_ocean(254.0, 101_325.0, 1025.0, 101_325.0, 0.0),
            (0.0, 0.0, 0.0)
        );
        assert_eq!(gate_ocean(300.0, 0.0, 1025.0, 0.0, 0.0), (0.0, 0.0, 0.0));
    }

    #[test]
    fn fourth_root_matches_powf_to_ulp_scale_but_is_sqrt_based() {
        // sqrt(sqrt(x)) is the deterministic spelling; sanity that it agrees
        // with the mathematical fourth root on a known case.
        let t = equilibrium_temperature(1361.0, 0.0);
        close(t, (1361.0f64 / (4.0 * STEFAN_BOLTZMANN)).powf(0.25), 1e-9);
    }
}
