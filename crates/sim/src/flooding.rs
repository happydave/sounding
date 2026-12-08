//! Decompression / flooding / implosion: the pressure-differential transient
//! (WI 520).
//!
//! The design's marquee collapse: venting to vacuum (decompression), crushing at
//! depth (implosion), and flooding are **one sign-flipped transient** across a
//! compartment boundary. A breach opens a compartment (WI 519) to the ambient
//! medium (WI 497); flow is driven by `ΔP = P_ambient − P_internal`, and the same
//! step relaxes the compartment toward the ambient-determined equilibrium:
//!
//! - gas ambient → the air equalises toward `P_ambient` (decompression when the
//!   cabin is the higher-pressure side — e.g. 1 atm vented to vacuum);
//! - liquid ambient with `ΔP > 0` → water floods in toward full, the air venting;
//! - `ΔP` past the compartment's crush strength → catastrophic flooding (implosion).
//!
//! Floodwater carries mass: [`flooded_mass_properties`] folds it into the craft's
//! mass and centre of mass each tick — the one place a resource feeds back into
//! rigid-body dynamics in real time. Bounded to active physics (tick-stepped, not
//! analytic catch-up). Headless; the flooding scene lives in the app.

use crate::compartments::Compartment;
use crate::fluid::{FluidSample, MediumKind};
use crate::voxel::VoxelCraft;
use glam::DVec3;

/// Below this free volume / pressure scale, treat as a hard boundary (avoids
/// division by zero in the internal-pressure derivation).
const EPS: f64 = 1e-9;

/// The real-time flood/air state of one compartment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloodCompartment {
    /// Total compartment volume, m³.
    pub volume: f64,
    /// Centroid of the compartment (craft local frame), m — where floodwater mass
    /// is placed.
    pub centroid: DVec3,
    /// Floodwater present, m³ (in `[0, volume]`).
    pub floodwater: f64,
    /// Trapped-air pressure–volume invariant, Pa·m³ (`P_internal = air_pv / free`).
    pub air_pv: f64,
    /// Whether a breach connects this compartment to the ambient medium.
    pub breached: bool,
    /// Inward ΔP (Pa) past which the compartment implodes (catastrophic flooding).
    pub crush_strength: f64,
    /// Set once an implosion has occurred.
    pub imploded: bool,
}

impl FloodCompartment {
    /// A dry compartment of `volume` whose air starts at `initial_pressure`.
    pub fn new(volume: f64, centroid: DVec3, initial_pressure: f64, crush_strength: f64) -> Self {
        Self {
            volume,
            centroid,
            floodwater: 0.0,
            air_pv: initial_pressure * volume,
            breached: false,
            crush_strength,
            imploded: false,
        }
    }

    /// Build from a WI 519 [`Compartment`] (its volume and cell centroid).
    pub fn from_compartment(
        comp: &Compartment,
        cell_size: f64,
        initial_pressure: f64,
        crush_strength: f64,
    ) -> Self {
        let n = comp.cells.len().max(1) as f64;
        let sum: DVec3 = comp
            .cells
            .iter()
            .map(|c| (c.as_dvec3() + DVec3::splat(0.5)) * cell_size)
            .sum();
        Self::new(comp.volume, sum / n, initial_pressure, crush_strength)
    }

    /// Free (air-filled) volume, m³.
    pub fn free_volume(&self) -> f64 {
        (self.volume - self.floodwater).max(0.0)
    }

    /// Internal air pressure, Pa.
    pub fn internal_pressure(&self) -> f64 {
        self.air_pv / self.free_volume().max(EPS)
    }

    /// Floodwater fraction `[0, 1]`.
    pub fn flooded_fraction(&self) -> f64 {
        if self.volume > 0.0 {
            self.floodwater / self.volume
        } else {
            0.0
        }
    }

    /// Advance the transient one tick against the ambient `sample`. `rate` (1/s) is
    /// the breach-flow relaxation constant. No-op when not breached. One
    /// sign-flipped model: the sign of `ΔP` and the ambient medium select the
    /// equilibrium the compartment relaxes toward, and the transient decays as it
    /// approaches (the remaining gap shrinks).
    pub fn step(&mut self, sample: &FluidSample, rate: f64, dt: f64) {
        if !self.breached {
            return;
        }
        let free = self.free_volume().max(EPS);
        let p_internal = self.air_pv / free;
        let dp = sample.pressure - p_internal;
        let relax = (rate * dt).clamp(0.0, 1.0);

        if sample.medium == MediumKind::Liquid && dp > 0.0 {
            // Implosion: inward ΔP past crush strength → catastrophic flooding.
            if dp > self.crush_strength {
                self.floodwater = self.volume;
                self.air_pv = 0.0;
                self.imploded = true;
                return;
            }
            // Flooding: water relaxes toward full; the air vents out the breach.
            self.floodwater += (self.volume - self.floodwater) * relax;
            self.air_pv += (0.0 - self.air_pv) * relax;
        } else {
            // Gas ambient (or ΔP ≤ 0): the air equalises toward ambient pressure —
            // decompression when the cabin is the higher-pressure side.
            let target = sample.pressure * free;
            self.air_pv += (target - self.air_pv) * relax;
        }
    }
}

/// A craft's mass properties with floodwater folded in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloodedMass {
    /// Total mass (dry + floodwater), kg.
    pub mass: f64,
    /// Centre of mass (craft local frame), m — shifted toward flooded compartments.
    pub center_of_mass: DVec3,
    /// Floodwater mass alone, kg.
    pub floodwater_mass: f64,
}

/// Combine a dry craft's mass properties with floodwater point-masses at each
/// flooded compartment's centroid. Recompute each tick — this is the real-time
/// feedback of a resource (floodwater) into rigid-body mass and centre of mass.
pub fn flooded_mass_properties(
    dry: &VoxelCraft,
    floods: &[FloodCompartment],
    water_density: f64,
) -> FloodedMass {
    let (dry_mass, dry_com) = match dry.mass_properties() {
        Some(mp) => (mp.mass, mp.center_of_mass),
        None => (0.0, DVec3::ZERO),
    };
    let mut mass = dry_mass;
    let mut moment = dry_mass * dry_com;
    let mut floodwater_mass = 0.0;
    for f in floods {
        let m = f.floodwater * water_density;
        floodwater_mass += m;
        mass += m;
        moment += m * f.centroid;
    }
    let center_of_mass = if mass > EPS { moment / mass } else { dry_com };
    FloodedMass {
        mass,
        center_of_mass,
        floodwater_mass,
    }
}

#[cfg(test)]
mod tests;
