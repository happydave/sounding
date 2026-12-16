//! Test helper (WI 3121): the coupling audit's mass sweep for the app's scenes — a lattice rescaled to
//! a target mass, and a tally that names every coupling outside its margins.

use sounding_sim::coupling::Coupling;
use sounding_sim::voxel::VoxelCraft;

/// The swept masses, kg.
pub const SWEEP_KG: [f64; 9] = [1.0, 3.0, 10.0, 30.0, 100.0, 300.0, 1e3, 3e3, 1e4];

/// `build(cell)` at the cell size that gives it `target` kg (a fixed point of `s·∛(target/m(s))`); a
/// lattice with a mass floor (absolute part masses) stops at the floor.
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

    /// Records a failure the check cannot express, with its evidence.
    pub fn fail(&mut self, what: String) {
        self.failures.push(what);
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
