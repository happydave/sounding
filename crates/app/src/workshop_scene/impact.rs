//! The impact diagnostic: a rover's report of an obstacle impact, and the watch after it.

use bevy::prelude::*;

use sounding_sim::rover::{ImpactOutcome, SUBSTEP_DT as ROVER_SUBSTEP_DT};

/// Duration of the post-impact watch (s): how long after an impact to watch for a kraken / fall-through.
const IMPACT_WATCH_SECONDS: f64 = 2.5;

/// Post-impact kraken thresholds (WI 618): angular speed (rad/s) and vertical bounce (m/s) above which
/// the watch flags a kraken; and the height (m, below terrain) that counts as falling through the world.
const KRAKEN_OMEGA: f64 = 8.0;

const KRAKEN_BOUNCE: f64 = 8.0;

const FALL_THROUGH_HEIGHT: f64 = -0.5;

/// The post-impact watch result (WI 618): what happened in the seconds after an impact — used to
/// catch a kraken (excessive rotation/bounce) or the rover falling through the world.
#[derive(Clone)]
pub(super) struct WatchResult {
    max_speed: f64,
    max_omega: f64,
    max_bounce: f64,
    min_height: f64,
    verdict: String,
}

/// A captured rover↔obstacle impact (WI 618 diagnostic): the impact (closing) speed, what was hit,
/// the most-stressed wheel's effective impact speed vs. its rated speed, which wheels sheared, and —
/// once the post-impact watch completes — what happened next. Surfaced on the HUD and logged as a
/// copy-pasteable block so impacts can be tuned against real data.
#[derive(Clone)]
pub(super) struct ImpactReport {
    /// Rover speed at impact (m/s).
    pub(super) speed: f64,
    /// Closing speed into the obstacle (m/s).
    pub(super) closing: f64,
    /// What was struck — "tire" / "rim" / "chassis" / "landing", from the geometric contact-site
    /// attribution (WI 631c: the deepest contact between the combined rover shape and the obstacle).
    pub(super) impacted: &'static str,
    /// The most-stressed wheel at impact (index into `rover.wheels`), if any.
    pub(super) peak_wheel: Option<usize>,
    /// Effective impact speed that wheel felt (closing × side share), m/s.
    pub(super) demand: f64,
    /// That wheel's rated shear speed, m/s.
    pub(super) capacity: f64,
    /// Wheels that sheared off at this impact.
    pub(super) sheared: Vec<usize>,
    /// Wheels whose tire blew out at this impact (WI 631b).
    pub(super) blown_tires: Vec<usize>,
    /// Wheels whose rim bent at this impact (WI 631b).
    pub(super) bent_rims: Vec<usize>,
    /// Wheels whose damper blew at this impact (WI 631b).
    pub(super) blown_dampers: Vec<usize>,
}

/// The last impact as the read-out shows it.
pub(super) struct LastImpact {
    /// What happened, in one line.
    pub(super) line: String,
    /// Whether it did any damage.
    pub(super) damage: bool,
    /// Filled in when the post-impact watch finishes.
    pub(super) watch: Option<WatchResult>,
}

impl LastImpact {
    pub(super) fn new(line: String, damage: bool) -> Self {
        Self {
            line,
            damage,
            watch: None,
        }
    }

    /// The line, with the post-impact verdict once the watch finishes.
    pub(super) fn hud_line(&self) -> String {
        match &self.watch {
            Some(w) => format!("{} · {}", self.line, w.verdict),
            None => self.line.clone(),
        }
    }
}

/// The in-progress post-impact watch (WI 618): tracks the seconds after an impact for kraken /
/// fall-through signs, then writes a [`WatchResult`] onto the last impact.
#[derive(Clone)]
pub(super) struct ImpactWatch {
    pub(super) steps_left: u32,
    pub(super) max_speed: f64,
    pub(super) max_omega: f64,
    pub(super) max_bounce: f64,
    pub(super) min_height: f64,
}

impl ImpactReport {
    /// Of a rover going at `speed`, met at `closing` m/s on what `impacted` says.
    pub(super) fn new(
        speed: f64,
        closing: f64,
        impacted: &'static str,
        outcome: &ImpactOutcome,
    ) -> Self {
        Self {
            speed,
            closing,
            impacted,
            peak_wheel: outcome.peak_wheel,
            demand: outcome.peak_demand,
            capacity: outcome.peak_capacity,
            sheared: outcome.sheared.clone(),
            blown_tires: outcome.blown_tires.clone(),
            bent_rims: outcome.bent_rims.clone(),
            blown_dampers: outcome.blown_dampers.clone(),
        }
    }

    /// Whether anything failed, a wheel or a part of one.
    pub(super) fn damaged(&self) -> bool {
        !(self.sheared.is_empty()
            && self.blown_tires.is_empty()
            && self.bent_rims.is_empty()
            && self.blown_dampers.is_empty())
    }

    /// A compact "what failed" summary across components and shear (WI 631b), or "intact".
    fn damage_summary(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if !self.blown_tires.is_empty() {
            parts.push(format!("blew tire {:?}", self.blown_tires));
        }
        if !self.bent_rims.is_empty() {
            parts.push(format!("bent rim {:?}", self.bent_rims));
        }
        if !self.blown_dampers.is_empty() {
            parts.push(format!("blew damper {:?}", self.blown_dampers));
        }
        if !self.sheared.is_empty() {
            parts.push(format!("sheared {:?}", self.sheared));
        }
        if parts.is_empty() {
            "intact".to_string()
        } else {
            parts.join(", ")
        }
    }

    /// A one-line HUD summary.
    pub(super) fn hud_line(&self) -> String {
        let result = self.damage_summary();
        format!(
            "impact: {:.1} m/s ({}) · load {:.1}/{:.1} m/s · {result}",
            self.closing, self.impacted, self.demand, self.capacity
        )
    }

    /// A multi-line, copy-pasteable diagnostic block (logged to the console at each impact).
    pub(super) fn log_block(&self) -> String {
        format!(
            "===== ROVER IMPACT (WI 618) =====\n\
             impacted:      {}\n\
             rover speed:   {:.2} m/s\n\
             closing speed: {:.2} m/s (into obstacle)\n\
             peak wheel:    {}\n\
             impact speed:  {:.2} m/s (effective, this wheel)\n\
             rated speed:   {:.2} m/s  ({})\n\
             damage:        {}\n\
             =================================",
            self.impacted,
            self.speed,
            self.closing,
            self.peak_wheel
                .map_or("none".to_string(), |i| i.to_string()),
            self.demand,
            self.capacity,
            if self.demand > self.capacity {
                "exceeded"
            } else {
                "held"
            },
            self.damage_summary(),
        )
    }

    /// The copy-pasteable post-impact watch block (logged when the watch finishes).
    pub(super) fn watch_block(w: &WatchResult) -> String {
        format!(
            "----- post-impact (next few s) -----\n\
             verdict:    {}\n\
             max speed:  {:.2} m/s\n\
             max omega:  {:.2} rad/s\n\
             max bounce: {:.2} m/s (vertical)\n\
             min height: {:.2} m (above terrain)\n\
             ------------------------------------",
            w.verdict, w.max_speed, w.max_omega, w.max_bounce, w.min_height,
        )
    }
}

impl ImpactWatch {
    /// Begin a watch covering [`IMPACT_WATCH_SECONDS`] of sub-steps.
    pub(super) fn start() -> Self {
        Self {
            steps_left: (IMPACT_WATCH_SECONDS / ROVER_SUBSTEP_DT) as u32,
            max_speed: 0.0,
            max_omega: 0.0,
            max_bounce: 0.0,
            min_height: f64::INFINITY,
        }
    }

    /// Finish the watch and classify what happened (kraken / fell through / OK).
    pub(super) fn finish(&self) -> WatchResult {
        let verdict = if self.min_height < FALL_THROUGH_HEIGHT {
            format!("FELL THROUGH WORLD (min height {:.1} m)", self.min_height)
        } else if self.max_omega > KRAKEN_OMEGA || self.max_bounce > KRAKEN_BOUNCE {
            format!(
                "KRAKEN (omega {:.1} rad/s, bounce {:.1} m/s)",
                self.max_omega, self.max_bounce
            )
        } else {
            "OK (recovered)".to_string()
        };
        WatchResult {
            max_speed: self.max_speed,
            max_omega: self.max_omega,
            max_bounce: self.max_bounce,
            min_height: self.min_height,
            verdict,
        }
    }
}
