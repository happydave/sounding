//! Test helper (WI 3070): whether a body keeps still over a window — its largest horizontal speed,
//! its largest angular velocity per axis, and its horizontal drift from the window's first sample.
//! Horizontal is the plane normal to +Y, the scenes' ground normal.

use bevy::math::DVec3;
use sounding_sim::active::ActiveBody;

pub struct RestProbe {
    from: f64,
    start: Option<DVec3>,
    last: DVec3,
    pub speed: f64,
    pub spin: DVec3,
}

fn horizontal(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}

impl RestProbe {
    /// A probe that samples from time `from` on.
    pub fn from(from: f64) -> Self {
        Self {
            from,
            start: None,
            last: DVec3::ZERO,
            speed: 0.0,
            spin: DVec3::ZERO,
        }
    }

    /// Records `body` at time `t` (the end of a substep); earlier samples are ignored.
    pub fn sample(&mut self, t: f64, body: &ActiveBody) {
        if t + 1e-9 < self.from {
            return;
        }
        self.start.get_or_insert(body.position);
        self.last = body.position;
        self.speed = self.speed.max(horizontal(body.velocity).length());
        self.spin = self.spin.max(body.angular_velocity().abs());
    }

    pub fn drift(&self) -> f64 {
        horizontal(self.last - self.start.expect("sampled")).length()
    }

    /// Asserts the body kept still: horizontal speed at most 1 mm/s, each angular axis at most
    /// 0.005 rad/s, and horizontal drift at most 1 mm.
    pub fn assert_still(&self, label: &str) {
        assert!(
            self.speed <= 1e-3,
            "{label}: horizontal speed {} m/s at rest",
            self.speed
        );
        assert!(
            self.spin.max_element() <= 5e-3,
            "{label}: angular velocity {} rad/s at rest",
            self.spin
        );
        assert!(self.drift() <= 1e-3, "{label}: crept {} m", self.drift());
    }
}
