//! Where a vehicle's parts stand as its wheels move (WI 3633).
//!
//! The rover's wheels move on their own and a truck has solid axles, so an axle goes through the hubs of its
//! two wheels, and everything on it goes with it. [`Stance`] says it of every part, both for drawing the
//! part and for letting it go.

use super::{Job, VehiclePart};
use crate::rover::{Rover, Wheel};
use crate::voxel::VoxelCraft;
use glam::{DMat3, DQuat, DVec3};

/// Where a craft's wheels are. A wheel it does not mention is as built, so the default is the whole craft
/// as built.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunningGear {
    pub wheels: Vec<WheelState>,
}

/// A wheel, in the craft's frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelState {
    /// The vehicle part it is.
    pub part: u32,
    /// Where its hub is, or was when the wheel was lost.
    pub hub: DVec3,
    /// How far it is steered to the left (rad), a bent rim's lean included.
    pub steer: f64,
    /// How far it has rolled forward (rad).
    pub roll: f64,
    /// Its radius against the one it was built with.
    pub size: f64,
    pub lost: bool,
    /// The speed of its hub (m/s).
    pub hub_speed: DVec3,
    /// How fast it rolls forward (rad/s).
    pub spin: f64,
}

impl RunningGear {
    /// Reads it from a rover assembled from `craft`, whose centre of mass is `com`. `parts` and `rolled`
    /// go by wheel: the vehicle part each came from, and how far it has turned (rad).
    pub fn of(
        craft: &VoxelCraft,
        rover: &Rover,
        com: DVec3,
        parts: &[Option<u32>],
        rolled: &[f64],
    ) -> Self {
        // An axle drops along the world's up, not the craft's.
        let to_craft = rover.body.orientation.inverse();
        let down = to_craft * DVec3::NEG_Y;
        let down_speed = down.cross(to_craft * rover.body.angular_velocity());
        let wheels = rover.wheels.iter().zip(parts).zip(rolled);
        let state = |((w, part), roll): ((&Wheel, &Option<u32>), &f64)| {
            let part = craft.vehicle_part((*part)?)?;
            let Job::Wheel(built) = part.job else {
                return None;
            };
            Some(WheelState {
                part: part.id,
                hub: com + w.mount + down * w.axle_drop,
                steer: w.steer + w.steer_bias,
                roll: *roll,
                size: w.radius / (built.rim_radius + built.tire.profile),
                lost: w.inert,
                hub_speed: down * w.axle_drop_vel + down_speed * w.axle_drop,
                spin: w.spin,
            })
        };
        Self {
            wheels: wheels.filter_map(state).collect(),
        }
    }

    pub fn wheel(&self, part: u32) -> Option<&WheelState> {
        self.wheels.iter().find(|w| w.part == part)
    }

    /// Where the wheels are `dt` seconds on, at the speeds they have.
    fn later(&self, dt: f64) -> Self {
        let on = |w: &WheelState| WheelState {
            hub: w.hub + w.hub_speed * dt,
            roll: w.roll + w.spin * dt,
            ..*w
        };
        Self {
            wheels: self.wheels.iter().map(on).collect(),
        }
    }
}

/// How something has moved since it was built: turned about `from`, which is now at `to`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Moved {
    pub from: DVec3,
    pub to: DVec3,
    pub turn: DQuat,
}

impl Moved {
    pub const STILL: Self = Self {
        from: DVec3::ZERO,
        to: DVec3::ZERO,
        turn: DQuat::IDENTITY,
    };

    /// Where a point of it as built is now.
    pub fn point(&self, at: DVec3) -> DVec3 {
        self.to + self.turn * (at - self.from)
    }
}

/// Where the parts of one craft stand in one state of its running gear.
pub struct Stance<'a> {
    craft: &'a VoxelCraft,
    gear: &'a RunningGear,
    /// Each axle's id and movement.
    axles: Vec<(u32, Moved)>,
}

/// The time (s) a part's speed is measured over.
const SPEED_STEP: f64 = 1.0e-6;

impl<'a> Stance<'a> {
    pub fn new(craft: &'a VoxelCraft, gear: &'a RunningGear) -> Self {
        let axles = craft
            .vehicle_parts
            .iter()
            .filter(|p| matches!(p.job, Job::Axle { .. }))
            .map(|p| (p.id, axle_movement(craft, gear, p)))
            .collect();
        Self { craft, gear, axles }
    }

    pub fn craft(&self) -> &'a VoxelCraft {
        self.craft
    }

    pub fn gear(&self) -> &'a RunningGear {
        self.gear
    }

    /// How a part has moved: a wheel to its hub, steered and rolled, and an axle with what is on it.
    pub fn part(&self, part: &VehiclePart) -> Moved {
        if !part.is_wheel() {
            return self.axle(part);
        }
        let (hub, turn, state) = self.hub(part);
        let roll = state.map_or(0.0, |w| w.roll);
        Moved {
            from: part.place,
            to: hub,
            turn: (turn * DQuat::from_rotation_x(roll)).normalize(),
        }
    }

    /// How the axle a part is, or is on, has moved.
    pub fn axle(&self, part: &VehiclePart) -> Moved {
        let of = |id: u32| self.axles.iter().find(|(axle, _)| *axle == id);
        of(part.id)
            .or_else(|| of(part.mounting.as_ref()?.on))
            .map_or(Moved::STILL, |(_, moved)| *moved)
    }

    /// A wheel's hub, and its turn before it rolls. As built for a wheel with no state.
    pub fn hub(&self, part: &VehiclePart) -> (DVec3, DQuat, Option<&'a WheelState>) {
        let state = self.gear.wheel(part.id);
        let (hub, steer) = state.map_or((part.place, 0.0), |w| (w.hub, w.steer));
        let turn = self.axle(part).turn * DQuat::from_rotation_y(steer);
        (hub, turn, state)
    }

    /// The speed (m/s), in the craft's frame, of the point of a part that was at `built`, and how fast the
    /// part turns there (rad/s).
    pub fn speed(&self, part: &VehiclePart, built: DVec3) -> (DVec3, DVec3) {
        let gear = self.gear.later(SPEED_STEP);
        let (now, soon) = (self.part(part), Stance::new(self.craft, &gear).part(part));
        let turned = (soon.turn * now.turn.inverse()).normalize();
        let turned = if turned.w < 0.0 { -turned } else { turned };
        (
            (soon.point(built) - now.point(built)) / SPEED_STEP,
            turned.to_scaled_axis() / SPEED_STEP,
        )
    }
}

/// How an axle has moved: as a solid piece, so that the line through its two hubs as built comes to the
/// line through them now. A lost wheel's end stays where the wheel left it.
fn axle_movement(craft: &VoxelCraft, gear: &RunningGear, axle: &VehiclePart) -> Moved {
    // The hub on each side, as built and now. The first wheel by id places its side.
    let on_side = |left: bool| {
        craft
            .vehicle_parts
            .iter()
            .filter(|p| p.is_wheel() && p.mounting.as_ref().is_some_and(|m| m.on == axle.id))
            .filter(|p| (p.place.x >= axle.place.x) == left)
            .min_by_key(|p| p.id)
    };
    let sides = [true, false].map(on_side);
    let now = sides.map(|p| p.map(|p| gear.wheel(p.id).map_or(p.place, |w| w.hub)));
    // A side that never had a wheel is where the other's is, across the axle's middle.
    let across = |at: DVec3| DVec3::new(2.0 * axle.place.x - at.x, at.y, at.z);
    let built = match sides.map(|p| p.map(|p| p.place)) {
        [Some(left), Some(right)] => [left, right],
        [Some(left), None] => [left, across(left)],
        [None, Some(right)] => [across(right), right],
        [None, None] => return Moved::STILL,
    };
    let now = [0, 1].map(|i| now[i].unwrap_or(built[i]));
    let (Some(was), Some(is)) = (axle_axes(built), axle_axes(now)) else {
        return Moved::STILL;
    };
    Moved {
        from: (built[0] + built[1]) / 2.0,
        to: (now[0] + now[1]) / 2.0,
        turn: (is * was.inverse()).normalize(),
    }
}

/// The axes of an axle through a left and a right hub, its up square to the craft's forward. Nothing if
/// it points straight ahead.
fn axle_axes([left, right]: [DVec3; 2]) -> Option<DQuat> {
    let y = DVec3::Z.cross(left - right).try_normalize()?;
    let x = (left - right).normalize();
    Some(DQuat::from_mat3(&DMat3::from_cols(x, y, x.cross(y))))
}
