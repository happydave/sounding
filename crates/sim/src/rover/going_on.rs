//! A rover going on without what came off it (WI 3633).

use super::{assemble_rover, Rover, RoverAssembly, Wheel};
use crate::voxel::VoxelCraft;
use glam::DVec3;

impl RoverAssembly {
    /// The rover made from the `rest` of the `craft` this one was made from, going on from where this one
    /// is: the same place, turn, speed and spin, the same share of its fuel or charge, and each wheel as it
    /// was, damage included. Nothing if the rest has no wheel to go on.
    ///
    /// The springs, tyres and drive are sized to the rest, as if it had been built so.
    pub fn going_on(&self, craft: &VoxelCraft, rest: &VoxelCraft) -> Option<RoverAssembly> {
        // Each field of the old rover is named here, so that a new one is thought about.
        let Rover {
            body,
            wheels,
            gravity,
            contact_jitter,
            last_total_normal,
            hull_points: _,
            hull_penetration,
            external_force,
            external_torque,
        } = &self.rover;
        let com_was = craft.mass_properties()?.center_of_mass;
        let com = rest.mass_properties()?.center_of_mass;
        // From the old centre of mass to the new.
        let moved = body.orientation * (com - com_was);

        let mut on = assemble_rover(rest, body.position + moved, *gravity)?;
        let spin = body.angular_velocity();
        on.rover.body.velocity = body.velocity + spin.cross(moved);
        on.rover.body.orientation = body.orientation;
        on.rover.body = on.rover.body.with_angular_velocity(spin);
        on.rover.contact_jitter = *contact_jitter;
        on.rover.last_total_normal = *last_total_normal;
        on.rover.hull_penetration = *hull_penetration;
        on.rover.external_force = *external_force;
        on.rover.external_torque = *external_torque - moved.cross(*external_force);

        let up = body.orientation.inverse() * DVec3::Y;
        let wheels_was: Vec<(Option<u32>, &Wheel)> =
            self.wheel_parts.iter().copied().zip(wheels).collect();
        // A station's wheels are never taken off, so they stay in the same order.
        let mut stations = wheels_was.iter().filter(|(part, _)| part.is_none());
        for (w, part) in on.rover.wheels.iter_mut().zip(&on.wheel_parts) {
            let was = match part {
                Some(_) => wheels_was.iter().find(|(p, _)| p == part),
                None => stations.next(),
            };
            if let Some((_, was)) = was {
                let raised = (com + w.mount) - (com_was + was.mount);
                w.take_over(was, raised.dot(up));
            }
        }
        let wheels = &on.rover.wheels;
        for group in [&mut on.drive, &mut on.steer] {
            group.retain(|&i| !wheels[i].inert);
        }
        on.powertrain.reservoir.amount =
            on.powertrain.reservoir.capacity * self.powertrain.fraction();
        on.rover.wheels.iter().any(|w| !w.inert).then_some(on)
    }
}

impl Wheel {
    /// Goes on from the state of `was`, the same wheel on a mount that is now `raised` (m) higher, with its
    /// hub where it was.
    fn take_over(&mut self, was: &Wheel, raised: f64) {
        let Wheel {
            // Sized or placed by the assembly.
            mount: _,
            radius: _,
            rest_length: _,
            stiffness: _,
            damping: _,
            max_force: _,
            wheel_inertia: _,
            shear_speed: _,
            grip_scale: _,
            slip_long: _,
            slip_lat: _,
            tire_stiffness: _,
            rigid_suspension: _,
            unsprung_mass: _,
            suspension_travel: _,
            static_load: _,
            rim_radius: _,
            max_spin: _,
            ride_bound: _,
            collider_drop: _,
            // Set by the damage below.
            rolling_scale: _,
            steer_bias: _,
            steer,
            spin,
            drive_torque,
            brake,
            inert,
            axle_drop,
            axle_drop_vel,
            tire_blown,
            rim_bent,
            damper_blown,
            tire_contact,
            slip_ratio,
            grip_anchor,
            hold_anchor,
        } = *was;
        self.steer = steer;
        self.spin = spin;
        self.drive_torque = drive_torque;
        self.brake = brake;
        self.inert = inert;
        self.axle_drop = axle_drop + raised;
        self.axle_drop_vel = axle_drop_vel;
        self.tire_contact = tire_contact;
        self.slip_ratio = slip_ratio;
        self.grip_anchor = grip_anchor;
        self.hold_anchor = hold_anchor;
        if tire_blown {
            self.blow_tire();
        }
        if rim_bent {
            self.bend_rim();
        }
        if damper_blown {
            self.blow_damper();
        }
    }
}

#[cfg(test)]
mod tests;
