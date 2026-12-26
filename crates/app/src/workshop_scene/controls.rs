//! Test mode's input: rocket throttle, attitude and warp, rover drive and steer.

use bevy::math::DVec3;
use bevy::prelude::*;

use sounding_sim::command::{Command, SasMode};

use crate::gamepad::{GamepadMap, PadSample};

use super::mode::WorkshopMode;
use super::world::{CraftState, RoverState, WorkshopWorld};

const THROTTLE_RATE: f64 = 1.0;

const MIN_WARP: f64 = 1.0;

const MAX_WARP: f64 = 8.0;

/// Brake torque per kg of rover mass (N·m/kg). Well above the drive torque (≈4 N·m/kg) so braking
/// firmly locks the wheels and stops at the tire-grip limit — brakes bite harder than the throttle.
pub(super) const ROVER_BRAKE_PER_KG: f64 = 35.0;

/// Maximum steering angle applied to the steer-group wheels at low speed (rad). Reduced with speed
/// (see [`STEER_SPEED_REF`]) so a flick at speed doesn't spin the rover.
const ROVER_STEER: f64 = 0.35;

/// How fast keyboard steering ramps toward full lock / recenters (1/s): a quick tap yields a small
/// angle instead of instant full lock (WI 630 feel tuning), so light corrections don't spin.
const STEER_RATE: f64 = 3.0;

/// Speed (m/s) at which steering authority halves: effective lock = `ROVER_STEER / (1 + v/ref)`. Keeps
/// low-speed manoeuvring sharp while making high-speed steering progressively gentler (WI 630).
const STEER_SPEED_REF: f64 = 7.0;

/// Translates keys into commands (throttle/attitude/SAS), plus warp and reset.
pub(super) fn workshop_input(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    gamepads: Query<&Gamepad>,
    pad_map: Res<GamepadMap>,
    mut next_mode: ResMut<NextState<WorkshopMode>>,
    mut world: ResMut<WorkshopWorld>,
) {
    let pad = pad_map.sample(&gamepads);
    if keys.just_pressed(KeyCode::Backspace) {
        // A shattered voxel rover can't reset in place (its intact meshes were despawned for debris);
        // return to Build instead, so re-entering Test rebuilds a fresh rover (WI 629).
        if world.rover.as_ref().is_some_and(RoverState::shattered) {
            next_mode.set(WorkshopMode::Build);
        } else {
            world.reset();
        }
        return;
    }
    if world.rover.is_some() {
        drive_rover(&keys, &pad, &mut world, time.delta_secs_f64());
        return;
    }
    if world.state != CraftState::Intact {
        return; // debris isn't controllable
    }
    let dt = time.delta_secs_f64();
    // Throttle ramps with Shift/Ctrl or the gamepad triggers (RT up, LT down), preserving the
    // absolute-throttle model; trigger pressure scales the ramp rate (WI 617).
    let pad_ramp = (pad.throttle_fwd - pad.throttle_rev) as f64;
    if keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight) {
        world.throttle = (world.throttle + THROTTLE_RATE * dt).min(1.0);
    }
    if keys.pressed(KeyCode::ControlLeft) || keys.pressed(KeyCode::ControlRight) {
        world.throttle = (world.throttle - THROTTLE_RATE * dt).max(0.0);
    }
    if pad_ramp != 0.0 {
        world.throttle = (world.throttle + THROTTLE_RATE * dt * pad_ramp).clamp(0.0, 1.0);
    }
    if keys.just_pressed(KeyCode::KeyZ) || pad.throttle_max {
        world.throttle = 1.0;
    }
    if keys.just_pressed(KeyCode::KeyX) || pad.throttle_zero {
        world.throttle = 0.0;
    }
    let orientation = world.body.orientation;
    let throttle = world.throttle;
    world
        .craft
        .apply_command(&Command::SetThrottle(throttle), orientation);

    let mut manual = DVec3::ZERO;
    if keys.pressed(KeyCode::KeyW) {
        manual.x += 1.0;
    }
    if keys.pressed(KeyCode::KeyS) {
        manual.x -= 1.0;
    }
    if keys.pressed(KeyCode::KeyA) {
        manual.z += 1.0;
    }
    if keys.pressed(KeyCode::KeyD) {
        manual.z -= 1.0;
    }
    if keys.pressed(KeyCode::KeyQ) {
        manual.y += 1.0;
    }
    if keys.pressed(KeyCode::KeyE) {
        manual.y -= 1.0;
    }
    // Gamepad attitude wins per-axis when the stick is past the deadzone (WI 617): left stick =
    // pitch (Y) / roll (X), bumpers = yaw. Keyboard otherwise governs.
    if PadSample::active(pad.pitch) {
        manual.x = -pad.pitch as f64;
    }
    if PadSample::active(pad.roll) {
        manual.z = -pad.roll as f64;
    }
    if PadSample::active(pad.yaw) {
        manual.y = pad.yaw as f64;
    }
    world
        .craft
        .apply_command(&Command::SetAttitude(manual), orientation);

    if keys.just_pressed(KeyCode::KeyT) || pad.sas_toggle {
        let mode = if world.craft.attitude.sas.mode == SasMode::Hold {
            SasMode::Off
        } else {
            SasMode::Hold
        };
        world
            .craft
            .apply_command(&Command::SetSas(mode), orientation);
    }
    if keys.just_pressed(KeyCode::KeyF) {
        world
            .craft
            .apply_command(&Command::SetSas(SasMode::Off), orientation);
    }

    if keys.just_pressed(KeyCode::Period) {
        world.warp = (world.warp * 2.0).min(MAX_WARP);
    }
    if keys.just_pressed(KeyCode::Comma) {
        world.warp = (world.warp / 2.0).max(MIN_WARP);
    }
}

/// Drive the rover by **group**: throttle the drive wheels, steer the steer wheels, brake all.
fn drive_rover(keys: &ButtonInput<KeyCode>, pad: &PadSample, world: &mut WorkshopWorld, dt: f64) {
    let Some(rs) = world.rover.as_mut() else {
        return;
    };
    let Some(d) = rs.driven.as_mut() else {
        return; // driving ends once there is no rover (WI 629)
    };
    let rover = &mut d.asm.rover;
    // Set the throttle/brake **intent**; the powertrain turns throttle into (fuel-gated) torque each
    // frame in `step_workshop` (WI 609). The gamepad triggers give bipolar analog throttle and win
    // over the digital keys when past the deadzone (WI 617).
    rs.throttle = if PadSample::active(pad.throttle) {
        pad.throttle as f64
    } else if keys.pressed(KeyCode::KeyW) {
        1.0
    } else if keys.pressed(KeyCode::KeyS) {
        -1.0
    } else {
        0.0
    };
    rs.brake = if keys.pressed(KeyCode::Space) || pad.brake {
        rover.body.mass * ROVER_BRAKE_PER_KG
    } else {
        0.0
    };
    // Smooth the keyboard steer toward its target so a quick tap is a small correction, not instant
    // full lock (WI 630 feel tuning). An analog stick (WI 617) sets the target directly — proportional
    // deflection — and wins over the keys when past the deadzone. Negated so stick-right steers right
    // (matching the D key, which is −1).
    let target = if PadSample::active(pad.steer) {
        -(pad.steer as f64)
    } else if keys.pressed(KeyCode::KeyA) {
        1.0
    } else if keys.pressed(KeyCode::KeyD) {
        -1.0
    } else {
        0.0
    };
    let step = STEER_RATE * dt;
    rs.steer_input += (target - rs.steer_input).clamp(-step, step);
    // Speed-sensitive authority: full lock when slow, progressively gentler with speed so a flick at
    // speed can't spin the rover.
    let speed = rover.body.velocity.length();
    let max_angle = ROVER_STEER / (1.0 + speed / STEER_SPEED_REF);
    // Coordinated counter-steer: each steered wheel's angle ∝ its longitudinal offset from the CoM,
    // so rear steer-wheels invert and the rover turns about itself instead of fighting itself.
    rover.set_steer(rs.steer_input, max_angle, &d.asm.steer);
}
