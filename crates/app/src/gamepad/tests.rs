use super::*;

#[test]
fn deadzone_zeroes_small_inputs() {
    assert_eq!(apply_deadzone(0.0, 0.12), 0.0);
    assert_eq!(apply_deadzone(0.05, 0.12), 0.0);
    assert_eq!(apply_deadzone(-0.12, 0.12), 0.0);
}

#[test]
fn deadzone_is_proportional_and_sign_preserving_outside() {
    // Just past the deadzone is near zero, mid-range is positive and < 1, sign follows input.
    let small = apply_deadzone(0.13, 0.12);
    assert!(small > 0.0 && small < 0.05, "got {small}");
    let mid = apply_deadzone(0.56, 0.12);
    assert!(mid > 0.0 && mid < 1.0, "got {mid}");
    assert!(apply_deadzone(-0.56, 0.12) < 0.0);
    // Monotonic: larger magnitude -> larger output.
    assert!(apply_deadzone(0.8, 0.12) > mid);
}

#[test]
fn deadzone_saturates_at_one() {
    assert!((apply_deadzone(1.0, 0.12) - 1.0).abs() < 1e-6);
    assert!((apply_deadzone(-1.0, 0.12) + 1.0).abs() < 1e-6);
    // Overshoot (some pads can report slightly > 1) still clamps.
    assert!((apply_deadzone(1.4, 0.12) - 1.0).abs() < 1e-6);
}

#[test]
fn deadzone_zero_is_identity_clamped() {
    assert!((apply_deadzone(0.5, 0.0) - 0.5).abs() < 1e-6);
    // Out-of-range deadzone falls back to no deadzone rather than dividing by zero.
    assert!((apply_deadzone(0.5, 1.0) - 0.5).abs() < 1e-6);
}

#[test]
fn default_map_is_sane_and_covers_every_intent() {
    let m = GamepadMap::default();
    // Deadzone is engaged but modest.
    assert!(m.deadzone > 0.0 && m.deadzone < 0.5);
    // Each intent named in the plan has a binding, and the ones that must be physically
    // distinct are distinct (so e.g. throttle and brake aren't the same control).
    assert_ne!(m.throttle_fwd, m.throttle_rev);
    assert_ne!(m.throttle_max, m.throttle_zero);
    assert_ne!(m.cam_zoom_in, m.cam_zoom_out);
    assert_ne!(m.yaw_left, m.yaw_right);
    assert_ne!(m.brake, m.sas_toggle);
    assert_ne!(m.steer, m.pitch);
    assert_ne!(m.pause, m.back);
    // The flight scene reads the target toggle beside these.
    for other in [
        m.sas_toggle,
        m.throttle_max,
        m.throttle_zero,
        m.yaw_left,
        m.yaw_right,
        m.pause,
    ] {
        assert_ne!(m.target_toggle, other);
    }
}

#[test]
fn orbit_offset_identity_side_and_magnitude() {
    let base = Vec3::new(0.0, 6.0, -20.0); // a behind-and-above chase offset
                                           // Zero yaw/pitch returns the base unchanged (default framing preserved).
    let id = orbit_offset(base, 0.0, 0.0);
    assert!((id - base).length() < 1e-5, "got {id:?}");
    // A +90° yaw rotates a behind-offset to the side; magnitude (distance to target) preserved.
    let side = orbit_offset(base, std::f32::consts::FRAC_PI_2, 0.0);
    assert!((side.length() - base.length()).abs() < 1e-4);
    assert!(
        side.x.abs() > 1.0,
        "yaw should move the eye sideways: {side:?}"
    );
    // Pitch raises the eye (more +Y) while preserving magnitude.
    let up = orbit_offset(base, 0.0, 0.5);
    assert!((up.length() - base.length()).abs() < 1e-4);
    assert!(up.y > base.y, "positive pitch should raise the eye: {up:?}");
}

#[test]
fn chase_look_accumulates_and_clamps_pitch() {
    let mut look = ChaseLook::default();
    look.accumulate(1.0, 0.0, 0.1);
    // Yaw is negated (stick-right orbits right); pitch untouched by a pure-yaw input.
    assert!(look.yaw < 0.0 && look.pitch == 0.0);
    // Drive pitch hard and long; it saturates at the clamp, not beyond.
    for _ in 0..100 {
        look.accumulate(0.0, 1.0, 0.1);
    }
    assert!((look.pitch + ChaseLook::PITCH_LIMIT).abs() < 1e-5);
    look.reset();
    assert_eq!(look.yaw, 0.0);
    assert_eq!(look.pitch, 0.0);
}

#[test]
fn no_controller_samples_inert() {
    // A PadSample with no live pad contributes nothing.
    let s = PadSample::default();
    assert!(!s.connected);
    assert_eq!(s.throttle, 0.0);
    assert!(!s.brake && !s.sas_toggle);
    assert!(!PadSample::active(s.steer));
}
