use super::*;

/// A minimal two-frame tree for transform tests: frame 1's origin sits at a
/// fixed offset (with a fixed relative velocity) from the root frame 0.
struct TwoFrames {
    offset: DVec3,
    vel_offset: DVec3,
}
impl FrameTree for TwoFrames {
    fn relative_state(&self, from: FrameId, reference: FrameId, _t: f64) -> Option<(DVec3, DVec3)> {
        match (from, reference) {
            (a, b) if a == b => Some((DVec3::ZERO, DVec3::ZERO)),
            // frame 1 origin relative to frame 0.
            (FrameId(1), FrameId(0)) => Some((self.offset, self.vel_offset)),
            (FrameId(0), FrameId(1)) => Some((-self.offset, -self.vel_offset)),
            _ => None,
        }
    }
}

#[test]
fn position_is_f64_and_frame_tagged() {
    let p = WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(3.0, 4.0, 0.0));
    assert_eq!(p.frame, FrameId::CENTRAL_BODY);
    assert_eq!(p.radius(), 5.0);
}

#[test]
fn transform_to_same_frame_is_identity() {
    let pos = DVec3::new(1.0, -2.0, 7.5);
    let p = WorldPos::new(FrameId::CENTRAL_BODY, pos);
    let frames = TwoFrames {
        offset: DVec3::new(10.0, 0.0, 0.0),
        vel_offset: DVec3::ZERO,
    };
    assert_eq!(
        p.transform_to(FrameId::CENTRAL_BODY, &frames, 0.0),
        Some(pos)
    );
}

#[test]
fn transform_to_translates_between_frames_and_round_trips() {
    let frames = TwoFrames {
        offset: DVec3::new(10.0, -4.0, 0.0),
        vel_offset: DVec3::new(0.5, 0.0, 0.0),
    };
    // A point at frame-1 origin: in frame 1 it is ZERO, in frame 0 it is offset.
    let p1 = WorldPos::new(FrameId(1), DVec3::ZERO);
    let in0 = p1.transform_to(FrameId(0), &frames, 0.0).unwrap();
    assert_eq!(in0, frames.offset);
    // Round-trip back to frame 1.
    let back = WorldPos::new(FrameId(0), in0)
        .transform_to(FrameId(1), &frames, 0.0)
        .unwrap();
    assert_eq!(back, DVec3::ZERO);
    // Velocity transforms by the relative velocity.
    let v1 = WorldVel::new(FrameId(1), DVec3::new(1.0, 0.0, 0.0));
    assert_eq!(
        v1.transform_to(FrameId(0), &frames, 0.0),
        Some(DVec3::new(1.5, 0.0, 0.0))
    );
}

#[test]
fn transform_to_unknown_frame_is_none() {
    let frames = TwoFrames {
        offset: DVec3::ZERO,
        vel_offset: DVec3::ZERO,
    };
    let p = WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO);
    assert_eq!(p.transform_to(FrameId(9), &frames, 0.0), None);
}

#[test]
fn velocity_carries_same_frame_kind() {
    let v = WorldVel::new(FrameId::CENTRAL_BODY, DVec3::new(0.0, 100.0, 0.0));
    assert_eq!(v.frame, FrameId::CENTRAL_BODY);
    assert_eq!(v.vel.y, 100.0);
}

#[test]
fn worldpos_serde_round_trips() {
    let p = WorldPos::new(FrameId(2), DVec3::new(1.5, -3.25, 9.0));
    let json = serde_json::to_string(&p).unwrap();
    let back: WorldPos = serde_json::from_str(&json).unwrap();
    assert_eq!(p, back);
}

#[test]
fn worldvel_serde_round_trips() {
    let v = WorldVel::new(FrameId::CENTRAL_BODY, DVec3::new(-7.0, 0.0, 0.25));
    let json = serde_json::to_string(&v).unwrap();
    let back: WorldVel = serde_json::from_str(&json).unwrap();
    assert_eq!(v, back);
}
