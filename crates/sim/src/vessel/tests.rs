use super::*;
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::IVec3;

fn sample_structure() -> CraftSubgraph {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    CraftSubgraph::new(
        "starter-1",
        "Starter",
        WorldPos::new(FrameId::CENTRAL_BODY, DVec3::ZERO),
        craft,
    )
}

fn sample_orbit() -> Orbit {
    // Circular LEO-like orbit about the earthlike body.
    let mu = crate::sim::CentralBody::EARTHLIKE.mu;
    let r = 7.0e6;
    let v = (mu / r).sqrt();
    Orbit::from_state(
        mu,
        glam::DVec2::new(r, 0.0),
        glam::DVec2::new(0.0, v),
        100.0,
    )
    .expect("bound orbit")
}

#[test]
fn minted_ids_are_unique_stable_uuids() {
    let a = mint_vessel_id();
    let b = mint_vessel_id();
    assert_ne!(a, b, "two mints differ");
    // Hyphenated UUID shape: fixed length, four hyphens, lowercase hex.
    for id in [&a, &b] {
        assert_eq!(id.len(), 36);
        assert_eq!(id.matches('-').count(), 4);
        assert!(id
            .chars()
            .all(|c| c == '-' || c.is_ascii_hexdigit() && !c.is_ascii_uppercase()));
    }
    // Round-trips serde as a plain JSON string.
    let json = serde_json::to_string(&a).unwrap();
    let back: String = serde_json::from_str(&json).unwrap();
    assert_eq!(a, back);
}

#[test]
fn conic_record_assembles_and_propagates_exactly_as_the_orbit() {
    let orbit = sample_orbit();
    let rec = VesselRecord::from_rails(
        mint_vessel_id(),
        "Ranger",
        "dave",
        100.0,
        FrameId::CENTRAL_BODY,
        orbit,
        sample_structure(),
    );
    assert!(!rec.is_tombstone());
    // Propagation delegates to the one closed-form propagator: exact match
    // (same math path), a quarter period later, in the record's frame.
    let t = 100.0 + orbit.period() / 4.0;
    let (p, _) = orbit.position_velocity(t);
    let pos = rec.position_at(t);
    assert_eq!(pos.frame, FrameId::CENTRAL_BODY);
    assert_eq!(pos.pos, DVec3::new(p.x, p.y, 0.0));
    // The extracted structure is the input subgraph, exactly.
    assert_eq!(rec.structure(), &sample_structure());
}

#[test]
fn surface_fix_record_is_time_invariant() {
    let fix = WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(6.36e6, 0.0, 0.0));
    let rec = VesselRecord::from_surface(
        mint_vessel_id(),
        "Lander",
        "dave",
        500.0,
        fix,
        sample_structure(),
    );
    for t in [0.0, 500.0, 1.0e9] {
        assert_eq!(rec.position_at(t), fix);
    }
}

#[test]
fn tombstoned_record_still_materializes_its_last_state() {
    // R2 + causality: an observer behind the tombstone still sees the
    // vessel at its last recorded state.
    let orbit = sample_orbit();
    let mut rec = VesselRecord::from_rails(
        mint_vessel_id(),
        "Doomed",
        "dave",
        100.0,
        FrameId::CENTRAL_BODY,
        orbit,
        sample_structure(),
    );
    rec.fate = Some(Fate::Destroyed);
    assert!(rec.is_tombstone());
    let (p, _) = orbit.position_velocity(150.0);
    assert_eq!(rec.position_at(150.0).pos, DVec3::new(p.x, p.y, 0.0));
}

/// WI 1221: `Departed` is an additive fate — terminal like its siblings,
/// snake_case on the wire, and invisible to documents that predate it.
#[test]
fn departed_fate_is_additive_and_terminal() {
    let mut rec = VesselRecord::from_surface(
        mint_vessel_id(),
        "Traveler",
        "dave",
        100.0,
        WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(0.0, 6.0e6, 0.0)),
        sample_structure(),
    );
    rec.fate = Some(Fate::Departed);
    assert!(rec.is_tombstone(), "departure is terminal (R2 shape)");
    let json = serde_json::to_string(&rec).unwrap();
    assert!(json.contains("\"departed\""), "snake_case on the wire");
    let back: VesselRecord = serde_json::from_str(&json).unwrap();
    assert_eq!(back.fate, Some(Fate::Departed));
    // An old document (no fate field) still decodes — the additive rule.
    let old = json.replace(",\"fate\":\"departed\"", "");
    let back: VesselRecord = serde_json::from_str(&old).unwrap();
    assert_eq!(back.fate, None);
}

/// WI 1221: the export envelope round-trips exactly (the file-level
/// artifact is this JSON).
#[test]
fn vessel_export_envelope_round_trips() {
    let rec = VesselRecord::from_surface(
        mint_vessel_id(),
        "Traveler",
        "dave",
        100.0,
        WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(0.0, 6.0e6, 0.0)),
        sample_structure(),
    );
    let export = VesselExport {
        protocol_version: 3,
        content_identity: "content-a".into(),
        departed_at: 120.0,
        record: rec,
    };
    let json = serde_json::to_string(&export).unwrap();
    let back: VesselExport = serde_json::from_str(&json).unwrap();
    assert_eq!(back, export);
}
