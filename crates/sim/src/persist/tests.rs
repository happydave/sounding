use super::*;
use crate::frame::FrameId;
use crate::voxel::{Material, Voxel};
use glam::{DVec3, IVec3};

fn sample_pos() -> WorldPos {
    WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(1.0, 2.0, 3.0))
}

fn sample_craft() -> VoxelCraft {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    craft
}

/// WI 892 (scenarios A1/A3): the v2 arm converts flat surface areas into
/// the ordered layer stack (canonical order, params carried verbatim,
/// well-known ids), retags shape-unchanged kinds, and the migrated
/// document re-saves at v3 byte-stably.
#[test]
fn v2_documents_migrate_flat_surfaces_and_retag() {
    use crate::body_asset::SurfaceLayerType;
    // A v2 body asset with populated crater/material areas.
    let mut root = serde_json::to_value(SavedDocument::new(Payload::BodyAsset(
        BodyAsset::earthlike(),
    )))
    .unwrap();
    root["format_version"] = 2.into();
    root["payload"]["surface"] = serde_json::json!({
        "seed": 7,
        "terrain": null,
        "crater": { "density": 0.5, "depth": 2.0 },
        "material": { "temperature": -10.0, "palette": "unrecognized-carried" }
    });
    let doc = SavedDocument::from_json(&root.to_string()).expect("v2 body migrates");
    assert_eq!(doc.format_version, FORMAT_VERSION);
    let Payload::BodyAsset(a) = &doc.payload else {
        panic!("body scope");
    };
    assert_eq!(a.surface.seed, 7);
    assert_eq!(
        a.surface
            .layers
            .iter()
            .map(|l| (l.id.as_str(), l.layer_type, l.enabled))
            .collect::<Vec<_>>(),
        vec![
            ("crater", SurfaceLayerType::Crater, true),
            ("material", SurfaceLayerType::Material, true),
        ],
        "null terrain ⇒ no layer; canonical order; well-known ids"
    );
    // The readers see exactly the values the flat areas carried —
    // including unrecognized keys carried verbatim (no new data loss).
    assert_eq!(
        a.surface.params_of(SurfaceLayerType::Crater)["density"].as_f64(),
        Some(0.5)
    );
    assert_eq!(
        a.surface.params_of(SurfaceLayerType::Material)["temperature"].as_f64(),
        Some(-10.0)
    );
    assert_eq!(
        a.surface.params_of(SurfaceLayerType::Material)["palette"].as_str(),
        Some("unrecognized-carried")
    );
    // Migrated documents re-save at v3, byte-stably.
    let resaved = doc.to_json().unwrap();
    assert!(resaved.contains("\"format_version\": 3"));
    assert_eq!(
        SavedDocument::from_json(&resaved)
            .unwrap()
            .to_json()
            .unwrap(),
        resaved
    );

    // A v2 craft document (shape unchanged since v2) retags through the
    // direct parse: payload identical, version current, re-save stable.
    let craft_doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "c",
        "C",
        sample_pos(),
        sample_craft(),
    )));
    let mut croot = serde_json::to_value(&craft_doc).unwrap();
    croot["format_version"] = 2.into();
    let migrated = SavedDocument::from_json(&croot.to_string()).expect("v2 craft retags");
    assert_eq!(migrated.format_version, FORMAT_VERSION);
    assert_eq!(migrated.payload, craft_doc.payload, "payload untouched");
    let out = migrated.to_json().unwrap();
    assert_eq!(
        SavedDocument::from_json(&out).unwrap().to_json().unwrap(),
        out
    );
}

/// WI 891 (AC 3): a **v1 body-asset** document — the exact shape of the
/// stranded pre-recipe file `saves/bodies/rocky-planet-000e.json` — loads
/// through the compatibility arm, migrates in memory, and re-saves at the
/// current version. Every other v1 kind keeps the WI 820 rejection (the
/// craft case is pinned by the test below); a v1 world-save is rejected
/// by version, and a v1 body-asset with a broken payload is `Malformed`,
/// not silently versioned through.
#[test]
fn v1_body_assets_load_via_the_compat_arm_and_other_v1_kinds_stay_rejected() {
    // A faithful reduction of the on-disk stranded file's shape.
    let v1_body = r#"{
          "format_version": 1,
          "payload": {
            "kind": "body_asset",
            "id": "gen-rocky-000000000000000e",
            "name": "Rocky Planet 000E",
            "mu": 62764103801452.414,
            "radius": 4081155.3230753234,
            "rotation": { "axis": [0.0, 0.0, 1.0], "sidereal_period": 89564.68576833663 },
            "fluid_medium": {
              "atmosphere_surface_density": 1.9500294966428244,
              "atmosphere_surface_pressure": 101513.99014409662,
              "atmosphere_scale_height": 5070.794859367081,
              "ocean_surface_density": 0.0,
              "ocean_surface_pressure": 0.0,
              "ocean_density_gradient": 0.0,
              "gravity": 3.768296652429817,
              "atmosphere_temperature": 286.1116039326881,
              "ocean_temperature": 280.0
            },
            "surface": { "seed": 14, "terrain": null, "crater": null, "material": null },
            "render": null
          }
        }"#;
    let doc = SavedDocument::from_json(v1_body).expect("v1 body asset loads");
    assert_eq!(doc.format_version, FORMAT_VERSION, "migrated in memory");
    let Payload::BodyAsset(a) = &doc.payload else {
        panic!("body scope");
    };
    assert_eq!(a.id, "gen-rocky-000000000000000e");
    assert_eq!(a.surface.seed, 14);
    // A re-save writes the current version; loading that back is clean
    // (save → load → save is stable once migrated).
    let resaved = doc.to_json().unwrap();
    assert!(resaved.contains("\"format_version\": 3"));
    assert_eq!(
        SavedDocument::from_json(&resaved)
            .unwrap()
            .to_json()
            .unwrap(),
        resaved
    );

    // A v1 world-save stays rejected by version.
    let v1_world = r#"{"format_version":1,"payload":{"kind":"world_save","vessels":[]}}"#;
    assert_eq!(
        SavedDocument::from_json(v1_world),
        Err(FormatError::UnsupportedVersion(1))
    );

    // A v1 body-asset whose payload no longer parses is malformed, not
    // silently versioned through.
    let v1_broken = r#"{"format_version":1,"payload":{"kind":"body_asset","id":"x"}}"#;
    assert!(matches!(
        SavedDocument::from_json(v1_broken),
        Err(FormatError::Malformed(_))
    ));
}

#[test]
fn v1_documents_are_rejected_by_version_and_paneled_crafts_resave_byte_identically() {
    // WI 820 (owner direction, pre-release): format-v1 support is retired —
    // a v1 file is rejected by the version probe with a clear error, not
    // migrated.
    let mut doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "old",
        "Old",
        sample_pos(),
        sample_craft(),
    )));
    doc.format_version = 1; // pretend it was written pre-824
    let json = serde_json::to_string(&doc).unwrap();
    assert_eq!(
        SavedDocument::from_json(&json),
        Err(FormatError::UnsupportedVersion(1)),
        "v1 is rejected by version"
    );

    // The WI's founding AC, on the panel-carrying case that motivated it:
    // a plated hull re-saves byte-identically (no unordered persisted
    // containers remain — the panel store is sorted by construction), and
    // the retired legacy field is gone from the encoding entirely.
    let mut cells = Vec::new();
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                if !(x == 1 && y == 1 && z == 1) {
                    cells.push(IVec3::new(x, y, z));
                }
            }
        }
    }
    let mut hull = VoxelCraft::new(0.5);
    hull.plate_shell(&cells, Material::ALUMINIUM);
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "hull",
        "Hull",
        sample_pos(),
        hull,
    )));
    let s1 = doc.to_json().unwrap();
    assert!(
        !s1.contains("\"panels\""),
        "the legacy field is not encoded"
    );
    assert!(s1.contains("\"face_panels\""), "the plated hull is real");
    let s2 = SavedDocument::from_json(&s1).unwrap().to_json().unwrap();
    assert_eq!(s2, s1, "paneled re-save is byte-identical");

    // A flagless craft round-trips bit-stable through the same seam.
    let plain = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "plain",
        "Plain",
        sample_pos(),
        sample_craft(),
    )));
    let back = SavedDocument::from_json(&plain.to_json().unwrap()).unwrap();
    assert_eq!(plain, back);
}

#[test]
fn pre_shape_documents_resave_byte_identically_and_shapes_round_trip() {
    use crate::shape::{FillMode, Form, ShapedCell};
    // WI 831 byte-compat: a craft without shapes serializes with no shapes
    // field at all, so load → save is byte-identical.
    let plain = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "plain",
        "Plain",
        sample_pos(),
        sample_craft(),
    )));
    let s1 = plain.to_json().unwrap();
    assert!(!s1.contains("\"shapes\""), "absent field is skipped");
    let s2 = SavedDocument::from_json(&s1).unwrap().to_json().unwrap();
    assert_eq!(s1, s2, "pre-shape re-save is byte-identical");

    // A shaped craft round-trips form/orientation/fill exactly.
    let mut craft = sample_craft();
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::SlopeHigh,
        orientation: 7,
        fill: FillMode::Solid,
    });
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "shaped",
        "Shaped",
        sample_pos(),
        craft,
    )));
    let loaded = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
    let Payload::Craft(c) = &loaded.payload else {
        panic!("craft payload expected");
    };
    let s = c.craft.shape_at(IVec3::ZERO).expect("shape survives");
    assert_eq!(
        (s.form, s.orientation, s.fill),
        (Form::SlopeHigh, 7, FillMode::Solid)
    );
}

#[test]
fn out_of_range_orientation_is_rejected_at_load() {
    use crate::shape::{FillMode, Form, ShapedCell};
    // WI 831: orientation indexes the frozen 24-entry table; 24+ is
    // malformed input, rejected at the boundary — never a silent modulo.
    let mut craft = sample_craft();
    craft.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 24,
        fill: FillMode::Solid,
    });
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "bad",
        "Bad",
        sample_pos(),
        craft,
    )));
    let err = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap_err();
    let FormatError::Malformed(msg) = err else {
        panic!("expected Malformed, got {err:?}");
    };
    assert!(msg.contains("orientation"), "{msg}");
}

#[test]
fn craft_round_trips_preserving_version_and_kind() {
    let pos = sample_pos();
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "ship-1",
        "Ranger",
        pos,
        sample_craft(),
    )));
    let json = doc.to_json().unwrap();
    let back = SavedDocument::from_json(&json).unwrap();
    assert_eq!(doc, back);
    assert_eq!(back.format_version, FORMAT_VERSION);
    assert_eq!(back.kind(), Kind::Craft);
}

#[test]
fn all_four_kinds_round_trip_through_one_envelope() {
    let pos = sample_pos();
    let payloads = [
        Payload::Craft(CraftSubgraph::new("c", "C", pos, sample_craft())),
        Payload::Subassembly(CraftSubgraph::new("s", "S", pos, sample_craft())),
        Payload::Blueprint(CraftSubgraph::new("b", "B", pos, sample_craft())),
        Payload::WorldSave(WorldPayload::default()),
    ];
    for p in payloads {
        let kind = p.kind();
        let doc = SavedDocument::new(p);
        let back = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
        assert_eq!(doc, back);
        assert_eq!(back.kind(), kind);
    }
}

#[test]
fn body_asset_round_trips_through_the_envelope() {
    use crate::body_asset::BodyAsset;
    let doc = SavedDocument::new(Payload::BodyAsset(BodyAsset::earthlike()));
    let back = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
    assert_eq!(back.format_version, FORMAT_VERSION);
    assert_eq!(back.kind(), Kind::BodyAsset);
    let Payload::BodyAsset(a) = &back.payload else {
        panic!("expected a body asset");
    };
    assert_eq!(a.id, "earthlike");
    assert_eq!(a.central_body().mu, crate::sim::CentralBody::EARTHLIKE.mu);
}

#[test]
fn system_round_trips_through_the_envelope() {
    use crate::system::System;
    let sys = System::single_body("sol", "Sol", "earthlike");
    let doc = SavedDocument::new(Payload::System(sys.clone()));
    let back = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
    assert_eq!(back.format_version, FORMAT_VERSION);
    assert_eq!(back.kind(), Kind::System);
    let Payload::System(s) = &back.payload else {
        panic!("expected a system");
    };
    assert_eq!(s, &sys);
}

#[test]
fn craft_subassembly_blueprint_share_the_subgraph_payload() {
    let pos = sample_pos();
    let cs = CraftSubgraph::new("x", "X", pos, sample_craft());
    // Same shape carried by three kinds.
    for payload in [
        Payload::Craft(cs.clone()),
        Payload::Subassembly(cs.clone()),
        Payload::Blueprint(cs.clone()),
    ] {
        if let Payload::Craft(c) | Payload::Subassembly(c) | Payload::Blueprint(c) = &payload {
            assert_eq!(c, &cs);
        } else {
            unreachable!();
        }
    }
}

#[test]
fn newer_version_rejected_by_version_not_payload_parse() {
    // Alien payload shape (a bare number) this build cannot parse — the
    // version-stable probe still reads the version and rejects by version.
    let newer = r#"{ "format_version": 4, "payload": 12345 }"#;
    assert_eq!(
        SavedDocument::from_json(newer),
        Err(FormatError::UnsupportedVersion(4))
    );
}

#[test]
fn missing_version_field_is_rejected_not_assumed_v1() {
    let no_version = r#"{ "payload": { "kind": "craft" } }"#;
    assert!(matches!(
        SavedDocument::from_json(no_version),
        Err(FormatError::Malformed(_))
    ));
}

#[test]
fn malformed_input_is_rejected_without_panic() {
    for bad in ["{ not json", "", "[1,2,3", "null"] {
        assert!(matches!(
            SavedDocument::from_json(bad),
            Err(FormatError::Malformed(_))
        ));
    }
}

#[test]
fn unknown_kind_is_rejected() {
    // Current-format version, so the *kind* is what gets judged (v1 itself
    // is rejected by version since WI 820).
    let s =
        r#"{ "format_version": 2, "payload": { "kind": "spaceship", "id": "a", "name": "b" } }"#;
    assert!(matches!(
        SavedDocument::from_json(s),
        Err(FormatError::Malformed(_))
    ));
}

#[test]
fn payload_embeds_worldpos_voxels_and_reserved_containers() {
    let pos = sample_pos();
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "id",
        "Name",
        pos,
        sample_craft(),
    )));
    let back = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
    let Payload::Craft(c) = &back.payload else {
        panic!("expected craft");
    };
    assert_eq!(c.reference_position, pos);
    // Real voxel content round-trips; resources/crew stay reserved (empty).
    assert_eq!(c.craft.voxels.len(), 1);
    assert!(c.resources.is_empty());
    assert!(c.crew.is_empty());
}

#[test]
fn vessel_id_is_absent_by_default_and_round_trips_when_present() {
    // WI 855 additive discipline: a subgraph without a vessel id encodes
    // with NO vessel_id field — pre-855 documents and re-saves are
    // byte-unchanged (the paneled byte-identity test above covers the
    // re-save; this pins the field's absence explicitly).
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "plain",
        "Plain",
        sample_pos(),
        sample_craft(),
    )));
    let json = doc.to_json().unwrap();
    assert!(!json.contains("\"vessel_id\""), "absent field is skipped");
    let back = SavedDocument::from_json(&json).unwrap();
    assert_eq!(doc, back);

    // Present, it round-trips exactly.
    let mut cs = CraftSubgraph::new("mine", "Mine", sample_pos(), sample_craft());
    cs.vessel_id = Some(crate::vessel::mint_vessel_id());
    let want = cs.vessel_id.clone();
    let doc = SavedDocument::new(Payload::Craft(cs));
    let back = SavedDocument::from_json(&doc.to_json().unwrap()).unwrap();
    let Payload::Craft(c) = &back.payload else {
        panic!("craft payload expected");
    };
    assert_eq!(c.vessel_id, want);
}

#[test]
fn vessel_record_round_trips_through_the_envelope_in_all_shapes() {
    use crate::orbit::Orbit;
    use crate::vessel::{Fate, MotionState, VesselRecord};
    use glam::DVec2;

    // WI 855: the additive vessel-record kind — both motion variants, with
    // and without the optional authority/subspace/fate fields, preserve
    // version + kind and round-trip exactly.
    let mu = crate::sim::CentralBody::EARTHLIKE.mu;
    let orbit = Orbit::from_state(
        mu,
        DVec2::new(7.0e6, 0.0),
        DVec2::new(0.0, (mu / 7.0e6).sqrt()),
        0.0,
    )
    .unwrap();
    let structure = CraftSubgraph::new("s", "S", sample_pos(), sample_craft());

    let minimal = VesselRecord::from_rails(
        crate::vessel::mint_vessel_id(),
        "Ranger",
        "dave",
        10.0,
        FrameId::CENTRAL_BODY,
        orbit,
        structure.clone(),
    );
    let mut full = VesselRecord::from_surface(
        crate::vessel::mint_vessel_id(),
        "Lander",
        "dave",
        20.0,
        sample_pos(),
        structure,
    );
    full.authority = Some("session-1".into());
    full.subspace = Some("subspace-1".into());
    full.live = true;
    full.fate = Some(Fate::Destroyed);

    for rec in [minimal, full] {
        let doc = SavedDocument::new(Payload::VesselRecord(rec.clone()));
        let json = doc.to_json().unwrap();
        let back = SavedDocument::from_json(&json).unwrap();
        assert_eq!(back.format_version, FORMAT_VERSION);
        assert_eq!(back.kind(), Kind::VesselRecord);
        let Payload::VesselRecord(r) = &back.payload else {
            panic!("vessel record expected");
        };
        assert_eq!(r, &rec);
        match (&r.motion, &rec.motion) {
            (MotionState::Conic { .. }, MotionState::Conic { .. })
            | (MotionState::SurfaceFix { .. }, MotionState::SurfaceFix { .. }) => {}
            _ => panic!("motion variant preserved"),
        }
    }
}

#[test]
fn json_is_human_inspectable_with_version_and_kind() {
    let doc = SavedDocument::new(Payload::Craft(CraftSubgraph::new(
        "id",
        "Name",
        sample_pos(),
        sample_craft(),
    )));
    let json = doc.to_json().unwrap();
    assert!(json.contains("format_version"));
    assert!(json.contains("\"kind\""));
    assert!(json.contains("\"craft\""));
}

#[test]
fn format_version_is_three() {
    // v2 = WI 824 (face panels; legacy cell-panel flags convert at load);
    // v3 = WI 892 (surface-layer stack; the v2 arm converts at load).
    assert_eq!(FORMAT_VERSION, 3);
}
