use super::*;
use crate::vessel::MotionState;
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::IVec3;
use std::sync::atomic::{AtomicU32, Ordering};

/// A unique scratch directory under the OS temp dir (the library-test
/// idiom), so tests don't collide and never write into the repo.
fn scratch_dir(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!("snd-world-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

fn identity(packs: &[(&str, &str)], settings: &[(&str, f64)]) -> ContentIdentity {
    ContentIdentity {
        scenario_id: "s".into(),
        scenario_version: Some("1".into()),
        packs: packs
            .iter()
            .map(|(id, v)| PackIdentity {
                id: (*id).into(),
                version: (*v).into(),
            })
            .collect(),
        settings: settings
            .iter()
            .map(|(n, f)| {
                (
                    (*n).to_string(),
                    Setting {
                        factor: *f,
                        rationale: None,
                    },
                )
            })
            .collect(),
    }
}

fn vessel() -> VesselRecord {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let origin = crate::frame::WorldPos {
        frame: crate::frame::FrameId::CENTRAL_BODY,
        pos: glam::DVec3::ZERO,
    };
    VesselRecord::from_surface(
        "v-1",
        "Buoy",
        "peer",
        0.0,
        crate::frame::WorldPos {
            frame: crate::frame::FrameId::CENTRAL_BODY,
            pos: glam::DVec3::new(0.0, 6.36e6, 0.0),
        },
        crate::persist::CraftSubgraph::new("buoy", "Buoy", origin, craft),
    )
}

/// A pre-553 world-save document (no `scenario` member) decodes, reads
/// as no scenario state, and re-encodes without inventing the member.
#[test]
fn pre_553_world_save_decodes_and_round_trips() {
    let json = r#"{"format_version":2,"payload":{"kind":"world_save","vessels":[]}}"#;
    let doc = SavedDocument::from_json(json).expect("pre-553 world save decodes");
    let Payload::WorldSave(w) = &doc.payload else {
        panic!("world scope");
    };
    assert!(w.scenario.is_none());
    assert!(w.vessels.is_empty());
    let out = doc.to_json().expect("encodes");
    assert!(
        !out.contains("\"scenario\""),
        "absent member stays absent: {out}"
    );
}

/// The world library: save/load/list slot semantics, wrong-scope
/// rejection both directions, skip-don't-abort discovery, and the
/// (mtime, slug) latest rule's deterministic slug tiebreak.
#[test]
fn world_library_save_load_list_latest() {
    let dir = scratch_dir("lib");
    assert!(list_worlds(&dir).is_empty(), "missing dir lists empty");
    assert!(latest_world(&dir).is_none());

    let payload = WorldPayload {
        vessels: vec![vessel()],
        scenario: None,
    };
    let a = save_world(&dir, "alpha", &payload).expect("save alpha");
    let b = save_world(&dir, "beta", &payload).expect("save beta");
    assert_eq!(a, dir.join("alpha.json"));
    assert_eq!(b, dir.join("beta.json"));

    // Same name updates the one slot.
    let a2 = save_world(&dir, "alpha", &payload).expect("re-save alpha");
    assert_eq!(a, a2);

    let loaded = load_world(&a).expect("load");
    assert_eq!(loaded.vessels.len(), 1);
    assert_eq!(loaded.vessels[0].name, "Buoy");
    assert!(matches!(
        loaded.vessels[0].motion,
        MotionState::SurfaceFix { .. }
    ));

    // Wrong scope: a craft document in the directory is skipped by
    // discovery and rejected by the loader.
    let craft_doc = SavedDocument::new(Payload::Craft(crate::persist::CraftSubgraph::new(
        "c",
        "C",
        crate::frame::WorldPos {
            frame: crate::frame::FrameId::CENTRAL_BODY,
            pos: glam::DVec3::ZERO,
        },
        VoxelCraft::new(1.0),
    )))
    .to_json()
    .unwrap();
    std::fs::write(dir.join("craft.json"), craft_doc).unwrap();
    std::fs::write(dir.join("garbage.json"), "{not json").unwrap();
    assert!(load_world(&dir.join("craft.json")).is_err(), "wrong scope");
    assert!(load_world(&dir.join("garbage.json")).is_err(), "corrupt");

    let listed = list_worlds(&dir);
    assert_eq!(
        listed.iter().map(|e| e.slug.as_str()).collect::<Vec<_>>(),
        vec!["alpha", "beta"],
        "sorted, wrong-scope and garbage skipped"
    );

    // Latest: alpha was re-written last... but mtime granularity can tie
    // with beta; the slug tiebreak keeps the answer deterministic either
    // way. Force a strict ordering by touching beta afresh.
    save_world(&dir, "beta", &payload).expect("touch beta");
    let latest = latest_world(&dir).expect("some");
    assert!(
        latest.slug == "beta" || latest.modified.is_none(),
        "most recent (or deterministic fallback): {}",
        latest.slug
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// WI 891 (design-review N1): the builder assigns tiers from the caller's
/// snapshot set; `apply_body_records` runs the two regeneration-free
/// snapshot checks (integrity digest, output-version pin note) and the
/// digest-tier comparison; drift lines follow the plan's taxonomy.
#[test]
fn body_records_policy_pins_verifies_and_reports_drift() {
    use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
    use crate::bodygen::{generate, Archetype};
    let root = BodyAsset::earthlike();
    let visited = generate(42, Archetype::RockyPlanet);
    let assets = vec![root.clone(), visited.clone()];
    let snapshot_ids: BTreeSet<String> = std::iter::once(root.id.clone()).collect();
    let records = body_records(&assets, &snapshot_ids);
    assert!(matches!(&records[0], SavedBodyRecord::Snapshot { id, .. } if *id == root.id));
    assert!(matches!(&records[1], SavedBodyRecord::Digest { id, .. } if *id == visited.id));

    // Clean apply: silent, nothing changed.
    let mut loaded = assets.clone();
    let drift = apply_body_records(&records, &mut loaded).unwrap();
    assert!(drift.is_empty(), "{drift:?}");
    assert_eq!(loaded, assets);

    // Scenario B3 (pin): a snapshot differing from the regenerated body
    // wins unconditionally — the substitution IS the derive bypass — and
    // a moved output version is a named drift line, never a swap.
    let mut pinned_body = root.clone();
    pinned_body.radius += 1000.0;
    let pin = SavedBodyRecord::Snapshot {
        id: root.id.clone(),
        output_version: BODY_OUTPUT_VERSION + 1,
        digest: digest_hex(&pinned_body),
        body: Box::new(pinned_body.clone()),
    };
    let mut loaded = assets.clone();
    let drift = apply_body_records(std::slice::from_ref(&pin), &mut loaded).unwrap();
    assert_eq!(loaded[0], pinned_body, "snapshot wins");
    assert_eq!(drift.len(), 1);
    assert!(drift[0].contains("pins output version"), "{}", drift[0]);

    // Scenario B3 (integrity): tampered snapshot content is typed.
    let bad = SavedBodyRecord::Snapshot {
        id: root.id.clone(),
        output_version: BODY_OUTPUT_VERSION,
        digest: "0".repeat(16),
        body: Box::new(pinned_body.clone()),
    };
    let mut loaded = assets.clone();
    assert!(matches!(
        apply_body_records(&[bad], &mut loaded),
        Err(BodyRecordError::SnapshotIntegrity { id }) if id == root.id
    ));

    // Scenario B2 (digest tier): same-version mismatch reads as
    // unintended drift; a version move as the expected reroll — the
    // regenerated body is kept in both cases.
    let wrong = SavedBodyRecord::Digest {
        id: visited.id.clone(),
        output_version: BODY_OUTPUT_VERSION,
        digest: "0".repeat(16),
    };
    let mut loaded = assets.clone();
    let drift = apply_body_records(&[wrong], &mut loaded).unwrap();
    assert!(
        drift[0].contains("unintended generator drift"),
        "{}",
        drift[0]
    );
    assert_eq!(loaded, assets, "regenerated body kept");
    let moved = SavedBodyRecord::Digest {
        id: visited.id.clone(),
        output_version: BODY_OUTPUT_VERSION + 1,
        digest: digest_hex(&visited),
    };
    let mut loaded = assets.clone();
    let drift = apply_body_records(&[moved], &mut loaded).unwrap();
    assert!(drift[0].contains("expected reroll"), "{}", drift[0]);

    // Unknown id: named, inert. Duplicate id: malformed, typed.
    let ghost = SavedBodyRecord::Digest {
        id: "ghost".into(),
        output_version: BODY_OUTPUT_VERSION,
        digest: "0".repeat(16),
    };
    let mut loaded = assets.clone();
    let drift = apply_body_records(std::slice::from_ref(&ghost), &mut loaded).unwrap();
    assert!(drift[0].contains("ghost"), "{}", drift[0]);
    assert_eq!(loaded, assets);
    let mut loaded = assets.clone();
    assert!(matches!(
        apply_body_records(&[ghost.clone(), ghost], &mut loaded),
        Err(BodyRecordError::DuplicateId { id }) if id == "ghost"
    ));
}

/// WI 889 (kept-body semantics, workitem AC 3): version-2-era records —
/// the real predecessors of the batched stream break — load with the
/// designed drift taxonomy. A snapshot's integrity digest verifies over
/// the STORED body (no regeneration), so it loads unaffected, wins, and
/// reports the version-pin drift line; a digest-tier record reports the
/// expected reroll and proceeds with the version-3 regeneration.
/// Regeneration at the old values is retired — nothing recreates them.
#[test]
fn version_two_era_records_load_with_the_designed_drift_taxonomy() {
    use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
    use crate::bodygen::{generate, Archetype};
    assert_eq!(BODY_OUTPUT_VERSION, 3, "this test narrates the 2 → 3 break");

    // Model the v2-era stored body as one the v3 generator provably does
    // not produce (the stream break moved every generated value).
    let current = generate(7, Archetype::OceanWorld);
    let mut v2_body = current.clone();
    v2_body.radius -= 12_345.0;
    v2_body.mu = v2_body.fluid_medium.gravity * v2_body.radius * v2_body.radius;

    // Snapshot tier: loads unaffected (derive bypassed), wins verbatim,
    // named version-pin drift line.
    let snap = SavedBodyRecord::Snapshot {
        id: current.id.clone(),
        output_version: 2,
        digest: digest_hex(&v2_body),
        body: Box::new(v2_body.clone()),
    };
    let mut loaded = vec![current.clone()];
    let drift = apply_body_records(std::slice::from_ref(&snap), &mut loaded).unwrap();
    assert_eq!(loaded[0], v2_body, "the v2 snapshot wins verbatim");
    assert_eq!(drift.len(), 1);
    assert!(drift[0].contains("pins output version"), "{}", drift[0]);

    // Digest tier: the v2 digest cannot match the v3 regeneration — the
    // expected reroll, and the regenerated (v3) body is kept.
    let dig = SavedBodyRecord::Digest {
        id: current.id.clone(),
        output_version: 2,
        digest: digest_hex(&v2_body),
    };
    let mut loaded = vec![current.clone()];
    let drift = apply_body_records(&[dig], &mut loaded).unwrap();
    assert!(drift[0].contains("expected reroll"), "{}", drift[0]);
    assert_eq!(loaded[0], current, "regeneration at old values is retired");
}

/// WI 891 resume reconciliation: a loaded snapshot pin replaces its fresh
/// same-id record verbatim (the recorded output version survives the next
/// save), digest records rebuild fresh, and records for absent bodies drop.
#[test]
fn reconcile_preserves_pins_and_refreshes_digests() {
    use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
    use crate::bodygen::{generate, Archetype};
    let root = BodyAsset::earthlike();
    let visited = generate(42, Archetype::RockyPlanet);
    let snapshot_ids: BTreeSet<String> = std::iter::once(root.id.clone()).collect();
    let fresh = body_records(&[root.clone(), visited.clone()], &snapshot_ids);

    let mut old_root = root.clone();
    old_root.radius += 1000.0;
    let saved = vec![
        SavedBodyRecord::Snapshot {
            id: root.id.clone(),
            output_version: BODY_OUTPUT_VERSION + 1,
            digest: digest_hex(&old_root),
            body: Box::new(old_root),
        },
        SavedBodyRecord::Digest {
            id: visited.id.clone(),
            output_version: BODY_OUTPUT_VERSION + 1,
            digest: "0".repeat(16),
        },
        SavedBodyRecord::Digest {
            id: "gone".into(),
            output_version: BODY_OUTPUT_VERSION,
            digest: "0".repeat(16),
        },
    ];
    let out = reconcile_body_records(fresh.clone(), &saved);
    assert_eq!(out.len(), 2, "absent-body record dropped");
    assert_eq!(out[0], saved[0], "snapshot pin preserved verbatim");
    assert_eq!(out[1], fresh[1], "digest record rebuilt fresh");
}

/// The drift report names every change class and stays silent on an
/// identical identity. Rationale is deliberately not compared.
#[test]
fn drift_report_names_every_change_class() {
    let rec = identity(
        &[("core", "1"), ("gone", "2")],
        &[("eff", 2.0), ("old", 1.0)],
    );
    let mut cur = identity(
        &[("core", "3"), ("new", "1")],
        &[("eff", 5.0), ("add", 4.0)],
    );
    cur.scenario_version = Some("2".into());

    assert!(drift_report(&rec, &rec).is_empty(), "identical is silent");

    let report = drift_report(&rec, &cur);
    let text = report.join("\n");
    assert!(text.contains("scenario `s` version 1 -> 2"), "{text}");
    assert!(text.contains("pack `core` version 1 -> 3"), "{text}");
    assert!(
        text.contains("pack `gone` (version 2) no longer composed"),
        "{text}"
    );
    assert!(
        text.contains("pack `new` (version 1) newly composed"),
        "{text}"
    );
    assert!(text.contains("setting `eff` factor 2 -> 5"), "{text}");
    assert!(text.contains("setting `old` (factor 1) removed"), "{text}");
    assert!(text.contains("setting `add` (factor 4) added"), "{text}");
    assert_eq!(report.len(), 7, "nothing else: {text}");
}
