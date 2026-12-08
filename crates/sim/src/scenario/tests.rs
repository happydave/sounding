use super::*;
use crate::voxel::{Device, Material, Voxel};
use glam::IVec3;
use std::sync::atomic::{AtomicU32, Ordering};

/// A unique scratch root with `content/` + `saves/` subtrees.
fn scratch_roots(tag: &str) -> ScenarioRoots {
    static N: AtomicU32 = AtomicU32::new(0);
    let n = N.fetch_add(1, Ordering::Relaxed);
    let base = std::env::temp_dir().join(format!("snd-scn-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    ScenarioRoots {
        content: base.join("content"),
        saves: base.join("saves"),
    }
}

fn write_doc(dir: &Path, id: &str, text: &str) {
    std::fs::create_dir_all(dir).unwrap();
    std::fs::write(dir.join(format!("{id}.ron")), text).unwrap();
}

/// A minimal engine+tank pack: abstract base, concrete engine, tank.
fn pack_text() -> &'static str {
    r#"#![enable(implicit_some)]
        (format: 2, id: "p", version: "1", records: [
            Device(( id: "eb", abstract: true, class: Engine, exhaust_velocity: 3000.0 )),
            Device(( id: "e", parent: "eb", density: 3000.0, max_mass_flow: 2.0 )),
            Device(( id: "t", class: Tank, density: 500.0, capacity: 800.0 )),
        ])"#
}

/// A flyable-ish blueprint: one voxel, an engine and a tank device.
fn blueprint() -> VoxelCraft {
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::COMPOSITE,
    });
    craft.devices.push(Device::structural(
        IVec3::new(0, 1, 0),
        10.0,
        crate::voxel::DeviceKind::Engine,
    ));
    craft.devices.push(Device::structural(
        IVec3::new(0, 2, 0),
        10.0,
        crate::voxel::DeviceKind::Tank,
    ));
    craft
}

/// Writes the standard fixture into `roots` and returns the scenario path.
fn standard_fixture(roots: &ScenarioRoots, scenario_body: &str) -> PathBuf {
    write_doc(&roots.content.join("packs"), "p", pack_text());
    let bp_dir = roots.content.join("blueprints");
    std::fs::create_dir_all(&bp_dir).unwrap();
    library::save_blueprint(&bp_dir, "bp", &blueprint()).unwrap();
    let dir = roots.content.join("scenarios");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("s.ron");
    std::fs::write(&path, scenario_body).unwrap();
    path
}

fn base_scenario(extra: &str) -> String {
    format!(
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "bp", placement: Pad,
                        bindings: {{ Engine: "e", Tank: "t" }}), {extra})"#
    )
}

#[test]
fn happy_path_loads_composes_and_validates() {
    let roots = scratch_roots("happy");
    let path = standard_fixture(&roots, &base_scenario(""));
    let s = load_scenario(&path, &roots).unwrap();
    assert_eq!(s.id, "s");
    assert_eq!(s.root_asset.id, BodyAsset::earthlike().id);
    assert_eq!(s.bindings[&DeviceClass::Engine], "e");
    // Catalog resolved: the concrete engine inherited the base's value.
    match &s.catalog.get("e").unwrap().record {
        Record::Device(d) => match d.spec {
            DeviceSpec::Engine {
                exhaust_velocity, ..
            } => assert_eq!(exhaust_velocity, 3000.0),
            _ => panic!("engine record expected"),
        },
        _ => panic!("device record expected"),
    }
}

/// WI 891 scenarios B1/B3 at the load seam: a resumed load substitutes a
/// pinned snapshot before compile — the scenario's root asset IS the
/// snapshot (derive bypassed) — with the version pin named as drift; a
/// tampered snapshot is a typed error, not a fallback.
#[test]
fn resumed_load_pins_snapshots_and_names_drift() {
    use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
    use crate::world_save::{BodyRecordError, SavedBodyRecord};
    let roots = scratch_roots("resume-bodies");
    let path = standard_fixture(&roots, &base_scenario(""));

    let mut pinned = BodyAsset::earthlike();
    pinned.radius += 500.0;
    let records = vec![SavedBodyRecord::Snapshot {
        id: pinned.id.clone(),
        output_version: BODY_OUTPUT_VERSION + 1,
        digest: digest_hex(&pinned),
        body: Box::new(pinned.clone()),
    }];
    let (s, drift) = load_scenario_resumed(&path, &roots, &records).unwrap();
    assert_eq!(s.root_asset, pinned, "snapshot pinned in, derive bypassed");
    assert_eq!(s.assets, vec![pinned.clone()]);
    assert_eq!(drift.len(), 1);
    assert!(drift[0].contains("pins output version"), "{}", drift[0]);

    let bad = vec![SavedBodyRecord::Snapshot {
        id: pinned.id.clone(),
        output_version: BODY_OUTPUT_VERSION,
        digest: "0".repeat(16),
        body: Box::new(pinned.clone()),
    }];
    match load_scenario_resumed(&path, &roots, &bad) {
        Err(ScenarioError::BodyRecord(BodyRecordError::SnapshotIntegrity { id })) => {
            assert_eq!(id, pinned.id)
        }
        other => panic!("expected SnapshotIntegrity, got {other:?}"),
    }
}

/// WI 891 production default (plan Phase B): the spawn's per-body records
/// snapshot the root/central body; a plain (non-resumed) load carries the
/// world's assets for the builder.
#[test]
fn spawn_records_default_to_a_root_snapshot() {
    let roots = scratch_roots("spawn-records");
    let path = standard_fixture(&roots, &base_scenario(""));
    let s = load_scenario(&path, &roots).unwrap();
    assert_eq!(s.assets, vec![s.root_asset.clone()]);
    let spawn = crate::director::ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.bodies.len(), 1);
    assert!(matches!(
        &spawn.bodies[0],
        crate::world_save::SavedBodyRecord::Snapshot { id, .. } if *id == s.root_asset.id
    ));
}

#[test]
fn missing_pack_is_named() {
    let roots = scratch_roots("missing-pack");
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["nope"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );
    match load_scenario(&path, &roots) {
        Err(ScenarioError::MissingDocument { kind: "pack", id }) => assert_eq!(id, "nope"),
        other => panic!("expected MissingDocument(pack), got {other:?}"),
    }
}

#[test]
fn missing_blueprint_is_named() {
    let roots = scratch_roots("missing-bp");
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "ghost", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );
    match load_scenario(&path, &roots) {
        Err(ScenarioError::MissingBlueprint { slug }) => assert_eq!(slug, "ghost"),
        other => panic!("expected MissingBlueprint, got {other:?}"),
    }
}

#[test]
fn unknown_system_slug_is_named() {
    let roots = scratch_roots("missing-sys");
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: System("nowhere"), packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );
    match load_scenario(&path, &roots) {
        Err(ScenarioError::UnknownSystem { slug }) => assert_eq!(slug, "nowhere"),
        other => panic!("expected UnknownSystem, got {other:?}"),
    }
}

#[test]
fn saved_system_world_compiles_from_the_libraries() {
    let roots = scratch_roots("system-world");
    // A saved body + a saved single-body system referencing it by asset id.
    let mut body = BodyAsset::earthlike();
    body.name = "Mun".to_string();
    body.id = "mun".to_string();
    crate::body_library::save_body(&roots.saves.join("bodies"), &body).unwrap();
    let sys = System::single_body("home", "Home", "mun");
    crate::system_library::save_system(&roots.saves.join("systems"), &sys).unwrap();
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: System("home"), packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );
    let s = load_scenario(&path, &roots).unwrap();
    assert_eq!(s.root_asset.id, "mun");
}

/// WI 944 §C (star-less fallback identity): a primary-less world — the
/// `Earthlike` arm — compiles with **zero** views through the placed
/// seam, the spawn medium equals the intrinsic root medium exactly, and
/// the compiled universe is field-for-field bit-equal to a direct
/// `System::compile` of the same system.
#[test]
fn star_less_scenario_is_bit_identical_with_zero_views() {
    let roots = scratch_roots("star-less-identity");
    let path = standard_fixture(&roots, &base_scenario(""));
    let s = load_scenario(&path, &roots).unwrap();
    assert!(s.views.is_empty());
    assert_eq!(s.root_frame, crate::frame::FrameId::CENTRAL_BODY);
    // The seam falls back to the intrinsic medium — and the spawn medium
    // flows through it, bit-equal to the historical value.
    let spawn = crate::director::ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.medium, s.root_asset.fluid_medium());
    assert_eq!(
        s.effective_medium(s.root_frame, &s.root_asset),
        s.root_asset.fluid_medium()
    );
    // Universe bit-equality against today's direct compile.
    let direct = System::single_body(EARTHLIKE_SLUG, "Earthlike", "earthlike")
        .compile(&[BodyAsset::earthlike()])
        .unwrap();
    let (a, b) = (
        s.universe
            .body(crate::frame::FrameId::CENTRAL_BODY)
            .unwrap(),
        direct.body(crate::frame::FrameId::CENTRAL_BODY).unwrap(),
    );
    assert_eq!(a.mu.to_bits(), b.mu.to_bits());
    assert_eq!(a.radius.to_bits(), b.radius.to_bits());
    assert_eq!(a.soi_radius.to_bits(), b.soi_radius.to_bits());
    assert_eq!(a.parent, b.parent);
}

/// WI 944 §C (consumer switch + biome base): a star-bearing system world
/// yields placed views through the scenario load; the seam returns the
/// placed (here: boiled) medium for the placed body while the world-save
/// per-body records built from the same scenario still digest the
/// **intrinsic** assets; and `BodyClimate` reports the placed base
/// temperature / sea level via the placed path, the intrinsic ones via
/// the intrinsic path.
#[test]
fn star_bearing_world_switches_consumers_but_saves_intrinsic() {
    use crate::body_digest::digest_hex;
    use crate::frame::FrameId;
    use crate::orbit::Orbit;
    use crate::system::{StellarCompanion, StellarPrimary, SystemBody};
    let roots = scratch_roots("star-bearing");
    // The scenario's pack: devices + a fixed star + a recipe-backed ocean
    // body with unpinned temperature (so placement re-derives it).
    let pack = r#"#![enable(implicit_some)]
        (format: 2, id: "p", version: "1", records: [
            Device(( id: "eb", abstract: true, class: Engine, exhaust_velocity: 3000.0 )),
            Device(( id: "e", parent: "eb", density: 3000.0, max_mass_flow: 2.0 )),
            Device(( id: "t", class: Tank, density: 500.0, capacity: 800.0 )),
            Star(( id: "sunny", name: "Sunny", mass: 1.0, age: 4.6, metallicity: 0.0 )),
            BodyRecipe((
                id: "hotocean",
                name: "Hot Ocean",
                mu: 4.0e14,
                radius: 6.0e6,
                rotation_period: 90000.0,
                atmosphere_surface_pressure: 90000.0,
                nominal_insolation: 1200.0,
                bond_albedo: 0.25,
                greenhouse_delta_t: 30.0,
                mean_molar_mass: 0.029,
                ocean_surface_density: 1020.0,
                ocean_density_gradient: 0.0,
                ocean_temperature: 285.0,
                surface_seed: 5,
            )),
        ])"#;
    // The body library carries the record's resolved intrinsic body
    // (star-placed bodies must be recipe-backed, digest-verified — B5).
    let offline = Catalog::from_ron_str(pack).unwrap();
    let intrinsic = match &offline.get("hotocean").unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        other => panic!("not a recipe: {other:?}"),
    };
    assert!(
        intrinsic.fluid_medium.ocean_surface_density > 0.0,
        "the intrinsic body keeps its liquid ocean"
    );
    crate::body_library::save_body(&roots.saves.join("bodies"), &intrinsic).unwrap();
    // The system: earthlike root (the primary's seat), the ocean body
    // close-in (0.3 AU ⇒ boiled), a dormant companion for coverage.
    let mut sys = System::single_body("home", "Home", "earthlike");
    sys.primary = Some(StellarPrimary {
        star: "sunny".to_string(),
        companions: vec![StellarCompanion {
            star: "sunny".to_string(),
            orbit: Orbit {
                mu: 1.327e20,
                semi_major_axis: 1.0e13,
                eccentricity: 0.4,
                arg_periapsis: 0.0,
                mean_anomaly_at_epoch: 0.0,
                epoch: 0.0,
                sense: 1.0,
            },
        }],
    });
    sys.bodies.push(SystemBody {
        frame: FrameId(1),
        asset_id: "hotocean".to_string(),
        placement: Placement::Orbiting {
            parent: FrameId::CENTRAL_BODY,
            orbit: Orbit {
                mu: 1.327e20,
                semi_major_axis: 4.487936121e10, // 0.3 AU, metres
                eccentricity: 0.0,
                arg_periapsis: 0.0,
                mean_anomaly_at_epoch: 0.0,
                epoch: 0.0,
                sense: 1.0,
            },
        },
    });
    crate::system_library::save_system(&roots.saves.join("systems"), &sys).unwrap();
    write_doc(&roots.content.join("packs"), "p", pack);
    let bp_dir = roots.content.join("blueprints");
    std::fs::create_dir_all(&bp_dir).unwrap();
    library::save_blueprint(&bp_dir, "bp", &blueprint()).unwrap();
    let dir = roots.content.join("scenarios");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("s.ron");
    std::fs::write(
        &path,
        r#"(format: 2, id: "s", name: "S", world: System("home"), packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    )
    .unwrap();

    let s = load_scenario(&path, &roots).unwrap();
    // One view — the placed ocean body; the root has none.
    assert_eq!(s.views.len(), 1);
    assert!(s.view_for(s.root_frame).is_none());
    let view = s.view_for(FrameId(1)).unwrap();
    assert!(view.medium.atmosphere_temperature >= crate::biome::OCEAN_BOIL_THRESHOLD_K);
    assert_eq!(view.medium.ocean_surface_density, 0.0);
    // The seam switches: placed medium for the placed frame, intrinsic
    // for the root.
    let placed_asset = s.assets.iter().find(|a| a.id == "hotocean").unwrap();
    assert_eq!(s.effective_medium(FrameId(1), placed_asset), view.medium);
    assert_eq!(
        s.effective_medium(s.root_frame, &s.root_asset),
        s.root_asset.fluid_medium()
    );
    // Biome base: placed path reports the placed temperature and no sea
    // level; the intrinsic path reports the intrinsic ones.
    let placed_climate = crate::biome::BodyClimate::from_parts(placed_asset, &view.medium);
    assert_eq!(placed_climate.sea_level, None);
    assert_eq!(
        placed_climate.base_temperature,
        view.medium.atmosphere_temperature
    );
    let intrinsic_climate = crate::biome::BodyClimate::from_asset(placed_asset);
    assert_eq!(intrinsic_climate.sea_level, Some(0.0));
    // World-save per-body records still digest the INTRINSIC assets.
    let spawn = crate::director::ScenarioSpawn::from_scenario(&s);
    for record in &spawn.bodies {
        if let crate::world_save::SavedBodyRecord::Digest { id, digest, .. } = record {
            let asset = s.assets.iter().find(|a| &a.id == id).unwrap();
            assert_eq!(
                digest,
                &digest_hex(asset),
                "record digests intrinsic `{id}`"
            );
        }
    }
}

/// WI 891 edge cases at the system-world seam: a saved record naming a
/// body that is in the *library* but not the *system* is "not in the
/// resolved world" drift (inert, never applied); and two system bodies
/// instancing one asset yield a single `Scenario.assets` entry, so the
/// per-body records a save builds from it stay free of duplicate ids
/// (a duplicate id in a save is malformed and would block resume).
#[test]
fn system_world_records_apply_to_world_assets_only_and_shared_assets_dedupe() {
    use crate::body_digest::{digest_hex, BODY_OUTPUT_VERSION};
    use crate::frame::FrameId;
    use crate::orbit::Orbit;
    use crate::system::SystemBody;
    use crate::world_save::SavedBodyRecord;
    let roots = scratch_roots("system-world-records");
    let mut mun = BodyAsset::earthlike();
    mun.name = "Mun".to_string();
    mun.id = "mun".to_string();
    crate::body_library::save_body(&roots.saves.join("bodies"), &mun).unwrap();
    // A second library body the system does NOT reference.
    let mut far = BodyAsset::earthlike();
    far.name = "Far".to_string();
    far.id = "far".to_string();
    crate::body_library::save_body(&roots.saves.join("bodies"), &far).unwrap();
    // Two system bodies instancing the same asset (compile allows this).
    let mut sys = System::single_body("home", "Home", "mun");
    sys.bodies.push(SystemBody {
        frame: FrameId(FrameId::CENTRAL_BODY.0 + 1),
        asset_id: "mun".to_string(),
        placement: Placement::Orbiting {
            parent: FrameId::CENTRAL_BODY,
            orbit: Orbit {
                mu: mun.mu,
                semi_major_axis: 1.0e9,
                eccentricity: 0.0,
                arg_periapsis: 0.0,
                mean_anomaly_at_epoch: 0.0,
                epoch: 0.0,
                sense: 1.0,
            },
        },
    });
    crate::system_library::save_system(&roots.saves.join("systems"), &sys).unwrap();
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: System("home"), packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );

    // A record for the unreferenced library body: named as not-in-world
    // drift, never applied to the library asset.
    let records = vec![SavedBodyRecord::Digest {
        id: "far".to_string(),
        output_version: BODY_OUTPUT_VERSION,
        digest: digest_hex(&far),
    }];
    let (s, drift) = load_scenario_resumed(&path, &roots, &records).unwrap();
    assert_eq!(drift.len(), 1);
    assert!(
        drift[0].contains("far") && drift[0].contains("not in the resolved world"),
        "{}",
        drift[0]
    );
    // Shared asset dedupes: one entry, so a save built from it has no
    // duplicate record ids.
    assert_eq!(s.assets, vec![mun]);
    let spawn = crate::director::ScenarioSpawn::from_scenario(&s);
    assert_eq!(spawn.bodies.len(), 1);
}

#[test]
fn binding_errors_are_specific() {
    let roots = scratch_roots("bindings");
    // Unknown record.
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "ghost", Tank: "t" }))"#,
    );
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::BindingUnknown {
            class: DeviceClass::Engine,
            ..
        })
    ));
    // Abstract base is not content.
    std::fs::write(&path, base_scenario("").replace("\"e\"", "\"eb\"")).unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::BindingUnknown {
            class: DeviceClass::Engine,
            ..
        })
    ));
    // Wrong class.
    std::fs::write(
        &path,
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "t", Tank: "t" }))"#,
    )
    .unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::BindingWrongClass {
            class: DeviceClass::Engine,
            ..
        })
    ));
    // Blueprint has engines but no Engine binding.
    std::fs::write(
        &path,
        r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Tank: "t" }))"#,
    )
    .unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::BindingMissing {
            class: DeviceClass::Engine
        })
    ));
}

#[test]
fn loading_is_deterministic_and_list_order_is_not_semantic() {
    let roots = scratch_roots("determinism");
    // A second, independent pack so the packs list has an order to permute.
    write_doc(
        &roots.content.join("packs"),
        "q",
        r#"(format: 2, id: "q", version: "1", records: [
                Resource(( id: "ore", tradable: Some(true) )),
            ])"#,
    );
    let scenario = |packs: &str| {
        format!(
            r#"(format: 2, id: "s", name: "S", world: Earthlike, packs: {packs},
                    start: (blueprint: "bp", placement: Pad,
                            bindings: {{ Engine: "e", Tank: "t" }}))"#
        )
    };
    let path = standard_fixture(&roots, &scenario(r#"["p", "q"]"#));
    let payload = |roots: &ScenarioRoots, path: &Path| {
        let s = load_scenario(path, roots).unwrap();
        serde_json::to_string(&crate::director::ScenarioSpawn::from_scenario(&s)).unwrap()
    };
    // Same document loaded twice → identical resolved payload.
    let a = payload(&roots, &path);
    let b = payload(&roots, &path);
    assert_eq!(a, b);
    // Permuted pack list → identical payload (composition order comes from
    // the ladder, never the input list).
    std::fs::write(&path, scenario(r#"["q", "p"]"#)).unwrap();
    let c = payload(&roots, &path);
    assert_eq!(a, c);
}

#[test]
fn missions_resolve_and_validate_at_load() {
    let roots = scratch_roots("missions");
    // Unresolved reference: no such mission document.
    let path = standard_fixture(&roots, &base_scenario(r#"missions: ["reach-orbit"],"#));
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::MissingDocument {
            kind: "mission",
            ..
        })
    ));
    // A real mission resolves and rides the loaded scenario.
    write_doc(
        &roots.content.join("missions"),
        "reach-orbit",
        r#"(format: 2, id: "reach-orbit", name: "Reach 100 m",
                objective: AltitudeAbove(100.0), effects: [Lore("done")])"#,
    );
    let s = load_scenario(&path, &roots).unwrap();
    assert_eq!(s.missions.len(), 1);
    assert_eq!(s.missions[0].name, "Reach 100 m");
    // Duplicate listing is loud.
    std::fs::write(
        &path,
        base_scenario(r#"missions: ["reach-orbit", "reach-orbit"],"#),
    )
    .unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::DuplicateMission { .. })
    ));
    // A vacuous objective is a named mission error.
    write_doc(
        &roots.content.join("missions"),
        "vacuous",
        r#"(format: 2, id: "vacuous", name: "V", objective: Any([]))"#,
    );
    std::fs::write(&path, base_scenario(r#"missions: ["vacuous"],"#)).unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::Mission {
            error: crate::mission::MissionError::VacuousObjective,
            ..
        })
    ));
    // An AfterMission offer must name a mission of this scenario.
    write_doc(
        &roots.content.join("missions"),
        "later",
        r#"(format: 2, id: "later", name: "L", offer: AfterMission("ghost"),
                objective: Airborne)"#,
    );
    std::fs::write(&path, base_scenario(r#"missions: ["later"],"#)).unwrap();
    match load_scenario(&path, &roots) {
        Err(ScenarioError::UnknownMissionRef { mission, after }) => {
            assert_eq!((mission.as_str(), after.as_str()), ("later", "ghost"));
        }
        other => panic!("expected UnknownMissionRef, got {other:?}"),
    }
    // Internal id must match the referenced file stem.
    write_doc(
        &roots.content.join("missions"),
        "stem",
        r#"(format: 2, id: "not-stem", name: "S", objective: Airborne)"#,
    );
    std::fs::write(&path, base_scenario(r#"missions: ["stem"],"#)).unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::IdMismatch { .. })
    ));
}

#[test]
fn local_phase_override_set_is_reserved() {
    let roots = scratch_roots("local-phase");
    write_doc(
        &roots.content.join("overrides"),
        "house",
        r#"(format: 2, id: "house", phase: Local, overrides: [])"#,
    );
    let path = standard_fixture(&roots, &base_scenario(r#"overrides: ["house"],"#));
    match load_scenario(&path, &roots) {
        Err(ScenarioError::LocalPhaseReserved { set }) => assert_eq!(set, "house"),
        other => panic!("expected LocalPhaseReserved, got {other:?}"),
    }
}

#[test]
fn id_must_match_file_stem() {
    let roots = scratch_roots("stem");
    let path = standard_fixture(
        &roots,
        r#"(format: 2, id: "not-s", name: "S", world: Earthlike, packs: ["p"],
                start: (blueprint: "bp", placement: Pad, bindings: { Engine: "e", Tank: "t" }))"#,
    );
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::IdMismatch { .. })
    ));
}

#[test]
fn unknown_fields_and_bad_format_fail_loudly() {
    let roots = scratch_roots("strict");
    let path = standard_fixture(&roots, &base_scenario(r#"surprise: 1,"#));
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::Parse(_))
    ));
    std::fs::write(&path, base_scenario("").replace("format: 2", "format: 99")).unwrap();
    assert!(matches!(
        load_scenario(&path, &roots),
        Err(ScenarioError::Format { found: 99 })
    ));
}
