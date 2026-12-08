use super::*;
use crate::fluid::{FluidMedium, FluidSample, MediumKind};
use crate::voxel::{Material, Thermal, Voxel};

const AMBIENT: f64 = 300.0;

/// A dense atmospheric sample (for harsh-heating tests).
fn dense_air() -> FluidSample {
    FluidMedium::EARTHLIKE.sample_altitude(0.0)
}
fn vacuum() -> FluidSample {
    FluidSample {
        density: 0.0,
        pressure: 0.0,
        medium: MediumKind::Vacuum,
        temperature: 250.0,
    }
}

/// A solid box of voxels of one material spanning the half-open ranges.
fn box_craft(nx: i32, ny: i32, nz: i32, cell: f64, material: Material) -> VoxelCraft {
    let mut c = VoxelCraft::new(cell);
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material,
                });
            }
        }
    }
    c
}

fn alu() -> Material {
    Material::ALUMINIUM
}

// I1: no heating in vacuum or at rest.
#[test]
fn vacuum_and_rest_do_not_heat() {
    let craft = box_craft(2, 2, 2, 1.0, alu());
    // Vacuum, moving fast: no medium → no convection.
    let mut s1 = ThermalState::new(&craft, AMBIENT);
    for _ in 0..100 {
        s1.step(
            &craft,
            &vacuum(),
            DVec3::new(8000.0, 0.0, 0.0),
            DQuat::IDENTITY,
            AMBIENT,
            0.1,
        );
    }
    assert!(
        s1.max_skin_temp() <= AMBIENT + 1e-6,
        "vacuum heated: {}",
        s1.max_skin_temp()
    );

    // Dense medium, at rest: no relative speed → no convection.
    let mut s2 = ThermalState::new(&craft, AMBIENT);
    for _ in 0..100 {
        s2.step(
            &craft,
            &dense_air(),
            DVec3::ZERO,
            DQuat::IDENTITY,
            AMBIENT,
            0.1,
        );
    }
    assert!(
        s2.max_skin_temp() <= AMBIENT + 1e-6,
        "rest heated: {}",
        s2.max_skin_temp()
    );
}

// WI 875: the at-rest quench floor is the medium's own surface-ambient
// temperature. Moving the earthlike anchor 250 K → ISA sea-level (288.15 K)
// raises this floor by ~38 K — measured here and accepted: it is a correct
// ~15 °C surface ambient, is negligible against re-entry recovery
// temperatures (the kinetic `v²/(2·c_p)` head at entry speed dwarfs it), and
// sits far below any material maximum, so no voxel-failure behaviour changes.
#[test]
fn rest_quench_floor_is_the_medium_surface_ambient() {
    let craft = box_craft(2, 2, 2, 1.0, alu());
    let medium = dense_air(); // EARTHLIKE at the surface
    let floor = medium.temperature;
    // The floor is the ISA anchor now, and strictly above the old 250 K magic.
    assert!((floor - crate::fluid::ISA_SEA_LEVEL_TEMPERATURE).abs() < 1e-9);
    assert!(
        floor > 250.0,
        "WI 875 raised the rest floor above 250 K: {floor}"
    );

    // The floor is a **fixed point**: a craft already at the medium
    // temperature, at rest, with the radiative sink also at the medium
    // temperature, has zero convective and radiative gradient — it neither
    // heats nor cools, so the steady state is exactly the medium ambient.
    let mut at_floor = ThermalState::new(&craft, floor);
    for _ in 0..200 {
        at_floor.step(&craft, &medium, DVec3::ZERO, DQuat::IDENTITY, floor, 1.0);
    }
    assert!(
        (at_floor.max_skin_temp() - floor).abs() < 1e-6,
        "the medium ambient is a rest fixed point, got {}",
        at_floor.max_skin_temp()
    );

    // And it is an *attracting* floor: a hotter craft at rest only cools, and
    // never overshoots below the medium ambient.
    let mut hot = ThermalState::new(&craft, 500.0);
    let start = hot.max_skin_temp();
    for _ in 0..200 {
        hot.step(&craft, &medium, DVec3::ZERO, DQuat::IDENTITY, floor, 1.0);
    }
    let cooled = hot.max_skin_temp();
    assert!(
        cooled < start && cooled >= floor - 1e-6,
        "at rest a hot craft cools toward the floor {floor} without overshoot: {start} → {cooled}"
    );
}

// Heating rises with density and speed.
#[test]
fn faster_denser_descent_is_hotter() {
    let craft = box_craft(2, 2, 2, 1.0, alu());
    let run = |density: f64, speed: f64| {
        let sample = FluidSample {
            density,
            pressure: 0.0,
            medium: MediumKind::Atmosphere,
            temperature: 250.0,
        };
        let mut st = ThermalState::new(&craft, AMBIENT);
        for _ in 0..50 {
            st.step(
                &craft,
                &sample,
                DVec3::new(speed, 0.0, 0.0),
                DQuat::IDENTITY,
                AMBIENT,
                0.05,
            );
        }
        st.max_skin_temp()
    };
    let hot = run(1.2, 3000.0);
    let mild = run(0.3, 1500.0);
    assert!(hot > mild, "expected hotter: hot={hot} mild={mild}");
    assert!(
        hot > AMBIENT,
        "harsh profile should heat above ambient: {hot}"
    );
}

// T1: blunt orientation stays cooler than a slender one, and windward beats leeward.
#[test]
fn blunt_orientation_survives_where_slender_does_not() {
    // A 4×4×1 plate: blunt face is the 4×4 (flow along z); slender edge is 4×1 (flow along x).
    let plate = box_craft(4, 4, 1, 1.0, Material::TITANIUM);
    let sample = FluidSample {
        density: 1.0,
        pressure: 0.0,
        medium: MediumKind::Atmosphere,
        temperature: 250.0,
    };
    let run = |vel: DVec3| {
        let mut st = ThermalState::new(&plate, AMBIENT);
        for _ in 0..200 {
            st.step(&plate, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
        }
        st
    };
    let blunt = run(DVec3::new(0.0, 0.0, 4000.0)); // flow on the broad face
    let slender = run(DVec3::new(4000.0, 0.0, 0.0)); // flow on the thin edge
    assert!(
        blunt.max_skin_temp() < slender.max_skin_temp(),
        "blunt should be cooler: blunt={} slender={}",
        blunt.max_skin_temp(),
        slender.max_skin_temp()
    );

    // Windward beats leeward along the slender flow (+x): the leading face is +x,
    // so the x=3 voxels are windward and the x=0 voxels trail.
    let front = slender.skin(IVec3::new(3, 0, 0)).unwrap();
    let back = slender.skin(IVec3::new(0, 0, 0)).unwrap();
    assert!(
        front > back,
        "windward should beat leeward: front={front} back={back}"
    );
}

// I2 + warp-safety: an idle hot craft relaxes toward the environment, stays finite.
#[test]
fn idle_relaxes_toward_environment() {
    let craft = box_craft(2, 2, 2, 1.0, alu());
    let mut st = ThermalState::new(&craft, 1200.0); // start hot
    let env = 300.0;
    let before = st.max_skin_temp();
    for _ in 0..2000 {
        // No velocity, vacuum: only radiation + conduction → relax toward env.
        st.step(&craft, &vacuum(), DVec3::ZERO, DQuat::IDENTITY, env, 1.0);
    }
    let after = st.max_skin_temp();
    assert!(after < before, "should cool: before={before} after={after}");
    assert!(after >= env - 1.0, "should not undershoot env: {after}");
    assert!(after.is_finite());
}

// I2: a single very large/harsh step stays finite and bounded.
#[test]
fn temperatures_stay_finite_under_harsh_step() {
    let craft = box_craft(3, 3, 3, 0.1, alu()); // small build, low heat capacity
    let mut st = ThermalState::new(&craft, AMBIENT);
    st.step(
        &craft,
        &dense_air(),
        DVec3::new(12000.0, 0.0, 0.0),
        DQuat::IDENTITY,
        AMBIENT,
        10.0,
    );
    let m = st.max_skin_temp();
    assert!(m.is_finite() && m <= TEMP_CEILING, "unbounded: {m}");
    assert!(m > AMBIENT, "should have heated: {m}");
}

// I5: an over-temperature voxel fails and re-partitions via existing breakage.
#[test]
fn over_temperature_voxel_fails_into_breakage() {
    // A 1×1×3 bar; the middle voxel (z=1) is the structural bridge.
    let bar = box_craft(1, 1, 3, 1.0, alu());
    let mut st = ThermalState::new(&bar, AMBIENT);
    // Drive the middle voxel's skin past aluminium's max temperature directly.
    st.temps.get_mut(&IVec3::new(0, 0, 1)).unwrap().skin = Thermal::ALUMINIUM.max_temp + 50.0;
    let failed = st.failed_cells(&bar);
    assert_eq!(failed, vec![IVec3::new(0, 0, 1)], "the bridge voxel failed");
    // Removing the bridge disconnects the bar into two fragments.
    let fragments = sever_failed(&bar, &failed);
    assert_eq!(fragments.len(), 2, "bridge removal splits the bar");
    let total: usize = fragments.iter().map(|f| f.voxels.len()).sum();
    assert_eq!(total, 2, "two end voxels survive");
}

// The heating dynamics actually reach failure on a low-max material.
#[test]
fn harsh_heating_drives_a_voxel_to_failure() {
    let craft = box_craft(2, 2, 2, 0.2, alu()); // alu max_temp 900 K
    let sample = FluidSample {
        density: 2.0,
        pressure: 0.0,
        medium: MediumKind::Atmosphere,
        temperature: 250.0,
    };
    let mut st = ThermalState::new(&craft, AMBIENT);
    let mut failed = Vec::new();
    for _ in 0..400 {
        st.step(
            &craft,
            &sample,
            DVec3::new(6000.0, 0.0, 0.0),
            DQuat::IDENTITY,
            AMBIENT,
            0.05,
        );
        failed = st.failed_cells(&craft);
        if !failed.is_empty() {
            break;
        }
    }
    assert!(
        !failed.is_empty(),
        "harsh heating should fail a voxel; max={}",
        st.max_skin_temp()
    );
}

// --- WI 692: physical skin depth ---

#[test]
fn skin_depth_is_physical_and_thinner_for_poor_conductors() {
    let cell_volume = 1.0;
    // Both nodes keep a positive capacity, and the skin is a smaller share than the
    // core (a surface layer, not the bulk).
    let (alu_skin, alu_core) = skin_core_capacity(2700.0, Thermal::ALUMINIUM, 6.0, cell_volume);
    let (comp_skin, comp_core) = skin_core_capacity(1600.0, Thermal::COMPOSITE, 6.0, cell_volume);
    for c in [alu_skin, alu_core, comp_skin, comp_core] {
        assert!(c > 0.0, "capacities are strictly positive");
    }
    // The good conductor (aluminium) gets a *deeper* skin than the poor one
    // (composite) — the physical reason a poor conductor's surface runs hotter.
    let alu_frac = alu_skin / (alu_skin + alu_core);
    let comp_frac = comp_skin / (comp_skin + comp_core);
    assert!(
        alu_frac > comp_frac,
        "aluminium skin deeper than composite: {alu_frac} vs {comp_frac}"
    );
    // An interior (unexposed) voxel still keeps a positive, floored skin capacity.
    let (interior_skin, interior_core) =
        skin_core_capacity(2700.0, Thermal::ALUMINIUM, 0.0, cell_volume);
    assert!(interior_skin > 0.0 && interior_core > 0.0);
}

// --- WI 688: ablation ---

fn atmosphere(density: f64) -> FluidSample {
    FluidSample {
        density,
        pressure: 0.0,
        medium: MediumKind::Atmosphere,
        temperature: 250.0,
    }
}

// The headline: an ablative shield survives a re-entry that destroys bare metal.
#[test]
fn ablative_shield_survives_where_bare_material_fails() {
    let sample = atmosphere(1.5);
    let vel = DVec3::new(4000.0, 0.0, 0.0);

    let bare = box_craft(2, 2, 2, 0.2, Material::ALUMINIUM); // max 900 K
    let shield = box_craft(2, 2, 2, 0.2, Material::ABLATOR); // ablates at 1300 K
    let mut sb = ThermalState::new(&bare, AMBIENT);
    let mut ss = ThermalState::new(&shield, AMBIENT);

    let mut bare_failed = false;
    for _ in 0..150 {
        sb.step(&bare, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
        ss.step(&shield, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
        if !sb.failed_cells(&bare).is_empty() {
            bare_failed = true;
        }
    }
    assert!(bare_failed, "bare aluminium should fail under the load");
    assert!(
        ss.failed_cells(&shield).is_empty(),
        "ablative shield should survive: max_skin={}",
        ss.max_skin_temp()
    );
    // It survived by ablating: some — but not all — ablator was consumed.
    let frac = ss.ablator_fraction_remaining(&shield).unwrap();
    assert!(
        frac > 0.0 && frac < 1.0,
        "ablator partially consumed: {frac}"
    );
    // The surface was held below the bare-char failure temperature.
    assert!(ss.max_skin_temp() < Thermal::ABLATOR.max_temp);
}

// Once the ablator is spent, the bare char heats normally and fails.
#[test]
fn ablator_depletes_then_fails() {
    // A small (0.1 m) shield voxel → a small budget → it depletes under a sustained
    // harsh load, after which it exceeds its bare max temperature and fails.
    let mut craft = VoxelCraft::new(0.1);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ABLATOR,
    });
    let sample = atmosphere(3.0);
    let vel = DVec3::new(8000.0, 0.0, 0.0);
    let mut st = ThermalState::new(&craft, AMBIENT);
    let initial = st.ablator_remaining(IVec3::ZERO).unwrap();
    assert!(initial > 0.0);

    let mut failed = false;
    for _ in 0..5000 {
        st.step(&craft, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
        if !st.failed_cells(&craft).is_empty() {
            failed = true;
            break;
        }
    }
    assert_eq!(
        st.ablator_remaining(IVec3::ZERO).unwrap(),
        0.0,
        "the ablator drained to empty"
    );
    assert!(failed, "after depletion the bare char fails");
}

// Passive shielding is just content: a high-max-temp material survives without a consumable.
#[test]
fn passive_shield_survives_mild_profile_without_ablator() {
    let craft = box_craft(2, 2, 2, 1.0, Material::COMPOSITE); // max 3000 K, no ablator
    let mut st = ThermalState::new(&craft, AMBIENT);
    let sample = atmosphere(0.5);
    for _ in 0..200 {
        st.step(
            &craft,
            &sample,
            DVec3::new(2000.0, 0.0, 0.0),
            DQuat::IDENTITY,
            AMBIENT,
            0.05,
        );
    }
    assert!(
        st.failed_cells(&craft).is_empty(),
        "passive composite survives a mild profile"
    );
    assert!(
        st.ablator_fraction_remaining(&craft).is_none(),
        "composite carries no ablator (passive shielding)"
    );
}

// --- WI 694: convective heat exchange with the medium ---

fn liquid(temperature: f64) -> FluidSample {
    FluidSample {
        density: 1025.0,
        pressure: 0.0,
        medium: MediumKind::Liquid,
        temperature,
    }
}

// A hot block dropped in water quenches; the same block in vacuum only radiates.
#[test]
fn hot_block_quenches_in_water_not_in_vacuum() {
    let craft = box_craft(2, 2, 2, 0.5, Material::ALUMINIUM);
    let env = 290.0; // both cases radiate to the same sink; only the medium coupling differs
    let run = |sample: &FluidSample| {
        let mut st = ThermalState::new(&craft, 1500.0); // start hot
        for _ in 0..600 {
            st.step(&craft, sample, DVec3::ZERO, DQuat::IDENTITY, env, 0.1);
            // 60 s at rest
        }
        st.max_skin_temp()
    };
    let in_water = run(&liquid(290.0));
    let in_vacuum = run(&vacuum());
    assert!(
        in_water < in_vacuum,
        "water quenches faster than vacuum: water={in_water} vacuum={in_vacuum}"
    );
    assert!(
        in_water < 600.0,
        "the water-quenched surface cooled well below the 1500 K start: {in_water}"
    );
    assert!(
        in_water >= 289.0,
        "never below the water temperature: {in_water}"
    );
}

// Quenching is faster in dense water than in thin air (the coefficient scales with density).
#[test]
fn quench_faster_in_water_than_air() {
    let craft = box_craft(2, 2, 2, 0.5, Material::ALUMINIUM);
    let env = 290.0;
    let run = |sample: &FluidSample| {
        let mut st = ThermalState::new(&craft, 1500.0);
        for _ in 0..300 {
            st.step(&craft, sample, DVec3::ZERO, DQuat::IDENTITY, env, 0.1);
        }
        st.max_skin_temp()
    };
    let in_water = run(&liquid(290.0));
    let in_air = run(&atmosphere(1.2)); // thin air at 250 K
    assert!(
        in_water < in_air,
        "water cools faster than air: water={in_water} air={in_air}"
    );
}

// --- WI 696: convective heating saturates at the recovery temperature ---

// The soft-spot fix: convection relaxes the skin toward a finite recovery temperature
// instead of injecting unbounded power. The skin never exceeds it, heating slows as it
// approaches, and a part hotter than the flow is cooled toward it.
#[test]
fn convective_heating_saturates_at_recovery_temperature() {
    let craft = box_craft(2, 2, 2, 0.5, Material::COMPOSITE); // high failure temp
    let sample = atmosphere(1.0); // T_static = 250 K
    let vel = DVec3::new(4_000.0, 0.0, 0.0);
    let speed = vel.length();
    // The recovery temperature the flow can heat toward (mirrors the model).
    let t_recovery =
        sample.temperature + RECOVERY_FACTOR * speed * speed / (2.0 * AIR_SPECIFIC_HEAT);

    // Heat hard for a while: the skin climbs toward, but never past, the recovery temp.
    let mut st = ThermalState::new(&craft, AMBIENT);
    for _ in 0..2_000 {
        st.step(&craft, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
    }
    let hot = st.max_skin_temp();
    assert!(hot > AMBIENT, "should have heated: {hot}");
    assert!(
        hot < t_recovery,
        "skin must not exceed the recovery temperature: {hot} vs {t_recovery}"
    );

    // Saturation: one step warms a cold skin more than a skin already near T_recovery.
    let one_step = |start: f64| {
        let mut s = ThermalState::new(&craft, start);
        let before = s.max_skin_temp();
        s.step(&craft, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.01);
        s.max_skin_temp() - before
    };
    let d_cold = one_step(300.0);
    let d_warm = one_step(0.9 * t_recovery);
    assert!(d_cold > 0.0, "a cold skin heats: {d_cold}");
    assert!(
        d_warm < d_cold,
        "heating saturates near recovery: warm Δ {d_warm} < cold Δ {d_cold}"
    );

    // Above the recovery temperature the convective term reverses sign (cools).
    let mut above = ThermalState::new(&craft, t_recovery + 2_000.0);
    let before = above.max_skin_temp();
    above.step(&craft, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.01);
    assert!(
        above.max_skin_temp() < before,
        "a skin above T_recovery cools toward it: {} !< {before}",
        above.max_skin_temp()
    );
}

// --- WI 697: windward shadowing protects a body behind a heat shield ---

// The same body voxel heats far less behind a standoff shield than directly exposed:
// the shield protects by shadowing, not by a calibrated heat scale.
#[test]
fn a_shadowed_body_stays_cooler_than_an_exposed_one() {
    let sample = atmosphere(1.5);
    let vel = DVec3::new(0.0, 0.0, 4_000.0); // flow +Z
    let body = IVec3::new(0, 0, 0);

    let run = |craft: &VoxelCraft| {
        let mut st = ThermalState::new(craft, AMBIENT);
        for _ in 0..150 {
            st.step(craft, &sample, vel, DQuat::IDENTITY, AMBIENT, 0.05);
        }
        st.skin(body).unwrap()
    };

    // Directly exposed.
    let mut exposed = VoxelCraft::new(0.3);
    exposed.voxels.push(Voxel {
        cell: body,
        material: Material::COMPOSITE,
    });
    let t_exposed = run(&exposed);

    // Behind a standoff shield (gap at z=1, shield at z=2) — not adjacent, so no
    // conduction bridges them; only the windward shadow protects the body.
    let mut shielded = VoxelCraft::new(0.3);
    shielded.voxels.push(Voxel {
        cell: body,
        material: Material::COMPOSITE,
    });
    shielded.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 2),
        material: Material::COMPOSITE,
    });
    let t_shielded = run(&shielded);

    assert!(t_exposed > AMBIENT, "the exposed body heats: {t_exposed}");
    assert!(
        t_shielded < t_exposed,
        "the shadowed body stays cooler: shielded {t_shielded} vs exposed {t_exposed}"
    );
}

// --- WI 698: boiling clamp (latent-heat plateau + steam) ---

// A hot block submerged in water boils: the surface is held at the boiling point (it
// does not quench through it in one sub-step) and the vaporised water is reported as
// steam mass. In air and vacuum the clamp is inert (no steam) — AC2.
#[test]
fn boiling_clamp_plateaus_submerged_surface_and_reports_steam() {
    let craft = box_craft(2, 2, 2, 0.5, Material::ALUMINIUM);
    let env = 290.0;

    // Submerged in water: boils — steam produced, surface plateaus at/above boiling.
    let mut water = ThermalState::new(&craft, 1_500.0);
    water.step(
        &craft,
        &liquid(290.0),
        DVec3::ZERO,
        DQuat::IDENTITY,
        env,
        0.1,
    );
    assert!(
        water.steam_mass() > 0.0,
        "boiling produced steam: {}",
        water.steam_mass()
    );
    assert!(
        water.max_skin_temp() >= BOILING_TEMP - 1.0,
        "surface held at/above boiling, not dropped to the ocean instantly: {}",
        water.max_skin_temp()
    );

    // Same hot block in air: the clamp is inert (no steam) — AC2.
    let mut air = ThermalState::new(&craft, 1_500.0);
    air.step(
        &craft,
        &atmosphere(1.2),
        DVec3::ZERO,
        DQuat::IDENTITY,
        env,
        0.1,
    );
    assert_eq!(air.steam_mass(), 0.0, "no boiling in air");

    // And in vacuum.
    let mut vac = ThermalState::new(&craft, 1_500.0);
    vac.step(&craft, &vacuum(), DVec3::ZERO, DQuat::IDENTITY, env, 0.1);
    assert_eq!(vac.steam_mass(), 0.0, "no boiling in vacuum");

    // A submerged block below the boiling point makes no steam (just quenches).
    let mut cool = ThermalState::new(&craft, 320.0); // below BOILING_TEMP
    cool.step(
        &craft,
        &liquid(290.0),
        DVec3::ZERO,
        DQuat::IDENTITY,
        env,
        0.1,
    );
    assert_eq!(
        cool.steam_mass(),
        0.0,
        "a sub-boiling submerged surface makes no steam"
    );
}
