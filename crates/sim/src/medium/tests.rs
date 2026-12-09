use super::*;
use crate::active::ActiveBody;
use bevy_ecs::query::Without;
use bevy_ecs::resource::IsResource;

#[test]
fn wrench_composes_additively() {
    let a = Wrench::from((DVec3::X, DVec3::Y));
    let b = Wrench::from((DVec3::new(0.0, 2.0, 0.0), DVec3::new(0.0, 0.0, 3.0)));
    let mut s = Wrench::ZERO;
    s += a;
    s += b;
    assert_eq!(s, a + b);
    assert_eq!((a + b).force, DVec3::new(1.0, 2.0, 0.0));
    assert_eq!((a + b).torque, DVec3::new(0.0, 1.0, 3.0));
    // Order-independent (additive contributors).
    assert_eq!(a + b, b + a);
}

#[test]
fn a_wedge_cell_displaces_half_a_cube() {
    // WI 831: a fully submerged single-cell craft displaces half as much
    // when shaped as a wedge — the form's volume fraction drives buoyancy.
    use crate::shape::{FillMode, Form, ShapedCell};
    let one_cell = || {
        let mut c = VoxelCraft::new(1.0);
        c.voxels.push(Voxel {
            cell: IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        c
    };
    let full = one_cell();
    let mut wedge = one_cell();
    wedge.set_shape(ShapedCell {
        cell: IVec3::ZERO,
        form: Form::Wedge,
        orientation: 0,
        fill: FillMode::Solid,
    });
    let deep = DVec3::new(0.0, SURFACE_R - 100.0, 0.0); // well below the surface
    let load = |c: &VoxelCraft| {
        let com = c.mass_properties().unwrap().center_of_mass;
        buoyancy_wrench(
            c,
            com,
            deep,
            glam::DQuat::IDENTITY,
            SURFACE_R,
            0.0,
            1_000.0,
            9.81,
            &[],
        )
    };
    let f = load(&full);
    let w = load(&wedge);
    assert!((f.submerged_volume - 1.0).abs() < 1e-9, "full cube: 1 m³");
    assert!(
        (w.submerged_volume - 0.5).abs() < 1e-9,
        "wedge: half a cube ({})",
        w.submerged_volume
    );
    assert!((w.force.length() - 0.5 * f.force.length()).abs() < 1e-6);
}

#[test]
fn an_enclosed_wedge_remainder_displaces_its_fraction() {
    // WI 832: a 3³ hull whose z=0 wall cell is a wedge with its full face
    // outward — the cavity gains the wedge's air remainder. Fully
    // submerged, the craft displaces exactly its 27-cell bounding volume:
    // 25 full walls + the wedge's solid ½ (voxel loop) + cavity 1 + the
    // wedge's air ½ (enclosed loop).
    use crate::medium::enclosed_cells;
    use crate::shape::{rotations, FillMode, Form, ShapedCell};
    use glam::DMat3;
    let mut hull = VoxelCraft::new(1.0);
    for x in 0..3 {
        for y in 0..3 {
            for z in 0..3 {
                if !(x == 1 && y == 1 && z == 1) {
                    hull.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material: Material::ALUMINIUM,
                    });
                }
            }
        }
    }
    let out = rotations()
        .iter()
        .position(|r| r.abs_diff_eq(DMat3::from_diagonal(DVec3::new(-1.0, 1.0, -1.0)), 1e-12))
        .unwrap() as u8;
    hull.set_shape(ShapedCell {
        cell: IVec3::new(1, 1, 0),
        form: Form::Wedge,
        orientation: out,
        fill: FillMode::Solid,
    });
    let enclosed = enclosed_cells(&hull);
    assert!(
        enclosed.contains(&IVec3::new(1, 1, 0)),
        "the wedge cell is an enclosed member"
    );
    let com = hull.mass_properties().unwrap().center_of_mass;
    let deep = DVec3::new(0.0, SURFACE_R - 100.0, 0.0);
    let load = buoyancy_wrench(
        &hull,
        com,
        deep,
        glam::DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        1_000.0,
        9.81,
        &enclosed,
    );
    assert!(
        (load.submerged_volume - 27.0).abs() < 1e-9,
        "solids + cavity + the wedge's remainder = the full 27-cell box, got {}",
        load.submerged_volume
    );
}

#[test]
fn core_active_wrench_is_inert_in_vacuum() {
    // A craft in vacuum, far from any body: only gravity contributes; drag/buoyancy/damping are
    // zero (no medium, nothing submerged), so the core wrench is pure central gravity, no torque.
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let mp = craft.mass_properties().unwrap();
    let body = ActiveBody::from_mass_properties(
        DVec3::new(0.0, CentralBody::EARTHLIKE.radius + 1_000_000.0, 0.0),
        DVec3::ZERO,
        &mp,
    );
    let core = core_active_wrench(
        &craft,
        mp.center_of_mass,
        &body,
        &FluidMedium::EARTHLIKE,
        CentralBody::EARTHLIKE.radius,
        CentralBody::EARTHLIKE.mu,
        1.0,
        1.0,
        &[],
    );
    assert!(core.wrench.force.length() > 0.0, "gravity pulls it down");
    assert!(
        core.wrench.force.dot(body.position.normalize()) < 0.0,
        "gravity is toward the body (−up)"
    );
    assert!(core.wrench.torque.length() < 1e-12, "no torque in vacuum");
    assert_eq!(core.buoyancy.submerged_volume, 0.0, "nothing submerged");
}
use crate::command::FlightControlPlugin;
use crate::fluid::{FluidMedium, MediumKind};
use crate::handoff::{GearState, HandoffPlugin};
use crate::sim::{CentralBody, OrbitPlugin};
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::{DVec2, IVec3};

// Earth-like SI constants for the dive — the shared canonical body (WI 527).
const SURFACE_R: f64 = CentralBody::EARTHLIKE.radius;
const MU: f64 = CentralBody::EARTHLIKE.mu;

fn test_craft() -> VoxelCraft {
    // A 2×2×2 m composite block: ~8 m³, denser than water (sinks).
    let mut c = VoxelCraft::new(1.0);
    for x in 0..2 {
        for y in 0..2 {
            for z in 0..2 {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    c
}

fn earthlike_params() -> DescentParams {
    let craft = test_craft();
    DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: MU,
        surface_radius: SURFACE_R,
        drag_area: max_cross_section(&craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    }
}

// --- I1: one code path, three media ---

#[test]
fn drag_is_zero_in_vacuum_small_in_air_large_in_water() {
    let m = FluidMedium::EARTHLIKE;
    let v = DVec3::new(0.0, -100.0, 0.0);
    let (area, cd) = (4.0, 1.0);
    // True vacuum (ρ exactly 0) → exactly zero drag, one code path.
    let vac = drag_force(&FluidMedium::VACUUM.sample_altitude(0.0), v, area, cd);
    let air = drag_force(&m.sample_altitude(0.0), v, area, cd); // sea-level air
    let water = drag_force(&m.sample_altitude(-10.0), v, area, cd); // 10 m deep
    assert_eq!(vac, DVec3::ZERO, "vacuum drag is zero");
    assert!(air.length() > 0.0);
    // Water is ~840× denser than sea-level air, so drag is far larger.
    assert!(water.length() > 100.0 * air.length());
    // All oppose the velocity (point +y, against the -y motion).
    assert!(air.y > 0.0 && water.y > 0.0);
}

#[test]
fn dynamic_pressure_is_ram_pressure_and_zero_without_flow() {
    let air = FluidMedium::EARTHLIKE.sample_altitude(0.0);
    // At rest: no ram pressure.
    assert_eq!(dynamic_pressure(&air, DVec3::ZERO), 0.0);
    // Vacuum: zero regardless of speed.
    let vac = FluidMedium::VACUUM.sample_altitude(0.0);
    assert_eq!(dynamic_pressure(&vac, DVec3::new(0.0, -2_000.0, 0.0)), 0.0);
    // Sea-level air at 100 m/s: q = ½·1.225·100² = 6125 Pa.
    let q = dynamic_pressure(&air, DVec3::new(0.0, -100.0, 0.0));
    assert!((q - 6_125.0).abs() < 1.0, "q = {q}");
    // Scales with density: water at the same speed is far larger.
    let water = FluidMedium::EARTHLIKE.sample_altitude(-10.0);
    assert!(dynamic_pressure(&water, DVec3::new(0.0, -100.0, 0.0)) > 100.0 * q);
    // Scales with v²: doubling speed quadruples q.
    let q2 = dynamic_pressure(&air, DVec3::new(0.0, -200.0, 0.0));
    assert!((q2 - 4.0 * q).abs() < 1.0);
}

#[test]
fn buoyancy_scales_with_density_one_formula() {
    let up = DVec3::Y;
    let air = buoyancy_force(1.225, 8.0, 9.81, up);
    let water = buoyancy_force(1025.0, 8.0, 9.81, up);
    assert!(water.length() > 100.0 * air.length());
    assert!(air.y > 0.0 && water.y > 0.0, "buoyancy acts up");
    // Vacuum / no displacement → no force.
    assert_eq!(buoyancy_force(0.0, 8.0, 9.81, up), DVec3::ZERO);
    assert_eq!(buoyancy_force(1025.0, 0.0, 9.81, up), DVec3::ZERO);
}

// --- WI 700: water-entry slamming load ---

#[test]
fn entry_slam_fires_only_while_straddling_and_descending() {
    let up = DVec3::Y;
    let down = DVec3::new(0.0, -100.0, 0.0); // descending into the water
    let area = 4.0;
    let rho = 1_025.0;
    let cs = DEFAULT_SLAM_COEFFICIENT;

    // Straddling (half submerged) and descending: a real upward (decelerating) slam.
    let slam = entry_impact_force(rho, down, DVec3::ZERO, up, area, 0.5, cs);
    assert!(slam.y > 0.0, "slam opposes the downward entry: {slam:?}");
    assert!(slam.dot(down) < 0.0, "slam decelerates the entry");

    // No ocean (zero water density) → no slam.
    assert_eq!(
        entry_impact_force(0.0, down, DVec3::ZERO, up, area, 0.5, cs),
        DVec3::ZERO
    );
    // Fully out of the water (fraction 0) and fully submerged (fraction 1) → no slam.
    assert_eq!(
        entry_impact_force(rho, down, DVec3::ZERO, up, area, 0.0, cs),
        DVec3::ZERO
    );
    assert_eq!(
        entry_impact_force(rho, down, DVec3::ZERO, up, area, 1.0, cs),
        DVec3::ZERO
    );
    // Rising out of the water (velocity along +up) → no slam.
    let rising = DVec3::new(0.0, 100.0, 0.0);
    assert_eq!(
        entry_impact_force(rho, rising, DVec3::ZERO, up, area, 0.5, cs),
        DVec3::ZERO
    );
    // Skimming horizontally (no inward closing speed) → no slam.
    let skim = DVec3::new(100.0, 0.0, 0.0);
    assert_eq!(
        entry_impact_force(rho, skim, DVec3::ZERO, up, area, 0.5, cs),
        DVec3::ZERO
    );
    // Slam disabled (coefficient 0) → no slam.
    assert_eq!(
        entry_impact_force(rho, down, DVec3::ZERO, up, area, 0.5, 0.0),
        DVec3::ZERO
    );
}

#[test]
fn entry_slam_grows_with_speed_squared_and_decays_with_submersion() {
    let up = DVec3::Y;
    let area = 4.0;
    let rho = 1_025.0;
    let cs = DEFAULT_SLAM_COEFFICIENT;
    let slam = |speed: f64, frac: f64| {
        entry_impact_force(
            rho,
            DVec3::new(0.0, -speed, 0.0),
            DVec3::ZERO,
            up,
            area,
            frac,
            cs,
        )
        .length()
    };
    // Doubling the closing speed quadruples the slam (v² scaling).
    let slow = slam(50.0, 0.5);
    let fast = slam(100.0, 0.5);
    assert!(
        (fast - 4.0 * slow).abs() < 1e-6 * fast.max(1.0),
        "v² scaling: {slow} vs {fast}"
    );
    // The slam decays as the craft submerges (peak near first contact).
    assert!(
        slam(100.0, 0.1) > slam(100.0, 0.9),
        "decays toward full submersion"
    );
}

#[test]
fn fast_entry_decelerates_more_than_steady_drag_alone() {
    // Two identical craft step through the straddle window: one with the slam, one with
    // steady drag only. The slammed one loses more downward speed, and both stay finite.
    let craft = test_craft();
    let com = craft.mass_properties().unwrap().center_of_mass;
    let mp = craft.mass_properties().unwrap();
    let base = earthlike_params();
    let with_slam = DescentParams {
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
        ..base
    };
    let no_slam = DescentParams {
        slam_coefficient: 0.0,
        ..base
    };

    // Start with the craft half-submerged at the surface, descending fast, and take a
    // single step through the straddle window (before it fully submerges and water drag
    // dominates both equally).
    let start = DVec3::new(0.0, SURFACE_R, 0.0);
    let v0 = DVec3::new(0.0, -300.0, 0.0);
    let run = |params: &DescentParams| {
        let mut body = ActiveBody::new(start, v0, mp.mass, mp.inertia);
        descent_step(&mut body, &craft, com, &[], params, 1e-3);
        body
    };
    let slammed = run(&with_slam);
    let plain = run(&no_slam);
    assert!(
        slammed.velocity.is_finite() && plain.velocity.is_finite(),
        "both stay finite"
    );
    // Downward speed is the magnitude of the (negative-y) velocity; the slam removes more.
    assert!(
        slammed.velocity.y > plain.velocity.y,
        "the slam decelerates the entry more than steady drag alone: slam vy {} vs plain vy {}",
        slammed.velocity.y,
        plain.velocity.y
    );
}

// --- I3: physical force directions and submersion ---

#[test]
fn drag_opposes_velocity_and_zero_at_rest() {
    let s = FluidMedium::EARTHLIKE.sample_altitude(0.0);
    assert_eq!(drag_force(&s, DVec3::ZERO, 4.0, 1.0), DVec3::ZERO);
    let v = DVec3::new(3.0, -4.0, 0.0);
    let d = drag_force(&s, v, 4.0, 1.0);
    assert!(d.dot(v) < 0.0, "drag must oppose velocity");
}

#[test]
fn submerged_volume_tracks_the_surface() {
    let craft = test_craft();
    let com = craft.mass_properties().unwrap().center_of_mass;
    // Well above the surface: nothing submerged.
    let high = submerged_volume(
        &craft,
        com,
        DVec3::new(0.0, SURFACE_R + 1000.0, 0.0),
        DQuat::IDENTITY,
        SURFACE_R,
    );
    assert_eq!(high, 0.0);
    // Well below: fully submerged (≈ occupied volume).
    let deep = submerged_volume(
        &craft,
        com,
        DVec3::new(0.0, SURFACE_R - 1000.0, 0.0),
        DQuat::IDENTITY,
        SURFACE_R,
    );
    assert!((deep - craft.occupied_volume()).abs() < 1e-9);
}

// --- I2 / I4: the continuous descent ---

#[test]
fn continuous_descent_reaches_the_ocean_bounded() {
    let params = earthlike_params();
    let craft = test_craft();
    let com = craft.mass_properties().unwrap().center_of_mass;

    // Start 30 km up, moving radially inward at 1.5 km/s (a steep re-entry).
    let start_r = SURFACE_R + 30_000.0;
    let mut body = ActiveBody::new(
        DVec3::new(0.0, start_r, 0.0),
        DVec3::new(0.0, -1_500.0, 0.0),
        craft.mass_properties().unwrap().mass,
        craft.mass_properties().unwrap().inertia,
    );

    let dt = 0.01;
    let mut seen_vacuum_or_thin = false;
    let mut seen_atmosphere = false;
    let mut reached_ocean = false;
    let mut max_speed = 0.0_f64;
    for _ in 0..200_000 {
        let sample = descent_step(&mut body, &craft, com, &[], &params, dt);
        assert!(
            body.position.is_finite() && body.velocity.is_finite(),
            "state stayed finite"
        );
        max_speed = max_speed.max(body.velocity.length());
        match sample.medium {
            MediumKind::Vacuum => seen_vacuum_or_thin = true,
            MediumKind::Atmosphere => seen_atmosphere = true,
            MediumKind::Liquid => {
                reached_ocean = true;
                break;
            }
        }
    }
    assert!(seen_atmosphere, "passed through the atmosphere");
    assert!(reached_ocean, "reached the ocean (submerged)");
    // Bounded: never exceeded the entry speed by a meaningful margin (drag only
    // removes energy; gravity adds a little over 30 km).
    assert!(max_speed < 2_000.0, "velocity stayed bounded: {max_speed}");
    let _ = seen_vacuum_or_thin;
}

/// The `-- dive` craft: a 3×3×4 composite hull with a single **ablative** nose tip
/// at the windward front (cell (1,1,4), `Material::ABLATOR`, WI 688) — replicated
/// from `dive_scene::dive_craft` for the calibration.
fn dive_calibration_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for z in 0..4 {
        for x in 0..3 {
            for y in 0..3 {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    c.voxels.push(Voxel {
        cell: IVec3::new(1, 1, 4),
        material: Material::ABLATOR,
    });
    c
}

// --- WI 691/693/688: dive thermal calibration (full orbital re-entry chain) ---

/// The whole `-- dive` chain, headless: the dive craft on the **orbital** re-entry
/// orbit coasts on rails, auto-drops to active at the entry interface, and descends
/// through the atmosphere into the ocean while the `DescentPlugin` steps its
/// `CraftThermal`. Asserts the invariants together: the entry is genuinely orbital
/// (≥ 6 km/s, WI 693), it reaches the ocean, and under `DIVE_HEAT_SCALE` the
/// **ablative nose ablates and survives** (WI 688) while the composite hull survives.
#[test]
fn dive_orbital_reentry_ablative_nose_survives_and_hull_survives() {
    use crate::active::Gravity;
    use crate::sim::CentralBody;
    use std::time::Duration;

    let body = CentralBody::EARTHLIKE;
    // The dive's orbital entry: near-circular at 120 km, periapsis in the atmosphere
    // (matches dive_scene's ENTRY_SPEED = 7000 m/s).
    let orbit = Orbit::from_state(
        body.mu,
        DVec2::new(body.radius + 120_000.0, 0.0),
        DVec2::new(0.0, 7_000.0),
        0.0,
    )
    .unwrap();
    assert!(
        orbit.periapsis_radius() < body.radius,
        "must be a re-entry trajectory"
    );

    let craft = dive_calibration_craft();
    let mp = craft.mass_properties().unwrap();
    let descent = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: body.mu,
        surface_radius: body.radius,
        drag_area: max_cross_section(&craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    };
    let glide = GlideParams::for_craft(descent, &craft, Axis::Z);

    let mut app = App::new();
    app.insert_resource(Time::<()>::default());
    app.insert_resource(Gravity { mu: body.mu });
    app.add_plugins(OrbitPlugin {
        central_body: body,
        initial_orbit: orbit,
    });
    app.add_plugins(FlightControlPlugin);
    app.add_plugins(HandoffPlugin);
    app.add_plugins(DiveTriggerPlugin {
        interface: EntryInterface {
            surface_radius: body.radius,
            altitude: 100_000.0,
        },
    });
    app.add_plugins(DescentPlugin {
        substep_dt: 0.002,
        max_substeps: 4_000,
    });
    {
        let mut q = app.world_mut().query_filtered::<Entity, With<Craft>>();
        let e = q.single(app.world()).unwrap();
        app.world_mut().entity_mut(e).insert((
            GearState::new(mp.mass, mp.inertia),
            DivingCraft::new(craft.clone(), mp.center_of_mass, glide),
            CraftThermal::new(&craft, 250.0, 250.0, DIVE_HEAT_SCALE),
        ));
    }
    app.world_mut().resource_mut::<SimClock>().warp = 50.0;

    let nose = IVec3::new(1, 1, 4);
    let mut entry_speed = 0.0_f64;
    let mut reached_ocean = false;
    let mut peak_nose = 0.0_f64;
    let mut peak_hull = 0.0_f64;
    let mut ablator_frac = 1.0_f64;
    for _ in 0..20_000 {
        app.world_mut()
            .resource_mut::<Time<()>>()
            .advance_by(Duration::from_secs_f64(0.25));
        app.update();

        let mut q = app.world_mut().query::<(&ActiveBody, &CraftThermal)>();
        if let Ok((b, th)) = q.single(app.world()) {
            assert!(
                b.position.is_finite() && b.velocity.is_finite(),
                "active descent state must stay finite"
            );
            if entry_speed == 0.0 {
                entry_speed = b.velocity.length();
            }
            peak_nose = peak_nose.max(th.state.skin(nose).unwrap());
            for v in &craft.voxels {
                if v.cell != nose {
                    peak_hull = peak_hull.max(th.state.skin(v.cell).unwrap());
                }
            }
            ablator_frac = th.state.ablator_fraction_remaining(&craft).unwrap_or(1.0);
            let altitude = b.position.length() - body.radius;
            if descent.medium.sample_altitude(altitude).medium == MediumKind::Liquid {
                reached_ocean = true;
                break;
            }
        }
    }

    // I2: a genuinely orbital entry speed (not the old ~1.5 km/s lob).
    assert!(
        entry_speed >= 6_000.0,
        "entry must be orbital: {entry_speed}"
    );
    // I1: it still descends all the way to the ocean.
    assert!(reached_ocean, "must reach the ocean");
    // WI 688: the ablative nose gets hot enough to ablate but **survives** (held
    // below its bare-char failure temperature), and the composite hull survives.
    assert!(
        peak_nose >= Material::ABLATOR.thermal.ablation_temp,
        "nose should reach the ablation set-point: peak_nose={peak_nose}"
    );
    assert!(
        peak_nose < Material::ABLATOR.thermal.max_temp,
        "ablative nose should survive (not reach bare-char failure): peak_nose={peak_nose}"
    );
    assert!(
        peak_hull < Material::COMPOSITE.thermal.max_temp,
        "composite hull should survive: peak_hull={peak_hull}"
    );
    // It survived by ablating: ablator consumed (the shield worked) but not spent.
    assert!(
        ablator_frac > 0.0 && ablator_frac < 1.0,
        "ablator partially consumed: {ablator_frac}"
    );
}

#[test]
fn descent_force_is_bounded_across_the_surface_density_jump() {
    // Sample drag+buoyancy just above and just below the surface at the same
    // speed; both finite, and the jump is large but not explosive.
    let params = earthlike_params();
    let craft = test_craft();
    let com = craft.mass_properties().unwrap().center_of_mass;
    let v = DVec3::new(0.0, -50.0, 0.0);

    let mut above = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R + 1.0, 0.0),
        v,
        craft.mass_properties().unwrap().mass,
        craft.mass_properties().unwrap().inertia,
    );
    let mut below = above;
    below.position = DVec3::new(0.0, SURFACE_R - 1.0, 0.0);

    let s_above = descent_step(&mut above, &craft, com, &[], &params, 1e-3);
    let s_below = descent_step(&mut below, &craft, com, &[], &params, 1e-3);
    assert_eq!(s_above.medium, MediumKind::Atmosphere);
    assert_eq!(s_below.medium, MediumKind::Liquid);
    assert!(above.velocity.is_finite() && below.velocity.is_finite());
    // The submerged step decelerates much harder (water), but remains finite.
    assert!(below.velocity.length() < v.length() + 1.0);
}

// --- Auto-trigger (the WI 508 deferred trigger), through a Bevy App ---

#[test]
fn auto_drop_to_active_fires_below_the_interface() {
    // A low circular orbit whose altitude is already below the entry interface.
    let low_r = SURFACE_R + 5_000.0;
    let speed = (MU / low_r).sqrt();
    let orbit = Orbit::from_state(MU, DVec2::new(low_r, 0.0), DVec2::new(0.0, speed), 0.0).unwrap();

    let mut app = App::new();
    app.add_plugins(bevy_time::TimePlugin);
    app.add_plugins(OrbitPlugin {
        central_body: CentralBody {
            mu: MU,
            radius: SURFACE_R,
        },
        initial_orbit: orbit,
    });
    app.add_plugins(crate::active::ActivePlugin { mu: MU });
    app.add_plugins(FlightControlPlugin);
    app.add_plugins(HandoffPlugin);
    app.add_plugins(DiveTriggerPlugin {
        interface: EntryInterface {
            surface_radius: SURFACE_R,
            altitude: 100_000.0, // 100 km — the craft at 5 km is well below
        },
    });
    // Ensure the craft can wake (a real gear-state).
    let craft = test_craft();
    let mp = craft.mass_properties().unwrap();
    {
        let mut q = app.world_mut().query_filtered::<Entity, With<Craft>>();
        let e = q.single(app.world()).unwrap();
        app.world_mut()
            .entity_mut(e)
            .insert(GearState::new(mp.mass, mp.inertia));
    }

    // A couple of updates: the trigger fires and the hand-off wakes the craft.
    app.update();
    app.update();

    let mut q = app
        .world_mut()
        .query_filtered::<(Option<&Craft>, Option<&ActiveBody>), Without<IsResource>>();
    let (on_rails, active) = q.single(app.world()).unwrap();
    assert!(active.is_some(), "craft should have been woken to active");
    assert!(on_rails.is_none(), "craft should have left rails");
}

/// WI 527 — the headline integration: **one craft**, on an SI Kepler orbit,
/// coasts on rails, auto-drops to the active gear at the entry interface, and is
/// driven by the active-gear descent forces (`DescentPlugin`) down through the
/// atmosphere into the ocean — all in one schedule, one consistent SI system.
#[test]
fn one_craft_orbits_hands_off_and_descends_in_si() {
    use crate::active::Gravity;
    use crate::handoff::LastHandoff;
    use crate::sim::CentralBody;
    use std::time::Duration;

    let body = CentralBody::EARTHLIKE;
    // A steep, low-energy plunge from 120 km: a bound Kepler orbit whose
    // periapsis is deep below the surface (a re-entry trajectory) and whose
    // entry speed stays tame (~1–2 km/s), not full orbital velocity.
    let orbit = Orbit::from_state(
        body.mu,
        DVec2::new(body.radius + 120_000.0, 0.0),
        DVec2::new(0.0, 600.0),
        0.0,
    )
    .unwrap();
    assert!(
        orbit.periapsis_radius() < body.radius,
        "must be a re-entry trajectory"
    );

    let craft = test_craft(); // a dense composite block (sinks)
    let mp = craft.mass_properties().unwrap();
    let descent = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: body.mu,
        surface_radius: body.radius,
        drag_area: max_cross_section(&craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    };
    let glide = GlideParams::for_craft(descent, &craft, Axis::Z);

    let mut app = App::new();
    app.insert_resource(Time::<()>::default()); // drive time manually (deterministic)
    app.insert_resource(Gravity { mu: body.mu }); // handoff sleep path reads it
    app.add_plugins(OrbitPlugin {
        central_body: body,
        initial_orbit: orbit,
    });
    app.add_plugins(FlightControlPlugin);
    app.add_plugins(HandoffPlugin);
    app.add_plugins(DiveTriggerPlugin {
        interface: EntryInterface {
            surface_radius: body.radius,
            altitude: 100_000.0,
        },
    });
    app.add_plugins(DescentPlugin {
        substep_dt: 0.002,
        max_substeps: 4_000,
    });

    // Put the real craft on the auto-spawned entity: a real gear (mass/inertia)
    // and the diving description the descent driver needs after the wake.
    {
        let mut q = app.world_mut().query_filtered::<Entity, With<Craft>>();
        let e = q.single(app.world()).unwrap();
        app.world_mut().entity_mut(e).insert((
            GearState::new(mp.mass, mp.inertia),
            DivingCraft::new(craft.clone(), mp.center_of_mass, glide),
        ));
    }
    // Coast under warp; the entry trigger drops warp to 1 and switches gears.
    app.world_mut().resource_mut::<SimClock>().warp = 50.0;

    let mut transitioned = false;
    let mut reached_ocean = false;
    for _ in 0..6_000 {
        app.world_mut()
            .resource_mut::<Time<()>>()
            .advance_by(Duration::from_secs_f64(0.5));
        app.update();

        let mut q = app
            .world_mut()
            .query_filtered::<(Option<&Craft>, Option<&ActiveBody>), Without<IsResource>>();
        let (on_rails, active) = q.single(app.world()).unwrap();
        if let Some(active_body) = active {
            transitioned = true;
            // Once active, the state must stay finite all the way down.
            let body_state = *active_body;
            assert!(
                body_state.position.is_finite() && body_state.velocity.is_finite(),
                "active descent state must stay finite"
            );
            let altitude = body_state.position.length() - body.radius;
            if descent.medium.sample_altitude(altitude).medium == MediumKind::Liquid {
                reached_ocean = true;
                break;
            }
        }
        let _ = on_rails;
    }

    assert!(
        transitioned,
        "the craft must auto-drop from rails to active in SI"
    );
    assert!(
        reached_ocean,
        "the craft must descend through the atmosphere into the ocean in SI"
    );
    // The SI hand-off was clean (sub-metre / sub-m/s injected jump).
    let last = app.world().resource::<LastHandoff>();
    assert!(
        last.0.is_some_and(|h| h.magnitude() < 1.0),
        "SI hand-off must be ~clean: {:?}",
        last.0
    );
    // Warp was dropped to real time at entry (the warp filter).
    assert_eq!(app.world().resource::<SimClock>().warp, 1.0);
}

#[test]
fn rails_altitude_is_signed_about_the_surface() {
    let orbit = Orbit::from_state(
        MU,
        DVec2::new(SURFACE_R + 10_000.0, 0.0),
        DVec2::new(0.0, (MU / (SURFACE_R + 10_000.0)).sqrt()),
        0.0,
    )
    .unwrap();
    assert!((rails_altitude(&orbit, 0.0, SURFACE_R) - 10_000.0).abs() < 1.0);
}

#[test]
fn max_cross_section_of_a_block_is_a_face() {
    // A 2×2×2 block of 1 m cells: each axis slice is 2×2 = 4 m².
    let craft = test_craft();
    assert!((max_cross_section(&craft) - 4.0).abs() < 1e-9);
}

// --- WI 526: gliding re-entry (lift + moment + wave drag applied) ---

/// A symmetric, **tapered, heavy-nose** craft: a 3×3 base + body along +Z with
/// a single centred steel nose cell at the tip. The taper gives a nonzero
/// area-ruling factor (so wave drag exists) and, with the dense nose moving the
/// centre of mass forward of the geometric (area) centroid, a positive static
/// margin (centre of pressure aft of the centre of mass → weathervaning).
/// Forward axis is +Z.
fn glide_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    for z in 0..4 {
        for x in 0..3 {
            for y in 0..3 {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material: Material::COMPOSITE,
                });
            }
        }
    }
    // A denser, centred nose tip at the +Z end — a small positive static
    // margin (gentle weathervaning, controllable; not a hard snap-to-flow).
    c.voxels.push(Voxel {
        cell: IVec3::new(1, 1, 4),
        material: Material::ALUMINIUM,
    });
    c
}

fn glide_params(craft: &VoxelCraft) -> (DescentParams, GlideParams) {
    let descent = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: MU,
        surface_radius: SURFACE_R,
        drag_area: max_cross_section(craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    };
    let glide = GlideParams::for_craft(descent, craft, Axis::Z);
    (descent, glide)
}

/// Acute angle of attack between the body forward axis and the velocity.
fn aoa(orientation: DQuat, forward_local: DVec3, velocity: DVec3) -> f64 {
    use std::f64::consts::{FRAC_PI_2, PI};
    let f = (orientation * forward_local).normalize();
    let v = velocity.normalize_or_zero();
    if v == DVec3::ZERO {
        return 0.0;
    }
    let a = f.dot(v).clamp(-1.0, 1.0).acos();
    if a > FRAC_PI_2 {
        PI - a
    } else {
        a
    }
}

/// An orientation putting the forward axis at angle `alpha` to a straight-down
/// (−Y) velocity, tilted toward +X (so lift acts in +X).
fn entry_orientation(forward_local: DVec3, alpha: f64) -> DQuat {
    let desired = DVec3::new(alpha.sin(), -alpha.cos(), 0.0);
    DQuat::from_rotation_arc(forward_local, desired)
}

#[test]
fn the_static_margin_is_positive() {
    // Sanity on the fixture: the centre of pressure is aft of the centre of
    // mass along +Z (a stable craft), and the taper gives wave-drag headroom.
    let craft = glide_craft();
    let (_d, glide) = glide_params(&craft);
    assert!(
        glide.cop_offset_local.z < 0.0,
        "CoP should be aft (−Z) of CoM: {:?}",
        glide.cop_offset_local
    );
    assert!(
        glide.area_ruling_factor > 0.0,
        "tapered body has a nonzero area-ruling factor"
    );
}

#[test]
fn lift_produces_a_glide_vs_ballistic() {
    let craft = glide_craft();
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let (descent, glide) = glide_params(&craft);

    let start = DVec3::new(0.0, SURFACE_R + 3_000.0, 0.0);
    let v0 = DVec3::new(0.0, -300.0, 0.0);
    let mut body = ActiveBody::new(start, v0, mp.mass, mp.inertia);
    body.orientation = entry_orientation(glide.forward_local, 0.35); // ~20° AoA
    let mut ballistic = body; // identical start, no lift

    let dt = 0.004;
    for _ in 0..2_000 {
        glide_step(
            &mut body,
            &craft,
            com,
            &[],
            &glide,
            (DVec3::ZERO, DVec3::ZERO),
            dt,
        );
        descent_step(&mut ballistic, &craft, com, &[], &descent, dt);
    }

    // The glider converted descent into downrange (+X) motion; the ballistic
    // reference fell straight down.
    assert!(
        body.velocity.x > 5.0,
        "glide should gain horizontal velocity: {}",
        body.velocity.x
    );
    assert!(
        ballistic.velocity.x.abs() < 1e-6,
        "ballistic stays vertical: {}",
        ballistic.velocity.x
    );
    assert!(
        body.position.x > ballistic.position.x + 5.0,
        "glide path deflects downrange"
    );
    assert!(body.position.is_finite() && body.velocity.is_finite());
}

#[test]
fn statically_stable_craft_trims_and_does_not_tumble() {
    let craft = glide_craft();
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let (_d, glide) = glide_params(&craft);

    let mut body = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R + 3_000.0, 0.0),
        DVec3::new(0.0, -300.0, 0.0),
        mp.mass,
        mp.inertia,
    );
    body.orientation = entry_orientation(glide.forward_local, 0.6); // ~34° AoA

    let dt = 0.004;
    let mut early_max = 0.0_f64;
    let mut late_max = 0.0_f64;
    let mut max_omega = 0.0_f64;
    for i in 0..4_000 {
        glide_step(
            &mut body,
            &craft,
            com,
            &[],
            &glide,
            (DVec3::ZERO, DVec3::ZERO),
            dt,
        );
        let a = aoa(body.orientation, glide.forward_local, body.velocity);
        if i < 1_000 {
            early_max = early_max.max(a);
        } else if i >= 3_000 {
            late_max = late_max.max(a);
        }
        max_omega = max_omega.max(body.angular_velocity().length());
    }
    // The pitch oscillation decays toward trim (damping), and the craft never
    // tumbles (angular velocity stays bounded).
    assert!(
        late_max < early_max,
        "AoA oscillation should decay toward trim: early {early_max} late {late_max}"
    );
    assert!(max_omega < 5.0, "no tumble (bounded ω): {max_omega}");
    assert!(body.orientation.is_finite());
}

#[test]
fn wave_drag_included_in_air_absent_in_water() {
    let craft = glide_craft();
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let (descent, glide) = glide_params(&craft);

    // Forward aligned with the velocity → zero AoA → zero lift/moment, so the
    // only glide/ballistic difference is wave drag.
    let aligned = DQuat::from_rotation_arc(glide.forward_local, DVec3::NEG_Y);
    let v = DVec3::new(0.0, -400.0, 0.0); // transonic in dense air

    // Atmosphere (transonic, ~1 km up): wave drag adds deceleration.
    let mut g_air = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R + 1_000.0, 0.0),
        v,
        mp.mass,
        mp.inertia,
    );
    g_air.orientation = aligned;
    let mut d_air = g_air;
    let s = glide_step(
        &mut g_air,
        &craft,
        com,
        &[],
        &glide,
        (DVec3::ZERO, DVec3::ZERO),
        0.004,
    );
    descent_step(&mut d_air, &craft, com, &[], &descent, 0.004);
    assert_eq!(s.medium, MediumKind::Atmosphere);
    assert!(
        g_air.velocity.length() < d_air.velocity.length(),
        "transonic air: wave drag decelerates the glider more than plain drag"
    );

    // Ocean (submerged): wave drag is exactly zero (incompressible) and AoA is
    // zero, so the glide step is linearly identical to the ballistic step.
    let mut g_w = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R - 10.0, 0.0),
        v,
        mp.mass,
        mp.inertia,
    );
    g_w.orientation = aligned;
    let mut d_w = g_w;
    let sw = glide_step(
        &mut g_w,
        &craft,
        com,
        &[],
        &glide,
        (DVec3::ZERO, DVec3::ZERO),
        0.004,
    );
    descent_step(&mut d_w, &craft, com, &[], &descent, 0.004);
    assert_eq!(sw.medium, MediumKind::Liquid);
    assert!(
        (g_w.velocity - d_w.velocity).length() < 1e-9,
        "ocean: no wave drag and no lift → identical to ballistic"
    );
}

// --- WI 705: righting buoyancy + surface hydrodynamics ---

/// A light, beam-spread raft: wide in X (the beam), one cell tall, a few cells long in Z.
/// Editor-scale 0.5 m cells. `width` should be odd so it is symmetric about the centreline.
fn raft_hull(width: i32, length: i32) -> VoxelCraft {
    let mut c = VoxelCraft::new(0.5);
    for x in -(width / 2)..=(width / 2) {
        for z in 0..length {
            c.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::ALUMINIUM,
            });
        }
    }
    c
}

/// Behaviour 1: the per-cell submerged fraction is graded (C0) and monotone through the
/// waterline, reducing to fully-dry / fully-wet / half at the band edges and centre.
#[test]
fn cell_submersion_is_graded_and_monotone_through_the_waterline() {
    let cs = 0.5;
    let mut last = -1.0;
    for k in 0..=40 {
        // Sweep the cell centre downward: +cs above the surface (dry) → −cs below (wet).
        let height = cs - (2.0 * cs) * (k as f64 / 40.0);
        let pos = DVec3::new(0.0, SURFACE_R + height, 0.0);
        let f = cell_submerged_fraction(pos, cs, SURFACE_R, 0.0);
        assert!((0.0..=1.0).contains(&f), "fraction in [0,1]: {f}");
        assert!(f >= last - 1e-12, "monotone non-decreasing as it sinks");
        last = f;
    }
    // Band edges and centre: a full half-cell above ⇒ dry, below ⇒ wet, on the surface ⇒ half.
    assert_eq!(
        cell_submerged_fraction(DVec3::new(0.0, SURFACE_R - cs, 0.0), cs, SURFACE_R, 0.0),
        1.0
    );
    assert_eq!(
        cell_submerged_fraction(DVec3::new(0.0, SURFACE_R + cs, 0.0), cs, SURFACE_R, 0.0),
        0.0
    );
    assert!(
        (cell_submerged_fraction(DVec3::new(0.0, SURFACE_R, 0.0), cs, SURFACE_R, 0.0) - 0.5).abs()
            < 1e-9
    );
}

/// Behaviours 2, 3, 8: the buoyant force equals the displaced-medium weight, and the wrench
/// vanishes both fully out of the water and in vacuum.
#[test]
fn buoyant_force_equals_displaced_weight_and_vanishes_out_of_water_and_in_vacuum() {
    let craft = raft_hull(7, 3);
    let com = craft.mass_properties().unwrap().center_of_mass;
    let rho = 1_025.0;
    let g = 9.81;
    // Deep: every cell submerged ⇒ force = ρ·g·occupied_volume, directed up; draft positive.
    let deep = buoyancy_wrench(
        &craft,
        com,
        DVec3::new(0.0, SURFACE_R - 100.0, 0.0),
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &[],
    );
    let full = rho * g * craft.occupied_volume();
    assert!(
        (deep.force.length() - full).abs() < 1e-6 * full,
        "force = displaced weight"
    );
    assert!(deep.force.y > 0.0, "buoyancy points up");
    assert!(deep.draft > 0.0, "submerged ⇒ positive draft");
    // Fully out of the water ⇒ zero wrench, zero displaced volume.
    let dry = buoyancy_wrench(
        &craft,
        com,
        DVec3::new(0.0, SURFACE_R + 100.0, 0.0),
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &[],
    );
    assert_eq!(dry.force, DVec3::ZERO);
    assert_eq!(dry.torque, DVec3::ZERO);
    assert_eq!(dry.submerged_volume, 0.0);
    assert_eq!(dry.draft, 0.0);
    // Vacuum (zero density) ⇒ zero wrench even when geometrically submerged.
    let vac = buoyancy_wrench(
        &craft,
        com,
        DVec3::new(0.0, SURFACE_R - 100.0, 0.0),
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        0.0,
        g,
        &[],
    );
    assert_eq!(vac.force, DVec3::ZERO);
    assert_eq!(vac.torque, DVec3::ZERO);
}

/// Behaviours 4, 5 (the load-bearing property): a beam-spread hull produces a restoring roll
/// moment opposing an imposed heel, while a degenerate hull whose cells lie on the roll axis
/// has ~zero roll stiffness — righting EMERGES from beam spread, it is not a tuned term.
#[test]
fn righting_moment_opposes_heel_and_requires_beam_spread() {
    let theta = 0.15_f64;
    let heel = DQuat::from_rotation_z(theta);
    let rho = 1_025.0;
    let g = 9.81;
    let pos = DVec3::new(0.0, SURFACE_R, 0.0); // craft centre at the waterline

    // Beam-spread raft: a restoring moment (torque.z opposite in sign to the heel θ).
    let raft = raft_hull(7, 3);
    let com = raft.mass_properties().unwrap().center_of_mass;
    let load = buoyancy_wrench(&raft, com, pos, heel, SURFACE_R, 0.0, rho, g, &[]);
    assert!(
        load.torque.z * theta < 0.0,
        "beam hull rights (restoring): {:?}",
        load.torque
    );
    let beam_restoring = load.torque.z.abs();

    // Larger heel ⇒ larger restoring over the small (linear GM) range.
    let load2 = buoyancy_wrench(
        &raft,
        com,
        pos,
        DQuat::from_rotation_z(2.0 * theta),
        SURFACE_R,
        0.0,
        rho,
        g,
        &[],
    );
    assert!(
        load2.torque.z.abs() > beam_restoring,
        "restoring grows with heel"
    );

    // Degenerate hull on the roll axis (1×1×N along Z): heeling about Z leaves the cells on the
    // axis, so the roll moment is ~exactly zero — correct draft, no roll stiffness.
    let mut line = VoxelCraft::new(0.5);
    for z in 0..3 {
        line.voxels.push(Voxel {
            cell: IVec3::new(0, 0, z),
            material: Material::ALUMINIUM,
        });
    }
    let lcom = line.mass_properties().unwrap().center_of_mass;
    let lload = buoyancy_wrench(&line, lcom, pos, heel, SURFACE_R, 0.0, rho, g, &[]);
    assert!(
        lload.torque.z.abs() < 1e-6,
        "centreline-on-roll-axis hull has ~zero roll stiffness: {:?}",
        lload.torque
    );
    assert!(
        beam_restoring > 1e3 * lload.torque.z.abs().max(1e-12),
        "righting comes from beam spread, not incidentally"
    );
}

/// Behaviours 6, 7: a raft released at a heel near the surface RIGHTS itself and SETTLES — the
/// heel decays, the late-time oscillation is small (no ring/limit-cycle), the state stays finite
/// and bounded near the waterline. Light editor-scale fixture.
#[test]
fn a_heeled_raft_rights_itself_and_settles() {
    let craft = raft_hull(7, 3);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let params = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: MU,
        surface_radius: SURFACE_R,
        drag_area: max_cross_section(&craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    };
    // Float ~half-submerged: mass = half the fully-submerged displaced water mass.
    let mass = 0.5 * 1_025.0 * craft.occupied_volume();
    let inertia = mp.inertia * (mass / mp.mass);
    let mut body = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R - 0.1, 0.0),
        DVec3::ZERO,
        mass,
        inertia,
    );
    body.orientation = DQuat::from_rotation_z(0.3);
    let initial_heel = heel_angle(body.orientation, DVec3::Y);

    let dt = 0.005;
    let mut max_late_heel = 0.0_f64;
    for i in 0..20_000 {
        descent_step(&mut body, &craft, com, &[], &params, dt);
        assert!(
            body.position.is_finite() && body.velocity.is_finite(),
            "state stayed finite at step {i}"
        );
        if i >= 16_000 {
            let up = body.position.normalize_or_zero();
            max_late_heel = max_late_heel.max(heel_angle(body.orientation, up));
        }
    }
    let up = body.position.normalize_or_zero();
    let final_heel = heel_angle(body.orientation, up);
    assert!(
        final_heel < 0.5 * initial_heel,
        "raft rights itself: {initial_heel:.3} → {final_heel:.3} rad"
    );
    assert!(
        max_late_heel < 0.15,
        "settles (small residual heel, no ring): {max_late_heel:.3} rad"
    );
    let altitude = body.position.length() - SURFACE_R;
    assert!(
        altitude.abs() < 5.0,
        "settles near the waterline (bounded): {altitude:.2} m"
    );
}

/// WI 730: a floating hull given a yaw rate with no steering input **bleeds it off** instead of
/// spinning in place. The up-component damping alone leaves yaw undamped (it sweeps cells
/// horizontally); the horizontal rotational term must settle it. Surge is left to the bulk drag,
/// so this asserts the *rotational* decay specifically. Light editor-scale fixture.
#[test]
fn a_yawing_raft_stops_spinning() {
    let craft = raft_hull(7, 3);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let params = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: MU,
        surface_radius: SURFACE_R,
        drag_area: max_cross_section(&craft),
        drag_coefficient: 1.0,
        slam_coefficient: DEFAULT_SLAM_COEFFICIENT,
    };
    let mass = 0.5 * 1_025.0 * craft.occupied_volume();
    let inertia = mp.inertia * (mass / mp.mass);
    // Yaw about local up (+Y here, since position is on the +Y axis).
    let mut body = ActiveBody::new(
        DVec3::new(0.0, SURFACE_R - 0.1, 0.0),
        DVec3::ZERO,
        mass,
        inertia,
    )
    .with_angular_velocity(DVec3::new(0.0, 1.0, 0.0));
    let up = body.position.normalize_or_zero();
    let yaw0 = body.angular_velocity().dot(up).abs();

    let dt = 0.005;
    for i in 0..20_000 {
        descent_step(&mut body, &craft, com, &[], &params, dt);
        assert!(
            body.angular_velocity().is_finite(),
            "angular velocity stayed finite at step {i}"
        );
    }
    let up = body.position.normalize_or_zero();
    let yaw1 = body.angular_velocity().dot(up).abs();
    assert!(
        yaw1 < 0.05 * yaw0,
        "yaw rate bleeds off (no continuous spin): {yaw0:.3} → {yaw1:.3} rad/s"
    );
}

/// WI 730: the yaw damping is **rotation-only** — it must not add per-cell surge drag that fights
/// the thruster. A hull translating forward with no spin sees no extra horizontal damping force
/// beyond the existing up-component term (which is zero for purely horizontal motion).
#[test]
fn yaw_damping_does_not_damp_surge() {
    let craft = raft_hull(7, 3);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let body_position = DVec3::new(0.0, SURFACE_R - 0.1, 0.0);
    let up = body_position.normalize_or_zero();
    // Pure horizontal (surge) velocity, no rotation: tangent to the surface.
    let surge = up.cross(DVec3::Z).normalize() * 5.0;
    let (force, torque) = free_surface_damping(
        &craft,
        com,
        body_position,
        DQuat::IDENTITY,
        surge,
        DVec3::ZERO,
        SURFACE_R,
        0.0,
        FluidMedium::EARTHLIKE.sample_altitude(-1.0).density,
        FREE_SURFACE_DAMPING,
    );
    assert!(
        force.length() < 1e-6 && torque.length() < 1e-6,
        "no damping on pure horizontal surge: f={force:?} t={torque:?}"
    );
}

/// Forward hook #2 (behaviour 9): the entry slam's closing speed is the hull velocity relative
/// to the water surface. With a still surface it is unchanged; a surface rising with the hull
/// (no relative closing) produces no slam.
#[test]
fn entry_slam_uses_relative_closing_speed() {
    let up = DVec3::Y;
    let down = DVec3::new(0.0, -100.0, 0.0);
    let area = 4.0;
    let rho = 1_025.0;
    let cs = DEFAULT_SLAM_COEFFICIENT;
    // Still water ⇒ identical to the calm-water slam.
    let still = entry_impact_force(rho, down, DVec3::ZERO, up, area, 0.5, cs);
    assert!(still.y > 0.0);
    // A water surface descending with the hull at the same rate ⇒ zero relative closing ⇒ no slam.
    let following = entry_impact_force(rho, down, down, up, area, 0.5, cs);
    assert_eq!(following, DVec3::ZERO);
}

// --- WI 711: enclosed-volume buoyancy (hollow hulls float) ---

/// A sealed hollow box: an `n×n×n` cube whose surface cells are solid and whose interior is
/// empty (one sealed compartment). Editor-scale 0.5 m cells.
fn sealed_box(n: i32, material: Material) -> VoxelCraft {
    let mut c = VoxelCraft::new(0.5);
    for x in 0..n {
        for y in 0..n {
            for z in 0..n {
                let on_surface =
                    x == 0 || x == n - 1 || y == 0 || y == n - 1 || z == 0 || z == n - 1;
                if on_surface {
                    c.voxels.push(Voxel {
                        cell: IVec3::new(x, y, z),
                        material,
                    });
                }
            }
        }
    }
    c
}

/// Behaviour 3: `enclosed_cells` is exactly the airtight-compartment interior — the sealed box's
/// `(n−2)³` interior cells, and nothing for a solid block.
#[test]
fn enclosed_cells_are_the_sealed_interior() {
    let hull = sealed_box(5, Material::ALUMINIUM);
    assert_eq!(enclosed_cells(&hull).len(), 27, "interior 3×3×3 enclosed"); // (5−2)³
    let solid = test_craft(); // a dense 2×2×2 block — no sealed interior
    assert!(
        enclosed_cells(&solid).is_empty(),
        "a solid block encloses nothing"
    );
}

/// Behaviours 1, 4: the buoyant force counts the enclosed volume — a hull submerged with its
/// enclosed cells displaces exactly the enclosed volume more than the shell alone, still zero in
/// vacuum.
#[test]
fn buoyant_force_includes_enclosed_volume() {
    let hull = sealed_box(5, Material::ALUMINIUM);
    let enc = enclosed_cells(&hull);
    let com = hull.mass_properties().unwrap().center_of_mass;
    let pos = DVec3::new(0.0, SURFACE_R - 100.0, 0.0); // fully submerged
    let rho = 1_025.0;
    let g = 9.81;
    let shell = buoyancy_wrench(
        &hull,
        com,
        pos,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &[],
    );
    let whole = buoyancy_wrench(
        &hull,
        com,
        pos,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &enc,
    );
    assert!(
        whole.force.length() > shell.force.length(),
        "enclosed adds buoyancy"
    );
    let enclosed_vol = enc.len() as f64 * hull.cell_volume();
    assert!(
        (whole.submerged_volume - shell.submerged_volume - enclosed_vol).abs() < 1e-9,
        "extra displaced volume = the enclosed volume exactly"
    );
    // Vacuum still zero even with enclosed cells.
    let vac = buoyancy_wrench(
        &hull,
        com,
        pos,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        0.0,
        g,
        &enc,
    );
    assert_eq!(vac.force, DVec3::ZERO);
}

/// Behaviour 2 (the headline): a hollow hull **floats only because of its enclosed volume** — the
/// same hull + mass with the enclosed cells counted rises to the surface, but displacing the shell
/// alone it sinks. Isolates the enclosed-volume effect (mass held identical).
#[test]
fn hollow_hull_floats_only_because_of_enclosed_volume() {
    let hull = sealed_box(5, Material::ALUMINIUM);
    let enc = enclosed_cells(&hull);
    let mp = hull.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let params = DescentParams {
        medium: FluidMedium::EARTHLIKE,
        mu: MU,
        surface_radius: SURFACE_R,
        drag_area: max_cross_section(&hull),
        drag_coefficient: 1.0,
        slam_coefficient: 0.0, // isolate buoyancy from the entry slam
    };
    let cv = hull.cell_volume();
    let shell_vol = hull.occupied_volume();
    let total_vol = shell_vol + enc.len() as f64 * cv;
    // Mass between shell displacement and total displacement: floats with enclosed, sinks without.
    let mass = 0.5 * 1_025.0 * (shell_vol + total_vol);
    assert!(
        1_025.0 * shell_vol < mass,
        "shell alone cannot float this mass"
    );
    assert!(1_025.0 * total_vol > mass, "shell + enclosed can");
    let inertia = mp.inertia * (mass / mp.mass);

    let run = |enclosed: &[IVec3]| {
        let mut body = ActiveBody::new(
            DVec3::new(0.0, SURFACE_R - 1.0, 0.0), // start 1 m under
            DVec3::ZERO,
            mass,
            inertia,
        );
        for _ in 0..40_000 {
            descent_step(&mut body, &hull, com, enclosed, &params, 0.005);
        }
        body.position.length() - SURFACE_R // final altitude relative to the surface
    };
    let floats = run(&enc);
    let sinks = run(&[]);
    assert!(
        floats > -2.0,
        "with enclosed volume the hull rises to/near the surface: {floats:.2} m"
    );
    assert!(
        sinks < floats - 1.0,
        "without it (shell only) it sinks markedly deeper: shell {sinks:.2} vs hull {floats:.2}"
    );
}

/// WI 716 (the panel enabler): a hull built of **thin panels** floats where the **solid-cube** hull
/// of the same geometry sinks — because panels mass + displace a plate, not a cube, so the enclosed
/// air wins against the light walls. Real mass (no auto-ballast).
#[test]
fn a_panel_hull_floats_where_a_solid_hull_sinks() {
    let solid = sealed_box(7, Material::ALUMINIUM); // hollow enough that panels can float it
                                                    // The same geometry as plates (WI 820: built directly, converter retired).
    let cells: Vec<IVec3> = solid.voxels.iter().map(|v| v.cell).collect();
    let mut panel = VoxelCraft::new(solid.cell_size);
    panel.plate_shell(&cells, Material::ALUMINIUM);
    let enc = enclosed_cells(&solid); // the solid hull's enclosed set
    let g = 9.81;
    let rho = 1_025.0;
    let deep = DVec3::new(0.0, SURFACE_R - 100.0, 0.0); // fully submerged ⇒ max buoyancy

    let net = |craft: &VoxelCraft| {
        let mp = craft.mass_properties().unwrap();
        let buoy = buoyancy_wrench(
            craft,
            mp.center_of_mass,
            deep,
            DQuat::IDENTITY,
            SURFACE_R,
            0.0,
            rho,
            g,
            &enc,
        )
        .force
        .length();
        buoy - mp.mass * g // >0 ⇒ floats, <0 ⇒ sinks
    };
    assert!(
        net(&solid) < 0.0,
        "a solid aluminium hull sinks: net {}",
        net(&solid)
    );
    assert!(
        net(&panel) > 0.0,
        "the same hull in panels floats: net {}",
        net(&panel)
    );
}

/// Behaviour 5: a breached hull (a hole in the shell) has no sealed compartment, so it loses its
/// enclosed-volume buoyancy — composing with flooding (WI 520) without a special case.
#[test]
fn a_breached_hull_loses_enclosed_buoyancy() {
    let mut hull = sealed_box(5, Material::ALUMINIUM);
    assert_eq!(enclosed_cells(&hull).len(), 27);
    // Punch a 1-cell hole in a wall: the exterior now reaches the interior ⇒ no sealed volume.
    hull.voxels.retain(|v| v.cell != IVec3::new(0, 2, 2));
    assert!(
        enclosed_cells(&hull).is_empty(),
        "a breached hull encloses nothing"
    );
}

// --- WI 713: open-boat displacement ---

/// A `sealed_box` with its top face removed — an open bucket.
fn open_box(n: i32, material: Material) -> VoxelCraft {
    let mut c = sealed_box(n, material);
    c.voxels.retain(|v| v.cell.y != n - 1);
    c
}

#[test]
fn open_cavity_is_the_bucket_interior_and_empty_when_sealed() {
    // A sealed hull's interior is not exterior-reachable ⇒ no open cavity (711 owns it).
    let sealed = sealed_box(5, Material::ALUMINIUM);
    assert!(
        open_cavity(&sealed).cells.is_empty(),
        "a sealed hull has no open cavity"
    );
    // Remove the top ⇒ the 3×3×3 interior becomes the open bucket, rim = its top layer.
    let open = open_cavity(&open_box(5, Material::ALUMINIUM));
    assert_eq!(open.cells.len(), 27, "the 3×3×3 interior is the bucket");
    let rim_y = open.cells.iter().map(|c| c.y).max().unwrap();
    assert_eq!(open.rim_cells.len(), 9, "the rim is the top interior layer");
    assert!(open.rim_cells.iter().all(|c| c.y == rim_y));
}

#[test]
fn open_boat_floats_until_swamped_over_the_rim() {
    let craft = open_box(5, Material::ALUMINIUM);
    let open = open_cavity(&craft);
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let cs = craft.cell_size;
    let (rho, g) = (1025.0, 9.81);
    let rim_local_y = open
        .rim_cells
        .iter()
        .map(|c| (c.y as f64 + 0.5) * cs)
        .fold(f64::MIN, f64::max)
        - com.y;

    // Floating: the rim a cell above the waterline ⇒ the held-out volume buoys it (force up).
    let pos_float = DVec3::new(0.0, SURFACE_R + (cs - rim_local_y), 0.0);
    let load = open_cavity_load(
        &craft,
        com,
        pos_float,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &open,
    );
    assert!(
        load.force.y > 0.0 && load.submerged_volume > 0.0,
        "an open boat floats on its held-out volume: {:?}",
        load.force
    );

    // Swamped: the rim well under the waterline ⇒ the cavity has flooded, no open buoyancy.
    let pos_deep = DVec3::new(0.0, SURFACE_R + (-rim_local_y - 2.0 * cs), 0.0);
    let load2 = open_cavity_load(
        &craft,
        com,
        pos_deep,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &open,
    );
    assert_eq!(
        load2.force,
        DVec3::ZERO,
        "swamped over the rim ⇒ no open buoyancy"
    );

    // Contrast (WI 711): a *sealed* hull keeps full displacement even fully submerged.
    let sealed = sealed_box(5, Material::ALUMINIUM);
    let smp = sealed.mass_properties().unwrap();
    let sealed_deep = buoyancy_wrench(
        &sealed,
        smp.center_of_mass,
        pos_deep,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        rho,
        g,
        &enclosed_cells(&sealed),
    );
    assert!(
        sealed_deep.force.length() > 0.0,
        "a sealed hull still displaces when deep (open ≠ sealed)"
    );
}

#[test]
fn open_cavity_load_is_zero_in_vacuum_and_for_a_sealed_hull() {
    let craft = open_box(5, Material::ALUMINIUM);
    let open = open_cavity(&craft);
    let pos = DVec3::new(0.0, SURFACE_R, 0.0);
    // Vacuum (zero density) ⇒ no force.
    let vac = open_cavity_load(
        &craft,
        DVec3::ZERO,
        pos,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        0.0,
        9.81,
        &open,
    );
    assert_eq!(vac.force, DVec3::ZERO);
    // A sealed hull has an empty cavity ⇒ no open load (sealed buoyancy unchanged).
    let sealed_open = open_cavity(&sealed_box(5, Material::ALUMINIUM));
    let load = open_cavity_load(
        &craft,
        DVec3::ZERO,
        pos,
        DQuat::IDENTITY,
        SURFACE_R,
        0.0,
        1025.0,
        9.81,
        &sealed_open,
    );
    assert_eq!(load.force, DVec3::ZERO);
}
