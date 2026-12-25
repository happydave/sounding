use super::*;
use crate::surface::SurfaceMaterial;
use crate::terrain::Terrain;
use crate::voxel::{
    Device, DeviceKind, Material, Part, PartKind, RimSpec, SuspensionSpec, TireSpec, Voxel,
    VoxelCraft,
};
use glam::IVec3;

/// One complete wheel station (suspension + rim + tire sharing `id`) at `mount` — the
/// component successor to the retired legacy monolithic-wheel fixtures (WI 847), encoding the
/// WI 630 split exactly: rim = radius − 0.3·radius (the IEEE-exact subtraction form),
/// tire profile = 0.3·radius, suspension travel = rest_length (massless strut), and the
/// wheel's unsprung `mass` split evenly across rim + tire (only the total reaches
/// `compose_wheel`). All fixtures drive; `steer` picks the steer group.
fn wheel_station(
    id: u32,
    mount: DVec3,
    mass: f64,
    radius: f64,
    rest_length: f64,
    steer: bool,
) -> [Part; 3] {
    let profile = 0.3 * radius;
    [
        Part {
            mount,
            mass: 0.0,
            kind: PartKind::Suspension(SuspensionSpec {
                rest_length,
                travel: rest_length,
                rigid: false,
            }),
            station: Some(id),
        },
        Part {
            mount,
            mass: 0.5 * mass,
            kind: PartKind::Rim(RimSpec {
                radius: radius - profile,
                drive: true,
                steer,
            }),
            station: Some(id),
        },
        Part {
            mount,
            mass: 0.5 * mass,
            kind: PartKind::Tire(TireSpec::new(profile)),
            station: Some(id),
        },
    ]
}

/// A 3×5 voxel chassis (the rover-scene block) with a component wheel station at each of
/// the four corners (front pair steering, all driving; 40 kg unsprung per corner, the
/// rover core's 0.35 m radius / 0.35 m ride height).
pub(super) fn chassis_with_stations() -> VoxelCraft {
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mounts = [
        (DVec3::new(-1.0, -0.2, -2.0), false), // rear-left: drive only
        (DVec3::new(1.0, -0.2, -2.0), false),  // rear-right: drive only
        (DVec3::new(-1.0, -0.2, 2.0), true),   // front-left: drive + steer
        (DVec3::new(1.0, -0.2, 2.0), true),    // front-right: drive + steer
    ];
    for (id, (mount, steer)) in mounts.into_iter().enumerate() {
        craft
            .parts
            .extend(wheel_station(id as u32, mount, 40.0, 0.35, 0.35, steer));
    }
    craft
}

#[test]
fn tire_spec_defaults_match_core_slip_constants() {
    // The TireSpec defaults must reproduce the rover core's slip constants and unit grip, or a
    // migrated wheel would not drive identically (WI 630 behaviour preservation).
    let t = TireSpec::new(0.1);
    assert_eq!(t.slip_long, C_LONG);
    assert_eq!(t.slip_lat, C_LAT);
    assert_eq!(t.grip_scale, 1.0);
}

#[test]
fn incomplete_station_is_not_a_wheel() {
    // A station missing its tire is not a complete wheel; a build whose only "wheels" are
    // incomplete stations is not a rover (WI 630 invalid-station handling).
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mount = DVec3::new(-1.0, -0.2, -2.0);
    let [susp, rim, _tire] = wheel_station(0, mount, 40.0, 0.35, 0.35, false);
    craft.parts.push(susp);
    craft.parts.push(rim);
    // No tire → station incomplete → no wheel → not a rover.
    assert!(assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81).is_none());
}

#[test]
fn station_without_suspension_is_a_valid_wheel() {
    // A station with just a rim + tire (no suspension placed) is a valid wheel that rides on the
    // tire's compliance — suspension is optional (WI 630, the user's no-suspension authoring).
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (mount, steer)) in [
        (DVec3::new(-1.0, -0.2, -2.0), false),
        (DVec3::new(1.0, -0.2, -2.0), false),
        (DVec3::new(-1.0, -0.2, 2.0), true),
        (DVec3::new(1.0, -0.2, 2.0), true),
    ]
    .into_iter()
    .enumerate()
    {
        let id = id as u32;
        craft.parts.push(Part {
            mount,
            mass: 20.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.25,
                drive: true,
                steer,
            }),
            station: Some(id),
        });
        craft.parts.push(Part {
            mount,
            mass: 20.0,
            kind: PartKind::Tire(TireSpec {
                stiffness: 2.0e5,
                ..TireSpec::new(0.1)
            }),
            station: Some(id),
        });
    }
    let asm = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81)
        .expect("rim+tire stations ⇒ rover even without suspension");
    assert_eq!(asm.rover.wheels.len(), 4);
    assert!(asm.rover.wheels.iter().all(|w| w.rigid_suspension));
}

/// The 3×5 four-station editor-scale chassis (rim default, all-drive, front-steer) used by the
/// stability fixtures — just the craft, before placement (WI 765 extracted it so the analytic-sphere
/// acceptance test can reuse the exact shipping build on a [`SurfacePatch`]).
fn station_craft(susp: SuspensionSpec, tire: TireSpec) -> VoxelCraft {
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mounts = [
        (DVec3::new(-1.0, -0.2, -2.0), false),
        (DVec3::new(1.0, -0.2, -2.0), false),
        (DVec3::new(-1.0, -0.2, 2.0), true),
        (DVec3::new(1.0, -0.2, 2.0), true),
    ];
    for (id, (mount, steer)) in mounts.into_iter().enumerate() {
        let id = id as u32;
        craft.parts.push(Part {
            mount,
            mass: 0.0,
            kind: PartKind::Suspension(susp),
            station: Some(id),
        });
        craft.parts.push(Part {
            mount,
            mass: 20.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.25,
                drive: true,
                steer,
            }),
            station: Some(id),
        });
        craft.parts.push(Part {
            mount,
            mass: 20.0,
            kind: PartKind::Tire(tire),
            station: Some(id),
        });
    }
    craft
}

/// A 3×5 chassis built as four component stations with the given suspension + tire (rim default,
/// all-drive, front-steer), assembled resting just above flat terrain (WI 630 Phase B helper).
fn station_assembly(susp: SuspensionSpec, tire: TireSpec, terrain: &Terrain) -> RoverAssembly {
    let craft = station_craft(susp, tire);
    let ground = terrain.height(0.0, 0.0);
    assemble_rover(&craft, DVec3::new(0.0, ground + 0.9, 0.0), 9.81).expect("stations ⇒ rover")
}

#[test]
fn series_stiffness_is_softer_than_either_spring() {
    // The series combination is always softer than the softer spring, and an effectively rigid
    // tire leaves the suspension spring essentially unchanged (WI 630).
    let s = series_stiffness(1.0e5, 3.0e4);
    // Softer than the softer of the two springs (3e4, which is already < 1e5).
    assert!(s < 3.0e4);
    let rigid = series_stiffness(1.0e5, 1.0e9);
    assert!((rigid - 1.0e5).abs() / 1.0e5 < 1e-3);
}

#[test]
fn softer_tire_takes_more_of_the_sag() {
    // The ride rate is set by the strut's sag share (WI 3179): a softer tire takes a larger share of the
    // same sag and the strut a smaller one, so the body rests at the same height. Below the floor
    // (`TIRE_TO_SUSPENSION_RATIO + 1` times the ride rate) tires size alike, so a very soft one cannot
    // wallow (WI 631b).
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let settle = |rate: f64| {
        let tire = TireSpec {
            stiffness: rate,
            ..TireSpec::new(0.1)
        };
        let mut rover = station_assembly(SuspensionSpec::new(), tire, &terrain).rover;
        // Set down with its tires just touching: the fixture's fixed spawn height buries a soft tire's
        // longer strut, and the launch can tip the chassis onto its hull.
        rover.body.position.y = rover
            .wheels
            .iter()
            .map(|w| {
                let hub = rover.body.position + w.mount;
                terrain.height(hub.x, hub.z) + w.radius + w.rest_length - w.mount.y
            })
            .fold(f64::NEG_INFINITY, f64::max);
        for _ in 0..6_000 {
            rover.step(&terrain, DT);
        }
        assert!(rover.body.position.is_finite());
        // The fixture's wheels sit off its centre of mass, so the corners carry unequal loads: the
        // tires' mean compression is the share of the sag they take.
        let tire_compression = rover
            .wheels
            .iter()
            .map(|w| {
                let hub = rover.body.position + rover.body.orientation * w.mount;
                terrain.height(hub.x, hub.z) + w.radius - (hub.y - w.axle_drop)
            })
            .sum::<f64>()
            / rover.wheels.len() as f64;
        (
            rover.body.position.y,
            tire_compression,
            rover.wheels[0].tire_stiffness,
        )
    };
    let (stiff_y, stiff_tire, _) = settle(TireSpec::default_stiffness());
    let (soft_y, soft_tire, _) = settle(1.2e4);
    assert!(
        soft_tire > stiff_tire + 0.003,
        "a softer tire did not take more of the sag: {soft_tire:.4} vs {stiff_tire:.4} m"
    );
    assert!(
        (soft_y - stiff_y).abs() < 0.002,
        "the body's height changed with the tire: {soft_y:.4} vs {stiff_y:.4} m"
    );
    let (a_y, _, a_rate) = settle(5.0e3);
    let (b_y, _, b_rate) = settle(3.0e3);
    assert_eq!(a_rate, b_rate, "below-floor tires sized apart");
    assert!(
        (a_y - b_y).abs() < 0.001,
        "below-floor tires should ride alike: {a_y:.4} vs {b_y:.4} m"
    );
}

/// A hanging wheel stays on its droop stop while the chassis is lifted (WI 3262). The stop holds the
/// axle in the frame it was solved in, the hub's predicted end-of-step height, and the stored drop then
/// follows the chassis as it was integrated, so after a step the axle hangs below the stop by exactly
/// the chassis's extra rise over the prediction, `Δv·dt` (2.7 µm at 1 g), not by `v·dt` (2.6 mm at
/// 5 m/s) as a stop against the start-of-step hub leaves it.
#[test]
fn a_lifted_rover_carries_its_wheels_on_the_droop_stops() {
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    rover.body.position.y += 5.0;
    let weight = rover.gravity
        * (rover.body.mass + rover.wheels.iter().map(|w| w.unsprung_mass).sum::<f64>());
    let mut rise = 0.0;
    for _ in 0..(0.5 / DT).round() as usize {
        let v0 = rover.body.velocity.y;
        rover.external_force = DVec3::Y * 2.0 * weight;
        rover.step(&terrain, DT);
        rise = (rover.body.velocity.y - v0) * DT;
    }
    assert!(
        rover.body.velocity.y > 4.0 && rise > 1e-6,
        "lifted at {:.2} m/s, {rise:.3e} m over the prediction",
        rover.body.velocity.y
    );
    for (i, w) in rover.wheels.iter().enumerate() {
        let stretch = w.axle_drop - (w.rest_length + w.suspension_travel);
        assert!(
            (stretch - rise).abs() < 1e-8,
            "wheel {i} hangs {stretch:.3e} m below its droop stop, against {rise:.3e} m"
        );
    }
}

/// The tires carry the rover's weight across the grade, steadily, while it rolls down a 30 % grade
/// (WI 3262). From 4 s to 8 s:
/// - their mean total load is within 1 % of `(M + Σm_u)·g·cos θ` (the chassis mass counts the wheels,
///   and each axle carries its own unsprung mass). Against the start-of-step hub, the axle's strut spring
///   would drop `k·v·dt` of each tire's load on a chassis descending at `v`;
/// - every substep's total is within 25 % of it: a tire that touches on alternate steps, or is damped
///   on its vertical speed rather than its ground-relative one, hops;
/// - the tire springs' compression against the ground under each hub carries the load within 2 %: a tire
///   meeting the ground under the start-of-step hub rides `v·tan θ·dt` high.
#[test]
fn the_tires_carry_the_weight_rolling_down_a_steep_grade() {
    use crate::terrain::Ramp;
    let angle = 0.3_f64.atan();
    let terrain = Terrain {
        amplitude: 0.0,
        ramp: Some(Ramp {
            center_x: 0.0,
            half_width: 1.0e3,
            start_z: -1.0e3,
            run: 2.0e3,
            angle,
        }),
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    rover.body.position.y = rover
        .wheels
        .iter()
        .map(|w| {
            let hub = rover.body.position + w.mount;
            terrain.height(hub.x, hub.z) + w.radius + w.rest_length - w.mount.y
        })
        .fold(f64::NEG_INFINITY, f64::max);
    let expected = rover.gravity
        * angle.cos()
        * (rover.body.mass + rover.wheels.iter().map(|w| w.unsprung_mass).sum::<f64>());
    let (mut sum, mut springs, mut n) = (0.0, 0.0, 0);
    let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
    for k in 0..(8.0 / DT).round() as usize {
        rover.step(&terrain, DT);
        if (k + 1) as f64 * DT < 4.0 {
            continue;
        }
        let r = DMat3::from_quat(rover.body.orientation);
        // The tire springs' load at each axle's compression against the ground under its hub.
        springs += rover
            .wheels
            .iter()
            .map(|w| {
                let hub = rover.body.position + r * w.mount;
                let k_t = w
                    .tire_stiffness
                    .min((TIRE_OMEGA_DT_MAX / DT).powi(2) * w.unsprung_mass);
                k_t * (terrain.height(hub.x, hub.z) + w.radius - (hub.y - w.axle_drop))
            })
            .sum::<f64>();
        sum += rover.last_total_normal;
        low = low.min(rover.last_total_normal);
        high = high.max(rover.last_total_normal);
        n += 1;
    }
    assert!(
        rover.body.velocity.y < -1.0,
        "descending at {:.2} m/s",
        rover.body.velocity.y
    );
    let load = sum / n as f64;
    assert!(
        (load - expected).abs() < 0.01 * expected,
        "the tires carry {load:.1} N against {expected:.1} N"
    );
    assert!(
        low > 0.75 * expected && high < 1.25 * expected,
        "the tire load ranges {low:.1} to {high:.1} N against {expected:.1} N"
    );
    let springs = springs / n as f64;
    assert!(
        (springs - load).abs() < 0.02 * load,
        "the tires' compression carries {springs:.1} N against their load {load:.1} N"
    );
}

/// The 0.3 m `-- rover` slab's sprung corner, at `gravity`.
fn rover_corner(gravity: f64) -> CornerSpec {
    let sprung = 652.8 - 4.0 * 4.8;
    CornerSpec {
        rigid: false,
        corner_mass: sprung / 4.0,
        unsprung_mass: 4.8,
        corner_load: sprung / 4.0 * gravity,
        static_load: 652.8 / 4.0 * gravity,
        rest_length: 0.105,
        profile: 0.2025,
        tire_rate: 5.0e4,
        mounts: 6.033 / (sprung / 4.0),
        dt: SUBSTEP_DT,
    }
}

/// The quarter-car of a sized sprung corner: its ride frequency and heave ζ, as the audit reads them.
fn sized_ride(c: &CornerSpec, s: &CornerSizing) -> (f64, f64) {
    let tire_damping = 2.0 * TIRE_DAMPING_RATIO * (s.tire_stiffness * c.unsprung_mass).sqrt();
    let q = quarter_car(
        c.corner_mass,
        c.unsprung_mass,
        s.stiffness,
        s.damping,
        s.tire_stiffness,
        tire_damping,
    );
    (q.ride, q.heave_zeta)
}

#[test]
fn a_sprung_corner_rides_at_its_geometric_frequency() {
    for g in [9.81, 1.62] {
        let c = rover_corner(g);
        let s = size_corner(&c);
        assert!(!s.ride_bound, "the rover's corner is ride-bound at g {g}");
        let (ride, zeta) = sized_ride(&c, &s);
        let law = (g / (0.25 * c.rest_length)).sqrt();
        assert!(
            (ride / law - 1.0).abs() <= 0.05,
            "ride {ride:.3} rad/s against the law's {law:.3} at g {g}"
        );
        assert!((zeta - 0.7).abs() <= 0.05, "heave ζ {zeta:.3} at g {g}");
    }
}

#[test]
fn a_rigid_corner_rides_on_its_tire_in_series_with_the_strut() {
    // The tire's geometric rate is a fifth of the strut's, so the series correction is a sixth.
    let g = 9.81;
    let geometric = RIGID_STRUT_STIFFNESS / 5.0;
    let share_profile = tire_sag_share(1.0e5) * 0.1;
    let c = CornerSpec {
        rigid: true,
        corner_mass: geometric * share_profile / g,
        unsprung_mass: 0.0,
        corner_load: geometric * share_profile,
        static_load: geometric * share_profile,
        rest_length: 0.1,
        profile: 0.1,
        tire_rate: 1.0e5,
        mounts: 1.0e-4,
        dt: SUBSTEP_DT,
    };
    let s = size_corner(&c);
    assert!(!s.ride_bound);
    let series = series_stiffness(s.stiffness, s.tire_stiffness);
    let ride = (series / c.corner_mass).sqrt();
    let law = (g / share_profile).sqrt();
    assert!(
        (ride / law - 1.0).abs() <= 0.05,
        "ride {ride:.3} rad/s against the law's {law:.3}"
    );
    let zeta = s.damping / (2.0 * ride * c.corner_mass);
    assert!((zeta - 0.7).abs() <= 0.05, "heave ζ {zeta:.3}");
}

#[test]
fn a_soft_tire_sags_at_most_a_quarter_of_its_profile() {
    assert_eq!(tire_sag_share(2.0e3), 0.25);
    assert_eq!(tire_sag_share(0.0), 0.25);
    assert_eq!(tire_sag_share(-1.0), 0.25);
    let g = 9.81;
    let c = CornerSpec {
        rigid: true,
        corner_mass: 10.0,
        unsprung_mass: 0.0,
        corner_load: 10.0 * g,
        static_load: 10.0 * g,
        rest_length: 0.03,
        profile: 0.1,
        tire_rate: 2.0e3,
        mounts: 1.0,
        dt: SUBSTEP_DT,
    };
    let s = size_corner(&c);
    assert!(!s.ride_bound);
    let sag = c.static_load / series_stiffness(s.stiffness, s.tire_stiffness);
    assert!(
        (sag / c.profile - 0.25).abs() < 1e-6,
        "the tire sags {:.4} of its profile",
        sag / c.profile
    );
}

#[test]
fn the_substep_bounds_a_corner_and_flags_it() {
    let g = 9.81;
    let omega_max = TIRE_OMEGA_DT_MAX / SUBSTEP_DT;
    // A long, heavy corner on a light axle: its law asks for more than the axle ceiling.
    let heavy = CornerSpec {
        rigid: false,
        corner_mass: 100.0,
        unsprung_mass: 0.05,
        corner_load: 100.0 * g,
        static_load: 100.05 * g,
        rest_length: 0.01,
        profile: 0.05,
        tire_rate: 5.0e4,
        mounts: 0.03,
        dt: SUBSTEP_DT,
    };
    let s = size_corner(&heavy);
    let ceiling = omega_max * omega_max * heavy.unsprung_mass;
    assert!(s.ride_bound);
    assert_eq!(s.stiffness, ceiling);
    assert_eq!(s.tire_stiffness, ceiling);
    // A light chassis on its mounts: the damper is held to the audit's margin.
    let light = CornerSpec {
        mounts: 100.0,
        ..rover_corner(g)
    };
    let s = size_corner(&light);
    assert!(s.ride_bound);
    let held = s.damping * light.mounts * SUBSTEP_DT;
    assert!(
        (held - RIDE_DAMPING_H_MAX).abs() < 1e-9,
        "c·Λ·h {held} against {RIDE_DAMPING_H_MAX}"
    );
    // A rigid corner on a light chassis: the series rate is held to the chassis ceiling.
    let rigid = CornerSpec {
        rigid: true,
        unsprung_mass: 0.0,
        mounts: 10.0,
        ..rover_corner(g)
    };
    let s = size_corner(&rigid);
    assert!(s.ride_bound);
    let series = series_stiffness(s.stiffness, s.tire_stiffness);
    let chassis_ceiling = omega_max * omega_max / rigid.mounts;
    assert!(
        (series / chassis_ceiling - 1.0).abs() < 1e-9,
        "series {series} against {chassis_ceiling}"
    );
    // A rigid corner on a light chassis whose rate is under the ceiling: only its damper is held.
    let damped = CornerSpec {
        rigid: true,
        corner_mass: 100.0,
        unsprung_mass: 0.0,
        corner_load: 590.0,
        static_load: 590.0,
        rest_length: 0.03,
        profile: 0.1,
        tire_rate: 5.0e4,
        mounts: 0.5,
        dt: SUBSTEP_DT,
    };
    let s = size_corner(&damped);
    let series = series_stiffness(s.stiffness, s.tire_stiffness);
    assert!(
        (series / 2.95e5 - 1.0).abs() < 1e-6,
        "series {series} is not the tire's geometric rate"
    );
    assert!(s.ride_bound);
    let held = s.damping * damped.mounts * SUBSTEP_DT;
    assert!(
        (held - RIDE_DAMPING_H_MAX).abs() < 1e-9,
        "c·Λ·h {held} against {RIDE_DAMPING_H_MAX}"
    );
    // No strut, or a rigid strut with no tire profile: finite, at the ceiling, flagged.
    for c in [
        CornerSpec {
            rest_length: 0.0,
            ..rover_corner(g)
        },
        CornerSpec {
            rigid: true,
            unsprung_mass: 0.0,
            profile: 0.0,
            ..rover_corner(g)
        },
    ] {
        let s = size_corner(&c);
        assert!(
            s.stiffness.is_finite() && s.damping.is_finite() && s.tire_stiffness.is_finite(),
            "{s:?}"
        );
        assert!(s.ride_bound, "{c:?}");
    }
    // A sprung corner with no tire profile: the tire takes the axle ceiling, and the strut still meets
    // the law in series with it.
    let flat = CornerSpec {
        profile: 0.0,
        ..rover_corner(g)
    };
    let s = size_corner(&flat);
    assert_eq!(s.tire_stiffness, omega_max * omega_max * flat.unsprung_mass);
    assert!(s.stiffness.is_finite() && s.damping.is_finite());
    assert!(!s.ride_bound);
}

#[test]
fn tire_contact_tracks_ground_contact() {
    // WI 642: a settled rover reports wheels in contact; lifted far above the terrain it reports
    // none. (The observability flag the telemetry exposes.)
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    assert!(
        rover.wheels.iter().any(|w| w.tire_contact),
        "a settled rover should have at least one wheel in contact"
    );

    // Lift it far above the terrain and step: no wheel should report contact.
    rover.body.position.y += 1_000.0;
    rover.step(&terrain, DT);
    assert!(
        rover.wheels.iter().all(|w| !w.tire_contact),
        "a high-airborne rover should have no wheel in contact"
    );
}

#[test]
fn traction_control_rolls_off_above_target() {
    // WI 651: full torque at/below the target slip, a smooth roll-off above, symmetric in sign.
    assert_eq!(traction_control(0.0), 1.0);
    assert_eq!(traction_control(TC_SLIP_TARGET), 1.0);
    let mid = traction_control(TC_SLIP_TARGET + TC_SLIP_WIDTH);
    assert!(
        (mid - 0.5).abs() < 1e-6,
        "one width past target halves the torque"
    );
    assert!(
        traction_control(1.0) < mid,
        "rolls off further with more slip"
    );
    assert!(
        traction_control(10.0) < 0.05,
        "huge slip → almost no drive torque"
    );
    assert_eq!(
        traction_control(-0.5),
        traction_control(0.5),
        "lock-up symmetric"
    );
}

#[test]
fn traction_control_hooks_up_a_floored_launch() {
    // WI 651: a torque far above the traction limit accelerates the rover (hooks up) with bounded
    // slip, instead of spinning the wheel out toward MAX_WHEEL_SPIN.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    for _ in 0..1_500 {
        for w in &mut rover.wheels {
            w.drive_torque = 3.0e3;
        }
        rover.step(&terrain, DT);
    }
    let speed = rover.body.velocity.length();
    let peak_slip = rover
        .wheels
        .iter()
        .map(|w| w.slip_ratio.abs())
        .fold(0.0, f64::max);
    assert!(speed > 1.0, "it hooks up and accelerates: speed {speed:.2}");
    assert!(
        peak_slip < 3.0,
        "traction control caps the wheelspin: slip {peak_slip:.2}"
    );
}

#[test]
fn slip_ratio_reflects_wheelspin() {
    // WI 650: a settled rover with a huge drive torque spins its wheels far faster than it moves,
    // so the slip ratio runs high (wheelspin); a freshly settled, undriven rover has ~no slip.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    assert!(
        rover.wheels.iter().all(|w| w.slip_ratio.abs() < 0.2),
        "an idle settled rover barely slips: {:?}",
        rover
            .wheels
            .iter()
            .map(|w| w.slip_ratio)
            .collect::<Vec<_>>()
    );
    // Floor it: a large torque spins the wheels out.
    for _ in 0..400 {
        for w in &mut rover.wheels {
            w.drive_torque = 5.0e4;
        }
        rover.step(&terrain, DT);
    }
    assert!(
        rover.wheels.iter().any(|w| w.slip_ratio > 0.5),
        "a hard launch spins the wheels (high slip): {:?}",
        rover
            .wheels
            .iter()
            .map(|w| w.slip_ratio)
            .collect::<Vec<_>>()
    );
}

#[test]
fn assembled_tire_is_stiffer_than_the_suspension() {
    // WI 631b ride pass: the real-world ordering (tire stiffer than the spring) must hold after
    // assembly at any build scale, even when the authored tire is softer than the mass-sized
    // suspension — otherwise the body wallows on a soft tire. A too-soft authored tire is floored.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let soft_tire = TireSpec {
        stiffness: 1.0e4, // absurdly soft — must be floored above the suspension
        ..TireSpec::new(0.1)
    };
    let rover = station_assembly(SuspensionSpec::new(), soft_tire, &terrain).rover;
    for w in &rover.wheels {
        let k_ceiling = (TIRE_OMEGA_DT_MAX / SUBSTEP_DT).powi(2) * w.unsprung_mass;
        let expected = (TIRE_TO_SUSPENSION_RATIO * w.stiffness).min(k_ceiling);
        assert!(
            w.tire_stiffness >= expected - 1.0,
            "tire not floored above the spring: k_tire {} < {}× k_susp {}",
            w.tire_stiffness,
            TIRE_TO_SUSPENSION_RATIO,
            w.stiffness
        );
    }
}

#[test]
fn rigid_suspension_rides_on_tire_without_tunnelling() {
    // A rigid strut has no spring travel of its own; the wheel must still rest on the tire's
    // compliance rather than tunnelling through the ground (WI 630, the user's no-suspension case).
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let tire = TireSpec {
        stiffness: 2.0e5,
        ..TireSpec::new(0.1)
    };
    let mut rover = station_assembly(SuspensionSpec::rigid(0.35), tire, &terrain).rover;
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        rover.height_above_terrain(&terrain) > 0.0,
        "rigid-strut rover sank through the ground: h = {}",
        rover.height_above_terrain(&terrain)
    );
}

#[test]
fn grippier_tire_corners_harder_than_a_slick() {
    // More tire grip → a higher sustainable lateral force → a tighter turn (higher yaw rate) at
    // the same speed and steer (WI 630). Both stay finite and upright (no spin-out launch).
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let peak_yaw = |grip: f64| {
        let tire = TireSpec {
            grip_scale: grip,
            ..TireSpec::new(0.1)
        };
        let asm = station_assembly(SuspensionSpec::new(), tire, &terrain);
        let (mut rover, drive) = (asm.rover, asm.drive);
        let mass = rover.body.mass;
        for &i in &drive {
            rover.wheels[i].drive_torque = mass * 1.5;
        }
        for _ in 0..4_000 {
            rover.step(&terrain, DT); // reach a moderate speed
        }
        // A gentle steady steer (a wide turn) — well below the provoked-rollover regime, so the
        // only variable is how hard the tire can hold the corner.
        rover.wheels[2].steer = 0.1;
        rover.wheels[3].steer = 0.1;
        let mut peak = 0.0_f64;
        for _ in 0..8_000 {
            rover.step(&terrain, DT);
            assert!(rover.body.position.is_finite());
            peak = peak.max(rover.body.angular_velocity().y.abs());
        }
        assert!(body_up(&rover).y > 0.8, "rover rolled during the grip test");
        peak
    };
    let grippy = peak_yaw(1.3);
    let slick = peak_yaw(0.5);
    assert!(
        grippy > slick * 1.15,
        "grippier tire did not corner harder: grippy yaw {grippy:.3} vs slick {slick:.3}"
    );
}

#[test]
fn extreme_tire_grip_stays_within_kraken_bounds() {
    // The grip multiplier must not break the kraken bounds at either extreme: driving hard over
    // bumps with very low and very high grip stays finite with bounded spin (WI 630 stability gate).
    let terrain = Terrain {
        amplitude: 0.5,
        ..Default::default()
    };
    for grip in [0.3, 2.0] {
        let tire = TireSpec {
            grip_scale: grip,
            ..TireSpec::new(0.1)
        };
        let asm = station_assembly(SuspensionSpec::new(), tire, &terrain);
        let (mut rover, drive) = (asm.rover, asm.drive);
        // Moderate drive (WI 651): traction control lets the rover reach real speed, so the prior
        // 2500 N·m (which spun the wheels out and crawled) now flings it over the bumps. A gentler
        // torque keeps it driving hard-but-bounded — the kraken gate this test guards.
        for &i in &drive {
            rover.wheels[i].drive_torque = 600.0;
        }
        let mut max_omega = 0.0_f64;
        for step in 0..20_000 {
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite() && rover.body.velocity.is_finite(),
                "grip {grip}: non-finite at step {step}"
            );
            if step > 1_000 {
                max_omega = max_omega.max(rover.body.angular_velocity().length());
            }
        }
        assert!(
            max_omega < 6.0,
            "grip {grip}: tumbled over bumps, max_omega = {max_omega}"
        );
    }
}

#[test]
fn light_rover_drives_roughly_straight_and_can_be_rolled() {
    // The inertia-scaled angular drag (WI 630) must leave a *light* editor-scale build both
    // drivable (tracks roughly straight under symmetric throttle) and rollable (a hard turn at
    // speed tips it) — the old absolute drag did the first by pinning the second ("magical force").
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let light = || {
        let s = 0.1;
        let mut craft = VoxelCraft::new(s);
        for x in 0..4 {
            for z in 0..6 {
                craft.voxels.push(Voxel {
                    cell: IVec3::new(x, 0, z),
                    material: Material::COMPOSITE,
                });
            }
        }
        for (cx, cz, st) in [(0, 0, false), (3, 0, false), (0, 5, true), (3, 5, true)] {
            let mount = DVec3::new((cx as f64 + 0.5) * s, -0.05, (cz as f64 + 0.5) * s);
            let id = craft.parts.len() as u32;
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Suspension(SuspensionSpec::for_cell_size(s)),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Rim(RimSpec {
                    radius: 0.1,
                    drive: true,
                    steer: st,
                }),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Tire(TireSpec::new(0.05)),
                station: Some(id),
            });
        }
        let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
        let drop = asm
            .rover
            .wheels
            .iter()
            .map(|w| w.rest_length + w.radius - w.mount.y)
            .fold(0.0_f64, f64::max);
        let mut rover = asm.rover;
        rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);
        (rover, asm.drive, asm.steer)
    };

    // Drivable: symmetric throttle tracks roughly straight (small lateral drift) and stays upright.
    let (mut rover, drive, _) = light();
    let mass = rover.body.mass;
    for _ in 0..16_000 {
        for &i in &drive {
            rover.wheels[i].drive_torque = mass * 2.0;
        }
        rover.step(&terrain, DT);
    }
    assert!(
        rover.body.position.z > 1.0,
        "light rover did not drive forward"
    );
    assert!(
        rover.body.position.x.abs() < 0.5 * rover.body.position.z,
        "light rover wandered badly: x={:.2} z={:.2}",
        rover.body.position.x,
        rover.body.position.z
    );
    assert!(
        body_up(&rover).y > 0.9,
        "light rover should stay upright cruising"
    );

    // Rollable: a *tippy* light build (tall + narrow, grippy slicks) tips on a hard turn at speed.
    // Before the inertia-scaled drag this same light build was pinned upright (the "magical force").
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for y in 0..4 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(0, y, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (cz, st) in [(0, false), (4, true)] {
        for dx in [-0.25, 0.25] {
            let mount = DVec3::new(dx, -0.05, (cz as f64 + 0.5) * s);
            let id = craft.parts.len() as u32;
            // Sprung (suspended) wheels: a light, tall-narrow build on real suspension is the
            // roll-prone case the WI 611 relaxed damper must still allow to tip.
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Suspension(SuspensionSpec::for_cell_size(s)),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Rim(RimSpec {
                    radius: 0.1,
                    drive: true,
                    steer: st,
                }),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                // Grippy slick: high grip generates the lateral force that tips a tall build.
                kind: PartKind::Tire(TireSpec {
                    grip_scale: 1.6,
                    ..TireSpec::new(0.05)
                }),
                station: Some(id),
            });
        }
    }
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let drop = asm
        .rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    let mut rover = asm.rover;
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);
    let tip_mass = rover.body.mass;
    for &i in &asm.drive {
        rover.wheels[i].drive_torque = tip_mass * 6.0;
    }
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    for &i in &asm.steer {
        rover.wheels[i].steer = 0.6;
    }
    let mut min_up_y = 1.0_f64;
    for _ in 0..16_000 {
        rover.step(&terrain, DT);
        min_up_y = min_up_y.min(body_up(&rover).y);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        min_up_y < 0.6,
        "tippy light rover could not be rolled by a hard turn at speed: min up.y = {min_up_y}"
    );
}

#[test]
fn shear_on_landing_is_speed_graded() {
    // A gentle touchdown shears nothing; a hard fall shears every wheel (WI 630 fall damage). The
    // default rated shear speed is BASE_SHEAR_SPEED (8 m/s), so 2 m/s is safe and 50 m/s is fatal.
    let make = || {
        let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, 100.0, DMat3::IDENTITY);
        let wheels = vec![
            Wheel::new(DVec3::new(-1.0, -0.2, -1.0)),
            Wheel::new(DVec3::new(1.0, -0.2, -1.0)),
            Wheel::new(DVec3::new(-1.0, -0.2, 1.0)),
            Wheel::new(DVec3::new(1.0, -0.2, 1.0)),
        ];
        Rover::new(body, wheels, 9.81)
    };
    let mut soft = make();
    assert!(soft.shear_on_landing(2.0).sheared.is_empty());
    let mut hard = make();
    assert_eq!(hard.shear_on_landing(50.0).sheared.len(), 4);
    assert!(hard.wheels.iter().all(|w| w.inert));
}

// --- WI 631c: wheels as colliders (attribution) ---

/// A four-wheel rover with a real tire profile (rim_radius < radius) for attribution tests.
fn collider_rover() -> Rover {
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, 100.0, DMat3::IDENTITY);
    let wheels = vec![
        Wheel::new(DVec3::new(-1.0, -0.2, -1.0)),
        Wheel::new(DVec3::new(1.0, -0.2, -1.0)),
        Wheel::new(DVec3::new(-1.0, -0.2, 1.0)),
        Wheel::new(DVec3::new(1.0, -0.2, 1.0)),
    ];
    let mut r = Rover::new(body, wheels, 9.81);
    for w in &mut r.wheels {
        w.radius = 0.35;
        w.rim_radius = 0.20; // a 0.15 m tire profile band
    }
    r
}

#[test]
fn wheel_collider_boxes_are_live_wheels_at_hub() {
    let com = DVec3::new(0.0, 0.0, 0.0);
    let mut r = collider_rover();
    let boxes = r.wheel_collider_boxes(com);
    assert_eq!(boxes.len(), 4, "one proxy per live wheel");
    // Box centre sits at mount+com; half-extents are (frac·radius, radius, radius).
    assert_eq!(boxes[0].center, r.wheels[0].mount + com);
    assert!((boxes[0].half_extents.y - 0.35).abs() < 1e-9);
    assert!((boxes[0].half_extents.x - WHEEL_HALF_WIDTH_FRAC * 0.35).abs() < 1e-9);
    // A sheared wheel contributes no collider.
    r.wheels[1].inert = true;
    assert_eq!(r.wheel_collider_boxes(com).len(), 3);
}

#[test]
fn classify_attributes_tire_rim_and_chassis() {
    let r = collider_rover();
    let com = DVec3::ZERO;
    // Identity orientation, body at origin → body frame == world frame.
    let mount = r.wheels[3].mount; // (1, -0.2, 1)
                                   // A point on the outer rolling surface (radial ≈ radius) → Tire(3).
    let tire_pt = mount + DVec3::new(0.0, -0.34, 0.0);
    assert_eq!(r.classify_contact_site(tire_pt, com), ContactSite::Tire(3));
    // A point within the rim band (radial < rim_radius) → Rim(3).
    let rim_pt = mount + DVec3::new(0.0, -0.15, 0.0);
    assert_eq!(r.classify_contact_site(rim_pt, com), ContactSite::Rim(3));
    // A point on the hull away from any wheel → Chassis.
    let hull_pt = DVec3::new(0.0, 0.5, 0.0);
    assert_eq!(r.classify_contact_site(hull_pt, com), ContactSite::Chassis);
}

#[test]
fn classify_is_orientation_aware() {
    // Roll the body 180° about Z (flip): a world point below the body maps to a wheel that is now
    // pointing up, so attribution is geometric in the body frame, not world-vertical.
    let mut r = collider_rover();
    r.body.orientation = DQuat::from_rotation_z(std::f64::consts::PI);
    let com = DVec3::ZERO;
    // World point near where wheel 3's hub now is (mount rotated): R·mount for a Z-flip negates x,y.
    let m = r.wheels[3].mount;
    let hub_world = DMat3::from_quat(r.body.orientation) * m;
    let tire_pt = hub_world + DVec3::new(0.0, 0.30, 0.0); // radial offset in world, still on the disc
    assert!(matches!(
        r.classify_contact_site(tire_pt, com),
        ContactSite::Tire(3) | ContactSite::Rim(3)
    ));
}

#[test]
fn impact_at_site_targets_the_named_wheel() {
    // A hard tire strike on wheel 2 fails only wheel 2; the others are untouched.
    let mut r = collider_rover();
    let out = r.impact_at_site(50.0, DVec3::new(0.0, 0.0, 1.0), ContactSite::Tire(2));
    assert_eq!(out.peak_wheel, Some(2));
    assert!(r.wheels[2].inert, "a 50 m/s strike shears wheel 2");
    assert!(
        !r.wheels[0].inert && !r.wheels[1].inert && !r.wheels[3].inert,
        "other wheels unaffected by a single-wheel strike"
    );
}

#[test]
fn impact_at_site_gentle_does_nothing_and_chassis_delegates() {
    let mut r = collider_rover();
    // Below the lowest rated band → no failure.
    let gentle = r.impact_at_site(0.5, DVec3::Z, ContactSite::Tire(0));
    assert!(gentle.sheared.is_empty() && gentle.blown_tires.is_empty());
    assert!(!r.wheels[0].inert);
    // A Chassis site delegates to the side-graded inference across facing wheels (non-empty on a
    // hard square hit).
    let chassis = r.impact_at_site(50.0, DVec3::new(0.0, 0.0, -1.0), ContactSite::Chassis);
    assert!(
        !chassis.sheared.is_empty(),
        "a hard chassis hit still shears via the WI 618 inference"
    );
}

#[test]
fn graded_impact_ladder_fails_components_in_severity_order() {
    // WI 631b: below the catastrophic mount shear (WI 618), an impact fails the soft components
    // first — tire, then rim, then damper — and only a hard enough hit shears the wheel off. A
    // hard landing applies the full (un-side-graded) demand, so the speed thresholds are crisp on
    // default fixtures (shear = BASE_SHEAR_SPEED).
    let make = || {
        let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, 100.0, DMat3::IDENTITY);
        let wheels = vec![
            Wheel::new(DVec3::new(-1.0, -0.2, -1.0)),
            Wheel::new(DVec3::new(1.0, -0.2, -1.0)),
        ];
        Rover::new(body, wheels, 9.81)
    };
    let s = BASE_SHEAR_SPEED;

    // Tire only (demand in (tire_burst, rim_bend) = (0.70, 0.82) · shear).
    let mut r = make();
    let o = r.shear_on_landing(0.76 * s);
    assert_eq!(o.blown_tires.len(), 2);
    assert!(o.bent_rims.is_empty() && o.blown_dampers.is_empty() && o.sheared.is_empty());
    assert!(r
        .wheels
        .iter()
        .all(|w| w.tire_blown && !w.rim_bent && !w.damper_blown && !w.inert));

    // Tire + rim (demand in (rim_bend, damper_fail) = (0.82, 0.92) · shear).
    let mut r = make();
    let o = r.shear_on_landing(0.87 * s);
    assert_eq!(o.blown_tires.len(), 2);
    assert_eq!(o.bent_rims.len(), 2);
    assert!(o.blown_dampers.is_empty() && o.sheared.is_empty());
    assert!(r
        .wheels
        .iter()
        .all(|w| w.tire_blown && w.rim_bent && !w.damper_blown && !w.inert));

    // Tire + rim + damper (demand in (damper_fail, shear) = (0.92, 1.0) · shear).
    let mut r = make();
    let o = r.shear_on_landing(0.96 * s);
    assert_eq!(o.blown_tires.len(), 2);
    assert_eq!(o.bent_rims.len(), 2);
    assert_eq!(o.blown_dampers.len(), 2);
    assert!(o.sheared.is_empty());
    assert!(r
        .wheels
        .iter()
        .all(|w| w.tire_blown && w.rim_bent && w.damper_blown && !w.inert));

    // Catastrophic: above the mount shear the wheel shears clean off (WI 618 unchanged).
    let mut r = make();
    let o = r.shear_on_landing(1.5 * s);
    assert_eq!(o.sheared.len(), 2);
    assert!(
        o.blown_tires.is_empty(),
        "a clean shear supersedes lesser failures"
    );
    assert!(r.wheels.iter().all(|w| w.inert));
}

#[test]
fn impact_failures_latch_and_do_not_compound() {
    // A failed component stays failed: re-hitting it at the same severity is a no-op (no compounding
    // grip loss, no duplicate report), but a harder hit can still escalate to the next component.
    let body = ActiveBody::new(DVec3::ZERO, DVec3::ZERO, 100.0, DMat3::IDENTITY);
    let mut r = Rover::new(body, vec![Wheel::new(DVec3::new(-1.0, -0.2, -1.0))], 9.81);
    let s = BASE_SHEAR_SPEED;
    assert_eq!(r.shear_on_landing(0.76 * s).blown_tires.len(), 1);
    let grip_after = r.wheels[0].grip_scale;
    let again = r.shear_on_landing(0.76 * s);
    assert!(again.blown_tires.is_empty(), "no second blowout report");
    assert_eq!(r.wheels[0].grip_scale, grip_after, "grip did not compound");
    // A harder hit escalates to the rim without re-blowing the (already blown) tire.
    let harder = r.shear_on_landing(0.87 * s);
    assert!(harder.blown_tires.is_empty());
    assert_eq!(harder.bent_rims.len(), 1);
}

#[test]
fn blown_tire_loses_grip_and_runs_on_the_rim() {
    // WI 631b: on an assembled (component) rover the rim radius is real, so a blown tire collapses
    // grip to a residual, drops the rolling radius to the rim (runs on the rim), and drags more.
    let craft = chassis_with_stations();
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81)
        .unwrap()
        .rover;
    let s = rover.wheels[0].shear_speed;
    let (grip0, radius0, rim, k0) = {
        let w = &rover.wheels[0];
        (w.grip_scale, w.radius, w.rim_radius, w.tire_stiffness)
    };
    assert!(rim < radius0, "rim radius is below the rolling radius");
    let o = rover.shear_on_landing(0.76 * s); // tire only
    assert_eq!(o.blown_tires.len(), 4);
    let w = &rover.wheels[0];
    assert!(w.tire_blown);
    assert!(
        w.grip_scale < grip0 && w.grip_scale > 0.0,
        "grip collapsed to a residual: {} -> {}",
        grip0,
        w.grip_scale
    );
    assert!((w.radius - rim).abs() < 1e-9, "now runs on the rim radius");
    assert!(w.rolling_scale > 1.0, "more rolling resistance");
    assert!(
        w.tire_stiffness > k0,
        "a blown tire runs rigid on the rim (no compliance): {k0} -> {}",
        w.tire_stiffness
    );
}

#[test]
fn bent_rim_and_blown_damper_change_the_corner() {
    // WI 631b: a hit between damper_fail and shear bends the rim (adds a steer/camber bias) and
    // blows the damper (cuts that corner's damping) without removing the wheel.
    let craft = chassis_with_stations();
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81)
        .unwrap()
        .rover;
    let s = rover.wheels[0].shear_speed;
    let damp0 = rover.wheels[0].damping;
    let o = rover.shear_on_landing(0.93 * s);
    assert_eq!(o.bent_rims.len(), 4);
    assert_eq!(o.blown_dampers.len(), 4);
    assert!(o.sheared.is_empty());
    let w = &rover.wheels[0];
    assert!(
        w.rim_bent && w.steer_bias.abs() > 0.0,
        "bent rim adds a steer bias"
    );
    assert!(
        w.damper_blown && w.damping < damp0 * 0.5,
        "damper cut: {} -> {}",
        damp0,
        w.damping
    );
}

#[test]
fn a_damaged_rover_stays_within_kraken_bounds() {
    // A rover with every corner damaged (tire blown — running on the rims — rim bent, damper blown)
    // must still drive over bumps finite and untumbled: a failure must never wake the kraken.
    let terrain = Terrain {
        amplitude: 0.3,
        ..Default::default()
    };
    let asm = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain);
    let (mut rover, drive) = (asm.rover, asm.drive);
    for _ in 0..3_000 {
        rover.step(&terrain, DT); // settle
    }
    let s = rover.wheels[0].shear_speed;
    let o = rover.shear_on_landing(0.93 * s); // damage every corner short of shearing
    assert!(o.sheared.is_empty());
    assert!(rover
        .wheels
        .iter()
        .all(|w| w.tire_blown && w.rim_bent && w.damper_blown));
    for &i in &drive {
        rover.wheels[i].drive_torque = rover.body.mass;
    }
    let mut max_omega = 0.0_f64;
    for step in 0..16_000 {
        rover.step(&terrain, DT);
        assert!(
            rover.body.position.is_finite() && rover.body.velocity.is_finite(),
            "damaged rover non-finite at step {step}"
        );
        if step > 1_000 {
            max_omega = max_omega.max(rover.body.angular_velocity().length());
        }
    }
    assert!(
        max_omega < 6.0,
        "damaged rover tumbled: max_omega = {max_omega}"
    );
    assert!(body_up(&rover).y > 0.5, "damaged rover flipped");
}

#[test]
fn driving_off_the_ramp_launches_the_rover_into_the_air() {
    // With a short (cell-scaled) suspension, a rover that drives up the wedge and off the lip
    // actually leaves the ground (WI 630 playtest fix + test ramp) — the wheels can no longer
    // reach down to stay glued. The rover catches real air and stays finite.
    use crate::terrain::Ramp;
    let terrain = Terrain {
        amplitude: 0.0,
        ramp: Some(Ramp {
            center_x: 0.0,
            half_width: 3.0,
            start_z: 4.0,
            run: 3.0,
            angle: 30.0_f64.to_radians(),
        }),
        ..Default::default()
    };
    let asm = station_assembly(
        SuspensionSpec::for_cell_size(0.5),
        TireSpec::new(0.1),
        &terrain,
    );
    let (mut rover, drive) = (asm.rover, asm.drive);
    let mass = rover.body.mass;
    rover.body.velocity = DVec3::new(0.0, 0.0, 8.0); // a running start toward the ramp
    for &i in &drive {
        rover.wheels[i].drive_torque = mass * 5.0;
    }
    let mut max_air = 0.0_f64;
    for step in 0..8_000 {
        rover.step(&terrain, DT);
        assert!(rover.body.position.is_finite(), "non-finite at step {step}");
        if step > 1_000 {
            max_air = max_air.max(rover.height_above_terrain(&terrain));
        }
    }
    assert!(
        max_air > 0.4,
        "rover did not launch off the ramp (max height above terrain = {max_air:.2} m)"
    );
}

#[test]
fn inverted_rover_rests_on_its_hull_not_its_wheels() {
    // WI 634 (the explicit playtest requirement): an upside-down rover rests on its **chassis**,
    // not bouncing on its (now airborne) wheels. The orientation-aware support fades the inverted
    // wheels to zero and the hull catches the body — it comes to rest, on the hull (hull loaded),
    // without tunnelling.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let craft = chassis_with_stations();
    let mut rover = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap().rover;
    rover.body.orientation = DQuat::from_rotation_x(std::f64::consts::PI);
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + 1.0, 0.0);
    for _ in 0..40_000 {
        rover.step(&terrain, DT);
    }
    assert!(
        body_up(&rover).y < -0.9,
        "stays inverted: up.y = {}",
        body_up(&rover).y
    );
    assert!(
        rover.body.velocity.y.abs() < 0.05,
        "still bouncing on its wheels: vy = {}",
        rover.body.velocity.y.abs()
    );
    assert!(
        rover.body.angular_velocity().length() < 0.1,
        "still rocking: om = {}",
        rover.body.angular_velocity().length()
    );
    assert!(
        rover.height_above_terrain(&terrain) > -0.5,
        "tunnelled: h = {}",
        rover.height_above_terrain(&terrain)
    );
    assert!(
        rover.hull_penetration > 1e-5,
        "is not actually resting on the hull (pen {})",
        rover.hull_penetration
    );
}

#[test]
fn rover_rests_cleanly_at_every_attitude() {
    // WI 634 handoff: as a rover tips, wheel support fades and the hull engages — there must be no
    // attitude band where neither supports (a free-drop gap / kraken). Dropped at every roll angle
    // from upright to inverted, it comes to rest, finite, with no residual bounce or spin.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let craft = chassis_with_stations();
    for deg in [0.0, 45.0, 90.0, 135.0, 180.0_f64] {
        let mut rover = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap().rover;
        rover.body.orientation = DQuat::from_rotation_z(deg.to_radians());
        rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + 1.2, 0.0);
        let (mut tail_vy, mut tail_om) = (0.0_f64, 0.0_f64);
        for step in 0..40_000 {
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite(),
                "{deg}°: non-finite at {step}"
            );
            if step > 36_000 {
                tail_vy = tail_vy.max(rover.body.velocity.y.abs());
                tail_om = tail_om.max(rover.body.angular_velocity().length());
            }
        }
        assert!(
            tail_vy < 0.05 && tail_om < 0.1,
            "{deg}°: did not settle (handoff gap?): vy {tail_vy:.3}, om {tail_om:.3}"
        );
        assert!(
            rover.height_above_terrain(&terrain) > -0.5,
            "{deg}°: tunnelled: h = {}",
            rover.height_above_terrain(&terrain)
        );
    }
}

#[test]
fn wheel_support_is_not_faded_on_slopes() {
    // WI 634: the support fade is a *tip-over* detector (relative to the terrain normal), not a
    // *slope* detector. Driving over rolling/sloped terrain, the wheels carry the body throughout —
    // the chassis never drops onto its hull (hull stays unloaded) — and it stays upright.
    let terrain = Terrain {
        amplitude: 0.5,
        ..Default::default()
    };
    let asm = station_assembly(
        SuspensionSpec::for_cell_size(0.5),
        TireSpec::new(0.1),
        &terrain,
    );
    let (mut rover, drive) = (asm.rover, asm.drive);
    let m = rover.body.mass;
    // A moderate drive (WI 651): with traction control the rover now actually accelerates to a
    // real speed instead of crawling on spun-out wheels, so a gentler torque exercises *driving*
    // over the slopes rather than wheelspin-limited crawling (which the old high torque relied on).
    for &i in &drive {
        rover.wheels[i].drive_torque = m * 0.5;
    }
    let mut max_pen = 0.0_f64;
    let mut min_up = 1.0_f64;
    for _ in 0..16_000 {
        rover.step(&terrain, DT);
        max_pen = max_pen.max(rover.hull_penetration);
        min_up = min_up.min(body_up(&rover).y);
    }
    assert!(
        max_pen < 0.05,
        "chassis dropped onto its hull on a slope (support wrongly faded): {max_pen:.4} m"
    );
    assert!(
        min_up > 0.7,
        "rover did not stay upright on the slopes: min up.y = {min_up:.2}"
    );
}

#[test]
fn hull_points_are_dense_orientation_general_and_bounded() {
    // WI 634: the hull contact set is sampled over the whole shell (not 4 corners) — many points,
    // with faces in **every** direction (top and bottom and sides) so an inverted/on-side rover
    // rests on it — and bounded independent of build size.
    let craft = chassis_with_stations();
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let pts = &asm.rover.hull_points;
    assert!(
        pts.len() > 8 && pts.len() <= 96,
        "dense, bounded: {}",
        pts.len()
    );
    assert!(pts.iter().any(|p| p.y < -0.05), "has underside points");
    assert!(
        pts.iter().any(|p| p.y > 0.05),
        "has topside points (works inverted)"
    );
    assert!(
        pts.iter().any(|p| p.x.abs() > 0.05) && pts.iter().any(|p| p.z.abs() > 0.05),
        "has side points (works on its side)"
    );
}

#[test]
fn hull_contact_is_inert_in_nominal_driving() {
    // WI 634: on flat ground the wheels hold the chassis clear, so the hull contact contributes
    // nothing — the chassis never touches the ground while driving normally.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let asm = station_assembly(
        SuspensionSpec::for_cell_size(0.5),
        TireSpec::new(0.1),
        &terrain,
    );
    let (mut rover, drive) = (asm.rover, asm.drive);
    let mass = rover.body.mass;
    for &i in &drive {
        rover.wheels[i].drive_torque = mass * 2.0;
    }
    let mut max_pen = 0.0_f64;
    for _ in 0..8_000 {
        rover.step(&terrain, DT);
        max_pen = max_pen.max(rover.hull_penetration);
    }
    assert!(
        max_pen < 0.01,
        "hull touched the ground while driving: {max_pen:.4} m"
    );
}

#[test]
fn wheel_less_chassis_rests_on_its_hull() {
    // WI 634: a chassis with every wheel sheared rests on its hull across the whole footprint —
    // level, finite, not tunnelling, with a small steady penetration (the dense hull catches it).
    // Tested on a realistic editor-scale (0.1 m) build, the case that actually ships.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let craft = corner_rover(
        Some(SuspensionSpec::for_cell_size(0.1)),
        Some(SuspensionSpec::for_cell_size(0.1)),
        5.0e4,
    );
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, 0.6, 0.0), 9.81)
        .unwrap()
        .rover;
    for w in &mut rover.wheels {
        w.inert = true; // all wheels gone
    }
    for _ in 0..8_000 {
        rover.step(&terrain, DT);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        body_up(&rover).y > 0.9,
        "rests level: up.y = {}",
        body_up(&rover).y
    );
    assert!(
        rover.height_above_terrain(&terrain) > -0.1,
        "did not tunnel: h = {}",
        rover.height_above_terrain(&terrain)
    );
    assert!(
        rover.body.velocity.length() < 0.1,
        "came to rest: v = {}",
        rover.body.velocity.length()
    );
    assert!(
        rover.hull_penetration < 0.05,
        "steady pen small: {}",
        rover.hull_penetration
    );
}

#[test]
fn ramp_launch_does_not_explode() {
    // WI 634: the force cap must keep the contact at the vertical-cliff ramp lip from a catastrophic
    // launch (the pre-cap kraken reached vy ≈ 100 m/s, y ≈ 95 m). A realistic editor-scale rover
    // driving fast off the ramp *launches* (intended) at a sane speed, lands, and drives on — it
    // never explodes. (KNOWN LIMITATION, deferred: at a *mid* approach speed the chassis can still
    // clip / get a smaller toss at the sharp lip — point-sampled contact cannot fully resolve a
    // terrain discontinuity; the robust fix is **edge-aware** contact, tracked separately as WI 636.)
    use crate::terrain::Ramp;
    let terrain = Terrain {
        amplitude: 0.0,
        ramp: Some(Ramp {
            center_x: 0.0,
            half_width: 1.8,
            start_z: 1.0,
            run: 3.0,
            angle: std::f64::consts::FRAC_PI_6,
        }),
        ..Default::default()
    };
    let craft = corner_rover(
        Some(SuspensionSpec::for_cell_size(0.1)),
        Some(SuspensionSpec::for_cell_size(0.1)),
        5.0e4,
    );
    let asm = assemble_rover(
        &craft,
        DVec3::new(0.0, terrain.height(0.0, -0.5) + 0.2, -0.5),
        9.81,
    )
    .unwrap();
    let (mut rover, drive) = (asm.rover, asm.drive);
    let m = rover.body.mass;
    for &i in &drive {
        rover.wheels[i].drive_torque = m * 4.0;
    }
    let mut max_vy = 0.0_f64;
    let mut max_y = f64::MIN;
    for step in 0..30_000 {
        rover.step(&terrain, DT);
        assert!(rover.body.position.is_finite(), "non-finite at step {step}");
        max_vy = max_vy.max(rover.body.velocity.y.abs());
        max_y = max_y.max(rover.body.position.y);
    }
    // The toss is a *vertical* explosion: the kraken reached vy ≈ 100 m/s and y ≈ 95 m. A real
    // drive + ramp jump stays modest (vy a few m/s, y a couple of m). Horizontal speed is not the
    // signal (the rover legitimately drives fast on the flat). These bounds pass the intended
    // launch, fail the explosion.
    assert!(
        max_vy < 8.0,
        "rover was flung upward (kraken toss): max vy {max_vy:.1} m/s"
    );
    assert!(
        max_y < 5.0,
        "rover was launched absurdly high (kraken): max y {max_y:.1} m"
    );
}

// ---- WI 631a: unsprung-mass quarter-car ----

/// A 0.1 m four-corner rover whose front and rear axles take the given (optional) suspension strut
/// — `None` ⇒ a no-suspension station (rim + tire only) — and the given tire `stiffness` (the
/// editor's off-road/road/slick presets). For the mixed / zero-travel stability tests.
fn corner_rover(
    front: Option<SuspensionSpec>,
    rear: Option<SuspensionSpec>,
    stiffness: f64,
) -> VoxelCraft {
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (cx, cz, st, susp)) in [
        (0, 0, false, rear),
        (3, 0, false, rear),
        (0, 5, true, front),
        (3, 5, true, front),
    ]
    .into_iter()
    .enumerate()
    {
        let id = id as u32;
        let mount = DVec3::new((cx as f64 + 0.5) * s, -0.05, (cz as f64 + 0.5) * s);
        if let Some(sp) = susp {
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Suspension(sp),
                station: Some(id),
            });
        }
        craft.parts.push(Part {
            mount,
            mass: 1.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.1,
                drive: true,
                steer: st,
            }),
            station: Some(id),
        });
        craft.parts.push(Part {
            mount,
            mass: 1.0,
            kind: PartKind::Tire(TireSpec {
                stiffness,
                ..TireSpec::new(0.05)
            }),
            station: Some(id),
        });
    }
    craft
}

#[test]
fn mixed_and_zero_travel_suspension_stay_stable() {
    // The implicit quarter-car is one model for every strut stiffness, so the configurations the
    // two-path version got wrong are all stable: a vehicle with BOTH sprung and no-suspension axles,
    // and a zero-travel suspension. None launches; all drive over bumps finite and untumbled.
    let terrain = Terrain {
        amplitude: 0.2,
        ..Default::default()
    };
    let sprung = SuspensionSpec::for_cell_size(0.1);
    let zero_travel = SuspensionSpec {
        rest_length: 0.05,
        travel: 0.0,
        rigid: false,
    };
    // Off-road (5e4) and slick (4e5) — the editor's authored tire presets a player actually uses.
    let cases = [
        ("off-road, no suspension", corner_rover(None, None, 5.0e4)),
        ("slick, no suspension", corner_rover(None, None, 4.0e5)),
        (
            "off-road, front sprung + rear rigid",
            corner_rover(Some(sprung), None, 5.0e4),
        ),
        (
            "off-road, front rigid + rear sprung",
            corner_rover(None, Some(sprung), 5.0e4),
        ),
        (
            "off-road, zero-travel front + rear",
            corner_rover(Some(zero_travel), Some(zero_travel), 5.0e4),
        ),
    ];
    for (name, craft) in cases {
        let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
        let drop = asm
            .rover
            .wheels
            .iter()
            .map(|w| w.rest_length + w.radius - w.mount.y)
            .fold(0.0_f64, f64::max);
        let (mut rover, drive) = (asm.rover, asm.drive);
        let spawn_y = terrain.height(0.0, 0.0) + drop;
        rover.body.position = DVec3::new(0.0, spawn_y, 0.0);
        for _ in 0..3_000 {
            rover.step(&terrain, DT); // settle
        }
        // A governed, steady cruise (no-suspension can't safely be floored over bumps — that is
        // the intentional high-speed-bump-fly regime — but at a sane speed it stays planted).
        let target = 8.0;
        let mut max_omega = 0.0_f64;
        let mut min_up = 1.0_f64;
        for step in 0..12_000 {
            let throttle = if rover.body.velocity.length() < target {
                rover.body.mass * 1.5
            } else {
                0.0
            };
            for &i in &drive {
                rover.wheels[i].drive_torque = throttle;
            }
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite(),
                "{name}: non-finite at step {step}"
            );
            if step > 1_000 {
                max_omega = max_omega.max(rover.body.angular_velocity().length());
                min_up = min_up.min(body_up(&rover).y);
            }
        }
        assert!(
            rover.height_above_terrain(&terrain) < 3.0,
            "{name}: rover launched (height {:.1} m)",
            rover.height_above_terrain(&terrain)
        );
        assert!(
            rover.body.position.z > 0.5,
            "{name}: did not drive forward (z {:.2})",
            rover.body.position.z
        );
        assert!(
            min_up > 0.6 && max_omega < 4.0,
            "{name}: not planted at cruise (min up.y {min_up:.2}, max_omega {max_omega:.2})"
        );
    }
}

#[test]
fn asymmetric_mixed_rover_settles_after_a_drop() {
    // The user's build: one rear-left suspension, three no-suspension corners, all off-road tires.
    // Dropped, it must come to REST — no indefinite one-wheel hop (playtest bug).
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (cx, cz, st, has_susp)) in [
        (0, 0, false, true),  // rear-left: the only suspension
        (3, 0, false, false), // rear-right
        (0, 5, true, false),  // front-left
        (3, 5, true, false),  // front-right
    ]
    .into_iter()
    .enumerate()
    {
        let id = id as u32;
        let mount = DVec3::new((cx as f64 + 0.5) * s, -0.05, (cz as f64 + 0.5) * s);
        if has_susp {
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Suspension(SuspensionSpec::for_cell_size(s)),
                station: Some(id),
            });
        }
        craft.parts.push(Part {
            mount,
            mass: 1.0,
            kind: PartKind::Rim(RimSpec {
                radius: 0.1,
                drive: true,
                steer: st,
            }),
            station: Some(id),
        });
        craft.parts.push(Part {
            mount,
            mass: 1.0,
            kind: PartKind::Tire(TireSpec {
                stiffness: 5.0e4,
                ..TireSpec::new(0.05)
            }),
            station: Some(id),
        });
    }
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let drop = asm
        .rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    // Drop the rover from `orientation`, settle, and return the tail (vertical-hop, angular) speeds.
    // The hop bug is a sustained *vertical* bounce and/or a building spin — a brakeless wheeled
    // rover legitimately *coasts* horizontally, so horizontal speed is not the signal.
    let run = |orientation: DQuat| {
        let mut rover = asm.rover.clone();
        rover.body.orientation = orientation.normalize();
        rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop + 0.3, 0.0);
        let (mut tail_vy, mut tail_om) = (0.0_f64, 0.0_f64);
        for step in 0..40_000 {
            rover.step(&terrain, DT);
            assert!(rover.body.position.is_finite(), "non-finite at step {step}");
            if step > 36_000 {
                tail_vy = tail_vy.max(rover.body.velocity.y.abs());
                tail_om = tail_om.max(rover.body.angular_velocity().length());
            }
        }
        (tail_vy, tail_om, rover.height_above_terrain(&terrain))
    };

    // Upright but tipped onto a front corner (the user's "hops on one front tire"): no sustained
    // vertical hop, no rocking.
    let (vy, om, _) = run(DQuat::from_euler(glam::EulerRot::XYZ, 0.25, 0.0, 0.15));
    assert!(
        vy < 0.1 && om < 0.3,
        "tipped-upright rover keeps hopping/rocking: vy {vy:.3}, omega {om:.2}"
    );

    // Hard inverted (tumble off the ramp at an angle): must NOT spin up — rotation decays — and
    // must not fall through the world. (A fully inverted rover can't self-right; the bugs were it
    // accelerating its spin and sliding forever.)
    let (vy, om, h) = run(DQuat::from_euler(glam::EulerRot::XYZ, 0.35, 0.2, 0.5));
    assert!(
        om < 0.3 && vy < 0.2,
        "inverted rover spun up / keeps hopping: vy {vy:.3}, omega {om:.2}"
    );
    assert!(
        h > -1.0,
        "inverted rover tunnelled through the world: h {h:.2}"
    );
}

#[test]
fn an_upside_down_rover_slides_to_a_stop() {
    // WI 631b playtest: a rover resting upside down must **stop sliding**, not coast forever. It
    // rests on its (orientation-agnostic) wheel-springs; the past-upright traction fade left that
    // contact frictionless, so a tumbled rover kept ~all its horizontal speed indefinitely. The
    // dissipative past-upright Coulomb friction must bleed that off (without tunnelling).
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let craft = chassis_with_stations();
    let mut rover = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap().rover;
    rover.body.orientation = DQuat::from_rotation_x(std::f64::consts::PI); // fully inverted
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + 1.0, 0.0);
    rover.body.velocity = DVec3::new(6.0, 0.0, 0.0);
    for _ in 0..40_000 {
        rover.step(&terrain, DT);
    }
    assert!(
        body_up(&rover).y < -0.9,
        "test precondition: stays inverted"
    );
    let v_horiz = DVec3::new(rover.body.velocity.x, 0.0, rover.body.velocity.z).length();
    assert!(
        v_horiz < 0.3,
        "inverted rover still sliding: |v_horiz| = {v_horiz:.3}"
    );
    assert!(
        rover.height_above_terrain(&terrain) > -1.0,
        "inverted rover tunnelled"
    );
}

#[test]
fn airborne_rover_conserves_its_spin() {
    // Mid-air, a wheel exerts nothing on the chassis and the angular drag does not act — both are
    // contact effects, not aerodynamics (WI 631a fix). A rover tumbling off the ramp keeps spinning
    // until it lands. Tested on a **no-suspension** build (the playtest failure): its stiff strut
    // would otherwise apply a large spurious force/torque to the chassis mid-air.
    let terrain = Terrain::default();
    let craft = corner_rover(None, None, 5.0e4); // all no-suspension, off-road tires
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let mut rover = asm.rover;
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + 50.0, 0.0);
    rover.body = rover.body.with_angular_velocity(DVec3::new(0.4, 0.0, 3.0));
    let om0 = rover.body.angular_velocity().length();
    let v0 = rover.body.velocity.length();
    for _ in 0..2_000 {
        rover.step(&terrain, DT); // ~1 s of fall — stays well airborne
    }
    assert!(
        rover.height_above_terrain(&terrain) > 1.0,
        "rover should still be airborne for this test"
    );
    let om1 = rover.body.angular_velocity().length();
    assert!(
        om1 > 0.95 * om0,
        "airborne spin was damped (phantom aerodynamics): {om0:.3} -> {om1:.3}"
    );
    // Horizontal speed is conserved in free fall (only gravity adds downward) — no spurious slowing.
    let v_horiz = (rover.body.velocity.x.powi(2) + rover.body.velocity.z.powi(2)).sqrt();
    assert!(
        v_horiz >= v0 - 0.05,
        "airborne rover was slowed horizontally mid-air"
    );
}

#[test]
fn no_suspension_wheels_ride_on_the_tire_without_launching() {
    // A station with no suspension (rim + tire only) must rest on the tire's compliance and stay
    // grounded — not launch. A no-suspension wheel has no quarter-car axle DOF (a 1e9 "rigid strut"
    // between chassis and a light unsprung mass would ring past the explicit-integration limit); it
    // rides the tire via the legacy series spring, with its mass on the sprung body.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    for stiffness in [5.0e4, 4.0e5] {
        // off-road, then slick (the presets the user drove)
        let s = 0.1;
        let mut craft = VoxelCraft::new(s);
        for x in 0..4 {
            for z in 0..6 {
                craft.voxels.push(Voxel {
                    cell: IVec3::new(x, 0, z),
                    material: Material::COMPOSITE,
                });
            }
        }
        for (cx, cz, st) in [(0, 0, false), (3, 0, false), (0, 5, true), (3, 5, true)] {
            let mount = DVec3::new((cx as f64 + 0.5) * s, -0.05, (cz as f64 + 0.5) * s);
            let id = craft.parts.len() as u32;
            // No suspension part — just rim + tire (the "no suspension" build).
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Rim(RimSpec {
                    radius: 0.1,
                    drive: true,
                    steer: st,
                }),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 1.0,
                kind: PartKind::Tire(TireSpec {
                    stiffness,
                    ..TireSpec::new(0.05)
                }),
                station: Some(id),
            });
        }
        let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
        assert!(
            asm.rover.wheels.iter().all(|w| w.rigid_suspension),
            "no-suspension stations should be rigid struts"
        );
        let drop = asm
            .rover
            .wheels
            .iter()
            .map(|w| w.rest_length + w.radius - w.mount.y)
            .fold(0.0_f64, f64::max);
        let mut rover = asm.rover;
        let spawn_y = terrain.height(0.0, 0.0) + drop;
        rover.body.position = DVec3::new(0.0, spawn_y, 0.0);
        let mut max_y = spawn_y;
        let mut max_vy = 0.0_f64;
        for step in 0..6_000 {
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite(),
                "stiffness {stiffness}: non-finite at step {step}"
            );
            max_y = max_y.max(rover.body.position.y);
            if step > 200 {
                max_vy = max_vy.max(rover.body.velocity.y.abs());
            }
        }
        // It settles onto the tyre (sagging slightly *below* spawn), with **no bounce** — the tyre
        // is critically damped, so it never rises above where it spawned and stops cleanly.
        assert!(
                max_y < spawn_y + 0.01,
                "no-suspension rover bounced on spawn: spawn {spawn_y:.3} → max {max_y:.3} (stiffness {stiffness})"
            );
        assert!(
            max_vy < 0.3,
            "no-suspension rover did not settle on spawn (bouncing): max |vy| {max_vy:.2}"
        );
        assert!(
            rover.height_above_terrain(&terrain) > 0.0,
            "no-suspension rover sank through the ground"
        );
    }
}

/// A multi-axle rover: a `3 × (2·axle_pairs+1)` chassis with a left/right wheel station at each of
/// `axle_pairs` axles (front axle steers, all drive), assembled resting just above flat terrain.
/// Exercises how the quarter-car scales past four corners (6×6, 8×8, an 18-wheeler).
fn multi_axle_assembly(axle_pairs: usize, terrain: &Terrain) -> RoverAssembly {
    let s = 0.5;
    let mut craft = VoxelCraft::new(s);
    let len = 2 * axle_pairs + 1;
    for x in 0..3 {
        for z in 0..len as i32 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mut id = 0u32;
    for a in 0..axle_pairs {
        let cz = 1 + 2 * a;
        let z = (cz as f64 + 0.5) * s;
        let steer = a == 0; // front axle steers
        for dx in [-0.5, 0.5] {
            let mount = DVec3::new(0.75 + dx, -0.2, z); // outboard of the 3-wide chassis
            craft.parts.push(Part {
                mount,
                mass: 0.0,
                kind: PartKind::Suspension(SuspensionSpec::new()),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 20.0,
                kind: PartKind::Rim(RimSpec {
                    radius: 0.25,
                    drive: true,
                    steer,
                }),
                station: Some(id),
            });
            craft.parts.push(Part {
                mount,
                mass: 20.0,
                kind: PartKind::Tire(TireSpec::new(0.1)),
                station: Some(id),
            });
            id += 1;
        }
    }
    let ground = terrain.height(0.0, 0.0);
    assemble_rover(&craft, DVec3::new(0.0, ground + 0.9, 0.0), 9.81).expect("multi-axle ⇒ rover")
}

#[test]
fn many_axle_rovers_stay_stable_and_conserve_mass() {
    // The quarter-car is per-wheel and N-invariant: a 6-wheel (3 axles), 8-wheel (4 axles), and
    // 18-wheel (9 axles) rover all assemble, conserve mass (sprung + Σ unsprung == craft), settle
    // roughly level, and drive over bumps finite and untumbled — no four-corner assumption.
    let terrain = Terrain {
        amplitude: 0.3,
        ..Default::default()
    };
    for pairs in [3, 4, 9] {
        let n_wheels = pairs * 2;
        let flat = Terrain {
            amplitude: 0.0,
            ..Default::default()
        };
        let craft_mass = {
            // Mass conservation on the flat-built rover (independent of the bumpy run below).
            let asm = multi_axle_assembly(pairs, &flat);
            assert_eq!(asm.rover.wheels.len(), n_wheels, "{n_wheels}-wheel count");
            let unsprung: f64 = asm.rover.wheels.iter().map(|w| w.unsprung_mass).sum();
            (asm.rover.body.mass + unsprung, unsprung)
        };
        assert!(
            craft_mass.1 > 0.0 && craft_mass.0 > 0.0,
            "{n_wheels}-wheel: positive masses"
        );

        // Settle on flat ground, then drive over bumps.
        let asm = multi_axle_assembly(pairs, &terrain);
        let (mut rover, drive) = (asm.rover, asm.drive);
        for _ in 0..4_000 {
            rover.step(&terrain, DT);
        }
        assert!(
            body_up(&rover).y > 0.85,
            "{n_wheels}-wheel rover did not rest level: up.y = {}",
            body_up(&rover).y
        );
        for &i in &drive {
            rover.wheels[i].drive_torque = rover.body.mass * 1.5;
        }
        let mut max_omega = 0.0_f64;
        for step in 0..16_000 {
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite() && rover.body.velocity.is_finite(),
                "{n_wheels}-wheel: non-finite at step {step}"
            );
            if step > 1_000 {
                max_omega = max_omega.max(rover.body.angular_velocity().length());
            }
        }
        assert!(
            max_omega < 6.0,
            "{n_wheels}-wheel rover tumbled over bumps: max_omega = {max_omega}"
        );
        assert!(
            rover.body.position.z > 0.5,
            "{n_wheels}-wheel rover did not drive forward: z = {}",
            rover.body.position.z
        );
    }
}

#[test]
fn quarter_car_reclassifies_unsprung_mass_conserving_total() {
    // Each assembled wheel gains a quarter-car vertical DOF with its own (capped) unsprung mass,
    // reclassified off the sprung body so the total is conserved: sprung + Σ unsprung == craft mass.
    let craft = chassis_with_stations();
    let mp = craft.mass_properties().unwrap();
    let asm = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81).unwrap();
    let total_unsprung: f64 = asm.rover.wheels.iter().map(|w| w.unsprung_mass).sum();
    assert!(total_unsprung > 0.0, "wheels carry unsprung mass");
    assert!(
        (asm.rover.body.mass + total_unsprung - mp.mass).abs() < 1e-9,
        "sprung {} + unsprung {} != craft {}",
        asm.rover.body.mass,
        total_unsprung,
        mp.mass
    );
    // Every assembled wheel is on the quarter-car path (positive unsprung mass).
    assert!(asm
        .rover
        .wheels
        .iter()
        .all(|w| w.unsprung_mass >= MIN_UNSPRUNG_MASS));
}

#[test]
fn quarter_car_settles_with_the_suspension_under_load() {
    // At rest the suspension carries the sprung weight, so each axle sits compressed below its
    // free length (axle_drop < rest_length) — the quarter-car bears load and settles finite.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = station_assembly(SuspensionSpec::new(), TireSpec::new(0.1), &terrain).rover;
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        rover.body.velocity.length() < 0.3,
        "did not settle: {:?}",
        rover.body.velocity
    );
    assert!(
        body_up(&rover).y > 0.9,
        "rover should rest roughly level: up.y = {}",
        body_up(&rover).y
    );
    assert!(
        rover.wheels.iter().all(|w| w.unsprung_mass > 0.0),
        "expected the quarter-car path"
    );
    // The suspension bears the sprung weight, so on average each strut sits compressed below its
    // free length (an individual corner may droop in the over-constrained four-spring equilibrium).
    let mean_drop =
        rover.wheels.iter().map(|w| w.axle_drop).sum::<f64>() / rover.wheels.len() as f64;
    assert!(
        mean_drop < rover.wheels[0].rest_length,
        "suspension should carry load (mean compressed): mean drop {mean_drop:.3} vs rest {:.3}",
        rover.wheels[0].rest_length
    );
}

#[test]
fn the_axle_travels_over_bumps_real_wheel_hop() {
    // The payoff: over bumps the wheels visibly travel (the axle compresses and rebounds) rather
    // than tracking the chassis rigidly — real ride dynamics from the per-wheel vertical DOF.
    let terrain = Terrain {
        amplitude: 0.4,
        ..Default::default()
    };
    let tire = TireSpec {
        stiffness: 5.0e4,
        ..TireSpec::new(0.1)
    };
    let asm = station_assembly(SuspensionSpec::new(), tire, &terrain);
    let (mut rover, drive) = (asm.rover, asm.drive);
    for _ in 0..2_000 {
        rover.step(&terrain, DT); // settle
    }
    for &i in &drive {
        rover.wheels[i].drive_torque = rover.body.mass * 2.0;
    }
    let mut min_drop = f64::INFINITY;
    let mut max_drop = f64::NEG_INFINITY;
    for _ in 0..10_000 {
        rover.step(&terrain, DT);
        for w in &rover.wheels {
            min_drop = min_drop.min(w.axle_drop);
            max_drop = max_drop.max(w.axle_drop);
        }
    }
    assert!(rover.body.position.is_finite());
    assert!(
        max_drop - min_drop > 0.05,
        "wheels did not travel over the bumps (glued shadow): range {:.3}",
        max_drop - min_drop
    );
}

#[test]
fn wheel_hop_settles_after_a_drop() {
    // After a disturbance (a small drop) the body and the per-wheel axle hop both decay — no
    // sustained self-excited oscillation.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let tire = TireSpec {
        stiffness: 5.0e4,
        ..TireSpec::new(0.1)
    };
    let asm = station_assembly(SuspensionSpec::new(), tire, &terrain);
    let mut rover = asm.rover;
    rover.body.position.y += 0.3; // drop it above its settled height
    for _ in 0..8_000 {
        rover.step(&terrain, DT);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        rover.body.velocity.length() < 0.3,
        "body did not settle after the drop: {:?}",
        rover.body.velocity
    );
    assert!(
        rover.wheels.iter().all(|w| w.axle_drop_vel.abs() < 0.2),
        "axle hop did not settle: {:?}",
        rover
            .wheels
            .iter()
            .map(|w| w.axle_drop_vel)
            .collect::<Vec<_>>()
    );
}

#[test]
fn quarter_car_is_stable_across_tire_rates_at_editor_scale() {
    // The scale-relative kraken guard: at a light editor scale, the quarter-car stays finite and
    // bounded while driving hard over bumps across the whole tire-rate range — from a soft tire up
    // to the effectively-rigid default (which the mass-relative ceiling caps to a stable rate).
    let terrain = Terrain {
        amplitude: 0.3,
        ..Default::default()
    };
    for stiffness in [2.0e4, 1.0e5, 4.0e5, 1.0e9] {
        let tire = TireSpec {
            stiffness,
            ..TireSpec::new(0.1)
        };
        let asm = station_assembly(SuspensionSpec::for_cell_size(0.5), tire, &terrain);
        let (mut rover, drive) = (asm.rover, asm.drive);
        for &i in &drive {
            rover.wheels[i].drive_torque = rover.body.mass * 3.0;
        }
        let mut max_omega = 0.0_f64;
        for step in 0..15_000 {
            rover.step(&terrain, DT);
            assert!(
                rover.body.position.is_finite() && rover.body.velocity.is_finite(),
                "stiffness {stiffness}: non-finite at step {step}"
            );
            if step > 1_000 {
                max_omega = max_omega.max(rover.body.angular_velocity().length());
            }
        }
        assert!(
            max_omega < 6.0,
            "stiffness {stiffness}: tumbled over bumps, max_omega = {max_omega}"
        );
    }
}

#[test]
fn assemble_rover_builds_wheels_and_groups() {
    let craft = chassis_with_stations();
    let mp = craft.mass_properties().unwrap();
    let asm = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81).unwrap();

    assert_eq!(asm.rover.wheels.len(), 4);
    assert_eq!(asm.drive, vec![0, 1, 2, 3]); // all four drive
    assert_eq!(asm.steer, vec![2, 3]); // only the front pair steer
                                       // No power devices ⇒ the default (electric) powertrain.
    assert_eq!(asm.powertrain.label(), "charge");
    // The body is the **sprung** mass (WI 631a): the per-corner unsprung masses are reclassified
    // off it onto the axles, conserving total mass (sprung + Σ unsprung == craft mass).
    let total_unsprung: f64 = asm.rover.wheels.iter().map(|w| w.unsprung_mass).sum();
    assert!(total_unsprung > 0.0, "wheels should carry unsprung mass");
    assert!(
        (asm.rover.body.mass + total_unsprung - mp.mass).abs() < 1e-9,
        "sprung + unsprung must equal the craft mass"
    );
    // Wheel mounts are CoM-relative; the sprung CoM shifts only slightly off the full CoM once the
    // low-mounted wheels are reclassified, so the mount is near the full-CoM-relative position.
    let expected = DVec3::new(-1.0, -0.2, -2.0) - mp.center_of_mass;
    assert!((asm.rover.wheels[0].mount - expected).length() < 0.1);
}

#[test]
fn assemble_rover_is_none_without_wheels() {
    let mut craft = VoxelCraft::new(0.5);
    craft.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material::COMPOSITE,
    });
    assert!(assemble_rover(&craft, DVec3::ZERO, 9.81).is_none());
    // Empty lattice (no mass) is also None.
    assert!(assemble_rover(&VoxelCraft::new(0.5), DVec3::ZERO, 9.81).is_none());
}

#[test]
fn assembled_rover_drives_forward_without_wheelie() {
    // A small (0.1 m cell) rover, assembled the way the workshop builds one: a flat chassis with
    // four corner wheels just below it, sized to the cell and auto-tuned to the mass. It must
    // actually drive forward (+Z) on flat ground and not flip into a perpetual wheelie.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (cx, cz, steer)) in [(0, 0, false), (3, 0, false), (0, 5, true), (3, 5, true)]
        .into_iter()
        .enumerate()
    {
        let mount = DVec3::new((cx as f64 + 0.5) * s, -0.1, (cz as f64 + 0.5) * s);
        craft.parts.extend(wheel_station(
            id as u32,
            mount,
            3.0,
            1.5 * s,
            0.5 * s,
            steer,
        ));
    }
    let mass = craft.mass_properties().unwrap().mass;
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let mut rover = asm.rover;
    // Rest it on the ground (lowest wheel at free length), then settle.
    let drop = rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);
    for _ in 0..4_000 {
        rover.step(&terrain, SUBSTEP_DT);
    }
    let z0 = rover.body.position.z;

    for &i in &asm.drive {
        rover.wheels[i].drive_torque = mass * 4.0;
    }
    let mut max_pitch = 0.0_f64;
    for _ in 0..8_000 {
        rover.step(&terrain, SUBSTEP_DT);
        max_pitch = max_pitch.max(rover.body.angular_velocity().x.abs());
    }
    assert!(rover.body.position.is_finite());
    assert!(
        rover.body.position.z - z0 > 0.3,
        "rover did not drive forward: Δz = {}",
        rover.body.position.z - z0
    );
    // Some nose-up under acceleration is fine; a perpetual wheelie/flip is not.
    assert!(max_pitch < 3.0, "excessive pitch (wheelie): {max_pitch}");
}

#[test]
fn rover_stops_at_an_obstacle_without_tunnelling() {
    use crate::collision::{craft_bounds, craft_collision_shape, BoxShape, CollisionShape};
    use crate::contact::{body_contact_wrench, ContactParams};

    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (cx, cz, st)) in [(0, 0, false), (3, 0, false), (0, 5, true), (3, 5, true)]
        .into_iter()
        .enumerate()
    {
        craft.parts.extend(wheel_station(
            id as u32,
            DVec3::new((cx as f64 + 0.5) * s, -0.1, (cz as f64 + 0.5) * s),
            3.0,
            1.5 * s,
            0.5 * s,
            st,
        ));
    }
    let mp = craft.mass_properties().unwrap();
    let com = mp.center_of_mass;
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let mut rover = asm.rover;
    let drop = rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);

    let rover_shape = craft_collision_shape(&craft);
    let rover_bounds = craft_bounds(&craft);

    // A wall across the path at z ≈ 3 m.
    let wall_z = 3.0;
    let obstacle = ActiveBody::new(
        DVec3::new(0.0, 0.6, wall_z),
        DVec3::ZERO,
        1.0e12,
        DMat3::IDENTITY,
    );
    let obs_shape = CollisionShape::CuboidCompound(vec![BoxShape {
        center: DVec3::ZERO,
        half_extents: DVec3::new(3.0, 1.2, 0.2),
    }]);
    let obs_bounds = Some(crate::collision::Bounds {
        aabb_min: DVec3::new(-3.0, -1.2, -0.2),
        aabb_max: DVec3::new(3.0, 1.2, 0.2),
        sphere_center: DVec3::ZERO,
        sphere_radius: DVec3::new(3.0, 1.2, 0.2).length(),
    });
    let params = ContactParams::default();

    let mut max_vy = 0.0_f64;
    let mut max_z = f64::NEG_INFINITY; // closest approach to the wall over the run
    for step in 0..40_000 {
        if step > 3_000 {
            for &i in &asm.drive {
                rover.wheels[i].drive_torque = mp.mass * 3.0; // drive into the wall
            }
        }
        let (wrench, _) = body_contact_wrench(
            &rover.body,
            &rover_shape,
            rover_bounds,
            com,
            &obstacle,
            &obs_shape,
            obs_bounds,
            DVec3::ZERO,
            &params,
        );
        rover.apply_external(wrench.0, wrench.1);
        rover.step(&terrain, SUBSTEP_DT);
        assert!(rover.body.position.is_finite(), "non-finite at {step}");
        max_z = max_z.max(rover.body.position.z);
        if step > 5_000 {
            max_vy = max_vy.max(rover.body.velocity.y.abs());
        }
    }
    // It advanced to the wall but did **not** tunnel through it (front face ≈ 2.8 m), and the
    // contact never launched it. (Tracked by closest approach, so a later yaw/spin-out — a light
    // rover ramming an off-centre wall is now free to slew, no longer pinned by the old absolute
    // angular drag — does not mask whether it tunnelled.)
    assert!(max_z > 0.3, "rover did not drive toward the wall: {max_z}");
    assert!(max_z < 2.9, "rover tunnelled through the wall: {max_z}");
    assert!(
        max_vy < 5.0,
        "obstacle contact launched the rover: {max_vy}"
    );
}

#[test]
fn set_steer_counter_steers_behind_com() {
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    // Four corner wheels, all steerable (front at z≈max, rear at z≈min).
    for (id, (cx, cz)) in [(0, 0), (3, 0), (0, 5), (3, 5)].into_iter().enumerate() {
        craft.parts.extend(wheel_station(
            id as u32,
            DVec3::new((cx as f64 + 0.5) * s, -0.1, (cz as f64 + 0.5) * s),
            3.0,
            1.5 * s,
            0.5 * s,
            true,
        ));
    }
    let mut rover = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap().rover;
    let steer: Vec<usize> = (0..rover.wheels.len()).collect();
    let max_angle = 0.4;

    rover.set_steer(1.0, max_angle, &steer);
    for w in &rover.wheels {
        // Steer sign follows the longitudinal offset → rear (z<0) inverts vs front (z>0).
        assert!((w.steer.signum() - w.mount.z.signum()).abs() < 1e-9);
        assert!(w.steer.abs() <= max_angle + 1e-9);
    }
    let max = rover
        .wheels
        .iter()
        .map(|w| w.steer.abs())
        .fold(0.0, f64::max);
    assert!(
        (max - max_angle).abs() < 1e-6,
        "farthest wheel hits max: {max}"
    );
    let front = rover.wheels.iter().find(|w| w.mount.z > 0.0).unwrap().steer;
    let rear = rover.wheels.iter().find(|w| w.mount.z < 0.0).unwrap().steer;
    assert!(front > 0.0 && rear < 0.0, "front {front}, rear {rear}");

    // Zero input → all straight.
    rover.set_steer(0.0, max_angle, &steer);
    assert!(rover.wheels.iter().all(|w| w.steer == 0.0));
}

#[test]
fn engine_and_tank_make_a_combustion_powertrain() {
    // An Engine device on a rover is a combustion engine (drivetrain), fed by a Tank (WI 609).
    let mut craft = chassis_with_stations();
    craft.devices.push(Device::structural(
        IVec3::new(1, 0, 2),
        100.0,
        DeviceKind::Engine,
    ));
    craft.devices.push(Device::structural(
        IVec3::new(1, 0, 3),
        80.0,
        DeviceKind::Tank,
    ));
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    assert_eq!(asm.rover.wheels.len(), 4);
    assert_eq!(asm.powertrain.label(), "fuel");
    assert!(asm.powertrain.reservoir.amount > 0.0);
}

/// The production sub-step (see [`super::SUBSTEP_DT`]).
const DT: f64 = SUBSTEP_DT;

/// A modest four-wheel rover from a voxel chassis, placed `drop` metres above
/// the terrain at world `(ox, _, oz)`.
fn rover_at(terrain: &Terrain, ox: f64, oz: f64, drop: f64) -> Rover {
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mp = craft.mass_properties().unwrap();
    let ground = terrain.height(ox, oz);
    let body =
        ActiveBody::from_mass_properties(DVec3::new(ox, ground + 0.9 + drop, oz), DVec3::ZERO, &mp);
    let wheels = vec![
        Wheel::new(DVec3::new(-1.0, -0.2, -2.0)),
        Wheel::new(DVec3::new(1.0, -0.2, -2.0)),
        Wheel::new(DVec3::new(-1.0, -0.2, 2.0)),
        Wheel::new(DVec3::new(1.0, -0.2, 2.0)),
    ];
    Rover::new(body, wheels, 9.81)
}

#[test]
fn tire_is_zero_at_zero_slip_and_saturates() {
    assert_eq!(tire_forces(0.0, 0.0, 1_000.0, C_LONG, C_LAT), (0.0, 0.0));
    let (fx, _) = tire_forces(5.0, 0.0, 1_000.0, C_LONG, C_LAT); // large slip → saturates near fmax
    assert!(fx > 900.0 && fx <= 1_000.0 + 1e-9);
    // Friction ellipse: combined never exceeds fmax.
    let (fx, fy) = tire_forces(5.0, 1.2, 1_000.0, C_LONG, C_LAT);
    assert!((fx * fx + fy * fy).sqrt() <= 1_000.0 + 1e-6);
}

#[test]
fn tire_force_scales_with_surface_material() {
    // fmax = μ·N, so ice (low μ) yields a smaller saturated force than bedrock.
    let n = 5_000.0;
    let ice = tire_forces(5.0, 0.0, SurfaceMaterial::ICE.friction * n, C_LONG, C_LAT).0;
    let bedrock = tire_forces(
        5.0,
        0.0,
        SurfaceMaterial::BEDROCK.friction * n,
        C_LONG,
        C_LAT,
    )
    .0;
    assert!(ice < bedrock);
}

#[test]
fn rover_settles_on_suspension_without_blowing_up() {
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 0.0, 0.0, 0.3);
    for _ in 0..4_000 {
        rover.step(&terrain, DT);
    }
    // Comes to rest at a finite height, no launch, no NaN.
    assert!(
        rover.body.velocity.length() < 0.2,
        "did not settle: {:?}",
        rover.body.velocity
    );
    let h = rover.height_above_terrain(&terrain);
    assert!(
        h.is_finite() && h > 0.0 && h < 2.0,
        "resting height off: {h}"
    );
}

#[test]
fn airborne_rover_is_in_free_fall() {
    let terrain = Terrain::default();
    let mut rover = rover_at(&terrain, 0.0, 0.0, 100.0); // high above ground
    let v0 = rover.body.velocity.y;
    rover.step(&terrain, DT);
    // Only gravity acts (no contact force); downward velocity increases.
    assert!(rover.body.velocity.y < v0);
    assert!(rover.body.velocity.is_finite());
}

#[test]
fn drive_torque_accelerates_the_rover_forward() {
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 0.0, 0.0, 0.0);
    for _ in 0..1_500 {
        rover.step(&terrain, DT); // settle
    }
    for w in &mut rover.wheels {
        w.drive_torque = 4_000.0;
    }
    for _ in 0..3_000 {
        rover.step(&terrain, DT);
    }
    assert!(
        rover.body.velocity.z > 0.5,
        "rover did not drive forward: {:?}",
        rover.body.velocity
    );
    assert!(
        rover.height_above_terrain(&terrain) < 2.0,
        "rover left the ground"
    );
}

#[test]
fn no_launch_driving_over_bumps_at_planetary_offset() {
    // The kraken test: drive over varied terrain at a large world offset (where
    // rendering would rebase) and assert the contact never launches the rover.
    let terrain = Terrain {
        amplitude: 0.3,
        ..Default::default()
    };
    let (ox, oz) = (6_378_000.0, -1_200_000.0);
    let mut rover = rover_at(&terrain, ox, oz, 0.2);
    // Cruise at a governed, modest speed so the test isolates contact
    // stability from a fast rover legitimately jumping off crests.
    let target_speed = 6.0;
    let dt = DT;
    let mut max_vy = 0.0_f64;
    let mut max_h = f64::MIN;
    let mut max_jitter = 0.0_f64;
    for step in 0..20_000 {
        let throttle = if rover.body.velocity.z < target_speed {
            500.0
        } else {
            0.0
        };
        for w in &mut rover.wheels {
            w.drive_torque = throttle;
        }
        rover.step(&terrain, dt);
        let h = rover.height_above_terrain(&terrain);
        assert!(h.is_finite(), "non-finite rover height");
        // Ignore the initial settle-in; then the cruise must hug the terrain.
        if step > 4_000 {
            max_vy = max_vy.max(rover.body.velocity.y.abs());
            max_h = max_h.max(h);
            max_jitter = max_jitter.max(rover.contact_jitter);
        }
    }
    // No launch: vertical speed stays small while cruising over the bumps
    // (a kraken launch sends it to tens or hundreds of m/s). The rover hugs
    // the terrain. (Tumbling under steady throttle is covered separately.)
    assert!(max_vy < 3.0, "rover was launched: max |v_y| = {max_vy}");
    assert!(max_h < 3.5, "rover left the terrain: max height {max_h}");
    assert!(max_jitter.is_finite());
}

#[test]
fn steering_does_not_cause_continuous_spin() {
    // Mimic the app: floor the throttle AND hold steer. The rover may turn,
    // but it must not spin out into a continuous loop.
    let terrain = Terrain {
        amplitude: 0.6,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 6_378_000.0, -1_200_000.0, 0.2);
    for w in &mut rover.wheels {
        w.drive_torque = 2_500.0;
    }
    rover.wheels[2].steer = 0.3;
    rover.wheels[3].steer = 0.3;
    let mut max_wx = 0.0_f64;
    let mut max_wy = 0.0_f64;
    let mut max_wz = 0.0_f64;
    for step in 0..20_000 {
        rover.step(&terrain, DT);
        if step > 2_000 {
            let w = rover.body.angular_velocity();
            max_wx = max_wx.max(w.x.abs());
            max_wy = max_wy.max(w.y.abs());
            max_wz = max_wz.max(w.z.abs());
        }
    }
    // Held steer makes the rover circle (a controlled turn), but the per-axis
    // angular velocity must stay bounded — the oversteer spin-out bug ran the
    // yaw rate (w.y) away to ~5 rad/s; a controlled turn keeps it well under.
    assert!(max_wx < 2.0, "roll runaway: wx={max_wx}");
    assert!(max_wy < 2.5, "yaw runaway (spin-out): wy={max_wy}");
    assert!(max_wz < 2.0, "pitch runaway: wz={max_wz}");
}

#[test]
fn high_speed_over_bumps_stays_finite() {
    // The app scenario: floor it on the gentle rolling terrain. At ~100 m/s the
    // rover flies off crests (intended craziness), but it must stay finite and
    // not spin out of control — it recovers under angular drag.
    let terrain = Terrain {
        amplitude: 0.7,
        wavelength: 55.0,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 6_378_000.0, -1_200_000.0, 0.2);
    for w in &mut rover.wheels {
        w.drive_torque = 2_500.0;
    }
    let mut max_omega = 0.0_f64;
    let mut max_air = 0.0_f64;
    let mut top_speed = 0.0_f64;
    for step in 0..40_000 {
        rover.step(&terrain, DT);
        assert!(
            rover.body.position.is_finite() && rover.body.velocity.is_finite(),
            "rover state went non-finite at step {step}"
        );
        if step > 1_000 {
            max_omega = max_omega.max(rover.body.angular_velocity().length());
            max_air = max_air.max(rover.height_above_terrain(&terrain));
            top_speed = top_speed.max(rover.body.velocity.length());
        }
    }
    // It reaches a high speed and catches real air over the crests… (WI 651: traction control
    // holds the wheels near the grip peak instead of riding the friction plateau at huge slip, so
    // the top speed is lower than the old spin-out-era ~75 m/s — but still fast enough to fly.)
    assert!(top_speed > 45.0, "top speed too low: {top_speed}");
    assert!(max_air > 0.8, "rover did not catch air: {max_air}");
    // …but stays finite and recovers rather than spinning endlessly: the jitter-selective damper
    // (WI 611) still caps the rough-landing buzz, so even reckless straight-line bump-flying keeps
    // bounded angular velocity. (A *steered* hard turn is the intentional-rollover case.)
    assert!(
        max_omega < 6.0,
        "rover tumbled at high speed over bumps: {max_omega}"
    );
}

#[test]
fn full_throttle_reaches_high_speed_without_tumbling() {
    // On flat ground, flooring it accelerates to a high top speed (~100 m/s)
    // and stays stable — no tumbling on any axis.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 6_378_000.0, -1_200_000.0, 0.2);
    for w in &mut rover.wheels {
        w.drive_torque = 2_500.0;
    }
    let mut max_omega = 0.0_f64;
    for step in 0..60_000 {
        rover.step(&terrain, DT);
        if step > 1_000 {
            max_omega = max_omega.max(rover.body.angular_velocity().length());
        }
    }
    let speed = rover.body.velocity.length();
    let w = rover.body.angular_velocity();
    // Genuinely fast, and stable: bounded per-axis angular velocity, no NaN.
    assert!(speed > 60.0 && speed < 130.0, "top speed off: {speed}");
    assert!(
        max_omega < 2.0,
        "rover tumbled at speed: max |omega| = {max_omega}"
    );
    assert!(
        w.x.abs() < 1.0 && w.y.abs() < 1.0 && w.z.abs() < 1.0,
        "per-axis spin at speed: {w:?}"
    );
}

/// A tall, narrow (roll-prone) four-wheel rover resting on flat ground at the origin: high CoM
/// over a short track, so a hard turn at speed can tip it (WI 611).
fn roll_prone_rover() -> (Rover, Vec<usize>) {
    let s = 0.5;
    let mut craft = VoxelCraft::new(s);
    // 1 cell wide (x), 3 long (z), 4 tall (y): a high centre of mass.
    for y in 0..4 {
        for z in 0..3 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(0, y, z),
                material: Material::COMPOSITE,
            });
        }
    }
    // Four wheels on a narrow track (x ≈ ±0.15 about the chassis centre x≈0.25), at the bottom.
    let mounts = [
        (DVec3::new(0.1, -0.3, 0.25), false),
        (DVec3::new(0.4, -0.3, 0.25), false),
        (DVec3::new(0.1, -0.3, 1.25), true),
        (DVec3::new(0.4, -0.3, 1.25), true),
    ];
    for (id, (mount, steer)) in mounts.into_iter().enumerate() {
        craft.parts.extend(wheel_station(
            id as u32,
            mount,
            8.0,
            1.5 * s,
            0.5 * s,
            steer,
        ));
    }
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let mut rover = asm.rover;
    let drop = rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);
    for _ in 0..4_000 {
        rover.step(&terrain, DT);
    }
    (rover, asm.drive)
}

fn body_up(rover: &Rover) -> DVec3 {
    DMat3::from_quat(rover.body.orientation) * DVec3::Y
}

#[test]
fn sharp_turn_at_speed_can_roll() {
    // Provoked driving (WI 611): bring a roll-prone rover up to speed, then jam a hard steer.
    // The lateral force at the tyres, acting through the high CoM over the narrow track, must be
    // able to tip it past upright — the whole point of relaxing the blanket angular damper.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let (mut rover, drive) = roll_prone_rover();
    let mass = rover.body.mass;
    // Accelerate to speed.
    for &i in &drive {
        rover.wheels[i].drive_torque = mass * 6.0;
    }
    for _ in 0..6_000 {
        rover.step(&terrain, DT);
    }
    // Jam a hard steer on the front pair and hold the throttle.
    rover.wheels[2].steer = 0.6;
    rover.wheels[3].steer = 0.6;
    let mut min_up_y = 1.0_f64;
    for _ in 0..20_000 {
        rover.step(&terrain, DT);
        min_up_y = min_up_y.min(body_up(&rover).y);
    }
    assert!(rover.body.position.is_finite());
    assert!(
        min_up_y < 0.5,
        "roll-prone rover did not tip on a hard turn at speed: min up.y = {min_up_y}"
    );
}

#[test]
fn nominal_cruise_does_not_spuriously_roll() {
    // The other side (WI 611): a normal low-wide rover cruising at a moderate speed with a gentle
    // steer over mild terrain must stay upright — no spurious flip from the relaxed damper.
    let terrain = Terrain {
        amplitude: 0.25,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 0.0, 0.0, 0.2);
    for _ in 0..2_000 {
        rover.step(&terrain, DT); // settle
    }
    let target_speed = 8.0;
    let mut min_up_y = 1.0_f64;
    for step in 0..20_000 {
        let throttle = if rover.body.velocity.length() < target_speed {
            1_500.0
        } else {
            0.0
        };
        for w in &mut rover.wheels {
            w.drive_torque = throttle;
        }
        // A gentle, steady steer (a wide easy turn).
        rover.wheels[2].steer = 0.08;
        rover.wheels[3].steer = 0.08;
        rover.step(&terrain, DT);
        if step > 2_000 {
            min_up_y = min_up_y.min(body_up(&rover).y);
        }
    }
    assert!(
        min_up_y > 0.85,
        "nominal cruise spuriously rolled: min up.y = {min_up_y}"
    );
}

#[test]
fn braking_locks_wheels_and_stops_the_rover() {
    // WI 618: a strong brake must cleanly stop the rover (lock the wheels), not chatter the spin.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let s = 0.1;
    let mut craft = VoxelCraft::new(s);
    for x in 0..4 {
        for z in 0..6 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    for (id, (cx, cz, st)) in [(0, 0, false), (3, 0, false), (0, 5, true), (3, 5, true)]
        .into_iter()
        .enumerate()
    {
        craft.parts.extend(wheel_station(
            id as u32,
            DVec3::new((cx as f64 + 0.5) * s, -0.1, (cz as f64 + 0.5) * s),
            3.0,
            1.5 * s,
            0.5 * s,
            st,
        ));
    }
    let mass = craft.mass_properties().unwrap().mass;
    let asm = assemble_rover(&craft, DVec3::ZERO, 9.81).unwrap();
    let mut rover = asm.rover;
    let drop = rover
        .wheels
        .iter()
        .map(|w| w.rest_length + w.radius - w.mount.y)
        .fold(0.0_f64, f64::max);
    rover.body.position = DVec3::new(0.0, terrain.height(0.0, 0.0) + drop, 0.0);

    // Drive up to speed.
    for &i in &asm.drive {
        rover.wheels[i].drive_torque = mass * 4.0;
    }
    for _ in 0..6_000 {
        rover.step(&terrain, SUBSTEP_DT);
    }
    assert!(
        rover.body.velocity.z > 1.0,
        "rover should be moving before braking: {}",
        rover.body.velocity.z
    );

    // Cut throttle, slam the brake (as the app does).
    for w in &mut rover.wheels {
        w.drive_torque = 0.0;
        w.brake = mass * 35.0;
    }
    for _ in 0..4_000 {
        rover.step(&terrain, SUBSTEP_DT);
    }
    // It came to a near-stop, and the (locked) wheels are not chattering at high spin.
    assert!(
        rover.body.velocity.length() < 0.3,
        "brake did not stop the rover: v = {:?}",
        rover.body.velocity
    );
    assert!(
        rover.wheels.iter().all(|w| w.spin.abs() < 5.0),
        "wheels still spinning under full brake (chatter): {:?}",
        rover.wheels.iter().map(|w| w.spin).collect::<Vec<_>>()
    );
}

#[test]
fn shear_on_impact_is_speed_and_side_graded() {
    // WI 618: shearing is keyed to impact (closing) speed vs. each mount's rated speed, and to
    // which side faces the obstacle. `into_obstacle = +Z` means the front wheels (mount.z > 0)
    // face the impact.
    let craft = chassis_with_stations();
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, 5.0, 0.0), 9.81)
        .unwrap()
        .rover;
    // Pin every mount's rated speed so the test is independent of the calibration constants.
    for w in &mut rover.wheels {
        w.shear_speed = 6.0;
    }
    let into = DVec3::Z;

    // Leaning (zero closing speed) never shears — the key fix.
    let out = rover.shear_on_impact(0.0, into);
    assert!(out.sheared.is_empty());

    // Slow nudge (below rating even for a head-on wheel): nothing shears.
    let out = rover.shear_on_impact(4.0, into);
    assert!(out.sheared.is_empty());
    assert!(rover.wheels.iter().all(|w| !w.inert));
    assert!(out.peak_wheel.is_some());
    assert!((out.peak_capacity - 6.0).abs() < 1e-9);

    // Fast forward hit: the front wheels (facing +Z) exceed their rating; rear survive.
    let out = rover.shear_on_impact(10.0, into);
    assert!(!out.sheared.is_empty());
    assert!(
        out.sheared.iter().all(|&i| rover.wheels[i].mount.z > 0.0),
        "only front wheels shear on a fast forward hit"
    );
    assert!(rover.wheels.iter().any(|w| !w.inert), "rear wheels survive");

    // Very fast hit: even the far (rear, share = bias) wheels exceed their rating → all shear.
    let out = rover.shear_on_impact(40.0, into);
    assert!(!out.sheared.is_empty());
    assert!(
        rover.wheels.iter().all(|w| w.inert),
        "a very fast hit shears every wheel"
    );
}

#[test]
fn wheelless_chassis_rests_on_its_belly_without_tunnelling() {
    // WI 618: with every wheel sheared inert, the chassis settles onto its belly contact rather
    // than tunnelling through the terrain — it drops a little (wheels gone), then comes to rest at
    // a finite, bounded height instead of falling away.
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let mut rover = rover_at(&terrain, 0.0, 0.0, 0.0);
    for _ in 0..2_000 {
        rover.step(&terrain, DT); // settle on its wheels
    }
    let h0 = rover.height_above_terrain(&terrain);
    for w in &mut rover.wheels {
        w.inert = true;
    }
    for _ in 0..4_000 {
        rover.step(&terrain, DT);
    }
    let h1 = rover.height_above_terrain(&terrain);
    assert!(rover.body.position.is_finite());
    // It sat down (lost its wheels) but did NOT tunnel away.
    assert!(h1 < h0, "chassis did not sit down: h0={h0}, h1={h1}");
    assert!(h1 > -0.5, "chassis tunnelled through the ground: h1={h1}");
    // And it came to rest (belly damping + friction arrested it).
    assert!(
        rover.body.velocity.length() < 0.5,
        "wheelless chassis did not settle: v={:?}",
        rover.body.velocity
    );
}

#[test]
fn stepping_is_deterministic() {
    let terrain = Terrain::default();
    let mut a = rover_at(&terrain, 100.0, 50.0, 0.2);
    let mut b = rover_at(&terrain, 100.0, 50.0, 0.2);
    for _ in 0..1_000 {
        a.step(&terrain, DT);
        b.step(&terrain, DT);
    }
    assert_eq!(a.body.position, b.body.position);
}

#[test]
fn mass_and_inertia_come_from_the_voxel_lattice() {
    let terrain = Terrain::default();
    let mut craft = VoxelCraft::new(0.5);
    for x in 0..3 {
        for z in 0..5 {
            craft.voxels.push(Voxel {
                cell: IVec3::new(x, 0, z),
                material: Material::COMPOSITE,
            });
        }
    }
    let mp = craft.mass_properties().unwrap();
    let rover = rover_at(&terrain, 0.0, 0.0, 0.0);
    assert!((rover.body.mass - mp.mass).abs() < 1e-9);
}

// --- WI 765: analytic-sphere contact (the acceptance milestone) ---

/// A landing direction with genuine — but drivable — local slope, so the acceptance test lands on
/// real relief (a crater rim / hillside) rather than a near-flat patch. On a large body the field's
/// features span tens of km, so an arbitrary spot can be nearly flat; scanning for slope makes the
/// kraken bounds a real gate.
fn sloped_landing_dir(field: &crate::surface_field::SurfaceField) -> DVec3 {
    let mut best = (0.0f64, DVec3::Y);
    for i in 0..4000 {
        let a = i as f64 * 0.618_033_988_75 * std::f64::consts::TAU;
        let y = -1.0 + 2.0 * (i as f64 + 0.5) / 4000.0;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let d = DVec3::new(r * a.cos(), y, r * a.sin());
        let slope = 1.0 - field.normal(d).dot(d).clamp(-1.0, 1.0);
        // A real slope, but not a near-cliff — keep it drivable.
        if slope > best.0 && slope < 0.10 {
            best = (slope, d);
        }
    }
    best.1
}

#[test]
fn rover_lands_parks_and_drives_on_the_analytic_sphere_without_the_kraken() {
    // THE ACCEPTANCE MILESTONE: a light editor-scale rover lands on, rests on, and drives across a
    // *generated cratered moon's* analytic surface field without the kraken — per-axis ω bounded, no
    // launch, finite everywhere — validated against the analytic surface (a `SurfacePatch`), not a
    // mesh. Same force law as the flat-terrain suite; only the surface source is the sphere.
    use crate::bodygen::{generate, Archetype};
    use crate::contact_surface::{ContactSurface, SurfacePatch};
    use crate::surface_field::SurfaceField;

    let asset = generate(918_273_645, Archetype::Moon);
    let field = SurfaceField::from_asset(&asset);
    let g = (asset.mu / (asset.radius * asset.radius)).max(1.0); // the moon's surface gravity

    let up0 = sloped_landing_dir(&field);
    let patch = SurfacePatch::new(field, up0);
    // The landing site is genuinely sloped (else the test would be trivially flat).
    let slope = 1.0 - patch.normal(0.0, 0.0).y;
    assert!(
        slope > 0.004,
        "landing site should have real slope, got {slope}"
    );

    let craft = station_craft(SuspensionSpec::for_cell_size(0.5), TireSpec::new(0.1));
    let ground = patch.height(0.0, 0.0);

    // Regime 1+2 — land (small drop) then park.
    let spawn_y = ground + 1.5;
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, spawn_y, 0.0), g)
        .expect("rover")
        .rover;
    let (mut mx, mut my, mut mz, mut max_y) = (0.0f64, 0.0f64, 0.0f64, f64::MIN);
    for step in 0..24_000 {
        rover.step(&patch, DT);
        assert!(
            rover.body.position.is_finite() && rover.body.velocity.is_finite(),
            "non-finite at step {step}"
        );
        max_y = max_y.max(rover.body.position.y);
        if step > 6_000 {
            let w = rover.body.angular_velocity();
            mx = mx.max(w.x.abs());
            my = my.max(w.y.abs());
            mz = mz.max(w.z.abs());
        }
    }
    // Per-axis kraken bound (bound each axis, the project's rover-testing lesson).
    assert!(
        mx < 3.0 && my < 3.0 && mz < 3.0,
        "tumbled while landing/parked: ω=({mx:.2},{my:.2},{mz:.2})"
    );
    // No launch: never flung above the spawn height.
    assert!(
        max_y < spawn_y + 1.0,
        "flung upward (kraken): max_y {max_y:.1} vs spawn {spawn_y:.1}"
    );
    // Parked: bounded (does not run away) and near-rest on the gentle slope.
    assert!(
        rover.body.velocity.length() < 1.5,
        "did not settle: |v| {:.2}",
        rover.body.velocity.length()
    );

    // Regime 3 — drive across the cratered surface.
    let asm = assemble_rover(&craft, DVec3::new(0.0, ground + 0.9, 0.0), g).expect("rover");
    let (mut rover, drive) = (asm.rover, asm.drive);
    for &i in &drive {
        rover.wheels[i].drive_torque = rover.body.mass * 2.0;
    }
    let start = rover.body.position;
    let (mut dx, mut dy, mut dz) = (0.0f64, 0.0f64, 0.0f64);
    for step in 0..24_000 {
        rover.step(&patch, DT);
        assert!(
            rover.body.position.is_finite() && rover.body.velocity.is_finite(),
            "non-finite while driving at step {step}"
        );
        if step > 2_000 {
            let w = rover.body.angular_velocity();
            dx = dx.max(w.x.abs());
            dy = dy.max(w.y.abs());
            dz = dz.max(w.z.abs());
        }
    }
    assert!(
        dx < 5.0 && dy < 5.0 && dz < 5.0,
        "tumbled while driving: ω=({dx:.2},{dy:.2},{dz:.2})"
    );
    // It actually drove somewhere on the surface (didn't stay stuck).
    let travelled = (rover.body.position - start).length();
    assert!(
        travelled > 1.0,
        "rover did not drive across the surface: {travelled:.2} m"
    );
}

#[test]
fn per_step_surface_queries_are_bounded_independent_of_craters() {
    // Design R8: the per-frame surface-query count is bounded by the vehicle (wheels + hull points),
    // NOT by the surface's crater/chunk content. A counting `ContactSurface` decorator proves the
    // per-step count stays within `3·(wheels + hull_points)` — a bound with no crater/chunk term.
    use crate::contact_surface::{ContactSurface, SurfacePatch};
    use crate::surface::SurfaceMaterial;
    use crate::surface_field::SurfaceField;
    use std::cell::Cell;

    struct Counting<'a, S: ContactSurface> {
        inner: &'a S,
        n: Cell<usize>,
    }
    impl<S: ContactSurface> ContactSurface for Counting<'_, S> {
        fn height(&self, x: f64, z: f64) -> f64 {
            self.n.set(self.n.get() + 1);
            self.inner.height(x, z)
        }
        fn normal(&self, x: f64, z: f64) -> DVec3 {
            self.n.set(self.n.get() + 1);
            self.inner.normal(x, z)
        }
        fn material_at(&self, x: f64, z: f64) -> SurfaceMaterial {
            self.n.set(self.n.get() + 1);
            self.inner.material_at(x, z)
        }
    }

    let craft = station_craft(SuspensionSpec::for_cell_size(0.5), TireSpec::new(0.1));
    let field = SurfaceField::new(2024, 800_000.0);
    let patch = SurfacePatch::new(field, DVec3::new(0.2, 0.9, 0.3));
    let ground = patch.height(0.0, 0.0);
    let mut rover = assemble_rover(&craft, DVec3::new(0.0, ground + 0.9, 0.0), 2.0)
        .expect("rover")
        .rover;
    for _ in 0..200 {
        rover.step(&patch, DT); // settle onto the surface
    }
    let counting = Counting {
        inner: &patch,
        n: Cell::new(0),
    };
    rover.step(&counting, DT);
    let queries = counting.n.get();
    let bound = 3 * (rover.wheels.len() + rover.hull_point_count());
    assert!(
            queries <= bound,
            "per-step surface queries {queries} exceed the vehicle bound {bound} (must be crater/chunk-independent)"
        );
    assert!(queries > 0, "expected some surface queries");
}

/// A patch at rest at the origin, rolling along +Z with +X to its side, under a load whose law slope
/// far exceeds the stick's damper (WI 3178).
fn patch_at_rest() -> Patch {
    Patch {
        point: DVec3::ZERO,
        forward: DVec3::Z,
        lateral: DVec3::X,
        v_lat: 0.0,
        law_slope: 1.0e6,
        law_fy: 0.0,
        grip_left: 300.0,
    }
}

const GRIP_K: f64 = 1.0e6;
const GRIP_C: f64 = 1.0e4;

#[test]
fn a_patch_holds_a_sideways_slip_inside_its_grip() {
    let anchor = DVec3::new(-0.0001, 0.0, 0.0);
    let (fy, out) = patch_grip(&patch_at_rest(), Some(anchor), GRIP_K, GRIP_C);
    assert!(
        (fy - (-GRIP_K * 0.0001)).abs() < 1e-9,
        "the stick pulls back: fy {fy}"
    );
    assert_eq!(out, Some(anchor), "the anchor holds");
}

#[test]
fn a_patch_slips_sideways_past_its_grip() {
    let patch = Patch {
        law_fy: -280.0,
        ..patch_at_rest()
    };
    let (fy, out) = patch_grip(&patch, Some(DVec3::new(-0.001, 0.0, 0.0)), GRIP_K, GRIP_C);
    assert_eq!(fy, -280.0, "1,000 N past 300 N of grip: the law's force");
    assert_eq!(out, Some(DVec3::ZERO), "the anchor moves to the patch");
}

#[test]
fn a_held_anchor_follows_the_wheel_along_its_roll() {
    let anchor = DVec3::new(-0.0001, 0.0, -0.002);
    let (_, out) = patch_grip(&patch_at_rest(), Some(anchor), GRIP_K, GRIP_C);
    assert_eq!(out, Some(DVec3::new(-0.0001, 0.0, 0.0)));
}

#[test]
fn a_rolling_patch_keeps_the_slip_angle_law() {
    let patch = Patch {
        law_slope: 0.5 * GRIP_C,
        law_fy: 123.0,
        v_lat: -0.01,
        ..patch_at_rest()
    };
    let (fy, out) = patch_grip(&patch, Some(DVec3::new(-0.0001, 0.0, 0.0)), GRIP_K, GRIP_C);
    assert_eq!(fy, 123.0, "the law, bit for bit");
    assert_eq!(out, Some(DVec3::ZERO));
}

#[test]
fn a_patch_without_load_drops_its_anchor() {
    let patch = Patch {
        grip_left: 0.0,
        law_fy: 7.0,
        ..patch_at_rest()
    };
    assert_eq!(
        patch_grip(&patch, Some(DVec3::X), GRIP_K, GRIP_C),
        (7.0, None)
    );
}

/// A braked, locked patch at rest at the origin, rolling along +Z with +X to its side (WI 3241): 300 N of
/// grip left and a 4,000 N·m brake on a 0.5 m wheel.
fn locked_patch() -> HoldPatch {
    HoldPatch {
        point: DVec3::ZERO,
        forward: DVec3::Z,
        lateral: DVec3::X,
        v_long: 0.0,
        spin: 0.0,
        brake: 4.0e3,
        radius: 0.5,
        grip_left: 300.0,
        law: 0.0,
    }
}

#[test]
fn an_unbraked_wheel_does_not_hold() {
    let patch = HoldPatch {
        brake: 0.0,
        ..locked_patch()
    };
    let anchor = Some(DVec3::new(0.0, 0.0, -0.0001));
    assert_eq!(brake_hold(&patch, anchor, GRIP_K, GRIP_C), (None, None));
}

#[test]
fn a_braked_wheel_holds_its_patch_on_the_stick() {
    let patch = HoldPatch {
        point: DVec3::new(0.0005, 0.0, 0.0),
        v_long: 0.001,
        ..locked_patch()
    };
    let (f, out) = brake_hold(&patch, Some(DVec3::new(0.0, 0.0, -0.0001)), GRIP_K, GRIP_C);
    let expected = -GRIP_K * 0.0001 - GRIP_C * 0.001;
    let f = f.expect("held");
    assert!((f - expected).abs() < 1e-9, "the stick pulls back: {f} N");
    assert_eq!(
        out,
        Some(DVec3::new(0.0005, 0.0, -0.0001)),
        "the anchor keeps its place along the roll and follows the patch sideways"
    );
    // Released, the next step has no hold and no anchor.
    let released = HoldPatch {
        brake: 0.0,
        ..patch
    };
    assert_eq!(brake_hold(&released, out, GRIP_K, GRIP_C), (None, None));
}

#[test]
fn a_braked_wheel_slips_past_its_grip_or_its_brake() {
    // 1,000 N against 300 N of grip, where the slip law gives 350 N; then 1,000 N against a 200 N
    // brake with ample grip, where the slip law gives nothing.
    let anchor = Some(DVec3::new(0.0, 0.0, -0.001));
    for patch in [
        HoldPatch {
            law: -350.0,
            ..locked_patch()
        },
        HoldPatch {
            grip_left: 1.0e4,
            brake: 100.0,
            ..locked_patch()
        },
    ] {
        assert_eq!(
            brake_hold(&patch, anchor, GRIP_K, GRIP_C),
            (None, Some(DVec3::ZERO)),
            "{patch:?}"
        );
    }
    // The same offset inside both limits holds.
    let patch = HoldPatch {
        grip_left: 1.0e4,
        ..locked_patch()
    };
    assert!(brake_hold(&patch, anchor, GRIP_K, GRIP_C).0.is_some());
}

/// Past its grip, a locked wheel whose slip law gives less than the grip slides at the grip (WI 3288),
/// opposing its offset, with the anchor at the patch.
#[test]
fn a_braked_wheel_slides_at_its_grip_where_the_slip_law_gives_less() {
    let patch = HoldPatch {
        law: -50.0,
        ..locked_patch()
    };
    for (anchor_z, force) in [(-0.001, -300.0), (0.001, 300.0)] {
        assert_eq!(
            brake_hold(&patch, Some(DVec3::new(0.0, 0.0, anchor_z)), GRIP_K, GRIP_C),
            (Some(force), Some(DVec3::ZERO)),
            "anchor at z {anchor_z}"
        );
    }
}

/// A strut's force cap is six times its corner's sprung weight at the rover's gravity or standard
/// gravity, whichever is greater (WI 3288).
#[test]
fn a_struts_force_cap_holds_its_weight_at_standard_gravity_or_more() {
    let corner = |g: f64| {
        let rover = assemble_rover(&chassis_with_stations(), DVec3::ZERO, g)
            .expect("a rover")
            .rover;
        (
            rover.body.mass / rover.wheels.len() as f64,
            rover.wheels[0].max_force,
        )
    };
    let (m, _) = corner(1.62);
    assert!(6.0 * m * 1.62 > 1.0e3, "above the floor at 1.62 m/s²");
    for (g, weight) in [(1.62, 9.80665), (9.81, 9.81), (20.0, 20.0)] {
        let (m, cap) = corner(g);
        let expected = 6.0 * m * weight;
        assert!(
            (cap - expected).abs() <= 1e-12 * expected,
            "at {g} m/s²: {cap} N against {expected} N"
        );
    }
}

#[test]
fn a_turning_or_unloaded_wheel_does_not_hold() {
    let anchor = Some(DVec3::new(0.0, 0.0, -0.0001));
    for patch in [
        HoldPatch {
            spin: 0.1,
            ..locked_patch()
        },
        HoldPatch {
            grip_left: 0.0,
            ..locked_patch()
        },
    ] {
        assert_eq!(
            brake_hold(&patch, anchor, GRIP_K, GRIP_C),
            (None, None),
            "{patch:?}"
        );
    }
}

#[test]
fn the_hold_sits_at_the_contact_frequency() {
    let asm = assemble_rover(&chassis_with_stations(), DVec3::ZERO, 1.62).expect("a rover");
    let rover = &asm.rover;
    let dt = SUBSTEP_DT;
    let (k, c) = rover.hold_rates(dt);
    let long = rover.patch_inverse_mass(DVec3::Z);
    let omega = contact_omega(dt);
    assert!((k * long - omega * omega).abs() < 1e-9 * omega * omega);
    assert!((c * long - 2.0 * CONTACT_DAMPING_RATIO * omega).abs() < 1e-9 * omega);
    let hold = rover.couplings(dt).hold;
    assert!((hold.stick - dt * omega).abs() < 1e-9 * dt * omega);
    assert!((hold.damping - 2.0 * CONTACT_DAMPING_RATIO * omega * dt).abs() < 1e-9 * omega * dt);
}

#[test]
fn rolling_resistance_fades_in_from_rest() {
    assert_eq!(rolling_force(100.0, 0.0), 0.0, "none at rest");
    assert!((rolling_force(100.0, 0.001) - (-100.0 * 0.1_f64.tanh())).abs() < 1e-12);
    for v in [0.2, 1.0, 30.0] {
        assert_eq!(rolling_force(100.0, v), -100.0, "the full drag at {v} m/s");
        assert_eq!(rolling_force(100.0, -v), 100.0, "the full drag at −{v} m/s");
    }
}

#[test]
fn the_grip_sits_at_the_contact_frequency() {
    let asm = assemble_rover(&chassis_with_stations(), DVec3::ZERO, 1.62).expect("a rover");
    let rover = &asm.rover;
    let dt = SUBSTEP_DT;
    let (k, c) = rover.grip_rates(dt);
    let lateral = rover.patch_inverse_mass(DVec3::X);
    assert!(
        lateral > 4.0 / rover.body.mass,
        "the patches' turning adds to their inverse mass"
    );
    let omega = contact_omega(dt);
    assert!((k * lateral - omega * omega).abs() < 1e-9 * omega * omega);
    assert!((c * lateral - 2.0 * CONTACT_DAMPING_RATIO * omega).abs() < 1e-9 * omega);
    let grip = rover.couplings(dt).grip;
    assert!((grip.stick - dt * omega).abs() < 1e-12, "{grip}");
    let rolling = AUDIT_ROLLING_RESISTANCE * (rover.body.mass / 4.0) * 1.62 / ROLLING_FADE_SPEED;
    let slip = rolling * rover.patch_inverse_mass(DVec3::Z) * dt;
    assert!(
        slip > 0.0 && (grip.slip - slip).abs() < 1e-12 * slip,
        "{grip}"
    );
    assert!(grip.passes(), "{grip}");
}

#[test]
fn an_airborne_or_inert_wheel_drops_its_anchor() {
    let mut r = collider_rover();
    r.body.position.y = 10.0;
    r.wheels[0].inert = true;
    for w in &mut r.wheels {
        w.grip_anchor = Some(DVec3::new(0.0, 0.0, 0.0));
        w.hold_anchor = Some(DVec3::new(0.0, 0.0, 0.0));
        w.brake = 1.0e3;
    }
    let flat = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    r.step(&flat, SUBSTEP_DT);
    for (i, w) in r.wheels.iter().enumerate() {
        assert_eq!(w.grip_anchor, None, "wheel {i}");
        assert_eq!(w.hold_anchor, None, "wheel {i}");
    }
}

#[test]
fn the_spin_takes_enough_sub_steps_to_fit_the_slip_bound() {
    for (h_lambda, n) in [
        (0.0, 1),
        (1.0, 1),
        (SLIP_BOUND, 1),
        (SLIP_BOUND * (1.0 + 1e-12), 2),
        (10.0, 9),
        (1000.0, MAX_SPIN_SUBSTEPS),
        (f64::NAN, 1),
        (f64::INFINITY, 1),
    ] {
        assert_eq!(spin_substep_count(h_lambda), n, "h·λ {h_lambda}");
    }
}

#[test]
fn a_wheels_spin_law_is_audited_at_its_sub_step() {
    let dt = SUBSTEP_DT;
    let mut asm = assemble_rover(&chassis_with_stations(), DVec3::ZERO, 1.62).expect("a rover");
    let live: Vec<Wheel> = asm
        .rover
        .wheels
        .iter()
        .filter(|w| !w.inert)
        .copied()
        .collect();
    let couplings = asm.rover.couplings(dt);
    assert_eq!(couplings.wheels.len(), live.len());
    for (w, c) in live.iter().zip(&couplings.wheels) {
        assert!(w.static_load > 0.0);
        let h_lambda =
            dt * 0.9 * w.grip_scale * 3.5 * w.static_load * w.slip_long * w.radius * w.radius
                / w.wheel_inertia;
        let slip = h_lambda / spin_substep_count(h_lambda) as f64;
        assert!((c.spin.slip - slip).abs() <= 1e-12 * slip, "{}", c.spin);
        assert_eq!(
            (c.spin.h_omega, c.spin.damping, c.spin.stick),
            (0.0, 0.0, 0.0)
        );
        assert!(c.spin.passes(), "{}", c.spin);
    }
    for w in asm.rover.wheels.iter_mut() {
        w.wheel_inertia *= 1e-4;
    }
    for c in asm.rover.couplings(dt).wheels {
        assert!(c.spin.slip > SLIP_BOUND, "past the cap: {}", c.spin);
        assert!(!c.spin.passes(), "{}", c.spin);
    }
}

/// A light wheel's spin sub-step is the single explicit step the rover took before WI 3279, bit for bit,
/// over a spread of spins, drive torques, brakes, patch speeds and slip angles.
#[test]
fn a_light_wheel_steps_its_spin_as_before() {
    let dt = SUBSTEP_DT;
    let fmax = 500.0;
    let mut cases = 0;
    let mut throttled = 0;
    for spin in [-30.0, -4.0, -0.7, 0.0, 0.3, 2.6, 4.0, 11.3, 57.0] {
        for drive_torque in [0.0, 50.0, 333.3] {
            for brake in [0.0, 20.0, 1.0e4] {
                for v_long in [0.9, -2.3, 0.0] {
                    for slip_angle in [0.0, 0.05, 1.2] {
                        let mut w = Wheel::new(DVec3::ZERO);
                        w.spin = spin;
                        w.drive_torque = drive_torque;
                        w.brake = brake;
                        assert!(dt * spin_rate(&w, fmax, v_long) <= SLIP_BOUND);
                        let s = (w.spin * w.radius - v_long) / (v_long.abs() + 1.0);
                        if drive_torque > 0.0 && traction_control(s) < 1.0 {
                            throttled += 1;
                        }
                        let (fx, fy) = tire_forces(s, slip_angle, fmax, w.slip_long, w.slip_lat);
                        let ground_torque = -fx * w.radius;
                        let drive = motor_torque(&w) * traction_control(s);
                        let mut stepped = w.spin + (drive + ground_torque) / w.wheel_inertia * dt;
                        stepped = apply_brake(stepped, w.brake, w.wheel_inertia, dt);
                        let (sfx, sfy, sspin) = spin_substeps(&w, v_long, slip_angle, fmax, dt);
                        assert_eq!(
                            (sfx.to_bits(), sfy.to_bits(), sspin.to_bits()),
                            (fx.to_bits(), fy.to_bits(), stepped.to_bits()),
                            "spin {spin}, drive {drive_torque}, brake {brake}, v {v_long}, angle {slip_angle}"
                        );
                        cases += 1;
                    }
                }
            }
        }
    }
    assert_eq!(cases, 729);
    assert!(throttled > 0, "traction control engaged in some cases");
}

/// The tire's longitudinal impulse on the chassis is the one it takes from the wheel's spin (WI 3279).
/// The fixture's light wheels sub-step at their static load. Set down on flat ground with no rolling
/// drag, the rover with its wheels spun up gains, over a twin set down with still wheels, the forward
/// momentum its wheels' `I·spin/r` loses. The twin takes out what settling the fixture does to both.
#[test]
fn a_spun_wheel_gives_the_chassis_what_it_takes_from_its_spin() {
    let terrain = Terrain {
        amplitude: 0.0,
        ..Default::default()
    };
    let dt = SUBSTEP_DT;
    let set_down = |spin: f64| {
        let mut rover = assemble_rover(&chassis_with_stations(), DVec3::ZERO, 9.81)
            .expect("a rover")
            .rover;
        rover.body.position.y = rover
            .wheels
            .iter()
            .map(|w| {
                let hub = rover.body.position + w.mount;
                terrain.height(hub.x, hub.z) + w.radius + w.rest_length - w.mount.y
            })
            .fold(f64::NEG_INFINITY, f64::max);
        for w in rover.wheels.iter_mut() {
            w.wheel_inertia *= 1e-2;
            w.rolling_scale = 0.0;
            w.spin = spin;
        }
        rover
    };
    let (mut spun, mut still) = (set_down(5.0), set_down(0.0));
    let w = spun.wheels[0];
    let fmax = terrain.material_at(0.0, 0.0).friction * w.grip_scale * w.static_load;
    assert!(
        dt * spin_rate(&w, fmax, 0.0) > SLIP_BOUND,
        "the wheels sub-step at their static load"
    );
    let wheels = |r: &Rover| {
        r.wheels
            .iter()
            .map(|w| w.wheel_inertia * w.spin / w.radius)
            .sum::<f64>()
    };
    let momentum = |r: &Rover| r.body.mass * r.body.velocity.z + wheels(r);
    let given = wheels(&spun);
    for _ in 0..480 {
        spun.step(&terrain, dt);
        still.step(&terrain, dt);
    }
    assert!(
        wheels(&spun) - wheels(&still) < 0.5 * given,
        "the wheels gave up their spin"
    );
    let gained = momentum(&spun) - momentum(&still);
    assert!(
        (gained - given).abs() < 1e-3 * given,
        "the spun rover kept {gained} of its wheels' {given} N·s"
    );
}

/// A heavy wheel's sub-steps are single steps over their share of the substep, and the forces it
/// returns are their mean (WI 3279). The cases slip far enough that the friction ellipse moves the
/// lateral force between sub-steps.
#[test]
fn a_heavy_wheels_sub_steps_are_single_steps_and_its_forces_their_mean() {
    let dt = SUBSTEP_DT;
    let (v_long, fmax) = (1.0, 1000.0);
    let mut w = Wheel::new(DVec3::ZERO);
    w.wheel_inertia = 1.0;
    w.wheel_inertia = dt * spin_rate(&w, fmax, v_long) / 10.0;
    w.drive_torque = 5.0;
    w.brake = 1.0;
    let n = spin_substep_count(dt * spin_rate(&w, fmax, v_long));
    assert_eq!(n, 9);
    let h = dt / n as f64;
    for (spin, slip_angle) in [(5.0, 1.2), (0.5, 0.8), (4.0, 0.4)] {
        w.spin = spin;
        let (fx, fy, end) = spin_substeps(&w, v_long, slip_angle, fmax, dt);
        let mut one = w;
        let (mut sx, mut sy) = (0.0, 0.0);
        let mut first = None;
        for _ in 0..n {
            let (x, y, s) = spin_substeps(&one, v_long, slip_angle, fmax, h);
            first.get_or_insert(y);
            sx += x;
            sy += y;
            one.spin = s;
        }
        let (mx, my) = (sx / n as f64, sy / n as f64);
        assert!(
            (first.expect("a sub-step") - my).abs() > 1e-3 * fmax,
            "the lateral force moves between sub-steps at spin {spin}"
        );
        assert!(
            (fx - mx).abs() <= 1e-12 * fmax && (fy - my).abs() <= 1e-12 * fmax,
            "spin {spin}: forces ({fx}, {fy}) against the sub-steps' mean ({mx}, {my})"
        );
        assert!(
            (end - one.spin).abs() <= 1e-12 * spin.abs().max(1.0),
            "spin {spin}: ends at {end} against {}",
            one.spin
        );
    }
}

/// A heavy wheel's spin settles on its rolling speed from either side without crossing it.
#[test]
fn a_heavy_wheels_spin_settles_without_crossing_its_rolling_speed() {
    let dt = SUBSTEP_DT;
    let (v_long, fmax) = (1.0, 1000.0);
    let mut w = Wheel::new(DVec3::ZERO);
    w.wheel_inertia = 1.0;
    w.wheel_inertia = dt * spin_rate(&w, fmax, v_long) / 3.5;
    assert!((dt * spin_rate(&w, fmax, v_long) - 3.5).abs() < 1e-9);
    let rolling = v_long / w.radius;
    for delta in [0.1, -0.1] {
        w.spin = rolling + delta;
        let (_, _, spin) = spin_substeps(&w, v_long, 0.0, fmax, dt);
        let after = spin - rolling;
        assert!(
            after * delta > 0.0 && after.abs() < delta.abs(),
            "offset {delta} became {after}"
        );
    }
}
