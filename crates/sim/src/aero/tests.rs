use super::*;
use crate::fluid::FluidMedium;

fn air() -> FluidSample {
    FluidMedium::EARTHLIKE.sample_altitude(0.0)
}
fn water() -> FluidSample {
    FluidMedium::EARTHLIKE.sample_altitude(-10.0)
}
fn vacuum() -> FluidSample {
    FluidMedium::VACUUM.sample_altitude(0.0)
}

// --- I1 lift (thin-airfoil) ---

#[test]
fn lift_slope_is_two_pi_near_zero() {
    // dCl/dα ≈ 2π per radian (thin-airfoil theory).
    let slope = (lift_coefficient(0.02) - lift_coefficient(-0.02)) / 0.04;
    assert!((slope - TAU).abs() < 1e-6, "lift slope {slope} ≠ 2π");
    // Odd function.
    assert!((lift_coefficient(0.1) + lift_coefficient(-0.1)).abs() < 1e-12);
}

#[test]
fn lift_stalls_past_the_stall_angle() {
    let peak = lift_coefficient(STALL);
    assert!(lift_coefficient(0.6) < peak, "post-stall Cl should drop");
    assert!(lift_coefficient(0.5) < peak);
    // The peak is near the stall angle.
    assert!(peak > lift_coefficient(0.1));
}

#[test]
fn lift_is_zero_in_vacuum_present_in_air_and_water() {
    // Body axis +x, flow mostly +x with a little +y → small AoA.
    let v = DVec3::new(100.0, 8.0, 0.0);
    let fwd = DVec3::X;
    assert_eq!(lift_force(&vacuum(), v, fwd, 4.0), DVec3::ZERO);
    let air_lift = lift_force(&air(), v, fwd, 4.0);
    let water_lift = lift_force(&water(), v, fwd, 4.0);
    assert!(air_lift.length() > 0.0, "air produces lift");
    assert!(
        water_lift.length() > air_lift.length(),
        "denser water, more lift"
    );
    // Lift is perpendicular to the velocity.
    assert!(air_lift.dot(v).abs() < 1e-6 * air_lift.length() * v.length() + 1e-6);
}

#[test]
fn lift_is_zero_when_axis_aligned_with_flow() {
    let v = DVec3::new(100.0, 0.0, 0.0);
    assert_eq!(lift_force(&air(), v, DVec3::X, 4.0), DVec3::ZERO);
}

// --- I3 transonic area-ruling, compressible-only ---

#[test]
fn sound_speed_only_in_a_gas() {
    let a = sound_speed(&air()).expect("air has a sound speed");
    assert!(
        (a - 340.0).abs() < 30.0,
        "sea-level sound speed ~340 m/s, got {a}"
    );
    assert!(
        sound_speed(&water()).is_none(),
        "water incompressible (by design)"
    );
    assert!(sound_speed(&vacuum()).is_none());
}

#[test]
fn wave_drag_peaks_transonic_zero_subsonic() {
    let f = 0.5;
    assert_eq!(wave_drag_coefficient(0.5, f), 0.0, "subsonic: no wave drag");
    let at1 = wave_drag_coefficient(1.0, f);
    let at2 = wave_drag_coefficient(2.0, f);
    assert!(at1 > 0.0);
    assert!(at1 > at2, "declines supersonically: {at1} vs {at2}");
    assert!(
        at1 > wave_drag_coefficient(0.85, f),
        "rises through transonic"
    );
}

#[test]
fn smooth_body_has_less_wave_drag_than_abrupt() {
    // Smooth taper vs an abrupt step, same peak area.
    let smooth = [(0, 1.0), (1, 2.0), (2, 3.0), (3, 2.0), (4, 1.0)];
    let abrupt = [(0, 0.0), (1, 3.0), (2, 3.0), (3, 0.0), (4, 0.0)];
    let fs = area_ruling_factor(&smooth);
    let fa = area_ruling_factor(&abrupt);
    assert!(
        fa > fs,
        "abrupt body has a larger area-ruling factor: {fa} vs {fs}"
    );
    // → larger wave drag at the same Mach.
    assert!(wave_drag_coefficient(1.1, fa) > wave_drag_coefficient(1.1, fs));
}

#[test]
fn wave_drag_force_zero_in_water_and_vacuum() {
    // A speed that is supersonic in air.
    let v = DVec3::new(600.0, 0.0, 0.0);
    let f = 0.5;
    assert!(
        wave_drag_force(&air(), v, f, 4.0).length() > 0.0,
        "air: wave drag"
    );
    assert_eq!(
        wave_drag_force(&water(), v, f, 4.0),
        DVec3::ZERO,
        "water: no wave drag (incompressible)"
    );
    assert_eq!(wave_drag_force(&vacuum(), v, f, 4.0), DVec3::ZERO);
}

// --- I2 stability ---

#[test]
fn center_of_pressure_is_the_area_centroid() {
    // Symmetric area curve → CoP at the middle.
    let curve = [(0, 1.0), (1, 2.0), (2, 1.0)];
    // centroid = (0.5·1 + 1.5·2 + 2.5·1)/4 = (0.5+3+2.5)/4 = 1.5
    assert!((center_of_pressure(&curve, 1.0) - 1.5).abs() < 1e-9);
}

#[test]
fn pitching_moment_is_restoring_when_cop_aft_of_com() {
    // Body axis +x; CoP aft of CoM means toward −x (behind, for a craft moving
    // +x). A positive-AoA lift (+y) at the aft CoP makes a moment that pitches
    // the nose toward the flow (reduces AoA) — weathervaning.
    let cop_offset = DVec3::new(-2.0, 0.0, 0.0); // aft of CoM
    let lift = DVec3::new(0.0, 100.0, 0.0); // upward lift
    let moment = pitching_moment(cop_offset, lift);
    // Moment about z; an aft upward force pitches the nose down (−z here),
    // opposing the nose-up that created the +AoA → restoring.
    assert!(
        moment.z < 0.0,
        "aft CoP gives a restoring (nose-down) moment"
    );
    // A forward CoP would be destabilising (opposite sign).
    let fwd_moment = pitching_moment(DVec3::new(2.0, 0.0, 0.0), lift);
    assert!(fwd_moment.z > 0.0);
}

#[test]
fn pitch_damping_opposes_spin_and_vanishes_in_vacuum() {
    let omega = DVec3::new(0.0, 0.0, 0.5);
    let air_damp = pitch_damping_moment(&air(), 100.0, omega, 4.0, 2.0, 0.1);
    // Opposes the spin (anti-parallel) and is nonzero in a dense medium.
    assert!(
        air_damp.dot(omega) < 0.0,
        "damping must oppose angular velocity"
    );
    assert!(air_damp.length() > 0.0);
    // Denser water damps harder at the same spin/speed.
    let water_damp = pitch_damping_moment(&water(), 100.0, omega, 4.0, 2.0, 0.1);
    assert!(water_damp.length() > air_damp.length());
    // Vacuum and rest produce no damping (medium-parameterised).
    assert_eq!(
        pitch_damping_moment(&vacuum(), 100.0, omega, 4.0, 2.0, 0.1),
        DVec3::ZERO
    );
    assert_eq!(
        pitch_damping_moment(&air(), 0.0, omega, 4.0, 2.0, 0.1),
        DVec3::ZERO
    );
}

#[test]
fn windward_faces_expose_only_the_oncoming_direction() {
    use crate::voxel::{Material, Voxel, VoxelCraft};
    use glam::IVec3;

    // A single voxel: all six faces exposed; only the +x face is windward to +x flow.
    let mut single = VoxelCraft::new(1.0);
    single.voxels.push(Voxel {
        cell: IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    let exp = windward_faces(&single, DVec3::X);
    assert_eq!(exp.len(), 1);
    assert!(
        (exp[0].exposed_area - 6.0).abs() < 1e-9,
        "6 faces of area 1"
    );
    assert!(
        (exp[0].windward_area - 1.0).abs() < 1e-9,
        "one face faces +x"
    );

    // A 2-voxel bar along x: the shared interior face is culled (each has 5 exposed),
    // and only the leading (+x) voxel takes windward area for +x flow.
    let mut bar = VoxelCraft::new(1.0);
    bar.voxels.push(Voxel {
        cell: IVec3::new(0, 0, 0),
        material: Material::ALUMINIUM,
    });
    bar.voxels.push(Voxel {
        cell: IVec3::new(1, 0, 0),
        material: Material::ALUMINIUM,
    });
    let exp = windward_faces(&bar, DVec3::X);
    let lead = exp.iter().find(|e| e.cell.x == 1).unwrap();
    let trail = exp.iter().find(|e| e.cell.x == 0).unwrap();
    assert!(
        (lead.exposed_area - 5.0).abs() < 1e-9,
        "interior face culled"
    );
    assert!(
        (lead.windward_area - 1.0).abs() < 1e-9,
        "leading face windward"
    );
    assert!(
        trail.windward_area.abs() < 1e-9,
        "trailing voxel not windward"
    );

    // At rest (zero flow) nothing is windward.
    let rest = windward_faces(&bar, DVec3::ZERO);
    assert!(rest.iter().all(|e| e.windward_area.abs() < 1e-9));
}

#[test]
fn windward_shadowing_attenuates_a_body_behind_a_blocker() {
    use crate::voxel::{Material, Voxel, VoxelCraft};
    use glam::IVec3;

    // Flow +Z: a body at z=0, a gap at z=1, a blocker (shield) at z=2.
    let body = IVec3::new(0, 0, 0);
    let shield = IVec3::new(0, 0, 2);
    let mut craft = VoxelCraft::new(1.0);
    craft.voxels.push(Voxel {
        cell: body,
        material: Material::ALUMINIUM,
    });
    craft.voxels.push(Voxel {
        cell: shield,
        material: Material::ALUMINIUM,
    });
    let exp = windward_faces(&craft, DVec3::Z);
    let body_w = exp.iter().find(|e| e.cell == body).unwrap().windward_area;
    let shield_w = exp.iter().find(|e| e.cell == shield).unwrap().windward_area;
    assert!(shield_w > 0.0, "the shield faces the flow");
    assert!(
        body_w < shield_w,
        "the shadowed body is attenuated: body {body_w} vs shield {shield_w}"
    );
    assert!(
        body_w <= 0.2,
        "the shadowed body keeps only a little windward area: {body_w}"
    );

    // Remove the shield: the body is directly exposed and recovers full windward area.
    let mut solo = VoxelCraft::new(1.0);
    solo.voxels.push(Voxel {
        cell: body,
        material: Material::ALUMINIUM,
    });
    let body_solo = windward_faces(&solo, DVec3::Z)[0].windward_area;
    assert!(
        (body_solo - shield_w).abs() < 1e-9,
        "an exposed body has full windward area: {body_solo}"
    );
    assert!(
        body_w < body_solo,
        "shadowing reduced the body's windward area: {body_w} < {body_solo}"
    );
}
