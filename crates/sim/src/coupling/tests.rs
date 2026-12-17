use super::*;
use crate::contact::{face_inverse_mass, pair_contact, sized_contact};
use crate::voxel::{Material, Voxel, VoxelCraft};
use glam::IVec3;

fn block(n: i32, material: Material, cell: f64) -> VoxelCraft {
    let mut c = VoxelCraft::new(cell);
    for x in 0..n {
        for y in 0..n {
            for z in 0..n {
                c.voxels.push(Voxel {
                    cell: IVec3::new(x, y, z),
                    material,
                });
            }
        }
    }
    c
}

/// The spectral radius of one semi-implicit Euler step of `x'' = −k·x − c·x'` (unit mass): `v` first,
/// then `x` with the new `v`.
fn spectral_radius(k: f64, c: f64, h: f64) -> f64 {
    let (a, b) = (1.0 - h * h * k, h * (1.0 - h * c));
    let (p, q) = (-h * k, 1.0 - h * c);
    let trace = a + q;
    let det = a * q - b * p;
    let disc = trace * trace / 4.0 - det;
    if disc >= 0.0 {
        (trace / 2.0).abs() + disc.sqrt()
    } else {
        det.sqrt()
    }
}

/// The audit's stability group is the integrator's: below 4 one step contracts, above 4 it grows, at
/// light, critical and heavy damping. The harness's own reading of a coupling, against the step map it
/// models.
#[test]
fn the_stability_group_is_the_step_maps_bound() {
    let h = 0.004;
    for zeta in [0.5, 1.0, 3.0] {
        let (mut below, mut above) = (0, 0);
        for i in 1..=200 {
            let omega = 0.01 * i as f64 / h;
            let (k, c) = (omega * omega, 2.0 * zeta * omega);
            let group = coupling(k, c, 0.0, 1.0, 1.0, h).stability();
            let rho = spectral_radius(k, c, h);
            if group < 3.95 {
                below += 1;
                assert!(
                    rho < 1.0,
                    "ζ {zeta}, h·ω {}: group {group}, ρ {rho}",
                    omega * h
                );
            } else if group > 4.05 {
                above += 1;
                assert!(
                    rho > 1.0,
                    "ζ {zeta}, h·ω {}: group {group}, ρ {rho}",
                    omega * h
                );
            }
        }
        assert!(
            below > 0 && above > 0,
            "ζ {zeta}: {below} below, {above} above"
        );
    }
}

/// Each margin fails on its own, at the bound plus 1 %; the four bounds together pass; NaN fails.
#[test]
fn each_margin_fails_alone() {
    let at = Coupling {
        h_omega: CONTACT_OMEGA_DT_MAX,
        damping: DAMPING_H_MAX,
        slip: SLIP_BOUND,
        stick: CONTACT_OMEGA_DT_MAX,
    };
    assert!(at.passes(), "{at}");
    let over = [
        Coupling {
            h_omega: 1.01 * CONTACT_OMEGA_DT_MAX,
            ..at
        },
        Coupling {
            damping: 1.01 * DAMPING_H_MAX,
            ..at
        },
        Coupling {
            slip: 1.01 * SLIP_BOUND,
            ..at
        },
        Coupling {
            stick: 1.01 * CONTACT_OMEGA_DT_MAX,
            ..at
        },
        Coupling {
            h_omega: f64::NAN,
            ..at
        },
        Coupling {
            damping: f64::NAN,
            ..at
        },
        Coupling {
            slip: f64::NAN,
            ..at
        },
        Coupling {
            stick: f64::NAN,
            ..at
        },
    ];
    for c in over {
        assert!(!c.passes(), "{c}");
    }
}

/// Equal masses and springs: the modes are `√((3 ∓ √5)/2)·√(k/m)` and the ride mode's shape puts the
/// unsprung mass at `(√5 − 1)/2` of the sprung one's travel.
#[test]
fn a_quarter_car_of_equal_masses_and_springs() {
    let (m, k, c) = (2.0, 50.0, 3.0);
    let q = quarter_car(m, m, k, c, k, c);
    let base = (k / m).sqrt();
    let ride = ((3.0 - 5.0_f64.sqrt()) / 2.0).sqrt() * base;
    let hop = ((3.0 + 5.0_f64.sqrt()) / 2.0).sqrt() * base;
    assert!((q.ride - ride).abs() < 1e-9 * ride, "ride {}", q.ride);
    assert!((q.hop - hop).abs() < 1e-9 * hop, "hop {}", q.hop);
    let u = 0.618_033_988_749_894_9;
    let zeta = c * ((1.0 - u) * (1.0 - u) + u * u) / (2.0 * ride * m * (1.0 + u * u));
    assert!(
        (q.heave_zeta - zeta).abs() < 1e-9 * zeta,
        "ζ {}",
        q.heave_zeta
    );
}

/// The inverse masses of a 1 m cell and of a 2³ block, summed by hand over one face (every face is
/// alike by symmetry): a cell's corner has `1/m + 3/m` along the normal and `4/m ± 1.5/m` in the
/// plane; the block's sixteen face vertices sum to `40/m` and `64/m`.
#[test]
fn face_inverse_mass_matches_a_hand_sum() {
    for (n, normal, tangential, points) in [(1, 16.0, 22.0, 4), (2, 40.0, 64.0, 16)] {
        let v = block(n, Material::COMPOSITE, 1.0);
        let m = v.mass_properties().expect("mass").mass;
        let inv = face_inverse_mass(m, &v).expect("sizable");
        assert!(
            (inv.normal * m - normal).abs() < 1e-9 * normal,
            "{n}³ normal {}",
            inv.normal * m
        );
        assert!(
            (inv.tangential * m - tangential).abs() < 1e-9 * tangential,
            "{n}³ tangential {}",
            inv.tangential * m
        );
        assert_eq!(inv.points, points, "{n}³ points");
    }
}

/// The default contact on a lone 0.1 m aluminium cube (2.7 kg) is far outside the margins, at the
/// workshop's substep and at the rover's: past the explicit step's bound of 4, it diverges.
#[test]
fn the_default_contact_fails_on_a_light_cube() {
    let v = block(1, Material::ALUMINIUM, 0.1);
    let m = v.mass_properties().expect("mass").mass;
    let inv = face_inverse_mass(m, &v).expect("sizable");
    for h in [0.004, 1.0 / 1920.0] {
        let c = body_coupling(&ContactParams::default(), &inv, m, 9.81, h);
        assert!(!c.passes() && c.stability() > 4.0, "h {h}: {c}");
    }
}

/// A sized contact's stick (WI 3177) sits on the `h·ω` bound, on one body and as a pair of two, and a
/// stiffer stick fails while every other margin holds.
#[test]
fn a_sized_stick_sits_on_the_bound_and_a_stiffer_one_fails() {
    let v = block(2, Material::COMPOSITE, 1.0);
    let m = v.mass_properties().expect("mass").mass;
    let inv = face_inverse_mass(m, &v).expect("sizable");
    let h = 0.004;
    let own = sized_contact(&inv, h);
    let pair = pair_contact(&own, &own);
    for (label, c) in [
        ("on the ground", body_coupling(&own, &inv, m, 9.81, h)),
        ("as a pair", pair_coupling(&pair, &inv, &inv, m, 9.81, h)),
    ] {
        assert!(
            (c.stick - CONTACT_OMEGA_DT_MAX).abs() <= 1e-12,
            "{label}: stick {}",
            c.stick
        );
        assert!(c.passes(), "{label}: {c}");
    }
    let stiffer = ContactParams {
        stick_stiffness: 1.1 * own.stick_stiffness,
        ..own
    };
    let c = body_coupling(&stiffer, &inv, m, 9.81, h);
    assert!(
        !c.passes() && c.h_omega <= CONTACT_OMEGA_DT_MAX * (1.0 + 1e-9),
        "a stiffer stick: {c}"
    );
}
