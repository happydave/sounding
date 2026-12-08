use super::*;
use crate::galaxy::{SectorId, StarClass, StarKind};
use crate::galaxy_sky::{cube_face, SkyEntry};

fn entry(direction: DVec3, magnitude: f64, t: f64, index: u32) -> SkyEntry {
    SkyEntry {
        direction: direction.normalize(),
        magnitude,
        effective_temperature: t,
        address: StarAddress {
            sector: SectorId::from_position(DVec3::ZERO).unwrap(),
            kind: StarKind::Class(StarClass::G),
            index,
            companion: false,
        },
    }
}

/// The published fit (research R.3): gamma sRGB 0–255, `t = T/100`.
fn helland(t_k: f64) -> [f64; 3] {
    let t = t_k / 100.0;
    let r = if t <= 66.0 {
        255.0
    } else {
        329.698727446 * (t - 60.0).powf(-0.1332047592)
    };
    let g = if t <= 66.0 {
        99.4708025861 * t.ln() - 161.1195681661
    } else {
        288.1221695283 * (t - 60.0).powf(-0.0755148492)
    };
    let b = if t >= 66.0 {
        255.0
    } else if t <= 19.0 {
        0.0
    } else {
        138.5177312231 * (t - 10.0).ln() - 305.0447927307
    };
    [
        r.clamp(0.0, 255.0),
        g.clamp(0.0, 255.0),
        b.clamp(0.0, 255.0),
    ]
}

fn to_gamma8(linear: f64) -> f64 {
    let c = if linear <= 0.0031308 {
        linear * 12.92
    } else {
        1.055 * linear.powf(1.0 / 2.4) - 0.055
    };
    c * 255.0
}

// --- D.2 (iii): the colour table ------------------------------------

#[test]
fn blackbody_table_matches_the_published_fit() {
    for (t, row) in BLACKBODY_TABLE {
        let h = helland(t);
        let m = h.iter().cloned().fold(0.0, f64::max);
        assert_eq!(m, 255.0, "{t} K: the fit's max channel is 255");
        for c in 0..3 {
            // Gamma-space comparison: the committed linear row, re-encoded.
            assert!(
                (to_gamma8(row[c]) - h[c]).abs() <= 1.0,
                "{t} K channel {c}: table {} vs fit {}",
                to_gamma8(row[c]),
                h[c]
            );
        }
        assert!((row.iter().cloned().fold(0.0, f64::max) - 1.0).abs() < 1e-9);
    }
    // Charity's CIE 1964 10° rows (research R.3 table), gamma sRGB 8-bit.
    for (t, want) in [
        (3000.0, [255.0, 180.0, 107.0]),
        (5800.0, [255.0, 240.0, 233.0]),
        (10000.0, [204.0, 219.0, 255.0]),
        (25000.0, [162.0, 193.0, 255.0]),
    ] {
        let got = blackbody_rgb(t);
        for c in 0..3 {
            assert!(
                (to_gamma8(got[c]) - want[c]).abs() <= 8.0,
                "{t} K channel {c}: {} vs Charity {}",
                to_gamma8(got[c]),
                want[c]
            );
        }
    }
    // Continuity + clamping.
    let a = blackbody_rgb(5499.999);
    let b = blackbody_rgb(5500.001);
    assert!((a[1] - b[1]).abs() < 1e-6);
    assert_eq!(blackbody_rgb(10.0), BLACKBODY_TABLE[0].1);
    assert_eq!(blackbody_rgb(1e9), BLACKBODY_TABLE[39].1);
    assert_eq!(blackbody_rgb(f64::NAN), BLACKBODY_TABLE[0].1);
    assert_eq!(blackbody_rgb(3000.0), BLACKBODY_TABLE[2].1);
}

// --- D.2 (iv): f16 --------------------------------------------------

#[test]
fn f16_encoding_round_trips_known_patterns() {
    for (v, bits) in [
        (0.0f32, 0x0000u16),
        (1.0, 0x3c00),
        (0.5, 0x3800),
        (-2.0, 0xc000),
        (65504.0, 0x7bff),
        (6.1035156e-5, 0x0400), // smallest normal
        (5.9604645e-8, 0x0001), // smallest subnormal
        (f32::INFINITY, 0x7c00),
    ] {
        assert_eq!(f32_to_f16_bits(v), bits, "{v}");
        assert_eq!(f16_bits_to_f32(bits), v, "{bits:#06x}");
    }
    // Round to nearest even: 1 + 2^-11 is exactly halfway between 1 and
    // 1 + 2^-10 — rounds to the even mantissa (1.0).
    assert_eq!(f32_to_f16_bits(1.0 + 2f32.powi(-11)), 0x3c00);
    assert_eq!(f32_to_f16_bits(1.0 + 2f32.powi(-10)), 0x3c01);
    assert_eq!(f32_to_f16_bits(1.0 + 3.0 * 2f32.powi(-11)), 0x3c02);
    assert_eq!(f32_to_f16_bits(1e6), 0x7c00, "overflow → inf");
    assert!(f16_bits_to_f32(f32_to_f16_bits(f32::NAN)).is_nan());
    // Every finite f16 round-trips exactly.
    for h in 0..0x7c00u16 {
        assert_eq!(f32_to_f16_bits(f16_bits_to_f32(h)), h, "{h:#06x}");
    }
}

// --- D.2 (ii): placement through the frame chain --------------------

#[test]
fn placement_follows_the_orientation_and_the_cubemap_convention() {
    let f = 64;
    let centre = (f / 2) as f64 - 0.5;
    // Galactic north → render +Y → layer 2's centre.
    let (face, px, py) = face_texel(galaxy_to_render(DVec3::Z), f);
    assert_eq!(face, 2);
    assert!((px - centre).abs() < 1e-9 && (py - centre).abs() < 1e-9);
    // The galactic centre (galaxy +x) → render −Z → cubemap +Z → layer 4.
    let (face, px, py) = face_texel(galaxy_to_render(DVec3::X), f);
    assert_eq!(face, 4);
    assert!((px - centre).abs() < 1e-9 && (py - centre).abs() < 1e-9);
    // Render +X → layer 0; render −Y → layer 3; render +Z → cubemap −Z → 5.
    assert_eq!(face_texel(DVec3::X, f).0, 0);
    assert_eq!(face_texel(-DVec3::Y, f).0, 3);
    assert_eq!(face_texel(DVec3::Z, f).0, 5);
    assert_eq!(face_texel(-DVec3::X, f).0, 1);
    // The orientation is a proper rotation (determinant +1, orthonormal).
    let m = glam::DMat3::from_cols(
        galaxy_to_render(DVec3::X),
        galaxy_to_render(DVec3::Y),
        galaxy_to_render(DVec3::Z),
    );
    assert!((m.determinant() - 1.0).abs() < 1e-12);
    assert!((m * m.transpose() - glam::DMat3::IDENTITY).abs_diff_eq(glam::DMat3::ZERO, 1e-12));
    // An off-centre direction lands where Bevy's `sample_cube_dir` puts
    // it: render (0.5, 1, 0) → face 2, u = 0.5, v = 0 → px = 0.75 f.
    let (face, px, py) = face_texel(DVec3::new(0.5, 1.0, 0.0).normalize(), f);
    assert_eq!(face, 2);
    assert!((px - (0.75 * f as f64 - 0.5)).abs() < 1e-9);
    assert!((py - centre).abs() < 1e-9);
    // And `cube_face` on the cubemap-space direction agrees with the
    // Vulkan table's +Y row (sc = +x, tc = +z).
    let (fc, u, v) = cube_face(render_to_cubemap(DVec3::new(0.5, 1.0, 0.0)));
    assert_eq!((fc, u, v), (2, 0.5, 0.0));
}

// --- D.2 (i), (v): flux conservation + the sprite split -------------

#[test]
fn flux_is_conserved_and_sprites_leave_the_faces() {
    // A seeded direction cloud (splitmix-style integers, no RNG dependency).
    let mut s = 0x9e37_79b9_7f4a_7c15u64;
    let mut next = || {
        s = s.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    };
    let mut entries = Vec::new();
    for i in 0..1000u32 {
        let d = DVec3::new(next() * 2.0 - 1.0, next() * 2.0 - 1.0, next() * 2.0 - 1.0);
        if d.length() < 1e-3 {
            continue;
        }
        let m = next() * 8.0;
        let t = 2500.0 + next() * 20000.0;
        entries.push(entry(d, m, t, i));
    }
    entries.sort_by(|a, b| a.magnitude.partial_cmp(&b.magnitude).unwrap());
    let spec = BakeSpec {
        face_px: 64,
        m_lim: 8.0,
        brightest_n: 10,
    };
    let b = bake(&entries, &spec, &StarCatalog::none());
    assert_eq!(b.sprites.len(), 10);
    assert_eq!(b.rasterised, entries.len() - 10);
    assert_eq!(b.faces.len(), 6 * face_bytes(64));
    // Σ luminance-weighted (here: per-channel) radiance × Ω = Σ flux × rgb,
    // over the stars whose footprint stayed on-face.
    let field = &entries[10..];
    let mut want = [0.0f64; 3];
    let mut on_face = 0;
    for e in field {
        let (_, px, py) = face_texel(galaxy_to_render(e.direction), 64);
        let x0 = px.floor();
        let y0 = py.floor();
        let inside = x0 >= 0.0 && y0 >= 0.0 && x0 + 1.0 < 64.0 && y0 + 1.0 < 64.0;
        if inside {
            on_face += 1;
            let fl = flux_of_magnitude(e.magnitude);
            let rgb = blackbody_rgb(e.effective_temperature);
            for c in 0..3 {
                want[c] += fl * rgb[c];
            }
        }
    }
    assert_eq!(b.edge_crossing, field.len() - on_face);
    println!(
        "flux conservation: {} on-face, {} edge-crossing (dropped)",
        on_face, b.edge_crossing
    );
    assert!(b.edge_crossing > 0 && on_face > 900);
    // With edge-crossers present, compare on a bake of the on-face stars only.
    let on_face_entries: Vec<SkyEntry> = field
        .iter()
        .filter(|e| {
            let (_, px, py) = face_texel(galaxy_to_render(e.direction), 64);
            let x0 = px.floor();
            let y0 = py.floor();
            x0 >= 0.0 && y0 >= 0.0 && x0 + 1.0 < 64.0 && y0 + 1.0 < 64.0
        })
        .cloned()
        .collect();
    let spec0 = BakeSpec {
        brightest_n: 0,
        ..spec.clone()
    };
    let bb = bake(&on_face_entries, &spec0, &StarCatalog::none());
    assert_eq!(bb.edge_crossing, 0);
    let mut got = [0.0f64; 3];
    for face in 0..6 {
        for y in 0..64 {
            for x in 0..64 {
                let rgb = texel_rgb(&bb, face, x, y);
                let omega = texel_solid_angle(64, x, y);
                for c in 0..3 {
                    got[c] += rgb[c] as f64 * omega;
                }
            }
        }
    }
    for c in 0..3 {
        // f16 texels: ~1e-3 relative per texel, averaging down over the sum.
        assert!(
            ((got[c] - want[c]) / want[c]).abs() < 2e-3,
            "channel {c}: {} vs {}",
            got[c],
            want[c]
        );
    }
    // (v) The sprite set is absent from the faces: baking the field alone
    // gives the same bytes.
    let field_only = bake(field, &spec0, &StarCatalog::none());
    assert_eq!(field_only.faces, b.faces);
    assert!(b.sprites[0].magnitude <= b.sprites[9].magnitude);
    assert!(b.sprites.iter().all(|s| s.label.starts_with("g:")));
    // Alpha is 1 everywhere.
    assert!(b
        .faces
        .chunks(8)
        .all(|t| t[6..8] == 0x3c00u16.to_le_bytes()));
    // Every texel's solid angle is positive and the corner is 3^-1.5 of the centre.
    let c = texel_solid_angle(64, 31, 31);
    let k = texel_solid_angle(64, 0, 0);
    assert!((k / c - (1.0f64 + 2.0 * (31.5f64 / 32.0).powi(2)).powf(-1.5)).abs() < 1e-3);
    // A single star of V = 0 at a face centre (galactic north → render
    // +Y → layer 2): the texels' radiance × Ω sums to one Vega unit.
    let one = bake(
        &[entry(DVec3::Z, 0.0, 5772.0, 0)],
        &spec0,
        &StarCatalog::none(),
    );
    let mut sum = 0.0;
    for y in 0..64 {
        for x in 0..64 {
            sum += texel_rgb(&one, 2, x, y)[0] as f64 * texel_solid_angle(64, x, y);
        }
    }
    assert!((sum - 1.0).abs() < 2e-3, "{sum}");
}

// --- D.2 (vi), (vii): the sprite law and the PSF --------------------

#[test]
fn sprite_law_and_psf_are_as_documented() {
    assert_eq!(sprite_radius_px(2.0), SPRITE_R0_PX);
    assert_eq!(sprite_radius_px(6.0), SPRITE_R0_PX);
    assert!((sprite_radius_px(0.0) - SPRITE_R0_PX * det_pow10(0.4)).abs() < 1e-6);
    assert_eq!(
        sprite_radius_px(-3.0),
        SPRITE_R_MAX_PX,
        "30 px is capped at 12"
    );
    assert_eq!(sprite_radius_px(-20.0), SPRITE_R_MAX_PX);
    let mut last = f64::INFINITY;
    let mut m = -5.0;
    while m <= 8.0 {
        let r = sprite_radius_px(m);
        assert!(r <= last + 1e-12, "radius not monotone at {m}");
        last = r;
        m += 0.25;
    }
    assert!((sprite_intensity(2.0) - 1.0).abs() < 1e-9);
    assert!((sprite_intensity(-1.0) - 1.0).abs() < 1e-9);
    assert!((sprite_intensity(4.5) - det_pow10(-1.0)).abs() < 1e-9);
    let psf = psf_texture(32);
    assert_eq!(psf.len(), 32 * 32);
    let total: u64 = psf.iter().map(|&b| b as u64).sum();
    // The bump's integral over the unit disc is π/3 of the square's area
    // ≈ 0.2618 × 1024 × 255 ≈ 68 400; the sampled sum lands near it.
    assert!((total as f64 - 68_400.0).abs() < 1_500.0, "{total}");
    // Radial symmetry: the four mirror images agree exactly.
    for y in 0..32 {
        for x in 0..32 {
            let v = psf[y * 32 + x];
            assert_eq!(v, psf[y * 32 + (31 - x)]);
            assert_eq!(v, psf[(31 - y) * 32 + x]);
            assert_eq!(v, psf[x * 32 + y]);
        }
    }
    assert_eq!(psf[0], 0, "corner outside the disc");
    assert!(psf[15 * 32 + 15] >= 250, "centre is bright");
}
