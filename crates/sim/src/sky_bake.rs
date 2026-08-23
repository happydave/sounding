//! The headless **skybox bake** (WI 1138, universe-gen slice 7 — design
//! item 7; U6 every rendered star resolves to an address, U8 the app
//! consumes, never generates): turns a sky catalog (`galaxy_sky::sky_catalog`
//! output — unit direction, apparent V, colour temperature, address) into
//! the two products the app's star-sky plugin uploads and draws:
//!
//! - **six cube-map faces** of linear-HDR RGBA f16 texels, in wgpu layer
//!   order `+X −X +Y −Y +Z −Z`, holding the faint field — every star fainter
//!   than the sprite set, splatted with a flux-conserving 2 × 2 bilinear
//!   footprint and divided by its texel's solid angle, so a texel holds
//!   **radiance in Vega-irradiance per steradian** (`VEGA_LUX` converts to
//!   cd/m²);
//! - the **sprite set** — the brightest `brightest_n` entries, excluded from
//!   the faces (each star is rendered exactly once), each with its
//!   render-frame direction, magnitude, table colour, address and label.
//!
//! **Frames.** Sky directions are galaxy-frame (z toward the north Galactic
//! pole). [`galaxy_to_render`] is the fixed rotation to Bevy's y-up render
//! frame (render +Y = galactic north, render −Z = from the Sun toward the
//! galactic centre). Cube-map space is the render direction with **z
//! negated** (Bevy samples `ray * (1, 1, −1)` — cube maps are left-handed),
//! and the face table is the atlas's `cube_face` — the same table as Bevy's
//! `sample_cube_dir` and the Vulkan cube-map spec (plan research R.5).
//!
//! **Colour.** [`blackbody_rgb`]: linear sRGB, D65, **maximum channel = 1**
//! (a colour-preserving convention — a 3 000 K star's luminance is ~0.57 of
//! its V flux; the Stellarium/Celestia "table colour × intensity" spelling),
//! from Tanner Helland's fit to Mitchell Charity's CIE 1964 10° blackbody
//! data (research R.3, Confirmed), committed as a 40-row table.
//!
//! **Determinism.** No libm: fluxes are `det_pow10`, the solid angle is a
//! sqrt chain, the PSF is a polynomial bump, f16 encoding is bit arithmetic;
//! accumulation order is the catalog's (magnitude, address). The galaxy
//! no-libm source scan covers this file, and the bake product is pinned by
//! a digest golden (`galaxy_digest`).

use crate::formation_math::det_pow10;
use crate::galaxy::StarAddress;
use crate::galaxy_hyg::StarCatalog;
use crate::galaxy_sky::{flux_of_magnitude, SkyEntry};
use glam::DVec3;

// ---------------------------------------------------------------------------
// Constants (plan "The bake", "Radiance → Bevy units", "Sprites")
// ---------------------------------------------------------------------------

/// Default face resolution (texels per side); a centre texel ≈ 5.3′.
pub const BAKE_FACE_PX: usize = 1024;
/// Default bake cut: the binocular sky (from HOME, 9.2 k real + 11.5 k
/// procedural systems — measured in the plan survey D.6).
pub const BAKE_MAG_LIMIT: f64 = 8.0;
/// Default sprite count (the brightest N, live).
pub const BAKE_SPRITES: usize = 256;

/// A V = 0 star delivers 2.54 × 10⁻⁶ lux outside the atmosphere (research
/// R.1, **Confirmed**, stjarnhimlen.se radfaq). A face texel holds
/// Vega-units per steradian, so `VEGA_LUX × texel` is cd/m² — the physical
/// `Skybox.brightness` for this buffer.
pub const VEGA_LUX: f64 = 2.54e-6;

/// The saturation magnitude of the sprite law: at or fainter than this a
/// sprite is `SPRITE_R0_PX` wide with intensity ∝ flux; brighter, intensity
/// stays 1 and the radius grows (Stellarium's shape, research R.2).
pub const SPRITE_M_SAT: f64 = 2.0;
/// Apparent sprite radius at the saturation magnitude, screen pixels.
pub const SPRITE_R0_PX: f64 = 3.0;
/// The radius cap, screen pixels.
pub const SPRITE_R_MAX_PX: f64 = 12.0;

/// The fixed galaxy → render rotation: render `(x, y, z)` = galaxy
/// `(−y, z, −x)` (determinant +1). Render +Y is galactic north; render −Z is
/// galaxy +x (from the Sun toward the galactic centre).
pub fn galaxy_to_render(d: DVec3) -> DVec3 {
    DVec3::new(-d.y, d.z, -d.x)
}

/// The render → cube-map-space direction Bevy's skybox shader samples with:
/// z negated (cube maps are left-handed y-up).
pub fn render_to_cubemap(d: DVec3) -> DVec3 {
    DVec3::new(d.x, d.y, -d.z)
}

// ---------------------------------------------------------------------------
// Blackbody colour (research R.3)
// ---------------------------------------------------------------------------

/// Linear sRGB (D65), maximum channel = 1, per 1 000 K from 1 000 K to
/// 40 000 K: Tanner Helland's published polynomial fit (CC BY-SA 4.0 text;
/// R² 0.987–0.998) evaluated at each row, decoded from gamma sRGB to linear
/// and normalised — the test `blackbody_table_matches_the_published_fit`
/// re-derives every row from the polynomial in test code (where libm is
/// allowed) and checks Charity's four 10° rows. Comments carry the fit's
/// gamma-encoded 8-bit values.
pub const BLACKBODY_TABLE: [(f64, [f64; 3]); 40] = [
    (1000.0, [1.000000, 0.057671, 0.000000]),  // sRGB8 255,68,0
    (2000.0, [1.000000, 0.249635, 0.004355]),  // sRGB8 255,137,14
    (3000.0, [1.000000, 0.440764, 0.155677]),  // sRGB8 255,177,110
    (4000.0, [1.000000, 0.615970, 0.381740]),  // sRGB8 255,206,166
    (5000.0, [1.000000, 0.775918, 0.616738]),  // sRGB8 255,228,206
    (6000.0, [1.000000, 0.922843, 0.845576]),  // sRGB8 255,246,237
    (7000.0, [0.893027, 0.889067, 1.000000]),  // sRGB8 243,242,255
    (8000.0, [0.724641, 0.789658, 1.000000]),  // sRGB8 221,230,255
    (9000.0, [0.641610, 0.736865, 1.000000]),  // sRGB8 210,223,255
    (10000.0, [0.588681, 0.701615, 1.000000]), // sRGB8 202,218,255
    (11000.0, [0.550733, 0.675468, 1.000000]), // sRGB8 196,214,255
    (12000.0, [0.521601, 0.654849, 1.000000]), // sRGB8 191,211,255
    (13000.0, [0.498212, 0.637921, 1.000000]), // sRGB8 187,209,255
    (14000.0, [0.478825, 0.623621, 1.000000]), // sRGB8 184,207,255
    (15000.0, [0.462372, 0.611281, 1.000000]), // sRGB8 181,205,255
    (16000.0, [0.448148, 0.600455, 1.000000]), // sRGB8 179,203,255
    (17000.0, [0.435670, 0.590832, 1.000000]), // sRGB8 176,202,255
    (18000.0, [0.424593, 0.582185, 1.000000]), // sRGB8 174,201,255
    (19000.0, [0.414659, 0.574346, 1.000000]), // sRGB8 172,199,255
    (20000.0, [0.405677, 0.567185, 1.000000]), // sRGB8 171,198,255
    (21000.0, [0.397495, 0.560601, 1.000000]), // sRGB8 169,197,255
    (22000.0, [0.389995, 0.554513, 1.000000]), // sRGB8 168,196,255
    (23000.0, [0.383084, 0.548857, 1.000000]), // sRGB8 166,195,255
    (24000.0, [0.376685, 0.543578, 1.000000]), // sRGB8 165,195,255
    (25000.0, [0.370733, 0.538633, 1.000000]), // sRGB8 164,194,255
    (26000.0, [0.365176, 0.533984, 1.000000]), // sRGB8 163,193,255
    (27000.0, [0.359971, 0.529601, 1.000000]), // sRGB8 162,192,255
    (28000.0, [0.355079, 0.525456, 1.000000]), // sRGB8 161,192,255
    (29000.0, [0.350470, 0.521526, 1.000000]), // sRGB8 160,191,255
    (30000.0, [0.346114, 0.517793, 1.000000]), // sRGB8 159,190,255
    (31000.0, [0.341989, 0.514237, 1.000000]), // sRGB8 158,190,255
    (32000.0, [0.338074, 0.510845, 1.000000]), // sRGB8 157,189,255
    (33000.0, [0.334351, 0.507602, 1.000000]), // sRGB8 156,189,255
    (34000.0, [0.330803, 0.504498, 1.000000]), // sRGB8 156,188,255
    (35000.0, [0.327417, 0.501521, 1.000000]), // sRGB8 155,188,255
    (36000.0, [0.324180, 0.498662, 1.000000]), // sRGB8 154,187,255
    (37000.0, [0.321080, 0.495913, 1.000000]), // sRGB8 154,187,255
    (38000.0, [0.318108, 0.493266, 1.000000]), // sRGB8 153,186,255
    (39000.0, [0.315255, 0.490714, 1.000000]), // sRGB8 152,186,255
    (40000.0, [0.312513, 0.488252, 1.000000]), // sRGB8 152,186,255
];

/// The table colour of a blackbody at `temperature` K: piecewise-linear
/// between rows, clamped to the table's ends; non-finite → the first row.
pub fn blackbody_rgb(temperature: f64) -> [f64; 3] {
    let first = BLACKBODY_TABLE[0];
    let last = BLACKBODY_TABLE[BLACKBODY_TABLE.len() - 1];
    if !temperature.is_finite() || temperature <= first.0 {
        return first.1;
    }
    if temperature >= last.0 {
        return last.1;
    }
    let mut i = 0;
    while BLACKBODY_TABLE[i + 1].0 < temperature {
        i += 1;
    }
    let (t0, c0) = BLACKBODY_TABLE[i];
    let (t1, c1) = BLACKBODY_TABLE[i + 1];
    let f = (temperature - t0) / (t1 - t0);
    [
        c0[0] + (c1[0] - c0[0]) * f,
        c0[1] + (c1[1] - c0[1]) * f,
        c0[2] + (c1[2] - c0[2]) * f,
    ]
}

// ---------------------------------------------------------------------------
// The sprite law (plan "Sprites")
// ---------------------------------------------------------------------------

/// Apparent sprite radius in screen pixels for an apparent magnitude.
pub fn sprite_radius_px(magnitude: f64) -> f64 {
    if magnitude >= SPRITE_M_SAT {
        SPRITE_R0_PX
    } else {
        (SPRITE_R0_PX * det_pow10(0.2 * (SPRITE_M_SAT - magnitude))).min(SPRITE_R_MAX_PX)
    }
}

/// Sprite intensity (≤ 1): flux relative to the saturation magnitude,
/// clamped at 1 above it.
pub fn sprite_intensity(magnitude: f64) -> f64 {
    if magnitude >= SPRITE_M_SAT {
        flux_of_magnitude(magnitude) / flux_of_magnitude(SPRITE_M_SAT)
    } else {
        1.0
    }
}

/// The sprite's alpha texture: an `n × n` single-channel (R8) polynomial
/// bump `(1 − r²)²` for `r < 1` (`r` = 1 at the texture edge), zero outside —
/// a Gaussian-shaped disc spelled without `exp`. Row-major, top row first.
pub fn psf_texture(n: usize) -> Vec<u8> {
    let mut out = vec![0u8; n * n];
    let half = n as f64 * 0.5;
    for y in 0..n {
        for x in 0..n {
            let dx = (x as f64 + 0.5 - half) / half;
            let dy = (y as f64 + 0.5 - half) / half;
            let r2 = dx * dx + dy * dy;
            let a = if r2 < 1.0 {
                let t = 1.0 - r2;
                t * t
            } else {
                0.0
            };
            out[y * n + x] = (a * 255.0 + 0.5) as u8;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// f16 encoding (plan D.1, bit arithmetic only)
// ---------------------------------------------------------------------------

/// IEEE 754 binary16 bits of an `f32`, round-to-nearest-even; overflow
/// becomes infinity, NaN stays NaN, subnormals are produced exactly.
pub fn f32_to_f16_bits(v: f32) -> u16 {
    let bits = v.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let mant = bits & 0x7f_ffff;
    if exp == 0xff {
        // Inf or NaN.
        return sign | 0x7c00 | if mant != 0 { 0x200 } else { 0 };
    }
    let e = exp - 127 + 15;
    if e >= 0x1f {
        return sign | 0x7c00; // overflow → inf
    }
    if e <= 0 {
        // Subnormal or zero in f16.
        if e < -10 {
            return sign; // underflow → ±0
        }
        let m = mant | 0x80_0000; // implicit 1
        let shift = (14 - e) as u32; // 24 − 10 − e
        let half_ulp = 1u32 << (shift - 1);
        let rem = m & ((1 << shift) - 1);
        let mut r = m >> shift;
        if rem > half_ulp || (rem == half_ulp && (r & 1) == 1) {
            r += 1;
        }
        return sign | r as u16;
    }
    let mut r = ((e as u32) << 10) | (mant >> 13);
    let rem = mant & 0x1fff;
    if rem > 0x1000 || (rem == 0x1000 && (r & 1) == 1) {
        r += 1; // may carry into the exponent (correct: rounds up to the next binade / inf)
    }
    sign | r as u16
}

/// The `f32` of binary16 bits (the exact inverse for every finite f16).
pub fn f16_bits_to_f32(h: u16) -> f32 {
    let sign = ((h & 0x8000) as u32) << 16;
    let exp = ((h >> 10) & 0x1f) as u32;
    let mant = (h & 0x3ff) as u32;
    let bits = if exp == 0 {
        if mant == 0 {
            sign
        } else {
            // Subnormal: normalise.
            let mut m = mant;
            let mut e: i32 = 1;
            while m & 0x400 == 0 {
                m <<= 1;
                e -= 1;
            }
            m &= 0x3ff;
            sign | (((e - 15 + 127) as u32) << 23) | (m << 13)
        }
    } else if exp == 0x1f {
        sign | 0x7f80_0000 | (mant << 13)
    } else {
        sign | ((exp + 127 - 15) << 23) | (mant << 13)
    };
    f32::from_bits(bits)
}

// ---------------------------------------------------------------------------
// The bake (plan D.1)
// ---------------------------------------------------------------------------

/// What to bake.
#[derive(Clone, Debug, PartialEq)]
pub struct BakeSpec {
    /// Texels per face side.
    pub face_px: usize,
    /// The catalog cut the entries were queried to (recorded, not applied —
    /// the caller queries `sky_catalog` to it).
    pub m_lim: f64,
    /// The brightest N entries become sprites and leave the faces.
    pub brightest_n: usize,
}

impl Default for BakeSpec {
    fn default() -> Self {
        BakeSpec {
            face_px: BAKE_FACE_PX,
            m_lim: BAKE_MAG_LIMIT,
            brightest_n: BAKE_SPRITES,
        }
    }
}

/// One live sprite star.
#[derive(Clone, Debug, PartialEq)]
pub struct SpriteStar {
    /// Unit direction, **render frame**.
    pub direction: DVec3,
    /// Apparent V.
    pub magnitude: f64,
    /// Table colour (linear sRGB, max channel 1).
    pub rgb: [f64; 3],
    /// Effective temperature, K (the overlay).
    pub temperature: f64,
    pub address: StarAddress,
    /// The catalog name / `HIP n` / `HYG n`, or the procedural address.
    pub label: String,
}

/// The bake product.
#[derive(Clone, Debug, PartialEq)]
pub struct SkyBake {
    pub spec: BakeSpec,
    /// Six faces in layer order `+X −X +Y −Y +Z −Z`, each `face_px²` texels of
    /// RGBA binary16 (8 bytes per texel, little-endian), row-major, top row
    /// first: Vega-units per steradian, alpha 1.
    pub faces: Vec<u8>,
    pub sprites: Vec<SpriteStar>,
    /// Entries rasterised into the faces.
    pub rasterised: usize,
    /// Rasterised entries whose 2 × 2 footprint crossed a face edge (their
    /// off-face weights were dropped — the recorded approximation).
    pub edge_crossing: usize,
}

/// Bytes per face at `face_px`.
pub fn face_bytes(face_px: usize) -> usize {
    face_px * face_px * 8
}

/// The solid angle (sr) of texel `(x, y)` on a face of `f` texels per side:
/// `(2/f)² · (1 + u² + v²)^(−3/2)` at the texel centre — a sqrt chain.
pub fn texel_solid_angle(f: usize, x: usize, y: usize) -> f64 {
    let s = 2.0 / f as f64;
    let u = (x as f64 + 0.5) * s - 1.0;
    let v = (y as f64 + 0.5) * s - 1.0;
    let q = 1.0 + u * u + v * v;
    s * s / (q * q.sqrt())
}

/// Face and texel-space coordinates (`px`, `py` in `[−0.5, f − 0.5]`,
/// texel centres at integers) of a render-frame direction.
pub fn face_texel(direction_render: DVec3, f: usize) -> (usize, f64, f64) {
    let (face, u, v) = crate::galaxy_sky::cube_face(render_to_cubemap(direction_render));
    let px = (u + 1.0) * 0.5 * f as f64 - 0.5;
    let py = (v + 1.0) * 0.5 * f as f64 - 0.5;
    (face, px, py)
}

/// Bake `entries` (a `sky_catalog` result: sorted by magnitude then address,
/// galaxy-frame directions) under `spec`; `catalog` supplies sprite labels.
pub fn bake(entries: &[SkyEntry], spec: &BakeSpec, catalog: &StarCatalog) -> SkyBake {
    let f = spec.face_px.max(1);
    let n_sprites = spec.brightest_n.min(entries.len());
    let (sprite_entries, field) = entries.split_at(n_sprites);

    // Sprites: the brightest, excluded from the faces.
    let sprites: Vec<SpriteStar> = sprite_entries
        .iter()
        .map(|e| SpriteStar {
            direction: galaxy_to_render(e.direction),
            magnitude: e.magnitude,
            rgb: blackbody_rgb(e.effective_temperature),
            temperature: e.effective_temperature,
            address: e.address,
            label: catalog
                .star(e.address)
                .map(|c| c.label())
                .unwrap_or_else(|_| e.address.to_string()),
        })
        .collect();

    // Bucket the field by face (entry order kept within a face).
    let mut buckets: [Vec<usize>; 6] = Default::default();
    for (i, e) in field.iter().enumerate() {
        let (face, _, _) = face_texel(galaxy_to_render(e.direction), f);
        buckets[face].push(i);
    }

    // One face at a time: accumulate RGB flux (f32), divide by the texel
    // solid angle, encode.
    let mut faces = Vec::with_capacity(6 * face_bytes(f));
    let mut edge_crossing = 0usize;
    let mut acc = vec![0f32; f * f * 3];
    for bucket in &buckets {
        acc.iter_mut().for_each(|v| *v = 0.0);
        for &i in bucket {
            let e = &field[i];
            let (_, px, py) = face_texel(galaxy_to_render(e.direction), f);
            let flux = flux_of_magnitude(e.magnitude);
            let rgb = blackbody_rgb(e.effective_temperature);
            let x0 = px.floor();
            let y0 = py.floor();
            let fx = px - x0;
            let fy = py - y0;
            let mut dropped = false;
            for (dx, dy, w) in [
                (0i64, 0i64, (1.0 - fx) * (1.0 - fy)),
                (1, 0, fx * (1.0 - fy)),
                (0, 1, (1.0 - fx) * fy),
                (1, 1, fx * fy),
            ] {
                let x = x0 as i64 + dx;
                let y = y0 as i64 + dy;
                if x < 0 || y < 0 || x >= f as i64 || y >= f as i64 {
                    if w > 0.0 {
                        dropped = true;
                    }
                    continue;
                }
                let t = ((y as usize) * f + x as usize) * 3;
                let fw = flux * w;
                acc[t] += (fw * rgb[0]) as f32;
                acc[t + 1] += (fw * rgb[1]) as f32;
                acc[t + 2] += (fw * rgb[2]) as f32;
            }
            if dropped {
                edge_crossing += 1;
            }
        }
        for y in 0..f {
            for x in 0..f {
                let inv = 1.0 / texel_solid_angle(f, x, y);
                let t = (y * f + x) * 3;
                for c in 0..3 {
                    let v = (acc[t + c] as f64 * inv) as f32;
                    faces.extend_from_slice(&f32_to_f16_bits(v).to_le_bytes());
                }
                faces.extend_from_slice(&f32_to_f16_bits(1.0).to_le_bytes());
            }
        }
    }

    SkyBake {
        // The spec as applied: `face_px` clamped to ≥ 1 so `texel_rgb` and the
        // uploader read the size the faces were actually baked at.
        spec: BakeSpec {
            face_px: f,
            ..spec.clone()
        },
        faces,
        sprites,
        rasterised: field.len(),
        edge_crossing,
    }
}

/// Decode one texel's RGB (Vega-units per steradian) from a bake's faces.
pub fn texel_rgb(bake: &SkyBake, face: usize, x: usize, y: usize) -> [f32; 3] {
    let f = bake.spec.face_px;
    let o = face * face_bytes(f) + (y * f + x) * 8;
    let ch = |k: usize| {
        f16_bits_to_f32(u16::from_le_bytes([
            bake.faces[o + 2 * k],
            bake.faces[o + 2 * k + 1],
        ]))
    };
    [ch(0), ch(1), ch(2)]
}

#[cfg(test)]
mod tests {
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
}
