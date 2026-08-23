//! The galaxy determinism + aggregate harness (WI 1129, plan E): the
//! exhaustive sector-population digest under `GALAXY_OUTPUT_VERSION`, the
//! committed goldens — `galaxy_sector_digests.txt` (exact hashes over a
//! pinned address set), `galaxy_histograms.txt` (class / multiplicity /
//! M_V / [Fe/H] / age distributions over the near-HOME corpus, compared by
//! the shared chi-squared drift rule, never exact), `sky_atlas.pgm` (the
//! cubemap-cross atlas from HOME at V ≤ 6.5, byte-exact) — the no-libm
//! source scan over the galaxy files, the F.2 emit → generate → check
//! property, and the owner-readable report probes.

use crate::body_digest::Fnv;
use crate::galaxy::{Companion, SectorPopulation, SectorStar, GALAXY_OUTPUT_VERSION};
use crate::galaxy_hyg::CatalogStar;
use crate::orbit::Orbit;
use crate::star_digest::digest_star;

/// Exhaustive digest of a sector population (plan E.1): the output version,
/// the sector, every star (address, position bits, the shared stellar
/// digest, system seed) and every companion (address, stellar digest, the
/// seven orbit elements), in population order, then — since WI 1137 — every
/// catalog star of the leaf (every record field) — one `Fnv`, the crate's
/// byte conventions. The destructuring is exhaustive on purpose (the
/// `body_digest` idiom): a new field on any of these records is a compile
/// error here, so the layout is always a conscious decision.
pub fn digest_population(p: &SectorPopulation) -> u64 {
    let SectorPopulation {
        sector,
        stars,
        catalog,
    } = p;
    let mut h = Fnv::new();
    h.u64(GALAXY_OUTPUT_VERSION as u64);
    h.u64(sector.bits());
    h.u64(stars.len() as u64);
    for s in stars {
        let SectorStar {
            address,
            position,
            star,
            system_seed,
            companion,
        } = s;
        h.str(&address.to_string());
        h.f64(position.x);
        h.f64(position.y);
        h.f64(position.z);
        h.u64(digest_star(star));
        h.u64(*system_seed);
        match companion {
            None => h.u64(0),
            Some(c) => {
                let Companion {
                    address: c_address,
                    star: c_star,
                    orbit,
                } = c;
                let Orbit {
                    mu,
                    semi_major_axis,
                    eccentricity,
                    arg_periapsis,
                    mean_anomaly_at_epoch,
                    epoch,
                    sense,
                } = orbit;
                h.u64(1);
                h.str(&c_address.to_string());
                h.u64(digest_star(c_star));
                h.f64(*mu);
                h.f64(*semi_major_axis);
                h.f64(*eccentricity);
                h.f64(*arg_periapsis);
                h.f64(*mean_anomaly_at_epoch);
                h.f64(*epoch);
                h.f64(*sense);
            }
        }
    }
    h.u64(catalog.len() as u64);
    for c in catalog {
        let CatalogStar {
            address,
            hip,
            name,
            constellation,
            position,
            absolute_v,
            temperature,
            temperature_source,
            colour_index,
            spectral_type,
            distance,
            census_class,
        } = c;
        h.str(&address.to_string());
        h.u64(hip.map(u64::from).unwrap_or(u64::MAX));
        h.str(name.as_deref().unwrap_or(""));
        h.str(constellation.as_deref().unwrap_or(""));
        h.f64(position.x);
        h.f64(position.y);
        h.f64(position.z);
        h.f64(*absolute_v);
        h.f64(*temperature);
        h.str(temperature_source.label());
        h.f64(colour_index.unwrap_or(f64::NAN));
        h.str(spectral_type.as_deref().unwrap_or(""));
        h.str(distance.label());
        h.str(census_class.map(|c| c.slug()).unwrap_or("none"));
    }
    h.finish()
}

#[cfg(test)]
mod tests {
    /// The shipped star catalog (test-only cache, WI 1138).
    fn shipped() -> &'static StarCatalog {
        crate::galaxy_hyg::tests::shipped_catalog()
    }

    use super::*;
    use crate::bodygen::Rng;
    use crate::check::check_report;
    use crate::content::{self, Catalog, Record};
    use crate::formation_digest::drift::{chi_squared, CHI2_CRIT_P001};
    use crate::galaxy::{
        class_fraction, sample_sector, star_at, star_pack_text, Galaxy, SectorId, StarAddress,
        StarClass, HOME, LEAF_SIDE_PC, ROOT_SIDE_PC,
    };
    use crate::galaxy_hyg::StarCatalog;
    use crate::galaxy_sky::{absolute_v_magnitude, atlas_pgm, sky_catalog, system_absolute_v};
    use crate::system_emit::generate_system;
    use glam::DVec3;

    const GOLDEN_SECTORS: &str = include_str!("../golden/galaxy_sector_digests.txt");
    const GOLDEN_HIST: &str = include_str!("../golden/galaxy_histograms.txt");
    const GOLDEN_ATLAS: &[u8] = include_bytes!("../golden/sky_atlas.pgm");
    const GOLDEN_BAKE: &str = include_str!("../golden/sky_bake_digests.txt");

    fn leaf_at(p: DVec3) -> SectorId {
        SectorId::from_position(p).expect("pinned position inside the cube")
    }

    /// The pinned address set (plan E.1): HOME's leaf, its six face
    /// neighbours, and five distant leaves.
    fn pinned_sectors() -> Vec<(String, SectorId)> {
        let home = leaf_at(HOME);
        let c = home.centre();
        let mut v = vec![("home".to_string(), home)];
        for (name, d) in [
            ("home+x", DVec3::X),
            ("home-x", -DVec3::X),
            ("home+y", DVec3::Y),
            ("home-y", -DVec3::Y),
            ("home+z", DVec3::Z),
            ("home-z", -DVec3::Z),
        ] {
            v.push((name.to_string(), leaf_at(c + d * LEAF_SIDE_PC)));
        }
        v.push(("centre".to_string(), leaf_at(DVec3::new(4.0, 4.0, 4.0))));
        v.push(("r4kpc".to_string(), leaf_at(DVec3::new(-4000.0, 0.0, 0.0))));
        v.push((
            "r12kpc".to_string(),
            leaf_at(DVec3::new(-12_000.0, 0.0, 0.0)),
        ));
        v.push((
            "r16kpc".to_string(),
            leaf_at(DVec3::new(-16_000.0, 0.0, 0.0)),
        ));
        v.push((
            "home-z1kpc".to_string(),
            leaf_at(DVec3::new(HOME.x, HOME.y, 1000.0)),
        ));
        v
    }

    /// The golden matrix (WI 1138 plan F.1): every pinned sector with the
    /// shipped catalog (`sector:`) **and** with none (`procedural:` — WI
    /// 1129's population, I1).
    fn golden_matrix() -> Vec<(String, u64)> {
        let mut rows: Vec<(String, u64)> = pinned_sectors()
            .into_iter()
            .map(|(name, id)| {
                (
                    format!("sector:{name}:{id}"),
                    digest_population(&sample_sector(shipped(), id)),
                )
            })
            .collect();
        let none = StarCatalog::none();
        rows.extend(pinned_sectors().into_iter().map(|(name, id)| {
            (
                format!("procedural:{name}:{id}"),
                digest_population(&sample_sector(&none, id)),
            )
        }));
        rows
    }

    fn render_golden(rows: &[(String, u64)]) -> String {
        let mut out = format!("output_version: {GALAXY_OUTPUT_VERSION}\n");
        out.push_str(&format!("catalog: {}\n", shipped().identity()));
        for (label, digest) in rows {
            out.push_str(&format!("{label} {digest:016x}\n"));
        }
        out
    }

    /// `(output_version, catalog identity line, rows)`; the `catalog:` header
    /// is optional so a pre-1138 golden still parses (and then fails the
    /// identity assertion, naming the gap).
    fn parse_golden(text: &str) -> (u32, Option<String>, Vec<(String, u64)>) {
        let mut lines = text.lines().peekable();
        let header = lines.next().expect("golden file: missing header");
        let version = header
            .strip_prefix("output_version: ")
            .and_then(|v| v.parse().ok())
            .expect("golden file: malformed header");
        let catalog = lines
            .peek()
            .and_then(|l| l.strip_prefix("catalog: "))
            .map(|c| c.to_string());
        if catalog.is_some() {
            lines.next();
        }
        let rows = lines
            .map(|l| {
                let (label, hex) = l.rsplit_once(' ').expect("golden file: malformed line");
                let d = u64::from_str_radix(hex, 16).expect("golden file: malformed digest hex");
                (label.to_string(), d)
            })
            .collect();
        (version, catalog, rows)
    }

    /// THE sector-digest harness (I1): every pinned sector re-digests to
    /// its committed value, with and without the catalog.
    #[test]
    fn golden_sector_digests_match() {
        let (version, catalog, committed) = parse_golden(GOLDEN_SECTORS);
        assert_eq!(
            version, GALAXY_OUTPUT_VERSION,
            "golden generated at output_version {version}, but the build is \
             {GALAXY_OUTPUT_VERSION} — regenerate the goldens"
        );
        assert_eq!(
            catalog.as_deref(),
            Some(shipped().identity().as_str()),
            "golden generated against another star catalog document — regenerate"
        );
        let fresh = golden_matrix();
        assert_eq!(committed.len(), fresh.len(), "golden matrix size changed");
        for ((cl, cd), (fl, fd)) in committed.iter().zip(&fresh) {
            assert_eq!(cl, fl, "golden matrix order/labels drifted");
            assert_eq!(
                cd, fd,
                "sector digest drifted for `{cl}` — unintended galaxy change, or bump \
                 GALAXY_OUTPUT_VERSION deliberately"
            );
        }
    }

    /// Regeneration (run explicitly); refuses when a row present in both the
    /// committed and the fresh matrix changed at an unchanged version (new
    /// rows and header lines are allowed — WI 1138 plan F.1; a *pack* change
    /// moves every `sector:` row and fires this by intent); bootstrap from
    /// empty allowed.
    #[test]
    #[ignore = "regenerates the committed golden file; run explicitly"]
    fn regenerate_golden_sector_digests() {
        let fresh = golden_matrix();
        if !GOLDEN_SECTORS.trim().is_empty() {
            let (old_version, _, old) = parse_golden(GOLDEN_SECTORS);
            let changed = old
                .iter()
                .any(|(label, d)| fresh.iter().any(|(fl, fd)| fl == label && fd != d));
            if changed && old_version == GALAXY_OUTPUT_VERSION {
                panic!(
                    "refusing to regenerate: an existing sector digest changed but \
                     GALAXY_OUTPUT_VERSION is still {GALAXY_OUTPUT_VERSION} — bump it \
                     deliberately first (a changed star catalog document moves every \
                     `sector:` row: that is a deliberate sky change, bump too)"
                );
            }
        }
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("golden/galaxy_sector_digests.txt");
        std::fs::write(&path, render_golden(&fresh)).expect("write golden file");
        println!("wrote {} entries to {}", fresh.len(), path.display());
    }

    // -----------------------------------------------------------------
    // Histogram golden (plan E.1, review N2): the 32-pc corpus, drift rule.
    // -----------------------------------------------------------------

    /// Corpus radius, pc (plan freedom: ≥ 200 leaves).
    const CORPUS_RADIUS_PC: f64 = 32.0;
    /// M_V bin edges: 1-mag bins from −1 to 17, the last bin open-ended.
    const MV_EDGES: [f64; 19] = [
        -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0,
        16.0, 17.0,
    ];
    /// [Fe/H] bin edges over the compression range (−1.4, 0.6), 0.2 dex.
    const FEH_EDGES: [f64; 11] = [-1.4, -1.2, -1.0, -0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6];
    /// Age bin edges, 1 Gyr, 0–13.
    const AGE_EDGES: [f64; 14] = [
        0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0,
    ];

    fn corpus() -> Vec<SectorId> {
        crate::galaxy::tests::leaves_within(HOME, CORPUS_RADIUS_PC)
    }

    fn bin_by_edges(v: f64, edges: &[f64]) -> usize {
        edges.partition_point(|&e| e <= v)
    }

    fn fresh_histograms() -> Vec<(String, Vec<u64>)> {
        let mut class = vec![0u64; 5];
        let mut multiplicity: Vec<[u64; 2]> = vec![[0, 0]; 5];
        let mut mv = vec![0u64; MV_EDGES.len() + 1];
        let mut feh = vec![0u64; FEH_EDGES.len() + 1];
        let mut age = vec![0u64; AGE_EDGES.len() + 1];
        // WI 1137: the procedural rows are the merged survivors; the catalog
        // rows count the corpus's real stars by census class (+ none) and
        // by absolute V.
        let mut catalog_class = vec![0u64; 6];
        let mut catalog_mv = vec![0u64; MV_EDGES.len() + 1];
        for id in corpus() {
            let pop = sample_sector(shipped(), id);
            for s in pop.stars {
                let c = s.class() as usize;
                class[c] += 1;
                multiplicity[c][s.companion.is_some() as usize] += 1;
                mv[bin_by_edges(absolute_v_magnitude(&s.star), &MV_EDGES)] += 1;
                feh[bin_by_edges(s.star.metallicity, &FEH_EDGES)] += 1;
                age[bin_by_edges(s.star.age, &AGE_EDGES)] += 1;
            }
            for c in pop.catalog {
                catalog_class[c.census_class.map(|k| k as usize).unwrap_or(5)] += 1;
                catalog_mv[bin_by_edges(c.absolute_v, &MV_EDGES)] += 1;
            }
        }
        let mut rows = vec![("hist class:".to_string(), class)];
        for c in StarClass::ALL {
            rows.push((
                format!("hist multiplicity {}:", c.slug()),
                multiplicity[c as usize].to_vec(),
            ));
        }
        rows.push(("hist mv:".to_string(), mv));
        rows.push(("hist feh:".to_string(), feh));
        rows.push(("hist age:".to_string(), age));
        rows.push(("hist catalog class:".to_string(), catalog_class));
        rows.push(("hist catalog mv:".to_string(), catalog_mv));
        rows
    }

    fn render_hist_golden(rows: &[(String, Vec<u64>)]) -> String {
        let mut out = format!("output_version: {GALAXY_OUTPUT_VERSION}\n");
        out.push_str(&format!("catalog: {}\n", shipped().identity()));
        out.push_str(&format!(
            "edges corpus: radius {CORPUS_RADIUS_PC} pc around HOME\n"
        ));
        out.push_str(&format!("edges mv: {MV_EDGES:?}\n"));
        out.push_str(&format!("edges feh: {FEH_EDGES:?}\n"));
        out.push_str(&format!("edges age: {AGE_EDGES:?}\n"));
        for (label, counts) in rows {
            let nums: Vec<String> = counts.iter().map(|c| c.to_string()).collect();
            out.push_str(&format!("{label} {}\n", nums.join(" ")));
        }
        out
    }

    #[allow(clippy::type_complexity)]
    fn parse_hist_golden(text: &str) -> (u32, Vec<String>, Vec<(String, Vec<u64>)>) {
        let mut lines = text.lines();
        let header = lines.next().expect("histogram golden: missing header");
        let version = header
            .strip_prefix("output_version: ")
            .and_then(|v| v.parse().ok())
            .expect("histogram golden: malformed header");
        let mut edges = Vec::new();
        let mut rows = Vec::new();
        for l in lines {
            if let Some(rest) = l.strip_prefix("edges ") {
                edges.push(rest.to_string());
            } else if let Some(rest) = l.strip_prefix("catalog: ") {
                // WI 1138: the catalog identity rides with the edges.
                edges.insert(0, format!("catalog: {rest}"));
            } else {
                let (label, nums) = l.split_once(": ").expect("histogram golden: malformed row");
                let counts = nums
                    .split(' ')
                    .map(|n| n.parse().expect("histogram golden: malformed count"))
                    .collect();
                rows.push((format!("{label}:"), counts));
            }
        }
        (version, edges, rows)
    }

    /// THE histogram harness: chi-squared drift at p = 0.001, never exact.
    #[test]
    fn golden_galaxy_histograms_within_drift_threshold() {
        let (version, edges, committed) = parse_hist_golden(GOLDEN_HIST);
        assert_eq!(
            version, GALAXY_OUTPUT_VERSION,
            "regenerate the histogram golden"
        );
        assert_eq!(
            edges[0],
            format!("catalog: {}", shipped().identity()),
            "histogram golden generated against another star catalog document — regenerate"
        );
        assert_eq!(
            edges[1],
            format!("corpus: radius {CORPUS_RADIUS_PC} pc around HOME")
        );
        assert_eq!(edges[2], format!("mv: {MV_EDGES:?}"));
        assert_eq!(edges[3], format!("feh: {FEH_EDGES:?}"));
        assert_eq!(edges[4], format!("age: {AGE_EDGES:?}"));
        let fresh = fresh_histograms();
        assert_eq!(committed.len(), fresh.len(), "histogram row set changed");
        for ((cl, cc), (fl, fc)) in committed.iter().zip(&fresh) {
            assert_eq!(cl, fl, "histogram row order/labels drifted");
            let (stat, df) = chi_squared(fc, cc);
            let crit = CHI2_CRIT_P001[df.min(32)];
            assert!(
                stat <= crit,
                "`{cl}` drifted: chi-squared {stat:.3} > critical {crit} (df {df}, p = 0.001)"
            );
        }
    }

    #[test]
    #[ignore = "regenerates the committed histogram golden; run explicitly"]
    fn regenerate_golden_galaxy_histograms() {
        let fresh = fresh_histograms();
        if !GOLDEN_HIST.trim().is_empty() {
            let (old_version, _, old_rows) = parse_hist_golden(GOLDEN_HIST);
            let changed = old_rows
                .iter()
                .any(|(l, c)| fresh.iter().any(|(fl, fc)| fl == l && fc != c));
            if changed && old_version == GALAXY_OUTPUT_VERSION {
                panic!(
                    "refusing to regenerate: histogram counts changed but GALAXY_OUTPUT_VERSION \
                     is still {GALAXY_OUTPUT_VERSION}"
                );
            }
        }
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/galaxy_histograms.txt");
        std::fs::write(&path, render_hist_golden(&fresh)).expect("write histogram golden");
        println!("wrote {} rows to {}", fresh.len(), path.display());
    }

    // -----------------------------------------------------------------
    // The atlas golden (plan E.2): byte-exact.
    // -----------------------------------------------------------------

    fn fresh_atlas() -> Vec<u8> {
        atlas_pgm(
            &sky_catalog(shipped(), HOME, 6.5, usize::MAX, None),
            &shipped().identity(),
        )
    }

    /// The PGM header: everything up to and including the `255\n` line; the
    /// pixel payload follows (WI 1138 plan F.1: the refusal compares payloads).
    fn atlas_header_len(pgm: &[u8]) -> usize {
        // `P5`, any number of `#` comment lines, the dimensions, the maxval.
        let mut pos = 0;
        let mut fields = 0; // non-comment lines seen: P5, dims, maxval
        while pos < pgm.len() && fields < 3 {
            let end = pgm[pos..]
                .iter()
                .position(|&b| b == b'\n')
                .map(|i| pos + i + 1)
                .unwrap_or(pgm.len());
            if pgm[pos] != b'#' {
                fields += 1;
            }
            pos = end;
        }
        pos
    }

    /// The version recorded in the PGM's comment line (window widened for
    /// the catalog comment — WI 1138).
    fn atlas_version(pgm: &[u8]) -> Option<u32> {
        let text = String::from_utf8_lossy(&pgm[..pgm.len().min(256)]);
        text.lines()
            .find_map(|l| l.strip_prefix("# galaxy_output_version "))
            .and_then(|v| v.trim().parse().ok())
    }

    /// The catalog identity recorded in the PGM's second comment line.
    fn atlas_catalog(pgm: &[u8]) -> Option<String> {
        let text = String::from_utf8_lossy(&pgm[..pgm.len().min(256)]);
        text.lines()
            .find_map(|l| l.strip_prefix("# catalog "))
            .map(|v| v.trim().to_string())
    }

    #[test]
    fn golden_sky_atlas_matches_byte_exact() {
        assert_eq!(
            atlas_version(GOLDEN_ATLAS),
            Some(GALAXY_OUTPUT_VERSION),
            "atlas golden generated at another output_version — regenerate"
        );
        assert_eq!(
            atlas_catalog(GOLDEN_ATLAS).as_deref(),
            Some(shipped().identity().as_str()),
            "atlas golden generated against another star catalog document — regenerate"
        );
        let fresh = fresh_atlas();
        assert_eq!(fresh.len(), GOLDEN_ATLAS.len(), "atlas size changed");
        if fresh != GOLDEN_ATLAS {
            let first = fresh
                .iter()
                .zip(GOLDEN_ATLAS)
                .position(|(a, b)| a != b)
                .unwrap_or(0);
            panic!(
                "sky atlas drifted (first differing byte at offset {first}) — unintended sky \
                 change, or bump GALAXY_OUTPUT_VERSION deliberately"
            );
        }
    }

    #[test]
    #[ignore = "regenerates the committed atlas golden; run explicitly"]
    fn regenerate_golden_sky_atlas() {
        let fresh = fresh_atlas();
        let payload_changed = !GOLDEN_ATLAS.is_empty()
            && fresh[atlas_header_len(&fresh)..] != GOLDEN_ATLAS[atlas_header_len(GOLDEN_ATLAS)..];
        if payload_changed && atlas_version(GOLDEN_ATLAS) == Some(GALAXY_OUTPUT_VERSION) {
            panic!(
                "refusing to regenerate: the atlas changed but GALAXY_OUTPUT_VERSION is still \
                 {GALAXY_OUTPUT_VERSION}"
            );
        }
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/sky_atlas.pgm");
        std::fs::write(&path, &fresh).expect("write atlas golden");
        println!("wrote {} bytes to {}", fresh.len(), path.display());
    }

    // -----------------------------------------------------------------
    // The bake-product golden (WI 1138 plan D.2 (ix), review S-1/R1-1): a
    // fixed small spec decoupled from the shipping defaults, from HOME with
    // the shipped catalog; per-face byte digests + a sprite-list digest +
    // counts. Libm-free, so bit-stable across machines.
    // -----------------------------------------------------------------

    /// The golden's own spec (not `BakeSpec::default()` — tuning the
    /// shipping cut / face / N must not fire this refusal).
    fn bake_golden_spec() -> crate::sky_bake::BakeSpec {
        crate::sky_bake::BakeSpec {
            face_px: 64,
            m_lim: 6.5,
            brightest_n: 32,
        }
    }

    fn fnv64(bytes: &[u8]) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for b in bytes {
            h ^= *b as u64;
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
        h
    }

    fn fresh_bake_rows() -> Vec<(String, String)> {
        use crate::sky_bake::{bake, face_bytes};
        let spec = bake_golden_spec();
        let sky = sky_catalog(shipped(), HOME, spec.m_lim, usize::MAX, None);
        let b = bake(&sky, &spec, shipped());
        let fb = face_bytes(spec.face_px);
        let mut rows = Vec::new();
        for (i, name) in ["+x", "-x", "+y", "-y", "+z", "-z"].iter().enumerate() {
            rows.push((
                format!("face:{name}"),
                format!("{:016x}", fnv64(&b.faces[i * fb..(i + 1) * fb])),
            ));
        }
        let mut sprite_text = String::new();
        for sp in &b.sprites {
            sprite_text.push_str(&format!(
                "{:016x} {:016x} {:016x} {:016x} {:016x} {:016x} {:016x} {} {}\n",
                sp.direction.x.to_bits(),
                sp.direction.y.to_bits(),
                sp.direction.z.to_bits(),
                sp.magnitude.to_bits(),
                sp.rgb[0].to_bits(),
                sp.rgb[1].to_bits(),
                sp.rgb[2].to_bits(),
                sp.address,
                sp.label
            ));
        }
        rows.push((
            "sprites".to_string(),
            format!("{:016x}", fnv64(sprite_text.as_bytes())),
        ));
        rows.push((
            "counts".to_string(),
            format!(
                "rasterised {} sprites {} edge-crossing {}",
                b.rasterised,
                b.sprites.len(),
                b.edge_crossing
            ),
        ));
        rows
    }

    fn render_bake_golden(rows: &[(String, String)]) -> String {
        let spec = bake_golden_spec();
        let mut out = format!("output_version: {GALAXY_OUTPUT_VERSION}\n");
        out.push_str(&format!("catalog: {}\n", shipped().identity()));
        out.push_str(&format!(
            "spec: face {} mag {} sprites {}\n",
            spec.face_px, spec.m_lim, spec.brightest_n
        ));
        for (label, value) in rows {
            out.push_str(&format!("{label} {value}\n"));
        }
        out
    }

    #[allow(clippy::type_complexity)]
    fn parse_bake_golden(
        text: &str,
    ) -> (u32, Option<String>, Option<String>, Vec<(String, String)>) {
        let mut version = 0;
        let mut catalog = None;
        let mut spec = None;
        let mut rows = Vec::new();
        for l in text.lines() {
            if let Some(v) = l.strip_prefix("output_version: ") {
                version = v.parse().expect("bake golden: malformed version");
            } else if let Some(c) = l.strip_prefix("catalog: ") {
                catalog = Some(c.to_string());
            } else if let Some(c) = l.strip_prefix("spec: ") {
                spec = Some(c.to_string());
            } else if let Some((label, value)) = l.split_once(' ') {
                rows.push((label.to_string(), value.to_string()));
            }
        }
        (version, catalog, spec, rows)
    }

    #[test]
    fn golden_sky_bake_matches() {
        let (version, catalog, spec, committed) = parse_bake_golden(GOLDEN_BAKE);
        assert_eq!(version, GALAXY_OUTPUT_VERSION, "regenerate the bake golden");
        assert_eq!(
            catalog.as_deref(),
            Some(shipped().identity().as_str()),
            "bake golden generated against another star catalog document — regenerate"
        );
        let s = bake_golden_spec();
        assert_eq!(
            spec.as_deref(),
            Some(
                format!(
                    "face {} mag {} sprites {}",
                    s.face_px, s.m_lim, s.brightest_n
                )
                .as_str()
            ),
            "bake golden generated at another spec — regenerate"
        );
        let fresh = fresh_bake_rows();
        assert_eq!(committed.len(), fresh.len(), "bake golden row set changed");
        for ((cl, cv), (fl, fv)) in committed.iter().zip(&fresh) {
            assert_eq!(cl, fl, "bake golden row order drifted");
            assert_eq!(
                cv, fv,
                "bake product drifted for `{cl}` — an unintended bake change"
            );
        }
    }

    #[test]
    #[ignore = "regenerates the committed bake golden; run explicitly"]
    fn regenerate_golden_sky_bake() {
        let fresh = fresh_bake_rows();
        if !GOLDEN_BAKE.trim().is_empty() {
            let (old_version, _, old_spec, old) = parse_bake_golden(GOLDEN_BAKE);
            let s = bake_golden_spec();
            let same_spec = old_spec.as_deref()
                == Some(
                    format!(
                        "face {} mag {} sprites {}",
                        s.face_px, s.m_lim, s.brightest_n
                    )
                    .as_str(),
                );
            let changed = old
                .iter()
                .any(|(l, v)| fresh.iter().any(|(fl, fv)| fl == l && fv != v));
            if changed && same_spec && old_version == GALAXY_OUTPUT_VERSION {
                panic!(
                    "refusing to regenerate: the bake product changed at an unchanged \
                     GALAXY_OUTPUT_VERSION and spec — bump the version deliberately first"
                );
            }
        }
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/sky_bake_digests.txt");
        std::fs::write(&path, render_bake_golden(&fresh)).expect("write bake golden");
        println!("wrote {} rows to {}", fresh.len(), path.display());
    }

    /// WI 1138 plan D.3: the bake's cost, measured (report-only).
    #[test]
    #[ignore = "report-only: measured bake performance (WI 1138 plan D.3)"]
    fn report_bake_performance() {
        use crate::sky_bake::{bake, BakeSpec};
        use std::time::Instant;
        for m_lim in [8.0, 9.0] {
            let spec = BakeSpec {
                m_lim,
                ..BakeSpec::default()
            };
            let t0 = Instant::now();
            let sky = sky_catalog(shipped(), HOME, spec.m_lim, usize::MAX, None);
            let t_query = t0.elapsed();
            let t1 = Instant::now();
            let b = bake(&sky, &spec, shipped());
            let t_bake = t1.elapsed();
            println!(
                "bake V ≤ {m_lim}: query {} entries in {:.0} ms; rasterise+encode {} stars + {} sprites into 6 × {}² f16 ({:.1} MB) in {:.0} ms; {} edge-crossing",
                sky.len(),
                t_query.as_secs_f64() * 1e3,
                b.rasterised,
                b.sprites.len(),
                spec.face_px,
                b.faces.len() as f64 / 1e6,
                t_bake.as_secs_f64() * 1e3,
                b.edge_crossing
            );
        }
    }

    // -----------------------------------------------------------------
    // E.4: the no-libm source scan over the galaxy files.
    // -----------------------------------------------------------------

    #[test]
    fn galaxy_production_code_has_no_libm_transcendentals() {
        const FORBIDDEN: [&str; 20] = [
            ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
            ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(",
            ".log", ".cbrt(", ".hypot(",
        ];
        for (name, src) in [
            ("galaxy.rs", include_str!("galaxy.rs")),
            ("galaxy_sky.rs", include_str!("galaxy_sky.rs")),
            ("galaxy_digest.rs", include_str!("galaxy_digest.rs")),
            ("galaxy_hyg.rs", include_str!("galaxy_hyg.rs")),
            ("sky_bake.rs", include_str!("sky_bake.rs")),
        ] {
            // `galaxy.rs` exposes its test helpers as `pub(crate) mod tests`;
            // both spellings split, and a file with neither scans whole.
            let production = [
                "#[cfg(test)]\nmod tests {",
                "#[cfg(test)]\npub(crate) mod tests {",
            ]
            .iter()
            .find_map(|marker| src.split_once(marker).map(|(p, _)| p))
            .unwrap_or(src);
            for (n, line) in production.lines().enumerate() {
                let code = line.split("//").next().unwrap_or("");
                for tok in FORBIDDEN {
                    assert!(
                        !code.contains(tok),
                        "libm-variant `{tok}` in production code at {name}:{} — the galaxy \
                         must stay IEEE-primitive-only (WI 1129)",
                        n + 1
                    );
                }
            }
        }
    }

    // -----------------------------------------------------------------
    // F.1 / F.2: star emission self-verify and the emit → generate → check
    // property.
    // -----------------------------------------------------------------

    fn f2_addresses() -> Vec<StarAddress> {
        let mut out = Vec::new();
        let centre = sample_sector(shipped(), leaf_at(DVec3::new(4.0, 4.0, 4.0)));
        for c in StarClass::ALL {
            if let Some(s) = centre.class(c).next() {
                out.push(s.address);
            }
        }
        let mut r = Rng::new(0xF2_1129);
        let half = ROOT_SIDE_PC / 2.0;
        while out.len() < 16 {
            let p = DVec3::new(
                r.range(-half, half),
                r.range(-half, half),
                r.range(-half, half),
            );
            let pop = sample_sector(shipped(), leaf_at(p));
            if let Some(s) = pop.stars.first() {
                out.push(s.address);
            }
        }
        out
    }

    #[test]
    fn emitted_star_packs_resolve_to_the_sampled_star_and_form_systems_check_clean() {
        let mut total_warnings = 0usize;
        for address in f2_addresses() {
            let star = star_at(shipped(), address).unwrap();
            let pack = star_pack_text(&star.star, address);
            let id = address.to_string();
            // F.1: composes over the embedded pack to the same star.
            let cat = Catalog::compose(&[content::embedded_pack_source(), &pack], &[], &[])
                .unwrap_or_else(|e| panic!("{id}: {e}"));
            let resolved = match &cat
                .get(&id)
                .unwrap_or_else(|| panic!("{id} missing"))
                .record
            {
                Record::Star(s) => s.star.clone(),
                other => panic!("{id} is not a star: {other:?}"),
            };
            assert_eq!(digest_star(&resolved), digest_star(&star.star), "{id}");
            // F.2: a system forms and checks without errors.
            let gen = generate_system(
                &[content::embedded_pack_source(), &pack],
                &id,
                star.system_seed,
                None,
                None,
                shipped(),
            )
            .unwrap_or_else(|e| panic!("{id}: generate_system: {e}"));
            let full = Catalog::compose(
                &[content::embedded_pack_source(), &pack, &gen.pack],
                &[],
                &[],
            )
            .unwrap_or_else(|e| panic!("{id}: compose generated: {e}"));
            let report = check_report(&full, None, None).unwrap_or_else(|e| panic!("{id}: {e}"));
            total_warnings += report.warnings;
        }
        println!(
            "F.2: 16 address-derived systems generated; check warnings total {total_warnings}"
        );
    }

    /// WI 1137 plan E.2: the seven pinned real main-sequence stars emit a
    /// recipe whose pins resolve exactly, form a system, and check with no
    /// errors; the pinned refusals refuse with their reasons.
    #[test]
    fn real_main_sequence_stars_form_systems_check_clean() {
        use crate::galaxy_hyg::{catalog_recipe, catalog_star_pack_text, HygError};
        let pack = shipped().pack().unwrap();
        let mut total_warnings = 0usize;
        // α Cen A, α Cen B, Proxima, Barnard's, τ Ceti, ε Eridani, 61 Cyg A.
        for id in [71456u32, 71453, 70666, 87665, 8087, 16496, 103879] {
            let s = pack
                .get(id)
                .unwrap_or_else(|| panic!("HYG {id} in the pack"));
            assert!(s.recipe_eligible(), "HYG {id} ({}) not eligible", s.label());
            let recipe = catalog_recipe(s).unwrap();
            let text = catalog_star_pack_text(s).unwrap();
            let rid = s.address.to_string();
            let cat = Catalog::compose(&[content::embedded_pack_source(), &text], &[], &[])
                .unwrap_or_else(|e| panic!("{rid}: {e}"));
            let resolved = match &cat
                .get(&rid)
                .unwrap_or_else(|| panic!("{rid} missing"))
                .record
            {
                Record::Star(r) => r.star.clone(),
                other => panic!("{rid} is not a star: {other:?}"),
            };
            assert_eq!(resolved.luminosity, recipe.luminosity, "{rid}");
            assert_eq!(
                resolved.effective_temperature, recipe.effective_temperature,
                "{rid}"
            );
            assert_eq!(resolved.radius, recipe.radius, "{rid}");
            assert_eq!(resolved.mass, recipe.mass, "{rid}");
            let gen = generate_system(
                &[content::embedded_pack_source(), &text],
                &rid,
                u64::from(id),
                None,
                None,
                shipped(),
            )
            .unwrap_or_else(|e| panic!("{rid}: generate_system: {e}"));
            let full = Catalog::compose(
                &[content::embedded_pack_source(), &text, &gen.pack],
                &[],
                &[],
            )
            .unwrap_or_else(|e| panic!("{rid}: compose generated: {e}"));
            let report = check_report(&full, None, None).unwrap_or_else(|e| panic!("{rid}: {e}"));
            // (`check_report` returns Err on any error — reaching here is
            // "no errors".)
            total_warnings += report.warnings;
            // WI 1138 plan B.2: the kept System's catalog-address star is a
            // cross-boundary reference — it compiles with the shipped context
            // (above) and fails typed with none, naming the address.
            let assets: Vec<crate::body_asset::BodyAsset> = gen
                .system
                .bodies
                .iter()
                .filter_map(|b| match full.get(&b.asset_id).map(|e| &e.record) {
                    Some(Record::BodyRecipe(r)) => Some(r.body.clone()),
                    _ => None,
                })
                .collect();
            let without =
                crate::placed::compile_system(&gen.system, &assets, &full, &StarCatalog::none());
            match without {
                Err(crate::placed::PlacedError::Unresolved { record, reference }) => {
                    assert_eq!(record, gen.system.id);
                    assert_eq!(reference, rid);
                }
                other => panic!("{rid}: expected Unresolved without a catalog, got {other:?}"),
            }
            assert!(crate::check::system_report(&full, &gen.system, &StarCatalog::none()).is_err());
            println!(
                "E.2: {} ({rid}) → {} planet(s), mass {:.3} L {:.3} T {:.0} R {:.3}, check warnings {}",
                s.label(),
                gen.planet_count,
                recipe.mass,
                recipe.luminosity,
                recipe.effective_temperature,
                recipe.radius,
                report.warnings
            );
        }
        println!("E.2: seven real systems generated; check warnings total {total_warnings}");
        // Refusals: Betelgeuse (M2Ib), Vega (above the A band), a white dwarf.
        for (id, word) in [(27919u32, "evolved"), (90979, "archetype bands")] {
            match catalog_star_pack_text(pack.get(id).unwrap()) {
                Err(HygError::NotEligible { reason, .. }) => {
                    assert!(reason.contains(word), "{reason}")
                }
                other => panic!("HYG {id}: expected NotEligible, got {other:?}"),
            }
        }
        // The white-dwarf refusal (plan E.2): the pack's first `D…` row in id
        // order — HYG 3820 (`DG`) in the shipped pack — found by the rule
        // rather than by a literal id, so a catalog version bump cannot
        // silently drop the case. The id is printed for the log.
        let wd = pack
            .stars
            .iter()
            .find(|s| {
                s.spectral_type.as_deref().is_some_and(|t| {
                    t.starts_with('D')
                        && t.chars()
                            .nth(1)
                            .is_none_or(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
                })
            })
            .expect("a white dwarf in the pack");
        println!(
            "E.2: white dwarf HYG {} {:?} refused",
            wd.id(),
            wd.spectral_type
        );
        match catalog_star_pack_text(wd) {
            Err(HygError::NotEligible { reason, .. }) => {
                assert!(reason.contains("white dwarf"), "{reason}")
            }
            other => panic!("expected NotEligible, got {other:?}"),
        }
    }

    // -----------------------------------------------------------------
    // Report-only probes (plan D.4 perf, E.3 RGH02 comparison).
    // -----------------------------------------------------------------

    /// Φ_stars of Reid, Gizis & Hawley 2002 Table P4 (research §B,
    /// **Confirmed**), 10⁻⁴ pc⁻³ per 1-mag bin centred on M_V = −0.5 … 17.5.
    const RGH02_PHI_STARS: [f64; 19] = [
        0.46, 0.92, 2.60, 5.65, 13.45, 25.36, 25.36, 32.54, 25.52, 40.16, 58.26, 88.16, 91.06,
        107.30, 92.31, 50.93, 248.28, 76.39, 76.39,
    ];

    #[test]
    #[ignore = "report-only: the population's M_V function beside RGH02 Φ_stars"]
    fn report_luminosity_function_vs_rgh02() {
        let leaves = corpus();
        let volume = leaves.len() as f64 * LEAF_SIDE_PC * LEAF_SIDE_PC * LEAF_SIDE_PC;
        let mut bins = vec![0u64; MV_EDGES.len() + 1];
        let mut stars = 0u64;
        for id in &leaves {
            for s in sample_sector(shipped(), *id).stars {
                bins[bin_by_edges(absolute_v_magnitude(&s.star), &MV_EDGES)] += 1;
                stars += 1;
                if let Some(c) = &s.companion {
                    bins[bin_by_edges(absolute_v_magnitude(&c.star), &MV_EDGES)] += 1;
                    stars += 1;
                }
            }
        }
        println!(
            "corpus: {} leaves, {volume:.0} pc³, {stars} stars (incl. companions), {:.4} pc⁻³",
            leaves.len(),
            stars as f64 / volume
        );
        println!("  M_V bin     ours (1e-4 pc⁻³)   RGH02 Φ_stars   note");
        for (i, rgh) in RGH02_PHI_STARS.iter().enumerate() {
            let centre = -0.5 + i as f64;
            let ours = bins[i + 1] as f64 / volume * 1e4;
            let note = if i == RGH02_PHI_STARS.len() - 1 {
                "(ours: the open bin M_V ≥ 17; RGH02 8-pc small-number bin)"
            } else if centre < 2.0 {
                "(RGH02 bins < 2 include giants/B — not modelled)"
            } else if centre > 13.0 {
                "(RGH02 8-pc small-number bins; 15.5 spike is a handful of stars)"
            } else {
                ""
            };
            println!("  {centre:>5.1}       {ours:>8.2}          {rgh:>8.2}      {note}");
        }
        println!("(the shipped archetypes are main-sequence M–A only; white dwarfs, giants and B stars are absent by design — see the plan's limitations)");
        let _ = class_fraction(StarClass::M);
    }

    #[test]
    #[ignore = "report-only: measured performance + LRU bound (plan D.4)"]
    fn report_performance() {
        use std::time::Instant;
        let t = Instant::now();
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../content");
        let fresh = StarCatalog::load(&root, crate::galaxy_hyg::SHIPPED_STAR_CATALOG_ID).unwrap();
        println!(
            "star catalog document load (read + parse + validate + index): {} records in {:.1} ms; identity {}",
            fresh.pack().unwrap().len(),
            t.elapsed().as_secs_f64() * 1e3,
            fresh.identity()
        );
        let home = leaf_at(HOME);
        let centre = leaf_at(DVec3::new(4.0, 4.0, 4.0));
        for (name, id) in [("HOME leaf", home), ("galactic-centre leaf", centre)] {
            let t = Instant::now();
            let p = sample_sector(shipped(), id);
            let dt = t.elapsed();
            let bytes = std::mem::size_of_val(&p)
                + p.stars.len() * std::mem::size_of::<crate::galaxy::SectorStar>()
                + p.stars
                    .iter()
                    .map(|s| {
                        s.star.name.len()
                            + s.companion.as_ref().map(|c| c.star.name.len()).unwrap_or(0)
                    })
                    .sum::<usize>()
                + p.catalog.len() * std::mem::size_of::<crate::galaxy_hyg::CatalogStar>()
                + p.catalog
                    .iter()
                    .map(|c| {
                        c.name.as_ref().map_or(0, String::len)
                            + c.constellation.as_ref().map_or(0, String::len)
                            + c.spectral_type.as_ref().map_or(0, String::len)
                    })
                    .sum::<usize>();
            println!(
                "sample_sector(shipped(), {name}): {} systems in {:.3} ms; ≈ {bytes} bytes cached; LRU bound ≈ {} MB at capacity {}",
                p.stars.len(),
                dt.as_secs_f64() * 1e3,
                bytes * crate::galaxy::SECTOR_CACHE_CAPACITY / 1_000_000,
                crate::galaxy::SECTOR_CACHE_CAPACITY
            );
        }
        for m_lim in [6.5, 9.0] {
            let t = Instant::now();
            let cat = sky_catalog(shipped(), HOME, m_lim, usize::MAX, None);
            let dt = t.elapsed();
            let mut g = Galaxy::new(shipped().clone());
            let t2 = Instant::now();
            let _ = sky_catalog(shipped(), HOME, m_lim, usize::MAX, Some(&mut g));
            let dt2 = t2.elapsed();
            println!(
                "sky_catalog(shipped(), HOME, {m_lim}): {} entries in {:.1} ms (uncached) / {:.1} ms (cache front, {} sectors cached)",
                cat.len(),
                dt.as_secs_f64() * 1e3,
                dt2.as_secs_f64() * 1e3,
                g.cached()
            );
            let mut by_class = [0usize; 5];
            let mut catalog = 0usize;
            for e in &cat {
                match e.address.kind.class() {
                    Some(c) => by_class[c as usize] += 1,
                    None => catalog += 1,
                }
            }
            println!(
                "  by class M/K/G/F/A: {by_class:?}; catalog (HYG) {catalog}; brightest {:.2}",
                cat.first().map(|e| e.magnitude).unwrap_or(f64::NAN)
            );
        }
        let home_pop = sample_sector(shipped(), home);
        if let Some(s) = home_pop.stars.first() {
            println!(
                "sanity: {} system M_V {:.2}",
                s.address,
                system_absolute_v(s)
            );
        }
    }
}
