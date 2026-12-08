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
mod tests;
