//! `sounding galaxy` — the headless galaxy subcommands (WI 1129, plan G).
//!
//! Dispatched from `main` *before* any Bevy `App` exists (the `check`
//! template): parse, run the sim-side galaxy engine, print, exit. Three
//! verbs:
//! - `sector <sector-or-star-address>` — the leaf population as text (per-
//!   class counts, each system's independents, derived quantities, M_V and
//!   companion);
//! - `sky [--observer x,y,z] [--mag M] [--top N] [--atlas FILE]` — the sky
//!   catalog from the observer (default HOME) to magnitude `M` (default
//!   6.5): the brightest `N` entries listed, and with `--atlas` the cubemap-
//!   cross PGM written;
//! - `star <star-address> [--out FILE]` — the addressed star as a one-record
//!   fixed star pack (stdout or `--out`), ready for `generate-system`.
//!
//! Every verb takes `--catalog FILE|none` (WI 1138, [`crate::catalog_arg`]):
//! the star catalog document the galaxy context is built from — the
//! shipped `content/catalogs/hyg.ron` by default, loud when missing.
//!
//! Exit codes: 0 success, 1 typed failure / IO, 2 usage.

use crate::catalog_arg::{self, CatalogArg};
use sounding_sim::galaxy::{
    merge_report, sample_sector, star_at, star_pack_text, DVec3, SectorId, StarAddress, StarKind,
    HOME,
};
use sounding_sim::galaxy_hyg::{catalog_star_pack_text, StarCatalog};
use sounding_sim::galaxy_sky::{absolute_v_magnitude, atlas_pgm, sky_catalog, system_absolute_v};
use sounding_sim::system_emit::AU_M;
use std::path::PathBuf;

/// A parsed `galaxy` command: the verb plus the catalog choice.
#[derive(Debug, PartialEq)]
pub struct GalaxyCommand {
    pub catalog: CatalogArg,
    pub verb: GalaxyArgs,
}

/// Parsed `galaxy` verb arguments.
#[derive(Debug, PartialEq)]
pub enum GalaxyArgs {
    Sector {
        address: String,
    },
    Sky {
        observer: Option<[f64; 3]>,
        mag: f64,
        top: usize,
        atlas: Option<PathBuf>,
    },
    Star {
        address: String,
        out: Option<PathBuf>,
    },
}

pub const USAGE: &str = "usage: sounding galaxy sector <address> [--catalog FILE|none]\n       sounding galaxy sky [--observer X,Y,Z] [--mag M] [--top N] [--atlas FILE] [--catalog FILE|none]\n       sounding galaxy star <star-address> [--out FILE] [--catalog FILE|none]";

/// Parse the arguments after `galaxy`. Pure (unit-tested); unknown flags,
/// missing values and duplicate positionals are usage errors. `--catalog`
/// may appear anywhere after the verb.
pub fn parse_args(args: &[String]) -> Result<GalaxyCommand, String> {
    // Lift `--catalog VALUE` out first (shared across the verbs).
    let mut catalog = CatalogArg::Default;
    let mut rest: Vec<String> = Vec::with_capacity(args.len());
    let mut seen = false;
    let mut it0 = args.iter();
    while let Some(a) = it0.next() {
        if a == "--catalog" {
            let v = it0.next().ok_or("--catalog requires FILE or `none`")?;
            if seen {
                return Err("--catalog given twice".into());
            }
            seen = true;
            catalog = catalog_arg::parse_value(v);
        } else {
            rest.push(a.clone());
        }
    }
    let verb = parse_verb(&rest)?;
    Ok(GalaxyCommand { catalog, verb })
}

fn parse_verb(args: &[String]) -> Result<GalaxyArgs, String> {
    let mut it = args.iter();
    let verb = it.next().ok_or_else(|| "missing verb".to_string())?;
    match verb.as_str() {
        "sector" => {
            let address = it
                .next()
                .ok_or_else(|| "sector requires an address".to_string())?;
            if let Some(extra) = it.next() {
                return Err(format!("unexpected argument `{extra}`"));
            }
            Ok(GalaxyArgs::Sector {
                address: address.clone(),
            })
        }
        "star" => {
            let mut address: Option<String> = None;
            let mut out: Option<PathBuf> = None;
            while let Some(arg) = it.next() {
                match arg.as_str() {
                    "--out" => match it.next() {
                        Some(p) if out.is_none() => out = Some(PathBuf::from(p)),
                        Some(_) => return Err("--out given twice".into()),
                        None => return Err("--out requires a file path".into()),
                    },
                    flag if flag.starts_with("--") => return Err(format!("unknown flag `{flag}`")),
                    a if address.is_none() => address = Some(a.to_string()),
                    extra => return Err(format!("unexpected argument `{extra}`")),
                }
            }
            Ok(GalaxyArgs::Star {
                address: address.ok_or_else(|| "star requires an address".to_string())?,
                out,
            })
        }
        "sky" => {
            let mut observer = None;
            let mut mag = 6.5;
            let mut top = 20usize;
            let mut atlas = None;
            while let Some(arg) = it.next() {
                match arg.as_str() {
                    "--observer" => {
                        let v = it.next().ok_or("--observer requires X,Y,Z")?;
                        let parts: Vec<f64> = v
                            .split(',')
                            .map(|p| p.trim().parse::<f64>())
                            .collect::<Result<_, _>>()
                            .map_err(|_| format!("--observer: cannot parse `{v}` as X,Y,Z"))?;
                        if parts.len() != 3 {
                            return Err("--observer requires exactly three numbers".into());
                        }
                        observer = Some([parts[0], parts[1], parts[2]]);
                    }
                    "--mag" => {
                        let v = it.next().ok_or("--mag requires a value")?;
                        mag = v
                            .parse()
                            .map_err(|_| format!("--mag: cannot parse `{v}`"))?;
                    }
                    "--top" => {
                        let v = it.next().ok_or("--top requires a value")?;
                        top = v
                            .parse()
                            .map_err(|_| format!("--top: cannot parse `{v}`"))?;
                    }
                    "--atlas" => match it.next() {
                        Some(p) if atlas.is_none() => atlas = Some(PathBuf::from(p)),
                        Some(_) => return Err("--atlas given twice".into()),
                        None => return Err("--atlas requires a file path".into()),
                    },
                    flag if flag.starts_with("--") => return Err(format!("unknown flag `{flag}`")),
                    extra => return Err(format!("unexpected argument `{extra}`")),
                }
            }
            Ok(GalaxyArgs::Sky {
                observer,
                mag,
                top,
                atlas,
            })
        }
        other => Err(format!("unknown verb `{other}`")),
    }
}

/// A sector id from either a bare sector string or a full star address.
fn sector_of(text: &str) -> Result<SectorId, String> {
    if let Ok(addr) = text.parse::<StarAddress>() {
        return Ok(addr.sector);
    }
    let bare = text.strip_prefix("g:").unwrap_or(text);
    let padded = format!("g:{bare}/m_dwarf/0");
    padded
        .parse::<StarAddress>()
        .map(|a| a.sector)
        .map_err(|e| e.to_string())
}

/// Run the subcommand; returns the process exit code.
pub fn run(args: &[String]) -> i32 {
    let parsed = match parse_args(args) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("{e}\n{USAGE}");
            return 2;
        }
    };
    let cat: StarCatalog = match catalog_arg::load(&parsed.catalog) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    match parsed.verb {
        GalaxyArgs::Sector { address } => {
            let sector = match sector_of(&address) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("{e}");
                    return 1;
                }
            };
            let pop = sample_sector(&cat, sector);
            let (min, side) = sector.bounds();
            let report = merge_report(&cat, sector);
            println!("star catalog: {}", cat.identity());
            println!(
                "sector {sector}: {} procedural systems + {} catalog stars; bounds min ({:.1}, {:.1}, {:.1}) pc, side {side} pc",
                pop.stars.len(),
                pop.catalog.len(),
                min.x,
                min.y,
                min.z
            );
            for class in sounding_sim::galaxy::StarClass::ALL {
                println!(
                    "  {:<8} {}  (HYG merge: {} displaced by real stars, {} outshone)",
                    class.slug(),
                    pop.class(class).count(),
                    report.displaced[class as usize],
                    report.outshone[class as usize]
                );
            }
            for c in &pop.catalog {
                println!(
                    "{:<30} {:<24} M_V {:>6.2}  V(HOME) {:>6.2}  T {:>6.0} K  {:<12} census {:<8} {}  pos ({:.2}, {:.2}, {:.2})",
                    c.address.to_string(),
                    c.label(),
                    c.absolute_v,
                    c.apparent_v_home(),
                    c.temperature,
                    c.spectral_type.as_deref().unwrap_or("-"),
                    c.census_class.map(|k| k.slug()).unwrap_or("none"),
                    if c.recipe_eligible() { "recipe" } else { "sky-only" },
                    c.position.x,
                    c.position.y,
                    c.position.z
                );
            }
            for s in &pop.stars {
                println!(
                    "{:<30} m {:.4} Msun  age {:.3} Gyr  [Fe/H] {:+.3}  T {:.0} K  L {:.5}  M_V {:.2}  seed {}  pos ({:.2}, {:.2}, {:.2})",
                    s.address.to_string(),
                    s.star.mass,
                    s.star.age,
                    s.star.metallicity,
                    s.star.effective_temperature,
                    s.star.luminosity,
                    absolute_v_magnitude(&s.star),
                    s.system_seed,
                    s.position.x,
                    s.position.y,
                    s.position.z
                );
                if let Some(c) = &s.companion {
                    println!(
                        "    companion {:<20} m {:.4} Msun  T {:.0} K  M_V {:.2}  a {:.3} AU  e {:.3}  (system M_V {:.2})",
                        c.address.to_string(),
                        c.star.mass,
                        c.star.effective_temperature,
                        absolute_v_magnitude(&c.star),
                        c.orbit.semi_major_axis / AU_M,
                        c.orbit.eccentricity,
                        system_absolute_v(s)
                    );
                }
            }
            0
        }
        GalaxyArgs::Sky {
            observer,
            mag,
            top,
            atlas,
        } => {
            let obs = observer
                .map(|o| DVec3::new(o[0], o[1], o[2]))
                .unwrap_or(HOME);
            let sky = sky_catalog(&cat, obs, mag, usize::MAX, None);
            println!(
                "sky from ({:.1}, {:.1}, {:.1}) pc to V ≤ {mag}: {} entries (star catalog: {})",
                obs.x,
                obs.y,
                obs.z,
                sky.len(),
                cat.identity()
            );
            let real = sky
                .iter()
                .filter(|e| e.address.kind == StarKind::Catalog)
                .count();
            println!("  {real} real (HYG) + {} procedural", sky.len() - real);
            for e in sky.iter().take(top) {
                let name = cat.star(e.address).map(|c| c.label()).unwrap_or_default();
                println!(
                    "  V {:>6.2}  T {:>6.0} K  dir ({:+.4}, {:+.4}, {:+.4})  {}  {name}",
                    e.magnitude,
                    e.effective_temperature,
                    e.direction.x,
                    e.direction.y,
                    e.direction.z,
                    e.address
                );
            }
            if let Some(path) = atlas {
                let bytes = atlas_pgm(&sky, &cat.identity());
                if let Some(parent) = path.parent() {
                    if !parent.as_os_str().is_empty() {
                        if let Err(e) = std::fs::create_dir_all(parent) {
                            eprintln!("cannot create {}: {e}", parent.display());
                            return 1;
                        }
                    }
                }
                if let Err(e) = std::fs::write(&path, &bytes) {
                    eprintln!("cannot write {}: {e}", path.display());
                    return 1;
                }
                eprintln!("wrote atlas ({} bytes) to {}", bytes.len(), path.display());
            }
            0
        }
        GalaxyArgs::Star { address, out } => {
            let addr: StarAddress = match address.parse() {
                Ok(a) => a,
                Err(e) => {
                    eprintln!("{e}");
                    return 1;
                }
            };
            if addr.kind == StarKind::Catalog {
                return catalog_star_verb(&cat, addr, out);
            }
            let star = match star_at(&cat, addr) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("{e}");
                    return 1;
                }
            };
            let (def, id) = if addr.companion {
                let c = star
                    .companion
                    .as_ref()
                    .expect("star_at validated the companion");
                (&c.star, c.address)
            } else {
                (&star.star, star.address)
            };
            let text = star_pack_text(def, id);
            match out {
                Some(path) => {
                    if let Err(e) = std::fs::write(&path, &text) {
                        eprintln!("cannot write {}: {e}", path.display());
                        return 1;
                    }
                    eprintln!(
                        "wrote star pack `{id}` to {} (system seed {})",
                        path.display(),
                        star.system_seed
                    );
                }
                None => {
                    print!("{text}");
                    eprintln!("system seed {}", star.system_seed);
                }
            }
            0
        }
    }
}

/// `galaxy star` on a catalog address (WI 1137 plan G.1): print the
/// record; with `--out`, the main-sequence recipe pack or exit 1 with the
/// eligibility reason.
fn catalog_star_verb(cat: &StarCatalog, addr: StarAddress, out: Option<PathBuf>) -> i32 {
    let c = match cat.star(addr) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    println!(
        "{} — {} (HYG {}{}){}",
        c.address,
        c.label(),
        c.id(),
        c.hip.map(|h| format!(", HIP {h}")).unwrap_or_default(),
        c.constellation
            .as_deref()
            .map(|k| format!(", {k}"))
            .unwrap_or_default()
    );
    println!(
        "  M_V {:.3}  V(HOME) {:.3}  T {:.0} K ({})  B−V {}  spectral {}  distance {}  census {}",
        c.absolute_v,
        c.apparent_v_home(),
        c.temperature,
        c.temperature_source.label(),
        c.colour_index.map(|v| format!("{v}")).unwrap_or("-".into()),
        c.spectral_type.as_deref().unwrap_or("-"),
        c.distance.label(),
        c.census_class.map(|k| k.slug()).unwrap_or("none")
    );
    println!(
        "  position ({:.4}, {:.4}, {:.4}) pc, {:.4} pc from HOME",
        c.position.x,
        c.position.y,
        c.position.z,
        (c.position - HOME).length()
    );
    match catalog_star_pack_text(c) {
        Ok(text) => match out {
            Some(path) => {
                if let Err(e) = std::fs::write(&path, &text) {
                    eprintln!("cannot write {}: {e}", path.display());
                    return 1;
                }
                eprintln!("wrote recipe pack `{}` to {}", c.address, path.display());
                0
            }
            None => {
                print!("{text}");
                0
            }
        },
        Err(e) => {
            if out.is_some() {
                eprintln!("{e}");
                1
            } else {
                println!("  sky-only: {e}");
                0
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &[&str]) -> Vec<String> {
        s.iter().map(|s| s.to_string()).collect()
    }

    fn verb(s: &[&str]) -> GalaxyArgs {
        parse_args(&args(s)).unwrap().verb
    }

    #[test]
    fn parses_the_documented_grammar() {
        assert_eq!(
            verb(&["sector", "g:610000000041/m_dwarf/0"]),
            GalaxyArgs::Sector {
                address: "g:610000000041/m_dwarf/0".into()
            }
        );
        assert_eq!(
            verb(&["sky"]),
            GalaxyArgs::Sky {
                observer: None,
                mag: 6.5,
                top: 20,
                atlas: None
            }
        );
        // `--catalog` anywhere after the verb; default when absent.
        assert_eq!(
            parse_args(&args(&["sky"])).unwrap().catalog,
            CatalogArg::Default
        );
        assert_eq!(
            parse_args(&args(&["sky", "--catalog", "none", "--mag", "7"])).unwrap(),
            GalaxyCommand {
                catalog: CatalogArg::None,
                verb: GalaxyArgs::Sky {
                    observer: None,
                    mag: 7.0,
                    top: 20,
                    atlas: None
                }
            }
        );
        assert_eq!(
            parse_args(&args(&[
                "--catalog",
                "x.ron",
                "sector",
                "g:610000000041/m_dwarf/0"
            ]))
            .unwrap()
            .catalog,
            CatalogArg::File(PathBuf::from("x.ron"))
        );
        assert_eq!(
            verb(&[
                "sky",
                "--observer",
                "1,2,3",
                "--mag",
                "9",
                "--top",
                "5",
                "--atlas",
                "a.pgm"
            ]),
            GalaxyArgs::Sky {
                observer: Some([1.0, 2.0, 3.0]),
                mag: 9.0,
                top: 5,
                atlas: Some(PathBuf::from("a.pgm"))
            }
        );
        assert_eq!(
            verb(&["star", "g:610000000041/f_star/0", "--out", "s.ron"]),
            GalaxyArgs::Star {
                address: "g:610000000041/f_star/0".into(),
                out: Some(PathBuf::from("s.ron"))
            }
        );
    }

    #[test]
    fn bad_args_are_usage_errors() {
        for bad in [
            vec![],
            vec!["fly"],
            vec!["sector"],
            vec!["sector", "a", "b"],
            vec!["sky", "--mag"],
            vec!["sky", "--observer", "1,2"],
            vec!["sky", "--bogus"],
            vec!["star"],
            vec!["star", "a", "--out"],
            vec!["sky", "--catalog"],
            vec!["sky", "--catalog", "none", "--catalog", "none"],
        ] {
            assert!(parse_args(&args(&bad)).is_err(), "{bad:?}");
        }
        assert_eq!(run(&args(&["nope"])), 2);
        assert_eq!(run(&args(&["star", "g:bad", "--catalog", "none"])), 1);
        assert_eq!(run(&args(&["sector", "zzz", "--catalog", "none"])), 1);
        // The default document does not resolve from the crate dir (tests'
        // CWD) — loud, exit 1 (WI 1138 plan C.2); an explicit missing path too.
        assert_eq!(run(&args(&["sky", "--top", "1"])), 1);
        assert_eq!(
            run(&args(&[
                "sky",
                "--top",
                "1",
                "--catalog",
                "nope/missing.ron"
            ])),
            1
        );
        // `--catalog none`: the procedural sky lists, a catalog address refuses.
        assert_eq!(run(&args(&["sky", "--top", "1", "--catalog", "none"])), 0);
        let shipped = crate::catalog_arg::tests::shipped_path();
        let shipped_s = shipped.to_str().unwrap();
        // A catalog address: Sirius prints (sky-only recipe refusal is not an
        // error without --out); an unknown HYG id is; and with `none` it is.
        let sirius = StarCatalog::load_file(&shipped, "hyg")
            .unwrap()
            .pack()
            .unwrap()
            .get(32263)
            .unwrap()
            .address
            .to_string();
        assert_eq!(run(&args(&["star", &sirius, "--catalog", shipped_s])), 0);
        assert_eq!(run(&args(&["star", &sirius, "--catalog", "none"])), 1);
        let unknown = format!("g:{}/hyg/4000000000", &sirius[2..14]);
        assert_eq!(run(&args(&["star", &unknown, "--catalog", shipped_s])), 1);
    }
}
