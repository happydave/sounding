//! `sounding generate-system` — the system-level authoring subcommand
//! (WI 946, universe-gen slice 4).
//!
//! Same shape as its `check`/`export-body` siblings: dispatched from `main`
//! before any Bevy `App` exists, pure unit-tested arg parsing,
//! embedded-canonical-pack-first composition, exit 0 / 1 (typed) / 2 (usage).
//! The emitted (self-verified) pack goes to stdout — pipeable — or to
//! `--out-pack FILE`; `--out-system FILE` writes the versioned system
//! document; `--keep` writes both to the standard library locations
//! (`saves/packs/<slug>.ron` beside `saves/systems/<slug>.json`, slug =
//! slugified system name, same-name re-keep updates the same slot). A
//! one-line verification receipt goes to stderr. The keep loop:
//! `generate-system … --keep` → inspect via `check --system` → hand-edit
//! either artifact → re-check.

use crate::catalog_arg::{self, CatalogArg};
use sounding_sim::library::slugify;
use sounding_sim::system_emit::generate_system;
use sounding_sim::{content, system_library};
use std::path::PathBuf;

/// Where kept generated packs live (beside `saves/bodies` / `saves/systems`;
/// plain composable RON — feed back via `--pack`).
const PACKS_DIR: &str = "saves/packs";
/// Where kept system documents live (the existing system library).
const SYSTEMS_DIR: &str = "saves/systems";

/// Parsed arguments: `sounding generate-system <star-id> --seed N
/// [--star-seed M] [--name NAME] [--pack FILE ...] [--out-pack FILE]
/// [--out-system FILE] [--keep] [--catalog FILE|none]`.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct GenerateSystemArgs {
    pub star: String,
    pub seed: u64,
    pub star_seed: Option<u64>,
    pub name: Option<String>,
    pub packs: Vec<PathBuf>,
    pub out_pack: Option<PathBuf>,
    pub out_system: Option<PathBuf>,
    pub keep: bool,
    /// The star catalog document the self-verifying placed compile checks a
    /// catalog-address star against (WI 1138).
    pub catalog: CatalogArg,
}

pub const USAGE: &str = "usage: sounding generate-system <star-id> --seed N [--star-seed M] \
     [--name NAME] [--pack FILE ...] [--out-pack FILE] [--out-system FILE] [--keep] \
     [--catalog FILE|none]";

/// Parse the arguments after `generate-system`. Pure; `--seed` is required
/// (the system seed is the identity — no silent default).
pub fn parse_args(args: &[String]) -> Result<GenerateSystemArgs, String> {
    let mut star: Option<String> = None;
    let mut seed: Option<u64> = None;
    let mut parsed = GenerateSystemArgs::default();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--seed" => match it.next().map(|s| s.parse::<u64>()) {
                Some(Ok(n)) if seed.is_none() => seed = Some(n),
                Some(Ok(_)) => return Err("--seed given twice".into()),
                Some(Err(_)) => return Err("--seed requires a non-negative integer".into()),
                None => return Err("--seed requires a value".into()),
            },
            "--star-seed" => match it.next().map(|s| s.parse::<u64>()) {
                Some(Ok(n)) if parsed.star_seed.is_none() => parsed.star_seed = Some(n),
                Some(Ok(_)) => return Err("--star-seed given twice".into()),
                Some(Err(_)) => return Err("--star-seed requires a non-negative integer".into()),
                None => return Err("--star-seed requires a value".into()),
            },
            "--name" => match it.next() {
                Some(name) if parsed.name.is_none() => parsed.name = Some(name.clone()),
                Some(_) => return Err("--name given twice".into()),
                None => return Err("--name requires a value".into()),
            },
            "--pack" => match it.next() {
                Some(path) => parsed.packs.push(PathBuf::from(path)),
                None => return Err("--pack requires a file path".into()),
            },
            "--out-pack" => match it.next() {
                Some(path) if parsed.out_pack.is_none() => {
                    parsed.out_pack = Some(PathBuf::from(path))
                }
                Some(_) => return Err("--out-pack given twice".into()),
                None => return Err("--out-pack requires a file path".into()),
            },
            "--out-system" => match it.next() {
                Some(path) if parsed.out_system.is_none() => {
                    parsed.out_system = Some(PathBuf::from(path))
                }
                Some(_) => return Err("--out-system given twice".into()),
                None => return Err("--out-system requires a file path".into()),
            },
            "--keep" => parsed.keep = true,
            "--catalog" => match it.next() {
                Some(v) if parsed.catalog == CatalogArg::Default => {
                    parsed.catalog = catalog_arg::parse_value(v)
                }
                Some(_) => return Err("--catalog given twice".into()),
                None => return Err("--catalog requires FILE or `none`".into()),
            },
            flag if flag.starts_with("--") => return Err(format!("unknown flag `{flag}`")),
            id if star.is_none() => star = Some(id.to_string()),
            extra => return Err(format!("unexpected argument `{extra}`")),
        }
    }
    parsed.star = star.ok_or("a star record id is required")?;
    parsed.seed = seed.ok_or("--seed is required")?;
    Ok(parsed)
}

/// Run the subcommand; returns the process exit code.
pub fn run(args: &[String]) -> i32 {
    let parsed = match parse_args(args) {
        Ok(parsed) => parsed,
        Err(e) => {
            eprintln!("{e}\n{USAGE}");
            return 2;
        }
    };
    let mut texts: Vec<String> = vec![content::embedded_pack_source().to_string()];
    for path in &parsed.packs {
        match std::fs::read_to_string(path) {
            Ok(text) => texts.push(text),
            Err(e) => {
                eprintln!("cannot read pack {}: {e}", path.display());
                return 1;
            }
        }
    }
    let refs: Vec<&str> = texts.iter().map(String::as_str).collect();
    let stars = match catalog_arg::load(&parsed.catalog) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    let generated = match generate_system(
        &refs,
        &parsed.star,
        parsed.seed,
        parsed.star_seed,
        parsed.name.as_deref(),
        &stars,
    ) {
        Ok(generated) => generated,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    eprintln!(
        "verified: system `{}` ({} planet(s) + seat, star `{}`) digest {}",
        generated.system.id, generated.planet_count, generated.star_ref, generated.digest
    );

    let write = |path: &PathBuf, contents: &str| -> bool {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                if let Err(e) = std::fs::create_dir_all(parent) {
                    eprintln!("cannot create {}: {e}", parent.display());
                    return false;
                }
            }
        }
        if let Err(e) = std::fs::write(path, contents) {
            eprintln!("cannot write {}: {e}", path.display());
            return false;
        }
        true
    };

    if let Some(path) = &parsed.out_pack {
        if !write(path, &generated.pack) {
            return 1;
        }
    }
    if let Some(path) = &parsed.out_system {
        if !write(path, &generated.system_json) {
            return 1;
        }
    }
    if parsed.keep {
        let slug = {
            let s = slugify(&generated.system.name);
            if s.is_empty() {
                "system".to_string()
            } else {
                s
            }
        };
        let pack_path = PathBuf::from(PACKS_DIR).join(format!("{slug}.ron"));
        if !write(&pack_path, &generated.pack) {
            return 1;
        }
        match system_library::save_system(std::path::Path::new(SYSTEMS_DIR), &generated.system) {
            Ok(system_path) => eprintln!(
                "kept: pack {} + system {}",
                pack_path.display(),
                system_path.display()
            ),
            Err(e) => {
                eprintln!("cannot keep system: {e}");
                return 1;
            }
        }
    }
    // Default output: the pack to stdout unless a file consumed it.
    if parsed.out_pack.is_none() && !parsed.keep {
        print!("{}", generated.pack);
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn args_parse_the_documented_grammar() {
        let args: Vec<String> = [
            "sol",
            "--seed",
            "42",
            "--star-seed",
            "7",
            "--name",
            "My System",
            "--pack",
            "a.ron",
            "--out-pack",
            "p.ron",
            "--out-system",
            "s.json",
            "--keep",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        assert_eq!(
            parse_args(&args).unwrap(),
            GenerateSystemArgs {
                star: "sol".into(),
                seed: 42,
                star_seed: Some(7),
                name: Some("My System".into()),
                packs: vec!["a.ron".into()],
                out_pack: Some("p.ron".into()),
                out_system: Some("s.json".into()),
                keep: true,
                catalog: CatalogArg::Default,
            }
        );
        let none: Vec<String> = ["sol", "--seed", "1", "--catalog", "none"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(parse_args(&none).unwrap().catalog, CatalogArg::None);
        // Minimal form: star + --seed.
        let minimal: Vec<String> = ["g_dwarf", "--seed", "0"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let parsed = parse_args(&minimal).unwrap();
        assert_eq!(parsed.star, "g_dwarf");
        assert_eq!(parsed.seed, 0);
        assert!(!parsed.keep);
    }

    #[test]
    fn bad_args_are_usage_errors() {
        let cases: Vec<Vec<String>> = vec![
            vec![],                                          // star required
            vec!["sol".into()],                              // --seed required
            vec!["--seed".into(), "42".into()],              // star required
            vec!["sol".into(), "--seed".into(), "x".into()], // non-integer
            vec!["sol".into(), "--seed".into()],             // missing value
            vec!["sol".into(), "--nope".into()],             // unknown flag
            vec!["a".into(), "b".into()],                    // double positional
            vec![
                "sol".into(),
                "--seed".into(),
                "1".into(),
                "--seed".into(),
                "2".into(),
            ], // duplicate
            vec![
                "sol".into(),
                "--seed".into(),
                "1".into(),
                "--star-seed".into(),
                "-3".into(),
            ], // negative
        ];
        for bad in cases {
            assert!(parse_args(&bad).is_err(), "{bad:?}");
        }
    }
}
