//! `sounding hyg-pack` — the build-time HYG converter (WI 1137, plan G.1):
//! read the HYG catalog CSV, convert it with `sounding_sim::galaxy_hyg`
//! (a pure function — the verb only does file IO), write the pack
//! document. Dispatched from `main` before any Bevy `App` exists.
//!
//! `sounding hyg-pack <csv> [--out FILE] [--mag M] [--radius R]`
//! — default `--out content/catalogs/hyg.ron` (the runtime-loaded star
//! catalog document since WI 1138), `--mag 6.5` (the naked-eye
//! cut on apparent V), `--radius 25` (the nearby set's distance cut, pc).
//!
//! Exit codes: 0 success, 1 typed failure / IO, 2 usage.

use sounding_sim::galaxy_hyg::{convert_hyg_csv, ConvertParams};
use std::path::PathBuf;

/// Parsed `hyg-pack` arguments.
#[derive(Debug, PartialEq)]
pub struct HygPackArgs {
    pub csv: PathBuf,
    pub out: PathBuf,
    pub params: ConvertParams,
}

pub const USAGE: &str =
    "usage: sounding hyg-pack <csv> [--out FILE] [--mag M] [--radius R] [--nominal D]";

/// The committed document's path (relative to the repo root, where
/// `cargo run` runs): the shipped star catalog under the content root.
pub const DEFAULT_OUT: &str = "content/catalogs/hyg.ron";

/// Parse the arguments after `hyg-pack`. Pure (unit-tested).
pub fn parse_args(args: &[String]) -> Result<HygPackArgs, String> {
    let mut csv: Option<PathBuf> = None;
    let mut out = PathBuf::from(DEFAULT_OUT);
    let mut params = ConvertParams::default();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--out" => {
                let v = it.next().ok_or("--out requires a file path")?;
                out = PathBuf::from(v);
            }
            "--mag" => {
                let v = it.next().ok_or("--mag requires a value")?;
                params.bright_limit = v
                    .parse()
                    .map_err(|_| format!("--mag: cannot parse `{v}`"))?;
            }
            "--radius" => {
                let v = it.next().ok_or("--radius requires a value")?;
                params.nearby_radius_pc = v
                    .parse()
                    .map_err(|_| format!("--radius: cannot parse `{v}`"))?;
            }
            "--nominal" => {
                let v = it.next().ok_or("--nominal requires a value")?;
                params.nominal_distance_pc = v
                    .parse()
                    .map_err(|_| format!("--nominal: cannot parse `{v}`"))?;
            }
            flag if flag.starts_with("--") => return Err(format!("unknown flag `{flag}`")),
            path if csv.is_none() => csv = Some(PathBuf::from(path)),
            extra => return Err(format!("unexpected argument `{extra}`")),
        }
    }
    let csv = csv.ok_or_else(|| "hyg-pack requires the CSV path".to_string())?;
    if !(params.bright_limit.is_finite()
        && params.bright_limit > 0.0
        && params.nearby_radius_pc.is_finite()
        && params.nearby_radius_pc >= 0.0
        && params.nominal_distance_pc.is_finite()
        && params.nominal_distance_pc > 0.0)
    {
        return Err("--mag/--radius/--nominal must be finite (mag/nominal > 0, radius ≥ 0)".into());
    }
    Ok(HygPackArgs { csv, out, params })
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
    let csv = match std::fs::read_to_string(&parsed.csv) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("cannot read {}: {e}", parsed.csv.display());
            return 1;
        }
    };
    let conv = match convert_hyg_csv(&csv, &parsed.params) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    if let Some(parent) = parsed.out.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(e) = std::fs::create_dir_all(parent) {
                eprintln!("cannot create {}: {e}", parent.display());
                return 1;
            }
        }
    }
    if let Err(e) = std::fs::write(&parsed.out, &conv.pack_text) {
        eprintln!("cannot write {}: {e}", parsed.out.display());
        return 1;
    }
    eprintln!(
        "wrote {} records ({} at the nominal distance; skipped {} without a magnitude, {} without a position; apparent V <= {} or distance <= {} pc) to {} ({} bytes)",
        conv.count,
        conv.nominal,
        conv.skipped_no_magnitude,
        conv.skipped_no_position,
        parsed.params.bright_limit,
        parsed.params.nearby_radius_pc,
        parsed.out.display(),
        conv.pack_text.len()
    );
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &[&str]) -> Vec<String> {
        s.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn parses_the_documented_grammar() {
        assert_eq!(
            parse_args(&args(&["tmp/hyg/hyg_v44.csv"])).unwrap(),
            HygPackArgs {
                csv: PathBuf::from("tmp/hyg/hyg_v44.csv"),
                out: PathBuf::from(DEFAULT_OUT),
                params: ConvertParams::default(),
            }
        );
        assert_eq!(
            parse_args(&args(&[
                "a.csv",
                "--out",
                "b.ron",
                "--mag",
                "7.3",
                "--radius",
                "50",
                "--nominal",
                "800"
            ]))
            .unwrap(),
            HygPackArgs {
                csv: PathBuf::from("a.csv"),
                out: PathBuf::from("b.ron"),
                params: ConvertParams {
                    bright_limit: 7.3,
                    nearby_radius_pc: 50.0,
                    nominal_distance_pc: 800.0,
                },
            }
        );
    }

    #[test]
    fn bad_args_are_usage_errors() {
        for bad in [
            vec![],
            vec!["--mag", "6"],
            vec!["a.csv", "--mag"],
            vec!["a.csv", "--mag", "x"],
            vec!["a.csv", "--bogus"],
            vec!["a.csv", "b.csv"],
            vec!["a.csv", "--radius", "-1"],
            vec!["a.csv", "--mag", "0"],
        ] {
            assert!(parse_args(&args(&bad)).is_err(), "{bad:?}");
        }
        assert_eq!(run(&args(&["--mag"])), 2);
        assert_eq!(run(&args(&["definitely/missing.csv"])), 1);
    }
}
