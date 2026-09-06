//! The universe-server binary: parse flags, start, serve until interrupted.
//!
//! Usage:
//!   sounding_server --invite-token <token> [--addr 127.0.0.1:8790]
//!                   [--content <identity>] [--ttl <seconds>]
//!                   [--save <world-save.json>]
//!                   [--push-addr 127.0.0.1:8791] [--formation auto|explicit]
//!                   [--no-adjudicator] [--adjudicator-bin <path>]
//!
//! **WI 1331 (M4a):** the push channel listens on `--push-addr` (default: the
//! HTTP port + 1), and the launch **bundles a resident adjudicator** (decision
//! record Q2): a `sounding_participant --adjudicate` child found beside this
//! executable. `--no-adjudicator` opts out (a rails-only universe; the
//! harness's refusal path; a store-only host). A missing adjudicator binary is
//! a loud warning, never a silent downgrade.

use sounding_server::engagement::FormationPolicy;
use sounding_server::{start, ServerOptions};
use std::path::PathBuf;
use std::process::Command;

/// The parsed command line (pure; unit-tested below).
#[derive(Debug, Clone)]
struct Cli {
    options: ServerOptions,
    adjudicator: bool,
    adjudicator_bin: Option<PathBuf>,
}

const USAGE: &str = "usage: sounding_server --invite-token <token> [--addr host:port] \
     [--content <identity>] [--ttl <seconds>] [--save <path>] \
     [--push-addr host:port] [--formation auto|explicit] [--no-adjudicator] \
     [--adjudicator-bin <path>]";

/// Derives the default push address from the HTTP address: same host, port + 1
/// (port 0 stays 0 — ephemeral).
fn default_push_addr(addr: &str) -> String {
    match addr.rsplit_once(':') {
        Some((host, port)) => match port.parse::<u16>() {
            Ok(0) => format!("{host}:0"),
            Ok(p) => format!("{host}:{}", p.saturating_add(1)),
            Err(_) => format!("{host}:8791"),
        },
        None => "127.0.0.1:8791".to_string(),
    }
}

fn parse_args(args: &[String]) -> Result<Cli, String> {
    let mut options = ServerOptions {
        addr: "127.0.0.1:8790".to_string(),
        ..Default::default()
    };
    let mut push_addr: Option<String> = None;
    let mut adjudicator = true;
    let mut adjudicator_bin = None;
    let mut it = args.iter();
    while let Some(flag) = it.next() {
        let mut value = |name: &str| -> Result<String, String> {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{name} requires a value"))
        };
        match flag.as_str() {
            "--addr" => options.addr = value("--addr")?,
            "--invite-token" => options.store.invite_token = value("--invite-token")?,
            "--content" => options.store.content_identity = Some(value("--content")?),
            "--ttl" => {
                let v = value("--ttl")?;
                options.store.lease_ttl =
                    v.parse().map_err(|_| format!("--ttl: not a number: {v}"))?;
            }
            "--save" => options.save_path = Some(value("--save")?.into()),
            "--push-addr" => push_addr = Some(value("--push-addr")?),
            "--formation" => {
                let v = value("--formation")?;
                options.formation_policy = FormationPolicy::parse(&v)
                    .ok_or_else(|| format!("--formation: expected auto|explicit, got {v}"))?;
            }
            "--no-adjudicator" => adjudicator = false,
            "--adjudicator-bin" => {
                adjudicator_bin = Some(PathBuf::from(value("--adjudicator-bin")?))
            }
            other => return Err(format!("unknown flag {other}")),
        }
    }
    if options.store.invite_token.is_empty() {
        return Err("an --invite-token is required (the LAN trust boundary)".to_string());
    }
    options.push_addr = Some(push_addr.unwrap_or_else(|| default_push_addr(&options.addr)));
    Ok(Cli {
        options,
        adjudicator,
        adjudicator_bin,
    })
}

/// The adjudicator binary beside this executable, unless overridden.
fn adjudicator_binary(explicit: Option<PathBuf>) -> PathBuf {
    explicit.unwrap_or_else(|| {
        std::env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(|d| d.join("sounding_participant")))
            .unwrap_or_else(|| PathBuf::from("sounding_participant"))
    })
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cli = match parse_args(&args) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            eprintln!("{USAGE}");
            std::process::exit(2);
        }
    };
    let invite = cli.options.store.invite_token.clone();
    match start(cli.options) {
        Ok(handle) => {
            println!("universe server listening on http://{}", handle.addr);
            if let Some(p) = handle.push_addr {
                println!("push channel listening on ws://{p}/push");
            }
            // Bundle the adjudicator (decision record Q2) unless opted out.
            let _child = if cli.adjudicator {
                let bin = adjudicator_binary(cli.adjudicator_bin);
                if bin.exists() {
                    match Command::new(&bin)
                        .args([
                            "--adjudicate",
                            "--server",
                            &format!("http://{}", handle.addr),
                            "--invite",
                            &invite,
                            "--exit-on-disconnect",
                            "10",
                        ])
                        .spawn()
                    {
                        Ok(child) => {
                            println!(
                                "adjudicator: spawned {} (pid {})",
                                bin.display(),
                                child.id()
                            );
                            Some(child)
                        }
                        Err(e) => {
                            eprintln!(
                                "adjudicator: could not spawn {}: {e} — running WITHOUT live engagement",
                                bin.display()
                            );
                            None
                        }
                    }
                } else {
                    eprintln!(
                        "adjudicator: binary not found at {} — build the workspace (`cargo build --workspace`) \
                         or pass --adjudicator-bin; running WITHOUT live engagement (no engagement can form)",
                        bin.display()
                    );
                    None
                }
            } else {
                println!("adjudicator: disabled (--no-adjudicator) — no engagement can form");
                None
            };
            // Serve until the process is interrupted.
            loop {
                std::thread::park();
            }
        }
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strs(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn parse_defaults_push_port_policy_and_opt_out() {
        assert!(parse_args(&[]).unwrap_err().contains("--invite-token"));
        let c = parse_args(&strs(&["--invite-token", "t"])).unwrap();
        assert_eq!(c.options.addr, "127.0.0.1:8790");
        assert_eq!(c.options.push_addr.as_deref(), Some("127.0.0.1:8791"));
        assert_eq!(c.options.formation_policy, FormationPolicy::Auto);
        assert!(c.adjudicator && c.adjudicator_bin.is_none());

        let c = parse_args(&strs(&[
            "--invite-token",
            "t",
            "--addr",
            "0.0.0.0:9000",
            "--formation",
            "explicit",
            "--no-adjudicator",
            "--adjudicator-bin",
            "/x/adj",
        ]))
        .unwrap();
        assert_eq!(c.options.push_addr.as_deref(), Some("0.0.0.0:9001"));
        assert_eq!(c.options.formation_policy, FormationPolicy::Explicit);
        assert!(!c.adjudicator);
        assert_eq!(
            c.adjudicator_bin.as_deref(),
            Some(std::path::Path::new("/x/adj"))
        );

        let c = parse_args(&strs(&[
            "--invite-token",
            "t",
            "--push-addr",
            "127.0.0.1:7000",
        ]))
        .unwrap();
        assert_eq!(c.options.push_addr.as_deref(), Some("127.0.0.1:7000"));
        assert!(
            parse_args(&strs(&["--invite-token", "t", "--formation", "maybe"]))
                .unwrap_err()
                .contains("auto|explicit")
        );
        assert_eq!(
            default_push_addr("127.0.0.1:0"),
            "127.0.0.1:0",
            "ephemeral stays ephemeral"
        );
    }
}
