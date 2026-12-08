use super::*;
use crate::content::{self, Record, StarRecord};

/// The committed golden matrix (compile-time copy — the "old" side of the
/// regeneration comparison).
const GOLDEN: &str = include_str!("../../golden/star_digests.txt");

/// The shipped stellar archetypes, in pack order.
const ARCHETYPES: [&str; 5] = ["m_dwarf", "k_dwarf", "g_dwarf", "f_star", "a_star"];

/// Seeds spanning the u64 range (the body-golden discipline; the WI-881
/// authored-seed ceiling is a RON concern — `resample` takes a true u64).
const SEEDS: [u64; 8] = [
    0,
    1,
    42,
    7777,
    123_456_789,
    987_654_321,
    4_503_599_627_370_496, // 2^52
    u64::MAX,
];

fn embedded_star(id: &str) -> StarRecord {
    match &content::embedded_catalog().get(id).unwrap().record {
        Record::Star(s) => s.clone(),
        other => panic!("canonical record `{id}` is not a star: {other:?}"),
    }
}

/// The full golden matrix: every shipped archetype resampled across the
/// seed set (the sampled arm + the slice-5 seam), plus the fixed `sol`
/// row (the fixed arm + the ladder).
fn golden_matrix() -> Vec<(String, u64)> {
    let mut rows = Vec::new();
    for id in ARCHETYPES {
        let rec = embedded_star(id);
        for seed in SEEDS {
            let star = rec.resample(seed).expect("archetypes are sampled");
            rows.push((format!("star:{id}:{seed}"), digest_star(&star)));
        }
    }
    rows.push((
        "canonical:sol".to_string(),
        digest_star(&embedded_star("sol").star),
    ));
    rows
}

fn render_golden(rows: &[(String, u64)]) -> String {
    let mut out = format!("output_version: {STAR_OUTPUT_VERSION}\n");
    for (label, digest) in rows {
        out.push_str(&format!("{label} {digest:016x}\n"));
    }
    out
}

/// Strict parse of the committed file: `(version, [(label, digest)])`.
fn parse_golden(text: &str) -> (u32, Vec<(String, u64)>) {
    let mut lines = text.lines();
    let header = lines.next().expect("golden file: missing header");
    let version = header
        .strip_prefix("output_version: ")
        .and_then(|v| v.parse().ok())
        .expect("golden file: malformed header");
    let entries = lines
        .map(|l| {
            let (label, hex) = l.rsplit_once(' ').expect("golden file: malformed line");
            let digest = u64::from_str_radix(hex, 16).expect("golden file: malformed digest hex");
            (label.to_string(), digest)
        })
        .collect();
    (version, entries)
}

#[test]
fn digest_is_deterministic_and_field_sensitive() {
    let sol = embedded_star("sol").star;
    assert_eq!(digest_star(&sol), digest_star(&sol.clone()));
    // Any single field change moves the digest.
    let mut a = sol.clone();
    a.mass += 1e-9;
    assert_ne!(digest_star(&sol), digest_star(&a));
    let mut b = sol.clone();
    b.seed = Some(0);
    assert_ne!(
        digest_star(&sol),
        digest_star(&b),
        "seed presence is part of the layout"
    );
    // Distinct stars differ.
    let g = embedded_star("g_dwarf").star;
    assert_ne!(digest_star(&sol), digest_star(&g));
}

/// THE stellar harness: every resolved star in the matrix matches its
/// committed digest, and the file was generated at the current stellar
/// output version. A failure means stellar output changed — if
/// unintended, fix the drift; if deliberate, bump [`STAR_OUTPUT_VERSION`]
/// and regenerate (`regenerate_golden_star_digests`).
#[test]
fn golden_star_digests_match() {
    let (version, committed) = parse_golden(GOLDEN);
    assert_eq!(
        version, STAR_OUTPUT_VERSION,
        "golden file generated at output_version {version}, but the build \
             is {STAR_OUTPUT_VERSION} — regenerate the goldens"
    );
    let fresh = golden_matrix();
    assert_eq!(
        committed.len(),
        fresh.len(),
        "golden matrix size changed — regenerate deliberately"
    );
    for ((c_label, c_digest), (f_label, f_digest)) in committed.iter().zip(&fresh) {
        assert_eq!(c_label, f_label, "golden matrix order/labels drifted");
        assert_eq!(
            c_digest, f_digest,
            "resolved-star digest drifted for `{c_label}` — unintended \
                 stellar change, or bump STAR_OUTPUT_VERSION deliberately"
        );
    }
}

/// Regeneration path (run explicitly:
/// `cargo test -p sounding_sim regenerate_golden_star_digests -- --ignored`).
/// **Refuses** to rewrite changed digests while the version is unchanged —
/// the mechanical "a deliberate break requires a deliberate bump" gate
/// (the body harness's refusal pattern, shared discipline). Bootstrap
/// (empty committed file) is allowed — WI 943's initial commit is the
/// bootstrap.
#[test]
#[ignore = "regenerates the committed golden file; run explicitly"]
fn regenerate_golden_star_digests() {
    let fresh = golden_matrix();
    if !GOLDEN.trim().is_empty() {
        let (old_version, old_entries) = parse_golden(GOLDEN);
        let digests_changed = old_entries
            .iter()
            .zip(&fresh)
            .any(|((ol, od), (fl, fd))| ol != fl || od != fd)
            || old_entries.len() != fresh.len();
        if digests_changed && old_version == STAR_OUTPUT_VERSION {
            let first = old_entries
                .iter()
                .zip(&fresh)
                .find(|((ol, od), (fl, fd))| ol != fl || od != fd)
                .map(|((ol, _), _)| ol.clone())
                .unwrap_or_else(|| "matrix size".to_string());
            panic!(
                "refusing to regenerate: digests changed (first: `{first}`) but \
                     STAR_OUTPUT_VERSION is still {STAR_OUTPUT_VERSION} — a deliberate \
                     output change requires a deliberate version bump first"
            );
        }
    }
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/star_digests.txt");
    std::fs::write(&path, render_golden(&fresh)).expect("write golden file");
    println!("wrote {} entries to {}", fresh.len(), path.display());
}
