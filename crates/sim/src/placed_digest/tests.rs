use super::*;
use crate::body_asset::BodyAsset;
use crate::content::{self, Record};
use crate::frame::FrameId;
use crate::galaxy_hyg::StarCatalog;
use crate::orbit::Orbit;
use crate::placed::{compile_system, CompiledSystem};
use crate::star_digest::digest_star;
use crate::system::{Placement, StellarPrimary, System, SystemBody};

/// The committed golden matrix (compile-time copy — the "old" side of
/// the regeneration comparison).
const GOLDEN: &str = include_str!("../../golden/placed_views.txt");

/// IAU 2012 astronomical unit, metres (exact) — authored-literal scale
/// for the fixture orbits.
const AU_M: f64 = 1.495978707e11;

/// An authored orbit element literal (never `from_state`).
fn orbit(a: f64) -> Orbit {
    Orbit {
        mu: 1.327e20,
        semi_major_axis: a,
        eccentricity: 0.0,
        arg_periapsis: 0.0,
        mean_anomaly_at_epoch: 0.0,
        epoch: 0.0,
        sense: 1.0,
    }
}

fn record_body(id: &str) -> BodyAsset {
    match &content::embedded_catalog().get(id).unwrap().record {
        Record::BodyRecipe(r) => r.body.clone(),
        other => panic!("record `{id}` is not a body recipe: {other:?}"),
    }
}

fn star_digest_of(id: &str) -> u64 {
    match &content::embedded_catalog().get(id).unwrap().record {
        Record::Star(s) => digest_star(&s.star),
        other => panic!("record `{id}` is not a star: {other:?}"),
    }
}

fn placed(asset_id: &str, frame: u32, parent: u32, a: f64) -> SystemBody {
    SystemBody {
        frame: FrameId(frame),
        asset_id: asset_id.to_string(),
        placement: Placement::Orbiting {
            parent: FrameId(parent),
            orbit: orbit(a),
        },
    }
}

fn fixture(id: &str, star: &str, bodies: Vec<SystemBody>) -> System {
    let mut all = vec![SystemBody {
        frame: FrameId(0),
        asset_id: "earthlike".to_string(),
        placement: Placement::Root,
    }];
    all.extend(bodies);
    System {
        id: id.to_string(),
        name: id.to_string(),
        bodies: all,
        primary: Some(StellarPrimary {
            star: star.to_string(),
            companions: Vec::new(),
        }),
    }
}

/// The fixture systems (embedded content only, authored element
/// literals), covering the §D classes: close-in boiled ocean, temperate
/// mid-orbit, far frozen (same asset — frame-keyed instancing), a
/// moon-of-planet chain, and a pinned (earthlike) body; plus a second
/// system under a sampled-archetype star. Star-less systems produce no
/// views by construction (asserted by test, not golden).
fn fixtures() -> Vec<(System, Vec<BodyAsset>)> {
    let alpha_assets = vec![
        record_body("earthlike"),
        record_body("ocean"),
        record_body("rocky"),
        record_body("moon"),
    ];
    let alpha = fixture(
        "golden-alpha",
        "sol",
        vec![
            placed("ocean", 1, 0, 0.3 * AU_M),
            placed("rocky", 2, 0, AU_M),
            placed("ocean", 3, 0, 5.0 * AU_M),
            placed("moon", 4, 2, 4.0e8), // moon of the rocky planet
            placed("earthlike", 5, 0, 2.0 * AU_M),
        ],
    );
    let beta_assets = vec![
        record_body("earthlike"),
        record_body("rocky"),
        record_body("moon"),
    ];
    let beta = fixture(
        "golden-beta",
        "g_dwarf",
        vec![
            placed("rocky", 1, 0, 0.7 * AU_M),
            placed("moon", 2, 0, 3.0 * AU_M),
        ],
    );
    vec![(alpha, alpha_assets), (beta, beta_assets)]
}

fn compile_fixture(sys: &System, assets: &[BodyAsset]) -> CompiledSystem {
    compile_system(
        sys,
        assets,
        content::embedded_catalog(),
        &StarCatalog::none(),
    )
    .unwrap_or_else(|e| panic!("fixture `{}` must compile: {e}", sys.id))
}

/// The full golden matrix: per fixture system, a `:star` row (system id +
/// the primary's star digest folded) then one row per placed view in
/// frame order.
fn golden_matrix() -> Vec<(String, u64)> {
    let mut rows = Vec::new();
    for (sys, assets) in fixtures() {
        let compiled = compile_fixture(&sys, &assets);
        let star = sys.primary.as_ref().unwrap().star.clone();
        let mut h = Fnv::new();
        h.str(&sys.id);
        h.u64(star_digest_of(&star));
        rows.push((format!("placed:{}:star", sys.id), h.finish()));
        for view in &compiled.views {
            rows.push((
                format!("placed:{}:{}", sys.id, view.frame.0),
                digest_placed_view(view),
            ));
        }
    }
    rows
}

fn render_golden(rows: &[(String, u64)]) -> String {
    let mut out = format!("output_version: {PLACED_OUTPUT_VERSION}\n");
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
    let (sys, assets) = fixtures().remove(0);
    let compiled = compile_fixture(&sys, &assets);
    let view = compiled.view(FrameId(1)).unwrap();
    assert_eq!(digest_placed_view(view), digest_placed_view(&view.clone()));
    // Any single field change moves the digest.
    let mut a = view.clone();
    a.flux += 1e-9;
    assert_ne!(digest_placed_view(view), digest_placed_view(&a));
    let mut b = view.clone();
    b.medium.atmosphere_temperature += 1e-9;
    assert_ne!(digest_placed_view(view), digest_placed_view(&b));
    let mut c = view.clone();
    c.frame = FrameId(9);
    assert_ne!(digest_placed_view(view), digest_placed_view(&c));
}

/// §E: placement-term determinism + sensitivity — same body at the same
/// orbit ⇒ same term; the same body at a different orbit ⇒ a different
/// term; star-less ⇒ the defined absent term (no views exist to hash).
#[test]
fn placement_term_is_deterministic_orbit_sensitive_and_absent_for_star_less() {
    let (sys, assets) = fixtures().remove(0);
    let compiled = compile_fixture(&sys, &assets);
    let again = compile_fixture(&sys, &assets);
    let (hot, cold) = (
        compiled.view(FrameId(1)).unwrap(),
        compiled.view(FrameId(3)).unwrap(),
    );
    assert_eq!(
        placement_digest(hot),
        placement_digest(again.view(FrameId(1)).unwrap())
    );
    // One asset (`ocean`) at two orbits: different terms.
    assert_eq!(hot.asset_id, cold.asset_id);
    assert_ne!(placement_digest(hot), placement_digest(cold));
    // The term is 16 lowercase hex digits; the absent term can never
    // collide with one.
    let term = placement_digest(hot);
    assert_eq!(term.len(), 16);
    assert!(term
        .chars()
        .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase()));
    assert_ne!(term, PLACEMENT_TERM_ABSENT);
    // Star-less: no views — consumers contribute the absent term.
    let mut star_less = sys.clone();
    star_less.primary = None;
    let compiled = compile_fixture(&star_less, &assets);
    assert!(compiled.views.is_empty());
    assert_eq!(PLACEMENT_TERM_ABSENT, "intrinsic");
}

/// THE placed harness (C1.3): every fixture row matches its committed
/// digest, and the file was generated at the current placed output
/// version. A failure means placement-time derivation output changed —
/// if unintended, fix the drift; if deliberate, bump
/// [`PLACED_OUTPUT_VERSION`] and regenerate
/// (`regenerate_golden_placed_views`). The body/star/height goldens must
/// NOT move with this one (independent domains — asserted by their own
/// harnesses).
#[test]
fn golden_placed_views_match() {
    let (version, committed) = parse_golden(GOLDEN);
    assert_eq!(
        version, PLACED_OUTPUT_VERSION,
        "golden file generated at output_version {version}, but the build \
             is {PLACED_OUTPUT_VERSION} — regenerate the goldens"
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
            "placed-view digest drifted for `{c_label}` — unintended \
                 placement-derivation change, or bump PLACED_OUTPUT_VERSION deliberately"
        );
    }
}

/// Regeneration path (run explicitly:
/// `cargo test -p sounding_sim regenerate_golden_placed_views -- --ignored`).
/// **Refuses** to rewrite changed digests while the version is unchanged —
/// the mechanical "a deliberate break requires a deliberate bump" gate
/// (the body/star harness refusal pattern, shared discipline). Bootstrap
/// (empty committed file) is allowed — WI 944's initial commit is the
/// bootstrap.
#[test]
#[ignore = "regenerates the committed golden file; run explicitly"]
fn regenerate_golden_placed_views() {
    let fresh = golden_matrix();
    if !GOLDEN.trim().is_empty() {
        let (old_version, old_entries) = parse_golden(GOLDEN);
        let digests_changed = old_entries
            .iter()
            .zip(&fresh)
            .any(|((ol, od), (fl, fd))| ol != fl || od != fd)
            || old_entries.len() != fresh.len();
        if digests_changed && old_version == PLACED_OUTPUT_VERSION {
            let first = old_entries
                .iter()
                .zip(&fresh)
                .find(|((ol, od), (fl, fd))| ol != fl || od != fd)
                .map(|((ol, _), _)| ol.clone())
                .unwrap_or_else(|| "matrix size".to_string());
            panic!(
                "refusing to regenerate: digests changed (first: `{first}`) but \
                     PLACED_OUTPUT_VERSION is still {PLACED_OUTPUT_VERSION} — a deliberate \
                     output change requires a deliberate version bump first"
            );
        }
    }
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("golden/placed_views.txt");
    std::fs::write(&path, render_golden(&fresh)).expect("write golden file");
    println!("wrote {} entries to {}", fresh.len(), path.display());
}

/// WI 944: `placed.rs` and `placed_digest.rs` contain NO libm-variant
/// transcendental, so placement-time derivation stays IEEE-primitive-only
/// and cross-platform bit-stable. Each whole file is scanned,
/// `#[cfg(test)]` items included; test fixtures that need libm go in the
/// sibling `tests.rs` files, which the scan does not read. A deliberate
/// re-introduction must re-open the boundary (ARCHITECTURE.md Forbidden
/// line) and take a deliberate PLACED_OUTPUT_VERSION bump.
#[test]
fn production_code_has_no_libm_transcendentals() {
    const FORBIDDEN: [&str; 20] = [
        ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
        ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(", ".log",
        ".cbrt(", ".hypot(",
    ];
    for (file, src) in [
        ("placed.rs", include_str!("../placed.rs")),
        ("placed_digest.rs", include_str!("../placed_digest.rs")),
    ] {
        for (lineno, line) in src.lines().enumerate() {
            let code = line.split("//").next().unwrap_or("");
            for tok in FORBIDDEN {
                assert!(
                    !code.contains(tok),
                    "libm-variant `{tok}` in production code at {file}:{} — \
                         placed derivation must stay IEEE-primitive-only (WI 944)",
                    lineno + 1
                );
            }
        }
    }
}
