//! Placed-view digests + the placed output version (WI 944, universe-gen
//! slice 2): "same system + catalog + output version ⇒ same placed climate,
//! forever" as enforced machinery — the WI 888 body harness and WI 943 star
//! harness, applied to the placement-time derivation (design review C1.3).
//!
//! [`digest_placed_view`] hashes a [`PlacedBodyView`] over a **canonical byte
//! layout** (below) with the same in-crate FNV-1a 64 and byte conventions as
//! [`crate::body_digest`] (shared accumulator — the conventions cannot
//! drift). The committed golden file (`crates/sim/golden/placed_views.txt`)
//! pins, per fixture system: the system id + the primary's star digest, and
//! per placed body (sorted by frame — the deterministic view order) the full
//! placement product. Fixtures are built in test code from **embedded
//! content only**, with authored `Orbit` element literals (never
//! `Orbit::from_state`, whose outputs are platform-variant).
//!
//! **Golden scope (deliberate, recorded):** the golden digests the
//! **placed-view product and its placement inputs — not the raw
//! [`crate::universe::Universe`]**. C1.3's letter says "per-system
//! compiled-Universe golden", but `Body::child`'s `soi_radius` is a
//! `powf(0.4)` product (a libm transcendental): digesting it would
//! platform-pin the file, violating the same review's C2 discipline this
//! harness exists to uphold. The C1.3 *intent* — a flux-formula change moves
//! this golden while every body digest stays green — is fully preserved:
//! the golden pins d, S, and all nine effective-medium fields per placed
//! body. SOI/orbit structural correctness stays pinned by the `system.rs` /
//! `universe.rs` unit tests.
//!
//! [`PLACED_OUTPUT_VERSION`] is **independent** of
//! [`crate::body_digest::BODY_OUTPUT_VERSION`] and
//! [`crate::star_digest::STAR_OUTPUT_VERSION`] (the universe-gen design
//! grants each derivation domain its own constant). It guards: the flux
//! relation and its constants ([`SOLAR_LUMINOSITY_W`]), the distance rule,
//! the ocean **boil threshold** (`biome::OCEAN_BOIL_THRESHOLD_K` — see its
//! dual-guard note: an intrinsic-visible threshold change also implicates
//! `BODY_OUTPUT_VERSION`), the placed-view digest layout, the placement-term
//! layout, and the golden matrix. Granularity is deliberately **global
//! within the placed domain** — the `body_digest.rs` "deliberately global
//! for now" posture, mirrored by WI 943's star digest.
//!
//! **Digest layout contract** (changing it is itself an output change —
//! regenerate + bump): frame (u64), asset id (length-prefixed UTF-8),
//! distance `to_bits`, flux `to_bits`, then the nine `FluidMedium` fields in
//! declaration order as `to_bits` — all little-endian, exhaustively
//! destructured (a new field on the view or the medium is a compile error
//! here, never silent under-coverage).
//!
//! **The placement term (C1.2, §E):** [`placement_digest`] is the composable
//! per-body placement term for climate-dependent render caches — 16 hex
//! digits over (`PLACED_OUTPUT_VERSION`, flux bits, the nine effective-medium
//! fields). No persistent chunk cache exists yet (the
//! `(body_digest, output_version, chunk_id)` key in `body_digest.rs` is a
//! documented future consumer); the future contract is
//! `(body_digest, BODY_OUTPUT_VERSION, placement term, chunk_id)`, where an
//! **absent** placement (star-less — every current scene) contributes
//! [`PLACEMENT_TERM_ABSENT`], so today's contract is a strict special case.

use crate::body_digest::Fnv;
use crate::placed::PlacedBodyView;

#[cfg(doc)]
use crate::placed::SOLAR_LUMINOSITY_W;

/// The bit-level placement-time derivation output version. Bump
/// **deliberately** when placed output is meant to change (flux relation /
/// constants, distance rule, boil threshold, digest or placement-term
/// layout, golden matrix), and regenerate the golden file in the same commit
/// (the regeneration test refuses digest changes without it). History: 1 =
/// WI 944 baseline (IAU-L☉ flux over authored semi-major axis; boil bound;
/// this layout).
pub const PLACED_OUTPUT_VERSION: u32 = 1;

/// The defined **absent** placement term (§E): what a star-less world — no
/// placed view — contributes to a climate-keyed cache key, so the future
/// placement-aware chunk-cache contract degrades to exactly today's key
/// shape. A deliberate non-hex spelling: it can never collide with a real
/// [`placement_digest`] (16 lowercase hex digits).
pub const PLACEMENT_TERM_ABSENT: &str = "intrinsic";

/// The stable digest of one placed-body view — a pure function of the view's
/// canonical byte layout (module docs). Exhaustive destructuring (no `..`)
/// is deliberate: extending [`PlacedBodyView`] or the medium is a compile
/// error here, so the layout is always a conscious decision (and an output
/// change: regenerate + bump).
pub fn digest_placed_view(v: &PlacedBodyView) -> u64 {
    let PlacedBodyView {
        frame,
        asset_id,
        distance,
        flux,
        medium,
    } = v;
    let crate::fluid::FluidMedium {
        atmosphere_surface_density,
        atmosphere_surface_pressure,
        atmosphere_scale_height,
        ocean_surface_density,
        ocean_surface_pressure,
        ocean_density_gradient,
        gravity,
        atmosphere_temperature,
        ocean_temperature,
    } = medium;

    let mut h = Fnv::new();
    h.u64(frame.0 as u64);
    h.str(asset_id);
    h.f64(*distance);
    h.f64(*flux);
    h.f64(*atmosphere_surface_density);
    h.f64(*atmosphere_surface_pressure);
    h.f64(*atmosphere_scale_height);
    h.f64(*ocean_surface_density);
    h.f64(*ocean_surface_pressure);
    h.f64(*ocean_density_gradient);
    h.f64(*gravity);
    h.f64(*atmosphere_temperature);
    h.f64(*ocean_temperature);
    h.finish()
}

/// The composable placement term (C1.2): 16 lowercase hex digits over
/// (`PLACED_OUTPUT_VERSION`, flux bits, the nine effective-medium fields) —
/// same body at the same orbit ⇒ same term; a different orbit (different
/// flux/medium) ⇒ a different term. Star-less content has no view and
/// contributes [`PLACEMENT_TERM_ABSENT`] instead. Note the term deliberately
/// excludes the frame/asset identity: it is *composed beside* the body
/// digest in the future chunk-cache key, and one asset at equal flux derives
/// an equal placed climate (the C3 coherence).
pub fn placement_digest(v: &PlacedBodyView) -> String {
    let PlacedBodyView {
        frame: _,
        asset_id: _,
        distance: _,
        flux,
        medium,
    } = v;
    let crate::fluid::FluidMedium {
        atmosphere_surface_density,
        atmosphere_surface_pressure,
        atmosphere_scale_height,
        ocean_surface_density,
        ocean_surface_pressure,
        ocean_density_gradient,
        gravity,
        atmosphere_temperature,
        ocean_temperature,
    } = medium;
    let mut h = Fnv::new();
    h.u64(PLACED_OUTPUT_VERSION as u64);
    h.f64(*flux);
    h.f64(*atmosphere_surface_density);
    h.f64(*atmosphere_surface_pressure);
    h.f64(*atmosphere_scale_height);
    h.f64(*ocean_surface_density);
    h.f64(*ocean_surface_pressure);
    h.f64(*ocean_density_gradient);
    h.f64(*gravity);
    h.f64(*atmosphere_temperature);
    h.f64(*ocean_temperature);
    format!("{:016x}", h.finish())
}

#[cfg(test)]
mod tests {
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
    const GOLDEN: &str = include_str!("../golden/placed_views.txt");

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
                let digest =
                    u64::from_str_radix(hex, 16).expect("golden file: malformed digest hex");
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

    /// WI 944 (the WI-890/943 audit pattern): the production halves of the
    /// placed-derivation and placed-digest modules contain NO libm-variant
    /// transcendental, so placement-time derivation stays IEEE-primitive-only
    /// and cross-platform bit-stable (I1/C2). `#[cfg(test)]` fixtures are
    /// exempt (not shipped output). A deliberate re-introduction must re-open
    /// the boundary (ARCHITECTURE.md Forbidden line) and take a deliberate
    /// PLACED_OUTPUT_VERSION bump.
    #[test]
    fn production_code_has_no_libm_transcendentals() {
        const FORBIDDEN: [&str; 20] = [
            ".exp(", ".exp2(", ".exp_m1(", ".acos(", ".asin(", ".atan", ".sin(", ".cos(", ".tan(",
            ".sinh(", ".cosh(", ".tanh(", ".asinh(", ".acosh(", ".powf(", ".ln(", ".ln_1p(",
            ".log", ".cbrt(", ".hypot(",
        ];
        for (file, src) in [
            ("placed.rs", include_str!("placed.rs")),
            ("placed_digest.rs", include_str!("placed_digest.rs")),
        ] {
            let (prod, _tests) = src
                .split_once("#[cfg(test)]\nmod tests {")
                .expect("the test-module marker must exist");
            for (lineno, line) in prod.lines().enumerate() {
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
}
