//! The shared `--catalog FILE|none` argument of the headless verbs that
//! can see real stars (`galaxy`, `generate-system`, `check` — WI 1138
//! plan C.1): which star catalog document the [`StarCatalog`] context is
//! built from.
//!
//! Posture (plan I4): the default is the shipped document at
//! `content/catalogs/hyg.ron` relative to the working directory; a missing
//! or invalid document — default or explicit — is a typed failure naming
//! the path (exit 1 in the verbs). `--catalog none` is the only way to run
//! the pure procedural galaxy. The spelling is `--catalog` (the document
//! kind), not the WI's `--hyg` (plan Decisions).

use sounding_sim::galaxy_hyg::{StarCatalog, StarCatalogError, SHIPPED_STAR_CATALOG_ID};
use sounding_sim::scenario::ScenarioRoots;
use std::path::PathBuf;

/// What `--catalog` asked for.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum CatalogArg {
    /// No flag: the shipped document under the default content root.
    #[default]
    Default,
    /// `--catalog none`: the procedural-only galaxy.
    None,
    /// `--catalog FILE`: an explicit document path (its stem is the id).
    File(PathBuf),
}

/// Parse the value after `--catalog`.
pub fn parse_value(v: &str) -> CatalogArg {
    if v == "none" {
        CatalogArg::None
    } else {
        CatalogArg::File(PathBuf::from(v))
    }
}

/// Load the context a verb runs with.
pub fn load(arg: &CatalogArg) -> Result<StarCatalog, StarCatalogError> {
    match arg {
        CatalogArg::None => Ok(StarCatalog::none()),
        CatalogArg::Default => {
            StarCatalog::load(&ScenarioRoots::default().content, SHIPPED_STAR_CATALOG_ID)
        }
        CatalogArg::File(path) => {
            let id = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("catalog")
                .to_string();
            StarCatalog::load_file(path, &id)
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The shipped document's absolute path (tests run with the crate dir as
    /// CWD, so the default relative path would not resolve).
    pub(crate) fn shipped_path() -> PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../content/catalogs/hyg.ron")
            .canonicalize()
            .expect("the shipped star catalog document exists")
    }

    #[test]
    fn values_parse_and_load_as_documented() {
        assert_eq!(parse_value("none"), CatalogArg::None);
        assert_eq!(
            parse_value("x.ron"),
            CatalogArg::File(PathBuf::from("x.ron"))
        );
        assert!(load(&CatalogArg::None).unwrap().is_none());
        let shipped = load(&CatalogArg::File(shipped_path())).unwrap();
        assert_eq!(shipped.pack().unwrap().id, "hyg");
        // An explicit missing path is a typed failure naming it.
        let missing = load(&CatalogArg::File(PathBuf::from("definitely/missing.ron"))).unwrap_err();
        assert!(matches!(missing, StarCatalogError::Missing { .. }));
        assert!(missing.to_string().contains("missing.ron"));
    }
}
