use super::*;
use std::path::{Path, PathBuf};

/// Every `.rs` file under `dir`, test files (`tests.rs`, anything under a `tests` directory) left out.
fn non_test_sources(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in std::fs::read_dir(dir).expect("a readable source directory") {
        let path = entry.expect("a directory entry").path();
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n != "tests") {
                non_test_sources(&path, out);
            }
        } else if path.extension().is_some_and(|e| e == "rs")
            && path.file_name().is_some_and(|n| n != "tests.rs")
        {
            out.push(path);
        }
    }
}

/// Every non-ASCII character in the app's source text, outside `//` comments, is one the UI font can draw. UI
/// strings are literals in these files; a character the font lacks draws as a box.
#[test]
fn the_ui_font_draws_every_character_the_app_source_uses() {
    let face = ttf_parser::Face::parse(FIRA_MONO_MEDIUM, 0).expect("the UI font parses");
    let mut files = Vec::new();
    non_test_sources(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("src"),
        &mut files,
    );
    assert!(
        files.len() > 40,
        "the scan reads the app's sources: {}",
        files.len()
    );
    let (mut seen, mut missing) = (0, Vec::new());
    for file in &files {
        let text = std::fs::read_to_string(file).expect("a UTF-8 source file");
        for (n, line) in text.lines().enumerate() {
            let code = line.split("//").next().unwrap_or_default();
            for c in code.chars().filter(|c| !c.is_ascii()) {
                seen += 1;
                if face.glyph_index(c).is_none() {
                    missing.push(format!("{}:{} {c:?}", file.display(), n + 1));
                }
            }
        }
    }
    assert!(seen > 0, "the scan saw the app's non-ASCII characters");
    assert!(missing.is_empty(), "no glyph in the UI font: {missing:#?}");
}

/// After the app's first frames the default font is the full face, not Bevy's subset.
#[test]
fn the_default_font_is_the_full_face() {
    let mut app = crate::ui_layout::headless_ui_app(320, 240);
    app.update();
    app.update();
    let fonts = app.world().resource::<Assets<Font>>();
    let font = fonts.get(AssetId::default()).expect("a default font");
    assert_eq!(font.data.data().len(), FIRA_MONO_MEDIUM.len());
    assert!(font.data.data() == FIRA_MONO_MEDIUM);
}
