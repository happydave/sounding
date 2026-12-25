//! Loadable harness fixtures (WI 843).
//!
//! The crash/collide harnesses historically built their projectiles and targets from
//! hard-coded procedural cube lattices, so no shaped craft could reach the WI 837
//! form-aware contact path on screen. This module is the shared seam that fixes that:
//! it resolves an optional per-scene craft argument (`-- crash [projectile] [target]`,
//! the dive/harbor `nth(2)` argument pattern) into a named [`VoxelCraft`] loaded from
//! the craft library, with the procedural fixture as the default when the slot is
//! absent or `-`.
//!
//! Resolution order per argument: the literal path as given, then
//! `saves/crafts/<slug>.json` (editor saves), then `content/blueprints/<slug>.json`
//! (shipped blueprints). An argument that resolves to nothing — or to a file that
//! fails to parse, or to an empty craft — fails fast at startup with a message naming
//! the attempts, matching the scenario scenes' loader behavior.

use sounding_sim::library::{self, slugify};
use sounding_sim::voxel::VoxelCraft;
use std::path::{Path, PathBuf};

/// The default fixture directories searched after the literal path, in order.
const FIXTURE_DIRS: [&str; 2] = ["saves/crafts", "content/blueprints"];

/// The HUD/log name for a slot running its procedural default.
pub const PROCEDURAL: &str = "procedural";

/// A resolved harness fixture: the display name (the resolved file's stem) and the
/// loaded craft. The craft is guaranteed non-empty (it has mass properties).
#[derive(Debug)]
pub struct Fixture {
    pub name: String,
    pub craft: VoxelCraft,
}

/// Resolves `arg` against the literal path then `dirs` (as `<dir>/<slug>.json`).
/// The first candidate that **exists** decides: a parse/validation failure there is
/// surfaced, not skipped — a present-but-broken file should be fixed, not shadowed.
fn resolve_in(arg: &str, dirs: &[&Path]) -> Result<Fixture, String> {
    load(&find_in(arg, dirs)?)
}

fn find_in(arg: &str, dirs: &[&Path]) -> Result<PathBuf, String> {
    let mut candidates: Vec<PathBuf> = vec![PathBuf::from(arg)];
    let slug = slugify(arg);
    for dir in dirs {
        candidates.push(dir.join(format!("{slug}.json")));
    }
    match candidates.iter().find(|p| p.is_file()) {
        Some(path) => Ok(path.clone()),
        None => {
            let tried: Vec<String> = candidates.iter().map(|p| p.display().to_string()).collect();
            Err(format!("not found (tried: {})", tried.join(", ")))
        }
    }
}

fn load(path: &Path) -> Result<Fixture, String> {
    let craft = library::load_craft(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if craft.mass_properties().is_none() {
        return Err(format!("{}: craft is empty", path.display()));
    }
    let name = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    Ok(Fixture { name, craft })
}

/// Reads the fixture argument at CLI `position` (2 = first slot after the scene
/// name). `None` — the slot's procedural default — when the argument is absent or
/// the `-` placeholder; panics (startup fail-fast) when a named craft cannot be
/// resolved or loaded.
pub fn fixture_arg(position: usize) -> Option<Fixture> {
    let arg = std::env::args().nth(position)?;
    if arg == "-" {
        return None;
    }
    let dirs: Vec<&Path> = FIXTURE_DIRS.iter().map(Path::new).collect();
    match resolve_in(&arg, &dirs) {
        Ok(f) => Some(f),
        Err(e) => panic!("craft fixture `{arg}`: {e}"),
    }
}

/// The craft `arg` names, resolved as [`fixture_arg`]'s are, with the name the craft library lists it by.
pub fn named_craft(arg: &str) -> Result<(String, VoxelCraft), String> {
    let path = find_in(arg, &FIXTURE_DIRS.map(Path::new))?;
    let Fixture { name, craft } = load(&path)?;
    Ok((library::craft_name(&path).unwrap_or(name), craft))
}

/// The slot's display name for HUD lines and logs.
pub fn slot_name(slot: &Option<Fixture>) -> &str {
    slot.as_ref().map(|f| f.name.as_str()).unwrap_or(PROCEDURAL)
}

/// Rest height of a craft's center of mass above a supporting plane when the craft
/// sits axis-aligned with its AABB floor on the plane: `com.y − aabb_min.y`. The
/// harnesses' historic hard-coded spawn heights are fixed points of this formula
/// (frangible bar 0.5, 3³ block 1.5, 2³ cube 1.0 — pinned in tests).
pub fn rest_height(craft: &VoxelCraft) -> f64 {
    let mp = craft
        .mass_properties()
        .expect("fixture crafts are non-empty");
    let b = sounding_sim::collision::craft_bounds(craft).expect("fixture crafts have bounds");
    mp.center_of_mass.y - b.aabb_min.y
}

#[cfg(test)]
mod tests;
