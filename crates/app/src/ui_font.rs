//! The UI font (WI 2994): Bevy's built-in default font is an ASCII-only subset of Fira Mono, in which `·`, `—`, `→`
//! and every other non-ASCII character draw as a missing-glyph box. [`UiFontPlugin`] puts the full Fira
//! Mono Medium (the same face, version and metrics; SIL OFL 1.1, `assets/fonts/FiraMono-LICENSE`) at the default
//! font handle, so text that names no font draws those characters and ASCII text draws as before.

use bevy::prelude::*;

/// Fira Mono Medium 3.206, compiled in so no text depends on the fonts a host has installed.
pub const FIRA_MONO_MEDIUM: &[u8] = include_bytes!("../assets/fonts/FiraMono-Medium.ttf");

/// Replaces the default font with [`FIRA_MONO_MEDIUM`]. Add it after `DefaultPlugins`: the text plugin inserts its
/// subset at the default handle while it builds, and registers each font id only once, at the first `PostUpdate`.
pub struct UiFontPlugin;

impl Plugin for UiFontPlugin {
    fn build(&self, app: &mut App) {
        app.world_mut()
            .resource_mut::<Assets<Font>>()
            .insert(
                AssetId::default(),
                Font::from_bytes(FIRA_MONO_MEDIUM.to_vec()),
            )
            .expect("the default font id is a valid asset id");
    }
}

#[cfg(test)]
mod tests;
