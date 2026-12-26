//! The Test HUD.

use bevy::prelude::*;

use sounding_sim::command::SasMode;
use sounding_sim::sim::SimClock;

use super::ground::MoonRender;
use super::markers::TestHud;
use super::world::{CraftState, WorkshopWorld};

pub(super) fn update_test_hud(
    time: Res<Time>,
    world: Res<WorkshopWorld>,
    clock: Res<SimClock>,
    cam: Res<crate::replay::ReplayCam>,
    moon: Option<Res<MoonRender>>,
    mut fps: Local<f32>,
    mut hud: Query<&mut Text, With<TestHud>>,
) {
    // Smoothed FPS readout (WI 777) so the streaming/shadow cost is measurable at a glance.
    let dt = time.delta_secs();
    if dt > 1e-6 {
        let inst = 1.0 / dt;
        *fps = if *fps <= 0.0 {
            inst
        } else {
            *fps * 0.9 + inst * 0.1
        };
    }
    // Scene tag + scale cue (WI 775): on a moon, show the body's name, radius, and surface gravity so
    // the vastness reads (the vehicle is a metres-scale reference against a ~1000-km body).
    let scene_tag = match &moon {
        Some(mr) => format!(
            "rover · MOON {} · r {:.0} km · g {:.2} m/s\u{b2} · chunks {}(+{})",
            mr.name,
            mr.radius / 1000.0,
            mr.gravity,
            mr.streamer.live_count(),
            mr.streamer.pending_count(),
        ),
        None => "rover".to_string(),
    };
    // A clear paused banner (WI 638); during replay (WI 648) show the scrub position instead.
    let paused = if cam.is_playback() {
        format!(
            "\n« REPLAY {}/{} (R live · [ ] scrub)",
            cam.cursor() + 1,
            cam.len()
        )
    } else {
        crate::pause::paused_banner(&clock).to_string()
    };
    // Append the FPS number and, while a moon Test is still streaming its ground in, a loading
    // indicator (WI 777).
    let loading = moon.as_ref().is_some_and(|m| m.loading);
    let paused = format!(
        "{paused} · {:.0} fps{}",
        *fps,
        if loading { "\nLoading terrain…" } else { "" }
    );
    if let Ok(mut text) = hud.single_mut() {
        if let Some(rs) = &world.rover {
            let impact = rs
                .last_impact
                .as_ref()
                .map(|r| format!("\n{}", r.hud_line()))
                .unwrap_or_default();
            // No rover left (WI 629): show the wreck state, not drive stats.
            let Some(d) = &rs.driven else {
                let pieces = rs.debris.pieces.len();
                let (what, how) = if rs.shattered() {
                    ("CHASSIS FRACTURED", "Backspace → BUILD to rebuild")
                } else {
                    ("WRECKED", "Backspace starts again")
                };
                text.0 = format!(
                    "workshop · TEST ({scene_tag}){paused}\n{what} — {pieces} piece(s)\ndriving ended · {how}{impact}"
                );
                return;
            };
            let rover = &d.asm.rover;
            let speed = rover.body.velocity.length();
            let height = rover.height_above_terrain(&rs.ground);
            let live = rover.wheels.iter().filter(|w| !w.inert).count();
            let wheels = rover.wheels.len() + rs.lost.len();
            // What is left of a craft with vehicle parts, once any has come off (WI 3633).
            let on = d.craft.vehicle_parts.len();
            let parts = match rs.lattice.vehicle_parts.len() - on {
                0 => String::new(),
                off => format!("\nparts:  {on} on, {off} off"),
            };
            // Per-wheel component readout (WI 630): the lead wheel's grip, effective radius, slip, and
            // ride (sprung vs riding on the tire), so swapping a component shows a measurable change.
            let tires = rover
                .wheels
                .first()
                .map(|w| {
                    let ride = if w.rigid_suspension { "tire" } else { "sprung" };
                    format!(
                        "\ntire:   grip ×{:.2}  R {:.2} m  slip {:.1}/{:.1}  [{ride}]",
                        w.grip_scale, w.radius, w.slip_long, w.slip_lat,
                    )
                })
                .unwrap_or_default();
            text.0 = format!(
                "workshop · TEST ({scene_tag}){paused}\nspeed:  {speed:6.2} m/s\nheight: {height:6.2} m\nwheels: {live}/{wheels}{parts}{tires}\n{}:  {:3.0}%{impact}",
                d.asm.powertrain.label(),
                d.asm.powertrain.fraction() * 100.0,
            );
            return;
        }
        match world.state {
            CraftState::Intact => {
                let speed = world.body.velocity.length();
                let resting = speed < 0.1;
                let state = if resting { "RESTING" } else { "flying" };
                let sas = match world.craft.attitude.sas.mode {
                    SasMode::Off => "off",
                    SasMode::KillRotation => "kill-rot",
                    SasMode::Hold => "hold",
                    SasMode::Point(_) => "point",
                };
                text.0 = format!(
                    "workshop · TEST: {state}{paused}\nthrottle: {:3.0}%\naltitude: {:6.2} m\nv-speed:  {:+6.2} m/s\nspeed:    {:6.2} m/s\nSAS {sas}   warp {:.0}x",
                    world.throttle * 100.0,
                    world.altitude(),
                    world.body.velocity.y,
                    speed,
                    world.warp,
                );
            }
            CraftState::Fractured => {
                text.0 = format!(
                    "workshop · TEST: CRASHED — fractured into {} pieces{paused}\nBackspace to rebuild",
                    world.fragments.len()
                );
            }
        }
    }
}
