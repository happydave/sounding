//! The multiplayer net-adapter plugin (WI 857): connects the scenario scene to
//! a universe server and materializes remote vessels as **rails ghosts** —
//! and, since WI 1331 (M4a), as **live presences** inside an engagement.
//!
//! Core logic lives render-free in `sounding_netclient` (session lifecycle,
//! publish/fetch worker, ghost + presence stores, the push link — reused by
//! the WI 858 headless participant and the M4a adjudicator); this module owns
//! only the app seams: configuration, the event→record mapping, candidacy and
//! frame publishing, ghost/presence presentation, and the telemetry bridges.
//!
//! **Configuration (per instance, no recompile):** environment variables
//! `SOUNDING_SERVER` (base URL), `SOUNDING_INVITE` (invite token),
//! `SOUNDING_PLAYER` (display name). Any missing ⇒ the plugin is fully
//! dormant and every scene behaves exactly as single-player.
//!
//! **Event → record mapping (today's real state-worthy events):** scenario
//! spawn ⇒ a `SurfaceFix` record at the pad (`live: false`); Launch/Flight ⇒
//! the fix republished `live: true` (the record then deliberately goes stale —
//! no motion streaming through records, per design); Recovery ⇒ landed fix
//! (`live: false`) or a `Fate::Destroyed` tombstone (R2) at the impact point;
//! warp/pause change ⇒ **detach into a fresh subspace, then** the R1 anchor at
//! the new rate (WI 1202: divergence is detach — never a bare rate-change
//! anchor, which a shared subspace rejects `DetachFirst`); leaving an
//! engagement (by distance, demotion, or dissolve) ⇒ the fix republished at the
//! current position (WI 1331 — the design's natural state-worthy event, which
//! also refreshes the coarse position candidacy is judged from). A scenario
//! spawn opens a **fresh net session** (new session + vessel id): `elapsed`
//! restarts at zero per attempt, and a new attempt is genuinely a new subspace
//! (the plan-review coherence rule).
//!
//! **Engagement (WI 1331, design-m4):** while flying, the adapter reports
//! proximity candidacy — the live peers within `ENGAGE_RADIUS_M`, judged from
//! their presence if one exists, else their (stale, by design) rails position.
//! Once engaged it streams `MotionFrame`s at `FRAME_PERIOD_S` and renders each
//! engaged peer from its dead-reckoned presence (smoothed toward the target,
//! frozen past the staleness budget); a peer beyond the leave radius for the
//! grace period is left. `Engage`/`Disengage` over the bus set/clear the
//! explicit flag (the server's explicit policy needs it).
//!
//! **Ghosts are arithmetic, never physics**: the peer's real craft geometry
//! (its record's subgraph through the voxel skin), tinted translucent-teal,
//! positioned by `record.position_at(local time)` each frame — or by its
//! presence — no collision, no command targeting, no integration. Labels are
//! camera-projected UI text. Rails ghosts carry no attitude (records don't);
//! presences do.

use crate::debug_control::DebugCommand;
use crate::voxel_skin::{pbr_material_tinted, skin_submeshes, VoxelSkin};
use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use sounding_netclient::{NetConfig, PeerView, PresenceState, SyncCommand, SyncHandle, SyncStatus};
use sounding_sim::command::Command;
use sounding_sim::director::ScenarioFlight;
use sounding_sim::engagement::{
    MotionFrame, Verdict, ENGAGE_RADIUS_M, FRAME_PERIOD_S, LEAVE_FACTOR, LEAVE_GRACE_S,
    SMOOTH_TAU_S,
};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::session::{Outcome, Phase};
use sounding_sim::sim::SimClock;
use sounding_sim::telemetry::{
    EngagementMemberTelemetry, EngagementTelemetry, MemberDrift, PeerTelemetry, SubspaceTelemetry,
    VerdictTelemetry,
};
use sounding_sim::vessel::{mint_vessel_id, Fate, VesselRecord};
use std::sync::Mutex;

/// Ghost tint: an unmistakably-not-solid translucent teal.
const GHOST_TINT: Color = Color::srgba(0.45, 0.95, 0.9, 0.45);

/// Candidacy is re-evaluated at this cadence (seconds) while flying.
const CANDIDACY_EVAL_S: f64 = 0.5;
/// A non-empty candidacy is re-sent at least this often (seconds) — inside
/// the server's 5 s window.
const CANDIDACY_RESEND_S: f64 = 2.0;

/// Net configuration read from the environment at startup.
#[derive(Resource, Clone)]
struct NetSettings {
    server_url: String,
    invite_token: String,
    player: String,
}

/// The live adapter: the render-free sync worker + this attempt's identity.
/// (`SyncHandle` holds an mpsc `Sender`, which is `Send` but not `Sync`, so the
/// resource wraps it in a `Mutex` — locked only for brief sends/snapshots.)
#[derive(Resource)]
struct NetLink {
    handle: Mutex<SyncHandle>,
    /// This attempt's vessel id (a fresh instance per spawn, WI 855 semantics).
    vessel_id: String,
    /// Last session phase we published for (transition edge detection).
    last_phase: Phase,
    /// Last anchor state we reported (warp, paused).
    last_rate: f64,
    /// Last seen session id (WI 1203 reconnect rider: a change means the
    /// worker re-handshook — re-anchor at the *current* time, the
    /// participant's pattern, instead of the worker's stale replay).
    last_session: Option<String>,
    /// The last candidacy sent (WI 1331): the near set + when (app seconds).
    candidacy_near: Vec<String>,
    candidacy_sent: f64,
    candidacy_eval: f64,
    /// The explicit-engagement flag (bus `Engage`/`Disengage`).
    explicit: bool,
    /// When the last motion frame went out (app seconds).
    last_frame: f64,
    /// Since when every other member has been beyond the leave radius.
    far_since: Option<f64>,
    /// The last contact verdict seen this engagement (WI 1332; bus-reported).
    last_verdict: Option<VerdictTelemetry>,
    /// Verdicts already applied, `(engagement, seq)` — the dedupe key.
    seen_verdicts: Vec<(String, u64)>,
    /// An impact routed into the envelope and not yet settled: the session's
    /// terminal state from *before* it (so the survive/destroy answer is the
    /// change across the impact) and a frame countdown. `net_track` has no
    /// ordering constraint against the director's `apply_contact_impacts`, and
    /// a Bevy message written in frame N is read by a once-per-frame reader by
    /// the end of frame N+1 whichever way the two are ordered — so the record
    /// republish and the session read wait two frames, never sampling a body
    /// the director has not touched yet.
    pending_impact: Option<(bool, u8)>,
    /// The engagement we were last in (transition edge: leaving republishes).
    last_engagement: Option<String>,
}

/// Bus bridge: the peers block `publish_telemetry` attaches (WI 857), written
/// by the adapter each frame while connected.
#[derive(Resource, Default)]
pub struct NetPeers(pub Option<Vec<PeerTelemetry>>);

/// Bus bridge: the subspaces block (WI 1202) — the worker's latest registry
/// snapshot mapped to telemetry rows, absent while dormant/disconnected.
#[derive(Resource, Default)]
pub struct NetSubspaces(pub Option<Vec<SubspaceTelemetry>>);

/// Bus bridge: the engagement block (WI 1331) — the live-motion overlay's
/// data-side view, present while engaged.
#[derive(Resource, Default)]
pub struct NetEngagement(pub Option<EngagementTelemetry>);

/// The registry's session-id → player-name map (WI 1220): how a holding
/// session renders legibly on labels and the panel. Refreshed with the
/// registry snapshot each frame while connected.
#[derive(Resource, Default)]
pub struct NetSessionNames(pub Vec<(String, String)>);

/// The subspace panel's UI state (WI 1203): `F9` visibility + the last join
/// outcome line (success or the server's legible rejection).
#[derive(Resource, Default)]
pub struct SubspaceUi {
    pub visible: bool,
    pub notice: String,
}

/// Marker for the panel's text node.
#[derive(Component)]
struct NetSubspacePanel;

/// Marker + identity for a spawned ghost root (teardown tags the root only).
#[derive(Component)]
struct NetGhost {
    vessel_id: String,
    /// Stamp of the record the mesh was built from (rebuild on change).
    stamp: f64,
    /// The smoothed presence pose (WI 1331), while a presence drives the ghost.
    smoothed: Option<(Vec3, Quat)>,
}

/// A ghost's floating UI label (screen-projected).
#[derive(Component)]
struct NetGhostLabel {
    vessel_id: String,
}

pub struct NetPlugin;

impl Plugin for NetPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<NetPeers>();
        app.init_resource::<NetSubspaces>();
        app.init_resource::<NetEngagement>();
        app.init_resource::<NetSessionNames>();
        app.init_resource::<SubspaceUi>();
        let (server_url, invite_token, player) = match (
            std::env::var("SOUNDING_SERVER"),
            std::env::var("SOUNDING_INVITE"),
            std::env::var("SOUNDING_PLAYER"),
        ) {
            (Ok(s), Ok(i), Ok(p)) => (s, i, p),
            _ => return, // dormant: no resources beyond the empty bridge, no systems
        };
        info!("net: multiplayer adapter configured for {server_url} as {player}");
        app.insert_resource(NetSettings {
            server_url,
            invite_token,
            player,
        })
        .add_systems(
            Update,
            (
                net_start.run_if(resource_added::<ScenarioFlight>),
                net_track
                    .run_if(resource_exists::<NetLink>)
                    .run_if(resource_exists::<ScenarioFlight>),
                net_ghosts.run_if(resource_exists::<NetLink>),
                net_labels.run_if(resource_exists::<NetLink>),
                net_subspace_panel.run_if(resource_exists::<NetLink>),
            )
                .chain(),
        );
    }
}

/// Picks the join target the `J` key means (pure — WI 1203): the subspace
/// least ahead of us (smallest strictly-positive `ahead_s`) — the gentlest
/// forward jump. `None` when nothing is ahead (or rows are absent).
fn nearest_ahead(rows: &[SubspaceTelemetry]) -> Option<&SubspaceTelemetry> {
    rows.iter()
        .filter(|r| !r.ours)
        .filter_map(|r| r.ahead_s.map(|a| (a, r)))
        .filter(|(a, _)| *a > 0.0)
        .min_by(|(a, _), (b, _)| a.total_cmp(b))
        .map(|(_, r)| r)
}

/// The join gate (pure — WI 1203): joins are rails-scoped — a sub-stepped
/// active flight cannot jump its clock; a **held-on-pad** craft (the pad not
/// released — the session is already `Launch` phase while parked, per the
/// director's own spawn test) and a recovered one can (the resume-precedent
/// re-seed is pure bookkeeping there).
fn join_allowed(phase: Phase, pad_released: bool) -> bool {
    !pad_released || matches!(phase, Phase::Recovery)
}

/// The live gate (pure — WI 1331): a craft engages only while flying — the
/// pad released and the session in Launch/Flight (Recovery is rails again).
fn own_live(phase: Phase, pad_released: bool) -> bool {
    pad_released && matches!(phase, Phase::Launch | Phase::Flight)
}

/// Renders a holding session legibly (pure — WI 1220): the player name from
/// the registry map, a short session id when unmapped, "unheld" when none.
fn holder_display(authority: Option<&str>, names: &[(String, String)]) -> String {
    match authority {
        None => "unheld".to_string(),
        Some(sess) => names
            .iter()
            .find(|(id, _)| id == sess)
            .map(|(_, player)| player.clone())
            .unwrap_or_else(|| format!("session {}", &sess[..8.min(sess.len())])),
    }
}

/// The ghost label's hand-off suffix (pure — WI 1220): "held by <player>"
/// only when the holder is someone other than the vessel's owner (the
/// interesting case); quiet otherwise.
fn label_holder_suffix(
    owner: &str,
    authority: Option<&str>,
    names: &[(String, String)],
) -> Option<String> {
    let sess = authority?;
    let display = holder_display(Some(sess), names);
    (display != owner).then(|| format!("held by {display}"))
}

/// The panel's vessels section rows (pure — WI 1220): one line per visible
/// ghost — name, owner, holder.
fn vessel_lines(peers: &[PeerTelemetry], names: &[(String, String)]) -> Vec<String> {
    peers
        .iter()
        .map(|p| {
            format!(
                "  {} · {} · {}",
                p.name,
                p.player,
                holder_display(p.authority.as_deref(), names)
            )
        })
        .collect()
}

/// A subspace row's member labels (pure — WI 1331): the player name, with the
/// drift suffix when the server measured one (`bob(+3.1s)` = 3.1 s behind).
fn member_labels(row: &SubspaceTelemetry) -> Vec<String> {
    match &row.member_drift {
        Some(drifts) if drifts.len() == row.members.len() => drifts
            .iter()
            .map(|d| match d.drift_s {
                Some(x) if x.abs() >= 0.05 => format!("{}({x:+.1}s)", d.player),
                _ => d.player.clone(),
            })
            .collect(),
        _ => row.members.clone(),
    }
}

/// Bounded dedupe memory for applied verdicts.
const SEEN_VERDICTS: usize = 64;

/// Accepts a verdict once per `(engagement, seq)` (pure — WI 1332): `None`
/// when already seen; otherwise `Some(outcome)` where the outcome is the one
/// addressed to `own_vessel` (absent when the verdict concerns other members —
/// still recorded, nothing applied).
fn accept_verdict<'v>(
    seen: &mut Vec<(String, u64)>,
    verdict: &'v Verdict,
    own_vessel: &str,
) -> Option<Option<&'v sounding_sim::engagement::VesselOutcome>> {
    let key = (verdict.engagement_id.clone(), verdict.seq);
    if seen.contains(&key) {
        return None;
    }
    if seen.len() >= SEEN_VERDICTS {
        seen.remove(0);
    }
    seen.push(key);
    Some(verdict.outcome_for(own_vessel))
}

/// The panel's engagement section (pure — WI 1331): one line per member with
/// its presence state, plus the drift and last-event lines.
fn engagement_lines(e: &EngagementTelemetry, own_vessel: &str) -> Vec<String> {
    let mut out = vec![format!(
        "  {} · {} vessels · adjudicated",
        &e.engagement_id[..8.min(e.engagement_id.len())],
        e.members.len()
    )];
    for m in &e.members {
        // A client never holds a presence for its own craft: say so.
        let state = if m.vessel_id == own_vessel {
            "you".to_string()
        } else {
            match (m.presence, m.stale_s) {
                (true, Some(s)) if s > sounding_sim::engagement::PRESENCE_FREEZE_S => {
                    format!("frozen t+{s:.0}s")
                }
                (true, _) => "live".to_string(),
                (false, _) => "no feed".to_string(),
            }
        };
        out.push(format!("    {} · {state}", m.player));
    }
    if let Some(d) = e.drift_s {
        out.push(format!("  drift {d:+.1}s"));
    }
    if let Some(ev) = &e.last_event {
        out.push(format!("  {ev}"));
    }
    out
}

/// The panel body (pure — WI 1203; WI 1220 adds the vessels section): one row
/// per subspace, one per visible vessel, + the outcome line. The pre-1331
/// signature, kept for the WI 1203/1220 tests; production renders through
/// [`panel_text_full`].
#[cfg(test)]
fn panel_text(rows: Option<&Vec<SubspaceTelemetry>>, vessels: &[String], notice: &str) -> String {
    panel_text_full(rows, vessels, &[], notice)
}

/// The full panel body (WI 1331 adds the engagement section).
fn panel_text_full(
    rows: Option<&Vec<SubspaceTelemetry>>,
    vessels: &[String],
    engagement: &[String],
    notice: &str,
) -> String {
    let mut s = String::from("SUBSPACES (F9)\n");
    match rows {
        None => s.push_str("  (not connected)\n"),
        Some(rows) if rows.is_empty() => s.push_str("  (none)\n"),
        Some(rows) => {
            for r in rows {
                let time = r
                    .universe_time
                    .map(|t| format!("t={t:.0}s"))
                    .unwrap_or_else(|| "t=?".into());
                let rate = r
                    .rate
                    .map(|x| format!("{x:.0}x"))
                    .unwrap_or_else(|| "-".into());
                let ahead = r
                    .ahead_s
                    .map(|a| format!("{a:+.0}s"))
                    .unwrap_or_else(|| "".into());
                let ours = if r.ours { "  << OURS" } else { "" };
                let engaged = if r.engagement_id.is_some() {
                    "  *engaged*"
                } else {
                    ""
                };
                s.push_str(&format!(
                    "  {}  {time}  {rate}  {ahead}  [{}]{ours}{engaged}\n",
                    &r.subspace_id[..8.min(r.subspace_id.len())],
                    member_labels(r).join(", "),
                ));
            }
        }
    }
    if !vessels.is_empty() {
        s.push_str("VESSELS\n");
        for line in vessels {
            s.push_str(line);
            s.push('\n');
        }
    }
    if !engagement.is_empty() {
        s.push_str("ENGAGEMENT\n");
        for line in engagement {
            s.push_str(line);
            s.push('\n');
        }
    }
    if !notice.is_empty() {
        s.push_str(&format!("  {notice}\n"));
    }
    s.push_str("  J join nearest-ahead . F9 close");
    s
}

/// Maps the worker's registry snapshot to telemetry rows (pure — WI 1202):
/// `ahead_s` = derived time − local time at the fetch instant; `ours` by the
/// worker's own subspace id. WI 1331 adds per-member drift + the engagement.
fn subspace_rows(
    registry: &sounding_netclient::RegistryView,
    own: Option<&str>,
    local_time: f64,
) -> Vec<SubspaceTelemetry> {
    registry
        .subspaces
        .iter()
        .map(|sub| SubspaceTelemetry {
            subspace_id: sub.id.clone(),
            universe_time: sub.universe_time,
            rate: sub.rate,
            ahead_s: sub.universe_time.map(|t| t - local_time),
            members: sub.members.iter().map(|m| m.player.clone()).collect(),
            ours: own == Some(sub.id.as_str()),
            member_drift: Some(
                sub.members
                    .iter()
                    .map(|m| MemberDrift {
                        player: m.player.clone(),
                        drift_s: m.drift_s,
                    })
                    .collect(),
            ),
            engagement_id: sub.engagement_id.clone(),
        })
        .collect()
}

/// The canonical content-identity string for the loaded scenario: id + name.
/// (Pack ids/versions are not carried on `ScenarioFlight`; enriching this to
/// the full pack list is a recorded follow-up — the handshake treats it as an
/// opaque equality token either way.)
fn content_identity(flight: &ScenarioFlight) -> String {
    format!("scenario:{}:{}", flight.id, flight.name)
}

/// Assembles a record from the primitive flight parts (pure — the unit-tested
/// B3 mapping; `assemble_record` adapts the live resource onto it).
#[allow(clippy::too_many_arguments)]
fn assemble_record_parts(
    scenario_id: &str,
    scenario_name: &str,
    position: DVec3,
    voxels: &sounding_sim::voxel::VoxelCraft,
    elapsed: f64,
    vessel_id: &str,
    player: &str,
    live: bool,
    fate: Option<Fate>,
) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, position);
    let mut structure = CraftSubgraph::new(scenario_id, scenario_name, position, voxels.clone());
    structure.vessel_id = Some(vessel_id.to_string());
    let mut record = VesselRecord::from_surface(
        vessel_id,
        scenario_name,
        player,
        elapsed,
        position,
        structure,
    );
    record.live = live;
    record.fate = fate;
    record
}

/// Assembles this attempt's record from the live flight state.
fn assemble_record(
    flight: &ScenarioFlight,
    vessel_id: &str,
    player: &str,
    live: bool,
    fate: Option<Fate>,
) -> VesselRecord {
    assemble_record_parts(
        &flight.id,
        &flight.name,
        flight.body.position,
        &flight.craft.voxels,
        flight.elapsed,
        vessel_id,
        player,
        live,
        fate,
    )
}

/// Assembles a motion frame from the primitive body parts (pure — WI 1331):
/// kinematic state stamped with the flight's elapsed (subspace) time in the
/// central-body frame; attitude as `[x, y, z, w]`.
fn assemble_frame_parts(
    vessel_id: &str,
    elapsed: f64,
    position: DVec3,
    velocity: DVec3,
    orientation: DQuat,
    angular_velocity: DVec3,
) -> MotionFrame {
    MotionFrame {
        vessel_id: vessel_id.to_string(),
        stamp: elapsed,
        frame: FrameId::CENTRAL_BODY,
        position: position.to_array(),
        velocity: velocity.to_array(),
        attitude: orientation.to_array(),
        angular_velocity: angular_velocity.to_array(),
        controlled: true,
    }
}

/// Assembles this attempt's motion frame from the live flight state.
fn assemble_frame(flight: &ScenarioFlight, vessel_id: &str) -> MotionFrame {
    assemble_frame_parts(
        vessel_id,
        flight.elapsed,
        flight.body.position,
        flight.body.velocity,
        flight.body.orientation,
        flight.body.angular_velocity(),
    )
}

/// The proximity candidacy (pure — WI 1331): the live peers within the
/// engagement radius of `own`, judged from `(vessel id, live, position)` —
/// the presence position when one exists, else the rails position (stale by
/// design for a flying peer).
fn candidates(own: DVec3, peers: &[(String, bool, DVec3)]) -> Vec<String> {
    let mut near: Vec<String> = peers
        .iter()
        .filter(|(_, live, pos)| *live && (*pos - own).length() < ENGAGE_RADIUS_M)
        .map(|(id, _, _)| id.clone())
        .collect();
    near.sort();
    near
}

/// The leave-by-distance predicate (pure — WI 1331): true when at least one
/// other member has a known (presence) distance and every known one is beyond
/// `LEAVE_FACTOR × ENGAGE_RADIUS_M`. Members without a presence are not "far"
/// — they are unknown, and the adjudicator's feed rules cover them.
fn all_others_far(distances: &[Option<f64>]) -> bool {
    let known: Vec<f64> = distances.iter().flatten().copied().collect();
    !known.is_empty() && known.iter().all(|d| *d > LEAVE_FACTOR * ENGAGE_RADIUS_M)
}

/// A scenario spawn: open a fresh session (or start the worker) and publish
/// the parked craft. Runs on every `ScenarioFlight` insertion — a new attempt
/// is a new subspace + a new vessel instance.
fn net_start(
    mut commands: Commands,
    settings: Res<NetSettings>,
    flight: Res<ScenarioFlight>,
    clock: Res<SimClock>,
    link: Option<ResMut<NetLink>>,
) {
    let vessel_id = mint_vessel_id();
    let rate = if clock.paused { 0.0 } else { clock.warp };
    let record = assemble_record(&flight, &vessel_id, &settings.player, false, None);

    match link {
        Some(mut link) => {
            // A later attempt: fresh session, fresh vessel; ghosts persist.
            let handle = link.handle.lock().expect("net worker");
            handle.send(SyncCommand::NewSession);
            handle
                .shared
                .lock()
                .expect("net shared")
                .ghosts
                .mark_own(&vessel_id);
            handle.send(SyncCommand::Anchor {
                universe_time: flight.elapsed,
                rate,
            });
            handle.send(SyncCommand::Publish(Box::new(record)));
            drop(handle);
            link.vessel_id = vessel_id;
            link.last_phase = flight.session.phase;
            link.last_rate = rate;
            link.candidacy_near.clear();
            link.explicit = false;
            link.far_since = None;
            link.last_engagement = None;
        }
        None => {
            let config = NetConfig::new(
                &settings.server_url,
                &settings.invite_token,
                &settings.player,
                content_identity(&flight),
            );
            let handle = SyncHandle::start(config);
            handle
                .shared
                .lock()
                .expect("net shared")
                .ghosts
                .mark_own(&vessel_id);
            handle.send(SyncCommand::Anchor {
                universe_time: flight.elapsed,
                rate,
            });
            handle.send(SyncCommand::Publish(Box::new(record)));
            commands.insert_resource(NetLink {
                handle: Mutex::new(handle),
                vessel_id,
                last_phase: flight.session.phase,
                last_rate: rate,
                last_session: None,
                candidacy_near: Vec::new(),
                candidacy_sent: -1.0e9,
                candidacy_eval: -1.0e9,
                explicit: false,
                last_frame: -1.0e9,
                far_since: None,
                last_verdict: None,
                seen_verdicts: Vec::new(),
                pending_impact: None,
                last_engagement: None,
            });
        }
    }
}

/// Per-frame tracking: local time + ghost advancement, phase-transition
/// publishes, warp/pause anchor reports, the engagement flows (WI 1331), and
/// the telemetry bridges.
#[allow(clippy::too_many_arguments)] // a Bevy system's parameter list (the bus.rs precedent)
fn net_track(
    mut link: ResMut<NetLink>,
    mut flight: ResMut<ScenarioFlight>,
    clock: Res<SimClock>,
    time: Res<Time>,
    settings: Res<NetSettings>,
    mut peers: ResMut<NetPeers>,
    mut subspaces: ResMut<NetSubspaces>,
    mut engagement_out: ResMut<NetEngagement>,
    mut names: ResMut<NetSessionNames>,
    mut ui: ResMut<SubspaceUi>,
    keys: Res<ButtonInput<KeyCode>>,
    mut debug: MessageReader<DebugCommand>,
    mut sim_commands: MessageWriter<Command>,
) {
    let t = flight.elapsed;
    let app_now = time.elapsed_secs_f64();
    let link = &mut *link;
    let handle = link.handle.lock().expect("net worker");

    // Local (subspace) time + materialization advance, every frame; take any
    // pending join outcome (single-consumer) and note the session for the
    // reconnect rider.
    let (
        views,
        connected,
        subspace_rows_now,
        join_result,
        lock_result,
        session_names,
        session_now,
        engagement,
        presences,
        drift_s,
        last_event,
        verdicts,
    ) = {
        let mut shared = handle.shared.lock().expect("net shared");
        shared.local_time = t;
        shared.ghosts.advance(t);
        let verdicts = std::mem::take(&mut shared.verdicts);
        let rows = shared
            .registry
            .as_ref()
            .map(|reg| subspace_rows(reg, shared.subspace_id.as_deref(), t));
        let session_names: Vec<(String, String)> = shared
            .registry
            .as_ref()
            .map(|reg| {
                reg.sessions
                    .iter()
                    .map(|s| (s.id.clone(), s.player.clone()))
                    .collect()
            })
            .unwrap_or_default();
        let session_now = match &shared.status {
            SyncStatus::Connected { session_id } => Some(session_id.clone()),
            _ => None,
        };
        (
            shared.ghosts.visible(t),
            matches!(shared.status, SyncStatus::Connected { .. }),
            rows,
            shared.join_result.take(),
            shared.lock_result.take(),
            session_names,
            session_now,
            shared.engagement.clone(),
            shared.presences.all_at(t),
            shared.drift_s,
            shared.last_event.clone(),
            verdicts,
        )
    };
    names.0 = session_names;

    // Reconnect rider (WI 1203 B5): a changed session id means the worker
    // re-handshook and replayed a possibly-stale anchor — re-anchor at the
    // *current* time (the participant's pattern; always forward-legal in the
    // fresh singleton subspace).
    if session_now.is_some() && session_now != link.last_session {
        let rate = if clock.paused { 0.0 } else { clock.warp };
        handle.send(SyncCommand::Anchor {
            universe_time: t,
            rate,
        });
        link.last_session = session_now;
    }

    // The join affordances (WI 1203 B3): the bus command names a subspace;
    // the J key means the nearest-ahead one. Rails-scoped.
    let mut requested: Option<String> = None;
    let mut explicit_request = false;
    for cmd in debug.read() {
        match cmd {
            DebugCommand::JoinSubspace { subspace_id } => {
                requested = Some(subspace_id.clone());
            }
            // The hand-off ops (WI 1220): fire-and-report — the worker runs
            // the wire call; the outcome lands in `lock_result` next frames.
            DebugCommand::ClaimVessel { vessel_id } => {
                ui.notice = format!("claim: requested {vessel_id}…");
                handle.send(SyncCommand::Claim {
                    vessel_id: vessel_id.clone(),
                });
            }
            DebugCommand::ReleaseVessel { vessel_id } => {
                ui.notice = format!("release: requested {vessel_id}…");
                handle.send(SyncCommand::Release {
                    vessel_id: vessel_id.clone(),
                });
            }
            DebugCommand::TransferVessel {
                vessel_id,
                to_session,
            } => {
                ui.notice = format!("transfer: requested {vessel_id} → {to_session}…");
                handle.send(SyncCommand::Transfer {
                    vessel_id: vessel_id.clone(),
                    to_session: to_session.clone(),
                });
            }
            // The engagement flags (WI 1331).
            DebugCommand::Engage {} => {
                link.explicit = true;
                explicit_request = true;
                ui.notice = "engage: explicit candidacy on".into();
            }
            DebugCommand::Disengage {} => {
                link.explicit = false;
                ui.notice = "disengage: leaving".into();
                handle.send(SyncCommand::LeaveEngagement);
            }
            _ => {}
        }
    }
    if keys.just_pressed(KeyCode::KeyJ) {
        match subspace_rows_now.as_deref().and_then(nearest_ahead) {
            Some(target) => requested = Some(target.subspace_id.clone()),
            None => ui.notice = "join: nothing ahead of us".into(),
        }
    }
    if keys.just_pressed(KeyCode::F9) {
        ui.visible = !ui.visible;
    }
    if let Some(target) = requested {
        if join_allowed(flight.session.phase, flight.pad.released) {
            ui.notice = format!("join: requested {}…", &target[..8.min(target.len())]);
            handle.send(SyncCommand::Join {
                subspace_id: target,
            });
        } else {
            ui.notice = "join: refused locally — land or stay parked (active flight)".into();
        }
    }

    // Apply a join outcome (WI 1203): jump the clock (the resume-precedent
    // re-seed), adopt the target's rate through the command envelope, and
    // update `last_rate` directly so the join-induced rate change does not
    // trigger the 1202 divergence detach.
    match join_result {
        Some(Ok(info)) => {
            let jumped = flight.sync_forward(info.universe_time);
            let t_now = flight.elapsed;
            if info.rate == 0.0 {
                sim_commands.write(Command::SetPaused(true));
            } else {
                if clock.paused {
                    sim_commands.write(Command::SetPaused(false));
                }
                sim_commands.write(Command::SetWarp(info.rate));
            }
            link.last_rate = info.rate;
            handle.send(SyncCommand::Anchor {
                universe_time: t_now,
                rate: info.rate,
            });
            ui.notice = match jumped {
                Some(d) => format!(
                    "joined {} — jumped +{d:.0}s to t={t_now:.0}s @ {:.0}x",
                    &info.subspace_id[..8.min(info.subspace_id.len())],
                    info.rate
                ),
                None => format!(
                    "joined {} (already at its time) @ {:.0}x",
                    &info.subspace_id[..8.min(info.subspace_id.len())],
                    info.rate
                ),
            };
        }
        Some(Err(message)) => {
            ui.notice = format!("join refused: {message}");
        }
        None => {}
    }

    // A lock-op outcome (WI 1220): success and rejection are both one legible
    // notice line (the server's message rides through verbatim on rejection).
    match lock_result {
        Some(Ok(done)) => ui.notice = done,
        Some(Err(message)) => ui.notice = format!("lock op refused: {message}"),
        None => {}
    }

    // Phase transitions → state-worthy publishes (the B3 mapping).
    let phase = flight.session.phase;
    if phase != link.last_phase {
        let record = match (phase, flight.session.outcome) {
            (Phase::Launch | Phase::Flight, _) => Some(assemble_record(
                &flight,
                &link.vessel_id,
                &settings.player,
                true,
                None,
            )),
            (Phase::Recovery, Outcome::Crashed) => Some(assemble_record(
                &flight,
                &link.vessel_id,
                &settings.player,
                false,
                Some(Fate::Destroyed),
            )),
            (Phase::Recovery, _) => Some(assemble_record(
                &flight,
                &link.vessel_id,
                &settings.player,
                false,
                None,
            )),
            (Phase::Build, _) => None, // handled by net_start
        };
        if let Some(record) = record {
            handle.send(SyncCommand::Publish(Box::new(record)));
        }
        link.last_phase = phase;
    }

    // Warp/pause changes are time-stream divergence (WI 1202): detach into a
    // fresh subspace, *then* anchor the new rate — never a bare rate-change
    // anchor (which a shared subspace would reject `DetachFirst`).
    let rate = if clock.paused { 0.0 } else { clock.warp };
    if rate != link.last_rate {
        handle.send(SyncCommand::Detach);
        handle.send(SyncCommand::Anchor {
            universe_time: t,
            rate,
        });
        link.last_rate = rate;
    }

    // ----- The engagement flows (WI 1331) ---------------------------------
    let live = own_live(phase, flight.pad.released);
    let own_pos = flight.body.position;

    // Candidacy: the live peers within the envelope, from their presence when
    // one exists, else their rails position. Re-evaluated on a cadence;
    // re-sent when the set changes, on an explicit request, or every
    // CANDIDACY_RESEND_S while non-empty (inside the server's window).
    if live && (app_now - link.candidacy_eval >= CANDIDACY_EVAL_S || explicit_request) {
        link.candidacy_eval = app_now;
        let peer_positions: Vec<(String, bool, DVec3)> = views
            .iter()
            .map(|v| {
                let id = v.record.vessel_id.clone();
                match presences.iter().find(|(pid, _)| *pid == id) {
                    Some((_, state)) => (id, true, state.position),
                    None => (id, v.record.live, v.record.position_at(t).pos),
                }
            })
            .collect();
        let near = candidates(own_pos, &peer_positions);
        let changed = near != link.candidacy_near;
        let due = !near.is_empty() && app_now - link.candidacy_sent >= CANDIDACY_RESEND_S;
        if changed || due || (explicit_request && !near.is_empty()) {
            if !near.is_empty() {
                handle.send(SyncCommand::Candidate {
                    vessel_id: link.vessel_id.clone(),
                    near: near.clone(),
                    explicit: link.explicit,
                });
                link.candidacy_sent = app_now;
            }
            link.candidacy_near = near;
        }
    }

    // Frames: while engaged and flying, the kinematic state at FRAME_PERIOD_S.
    let engaged_id = engagement.as_ref().map(|e| e.id.clone());
    if engaged_id.is_some() && live && app_now - link.last_frame >= FRAME_PERIOD_S {
        link.last_frame = app_now;
        handle.send(SyncCommand::Frame(Box::new(assemble_frame(
            &flight,
            &link.vessel_id,
        ))));
    }

    // Leave by distance: every other member beyond the leave radius for the
    // grace period.
    if let Some(e) = &engagement {
        let distances: Vec<Option<f64>> = e
            .members
            .iter()
            .filter(|m| m.vessel_id != link.vessel_id)
            .map(|m| {
                presences
                    .iter()
                    .find(|(pid, _)| *pid == m.vessel_id)
                    .map(|(_, s)| (s.position - own_pos).length())
            })
            .collect();
        if all_others_far(&distances) {
            let since = *link.far_since.get_or_insert(app_now);
            if app_now - since >= LEAVE_GRACE_S {
                handle.send(SyncCommand::LeaveEngagement);
                ui.notice = "engagement: left — out of range".into();
                link.far_since = None;
            }
        } else {
            link.far_since = None;
        }
    } else {
        link.far_since = None;
    }

    // Leaving (by distance, demotion, or dissolve) republishes the record at
    // the current position — the design's natural state-worthy event, and the
    // coarse position candidacy is judged from thereafter.
    if link.last_engagement.is_some() && engaged_id.is_none() {
        handle.send(SyncCommand::Publish(Box::new(assemble_record(
            &flight,
            &link.vessel_id,
            &settings.player,
            live,
            None,
        ))));
        if let Some(ev) = &last_event {
            ui.notice = format!("engagement: {ev}");
        }
    } else if link.last_engagement.is_none() && engaged_id.is_some() {
        ui.notice = "engagement: formed — live motion on".into();
        link.last_verdict = None;
        link.seen_verdicts.clear();
    }
    link.last_engagement = engaged_id.clone();

    // Contact verdicts (WI 1332): the outcome addressed to this craft goes
    // into the command envelope — the director's arm applies it and the
    // breakage stress proxy judges survival; once it has settled, the record
    // is republished (the durable trace; a destroyed craft's tombstone follows
    // from the session mapping). Never a direct body mutation from here.
    if let Some((was_terminal, settle)) = link.pending_impact {
        if settle > 0 {
            link.pending_impact = Some((was_terminal, settle - 1));
        } else {
            link.pending_impact = None;
            // The survive/destroy answer is the director's, read off the
            // session it decided — not a second run of the stress proxy here,
            // which would judge the pre-impulse body and could disagree.
            let destroyed = !was_terminal && flight.session.is_terminal();
            if let Some(v) = &mut link.last_verdict {
                v.destroyed = Some(destroyed);
            }
            if destroyed {
                // The phase-transition mapping above has already published the
                // `Fate::Destroyed` tombstone for this crash — the durable
                // trace. Republishing here would be a publish against a
                // tombstoned vessel, which the server rejects.
                ui.notice = "impact: craft destroyed".into();
            } else {
                handle.send(SyncCommand::Publish(Box::new(assemble_record(
                    &flight,
                    &link.vessel_id,
                    &settings.player,
                    live,
                    None,
                ))));
            }
        }
    }
    for verdict in verdicts {
        if Some(&verdict.engagement_id) != engaged_id.as_ref() {
            continue;
        }
        let Some(applied) = accept_verdict(&mut link.seen_verdicts, &verdict, &link.vessel_id)
        else {
            continue;
        };
        if let Some(outcome) = applied {
            let delta_v = DVec3::from_array(outcome.delta_v);
            sim_commands.write(Command::ContactImpact {
                delta_v,
                angular_impulse: DVec3::from_array(outcome.angular_impulse),
                contact_force: DVec3::from_array(outcome.contact_force),
            });
            // The director applies it within the next frame either way it is
            // ordered against this system; the republish and the session read
            // wait that out (one tick down, then act).
            link.pending_impact = Some((flight.session.is_terminal(), 1));
            ui.notice = format!("impact #{}: Δv {:.1} m/s", verdict.seq, delta_v.length());
        }
        link.last_verdict = Some(VerdictTelemetry {
            seq: verdict.seq,
            universe_time: verdict.universe_time,
            impulse: verdict.impulse,
            vessels: verdict
                .outcomes
                .iter()
                .map(|o| o.vessel_id.clone())
                .collect(),
            applied_to_us: applied.is_some(),
            delta_v_mps: applied.map(|o| DVec3::from_array(o.delta_v).length()),
            // Filled on the next frame, once the director has decided.
            destroyed: None,
        });
    }
    drop(handle);

    // The subspaces bridge (WI 1202; absent while disconnected/unfetched).
    subspaces.0 = if connected { subspace_rows_now } else { None };

    // The engagement bridge (WI 1331; present while engaged).
    engagement_out.0 = engagement.as_ref().map(|e| EngagementTelemetry {
        engagement_id: e.id.clone(),
        subspace_id: e.subspace_id.clone(),
        adjudicator_present: !e.adjudicator.is_empty(),
        members: e
            .members
            .iter()
            .map(|m| {
                let presence = presences.iter().find(|(pid, _)| *pid == m.vessel_id);
                EngagementMemberTelemetry {
                    vessel_id: m.vessel_id.clone(),
                    player: m.player.clone(),
                    presence: presence.is_some(),
                    stale_s: presence.map(|(_, s)| s.stale),
                    position: presence.map(|(_, s)| s.position.to_array()),
                }
            })
            .collect(),
        drift_s,
        last_event: last_event.clone(),
        last_verdict: link.last_verdict.clone(),
    });

    // The peers bridge (data-side ghosts; absent while disconnected).
    peers.0 = connected.then(|| {
        views
            .iter()
            .map(|p| PeerTelemetry {
                vessel_id: p.record.vessel_id.clone(),
                name: p.record.name.clone(),
                player: p.record.owner.clone(),
                live: p.record.live,
                stamp: p.record.stamp,
                stale: p.stale,
                authority: p.record.authority.clone(),
            })
            .collect()
    });
}

/// The ghost's render-frame translation (the scene's pad-local mapping: world
/// minus the surface radius on +Y), at local time `t` — arithmetic only.
fn ghost_translation(view: &PeerView, t: f64, surface_radius: f64) -> Vec3 {
    world_to_render(view.record.position_at(t).pos, surface_radius)
}

/// World (central-body frame, metres) → the scene's render frame.
fn world_to_render(world: DVec3, surface_radius: f64) -> Vec3 {
    let local = world - DVec3::new(0.0, surface_radius, 0.0);
    Vec3::new(local.x as f32, local.y as f32, local.z as f32)
}

/// The presence-driven ghost pose (pure — WI 1331): the dead-reckoned target
/// in the render frame, smoothed toward from the previous pose with
/// `1 − exp(−dt/τ)` (the first pose snaps).
fn smoothed_pose(
    previous: Option<(Vec3, Quat)>,
    state: &PresenceState,
    surface_radius: f64,
    dt: f32,
) -> (Vec3, Quat) {
    let target_pos = world_to_render(state.position, surface_radius);
    let target_rot = state.attitude.as_quat();
    match previous {
        None => (target_pos, target_rot),
        Some((p, r)) => {
            let alpha = 1.0 - (-dt / SMOOTH_TAU_S as f32).exp();
            (p.lerp(target_pos, alpha), r.slerp(target_rot, alpha))
        }
    }
}

/// Spawns/updates/despawns ghost roots to mirror the visible peer set. A peer
/// with a presence (WI 1331) is posed from it — dead-reckoned + smoothed,
/// frozen past the staleness budget — else from its rails record.
#[allow(clippy::too_many_arguments)] // a Bevy system's parameter list (the bus.rs precedent)
fn net_ghosts(
    mut commands: Commands,
    link: Res<NetLink>,
    flight: Option<Res<ScenarioFlight>>,
    time: Res<Time>,
    mut ghosts: Query<(Entity, &mut NetGhost, &mut Transform)>,
    labels: Query<(Entity, &NetGhostLabel)>,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(flight) = flight else { return };
    let t = flight.elapsed;
    let surface_radius = flight.params.surface_radius;
    let (views, presences) = {
        let handle = link.handle.lock().expect("net worker");
        let shared = handle.shared.lock().expect("net shared");
        (shared.ghosts.visible(t), shared.presences.all_at(t))
    };
    let dt = time.delta_secs();

    // Update or despawn existing ghosts (stamp change ⇒ rebuild mesh).
    let mut alive: std::collections::HashSet<String> = std::collections::HashSet::new();
    for (entity, mut ghost, mut transform) in &mut ghosts {
        match views.iter().find(|v| v.record.vessel_id == ghost.vessel_id) {
            Some(view) if view.record.stamp == ghost.stamp => {
                match presences.iter().find(|(id, _)| *id == ghost.vessel_id) {
                    Some((_, state)) => {
                        let pose = smoothed_pose(ghost.smoothed, state, surface_radius, dt);
                        ghost.smoothed = Some(pose);
                        transform.translation = pose.0;
                        transform.rotation = pose.1;
                    }
                    None => {
                        ghost.smoothed = None;
                        transform.translation = ghost_translation(view, t, surface_radius);
                        transform.rotation = Quat::IDENTITY;
                    }
                }
                alive.insert(ghost.vessel_id.clone());
            }
            Some(view) => {
                // The shown record changed: rebuild by respawn (rare — a
                // state-worthy event on the peer's side).
                ghost.stamp = view.record.stamp;
                alive.insert(ghost.vessel_id.clone());
                commands.entity(entity).despawn();
                spawn_ghost(
                    &mut commands,
                    view,
                    t,
                    surface_radius,
                    &asset_server,
                    &mut meshes,
                    &mut materials,
                );
            }
            None => {
                commands.entity(entity).despawn();
                if let Some((label_entity, _)) =
                    labels.iter().find(|(_, l)| l.vessel_id == ghost.vessel_id)
                {
                    commands.entity(label_entity).despawn();
                }
            }
        }
    }

    // Spawn new ghosts (+ their labels).
    for view in views
        .iter()
        .filter(|v| !alive.contains(&v.record.vessel_id))
    {
        spawn_ghost(
            &mut commands,
            view,
            t,
            surface_radius,
            &asset_server,
            &mut meshes,
            &mut materials,
        );
        if !labels
            .iter()
            .any(|(_, l)| l.vessel_id == view.record.vessel_id)
        {
            commands.spawn((
                Text::new(String::new()),
                TextFont {
                    font_size: 13.0,
                    ..default()
                },
                TextColor(GHOST_TINT),
                Node {
                    position_type: PositionType::Absolute,
                    ..default()
                },
                NetGhostLabel {
                    vessel_id: view.record.vessel_id.clone(),
                },
            ));
        }
    }
}

/// Spawns one ghost root: the peer's real geometry, tinted, at its rails
/// position. No collision, no physics, no command targeting — a marker + a
/// transform + meshes, nothing else.
fn spawn_ghost(
    commands: &mut Commands,
    view: &PeerView,
    t: f64,
    surface_radius: f64,
    asset_server: &AssetServer,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let craft = &view.record.structure.craft;
    let translation = ghost_translation(view, t, surface_radius);
    let root = commands
        .spawn((
            NetGhost {
                vessel_id: view.record.vessel_id.clone(),
                stamp: view.record.stamp,
                smoothed: None,
            },
            Transform::from_translation(translation),
            Visibility::default(),
        ))
        .id();
    for (material, mesh) in skin_submeshes(craft, VoxelSkin::Hull) {
        let handle = meshes.add(mesh);
        let mat = pbr_material_tinted(material, GHOST_TINT, asset_server, materials);
        let child = commands
            .spawn((Mesh3d(handle), MeshMaterial3d(mat), Transform::IDENTITY))
            .id();
        commands.entity(root).add_child(child);
    }
}

/// The label's presence suffix (pure — WI 1331): `engaged` while live,
/// `engaged (frozen t+Ns)` past the staleness budget.
fn label_presence_suffix(state: Option<&PresenceState>) -> Option<String> {
    let s = state?;
    Some(if s.frozen {
        format!("engaged (frozen t+{:.0}s)", s.stale)
    } else {
        "engaged".to_string()
    })
}

/// Projects each ghost's label to its screen position + refreshes its text
/// (name · player · live/parked · staleness · holder · presence).
fn net_labels(
    link: Res<NetLink>,
    names: Res<NetSessionNames>,
    flight: Option<Res<ScenarioFlight>>,
    camera: Query<(&Camera, &GlobalTransform), With<Camera3d>>,
    ghosts: Query<(&NetGhost, &GlobalTransform)>,
    mut labels: Query<(&NetGhostLabel, &mut Node, &mut Text, &mut Visibility)>,
) {
    let Some(flight) = flight else { return };
    let Ok((camera, cam_transform)) = camera.single() else {
        return;
    };
    let t = flight.elapsed;
    let (views, presences) = {
        let handle = link.handle.lock().expect("net worker");
        let shared = handle.shared.lock().expect("net shared");
        (shared.ghosts.visible(t), shared.presences.all_at(t))
    };
    for (label, mut node, mut text, mut visibility) in &mut labels {
        let Some(view) = views.iter().find(|v| v.record.vessel_id == label.vessel_id) else {
            *visibility = Visibility::Hidden;
            continue;
        };
        let Some((_, ghost_pos)) = ghosts
            .iter()
            .find(|(g, _)| g.vessel_id == label.vessel_id)
            .map(|(g, tf)| (g, tf.translation()))
        else {
            *visibility = Visibility::Hidden;
            continue;
        };
        let above = ghost_pos + Vec3::Y * 3.0;
        match camera.world_to_viewport(cam_transform, above) {
            Ok(screen) => {
                *visibility = Visibility::Visible;
                node.left = Val::Px(screen.x);
                node.top = Val::Px(screen.y);
                let state = if view.record.live {
                    format!("flying · last seen t+{:.0}s", view.stale)
                } else {
                    "parked".to_string()
                };
                text.0 = format!("{} · {} · {state}", view.record.name, view.record.owner);
                // The hand-off suffix (WI 1220): only when held by a
                // non-owner — the interesting case.
                if let Some(suffix) = label_holder_suffix(
                    &view.record.owner,
                    view.record.authority.as_deref(),
                    &names.0,
                ) {
                    text.0.push_str(&format!(" · {suffix}"));
                }
                // The presence suffix (WI 1331).
                let presence = presences
                    .iter()
                    .find(|(id, _)| *id == label.vessel_id)
                    .map(|(_, s)| s);
                if let Some(suffix) = label_presence_suffix(presence) {
                    text.0.push_str(&format!(" · {suffix}"));
                }
            }
            Err(_) => *visibility = Visibility::Hidden,
        }
    }
}

/// The F9 subspace panel (WI 1203): spawns once, mirrors [`SubspaceUi`] +
/// [`NetSubspaces`] (+ the engagement, WI 1331) each frame. Top-right, under
/// the telemetry box.
#[allow(clippy::too_many_arguments)] // a Bevy system's parameter list (the bus.rs precedent)
fn net_subspace_panel(
    mut commands: Commands,
    link: Res<NetLink>,
    ui: Res<SubspaceUi>,
    rows: Res<NetSubspaces>,
    peers: Res<NetPeers>,
    engagement: Res<NetEngagement>,
    names: Res<NetSessionNames>,
    mut panel: Query<(&mut Text, &mut Visibility), With<NetSubspacePanel>>,
) {
    let Ok((mut text, mut vis)) = panel.single_mut() else {
        commands.spawn((
            Text::new(String::new()),
            TextFont {
                font_size: 13.0,
                ..default()
            },
            TextColor(GHOST_TINT),
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(400.0),
                right: Val::Px(12.0),
                ..default()
            },
            Visibility::Hidden,
            NetSubspacePanel,
        ));
        return;
    };
    if !ui.visible {
        *vis = Visibility::Hidden;
        return;
    }
    *vis = Visibility::Visible;
    let vessels = peers
        .0
        .as_deref()
        .map(|p| vessel_lines(p, &names.0))
        .unwrap_or_default();
    let engagement_section = engagement
        .0
        .as_ref()
        .map(|e| engagement_lines(e, &link.vessel_id))
        .unwrap_or_default();
    text.0 = panel_text_full(rows.0.as_ref(), &vessels, &engagement_section, &ui.notice);
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::math::DVec3;
    use sounding_sim::voxel::VoxelCraft;

    fn row(id: &str, ahead: Option<f64>, ours: bool) -> SubspaceTelemetry {
        SubspaceTelemetry {
            subspace_id: id.into(),
            universe_time: ahead.map(|a| 1000.0 + a),
            rate: Some(1.0),
            ahead_s: ahead,
            members: vec![],
            ours,
            member_drift: None,
            engagement_id: None,
        }
    }

    /// WI 1203: the J-key target pick — nearest strictly-ahead, never ours,
    /// never a guess on anchorless rows.
    #[test]
    fn nearest_ahead_picks_the_gentlest_forward_jump() {
        // Ours and behind rows are never picked; the least-ahead wins.
        let rows = vec![
            row("ours", Some(50.0), true),
            row("behind", Some(-30.0), false),
            row("far", Some(500.0), false),
            row("near", Some(20.0), false),
            row("anchorless", None, false),
        ];
        assert_eq!(nearest_ahead(&rows).unwrap().subspace_id, "near");
        // Nothing ahead ⇒ None.
        let none = vec![row("ours", Some(1.0), true), row("b", Some(-2.0), false)];
        assert!(nearest_ahead(&none).is_none());
        assert!(nearest_ahead(&[]).is_none());
    }

    /// WI 1203: the rails scope — joins allowed while held on the pad (the
    /// session is `Launch` phase *before* release — the director's spawn
    /// test's own assertion, which the first cut of this gate missed and the
    /// B7 live probe caught) and in recovery; refused once released and
    /// flying.
    #[test]
    fn join_gate_is_rails_scoped() {
        // Parked: pad held, phase already Launch — allowed.
        assert!(join_allowed(Phase::Launch, false));
        assert!(join_allowed(Phase::Build, false));
        // Released and flying — refused.
        assert!(!join_allowed(Phase::Launch, true));
        assert!(!join_allowed(Phase::Flight, true));
        // Recovered — allowed (rails again).
        assert!(join_allowed(Phase::Recovery, true));
    }

    /// WI 1203: the panel body — rows render with ours marked, sparse fields
    /// degrade, the notice and hint lines appear.
    #[test]
    fn panel_text_renders_rows_notice_and_hint() {
        let rows = vec![SubspaceTelemetry {
            subspace_id: "abcdef1234".into(),
            universe_time: Some(1500.0),
            rate: Some(100.0),
            ahead_s: Some(320.0),
            members: vec!["alice".into()],
            ours: true,
            member_drift: None,
            engagement_id: None,
        }];
        let s = panel_text(Some(&rows), &[], "joined!");
        assert!(s.contains("abcdef12") && s.contains("t=1500s") && s.contains("100x"));
        assert!(s.contains("+320s") && s.contains("[alice]") && s.contains("<< OURS"));
        assert!(s.contains("joined!") && s.contains("J join nearest-ahead"));
        assert!(!s.contains("VESSELS"), "no vessels section when empty");
        let empty = panel_text(None, &[], "");
        assert!(empty.contains("(not connected)") && !empty.contains("  \n"));
    }

    /// WI 1220: holder rendering — player name via the registry map, short
    /// session id unmapped, "unheld" when authority is absent.
    #[test]
    fn holder_display_maps_names_and_degrades() {
        let names = vec![("sess-1234567890".to_string(), "bob".to_string())];
        assert_eq!(holder_display(Some("sess-1234567890"), &names), "bob");
        assert_eq!(
            holder_display(Some("sess-unknown-xyz"), &names),
            "session sess-unk"
        );
        assert_eq!(holder_display(None, &names), "unheld");
    }

    /// WI 1220: the label suffix appears only for a non-owner holder.
    #[test]
    fn label_suffix_only_for_foreign_holders() {
        let names = vec![
            ("s-alice".to_string(), "alice".to_string()),
            ("s-bob".to_string(), "bob".to_string()),
        ];
        // Held by the owner: quiet.
        assert_eq!(label_holder_suffix("alice", Some("s-alice"), &names), None);
        // Held by someone else: announced.
        assert_eq!(
            label_holder_suffix("alice", Some("s-bob"), &names),
            Some("held by bob".to_string())
        );
        // Unheld: quiet.
        assert_eq!(label_holder_suffix("alice", None, &names), None);
    }

    /// WI 1220: the panel's vessels section — one line per ghost with the
    /// holder rendered, and the section header only when rows exist.
    #[test]
    fn panel_vessels_section_renders_holders() {
        let names = vec![("s-bob".to_string(), "bob".to_string())];
        let peers = vec![PeerTelemetry {
            vessel_id: "v-1".into(),
            name: "Ranger".into(),
            player: "alice".into(),
            live: false,
            stamp: 10.0,
            stale: 0.0,
            authority: Some("s-bob".into()),
        }];
        let lines = vessel_lines(&peers, &names);
        assert_eq!(lines.len(), 1);
        assert!(lines[0].contains("Ranger") && lines[0].contains("alice"));
        assert!(lines[0].contains("bob"));
        let s = panel_text(None, &lines, "");
        assert!(s.contains("VESSELS") && s.contains("Ranger"));
    }

    /// WI 1202: the registry snapshot → telemetry rows mapping (pure); WI 1331
    /// adds per-member drift and the engagement id.
    #[test]
    fn subspace_rows_map_ahead_ours_drift_and_engagement() {
        use sounding_netclient::{MemberView, RegistryView, SubspaceView};
        let reg = RegistryView {
            subspaces: vec![
                SubspaceView {
                    id: "a".into(),
                    universe_time: Some(1500.0),
                    rate: Some(100.0),
                    members: vec![MemberView {
                        session_id: "s1".into(),
                        player: "alice".into(),
                        drift_s: Some(0.4),
                    }],
                    engagement_id: Some("e-1".into()),
                },
                SubspaceView {
                    id: "b".into(),
                    universe_time: None,
                    rate: None,
                    members: vec![],
                    engagement_id: None,
                },
            ],
            sessions: vec![],
        };
        let rows = subspace_rows(&reg, Some("a"), 1000.0);
        assert_eq!(rows.len(), 2);
        assert!(rows[0].ours && !rows[1].ours);
        assert_eq!(rows[0].ahead_s, Some(500.0));
        assert_eq!(rows[0].members, vec!["alice".to_string()]);
        assert_eq!(rows[1].ahead_s, None, "anchorless: never a guess");
        assert_eq!(rows[0].engagement_id.as_deref(), Some("e-1"));
        let drift = rows[0].member_drift.as_ref().unwrap();
        assert_eq!(drift[0].player, "alice");
        assert_eq!(drift[0].drift_s, Some(0.4));
        // Member labels carry the drift suffix only when measurable + notable.
        assert_eq!(member_labels(&rows[0]), vec!["alice(+0.4s)".to_string()]);
        let mut quiet = rows[0].clone();
        quiet.member_drift = Some(vec![MemberDrift {
            player: "alice".into(),
            drift_s: Some(0.01),
        }]);
        assert_eq!(member_labels(&quiet), vec!["alice".to_string()]);
        let s = panel_text(Some(&rows), &[], "");
        assert!(s.contains("*engaged*") && s.contains("alice(+0.4s)"));
    }

    // The pure B3 mapping: flight parts → the record we publish.
    #[test]
    fn assemble_record_maps_state_and_identity() {
        let pos = DVec3::new(1.0, 6.36e6, -2.0);
        let voxels = VoxelCraft::new(1.0);
        let record = assemble_record_parts(
            "first-flight",
            "First Flight",
            pos,
            &voxels,
            42.5,
            "vessel-1",
            "dave",
            false,
            None,
        );
        assert_eq!(record.vessel_id, "vessel-1");
        assert_eq!(record.owner, "dave");
        assert_eq!(record.stamp, 42.5);
        assert!(!record.live && record.fate.is_none());
        assert_eq!(
            record.structure.vessel_id.as_deref(),
            Some("vessel-1"),
            "instance id rides the subgraph"
        );
        match record.motion {
            sounding_sim::vessel::MotionState::SurfaceFix { position } => {
                assert_eq!(position.pos, pos);
                assert_eq!(position.frame, FrameId::CENTRAL_BODY);
            }
            _ => panic!("a scenario craft records a surface fix"),
        }

        let live =
            assemble_record_parts("s", "S", pos, &voxels, 50.0, "vessel-1", "dave", true, None);
        assert!(live.live);
        let tomb = assemble_record_parts(
            "s",
            "S",
            pos,
            &voxels,
            60.0,
            "vessel-1",
            "dave",
            false,
            Some(Fate::Destroyed),
        );
        assert!(tomb.is_tombstone());
    }

    /// WI 1331: the frame assembly — stamp = elapsed, central-body frame,
    /// attitude as xyzw (the order the presence store decodes).
    #[test]
    fn assemble_frame_maps_kinematics_and_attitude_order() {
        let q = DQuat::from_axis_angle(DVec3::Y, 0.5);
        let f = assemble_frame_parts(
            "v-1",
            12.5,
            DVec3::new(1.0, 2.0, 3.0),
            DVec3::new(4.0, 5.0, 6.0),
            q,
            DVec3::new(0.0, 0.1, 0.0),
        );
        assert_eq!(f.vessel_id, "v-1");
        assert_eq!(f.stamp, 12.5);
        assert_eq!(f.frame, FrameId::CENTRAL_BODY);
        assert_eq!(f.position, [1.0, 2.0, 3.0]);
        assert_eq!(f.velocity, [4.0, 5.0, 6.0]);
        assert_eq!(f.attitude, [q.x, q.y, q.z, q.w]);
        assert_eq!(DQuat::from_array(f.attitude), q, "xyzw round-trips");
        assert_eq!(f.angular_velocity, [0.0, 0.1, 0.0]);
        assert!(f.controlled && f.is_finite());
    }

    /// WI 1331: candidacy — live peers inside the radius only, sorted;
    /// parked peers and far peers never qualify.
    #[test]
    fn candidates_pick_live_peers_inside_the_radius() {
        let own = DVec3::new(0.0, 6.0e6, 0.0);
        let peers = vec![
            (
                "far".to_string(),
                true,
                DVec3::new(ENGAGE_RADIUS_M + 1.0, 6.0e6, 0.0),
            ),
            ("near-b".to_string(), true, DVec3::new(100.0, 6.0e6, 0.0)),
            ("parked".to_string(), false, DVec3::new(10.0, 6.0e6, 0.0)),
            ("near-a".to_string(), true, DVec3::new(-500.0, 6.0e6, 300.0)),
        ];
        assert_eq!(
            candidates(own, &peers),
            vec!["near-a".to_string(), "near-b".to_string()]
        );
        assert!(candidates(own, &[]).is_empty());
    }

    /// WI 1331: the live gate + the leave predicate.
    #[test]
    fn live_gate_and_leave_predicate() {
        assert!(own_live(Phase::Flight, true) && own_live(Phase::Launch, true));
        assert!(
            !own_live(Phase::Launch, false),
            "held on the pad is not flying"
        );
        assert!(!own_live(Phase::Recovery, true), "down is rails again");
        let limit = LEAVE_FACTOR * ENGAGE_RADIUS_M;
        assert!(all_others_far(&[Some(limit + 1.0)]));
        assert!(
            !all_others_far(&[Some(limit + 1.0), Some(10.0)]),
            "one near member keeps us"
        );
        assert!(!all_others_far(&[None]), "unknown is not far");
        assert!(
            all_others_far(&[Some(limit + 1.0), None]),
            "unknowns don't veto known-far"
        );
        assert!(!all_others_far(&[]));
    }

    /// WI 1332: a verdict is accepted once per `(engagement, seq)`; the
    /// outcome addressed to our vessel is the one returned (absent when the
    /// verdict concerns other members).
    #[test]
    fn verdicts_dedupe_by_engagement_and_seq_and_select_own_outcome() {
        let outcome = |id: &str| sounding_sim::engagement::VesselOutcome {
            vessel_id: id.into(),
            delta_v: [1.0, 0.0, 0.0],
            angular_impulse: [0.0; 3],
            contact_force: [0.0; 3],
        };
        let v = Verdict {
            engagement_id: "e1".into(),
            seq: 1,
            universe_time: 10.0,
            contact_point: [0.0; 3],
            normal: [1.0, 0.0, 0.0],
            impulse: 5.0,
            outcomes: vec![outcome("v-a"), outcome("v-b")],
        };
        let mut seen = Vec::new();
        let first = accept_verdict(&mut seen, &v, "v-a").expect("fresh");
        assert_eq!(first.map(|o| o.vessel_id.as_str()), Some("v-a"));
        assert!(accept_verdict(&mut seen, &v, "v-a").is_none(), "duplicate");
        let mut other = v.clone();
        other.seq = 2;
        let second = accept_verdict(&mut seen, &other, "v-z").expect("fresh seq");
        assert!(
            second.is_none(),
            "not addressed to us: recorded, nothing applied"
        );
        let mut elsewhere = v.clone();
        elsewhere.engagement_id = "e2".into();
        assert!(
            accept_verdict(&mut seen, &elsewhere, "v-a").is_some(),
            "keyed by engagement too"
        );
        assert_eq!(seen.len(), 3);
    }

    /// WI 1331: the engagement section + the presence label suffix.
    #[test]
    fn engagement_section_and_presence_suffix_render() {
        let e = EngagementTelemetry {
            engagement_id: "engage-1234".into(),
            subspace_id: "sub".into(),
            adjudicator_present: true,
            members: vec![
                EngagementMemberTelemetry {
                    vessel_id: "v-a".into(),
                    player: "alice".into(),
                    presence: true,
                    stale_s: Some(0.1),
                    position: None,
                },
                EngagementMemberTelemetry {
                    vessel_id: "v-b".into(),
                    player: "bob".into(),
                    presence: true,
                    stale_s: Some(4.0),
                    position: None,
                },
                EngagementMemberTelemetry {
                    vessel_id: "v-c".into(),
                    player: "carol".into(),
                    presence: false,
                    stale_s: None,
                    position: None,
                },
            ],
            drift_s: Some(0.3),
            last_event: Some("joined v-c".into()),
            last_verdict: None,
        };
        let lines = engagement_lines(&e, "not-a-member");
        let own = engagement_lines(&e, "v-c");
        assert!(
            own[3].contains("carol · you"),
            "own craft is never 'no feed': {own:?}"
        );
        assert!(lines[0].contains("engage-1") && lines[0].contains("3 vessels"));
        assert!(lines[1].contains("alice · live"));
        assert!(lines[2].contains("bob · frozen t+4s"));
        assert!(lines[3].contains("carol · no feed"));
        assert!(lines.iter().any(|l| l.contains("drift +0.3s")));
        assert!(lines.iter().any(|l| l.contains("joined v-c")));
        let s = panel_text_full(None, &[], &lines, "");
        assert!(s.contains("ENGAGEMENT") && s.contains("alice · live"));

        let fresh = PresenceState {
            position: DVec3::ZERO,
            velocity: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
            stale: 0.2,
            frozen: false,
            stamp: 0.0,
        };
        assert_eq!(
            label_presence_suffix(Some(&fresh)).as_deref(),
            Some("engaged")
        );
        let frozen = PresenceState {
            stale: 3.4,
            frozen: true,
            ..fresh.clone()
        };
        assert_eq!(
            label_presence_suffix(Some(&frozen)).as_deref(),
            Some("engaged (frozen t+3s)")
        );
        assert_eq!(label_presence_suffix(None), None);
    }

    /// WI 1331: the smoothed pose snaps on the first frame and converges
    /// toward the target afterwards.
    #[test]
    fn smoothed_pose_snaps_then_converges() {
        let state = PresenceState {
            position: DVec3::new(10.0, 6.0e6 + 5.0, 0.0),
            velocity: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
            stale: 0.0,
            frozen: false,
            stamp: 0.0,
        };
        let (p, _) = smoothed_pose(None, &state, 6.0e6, 0.016);
        assert_eq!(p, Vec3::new(10.0, 5.0, 0.0), "first pose snaps");
        let (p2, _) = smoothed_pose(Some((Vec3::ZERO, Quat::IDENTITY)), &state, 6.0e6, 0.05);
        assert!(p2.x > 0.0 && p2.x < 10.0, "partway toward the target: {p2}");
        let (p3, _) = smoothed_pose(Some((Vec3::ZERO, Quat::IDENTITY)), &state, 6.0e6, 10.0);
        assert!(
            (p3 - Vec3::new(10.0, 5.0, 0.0)).length() < 1e-3,
            "converged: {p3}"
        );
    }
}
