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
//! presence — no collision, no command targeting, no integration. A ghost is
//! placed like the own craft: a `WorldPlacement` the floating origin rebases,
//! its skin offset by its dry centre of mass, since a record's position is the
//! peer's body position (WI 2975). Rails ghosts carry no attitude (records
//! don't); presences do.
//!
//! **Markers (WI 2975):** [`PeerTargets`] holds each shown peer's range and
//! closing speed; a box and label mark each peer on screen, and an edge pointer
//! shows the nearest one when it is off screen.

use crate::debug_control::DebugCommand;
use crate::floating_origin::{AnchorCamera, WorldPlacement};
use crate::peer_marker::{
    edge_anchor, edge_point, marker_anchor, pointer_area, pointer_text, project, range_and_closing,
    range_line, ScreenPos,
};
use crate::voxel_skin::{pbr_material_tinted, skin_submeshes, VoxelSkin};
use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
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
/// The markers' colour: the ghost tint, opaque, so it reads over sky and ground.
const MARKER_TINT: Color = Color::srgb(0.45, 0.95, 0.9);
/// The marker box's side (logical pixels).
const MARKER_BOX_PX: f32 = 28.0;
/// The marker and pointer text size (logical pixels).
const MARKER_FONT_PX: f32 = 14.0;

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

/// Bus bridge: the membership-event log (WI 1333) — the worker's push-event
/// lines, newest last, present while connected and kept after an engagement
/// ends (the `engagement` block is not).
#[derive(Resource, Default)]
pub struct NetEngagementEvents(pub Option<Vec<String>>);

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

/// One shown peer, as the markers and the target view read it (WI 2975). Positions are pad-local
/// metres, the frame the scenario scene places its craft in.
#[derive(Clone, Debug, PartialEq)]
pub struct PeerTarget {
    pub vessel_id: String,
    /// The owner's player name: what the pointer and the camera line call the peer.
    pub player: String,
    /// The label's identity line: vessel name and owner.
    pub who: String,
    /// The label's state line: live or parked, staleness, holder and presence.
    pub state: String,
    /// Where the ghost is drawn.
    pub position: DVec3,
    pub velocity: DVec3,
    /// Metres from the own craft.
    pub range: f64,
    /// m/s, positive while the gap shrinks.
    pub closing: f64,
}

/// This frame's peers, read once from the net worker: what the ghost and peer-target systems draw from,
/// so they take no lock (WI 2975). `None` while there is no worker or no flight.
#[derive(Resource, Default)]
struct NetSnapshot(Option<PeerSnapshot>);

struct PeerSnapshot {
    /// The flight's local (subspace) time.
    t: f64,
    surface_radius: f64,
    /// The own craft's pad-local position and velocity.
    own: DVec3,
    own_vel: DVec3,
    views: Vec<PeerView>,
    presences: Vec<(String, PresenceState)>,
}

/// The shown peers, rebuilt each frame while connected and flying; empty otherwise.
#[derive(Resource, Default, Debug)]
pub struct PeerTargets(pub Vec<PeerTarget>);

impl PeerTargets {
    /// The peer with the smallest range, ties to the smaller vessel id.
    pub fn nearest(&self) -> Option<&PeerTarget> {
        self.0.iter().min_by(|a, b| {
            a.range
                .total_cmp(&b.range)
                .then_with(|| a.vessel_id.cmp(&b.vessel_id))
        })
    }
}

/// A peer's on-screen marker root: its box and label (teardown tags the root only).
#[derive(Component)]
struct PeerMarker {
    vessel_id: String,
}

/// The marker's box.
#[derive(Component)]
struct PeerMarkerBox;

/// The marker's label text.
#[derive(Component)]
struct PeerMarkerLabel;

/// The off-screen pointer to the nearest peer.
#[derive(Component)]
struct PeerPointer;

pub struct NetPlugin;

impl Plugin for NetPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<NetPeers>();
        app.init_resource::<NetSubspaces>();
        app.init_resource::<NetEngagement>();
        app.init_resource::<NetEngagementEvents>();
        app.init_resource::<NetSessionNames>();
        app.init_resource::<SubspaceUi>();
        app.init_resource::<PeerTargets>();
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
        });
        add_net_systems(app);
    }
}

/// The adapter's `Update` systems, in their slot. Separate from the plugin's environment check so a
/// test can build the schedule with them.
pub(crate) fn add_net_systems(app: &mut App) {
    app.init_resource::<NetSnapshot>()
        .init_resource::<PeerTargets>();
    app.add_systems(
        Update,
        (
            net_start.run_if(resource_added::<ScenarioFlight>),
            net_track
                .run_if(resource_exists::<NetLink>)
                .run_if(resource_exists::<ScenarioFlight>),
            net_snapshot,
            net_ghosts,
            net_peer_targets,
            net_markers,
            net_subspace_panel.run_if(resource_exists::<NetLink>),
        )
            .chain()
            .in_set(crate::frame_order::FrameSystems::Follow)
            .after(crate::sun_rig::publish_sun)
            .after(crate::star_sky::publish_readiness),
    );
    crate::frame_order::order_frame_systems(app);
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
    mut events_out: ResMut<NetEngagementEvents>,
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
        push_events,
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
            shared.push_events.clone(),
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

    // The membership-event log bridge (WI 1333; absent while disconnected).
    events_out.0 = connected.then_some(push_events);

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
    snapshot: Res<NetSnapshot>,
    time: Res<Time>,
    mut ghosts: Query<(Entity, &mut NetGhost, &mut Transform, &mut WorldPlacement)>,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(snapshot) = &snapshot.0 else { return };
    let (t, surface_radius) = (snapshot.t, snapshot.surface_radius);
    let (views, presences) = (&snapshot.views, &snapshot.presences);
    let dt = time.delta_secs();

    // Update or despawn existing ghosts (stamp change ⇒ rebuild mesh).
    let mut alive: std::collections::HashSet<String> = std::collections::HashSet::new();
    for (entity, mut ghost, mut transform, mut placement) in &mut ghosts {
        match views.iter().find(|v| v.record.vessel_id == ghost.vessel_id) {
            Some(view) if view.record.stamp == ghost.stamp => {
                let presence = presences
                    .iter()
                    .find(|(id, _)| *id == ghost.vessel_id)
                    .map(|(_, s)| s);
                let (at, rotation, smoothed) =
                    ghost_pose(ghost.smoothed, view, presence, t, surface_radius, dt);
                ghost.smoothed = smoothed;
                placement.0 = at;
                transform.rotation = rotation;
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
            }
        }
    }

    // Spawn new ghosts.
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
    }
}

/// Takes this frame's [`NetSnapshot`] from the worker and the flight.
fn net_snapshot(
    link: Option<Res<NetLink>>,
    flight: Option<Res<ScenarioFlight>>,
    mut snapshot: ResMut<NetSnapshot>,
) {
    snapshot.0 = match (link, flight) {
        (Some(link), Some(flight)) => {
            let t = flight.elapsed;
            let surface_radius = flight.params.surface_radius;
            let handle = link.handle.lock().expect("net worker");
            let shared = handle.shared.lock().expect("net shared");
            Some(PeerSnapshot {
                t,
                surface_radius,
                own: flight.body.position - DVec3::new(0.0, surface_radius, 0.0),
                own_vel: flight.body.velocity,
                views: shared.ghosts.visible(t),
                presences: shared.presences.all_at(t),
            })
        }
        _ => None,
    };
}

/// A rails record's pad-local placement at local time `t`.
fn rails_placement(view: &PeerView, t: f64, surface_radius: f64) -> WorldPos {
    let world = view.record.position_at(t).pos;
    WorldPos::new(
        FrameId::CENTRAL_BODY,
        world - DVec3::new(0.0, surface_radius, 0.0),
    )
}

/// A ghost's pose this frame (pure): its pad-local placement, its rotation, and the smoothed presence
/// pose to keep — from the presence when one exists, else the rails record with no attitude.
fn ghost_pose(
    smoothed: Option<(Vec3, Quat)>,
    view: &PeerView,
    presence: Option<&PresenceState>,
    t: f64,
    surface_radius: f64,
    dt: f32,
) -> (WorldPos, Quat, Option<(Vec3, Quat)>) {
    match presence {
        Some(state) => {
            let pose = smoothed_pose(smoothed, state, surface_radius, dt);
            (
                WorldPos::new(FrameId::CENTRAL_BODY, pose.0.as_dvec3()),
                pose.1,
                Some(pose),
            )
        }
        None => (
            rails_placement(view, t, surface_radius),
            Quat::IDENTITY,
            None,
        ),
    }
}

/// A craft's dry centre of mass in its lattice frame (zero for a craft with no mass).
fn dry_com(craft: &sounding_sim::voxel::VoxelCraft) -> Vec3 {
    craft
        .mass_properties()
        .map_or(Vec3::ZERO, |mp| mp.center_of_mass.as_vec3())
}

/// Spawns one ghost root: the peer's real geometry, tinted, at its rails
/// position. No collision, no physics, no command targeting — a marker + a
/// placement + meshes, nothing else. The skin sits at `−dry_com` from the root,
/// which is at the peer's body position (its centre of mass).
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
    let skin_offset = Transform::from_translation(-dry_com(craft));
    let root = commands
        .spawn((
            NetGhost {
                vessel_id: view.record.vessel_id.clone(),
                stamp: view.record.stamp,
                smoothed: None,
            },
            Transform::default(),
            WorldPlacement(rails_placement(view, t, surface_radius)),
            Visibility::default(),
        ))
        .id();
    for (material, mesh) in skin_submeshes(craft, VoxelSkin::Hull) {
        let handle = meshes.add(mesh);
        let mat = pbr_material_tinted(material, GHOST_TINT, asset_server, materials);
        let child = commands
            .spawn((Mesh3d(handle), MeshMaterial3d(mat), skin_offset))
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

/// A marker's identity and state lines (pure): `name · owner`, then live or
/// parked + staleness · holder · presence.
fn label_lines(
    view: &PeerView,
    presence: Option<&PresenceState>,
    names: &[(String, String)],
) -> (String, String) {
    let who = format!("{} · {}", view.record.name, view.record.owner);
    let mut state = if view.record.live {
        format!("flying · last seen t+{:.0}s", view.stale)
    } else {
        "parked".to_string()
    };
    // The hand-off suffix (WI 1220): only when held by a non-owner — the
    // interesting case.
    if let Some(suffix) =
        label_holder_suffix(&view.record.owner, view.record.authority.as_deref(), names)
    {
        state.push_str(&format!(" · {suffix}"));
    }
    // The presence suffix (WI 1331).
    if let Some(suffix) = label_presence_suffix(presence) {
        state.push_str(&format!(" · {suffix}"));
    }
    (who, state)
}

/// A rails record's velocity at local time `t`, by central difference over ±0.5 s (zero for a
/// surface fix).
fn rails_velocity(record: &VesselRecord, t: f64) -> DVec3 {
    const HALF_STEP_S: f64 = 0.5;
    (record.position_at(t + HALF_STEP_S).pos - record.position_at(t - HALF_STEP_S).pos)
        / (2.0 * HALF_STEP_S)
}

/// Rebuilds [`PeerTargets`] from the drawn ghosts: where each is drawn, its velocity (the presence's,
/// else the record's), and its range and closing speed against the own craft.
fn net_peer_targets(
    snapshot: Res<NetSnapshot>,
    names: Res<NetSessionNames>,
    ghosts: Query<(&NetGhost, &WorldPlacement)>,
    mut targets: ResMut<PeerTargets>,
) {
    targets.0.clear();
    let Some(snapshot) = &snapshot.0 else { return };
    let (t, own, own_vel) = (snapshot.t, snapshot.own, snapshot.own_vel);
    let (views, presences) = (&snapshot.views, &snapshot.presences);
    for (ghost, placement) in &ghosts {
        let Some(view) = views.iter().find(|v| v.record.vessel_id == ghost.vessel_id) else {
            continue;
        };
        let presence = presences
            .iter()
            .find(|(id, _)| *id == ghost.vessel_id)
            .map(|(_, s)| s);
        let velocity = presence.map_or_else(|| rails_velocity(&view.record, t), |s| s.velocity);
        let position = placement.0.pos;
        let (range, closing) = range_and_closing(own, own_vel, position, velocity);
        let (who, state) = label_lines(view, presence, &names.0);
        targets.0.push(PeerTarget {
            vessel_id: ghost.vessel_id.clone(),
            player: view.record.owner.clone(),
            who,
            state,
            position,
            velocity,
            range,
            closing,
        });
    }
    targets.0.sort_by(|a, b| a.vessel_id.cmp(&b.vessel_id));
}

/// Places a marker's root so its box is centred on `at` and its label lies toward the window centre.
fn place_marker(node: &mut Node, at: Vec2, size: Vec2) {
    let (left, right, label_left) = marker_anchor(at, size, MARKER_BOX_PX);
    node.left = left;
    node.right = right;
    node.top = Val::Px(at.y - MARKER_BOX_PX * 0.5);
    node.flex_direction = if label_left {
        FlexDirection::RowReverse
    } else {
        FlexDirection::Row
    };
}

/// Spawns one peer's marker: a box and, beside it, its label.
fn spawn_marker(commands: &mut Commands, target: &PeerTarget, at: Vec2, size: Vec2) {
    let mut node = Node {
        position_type: PositionType::Absolute,
        align_items: AlignItems::FlexStart,
        ..default()
    };
    place_marker(&mut node, at, size);
    commands
        .spawn((
            node,
            Visibility::Visible,
            PeerMarker {
                vessel_id: target.vessel_id.clone(),
            },
        ))
        .with_children(|marker| {
            marker.spawn((
                Node {
                    width: Val::Px(MARKER_BOX_PX),
                    height: Val::Px(MARKER_BOX_PX),
                    border: UiRect::all(Val::Px(2.0)),
                    ..default()
                },
                BorderColor::all(MARKER_TINT),
                PeerMarkerBox,
            ));
            marker.spawn((
                Text::new(marker_text(target)),
                TextFont {
                    font_size: FontSize::Px(MARKER_FONT_PX),
                    ..default()
                },
                TextColor(MARKER_TINT),
                TextLayout::no_wrap(),
                Node {
                    margin: UiRect::horizontal(Val::Px(6.0)),
                    ..default()
                },
                PeerMarkerLabel,
            ));
        });
}

/// A marker's label: range and closing speed, then who and their state.
fn marker_text(target: &PeerTarget) -> String {
    format!(
        "{}\n{}\n{}",
        range_line(target.range, target.closing),
        target.who,
        target.state
    )
}

/// Marks each peer in [`PeerTargets`] where the camera sees it this frame: a box and label on screen,
/// and the edge pointer for the nearest peer when it is off screen or behind. Projects from the
/// camera's placement and rotation as the scene set them this frame.
#[allow(clippy::type_complexity)] // disjoint Bevy queries (markers, labels, pointer)
fn net_markers(
    mut commands: Commands,
    targets: Res<PeerTargets>,
    camera: Query<(&WorldPlacement, &Transform, &Projection), With<AnchorCamera>>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut markers: Query<
        (Entity, &PeerMarker, &mut Node, &mut Visibility, &Children),
        Without<PeerPointer>,
    >,
    mut labels: Query<&mut Text, (With<PeerMarkerLabel>, Without<PeerPointer>)>,
    mut pointer: Query<
        (&mut Text, &mut Node, &mut Visibility),
        (
            With<PeerPointer>,
            Without<PeerMarker>,
            Without<PeerMarkerLabel>,
        ),
    >,
) {
    let Ok(window) = window.single() else { return };
    let Ok((eye, cam, projection)) = camera.single() else {
        return;
    };
    let Projection::Perspective(perspective) = projection else {
        return;
    };
    let size = Vec2::new(window.width(), window.height());
    let to_screen = |target: &PeerTarget| {
        let view = cam.rotation.inverse() * (target.position - eye.0.pos).as_vec3();
        project(view, perspective.fov, size)
    };

    for (entity, marker, ..) in &markers {
        if !targets.0.iter().any(|t| t.vessel_id == marker.vessel_id) {
            commands.entity(entity).despawn();
        }
    }
    for target in &targets.0 {
        let screen = to_screen(target);
        let existing = markers
            .iter_mut()
            .find(|(_, m, ..)| m.vessel_id == target.vessel_id);
        match (existing, screen) {
            (Some((_, _, mut node, mut visibility, children)), ScreenPos::On(at)) => {
                place_marker(&mut node, at, size);
                *visibility = Visibility::Visible;
                for child in children.iter() {
                    if let Ok(mut text) = labels.get_mut(child) {
                        text.0 = marker_text(target);
                    }
                }
            }
            (Some((_, _, _, mut visibility, _)), ScreenPos::Off(_)) => {
                *visibility = Visibility::Hidden;
            }
            (None, ScreenPos::On(at)) => spawn_marker(&mut commands, target, at, size),
            (None, ScreenPos::Off(_)) => {}
        }
    }

    let off_screen = targets.nearest().and_then(|t| match to_screen(t) {
        ScreenPos::Off(dir) => Some((t, dir)),
        ScreenPos::On(_) => None,
    });
    let Ok((mut text, mut node, mut visibility)) = pointer.single_mut() else {
        commands.spawn((
            Text::new(String::new()),
            TextFont {
                font_size: FontSize::Px(MARKER_FONT_PX),
                ..default()
            },
            TextColor(MARKER_TINT),
            TextLayout::no_wrap(),
            Node {
                position_type: PositionType::Absolute,
                padding: UiRect::axes(Val::Px(6.0), Val::Px(2.0)),
                ..default()
            },
            // Reads over the telemetry block when the pointer sits on it.
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.55)),
            Visibility::Hidden,
            PeerPointer,
        ));
        return;
    };
    match off_screen {
        Some((target, dir)) => {
            let at = edge_point(dir, size, pointer_area(size));
            (node.left, node.right, node.top, node.bottom) = edge_anchor(at, size);
            text.0 = pointer_text(dir, &target.player, target.range, target.closing);
            *visibility = Visibility::Visible;
        }
        None => *visibility = Visibility::Hidden,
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
                font_size: FontSize::Px(13.0),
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
mod tests;
