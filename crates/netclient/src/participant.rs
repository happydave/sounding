//! The **resident participant** core (WI 858): a presence-only headless peer —
//! the multiplayer design's Forward Note deployed for the first time.
//!
//! It joins a universe server as an **ordinary session** (the same
//! [`SyncHandle`] the windowed app uses; a peer cannot tell it from a human
//! client), publishes one craft's rails record, anchors its subspace at rate 1
//! (wall-clock time), and stays alive on the worker's heartbeats — the
//! solo-testing second player and CI/soak peer. Deliberately **presence-only**:
//! no NPC logic, no autopilot, no reaction to peers beyond logging (NPC
//! hosting is WI 859's future design pass).
//!
//! **WI 1331 (M4a): the adjudicator mode** — the same headless machinery
//! deployed as the M4 amendment's *exactly one adjudicator*: a vessel-less
//! session with the wildcard content identity that registers as an
//! adjudicator, **moves** to wherever a formation is pending (a fresh session
//! anchored at the target subspace's derived time, then a forward join —
//! always legal because the time was read strictly before the anchor), and
//! performs the M4a duties: spatial sanity over the motion feed, the feed
//! timeout, dissolving loudly on failure. The contact loop is M4b.
//!
//! Exit semantics: protocol v1 has no logout **by design** — stopping simply
//! lets the lease lapse, releasing the vessel's authority with its last record
//! standing (stale-but-claimable, R5).

use crate::adjudicate::{judge_pair, BodyView, SideOutcome};
use crate::presence::PresenceState;
use crate::sync::{SyncCommand, SyncHandle, SyncShared, SyncStatus};
use crate::NetConfig;
use sounding_sim::engagement::{
    Assignment, EngagementMember, Verdict, VesselOutcome, ADJUDICATOR_FEED_TIMEOUT_S,
    CONTACT_REARM_S, ENGAGE_RADIUS_M, SANITY_FACTOR, SANITY_WINDOW_S,
};
use sounding_sim::frame::WorldPos;
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, MotionState, VesselRecord};
use sounding_sim::voxel::VoxelCraft;
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Configuration for one participant.
pub struct ParticipantConfig {
    /// Connection + identity (content identity must match the game clients').
    pub net: NetConfig,
    /// Vessel display name (the ghost's label on peers' screens).
    pub vessel_name: String,
    /// The craft structure (typically a shipped blueprint).
    pub craft: VoxelCraft,
    /// Rails motion: a parked surface fix (the visible solo-test default) or a
    /// canned conic (`--orbit`).
    pub motion: MotionState,
    /// Local-time tick period (sub-second; tests may shrink it).
    pub tick: Duration,
    /// Print status transitions + peer join/leave lines to stdout (the soak
    /// log; the binary turns this on, tests leave it off).
    pub log: bool,
}

/// Configuration for the adjudicator mode (WI 1331).
pub struct AdjudicatorConfig {
    /// Connection + identity; the content identity should be the wildcard
    /// (`crate::WILDCARD_CONTENT`) — an adjudicator has no content of its own.
    pub net: NetConfig,
    /// Tick period.
    pub tick: Duration,
    /// Log status, assignments, sanity verdicts, and events to stdout.
    pub log: bool,
    /// Stop on our own when not connected for this long (the bundled child
    /// must not outlive a killed server); `None` = keep retrying forever.
    pub exit_on_disconnect: Option<Duration>,
}

/// A running participant. Dropping without [`ParticipantHandle::shutdown`]
/// leaves the threads running until process exit (the run-forever binary path).
pub struct ParticipantHandle {
    /// The minted vessel instance id (printed by the binary; future M3 tests
    /// claim it by hand). Empty for an adjudicator (it holds no vessel).
    pub vessel_id: String,
    /// The sync worker's shared state (status, ghost store, local time).
    pub shared: Arc<Mutex<SyncShared>>,
    stop: Arc<AtomicBool>,
    finished: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

/// The adjudicator's move state machine (WI 1331).
enum Stage {
    /// Registered; hosting if an engagement exists, else waiting for an
    /// assignment.
    Idle,
    /// A fresh session is being opened for the assignment's subspace.
    AwaitConnected {
        target: Assignment,
        previous_session: Option<String>,
    },
    /// The forward join was sent; waiting for its outcome.
    AwaitJoin { target: Assignment },
}

/// The judge's view of one member: its craft placed at its dead-reckoned
/// state.
fn body_view<'a>(craft: &'a VoxelCraft, s: &PresenceState) -> BodyView<'a> {
    BodyView {
        craft,
        position: s.position,
        attitude: s.attitude,
        velocity: s.velocity,
        angular_velocity: s.angular_velocity,
    }
}

/// One pair's contact-event latch (WI 1332): set by a verdict, cleared once
/// the pair has been out of contact for [`CONTACT_REARM_S`].
#[derive(Clone, Copy, Debug, Default)]
pub struct PairLatch {
    pub latched: bool,
    /// Feed time the pair was last seen in contact.
    pub last_contact: Option<f64>,
}

/// What one judging pass covered (WI 1332): how many member pairs could be
/// evaluated (crafts known + fresh presences on both sides), how many of
/// those touch, and the verdicts produced.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JudgeReport {
    pub pairs_evaluated: usize,
    pub pairs_in_contact: usize,
    pub verdicts: Vec<Verdict>,
}

/// The contact judge over an engagement's members (pure; WI 1332): for every
/// ordered pair with fresh (not frozen) presences and known crafts, asks
/// [`judge_pair`] at feed time `t`, maintains the latches, and returns the
/// verdicts produced (engagement id / seq / time left for the caller to
/// stamp). Frozen presences never produce a verdict — no judgement from
/// stale data.
pub fn judge_members(
    members: &[EngagementMember],
    presences: &[(String, PresenceState)],
    crafts: &HashMap<String, VoxelCraft>,
    latches: &mut HashMap<(String, String), PairLatch>,
    t: f64,
) -> JudgeReport {
    let mut report = JudgeReport::default();
    for i in 0..members.len() {
        for j in (i + 1)..members.len() {
            let (ia, ib) = (&members[i].vessel_id, &members[j].vessel_id);
            let key = if ia <= ib {
                (ia.clone(), ib.clone())
            } else {
                (ib.clone(), ia.clone())
            };
            let (Some(craft_a), Some(craft_b)) = (crafts.get(ia), crafts.get(ib)) else {
                continue;
            };
            let fresh = |id: &str| {
                presences
                    .iter()
                    .find(|(pid, _)| pid == id)
                    .map(|(_, s)| s)
                    .filter(|s| !s.frozen)
            };
            let (Some(pa), Some(pb)) = (fresh(ia), fresh(ib)) else {
                continue;
            };
            let latch = latches.entry(key).or_default();
            // Re-arm after enough time out of contact.
            if latch.latched
                && latch
                    .last_contact
                    .is_some_and(|last| t - last >= CONTACT_REARM_S)
            {
                latch.latched = false;
            }
            let j = judge_pair(
                &body_view(craft_a, pa),
                &body_view(craft_b, pb),
                latch.latched,
            );
            report.pairs_evaluated += 1;
            if j.contact {
                report.pairs_in_contact += 1;
                latch.last_contact = Some(t);
            }
            let Some(v) = j.verdict else {
                continue;
            };
            latch.latched = true;
            latch.last_contact = Some(t);
            let side = |vessel_id: &str, s: &SideOutcome| VesselOutcome {
                vessel_id: vessel_id.to_string(),
                delta_v: s.delta_v.to_array(),
                angular_impulse: s.angular_impulse.to_array(),
                contact_force: s.contact_force.to_array(),
            };
            report.verdicts.push(Verdict {
                engagement_id: String::new(),
                seq: 0,
                universe_time: t,
                contact_point: v.contact_point.to_array(),
                normal: v.normal.to_array(),
                impulse: v.impulse,
                outcomes: vec![side(ia, &v.a), side(ib, &v.b)],
            });
        }
    }
    report
}

/// The adjudicator's M4a sanity verdict (pure): once the sanity window has
/// passed, every member must have a motion feed and every pair must be within
/// `SANITY_FACTOR × ENGAGE_RADIUS_M`; after that, a feed silent past the
/// timeout is reported. `Some(reason)` = dissolve.
pub fn sanity_verdict(
    members: &[EngagementMember],
    presences: &[(String, PresenceState)],
    since_formed: f64,
) -> Option<String> {
    let state = |vessel: &str| {
        presences
            .iter()
            .find(|(id, _)| id == vessel)
            .map(|(_, s)| s)
    };
    let missing: Vec<&str> = members
        .iter()
        .filter(|m| state(&m.vessel_id).is_none())
        .map(|m| m.vessel_id.as_str())
        .collect();
    if !missing.is_empty() {
        if since_formed > SANITY_WINDOW_S {
            return Some(format!("no motion feed from {}", missing.join(", ")));
        }
        return None; // still within the window: wait for the feed
    }
    // Every member has a feed: pairwise range check.
    let limit = SANITY_FACTOR * ENGAGE_RADIUS_M;
    for i in 0..members.len() {
        for j in (i + 1)..members.len() {
            let (a, b) = (
                state(&members[i].vessel_id).expect("present"),
                state(&members[j].vessel_id).expect("present"),
            );
            if (a.position - b.position).length() > limit {
                return Some(format!(
                    "members not within engagement range ({} and {} are {:.0} m apart)",
                    &members[i].vessel_id[..8.min(members[i].vessel_id.len())],
                    &members[j].vessel_id[..8.min(members[j].vessel_id.len())],
                    (a.position - b.position).length()
                ));
            }
        }
    }
    if since_formed > SANITY_WINDOW_S {
        for m in members {
            let s = state(&m.vessel_id).expect("present");
            if s.stale > ADJUDICATOR_FEED_TIMEOUT_S {
                return Some(format!(
                    "motion feed from {} timed out ({:.1} s silent)",
                    &m.vessel_id[..8.min(m.vessel_id.len())],
                    s.stale
                ));
            }
        }
    }
    None
}

impl ParticipantHandle {
    /// Starts the participant: session, own-vessel record, rate-1 anchor, and
    /// the local-time tick loop.
    pub fn start(config: ParticipantConfig) -> Self {
        let vessel_id = mint_vessel_id();
        let player = config.net.player.clone();
        let handle = SyncHandle::start(config.net);
        let shared = handle.shared.clone();
        shared
            .lock()
            .expect("participant shared")
            .ghosts
            .mark_own(&vessel_id);

        // The subspace anchor: local time zero now, advancing at rate 1
        // (wall-clock — a participant never warps).
        handle.send(SyncCommand::Anchor {
            universe_time: 0.0,
            rate: 1.0,
        });

        // The one record: an ordinary vessel record, stamped at local zero.
        let reference_position = match &config.motion {
            MotionState::SurfaceFix { position } => *position,
            MotionState::Conic { frame, orbit } => {
                let (p, _) = orbit.position_velocity(0.0);
                WorldPos::new(*frame, glam::DVec3::new(p.x, p.y, 0.0))
            }
        };
        let mut structure = CraftSubgraph::new(
            vessel_id.clone(),
            config.vessel_name.clone(),
            reference_position,
            config.craft,
        );
        structure.vessel_id = Some(vessel_id.clone());
        let record = VesselRecord {
            vessel_id: vessel_id.clone(),
            name: config.vessel_name,
            owner: player,
            authority: None,
            subspace: None,
            stamp: 0.0,
            structure,
            motion: config.motion,
            live: false,
            fate: None,
        };
        handle.send(SyncCommand::Publish(Box::new(record)));

        // The tick loop: wall-clock local time at rate 1, ghost advancement,
        // and (optionally) the soak log.
        let stop = Arc::new(AtomicBool::new(false));
        let finished = Arc::new(AtomicBool::new(false));
        let stop2 = stop.clone();
        let finished2 = finished.clone();
        let shared2 = shared.clone();
        let tick = config.tick;
        let log = config.log;
        let thread = std::thread::spawn(move || {
            let t0 = Instant::now();
            let mut known: HashSet<String> = HashSet::new();
            let mut last_status: Option<SyncStatus> = None;
            while !stop2.load(Ordering::SeqCst) {
                let t = t0.elapsed().as_secs_f64();
                let mut reconnected = false;
                {
                    let mut s = shared2.lock().expect("participant shared");
                    s.local_time = t;
                    s.ghosts.advance(t);
                    if last_status.as_ref() != Some(&s.status) {
                        if log {
                            println!("participant: {:?}", s.status);
                        }
                        reconnected = matches!(s.status, SyncStatus::Connected { .. });
                        last_status = Some(s.status.clone());
                    }
                    if log {
                        let now: HashSet<String> = s
                            .ghosts
                            .visible(t)
                            .iter()
                            .map(|p| {
                                format!(
                                    "{} ({} · {})",
                                    p.record.name, p.record.owner, p.record.vessel_id
                                )
                            })
                            .collect();
                        for joined in now.difference(&known) {
                            println!("participant: peer joined — {joined}");
                        }
                        for left in known.difference(&now) {
                            println!("participant: peer left — {left}");
                        }
                        known = now;
                    }
                }
                // On every (re)connection, refresh the anchor at the *current*
                // local time: the worker's replay carries the initial anchor
                // (universe time ~0), which after a mid-run reconnect would
                // leave the registry's derived time wrong for a long-running
                // peer. Non-decreasing within the fresh session, so always
                // legal (code-review fix).
                if reconnected {
                    handle.send(SyncCommand::Anchor {
                        universe_time: t,
                        rate: 1.0,
                    });
                }
                std::thread::sleep(tick);
            }
            // Stop the worker; the lease lapses server-side (no logout op —
            // R5 is the exit path).
            handle.shutdown();
            finished2.store(true, Ordering::SeqCst);
        });

        Self {
            vessel_id,
            shared,
            stop,
            finished,
            thread: Some(thread),
        }
    }

    /// Starts the adjudicator (WI 1331): no vessel, wildcard content,
    /// registers as adjudicator, moves to pending formations, judges spatial
    /// sanity and the motion feed.
    /// Runs the adjudicator: registers, follows assignments, hosts
    /// engagements (sanity + feed timeout + the contact judge).
    pub fn start_adjudicator(config: AdjudicatorConfig) -> Self {
        let handle = SyncHandle::start(config.net);
        let shared = handle.shared.clone();
        let stop = Arc::new(AtomicBool::new(false));
        let finished = Arc::new(AtomicBool::new(false));
        let stop2 = stop.clone();
        let finished2 = finished.clone();
        let shared2 = shared.clone();
        let tick = config.tick;
        let log = config.log;
        let exit_after = config.exit_on_disconnect;
        let thread = std::thread::spawn(move || {
            let t0 = Instant::now();
            // Local time = offset + wall: an adjudicator's clock is wall time
            // shifted to whatever subspace it hosts.
            let mut offset = 0.0_f64;
            let mut stage = Stage::Idle;
            let mut last_status: Option<SyncStatus> = None;
            let mut registered_session: Option<String> = None;
            let mut disconnected_since: Option<Instant> = None;
            let mut formed: Option<(String, Instant)> = None; // (engagement id, when seen)
            let mut last_event_seen: Option<String> = None;
            let mut sent_dissolve_for: Option<String> = None;
            // The contact judge's state (WI 1332): per-pair latches keyed by
            // the ordered vessel pair, the engagement's verdict sequence, and
            // the members' crafts (from their records) cached per engagement.
            let mut latches: HashMap<(String, String), PairLatch> = HashMap::new();
            let mut verdict_seq: u64 = 0;
            let mut crafts: HashMap<String, VoxelCraft> = HashMap::new();
            let mut last_coverage: Option<(usize, usize, usize)> = None;
            while !stop2.load(Ordering::SeqCst) {
                let wall = t0.elapsed().as_secs_f64();
                let (status, assignment, engagement, presences, join_result, last_event, t) = {
                    let mut s = shared2.lock().expect("adjudicator shared");
                    // While hosting, the adjudicator's clock follows the
                    // engagement's feed (the leading member's stamp): it has
                    // no physics of its own, and members running below wall
                    // speed must not read as "silent" against a wall clock
                    // (WI 1331 live-check finding). Otherwise wall time from
                    // the offset set at the join.
                    let feed = s
                        .presences
                        .vessel_ids()
                        .iter()
                        .filter_map(|id| s.presences.frame(id).map(|p| p.frame.stamp))
                        .fold(None, |acc: Option<f64>, x| {
                            Some(acc.map_or(x, |a| a.max(x)))
                        });
                    let t = match feed {
                        Some(stamp) if s.engagement.is_some() => {
                            offset = stamp - wall;
                            stamp
                        }
                        _ => offset + wall,
                    };
                    s.local_time = t;
                    s.ghosts.advance(t);
                    // The members' crafts, from their visible records (the
                    // judge needs the geometry; the record is its source).
                    if let Some(e) = &s.engagement {
                        for m in &e.members {
                            if !crafts.contains_key(&m.vessel_id) {
                                if let Some(view) = s
                                    .ghosts
                                    .visible(t)
                                    .into_iter()
                                    .find(|g| g.record.vessel_id == m.vessel_id)
                                {
                                    crafts.insert(
                                        m.vessel_id.clone(),
                                        view.record.structure.craft.clone(),
                                    );
                                }
                            }
                        }
                    }
                    (
                        s.status.clone(),
                        s.assignment.take(),
                        s.engagement.clone(),
                        s.presences.all_at(t),
                        s.join_result.take(),
                        s.last_event.clone(),
                        t,
                    )
                };
                if last_status.as_ref() != Some(&status) {
                    if log {
                        println!("adjudicator: {status:?}");
                    }
                    last_status = Some(status.clone());
                }
                if last_event != last_event_seen {
                    if let (true, Some(line)) = (log, &last_event) {
                        println!("adjudicator: event — {line}");
                    }
                    last_event_seen = last_event;
                }
                // Exit-on-disconnect (the bundled child must not outlive a
                // killed server).
                let connected = matches!(status, SyncStatus::Connected { .. });
                match (connected, disconnected_since) {
                    (true, _) => disconnected_since = None,
                    (false, None) => disconnected_since = Some(Instant::now()),
                    (false, Some(since)) => {
                        if exit_after.is_some_and(|d| since.elapsed() >= d) {
                            if log {
                                println!("adjudicator: server gone — exiting");
                            }
                            break;
                        }
                    }
                }
                // Register once per session (a fresh session after a move or a
                // reconnect needs it again).
                if let SyncStatus::Connected { session_id } = &status {
                    if registered_session.as_deref() != Some(session_id.as_str())
                        && matches!(stage, Stage::Idle)
                    {
                        handle.send(SyncCommand::Anchor {
                            universe_time: t,
                            rate: 1.0,
                        });
                        handle.send(SyncCommand::Adjudicate);
                        registered_session = Some(session_id.clone());
                        if log {
                            println!("adjudicator: registered as {session_id}");
                        }
                    }
                }
                // The move state machine.
                stage = match stage {
                    Stage::Idle => match (assignment, &engagement) {
                        (Some(target), None) if target.rate == 1.0 => {
                            if log {
                                println!(
                                    "adjudicator: assignment — moving to subspace {} @ t={:.1}s",
                                    &target.subspace_id[..8.min(target.subspace_id.len())],
                                    target.universe_time
                                );
                            }
                            let previous_session = match &status {
                                SyncStatus::Connected { session_id } => Some(session_id.clone()),
                                _ => None,
                            };
                            handle.send(SyncCommand::Unadjudicate);
                            handle.send(SyncCommand::NewSession);
                            registered_session = None;
                            Stage::AwaitConnected {
                                target,
                                previous_session,
                            }
                        }
                        (Some(target), None) => {
                            if log {
                                println!(
                                    "adjudicator: declining assignment — subspace rate {} is not 1",
                                    target.rate
                                );
                            }
                            Stage::Idle
                        }
                        _ => Stage::Idle,
                    },
                    Stage::AwaitConnected {
                        target,
                        previous_session,
                    } => match &status {
                        SyncStatus::Connected { session_id }
                            if previous_session.as_deref() != Some(session_id.as_str()) =>
                        {
                            // Anchor at the time read *before* this instant,
                            // then join forward — always legal.
                            offset = target.universe_time - wall;
                            handle.send(SyncCommand::Anchor {
                                universe_time: target.universe_time,
                                rate: 1.0,
                            });
                            handle.send(SyncCommand::Join {
                                subspace_id: target.subspace_id.clone(),
                            });
                            Stage::AwaitJoin { target }
                        }
                        _ => Stage::AwaitConnected {
                            target,
                            previous_session,
                        },
                    },
                    Stage::AwaitJoin { target } => match join_result {
                        Some(Ok(info)) => {
                            offset = info.universe_time - wall;
                            if log {
                                println!(
                                    "adjudicator: joined {} at t={:.1}s — hosting",
                                    &info.subspace_id[..8.min(info.subspace_id.len())],
                                    info.universe_time
                                );
                            }
                            // Re-register in the fresh session (the move
                            // consumed the earlier registration).
                            handle.send(SyncCommand::Adjudicate);
                            if let SyncStatus::Connected { session_id } = &status {
                                registered_session = Some(session_id.clone());
                            }
                            Stage::Idle
                        }
                        Some(Err(message)) => {
                            if log {
                                println!(
                                    "adjudicator: join {} refused — {message}",
                                    &target.subspace_id[..8.min(target.subspace_id.len())]
                                );
                            }
                            handle.send(SyncCommand::Adjudicate);
                            if let SyncStatus::Connected { session_id } = &status {
                                registered_session = Some(session_id.clone());
                            }
                            Stage::Idle
                        }
                        None => Stage::AwaitJoin { target },
                    },
                };
                // Hosting duties: spatial sanity + the feed timeout.
                match &engagement {
                    Some(e) => {
                        let since = match &formed {
                            Some((id, when)) if *id == e.id => when.elapsed().as_secs_f64(),
                            _ => {
                                formed = Some((e.id.clone(), Instant::now()));
                                sent_dissolve_for = None;
                                if log {
                                    println!(
                                        "adjudicator: hosting engagement {} ({} vessels)",
                                        &e.id[..8.min(e.id.len())],
                                        e.members.len()
                                    );
                                }
                                0.0
                            }
                        };
                        if sent_dissolve_for.as_deref() != Some(e.id.as_str()) {
                            if let Some(reason) = sanity_verdict(&e.members, &presences, since) {
                                if log {
                                    println!("adjudicator: dissolving — {reason}");
                                }
                                handle.send(SyncCommand::Dissolve { reason });
                                sent_dissolve_for = Some(e.id.clone());
                            }
                        }
                        // The contact judge (WI 1332): every member pair with
                        // fresh presences and known crafts, at feed time.
                        if since == 0.0 {
                            latches.clear();
                            verdict_seq = 0;
                        }
                        let report =
                            judge_members(&e.members, &presences, &crafts, &mut latches, t);
                        let coverage = (
                            report.pairs_evaluated,
                            report.pairs_in_contact,
                            crafts.len(),
                        );
                        if log && last_coverage != Some(coverage) {
                            println!(
                                "adjudicator: judging {} pair(s), {} in contact ({} of {} crafts known)",
                                coverage.0,
                                coverage.1,
                                coverage.2,
                                e.members.len()
                            );
                            last_coverage = Some(coverage);
                        }
                        for verdict in report.verdicts {
                            verdict_seq += 1;
                            let verdict = Verdict {
                                engagement_id: e.id.clone(),
                                seq: verdict_seq,
                                universe_time: t,
                                ..verdict
                            };
                            if log {
                                println!(
                                    "adjudicator: verdict #{} — {} ↔ {} impulse {:.0} N·s at t={:.2}s",
                                    verdict.seq,
                                    verdict.outcomes[0].vessel_id,
                                    verdict.outcomes[1].vessel_id,
                                    verdict.impulse,
                                    verdict.universe_time
                                );
                            }
                            handle.send(SyncCommand::Verdict(Box::new(verdict)));
                        }
                    }
                    None => {
                        formed = None;
                        latches.clear();
                        crafts.clear();
                    }
                }
                std::thread::sleep(tick);
            }
            handle.shutdown();
            finished2.store(true, Ordering::SeqCst);
        });
        Self {
            vessel_id: String::new(),
            shared,
            stop,
            finished,
            thread: Some(thread),
        }
    }

    /// True once the tick loop has ended on its own (exit-on-disconnect).
    pub fn finished(&self) -> bool {
        self.finished.load(Ordering::SeqCst)
    }

    /// Stops the tick loop and joins everything. The server-side lease then
    /// expires on its own schedule (stale-but-claimable, R5).
    pub fn shutdown(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DQuat, DVec3};

    fn member(v: &str) -> EngagementMember {
        EngagementMember {
            vessel_id: v.into(),
            session_id: format!("s-{v}"),
            player: v.into(),
        }
    }

    fn state(x: f64, stale: f64) -> PresenceState {
        PresenceState {
            position: DVec3::new(x, 0.0, 0.0),
            velocity: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
            stale,
            frozen: false,
            stamp: 0.0,
        }
    }

    /// WI 1332 B2: the judge over a member list — one verdict per contact
    /// event (latched while overlapping, re-armed once the pair has been apart
    /// for `CONTACT_REARM_S`), and never a judgement from a frozen presence or
    /// a member whose craft is not yet known.
    #[test]
    fn judge_members_latches_per_contact_event_and_skips_stale_or_unknown() {
        use sounding_sim::voxel::{Material, Voxel};
        let mut craft = VoxelCraft::new(1.0);
        craft.voxels.push(Voxel {
            cell: glam::IVec3::ZERO,
            material: Material::ALUMINIUM,
        });
        let members = vec![member("v-a"), member("v-b")];
        let mut crafts = HashMap::new();
        crafts.insert("v-a".to_string(), craft.clone());
        crafts.insert("v-b".to_string(), craft.clone());
        // Overlapping and closing.
        let closing = |x: f64, vx: f64| PresenceState {
            position: DVec3::new(x, 0.0, 0.0),
            velocity: DVec3::new(vx, 0.0, 0.0),
            ..state(x, 0.0)
        };
        let touching = vec![
            ("v-a".to_string(), closing(0.0, 2.0)),
            ("v-b".to_string(), closing(0.8, -2.0)),
        ];
        let mut latches = HashMap::new();

        let first = judge_members(&members, &touching, &crafts, &mut latches, 100.0);
        assert_eq!(first.pairs_evaluated, 1);
        assert_eq!(first.pairs_in_contact, 1);
        assert_eq!(first.verdicts.len(), 1, "the contact event is judged once");

        // Still overlapping a moment later: latched, no second verdict.
        let again = judge_members(&members, &touching, &crafts, &mut latches, 100.1);
        assert_eq!(again.pairs_in_contact, 1);
        assert!(again.verdicts.is_empty(), "latched: {:?}", again.verdicts);

        // Apart (no contact) — the latch re-arms only after the interval.
        let apart = vec![
            ("v-a".to_string(), closing(0.0, 2.0)),
            ("v-b".to_string(), closing(50.0, -2.0)),
        ];
        judge_members(&members, &apart, &crafts, &mut latches, 100.2);
        let too_soon = judge_members(&members, &touching, &crafts, &mut latches, 100.3);
        assert!(too_soon.verdicts.is_empty(), "inside the re-arm interval");
        judge_members(&members, &apart, &crafts, &mut latches, 100.4);
        let rearmed = judge_members(
            &members,
            &touching,
            &crafts,
            &mut latches,
            100.4 + CONTACT_REARM_S + 0.1,
        );
        assert_eq!(rearmed.verdicts.len(), 1, "a fresh contact event is judged");

        // A frozen presence is never judged (no verdict from stale data).
        let frozen = vec![
            ("v-a".to_string(), closing(0.0, 2.0)),
            (
                "v-b".to_string(),
                PresenceState {
                    frozen: true,
                    ..closing(0.8, -2.0)
                },
            ),
        ];
        let mut fresh_latches = HashMap::new();
        let r = judge_members(&members, &frozen, &crafts, &mut fresh_latches, 200.0);
        assert_eq!(r.pairs_evaluated, 0, "frozen ⇒ not evaluated");
        assert!(r.verdicts.is_empty());

        // A member whose craft is unknown yet (record not visible) is skipped.
        let mut one_craft = HashMap::new();
        one_craft.insert("v-a".to_string(), craft);
        let r = judge_members(&members, &touching, &one_craft, &mut fresh_latches, 200.0);
        assert_eq!(r.pairs_evaluated, 0, "unknown craft ⇒ not evaluated");
        assert!(r.verdicts.is_empty());
    }

    /// WI 1331 B6: the adjudicator's pure verdict — waits inside the window,
    /// reports a missing feed after it, fails out-of-range pairs, and times
    /// out a silent feed.
    #[test]
    fn sanity_verdict_waits_then_reports_missing_range_and_timeout() {
        let members = [member("aaaaaaaa"), member("bbbbbbbb")];
        // Within the window with a feed missing: wait.
        let one = [("aaaaaaaa".to_string(), state(0.0, 0.1))];
        assert_eq!(sanity_verdict(&members, &one, 1.0), None);
        // Past the window: the missing feed is named.
        let v = sanity_verdict(&members, &one, SANITY_WINDOW_S + 1.0).unwrap();
        assert!(v.contains("no motion feed from bbbbbbbb"), "{v}");
        // Both present, in range: fine (even inside the window).
        let near = [
            ("aaaaaaaa".to_string(), state(0.0, 0.1)),
            ("bbbbbbbb".to_string(), state(1500.0, 0.1)),
        ];
        assert_eq!(sanity_verdict(&members, &near, 1.0), None);
        // Out of range: named, immediately.
        let far = [
            ("aaaaaaaa".to_string(), state(0.0, 0.1)),
            (
                "bbbbbbbb".to_string(),
                state(SANITY_FACTOR * ENGAGE_RADIUS_M + 1.0, 0.1),
            ),
        ];
        let v = sanity_verdict(&members, &far, 0.5).unwrap();
        assert!(v.contains("not within engagement range"), "{v}");
        // A feed silent past the timeout, after the window: named.
        let silent = [
            ("aaaaaaaa".to_string(), state(0.0, 0.1)),
            (
                "bbbbbbbb".to_string(),
                state(10.0, ADJUDICATOR_FEED_TIMEOUT_S + 0.5),
            ),
        ];
        assert_eq!(
            sanity_verdict(&members, &silent, 1.0),
            None,
            "inside the window: tolerated"
        );
        let v = sanity_verdict(&members, &silent, SANITY_WINDOW_S + 1.0).unwrap();
        assert!(v.contains("timed out"), "{v}");
    }
}
