//! WI 1333 (multiplayer M4c) — the M4 milestone proof: design-m4 "Shared
//! active engagement requires same subspace + a live push channel + exactly
//! one adjudicator", under the discipline "live motion is an overlay, never
//! the truth".
//!
//! One fixture run asserts the amendment's load-bearing decisions **by name**
//! (the `m2_subspaces_meet_on_rails` / `m3_handoff_authority_as_full_protocol`
//! pattern): each is individually proven in the WI 1331/1332 suites; this run
//! is the single named walk, against an in-process server with a push
//! channel, a real adjudicator participant, and client cores holding one-cell
//! crafts.
//!
//! - Clause 1 — same subspace + a live push channel + exactly one adjudicator.
//! - Clause 2 — mutual candidacy forms; the adjudicator owns spatial sanity.
//! - Clause 3 — live motion is an overlay, never the truth.
//! - Clause 4 — verdicts are binding events applied by the holder;
//!   single-writer authority survives.
//! - Clause 5 — a shared clock is its anchor; members keep up or drop out
//!   (demotion), and an adjudicator over budget dissolves the engagement.

use sounding_netclient::participant::{AdjudicatorConfig, ParticipantHandle};
use sounding_netclient::{
    NetClient, NetConfig, SyncCommand, SyncHandle, SyncStatus, WILDCARD_CONTENT,
};
use sounding_server::engagement::FormationPolicy;
use sounding_server::store::StoreConfig;
use sounding_server::{load_store, start, ServerHandle, ServerOptions};
use sounding_sim::engagement::{MotionFrame, Verdict};
use sounding_sim::frame::{FrameId, WorldPos};
use sounding_sim::persist::CraftSubgraph;
use sounding_sim::vessel::{mint_vessel_id, MotionState, VesselRecord};
use sounding_sim::voxel::{Material, Voxel, VoxelCraft};
use std::path::PathBuf;
use std::time::{Duration, Instant};

const Y: f64 = 6.0e6;
const CONTENT: &str = "content-m4";
/// A coordinate offset no record carries: frames at `Y + FRAME_MARK` must
/// never surface in the record table or the world-save (clause 3).
const FRAME_MARK: f64 = 0.375;

fn options(push: bool, save_path: Option<PathBuf>) -> ServerOptions {
    ServerOptions {
        push_addr: push.then(|| "127.0.0.1:0".to_string()),
        formation_policy: FormationPolicy::Auto,
        save_path,
        store: StoreConfig {
            invite_token: "invite".into(),
            content_identity: None,
            // Short lease: a shut-down adjudicator lapses within the run.
            lease_ttl: 2.0,
        },
        ..Default::default()
    }
}

fn server(push: bool, save_path: Option<PathBuf>) -> (ServerHandle, String) {
    let handle = start(options(push, save_path)).expect("server");
    let url = format!("http://{}", handle.addr);
    (handle, url)
}

fn fast(url: &str, player: &str, content: &str) -> NetConfig {
    let mut c = NetConfig::new(url, "invite", player, content);
    c.heartbeat_period = 0.1;
    c.fetch_period = 0.05;
    c
}

fn wait(what: &str, secs: u64, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(secs);
    while !f() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn session_of(h: &SyncHandle) -> Option<String> {
    match &h.shared.lock().unwrap().status {
        SyncStatus::Connected { session_id } => Some(session_id.clone()),
        _ => None,
    }
}

fn unit_craft() -> VoxelCraft {
    let mut c = VoxelCraft::new(1.0);
    c.voxels.push(Voxel {
        cell: glam::IVec3::ZERO,
        material: Material::ALUMINIUM,
    });
    c
}

fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
    let position = WorldPos::new(FrameId::CENTRAL_BODY, glam::DVec3::new(x, Y, 0.0));
    let mut structure = CraftSubgraph::new(vessel_id, "Craft", position, unit_craft());
    structure.vessel_id = Some(vessel_id.to_string());
    let mut r = VesselRecord::from_surface(vessel_id, "Craft", owner, stamp, position, structure);
    r.live = true;
    r
}

fn frame(vessel_id: &str, stamp: f64, pos: [f64; 3], vel: [f64; 3]) -> MotionFrame {
    MotionFrame {
        vessel_id: vessel_id.into(),
        stamp,
        frame: FrameId::CENTRAL_BODY,
        position: pos,
        velocity: vel,
        attitude: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0; 3],
        controlled: true,
    }
}

/// Number of event lines in a client's push log containing `needle`.
fn events(h: &SyncHandle, needle: &str) -> usize {
    h.shared
        .lock()
        .unwrap()
        .push_events
        .iter()
        .filter(|l| l.contains(needle))
        .count()
}

/// A plain v4 session's token (the fixture's lease is short, so every read
/// handshakes afresh rather than keeping a watcher alive).
fn watcher(url: &str) -> (NetClient, String) {
    let client = NetClient::new(url);
    let session = client
        .handshake(&NetConfig::new(url, "invite", "watcher", CONTENT))
        .expect("watcher handshake");
    (client, session.session_token)
}

fn records(url: &str) -> Vec<VesselRecord> {
    let (client, token) = watcher(url);
    client.fetch_since(&token, 0).expect("fetch").0
}

fn record(url: &str, vessel_id: &str) -> VesselRecord {
    records(url)
        .into_iter()
        .find(|r| r.vessel_id == vessel_id)
        .expect("record present")
}

fn push_counter(url: &str, name: &str) -> u64 {
    let (_, token) = watcher(url);
    let text = ureq::get(&format!("{url}/status"))
        .header("x-session-token", &token)
        .call()
        .expect("status")
        .body_mut()
        .read_to_string()
        .expect("status body");
    let status: serde_json::Value = serde_json::from_str(&text).expect("status json");
    status["push"][name].as_u64().unwrap_or(0)
}

fn surface_pos(r: &VesselRecord) -> glam::DVec3 {
    match &r.motion {
        MotionState::SurfaceFix { position } => position.pos,
        other => panic!("expected a surface fix, got {other:?}"),
    }
}

/// The clients and their clocks: every clock runs at rate 1 from its base
/// unless frozen (a stalled sim).
struct World {
    alice: SyncHandle,
    bob: SyncHandle,
    carol: SyncHandle,
    va: String,
    vb: String,
    vc: String,
    subspace: String,
    t0: Instant,
    bob_base: f64,
    /// Bob's sim stalls: his clock stops and he sends no frames.
    bob_frozen: bool,
    /// Bob sends no frames (his clock still runs).
    bob_silent: bool,
}

impl World {
    fn elapsed(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    fn alice_time(&self) -> f64 {
        1000.0 + self.elapsed()
    }

    fn tick(&self) {
        let e = self.elapsed();
        self.alice.shared.lock().unwrap().local_time = 1000.0 + e;
        self.carol.shared.lock().unwrap().local_time = 2000.0 + e;
        if !self.bob_frozen {
            self.bob.shared.lock().unwrap().local_time = self.bob_base + e;
        }
    }

    fn bob_time(&self) -> f64 {
        self.bob.shared.lock().unwrap().local_time
    }

    /// One frame per engaged holder at the positions `motion(τ)` gives.
    fn drive(&self, tau: f64, motion: &impl Fn(f64) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3])) {
        self.tick();
        let (pa, va, pb, vb) = motion(tau);
        let ta = self.alice_time();
        self.alice
            .send(SyncCommand::Frame(Box::new(frame(&self.va, ta, pa, va))));
        if !self.bob_frozen && !self.bob_silent {
            let tb = self.bob_time();
            self.bob
                .send(SyncCommand::Frame(Box::new(frame(&self.vb, tb, pb, vb))));
        }
    }

    fn drive_until(
        &self,
        what: &str,
        secs: u64,
        motion: impl Fn(f64) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]),
        mut done: impl FnMut() -> bool,
    ) {
        let since = Instant::now();
        let deadline = since + Duration::from_secs(secs);
        loop {
            self.drive(since.elapsed().as_secs_f64(), &motion);
            if done() {
                return;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for {what}\n{}",
                self.dump()
            );
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    /// Each client's view, printed when a wait fails.
    fn dump(&self) -> String {
        [
            ("alice", &self.alice),
            ("bob", &self.bob),
            ("carol", &self.carol),
        ]
        .iter()
        .map(|(name, h)| {
            let s = h.shared.lock().unwrap();
            format!(
                "{name}: t={:.2} subspace={:?} engagement={:?} refusal={:?} push_open={} \
                     presences={:?} events={:?} last_error={:?}",
                s.local_time,
                s.subspace_id,
                s.engagement.as_ref().map(|e| (&e.id, e.members.len())),
                s.refusal,
                s.push_open,
                s.presences
                    .all_at(s.local_time)
                    .iter()
                    .map(|(id, p)| (id[..8].to_string(), p.position, p.stale))
                    .collect::<Vec<_>>(),
                s.push_events,
                s.last_error,
            )
        })
        .collect::<Vec<_>>()
        .join("\n")
    }

    fn drive_for(
        &self,
        secs: f64,
        motion: impl Fn(f64) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]),
    ) {
        let since = Instant::now();
        while since.elapsed().as_secs_f64() < secs {
            self.drive(since.elapsed().as_secs_f64(), &motion);
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    fn candidates(&self, alice_near: &[&str], bob_near: &[&str]) {
        let to_vec = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        if !alice_near.is_empty() {
            self.alice.send(SyncCommand::Candidate {
                vessel_id: self.va.clone(),
                near: to_vec(alice_near),
                explicit: false,
            });
        }
        if !bob_near.is_empty() {
            self.bob.send(SyncCommand::Candidate {
                vessel_id: self.vb.clone(),
                near: to_vec(bob_near),
                explicit: false,
            });
        }
    }

    fn engagement_id(&self, h: &SyncHandle) -> Option<String> {
        h.shared
            .lock()
            .unwrap()
            .engagement
            .as_ref()
            .map(|e| e.id.clone())
    }

    fn adjudicator_sessions(&self) -> Vec<String> {
        self.alice
            .shared
            .lock()
            .unwrap()
            .registry
            .as_ref()
            .map(|reg| {
                reg.sessions
                    .iter()
                    .filter(|s| s.adjudicator)
                    .map(|s| s.id.clone())
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// Alice at rest at x = 0, bob at rest 30 m along x.
fn parked(_tau: f64) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]) {
    ([0.0, Y, 0.0], [0.0; 3], [30.0, Y, 0.0], [0.0; 3])
}

/// Head-on at ±2 m/s from 10 m apart: the judge samples the feed at the frame
/// cadence, so the closing window must span samples.
fn approach(tau: f64) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]) {
    (
        [2.0 * tau, Y, 0.0],
        [2.0, 0.0, 0.0],
        [10.0 - 2.0 * tau, Y, 0.0],
        [-2.0, 0.0, 0.0],
    )
}

fn setup(url: &str) -> World {
    let alice = SyncHandle::start(fast(url, "alice", CONTENT));
    let bob = SyncHandle::start(fast(url, "bob", CONTENT));
    let carol = SyncHandle::start(fast(url, "carol", CONTENT));
    wait("clients connected", 5, || {
        session_of(&alice).is_some() && session_of(&bob).is_some() && session_of(&carol).is_some()
    });
    let t0 = Instant::now();
    for (h, t) in [(&alice, 1000.0), (&bob, 500.0), (&carol, 2000.0)] {
        h.send(SyncCommand::Anchor {
            universe_time: t,
            rate: 1.0,
        });
        h.shared.lock().unwrap().local_time = t;
    }
    let alice_session = session_of(&alice).unwrap();
    // Bob finds alice's subspace and joins it forward (a shared time-stream).
    let mut subspace = String::new();
    wait("alice's anchored subspace visible to bob", 5, || {
        let s = bob.shared.lock().unwrap();
        let Some(reg) = s.registry.as_ref() else {
            return false;
        };
        let Some(id) = reg
            .sessions
            .iter()
            .find(|x| x.id == alice_session)
            .map(|x| x.subspace_id.clone())
        else {
            return false;
        };
        let anchored = reg
            .subspaces
            .iter()
            .any(|sub| sub.id == id && sub.universe_time.unwrap_or(0.0) >= 1000.0);
        if anchored {
            subspace = id;
        }
        anchored
    });
    bob.send(SyncCommand::Join {
        subspace_id: subspace.clone(),
    });
    let mut bob_base = 0.0;
    wait("bob joined", 5, || {
        let mut s = bob.shared.lock().unwrap();
        match s.join_result.take() {
            Some(Ok(info)) => {
                bob_base = info.universe_time - t0.elapsed().as_secs_f64();
                s.local_time = info.universe_time;
                true
            }
            Some(Err(e)) => panic!("join refused: {e}"),
            None => false,
        }
    });
    let (va, vb, vc) = (mint_vessel_id(), mint_vessel_id(), mint_vessel_id());
    alice.shared.lock().unwrap().ghosts.mark_own(&va);
    bob.shared.lock().unwrap().ghosts.mark_own(&vb);
    carol.shared.lock().unwrap().ghosts.mark_own(&vc);
    alice.send(SyncCommand::Publish(Box::new(live_record(
        &va, "alice", 1000.0, 0.0,
    ))));
    bob.send(SyncCommand::Publish(Box::new(live_record(
        &vb, "bob", 1000.0, 30.0,
    ))));
    carol.send(SyncCommand::Publish(Box::new(live_record(
        &vc, "carol", 2000.0, 60.0,
    ))));
    wait("three records held", 5, || {
        let r = records(url);
        [&va, &vb, &vc].iter().all(|v| {
            r.iter()
                .any(|x| &x.vessel_id == *v && x.authority.is_some())
        })
    });
    World {
        alice,
        bob,
        carol,
        va,
        vb,
        vc,
        subspace,
        t0,
        bob_base,
        bob_frozen: false,
        bob_silent: false,
    }
}

fn adjudicator(url: &str) -> ParticipantHandle {
    ParticipantHandle::start_adjudicator(AdjudicatorConfig {
        net: fast(url, "judge", WILDCARD_CONTENT),
        tick: Duration::from_millis(20),
        log: false,
        exit_on_disconnect: None,
    })
}

/// The M4 milestone: shared active engagement, decision by decision.
#[test]
fn m4_shared_active_engagement() {
    // ---- Clause 1 — same subspace + a live push channel + exactly one
    // adjudicator. First the push channel: a rails-only server (no push
    // listener) is a legal universe in which a candidacy is never sent.
    {
        let (rails, rails_url) = server(false, None);
        let dora = SyncHandle::start(fast(&rails_url, "dora", CONTENT));
        wait("dora connected", 5, || session_of(&dora).is_some());
        dora.send(SyncCommand::Anchor {
            universe_time: 10.0,
            rate: 1.0,
        });
        let vd = mint_vessel_id();
        dora.send(SyncCommand::Publish(Box::new(live_record(
            &vd, "dora", 10.0, 0.0,
        ))));
        dora.send(SyncCommand::Candidate {
            vessel_id: vd.clone(),
            near: vec![mint_vessel_id()],
            explicit: false,
        });
        // The worker runs its commands in order: once this later publish is
        // on the wire, the candidacy before it has been handled.
        let mut marker = live_record(&vd, "dora", 11.0, 0.0);
        marker.name = "marker".into();
        dora.send(SyncCommand::Publish(Box::new(marker)));
        wait("clause 1: dora's later publish landed", 5, || {
            records(&rails_url)
                .iter()
                .any(|r| r.vessel_id == vd && r.stamp == 11.0)
        });
        let (client, _) = watcher(&rails_url);
        let probe = client
            .handshake(&NetConfig::new(&rails_url, "invite", "probe", CONTENT))
            .expect("probe handshake");
        assert!(
            probe.push_port.is_none(),
            "clause 1: a rails-only server advertises no push channel"
        );
        // Had the candidacy reached the server, dora's engagement poll would
        // read "no adjudicator registered" within a fetch period; ten periods
        // bound this negative check.
        std::thread::sleep(Duration::from_millis(500));
        {
            let d = dora.shared.lock().unwrap();
            assert!(
                !d.push_open,
                "clause 1: no push link on a rails-only server"
            );
            assert!(
                d.refusal.is_none(),
                "clause 1: the candidacy was never sent: {:?} (last_error {:?}, status {:?})",
                d.refusal,
                d.last_error,
                d.status
            );
            assert!(d.engagement.is_none());
        }
        dora.shutdown();
        rails.shutdown();
    }

    let save = std::env::temp_dir().join(format!("wi1333-m4-{}.json", std::process::id()));
    let _ = std::fs::remove_file(&save);
    let (handle, url) = server(true, Some(save.clone()));
    let mut w = setup(&url);

    // No adjudicator anywhere: mutual candidacy forms nothing, visibly.
    w.candidates(&[w.vb.as_str()], &[w.va.as_str()]);
    wait("clause 1: the no-adjudicator refusal", 5, || {
        w.tick();
        let a = w.alice.shared.lock().unwrap();
        a.refusal.as_deref() == Some("no adjudicator registered") && a.engagement.is_none()
    });
    // Clear both candidacies (they stay fresh for the candidacy window and
    // would otherwise form the engagement the moment an adjudicator appears).
    w.alice.send(SyncCommand::LeaveEngagement);
    w.bob.send(SyncCommand::LeaveEngagement);
    wait("candidacies cleared", 5, || {
        w.tick();
        w.alice.shared.lock().unwrap().refusal.is_none()
            && w.bob.shared.lock().unwrap().refusal.is_none()
    });

    // ---- Clause 2 — mutual candidacy forms. With an adjudicator registered
    // (idle in its own subspace), a one-sided candidacy forms nothing — alice
    // names bob, bob names only carol: there is no pending formation, so the
    // adjudicator is never asked to move.
    let judge = adjudicator(&url);
    wait("the adjudicator registered", 5, || {
        w.tick();
        w.adjudicator_sessions().len() == 1
    });
    let judge_home = judge.shared.lock().unwrap().subspace_id.clone();
    w.candidates(&[w.vb.as_str(), w.vc.as_str()], &[w.vc.as_str()]);
    wait("clause 2: the one-sided refusal", 5, || {
        w.tick();
        w.alice.shared.lock().unwrap().refusal.as_deref()
            == Some("no adjudicator in this subspace yet")
    });
    w.drive_for(1.0, parked);
    assert!(
        w.alice.shared.lock().unwrap().engagement.is_none(),
        "clause 2: one-sided candidacy never forms"
    );
    assert_eq!(
        judge.shared.lock().unwrap().subspace_id,
        judge_home,
        "clause 2: the adjudicator was never asked to move"
    );

    // Mutual candidacy (and carol, in her own subspace, naming alice): the
    // adjudicator moves into alice and bob's subspace and the engagement forms
    // there — carol is never part of it.
    w.bob_silent = true;
    w.carol.send(SyncCommand::Candidate {
        vessel_id: w.vc.clone(),
        near: vec![w.va.clone()],
        explicit: false,
    });
    let mut last = Instant::now() - Duration::from_secs(10);
    w.drive_until("clause 2: the engagement forms", 15, parked, || {
        if last.elapsed() > Duration::from_secs(1) {
            w.candidates(&[w.vb.as_str(), w.vc.as_str()], &[w.va.as_str()]);
            last = Instant::now();
        }
        let (a, b) = (w.engagement_id(&w.alice), w.engagement_id(&w.bob));
        let j = judge.shared.lock().unwrap();
        let j_id = j.engagement.as_ref().map(|e| e.id.clone());
        a.is_some() && a == b && a == j_id && j.subspace_id.as_deref() == Some(&w.subspace)
    });
    let first = w.alice.shared.lock().unwrap().engagement.clone().unwrap();
    let judge_session = judge_session(&judge).expect("judge connected");
    assert_eq!(
        first.subspace_id, w.subspace,
        "clause 1: one shared subspace"
    );
    let mut members: Vec<&str> = first.members.iter().map(|m| m.vessel_id.as_str()).collect();
    members.sort_unstable();
    let mut expected = vec![w.va.as_str(), w.vb.as_str()];
    expected.sort_unstable();
    assert_eq!(
        members, expected,
        "clause 1: carol's other subspace never joins"
    );
    assert!(w.carol.shared.lock().unwrap().engagement.is_none());
    assert_eq!(
        events(&w.carol, "formed"),
        0,
        "clause 1: carol never engaged"
    );
    assert_eq!(
        events(&w.alice, "formed"),
        1,
        "clause 1: one formation, no other"
    );
    assert_eq!(
        first.adjudicator, judge_session,
        "clause 1: exactly one adjudicator — the participant, moved in"
    );
    assert!(
        w.alice.shared.lock().unwrap().push_open,
        "clause 1: push link open"
    );
    assert!(
        w.bob.shared.lock().unwrap().push_open,
        "clause 1: push link open"
    );

    // Spatial sanity is the adjudicator's first duty: members whose feed puts
    // them 10 km apart are not an engagement — it dissolves, loudly. Bob has
    // sent no frame since the engagement formed, so this far one is his first
    // accepted frame (no rate-cap interval to respect), and he sends only it:
    // a stream could still be in flight when the engagement re-forms below
    // and dissolve that one too.
    w.bob.send(SyncCommand::Frame(Box::new(frame(
        &w.vb,
        w.bob_time(),
        [10_000.0, Y, 0.0],
        [0.0; 3],
    ))));
    w.drive_until("clause 2: the sanity dissolve", 10, parked, || {
        events(&w.alice, "members not within engagement range") == 1
            && events(&w.bob, "members not within engagement range") == 1
    });
    assert!(w.engagement_id(&w.alice).is_none() && w.engagement_id(&w.bob).is_none());
    w.bob_silent = false;

    // Re-formed with an honest feed.
    let mut last = Instant::now() - Duration::from_secs(10);
    w.drive_until("re-formed with a sane feed", 15, parked, || {
        if last.elapsed() > Duration::from_secs(1) {
            w.candidates(&[w.vb.as_str()], &[w.va.as_str()]);
            last = Instant::now();
        }
        let (a, b) = (w.engagement_id(&w.alice), w.engagement_id(&w.bob));
        a.is_some() && a == b && a.as_deref() != Some(first.id.as_str())
    });

    // ---- Clause 3 — live motion is an overlay, never the truth. Alice's
    // frames move her along z at a height no record carries; bob's presence
    // of her moves, while the record table and the world-save still hold
    // exactly what the holders published.
    let marked = |tau: f64| {
        (
            [0.0, Y + FRAME_MARK, tau],
            [0.0, 0.0, 1.0],
            [30.0, Y + FRAME_MARK, 0.0],
            [0.0; 3],
        )
    };
    let mut z0: Option<f64> = None;
    w.drive_until(
        "clause 3: bob sees alice's presence move",
        10,
        marked,
        || {
            let b = w.bob.shared.lock().unwrap();
            match b.presences.state_at(&w.va, b.local_time) {
                Some(s) => match z0 {
                    None => {
                        z0 = Some(s.position.z);
                        false
                    }
                    Some(z) => s.position.z > z + 0.5,
                },
                None => false,
            }
        },
    );
    let published = live_record(&w.va, "alice", 1000.0, 0.0);
    let on_wire = record(&url, &w.va);
    assert_eq!(
        on_wire.stamp, published.stamp,
        "clause 3: no frame in the record"
    );
    assert_eq!(surface_pos(&on_wire), surface_pos(&published));
    let saved_text = std::fs::read_to_string(&save).expect("world-save written");
    assert!(
        !saved_text.contains(&format!("{}", Y + FRAME_MARK)),
        "clause 3: no frame value in the world-save"
    );
    let saved = load_store(&options(true, Some(save.clone())))
        .expect("world-save loads")
        .vessels();
    let saved_alice = saved.iter().find(|r| r.vessel_id == w.va).unwrap();
    assert_eq!(
        saved_alice.stamp, published.stamp,
        "clause 3: saved = published"
    );
    assert_eq!(surface_pos(saved_alice), surface_pos(&published));
    assert_eq!(
        saved.len(),
        3,
        "clause 3: the save holds the three records only"
    );

    // ---- Clause 4 — verdicts are binding events applied by the holder.
    w.drive_until(
        "clause 4: one verdict at both members",
        10,
        approach,
        || {
            !w.alice.shared.lock().unwrap().verdicts.is_empty()
                && !w.bob.shared.lock().unwrap().verdicts.is_empty()
        },
    );
    w.drive_for(1.5, |tau| approach(tau + 2.5));
    let va_seen: Vec<Verdict> = w.alice.shared.lock().unwrap().verdicts.clone();
    let vb_seen: Vec<Verdict> = w.bob.shared.lock().unwrap().verdicts.clone();
    assert_eq!(va_seen.len(), 1, "clause 4: one verdict per contact event");
    assert_eq!(vb_seen, va_seen, "clause 4: the same verdict on both sides");
    let verdict = va_seen[0].clone();
    assert_eq!(verdict.seq, 1);
    assert_eq!(
        judge.shared.lock().unwrap().verdicts_sent,
        1,
        "clause 4: exactly one adjudicator issued it"
    );
    assert!(
        judge.shared.lock().unwrap().verdicts.is_empty(),
        "clause 4: relayed to the members, never back to the adjudicator"
    );
    assert_eq!(push_counter(&url, "verdicts_relayed"), 1);
    // A member cannot issue one.
    let mut forged = verdict.clone();
    forged.seq = 99;
    w.alice.send(SyncCommand::Verdict(Box::new(forged)));
    w.drive_until("clause 4: the forgery dropped", 5, parked, || {
        push_counter(&url, "dropped_verdict") == 1
    });
    assert_eq!(w.bob.shared.lock().unwrap().verdicts.len(), 1);
    // Single-writer: the adjudicator wrote nothing; every vessel is still
    // held by its own holder, and the holder's republish of its outcome is
    // accepted as the durable trace.
    let sessions = [
        (&w.va, session_of(&w.alice).unwrap()),
        (&w.vb, session_of(&w.bob).unwrap()),
        (&w.vc, session_of(&w.carol).unwrap()),
    ];
    let table = records(&url);
    assert_eq!(
        table.len(),
        3,
        "clause 4: the adjudicator published nothing"
    );
    for (vessel, holder) in &sessions {
        let r = table.iter().find(|r| &&r.vessel_id == vessel).unwrap();
        assert_eq!(
            r.authority.as_deref(),
            Some(holder.as_str()),
            "clause 4: holder writes"
        );
    }
    assert!(table
        .iter()
        .all(|r| r.authority.as_deref() != Some(judge_session.as_str())));
    let outcome = verdict
        .outcome_for(&w.va)
        .cloned()
        .expect("alice's outcome");
    let applied_at = w.alice_time();
    let after = live_record(&w.va, "alice", applied_at, outcome.delta_v[0]);
    w.alice.send(SyncCommand::Publish(Box::new(after.clone())));
    w.drive_until("clause 4: the holder's republish lands", 5, parked, || {
        record(&url, &w.va).stamp == applied_at
    });
    assert_eq!(surface_pos(&record(&url, &w.va)), surface_pos(&after));

    // ---- Clause 5 — a shared clock is its anchor; members keep up or drop
    // out. Bob's sim stalls (his reports stop advancing) while alice's runs:
    // he is demoted into a fresh singleton, and the engagement dissolves
    // below two. Nobody's clock is bent to his.
    let dissolved_before = events(&w.alice, "dissolved");
    w.bob_frozen = true;
    w.drive_until("clause 5: bob demoted", 15, parked, || {
        let b = w.bob.shared.lock().unwrap();
        b.push_events
            .iter()
            .any(|l| l.starts_with("demoted") && l.contains("drift budget"))
            && b.subspace_id.as_deref().is_some_and(|s| s != w.subspace)
    });
    w.drive_until("clause 5: alice's engagement dissolved", 10, parked, || {
        events(&w.alice, "dissolved") > dissolved_before
    });
    assert!(
        events(&w.alice, "demoted: over the drift budget") >= 1,
        "clause 5: alice heard bob leave by demotion"
    );
    assert_eq!(
        w.alice.shared.lock().unwrap().subspace_id.as_deref(),
        Some(w.subspace.as_str()),
        "clause 5: the shared time-stream stays put"
    );

    // Clause 3, its second half: post-engagement state is the holder's
    // record — alice republishes where she is, and that is what stands.
    let final_t = w.alice_time();
    let final_record = live_record(&w.va, "alice", final_t, 2.5);
    w.alice
        .send(SyncCommand::Publish(Box::new(final_record.clone())));
    w.drive_until("clause 3: the post-engagement record", 5, parked, || {
        record(&url, &w.va).stamp == final_t
    });
    let saved = load_store(&options(true, Some(save.clone())))
        .expect("world-save loads")
        .vessels();
    let saved_alice = saved.iter().find(|r| r.vessel_id == w.va).unwrap();
    assert_eq!(
        saved_alice.stamp, final_t,
        "clause 3: what stands is the record"
    );
    assert_eq!(surface_pos(saved_alice), surface_pos(&final_record));

    // Bob keeps up again and rejoins forward (the existing sync-forward join);
    // the participant shuts down and its session lapses.
    w.bob.send(SyncCommand::Join {
        subspace_id: w.subspace.clone(),
    });
    let mut rejoined = None;
    w.drive_until("bob rejoins the shared subspace", 5, parked, || {
        let mut s = w.bob.shared.lock().unwrap();
        match s.join_result.take() {
            Some(Ok(info)) => {
                s.local_time = info.universe_time;
                rejoined = Some(info.universe_time);
                true
            }
            Some(Err(e)) => panic!("rejoin refused: {e}"),
            None => false,
        }
    });
    w.bob_base = rejoined.unwrap() - w.elapsed();
    w.bob_frozen = false;
    judge.shutdown();
    w.drive_until("the participant's session lapsed", 10, parked, || {
        w.adjudicator_sessions().is_empty()
    });

    // A hand-driven adjudicator session joins the subspace and hosts the
    // re-formed engagement; then its own clock stalls. An adjudicator that
    // cannot hold rate cannot order events: the engagement dissolves.
    let judge2 = SyncHandle::start(fast(&url, "judge2", WILDCARD_CONTENT));
    wait("judge2 connected", 5, || session_of(&judge2).is_some());
    judge2.send(SyncCommand::Anchor {
        universe_time: 1000.0,
        rate: 1.0,
    });
    judge2.send(SyncCommand::Join {
        subspace_id: w.subspace.clone(),
    });
    let mut judge2_base = 0.0;
    w.drive_until("judge2 joined", 5, parked, || {
        let mut s = judge2.shared.lock().unwrap();
        match s.join_result.take() {
            Some(Ok(info)) => {
                judge2_base = info.universe_time - w.elapsed();
                s.local_time = info.universe_time;
                true
            }
            Some(Err(e)) => panic!("judge2 join refused: {e}"),
            None => false,
        }
    });
    judge2.send(SyncCommand::Adjudicate);
    let judge2_session = session_of(&judge2).unwrap();
    let mut last = Instant::now() - Duration::from_secs(10);
    w.drive_until("re-formed under judge2", 15, parked, || {
        judge2.shared.lock().unwrap().local_time = judge2_base + w.elapsed();
        if last.elapsed() > Duration::from_secs(1) {
            w.candidates(&[w.vb.as_str()], &[w.va.as_str()]);
            last = Instant::now();
        }
        let a = w.alice.shared.lock().unwrap().engagement.clone();
        let b = w.engagement_id(&w.bob);
        a.as_ref()
            .is_some_and(|e| e.adjudicator == judge2_session && Some(&e.id) == b.as_ref())
    });
    let over_before = events(&w.alice, "adjudicator over drift budget");
    w.drive_until(
        "clause 5: the adjudicator over budget dissolves",
        15,
        parked,
        || {
            // judge2's clock is no longer advanced: its reports fall behind.
            events(&w.alice, "adjudicator over drift budget") > over_before
                && events(&w.bob, "adjudicator over drift budget") >= 1
        },
    );
    assert!(w.engagement_id(&w.alice).is_none() && w.engagement_id(&w.bob).is_none());

    judge2.shutdown();
    w.alice.shutdown();
    w.bob.shutdown();
    w.carol.shutdown();
    handle.shutdown();
    let _ = std::fs::remove_file(&save);
}

fn judge_session(judge: &ParticipantHandle) -> Option<String> {
    match &judge.shared.lock().unwrap().status {
        SyncStatus::Connected { session_id } => Some(session_id.clone()),
        _ => None,
    }
}
