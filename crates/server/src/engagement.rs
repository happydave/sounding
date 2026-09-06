//! Shared active engagement in the store (WI 1331, multiplayer M4a): the
//! ephemeral protocol state the M4 amendment adds — candidacies, engagements,
//! the adjudicator role, newest-frame slots, per-member drift, and the
//! membership-event outbox. All of it is **runtime-only** (never part of a
//! world-save) and **pure/clock-free** like the rest of the store: every op
//! takes caller-supplied monotonic seconds; frames are validated and slotted,
//! never integrated or compared spatially (the store still never simulates —
//! spatial sanity is the adjudicator's duty, a session like any other).
//!
//! Rules (design-m4 §Lifecycle, §Drift Budget; WI 1331 plan B2/B3):
//! - **Formation** opens on *mutual* candidacy (each holder names the other)
//!   inside one subspace at rate 1, only when a registered adjudicator is a
//!   member of that subspace; otherwise the formation is *pending* and every
//!   idle adjudicator is asked to move there (`assign`). No adjudicator ⇒ no
//!   engagement, and the refusal is visible on `GET /engagement`.
//! - **Leave** on detach (warp), lease expiry, a non-live/tombstone record,
//!   authority release/transfer, or an explicit leave; fewer than two member
//!   vessels ⇒ dissolve. The adjudicator leaving its subspace ⇒ dissolve.
//! - **Frames** are accepted only from a vessel's holder while it is engaged,
//!   finite, newer than the slot, and no sooner than the rate cap; every
//!   rejection is counted, never fatal to the connection.
//! - **Drift** (informational, the registry): the subspace's derived time
//!   minus the member's reported time extrapolated at the subspace rate.
//!   **The budget** judges the *engagement-relative lag* instead — how far a
//!   session trails the engagement's leading member holder (the live-check
//!   finding: members that all run below wall speed together are mutually
//!   consistent and must not be demoted for it). An engaged member over the
//!   budget is **demoted** (server-side detach into a fresh singleton — the
//!   existing machinery); an adjudicator over it **dissolves** the engagement.
//!   A shared subspace's anchor is never re-based by a member's report.

use crate::store::{Session, StoreError, UniverseStore};
use sounding_sim::engagement::{
    Assignment, EngagementInfo, EngagementMember, MotionFrame, PushEvent, Verdict, VerdictSummary,
    CANDIDACY_WINDOW_S, DRIFT_BUDGET_S, FRAME_MIN_INTERVAL_S,
};
use std::collections::{BTreeMap, BTreeSet};

/// Who may form an engagement by proximity (decision record Q1: config-owned,
/// default auto-form).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FormationPolicy {
    /// Mutual proximity candidacy is enough.
    #[default]
    Auto,
    /// Both candidacies must carry the explicit flag (a deliberate request).
    Explicit,
}

impl FormationPolicy {
    /// Parses the CLI/config spelling (`auto` | `explicit`).
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "auto" => Some(Self::Auto),
            "explicit" => Some(Self::Explicit),
            _ => None,
        }
    }
}

/// A holder's proximity report: its own vessel, the vessels it sees within
/// the envelope, whether it was an explicit request, and when (wall).
#[derive(Clone, Debug)]
pub(crate) struct Candidacy {
    pub vessel_id: String,
    pub near: Vec<String>,
    pub explicit: bool,
    pub wall: f64,
}

/// One engagement (ephemeral): the subspace it lives in, its adjudicator
/// session, its member vessels, and when it opened (universe time).
#[derive(Clone, Debug)]
pub struct Engagement {
    pub id: String,
    pub subspace: String,
    pub adjudicator: String,
    pub members: Vec<EngagementMember>,
    pub opened_at: f64,
    /// The last verdict relayed (WI 1332) — the store's only trace of one.
    pub last_verdict: Option<VerdictSummary>,
}

impl Engagement {
    fn info(&self) -> EngagementInfo {
        EngagementInfo {
            id: self.id.clone(),
            subspace_id: self.subspace.clone(),
            adjudicator: self.adjudicator.clone(),
            members: self.members.clone(),
            opened_at: self.opened_at,
        }
    }

    /// Every session that must hear this engagement's events: the members'
    /// holders + the adjudicator.
    fn audience(&self) -> Vec<String> {
        let mut out: Vec<String> = self.members.iter().map(|m| m.session_id.clone()).collect();
        out.push(self.adjudicator.clone());
        out.dedup();
        out
    }
}

/// The newest accepted frame for an engaged vessel + the wall time it landed.
#[derive(Clone, Debug)]
pub(crate) struct FrameSlot {
    pub frame: MotionFrame,
    pub wall: f64,
}

/// Push-channel counters for `GET /status` (observability NFR).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PushStats {
    pub frames_relayed: u64,
    pub dropped_rate: u64,
    pub dropped_stale: u64,
    pub dropped_non_finite: u64,
    pub dropped_not_engaged: u64,
    /// Verdicts relayed to member holders (WI 1332).
    pub verdicts_relayed: u64,
    /// Verdicts dropped: not from the engagement's adjudicator, unknown
    /// engagement, non-member vessel, or non-finite (WI 1332).
    pub dropped_verdict: u64,
}

/// Why a verdict was dropped (counted; never fatal to the connection).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VerdictDrop {
    /// The sender is not the named engagement's adjudicator (or the
    /// engagement does not exist).
    NotAdjudicator,
    /// An outcome names a vessel that is not a member.
    NotMember,
    /// A non-finite value.
    NonFinite,
}

/// Why a frame was dropped (counted; never fatal to the connection).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameDrop {
    /// Sender is not the holder of an engaged vessel.
    NotEngaged,
    /// A non-finite value.
    NonFinite,
    /// Stamp not newer than the slot's.
    Stale,
    /// Sooner than the rate cap after the last accepted frame.
    Rate,
}

/// The caller's engagement picture (`GET /engagement`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EngagementQuery {
    /// The engagement the session is a member/adjudicator of, if any.
    pub engagement: Option<EngagementInfo>,
    /// For an idle adjudicator: a pending formation to host.
    pub assignment: Option<Assignment>,
    /// Why a fresh candidacy has not formed anything (legible).
    pub refusal: Option<String>,
    /// The session's own drift behind its subspace, if measurable.
    pub drift_s: Option<f64>,
    /// The engagement's last relayed verdict (WI 1332), if engaged and any.
    pub last_verdict: Option<VerdictSummary>,
}

impl UniverseStore {
    // ----- configuration + introspection ------------------------------------

    /// Sets the formation policy (decision record Q1).
    pub fn set_formation_policy(&mut self, policy: FormationPolicy) {
        self.policy = policy;
    }

    /// The formation policy in force.
    pub fn formation_policy(&self) -> FormationPolicy {
        self.policy
    }

    /// The push listener's port, advertised at handshake (transport-owned).
    pub fn set_push_port(&mut self, port: Option<u16>) {
        self.push_port = port;
    }

    /// The advertised push port, if a listener runs.
    pub fn push_port(&self) -> Option<u16> {
        self.push_port
    }

    /// Push-channel counters.
    pub fn push_stats(&self) -> PushStats {
        self.push_stats
    }

    /// Live push connections (maintained by the transport hub).
    pub fn push_connections(&self) -> usize {
        self.push_connections
    }

    /// Transport hook: the hub reports its live connection count.
    pub fn set_push_connections(&mut self, n: usize) {
        self.push_connections = n;
    }

    /// Live engagements (clones, id order).
    pub fn engagements(&self) -> Vec<Engagement> {
        self.engagements.values().cloned().collect()
    }

    /// The engagement living in `subspace_id`, if any.
    pub fn subspace_engagement_id(&self, subspace_id: &str) -> Option<String> {
        self.engagements
            .values()
            .find(|e| e.subspace == subspace_id)
            .map(|e| e.id.clone())
    }

    /// Drains the membership-event outbox: `(target session id, event)`.
    pub fn take_events(&mut self) -> Vec<(String, PushEvent)> {
        std::mem::take(&mut self.events)
    }

    // ----- session helpers ---------------------------------------------------

    fn session_by_id(&self, session_id: &str) -> Option<&Session> {
        self.sessions.values().find(|s| s.id == session_id)
    }

    fn holder_of(&self, vessel_id: &str) -> Option<String> {
        self.records
            .get(vessel_id)
            .and_then(|s| s.record.authority.clone())
    }

    fn record_live(&self, vessel_id: &str) -> bool {
        self.records
            .get(vessel_id)
            .is_some_and(|s| s.record.live && !s.record.is_tombstone())
    }

    fn subspace_rate(&self, subspace_id: &str) -> Option<f64> {
        self.subspaces.get(subspace_id)?.anchor.map(|a| a.rate)
    }

    fn subspace_time(&self, subspace_id: &str, now: f64) -> Option<f64> {
        self.subspaces
            .get(subspace_id)?
            .anchor
            .map(|a| a.current_time(now))
    }

    /// The engagement a session takes part in (as a holder or the
    /// adjudicator), if any.
    fn engagement_of_session(&self, session_id: &str) -> Option<String> {
        self.engagements
            .values()
            .find(|e| {
                e.adjudicator == session_id || e.members.iter().any(|m| m.session_id == session_id)
            })
            .map(|e| e.id.clone())
    }

    fn is_adjudicating(&self, session_id: &str) -> bool {
        self.engagements
            .values()
            .any(|e| e.adjudicator == session_id)
    }

    fn emit(&mut self, targets: &[String], event: PushEvent) {
        for t in targets {
            self.events.push((t.clone(), event.clone()));
        }
    }

    // ----- drift (WI 1223, made operational) --------------------------------

    /// A session's drift *behind* its subspace's derived clock: derived time
    /// minus the session's reported time extrapolated at the subspace rate.
    /// `None` without a report or an anchor. Positive = behind.
    pub fn member_drift(&self, now: f64, session_id: &str) -> Option<f64> {
        let session = self.session_by_id(session_id)?;
        let (reported, wall) = session.reported?;
        let anchor = self.subspaces.get(&session.subspace)?.anchor?;
        Some(anchor.current_time(now) - (reported + anchor.rate * (now - wall)))
    }

    /// A session's reported time extrapolated to `now` at its subspace rate.
    fn reported_now(&self, now: f64, session_id: &str) -> Option<f64> {
        let session = self.session_by_id(session_id)?;
        let (reported, wall) = session.reported?;
        let rate = self.subspaces.get(&session.subspace)?.anchor?.rate;
        Some(reported + rate * (now - wall))
    }

    /// The engagement-relative lag — the **budget's basis** (WI 1331 live-check
    /// finding): how far a session's clock trails the engagement's leading
    /// member holder. Peer-relative, not anchor-relative: members that all run
    /// below wall speed together (occluded, throttled windows) are mutually
    /// consistent and nobody is demoted; a member slower than its peers is.
    /// The anchor-relative [`Self::member_drift`] stays the informational
    /// registry measure. `None` without reports on both sides.
    pub fn engagement_lag(&self, now: f64, engagement_id: &str, session_id: &str) -> Option<f64> {
        let e = self.engagements.get(engagement_id)?;
        let mine = self.reported_now(now, session_id)?;
        let leader = e
            .members
            .iter()
            .filter(|m| m.session_id != session_id)
            .filter_map(|m| self.reported_now(now, &m.session_id))
            .fold(None, |acc: Option<f64>, t| {
                Some(acc.map_or(t, |a| a.max(t)))
            })?;
        Some(leader - mine)
    }

    // ----- protocol ops ------------------------------------------------------

    /// Registers (or unregisters) the session as an adjudicator. Unregistering
    /// while adjudicating dissolves that engagement (no improvised outcomes).
    pub fn set_adjudicator(&mut self, now: f64, token: &str, on: bool) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        if let Some(s) = self.sessions.get_mut(token) {
            s.adjudicator = on;
        }
        if on {
            // A fresh idle adjudicator hears every pending formation now, not
            // at the next assignment window.
            for last in self.pending.values_mut() {
                *last = f64::NEG_INFINITY;
            }
        }
        if !on {
            if let Some(id) = self
                .engagements
                .values()
                .find(|e| e.adjudicator == session_id)
                .map(|e| e.id.clone())
            {
                self.dissolve_engagement(&id, "adjudicator unregistered");
            }
        }
        self.evaluate(now);
        Ok(())
    }

    /// A holder's proximity candidacy: it holds `vessel_id`, the vessel is
    /// flying (`live`), and its subspace runs at rate 1. Stored with the wall
    /// time; formation is evaluated immediately.
    pub fn candidate(
        &mut self,
        now: f64,
        token: &str,
        vessel_id: &str,
        near: Vec<String>,
        explicit: bool,
    ) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        if self.holder_of(vessel_id).as_deref() != Some(session_id.as_str()) {
            return Err(StoreError::NotAuthority);
        }
        if !self.record_live(vessel_id) {
            return Err(StoreError::NotLive);
        }
        let subspace = self
            .sessions
            .get(token)
            .expect("just authed")
            .subspace
            .clone();
        match self.subspace_rate(&subspace) {
            None => return Err(StoreError::NoAnchor),
            Some(rate) if rate != 1.0 => return Err(StoreError::NotRateOne { rate }),
            Some(_) => {}
        }
        let near: Vec<String> = near.into_iter().filter(|v| v != vessel_id).collect();
        if let Some(s) = self.sessions.get_mut(token) {
            s.candidacy = Some(Candidacy {
                vessel_id: vessel_id.to_string(),
                near,
                explicit,
                wall: now,
            });
        }
        self.evaluate(now);
        Ok(())
    }

    /// Explicit leave: every vessel the session holds leaves its engagement.
    pub fn leave_engagement(&mut self, now: f64, token: &str) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        if let Some(s) = self.sessions.get_mut(token) {
            s.candidacy = None;
        }
        self.session_vessels_leave(&session_id, "left", true);
        Ok(())
    }

    /// The adjudicator dissolves its engagement, naming why (spatial sanity,
    /// feed timeout — the M4a adjudicator duties).
    pub fn dissolve(&mut self, now: f64, token: &str, reason: &str) -> Result<(), StoreError> {
        let session_id = self.auth(now, token)?;
        let id = self
            .engagements
            .values()
            .find(|e| e.adjudicator == session_id)
            .map(|e| e.id.clone())
            .ok_or(StoreError::NotAdjudicator)?;
        self.dissolve_engagement(&id, reason);
        Ok(())
    }

    /// The caller's engagement picture: its engagement, a pending assignment
    /// (idle adjudicators), the legible refusal for an unformed candidacy,
    /// and its own drift.
    pub fn engagement_query(
        &mut self,
        now: f64,
        token: &str,
    ) -> Result<EngagementQuery, StoreError> {
        let session_id = self.auth(now, token)?;
        self.evaluate(now);
        let session = self.sessions.get(token).expect("just authed").clone();
        let engagement = self
            .engagement_of_session(&session_id)
            .and_then(|id| self.engagements.get(&id))
            .map(Engagement::info);
        let assignment = if session.adjudicator && !self.is_adjudicating(&session_id) {
            self.first_assignment(now)
        } else {
            None
        };
        let refusal = match (&session.candidacy, &engagement) {
            (Some(c), None) => {
                let any_adjudicator = self.sessions.values().any(|s| s.adjudicator);
                let adjudicator_here = self.subspaces.get(&session.subspace).is_some_and(|sub| {
                    sub.members
                        .iter()
                        .any(|m| self.session_by_id(m).is_some_and(|s| s.adjudicator))
                });
                if self.policy == FormationPolicy::Explicit && !c.explicit {
                    Some("formation policy is explicit — engage explicitly".to_string())
                } else if !any_adjudicator {
                    Some("no adjudicator registered".to_string())
                } else if !adjudicator_here {
                    Some("no adjudicator in this subspace yet".to_string())
                } else {
                    None
                }
            }
            _ => None,
        };
        let last_verdict = self
            .engagement_of_session(&session_id)
            .and_then(|id| self.engagements.get(&id))
            .and_then(|e| e.last_verdict.clone());
        Ok(EngagementQuery {
            engagement,
            assignment,
            refusal,
            last_verdict,
            // Engaged: the lag behind the leading member (what the budget
            // judges); otherwise the anchor-relative drift.
            drift_s: match self.engagement_of_session(&session_id) {
                Some(eid) => self.engagement_lag(now, &eid, &session_id),
                None => self.member_drift(now, &session_id),
            },
        })
    }

    /// A vessel's live-motion frame from its holder. `Ok(Ok(targets))` =
    /// accepted, relay to these sessions; `Ok(Err(drop))` = counted rejection;
    /// `Err(Unauthorized)` = the session is gone (the connection should close).
    pub fn ingest_frame(
        &mut self,
        now: f64,
        token: &str,
        frame: MotionFrame,
    ) -> Result<Result<Vec<String>, FrameDrop>, StoreError> {
        let session_id = self.auth(now, token)?;
        if !frame.is_finite() {
            self.push_stats.dropped_non_finite += 1;
            return Ok(Err(FrameDrop::NonFinite));
        }
        let engagement = self.engagements.values().find(|e| {
            e.members
                .iter()
                .any(|m| m.vessel_id == frame.vessel_id && m.session_id == session_id)
        });
        let Some(engagement) = engagement else {
            self.push_stats.dropped_not_engaged += 1;
            return Ok(Err(FrameDrop::NotEngaged));
        };
        let targets: Vec<String> = engagement
            .audience()
            .into_iter()
            .filter(|s| *s != session_id)
            .collect();
        if let Some(slot) = self.frames.get(&frame.vessel_id) {
            if frame.stamp <= slot.frame.stamp {
                self.push_stats.dropped_stale += 1;
                return Ok(Err(FrameDrop::Stale));
            }
            if now - slot.wall < FRAME_MIN_INTERVAL_S {
                self.push_stats.dropped_rate += 1;
                return Ok(Err(FrameDrop::Rate));
            }
        }
        let stamp = frame.stamp;
        self.frames
            .insert(frame.vessel_id.clone(), FrameSlot { frame, wall: now });
        if let Some(s) = self.sessions.get_mut(token) {
            s.reported = Some((stamp, now));
        }
        self.push_stats.frames_relayed += 1;
        // The frame is the finest drift report there is: check the sender now.
        if self.check_member_budget(now, &session_id) {
            return Ok(Ok(Vec::new()));
        }
        Ok(Ok(targets))
    }

    /// A contact verdict from an engagement's adjudicator (WI 1332): validated
    /// (sender is that engagement's adjudicator, every outcome names a member,
    /// all finite), summarized on the engagement, and relayed to the **member
    /// holders** — never back to the adjudicator, never into a record. The
    /// store keeps nothing else of it.
    pub fn ingest_verdict(
        &mut self,
        now: f64,
        token: &str,
        verdict: Verdict,
    ) -> Result<Result<Vec<String>, VerdictDrop>, StoreError> {
        let session_id = self.auth(now, token)?;
        if !verdict.is_finite() {
            self.push_stats.dropped_verdict += 1;
            return Ok(Err(VerdictDrop::NonFinite));
        }
        let Some(e) = self.engagements.get_mut(&verdict.engagement_id) else {
            self.push_stats.dropped_verdict += 1;
            return Ok(Err(VerdictDrop::NotAdjudicator));
        };
        if e.adjudicator != session_id {
            self.push_stats.dropped_verdict += 1;
            return Ok(Err(VerdictDrop::NotAdjudicator));
        }
        let members: Vec<&str> = e.members.iter().map(|m| m.vessel_id.as_str()).collect();
        if verdict.outcomes.is_empty()
            || verdict
                .outcomes
                .iter()
                .any(|o| !members.contains(&o.vessel_id.as_str()))
        {
            self.push_stats.dropped_verdict += 1;
            return Ok(Err(VerdictDrop::NotMember));
        }
        e.last_verdict = Some(VerdictSummary {
            seq: verdict.seq,
            universe_time: verdict.universe_time,
            impulse: verdict.impulse,
            vessels: verdict
                .outcomes
                .iter()
                .map(|o| o.vessel_id.clone())
                .collect(),
        });
        let targets: Vec<String> = e.members.iter().map(|m| m.session_id.clone()).collect();
        self.push_stats.verdicts_relayed += 1;
        Ok(Ok(targets))
    }

    // ----- evaluation --------------------------------------------------------

    /// Runs the formation, assignment, and drift rules at `now`. Called at
    /// router entry (after the lease sweep), after every accepted frame, and
    /// by the ops that change candidacy/adjudication.
    pub fn evaluate(&mut self, now: f64) {
        // Candidacies expire.
        for s in self.sessions.values_mut() {
            if s.candidacy
                .as_ref()
                .is_some_and(|c| now - c.wall > CANDIDACY_WINDOW_S)
            {
                s.candidacy = None;
            }
        }
        // Fresh, still-valid candidacies grouped by subspace (id order).
        let mut by_subspace: BTreeMap<String, Vec<(String, Candidacy)>> = BTreeMap::new();
        for s in self.sessions.values() {
            if let Some(c) = &s.candidacy {
                if self.holder_of(&c.vessel_id).as_deref() == Some(s.id.as_str())
                    && self.record_live(&c.vessel_id)
                {
                    by_subspace
                        .entry(s.subspace.clone())
                        .or_default()
                        .push((s.id.clone(), c.clone()));
                }
            }
        }
        let live_pending: BTreeSet<String> = by_subspace.keys().cloned().collect();
        self.pending.retain(|sub, _| live_pending.contains(sub));

        for (subspace, cands) in by_subspace {
            if self.subspace_rate(&subspace) != Some(1.0) {
                continue;
            }
            // Mutual pairs: each names the other (both explicit under that policy).
            let mut mutual: BTreeMap<String, String> = BTreeMap::new(); // session → vessel
            for i in 0..cands.len() {
                for j in (i + 1)..cands.len() {
                    let (sa, a) = &cands[i];
                    let (sb, b) = &cands[j];
                    let named = a.near.contains(&b.vessel_id) && b.near.contains(&a.vessel_id);
                    let allowed = match self.policy {
                        FormationPolicy::Auto => true,
                        FormationPolicy::Explicit => a.explicit && b.explicit,
                    };
                    if named && allowed {
                        mutual.insert(sa.clone(), a.vessel_id.clone());
                        mutual.insert(sb.clone(), b.vessel_id.clone());
                    }
                }
            }
            if mutual.len() < 2 {
                continue;
            }
            let member =
                |session_id: &str, vessel_id: &str, store: &UniverseStore| EngagementMember {
                    vessel_id: vessel_id.to_string(),
                    session_id: session_id.to_string(),
                    player: store
                        .session_by_id(session_id)
                        .map(|s| s.player.clone())
                        .unwrap_or_default(),
                };
            if let Some(eid) = self.subspace_engagement_id(&subspace) {
                // Join: mutual candidates not yet members.
                let present: BTreeSet<String> = self.engagements[&eid]
                    .members
                    .iter()
                    .map(|m| m.vessel_id.clone())
                    .collect();
                let joiners: Vec<(String, String)> = mutual
                    .iter()
                    .filter(|(_, v)| !present.contains(*v))
                    .map(|(s, v)| (s.clone(), v.clone()))
                    .collect();
                for (s, v) in joiners {
                    let m = member(&s, &v, self);
                    let e = self.engagements.get_mut(&eid).expect("present");
                    e.members.push(m);
                    let info = e.info();
                    let audience = e.audience();
                    let mut ev = PushEvent::named("joined");
                    ev.engagement = Some(info);
                    ev.vessel_id = Some(v);
                    self.emit(&audience, ev);
                }
                continue;
            }
            let adjudicator = self.subspaces[&subspace]
                .members
                .iter()
                .find(|m| {
                    self.session_by_id(m).is_some_and(|s| s.adjudicator) && !self.is_adjudicating(m)
                })
                .cloned();
            match adjudicator {
                Some(adjudicator) => {
                    let id = uuid::Uuid::new_v4().to_string();
                    let members: Vec<EngagementMember> =
                        mutual.iter().map(|(s, v)| member(s, v, self)).collect();
                    let engagement = Engagement {
                        id: id.clone(),
                        subspace: subspace.clone(),
                        adjudicator,
                        members,
                        opened_at: self.subspace_time(&subspace, now).unwrap_or(0.0),
                        last_verdict: None,
                    };
                    let audience = engagement.audience();
                    let mut ev = PushEvent::named("formed");
                    ev.engagement = Some(engagement.info());
                    self.engagements.insert(id, engagement);
                    self.pending.remove(&subspace);
                    self.emit(&audience, ev);
                }
                None => {
                    // Pending: ask every idle adjudicator to move here, once
                    // per window.
                    let due = self
                        .pending
                        .get(&subspace)
                        .is_none_or(|last| now - *last >= CANDIDACY_WINDOW_S);
                    if due {
                        self.pending.insert(subspace.clone(), now);
                        let idle: Vec<String> = self
                            .sessions
                            .values()
                            .filter(|s| s.adjudicator && !self.is_adjudicating(&s.id))
                            .map(|s| s.id.clone())
                            .collect();
                        if let Some(assignment) = self.assignment_for(&subspace, now) {
                            let mut ev = PushEvent::named("assign");
                            ev.assignment = Some(assignment);
                            self.emit(&idle, ev);
                        }
                    }
                }
            }
        }

        // Drift: members over the budget are demoted; an adjudicator over it
        // dissolves.
        let ids: Vec<String> = self.engagements.keys().cloned().collect();
        for id in ids {
            let Some(e) = self.engagements.get(&id) else {
                continue;
            };
            let adjudicator = e.adjudicator.clone();
            let members: Vec<String> = e.members.iter().map(|m| m.session_id.clone()).collect();
            if self
                .engagement_lag(now, &id, &adjudicator)
                .is_some_and(|d| d > DRIFT_BUDGET_S)
            {
                self.dissolve_engagement(&id, "adjudicator over drift budget");
                continue;
            }
            for session_id in members {
                self.check_member_budget(now, &session_id);
            }
        }
    }

    fn assignment_for(&self, subspace: &str, now: f64) -> Option<Assignment> {
        let anchor = self.subspaces.get(subspace)?.anchor?;
        Some(Assignment {
            subspace_id: subspace.to_string(),
            universe_time: anchor.current_time(now),
            rate: anchor.rate,
        })
    }

    fn first_assignment(&self, now: f64) -> Option<Assignment> {
        self.pending
            .keys()
            .find_map(|sub| self.assignment_for(sub, now))
    }

    /// Demotes the session if it is an engaged member over the drift budget.
    /// Returns true when a demotion happened.
    fn check_member_budget(&mut self, now: f64, session_id: &str) -> bool {
        let Some(eid) = self.engagements.values().find_map(|e| {
            e.members
                .iter()
                .any(|m| m.session_id == session_id)
                .then(|| e.id.clone())
        }) else {
            return false;
        };
        let Some(drift) = self.engagement_lag(now, &eid, session_id) else {
            return false;
        };
        if drift <= DRIFT_BUDGET_S {
            return false;
        }
        // Remove from the engagement first (others hear `left`), then detach
        // server-side into a fresh singleton, then tell the member where it is.
        let vessels: Vec<String> = self.engagements[&eid]
            .members
            .iter()
            .filter(|m| m.session_id == session_id)
            .map(|m| m.vessel_id.clone())
            .collect();
        for v in vessels {
            self.remove_member(&eid, &v, "demoted: over the drift budget", false);
        }
        if let Some(s) = self.sessions.values_mut().find(|s| s.id == session_id) {
            s.candidacy = None;
        }
        let fresh = self.detach_session_id(session_id);
        let mut ev = PushEvent::named("demoted");
        ev.subspace_id = fresh;
        ev.drift_s = Some(drift);
        ev.reason = Some("over the drift budget".into());
        self.emit(&[session_id.to_string()], ev);
        true
    }

    // ----- membership changes ------------------------------------------------

    /// Hook: a session is leaving its subspace (detach, join elsewhere, lease
    /// expiry, fresh session). Its vessels leave their engagement; if it was
    /// adjudicating, the engagement dissolves.
    pub(crate) fn session_left_subspace(&mut self, session_id: &str, reason: &str) {
        if let Some(id) = self
            .engagements
            .values()
            .find(|e| e.adjudicator == session_id)
            .map(|e| e.id.clone())
        {
            self.dissolve_engagement(&id, &format!("adjudicator {reason}"));
        }
        self.session_vessels_leave(session_id, reason, true);
        if let Some(s) = self.sessions.values_mut().find(|s| s.id == session_id) {
            s.candidacy = None;
        }
    }

    /// Hook: a vessel is no longer a live, held craft (non-live/tombstone
    /// record, authority released or transferred).
    pub(crate) fn vessel_dropped(&mut self, vessel_id: &str, reason: &str) {
        if let Some(eid) = self.engagements.values().find_map(|e| {
            e.members
                .iter()
                .any(|m| m.vessel_id == vessel_id)
                .then(|| e.id.clone())
        }) {
            self.remove_member(&eid, vessel_id, reason, true);
        }
    }

    fn session_vessels_leave(&mut self, session_id: &str, reason: &str, notify_leaver: bool) {
        let leaving: Vec<(String, String)> = self
            .engagements
            .values()
            .flat_map(|e| {
                e.members
                    .iter()
                    .filter(|m| m.session_id == session_id)
                    .map(|m| (e.id.clone(), m.vessel_id.clone()))
                    .collect::<Vec<_>>()
            })
            .collect();
        for (eid, v) in leaving {
            self.remove_member(&eid, &v, reason, notify_leaver);
        }
    }

    /// Removes one vessel from an engagement: `left` to the remaining audience
    /// (and the leaver when asked), the frame slot dropped, dissolve at < 2.
    fn remove_member(
        &mut self,
        engagement_id: &str,
        vessel_id: &str,
        reason: &str,
        notify_leaver: bool,
    ) {
        let Some(e) = self.engagements.get_mut(engagement_id) else {
            return;
        };
        let Some(pos) = e.members.iter().position(|m| m.vessel_id == vessel_id) else {
            return;
        };
        let leaver = e.members.remove(pos);
        self.frames.remove(vessel_id);
        let remaining = e.members.len();
        let info = e.info();
        let mut audience = e.audience();
        if notify_leaver {
            audience.push(leaver.session_id.clone());
        }
        let mut ev = PushEvent::named("left");
        ev.engagement = Some(info);
        ev.vessel_id = Some(vessel_id.to_string());
        ev.reason = Some(reason.to_string());
        self.emit(&audience, ev);
        if remaining < 2 {
            self.dissolve_engagement(engagement_id, "fewer than two vessels remain");
        }
    }

    fn dissolve_engagement(&mut self, engagement_id: &str, reason: &str) {
        let Some(e) = self.engagements.remove(engagement_id) else {
            return;
        };
        for m in &e.members {
            self.frames.remove(&m.vessel_id);
            // The former members must report anew: a still-fresh candidacy
            // would otherwise re-form the engagement on the next request —
            // a sanity dissolve that thrashes (the push socket test caught it).
            if let Some(s) = self.sessions.values_mut().find(|s| s.id == m.session_id) {
                s.candidacy = None;
            }
        }
        let mut ev = PushEvent::named("dissolved");
        ev.reason = Some(reason.to_string());
        ev.subspace_id = Some(e.subspace.clone());
        self.emit(&e.audience(), ev);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::store::{StoreConfig, PROTOCOL_VERSION};
    use glam::DVec3;
    use sounding_sim::frame::{FrameId, WorldPos};
    use sounding_sim::persist::CraftSubgraph;
    use sounding_sim::vessel::{mint_vessel_id, Fate, VesselRecord};
    use sounding_sim::voxel::VoxelCraft;

    fn store() -> UniverseStore {
        UniverseStore::new(StoreConfig {
            invite_token: "invite".into(),
            content_identity: None,
            lease_ttl: 30.0,
        })
    }

    fn session(store: &mut UniverseStore, now: f64, player: &str) -> (String, String) {
        store
            .handshake(now, PROTOCOL_VERSION, "invite", player, "content-a")
            .expect("handshake")
    }

    fn live_record(vessel_id: &str, owner: &str, stamp: f64, x: f64) -> VesselRecord {
        let position = WorldPos::new(FrameId::CENTRAL_BODY, DVec3::new(x, 6.0e6, 0.0));
        let mut r = VesselRecord::from_surface(
            vessel_id,
            "Craft",
            owner,
            stamp,
            position,
            CraftSubgraph::new(vessel_id, "Craft", position, VoxelCraft::new(1.0)),
        );
        r.live = true;
        r
    }

    fn frame(vessel_id: &str, stamp: f64) -> MotionFrame {
        MotionFrame {
            vessel_id: vessel_id.into(),
            stamp,
            frame: FrameId::CENTRAL_BODY,
            position: [0.0, 6.0e6, 0.0],
            velocity: [0.0, 0.0, 0.0],
            attitude: [0.0, 0.0, 0.0, 1.0],
            angular_velocity: [0.0; 3],
            controlled: true,
        }
    }

    /// Two flying holders in one rate-1 subspace + an adjudicator member.
    struct Rig {
        store: UniverseStore,
        alice: (String, String),
        bob: (String, String),
        judge: (String, String),
        va: String,
        vb: String,
        subspace: String,
    }

    fn rig(now: f64) -> Rig {
        let mut store = store();
        let alice = session(&mut store, now, "alice");
        let bob = session(&mut store, now, "bob");
        let judge = session(&mut store, now, "judge");
        store.report_anchor(now, &alice.1, 1000.0, 1.0).unwrap();
        store.report_anchor(now, &bob.1, 900.0, 1.0).unwrap();
        store.report_anchor(now, &judge.1, 800.0, 1.0).unwrap();
        let subspace = store
            .registry(now)
            .iter()
            .find(|(s, _)| s.id == alice.0)
            .unwrap()
            .0
            .subspace
            .clone();
        store
            .join(now, &bob.1, &subspace)
            .expect("bob joins forward");
        store
            .join(now, &judge.1, &subspace)
            .expect("judge joins forward");
        store.set_adjudicator(now, &judge.1, true).unwrap();
        let va = mint_vessel_id();
        let vb = mint_vessel_id();
        store
            .publish(now, &alice.1, live_record(&va, "alice", 1000.0, 0.0))
            .unwrap();
        store
            .publish(now, &bob.1, live_record(&vb, "bob", 1000.0, 100.0))
            .unwrap();
        Rig {
            store,
            alice,
            bob,
            judge,
            va,
            vb,
            subspace,
        }
    }

    fn verdict(engagement_id: &str, seq: u64, vessels: [&str; 2]) -> Verdict {
        Verdict {
            engagement_id: engagement_id.into(),
            seq,
            universe_time: 1002.0,
            contact_point: [0.5, 6.0e6, 0.0],
            normal: [-1.0, 0.0, 0.0],
            impulse: 100.0,
            outcomes: vessels
                .iter()
                .map(|v| sounding_sim::engagement::VesselOutcome {
                    vessel_id: v.to_string(),
                    delta_v: [1.0, 0.0, 0.0],
                    angular_impulse: [0.0; 3],
                    contact_force: [10.0, 0.0, 0.0],
                })
                .collect(),
        }
    }

    /// WI 1332 B1: a verdict relays only from the engagement's adjudicator,
    /// only naming members, only finite — to the member holders and never
    /// back to the adjudicator; the store keeps a summary and counts drops.
    #[test]
    fn verdicts_relay_from_the_adjudicator_only_to_the_members() {
        let mut r = rig(0.0);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.5, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let id = r.store.engagements()[0].id.clone();
        // A member forging a verdict.
        let v = verdict(&id, 1, [&r.va, &r.vb]);
        assert_eq!(
            r.store.ingest_verdict(2.0, &r.alice.1, v.clone()).unwrap(),
            Err(VerdictDrop::NotAdjudicator)
        );
        // The adjudicator naming a non-member.
        assert_eq!(
            r.store
                .ingest_verdict(2.0, &r.judge.1, verdict(&id, 1, [&r.va, "v-stranger"]))
                .unwrap(),
            Err(VerdictDrop::NotMember)
        );
        // Non-finite.
        let mut bad = v.clone();
        bad.impulse = f64::NAN;
        assert_eq!(
            r.store.ingest_verdict(2.0, &r.judge.1, bad).unwrap(),
            Err(VerdictDrop::NonFinite)
        );
        // An unknown engagement.
        assert_eq!(
            r.store
                .ingest_verdict(2.0, &r.judge.1, verdict("engage-nope", 1, [&r.va, &r.vb]))
                .unwrap(),
            Err(VerdictDrop::NotAdjudicator)
        );
        assert_eq!(r.store.push_stats().dropped_verdict, 4);
        assert_eq!(r.store.push_stats().verdicts_relayed, 0);
        assert!(r.store.engagements()[0].last_verdict.is_none());
        // The real thing: relayed to alice + bob, not the judge; summarized.
        let targets: BTreeSet<String> = r
            .store
            .ingest_verdict(2.0, &r.judge.1, v)
            .unwrap()
            .expect("accepted")
            .into_iter()
            .collect();
        assert_eq!(
            targets,
            [r.alice.0.clone(), r.bob.0.clone()].into_iter().collect()
        );
        assert_eq!(r.store.push_stats().verdicts_relayed, 1);
        let summary = r.store.engagements()[0].last_verdict.clone().unwrap();
        assert_eq!(summary.seq, 1);
        assert_eq!(summary.universe_time, 1002.0);
        assert_eq!(summary.vessels, vec![r.va.clone(), r.vb.clone()]);
        let q = r.store.engagement_query(2.5, &r.bob.1).unwrap();
        assert_eq!(q.last_verdict.map(|s| s.seq), Some(1));
        // A non-member session sees no summary.
        let carol = session(&mut r.store, 2.5, "carol");
        let q = r.store.engagement_query(2.6, &carol.1).unwrap();
        assert!(q.last_verdict.is_none());
    }

    fn events_named(events: &[(String, PushEvent)], name: &str) -> Vec<(String, PushEvent)> {
        events
            .iter()
            .filter(|(_, e)| e.name == name)
            .cloned()
            .collect()
    }

    #[test]
    fn mutual_candidacy_with_an_adjudicator_member_forms_and_one_sided_does_not() {
        let mut r = rig(0.0);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        assert!(r.store.engagements().is_empty(), "one-sided: nothing forms");
        let q = r.store.engagement_query(1.0, &r.alice.1).unwrap();
        assert!(q.engagement.is_none() && q.refusal.is_none(), "{q:?}");
        r.store
            .candidate(1.5, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let es = r.store.engagements();
        assert_eq!(es.len(), 1, "mutual candidacy forms");
        assert_eq!(es[0].subspace, r.subspace);
        assert_eq!(es[0].adjudicator, r.judge.0);
        assert_eq!(es[0].members.len(), 2);
        let events = r.store.take_events();
        let formed = events_named(&events, "formed");
        let targets: BTreeSet<&str> = formed.iter().map(|(t, _)| t.as_str()).collect();
        assert_eq!(
            targets,
            [r.alice.0.as_str(), r.bob.0.as_str(), r.judge.0.as_str()]
                .into_iter()
                .collect(),
            "formed reaches members + adjudicator"
        );
        assert_eq!(formed[0].1.engagement.as_ref().unwrap().members.len(), 2);
        // The query shows it to a member and to the adjudicator.
        let q = r.store.engagement_query(2.0, &r.judge.1).unwrap();
        assert!(q.engagement.is_some() && q.assignment.is_none());
    }

    #[test]
    fn candidacy_guards_holder_live_and_rate_one() {
        let mut r = rig(0.0);
        // Not the holder.
        assert_eq!(
            r.store
                .candidate(1.0, &r.alice.1, &r.vb, vec![], false)
                .unwrap_err(),
            StoreError::NotAuthority
        );
        // Not live: land alice's craft.
        let mut landed = live_record(&r.va, "alice", 1001.0, 0.0);
        landed.live = false;
        r.store.publish(1.0, &r.alice.1, landed).unwrap();
        assert_eq!(
            r.store
                .candidate(1.0, &r.alice.1, &r.va, vec![], false)
                .unwrap_err(),
            StoreError::NotLive
        );
        // Not rate 1: a warping singleton.
        let carol = session(&mut r.store, 1.0, "carol");
        r.store.report_anchor(1.0, &carol.1, 5000.0, 8.0).unwrap();
        let vc = mint_vessel_id();
        r.store
            .publish(1.0, &carol.1, live_record(&vc, "carol", 5000.0, 0.0))
            .unwrap();
        let err = r
            .store
            .candidate(1.0, &carol.1, &vc, vec![], false)
            .unwrap_err();
        assert_eq!(err, StoreError::NotRateOne { rate: 8.0 });
        assert!(err.msg().contains("rate 1"));
    }

    #[test]
    fn explicit_policy_requires_both_flags_and_says_so() {
        let mut r = rig(0.0);
        r.store.set_formation_policy(FormationPolicy::Explicit);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], true)
            .unwrap();
        assert!(
            r.store.engagements().is_empty(),
            "one un-flagged side: nothing"
        );
        let q = r.store.engagement_query(1.0, &r.alice.1).unwrap();
        assert_eq!(
            q.refusal.as_deref(),
            Some("formation policy is explicit — engage explicitly")
        );
        r.store
            .candidate(1.5, &r.alice.1, &r.va, vec![r.vb.clone()], true)
            .unwrap();
        assert_eq!(r.store.engagements().len(), 1, "both flagged: forms");
    }

    #[test]
    fn no_adjudicator_means_pending_assignment_and_a_visible_refusal() {
        let mut store = store();
        let alice = session(&mut store, 0.0, "alice");
        let bob = session(&mut store, 0.0, "bob");
        store.report_anchor(0.0, &alice.1, 1000.0, 1.0).unwrap();
        store.report_anchor(0.0, &bob.1, 900.0, 1.0).unwrap();
        let subspace = store.registry(0.0)[0].0.subspace.clone();
        let subspace = store
            .registry(0.0)
            .iter()
            .find(|(s, _)| s.id == alice.0)
            .map(|(s, _)| s.subspace.clone())
            .unwrap_or(subspace);
        store.join(0.0, &bob.1, &subspace).unwrap();
        let va = mint_vessel_id();
        let vb = mint_vessel_id();
        store
            .publish(0.0, &alice.1, live_record(&va, "alice", 1000.0, 0.0))
            .unwrap();
        store
            .publish(0.0, &bob.1, live_record(&vb, "bob", 1000.0, 50.0))
            .unwrap();
        store
            .candidate(1.0, &alice.1, &va, vec![vb.clone()], false)
            .unwrap();
        store
            .candidate(1.0, &bob.1, &vb, vec![va.clone()], false)
            .unwrap();
        assert!(
            store.engagements().is_empty(),
            "no adjudicator ⇒ no engagement"
        );
        let q = store.engagement_query(1.0, &alice.1).unwrap();
        assert_eq!(q.refusal.as_deref(), Some("no adjudicator registered"));
        // An idle adjudicator elsewhere is asked to move here.
        let judge = session(&mut store, 1.0, "judge");
        store.report_anchor(1.0, &judge.1, 10.0, 1.0).unwrap();
        store.set_adjudicator(1.0, &judge.1, true).unwrap();
        let q = store.engagement_query(1.5, &alice.1).unwrap();
        assert_eq!(
            q.refusal.as_deref(),
            Some("no adjudicator in this subspace yet")
        );
        let q = store.engagement_query(1.5, &judge.1).unwrap();
        let a = q.assignment.expect("pending formation assigned");
        assert_eq!(a.subspace_id, subspace);
        assert!(a.universe_time >= 1000.0 && a.rate == 1.0);
        let events = store.take_events();
        let assigns = events_named(&events, "assign");
        assert!(
            assigns.iter().any(|(t, _)| *t == judge.0),
            "assign event to the idle adjudicator"
        );
        // The adjudicator moves in (join forward) ⇒ formation completes.
        store.join(2.0, &judge.1, &subspace).unwrap();
        store
            .candidate(2.0, &alice.1, &va, vec![vb.clone()], false)
            .unwrap();
        assert_eq!(store.engagements().len(), 1);
        let q = store.engagement_query(2.0, &judge.1).unwrap();
        assert!(q.assignment.is_none(), "no longer idle");
    }

    #[test]
    fn frames_are_holder_only_engaged_only_finite_newer_and_rate_capped() {
        let mut r = rig(0.0);
        // Not engaged yet: dropped + counted.
        let out = r
            .store
            .ingest_frame(1.0, &r.alice.1, frame(&r.va, 1001.0))
            .unwrap();
        assert_eq!(out, Err(FrameDrop::NotEngaged));
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let _ = r.store.take_events();
        // Accepted: relayed to bob + the adjudicator, never back to alice.
        let targets = r
            .store
            .ingest_frame(1.1, &r.alice.1, frame(&r.va, 1001.1))
            .unwrap()
            .expect("accepted");
        let set: BTreeSet<&str> = targets.iter().map(String::as_str).collect();
        assert_eq!(
            set,
            [r.bob.0.as_str(), r.judge.0.as_str()].into_iter().collect()
        );
        // Rate cap: 20 ms later is dropped; 100 ms later is accepted.
        assert_eq!(
            r.store
                .ingest_frame(1.12, &r.alice.1, frame(&r.va, 1001.12))
                .unwrap(),
            Err(FrameDrop::Rate)
        );
        assert!(r
            .store
            .ingest_frame(1.2, &r.alice.1, frame(&r.va, 1001.2))
            .unwrap()
            .is_ok());
        // Stale stamp dropped.
        assert_eq!(
            r.store
                .ingest_frame(1.3, &r.alice.1, frame(&r.va, 1001.0))
                .unwrap(),
            Err(FrameDrop::Stale)
        );
        // Non-finite dropped.
        let mut bad = frame(&r.va, 1001.4);
        bad.velocity[0] = f64::NAN;
        assert_eq!(
            r.store.ingest_frame(1.4, &r.alice.1, bad).unwrap(),
            Err(FrameDrop::NonFinite)
        );
        // Bob cannot send alice's vessel.
        assert_eq!(
            r.store
                .ingest_frame(1.5, &r.bob.1, frame(&r.va, 1001.5))
                .unwrap(),
            Err(FrameDrop::NotEngaged)
        );
        let stats = r.store.push_stats();
        assert_eq!(stats.frames_relayed, 2);
        assert_eq!(stats.dropped_rate, 1);
        assert_eq!(stats.dropped_stale, 1);
        assert_eq!(stats.dropped_non_finite, 1);
        assert_eq!(stats.dropped_not_engaged, 2);
    }

    #[test]
    fn a_member_over_the_drift_budget_is_demoted_and_the_engagement_dissolves_below_two() {
        let mut r = rig(0.0);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let _ = r.store.take_events();
        // Bob's frames carry a stalled stamp: at wall 1.0 the subspace derived
        // time is 1001; bob keeps reporting 1000.5 as wall advances.
        assert!(r
            .store
            .ingest_frame(1.0, &r.bob.1, frame(&r.vb, 1000.5))
            .unwrap()
            .is_ok());
        assert!(r.store.member_drift(1.0, &r.bob.0).unwrap() < DRIFT_BUDGET_S);
        assert!(r
            .store
            .ingest_frame(2.0, &r.bob.1, frame(&r.vb, 1000.6))
            .unwrap()
            .is_ok());
        // At wall 4.0 bob reports 1000.7: derived 1004 − 1000.7 = 3.3 s behind.
        let out = r
            .store
            .ingest_frame(4.0, &r.bob.1, frame(&r.vb, 1000.7))
            .unwrap();
        assert_eq!(out, Ok(Vec::new()), "the demoting frame is not relayed");
        assert!(
            r.store.engagements().is_empty(),
            "one vessel left ⇒ dissolved"
        );
        let events = r.store.take_events();
        let demoted = events_named(&events, "demoted");
        assert_eq!(demoted.len(), 1);
        assert_eq!(demoted[0].0, r.bob.0);
        let fresh = demoted[0].1.subspace_id.clone().expect("fresh subspace");
        assert_ne!(fresh, r.subspace);
        assert!(demoted[0].1.drift_s.unwrap() > DRIFT_BUDGET_S);
        // Bob's session now sits in the fresh singleton, unanchored.
        let bob_row = r
            .store
            .registry(4.0)
            .into_iter()
            .find(|(s, _)| s.id == r.bob.0)
            .unwrap();
        assert_eq!(bob_row.0.subspace, fresh);
        assert!(
            bob_row.1.is_none(),
            "fresh subspace is unanchored until bob re-anchors"
        );
        // Alice and the adjudicator heard `left` then `dissolved`.
        let left = events_named(&events, "left");
        assert!(left.iter().any(|(t, _)| *t == r.alice.0));
        assert!(
            !left.iter().any(|(t, _)| *t == r.bob.0),
            "demotion does not also send the leaver `left`"
        );
        let dissolved = events_named(&events, "dissolved");
        assert!(dissolved.iter().any(|(t, _)| *t == r.judge.0));
        assert!(dissolved[0]
            .1
            .reason
            .as_deref()
            .unwrap()
            .contains("fewer than two"));
        // Frame slots are gone: alice's next frame is "not engaged".
        assert_eq!(
            r.store
                .ingest_frame(4.1, &r.alice.1, frame(&r.va, 1004.1))
                .unwrap(),
            Err(FrameDrop::NotEngaged)
        );
    }

    #[test]
    fn adjudicator_over_budget_or_leaving_dissolves_and_detach_or_landing_leaves() {
        let mut r = rig(0.0);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let _ = r.store.take_events();
        // The adjudicator's heartbeat reports a clock far behind: dissolve.
        r.store.heartbeat_at(3.0, &r.judge.1, Some(900.0)).unwrap();
        r.store.evaluate(3.0);
        assert!(r.store.engagements().is_empty());
        let events = r.store.take_events();
        assert!(events_named(&events, "dissolved")[0]
            .1
            .reason
            .as_deref()
            .unwrap()
            .contains("adjudicator over drift budget"));

        // Re-form, then alice warps (detach): she leaves; dissolve at < 2.
        r.store.heartbeat_at(3.5, &r.judge.1, Some(1003.5)).unwrap();
        r.store
            .candidate(4.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(4.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        assert_eq!(r.store.engagements().len(), 1);
        let _ = r.store.take_events();
        r.store.detach(4.5, &r.alice.1).unwrap();
        assert!(r.store.engagements().is_empty());
        let events = r.store.take_events();
        assert!(events_named(&events, "left")[0]
            .1
            .reason
            .as_deref()
            .unwrap()
            .contains("detached"));

        // Re-form (alice rejoins), then bob lands (non-live record): leaves.
        r.store.report_anchor(5.0, &r.alice.1, 1005.0, 1.0).unwrap();
        r.store.join(5.0, &r.alice.1, &r.subspace).unwrap();
        r.store
            .candidate(5.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(5.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        assert_eq!(r.store.engagements().len(), 1);
        let _ = r.store.take_events();
        let mut landed = live_record(&r.vb, "bob", 1005.5, 100.0);
        landed.live = false;
        r.store.publish(5.5, &r.bob.1, landed).unwrap();
        assert!(r.store.engagements().is_empty());
        let events = r.store.take_events();
        assert!(events_named(&events, "left")[0]
            .1
            .reason
            .as_deref()
            .unwrap()
            .contains("no longer live"));

        // Adjudicator unregistering while adjudicating dissolves.
        let mut flying = live_record(&r.vb, "bob", 1006.0, 100.0);
        flying.live = true;
        r.store.publish(6.0, &r.bob.1, flying).unwrap();
        r.store
            .candidate(6.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(6.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        assert_eq!(r.store.engagements().len(), 1);
        r.store.set_adjudicator(6.5, &r.judge.1, false).unwrap();
        assert!(r.store.engagements().is_empty());
        // A tombstone leaves too (and a dissolve op by a non-adjudicator is refused).
        assert_eq!(
            r.store.dissolve(7.0, &r.alice.1, "x").unwrap_err(),
            StoreError::NotAdjudicator
        );
        let mut tomb = live_record(&r.va, "alice", 1007.0, 0.0);
        tomb.fate = Some(Fate::Destroyed);
        r.store.publish(7.0, &r.alice.1, tomb).unwrap();
    }

    #[test]
    fn lease_expiry_leaves_and_a_third_vessel_joins_an_existing_engagement() {
        let mut r = rig(0.0);
        r.store
            .candidate(1.0, &r.alice.1, &r.va, vec![r.vb.clone()], false)
            .unwrap();
        r.store
            .candidate(1.0, &r.bob.1, &r.vb, vec![r.va.clone()], false)
            .unwrap();
        let eid = r.store.engagements()[0].id.clone();
        let _ = r.store.take_events();
        // Carol joins the subspace, flies near alice: mutual with a member ⇒ joined.
        let carol = session(&mut r.store, 1.0, "carol");
        r.store.report_anchor(1.0, &carol.1, 500.0, 1.0).unwrap();
        r.store.join(1.0, &carol.1, &r.subspace).unwrap();
        let vc = mint_vessel_id();
        r.store
            .publish(1.0, &carol.1, live_record(&vc, "carol", 1001.0, 10.0))
            .unwrap();
        r.store
            .candidate(1.5, &carol.1, &vc, vec![r.va.clone()], false)
            .unwrap();
        r.store
            .candidate(
                1.5,
                &r.alice.1,
                &r.va,
                vec![r.vb.clone(), vc.clone()],
                false,
            )
            .unwrap();
        let es = r.store.engagements();
        assert_eq!(es.len(), 1, "same engagement");
        assert_eq!(es[0].id, eid);
        assert_eq!(es[0].members.len(), 3);
        let events = r.store.take_events();
        let joined = events_named(&events, "joined");
        assert_eq!(joined[0].1.vessel_id.as_deref(), Some(vc.as_str()));
        assert!(joined.iter().any(|(t, _)| *t == r.judge.0));
        // Bob's lease lapses (last seen 1.0, TTL 30) while the others stay
        // active: he leaves; two remain, no dissolve.
        r.store.heartbeat(20.0, &r.alice.1).unwrap();
        r.store.heartbeat(20.0, &carol.1).unwrap();
        r.store.heartbeat(20.0, &r.judge.1).unwrap();
        r.store.sweep(40.0);
        let es = r.store.engagements();
        assert_eq!(es.len(), 1);
        assert_eq!(es[0].members.len(), 2);
        let events = r.store.take_events();
        assert!(events_named(&events, "left")[0]
            .1
            .reason
            .as_deref()
            .unwrap()
            .contains("lease"));
        assert!(events_named(&events, "dissolved").is_empty());
    }

    #[test]
    fn registry_rows_carry_drift_adjudicator_and_engagement() {
        let mut r = rig(0.0);
        r.store.heartbeat_at(2.0, &r.bob.1, Some(1001.0)).unwrap();
        // Derived at wall 2.0 = 1002; bob reported 1001 at wall 2.0 ⇒ 1 s behind.
        assert!((r.store.member_drift(2.0, &r.bob.0).unwrap() - 1.0).abs() < 1e-9);
        assert!(
            r.store.member_drift(2.0, &r.alice.0).is_some(),
            "the anchor report counts"
        );
        assert!(r.store.session_by_id(&r.judge.0).unwrap().adjudicator);
        assert!(r.store.subspace_engagement_id(&r.subspace).is_none());
    }
}
