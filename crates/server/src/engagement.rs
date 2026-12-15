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
//!   consistent and must not be demoted for it). A member holder is judged on
//!   the lag it **accrues** (WI 2953): its time-stream's offset from the
//!   leading clock, settled the first time it is measured engaged, is its own
//!   and is kept across engagements until it leaves the stream, so a join that
//!   lands a member ahead of a slow incumbent demotes nobody. Every report
//!   extrapolates at its session's measured rate. An engaged member over the budget is
//!   **demoted** (server-side detach into a fresh singleton — the existing
//!   machinery); an adjudicator over it **dissolves** the engagement.
//!   A shared subspace's anchor is never re-based by a member's report.

use crate::store::{Session, StoreError, UniverseStore};
use sounding_sim::engagement::{
    Assignment, EngagementInfo, EngagementMember, MotionFrame, PushEvent, Verdict, VerdictSummary,
    CANDIDACY_WINDOW_S, DRIFT_BUDGET_S, FRAME_MIN_INTERVAL_S,
};
use std::collections::{BTreeMap, BTreeSet};

/// How old (s of server time) a report may be and still settle an entry offset
/// before its session's rate is measured (WI 2953): a fresh report's
/// extrapolation error is at most this times one minus the rate.
pub const FRESH_REPORT_S: f64 = 0.5;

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

    /// A session's reported time extrapolated to `now` at its measured report
    /// rate (WI 2953), or at its subspace rate until one is measured.
    fn reported_now(&self, now: f64, session_id: &str) -> Option<f64> {
        let session = self.session_by_id(session_id)?;
        let (reported, wall) = session.reported?;
        let rate = match session.report_rate {
            Some(rate) => rate,
            None => self.subspaces.get(&session.subspace)?.anchor?.rate,
        };
        Some(reported + rate * (now - wall))
    }

    /// A session's reported time extrapolated to `now` at its subspace rate:
    /// the adjudicator's basis (WI 1331), since its clock follows the members'
    /// feed and stands still between feeds, which a measured rate would read
    /// as a stall.
    fn subspace_rate_now(&self, now: f64, session_id: &str) -> Option<f64> {
        let session = self.session_by_id(session_id)?;
        let (reported, wall) = session.reported?;
        let rate = self.subspaces.get(&session.subspace)?.anchor?.rate;
        Some(reported + rate * (now - wall))
    }

    /// [`Self::reported_now`] for a session whose extrapolation can be trusted:
    /// one with a measured rate, or a report under [`FRESH_REPORT_S`] old.
    fn measured_now(&self, now: f64, session_id: &str) -> Option<f64> {
        let session = self.session_by_id(session_id)?;
        let (_, wall) = session.reported?;
        if session.report_rate.is_none() && now - wall > FRESH_REPORT_S {
            return None;
        }
        self.reported_now(now, session_id)
    }

    /// A settled session's clock net of its time-stream offset.
    fn normalised_now(&self, now: f64, session_id: &str) -> Option<f64> {
        let offset = self.session_by_id(session_id)?.stream_offset?;
        Some(self.measured_now(now, session_id)? - offset)
    }

    /// Settles a time-stream offset for each measurable member holder of the
    /// engagement that has none (WI 2953): its clock minus the largest
    /// normalised clock among the settled members, so it starts level with
    /// the leader; when none has settled yet, every measurable member settles
    /// at once against the largest of their clocks.
    fn settle_stream_offsets(&mut self, now: f64, engagement_id: &str) {
        let Some(e) = self.engagements.get(engagement_id) else {
            return;
        };
        let mut sessions: Vec<String> = e.members.iter().map(|m| m.session_id.clone()).collect();
        sessions.sort();
        sessions.dedup();
        let unsettled = |s: &String| {
            self.session_by_id(s)
                .is_some_and(|session| session.stream_offset.is_none())
        };
        let fresh: Vec<(String, f64)> = sessions
            .iter()
            .filter(|s| unsettled(s))
            .filter_map(|s| Some((s.clone(), self.measured_now(now, s)?)))
            .collect();
        if fresh.is_empty() {
            return;
        }
        let settled = sessions
            .iter()
            .filter_map(|s| self.normalised_now(now, s))
            .reduce(f64::max);
        let Some(reference) = settled.or_else(|| fresh.iter().map(|(_, t)| *t).reduce(f64::max))
        else {
            return;
        };
        for (id, t) in fresh {
            if let Some(session) = self.sessions.values_mut().find(|s| s.id == id) {
                session.stream_offset = Some(t - reference);
            }
        }
    }

    /// The engagement-relative lag — the **budget's basis** (WI 1331 live-check
    /// finding): how far a session's clock trails the engagement's leading
    /// member holder. Peer-relative, not anchor-relative: members that all run
    /// below wall speed together (occluded, throttled windows) are mutually
    /// consistent and nobody is demoted; a member slower than its peers is.
    /// For a member holder it is the lag accrued (WI 2953), net of every
    /// member's time-stream offset, at measured rates; for the adjudicator it
    /// is the plain lag at the subspace rate (WI 1331's rule). The anchor-relative
    /// [`Self::member_drift`] stays the informational registry measure. `None`
    /// until both sides are measured (and, for a member, settled).
    pub fn engagement_lag(&self, now: f64, engagement_id: &str, session_id: &str) -> Option<f64> {
        let e = self.engagements.get(engagement_id)?;
        let others = e.members.iter().filter(|m| m.session_id != session_id);
        if e.adjudicator == session_id {
            let mine = self.subspace_rate_now(now, session_id)?;
            let leader = others
                .filter_map(|m| self.subspace_rate_now(now, &m.session_id))
                .reduce(f64::max)?;
            return Some(leader - mine);
        }
        let mine = self.normalised_now(now, session_id)?;
        let leader = others
            .filter_map(|m| self.normalised_now(now, &m.session_id))
            .reduce(f64::max)?;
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
            // Engaged: the lag accrued behind the leading member (what the
            // budget judges); otherwise the anchor-relative drift.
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
        let rate = self.session_rate(token);
        if let Some(s) = self.sessions.get_mut(token) {
            s.note_report(stamp, now, rate);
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
            self.settle_stream_offsets(now, &id);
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
        self.settle_stream_offsets(now, &eid);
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
mod tests;
