//! The protocol router: pure `(method, url, token, body) → (status, body)` over
//! the store — testable without a socket (the app bus's router pattern). The
//! transport layer owns only sockets, header extraction, and the clock.
//!
//! # Wire contract (protocol v4 — 856 base, 1201 subspaces, 1221 FTL, 1331
//! engagements + the push channel)
//!
//! Auth: every route except `POST /handshake` requires the session token in the
//! `x-session-token` header. All bodies are JSON. Errors are
//! `{ "error": "<legible message>" }` with a 4xx status.
//!
//! - `POST /handshake` `{protocol_version, invite_token, player,
//!   content_identity}` → `{session_id, session_token, protocol_version,
//!   push_port?}`. Versions `3..=4` are accepted (a v3 client is a rails-only
//!   citizen); `push_port` is the push listener's port when one runs — the
//!   client builds `ws://<its server host>:<push_port>/push` itself. A
//!   `content_identity` of `"*"` (WI 1331) matches any pinned identity and
//!   never pins. Rejections: 400 version mismatch (names both), 401 bad
//!   invite, 409 content mismatch (names both).
//! - `POST /anchor` `{universe_time, rate}` — R1 anchor report (rate 0 =
//!   paused). 409 on backward sync (reported time behind previously reported).
//! - `POST /heartbeat` `{local_time?}` — lease renewal (any authenticated
//!   request also renews); `local_time` (WI 1331) is the client's subspace
//!   time, the drift basis for sessions that send no frames.
//! - `GET /registry` → `{subspaces: [{id, universe_time?, rate?,
//!   engagement_id?, members: [{session_id, player, drift_s?}]}], sessions:
//!   [{id, player, subspace_id, universe_time?, rate?, adjudicator}]}` —
//!   times derived from the anchors at the server's "now" (WI 1201); per-
//!   member `drift_s` = seconds behind the subspace's derived clock (WI 1331,
//!   additive), `engagement_id` when an engagement lives there.
//! - `POST /subspace` `{op: "detach"}` → `{subspace_id}` — leave into a fresh
//!   **unanchored** subspace; the client's next anchor declares its clock
//!   (revised in WI 1202 — a derived-time carry made warp anchors bounce). `{op:
//!   "join", subspace_id}` → `{subspace_id, universe_time, rate}` (the time
//!   the client must catch up to). Rejections: 404 unknown subspace, 409
//!   behind-target (sync-forward only) / no anchor. Self-join is an
//!   idempotent 200. Either op leaves any engagement (WI 1331).
//! - `POST /records` (body: a persist-line `VesselRecord`) → `{cursor}`.
//!   Rejections: 413 over the size cap, 400 parse, 422 non-finite (defense in
//!   depth — JSON's grammar cannot carry a non-finite float, so over this
//!   transport such a record already fails the parse as a 400), 403 not the
//!   authority, 409 stale stamp / tombstoned. A non-live or tombstone record
//!   leaves any engagement (WI 1331).
//! - `GET /records?since=N` → `{records: [...], cursor}` — exactly the records
//!   (tombstones included) changed past the cursor, oldest change first.
//! - `POST /locks` `{op: "claim"|"release"|"transfer", vessel_id, to_session?}`
//!   → `{}`. Rejections: 404 unknown vessel/target, 403 not the authority,
//!   409 already held / tombstoned / behind the record stamp (sync forward) /
//!   no anchor. A successful lock op **re-sequences** the vessel's record into
//!   the diff stream (same stamp, new authority), so every client's next
//!   `GET /records?since=` carries the holder change (WI 1220). Release and
//!   transfer leave any engagement (WI 1331).
//! - `POST /export` `{vessel_id}` → the `VesselExport` artifact JSON
//!   (WI 1221): the holding session serializes its vessel out of this
//!   universe; the stored row becomes a `Departed` tombstone stamped at the
//!   exporter's derived time (re-sequenced). Rejections: 404 unknown vessel,
//!   403 not the authority, 409 tombstoned / no anchor / exporter behind the
//!   record stamp.
//! - `POST /import` (body: a `VesselExport` artifact) → `{cursor}` (WI 1221):
//!   registers the traveling vessel id-stable, held by the importer, in the
//!   importer's subspace. Rejections: 400 protocol-version mismatch (names
//!   both), 409 content mismatch / collision / importer behind the arriving
//!   stamp / arrival behind this universe's departure marker / a tombstoned
//!   artifact, 422 non-finite.
//! - `POST /engagement` (WI 1331) `{op, ...}` → `{}`:
//!   - `{op: "candidate", vessel_id, near: [vessel ids], explicit?}` — the
//!     holder's proximity report. Mutual candidacy in one rate-1 subspace
//!     with a registered adjudicator member forms (or joins) an engagement;
//!     otherwise the formation is pending and idle adjudicators are asked to
//!     move there. Rejections: 403 not the holder, 409 not live / not rate 1
//!     / no anchor.
//!   - `{op: "leave"}` — every vessel the session holds leaves its engagement.
//!   - `{op: "adjudicate"}` / `{op: "unadjudicate"}` — register/unregister the
//!     session as an adjudicator (unregistering while adjudicating dissolves).
//!   - `{op: "dissolve", reason}` — the adjudicator dissolves its engagement
//!     (403 when not adjudicating).
//! - `GET /engagement` (WI 1331) → `{engagement: {...}|null, assignment:
//!   {subspace_id, universe_time, rate}|null, refusal: "<why>"|null, drift_s?}`
//!   — the caller's engagement, a pending formation for an idle adjudicator,
//!   the legible reason a fresh candidacy has not formed anything, and the
//!   caller's own drift.
//! - `GET /status` → `{protocol_version, sessions, subspaces, vessels, cursor,
//!   content_identity, engagements, push: {connections, frames_relayed,
//!   dropped_rate, dropped_stale, dropped_non_finite, dropped_not_engaged,
//!   verdicts_relayed, dropped_verdict}}` (authenticated — it enumerates the
//!   universe). `GET /engagement` also carries `last_verdict: {seq,
//!   universe_time, impulse, vessels}?` (WI 1332) — the store's only trace of
//!   a verdict.
//!
//! **The push channel** (WI 1331; not an HTTP route): a WebSocket on the
//! advertised `push_port`, path `/push`, authenticated by the same
//! `x-session-token` header at the upgrade (401 otherwise). Text frames carry
//! `sim::engagement::PushMessage`: `{"kind":"frame","frame":{…}}` from a
//! vessel's holder while engaged (relayed verbatim to the engagement's other
//! members + adjudicator; dropped + counted when not the holder / not engaged
//! / non-finite / stale / over the rate cap), `{"kind":"event","event":
//! {name: formed|joined|left|demoted|dissolved|assign, …}}` from the server,
//! and (WI 1332) `{"kind":"verdict","verdict":{engagement_id, seq,
//! universe_time, contact_point, normal, impulse, outcomes: [{vessel_id,
//! delta_v, angular_impulse, contact_force}]}}` — accepted only from that
//! engagement's adjudicator, naming members only, finite (else dropped +
//! counted as `dropped_verdict`), relayed verbatim to the member holders and
//! never back to the adjudicator. Nothing on it is persisted or fetchable
//! historically.

use crate::store::{StoreError, UniverseStore, PROTOCOL_VERSION};
use serde::{Deserialize, Serialize};
use sounding_sim::vessel::VesselRecord;

/// Default request-body byte cap (R4): a hostile or buggy client cannot park a
/// multi-gigabyte "craft" in every peer's fetch path.
pub const DEFAULT_SIZE_CAP: usize = 1024 * 1024;

#[derive(Deserialize)]
struct HandshakeReq {
    protocol_version: u32,
    invite_token: String,
    player: String,
    content_identity: String,
}

#[derive(Serialize)]
struct HandshakeOk<'a> {
    session_id: &'a str,
    session_token: &'a str,
    protocol_version: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    push_port: Option<u16>,
}

#[derive(Deserialize)]
struct AnchorReq {
    universe_time: f64,
    rate: f64,
}

#[derive(Deserialize, Default)]
struct HeartbeatReq {
    #[serde(default)]
    local_time: Option<f64>,
}

#[derive(Serialize)]
struct RegistrySession<'a> {
    id: &'a str,
    player: &'a str,
    subspace_id: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    universe_time: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    rate: Option<f64>,
    adjudicator: bool,
}

#[derive(Serialize)]
struct RegistryMember<'a> {
    session_id: &'a str,
    player: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    drift_s: Option<f64>,
}

#[derive(Serialize)]
struct RegistrySubspace<'a> {
    id: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    universe_time: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    rate: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    engagement_id: Option<String>,
    members: Vec<RegistryMember<'a>>,
}

#[derive(Deserialize)]
struct SubspaceReq {
    op: String,
    #[serde(default)]
    subspace_id: Option<String>,
}

#[derive(Deserialize)]
struct LockReq {
    op: String,
    vessel_id: String,
    #[serde(default)]
    to_session: Option<String>,
}

#[derive(Deserialize)]
struct ExportReq {
    vessel_id: String,
}

#[derive(Deserialize)]
struct EngagementReq {
    op: String,
    #[serde(default)]
    vessel_id: Option<String>,
    #[serde(default)]
    near: Vec<String>,
    #[serde(default)]
    explicit: bool,
    #[serde(default)]
    reason: Option<String>,
}

fn error_body(msg: &str) -> String {
    serde_json::json!({ "error": msg }).to_string()
}

fn status_for(err: &StoreError) -> u16 {
    match err {
        StoreError::ProtocolMismatch(..) => 400,
        StoreError::BadInvite | StoreError::Unauthorized => 401,
        StoreError::NotAuthority | StoreError::NotAdjudicator => 403,
        StoreError::UnknownVessel | StoreError::UnknownTarget => 404,
        StoreError::UnknownSubspace => 404,
        StoreError::ContentMismatch(..)
        | StoreError::BackwardSync { .. }
        | StoreError::StaleStamp { .. }
        | StoreError::Tombstoned
        | StoreError::AlreadyHeld
        | StoreError::ClaimBehindRecord { .. }
        | StoreError::DetachFirst { .. }
        | StoreError::JoinBehindTarget { .. }
        | StoreError::ExportBehindRecord { .. }
        | StoreError::ImportBehindStamp { .. }
        | StoreError::ImportCollision
        | StoreError::ImportBehindDeparture { .. }
        | StoreError::NotLive
        | StoreError::NotRateOne { .. }
        | StoreError::NoAnchor => 409,
        StoreError::NonFinite => 422,
    }
}

fn reject(err: StoreError) -> (u16, String) {
    (status_for(&err), error_body(&err.msg()))
}

/// Routes one request against the store. `token` is the extracted
/// `x-session-token` header value, if any; `now` is server-monotonic seconds.
pub fn handle_request(
    store: &mut UniverseStore,
    now: f64,
    method: &str,
    url: &str,
    token: Option<&str>,
    body: &str,
    size_cap: usize,
) -> (u16, String) {
    // R5: expired leases release their locks on any traffic, not only their own.
    store.sweep(now);
    // WI 1331: formation, assignment, and drift rules run on any traffic too.
    store.evaluate(now);
    // R4: the byte cap guards every parse below.
    if body.len() > size_cap {
        return (
            413,
            error_body(&format!(
                "request body of {} bytes exceeds the {size_cap}-byte cap",
                body.len()
            )),
        );
    }
    let (path, query) = match url.split_once('?') {
        Some((p, q)) => (p, q),
        None => (url, ""),
    };
    match (method, path) {
        ("POST", "/handshake") => {
            let req: HandshakeReq = match serde_json::from_str(body) {
                Ok(r) => r,
                Err(e) => return (400, error_body(&format!("malformed handshake: {e}"))),
            };
            match store.handshake(
                now,
                req.protocol_version,
                &req.invite_token,
                &req.player,
                &req.content_identity,
            ) {
                Ok((id, tok)) => (
                    200,
                    serde_json::to_string(&HandshakeOk {
                        session_id: &id,
                        session_token: &tok,
                        protocol_version: PROTOCOL_VERSION,
                        push_port: store.push_port(),
                    })
                    .expect("serializable"),
                ),
                Err(e) => reject(e),
            }
        }
        _ => {
            // Everything else is authenticated.
            let token = match token {
                Some(t) => t,
                None => return reject(StoreError::Unauthorized),
            };
            match (method, path) {
                ("POST", "/anchor") => {
                    let req: AnchorReq = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => return (400, error_body(&format!("malformed anchor: {e}"))),
                    };
                    match store.report_anchor(now, token, req.universe_time, req.rate) {
                        Ok(()) => (200, "{}".to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("POST", "/heartbeat") => {
                    let req: HeartbeatReq = if body.trim().is_empty() {
                        HeartbeatReq::default()
                    } else {
                        match serde_json::from_str(body) {
                            Ok(r) => r,
                            Err(e) => {
                                return (400, error_body(&format!("malformed heartbeat: {e}")))
                            }
                        }
                    };
                    match store.heartbeat_at(now, token, req.local_time) {
                        Ok(()) => (200, "{}".to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("GET", "/registry") => match store.auth(now, token) {
                    Ok(_) => {
                        let sessions = store.registry(now);
                        let subspaces = store.subspaces(now);
                        let session_rows: Vec<RegistrySession> = sessions
                            .iter()
                            .map(|(s, t)| RegistrySession {
                                id: &s.id,
                                player: &s.player,
                                subspace_id: &s.subspace,
                                universe_time: *t,
                                rate: subspaces
                                    .iter()
                                    .find(|(sub, _)| sub.id == s.subspace)
                                    .and_then(|(sub, _)| sub.anchor.map(|a| a.rate)),
                                adjudicator: s.adjudicator,
                            })
                            .collect();
                        let subspace_rows: Vec<RegistrySubspace> = subspaces
                            .iter()
                            .map(|(sub, t)| RegistrySubspace {
                                id: &sub.id,
                                universe_time: *t,
                                rate: sub.anchor.map(|a| a.rate),
                                engagement_id: store.subspace_engagement_id(&sub.id),
                                members: sub
                                    .members
                                    .iter()
                                    .map(|m| RegistryMember {
                                        session_id: m,
                                        player: sessions
                                            .iter()
                                            .find(|(s, _)| &s.id == m)
                                            .map(|(s, _)| s.player.as_str())
                                            .unwrap_or(""),
                                        drift_s: store.member_drift(now, m),
                                    })
                                    .collect(),
                            })
                            .collect();
                        (
                            200,
                            serde_json::json!({
                                "subspaces": subspace_rows,
                                "sessions": session_rows,
                            })
                            .to_string(),
                        )
                    }
                    Err(e) => reject(e),
                },
                ("POST", "/subspace") => {
                    let req: SubspaceReq = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => return (400, error_body(&format!("malformed subspace op: {e}"))),
                    };
                    match req.op.as_str() {
                        "detach" => match store.detach(now, token) {
                            Ok(id) => (200, serde_json::json!({ "subspace_id": id }).to_string()),
                            Err(e) => reject(e),
                        },
                        "join" => match req.subspace_id.as_deref() {
                            Some(target) => match store.join(now, token, target) {
                                Ok((id, universe_time, rate)) => (
                                    200,
                                    serde_json::json!({
                                        "subspace_id": id,
                                        "universe_time": universe_time,
                                        "rate": rate,
                                    })
                                    .to_string(),
                                ),
                                Err(e) => reject(e),
                            },
                            None => (400, error_body("join requires subspace_id")),
                        },
                        other => (
                            400,
                            error_body(&format!("unknown subspace op \"{other}\" (detach|join)")),
                        ),
                    }
                }
                ("POST", "/records") => {
                    let record: VesselRecord = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => {
                            return (400, error_body(&format!("malformed vessel record: {e}")))
                        }
                    };
                    match store.publish(now, token, record) {
                        Ok(cursor) => (200, serde_json::json!({ "cursor": cursor }).to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("GET", "/records") => {
                    let since: u64 = query
                        .split('&')
                        .find_map(|kv| kv.strip_prefix("since="))
                        .and_then(|v| v.parse().ok())
                        .unwrap_or(0);
                    match store.fetch_since(now, token, since) {
                        Ok((records, cursor)) => (
                            200,
                            serde_json::json!({ "records": records, "cursor": cursor }).to_string(),
                        ),
                        Err(e) => reject(e),
                    }
                }
                ("POST", "/locks") => {
                    let req: LockReq = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => return (400, error_body(&format!("malformed lock op: {e}"))),
                    };
                    let result = match req.op.as_str() {
                        "claim" => store.claim(now, token, &req.vessel_id),
                        "release" => store.release(now, token, &req.vessel_id),
                        "transfer" => match req.to_session.as_deref() {
                            Some(to) => store.transfer(now, token, &req.vessel_id, to),
                            None => return (400, error_body("transfer requires to_session")),
                        },
                        other => {
                            return (
                                400,
                                error_body(&format!(
                                    "unknown lock op \"{other}\" (claim|release|transfer)"
                                )),
                            )
                        }
                    };
                    match result {
                        Ok(()) => (200, "{}".to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("POST", "/export") => {
                    let req: ExportReq = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => return (400, error_body(&format!("malformed export: {e}"))),
                    };
                    match store.export(now, token, &req.vessel_id) {
                        Ok(artifact) => {
                            (200, serde_json::to_string(&artifact).expect("serializable"))
                        }
                        Err(e) => reject(e),
                    }
                }
                ("POST", "/import") => {
                    let artifact: sounding_sim::vessel::VesselExport =
                        match serde_json::from_str(body) {
                            Ok(a) => a,
                            Err(e) => {
                                return (400, error_body(&format!("malformed artifact: {e}")))
                            }
                        };
                    match store.import(now, token, artifact) {
                        Ok(cursor) => (200, serde_json::json!({ "cursor": cursor }).to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("POST", "/engagement") => {
                    let req: EngagementReq = match serde_json::from_str(body) {
                        Ok(r) => r,
                        Err(e) => {
                            return (400, error_body(&format!("malformed engagement op: {e}")))
                        }
                    };
                    let result = match req.op.as_str() {
                        "candidate" => match req.vessel_id.as_deref() {
                            Some(v) => store.candidate(now, token, v, req.near, req.explicit),
                            None => return (400, error_body("candidate requires vessel_id")),
                        },
                        "leave" => store.leave_engagement(now, token),
                        "adjudicate" => store.set_adjudicator(now, token, true),
                        "unadjudicate" => store.set_adjudicator(now, token, false),
                        "dissolve" => store.dissolve(
                            now,
                            token,
                            req.reason.as_deref().unwrap_or("adjudicator dissolved"),
                        ),
                        other => {
                            return (
                                400,
                                error_body(&format!(
                                    "unknown engagement op \"{other}\" (candidate|leave|adjudicate|unadjudicate|dissolve)"
                                )),
                            )
                        }
                    };
                    match result {
                        Ok(()) => (200, "{}".to_string()),
                        Err(e) => reject(e),
                    }
                }
                ("GET", "/engagement") => match store.engagement_query(now, token) {
                    Ok(q) => (
                        200,
                        serde_json::json!({
                            "engagement": q.engagement,
                            "assignment": q.assignment,
                            "refusal": q.refusal,
                            "drift_s": q.drift_s,
                            "last_verdict": q.last_verdict,
                        })
                        .to_string(),
                    ),
                    Err(e) => reject(e),
                },
                ("GET", "/status") => match store.auth(now, token) {
                    Ok(_) => {
                        let (sessions, vessels, cursor) = store.status_counts();
                        let push = store.push_stats();
                        (
                            200,
                            serde_json::json!({
                                "protocol_version": PROTOCOL_VERSION,
                                "sessions": sessions,
                                "subspaces": store.subspace_count(),
                                "vessels": vessels,
                                "cursor": cursor,
                                "content_identity": store.content_identity(),
                                "engagements": store.engagements().len(),
                                "push": {
                                    "connections": store.push_connections(),
                                    "frames_relayed": push.frames_relayed,
                                    "dropped_rate": push.dropped_rate,
                                    "dropped_stale": push.dropped_stale,
                                    "dropped_non_finite": push.dropped_non_finite,
                                    "dropped_not_engaged": push.dropped_not_engaged,
                                    "verdicts_relayed": push.verdicts_relayed,
                                    "dropped_verdict": push.dropped_verdict,
                                },
                            })
                            .to_string(),
                        )
                    }
                    Err(e) => reject(e),
                },
                _ => (404, error_body("no such route")),
            }
        }
    }
}
