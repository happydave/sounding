# Multiplayer

Players share a universe through a server that stores and relays records and never simulates. Each player's own
game runs the physics of the craft they hold. There is no encryption: use it on a network you trust.

## Server and clients

- Run the universe server (multiplayer arc): `cargo run -p sounding_server -- --invite-token <token>` (`--addr`/`--content`/`--ttl`/`--save` optional; wire contract in `crates/server/src/router.rs` docs — protocol v3 since WI 1221: v2's first-class subspaces (detach/forward-join, WI 1201) + the FTL seam (`POST /export` serializes a held vessel out of the universe as a portable `VesselExport` artifact leaving a `Departed` marker; `POST /import` registers it id-stable into another server — proven file-level, two live servers); LAN threat model — no TLS). **Protocol v4 since WI 1331 (M4a):** the server also opens a **push channel** (a WebSocket on `--push-addr`, default the HTTP port + 1, advertised as `push_port` at handshake; same `x-session-token` header) carrying the live-motion overlay — `MotionFrame`s relayed to an engagement's members + adjudicator, and membership events — and the launch **bundles a resident adjudicator** (a `sounding_participant --adjudicate` child beside the server binary; `--no-adjudicator` opts out — no engagement can then form, and the refusal is visible; a missing binary warns loudly: build the workspace first). `--formation auto|explicit` sets the engagement formation policy (default auto-form on proximity). v3 clients still handshake as rails-only citizens. Nothing on the push channel is persisted. **M4b (WI 1332):** the bundled adjudicator also **judges contacts** between an engagement's members from the motion feed (the sim's own craft↔craft contact manifold; a closing contact exchanges a restitution impulse) and issues **one binding `verdict` per contact event** over the push channel, stamped with feed time; the server relays it to the member holders only (a member cannot forge one — dropped + counted), each holder applies its own outcome through `Command::ContactImpact` (velocity + spin into the flight body, then the breakage stress proxy under the contact force: a crushing contact destroys the craft — the session ends crashed and the usual tombstone follows) and republishes its record as the only durable trace. A verdict never writes a record; the store keeps only a last-verdict summary (`GET /engagement.last_verdict`).
- Join a shared universe (M1): set `SOUNDING_SERVER=http://<host>:8790 SOUNDING_INVITE=<token> SOUNDING_PLAYER=<name>` and run any scenario scene (e.g. `cargo run -p sounding -- scenario`); peers appear as translucent ghosts + a `peers` telemetry block — since WI 2975 each ghost is drawn where the peer is and carries a marker (a box, range and closing speed, name · owner, state), the nearest peer off screen gets an edge pointer, and `Tab` frames it in the target view; **since WI 1202 (M2b) a warp or pause detaches you into a fresh subspace** (the design's time-stream divergence rule) and a `subspaces` telemetry block reports every live subspace (derived time, rate, how far ahead, members, yours marked). **Since WI 1203 (M2 close) the registry is operable**: `F9` opens the subspace panel (times, rates, how-far-ahead, members, yours marked), `J` sync-forward joins the nearest-ahead subspace, and `POST /debug {"join_subspace":{"subspace_id":…}}` joins a named one — the local clock re-seeds forward (the resume-precedent jump), the target's rate is adopted, ghosts re-materialize at the joined time; joins are rails-scoped (held-on-pad or recovered — an active flight cannot jump its clock) and a backward join is refused loudly end to end. `dev/mp_e2e.py` automates this whole choreography end to end (WI 1205; see below). **Since WI 1220 (M3a) hand-off is operable**: `POST /debug {"claim_vessel":{"vessel_id":…}}` / `{"release_vessel":…}` / `{"transfer_vessel":{"vessel_id":…,"to_session":…}}` move a vessel's write authority through the server ledger (guard rejections — already held, sync-forward-first, unknown target — land verbatim on the F9 panel notice); the panel's VESSELS section and the `peers` block's additive `authority` field show every holder, and a foreign holder is announced on the ghost label ("held by <player>"). **Since WI 1331 (M4a) live engagement exists**: while flying in a shared rate-1 subspace, the adapter reports proximity candidacy (live peers within 2 km, judged from their presence or their last rails fix); mutual candidacy with the adjudicator present forms an **engagement** — motion frames stream at 10 Hz over the push channel and each engaged peer's ghost is posed from its dead-reckoned **presence** (smoothed; frozen + flagged past 2 s of staleness), with `· engaged` on its label and an ENGAGEMENT section on the F9 panel. Leaving happens by distance (beyond 3 km for 2 s), by warp (= detach), by landing, or by **demotion** — a member more than 2 s behind the engagement's leading member (peer-relative lag, so members that are all equally slow stay consistent; the WI 1223 drift budget) is force-detached into a fresh subspace; the panel shows each member's anchor-relative drift, e.g. `bob(+3.1s)`, and the engagement block your own lag; an adjudicator over budget or lost dissolves the engagement. `POST /debug {"engage":{}}` flags candidacy as explicit (required under `--formation explicit`); `{"disengage":{}}` leaves. The additive `engagement` telemetry block (members with presence/staleness, own drift, last event), the top-level `engagement_events` list (the recent membership events with their reasons, newest last, kept after the engagement ends — WI 1333) and the `subspaces` block's additive `member_drift`/`engagement_id` make all of it data-verifiable. Contacts between engaged craft have consequences (M4b, WI 1332; see the server above). Unset ⇒ single-player, byte-identical
- Add a headless presence peer (solo testing / CI soak): `cargo run -p sounding_netclient --bin sounding_participant -- --server http://<host>:8790 --invite <token>` — parks a blueprint craft beside the pad as a ghost peer (`--orbit` for a LEO conic; `--for <s>` bounded runs; kill = lease lapse, vessel goes stale-but-claimable). With `--adjudicate` (WI 1331) the same binary runs the **engagement adjudicator** instead: no vessel, the wildcard content identity `*`, registered with the server and **moving** to wherever a formation is pending (a fresh session anchored at that subspace's time, then a forward join); it judges spatial sanity and the motion feed and dissolves loudly on failure. `--exit-on-disconnect <s>` makes it stop once the server is gone (the bundled child's setting).

## Test harnesses

A **multiplayer e2e harness** lives at [`dev/mp_e2e.py`](../dev/mp_e2e.py) (WI 1205; M3 legs
WI 1222; M4 legs WI 1333): one command (`python3 dev/mp_e2e.py`) launches the universe server
plus two game instances and drives the whole committed-milestone choreography over their
buses — M2's warp-detach / explicit sync-forward join / ghost materialization, then M3's
hand-off (release → guarded claim → atomic transfer back, holders asserted from the `peers`
authority field) and the FTL seam (a ferry protocol session exports a released craft to a
real file and imports it into a **second universe server**; the origin keeps a `Departed`
marker and the peer's ghost despawns as its clock passes the departure), then M4's shared
active engagement (both instances relaunch fresh into one subspace, both craft launch from
one pad and engage under the server's bundled adjudicator; each bus sees the other craft move; the launch overlap lands as one contact
verdict, identical on both buses and applied by each holder; killing the adjudicator
dissolves the engagement and a replacement re-forms it; suspending one instance's process
until its peer is 3.5 s ahead gets it demoted) — asserting each step from telemetry,
dropping registry snapshots + screenshots into `tmp/mp_e2e/<stamp>/`, and printing a
per-assertion verdict (34 assertions). It refuses to start when one of its ports is already
taken. `--keep` leaves the windows running so a human can take over (`F9` panel, `J` join,
`Tab` target view;
after the M4 legs both instances are relaunched fresh on the pad in one subspace, ready to
fly one craft into the other) — the milestone gate's setup tool, not its replacement.
Without a display, run it under a virtual one (`Xvfb :93 &`, then `DISPLAY=:93`).

A **scripted fly-in** lives at [`dev/mp_flyin.py`](../dev/mp_flyin.py) (WI 3326): one command
(`python3 dev/mp_flyin.py --bin-dir <dir> --tree <dir> --commit <sha>`) launches the server and
two `play` instances in capture mode (off-screen, 60 fps; it needs a GPU host) and flies one craft
into the other with keys alone — each pilot reads its own bus's `cockpit` block and steers through
`POST /input`, so a dev build is required. After the contact both craft back off, braking at a 10°
tilt, and while the contact leans a craft past 20° it throttles back to the vertical component of
its thrust, unless it is sinking faster than 3 m/s. The run waits until each has held its retreat
point (within 3 m, under 1 m/s) for 2 s, or for at most 40 s. It passes when one contact verdict
lands identically on both buses, the pilot's marker agrees with both craft's own telemetry, and
each flown craft has held its retreat point when the phase ends, within 3 m of it and under the
guidance's 3 m/s cap. It writes `verdict.json` (every check, the marker
samples, every request the run sent, each pilot's step-by-step trace, the binaries' and tree's
digests) and a labelled sheet of both windows at finding the craft, approach, impact and after (4 s
after the impact) into `tmp/flyin/<stamp>/`, and exits 0 on a pass, 1 on a failed check, 2 when a
precondition (a taken port, a missing or non-dev binary, another process on a bus port, a slow sim)
refuses the run. Its ports are 7096 (server), 7097 (push) and 7098/7099 (the two buses).
