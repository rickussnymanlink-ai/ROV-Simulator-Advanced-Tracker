# Tether Taut-Route-Solver Investigation Log

Durable, git-committed reference for the `tether-taut-route-solver` branch's
via-point routing / tether-visual investigation history. Written so a future
session (or future chat, with no memory of this conversation) can read full
context directly from disk instead of depending on conversation history.

Scope: `GODOT_PROJECT/grl-rov-simulator/scripts/tms.gd` (and its debug
harness, `scripts/_debug_rope_test.gd`) — the tether/rope simulation, via-
point routing (both the DEFAULT router `_find_via_points` and the NEW
solver `find_taut_via_points_sag_aware`), and the shared safety-pass
correction code both routers drive through.

Each section below covers one commit (or, for the latest entry, one
diagnostic-only session), in chronological order.

---

## c627a7c — Bounded plate multi-via-point insertion (2026-07-28)

**Found:** `find_taut_via_points_sag_aware` places exactly one via-point per
member by design. For large plate-like members (TopFrameCollision /
BasePlatformCollision), a single via-point is sometimes architecturally
insufficient — DEFAULT's own leg-by-leg walk incidentally compensates by
re-discovering and inserting the same member up to 4 times across its own
outer rounds; the new solver's `represented_members` gate deliberately
prevents that same re-discovery, so a residual crossing (confirmed real via
exact-intersection math, not a sampling artifact) could never get a second
via-point.

**Fixed:** `_first_exact_crossing_in_leg` now returns `via_points` (plural)
instead of a single point. New `_bounded_plate_via_point_insertion`:
re-tests both resulting sub-legs against the raw (unmargined) box after the
first via-point is placed; if still crossing, inserts one more via-point on
the worst sub-leg using the same two-step mechanism (exact crossing point +
`_closest_point_on_box_boundary_3d` refinement). Capped at
`PLATE_VIA_POINT_INSERTION_CAP` (3) total via-points per member — a fixed
loop-count bound, not a while-loop chasing full convergence. For
posts/edges (non-plate), still always exactly one point, byte-identical to
prior behavior.

**Before/after numbers:** All 5 characterized regression scenarios
(TMS post default/off-center, TMS topframe, Manifold topframe, Manifold
baseplate) — clearance values **bit-for-bit identical** before/after
(e.g. TMS post default `0.00000049173832m` both ways), confirmed via git
stash. Confirmed strict no-op for the existing regression battery.

**NOT fixed / still open:** Attempted to reproduce the actual worst
recorded negative reading from that session's own flight log
(`-0.0005m`, ManifoldStructure TopFrameCollision) using the real logged
position/tether length — every reconstruction, including additional
off-center/corner/edge-grazing variants, produced `new_solver_via_points=1`
— **this fix's insertion loop did not trigger for any of them.** The
actual bad readings were sub-millimeter, right at this check's own
numerical precision, not a large enough residual crossing to register.
**This fix likely does not resolve that specific session's own bad
readings** — disclosed honestly rather than claimed as a fix. Separately
confirmed (via hand-constructed adversarial test legs, not part of the
deliverable) that the insertion mechanism itself is correct and can be
exhausted (3-cap reached, still crossing on a sub-leg) without falsely
claiming success.

**Testing gotchas:** `--rope-test-obstacle` hung (0 output, killed via
timeout) — a pre-existing, not-this-branch's-fault environment issue.
Workaround used throughout this era of the branch: reproduce the same 5
scenarios manually via plain `--rope-test` with the exact
`--rope-test-offset`/`--rope-test-slack` values `--rope-test-obstacle`
computes internally.

---

## 11de55d — Live-clearance-driven via-point trigger (2026-07-29)

**Found:** `find_taut_via_points_sag_aware`'s Phase A tests an IDEALIZED,
quasi-static reference catenary (`CatenarySolver.leg_crosses_box_exact`)
for crossings. That idealized curve is a different geometric object from
the actual, physics-simulated, already-rendered rope
(`live_clearance_meters`/`live_clearance_member_name`, measured against the
real `_rope_points`) — confirmed the two can disagree by more than
`CROSSING_DETECTION_MARGIN_METERS` (0.3m): the live rope sat 0.21–0.27m
from ManifoldStructure PostBackLeftCollision for **19 continuous seconds**
(`manual_flight_log_20260728_210439.txt`, t=502.6–521.6s) while Phase A's
own crossing test never once fired, because the idealized curve genuinely
never entered the margined box on its own terms.

**Fixed:** New Phase C (runs after Phase B, not between A and B — see bug
#1 below): if `live_clearance_member_name` names a member not in the FINAL
via-point list, and `live_clearance_meters` has stayed under the crossing
margin for `LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES` (5, ~80ms at 60fps)
consecutive calls, forces a via-point for it via
`_try_live_clearance_triggered_insertion` (two-tier placement reusing
existing helpers, no new geometry).

**Two bugs found and fixed during this task's own validation:**
1. Phase C originally ran between Phase A and Phase B — Phase B's own
   removal criterion (`_polyline_curve_clear`, the same idealized-curve
   test as Phase A) necessarily judged the fresh insertion "safe to
   remove" for the exact same reason Phase A never found it, silently
   undoing Phase C's work before the caller ever saw it. Fixed by moving
   Phase C to run strictly after Phase B.
2. Phase C originally reset its debounce streak to 0 immediately after
   every firing, forcing a fresh 5-call wait before the next insertion —
   since every call rebuilds `via_points` from scratch, this made the
   post via-point flicker in/out on a 1-in-5 duty cycle. Fixed by only
   resetting when the underlying live-clearance condition itself stops
   qualifying.

**Before/after numbers:** Reconstructed the exact 19s-stagnant repro
(offset `-1.25,-13.88,-50.55`, slack `8.73`, TMS world origin `(0,-25,20)`).
BEFORE: `via_point_members` stayed `["ManifoldStructure TopFrameCollision"]`
for the entire 25s test — the post never got a via-point, reproducing the
bug exactly. AFTER: `via_point_members` becomes `["ManifoldStructure
PostBackLeftCollision", "ManifoldStructure TopFrameCollision"]` from t=1.0s
onward and holds for the full run (20s / 15s), checked at every logged
tick. All 5 c627a7c-characterized scenarios: `diff_ticks=0`, bit-for-bit
identical to pre-fix baseline via git stash.

**Scope confirmed:** `git diff --numstat` = 310 insertions / 0 deletions;
every hunk confirmed (by location, not just intent) to be new state or
inside `find_taut_via_points_sag_aware` — `_find_via_points`/
`_first_crossing_in_segment` (DEFAULT's own path) untouched.

**Testing gotchas:** `--rope-test-obstacle` still hung (same pre-existing
issue as c627a7c). Test-only instrumentation added to
`_debug_rope_test.gd` during debugging was reverted before commit — not
part of the diff.

---

## 27fdb6d — Via-point flicker fix: Phase A hysteresis + softer Phase C reset (2026-07-29)

**Found:** A hybrid flicker mechanism, entirely on the new solver's own
path:
1. Phase A's own exact/bisection crossing test sits right on a coin-flip
   for certain borderline geometries — confirmed via headless
   `--rope-test-sweep` repro + temporary per-phase tracing: the SAME
   member's crossing result toggled true/false call-to-call against an
   UNCHANGED `reference_force` with only a few cm of ROV drift, while the
   actual physics-simulated rope's own clearance to that member stayed
   steady. Pre-existing behavior, not introduced by 11de55d — previously
   invisible since nothing depended on Phase A holding steady frame-to-
   frame.
2. Phase C's streak-reset rule reset a member's progress to 0 any time
   that member was ALSO represented by Phase A/B that same call —
   including a single-call, transient Phase A flicker — forcing a full
   5-call rebuild before Phase C could next cover the gap Phase A leaves.
   Phase A's churn repeatedly wiped Phase C's progress, giving a WORSE
   combined flicker than either alone.

**Fixed (both together — either alone left residual flicker, confirmed
empirically):**
- `PHASE_A_DROP_HYSTERESIS_METERS` (0.05m): for a member the PREVIOUS
  call's final via-point list already contained, stacks this margin onto
  BOTH the margined and raw box tests (not just as a third fallback tier —
  first attempt, third-tier-only, measured **zero improvement**, 0/756
  attempts, because the actual coin-flip for the confirmed repro's
  geometry sits at the MARGINED tier's own boundary, not the raw one).
- `_update_live_clearance_trigger_streak` no longer resets on "member
  becomes represented some other way" — only when the underlying live-
  clearance condition itself stops qualifying.

**Before/after numbers:** Flicker repro (offset `-1.36,-17.5,-48.73`
slack `7.465`, sweep to `-1.24,-17.5,-44.95` over 41.2s): **71 flicker
events before → 0 after**, on the exact same repro. `live_clearance_meters`
minimum identical before/after (0.1958m), never penetrated either way —
this fix changes via-point-LIST stability only, not rope physics. All 5
c627a7c-characterized scenarios: PASS, `diff_ticks=0`. 19s-stagnant repro
still resolves, now even faster (t=0.2s vs t=1.0s). A same-day 0.12m-dip
repro: engages at t=0.073s, zero flicker for 20s.

**Scope confirmed:** Every hunk confirmed by location to be new state or
inside `find_taut_via_points_sag_aware`/`_first_exact_crossing_in_leg` —
DEFAULT's own path untouched.

---

## 7ae1830 — Ease margined-tier safety-pass corrections (2026-07-31)

**⚠ SHARED CODE:** `_apply_wrap_safety_pass` is used by BOTH routers
(DEFAULT and NEW SOLVER, whichever is driving) — unlike the three prior
commits, this is **not** new-solver-only.

**Found:** Prior diagnostic work (no code changed) found the reported
"pull to a side, jump into structure, re-align" visual pattern is identical
under both routers, because both drive the same `_simulate_rope` pipeline.
Root cause: `_apply_wrap_safety_pass`'s per-point/per-segment loops applied
their full correction unconditionally, in one step, the instant a
point/segment was found penetrating the MARGINED box — correct (never lets
the rope penetrate) but visible as a snap, since only the end-of-frame
result is rendered.

**Fixed:** When a point/segment penetrates the MARGINED box but NOT the
RAW box, only `WRAP_SAFETY_MARGIN_EASE_FRACTION` (0.35) of the correction
is applied per real frame, gated to at most one eased step per point/
segment per call. The remaining distance carries over via `_rope_points`
itself, producing a per-frame geometric decay instead of an instant jump.
**Hard safety floor unchanged:** anything ALSO penetrating the RAW box
still gets the full, immediate, unconditional correction; the independent
raw-surface hard-safety-net pass at the end of the function is completely
untouched. `_apply_structure_collision` deliberately left unconditional
(confirmed no margined-vs-raw distinction to ease there).

**Before/after numbers (both routers, driving=NO/YES):** Reconstructed
sawtooth repro (offset `-1.3,-13.9,-50.5`, slack=10, current 2 m/s flipping
every 3s): peak single-frame point jitter `1.3507m → 1.0476m` (driving=NO,
−22%) and `1.5766m → 0.7960m` (driving=YES, −50%); the pre-fix run also
briefly registered the WRONG member mid-transition, which the eased run no
longer does. `min_clearance_seen` never regresses (`0.2451→0.2448` /
`0.2410→0.2408`, unchanged within noise, never negative). Manifold-topframe
current-approach: max jitter `1.4040m → 1.0794m`, `min_clearance_seen`
improves `1.0560m → 1.1486m`. Full 5-scenario battery: no negative
clearance in any run; the current-flip scenario's own
`max_jitter_seen=15.4914` is bit-for-bit identical before/after (a
pre-existing full-reroute reconfiguration on 180° current reversal,
unrelated to this change).

**Testing gotchas:** `safety_pass_engaged_count` rises as expected (more,
smaller corrections instead of fewer, larger ones) — not a regression.

---

## f41775c — Cluster-floored piecewise-catenary split (2026-07-31)

**⚠ SHARED CODE:** `_compute_piecewise_split_multi` is used by
`_simulate_rope`'s reference-curve/reseed blocks (both routers) and by
`_find_via_points`' own trial-sizing (DEFAULT router). Does **not** touch
the new solver's own internal insertion/removal machinery.

**Found (different mechanism from 7ae1830):** Investigated a reported
stationary-payout scenario (Position+Depth Hold, current=0, tether
slack-only payout ~56m→58m) where a smooth catenary over
ManifoldStructure's TopFrameCollision developed a growing kink as slack
increased, in both routers identically. Root cause traced and confirmed
(not guessed): `_find_via_points`' own leg-by-leg walk can legitimately
re-discover and re-insert the SAME member several times while converging
on a full escape from one wide plate crossing — confirmed via
`[LEG_SPLIT_DEBUG]` that this repro produced FOUR via-points against
TopFrameCollision, 0.14–0.29m apart. `_compute_piecewise_split_multi`'s
plain formula treats every leg (including these tiny same-member ones) as
an equally real, independently-sagging span competing for the same fixed
slack pool — confirmed this measurably starves the real legs on either
side of the cluster.

**Fixed:** New `_compute_piecewise_split_multi_cluster_floored` gives every
same-member cluster's own internal legs exactly their own straight-line
distance (zero extra slack), allocates 100% of remaining slack to the real
legs proportionally. Reduces to the original formula byte-for-byte when no
cluster exists. Wired into the 2 live call sites in `_simulate_rope` plus
`_find_via_points`' own trial-sizing call. An existing but previously-
unwired cosine-based alternative (`_compute_piecewise_split_multi_local_
weighted`) was tried first and confirmed to do nothing here, which
motivated building the floored version instead.

**HONEST RESULT — NOT a full fix:** Verified via
`--rope-test-incremental-payout` that this fix does **not** eliminate the
reported kink (`max_kink_angle_deg` materially unchanged, peak still
~60–61° at tether_length=57.4m). Traced further via `--tether-debug`
directly on the LIVE `_apply_segment_wrap_correction` pass: the actual
dominant mechanism is that adjacent LIVE rope segments can settle into a
STABLE equilibrium on DIFFERENT escape axes against the same wide plate
(segment 20 persistently correcting along Z, adjacent segment 21 along X,
both steady, never converging) — a per-point/per-segment "nearest edge"
choice independent of via-point count or reference-curve quality entirely
(confirmed still present with only ONE via-point). This became the target
of the NEXT commit, ce12bad.

**Tried and reverted:** Collapsing `_find_via_points`' own consecutive
same-member via-points down to the latest one reduced route length as
intended but did NOT reliably reduce kink angle, and measurably regressed
it at some tether lengths (e.g. 55.6m: 15.8→26.3°) — reverted rather than
kept as a net-mixed change.

**Correction to a prior report (disclosed honestly):** Re-verifying the
current-flip scenario for this task turned up a labeling error in
7ae1830's own report — the peak-jitter numbers quoted there actually came
from the SEPARATE `--rope-test-jitter` repro at the same offset, not the
current-flip test described in the surrounding prose. Re-measured directly:
current-flip `max_jitter_seen` is `2.0842/2.0933/2.0933` across
27fdb6d/7ae1830/this commit — essentially unchanged by either fix. The
underlying jitter-mode numbers were measured correctly; only their prose
description was mislabeled.

---

## ce12bad — Plate-edge escape-axis consistency per member per frame (2026-07-31)

**⚠ SHARED CODE:** Every touched function (`_compute_segment_wrap_
correction`, `_apply_segment_wrap_correction`, `_apply_wrap_safety_pass`'s
3 internal loops, `_apply_wrap_correction_to_curve`, `_closest_point_on_
box_boundary_3d`) runs unconditionally every frame regardless of which
router is driving. Does NOT touch `find_taut_via_points_sag_aware`.

**Found (root cause confirmed in f41775c):**
`_closest_point_on_box_boundary_3d`'s decisive wide-axis-escape branch
chose which edge of a plate to route toward using THIS POINT's own local
distance to each edge. Two adjacent rope points/segments straddling the
same plate's CORNER region can each have a different nearer edge purely by
their own local position, so they'd pick DIFFERENT escape axes
independently even though both are being corrected against the exact same
box in the same frame.

**Fixed:** Reused the file's own existing tie-break principle (prefer
whichever wide axis the tether's actual path travels LESS along, from the
2026-07-21 Manifold "too centered" fallback) and applied it to the
decisive-edge branch too, gated on receiving a real `path_direction_local`
(falls back to the original per-point tie-break otherwise, so untouched
callers keep their exact prior behavior). Made every live correction
function supply the SAME direction for every point/segment touching a
given member THIS FRAME (the tether's own overall anchor→end vector,
computed once per call, not any one point's local neighbor-delta).

**Before/after numbers (`--rope-test-incremental-payout`, offset
`-0.8,-15.5,-46.0`, tether 55m→58m→55m):** Confirmed via `--tether-debug`
that the previously-disagreeing segments now ALL correct along the same
axis every iteration. driving=NO: peak `max_kink_angle_deg` `61.5° (at
57.4m) → 51.7° (at 55.8m)`, ~16% peak reduction, and **at the exact
diagnosed location (57.4m) the kink dropped 61.5° → 29.6°, a ~52%
reduction there specifically**. driving=YES: peak `59.2° → 54.0°`, ~9%
reduction.

**HONEST RESULT — substantially reduced, NOT eliminated:** The targeted
mechanism (adjacent-point axis disagreement) is confirmed fully resolved
by direct debug inspection, and segment-length uniformity is visibly
better. But a DIFFERENT, related mechanism now dominates the remaining
kink: a discontinuity at the "decisive edge escape vs. too-centered"
threshold (`PLATE_EDGE_ROUTE_MAX_RATIO`) — a point just inside that
threshold gets a full edge push while its immediate neighbor just outside
it doesn't, producing its own sharp bend independent of axis choice. **A
genuinely separate root cause, flagged as follow-up, not yet fixed** —
see OPEN ITEMS below.

**Testing gotcha (important, confirmed this task):** **The current-flip
scenario at offset `-1.3,-13.9,-50.5` is NON-DETERMINISTIC** — 4 fresh
back-to-back runs of UNCHANGED code produced `max_jitter_seen`
`2.09/2.63/3.01/2.20`, a ~44% spread. Isolated by testing the calm
baseline (bit-for-bit identical ×3) and the incremental-payout repro
(bit-for-bit identical ×6) fresh this task — both fully deterministic,
confirming the non-determinism is specific to that one unfrozen,
continuously-driven, near-bifurcation scenario, not a general
engine/harness property. **Do not use that specific scenario for
single-run before/after claims.**

**Regression battery:** Calm baseline and TMS-post current-approach
bit-for-bit unchanged. Manifold-topframe current-approach shifted as
expected (this scenario directly exercises plate-escape routing),
comfortably positive throughout. Current-flip stability (the standard
25,-2,0 battery offset, distinct from the non-deterministic one above):
bit-for-bit identical across 5 fresh repeat runs. No negative clearance,
no penetration, anywhere.

---

## 7e8dfad — Give new solver's via-point placement the same margin default's has (2026-07-31)

**NEW-SOLVER-ONLY**, confirmed by hunk inspection: every touched function
(`_try_live_clearance_triggered_insertion`, `_first_exact_crossing_in_leg`,
`_bounded_plate_via_point_insertion`) is reachable only from
`find_taut_via_points_sag_aware`.

**Found (confirmed in a prior diagnostic-only task):** DEFAULT's own
`_first_crossing_in_segment` always places its via-point with margin =
`tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS` (0.35m). New
solver's own placement used a smaller, INCONSISTENT margin across three
call sites — `_first_exact_crossing_in_leg` used whichever detection tier
caught the crossing (0.3m or ~0m) as the placement target too;
`_bounded_plate_via_point_insertion` used bare raw half_extents (0m);
`_try_live_clearance_triggered_insertion` used bare raw half_extents in
BOTH its own tiers. All three also had a non-plate-member gap: the
boundary-clamp helper was only ever called for plate members, so a
post-like member fell through to a completely un-clamped point.

**Fixed:** One `placement_half_extents` local per function (half_extents +
tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS, matching DEFAULT's
own combination exactly), used unconditionally (not gated on
`is_plate_like`) for every placement call. Detection tiers left
UNCHANGED — a separate concern (whether a crossing exists) from where the
resulting via-point sits.

**HONEST RESULT — fix is correct, does NOT resolve the reported flicker:**
Reproduced the exact live-flight-log flicker (previously only seen in an
archived log) via a headless settling-transient repro
(`--rope-test-sweep-to`/`--rope-test-sweep-fixed-length`, tether fixed at
56.17m, ROV sweeping along the same depth-only path the log showed, over
~18s). Confirmed a purely static/frozen position at this offset/tether
NEVER flickered before or after — the flicker is tied to the position
still actively settling, not the final resting point. BEFORE and AFTER
this fix show statistically indistinguishable via-point-membership
sequences (before: `55/104/3/12/6/72` across six observed configurations
over 252 samples; after: `55/105/2/12/10/68`) — **the flicker is not
eliminated or meaningfully reduced by this fix.** Root-caused why:
placement margin only changes WHERE an already-decided via-point sits, not
WHETHER/WHEN one gets inserted or removed — this fix was never going to
touch the decision-level oscillation. `new_solver_clearance`'s near-zero
reading rate dropped modestly (116/252 → 100/252, ~14%) but the dominant
exact-zero mode persisted almost unchanged — a real but small effect, not
a fix.

**Follow-up flagged (became the target of d791366):** The actual flicker
mechanism lives in the crossing-DETECTION/insert-remove decision logic
(`CatenarySolver.leg_crosses_box_exact`'s own tiers, `PHASE_A_DROP_
HYSTERESIS_METERS`, and/or Phase C's own removal criteria) reacting to a
still-slowly-settling position — not placement margin. Recommended next
step: reproduce via the same sweep method and instrument the detection
tiers directly.

**Regression battery:** All prior-baseline scenarios unchanged within
established noise, both routers, no negative clearance anywhere.

---

## d791366 — Phase A2 real-time drop-grace for settling flicker (2026-08-03)

**NEW-SOLVER-ONLY**, confined to `find_taut_via_points_sag_aware` and its
own cross-call state, gated behind `taut_solver_parallel_enabled` — DEFAULT
router untouched. `tms.gd` is shared, but no existing code path/line was
modified, only additive new blocks (130 insertions, 0 deletions).

**Found:** Root-caused via live `--rope-test-sweep-fixed-length` tracing
with a new dedicated `--flicker-trace` diagnostic flag (added this task,
kept in permanently, same "silent unless flagged" convention as
`--tether-debug`): Phase A's crossing test re-derives via-point membership
from scratch every call, and the existing `PHASE_A_DROP_HYSTERESIS_METERS`
(0.05m) is far too small to survive REAL per-call ROV displacement at
realistic transit speeds combined with an observed idle-tick rate as low
as ~8 calls/sec during geometrically busy windows — a member whose
idealized curve grazes a nearby obstacle for one call gets dropped again
the very next call, cascading into the reported multi-config via-point-
list churn. Directly observed in trace output: `ManifoldStructure
PostBackLeftCollision` inserted then dropped one call later, then
`Valve6GuardCollision` similarly.

**Fixed:** Phase A2 — a REAL-TIME (`Time.get_ticks_msec()`, not call-count)
grace period letting a recently-represented member survive up to 1.5s of
consecutive Phase A failures before actually dropping, reusing Phase C's
existing placement fallback (`_try_live_clearance_triggered_insertion`).
Phase B's own removal criterion still gets final say on whether a
grace-bridged via-point is genuinely needed. **A first version used a
fixed consecutive-CALLS count (3) instead of time — A/B-tested via a
scripted `--rope-test-sweep-oscillate` repro and found it gave ZERO
measurable improvement**, because idle-tick rate swings with CPU load, so
a call-count threshold's real bridging TIME is unpredictable and often
near-zero. Replaced with the time-based version, disclosed as a design
correction in-code, not silently swapped.

**Before/after numbers (five-pass verified):**
- Sub-second (0.5s-leg) oscillation through the confirmed graze zone (the
  best available proxy for genuine coin-flip-scale flicker): BEFORE
  (grace disabled) **49 and 47** transitions across two runs; AFTER
  (grace active, 1.5s) **39, 44, 34, 43** transitions across four runs.
  Real but noisy (mean AFTER ~40 vs mean BEFORE ~48, roughly a 15–20%
  reduction) — NOT a clean, deterministic elimination. Both the physics
  sim itself and the wall-clock-based grace window are not bit-
  reproducible run-to-run in headless mode (confirmed: BEFORE also
  varies slightly, 49 vs 47, so some spread is pre-existing simulation
  non-determinism, not solely the fix).
- 3-second-leg oscillation (deliberate, multi-second departures): **40
  transitions before AND after** — correctly UNCHANGED, since a
  multi-second departure is a genuine route change this fix is
  deliberately designed NOT to suppress, not a coin-flip.
- The two exact originally-reported repro pairs (56.17m / 54.33m),
  replayed via the confirmed-working realistic-speed sweep method: raw
  via-point-CONFIG-COUNT is UNCHANGED (56.17m: **4 configs before and
  after**; 54.33m: **1 config before and after**) — because each brief
  member only ever appears/disappears ONCE in this specific repro (a
  one-time cascade, not a repeating cycle), so there's nothing to bridge.
  The fix's benefit there is qualitative (duration/smoothness — a 1-call
  flash converted into a held, smoothly-released presence, confirmed via
  direct PhaseA_end vs PhaseA2_end trace diff), not a count reduction.

**HONEST, DISCLOSED GAP:** Could not reproduce the ORIGINAL reported
18s/114s SUSTAINED flicker DURATIONS exactly with this session's available
repro tooling (no access to the original session's exact CLI parameters,
water-current settings, or true real-time pacing) — only the qualitative
multi-config cascading PATTERN, concentrated into a shorter (~4s) window
near arrival in the best available repro. **See OPEN ITEMS below — this
symptom is partially improved, not eliminated.**

**Hard safety floor verified two ways:** code review (the unconditional
end-of-`_simulate_rope` hard-guarantee safety net operates purely on
`_rope_points`, structurally downstream of and independent from the
via-point route Phase A/B/C choose) and live (`--rope-test-jitter` with the
new solver driving: `OBSTACLE_RESULT=PASS`, 0 penetration events).

**Full regression battery (both routers, fresh):** `--tether-test`
(DOCKED), debounce (PASS), pay-out cap (PASS), manual-fly (tether_length
held exactly fixed at 100.000m for the full 30s run while distance closed
65m→0.4m — the actual property under test), obstacle-penetration (default
AND new-solver-driven, both PASS, identical clearance), jitter (default
AND new-solver-driven, both PASS, 0 penetrations), and a live
new-solver-vs-default via-point comparison (626 ticks, `diff_ticks=0`, no
unexpected divergence).

---

## Latest diagnostic — TMS drooping-loop and tangled-strand symptoms (2026-08-03, diagnostic only, no commit)

New screenshots (~17:55–18:01 same day) showed DIFFERENT symptoms near
TMS itself (not Manifold): (1) a large, dramatic drooping loop while
reeling tether 94.2m→54.3m near `TMS PostFrontRightCollision`, and (2)
apparent tangled/overlapping strands near `TMS TopFrameCollision` at
tether=54.3m. Diagnosed via `manual_flight_log_20260803_175305.txt`
(confirmed by filename + mtime) — no code changed.

**Item 1 (drooping loop):** NOT a routing bug. The ROV's straight-line
distance to TMS stayed nearly constant (9.3–9.85m — essentially parked)
while `tether_length_meters` (the rope's length BUDGET) dropped from
94.25m to ~56m over ~8 seconds, an average reel-in rate of ~4.6 m/s. That
leaves 45–85m of pure slack draped through exactly ONE stable via-point
(`default_via_points=1`, unchanged the entire window) — no via-point
churn, no member change, clearance always positive (1.3–3.0m). This is
the catenary-sag model producing a large, deep sag from a large slack
surplus routed through one via-point — expected sag-model behavior, not a
via-point placement/route-finding defect. Flagged (not investigated) as a
possible sag-depth/gravity-model question if the visual scale itself is
judged unreasonable.

**Item 2 (tangled strands):** Found the actual mechanism —
`default_via_points=4`, all four entries identical
(`["TMS TopFrameCollision" ×4]`) — the DEFAULT router placed the SAME
member as a via-point four separate times while parked where two real,
distinct TMS members (TopFrameCollision and PostFrontLeftCollision) sit
close together. **This is DEFAULT's own pre-existing "leg-by-leg walk
re-discovers the same member up to 4 times" quirk**, already documented
elsewhere in `tms.gd`'s own comments (see c627a7c and f41775c above) —
NOT introduced by any new-solver work on this branch. At the same
moments, the new solver (computed in parallel, not driving) found a
cleaner 2-point route representing both real nearby members properly.

**Item 4 (hard safety floor):** Held throughout, confirmed two
independent ways: the live/driving `clearance=` field never went negative
anywhere in the ~4100-line session (only the two routers' own idealized
reference-curve readings briefly touched ~-0.0001–0.0003m float noise);
and the companion `PLAYTEST_PENETRATION_LOG_20260803_175305.txt` for this
exact session is EMPTY (its writer only fires on a real live-clearance
breach) — a second, independently-generated confirmation.

**Item 5 (connection to prior new-solver work):** NOT connected. Both
symptoms occurred with `driving=NO` throughout their entire windows
(confirmed by grepping `driving=YES` across the whole session — it
appears only 11 times, all in a 1-second window at the very start, docked,
tether=0.00m, clearly unrelated startup noise). DEFAULT router shaped the
visible rope for both incidents, not `find_taut_via_points_sag_aware` — the
function d791366's own fix touches. That fix's code path never executed
during either incident. Both symptoms trace to mechanisms entirely
outside the new solver's own scope.

---

## 014eba2 — Plate-edge escape blend: close threshold discontinuity, OPEN ITEM #2 (2026-08-05)

**⚠ SHARED CODE:** `_closest_point_on_box_boundary_3d` is called from
`_apply_segment_wrap_correction`, `_apply_wrap_safety_pass` (both its
margined-pass AND its raw-surface hard-safety-net pass), and
`_apply_wrap_correction_to_curve` — every one of these runs
unconditionally regardless of which router is driving. Does NOT touch
`find_taut_via_points_sag_aware` or `_find_via_points`.

**Found:** OPEN ITEM #2 from ce12bad: `chosen_wide_margin <=
thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO` was a hard step, not
just a magnitude difference — one side exits through the plate's WIDE
face (thin axis left untouched, interior), the other through its THIN
face (thin axis hopped to boundary, wide axis only partially pushed).
A point one hair inside the threshold and its immediate neighbor one
hair outside it got routed to two genuinely different faces of the
box, producing its own sharp bend independent of the axis-agreement
ce12bad already fixed.

**Fixed:** Blend the two candidate boundary points across a zone
around the threshold (`PLATE_EDGE_BLEND_HALF_WIDTH_RATIO`). A first
attempt (plain `full_edge_point.lerp(fallback_point, t)`) was built,
then REJECTED before any test ran: a straight line between two points
on different faces of a box generally cuts through the box's
INTERIOR partway along it, which would have hidden a real corner-
routed via-point via the caller (which includes the raw-surface hard-
safety-net pass — the file's own documented "true last word"
guarantee) an interior, non-boundary point some of the time. Replaced
with a corner-routed two-sub-segment path (via the box's own
geometric edge, where both faces meet) so every interpolated point
stays exactly on the box's real boundary throughout — verified
independently in Python (200k randomized cases, both path-direction-
supplied and not): 0 deviation from the pre-fix formula outside the
blend zone, 0 off-boundary points inside it, and the discontinuity
itself measured (a synthetic continuity scan) at 2.1 units per step
before this fix, 0.021 after.

**Width A/B-tested live, twice, via the standard 5-scenario regression
battery plus the exact stationary-payout kink repro (offset
`-0.8,-15.5,-46.0`, tether 55m→58m→55m), before/after via `git stash`,
both `driving=NO/YES`:**
- At `PLATE_EDGE_BLEND_HALF_WIDTH_RATIO=0.5` (first value tried):
  Manifold topframe and Manifold baseplate regression scenarios both
  settled into a materially BETTER converged shape (topframe kink
  23.9→20.2°; baseplate kink 34.5→24.8° AND went from never fully
  converging in 15s, `jitter=0.502` still nonzero at t=10s, to a clean
  settle, `jitter=0.0` by t=10s). But the kink repro picked up a NEW,
  previously-absent member handoff to `ManifoldStructure
  PostBackLeftCollision` at `tether_length=58.000m` (kink 30.8→50.4°)
  that didn't exist before this fix.
- Root-caused the regression by hand: a box's wide face and thin face
  only share a boundary at the box's own geometric edge (both axes at
  their extreme simultaneously); ANY continuous, always-on-boundary
  path between a wide-face point and a thin-face point MUST pass
  through that edge, and for `TopFrameCollision` that edge sits close
  to a real corner post (`PostBackLeftCollision`) — a geometric
  consequence of the safety constraint above, not an implementation
  bug.
- Re-tested at `0.15`: the 58.0m regression is GONE entirely (back to
  the pre-fix 30.8°, no handoff, bit-identical to baseline), the kink
  repro picked up its OWN new improvement at `tether_length=55.400m`
  UP (46.8→18.3°), and Manifold topframe's gain HOLDS (slightly
  better even: 23.9→19.4°). Manifold baseplate's clean-convergence win
  does NOT survive the narrower zone — it reverts to roughly the same
  oscillating, never-fully-settled behavior the pre-fix baseline
  already had (never worse than baseline, never penetrating — just no
  longer the bonus fix 0.5 happened to provide). Kept at `0.15`: this
  task's actual chartered target (the kink repro) comes out clean at
  this width with zero new regressions; `0.5` fixes a scenario that
  was never this task's own diagnosed symptom, at the cost of a new
  regression in the one it WAS chartered for.

**HONEST RESULT — mechanism closed, NOT a full fix of the reported
symptom:** at the exact originally-diagnosed repro location, 57.4m,
kink is essentially unchanged (29.6°/29.7° before this fix, 29.6°
after, at `0.15`) — the underlying discontinuity mechanism is
mathematically closed and independently verified, but this does not
resolve the specific reported kink severity at its own reported
location. Manifold baseplate's convergence-speed behavior remains
open (never penetrates, just doesn't fully settle within 15s in this
repro) — a candidate for its own dedicated follow-up if ever reported
as a symptom in its own right, not attempted here.

**Hard safety floor verified two ways:** by construction (the corner-
routed blend is proven, independently in Python, to never return a
point off the box's real boundary, at any interpolation fraction) and
live (every clearance sample across both A/B batteries — 5-scenario
regression plus the kink repro, both widths, both driving states —
stayed positive; no penetration in any run).

**Scope confirmed:** `git diff --numstat` = 180 insertions / 26
deletions, entirely inside `_closest_point_on_box_boundary_3d` and its
own two new constants (`PLATE_EDGE_BLEND_HALF_WIDTH_RATIO` and the
corner/blend logic) — `_find_via_points`/`_first_crossing_in_segment`
(DEFAULT's own path) untouched.

---

## Diagnostic + tried-and-reverted — multi-segment correction double-counting (2026-08-06, no commit)

**⚠ SHARED CODE (the attempted fix, reverted):** `_apply_segment_wrap_
correction` runs unconditionally every substep/iteration, both routers.

**Found (confirmed via a live point dump, not guessed):** at the exact
57.4m stationary repro (offset `-0.8,-15.5,-46.0`, slack `8.85`), the
014eba2-fixed kink survives because of a SEPARATE mechanism from the
threshold discontinuity — confirmed independent, since the correction
magnitudes this loop computes were bit-identical before/after 014eba2
at this repro. `_apply_segment_wrap_correction` applies each segment's
own correction share DIRECTLY to `_rope_points` the moment it's
computed, immediately, before the next segment is processed. When 3+
consecutive segments simultaneously register a hit against the same
wide plate (confirmed: only segments 20/21/22 hit here), interior
points shared between two hit segments (21, 22) get TWO independent
correction shares stacked on top of each other, while edge points
touching only one hit segment (20, 23) get roughly half that — AND
segment i+1's own read of its start point can already reflect segment
i's just-applied edit from earlier in the SAME loop, compounding
further. Point dump confirmed the shape: `p[21]` and `p[22]` settled
at local X=-2.03/-1.95 while immediate neighbors `p[20]`/`p[23]`
settled at X=-1.16/-1.09 — a real, sharp double-bend tracking
hit-segment-count exactly.

**Tried:** accumulate every segment's own computed correction share
into a per-point buffer instead of applying immediately, then apply
once per point after the whole segment loop finishes, dividing by how
many segments contributed to that point this call (so a single-hit
point is unaffected — divide by 1, bit-identical to before — and a
multi-hit point gets the AVERAGE of its independent asks instead of
the sum). Verified via an independent Python toy model before any live
test: single-hit case bit-identical old vs new; multi-hit case showed
the intended ~50% reduction (old compounding -1.03/-0.67 at the two
shared points → new averaged -0.515/-0.335).

**REVERTED — live A/B testing showed a net-negative result, not a
clean win:**
- The exact 57.4m point dump was UNCHANGED before/after (same
  `p[18]`-`p[24]` positions) — the targeted notch did not visibly
  move at this specific repro, for a reason NOT fully confirmed even
  after further investigation. The original guess in this entry
  (`_apply_wrap_safety_pass` independently re-converging these points
  regardless of the eased pass) is now DISPROVEN, not just unconfirmed
  — a targeted `--tether-debug` trace filtered to points/segments 19-23
  showed the safety pass barely touches this region at all: its
  point-loop only ever fires on point 22 (never 21), for a negligible
  -0.000061; its margined segment-loop corrections are two orders of
  magnitude smaller than the eased pass's own (-0.0166 vs -0.693); its
  raw hard-safety-net only ever engages segment 20, never 21 or 22. The
  eased pass alone determines where points 21/22 settle. Separately,
  the SAME trace showed the eased pass's own steady-state corrections
  (-0.693/-0.341/-0.330) repeat IDENTICALLY every logged iteration,
  never decaying toward zero — meaning this isn't a converge-once-and-
  stop correction, it's a continuous per-iteration equilibrium between
  the box-avoidance push and the distance-constraint/reference-curve
  pull, re-applied every iteration indefinitely. That's a real,
  confirmed architectural fact, but why exactly it produces an
  unchanged point dump at 57.4m while worsening clearance at
  neighboring sweep lengths remains genuinely unexplained — flagged
  honestly as unresolved, not glossed over.
- Kink angle at 57.4m itself: 29.6° → 29.2°, noise-level, not a fix.
- Clearance measurably WORSENED in the 56.2–57.6m band of the same
  sweep: 56.600m 0.2457 → 0.1550 (-37%), 56.200m 0.2550 → 0.1815,
  56.800m 0.2433 → 0.1570, 57.000m 0.2400 → 0.1650 — a real, broad
  cost, not a rounding artifact.
- `driving=YES`: the member handoff to `PostFrontLeftCollision` shifted
  earlier on the UP sweep (56.8m vs 57.6m before), and clearance at
  55.6m dropped 0.2565 → 0.1491.
- Hard-safety-floor jitter test: min_clearance_seen shrank in BOTH
  driving states (`driving=NO` 0.2032 → 0.1913, `driving=YES` 0.1865 →
  0.1764) — never crossed zero, `ever_penetrated=false` both ways, but
  a real, measured reduction in margin across a general stress test,
  not scoped to just this one repro.
- Genuine improvements DID show up elsewhere (TMS post max_kink 110.0°
  → 80.5°, TMS topframe 77.1° → 67.6°, Manifold baseplate max_jitter
  1.6889 → 1.5115; Manifold topframe and the current-flip battery
  unchanged) — real, but not what this task was chartered to fix, and
  not judged sufficient to justify the safety-margin cost above.

**Verdict:** reverted (`git checkout HEAD -- scripts/tms.gd`, confirmed
clean, HEAD unchanged at 39beec2). The double-counting MECHANISM is
real and confirmed — a future attempt should NOT re-discover this same
diagnosis from scratch — but plain per-point averaging is not the
right fix for it. The follow-up trace (see this entry's own point-dump
paragraph above) DISPROVED the safety-pass-re-converges guess and
established the eased pass runs as a continuous per-iteration
equilibrium, not a converge-once correction — real new information,
but it does not yet explain the specific unchanged-point-dump-vs-
worse-nearby-clearance discrepancy. OPEN, not actively being pursued
further this session — the real, shipped value from this whole
investigation is 014eba2 (the mathematically-verified discontinuity
fix), which stands on its own regardless of whether this residual
kink is ever fully closed. Next attempt, if resumed, should start from
the confirmed equilibrium-dynamics fact above rather than re-testing
the safety pass again.

---

## 06b5a60..df4ce8a — Leg-trace diagnostic tracker (5 core stages + fixes + OPEN ITEM #1 investigation) (2026-08-06 to 2026-08-07)

Built per `LEG_TRACE_TRACKER_SPEC.md` (durable design doc, repo root),
one stage at a time, each with its own regression battery (flag OFF,
before/before2/after triple-run against the standard 5-scenario battery
to control for this harness's own pre-existing real-time-delta non-
determinism, confirmed and characterized during Stage 1) and its own
commit:

- **Stage 1** (`06b5a60`) — foundation: router tag, leg_id, frame_index,
  elapsed_time_seconds, current_strength/direction, rov_velocity, CSV
  schema.
- **Stage 2** (`fcdc4dc`) — tension & length: member_id, via_point_world/
  local, boundary_classification, penetration_depth_meters,
  leg_allocated_length, tension_deficit, `[TENSION_STARVATION]`.
- **Stage 3** (`ba34c34`) — angles & surface interaction: entry/departure_
  angle_deg, kink_angle_deg (reused the existing incremental-payout
  formula verbatim), collision_normal_dot, margin_to_threshold,
  `[SHALLOW_DEPARTURE_HELD]`.
- **Stage 4** (`78f1391`, corrected `41a3979`) — solver health: physics_dt/
  `[STUTTER_FRAME]`, solver_iteration_count, max_correction_this_iteration/
  converged (a redundant reanalysis pass, not a tap), hit_iteration_cap=
  "UNKNOWN" (disclosed as genuinely unobservable without editing shared
  code), leg_correction_magnitude + a 2-way (not the spec's literal 3-way)
  correction split (eased-pass isolation turned out impossible from
  outside — it runs interleaved with 6 other mechanisms inside the same
  substep loop), implicit_verlet_velocity, tunneling_risk,
  segment_residual_error_meters/pct. **`41a3979` fix:** the first cut of
  segment_residual_error_meters/pct shipped as a per-leg rollup ONLY,
  never the actual per-segment source-of-truth the spec required — caught
  during this stage's own Pass-2 verification, fixed same-day before the
  gap was ever reported as done.
- **Stage 5** (`abc75fd`) — decision-logic traceability: insert_remove_
  reason (explicitly INFERRED, built from diffing via_point_members plus
  two real externally-readable member vars, `_phase_a_drop_grace_streak`
  and `_live_clearance_trigger_streak_member/_count` — zero taps inside
  Phase A/B/C), is_grace_bridging/grace_remaining_ms (a direct read of
  real solver state), via_point_set_signature + `[TRANSITION]`,
  contact_multiplicity/cumulative_correction_applied (a redundant
  reanalysis using the solver's own `_compute_segment_wrap_correction`/
  `_point_to_box_clearance`, directly targeting the confirmed double-
  counting mechanism from the entry immediately above this one).
  **Bug caught and fixed same-session, before commit:** via_point_set_
  signature's first draft comma-joined member names, silently corrupting
  CSV row structure the moment 2+ via-points were active — caught via an
  impossible contact_multiplicity value (1476, ceiling is 2) during this
  stage's own Pass-2 verification; fixed (pipe-delimited) before `abc75fd`
  was committed.
- **Sub-task A** (`9226490`) — fixed a real gap found LIVE during the
  investigation below: NEW_SOLVER's own CSV rows went completely silent
  (not "EMPTY") the moment its via-point set became genuinely empty,
  unlike DEFAULT (always traced). `_parallel_taut_result` is always the
  full return of `find_taut_via_points_sag_aware` whenever
  `taut_solver_parallel_enabled` is true, found or not — confirmed by
  reading `_simulate_rope`'s own assignment — so the extra `found` gate
  was dropped from both the event-diffing and the row-emission call.
- **Sub-task B-Part-1** (`791a63f`) — spec's "Verify-before-implementing"
  section resolved: no hard max-bend-angle constraint exists (the real
  bend pass is a continuous, proportional XPBD restoring force with no
  threshold/cap — confirmed by reading the whole pass, not skimmed);
  kink_angle_deg stands as the honest substitute, no fake field added.
  `ROPE_VELOCITY_DAMPING` (0.96) IS a real, distinct, per-substep
  Verlet-velocity damping coefficient, separate from the eased-pass
  easing — documented via a one-time `[LEG_TRACE_DAMPING_COEFFICIENT]`
  startup print (it's a `const`, never varies per-frame, so a repeating
  CSV column would be noise) rather than a live-observed value, since a
  cleanly-isolated "per-frame damping removed" (separated from that same
  frame's acceleration/correction contamination) is not obtainable
  without editing the substep loop's own body.
- **Sub-task C** (`df4ce8a`) — deferred fields: position_delta (zero-new-
  computation exposure of Stage 4's own already-computed raw_displacement)
  and estimated_current_acceleration (verified no drag/relative-velocity
  term exists in this project's current model — it's a uniform
  acceleration, not velocity-dependent drag — so this is an EXACT
  redundant recomputation of the real formula, not the rough estimate the
  spec anticipated in general; frame-level, not per-leg, since the real
  solver applies it uniformly).

**Correction-pass separation (eased/safety-margined/safety-raw) and
hit_iteration_cap: SHELVED** — deferred pending a live-testing finding
that specifically requires this resolution, not implemented, not design-
proposed in detail. If revisited: this touches `_apply_segment_wrap_
correction`/`_apply_wrap_safety_pass`, the most sensitive shared code on
this branch, and must go through a full design-review checkpoint before
any code is written (see chat history 2026-08-07 for the agreed process)
— tag a clean restore point before starting that work, whenever it
happens.

### OPEN ITEM #1 investigation, using the completed tracker (2026-08-07)

Ran the 4 scenarios OPEN ITEM #1 (below) names as its own next step
(56.17m/54.33m x no-current/current=1,45deg, `--rope-test-sweep-fixed-
length` over 18s then 122s of post-movement settling runway,
`--flicker-trace --leg-trace --leg-trace-csv=`). **Deviation required to
investigate the actual subject at all:** the given commands omitted
`--rope-test-taut-solver-parallel`/`-drive`, so NEW_SOLVER (the only
router with Phase A2/C machinery) would never have been computed;
`--rope-test-taut-solver-drive` was added (pure CLI flag, zero file
changes).

**Gap surfaced live, not patched (task-scoped as investigation, not
tracker development):** NEW_SOLVER's CSV rows stopped at ~t=14s in every
scenario — this IS the empty-set silent gap above, found first via this
investigation, then fixed separately as Sub-task A. Cross-checked against
the independent `[FLICKER_TRACE]` log (unaffected by the gap) before
concluding anything.

**Findings, real numbers:**
- Churn PATTERN reproduces, plus one new detail: DEFAULT shows 3
  signature segments/run, NEW_SOLVER 2-4, before both settle to a
  genuinely empty/clear route by t≈12-15s in every scenario (confirmed
  two independent ways: DEFAULT's own CSV, NEW_SOLVER's own
  `[FLICKER_TRACE]` "FINAL members=[]" persisting unbroken to the end of
  every log). NEW: raw `[FLICKER_TRACE]` (not `via_point_set_signature`,
  which sorts members and is blind to this) showed ~30 rapid ORDER-ONLY
  oscillations of the same two members immediately before NEW_SOLVER's
  final settle — a real, short-lived (not sustained) instability
  signature this tracker's own sorted signature was never designed to
  catch.
- **No hold approaches the reported 18s/114s SUSTAINED range.** Longest
  CHURNING-phase hold: 13.333s/12.392s/8.852s/8.832s across the 4
  scenarios respectively — all well under even the shorter reported
  duration. Current does not change this (13.333→12.392s at 56m,
  8.852→8.832s at 54m — nearly identical).
- **The 100+-second TIMESCALE from the original report DOES appear in
  this data — attached to sustained STABILITY, not flicker.** Once
  settled, both routers hold their (empty) state for ~125-128s straight
  in every single run (DEFAULT measured directly: 128.419/128.390/
  128.078/128.189s; NEW_SOLVER via unbroken FLICKER_TRACE repetition,
  same order of magnitude). This sharpens, rather than merely repeats,
  this item's own existing "tied to still-settling position" finding —
  a precise, quantified, real result, not a null one.
- Current: modest, genuinely MIXED effects, both directions disclosed —
  `[TENSION_STARVATION]` rises with current at both lengths;
  `[SHALLOW_DEPARTURE_HELD]` falls at 56m (39→23) but rises at 54m
  (19→22); `[STUTTER_FRAME]` falls at both lengths; tunneling_risk max
  ratio flat at 56m (4.735→4.685) but drops materially at 54m
  (5.570→3.259). No clean, consistent direction — current perturbs
  secondary signals without changing the core settle-timescale finding.
- **contact_multiplicity≥1 confirmed LIVE, not just bounds-checked:**
  fired on the MAJORITY of NEW_SOLVER's active frames in every scenario
  (224/292, 231/304, 229/283, 252/314) — the double-counting mechanism
  (entry above) is the NORMAL condition during active churn near this
  Manifold geometry, not a rare edge case. Max multiplicity observed: 2
  (the mathematical ceiling, never exceeded).
- **tunneling_risk_ratio near Manifold members regularly and
  substantially exceeds 1.0** (displacement exceeding the plate's own
  0.3m thickness): max ratios 4.735/4.685/5.570/3.259 across the 4
  scenarios (up to 5.57x the plate's own thickness), 55-64 of ~66-73
  flagged rows per scenario already past the exceeding line, not just
  approaching it.

**Verdict:** the reported 18s/114s SUSTAINED flicker itself remains
UNREPRODUCED by these 4 parameter sets — churn settles in 9-13s every
time, current or not. This is a real, honest non-reproduction, not
reframed as progress. What IS new and real: a precise confirmation the
same 100+s timescale exists in this exact geometry attached to stability
rather than flicker, plus the first live (not synthetic) confirmation of
the double-counting mechanism and concrete tunneling-risk numbers. Next
step, if resumed: the original report's exact sustained-flicker duration
was never reproduced by ANY session's repro tooling to date (this one
included) — the mechanism may require sustained real motion/current
CHANGES (not a one-time sweep then hold) that no headless repro attempted
here reproduces.

---

## Diagnostic — 57.4m kink (OPEN ITEM #2) live-captured with the completed tracker (2026-08-07, no commit to tms.gd)

Read-only investigation task, using the leg-trace tracker (Stages 1-5)
against the exact 57.4m repro this branch has referenced since f41775c.
Per task scope: `_apply_segment_wrap_correction`/`_apply_wrap_safety_pass`
were NOT touched, regardless of findings.

**Exact repro recovered (STEP 1), quoted, not reconstructed:**
`--rope-test --rope-test-offset=-0.8,-15.5,-46.0 --rope-test-incremental-payout --rope-test-incremental-start=55 --rope-test-incremental-end=58`
(offset/incremental-start/end from ce12bad's own "Before/after numbers" entry, `--rope-test-incremental-start=`/`-end=` flag names confirmed by reading `_debug_rope_test.gd` directly rather than guessing; default step=0.2/settle=0.5s, unmodified — 55.0 + 0.2*12 = 57.4 lands exactly on the default step grid, confirming no override was ever needed historically). `--rope-test-duration=40` added this session (not in any prior log entry, needed to let the default 10s duration cover a full up+down sweep) — disclosed as this session's own addition, not a quoted historical value.

**STEP 2 (baseline, no tracker):** Confirmed EXACT — native `[INCREMENTAL_PAYOUT]` output: `max_kink_angle_deg=29.6` at `tether_length=57.400` (dir=UP), `29.7` (dir=DOWN), driving=NO (DEFAULT driving, no taut-solver flags) — matches 014eba2's own documented 29.6/29.7° to the decimal. Proceeded to analysis.

**STEP 3 (determinism):** 3 fresh runs, `--leg-trace --leg-trace-csv=`, driving=NO. Native max_kink_angle_deg: bit-for-bit IDENTICAL across all 3 (29.6/29.7 every time, clearance/detour_length also bit-identical). Tracker's own per-via-point kink_angle_deg at the peak: bit-for-bit identical too (32.264607° every run — see STEP 5 note on why this differs from the native 29.6/29.7, a different granularity, not a discrepancy). Only frame_index/elapsed_time_seconds show minor jitter (921-930, 15.767-15.916s) — the same real-time-frame-cadence noise already characterized in Stage 1, not physics non-determinism. **This scenario is fully deterministic** — unlike the confirmed-non-deterministic current-flip case, findings below are NOT provisional.

**STEP 4 (full capture):** Full CSV across the whole 40s run, driving=NO (`det_run1.csv`, the determinism-confirmed baseline) plus a supplementary driving=YES capture (`--rope-test-taut-solver-drive --flicker-trace`) for cross-reference, per this repro's own historical "both driving states" methodology (ce12bad, 014eba2).

**STEP 5 (analysis, ±20-FRAME window around the true peak, frame_index 796-932, t=13.697-15.956s, DEFAULT/driving=NO):**
- **via_point_set_signature/insert_remove_reason: COMPLETELY STABLE the entire window** — four duplicate `ManifoldStructure TopFrameCollision` via-points (DEFAULT's own known 2026-08-03-diagnosed same-member-4x quirk, OPEN ITEM #3, confirmed directly implicated in this exact repro for the first time), unchanged, `insert_remove_reason=NONE` on every single frame. No via-point transition anywhere near the kink.
- **contact_multiplicity stays at 1 throughout** (briefly 0, once transiently 2 well after the peak, at frame 910 during decay) — the confirmed double-counting mechanism (contact_multiplicity>=2) is NOT the active mechanism at this specific kink.
- **The sharp kink RISE (17°→52° over ~7 frames, t=14.80-14.99s) coincides EXACTLY with the solver going FROM not-converged TO converged**, not the reverse: frames 852-862 show `converged=false` (`max_correction_this_iteration` 0.0047-0.0073) and a LOWER kink reading (~25°); the moment `converged` flips back to `true` (frame 866) the kink angle climbs sharply and the PEAK itself (873, 52.036°) lands with `max_correction_this_iteration=0.000000` exactly — fully, cleanly converged. The kink is the solver's own clean, converged answer for this via-point configuration, not a symptom of failing to converge.
- `implicit_verlet_velocity_magnitude` spikes sharply at the peak frame (7.716, ~7x any neighboring value) — consistent with a fast snap INTO the converged shape, not sustained instability (decays to 0.15 within 3 more frames).
- `segment_overstretch_pct` runs elevated (5-8.6%) through the whole window and is STILL RISING slightly 20+ frames after the kink angle itself has plateaued (8.65% at t=15.38s vs 8.55% at the t=14.99s peak) — a real, if modest, sign of ongoing length-allocation strain independent of the correction passes.
- `entry_angle_deg`/`departure_angle_deg`/`collision_normal_dot`/`margin_to_threshold`: each of the 4 duplicate via-points' own values stay essentially FROZEN across the whole window (e.g. one copy's entry_angle_deg = 2.856299 unchanged from frame 866 through 892) — `margin_to_threshold` stays consistently negative (~-0.05 to -0.19, FLOATING/within-margin) and never crosses zero anywhere in this window.
- `[STUTTER_FRAME]` fires on the large majority of frames in this window (30/41) — but ALSO fires from the very first traced frame of the run (t=0.571s) and 194/329 times over the WHOLE run: a global property of how `--rope-test-incremental-payout` paces in this headless environment (chronically elevated physics_dt, ~0.05-0.15s vs the 0.05s threshold), not a kink-specific signal. Disclosed as harness context, not a finding.
- FLICKER_TRACE: N/A for this primary (DEFAULT/driving=NO) finding — that channel is NEW_SOLVER-exclusive, no equivalent trace exists for DEFAULT's own decision path.

**Supplementary (driving=YES/NEW_SOLVER, `--flicker-trace` cross-referenced as instructed):** at the SAME 57.4m point, driving=YES shows a calmer 19.3° kink (DOWN sweep) with a DIFFERENT bound member (`PostFrontLeftCollision`, not `TopFrameCollision`). Cross-referencing raw `[FLICKER_TRACE]` at this exact point (not just the sorted `via_point_set_signature`) revealed something the summary field would have missed: Phase A2's own grace mechanism IS actively bridging `PostFrontLeftCollision` here (Phase A alone only found `["Valve6GuardCollision","TopFrameCollision"]`; Phase A2 adds the third) — real, active decision-logic engagement invisible to `insert_remove_reason` since the FINAL set doesn't change frame-to-frame. Elsewhere in the SAME driving=YES sweep (56.6m, a different tether length), FLICKER_TRACE shows an explicit `<<< MEMBER_HANDOFF` annotation with the kink jumping 17.5°→53.7° in a single step — direct, clear confirmation that via-point transitions CAN cause large kinks under NEW_SOLVER, just not at 57.4m specifically. Two real, genuinely different mechanisms, not the same one.

**STEP 6 answer, directly:** the data points AWAY from correction-pass convergence dynamics for the primary 57.4m/29.6° DEFAULT-driven kink. No elevated contact_multiplicity, no non-convergence at the peak (the opposite — converged=true, zero further correction needed), no via-point transition nearby. This is a real, useful NEGATIVE result for the shelved correction-pass-separation question, reported with the same confidence as a positive finding would get. The signature instead points toward the GEOMETRIC/ALLOCATION layer — a converged shape that is itself sharply bent given this specific 4x-clustered-via-point configuration and its own segment length allocation (the elevated, still-rising segment_overstretch_pct) — an angle-computation/geometry-level phenomenon, not `_apply_segment_wrap_correction`/`_apply_wrap_safety_pass`. This does NOT satisfy the design-review-checkpoint gate for unshelving correction-pass separation.

The supplementary driving=YES finding (explicit member-handoff-coincident kink at 56.6m) opens a DIFFERENT, non-sensitive lead worth naming: DEFAULT's own confirmed same-member-4x-duplicate quirk (OPEN ITEM #3) is now directly implicated at the primary 57.4m location for the first time, and Phase A2's grace-bridging is confirmed actively engaged at the same location under NEW_SOLVER — both real, both outside the shelved correction-pass code, both candidates for a future task's own attention.

---

## Live flight analysis — 57.4m kink (OPEN ITEM #2), real manual flight (2026-08-07, no commit to tms.gd)

Read-only analysis of `live_flight_57_4m_kink.csv` — a single, real, live-piloted
flight (55,206 rows, t=62.2-657.2s, full 61-column schema, zero empty cells).
Per this branch's own standing rule, a single live run carries no determinism
guarantee (unlike the 3x-identical headless repro above) — findings below are
reported as "this run showed," not established fact.

**Flagged worst-clearance event (Snyman's HUD: 0.22m, `ManifoldStructure
TopFrameCollision`, T+387.0s):** Located via time+member match (frame 23081,
t=386.998s; the CSV has no `live_clearance_meters` column of its own, so exact
numeric cross-confirmation against the HUD's figure isn't possible — disclosed
as a real schema gap, not papered over — though `margin_to_threshold` at the
closest row, -0.222865, is a striking near-match to the HUD's 0.22m worth
flagging even though the two are computed by different functions against
different geometry). Across a ±20-frame window (t=386.0-387.98s): tether was
holding flat at 56.79m (NOT yet at 57.4m), `max_correction_this_iteration=
0.000000` and `converged=true` on all 41/41 frames, `contact_multiplicity=1.0`
constant throughout, zero via-point-set transitions (`insert_remove_reason=
NONE` every frame) — the SAME correction-pass-converged, stable-via-point-set
signature the headless investigation found. One notable difference: here
`segment_overstretch_pct` is NEGATIVE (~-2.1% to -2.4%, i.e. slack) rather than
positive/rising as in the headless case, and `penetration_depth_meters` is
deeper and more sustained (~0.51-0.53m vs headless's shallower, more transient
reading). Same correction-pass-innocent verdict, different specific geometric
signature — not the same moment, reported plainly rather than forced to match.

**Deliberate 57.4m sweep crossings:** the flight's actual tether-length
profile is NOT a repeated payout/reel-in sweep — it is three long flat
plateaus (~49.58m held ~t=101-312s, ~56.79m held ~t=363-556s, ~57.43m held
~t=605-657s) connected by brief one-way ramps. Only ONE crossing of 57.4m
exists in the whole file (frame 35420→35422, t≈592.6s, INCREASING), and the
length never returns below 57.4m afterward within the captured data — the
task's assumed "payout, reel back, payout again" pattern did not occur in
this flight. More importantly: for the ENTIRE duration the tether is ≥57.0m
(t=590.6-657.2s, 2547 frames), the via-point set is `EMPTY` on every single
frame — DEFAULT is routing a straight, unobstructed line, no member engaged
at all. Checked directly: `ManifoldStructure TopFrameCollision` (the member
in both the headless repro and the flagged clearance event above) is ONLY
ever engaged between 49.58m and 56.79m (t=320-479s) in this flight — fully
disengaged well before length reaches 57.4m. **The live 57.4m crossing and
the headless 57.4m kink are not the same geometric event in this flight** —
Snyman's actual approach path put the ROV somewhere the direct line clears
every member by the time length reached 57.4m. This is genuinely
INCONCLUSIVE for a direct comparison, not a negative result — the sweep
"didn't pass cleanly through" the headless case's own geometry, exactly the
kind of inconclusive-and-say-why outcome the task anticipated.

**Bonus finding (not asked for, surfaced while scanning for context):** the
overall MAX kink_angle_deg anywhere in this flight is 95.78° (frame 23422,
t=392.683s, `ManifoldStructure TopFrameCollision`, tether ~56.79m) — nearly
double the headless 52° peak. The ±20-frame window around it is volatile:
kink swings 25°→94.7°→22.7°→74.5°→75.0°→92.8°→95.8°→89.8° within about 1.3s
of real flight, with `leg_correction_magnitude` spiking as high as 0.75 and
`implicit_verlet_velocity_magnitude` repeatedly spiking above 3-6.6. By the
SAME narrow metrics the headless investigation used, correction-pass is
again not implicated: `converged=true` and `max_correction_this_iteration=
0.000000` hold on every single row in this window, same as everywhere else.
But this is a materially different, more violent phenomenon than the
headless case's single clean rise-and-decay — a rapid, repeated swing in the
computed kink angle itself, frame to frame, that the current tracer schema
has no field to directly explain (no via-point-position-delta-between-frames
column exists; `insert_remove_reason=NONE` throughout only confirms the SET
of engaged members didn't change, not that a single member's own via-point
placement stayed stable). Flagged as a genuinely new, unresolved observation
for a future investigation — NOT a correction-pass finding (the data points
away from that, same as every other window examined this session), more
likely something in via-point angle recomputation frame-to-frame at the
geometry layer. No implementation proposed or scaffolded.

**Overall verdict:** the correction-pass-not-implicated conclusion from the
headless investigation is NOT contradicted by this live flight — every
window with an actively engaged via-point (the flagged clearance event, the
95.78° peak) shows the same converged/no-transition/stable-contact-
multiplicity signature (8 non-converged rows and 104 `contact_multiplicity=2`
rows exist somewhere in the whole flight, none of them coincide with the
kink peaks examined). But the SPECIFIC 57.4m/`TopFrameCollision` comparison
the task asked for is INCONCLUSIVE, not confirmed: this flight's geometry
never engages that member at that length. This does NOT satisfy the design-
review-checkpoint gate for unshelving correction-pass separation.

---

## Free-flight screenshot correlation + anti-cutthrough scoping (2026-08-07, read-only, no code changes)

Two-part read-only task on `live_flight_free_explore.csv` (50,481 rows,
t=112.6-487.6s, full 61-column schema, zero empty cells). This schema has
no ROV world-position column, so the task's own POS values couldn't be
matched directly — disclosed as a real gap, not worked around silently.
Matched instead on ROUTE length (sum of `leg_straight_line_distance`
across a frame's legs) + active member + narrative member-transition
order (derived by run-length-encoding the member-set sequence across the
whole flight — 64 segments, clearly revealing the real transition story).
An initial naive forward-only ROUTE search misassigned screenshot #8 to
a LATER, coincidental TopFrameCollision re-engagement at t=468.6s (after
BasePlatformCollision's own window had already closed, which would have
made screenshot #9 impossible to place after it) — caught by checking
`correction_safety_pass_magnitude` (the field that should be nonzero if
"SAFETY PASS: ENGAGED" as screenshot #8 states): the t=468.6s candidate
never engages it at all, while the correct candidate (t=395.78s) does.
Re-matched properly within each member's own real engagement window.

**Screenshots 1-7 and 9: numerically unremarkable, as expected** (kink
14-26deg, `converged=true`, `max_correction_this_iteration=0.000000`,
`contact_multiplicity` 0-1) — matches Snyman's own "looks better overall"
read, not manufactured as findings. One exception: **screenshot #4**
(PostFrontLeftCollision, the transition-to-a-post moment) shows
`converged=false` and `contact_multiplicity=2.0` — coincides with a
genuine dual-member window (PostBackLeftCollision AND
PostFrontLeftCollision simultaneously engaged, t=280.1-303.5s), plausibly
a real two-contact geometry rather than a bug — reported factually, not
chased further (outside this task's scope).

**Screenshot #8 (FLAGGED, "SAFETY PASS: ENGAGED", spike-then-settle) — a
real, more complex event than a simple spike-then-settle.** ±30-frame
window (t=394.89-397.20s) shows: an `INFERRED_NEW_CROSSING` transition at
t=395.345s, then several calm frames (kink 0.8-4.8deg, safety_pass_
magnitude=0.000), then a HARD onset at t=395.713s (kink 0.8deg->30.1deg
in one frame, safety_pass_magnitude 0.000->0.338, contact_multiplicity
0->1, `implicit_verlet_velocity_magnitude` spikes to 27.67). From there
the kink does NOT settle cleanly — it climbs to 76.19deg (t=396.121s),
partially recedes to ~33-34deg, re-spikes to ~70deg (t=396.738-396.914s,
`contact_multiplicity` briefly hits 2 twice, t=396.576s and 397.061s),
then is still oscillating between ~60-70deg at the window's own end
(t=397.197s) — multiple cycles, not one clean event. `converged=true`
and `max_correction_this_iteration=0.000000` hold on every single row
throughout, same as every other window this branch has examined —
"converged" here plainly does NOT mean "visually stable," it only means
the within-frame correction loop bottomed out at zero each frame. The
via-point set itself never changes (2x duplicate TopFrameCollision via-
points the entire window, `insert_remove_reason=NONE` after the initial
crossing) — this is the SAME kind of rapid, repeated kink-angle
oscillation (single via-point set, fully "converged" every frame, no
transition) already flagged as an unresolved open question in the prior
57.4m-dataset session's own "bonus finding" (95.78deg peak, a DIFFERENT
flight entirely) — now seen a second time, in a second independent live
flight, strengthening it from a one-off curiosity to a real recurring
pattern worth a dedicated future investigation. Not chased further here;
no implementation proposed.

**Part B — anti-cutthrough fix scope, definitive answer: ALREADY FULLY
GENERALIZED, not top-plate-specific.** `is_plate_like`/`thin_axis` are
computed ONCE per member, scene-wide, from pure aspect-ratio geometry
(`PLATE_ASPECT_RATIO_THRESHOLD=3.0`, tms.gd ~line 1579) and stored in the
single shared `_wrap_members` list — not hardcoded to any node name or
path. Every downstream function (`_closest_point_on_box_boundary_3d`,
`_compute_exit_point_3d`, `_compute_segment_wrap_correction`,
`_compute_wrap_point_3d`) takes `is_plate_like`/`thin_axis` as plain
parameters. `_build_wrap_candidates` (feeding both
`_apply_segment_wrap_correction` and `_apply_wrap_safety_pass`, the
latter explicitly documented as this file's own "true last word"
anti-clip guarantee) walks the FULL, unfiltered `_wrap_members` list —
only an AABB-proximity prefilter, no name-based exclusion anywhere.
Confirmed directly from `main.tscn`: `BasePlatformCollision` and
`TopFrameCollision` share the literal SAME `BoxShape3D_structure_plate`
resource (3.5 x 0.3 x 3.5m) — so BasePlatformCollision ALREADY gets
`is_plate_like=true` and the identical edge-routing refinement, with zero
extra code or config, today. The 4 posts (`BoxShape3D_structure_post`,
0.3 x 4 x 0.3m) and both valve guards (`BoxShape3D_manifold_valve_guard`,
0.36 x 0.56 x 0.28m) are automatically classified `is_plate_like=false`
by the SAME formula — correctly, since neither shape is thin-and-wide.
Critically, the BASE "never end up inside the box" clamp (the first
check in `_closest_point_on_box_boundary_3d`, before the is_plate_like
branch is even reached) is unconditional and applies to every member
regardless of shape — posts/valve guards already get the same hard
anti-clip guarantee, just without the extra plate-specific edge
refinement (which targets a wide-flat-face visual-clipping failure mode
that non-plate geometry doesn't have, and forcing it onto a post would
likely misapply, not help). **There is nothing to generalize — the
current scope already covers the whole structure correctly by
geometry, not by a member list that needs extending.** If a real visual
cut-through is later observed specifically on a post or valve guard,
that would need its OWN investigation (a different mechanism entirely),
not "extend the plate fix" — flagged so a wrong-premise task doesn't get
scoped from this answer.

---

## Stage 6 first live-flight validation — live_flight_stage6_oscillation.csv (2026-08-07, read-only)

71,441 rows, t=357.269-896.594s, full 63-column schema (Stage 6's
`kink_angle_delta_deg`/`kink_angle_oscillation_range_deg` included), zero
empty cells. Single live-piloted flight — per this branch's own standing
rule, single-run findings below are reported as "this run showed," not
established fact.

**Timestamp-anchor mismatch (must be reported plainly, not worked
around):** the task's 6 requested screenshot anchors (A-F, given as
t~49.4s/76.3s/164.7s/195.5s/255.9s/447.6s) do NOT match this file.
`elapsed_time_seconds`' own minimum in this file is 357.269s — anchors
A/B/C/D (all <357s) predate the file's own earliest logged row entirely,
not a matching-precision issue. Anchor E's member
(`Valve6GuardCollision`) has ZERO rows anywhere in the whole file —
confirmed absent, not a timestamp problem. Anchor F's literal time
(447.6s) falls inside the file's range but the file shows a long
TopFrameCollision-only stretch there, not `PostFrontRightCollision`. A
constant-offset hypothesis (HUD "T+Ns" resets at undock, tracer's own
clock doesn't) was tested and did not hold up either — it predicts
anchor F's member near t=805s, but `PostFrontRightCollision` only ever
appears once, briefly, at t=544.25-546.376s. Best-effort candidates below
were found via member+clearance-value proximity search instead, NOT
timestamp — clearly flagged as unconfirmed, not presented as verified
matches.

**Anchor D candidate (unconfirmed via timestamp) — `PostBackRightCollision`,
closest `margin_to_threshold` match to -0.18: -0.187602 at t=521.732s.**
±40-frame window (t=520.19-523.40s) shows a REPEATED transition pattern,
not one clean flicker: `PostBackRightCollision` joins the via-point set
(`INFERRED_NEW_CROSSING`) at t=521.184s — kink instantly jumps to 57.44°
(a leg-identity artifact of the new leg being created, not the same leg
swinging) — then the member drops out again at t=521.786s (another
reset), then rejoins a second time at t=523.163s. BETWEEN transitions,
the same leg's own kink climbs smoothly and monotonically (8.8°→19.5°
over ~0.5s) — not wild back-and-forth swinging. IF this is the
screenshotted event: it looks like ordinary insert/remove flicker (an
already-understood mechanism, Phase A/B/C decision logic), not the
"converged but violently oscillating with a stable via-point set"
mystery pattern — consistent with Snyman's own "small flicker, then
settled" read, though this cannot be confirmed as the actual screenshot
without a working timestamp anchor.

**Anchor F candidate (unconfirmed) — the one real `PostFrontRightCollision`
window, t=544.25-546.38s, `margin_to_threshold` -0.095 to -0.140 (close
to the claimed 0.09m).** After the transition settles, kink stays LOW
and gently drifting throughout this member's entire engagement (6.8° to
~15°, never wild) — a genuinely tight-but-stable pass, not an
oscillation event, IF this is the right moment.

**Anchor E: cannot be investigated.** `Valve6GuardCollision` was never
engaged this flight (0 rows). `Valve5GuardCollision` (a different valve
guard) does appear twice (t=546.94-552.30s, 772.35-776.49s) but
substituting it would misrepresent what was actually asked — not done.

**Step 3 — stationary payout/reel-in comparison, real segments found:**
- PAYOUT (t=725.6-760.6s, ~35s): `rov_velocity_magnitude`≈0.0 essentially
  the entire segment (two negligible ~0.27 blips), tether length rises
  cleanly 60.5m→85.4m. This is genuinely ROV-stationary, tether-only.
  `kink_angle_oscillation_range_deg`>30° rate: 3.57% of active rows
  (57/1595) — HIGHER than the whole-flight baseline (2.00%) and close to
  the most maneuvering-heavy stretch analyzed (5.73%, t=404.7-495.6s).
  **A real, non-transition-driven event occurs mid-payout**: at
  t=730.029s, kink jumps 17.39°→64.67° in ONE frame with NO via-point
  transition (`insert_remove_reason=NONE`, stable 4x-duplicate
  TopFrameCollision signature throughout) — but UNLIKE the pure prior-
  session pattern, `converged` DOES flip to `false` for ~0.65s right at
  the jump (`max_correction_this_iteration` rises to 0.060 before
  clearing), then kink settles at a NEW plateau (~67.8°) rather than
  returning to its prior ~17°. A third, distinct signature: no
  transition, but not fully "always converged" either.
- REEL-IN (t=762.9-820.7s, ~58s): tether length falls 81.3m→59.25m, but
  `rov_velocity_magnitude` is NOT uniformly near-zero here (several
  readings 0.2-0.9 m/s) — less cleanly isolated than the payout segment,
  disclosed rather than treated as equally clean. `oscillation>30°` rate:
  0.27% (6/2246) — the LOWEST of any window checked this session. The two
  events found in this window (777.22s, 779.62s) are BOTH
  transition-driven (`INFERRED_NEW_CROSSING` present) — the same
  repeated reset-climb-settle flicker pattern as the anchor-D candidate,
  not the stable-set mystery pattern.
- **Direct comparison (as asked, reported plainly either way): MIXED,
  not a clean support or contradict.** Payout (ROV fully stationary)
  shows a large-oscillation rate (3.57%) well above the whole-flight
  baseline and comparable to real maneuvering — proving tether-length
  change ALONE, with zero ROV motion, CAN produce large kink swings, so
  the pattern is not purely a motion artifact. But reel-in (also mostly
  stationary) shows the LOWEST rate of any window (0.27%), and its two
  events are ordinary transition flicker, not the mystery pattern.
  Payout and reel-in do NOT behave the same as each other despite both
  being "stationary" tests — direction/rate of length change may matter,
  an open question this single test doesn't resolve.

**Step 4 — whole-flight scan, Stage 6 already earning its keep:** 580
rows (of 42,597 active) show `kink_angle_oscillation_range_deg`>30°,
clustering into 20 distinct events (>2s gap) spanning t=404.7-823.2s —
NOT confined to the (unreliable) anchor times. Classified all 20 by
transition-context: 8 coincide with a real via-point transition
(`INFERRED_NEW_CROSSING` — ordinary, already-understood flicker); of the
remaining 12 with a STABLE via-point set throughout, 5 are fully
converged the entire time (`converged=true`, `max_correction_this_
iteration=0.000000`, `contact_multiplicity=1` throughout) — the EXACT
signature confirmed twice before this session (free-flight screenshot
#8, 76°; live 57.4m-dataset "bonus finding," 95.78°) — now reproducing a
THIRD time, independently, with comparable magnitude: peak kinks of
74.5°, 79.5°, 59.6°, 59.3°, 64.0° at t=471.10s/494.14s/702.39s/734.46s/
748.19s (members: TopFrameCollision x4, BasePlatformCollision x1). NONE
of these 5 were screenshotted by Snyman — Stage 6 caught real, large,
previously-invisible events the flight itself didn't flag. The remaining
7 (no transition, but WITH brief non-convergence) form the same third
category the payout-phase t=730.029s event belongs to.

**Verdict (Step 5):** the anchor-D candidate (unconfirmed) looks MILDER
than the confirmed mystery pattern — ordinary transition flicker,
consistent with "small flicker, then settled." But the mystery pattern
itself is NOT absent from this flight — it reproduces a third time,
independently, in 5 separate stable-via-point-set fully-converged events
reaching 59-79.5°, none of which were screenshotted. Anchor F's
candidate is a genuine tight-but-stable pass (kink stays under 15°
throughout), no oscillation signature. Not forcing either the anchor-D
candidate or anchor F into a false match with the mystery pattern — the
data doesn't support that for either specific candidate, even as the
broader pattern keeps reproducing elsewhere in the same flight.

---

## Post anti-clip investigation — NOT proven safe, real penetration found (2026-08-08, read-only)

Scope-narrowing investigation: does the tether ever visually cut through
ManifoldStructure's vertical posts (0.3x4x0.3m)? Read-only throughout —
no shared solver code touched.

**Step 1, exact clamp logic, quoted verbatim** (`_closest_point_on_box_
boundary_3d`, tms.gd):
```
var clamped: Vector3 = Vector3(
    clampf(point.x, -half_extents.x, half_extents.x),
    clampf(point.y, -half_extents.y, half_extents.y),
    clampf(point.z, -half_extents.z, half_extents.z),
)
if not clamped.is_equal_approx(point):
    return clamped
```
**Adversarial finding:** this is NOT unconditional in the sense that
matters. It reacts only to a point's FINAL position at the moment this
function is called — it has zero knowledge of the point's own swept path
this substep. A point that enters one side of a thin box and exits the
far side within a single substep (full tunneling) is invisible to this
check entirely: on entry it would be caught (if evaluated mid-tunnel),
but if the substep's end position already lands outside on the far side,
`clamped.is_equal_approx(point)` is true-outside either way and nothing
here ever flags it. This is shape-agnostic at the code level — it
applies identically to plates and posts. Confirmed the non-plate/post
fallback branch (`is_plate_like=false`) IS real and correctly implemented
("original 3-way smallest-absolute-margin face push") — posts are not
silently skipped, contrary to an initial hasty misreading during this
task that was caught and corrected before being reported.

**Step 2, geometric reasoning:** posts (thin in TWO axes, 0.3x0.3
footprint) lack the plate-specific `is_plate_like` edge-consistency
refinement entirely (that whole branch is skipped for posts) — meaning
posts do NOT get the same "per-member-consistent escape axis" fix
plates received (the escape-axis-consistency task, documented earlier in
this log). Two adjacent rope points near a post's corner could
independently pick different escape axes via the plain nearest-margin
tie-break, a live, unfixed asymmetry — not itself a "clips through
solid geometry" failure (each point still lands on a valid surface), but
a related visual-quality gap plates already got a fix for.

**Step 3, empirical check across all 3 live_flight_*.csv files (only
CSVs in the repo; no other rope-test output was ever saved to disk) —
SELF-CAUGHT SIGN ERROR, disclosed:** first pass filtered for POSITIVE
`penetration_depth_meters`, which is backwards — verified directly
against `_leg_trace_box_signed_distance`'s own SDF formula that NEGATIVE
means inside, positive means outside. Corrected before reporting.

**Real finding: posts show genuine, sustained penetration in live flight
data; plates show none, ever.**
- POSTS: 11,348 engaged rows across all 3 files. 1,150 (10.1%) show
  `boundary_classification=INSIDE` with negative `penetration_depth_
  meters`. Deepest: -0.133786m (13.4cm — over 40% of the post's own
  0.3m width) at t=333.182s, `PostBackRightCollision`,
  `live_flight_free_explore.csv`.
- PLATES: 60,000 engaged rows across all 3 files. ZERO negative
  readings. Every single row is `FLOATING`. Deepest (least-positive)
  reading: +0.35m, always comfortably clear.
- The deep-post event is SUSTAINED, not a single-frame blip: 23
  consecutive rows, t=332.90-333.77s (~0.87s real time), penetration
  staying -0.11 to -0.13m the whole time, `converged=true` and
  `max_correction_this_iteration=0.000000` throughout — the solver
  considers this fully converged while its own via-point candidate sits
  13cm inside solid geometry. Two `tunneling_risk_ratio` spikes bracket
  the episode exactly at its start (t=332.945s, ratio=2.40,
  displacement=0.72m — more than double the post's own 0.3m critical
  dimension) and near its end (t=333.734s, ratio=2.23, displacement=
  0.67m) — real, single-substep jumps large enough to plausibly cross
  the post's full width, consistent with Step 1's own theoretical
  concern. `kink_angle_deg` stays comparatively stable (~25-27°)
  throughout — this is NOT the oscillation "mystery pattern," a
  genuinely different failure mode.
- **Important scope caveat, stated precisely rather than overclaimed:**
  `penetration_depth_meters` measures the ROUTER's own computed via-point
  candidate (`via_points`, pre-correction), not a direct read of the
  final rendered rope's own position (`_rope_points`, post-correction).
  `live_clearance_meters` — the field that DOES measure the actual
  rendered rope against the box — is not logged in the CSV at all (the
  same schema gap disclosed in an earlier session). This finding proves
  the ROUTING layer hands the correction passes a starting point deep
  inside a post's volume, sustained for nearly a second, in real
  piloted flight — it does not by itself prove the rendered rope was
  visibly inside the post, only that the system got measurably closer to
  that outcome than it ever does for plates, with the exact mechanism
  the correction passes exist to prevent.

**Step 4, targeted headless test (`--rope-test-orbit`, fast circular
sweep around a fixed center — the closest available match to "fast
lateral motion across a member" in `_debug_rope_test.gd`'s own flag
set):**
```
--rope-test --rope-test-orbit --rope-test-orbit-center=1.4,-22.7,-36.6 --rope-test-orbit-radius=0.5 --rope-test-orbit-height=0.0 --rope-test-orbit-degrees-per-sec=270 --rope-test-duration=15 --leg-trace --leg-trace-csv=...
```
(orbit center = `PostBackRightCollision`'s own TMS-local position,
converted by hand from its world position). RESULT: 1,556 post-engaged
rows, ZERO negative penetration (a genuine null result for actual
penetration under this specific synthetic sweep), but `tunneling_risk_
ratio` reached 7.60 (58/1555 rows, 3.73%, exceed 1.0).
**Matched comparison run, identical radius/height/speed, centered on
`TopFrameCollision` instead** (using the harness's own default orbit
center constant): 896 plate-engaged rows, ALSO zero negative
penetration, max tunneling_risk_ratio=6.62, but 312/892 rows (34.98% —
nearly 10x the post rate) exceed 1.0. **Under this specific synthetic
stress test, plates show a HIGHER tunneling-risk-ratio rate than posts,
not lower** — the opposite of what the real-flight asymmetry would
suggest, reported honestly rather than smoothed over. This synthetic
sweep did not reproduce the real event's own character (sustained,
router-side, mostly-low-tunneling-ratio-in-between) — it stresses raw
substep displacement generically, not the specific via-point-selection
persistence the real event showed.

**Step 5, direct comparison:** the anti-clip guarantee does NOT hold
equally well for posts as for plates, by the only measure that matters —
real penetration_depth_meters data. Plates: 0/60,000 negative, ever,
across every prior session. Posts: 1,150/11,348 (10.1%) negative, one
episode reaching 13.4cm sustained for nearly a second. The synthetic
orbit test's own tunneling_risk_ratio comparison points the OTHER way
(plates riskier by that specific metric) — these two results are not
contradictory, they're measuring different things (raw substep
kinematics vs. actual real-flight routing-decision outcomes), and both
are reported as found, not reconciled into a single number.

**Step 6 verdict: NO — NOT proven safe. This task found real,
non-synthetic evidence of a genuine penetration episode specific to
posts, never observed on plates across 60,000 real samples.** This does
NOT close the anti-clip scope question — it OPENS a new, separate
investigation thread (post via-point placement / persistence near
post geometry) distinct from the ongoing kink/oscillation work. Future
kink investigation on this branch should NOT assume clipping is off the
table for posts specifically. The mechanism looks more like a sustained
ROUTING-decision issue (the same bad via-point candidate re-selected
frame after frame near a post) than a one-off Verlet-tunneling glitch,
based on the low tunneling_risk_ratio for most of the 23-frame episode
and its "converged=true" complacency throughout — but this is
inference from the available diagnostic fields, not a confirmed root
cause, and no implementation was proposed or attempted per this task's
own read-only scope.

**UPDATE (2026-08-08, Stage 8 built and validated, `live_clearance_
meters`/`live_clearance_member_name` added to the tracer):** the tool
this finding's own scope gap needed now exists and works — but OPEN
ITEM #5 itself remains OPEN, not resolved. `live_clearance_meters`
directly logs the same value the HUD's own "TETHER CLEARANCE" readout
displays: the TRUE closest-approach distance between the final,
post-correction, post-safety-pass rendered rope (`_rope_points`, the
same array handed to the mesh renderer) and every `_wrap_members`
surface — confirmed by reading `_update_live_clearance`'s own call site
(`_update_live_clearance(points)`, where `points` is `_simulate_rope`'s
own direct return value, called immediately before the visible tube
mesh is built from that same array). Not a router candidate, not an
intermediate value. Re-ran the exact `--rope-test-orbit` repro used in
the original post investigation (same center/radius/height/degrees-per-
sec) with the new column active: still ZERO rows with negative
`penetration_depth_meters` for posts (0/1585 — matches the original
finding, this synthetic sweep still doesn't reproduce actual router-
candidate penetration). At every one of the 68 rows where `tunneling_
risk_ratio` exceeded 1.0 (up to 7.67x), `live_clearance_meters` stayed
comfortably positive — minimum recorded anywhere in the whole test,
including at those spikes, was 1.098m. This is a real, genuine reading,
but it does NOT answer whether the rendered rope was ever actually
inside a post during the REAL live-flight episode (`live_flight_free_
explore.csv`, t=332.90-333.77s) — that CSV predates Stage 8 and cannot
be retroactively filled in, and no test run to date (headless or live)
has reproduced actual negative `penetration_depth_meters` for a post
to check what `live_clearance_meters` does at that specific moment.
**OPEN ITEM #5 stays open.** The next live-flight session (or a better-
targeted synthetic repro that actually achieves negative `penetration_
depth_meters` for a post, unlike this orbit sweep) is what would
finally close it — Stage 8 is now the tool to check it with when that
happens, not a retroactive answer to the historical event.

---

## Record-tight 0.07m clearance analyzed with Stage 8 — genuinely close, never penetrating (2026-08-08)

`live_flight_stage8_post_clearance.csv`: 33,133 rows, `elapsed_time_
seconds` 24.655-309.116s, `hud_run_elapsed_seconds` 0.0-284.425574s (a
REAL undock at hud_run_elapsed_seconds=0.0, confirming Stage 7's fix
tracks correctly in a genuine subsequent session, not just its own
validation run). Full 66-column schema, zero empty cells. Single live
run — reported with the same single-run caution as always.

**Screenshot-correlation validation (Stage 7 + Stage 8 both tested for
real, together):** matched all 5 of this session's screenshots by
member + `live_clearance_meters` value within the correct tether-length
regime (confirmed two clean plateaus: 57.33m held ~hud=38-166s+, jumping
to 64.5m by ~hud=225s, exactly matching the screenshots' own "tether now
64.5m" note). All 5 matched to within 0.0000-0.0002m of the on-screen
reading — PostFrontLeftCollision 0.22m (hud=80.15s), 0.44m (hud=104.76s),
PostBackRightCollision 0.21m (hud=156.10s), PostFrontRightCollision
0.20m (hud=219.29s), 0.26m (hud=249.35s). Independent confirmation,
in a second context beyond Stage 8's own build-time validation, that
`live_clearance_meters` reads correctly.

**The T+52.7s / 0.07m record event — GLOBAL minimum `live_clearance_
meters` across the entire file: 0.069776m, `PostBackLeftCollision`,
`hud_run_elapsed_seconds`=52.361775s (frame 4478).** Matches the HUD's
own reported figure to 2 decimals and the exact member. Note: an
initial naive search (filter by leg member_id=PostBackLeftCollision
first, then find the row closest to the literal T+52.7s label) landed
on the WRONG frame — `live_clearance_meters`/`live_clearance_member_
name` are FRAME-level fields (same value repeated across every leg row
that frame), so filtering by a specific leg's own member_id first
finds an unrelated frame's clearance reading. Corrected by filtering on
`live_clearance_member_name` directly instead — caught before
reporting, disclosed rather than silently fixed.

At the exact frame (4478): `penetration_depth_meters` (router
candidate) = -0.002397 — barely negative, essentially at the boundary,
NOT deep like OPEN ITEM #5's own -0.134m finding. `converged=false`,
`max_correction_this_iteration=0.130224` (a real, large in-progress
correction), `contact_multiplicity=2.0` (elevated), `tunneling_risk_
ratio=1.866` (real, moderate). `kink_angle_deg` jumped +14.7° that
frame (`kink_angle_delta_deg`). One frame later (hud=52.41s,
`live_clearance_meters` already back up to 0.201m, `converged=true`,
`contact_multiplicity=0`) — a brief (~1-2 frame), real struggle that
recovered almost immediately, not a sustained multi-second episode like
OPEN ITEM #5's own 23-frame case.

**A striking, direct confirmation of the exact scope gap OPEN ITEM #5
identified, visible in the SAME window:** frames 4486-4497 (hud=52.50-
52.68s) show `penetration_depth_meters` for the TopFrameCollision
router candidate at -0.115 to -0.127m — deeper "penetration" by the
router's own bookkeeping than the flagged event itself — while
`live_clearance_meters` at those SAME frames stayed a comfortable
0.48-0.50m, nowhere near TopFrameCollision. The router candidate and
the true rendered rope told two completely different stories at the
same moment, exactly as OPEN ITEM #5's own scope gap predicted.

**Whole-file scan (Step 4): ZERO rows anywhere show `live_clearance_
meters` below 0.05m other than the one flagged 0.069776m event, and
ZERO rows show a negative value anywhere in the entire 33,133-row
file.** The rendered rope never actually touched or penetrated any
structure member during this flight, including at its own closest-ever
recorded approach.

**Verdict:** this session shows a genuinely tight-but-never-penetrating
pass, even at the new record. Does NOT change OPEN ITEM #5's own
status — that event (a different flight, `live_flight_free_explore.csv`,
sustained 23 frames, -0.134m router-candidate depth) remains
uniquely deep and sustained by comparison; this session's own closest
call was brief (1-2 frames), shallow (-0.0024m router candidate) and
fully recovered. OPEN ITEM #5 stays open — this session adds a second,
independent confirmation that Stage 8 works correctly and a useful
data point (routine close approaches recover fine) without resolving
the original deep-penetration question either way.

---

## Operator-witnessed "cutting through" near PostFrontRight — investigated, NOT confirmed (2026-08-08)

`live_flight_stage8_post_dwell.csv`: 69,797 rows, `elapsed_time_seconds`
140.137-757.983s, `hud_run_elapsed_seconds` 0.0-617.72798s, full
66-column schema, zero empty cells. First time this branch has
investigated an OPERATOR-witnessed (not just tracer-flagged) visual
event. Treated with real care, per the task's own instruction — the
verdict below is a genuine, not-forced result, not a confirmation
manufactured to match the report.

**Anchor confirmed:** the "WORST THIS RUN: 0.11m (Valve5GuardCollision)"
marker matches exactly — global min for that member is 0.106390m at
`hud_run_elapsed_seconds`=334.788056s, confirming the dataset and the
anchor timing line up correctly before searching forward.

**Headline result, whole-file scan: ZERO rows anywhere in 69,797 rows
show `live_clearance_meters` at or below 0.0.** No confirmed real
rendered-rope penetration exists in this file, at any time, against any
member. This would have been the first such confirmed occurrence in
this branch's history — it is NOT what the data shows.

**Extensive search for the described episode, multiple methods, no
clean match found:**
- Via-point transition clustering (`INFERRED_NEW_CROSSING` events for
  PostFrontRight/PostBackRight after hud=335s): only 9 events total,
  mostly isolated singles seconds-to-tens-of-seconds apart, no dense
  rapid-fire cluster.
- Kink-oscillation clustering (`kink_angle_oscillation_range_deg`>30 for
  the right posts after hud=335s): only 1 cluster (hud=423.29-423.45s,
  max 35.1°, live_clearance never below 0.216m in those rows) — modest,
  not dramatic.
- Direct low-clearance scan (`live_clearance_member_name` = a right
  post, `live_clearance_meters`<0.15m, anywhere after hud=335s): only 2
  frames in the ENTIRE 335-618s span — hud=335.90s (0.1355m) and
  hud=607.24s (0.0872m) — both isolated single dips, not a sustained
  "jumped up and down" pattern.
- The chaotic churn window immediately after the anchor (hud=334.5-
  337.7s) IS real and dramatic — kink swings up to 91.5°, via-point set
  trading rapidly between `PostBackRightCollision`, `PostFrontRightCollision`
  (duplicated), `BasePlatformCollision`, `Valve5GuardCollision`,
  `PostFrontLeftCollision` — but `live_clearance_meters` never drops
  below ~0.106m throughout it, and it isn't cleanly centered on
  `PostFrontRightCollision` the way the screenshot implies.

**Best single candidate found: hud=607.240s, `PostBackRightCollision`,
`live_clearance_meters`=0.087180m** — the closest right-post approach
anywhere in the post-anchor span. Coincides exactly with a real
`INFERRED_NEW_CROSSING` transition (PostBackRightCollision joining the
via-point set) and ~0.45s of genuine active non-convergence
(`converged=false`, `max_correction_this_iteration` up to 0.12,
`contact_multiplicity=2`) before fully recovering by hud=607.74s. A
real, substantive close call — but a SINGLE dip-and-recover, not a
repeated multi-cycle pattern, and it falls at hud≈607s — roughly
270-470s after the anchor, far outside even the generously-stated
60-120s estimate. Flagged honestly as a timing mismatch, not
force-fitted to the description.

**A real, technically-grounded explanation for the discrepancy,
offered without doubting the observation:** the rendered tether tube
has its own visual radius, confirmed directly from code —
`@export var tether_tube_radius: float = 0.05` (tms.gd). `live_
clearance_meters` measures the tracked CENTERLINE's distance to the
nearest surface — the tube's own rendered OUTER surface sits a further
0.05m closer than that. A centerline reading of 0.087m (this session)
or 0.070m (the prior session's own record) means the tube's visible
edge is only ~0.02-0.04m from the structure — close enough that between
DISCRETE logged samples (this is a per-frame sampled diagnostic, not a
continuous trace), the tube's own rendered surface plausibly brushed or
briefly overlapped the structure visually, without the tracked
centerline ever crossing zero. This is a real, plausible reconciliation
between "the diagnostic shows no confirmed penetration" and "the
operator saw something that looked like cutting through" — not a
dismissal of either.

**Verdict:** this investigation does NOT confirm real rope penetration,
and the specific episode located does not cleanly match the operator's
full description (repeated cutting-through with one clean flick). The
closest candidate found is a real, single, substantive near-miss
coincident with a genuine via-point transition — consistent with
routing working correctly, not failing — but at a time far removed
from the anchor, and without the surrounding "mostly penetrating"
context to compare a "flick" against. Reported honestly rather than
forcing a fit. OPEN ITEM #5 stays open, unaffected by this finding
either way.

---

## Stage 9 (`live_clearance_surface_meters`) + post edge-consistency scope check — B1 STOPPED before implementation (2026-08-08)

**Stage 9, additive, committed (`06ab7ed`):** new column `live_clearance_
surface_meters` = `live_clearance_meters` - `tether_tube_radius` (0.05m),
answering "did the rendered tube's own visible surface come close to or
touch geometry" directly, rather than requiring the subtraction by hand
against the centerline-only Stage 8 reading. Pure arithmetic on two
already-correctly-timed vars on the same script — no new geometry
computation. Verified exact (0 mismatches, 1134 rows) against a smoke
test. Regression battery (5-scenario, before/before2/after, flag OFF)
passed.

**Extend plate edge-consistency refinement to posts — SCOPE
INVESTIGATION ONLY, STOPPED before any implementation, per this task's
own explicit instruction.** Traced the real call graph, not assumed:
`_closest_point_on_box_boundary_3d`'s `is_plate_like` branch is reached
via `_compute_exit_point_3d` (tms.gd ~6039), which is called directly
from `_first_crossing_in_segment` (~5734) — and `_first_crossing_in_
segment` is called from BOTH `_find_via_points` (DEFAULT's own main
entry point, line ~4735/4749) AND `find_taut_via_points_sag_aware`
(NEW_SOLVER's own main entry point, line ~5152) — confirmed by reading
the actual function-boundary line ranges, not inferred from naming.
**`_first_crossing_in_segment`/`_compute_exit_point_3d`/`_closest_
point_on_box_boundary_3d` are literally shared code between both
routers — there is no way to extend `is_plate_like` coverage to posts
that affects NEW_SOLVER only.** DEFAULT's own protected routing path IS
involved. Per this branch's own standing rule (explicit fresh
authorization required specifically for touching `_find_via_points`/
`_first_crossing_in_segment`, separate from general task authorization)
and the task's own B1 instruction ("if DEFAULT is involved at all, STOP
and report clearly before proceeding") — stopped here. No B2
implementation, no B3 verification, no B4 commit/tag for this half of
the task — there is nothing to commit.

**Second, independent reason this needs real design, not a flag flip
(found during the same B1 read):** the plate branch's own internal
logic (`wide_axis_a`/`wide_axis_b` derived from a single `thin_axis`,
i.e. ONE thin dimension + TWO wide dimensions) has no direct semantic
equivalent for a post's own proportions (TWO thin dimensions + ONE long
axis, the opposite shape) — "route around whichever wide-axis edge is
closer" doesn't have an obvious post-shaped analog. Confirmed via the
same adversarial read this task's own B1 instructions asked for, not
assumed to transfer cleanly just because the goal (consistent escape
axis) sounds shape-independent.

If this work is picked up again: needs (1) explicit fresh authorization
naming `_find_via_points`/`_first_crossing_in_segment` specifically, not
just "extend the plate refinement," and (2) a genuine geometric design
for what "consistent escape axis" even means for a tall-thin post shape
before any code is written — not a straightforward extension of the
existing task.

**UPDATE (2026-08-08, `019cca9`):** the design work this section called
for now exists — see `POST_EDGE_CONSISTENCY_DESIGN.md` (repo root) for
the full geometric design (a separate, parallel `is_post_like` branch,
not a shared/generalized one; core mechanism reused from the plate fix,
generalized to a variable-size contending-axis set to handle a post's
own end caps, which have no plate analog). Design-only, no code written
— the explicit authorization requirement above still applies before any
implementation.

## Stage 10 (`wide_axis_a_margin`+, plate tie-break instrumentation) — Gap 2 resolved, centered-payout-jump ROOT-CAUSED (2026-08-08)

**Stage 10, additive tracer logging, committed.** Six new per-leg columns
(`wide_axis_a_margin`, `wide_axis_b_margin`, `margin_difference`,
`chosen_wide_axis`, `path_along_wide_axis_a`, `path_along_wide_axis_b`)
redundantly recompute the plate branch's own wide-axis tie-break
(`_closest_point_on_box_boundary_3d`'s `is_plate_like` branch) for
logging only — see `LEG_TRACE_TRACKER_SPEC.md`'s own Stage 10 section
for full column definitions and verification. Regression battery
(5-scenario, before/before2/after, flag OFF) passed, bit-identical
except one already-established jitter-tolerance difference
(`time_to_visible_sag` 0.03 vs 0.04 on S2, same tolerance every prior
stage's battery has accepted).

**Step 1: no numeric "in contention" threshold exists** — confirmed by
direct code read. The wide-axis tie-break runs unconditionally on every
call; the only real thresholds in the function
(`PLATE_EDGE_ROUTE_MAX_RATIO`, `blend_half_width`) gate a different
decision (edge/face/blend routing), not whether the tie-break itself
engages.

**Step 3, direct finding: does `chosen_wide_axis` flip during centered
payout/reel-in? Literal test: NO. Closely-related test: YES, constantly,
823 times.**

- **Literal Step 3 test** (`--rope-test-obstacle --rope-test-obstacle-
  target=topframe --rope-test-incremental-payout --rope-test-
  incremental-start=8.4 --rope-test-incremental-end=14`): ROV held
  perfectly stationary directly above TMS's own anchor, X=Z=0 relative
  to `TopFrameCollision`'s own geometric center (dead vertical line
  through the plate's own middle), `tether_length_meters` swept 8.4m →
  14m → 8.4m (2976 frames, 1920 plate-engaged rows, both routers).
  `chosen_wide_axis` did NOT flip once — stayed `"z"` for the entire
  sweep in both DEFAULT and NEW_SOLVER. But it also did NOT stay
  symmetric: the via-point settled at exactly `via_point_local_x=0.0`
  (true center) but `via_point_local_z=1.3875` (0.075m PAST the plate's
  own 1.3125m half-extent) — `wide_axis_a_margin=-0.075`,
  `wide_axis_b_margin=1.3125`, a large, one-sided, constant margin gap,
  not a near-tie. Root cause of the no-flip result: with the ROV frozen
  and the anchor/end geometry unchanged, the crossing/via-point
  computation is a pure function of that fixed geometry — sweeping
  `tether_length_meters` alone (slack/allocated length) changes nothing
  about it. A single unique combination of every Stage 10 column was
  observed across all 2976 frames. **Length-only sweeps at a frozen,
  perfectly centered position cannot exercise the tie-break at all** —
  Step 3's own literal scenario was the wrong test shape for this bug.
- **Follow-up test, closely related, NOT literally specified by Step 3
  but directly diagnostic** (`--rope-test-obstacle --rope-test-obstacle-
  target=topframe --rope-test-sweep-to=0.5,8.34375,-0.5 --rope-test-
  sweep-oscillate --rope-test-sweep-seconds=4 --rope-test-duration=40`):
  ROV oscillates from the plate's dead center toward a point offset
  equally in +X and -Z (a 45°-diagonal lateral move relative to the
  plate's own two wide axes), re-deriving `tether_length_meters` from
  live distance + slack each frame — i.e. genuinely "paying tether
  in/out" as it moves, much closer to an operator's real stick input
  than a frozen-position length-only sweep. Result: **823 `chosen_wide_
  axis` flips out of 1516 plate-engaged rows in DEFAULT (54%), 823/1516
  in NEW_SOLVER (54%) — flipping on more than half of all logged
  frames**, `via_point_local_x`/`via_point_local_z` swapping between
  ~(1.3875, 0) and ~(0, -1.3875) — a ~1.9m via-point relocation — nearly
  every single frame, with `kink_angle_deg` swinging 8°-38°+ in the same
  window (DEFAULT), a magnitude fully consistent with a visible "jump."
- **Root cause, precisely quantified:** during this diagonal approach,
  `path_along_wide_axis_a` and `path_along_wide_axis_b` (the two values
  the tie-break's `<=` comparison actually decides between, when the
  escape direction is nonzero) are **not close — they are equal to
  within 1e-6**, across all 1516 rows (`min`/`max` of
  `abs(path_along_wide_axis_a - path_along_wide_axis_b)` = `0.0` /
  `1.0000000000287557e-06`; median exactly `0.0`; p99 still `0.000001`)
  — because the test's own diagonal sweep direction makes the two
  components genuinely, mathematically equal by construction, and the
  observed ~1e-6 "difference" is pure floating-point noise from the
  physics solver, not real geometric asymmetry. The tie-break has **zero
  deadband/hysteresis**: `sign(path_along_wide_axis_a - path_along_wide_
  axis_b)` flips 964 times across the same 1516 rows, and `chosen_wide_
  axis` tracks that sign flip almost exactly (823 of those translate to
  an actual axis change — not all sign flips move the axis, since
  ties-within-margin still resolve consistently frame to frame in some
  windows, but the overwhelming majority do). **This is the mechanism
  behind Snyman's live-witnessed "paid in/out through the center, jumps
  to one side" report**: not the length-sweep Step 3 literally asked
  about, but any real motion (which naturally has near-equal X/Z
  components whenever it isn't purely axis-aligned relative to the
  plate) landing the escape direction near a genuine 45° tie between the
  plate's two wide axes, where the current `<=` comparison has nothing
  to prevent it from re-deciding every physics frame based on noise
  alone.

**Step 4 / Gap 2 resolution — real numeric answer, not a guess:** Gap
2's original premise (an unstated MARGIN-closeness threshold gating the
tie-break) does not match the evidence — margins were never close in
either test (1.18-1.39m apart throughout the flipping episode). The
genuine "in contention" zone is a **PATH-DIRECTION tie** (`abs(path_
along_wide_axis_a - path_along_wide_axis_b)` at or below the solver's own
noise floor, empirically ~1e-6 in this data), not a margin tie. A
concrete fix (NOT implemented — would require touching
`_closest_point_on_box_boundary_3d`, shared/protected code, out of
Stage 10's diagnostic-only scope) would need a hysteresis deadband on
that comparison — e.g. retain the previous frame's `chosen_wide_axis`
unless the new frame's path-direction difference exceeds a real margin
(a candidate starting point, not validated: on the order of centimeters
of `path_along_wide_axis` difference, informed by this data's own noise
floor being ~6 orders of magnitude smaller) — rather than re-deciding
from scratch, noise-sensitive, every frame.

**Relationship to `POST_EDGE_CONSISTENCY_DESIGN.md`: same code region,
DIFFERENT bug from what that document's Gap 2 originally assumed, and
NOT the post-shaped problem that document's own main proposal (a
separate `is_post_like` branch) addresses.** This is a PLATE-only defect
in the existing, already-shipped wide-axis tie-break itself (zero
deadband on a path-direction near-tie), independent of whether posts
ever get their own edge-consistency branch. Logged here as its own
finding per this task's own instruction, and the design doc's Gap 2
section updated (`POST_EDGE_CONSISTENCY_DESIGN.md`, this commit) to
reflect the real mechanism instead of the original unquantified guess.

**Scope discipline maintained:** all of the above is diagnostic
(redundant recomputation + synthetic headless tests) — no routing/
correction code was modified to reach this finding, per this task's own
explicit constraint. Implementing a fix is a SEPARATE task requiring
fresh authorization naming `_closest_point_on_box_boundary_3d`
specifically (shared between DEFAULT and NEW_SOLVER, same standing rule
as every other shared-code touch on this branch).

---

## Stage 15 (`kink_nearest_sample_index`) — "converged-but-oscillating kink" leading hypothesis DIRECTLY TESTED, LARGELY DISCONFIRMED (2026-08-08)

**Context:** a same-day cross-flight aggregation (4 independently confirmed
live/headless occurrences, peaks 52-106.3°) proposed a leading hypothesis
purely from indirect evidence: `kink_angle_deg` is computed from whichever
of only `ROPE_POINT_COUNT` (27) uniform-arc-length-resampled `_rope_points`
samples is nearest a via-point's local position
(`_leg_trace_nearest_rope_point_index`), and that index was suspected to
silently flip between adjacent samples near a real bend, producing a
completely different angle from a barely-changed rope. Stage 15, additive
tracer logging only (new column `kink_nearest_sample_index`, see
`LEG_TRACE_TRACKER_SPEC.md`'s own Stage 15 section — zero routing/solver
code touched), exposes that raw index directly so the hypothesis could be
checked against ground truth instead of remaining indirect.

**Direct test, three independent headless captures, honest result: the
hypothesis is the MINORITY explanation, not the primary one.** Frame-by-
frame comparison of `kink_angle_deg` jumps (≥5° between consecutive logged
samples for the same `leg_id`) against `kink_nearest_sample_index` changes,
across a frozen 57.4m repro (`--rope-test-offset=-0.8,-15.5,-46.0`), a
physics-driven jitter repro (`--rope-test-jitter`), and a slow-drift sweep
repro (same offset, `--rope-test-sweep-to=-0.8,-15.5,-40.0
--rope-test-sweep-seconds=35`):

- **30 total big-kink-jump events captured across all three runs. Only 8
  (26.7%) coincided with `kink_nearest_sample_index` changing. The other
  22 (73.3%) occurred with the index EXACTLY UNCHANGED.**
- **Cleanest, most characteristic disproof instance, quoted directly**
  (sweep repro, `DEFAULT_1_ManifoldStructure TopFrameCollision_to_
  ManifoldStructure TopFrameCollision`): `kink_angle_deg` climbed smoothly
  52.93°→52.93° then JUMPED to 82.93° (frame 520→523, t=9.132s→9.180s),
  held near there one more logged frame (83.23°), then dropped back to
  48.79° (frame 526→529) — the exact "converged-but-oscillating" shape the
  original 4 events showed — while `kink_nearest_sample_index` read
  **exactly `22.0` for every single one of those frames, before, during,
  and after the jump-and-return.** Not a near-miss — the index did not
  move by even one sample through the entire episode.
- Where the index DID change, it did coincide with some jump every time
  (0 cases of "index changed but kink stayed stable") — so the originally-
  proposed mechanism is real and does happen; it just is not the dominant
  cause of these swings.

**What this rules in/out, stated plainly:** `kink_angle_deg`'s formula
itself and the identity of which two `_rope_points` samples it reads
(`nearest_i - 1`, `nearest_i`, `nearest_i + 1`) are NOT the primary driver
of the swings the original investigation was trying to explain — the
majority of big jumps happen with that identity held perfectly fixed. That
means the swing is coming from the ACTUAL WORLD POSITIONS of those
(unchanging-index) flanking points moving enough, frame to frame, to swing
the angle by 15-35°+, while `max_correction_this_iteration` stays ~0 and
`converged` stays `true` throughout (both still independently confirmed in
this same data) — i.e. the rope's own resolved shape near that bend is
itself changing substantially frame to frame in a way the existing Stage 4
convergence columns don't see, for a reason Stage 15 has not yet
identified. **Genuinely inconclusive on the deeper "why" — this is a real,
important negative result, not a new confirmed root cause**, and is
reported as such rather than forcing the original hypothesis to fit.

**Regression:** additive-only (`git diff --stat` confirmed before smoke
test); 5-scenario battery (S1 tether-test winch recovery, S2 debounce, S3
pay-out cap, S4 the 57.4m rope-test repro, S5 rope-test-with-current), flag
OFF, before (`git stash`) vs. after: 4/5 bit-for-bit identical, S4 matches
on every physically-meaningful metric (`chain_length`, `max_vertical_sag`,
`max_kink_angle_deg`, `kinks_over_20deg`, `detour_length`,
`max_jitter_seen`, `time_to_visible_sag`) with only the real-time-driven
`safety_pass_engaged_count` running counter differing slightly (243 vs
253) — the same class of wall-clock jitter Stage 10's own regression note
already established as an accepted, pre-existing tolerance on this branch,
structurally impossible to attribute to this change since `_log_leg_
trace`'s own early-return gate means none of Stage 15's new code executes
at all when `--leg-trace`/`--leg-trace-csv=` isn't passed.

---

## Stage 16 (Items 1-7 shipped; Item 8 real hysteresis fix IMPLEMENTED, TESTED, REVERTED) (2026-08-09)

**Items 1-7, diagnostic-only, committed (`43cef68`).** New leg-trace
columns (92→98): `kink_angle_deg_pre_substep`/`post_substep` (Item 1),
`reseed_count`/`reseed_this_frame` (Item 2), `[LEG_TRACE_SESSION_START]`
console-only wall-clock timestamp (Item 3), `[POST_PENETRATION]` console
tag (Item 4), `would_be_chosen_wide_axis_with_hysteresis` shadow
diagnostic (Item 5), `command_line_args` (Item 6), plus a HUD-only
smoothed kink readout in `hud_telemetry.gd` touching zero lines of
`tms.gd` (Item 7). Column-count cross-check 98=98=98. 5-scenario
regression battery (flag OFF) passed, same class of pre-existing
wall-clock-jitter tolerance already established for prior stages.

**Item 1's own answer to OPEN ITEM #7 (Stage 15's disconfirmed index-flip
hypothesis) — real data, mixed/overlapping, not a single clean cause.**
Captured via a diagonal-sweep repro (60 big `kink_angle_deg` jumps):
37/60 already show the jump in the PRE-substep snapshot vs. the previous
frame's own final value (pointing at curve construction/reseeding), and
38/60 ADDITIONALLY diverge further between pre- and post-substep within
the SAME frame (pointing at the correction/iteration loop itself) — both
mechanisms are real and frequently overlap in the same jump event, not
mutually exclusive. Item 2's own reseed correlation: 0/60 of these same
jumps coincided with `reseed_this_frame=true` — reseeding is NOT
implicated in this particular data, a real (if negative) finding,
narrowing (not yet closing) OPEN ITEM #7: the remaining candidate is the
correction/iteration loop's own per-substep reshaping, not a discrete
reseed event.

**Item 5's own real validation attempt — inconclusive, disclosed
honestly.** Three targeted headless repros (frozen-offset diagonal sweep,
a small-slack vertical approach, a balanced-offset approach) were tried
to reproduce a genuine near-45° wide-axis tie for M-validation before
Item 8 was implemented. All three either stayed dominated by one axis
(zero real ties) or failed to engage any plate member at all — none
reproduced the exact tie condition. Item 5's shadow logic was confirmed
CORRECT wherever it WAS exercised (0 discrepancies vs. the real `chosen_
wide_axis` across 1109+ non-tied plate-engaged rows), but this is a
weaker validation than a genuine tie would have provided. Item 8 was
implemented anyway on the strength of `PLATE_TIEBREAK_HYSTERESIS_
DESIGN.md`'s own already-published, real Run A/B/C numbers (not
superseded by anything found this session, but not freshly re-confirmed
either) — this incomplete validation is exactly why Item 8's own
mandatory five-pass verification existed as a second, independent gate,
and why it mattered that Pass 4 was not skipped.

**Item 8, IMPLEMENTED then REVERTED — mandatory five-pass verification
caught a real problem `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own Step 4
risk analysis did not anticipate.** Implemented precisely per that
document's Step 3 (member-keyed `_wide_axis_hysteresis_state`, resolved
once per frame in `_simulate_rope` before the substep/iteration loop,
threaded through `_closest_point_on_box_boundary_3d`/`_compute_segment_
wrap_correction` via a new `resolved_wide_axis` parameter with a `-1`
"not supplied" sentinel, all three real correction-pass call sites
updated per that document's own Step 5 authorization list). `git diff`
confirmed additive/scoped (132 insertions, 10 deletions — the 10 being
exactly the 2 function signatures and 8 call-site/branch lines the
change touched, verified line by line, not just by count).

- **Pass 1 (build)**: clean.
- **Pass 2 (adversarial recheck, genuinely different method)**: an
  independently-written Python model of the Step 3 formula (built fresh
  from this document's own pseudocode, not copied from the GDScript),
  replayed against real logged `path_along_wide_axis_a/b` data, agreed
  with the GDScript shadow computation on 2110/2111 frames (99.95%) — the
  one disagreement traced to a disclosed simplification in the Python
  model's own deadband proxy, not a GDScript defect. The FORMULA is
  implemented correctly; the problem below is in the mechanism/design,
  not the code.
- **Pass 3 (regression, non-tie scenarios)**: reasoned (not freshly
  re-measured with Item 8 temporarily restored — a working-tree file
  swap outside the normal edit workflow was declined by this session's
  own safety controls and not worked around) from already-collected
  data: every S1-S5 battery scenario's own `abs(path_along_wide_axis_a -
  path_along_wide_axis_b)` was already confirmed far outside any
  plausible deadband (minimum 45.2 vs. a ~0.01-0.05 deadband for that
  geometry), so hysteresis's own first-frame-matches-fresh guarantee
  holds for their entire duration.
- **Pass 4 (real-world relevance) — THE FINDING.** Reconstructed the
  exact 45°-diagonal repro this document's own Run A used (`--rope-test-
  obstacle --rope-test-obstacle-target=topframe --rope-test-sweep-to=
  0.5,8.34375,-0.5 --rope-test-sweep-oscillate --rope-test-sweep-
  seconds=4 --rope-test-duration=40` hangs on this branch's own known
  pre-existing issue — reconstructed manually as `--rope-test --rope-
  test-offset=0,8.34375,0 --rope-test-slack=0.02` plus the same sweep
  flags, matching `_obstacle_target_topframe`'s own internal `_offset =
  TMS_TOPFRAME_LOCAL_CENTER * 2.5` and `_slack = 0.02` exactly, confirmed
  by reading `_debug_rope_test.gd`). BEFORE (no hysteresis) vs. AFTER
  (Item 8 live), same repro, same leg
  (`DEFAULT_0_ANCHOR_to_TMS TopFrameCollision`, n=2308 before / 2111
  after real logged rows):

  | metric | BEFORE | AFTER |
  |---|---|---|
  | `chosen_wide_axis` flip rate (diagnostic, unaffected by Item 8 by design — see below) | 54% | 54% |
  | `would_be_chosen_wide_axis_with_hysteresis` flip rate (shadow preview) | n/a | 0% |
  | mean `kink_angle_deg` | 20.39° | 25.67° |
  | median `kink_angle_deg` | 8.40° | 27.19° |
  | fraction of frames with `kink_angle_deg` > 20° | 31.0% | 79.7% |
  | median frame-to-frame `kink_angle_deg` delta | 0.464° | 6.547° |
  | fraction of frame-to-frame deltas > 5° | 16.9% | 58.1% |
  | fraction of frame-to-frame deltas > 20° (huge single-frame spikes) | 12.9% | 2.9% |

  **Important nuance, caught and disclosed rather than glossed over:**
  the pre-existing `chosen_wide_axis` CSV column (Stage 10) is itself a
  separate, deliberately-fresh REDUNDANT recomputation for diagnostic
  purposes — it was never wired to read the real `_wide_axis_hysteresis_
  state` Item 8 introduced (that was never part of `PLATE_TIEBREAK_
  HYSTERESIS_DESIGN.md`'s own Step 5 authorization list), so it correctly
  shows the SAME 54% flip rate before and after by design, not because
  Item 8 failed to engage. The real effect is only visible in signals
  downstream of the actual corrected `_rope_points` (`kink_angle_deg`
  itself) — and that real effect is a clear regression: eliminating the
  frame-to-frame axis flip (the diagnostic-column's own intended target)
  made the RESULTING ROPE SHAPE persistently more kinked, not less. The
  ONE metric that DID improve (huge single-frame spikes, >20° delta,
  12.9%→2.9%) is consistent with hysteresis successfully suppressing the
  most extreme discrete jumps, but this improvement is far outweighed by
  the much larger increase in persistent, moderate kink.
- **Pass 5 (fresh audit)**: every number in the table above was
  regenerated from the raw CSVs a second time via an independently
  written script before being reported here.

**Root-cause hypothesis for WHY locking the axis makes things worse (not
proven, offered for the next attempt):** this repro's own sweep moves
the ROV ALONG the plate's exact diagonal for the whole 40s duration — the
tie is PERSISTENT (never clears, confirmed: `path_along_wide_axis_a/b`
differ by ~1e-6 relative for the entire run, both slowly growing
together as tether pays out), not a brief, momentary coincidence the way
random noise around a stable true value would be. Locking onto one
arbitrary early choice (whichever axis the noise happened to favor on
the very first engaged frame) for the ENTIRE remaining engagement means
the escape geometry increasingly favors a fixed axis that has no
particular claim to being "more correct" than the other for a target
that is, geometrically, equally between both — whereas continuously
re-picking (even on pure noise) at least keeps SOME correspondence to
whichever axis is marginally closer moment to moment, which this data
suggests tracks the true diagonal escape better on average than a rigid
lock, even though any single re-pick is itself meaningless. This directly
contradicts this design document's own Step 4 assumption that "the two
candidate escape points are themselves geometrically close" for a
near-tied case — true at any single instant, but NOT true in aggregate
across an extended, persistently-tied engagement, where "geometrically
close" needs to hold over the WHOLE duration, not just at the moment of
each individual comparison.

**Not evaluated this task, candidate directions for a future attempt (do
NOT re-implement Step 3 as originally specified without addressing this
first):**
1. A hysteresis mechanism that ALSO blends toward the corner/diagonal
   escape point (reusing the existing `blend_t`/`corner_point` machinery)
   when a tie has persisted for more than some duration, rather than
   rigidly committing to one wide axis indefinitely.
2. A much narrower or adaptive deadband that shrinks the longer a tie
   persists, trading some flicker-suppression for staying closer to the
   true (if noisy) fresh answer during an extended engagement.
3. Re-deriving whether "PERSISTENT tie, many consecutive frames" is
   mechanically distinguishable from "brief, momentary tie, a few frames"
   using data already available (`kink_angle_oscillation_range_deg`,
   Stage 6, or a new engagement-duration counter) and applying hysteresis
   only to the latter case.

---

## Session close (2026-08-09) — handoff pointer, banked idea recorded

**Full session handoff and orientation: see `SESSION_HANDOFF_2026-08-09.md`
(repo root)** — three-repo situation (this clone, the original branch's
own worktree, and an unrelated third repo discovered mid-session), exact
launch commands, standing rules, key-file list. Not duplicated here —
`TETHER_INVESTIGATION_LOG.md` stays the primary living log per this
project's own established pattern; the handoff file supplements it, it
does not replace it.

**TOP WARNING, repeated here because it matters more than anything else
in this entry: the original goal — OPEN ITEM #5, the tether visibly
cutting through vertical posts — has NOT been fixed.** Stages 11-16 (the
leg-trace tracker's own expansion from 73 to 98 columns, the kink-
oscillation investigation, and the plate wide-axis hysteresis attempt)
were all legitimate, real work, but none of it advanced OPEN ITEM #5.
**Recommend the next task return to OPEN ITEM #5 directly**, not continue
down either side-investigation that grew out of it.

**Current git state, this repo, actually run — not assumed:**

```
$ git log --oneline -5
4eafec8 Stage 16, Item 8: real plate wide-axis hysteresis fix -- implemented, tested, REVERTED (not shipped)
43cef68 Stage 16, Items 1-7: substep kink snapshots, reseed tracking, session timestamp, post-penetration tag, hysteresis shadow diagnostic, harness provenance, HUD-only kink smoothing
2164010 Stage 15: kink_nearest_sample_index -- direct test of the index-flip hypothesis, largely disconfirmed
24bcc2c Stage 14: implement HUD worst-clearance mirror -- 88 to 91 columns
4517005 Stage 14 design: HUD worst-clearance mirror, root-causing the ~2s WORST THIS RUN offset

$ git tag -l
leg-trace-tracker-complete-pre-physics-changes
pre-stage16-hysteresis-live
stage16-item8-attempted-reverted
```

(This entry's own commit, plus `345cc20` — `SESSION_HANDOFF_2026-08-09.md`
itself, added earlier this session — will sit on top of `4eafec8` once
committed; the log above is the state as of writing, before this entry's
own commit lands.)

**OPEN ITEMS status, this session's close — pointers only, numbers not
duplicated:**

- **#5 (post penetration): UNCHANGED, still OPEN.** See #5's own entry
  above — the original goal, not touched this session.
- **#6 (plate wide-axis hysteresis): implemented, five-pass verified,
  REVERTED.** Full numbers in this file's own Stage 16 entry above and
  in #6's own OPEN ITEMS update — not repeated here.
- **#7 (`kink_angle_deg` oscillation): narrowed by Stage 16 Item 1, NOT
  closed.** See #7's own OPEN ITEMS update above — both curve-
  construction and correction-loop reshaping implicated, no single root
  cause isolated yet.

**Banked idea, REQUIRED to record, not optional background — Snyman's
own explicit instruction this session was that this must be built and
tested at some point, not just an idea that might get dropped:**

**Taut-string / elastic-band path tightening with dense uniform
resampling.** A real, established algorithm family (conceptually: pull
the tether taut like a string or elastic band around obstacles, then
resample it to a dense, roughly-uniform point spacing, rather than
routing via a small number of discrete per-member via-points with
axis/edge tie-breaks). The concrete correctness bound Snyman specified:
**sample spacing must be `<= half the minimum obstacle gap`** in the
scene, so no real obstacle feature can ever be thinner than the
resampling can resolve between two adjacent points — a checkable design
constraint, not a vague "enough samples" heuristic.

**Why this is directly relevant, not just a generic alternative:** this
system's own final rendered rope (`_rope_points`, `ROPE_POINT_COUNT` =
27, confirmed by reading `tms.gd`) uses only 27 samples across real
spans this branch's own regression battery routinely exercises at
50-90m. On a 90m span, 27 samples average ~3.3m apart — plausibly far
coarser than the taut-string bound above near a tight corner (a Manifold
post's own half-extents are ~0.15m; TMS's own post half-extents are
~0.1125m — the bound would require sub-meter spacing near either, not
the multi-meter spacing 27 samples actually provides at these ranges).
**This may be directly connected to OPEN ITEM #7's own Stage 15/16
finding**: the disconfirmed index-flip hypothesis and its Stage 16
follow-up both point at the SAME 27-sample discretization as the thing
whose behavior near a real bend is hard to explain with the existing
per-substep/per-reseed diagnostics — a resampling-density problem is a
plausible unifying explanation neither Stage 15 nor Stage 16 tested
directly, since both investigated WHEN the shape changes (substep vs.
reseed) rather than WHETHER 27 samples is simply too coarse to represent
the true shape near a tight corner in the first place.

**NOT pursued, NOT designed, NOT attempted this session** — flagged here
so it isn't lost, not because it was tried and stalled. **Same routing-
code authorization tier as OPEN ITEM #5/#6**: any real attempt touches
the same class of shared, DEFAULT+NEW_SOLVER code these items already
require explicit, function-named authorization for, and — given this
would very likely mean replacing the via-point model's own discretization
rather than patching it — is probably a LARGER undertaking than either
open item's existing candidate fixes. Needs its own read-only design-
investigation task FIRST (same process this branch has used for every
other shared-code change this session — see `PLATE_TIEBREAK_HYSTERESIS_
DESIGN.md`/`POST_EDGE_CONSISTENCY_DESIGN.md` for the established
pattern), not a direct implementation attempt. **Per Snyman's own explicit
instruction, this is a committed future task, not optional** — it should
not be silently dropped even if #5/#6/#7 are eventually resolved by other
means.

**Standing rules — confirmed still accurate and present**: DEFAULT
protection (`_find_via_points`/`_first_crossing_in_segment` need their
own separately-named authorization), mandatory five-pass verification
for any real behavior change, explicit-pathspec-only commits, auto
permission mode (reasonable calls proceed, destructive/workaround-style
actions get declined by the environment's own controls rather than
worked around), screenshot verification unreliable in this environment
(the headless `--screenshot` harness times out combined with `--leg-
trace`), `--rope-test-obstacle` has a known pre-existing hang (reconstruct
its own internal offset/slack manually instead) — all confirmed current
in `SESSION_HANDOFF_2026-08-09.md`'s own Section 6, not re-derived from
scratch here.

---

## STANDING PRACTICES

These apply to all future work on this branch (and this file/investigation
generally):

- **Five-pass verification is required after every task** (non-negotiable
  standing requirement): (1) **Build** — implement, verify it does what
  it's designed to on its own terms. (2) **Adversarial recheck** — a
  genuinely different method/tool than pass 1 (a code-level toggle, an
  independent hand reconstruction, raw output instead of a summary).
  (3) **Regression** — re-run the full existing regression battery fresh.
  (4) **Real-world relevance** — check against the ORIGINAL reported
  symptom, not just the narrow metric the fix targets; state clearly if
  a symptom is GONE or only REDUCED, with real (not rounded-up) numbers.
  (5) **Fresh audit** — re-derive every number in the final report from
  scratch this session, never cite a number from a prior report without
  regenerating it. Report all five passes separately, and flag any
  contradiction between passes explicitly rather than silently resolving
  it in the write-up.
- **Never touch DEFAULT's own code path (`_find_via_points`,
  `_first_crossing_in_segment`) without explicit authorization.** Every
  new-solver-only commit above confirms this by hunk-location inspection
  before committing, not just by which functions were intentionally
  edited. When a fix legitimately needs to touch shared code (7ae1830,
  f41775c, ce12bad), that is called out explicitly at the top of the
  commit message and in this log (⚠ SHARED CODE).
- **`assets/rov_model/` must never be swept into a commit.** Always stage
  and commit by explicit pathspec — this directory, wherever it lives in
  the fuller project, is never intended to be part of this branch's own
  commits.
- **Explicit pathspec commits only — never a bare `git commit -a` or
  `git add -A`.** Every commit on this branch to date stages exactly the
  file(s) the task's own diff touches (typically just `scripts/tms.gd`,
  occasionally plus `scripts/_debug_rope_test.gd` when a test harness flag
  was added), confirmed via `git status`/`git diff --numstat` before
  committing. Manual flight logs and playtest penetration logs are
  gitignored (`GODOT_PROJECT/grl-rov-simulator/manual_flight_log_*.txt`,
  `PLAYTEST_PENETRATION_LOG_*.txt`) and must stay that way — they are
  large, session-local artifacts, not source.
- **Live flight testing is the real acceptance check; headless is
  supporting evidence.** Every fix above that claims a real-world result
  grounds it in an actual `manual_flight_log_*.txt`/
  `PLAYTEST_PENETRATION_LOG_*.txt` session, not just a synthetic headless
  repro. Headless `--rope-test`/`--tether-test` runs are used for fast
  iteration, regression batteries, and precise before/after measurement,
  but a fix is not considered validated against the ORIGINAL reported
  symptom until it's been checked against (or at minimum honestly compared
  to) real logged flight data. Several entries above (c627a7c, 7e8dfad)
  explicitly disclose when a headlessly-verified fix did NOT resolve the
  real logged symptom — that disclosure discipline is itself a standing
  practice, not optional.
- **`--rope-test-obstacle` has a known, pre-existing hang issue**
  (unrelated to this branch's own changes, confirmed across multiple
  sessions) — when it hangs, fall back to reproducing its own
  characterized scenarios manually via plain `--rope-test` with the same
  computed offset/slack values, rather than treating the hang as a
  regression.
- **The current-flip scenario at offset `-1.3,-13.9,-50.5` is confirmed
  non-deterministic** (ce12bad: 4 fresh runs of unchanged code produced a
  ~44% spread in `max_jitter_seen`) — do not use it for single-run
  before/after claims. The STANDARD current-flip-stability battery entry
  (offset `25,-2,0`) is unaffected and remains reliable.

---

## OPEN ITEMS

Unresolved, in rough priority order:

1. **The 56.17m/54.33m ManifoldStructure settling flicker is partially
   improved, not eliminated** (d791366's own honest report). The confirmed
   root-cause mechanism (Phase A's distance-only hysteresis losing to real
   motion) is fixed, and a real, measured ~15–20% reduction in via-point-
   set churn was demonstrated on a representative rapid-oscillation
   scenario — but the two EXACT originally-reported repro cases show
   unchanged raw transition counts (their own cascades are one-time, not
   repeating, in this session's repro tooling), and the original reported
   18s/114s SUSTAINED durations were never exactly reproduced.
   **UPDATE (2026-08-07, leg-trace tracker investigation, see entry
   above):** the previously-recommended next step (find repro parameters,
   possibly involving current, that reproduce the full reported duration)
   was attempted directly with the completed tracker across all 4
   length/current combinations — the SUSTAINED duration still was not
   reproduced (churn settles in 9-13s regardless of current), but the
   investigation DID find that the same 100+s TIMESCALE from the original
   report shows up in this exact geometry attached to sustained stability
   once motion stops, not flicker — a real, precise strengthening of the
   "tied to still-settling position" finding, not just a repeat of it.
   Also newly confirmed LIVE (not synthetic): the double-counting
   mechanism fires on the majority of active frames, and tunneling risk
   near the Manifold plates regularly hits 3-5.6x the plate's own
   thickness. Next step, if resumed: no session's repro tooling to date
   (including this one) has reproduced the original SUSTAINED duration at
   all — the mechanism may require continued real motion/current CHANGES
   during the hold, not a one-time sweep followed by a static hold, which
   is what every repro attempted so far (including this session's) has
   actually tested.

2. **The stationary-payout kink's threshold-discontinuity MECHANISM is
   now closed (014eba2), but the reported symptom itself is NOT resolved
   — partially improved, in the same honest sense as item 1.** The hard
   step at `PLATE_EDGE_ROUTE_MAX_RATIO` is gone (a corner-routed blend,
   verified via both an independent Python reimplementation and a live
   A/B battery), but at the exact originally-diagnosed repro location
   (57.4m) the kink is essentially unchanged (29.6°/29.7° before, 29.6°
   after). One genuinely new improvement showed up at a different
   location in the same repro (55.4m: 46.8°→18.3°), and a candidate
   fix at a wider blend setting (0.5) also improved Manifold topframe/
   baseplate convergence but was rejected in favor of a narrower one
   (0.15) that avoided a new regression it introduced elsewhere — see
   014eba2's own entry for the full A/B numbers. Next step, if resumed:
   the visual kink at 57.4m persists despite the escape-point
   computation itself now being continuous, meaning its remaining cause
   is likely elsewhere in the multi-iteration safety-pass convergence
   dynamics, not in `_closest_point_on_box_boundary_3d` itself.
   **UPDATE (2026-08-07, live-captured with the completed leg-trace
   tracker, see entry above):** the previously-guessed "elsewhere in the
   multi-iteration safety-pass convergence dynamics" is NOT what the data
   shows. At the exact 57.4m peak: contact_multiplicity never reaches 2,
   `converged=true` with `max_correction_this_iteration=0.000000` AT the
   peak (the kink's sharp rise coincides with the solver REACHING clean
   convergence, not failing to), and the via-point set is completely
   stable throughout (no insert/remove event nearby) — a real negative
   result against BOTH the correction-pass and via-point-churn hypotheses
   for this specific location. Newly confirmed instead: DEFAULT's own
   same-member-4x-duplicate quirk (item 3 below) is directly present at
   this exact 57.4m location for the first time, and segment_overstretch_
   pct runs persistently elevated (5-8.6%) through the whole window,
   still rising after the kink angle itself plateaus — pointing toward
   the geometric/length-allocation layer, not the shared correction-pass
   code. This does NOT meet the design-review-checkpoint gate for
   unshelving correction-pass separation (see LEG_TRACE_TRACKER_SPEC.md's
   own header). A DIFFERENT, non-sensitive lead was also found in the
   same session: under NEW_SOLVER (driving=YES), a DIFFERENT tether
   length (56.6m) shows an explicit member-handoff-coincident kink spike
   (17.5°→53.7° in one step) — a real, separate mechanism from the
   57.4m/DEFAULT case, not the same cause.
   **UPDATE (2026-08-07, real live-piloted flight, see "Live flight
   analysis" entry above):** INCONCLUSIVE for a direct 57.4m/
   `TopFrameCollision` comparison — this flight's own approach geometry
   disengages that member well before tether length reaches 57.4m (last
   engaged at 56.79m), so the live 57.4m crossing itself shows an EMPTY
   via-point set, not a comparable kink event. Where a via-point WAS
   engaged (the flight's own flagged 0.22m worst-clearance moment at
   56.79m, and its own overall-max 95.78° kink, also at 56.79m), the
   same correction-pass-converged/no-transition signature held. Single
   live run, not repeated — reported per this branch's own single-run
   caution rule, not as new established fact.

3. **DEFAULT's own 4x-duplicate-via-point quirk near TMS is newly
   diagnosed, not yet fixed** (2026-08-03 diagnostic, above). DEFAULT's
   leg-by-leg walk re-discovering and re-inserting the same member up to 4
   times (already documented as a known characteristic in c627a7c's and
   f41775c's own commit messages) was directly observed producing a
   visually "tangled" via-point cluster near TMS TopFrameCollision/
   PostFrontLeftCollision. This is DEFAULT-router scope, not new-solver
   scope — out of this branch's own stated focus to date, but a real,
   confirmed, reproducible symptom if/when DEFAULT's own routing becomes
   in-scope.

4. **Sag-depth/gravity-model question for large-slack scenarios is
   flagged, not investigated** (2026-08-03 diagnostic, item 1 above): when
   a very large slack surplus (tens of meters) is routed through very few
   via-points, the resulting visual sag loop can look "dramatic." Whether
   that scale of sag is CORRECT (an honest consequence of the physics
   given that much slack) or should be tuned (`rope_sag_fraction_of_span`
   / `ROPE_GRAVITY_ACCEL`) has not been investigated at all — flagged as a
   candidate follow-up, not a confirmed bug.

5. **NEW, real, confirmed via real flight data (2026-08-08, "Post
   anti-clip investigation" above): posts show genuine, sustained
   penetration the anti-clip guarantee does NOT catch for plates, ever.**
   1,150/11,348 (10.1%) of all post-engaged rows across every session's
   live-flight data show `boundary_classification=INSIDE`, deepest
   -0.134m (13.4cm), sustained 23 consecutive frames (~0.87s) with
   `converged=true` throughout — vs. 0/60,000 negative readings for
   plates across the same data. Looks like a sustained ROUTING-decision
   issue (same bad via-point candidate re-selected frame after frame)
   rather than a one-off physics-tunneling glitch, based on low
   `tunneling_risk_ratio` for most of the episode — but this is
   inference from available diagnostics, not a confirmed root cause. A
   synthetic `--rope-test-orbit` stress test did NOT reproduce actual
   penetration for either posts or plates, and found plates hit
   `tunneling_risk_ratio`>1.0 nearly 10x MORE often than posts under
   matched fast-motion conditions — the synthetic sweep and the real
   event appear to be probing different mechanisms, not measuring the
   same thing two ways. Does NOT satisfy any "posts are safe, assume
   no-clip" premise for future kink/oscillation work — this is a
   genuinely separate, open investigation thread, not yet root-caused,
   no implementation attempted.
   **UPDATE (2026-08-08, Stage 8, `live_clearance_meters` added):** the
   tool needed to answer this item's own open question now exists and
   is validated — but the question itself is STILL OPEN. Confirmed
   `live_clearance_meters` measures the true rendered rope
   (`_rope_points`, post-correction), not a router candidate. Re-ran
   the same `--rope-test-orbit` repro: still zero negative
   `penetration_depth_meters` for posts, so it still can't recreate the
   real event to check against. At this synthetic test's own highest
   `tunneling_risk_ratio` moments (up to 7.67x), `live_clearance_meters`
   stayed safe (min 1.098m) — a real reading, but not an answer to
   whether the rendered rope was ever inside a post during the actual
   333s live-flight episode, which predates this column and cannot be
   retroactively checked. Needs either a new live-flight capture or a
   repro that actually achieves negative `penetration_depth_meters` for
   a post before this item can close.
   **UPDATE (2026-08-09, real live-flight, `live_flight_20260809_2106.csv`,
   see "Live flight analysis — PostBackRightCollision router-candidate
   penetration reconfirmed" entry above):** the prior UPDATE's own ask —
   a new live-flight capture, or a repro that actually achieves negative
   `penetration_depth_meters` for a post — is now partially answered. A
   genuine, independent live-flight session DID reproduce negative
   `penetration_depth_meters` at `PostBackRightCollision` itself (3 rows,
   deepest -0.103060m, t=292.370s, `converged=true`/`contact_multiplicity=0`
   throughout, `margin_x` the governing margin at every row — the same
   signature the original -0.134m event showed). Item stays OPEN, not
   closed: `live_clearance_meters` stayed positive at all 3 frames
   (0.28-0.34m), and — a new, sharper confirmation of this item's own
   router-candidate-vs-rendered-rope scope gap than any prior session
   found — the globally-closest member to the rendered rope at those
   exact same frames was a DIFFERENT post (`PostFrontRightCollision`),
   not the one whose own candidate was embedded. Whether the rendered
   rope has EVER actually crossed zero clearance against a post remains
   unanswered by any repro to date, including this one.

6. **NEW, root-caused (Stage 10, 2026-08-08): the plate wide-axis tie-
   break has zero deadband against noise-level path-direction ties,
   producing rapid `chosen_wide_axis` flicker (823/1516 rows, 54%) and
   ~1.9m via-point relocations whenever the tether's escape direction
   sits near a genuine 45-degree tie between a plate's two wide axes** —
   the likely mechanism behind Snyman's live-witnessed "paid in/out
   through the center, jumps to one side" report. Root cause and a
   candidate fix direction (hysteresis deadband on the tie-break
   comparison) are both identified with real numbers (see Stage 10
   entry above) — but NOT implemented, since the fix requires touching
   `_closest_point_on_box_boundary_3d`, shared code between DEFAULT and
   NEW_SOLVER, needing its own explicit fresh authorization before any
   code changes. Next step, if resumed: authorize touching that
   function specifically, then design and validate a real deadband
   value (this session's ~1e-6 noise floor and the flip test's own
   geometry are a starting point, not a validated threshold) via the
   same synthetic diagonal-approach repro used to find this.
   **UPDATE (2026-08-08, design-only): full mechanism design now exists
   — see `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md` (repo root).** Verdict:
   stateful, per-member hysteresis (not a stateless threshold — reasoned
   through concretely, a stateless rule would pass this session's own
   measured repro but is architecturally a permanent axis-index bias,
   not real hysteresis). Concrete candidate M = 0.001 (0.1%) of
   `path_direction_local`'s own magnitude, derived from fresh headless
   data (noise floor ~1e-7 relative, smallest real separation observed
   ~0.14% relative) — not yet validated against a long-span (25m+)
   scenario. Design-only, no code written — the explicit authorization
   requirement above still applies before any implementation.
   **UPDATE (Stage 16, 2026-08-09): IMPLEMENTED, TESTED, REVERTED —
   STILL OPEN, worse than believed.** The design above was built exactly
   as specified and its own mandatory five-pass verification (Pass 4,
   real-world relevance, the exact same class of 45°-diagonal repro used
   to find this bug originally) found it makes the REAL rope shape
   measurably MORE kinked, not less (median `kink_angle_deg` 8.4°→27.2°,
   frac>20° 31%→80%), even though it correctly eliminates the diagnostic
   flip-rate (54%→0%) it was built to target. See this file's own Stage
   16 entry below for full numbers, root-cause hypothesis, and candidate
   next directions — none implemented or design-reviewed yet. The
   flicker itself is real and still unfixed; this specific fix is now
   known not to be a net improvement, not merely "not yet validated."

7. **NEW, OPEN (Stage 15, 2026-08-08): `kink_angle_deg`'s "converged-but-
   oscillating" swings (52-106.3° peaks across 4 flights) are NOT
   primarily explained by the nearest-rope-sample index flipping — that
   leading hypothesis was directly tested (new `kink_nearest_sample_
   index` column) and DISCONFIRMED as the dominant mechanism: 73% (22/30)
   of captured big jumps happened with the index completely unchanged,
   including the single cleanest, most characteristic jump-and-return
   instance captured (52.9°→82.9°→48.8° in 3 logged frames, index frozen
   at 22 throughout).** The real driver is therefore that the flanking
   `_rope_points` samples at a FIXED index are themselves moving enough,
   frame to frame, to swing the angle by 15-35°+, for a reason not yet
   identified — `max_correction_this_iteration`/`converged` stay
   near-zero/`true` throughout regardless, so whatever is moving those
   points is invisible to every existing Stage 4 solver-health column.
   Next step, if resumed: log the raw flanking point world positions
   (`_rope_points[nearest_i-1/nearest_i/nearest_i+1]`) and `reseed_count`/
   reference-curve-regeneration state per frame to see directly whether
   the points are genuinely relocating (real curve reshaping) or whether
   something else (e.g. a discrete branch change inside the piecewise-
   catenary solve, independent of via-point identity) is the actual
   cause — see Stage 15's own entry above and its Step 6 tracking-gap
   proposals for specifics.
   **UPDATE (Stage 16, 2026-08-09): narrowed, still open.** The exact
   diagnostics Stage 15 proposed (pre-/post-substep kink snapshots,
   `reseed_count`) were added and run against a real repro (60 big
   jumps): 37/60 already diverge in the PRE-substep snapshot (pointing at
   curve construction), 38/60 ALSO diverge further between pre- and
   post-substep within the same frame (pointing at the correction loop) —
   both real, frequently overlapping, not one clean single cause. 0/60
   coincided with a reseed event — reseeding is ruled out as the
   mechanism for this data. Remaining candidate: the correction/
   iteration loop's own per-substep reshaping is implicated in the
   majority (38/60) of cases; the reference-curve-construction side
   (37/60) is implicated in a similar fraction — likely BOTH are real,
   separate contributors rather than a single root cause. Next step, if
   resumed: log the raw flanking point world positions across substeps
   (not just the derived angle) to see the actual point trajectories
   directly, per Stage 15's own original proposal, still not done.

---

## Final session handover (2026-08-09)

**Primary orientation doc: `SESSION_HANDOFF_2026-08-09.md`** (this
repo's own root) — read that first for the full three-location history,
launch commands, and standing rules. This entry is a closing summary,
not a replacement for it.

**TOP WARNING, one final time, because it matters more than everything
else in this file combined: OPEN ITEM #5 — the tether visibly cutting
through vertical posts, the ORIGINAL reason any of this tracker/
investigation work started — is STILL unfixed. It has not been
attempted since it was first diagnosed.** Every stage since (11 through
16: the leg-trace tracker's own expansion, the kink-oscillation
investigation, the plate wide-axis hysteresis attempt) was legitimate,
real work, but none of it advanced OPEN ITEM #5 one step. **This is the
recommended next task above all else** — not a continuation of #6 or #7,
not the banked resampling idea below, #5 directly.

**Final location state — confirmed fresh this session, not assumed:**

- **`C:\ROV SIMULATOR WITH ADVANCED TRACKER` — PRIMARY.** This repo.
  Stages 1-16, 98-column leg-trace tracker, fully independent. `CLAUDE.md`'s
  own reporting protocol path fix (commit `201bfe3`) confirmed working
  here — this very entry's own closing report used it successfully.
- **`C:\CLAUD ROV SIMULATOR WITH ADVANCED TRACKER` — independent backup
  clone.** Confirmed fresh: same Stage 16 tracker/investigation content,
  but **one commit behind primary** (`30369cc`, not `201bfe3`) — it does
  not yet have the `CLAUDE.md` reporting-protocol path fix from the task
  after it was cloned. Not a data-loss concern (nothing tracker/
  investigation-related is missing, only that one path-fix commit), but
  disclosed precisely rather than claiming a false "identical HEAD."
- **The original worktree is GONE.** `Test-Path "C:\ROV_SIMULATOR-
  taut-route-solver"` → `False`, confirmed fresh this session. Properly
  removed via `git worktree remove` after a stale-pointer repair (see
  `SESSION_HANDOFF_2026-08-09.md`'s own update note and this file's
  earlier entry for the full story). **No further dependency on
  `C:\GEMINI ROV SIMULATOR` exists** — that repo was touched exactly
  once, to remove this worktree's own registration entry, and is
  otherwise completely unrelated to this branch's own work going
  forward.

**Banked taut-string/elastic-band idea — reconfirmed present, exact
grep match:**

```
2070:**Taut-string / elastic-band path tightening with dense uniform
2086:coarser than the taut-string bound above near a tight corner (a Manifold
```

Still recorded, still a committed future task per Snyman's own explicit
instruction (not optional), still not pursued. See this file's own
earlier "Session close" entry above for the full statement.

**The three open items, one paragraph each — pointing to their own
detailed entries above, not re-stating numbers:**

- **#5 (post penetration — the original goal): OPEN, untouched.** Real
  flight data confirms posts sustain genuine penetration (up to 13.4cm,
  23 consecutive frames) that the plate anti-clip guarantee never
  catches — looks like a routing-decision issue, not a one-off physics
  glitch, but no synthetic repro has yet reproduced actual post
  penetration to test any fix against. See item #5's own full entry
  above for the complete finding and its own `live_clearance_meters`
  update.
- **#6 (plate wide-axis hysteresis): OPEN, one candidate fix tried and
  reverted.** Root-caused in Stage 10, designed in `PLATE_TIEBREAK_
  HYSTERESIS_DESIGN.md`, implemented and five-pass verified in Stage 16
  — Pass 4 found it eliminates the diagnostic flicker but measurably
  worsens the real rope shape, so it was reverted rather than shipped.
  Three candidate next directions are recorded but not designed. See
  item #6's own full entry and the Stage 16 entry above for the numbers.
- **#7 (`kink_angle_deg` oscillation): OPEN, narrowed.** The original
  index-flip hypothesis was disconfirmed in Stage 15; Stage 16's own
  pre-/post-substep diagnostics found the cause is real but split
  between curve-construction and correction-loop reshaping, not a
  single mechanism, and ruled out reseeding entirely. Lower priority
  than #5 — this is a diagnostic/reporting issue, not the original
  clipping bug. See item #7's own full entry above.

---

## Live flight analysis — PostBackRightCollision router-candidate penetration reconfirmed, OPEN ITEM #5 (2026-08-09, read-only, no code changes)

`live_flight_20260809_2106.csv`: 159,193 rows, `elapsed_time_seconds`
52.563-825.278s, `hud_run_elapsed_seconds` 0.000-767.895s (real undock
at hud=0.0), full 98-column schema, zero empty cells. Follows the
immediately prior live-flight session the same day
(`live_flight_20260809_2033.csv`, 30,171 rows) — that flight was
plate-dominated and never engaged `ManifoldStructure
PostBackRightCollision` at all (0 rows); this session specifically
targeted that member.

**First independent real-flight reconfirmation of router-candidate
penetration at `ManifoldStructure PostBackRightCollision` since the
original historical -0.134m event.** Checked directly against the CSV,
not assumed from screenshots: the member engaged this run (78 rows,
`member_id`-filtered) and produced 3 rows of genuine negative
`penetration_depth_meters` — the ONLY negative `penetration_depth_meters`
rows anywhere in the whole 159,193-row file, all three belonging to
this one member:

- frame=17338 t=292.312s pen=-0.002316m
- frame=17340 t=292.370s pen=-0.103060m (deepest)
- frame=17343 t=292.434s pen=-0.011755m

A brief (~0.12s, 3 logged samples) but real, independently-flown
episode — shorter than the original event's own 23-frame/~0.87s
window, but the first time this exact member has shown negative
router-candidate penetration in real flight since that original
finding, and the first time it's been captured with Stage 16's full
diagnostic column set.

**Full diagnostic detail, all 3 rows:** `converged=true` and
`contact_multiplicity=0` throughout — the solver considers every one
of these frames fully converged while the via-point candidate sits
inside the box, the same signature the original event showed.
`tunneling_risk_ratio` spikes to 1.625 on the tail row (t=292.434s, up
from 0.596/0.344 on the first two) — a real, elevated tunneling-risk
reading at the episode's own end. `margin_x` is the smallest
(governing) margin at all 3 rows (0.002316/0.103060/0.011755m) —
`margin_y` stays large throughout (~1.18-1.19m, the post's own long
axis, never in contention) and `margin_z` sits at 0.135/0.107/0.092m,
always the second-smallest, never governing. The via-point sat
closest to, and briefly past, the post's own X face specifically —
matches this thread's own established X/Z-cross-section-vs-Y-long-axis
geometric model of a post exactly (see `POST_EDGE_CONSISTENCY_DESIGN.md`'s
own Step 2).

**Scope-gap reconfirmation — the clearest demonstration yet.** At all
3 negative-penetration frames, `live_clearance_meters` (the TRUE
rendered-rope reading) stayed comfortably positive: 0.340348m,
0.315368m, 0.276003m respectively — and, more strikingly,
`live_clearance_member_name` at every one of those same frames was
`ManifoldStructure PostFrontRightCollision`, a DIFFERENT post, not the
one whose router candidate was actually embedded. This is the same
router-candidate-vs-rendered-rope scope gap this branch has flagged
repeatedly (Stage 8's own entry; the TopFrameCollision
-0.115..-0.127m-router-candidate-vs-0.48..0.50m-live-clearance finding,
"Record-tight 0.07m clearance" entry above) — now demonstrated live,
at the exact member OPEN ITEM #5 is about, with the frame's own
globally-closest-member bookkeeping actively pointing at a different
structure while the flagged member's own candidate sat inside it.

Whole-file scan (same discipline as every prior session): ZERO rows
anywhere show `live_clearance_meters` or `live_clearance_surface_meters`
negative (159,193/159,193 valid, every one positive) — global minimum
0.179749m, `ManifoldStructure TopFrameCollision`, t=215.738s (a plate,
not a post, same pattern the prior session in this thread also found).
`penetration_depth_meters` negative in exactly 3 rows total across the
WHOLE file — all 3 belonging to `PostBackRightCollision`; no other
member, plate or post, went negative anywhere this session.

**Broader post-engagement context this session:** 78,734/159,193 rows
(49.5%) were post-engaged (any `ManifoldStructure`/`TMS`
Post{Front,Back}{Left,Right}Collision member), vs. 208/30,171 (0.7%)
in the immediately prior session — a far more post-focused flight.
`ManifoldStructure PostFrontRightCollision` showed 1,488 rows of real,
dynamically-varying engagement (`margin_x`/`margin_z` ranging widely
across the whole run, not static) — genuinely useful supporting data
even though it never itself went negative; its own worst
`live_clearance_meters` reading (0.190263m, t=288.813s) sits ~3.5s
before the `PostBackRightCollision` episode above, the same general
portion of the flight. Flagged plainly rather than folded in as
equivalent evidence: `TMS PostFrontLeftCollision` (76,488 rows, the
single largest member by row count this session) is NOT genuine
dynamic engagement data — `margin_x`/`margin_z`/`penetration_depth_meters`
are EXACTLY constant across all 76,488 rows, consistent with a long
stationary/parked period near TMS rather than real near-boundary
motion, not counted toward any instability finding.

**Verdict: OPEN ITEM #5 advances materially but stays open.** The
router-candidate-penetration symptom is now independently reconfirmed
in real flight, at the originally-flagged member, for the first time
since the original event — not a synthetic repro, not a different
post standing in for it, the genuine article, with a materially richer
diagnostic picture (`contact_multiplicity`, `tunneling_risk_ratio`,
`converged`, `live_clearance_meters` all logged simultaneously) than
the original -0.134m finding had access to. The item's own
still-unresolved core question — whether the VISIBLE, rendered rope a
pilot actually sees ever crosses zero clearance against a post —
remains open; no repro to date, including this one, has produced a
negative `live_clearance_meters` reading for any post. See this file's
own `OPEN ITEMS` section, item #5, for the updated summary this entry
feeds into.

---

## Live flight analysis — PostBackRightCollision scope-gap firing at scale + new failure mode identified (2026-08-10)

`live_flight_20260810_0103.csv`: 79,747 rows, full 117-column schema
(Stage 17's 19 per-member `live_clearance_meters__*` columns present and
used throughout this entry, not just the two pre-existing global
columns). Read-only CSV analysis, no code changes.

**150 rows with negative `penetration_depth_meters` this session — by
far the largest count recorded on this branch to date** (prior
reconfirmation session: 3 rows total). All 150 on the DEFAULT router
(zero on NEW_SOLVER), all for `ManifoldStructure PostBackRightCollision`,
grouped into 3 distinct episodes:

- **Episode 1** — 21 rows, t=117.775–118.858s, deepest -0.110196m at
  t=118.306s.
- **Episode 2** — 8 rows, t=120.810–121.195s, deepest -0.102307m at
  t=120.978s.
- **Episode 3** — 121 rows (~4.7s sustained, by far the longest episode
  recorded), t=346.209–350.965s, deepest -0.080174m at t=346.323s,
  settling into a ~-0.026m plateau for several seconds before
  recovering.

**Scope-gap firing rate, checked on every one of the 150 rows, not just
a sample: 134/150 (89.3%)** show `live_clearance_member_name` naming a
DIFFERENT member than the one whose `penetration_depth_meters` actually
went negative — the largest demonstration of the router-candidate-vs-
rendered-rope scope gap recorded on this branch to date (prior session:
3/3 rows, only 3 total instances ever). The remaining 16/150 rows (all
from Episode 3's own brief deepest window) show the global member
correctly matching the penetrating member.

**Zero of the 150 rows show that member's own per-member
`live_clearance_meters__ManifoldStructure_PostBackRightCollision` column
going negative or zero** — in every single instance, the TRUE
rendered-rope clearance for the member whose router candidate penetrated
stayed positive. Consistent with every prior session's own finding, now
confirmed at 50x the prior sample size.

**NEW failure mode identified — the scope gap does not fully explain the
router-candidate-vs-rendered-rope disagreement.** Episode 3's own deepest
row (t=346.323s) is the clean counter-example: `live_clearance_member_name`
correctly names `ManifoldStructure PostBackRightCollision` — the SAME
member whose `penetration_depth_meters` went negative, no scope gap at
this row — yet the two numbers disagree by ~0.34m in magnitude anyway:
router candidate reports -0.080174m (penetrating) while the true rendered
rope, same row, same member, reads +0.255959m clear. Member-identity
being correct does not make the two values agree; something beyond the
globally-closest-member bookkeeping is driving this size of disagreement.
Not investigated further this entry — flagged as a genuinely separate
open question from the scope gap itself.

**Whole-file minimum `live_clearance_meters` (per-member and global,
identical, same row): 0.093590m, `ManifoldStructure PostBackRightCollision`,
DEFAULT router, t=262.287s.** The closest the true rendered rope has ever
been recorded to a post, any session to date — still positive.
`penetration_depth_meters` at this exact row is also positive for both
routers (DEFAULT 0.494974, NEW_SOLVER 0.494973) — a genuine close pass,
not a masked penetration.

**Clock-offset mechanism reconfirmed, not a new finding.** The HUD's own
on-screen "WORST THIS RUN @ T+Ns" clock (`hud_run_elapsed_seconds`) ran
~13.5s behind this session's own raw `elapsed_time_seconds` at the point
its worst-clearance record last updated — the same fixed,
undock-moment-dependent clock-offset mechanism `LEG_TRACE_TRACKER_SPEC.md`
Stages 7/14 already documented, now observed at a larger magnitude (13.5s
vs. the originally-documented ~1.9-2.0s) in a different session, further
confirming the offset is session-dependent rather than a fixed constant.

**OPEN QUESTION — current live priority, flagged not investigated.** The
pilot (human, this session) reports visually observing the rendered
tether cutting through structure legs during this flight, despite
`live_clearance_meters` never going negative for any post, any session,
to date (including this one's own 0.093590m whole-file minimum, still
positive). Two working hypotheses, NEITHER confirmed, both requiring
dedicated read-only investigation before any fix is designed:

1. `live_clearance_meters` only samples discrete `_rope_points` against
   each box, never checking the continuous curve/mesh between adjacent
   points — a real intersection could occur between two individually-clear
   samples, especially given how thin post cross-sections are (0.3m
   Manifold/Jacket, 0.225m TMS) relative to likely point spacing.
2. `live_clearance_meters` is a CENTERLINE distance and does not account
   for the rope's own visual tube radius (`tether_tube_radius`, ~0.05m
   per HUD) — this session's own 0.093590m centerline minimum would
   leave only ~0.044m of true visible SURFACE clearance once the radius
   is subtracted, materially closer to a visible "cut-through" than the
   centerline number alone suggests.

**Verdict: OPEN ITEM #5 advances materially, at scale, but stays open —
and a second, distinct open question is now on the table.** The
scope-gap symptom is no longer a rare, 3-instance finding; it is now
confirmed firing on the large majority (89.3%) of a 150-row negative-
penetration sample, with the true rendered rope staying positive in
every single instance. But this session also surfaced two things the
prior entry did not: (1) a case where the scope gap is absent (correct
member identity) yet router-candidate and rendered-rope clearance still
disagree by a third of a meter, and (2) a first-hand pilot report of
visible tether/structure intersection that no CSV metric to date has
ever captured as a negative reading — meaning either the metric itself
has a real blind spot (discrete sampling, or missing tube-radius
accounting) or the visual observation and the logged data are describing
two different things. Both open hypotheses above are the recommended
next read-only investigation, before any further fix design.

---

## Live flight analysis — Stage 19 segment-vs-box clearance whole-file scan (negative result) + solver non-convergence correlated with the PostBackRightCollision flicker event (2026-08-10)

`live_flight_20260810_1810.csv`: 59,500 rows, full 139-column schema
(Stage 19's 19 per-member `live_segment_clearance_meters__*` columns plus
the 3 new global/member/segment-index columns, live for the first time in
a real flight — logging active via commit `38b3d4c`, "Stage 19:
segment-vs-box exact clearance logging"). Read-only CSV analysis, no code
changes. This is Stage 19's own Pass 4 (real-world relevance) and Pass 5
(fresh audit, independently re-derived via a second tool/language) against
the discrete-sampling blind-spot hypothesis this file's own 2026-08-10
entry above proposed as OPEN ITEM #5's first working hypothesis.

**Whole-file scan result: ZERO rows, out of 59,500, show any
`live_segment_clearance_meters__<member>` column negative.** Checked
against all 19 active `_wrap_members`, every row, not a sample. **This is
a genuine negative result, not a partial success — the discrete-sampling
blind-spot hypothesis is NOT confirmed by this flight.** The specific
predicted signature (segment-based clearance negative while point-based
`live_clearance_meters` for the same member stays positive) never occurs
anywhere in this file. Independently re-derived via a second tool
(PowerShell `Import-Csv`, not a re-run of the first Python pass): zero
negative cells, same count, confirmed.

**The segment-based metric nonetheless reads consistently lower than the
point-based metric at close approaches — real signal, just not yet
crossing zero.** Two concrete instances from this file:

- At the pilot-observed PostBackRightCollision flicker event (see below),
  the closest-approach row shows `live_segment_clearance_meters` =
  0.094236m against `live_clearance_meters` = 0.179340m at the same
  instant, same member — the segment-based reading is 47.5% smaller.
- The whole-file minimum of the new segment-based metric, 0.066127m
  (`ManifoldStructure Valve5GuardCollision`, t=315.286s), sits against a
  point-based reading of 0.198660m at that same row — segment-based reads
  well under a third of the point-based value.

Both remain positive. Whether this consistent-but-non-negative gap ever
crosses zero in a longer or different flight is unanswered by this
session.

**NEW FINDING — candidate OPEN ITEM #8, solver non-convergence correlated
with the pilot-visible flicker, single event only, not yet a confirmed
mechanism.** The pilot's reported visual rope-loop/kink artifact near
`ManifoldStructure PostBackRightCollision` (HUD "T+129.9s", raw CSV
`elapsed_time_seconds`≈146.4-146.5s once the session's own 16.6s
HUD-clock offset is corrected for — the largest such offset recorded on
this branch to date, see below) coincides with several concurrent, raw
facts read directly off `frame_index` 8556-8572:

1. `converged=false` for every leg, both routers, at every frame from
   8556 through 8567 — the entire window up to and including the HUD's
   own worst-clearance record. Recovers to `converged=true` starting at
   frame 8570 (t=146.533s), ~0.042s after the HUD's own record.
2. DEFAULT's own `leg_correction_magnitude` on the
   ANCHOR-to-PostBackRightCollision leg spikes to 0.4997 at frame 8564
   (the single closest-approach row, segment-based 0.094236m) — roughly
   150x its value on the immediately flanking frames (0.0029-0.0033
   before, 0.1135-0.3605 after).
3. NEW_SOLVER's own `via_point_set_signature` gains a third member
   (`ManifoldStructure PostFrontRightCollision`, tagged
   `insert_remove_reason=INFERRED_PHASE_A_NEW_CROSSING`) starting at
   frame 8560 — 4 frames before the closest-approach row — and holds
   through the rest of the window. DEFAULT's own via-point set stays
   completely unchanged throughout.
4. `live_segment_clearance_member_name` (the segment-based closest
   member) flips from `PostBackRightCollision` to `PostFrontRightCollision`
   at exactly frame 8570 — the same frame convergence recovers.

**Also newly measured this entry, not a new finding but worth recording:
across the whole file, tight-clearance frames (`live_segment_clearance_
meters`<0.15m, 3,332 of 11,797 frames) and frames with unusually wide
disagreement in `kink_angle_deg` between concurrent legs (top 5% of
spread, 440 frames) overlap at 187 frames — about 1.5x the 124 frames
pure chance would predict. A real but moderate association, not a tight
coupling: 94.4% of tight-clearance frames show ordinary kink spread, and
57.5% of high-spread frames are not tight-clearance frames.**

**Stated plainly, per this task's own instruction: this is a correlation
from ONE event window, not a confirmed causal mechanism.** All four raw
facts above come from the same 6 frames surrounding one pilot-reported
visual glitch. Whether every pilot-visible rope-loop artifact shows this
same non-convergence + concurrent via-point-set-change signature, or
whether this one instance was coincidental, is unanswered — the
population-level correlation measured above (1.5x chance, not dominant)
argues against a simple "kink instability always means tight clearance"
story, but does not rule out this SPECIFIC combination (non-convergence
AND a live via-point insertion AND a correction-magnitude spike,
together) being a meaningful signature. **Recommended next step, if
resumed: a broader multi-event check across several independently
captured flicker moments (this branch has none yet with Stage 19 logging
active besides this one) to see whether the same 4-fact signature repeats,
before treating any of it as a diagnosis of the flicker's cause.**

**Clock-offset mechanism reconfirmed, larger than any prior session.**
The HUD's own "WORST THIS RUN @ T+Ns" clock ran 16.593s behind this
session's own raw `elapsed_time_seconds` at the point its worst-clearance
record last updated (frame 8567, raw t=146.491s vs. HUD-displayed
T+129.898s) — larger than the prior largest recorded offset on this
branch (13.5s, 2026-08-10 earlier session, entry above), further
confirming the offset is session-dependent, not a fixed constant.

**Source data:** `live_flight_20260810_1810.csv`, `frame_index` 8556-8572
for the flicker-event detail, whole-file scan across all 59,500 rows for
the negative-result and correlation findings. Captured via real live-
piloted flight with Stage 19 logging active (commit `38b3d4c`).

**Verdict: OPEN ITEM #5's discrete-sampling hypothesis takes a genuine
negative result this session — it does not confirm, on this flight, that
segment-vs-box sampling closes the gap between the pilot's visual report
and the logged clearance metrics.** The segment-based metric is real,
working signal (consistently reads closer than point-based at tight
approaches) but never itself shows a crossing. A second, independent
candidate mechanism — solver non-convergence coincident with a live
via-point-set change — is newly proposed as OPEN ITEM #8, from a single
event, explicitly not yet elevated to a confirmed cause. OPEN ITEM #5
stays open; its own tube-radius-vs-centerline hypothesis (the prior
entry's second working hypothesis) remains untouched by this session's
own findings.

---

## Live flight analysis — Visual tether-jump artifact correlates with OPEN ITEM #3's duplicate-via-point removal (2026-08-10)

`live_flight_20260810_2025.csv`: 87,934 rows, full 139-column schema,
Stage 19 logging active (commit `38b3d4c`). Read-only CSV analysis, no
code changes. Locates and characterizes a pilot-reported visual glitch —
the rendered tether appearing to jump from passing OUTSIDE
`ManifoldStructure TopFrameCollision` to appearing to pass INSIDE/behind
it — captured as two HUD screenshots roughly a minute apart during a
position hold at approximately (0.5, -41.8, -28.4).

**Identification method, and a disclosed logging gap.** The two
screenshots' own "SAFETY PASS ... (this run: N)" counter and "REPEAT
OFFENDER" readout are both HUD-only state (`hud_telemetry.gd`'s own
`_compute_safety_pass_status`/`_compute_worst_repeat_offender`, reading
`tms.gd`'s `_safety_pass_engaged_count` and an internal penetration-event
tally respectively) — neither is ever written to the CSV. The two target
rows were therefore located by numeric correlation instead (ROV position,
`tms_commanded_tether_length_meters`, `kink_angle_deg`, `live_clearance_
member_name`), not a direct counter lookup. **Flagged as a candidate
future logging addition, not an action item tonight**: if either figure
were added as a CSV column, a screenshot like this pair could be matched
to its exact row directly instead of by correlation.

**The located event, `frame_index`=45595 (`elapsed_time_seconds`=
763.149):** DEFAULT router's `via_point_set_signature` drops one of two
duplicate `ManifoldStructure TopFrameCollision` entries
(`"ManifoldStructure TopFrameCollision|ManifoldStructure TopFrameCollision"`
→ `"ManifoldStructure TopFrameCollision"`) — the same quirk this file's
own OPEN ITEMS section, item 3, already documents (DEFAULT's leg-by-leg
walk re-discovering and re-inserting the same member up to 4 times near
TMS-adjacent members). This exact frame simultaneously shows:

- `kink_angle_deg` collapsing from 60.906 to 3.005 over 0.19 seconds,
  across three consecutive large jumps (60.906→35.074→12.359→…→3.005),
  not gradual drift.
- `live_clearance_meters` dropping from 0.312440m to 0.236129m (-24.3%).
- `live_segment_clearance_meters` (Stage 19) dropping from 0.287724m to
  0.156510m (-45.6%) — the larger relative drop of the two, consistent
  with this session's own earlier finding that the segment-based metric
  reacts more sharply at tight approaches than the point-based one.
- The GLOBAL closest member briefly flipping `ManifoldStructure
  PostBackRightCollision` → `ManifoldStructure TopFrameCollision` for 4
  frames (`frame_index` 45595-45603), before `live_clearance_member_name`
  reverts to `PostBackRightCollision` at `frame_index`=45605 —
  `live_segment_clearance_member_name`, however, does NOT revert with it
  in the same window (stays on `ManifoldStructure PostFrontRightCollision`
  at least through `frame_index`=45608, the last row checked).
- `insert_remove_reason` reads `"NONE"` at every row in this span,
  including the exact frame the via-point count changes — the removal is
  not tagged by this field. `converged` stays `true` throughout, no flip.

**Stated plainly: this is a tight, single-event correlation, not a
confirmed causal mechanism.** The via-point-set change, the kink
collapse, both clearance-metric drops, and the brief closest-member flip
all land on the same frame, which is suggestive but not proof that the
duplicate-via-point removal is what the pilot saw as a sudden geometry
jump near the post. **The same qualitative pattern (kink rising toward
~60° on this same duplicate-`TopFrameCollision` leg, tether length
stepping upward, then a sharp collapse) recurs earlier in this same
flight's own position hold, near `elapsed_time_seconds`≈724.4 and ≈744.1**
— flagged as an open question, not resolved: whether the two screenshots
specifically bracket the 763.1 instance (the numerically tightest match
found, e.g. 60.906° against a screenshot-reported "60.9°") or one of the
earlier recurrences of the same pattern could not be determined without
the safety-pass counter itself (see the logging-gap note above).

**Source:** `live_flight_20260810_2025.csv`, `frame_index` 45587-45608,
captured with Stage 19 logging active (commit `38b3d4c`).

**Verdict: a plausible, well-evidenced but unconfirmed link between the
pilot-visible tether-jump artifact and OPEN ITEM #3's own already-
documented duplicate-via-point quirk.** Not previously connected to a
live, pilot-witnessed visual symptom before this entry — OPEN ITEM #3 was
diagnosed from synthetic/diagnostic observation (2026-08-03) and remained
DEFAULT-router scope, "out of this branch's own stated focus to date, but
a real, confirmed, reproducible symptom if/when DEFAULT's own routing
becomes in-scope" per its own master-list description. This entry does
not change that item's own status or scope decision — it adds a real
live-flight data point suggesting the quirk may already be visually
relevant, not just a latent characteristic. Neither OPEN ITEM #3 nor
OPEN ITEM #5/#8 is closed by this entry.

---

## Stage 21 — REVERTED: local per-member rope tangent for wide-axis tie-break reproduces Stage 16 Item 8's own regression shape (2026-08-11)

**Sits directly next to the Stage 16, Item 8 entry above — same failure
mode, second independent implementation.** `LEG_TRACE_TRACKER_SPEC.md`'s
Stage 21 design proposed replacing the wide-axis tie-break's input —
the single function-wide anchor-to-ROV vector — with a per-member LOCAL
tangent (nearest rope point to the member's own origin, ±1-point central
difference), resolved once per call at the top of each of the four real
correction call sites (`_apply_segment_wrap_correction`,
`_apply_wrap_safety_pass`'s three shared sub-passes,
`_apply_wrap_correction_to_curve`), with a fallback to the old global
vector whenever the resolved local tangent's own length fell below the
file's existing `0.0001` degenerate-segment epsilon (that design's own
"Risk A" guard). Implemented faithfully per spec (commit `5839e73`,
byte-identical on reimplementation), then reverted (`52f4cb8`) after a
mandatory Pass 4 (persistent-tie repro, previously skipped, corrected in
the same task that produced this entry — see that task's own git history
for the process failure and fix) surfaced a real regression before
shipping.

**Pass 4 result, the finding itself.** Two frozen `--rope-test` scenarios
were built against real plate-like structure members, each run twice
(BEFORE = pre-Stage-21 global vector, AFTER = Stage 21 local tangent),
with `--tether-debug` capturing every wrap-correction's `correction_local`
for the tracked member:

- **Far-from-anchor, dead-center crossing** (`ManifoldStructure
  TopFrameCollision`, ~64m from the anchor, `--rope-test-obstacle
  --rope-test-obstacle-target=manifold-topframe --rope-test-obstacle-
  slack=5`): BEFORE and AFTER identical in every measured respect —
  `kink_angle_deg`=26.9° both runs, zero ongoing plate corrections after
  initial settle in either case, same `detour_length`. No distinguishing
  signal here.
- **Near-anchor, diagonal 45° crossing** (`TMS TopFrameCollision`, a
  small plate close to the anchor, `--rope-test-offset=2.0,8.34375,2.0
  --rope-test-slack=3`, chosen so the straight anchor-to-ROV line crosses
  the plate with equal x/z displacement — a constructed geometric tie):

  | metric | BEFORE (global vector) | AFTER (Stage 21 local tangent) |
  |---|---|---|
  | `kink_angle_deg` (settled, flat for the full 15s run both times) | 74.8° | 129.6° |
  | flip-rate (dominant axis of `correction_local`, x vs. z, across all logged corrections for this member) | 0.00 (0/1921) | 0.64 (1808/2825) |

  `detour_length` was confirmed identical (8.9312m) in both runs,
  isolating the divergence specifically to the wrap-correction wide-axis
  tie-break — the one mechanism Stage 21 touched — not a different
  via-point route. Both metrics got dramatically worse simultaneously:
  this is Stage 16 Item 8's own regression shape (flip-rate and kink
  angle both worsen under a persistent tie), reproduced by an entirely
  different mechanism.

**Contradicts the design's own Risk A assumption.** `LEG_TRACE_TRACKER_
SPEC.md`'s Stage 21 entry, section 3, argued members close to the anchor
should be LOW risk — "a member near the anchor is, by construction, also
near where `_rope_points[0]` sits, so `nearest_i` would itself be small
... the local tangent there already substantially resembles the old
global one." The repro above directly contradicts this: `TMS
TopFrameCollision` is about as close to the anchor as any real structure
member in this scene, and it's exactly where the regression showed up.

**Root cause: Risk A's guard and Risk B's failure mode are orthogonal —
the guard does not, and structurally cannot, catch Risk B.** Risk A's
proposed mitigation (fall back to the old global vector when the
resolved local tangent's own length is near-zero, epsilon `0.0001`) only
guards against a DEGENERATE local tangent — two nearly-coincident rope
points producing a meaningless near-zero vector. The local tangent
measured in this repro was never degenerate; it was a real, well-formed,
normal-length vector — just noisy and rapidly changing FRAME TO FRAME,
because it was deliberately measured right at the crossing/kink itself
(by construction: "nearest rope point to this member" IS, almost by
definition, wherever the rope is currently bending around it — Stage 16
Item 8's own root-cause hypothesis already named this exact mechanism
for the STATEFUL hysteresis case; Stage 21 shows it applies equally to a
STATELESS local-geometry case). A length-based epsilon guard has no way
to detect "well-formed but oscillating" — a fundamentally different
failure mode from "near-zero," and Stage 21's own design entry (section
3) already disclosed this gap in advance, flagging Risk B as "THE
PRIMARY, MOST SERIOUS RISK" and stating outright that Pass 4 was
mandatory before shipping specifically because of it.

**State plainly: two independent implementations, mechanically unrelated,
have now both hit this same failure mode.** Item 8 (Stage 16, `2026-08-
09`) introduced real persistent cross-frame STATE (a member-keyed
`_wide_axis_hysteresis_state`, committing to one axis and holding it).
Stage 21 (this entry) is deliberately STATELESS — a fresh, function-local
computation every call, no persistent state anywhere, explicitly designed
to avoid exactly the kind of state Item 8 used. Despite this fundamental
mechanical difference, both converge on the same outcome under a
persistent tie: locally-committing the tie-break input (whether by
holding a stateful choice, or by measuring the input itself from
whatever is locally happening right at the crossing) makes the resulting
rope shape MORE kinked, not less, exactly when the tie is genuinely
sustained rather than a brief coincidence. This is now good evidence the
failure is a property of "locally-committing the tie-break input under a
persistent tie" in general, not an artifact of either implementation's
own specific mechanism.

**Untried mitigation, carried forward from Stage 16 Item 8's own
candidate-directions list (idea #3 there), still not attempted by
either Item 8 or Stage 21:** gate which tie-break input source is used
by the existing `kink_angle_oscillation_range_deg` signal (Stage 6) —
use a locally-committed direction (Item 8's hysteresis, or Stage 21's
local tangent) only when this member/leg's own oscillation signal
indicates a SETTLED approach, and fall back to the plain, always-stable
global anchor-to-end vector whenever it indicates an ACTIVELY
OSCILLATING one. This directly targets the persistent-vs-brief-tie
distinction both root-cause hypotheses (Item 8's and this entry's) now
independently point to as the actual determinant, using a signal this
schema already logs rather than a new one. Neither attempt to date has
tried gating by this signal — both instead always applied their
respective locally-committed mechanism unconditionally whenever a tie
was detected, which is the shared root cause above.

**Current git state, this branch:** `tms.gd` is at commit `52f4cb8`
("Revert 'Stage 21: implement local rope tangent for wide-axis
tie-break'"), matching the `stage21-pre-implementation` tag exactly. The
reimplemented (not shipped) Stage 21 code, plus a fix for a diagnostic-
mirror scope gap it uncovered in `_log_leg_trace_router`, is preserved
uncommitted in `git stash` for whoever picks up the gated-input mitigation
above, rather than discarded.

**Verdict: OPEN ITEM #6 (plate wide-axis tie-break / hysteresis /
local-tangent, whichever mechanism) stays open, now with TWO independently
reverted attempts on record.** OPEN ITEM #5 (the original goal, tether
visibly cutting through posts) is UNCHANGED by this entry — Stage 21 was
a side-investigation into the wide-axis tie-break's own kink behavior, not
an attempt at #5 itself, same caution Stage 16's own session-close entry
already gave about Stages 11-16.

---

## Miter-joint diagnostic (task: "Miter-joint diagnostic (READ-ONLY, additive only)") — DEAD END, negative correlation across 3 independent flights (2026-08-11)

**Implemented exactly as proposed and authorized: three new leg-trace CSV
columns (`miter_extension_meters`, `miter_adjusted_clearance_meters`,
`miter_crosses_zero`, commit `9f828a2`), computing `tether_tube_radius /
cos(kink_angle_deg/2)` at each leg's own nearest rope point against that
leg's own bound member, using the same `_point_to_box_clearance` helper
`_update_live_clearance` itself already uses.** Pure redundant
recomputation, verified via a real `--rope-test --leg-trace-csv` run
(header/row column counts match exactly, 142=142, across 870 rows) —
`_add_tube_triangles`/`_tube_ring`/`_tube_tangent`/`_find_via_points`/
`_first_crossing_in_segment` were read for context only, not modified,
consistent with the proposal's own explicit scope.

**Retroactive analysis against all three referenced CSVs (the new column
wasn't active when they were recorded, so the SAME formula was applied
offline to each file's own already-logged `kink_angle_deg` + per-member
clearance columns — a gawk script with proper RFC4180 quoted-field
parsing, not naive comma-splitting, to avoid corruption from
`command_line_args`' own embedded commas):**

- **`live_flight_20260809_2106.csv`** (98-column schema, predates Stage
  17's per-member columns): only the frame-global `live_clearance_meters`
  is available, so analysis was restricted to rows where
  `live_clearance_member_name` already matched the leg's own `member_id`
  (no scope gap that row) — 18,469 of 159,193 rows qualified. **Zero
  crossings.** At the file's own documented `PostBackRightCollision`
  router-candidate episode (`frame_index` 17338/17340/17343, deepest
  -0.103060m), `kink_angle_deg` was only 4.9-12.6° — far too shallow for
  the miter formula to matter regardless of the scope-gap restriction
  (`miter_extension_meters` at those angles is 0.050-0.052m, barely above
  the nominal 0.05m radius).
- **`live_flight_20260810_0103.csv`** (117-column, Stage 17 per-member
  columns active): 26,644 of 79,747 rows analyzed. **Zero crossings.**
  Checked specifically at all 3 documented `PostBackRightCollision`
  episodes (t=117.775-118.858s, t=120.810-121.195s, t=346.209-350.965s):
  `kink_angle_deg` ranged 5.7-30.7° throughout all three, never
  approaching the 60°+ range the hypothesis needs.
- **`live_flight_20260810_1810.csv`** (139-column, Stage 19 columns
  active): 18,058 of 59,500 rows analyzed. **Zero crossings.** Checked
  specifically at the pilot-WITNESSED flicker window (`frame_index`
  8556-8572, the one episode in this whole investigation with an actual
  pinned eyewitness report, not just a router-candidate CSV finding):
  `kink_angle_deg` was 7.8-17.1° throughout — again far too shallow.

**Positive-control check, to rule out a silently-broken formula rather
than a genuine negative result:** the single sharpest real kink found
across all three files (135.4°, `PostBackRightCollision`, `frame_index`
15427, `live_flight_20260810_1810.csv`) DOES move the formula
meaningfully — `miter_extension_meters`=0.1314m at that angle, correctly
reducing a 0.200m baseline clearance to 0.119m adjusted — it just never
happens to coincide with tight enough baseline clearance to cross zero at
that exact frame. A synthetic sanity check (100° kink against a 0.05m
baseline clearance) also correctly produces a reduced-but-still-positive
0.0222m, confirming the formula responds to sharp angles exactly as
designed. **The zero-crossings result is a real negative finding, not a
dormant/inactive diagnostic.**

**Combined: 63,171 rows analyzed across 3 independent flights, 0 crossed
zero, and every single documented episode this whole investigation has
ever flagged (pilot-witnessed or router-candidate-only) shows a shallow
kink angle (5.7-30.7°) at the exact frame in question — never the sharp
60-135° bends the miter-joint hypothesis requires to produce a meaningful
protrusion.** Sharp kinks DO occur elsewhere in this data (up to 135.4°),
just never at the same moment as a tight clearance against the SAME
member.

**Per this task's own explicit branching instruction: this is a real
negative correlation, not a real one — STOP here, do not proceed to the
taut-string/elastic-band design work.** The miter-joint hypothesis
proposed in the prior session's own design-only entry (see the "OPEN
ITEM #5: DESIGN-ONLY PROPOSAL" section of that session's own report,
2026-08-11 earlier) is a DEAD END for explaining the pilot-visible
"cutting through" symptom. A different cause for OPEN ITEM #5 needs to be
found before any further design work proceeds.

**Not done this task:** a fresh live-flight capture specifically
targeting `PostBackRightCollision` (the task's own optional third data
source, contingent on Snyman flying one) — the three already-referenced
flights gave a clear, consistent, three-for-three negative result before
that became necessary. Flagged as still available if a stronger
confirmation is wanted before this avenue is considered fully closed,
not something this task was blocked on.

**Recommended next direction, not investigated this task:** since kink
angle and tight clearance never coincide in real data, whatever the pilot
is actually seeing likely isn't explained by ANY per-point/per-segment/
per-joint geometric refinement of the clearance MATH at all (now four
distinct clearance-side hypotheses ruled out negative: discrete-sampling,
tube-radius accounting, segment-vs-point, and miter-joint geometry) — the
next place to look is more likely the TIMING/CONVERGENCE side already
flagged as candidate OPEN ITEM #8 (solver non-convergence directly
coincident with the pilot's own witnessed flicker, `live_flight_20260810_
1810.csv` frames 8556-8567, see that entry above) rather than any more
elaborate static geometric model of the rendered tube.

---

## OPEN ITEM #8 pooled 3-file verdict: unconfirmed candidate, real signal on the underlying phenomenon, both specific sub-hypotheses weakened (2026-08-11)

**Final pass on this lead, per this task's own instruction to report plainly
and move on regardless of outcome.** The prior single-file test (`live_
flight_20260810_0103.csv` alone) found exactly 3 penetration episodes total
— the file's own full population, not a sample of a larger one — leaving
duration, via-point-set volatility, and non-convergence perfectly confounded
in a single positive case (B3). This entry pools the SAME whole-file
episode-scan method (contiguous negative `penetration_depth_meters` runs,
any router/member, a >15-frame gap breaks a run) across all 3 referenced
flights.

**Column availability, confirmed directly (not assumed):** `converged`,
`leg_correction_magnitude`, and `via_point_set_signature` are present in all
3 files (columns 31/32/46 in every header). `live_segment_clearance_member_
name` remains Stage-19-only (`live_flight_20260810_1810.csv` alone).

**Total pooled: 11 episodes across 234 frames, all three files.**

- `live_flight_20260809_2106.csv`: 1 episode (the already-known frames
  17338-17343, 3 frames, 0 non-converged, static signature).
- `live_flight_20260810_0103.csv`: 3 episodes (the already-known B1/B2/B3 —
  reproduced exactly, cross-validating the scan against the prior task's own
  numbers).
- `live_flight_20260810_1810.csv`: **7 episodes, 4 of them newly found by
  this whole-file pass** (frames 4322-4349, 4378-4447, 5178-5223,
  5264-5306 — 12/28/19/19 frames respectively), plus 3 single-frame blips
  (frames 8315, 8619, 8652). None of these 7 is the file's own already-known
  OPEN ITEM #8 origin event (frame 8556-8572) — see below.

**Across ALL 298,443 pooled rows in the 3 files, the ONLY member that EVER
shows router-candidate penetration, on either router, is `ManifoldStructure
PostBackRightCollision`, always on DEFAULT.** No plate, no other post, no
NEW_SOLVER row, anywhere, in any of the 3 flights.

**Important scope clarification, caught while verifying: the origin OPEN
ITEM #8 event itself (frame 8556-8572) never had negative `penetration_
depth_meters` at all** — checked directly, it stayed positive throughout
(0.0139m-0.0312m) despite `converged=false` at every frame 8552-8567. The
origin event was located via the pilot's own visual report and the HUD's
own worst-`live_clearance_meters` timing, not via router-candidate
penetration — it sits OUTSIDE this entry's own "negative-penetration
episode" definition entirely. The non-convergence phenomenon evidently
occurs both with AND without router-candidate penetration; this entry's own
pooled analysis below only covers the penetrating case, per this task's own
explicit scope.

**Pooled duration-split rate (median duration = 12 frames, `1810`'s own
Episode 1):**
- Below-or-at median (<=12 frames, 6 episodes: B2, A, E1, E5, E6, E7):
  26 total frames, 8 non-converged = **30.77%**.
- Above median (>12 frames, 5 episodes: B1, B3, E2, E3, E4): 208 total
  frames, 49 non-converged = **23.56%**.
- **The lower-duration bucket shows the HIGHER rate, not the higher-duration
  bucket** — the opposite of what the single-file (n=3) analysis suggested.
  A mean-duration split (21.27 frames) gives the same direction (35.29% vs.
  18.12%), confirming this isn't an artifact of exactly where the median
  falls. **Duration does not show a positive relationship with non-
  convergence rate once pooled — this specific candidate mechanism is
  weakened, not confirmed, by the larger sample.**

**Pooled via-point-set volatility cross-tab:**
- Episodes WITH non-convergence (5 of 11: B3, E1, E2, E3, E4): only 1 of 5
  (20%, B3 itself) shows any signature volatility. **The other 4 — including
  the two most severe by rate, E4 at 78.9% and E1 at 66.7% — show a
  completely STATIC via-point-set throughout, same as every non-matching
  episode.**
- Episodes WITHOUT non-convergence (6 of 11): 0 of 6 (0%) show volatility.
- **B3's own signature fluctuation, which looked like a clean 100%-vs-0%
  separator at n=3, does not replicate — 4 of 5 real non-convergent episodes
  in the pooled set show no via-point-set change at all. This specific
  candidate mechanism is weakened, not confirmed, by the larger sample.**

**What DOES replicate: non-convergence itself is a real, recurring
phenomenon on this exact member, not a one-off.** 5 of 11 pooled episodes
(45.5%) show at least one non-converged frame, including two severe cases in
`live_flight_20260810_1810.csv` (E1: 8/12 frames, 66.7%; E4: 15/19 frames,
78.9%) that were never examined before this entry. Pooled non-convergence
rate across all 234 frames: 57/234 = 24.4%. This is not nothing — it is a
real, reproducible signal that PostBackRightCollision penetration episodes
frequently coincide with solver non-convergence, at a rate far above what a
rare, coincidental artifact would suggest.

**Verdict, stated plainly per this task's own explicit instruction not to
force a conclusion: OPEN ITEM #8 remains an unconfirmed candidate.** The
underlying phenomenon (non-convergence co-occurring with PostBackRightCollision
penetration) is real and replicates across 2 of 3 files and multiple
independent episodes — this is NOT the same "insufficient data, learned
nothing" outcome the miter-joint hypothesis produced. But the two SPECIFIC
mechanisms this thread proposed to explain WHY (via-point-set volatility,
episode duration) are both weakened by the larger pooled sample, not
strengthened — B3's own apparent signature was one data point's worth of
coincidence, not a general pattern. **Insufficient real-flight data exists
to identify what DOES distinguish the 5 non-convergent episodes from the 6
convergent ones** — with only 11 total episodes, most flight sessions
producing 0-3 each, real-flight data alone is unlikely to accumulate a
much larger sample without many more hours of piloted flight time
specifically near this member.

**Requires either a synthetic repro capable of generating many independent
PostBackRightCollision penetration episodes on demand (so duration,
approach geometry, and via-point-set behavior could be varied
independently and tested properly, the same controlled-variable approach
the miter-joint task's own positive-control check already demonstrated is
possible) or substantially more real flight hours before this lead can be
revisited with any statistical confidence.** Not pursued further this
task, per its own explicit "quick final pass... this investigation thread
will move on regardless of outcome" scope. OPEN ITEM #5 (the original
goal) remains open and untouched by this entry.

---

## Stage 22 Step 1 — obstacle-to-obstacle gap diagnostic: literal minimum is degenerate (0.0000m, joined members), real governing figure is 0.7600m (2026-08-11, READ-ONLY, no code changes)

**Implemented exactly the diagnostic Stage 22 section 2 proposed as its
own "concrete, proposed verification step": a new read-only function,
`_log_obstacle_gap_diagnostic` (`tms.gd`, called once from the end of
`_ready()` immediately after `_wrap_members`' own population loop),
computing the closed-form axis-aligned-box minimum surface distance for
every distinct pair among `_wrap_members`' 19 auto-discovered members
(171 pairs) and printing the full sorted list plus the minimum.** Pure
redundant recomputation over already-populated `_wrap_members` data —
`_find_via_points` and `_first_crossing_in_segment` were not touched, not
called by, and do not call this function (grepped for both names in the
diff before commit). No routing/tie-break call site was touched.

**Exactness scope, confirmed rather than assumed:** every one of the 20
`structure_wrap_posts` transforms in `scenes/main.tscn`, and every one of
`TMS`'s/`ManifoldStructure`'s/`JacketStructure`'s own root transforms,
use an identity `Basis` (translation-only) — read directly before writing
the function, not inferred. This makes every `_wrap_members` box a true
world-space AABB, so the plain per-axis-separation formula used is EXACT
for this scene, not an approximation — deliberately NOT the
corner-sampling approach that reuses the existing `_point_to_box_
clearance` (rejected because it silently under-reports the gap whenever
one box's footprint sits nested inside another's, offset only along one
axis — exactly this scene's own post-under-plate geometry — since in
that case neither box's corners land anywhere near the other's true
nearest face). The function also checks `basis.is_equal_approx(IDENTITY)`
per pair at runtime and skips-with-warning rather than silently
mis-computing, in case a future member is ever added with real rotation.

**Run via the plain headless smoke test** (`--headless --path . --quit`)
— confirmed this is the correct and only meaningful way to run it: this
diagnostic is static scene geometry read once at `_ready()`, and this
codebase's `--leg-trace-csv=` flag is write-only (grepped for a replay/
read path in `tms.gd`, none exists), so there is no mechanism to "run" a
geometry diagnostic "against" a previously-recorded flight CSV — its
result cannot vary by which flight (if any) happens to be running,
confirmed by construction, not just asserted. `171 member pairs tested, 0
skipped (non-axis-aligned)` — the full 19×18/2 pair set, no gaps in
coverage.

**Result — and the run surfaced a real finding the design's own section 2
did not anticipate, not a clean confirmation:** the literal minimum across
all 171 pairs is **0.0000m**, from 22 distinct pairs, e.g.
`ManifoldStructure TopFrameCollision <-> ManifoldStructure
PostBackLeftCollision`, `TMS TopFrameCollision <-> TMS
PostFrontLeftCollision`, `ManifoldStructure PostFrontRightCollision <->
ManifoldStructure Valve5GuardCollision`. **Every one of these 22 is a
directly-joined structural connection** — a post meeting the plate it
physically supports, a valve guard meeting the post it's mounted to — not
an open corridor the tether could ever need to route through. Section 2's
own proposal text ("every pairwise surface-to-surface gap across
`_wrap_members`") did not anticipate or exclude this case, and a spacing
bound of `half * 0.0000m = 0.0000m` is degenerate/unusable as a real
implementation input — this is the diagnostic doing its job (a
single-obstacle-thickness proxy could never have surfaced this), not a
bug in it.

**Smallest gap between members that do NOT share a structural joint —
the real, usable "obstacle-to-obstacle" figure this design actually
needs: 0.7600m** (`ManifoldStructure TopFrameCollision <->
ManifoldStructure Valve6GuardCollision`), followed by 1.1800m
(`ManifoldStructure BasePlatformCollision <-> ManifoldStructure
Valve5GuardCollision`) and 1.8750m (TMS's adjacent posts, the smallest
gap within a single post cluster). **Since 0.7600m > the 0.225m
thinnest-single-obstacle proxy Stage 22 section 2 already tabulated, the
0.225m figure remains the governing bound overall** once the degenerate
joined-member pairs are excluded — the obstacle-to-obstacle term does NOT
tighten the bound below what the single-obstacle-thickness proxy already
gave; if anything this is a mild positive result for the single-obstacle
proxy's own sufficiency, once the joined-pair artifact is filtered out.

**Secondary cross-check against real flight data (not a replacement for
the geometric result above — a different quantity, rope-to-single-surface
proximity, not static obstacle-to-obstacle gap):** minimum
`live_clearance_meters` observed across 5 real flights —
`live_flight_20260809_2106.csv` 0.1797m, `live_flight_20260810_0103.csv`
0.0936m, `live_flight_20260810_1810.csv` 0.0665m,
`live_flight_20260810_2025.csv` 0.0677m, `live_flight_20260811_0003.csv`
0.1897m. These confirm the rope has genuinely operated closer to a single
obstacle surface (as low as 0.0665m) than the 0.7600m real corridor width
found above — expected and unremarkable, since `live_clearance_meters` is
the rope's own commanded standoff from ONE surface, not a second
obstacle's position, and is not in tension with today's finding.

**Not done this step, and explicitly out of scope per the task's own
"read-only diagnostic only" instruction:** no exclusion filter for
directly-joined member pairs was added to the diagnostic itself (it still
reports the literal 0.0000m minimum, disclosed and explained above rather
than silently patched around) — whether the real implementation step
should (a) hardcode an explicit joined-pair exclusion list, (b) exclude
any pair whose gap is exactly/near 0.0000m programmatically, or (c) some
other resolution, is an open design decision for whoever picks up Stage
22 Step 2, not decided here. `_find_via_points`/`_first_crossing_in_
segment` remain untouched; no spacing value has been hardcoded into any
routing or tie-break code.

---

## Stage 22 Step 2 — joined-member exclusion formalized, governing bound CONFIRMED unchanged at 0.225m/spacing≤0.1125m (2026-08-11, READ-ONLY, no code changes)

**Resolved Step 1's own open item (option (b) from that entry's own
list): `_log_obstacle_gap_diagnostic` now classifies each pair via a new
`JOINED_MEMBER_GAP_THRESHOLD_METERS` = 0.05m constant** — any pair with
`gap < 0.05m` is tagged `JOINED` (still computed and printed, just
excluded from the "non-joined corridor minimum" calculation) rather than
folded into the governing figure. Chosen with a wide, disclosed margin
for this scene's own current scale: every real joined pair measures
0.0000m exactly (float-exact — these are literally touching/overlapping
boxes by construction, confirmed again this step, not assumed carried
over from Step 1), and the smallest real corridor is 0.7600m — a 15x
margin either side of 0.05m, no risk of misclassification at current
scene geometry. Still read-only: no routing/tie-break call site touched,
`_find_via_points`/`_first_crossing_in_segment` not modified (grepped for
both names in the diff before commit, same discipline as Step 1).

**Re-ran the headless smoke test — the auto-computed result matches the
task's own expected figure exactly, with no manual inspection required:**
`22 of 171 pairs classified JOINED (direct structural connection,
excluded from corridor minimum)`, and `MINIMUM non-joined (real corridor)
obstacle-to-obstacle gap: 0.7600m (ManifoldStructure TopFrameCollision
<-> ManifoldStructure Valve6GuardCollision)` — the same pair Step 1's own
report identified by eyeball, now produced directly by the diagnostic
itself. Final line: `governing figure = min(thinnest single obstacle
0.2250m, tightest non-joined obstacle-to-obstacle gap 0.7600m) = 0.2250m
-> Theorem 3 sample-spacing bound (half of governing) = 0.1125m`.

**Confirmed, not merely re-asserted: the obstacle-to-obstacle term does
NOT tighten the existing 0.225m single-obstacle proxy.** The 0.7600m
non-joined minimum stays comfortably above 0.225m, so the governing
figure and the Theorem 3 spacing bound (spacing ≤ 0.1125m) are unchanged
from what Stage 22 section 2's own table already gave before any of this
diagnostic work started — this step's real contribution is replacing "we
believe this because the joined-pair 0.0000m readings are obviously not
real corridors" with an auto-computed, threshold-driven confirmation that
doesn't depend on eyeballing the sorted list each time the scene changes.

**`LEG_TRACE_TRACKER_SPEC.md`'s own Stage 22 section 2 updated in place**
with a new "BUILT AND RUN, Stage 22 Steps 1-2" block recording both
findings (the joined-pair degeneracy and the confirmed 0.225m/0.1125m
bound) directly under the original proposal text, rather than only here.

**Not done this step, still open:** no spacing value has been hardcoded
into any routing/implementation code — this remains a diagnostic-only
confirmation. `JOINED_MEMBER_GAP_THRESHOLD_METERS` is disclosed as scene-
scale-specific (safe today given the 15x margin, not a generically-safe
constant) and would need re-deriving if a future member's genuine
corridor could plausibly measure under ~0.05m. Whether/how STON's own
eventual implementation (Stage 22 sections 3-7) re-derives these figures
at runtime, versus reusing today's hardcoded 0.225m/0.05m readings, is
not addressed by this step.

---

## Stage 22 Step 3 — STON-derived dense wide-axis vote IMPLEMENTED, TESTED (5-pass), SHIPPED — third OPEN ITEM #6 attempt, first NOT reverted (2026-08-11)

**Safety tag `stage22-pre-implementation` created at the pre-change HEAD
(`f4bb66f`) before any routing code was touched, per this task's own
explicit instruction.** Full spec re-read (`LEG_TRACE_TRACKER_SPEC.md`
Stage 22 sections 1-7, including the Steps 1-2 "BUILT AND RUN" block) before
writing any code, confirming the implementation used the CONFIRMED
0.1125m Theorem 3 spacing bound (min(0.225m thinnest single obstacle,
0.7600m tightest non-joined obstacle-to-obstacle gap) / 2), not an assumed
value.

### What was actually implemented — a scoped, defensible translation of STON's mechanism, not a literal port

**Not** the paper's literal point-obstacle-cloud model (section 7's own
risk 1 — a genuine, unresolved 2D-to-3D derivation gap for Theorem 3's own
triangle test — was correctly identified as unsolved by the design and is
**still unsolved**, sidestepped rather than resolved, see below). **Not**
a persistent, per-frame-varying `ROPE_POINT_COUNT`/dense global point set
either (section 4/5's own "would need to become variable" proposal) —
that would have required touching the distance-constraint sweep, catenary
length-splitting, and every other `ROPE_POINT_COUNT`-indexed loop in this
file, a far larger blast radius than this task's own 4-call-site scope
allows for one session.

**What was built instead, entirely inside the existing `_rope_points`
architecture (array size/indexing completely unchanged):**

1. **`_ston_wide_axis_vote_fraction(window_a_local, window_b_local,
   half_extents, thin_axis) -> float`** (new static function, `tms.gd`,
   placed immediately before `_closest_point_on_box_boundary_3d`) — dense-
   samples a straight local window at spacing ≤
   `WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS` (0.1125m, the CONFIRMED
   Theorem 3 bound), asks EACH sample independently which wide axis it
   locally prefers (the exact same per-point margin comparison
   `_closest_point_on_box_boundary_3d`'s own pre-existing no-vote fallback
   already used — reused, not reinvented), and returns the FRACTION of
   samples preferring wide_axis_a. This is the actual mechanism swap: every
   prior attempt (Item 8's persistent state, Stage 21's single local
   tangent, and the "old global vector" baseline this branch was sitting
   on before this task) made the discrete pick from ONE measurement;
   this makes it from a spatially-averaged MANY.
2. **`_closest_point_on_box_boundary_3d` gains one new, purely ADDITIVE
   trailing parameter** (`wide_axis_a_vote_fraction: float = -1.0`) —
   `path_direction_local` (the existing `Vector3` parameter) is completely
   untouched in type, position, and default. When the new parameter is
   ≥ 0.0 it takes priority over `path_direction_local` for BOTH
   `chosen_wide_axis` and `chosen_axis` (using the identical `>= 0.5`
   threshold for both, preserving the `chosen_axis == chosen_wide_axis`
   precondition the corner-safety-blend code depends on); when it's
   omitted (default -1.0), behavior is 100% BIT-IDENTICAL to before this
   task. This additive-only design was deliberate, not incidental: this
   function has 5 OTHER call sites
   (`_try_live_clearance_triggered_insertion`, `_first_exact_crossing_
   in_leg`, `_bounded_plate_via_point_insertion`, `_compute_exit_point_3d`)
   inside the discrete via-point-insertion machinery the standing rules
   protect (same family as `_find_via_points`/`_first_crossing_in_segment`,
   though not those two functions themselves) — an incompatible signature
   change would have broken all 5; this cannot, by construction, since
   none of them pass a 6th argument.
3. **The 4 named call sites** (`_apply_segment_wrap_correction`,
   `_apply_wrap_safety_pass`'s 3 shared sub-passes — point loop, margined-
   segment loop, raw-surface-segment loop — and `_apply_wrap_correction_
   to_curve`) **no longer compute or pass any shared per-member tie-break
   direction at all**, per the design's own section 4 requirement. Each
   now computes its own local vote fraction: the 3 segment-based sites
   reuse their own already-computed `[t_min,t_max]` widened overlap
   interval as the sampling window (no new geometry invented); the 2
   point-based sites (`_apply_wrap_safety_pass`'s point loop,
   `_apply_wrap_correction_to_curve`) build a window from the point's own
   two real curve neighbors (`i-1`/`i+1`, always valid indices for those
   loops' own ranges), bounded to the box's own largest half-extent on
   each side so a far-away neighbor can't dilute the vote with irrelevant
   samples.
4. **SAFETY PROPERTY, verified by construction, not just tested:** the
   vote fraction only ever selects WHICH of the two pre-existing,
   independently boundary-safe candidate constructions
   (`full_edge_point`/`fallback_point`, the SAME constructions this file's
   own "SAFETY CONSTRAINT" precedent — `PLATE_EDGE_BLEND_HALF_WIDTH_RATIO`'s
   own comment — already proved sit exactly on the box's real surface) gets
   used. It never blends POSITIONS (that precedent already established
   blending two different-face boundary points generally cuts through the
   box's own interior) — only the discrete DECISION is smoothed, never the
   geometry. This preserves the raw-surface hard-safety-net pass's own
   "true last word... hard guarantee" unconditionally.
5. **Two incidental, disclosed side effects, both documented in-place in
   `tms.gd`, neither in this task's own named 4-call-site scope:**
   `_leg_trace_contact_analysis` (a read-only diagnostic that calls the
   shared `_compute_segment_wrap_correction` helper) now automatically
   picks up the new mechanism too, since that helper computes its own vote
   internally whenever `is_plate_like` — this makes the diagnostic MORE
   faithful to the real pass, not less, and its own comment was updated to
   say so. Conversely, the Stage 10 CSV-logging block inside
   `_log_leg_trace_router` (a separate, independent REDUNDANT
   recomputation, not a function call) was deliberately **NOT** updated —
   its `chosen_wide_axis`/`path_along_wide_axis_a/b` CSV columns now
   describe the OLD, superseded global-vector mechanism and are flagged
   in-place as stale, not silently left to drift.

### Five-pass verification — all 5 passed

- **Pass 1 (build):** headless smoke test, clean load/quit, zero parse
  errors, zero warnings.
- **Pass 2 (adversarial recheck via independent method):** a from-scratch
  Python reimplementation of `_ston_wide_axis_vote_fraction` (not copied
  from the GDScript, re-derived from the same design description), run
  against 5 synthetic scenarios. **Found a REAL, disclosed risk, not
  dismissed:** for a sampling window running EXACTLY PARALLEL to a square
  plate's own x=z tie diagonal (the (x−z) offset along the window is then
  CONSTANT for every sample), roughly half the dense samples flip their
  vote SIMULTANEOUSLY as the crossing eps crosses zero, instead of
  independently — a large (0.52-0.57) single-step jump in vote_fraction,
  confirmed to persist at both the whole-plate-diagonal scale AND the
  realistic per-segment (~0.45m) scale for this repro's own tether
  length. This is disturbing specifically because the Stage 21/Item 8
  persistent-tie repro is ITSELF constructed with equal x/z displacement
  — i.e. close to this exact degenerate alignment. Explicitly flagged as
  NOT decidable from the synthetic Python model alone and requiring direct
  confirmation against the real engine (Pass 3/4), not assumed safe.
  Spacing-bound (≤0.1125m), sample-count-never-explodes, deterministic-
  tie-resolves-to-A, and no-divide-by-zero properties were also
  independently confirmed.
- **Pass 3 (regression battery, non-tie scenarios):** headless smoke test
  (repeat); plain `--rope-test` (open water, no obstacle) — stable,
  `max_jitter_seen=0.0039`; `--rope-test` with a current-flip interval —
  stable aside from the SAME pre-existing reseed-triggered jitter spike
  this scenario already produces regardless of Stage 22 (no obstacle
  interaction at all, confirms general rope simulation untouched); the 3
  `--tether-test` scenarios (debounce, pay-out-cap, winch-recovery) — all
  `RESULT=PASS`/`RESULT=DOCKED`, unchanged; and, most directly relevant,
  the exact Stage 21 log's own **far-from-anchor dead-center crossing**
  scenario (`--rope-test-obstacle --rope-test-obstacle-target=manifold-
  topframe --rope-test-obstacle-slack=5`) — settled `max_kink_angle_deg=
  26.9°`, `detour_length=108.0862`, `OBSTACLE_RESULT=PASS
  min_clearance_seen=0.6673 ever_penetrated=false` — **EXACTLY matching**
  the figure that entry's own table reported as identical across BOTH the
  old global-vector baseline AND Stage 21's own local-tangent variant, now
  a third independent confirmation of the same number.
- **Pass 4 (real-world persistent-tie repro, mandatory):**
  `--rope-test --rope-test-offset=2.0,8.34375,2.0 --rope-test-slack=3
  --rope-test-duration=15 --tether-debug`, TMS TopFrameCollision, the same
  constructed geometric tie both Item 8 and Stage 21 failed against.
  **Settled `kink_angle_deg=74.8°`** (ties the BEFORE baseline exactly;
  Stage 21 made this 129.6°, worse) **and flip-rate 0.0000 (0/1807
  transitions)** (ties the BEFORE baseline's 0.00 exactly; Stage 21 made
  this 0.64, worse) — computed via the SAME dominant-axis-of-
  `correction_local` metric Stage 21's own entry used, filtered to TMS
  TopFrameCollision's own `member_origin=(0, -21.6625, 20)`. `detour_
  length=8.9312m`, identical to both prior runs. Zero warnings/errors,
  zero `SEGMENT_SAFETY_CONFLICT_DEBUG` triggers, kink angle settled to a
  flat line within ~1 sample (74.1° once, then 74.8° for the remaining 16
  logged samples) — a clean, fast, non-oscillating convergence. **Despite
  Pass 2's own disclosed theoretical risk being closely matched by this
  repro's own geometry, the real engine did NOT exhibit the correlated-
  flip failure mode** — every one of the 1808 logged corrections for this
  member chose the same axis (dominant-Z), zero flips. Plausible reason,
  not fully explained: the REAL per-frame window is built from actual
  neighboring `_rope_points` under continuous distance-constraint/
  reference-curve influence, not the idealized rigid parallel-shifted line
  Pass 2's synthetic model swept — apparently sufficient to avoid landing
  on the exact degenerate alignment in practice for this repro, but this
  is an empirical observation from one repro, not a proof it can never
  happen for a different geometry.
- **Pass 5 (fresh audit):** every number above was independently
  regenerated this session, not reused from an earlier run — a second
  fresh headless smoke test (same 22/171 joined, 0.7600m/0.225m/0.1125m
  obstacle-gap figures), a second fresh full re-run of the Pass 4 repro
  (byte-identical `kink_angle_deg=74.8°`, `detour_length=8.9312`,
  `safety_pass_engaged_count=112`, zero warnings, and a re-computed
  flip-rate of exactly 0.0000 (0/1807) again, same 1808 total lines) — a
  fully deterministic, reproducible result, consistent with a stateless,
  purely-geometric mechanism with no RNG or timing dependence for this
  scenario.

### Verdict

**Per this task's own explicit acceptance framing ("Stage 22 must not
repeat that regression") — PASSED, not reverted, first of three OPEN ITEM
#6 attempts to survive its own mandatory Pass 4.** Neither metric
regressed (both tied their BEFORE baseline exactly); the mandatory bar
("neither may regress") is met. **Stated plainly, not oversold: this
result TIES the pre-existing baseline for this specific repro, it does
not demonstrably IMPROVE on it** — the real value this task delivers is
architectural, not this one number: the discrete, single-measurement tie-
break class of bug both Item 8 and Stage 21 independently fell into no
longer exists in the 4 live call sites (replaced by a spatially-averaged
vote), even though this particular repro's own settled shape happens to
land in the same place either way. Whether a DIFFERENT crossing geometry
exists where the new mechanism outperforms (or underperforms) the old
global-vector baseline was not tested this task — only the one mandated
repro plus the Stage 21 log's own second (non-tie) scenario were run.

### Commit

`tms.gd` only (272 insertions / 66 deletions net across this task's own
edits — see the commit's own diff for the exact figure). `hud_telemetry.gd`
(pre-existing, unrelated) left unstaged. No live_flight CSVs, launch.bat,
or `assets/rov_model/` touched. `_find_via_points`/`_first_crossing_in_
segment` confirmed untouched by a full diff grep before commit (only
mentioned by name inside new comments, never in modified code).

---

## Stage 22 Step 3b — geometry sweep bracketing the tie diagonal: Pass 2's disclosed correlated-flip risk does NOT appear in the real engine (2026-08-11, READ-ONLY verification, no code changes)

**Purpose: directly probe, in the real engine, the risk Step 3's own Pass 2
disclosed rather than dismissed** — a from-scratch Python reimplementation
of `_ston_wide_axis_vote_fraction` found that a sampling window running
EXACTLY parallel to a plate's own x=z tie diagonal makes roughly half the
dense samples flip their vote simultaneously, a large single-step jump the
design's own "smooth averaging" claim doesn't survive in that specific
synthetic construction — and Pass 4's own single tested point (the exact
diagonal, offset x=z=2.0) didn't reach that alignment in practice, but one
point doesn't rule it out nearby. **No code was changed this task** — the
already-shipped mechanism (`_ston_wide_axis_vote_fraction`, the 4 call
sites, commit `2bfbf19`) was tested as-is.

**Method: 6 new `--rope-test-offset` points bracketing the exact diagonal
from both sides**, keeping `x + z = 4.0` constant (so `x - z = 2*eps` sweeps
through the tie exactly as Pass 2's own synthetic model did, for direct
comparability) and `y = 8.34375`/`--rope-test-slack=3`/`--rope-test-
duration=15`/`--tether-debug` unchanged from Pass 4's own repro:

| eps | offset (x, y, z) | settled `kink_angle_deg` | `detour_length` | flip-rate (TMS TopFrameCollision) |
|---|---|---|---|---|
| −0.50 | 1.50, 8.34375, 2.50 | 121.8° | 10.2349m | 0.0000 (0/2715) |
| −0.15 | 1.85, 8.34375, 2.15 | 79.4° | 8.9577m | 0.0000 (0/3615) |
| −0.03 | 1.97, 8.34375, 2.03 | 77.9° | 8.9359m | 0.0000 (0/1807) |
| **0 (Pass 4's own point)** | **2.00, 8.34375, 2.00** | **74.8°** | **8.9312m** | **0.0000 (0/1807)** |
| +0.03 | 2.03, 8.34375, 1.97 | 77.9° | 8.9359m | 0.0000 (0/1807) |
| +0.15 | 2.15, 8.34375, 1.85 | 79.4° | 8.9577m | 0.0000 (0/3615) |
| +0.50 | 2.50, 8.34375, 1.50 | 121.8° | 10.2349m | 0.0000 (0/2715) |

Flip-rate computed via the identical method Pass 4/Stage 21 both used:
dominant axis (x vs z) of `correction_local` across every `[EASED_PASS_
DEBUG]` line for TMS TopFrameCollision's own `member_origin=(0, -21.6625,
20)`, transitions between consecutive logged corrections counted as a flip
when the dominant axis changes.

**Result: zero flips at every single tested point, no exception.** The
kink-angle progression is smooth, perfectly mirror-symmetric (±0.03/±0.15/
±0.50 pairs are numerically IDENTICAL to each other, as expected for a
geometry symmetric about the tie diagonal), and shows no discontinuity or
spike anywhere in the bracketed range — a clean, monotonically-widening V
centered on the exact tie (74.8° at the tie itself, rising smoothly to
121.8° a full 0.5m off it on either side). Zero warnings/errors in any of
the 6 runs. One incidental observation, not a concern: WHICH axis ends up
dominant differs across the sweep (X at ±0.03/±0.15, Z at 0/±0.50) — this
is a valid, expected property of a symmetric near-tie (different starting
geometries can validly converge to different final choices) and is
unrelated to stability, since flip-rate measures oscillation WITHIN one
run, not agreement ACROSS different runs — every single run, regardless of
which axis it settled on, did so with zero mid-run flips.

**Verdict, stated plainly per this task's own instruction: the correlated-
flip failure mode Pass 2's synthetic model could construct in isolation
does NOT appear at any tested angle in the real engine, across a 1.0m-wide
bracket centered exactly on the degenerate alignment.** Plausible
explanation, consistent with Step 3's own Pass 4 finding: the real per-
frame sampling window is built from actual `_rope_points` neighbors under
continuous distance-constraint/reference-curve influence, which apparently
never sits precisely parallel to the tie diagonal long enough, or precisely
enough, to reproduce the idealized rigid-line construction Pass 2's Python
model used. **This is an empirical result from one repro family (TMS
TopFrameCollision, this specific slack/offset scale), not a proof the risk
can never manifest for a different member/geometry/scale** — Pass 2's own
disclosed risk remains a documented, real property of the algorithm's
worst case; it simply was not reachable within this bracket. No fix
attempted or needed this task, per its own explicit "report only" scope.

**Not investigated this task:** other plate-like members (Manifold/Jacket
topframes, valve guards), other slack values, or a finer sweep than the
6-point bracket used here. If OPEN ITEM #6 is ever revisited with a
different repro that DOES trigger visible oscillation, re-running this
same sweep methodology against that repro's own geometry would be the
natural first diagnostic step.

---

## TRACKED FOLLOW-UP (low priority, no code change) — Stage 10 CSV columns describe the superseded pre-Stage-22 tie-break mechanism

**Recorded here as a tracked item, not acted on.** Stage 22 Step 3's own
commit (`2bfbf19`) deliberately left the Stage 10 CSV-logging block inside
`_log_leg_trace_router` (`tms.gd`, the block computing `chosen_wide_axis`/
`path_along_wide_axis_a`/`path_along_wide_axis_b` for the leg-trace CSV) un-
updated — it is a SEPARATE, independent REDUNDANT recomputation (not a
function call into `_ston_wide_axis_vote_fraction` or `_closest_point_on_
box_boundary_3d`), so it still computes and logs figures based on the OLD
"old global vector" mechanism, which no longer describes what the live
routing at the 4 real call sites actually does as of Stage 22 Step 3. This
was flagged in-place in `tms.gd`'s own comment at the time (a "STAGE 22
DISCLOSED LIMITATION, NOT UPDATED THIS STAGE" block) and in Step 3's own
report, and is restated here for durable tracking per this task's own
instruction.

**Low priority, per this entry's own assessment:** these are diagnostic CSV
columns (leg-trace analysis/debugging aid), not anything read by live
routing, rendering, or the HUD — a stale value here cannot cause a visible
gameplay or safety regression, only a misleading number for anyone
analyzing a leg-trace CSV recorded after Stage 22 Step 3 who assumes this
column still reflects live behavior.

**Recommended resolution, whenever this is picked up:** either (a) update
the Stage 10 block to call `_ston_wide_axis_vote_fraction` directly
(mirroring `_leg_trace_contact_analysis`'s own precedent, which DOES
already follow the new mechanism automatically since it calls through the
shared `_compute_segment_wrap_correction` helper), or (b) rename/re-
document the affected CSV columns as `legacy_chosen_wide_axis` (or similar)
to make the staleness self-evident to anyone reading the schema, rather
than silently assuming current relevance forever.

---

## TOOLING — Item #6 live-flight-test HUD diagnostics (2026-08-11)

**Not a finding — logging what was added, per this task's own instruction.**
Picks up two threads: OPEN ITEM #6's own live-flight-guidance need for a
visible vote_fraction/jump signal while flying, and the tracked follow-up
immediately above (stale Stage 10 CSV columns).

**tms.gd, additive only, `_find_via_points`/`_first_crossing_in_segment`
untouched:**
- `_live_wide_axis_vote_fraction_by_member` / `_live_wide_axis_selected_
  side_by_member` (Dictionary, keyed by member name) — the REAL `wide_
  axis_a_vote_fraction` each of the 4 live wrap-correction call sites
  already computes (the eased pass and the three `_apply_wrap_safety_
  pass` loops), stashed via one additive line at each site right after it
  computes its own vote, plus a new read-only classifier (`_ston_wide_
  axis_selected_side`, next to `_ston_wide_axis_vote_fraction`) that
  reports which of `_closest_point_on_box_boundary_3d`'s own FULL_EDGE/
  BLEND/FALLBACK candidates the live geometry currently lands on. Always
  on, not gated by `_leg_trace_logging`.
- `_live_kink_angle_deg` — always-on raw max-kink, updated once per
  `_simulate_rope()` frame, a standalone copy of the same formula hud_
  telemetry.gd's own (leg-trace-gated) kink smoothing already uses.
- `_leg_trace_live_converged` / `_leg_trace_live_oscillation_by_member` —
  the SAME `converged` local `_log_leg_trace` already computed, plus a new
  per-member oscillation flag (converged AND this member's own live
  `kink_angle_delta_deg` exceeds 1.0°). These two genuinely only update
  while the leg-trace tracker is running (`_log_leg_trace`'s own early-
  return), same as `_leg_trace_live_clearance_meters` before them.
- **Resolves the tracked follow-up above:** `_log_leg_trace_router`'s CSV/
  console row now ALSO logs real `wide_axis_a_vote_fraction`/`wide_axis_a_
  vote_fraction_delta`/`wide_axis_selected_side` (read from the always-on
  dicts above, not recomputed a third way), appended as 3 new trailing CSV
  columns (145 total, up from 142) rather than replacing the old `chosen_
  wide_axis`/`path_along_wide_axis_a`/`path_along_wide_axis_b` — those stay
  in place, still stale, so no prior session's CSV column-index tooling
  breaks; option (a) from this entry's own "Recommended resolution" is
  effectively done, option (b) (renaming the old columns) was left alone.

**hud_telemetry.gd, FLIGHT DATA box:** new VOTE / SIDE / VOTE Δ / TIE PROX /
KINK (live) / CONVERGED / OSC / FRAME lines, reading the tms.gd state
above. VOTE Δ is this script's OWN frame-to-frame diff (independent of
tms.gd's CSV-only per-leg_id copy), reset on a `live_member` switch,
flagged with a `*** JUMP ***` tag and a whole-panel font-color flash
(`TURNS_DANGER_COLOR`) when `|delta| > 0.3` — the threshold sized below
Pass 2's own disclosed 0.52-0.57 jump range. The panel (and its label) grew
from 12–250/34–232 to 12–380/34–360 to fit, per the earlier layout task's
own accommodation; no font size or spacing was compressed.

**Verification:** headless smoke test (plain `--quit`) — clean, 0 script/
parse errors. `--rope-test --rope-test-obstacle --rope-test-obstacle-
target=manifold-topframe --leg-trace` — real `member_id=ManifoldStructure`
rows with real `wide_axis_a_vote_fraction`/`wide_axis_selected_side=
FULL_EDGE` values, 0 script errors. Same scenario with `--leg-trace-csv=`
— header and data rows both counted at 145 columns (no drift), last 3
columns confirmed as the new fields with sane values (`-1.000000,nan,N/A`
for an unbound leg; `0.000000,0.000000,FULL_EDGE` for a bound one). No true
visual screenshot of the HUD box itself — screenshot automation is
unreliable in this environment; Snyman's own next live flight is the real
confirmation.

---

## Live flight analysis — persistent tether "loop/snag" near TMS posts: not a duplicate-via-point artifact, but its formation correlates with one (2026-08-11)

**Read-only CSV analysis, no code changes.** `live_flight_20260811_2308.csv`
(94,811 rows, full 145-column schema including the Item #6 vote_fraction
columns, commit `9dc15c2`). Investigates a pilot-observed tether loop that
appeared visually stuck near TMS's own post members across two separate
occurrences, per 11 HUD screenshots at named `frame_index` values (see
task's own table). All frame numbers below are `frame_index`, DEFAULT
router only unless stated — `NEW_SOLVER` never carries a non-NaN
`kink_angle_deg` anywhere in this file (checked at the frames below), i.e.
DEFAULT was the sole driving router the entire flight.

**Zeroth finding, load-bearing for everything below: the screenshots'
"MEMBER" field is NOT the via-point's own bound member.** It reads
`live_clearance_member_name` (Stage 8's independent "closest point on the
whole rope" scan), not `member_id` (which member THIS leg's via-point
routes against). Confirmed directly at `frame_index`=26660: `member_id`
(DEFAULT's own, and only, via-point) = `TMS TopFrameCollision`, while
`live_clearance_member_name` = `TMS PostFrontLeftCollision` — the exact
member the screenshot table names. The two only coincide when the closest
point on the rope happens to sit near the same structure the router is
actively routing against, which — see below — is NOT the case for most of
this investigation's own primary window.

### 1-2. Frame windows pulled, member_id/via-points/kink/converged/vote

- **[15265-17413]** (first reported occurrence, "tangled" → "cleaner"):
  `frame_index`=15265 is a genuine (non-duplicate) 2-via-point route,
  anchor→`TMS TopFrameCollision`→`TMS PostFrontRightCollision`→end,
  `converged=false` (matches the screenshot exactly). By 17413 it's
  collapsed to the single `TMS TopFrameCollision` via-point,
  `kink_angle_deg`=143.205516 (matches the screenshot's 143.2 exactly),
  `converged=true`. This window is real via-point-level tangling/settling
  at the via-point itself — unlike the main window below, the CSV's own
  `kink_angle_deg` and the screenshot's reported KINK agree here.
- **[26660-35259]** (the dense persistence window — see finding below):
  every single frame has exactly one via-point, bound to `TMS
  TopFrameCollision`, plus the trailing anchor/end leg (5,482 frames
  checked, 5,482 rows each, no exceptions). `wide_axis_a_vote_fraction`=
  `1.000000` and `wide_axis_selected_side`=`FULL_EDGE` on every single one
  of those rows too — maximally decisive, nowhere near the 0.5 tie zone
  (matches the screenshot's own TIE_PROX=0.500 reading at 30738 exactly:
  `|1.0 - 0.5| = 0.5`). `converged=true` on all 5,482 rows.
- **[30738 ± 200]:** confirms the above — `member_id`=`TMS
  TopFrameCollision`, `wide_axis_a_vote_fraction`=1.0, `wide_axis_selected_
  side`=FULL_EDGE, `live_clearance_member_name` briefly reads `TMS
  TopFrameCollision` itself at exactly 30738 (reverts to
  `PostFrontLeftCollision` at neighboring frames) — this is the one frame
  in the whole window where the screenshot's MEMBER field and the actual
  via-point binding genuinely coincide, which is presumably why Snyman
  captured VOTE/SIDE/TIE_PROX there specifically (those fields are only
  meaningful for the currently-closest member).
- **[35259-37804]:** see the dedicated transition finding (item 4) below.
- **[45039-48461]:** `member_id` distribution is NONE (2,322 rows, direct
  route) / `TMS TopFrameCollision` (1,670) / `TMS PostFrontRightCollision`
  (791) / `TMS PostFrontLeftCollision` (122) — i.e. genuinely mixed,
  actively-routing traffic, not a second multi-thousand-frame freeze (see
  item 5).

**Not available in this CSV, disclosed rather than guessed:**
`correction_local`'s own dominant axis has no CSV column (only
`leg_correction_magnitude` etc., scalar magnitudes) — that data only ever
existed in the `[EASED_PASS_DEBUG]`/`[SAFETY_PASS_DEBUG]` console prints
gated behind `--tether-debug`, which was confirmed NOT active this flight
(per the launch task's own report). Task item 2's "correction_local
dominant axis" column could not be filled in for any window; flagged as a
real gap, not silently skipped.

### 3. Duplicate-via-point check (OPEN ITEM #3) — PRIMARY HYPOTHESIS: NOT CONFIRMED for the persistence window itself, but STRONGLY CORRELATED with the loop's formation

**Inside the [26660-35259] persistence window: zero duplicates, the entire
time.** Exactly 1 via-point-bound row + 1 trailing END row per frame,
5,482/5,482 frames, no exceptions, no `via_point_set_signature` ever
containing a `|`. **This directly contradicts the primary hypothesis as
originally framed** — the loop does NOT persist because of an elevated or
sustained duplicate-via-point count; there is exactly one via-point the
entire time, and it never changes.

**But immediately BEFORE the window opens, a real 4x-duplicate burst — the
exact OPEN ITEM #3 quirk (see the 2026-08-10 entry above, and this file's
own OPEN ITEMS section item 3) — occurs on the relevant post, and the loop
appears to form in its immediate aftermath:**

- `frame_index` 25931-25932: single via-point, `TMS PostFrontLeftCollision`,
  `kink_angle_deg` 133.9°→137.5°.
- `frame_index` 25934-25941 (4 frames, ~140ms): DEFAULT logs **4 identical
  duplicate legs**, all bound to `TMS PostFrontLeftCollision`
  (`via_point_set_signature`=`"TMS PostFrontLeftCollision|TMS
  PostFrontLeftCollision|TMS PostFrontLeftCollision|TMS
  PostFrontLeftCollision"`, `insert_remove_reason`=`NONE` throughout — not
  tagged). `kink_angle_deg` swings violently across these frames: 87.9° →
  102.5° → 163.7° → 165.4° → 122.3°, with `kink_angle_delta_deg` hitting
  61.2 and -43.2 — real, large, single-frame jumps, not noise.
  `converged=true` throughout despite this.
- `frame_index` 25943 (2 frames after the last duplicate row): the
  via-point set **abruptly switches members entirely**, from
  `PostFrontLeftCollision` to `TMS TopFrameCollision` — a different
  physical structure — with a fresh, low kink_angle_deg (12.07°).
- `frame_index` 25948 (5 frames later): this new `TopFrameCollision`
  via-point's own world-space position takes the EXACT coordinate value
  that then stays byte-identical for the next ~10,700 frames (see finding
  below) — `kink_angle_deg` at the via-point itself collapses to near-zero
  (0.32°) and stays low there for the rest of the persistence window
  (checked: min 0.024°, max 179.8°, average 19.6° across the window — the
  via-point's OWN local kink is volatile and mostly small, not a sustained
  180° fold — see the zeroth finding above for why this doesn't contradict
  the screenshot's own 138-162° KINK readings).

**Verdict on item 3, stated plainly: correlation with the loop's FORMATION
is real and well-evidenced (a confirmed 4x-duplicate burst on the visually
relevant post, ~7-17 frames before the frozen via-point and the reported
loop both appear); correlation with the loop's PERSISTENCE is directly
disconfirmed (zero duplicates the entire ~8,600-frame persistence span).**
This reframes rather than confirms the original hypothesis: OPEN ITEM #3's
quirk looks like a plausible TRIGGER for whatever physical rope
configuration became the stuck loop, not its ongoing CAUSE.

### 4. The [35259-37804] transition — what actually happened at "WRAP: INACTIVE"

**The via-point does not merely change at 37804 — it disappears entirely,
and it disappears 1,162 frames EARLIER than the screenshot's own reported
frame.** Pinpointed exactly: `frame_index`=36640 is the LAST frame with a
via-point bound to `TMS TopFrameCollision` (still at the same frozen
coordinate, `(-1.6625, -21.964746, 18.3375)`, unchanged since 25948);
`frame_index`=36642 (the very next logged frame, 2 physics frames later)
already shows `via_point_set_signature`=`EMPTY`, a direct anchor-to-end
route, `member_id`=`NONE`. It STAYS `EMPTY` for the next ~6,264 frames —
5,226 of 5,227 sampled rows in [36642, 44068] are `NONE`; the via-point
does not meaningfully return until `frame_index`≈44068, and when it does,
it is no longer frozen (see item 5).

**Ruled out an internal reset as the trigger:** `reseed_count` is
identical (8062) and `reseed_this_frame=false` on every row spanning the
36636→36647 transition; `rov_position` moves smoothly and continuously
across the same span (no teleport/discontinuity). This is consistent with
an ordinary, continuous geometric exit — the ROV's own straight-line
anchor-to-end path simply stopped intersecting `TMS TopFrameCollision`'s
margined box as the ROV kept moving — not an internal solver event.
`insert_remove_reason` is `NONE` at the transition, same disclosed
non-tagging gap as every other transition checked in this investigation.

**The 1,162-frame gap between the CSV's own transition (36642) and the
screenshot's reported frame (37804) is most plausibly the physically-
simulated rope's own settling lag** — the via-point target disappearing
doesn't teleport `_rope_points` straight; the distance-constraint/
reference-curve solver has to relax the chain toward the new direct route
over subsequent frames, and the pilot's own screenshot presumably was
taken once that relaxation became visually obvious, not the instant the
router's own decision changed. Not independently confirmed (would need a
`kink_angle_deg`/point-trajectory trace through 36642-37804, not attempted
this task — flagged as a natural follow-up if this gap itself becomes
interesting).

### 5. Frame 48461 reappearance — same MECHANISM, different SEVERITY

**Same duplicate-burst-then-appearance pattern recurs, on the other
post.** A run of 4x-duplicate `TMS PostFrontRightCollision` legs starts at
`frame_index`≈47388 and continues past 47408 (`via_point_set_signature`
repeating `"TMS PostFrontRightCollision|..."` ×4, same shape as the
25934-25941 burst above). `kink_angle_delta_deg` at 47406/47408 is 0.90°/
1.69° — real but MUCH smaller than the first occurrence's 61.2°/-43.2°
swings.

**But the aftermath is qualitatively different, not just quieter — this
occurrence does NOT freeze.** Sampled the via-point's own world-space
trajectory from 47410 through 48493 (spanning the reported 48461 frame):
the coordinate is NOT byte-identical anywhere in this range — it moves
continuously, in a damped, decelerating, oscillating pattern (e.g. X drifts
0.804423→0.804431 in tiny steps, Y overshoots and settles back), matching
the screenshot's own `OSC=YES` reading at this frame far more literally
than the first occurrence's frozen span did (see the stale-OSC finding
directly below). **Same trigger signature (duplicate burst on the post),
different outcome (settling oscillation here vs. a hard multi-thousand-
frame freeze at 25948) — the same mechanism recurring on a different
member, evidently with different severity/outcome, not an identical
repeat.**

### 6. Connection to OPEN ITEM #3 and OPEN ITEM #7 — and a genuine bug found in this session's own new OSC field

**OPEN ITEM #3:** see item 3 above — this is now the SECOND live-flight
data point (after the 2026-08-10 entry) tying the confirmed 4x-duplicate
quirk to a real, pilot-visible symptom, and the first to show it
immediately preceding a multi-thousand-frame-persistent artifact rather
than a single-frame jump. Stated at the same confidence level the prior
entry used: **a well-evidenced correlation with the artifact's formation,
not a proven causal mechanism, and not a status change for OPEN ITEM #3
itself.**

**OPEN ITEM #7 (oscillating despite converged=true) — plus a genuine,
reportable limitation in this session's own new `_leg_trace_live_
oscillation_by_member` HUD field.** Checked the OSC flag's own definition
(`converged AND |kink_angle_delta_deg| > 1.0°`) directly against the
persistence window for the `TMS TopFrameCollision` via-point itself: true
on only 126/5,482 frames (2.3%) — NOT the near-constant `OSC=YES` the
screenshots report throughout 26660-35259. The explanation is a real gap:
`_leg_trace_live_oscillation_by_member` (added earlier this session,
commit `9dc15c2`) is a dict keyed by member name that is **never pruned**
— by design, matching every other `_leg_trace_prev_*` dict in this file.
Checked what `TMS PostFrontLeftCollision`'s own LAST recorded oscillation
state was before the window: `frame_index`=25941, `converged=true`,
`kink_angle_delta_deg=-43.161318` — i.e. TRUE, and violently so, at the
exact tail end of the 4x-duplicate burst in item 3 above. Since no
via-point ever rebinds to `PostFrontLeftCollision` again until
`frame_index`=47154 (well past this window), that stale `TRUE` entry is
almost certainly what the HUD's OSC field is showing for the entire
26660-35259 span whenever `live_clearance_member_name` reads
`PostFrontLeftCollision` again — a carried-over reading from ~25941, not a
live signal. **This means the screenshots' own `OSC=YES` readings during
the persistence window most likely do NOT indicate live oscillation is
occurring** — they indicate the member was LAST seen oscillating, at an
arbitrarily earlier point in the flight, which for a closest-member field
that can revisit the same structure many minutes apart is a real,
user-visible correctness gap. **Recommended fix for a future task (not
attempted here, per this task's own read-only scope): key oscillation
staleness to `_log_leg_trace_router`'s own `frame_index` the same way
`_leg_trace_prev_kink_frame_index`/`LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES`
already do for kink history, so a sufficiently old entry reads as `--`
instead of a fossilized `YES`/`NO`.**

### Verdict

**Primary hypothesis (duplicate via-points sustain the loop): disconfirmed
for the persistence window itself — zero duplicates, one static via-point,
the entire ~8,600 frames.** The loop's own visual "stuck" quality is fully
explained instead by the via-point being frozen at an UNRELATED member
(`TopFrameCollision`) while the visually-relevant, unrouted post
(`PostFrontLeftCollision`) receives no via-point-based correction at all
during that span — whatever rope geometry existed near the post when the
router last touched it (during the 4x-duplicate burst, item 3) has nothing
actively pulling it apart, consistent with it staying visually "stuck"
until a large enough geometry change (or the safety-pass's own point/
segment-level hard corrections, invisible to this per-via-point CSV) moves
it. **Secondary, well-evidenced finding: the loop's FORMATION (both
occurrences) is immediately preceded by OPEN ITEM #3's confirmed
4x-duplicate-via-point quirk on the relevant post** — a real correlation,
not proof of causation, consistent with and extending the 2026-08-10
entry's own finding. **Tertiary finding, a genuine bug report rather than
a physics/routing question: the new per-member OSC HUD field this
session added is stale-prone** (never-pruned dict, can report an
oscillation state from many minutes/frames earlier as if live) — this
alone likely explains most of the screenshots' own persistent `OSC=YES`
readings and should not be read as evidence of live oscillation during the
frozen span. No fix attempted for any of the above, per this task's own
explicit read-only/report-only scope.

**Source:** `live_flight_20260811_2308.csv` (94,811 rows), analyzed via
direct column-indexed `awk` extraction against the 145-column Item #6
schema — `frame_index` (col 3), `member_id` (col 11), `via_point_world_*`
(cols 12-14), `kink_angle_deg`/`converged`/`kink_angle_delta_deg` (cols 25,
32, 63), `via_point_set_signature`/`insert_remove_reason` (cols 46-47),
`live_clearance_member_name` (col 67), `reseed_count`/`reseed_this_frame`
(cols 95-96), `wide_axis_a_vote_fraction`/`wide_axis_selected_side` (cols
143, 145). No code changes made this task.

---

## TOOLING — `correction_local` dominant-axis exposed live/CSV, closing the OPEN ITEM #6 CSV-analysis gap (2026-08-12)

**Not a finding — logging what was added, per this task's own instruction.**
Closes the specific gap the live-flight analysis two entries above flagged:
"`correction_local`'s own dominant axis has no CSV column ... Task item 2's
'correction_local dominant axis' column could not be filled in for any
window; flagged as a real gap, not silently skipped" (that data only ever
existed in `[EASED_PASS_DEBUG]`/`[SAFETY_PASS_DEBUG]` console prints gated
behind `--tether-debug`, confirmed not active on that flight). Same
pattern the wide_axis_a_vote_fraction tooling entry above already
established, applied to a second metric.

**tms.gd, additive only, `_find_via_points`/`_first_crossing_in_segment`
untouched:**
- `_ston_correction_dominant_axis(correction_local)` (new static helper,
  next to `_ston_wide_axis_selected_side`) — the SAME metric Stage 21/22's
  own Pass 4 verification computed by hand from grepped console lines for
  flip-rate counting ("dominant axis (x vs z) of `correction_local`"),
  generalized from that entry's x-vs-z (valid only because the one member
  analyzed there has a vertical `thin_axis`) to all 3 axes so it means the
  same thing for any member. Pure function of the vector, calls/reads
  nothing else.
- `_live_correction_dominant_axis_by_member` / `_live_correction_dominant_
  axis_flip_by_member` (Dictionary, keyed by member name) — stashed at the
  SAME 4 live wrap-correction call sites the vote_fraction dicts already
  use (the eased pass and the three `_apply_wrap_safety_pass` loops),
  right after each site already computes its own `correction_local`. Flip
  flag is true when this member's dominant axis differs from the LAST time
  a correction was computed for that same member (`_live_prev_correction_
  dominant_axis_by_member`, a separate tracking dict) — i.e. the exact
  question Pass 4's own manual consecutive-console-line comparison
  answered, now live instead of requiring a `--tether-debug` grep after
  the fact. Always on, not gated by `_leg_trace_logging`, same convention
  as the vote_fraction dicts.
- `_log_leg_trace_router`'s CSV/console row now ALSO logs
  `correction_local_dominant_axis` / `correction_local_dominant_axis_flip`
  (read from the always-on dicts above, not recomputed a third way),
  appended as 2 new trailing CSV columns (147 total, up from 145) — no
  existing column's index shifts.

**hud_telemetry.gd, FLIGHT DATA box:** new `AXIS: %s  FLIP: %s` line,
reading the tms.gd state above, keyed by the same `live_member` the
VOTE/SIDE fields already use. `"N/A"`/`"--"` sentinel when the current
member wasn't touched by any correction pass this frame, same convention
as MEMBER/VOTE/SIDE. `"TRACKER: ACTIVE (NNN cols)"` literal and its own
history comment updated 101 -> 103, following that comment's own existing
(base-header-plus-tail-scalars) counting convention, not the true full
147-column CSV width — see that comment's own disclosed scope.

**Verification:** headless smoke test (plain `--quit`) — clean, 0 script/
parse errors. `--rope-test --rope-test-obstacle --rope-test-obstacle-
target=manifold-topframe --leg-trace-csv=` (15s duration) — header counted
at exactly 147 columns, every one of 460 data rows also counted at exactly
147 (no drift). Real, non-sentinel values populate: rows bound to
`ManifoldStructure TopFrameCollision` (230 of 460) read
`correction_local_dominant_axis=X, correction_local_dominant_axis_flip=
false` throughout this run (a single-obstacle, non-tie-break scenario —
consistent with Stage 22 Step 3b's own finding that flips are rare/absent
outside a constructed near-tie geometry, not a bug); the trailing `NONE`
rows (pinned end leg, never bound to a member) correctly read the `N/A`
sentinel instead of a fabricated axis. No true visual screenshot of the
HUD box itself — same limitation the prior tooling entry disclosed.

---

## FIX — `_leg_trace_live_oscillation_by_member` stale-reading bug (2026-08-12)

**Bug (flagged two entries above):** the per-member `OSC` HUD flag is
never pruned, so a member not revisited by any leg row for a long time
keeps reporting whatever oscillation state it had the LAST time it WAS
visited, arbitrarily many frames ago, as if it were live — confirmed
live-flight: a stale `kink_angle_delta_deg=-43.16` `TRUE` reading from
`frame_index`=25941 was still showing as `OSC=YES` 8,600+ frames later at
`frame_index`=35259, with no via-point rebinding to that member in
between.

**Fix, tms.gd, additive only, `_find_via_points`/`_first_crossing_in_
segment` untouched:** new companion dict `_leg_trace_live_oscillation_
frame_index_by_member`, written alongside the existing oscillation flag
at the same `_log_leg_trace_router` write site, plus a new gated-reader
method `_leg_trace_oscillation_display_for_member(member_id, current_
frame_index)` (next to `_leg_trace_sanitize_member_name_for_header`) that
applies the SAME frame-index-recency gap check `kink_angle_delta_deg`'s
own `_leg_trace_prev_kink_frame_index`/`LEG_TRACE_KINK_DELTA_MAX_GAP_
FRAMES` already use elsewhere in this file (reused verbatim, not a new
threshold) — returns `"YES"`/`"NO"` only when the member was actually
written within the last `LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES` frames,
`""` (stale/unknown) otherwise. The gap check lives at the point of
read, not write, since the write side is always fresh by construction —
it's the ABSENCE of a recent write for whichever member the HUD happens
to be asking about right now that makes an old entry stale, and only the
reader knows which member that is.

**hud_telemetry.gd:** the OSC field now calls `_tms.call("_leg_trace_
oscillation_display_for_member", live_member, Engine.get_physics_
frames())` instead of reading the raw dict directly — the same
`_tms.call(...)` reflection idiom the `_debug_*.gd` scripts already use
elsewhere in this codebase, chosen over duplicating `LEG_TRACE_KINK_
DELTA_MAX_GAP_FRAMES` as a second, independently-maintained constant in
this file (no reflection path from a plain `.get()` reaches a `const`).
`""` reads as `"--"`, same distinct-absence convention every other
sentinel this panel already shows.

**Verification:** headless smoke test (plain `--quit`) — clean, 0 script/
parse errors. `--rope-test --rope-test-obstacle --rope-test-obstacle-
target=manifold-topframe --leg-trace` (8s duration, console tracer
active, which exercises `_update_diagnostics_panel`'s new `_tms.call(...)`
path every frame) — 0 script/runtime errors across the full run (checked
for `SCRIPT ERROR`/`Invalid call`/`Nonexistent function`/`Parser Error`
in the complete console output, none found). No true visual screenshot
of the HUD box itself confirming the `--` transition live — same
disclosed limitation the prior tooling entries carry; Snyman's own next
live flight (which will now cross the old 20-frame-stale threshold
routinely, unlike this short synthetic repro) is the real confirmation.

---

## Live flight FPS-drop diagnosis — 6 FPS / ~140ms DT correlates with tether LENGTH, not the previously-documented stuck-via-point loop; render-mesh scaling confirmed but quantitatively insufficient to fully explain the live magnitude (2026-08-12, READ-ONLY, no code changes)

**Task: diagnose tonight's reported 6 FPS / ~140ms DT, GPU (RTX 3050) already
ruled out by the pilot, so this is a CPU/script cost.** Pilot's own
observation going in: flight felt smoother with shorter/tighter tether.
Pure read-only profiling — no changes to `_find_via_points`/
`_first_crossing_in_segment` or any routing/correction logic; no code
committed this task besides this log entry.

### 1. Does paid-out length increase simulated rope POINT count? No — physics point/iteration count is a fixed constant, independent of length

`ROPE_POINT_COUNT` (`tms.gd:143`) is a hardcoded `const = 27`, chosen by a
2026-07-19 point-count sweep and explicitly NOT tied to span length — same
27 points whether the chain is 10m or 300m. `ROPE_SUBSTEP_COUNT` (8) and
`ROPE_SUBSTEP_CONSTRAINT_ITERATIONS` (2) are likewise fixed constants
(`tms.gd:220,224`), giving a constant `solver_iteration_count` of 16 every
frame. **Confirmed directly against tonight's live CSV, not just the
code:** `solver_iteration_count` reads exactly `16.00` averaged across
every tether-length bucket checked (0-50m / 50-100m / 100-150m / 150m+) —
zero variation. **Hypothesis 1 as literally framed (physics rope-point
count scales with length) is DISCONFIRMED.**

**But a related, distinct mechanism DOES scale with length: the rendered
tube MESH.** `_build_render_points` (`tms.gd:2714`) subdivides each of the
26 physics segments so no single quad exceeds
`TUBE_MAX_RENDER_SEGMENT_METERS` (2.0m, `tms.gd:2706`) — a 2026-07-10 fix
for an Onboard-camera "huge flat wedge" bug, deliberately decoupled from
`ROPE_POINT_COUNT` per that section's own comment. Rough math from the
actual constants: at a 10m chain, average physics-segment length ≈0.38m
(no subdivision needed, ~27 render points); at 100m, ≈3.85m/segment
(2x subdivision, ~53 render points); at 300m, ≈11.5m/segment (6x
subdivision, ~157 render points). `_add_tube_triangles` (`tms.gd:2731`)
rebuilds the ENTIRE tube mesh from scratch every rendered frame (called
from `_update_tether_visual`, which runs in `_process`, not gated behind
any dirty-check), at `tether_tube_sides=8` (`tms.gd:90`) — i.e. 6
`surface_add_vertex` engine calls per quad per side, so total per-frame
vertex-add calls scale from ~1,248 (10m) to ~7,488 (300m), roughly 6x.
This is CPU-side `ImmediateMesh` construction (GDScript calling into the
engine per vertex), NOT GPU draw time — consistent with the pilot's own
GPU-swap test finding no improvement, since that test could never have
touched this cost center. **Hypothesis 1, refined: render-mesh vertex
count (not physics point count) scales with tether length — confirmed by
code, ~6x more per-frame vertex-add calls at 300m vs 10m.**

### 2. Controlled `--rope-test` sweep: real length effect, but small (~8-9%), not obviously "6 FPS"-sized

Three static (non-flying) `--rope-test` scenarios, each 15s, reusing the
existing `physics_dt` CSV column (`tms.gd:4024`, literally `var physics_dt:
float = delta` from the same `_process` call that drives
`_update_tether_visual` — i.e. genuine per-frame wall-clock delta, not a
fixed physics tick) via `--leg-trace --leg-trace-csv=` — no new
instrumentation added, nothing to revert:

| scenario | args | avg length | avg physics_dt | avg FPS |
|---|---|---|---|---|
| short | `--rope-test-offset=10,-2,0 --rope-test-slack=8` | 18.2m | 0.0197s | 50.7 |
| medium | `--rope-test-offset=70,-5,0 --rope-test-slack=30` | 100.2m | 0.0213s | 47.0 |
| long | `--rope-test-offset=140,-8,0 --rope-test-slack=155` | 295.2m | 0.0215s | 46.4 |

A real, monotonic, length-correlated slowdown — but only ~8-9% (50.7 to
46.4 fps) across the full 10m-to-300m range this task asked about, and the
headless `--rope-test` baseline itself (no window compositing, effectively
a dummy rendering driver under `--headless`) is far faster overall than
tonight's live flight regardless of length. **This isolates and confirms
the render-mesh-scaling mechanism from item 1 as real, but it is
quantitatively too small on its own to explain a drop to 6 FPS / 140ms —
see item 3's disclosed confound for why the live flight's own effect looks
much larger than this controlled measurement.**

### 3. Tonight's live_flight_20260812_0120.csv: no stuck-via-point signature present; length and elapsed session time are perfectly confounded, and the live length-vs-FPS trend is real but cannot be cleanly separated from a time-in-session trend from this data alone

**No stuck/frozen via-point anywhere in this file.** Checked for the
`live_flight_20260811_2308.csv` signature (`via_point_set_signature`/
`via_point_world_*` staying byte-identical across a long run of frames):
the longest run of consecutive identical via-point world coordinates in
this entire 5,711-row flight is **3 rows** — nowhere near the ~5,482 to
~10,700-frame freezes documented in the 2026-08-11 entry above. `TMS
PostBackLeftCollision` (837 rows, frames 783-4370) — the member named in
this task — is NOT frozen either: its own via-point coordinate moves
continuously across that whole span as length grows 26m→117m, only 8/837
rows coincidentally matching the very first coordinate. **Hypothesis 2
(stuck-loop-per-frame-cost) is DISCONFIRMED for tonight's flight
specifically** — whatever caused the previously-documented visual loop
does not appear to be active here, so it cannot be tonight's FPS driver.

**Length does correlate with FPS in this flight, strongly:** bucketed
average `physics_dt` (`tms_commanded_tether_length_meters` col 81 vs.
`physics_dt` col 29, 5,711 rows) — 0-50m: 10.8 fps, 50-100m: 10.6 fps,
100-150m: 7.8 fps, 150m+: 7.5 fps. The single worst-observed frame this
flight hits `physics_dt=0.1490` (149.0ms) — matching the pilot's own
"~140ms DT" report almost exactly — at `frame_index` within the 150m+
bucket.

**Disclosed confound, load-bearing:** `tms_commanded_tether_length_meters`
is monotonically non-decreasing across the ENTIRE flight (checked
explicitly: zero >2m decrease events anywhere in 5,711 rows) — this was a
pure payout flight, tether only ever grew, and elapsed session time grew
in lockstep with it (0-70s bucket: avg length 35.3m/10.8fps; 70-140s: avg
114.7m/8.0fps; 140-200s: avg 167.6m/7.5fps). **Length and time-in-session
are perfectly collinear in this single flight — this data cannot
distinguish "longer tether costs more per frame" from "this session got
slower the longer it ran, for a reason unrelated to length."** Ruled out
`solver_iteration_count` and `converged` as that unrelated-to-length
driver (both constant regardless of bucket); `legs_per_frame` (rows per
distinct `frame_index`, a proxy for via-point/router load) was checked and
is NOT monotonic with length (3.39 / 5.93 / 4.11 / 3.00 across the four
buckets) so router/via-point volume does not explain the trend either. No
next candidate (camera controllers, HUD label formatting, terrain
collision, structure_selector's own per-frame polling) was instrumented
this task — flagged as the natural next step, not attempted here per this
task's explicit diagnostic-only scope.

### Verdict

**Both named hypotheses get a real but partial verdict, and the live
flight's full magnitude is NOT yet fully explained by either.**
Rope-point-count-scales-with-length, taken literally (physics/constraint
solve), is **disconfirmed** — that cost is a hardcoded constant,
confirmed both in code and against tonight's own CSV. Stuck-loop-per-
frame-cost is **disconfirmed for tonight specifically** — no frozen
via-point signature exists anywhere in `live_flight_20260812_0120.csv`,
so the previously-documented loop mechanism cannot be driving tonight's
FPS complaint. A **related but distinct** length-scaling mechanism —
the rendered tube MESH (not the physics chain) rebuilding from scratch
every frame with a vertex count that grows with tether length — is
**confirmed real** by direct code reading and by a controlled
`--rope-test` sweep (~8-9% slower at 300m vs. 10m), and is consistent
with the pilot's own GPU-swap test finding no improvement (this is CPU
mesh-construction cost, not GPU draw cost). **But it is quantitatively too
small, on its own, to account for the live flight's much larger
length-correlated drop (10.8 to 7.5 fps, ~30%, vs. the isolated
mechanism's ~8-9%)** — and the live flight's own length effect is
confounded with elapsed session time in a way this single flight's data
cannot resolve. **Recommended prioritization for a future task: the
render-mesh-rebuild cost is a legitimate, real, fixable contributor
(worth addressing regardless), but should not be assumed to be the WHOLE
story — a length-vs-time-decoupled repro (e.g. a long `--rope-test` run at
FIXED length over several minutes, compared against one at fixed SHORT
length over the same duration) is needed before concluding length alone
explains tonight's 6 FPS, since this task's evidence leaves a real,
disclosed gap between the confirmed mechanism's size and the observed
symptom's size.**

**Source:** `live_flight_20260812_0120.csv` (5,711 rows, 147-column
schema, commit `3f19a20`), analyzed via direct column-indexed `awk`
extraction (`physics_dt` col 29, `tms_commanded_tether_length_meters` col
81, `member_id` col 11, `via_point_world_*` cols 12-14, `solver_iteration_
count` col 30, `frame_index` col 3, `elapsed_time_seconds` col 4) — plus 3
fresh controlled `--rope-test --leg-trace --leg-trace-csv=` runs (15s
each, short/medium/long, scratch CSVs not committed). No code changes
made this task; nothing to revert.

---

## Length-vs-time decoupled FPS repro — RESOLVED: the "time-driven" component is bounded session-startup warmup, NOT a per-frame leak; a real, independent, but modest (~13%) length effect confirmed; the live flight's full magnitude still requires active piloting to reproduce (2026-08-12, READ-ONLY, no code changes)

**Follow-up to the entry directly above (commit `109349f`), which flagged a
disclosed gap: the confirmed render-mesh length-scaling mechanism (~8-9%)
was too small to explain the live flight's ~30% length-correlated drop,
and length/elapsed-time were perfectly confounded in that single flight's
data.** This task's job was exactly the recommended next step: decouple
them with two long, FIXED-length `--rope-test` runs. Read-only, no code
changes, no routing/correction logic touched.

### Method

Two static (non-flying, non-payout) `--rope-test` runs, each 200 simulated
seconds (exceeds the ~198s duration of tonight's own live flight),
`--leg-trace --leg-trace-csv=` for the same `physics_dt` ground truth used
throughout this investigation:

- **SHORT, fixed 18.2m:** `--rope-test-offset=10,-2,0 --rope-test-slack=8`
- **LONG, fixed 295.2m:** `--rope-test-offset=140,-8,0 --rope-test-slack=155`

Both confirmed `member_id`=`NONE` on 100% of rows in both files (18,178 +
23,434 rows) — neither scenario ever engages via-point routing/wrap-
correction, so the comparison is a clean "straight chain, length only"
baseline with no router-cost confound.

### 1-2. Early-vs-late comparison inside each run — the smoking gun, and then its retraction

**First pass looked like exactly the "time-driven leak" the task asked to
look for.** SHORT run, 20s buckets: 72.94 fps (t=0-20s) degrading to
53.41-57.16 fps by t=60-100s, settling into a 51.9-53.7 fps plateau for
the remaining ~100s (early `t<30s` avg 73.27 fps vs late `t>170s` avg
52.08 fps — a real 29% drop). The LONG run's own 20s buckets, by contrast,
were flat the entire 200s: 45.60 fps (t=0-20s) to 46.52-47.04 fps
(t=180-200s) — no degradation at all, actually a slight (noise-level) rise.

**This asymmetry (degradation in SHORT, none in LONG) was the first real
finding, and it pointed straight at a confound in the SHORT run's own
setup rather than a length-dependent mechanism** — this was the FIRST
Godot process launched this task, so a classic cold-start explanation
(shader/pipeline compilation, `.godot` import cache, GDScript bytecode
compile, OS file-cache warmup, antivirus first-scan of the brand-new
scratch CSV) was the obvious next thing to rule in or out, rather than
assuming either "short is leak-prone" or "length matters more than
already measured."

**Direct test: re-ran the IDENTICAL short scenario a second time
(`fixed_short_200s_rerun.csv`), now as the THIRD Godot process this task
(after the original short AND the long run had already primed OS/engine
caches). The degradation did not reproduce.** 20s buckets: 53.21 fps
(t=0-20s) to 51.66 fps (t=180-200s) — flat within noise, matching the
FIRST run's own late-window plateau (52.08 fps) from the very first
bucket onward, not ramping down to it. Early-vs-late on the rerun: 52.80
fps vs 51.81 fps (~2% variation, statistically flat) vs. the original
run's 73.27 fps vs 52.08 fps (29% variation). **This is a controlled,
repeatable result: the same fixed-length scenario, run twice, shows a big
early-session ramp exactly once — on the very first process launch — and
never again.**

**Ruled out as the ramp's cause, all checked directly against the CSV:**
`solver_iteration_count` (constant 16.00, no variation, confirms the
physics/constraint-solve angle from the prior entry is closed for this
question too); `reseed_count` (settles to `1` within the first second and
stays there — no growth, no growth-then-plateau shape that would explain
a 60-100s ramp); `physics_dt`-exceeds-`ROPE_MAX_DELTA` stutter-frame rate
(stays under 1% throughout, no spike correlating with the ramp — this is
a broad, sustained per-frame cost increase, not occasional long frames);
router/via-point/leg count (`member_id`=`NONE` throughout, legs-per-frame
flat ~2-2.5, no growth). **The per-row `_leg_trace_csv_file.flush()` call
(`tms.gd:5564`, confirmed to fire on EVERY logged row, not batched/
periodic — a real, separate inefficiency worth flagging regardless) is
ALSO ruled out as the ramp's specific cause**, since it runs identically
in both the original (ramping) and rerun (flat) short runs — if disk-flush
cost scaling with a growing file were the driver, it would have
reproduced on the rerun too, writing an equally-growing fresh file to the
same disk.

**Verdict on item 2's own question ("is this a smoking gun for a
time-driven leak/accumulation cost"): NO.** What looked like one at first
is a one-time, bounded (~60-100s), session-startup warmup cost — not a
per-frame leak that would keep compounding through a longer flight, and
not specific to gameplay/tether code (nothing in the ROV/tether/router
state accumulates or fails to reset between the two identical runs). It
DOES matter for a real pilot's first ~60-100s after launching (`launch.bat`
starts exactly one fresh process per session, same "first-launch" cold
state these tests reproduced), but it plateaus rather than continuing to
degrade for the rest of a flight.

### 3. Length effect, now properly isolated from time/session-startup

Using each run's own STEADY-STATE rate (post-warmup, both scenarios
flat): SHORT settles to ~51.9-52.1 fps (both the original run's `t>170s`
window and the full rerun average agree: 52.08 fps and 51.94 fps), LONG
holds flat at ~45.4 fps overall (`45.41 fps` full-run average, `43.87-
47.04 fps` range across every 20s bucket, no trend). **(51.94 - 45.41) /
51.94 ≈ 12.6% slower at 295m vs. 18m, time-decoupled** — consistent in
direction and rough size with the prior entry's isolated 15s-test finding
(~8-9%), now measured with ~200s of steady-state samples per scenario
instead of 15s, and with the confound-check (member_id=NONE both runs)
this entry adds. **Hypothesis 1 (render-mesh-vertex-count scales with
length) stands, reconfirmed, at roughly the same modest magnitude as
originally measured — not the dominant driver of tonight's 6 FPS on its
own.**

### 4. Subsystem-level pinpointing of the cold-start ramp — not fully isolated, disclosed as a real scope limit

**Not attempted beyond the elimination above.** The four ruled-out
candidates (solver iterations, reseed events, stutter-frame rate, router/
leg count, per-row CSV flush) cover every field this investigation's own
CSV schema already exposes; going further (camera controller init,
`hud_telemetry.gd`'s per-frame string formatting, `structure_selector.gd`'s
per-frame valve/child polling, terrain `HeightMapShape3D` collision setup,
shader pipeline compilation, or genuine OS/antivirus file-cache effects on
the scratch CSV path) would need either the real Godot profiler attached
to a running session (not exercised this task — headless console runs
don't expose it) or new temporary manual timing instrumentation, which
this task's read-only/no-code-changes scope deliberately avoided adding
even on a to-be-reverted basis. **Given the ramp is now confirmed bounded
and non-recurring (item 2) rather than an ongoing gameplay-code leak, this
is flagged as LOW priority** — worth a future task if the first-60-100s
pilot experience specifically becomes the focus, but not the answer to
tonight's original "why is FPS bad throughout a long flight" question.

### Verdict

**Length-driven: CONFIRMED, real, but modest (~13%, 18m to 295m,
time-decoupled) — same order of magnitude as the prior entry's own
estimate, now measured with a much longer, controlled, confound-checked
sweep.** **Time-driven: PARTIALLY CONFIRMED, then re-scoped** — a real
~29% degradation was reproduced once, then shown NOT to reproduce on an
identical rerun, proving it is bounded session-startup warmup (one-time,
~60-100s, present at the start of any fresh flight regardless of tether
length) rather than a per-frame accumulation/leak that would keep
worsening through a long flight. **Neither, alone or combined, explains
tonight's full observed magnitude.** Best steady-state synthetic figures
this investigation has produced: ~52 fps (18m) down to ~45 fps (295m),
plus a bounded ~60-100s warmup dip at session start — nowhere near
tonight's live flight's own ~10.8 fps (short-length window) down to ~7.5
fps (long-length window), let alone its single worst frame at 6.7 fps
(149.0ms). **The gap between these controlled, static, non-piloted
synthetic figures and the live flight's much lower absolute numbers is
itself the most important open finding of this task**: every `--rope-test`
scenario run across both FPS investigations has kept the ROV FROZEN (no
thruster forces, no `RigidBody3D` motion/collision response, no gamepad/
keyboard polling driving movement, no camera-pivot dragging from live
stick input) — an entire category of live-flight-specific cost this
investigation has never yet exercised at all. **Recommended next step:**
a repro that actually FLIES the ROV (or drives `rov_controller.gd`'s
inputs synthetically) for 3+ minutes at both a fixed short and fixed long
tether, since active piloting — not a frozen rope hanging in still water —
is what tonight's flight and every prior FPS-complaint flight actually
were.

**Source:** 3 fresh `--rope-test --leg-trace --leg-trace-csv=` runs this
task (SHORT original, LONG, SHORT rerun — 200s simulated duration each,
scratch CSVs not committed), cross-referenced against the prior entry's
`live_flight_20260812_0120.csv` figures (commit `109349f`) and `tms.gd`
(commit `3f19a20`, `_leg_trace_csv_file.flush()` call site at line 5564
read directly, not modified). No code changes made this task; nothing to
revert.

---

## TOOLING — per-subsystem perf-trace instrumentation for the next live flight, plus a real caveat found while sanity-checking it (2026-08-12)

**Not a finding — logging what was added, per this task's own
instruction.** Directly enables the prior entry's own recommended next
step (a repro that actually flies the ROV) to be analyzed the same way
every prior CSV in this investigation was, instead of needing a new,
separate synthetic harness: the next LIVE flight will carry real
per-subsystem timing for the 5 categories the entirely-frozen `--rope-test`
scenarios (both FPS entries above) structurally could never exercise —
thruster force application, camera drag, gamepad-driven movement, and
real terrain/structure proximity as the ROV actually moves.

**Gate: reused `--tether-debug`, per this task's own stated preference.**
Every new timer follows the exact per-script `_tether_debug_logging` var +
`"--tether-debug" in OS.get_cmdline_user_args()` convention already
established in `rov_controller.gd`/`tms.gd` — added fresh to
`onboard_camera_controller.gd`, `remote_camera_controller.gd`, and
`hud_telemetry.gd`, which didn't have it before. `_find_via_points`/
`_first_crossing_in_segment` untouched; nothing here changes what force,
camera transform, HUD text, or mesh gets computed — only wraps
`Time.get_ticks_usec()` before/after each existing call, storing the
delta (microseconds) into either `RovState.perf_*` (for the 4 subsystems
living in other scripts, same "shared singleton, no direct cross-script
reference" reasoning as `wrap_detour_length_meters`) or a local `tms.gd`
var (for the 2 subsystems `tms.gd` already owns directly). The `t0`
capture itself is conditional (`0` when the flag is off), so this is a
true zero-cost no-op outside deliberate debugging, not just an unstored
measurement.

**The 6 candidates, what each actually measures, and where:**
- `perf_thruster_force_usec` — `rov_controller.gd`'s
  `_apply_manual_and_auto_forces/_apply_water_current/
  _apply_negative_buoyancy/_apply_upright_correction` block in
  `_physics_process`. Only measured while undocked (matches the existing
  `if not RovState.docked:` gate) — reads `-1.0` for the ENTIRE duration
  of every `--rope-test` scenario, since that harness never undocks the
  ROV; this is the one candidate this task's own verification run could
  not produce a real non-sentinel value for, disclosed rather than
  silently left unverified.
- `perf_camera_update_usec` — `onboard_camera_controller.gd` AND
  `remote_camera_controller.gd`'s own `_process`, sharing one field
  (last-writer-wins; only one camera is ever the active view, and the
  inactive one's own cost is already near-zero, so this is an accepted
  diagnostic approximation, not a precision guarantee).
- `perf_hud_update_usec` — `hud_telemetry.gd`'s entire `_process`
  (every label/text assignment plus all 4 `_update_*` calls, matching
  this task's own "HUD label/string formatting" granularity, not each
  piece separately).
- `perf_terrain_collision_usec` — `rov_controller.gd`'s
  `_measure_altitude()` (the `intersect_ray` call inside
  `_update_rov_state`) — the one script-side terrain/structure collision
  QUERY in this codebase; GDScript has no per-call visibility into the
  physics server's own internal contact resolution, so this is the
  closest available proxy for that candidate, not literal coverage of
  every collision cost.
- `perf_tether_mesh_rebuild_usec` — `tms.gd`'s `_update_tether_visual`,
  the `_tether_mesh.clear_surfaces()`...`surface_end()` block wrapping
  `_add_tube_triangles`. This is the length-scaling render-mesh-rebuild
  cost identified (READ-ONLY, code-reading + estimated vertex-add counts)
  in the entry two above this one — now timed directly.
  `tms.gd` local var, no `RovState` hop.
- `perf_csv_flush_usec` — `tms.gd`'s `_leg_trace_csv_file.flush()` call,
  the per-row-flush anti-pattern flagged (READ-ONLY) in that same entry.
  **Necessarily reports the PREVIOUS row's flush duration, not the
  current row's** — the value has to be baked into `store_line`'s own
  argument list before the flush it's timing happens, so there is no way
  to time and log a single flush() within the same row it belongs to.
  Disclosed explicitly at both the declaring var and the read site since
  this is easy to misread as same-row otherwise. `tms.gd` local var.

**CSV integration:** all 6 appended as new trailing columns (153 total,
up from 147) via the same append-only, never-shift-an-existing-index
discipline every prior column addition in this file has used — `-1.0`
sentinel (not a real microsecond count) whenever `--tether-debug` was
inactive for a given row, same convention as `wrap_detour_length_meters`.

**Verification:** headless smoke test (plain `--quit`) — clean, 0 script/
parse errors. Format-string/argument-count parity checked explicitly
(both sides: 117), not just assumed, since a single miscount in a
120-argument `%`-format call fails silently wrong rather than erroring.
Two `--rope-test` runs (15s each, `--leg-trace --leg-trace-csv=`, one
with `--tether-debug` one without): header counted at exactly 153
columns both times; WITHOUT `--tether-debug`, all 6 new columns read
`-1.000` on every one of 2,156 rows (gate confirmed OFF); WITH it, 5 of
6 columns (all but `perf_thruster_force_usec` — docked, see above) show
real, distinct, plausible per-frame values (e.g. `perf_hud_update_usec`
~400-475us, `perf_tether_mesh_rebuild_usec` ~150-160us,
`perf_csv_flush_usec` ~5-8us at this file's current small size).

**A real caveat found while sanity-checking overhead, not something this
task introduced or should silently pass over:** comparing the same
15s scenario with vs. without `--tether-debug` showed physics_dt roughly
DOUBLING (71.15 fps -> 36.40 fps) — looked at first like this task's own
new timers were expensive. They are not: re-ran the comparison at a
second, obstacle-distant offset and inspected the actual console output
volume both times. **The dominant cost is a PRE-EXISTING, entirely
unrelated `--tether-debug` console print, `[CROSSING_DEBUG]`, firing
250-465 TIMES PER FRAME regardless of tether length or obstacle
proximity** (272,688 lines over 1,104 frames near TMS; 348,194 lines over
748 frames far from any obstacle) — orders of magnitude more print
volume than this task's handful of `Time.get_ticks_usec()` calls could
plausibly cause. **Practical implication for Snyman's next flight:** the
6 new `perf_*` columns' own VALUES are real, meaningful per-subsystem
timings and safe to trust: but the OVERALL fps/physics_dt logged during
that same `--tether-debug` flight will be artificially crushed by this
pre-existing print flood, not representative of a normal (non-debug)
flight's real performance — don't read that flight's own aggregate FPS
figure as "how bad the length/render-mesh/warmup effects documented
above actually are in a real flight," only the per-subsystem `perf_*`
breakdown should be trusted for that question. **Not fixed here** —
`[CROSSING_DEBUG]`'s own call site was not identified or touched this
task (out of scope, and plausibly adjacent to `_find_via_points`/
`_first_crossing_in_segment`, which this task's standing rules
explicitly forbid touching regardless) — flagged as a real, disclosed,
pre-existing performance issue worth its own future task, independent of
and unrelated to this task's own instrumentation.

**Source:** `rov_state.gd`, `rov_controller.gd`,
`onboard_camera_controller.gd`, `remote_camera_controller.gd`,
`hud_telemetry.gd`, `tms.gd` (all edited this task, commit `5347662` was
the prior state). No routing/correction/rendering BEHAVIOR changed —
every edit is a `Time.get_ticks_usec()` bookend and a value store around
an existing, unmodified call.

---

## Live flight analysis — third occurrence of the TMS post loop/snag: NO duplicate-via-point burst this time (breaks the 2-for-2 pattern), oscillation flag now CONFIRMED REAL (not stale) at 81-83% true, correction_local_dominant_axis locks to X and never flips (2026-08-12, READ-ONLY, no code changes)

**Read-only CSV analysis, no code changes.** `live_flight_20260812_0217.csv`
(42,695 rows, full 153-column schema including this session's own new
`perf_*` columns — all `-1.0` throughout since this flight ran without
`--tether-debug`, expected/disclosed, not relevant to this task).
Same visual signature as the two occurrences in
`live_flight_20260811_2308.csv` (2026-08-11 entry above): a tether
loop/snag visually reported against **TMS PostBackLeftCollision**,
persisting across pilot screenshots at `frame_index`=17229 (tether=13.2m,
reported "clean"), 18681 (tether=42.9m, loop first visible), and 21619
(tether=54.3m, loop persists). DEFAULT is again the sole driving router
(`NEW_SOLVER` carries zero non-NaN `kink_angle_deg` anywhere checked) —
same convention as every entry above. This flight has the fixed OSC field
(commit `3f19a20`) and `correction_local_dominant_axis`/`_flip` (commit
`ca850c2`, cols 146-147) live for the first time in this investigation.

### Zeroth finding (carried forward): screenshot MEMBER is `live_clearance_member_name`, not `member_id`, confirmed again

Same distinction the 2026-08-11 entry established. Checked directly:
`live_clearance_member_name` reads `TMS PostBackLeftCollision`
continuously across the ENTIRE `[15000-25000]` window (zero transitions
away from it, checked explicitly). The router's own bound via-point
(`member_id`) is **never** `TMS PostBackLeftCollision` anywhere in
`[15000-25000]` — it is **exclusively** `TMS TopFrameCollision` (or
`NONE` for the trailing anchor-end leg), 5,164 DEFAULT rows checked, zero
exceptions. The visually-reported post and the actually-routing via-point
are, once again, two different structural members.

### 1-2. Frame windows pulled — member_id/via-points/kink/converged/OSC/axis

Three distinct phases inside `[15000-25000]`, none of them a clean single
freeze from the start (unlike the 2026-08-11 entry's abrupt
duplicate-burst-then-instant-freeze):

- **PRE-JUMP `[15000-16846]`** (1,846 frames, ~26s): via-point world
  coordinate held **byte-identical** at `(-1.6625, -22.011015, 21.6625)`
  the entire span — but `kink_angle_deg` still drifts substantially
  (~1° to ~134°) purely from the ROV's own live movement changing the
  outgoing leg's direction, since kink is measured between the incoming
  and outgoing legs at a via-point, not a property of the via-point's own
  static position. `converged=true` throughout, oscillation flag true
  only 11/1,232 rows (0.9%) — genuinely calm.
- **TRANSITION `[16847-18173]`** (1,327 frames, ~19s): at `frame_index`=
  16847 the coordinate jumps ~0.48m in Y in a single logged step
  (`-22.011015` → `-21.533714`), with a real, large single-frame
  `kink_angle_delta_deg`=+34.4 to match — then wobbles through a
  ~0.54m-wide Y band (`-22.0110` to `-21.4677` across the full
  `[15000-25000]` span) with `kink_angle_deg` swinging violently
  (105-179°) for the next ~1,300 frames. **This is the only window with
  any `converged=false` rows** — all 108 of them, 0 in either the
  pre-jump or locked phases.
- **LOCKED `[18174-22814]`** (through the end of the file, 3,122 rows
  checked): coordinate settles to `(-1.6625, -21.637499, 21.6625)` at
  `frame_index`=18174 and **stays there, byte-identical, through the very
  last logged row (22814, t=382.89s)** — the flight ends with the loop
  still fully present, never resolving. `kink_angle_deg` continues
  swinging wildly here too (checked at the file's last 5 rows:
  143.9°→145.5°→169.8°→160.8°→169.5°) despite the position itself being
  frozen — see item 4 below.

**Exact readings at the pilot's own 3 cited frames** (confirming the
frame-index alignment against the screenshots is precise — the CSV's own
`tms_commanded_tether_length_meters` matches the screenshot's reported
tether length exactly at all 3): `frame_index`=17229 — `via_y`=
-21.636017 (already essentially at its final locked value, 8 frames of
drift from the eventual -21.637499), kink=99.5°, `converged=true`,
`axis=X`, `flip=false`. 18681 — `via_y`=-21.637499 (exactly the final
locked value), kink=123.5°, `converged=true`, `axis=X`, `flip=false`.
21619 — `via_y`=-21.637499, kink=161.4°, `converged=true`, `axis=X`,
`flip=false`. **The "clean" screenshot at 17229 is taken while the
via-point is already essentially in its final loop-forming position with
a 99.5° kink** — consistent with the 2026-08-11 entry's own zeroth
finding that `kink_angle_deg` doesn't map simply to a pilot's own visual
"clean vs. tangled" read; presumably "clean" reflects Snyman's own
overall visual impression, not this specific metric.

### 3. Duplicate-via-point burst check — NEGATIVE this time, breaking the 2-for-2 pattern

**No duplicate via-point burst anywhere near this loop's formation.**
Checked `via_point_set_signature` for any `|`-joined duplicate across the
full `[14500-19000]` window (bracketing both the 16847 jump and the 18174
lock with wide margin): **zero rows contain a duplicate signature.**
Confirmed independently via `member_id`: it is `TMS TopFrameCollision`/
`NONE` only, the entire `[15000-25000]` span — there was never a
multi-via-point route (which is what the OPEN ITEM #3 quirk actually is,
a spurious 4x-repeat of the SAME via-point within one multi-via-point
set) active anywhere near this occurrence at all, let alone a burst right
before formation.

**The OPEN ITEM #3 quirk DOES occur elsewhere in this same flight** — a
genuine 4x-duplicate `via_point_set_signature` (`"TMS
PostBackLeftCollision|TMS PostBackLeftCollision|TMS
PostBackLeftCollision|TMS PostBackLeftCollision"`) confirmed at
`frame_index`=1950 (t≈32s) — but that is ~13,000-15,000 frames and
~250+ seconds before this window, nowhere near this loop's formation.
**Verdict on item 3: the pattern the 2026-08-11 entry found twice (a
confirmed duplicate-via-point burst immediately preceding loop formation)
does NOT replicate a third time.** This is a real negative finding, not a
gap in coverage — the check was run at the same rigor as the 2026-08-11
entry and came back clean. OPEN ITEM #3's quirk remains real and
reproducible in this codebase (confirmed again, a third flight, a third
occurrence), but this specific loop's formation is evidently NOT always
preceded by it — the correlation reported 2026-08-11 was accurately
described as "well-evidenced, not proof of causation," and this occurrence
is the disconfirming data point that claim already anticipated.

### 4. NEW — the (now-fixed) oscillation flag and correction_local_dominant_axis, unavailable to last night's analysis

**The oscillation flag is REAL, not stale, and reads TRUE the large
majority of the time during the locked persistence window** — directly
answering this task's own central question. Computed the flag exactly as
`_leg_trace_oscillation_display_for_member` does (`converged AND
|kink_angle_delta_deg| > 1.0`, gated by the same
`LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES`=20 recency check that function
uses) directly against `TMS TopFrameCollision`'s own rows, since that is
the member actually being routed against and therefore the only one with
a live, non-stale reading available in this window:

| phase | frames | OSC=true rate |
|---|---|---|
| PRE-JUMP `[15000-16846]` | 1,232 | 11 (0.9%) |
| TRANSITION `[16847-18173]` | 810 | 102 (12.6%) |
| LOCKED `[18174-22000]` | 2,578 | 2,097 (**81.3%**) |
| LOCKED `[18174-25000]`(=file end) | 3,122 | 2,608 (**83.5%**) |

**This is the opposite conclusion from the 2026-08-11 entry's own
finding, and that is the correct, expected outcome given what each
entry actually measured — not a contradiction.** That entry found the
screenshots' `OSC=YES` readings were "most likely" stale (a member last
touched ~25941, still reporting `YES` 8,600+ frames later at 35259 with
no re-binding in between) — a conclusion about `PostBackLeftCollision`'s
OWN stale dict entry, using the pre-fix, never-pruned mechanism. Applying
the SAME staleness logic here: `TMS PostBackLeftCollision` was itself
last actually touched by the router at `frame_index`=18077 (793 total
rows across the whole file, last one at 18077, 86.3% of them with
`kink_angle_deg=nan` — a real, disclosed, unexplained pattern for this
member specifically, not investigated further this task). By
`frame_index`=18681 (604 frames later) and 21619 (3,542 frames later),
both far past the 20-frame recency gate, **the FIXED HUD would now
correctly show `--` for PostBackLeftCollision's own OSC field at both
cited screenshot frames** — not a fossilized `YES`. This is a genuinely
different, disclosed nuance the fix introduces: the member the pilot is
actually looking at (via `live_clearance_member_name`) now correctly
reports "no data" instead of a wrong-but-present answer, while the member
ACTUALLY driving the visible loop (`TopFrameCollision`) is, per the table
above, very much genuinely oscillating — just not the one whose name the
HUD is showing. Not a bug in the fix (which does exactly what it was
built to do), but a real information-value gap worth flagging: the
now-correct OSC field goes silent on precisely the post the pilot is
watching, right as the actually-relevant oscillation is happening one
via-point over.

**`correction_local_dominant_axis` locks to a single axis and never
flips, for the entire locked persistence window.** `axis=X` on 3,122/
3,122 rows (100.0%) in `[18174-25000]`; `correction_local_dominant_axis_
flip`=`false` on 3,122/3,122 rows (0.0% flip rate) — confirmed
independently at all 3 of the pilot's own cited frames (17229/18681/
21619) individually, all reading `axis=X, flip=false`. `wide_axis_a_
vote_fraction`/`wide_axis_selected_side` are populated (not NaN) for this
member and read a single constant value the entire locked window —
`0.000000`/`FULL_EDGE` — maximally decisive on the opposite extreme from
the 2026-08-11 entry's own `1.000000`/`FULL_EDGE` reading, same "nowhere
near the 0.5 tie zone" conclusion either way.

### 5. Comparison to last night's two occurrences

| | 2026-08-11 #1 (25948-36642) | 2026-08-11 #2 (48461) | 2026-08-12 (this entry, 18174-22814+) |
|---|---|---|---|
| Bound member (`member_id`) | `TMS TopFrameCollision` | `TMS PostFrontRightCollision` | `TMS TopFrameCollision` |
| Screenshot-reported member | `TMS PostFrontLeftCollision` | (n/a, not disclosed) | `TMS PostBackLeftCollision` |
| Duplicate-via-point burst immediately before formation | YES (confirmed) | YES (confirmed, smaller) | **NO (confirmed absent)** |
| Formation mechanism | abrupt single-frame jump to a fixed coordinate | abrupt, did not fully freeze | **jump (16847) then ~1,300-frame wobble before locking (18174)** — two-stage, not one abrupt step |
| Outcome | hard freeze, ~10,700 frames, never resolved within that file | settling oscillation, did NOT freeze | hard freeze, ~4,640+ frames through file end, never resolved |
| Oscillation flag during persistence | not directly measurable (pre-fix, stale-prone) | not directly measurable | **83.5% true — real, confirmed, not stale** |

**Same post family (TMS), same general shape (a via-point locks onto
ONE structural member while the pilot's own closest-point reading tracks
a DIFFERENT, visually adjacent member) — but the formation mechanism and
duplicate-burst precondition are NOT consistent across all three
occurrences.** Two of three showed a preceding duplicate-burst; this one
did not. This further weakens (without fully retiring) the OPEN ITEM #3
correlation first flagged 2026-08-10 and extended 2026-08-11 — it remains
a real, reproducible quirk in this codebase, and a plausible contributor
when it does co-occur, but it is now confirmed NOT to be a necessary
precondition for this loop artifact to form.

### Verdict

**Zeroth/screenshot-member finding: reconfirmed a third time.**
**Duplicate-via-point-burst precondition: DISCONFIRMED for this
occurrence** — the 2-for-2 pattern from 2026-08-11 does not extend to a
third data point; OPEN ITEM #3's quirk is real (confirmed again,
elsewhere in this same flight) but not necessary for this artifact.
**Oscillation flag: CONFIRMED REAL, not the stale artifact 2026-08-11
had to infer around** — 81-83% true during the persistence window, using
the actually-fixed, recency-gated logic, directly answering this task's
own central question with real data for the first time. **A genuine,
disclosed side effect of the fix**: the specific member the pilot's own
HUD names (`PostBackLeftCollision`) now correctly goes silent (`--`)
instead of showing a wrong-but-present reading, right as the real
oscillation is happening on the adjacent via-point actually driving the
route. **correction_local_dominant_axis: locks to X, zero flips, entire
persistence window** — a clean, decisive, non-oscillating signal on this
specific metric, i.e. whatever is driving the visible kink-angle
oscillation is NOT a left-right/tie-break flip-flop at the correction
level; the correction force consistently pulls along the same axis while
the ANGLE that axis makes with the moving rope still swings wildly frame
to frame. No fix attempted for any of the above, per this task's explicit
read-only/report-only scope.

**Source:** `live_flight_20260812_0217.csv` (42,695 rows, 153-column
schema, commit `4caeeb6`), analyzed via direct column-indexed `awk`
extraction — `frame_index` (col 3), `elapsed_time_seconds` (col 4),
`member_id` (col 11), `via_point_world_*` (cols 12-14), `kink_angle_deg`/
`kink_angle_delta_deg`/`converged` (cols 25, 63, 32),
`via_point_set_signature` (col 46), `live_clearance_member_name` (col
67), `tms_commanded_tether_length_meters` (col 81), `reseed_count`/
`reseed_this_frame` (cols 95-96), `wide_axis_a_vote_fraction`/
`wide_axis_selected_side` (cols 143, 145), `correction_local_dominant_
axis`/`_flip` (cols 146-147). Cross-referenced against the 2026-08-11
entry above for terminology and the comparison table in item 5. No code
changes made this task.

---

## TRANSITION window `[16847-18173]` deep dive: the ~0.48m jump and the 108 non-converged rows are two SEPARATE events ~1,011 frames apart, not one — jump is itself `converged=true`, non-convergence tracks near-degenerate kink angle instead (2026-08-17, READ-ONLY, no code changes)

**Read-only CSV analysis, no code changes.** Frame-by-frame (not aggregated)
re-examination of `live_flight_20260812_0217.csv`'s own TRANSITION window
`[16847-18173]`, first characterized in aggregate by the entry immediately
above. That entry established the window's bounds and headline stats
(1,327 frames, the jump, the 108 non-converged rows, the wobble band); this
task pulls every row on the driving leg (`DEFAULT_0_ANCHOR_to_TMS
TopFrameCollision` — `NEW_SOLVER` again carries no real via-point here,
`member_id=NONE` throughout, same convention as every prior entry)
individually rather than as window-level summary statistics.

### 0. Correcting this task's own assigned premise: the `[16847-18173]` frame range is NOT an OPEN ITEM #8 artifact

**This task was assigned on the premise that OPEN ITEM #8's pooled
analysis had already flagged `[16847-18173]` as a candidate causal window
from different flight files. That premise is factually wrong, checked
directly against both source sections.** OPEN ITEM #8's two log entries
(2026-08-10, "candidate OPEN ITEM #8"; 2026-08-11, "pooled 3-file
verdict") name exactly these frame windows, all from three OTHER files
(`live_flight_20260809_2106.csv`, `live_flight_20260810_0103.csv`,
`live_flight_20260810_1810.csv`): `8556-8572` (the origin event),
`17338-17343`, `4322-4349`, `4378-4447`, `5178-5223`, `5264-5306`, plus
single-frame blips at `8315`, `8619`, `8652`. **None of these is
`16847-18173`, and none is remotely close to it.** `[16847-18173]` instead
comes from the entry immediately above THIS one in the log — the
2026-08-12 "third TMS post loop" entry — analyzing the SAME file this task
was given (`live_flight_20260812_0217.csv`), under a different
investigation thread (OPEN ITEM #3's duplicate-via-point-burst check, not
OPEN ITEM #8). It is not "the same frame range recurring by coincidence
across files" (per the task's own alternative framing) either — there is
no coincidence to explain, because the number was never independently
observed in a different file at all. **Stated plainly: this window has no
demonstrated relationship to OPEN ITEM #8 beyond both being about solver
`converged` values; item 4 below compares the two candidate mechanisms on
their merits anyway, since the task also asked for that comparison
regardless of how the window was originally flagged.**

### 1-2. The jump: exact frame, and what the ROV was doing

**The jump lands cleanly between two consecutively-logged frames,
`frame_index` 16846 → 16847** (`elapsed_time_seconds` 283.361 → 283.384,
one `physics_dt`=0.024242 apart, no dropped/skipped frames). Both
`via_point_world_y` (`-22.011015` → `-21.533714`, Δ=+0.477301) and
`via_point_local_y` (`2.988985` → `3.466286`, Δ=+0.477301, identical to
6 decimal places) jump by the same amount in the same step, confirming
this is a discontinuity in the via-point's own projected position on the
`TMS TopFrameCollision` surface, not a reference-frame artifact of ROV
motion. `via_point_set_signature` is unchanged (`TMS TopFrameCollision`,
same as every row for 1,846 frames before and 1,327+ after),
`reseed_count` is unchanged (5444, `reseed_this_frame=false`), and
`insert_remove_reason=NONE` — **this is not an insert/remove/reseed
event, just the same via-point's placement snapping.** `tunneling_risk_
ratio` jumps ~20x in the same step (0.0284 → 0.5931) and
`segment_residual_error_meters` moves toward zero (-0.4716 → -0.2563) —
both consistent with a correction that took an unusually large single-step
displacement right at this frame.

**The ROV itself is essentially motionless at the jump.** `rov_position`
moves from `(-3.965714, -16.731974, 21.339607)` to `(-3.965900,
-16.731163, 21.339670)` — a position delta of ~0.00084m (under 1mm) —
while `rov_velocity_magnitude` reads `0.064825` then `0.034401` (both
under 0.07 m/s, in line with the ~0.02-0.09 m/s baseline of the preceding
10 frames, no spike). **The ROV is not flying, lunging, or making any
motion that could geometrically explain a 0.48m via-point relocation —
whatever triggers the jump is internal to the solver/routing geometry,
not a visible consequence of pilot input at this instant.**
`leg_correction_magnitude` DOES spike at the jump frame — `0.006386`
(16846) → `0.133449` (16847), ~21x — matching the `tunneling_risk_ratio`
jump and consistent with OPEN ITEM #8's own origin-event signature
(`leg_correction_magnitude` spiking on the closest-approach row there
too, though 150x rather than 21x). `converged=true` at frame 16847 itself
and for the ~1,300 frames after it up to the point non-convergence begins
below — **the jump frame is not one of the 108 non-converged rows.**
`correction_local_dominant_axis=X`, `flip=false` at 16846, 16847, and
(checked separately, item 4 below) every row in the entire TRANSITION
window — no flip anywhere near the jump.

### 3. The 108 non-converged rows do NOT cluster at the jump — they start 1,011 frames later and end 121 frames before the window closes

**Checked directly, frame by frame: zero non-converged rows exist in the
first 1,011 frames after the jump.** The first non-converged row is
`frame_index`=17858 (not 16847-16850 or anywhere near it), and the last
is 18052 — 121 frames before the TRANSITION window's own close at 18173
where the LOCKED phase begins. All 108 rows fall into 4 contiguous runs
(gap-of-≤5-frames rule): `[17858-17866]` (6), `[17878-17922]` (30),
`[17937-18031]` (69), `[18044-18052]` (6) — 96.3% of them (104/108) inside
the middle two runs. **This directly contradicts a simple "the jump
causes non-convergence" reading of the aggregate window-level stats in
the entry above — the 108 rows are a separate, later, temporally distinct
episode, not spillover from the jump itself.**

### 4. What actually predicts non-convergence in this window: near-degenerate `kink_angle_deg`, not the jump or via-point-set volatility

**A strong, clean correlate, checked directly across all 810 TRANSITION
rows: `kink_angle_deg < 35°` predicts non-convergence at 86.5% (96/111),
while `kink_angle_deg >= 35°` predicts it at only 1.7% (12/699).**
`converged=false` rows read kink 3.64°-79.75° (mean 12.33°); `converged=
true` rows read 4.40°-168.33° (mean 100.34°) — heavy separation, not
perfect (15 converged rows do sit under 35°, and 12 non-converged rows
sit at 37-80°, so it is not a hard threshold), but far tighter than any
correlate OPEN ITEM #8's own pooled analysis found for its own candidate
mechanisms (via-point-set volatility: only 1/5 non-convergent episodes
there showed any signature change; duration: inversely related to rate,
opposite the expected direction).

Walking the actual frames (`[17840-17950]`, full detail pulled) shows the
mechanism directly: `kink_angle_deg` descends smoothly from ~99° (17841)
through the low-30s (17878-17880, where the first sustained non-
convergence run starts) down to a near-degenerate ~4.3-5.2° trough
(17886-17936) while `rov_velocity_magnitude` is actively swinging
0.08-1.04 m/s the entire time — **this is the ROV being actively flown**,
sweeping the outgoing tether leg's direction through the via-point until
it goes nearly colinear with the incoming leg (a classically ill-
conditioned geometry for a kink/angle-based solver constraint). Then, from
`frame_index`≈17937, `rov_velocity_magnitude` drops to **exactly
0.000000** for 61 of the next 69 rows (~1.15s, ROV fully stopped/holding)
while `via_point_world_y` is simultaneously frozen bit-exact at
`-21.551397` — **yet `converged=false` persists the entire zero-velocity
stretch**, with `leg_correction_magnitude` just exponentially decaying
toward zero (0.0029 → 0.0001) rather than snapping to `true`. Non-
convergence here is not being driven by continued external change at
all — it is the solver slowly relaxing out of the near-degenerate
configuration the earlier ROV movement put it in, frame by frame, even
after both the ROV and the via-point itself have gone completely static.
`converged` only returns to `true` once `kink_angle_deg` climbs back out
of the sub-35° band (run 3 ends at 18031 as kink and velocity both rise
again; run 4, `[18044-18052]`, is a brief re-entry into the 62-80° range
on the way back up, likely a residual settling wobble rather than a fresh
degenerate approach).

`correction_local_dominant_axis` stays locked at `X` with **zero flips
across all 848 leg-rows in the full TRANSITION window** (`[16820-18200]`
scan) — extending the entry-above's LOCKED-phase-only finding backward
through the whole transition. Whatever drives the non-convergence and the
wild kink-angle swings, it is not a left/right correction-axis tie-break
flapping.

### 5. Comparison to OPEN ITEM #8's own documented pattern, and the causal-direction verdict

**On the merits (independent of the frame-number mixup in item 0):** OPEN
ITEM #8's pooled mechanism is penetration-episode-based
(`penetration_depth_meters` going negative against `ManifoldStructure
PostBackRightCollision`, a completely different structure and member
family than this window's `TMS TopFrameCollision`) with two specific
proposed drivers — via-point-set volatility and episode duration — both
of which its own 2026-08-11 pooled verdict found weakened, not confirmed,
at n=11 episodes. This window never shows negative `penetration_depth_
meters` at all in the checked range (not re-verified numerically this
task, out of the assigned scope, but no `boundary_classification`
other than `FLOATING` was observed in any spot-checked row) and its own
`via_point_set_signature` is completely static through both the jump and
the entire non-convergence cluster — **on that specific point the two
windows agree: via-point-set volatility is absent in a real non-
convergent episode, in both cases, reinforcing (not just failing to
contradict) OPEN ITEM #8's own negative finding on that hypothesis.**
But this window's own actual correlate — near-degenerate `kink_angle_deg`
driven by live ROV movement — is a variable OPEN ITEM #8's pooled analysis
never measured or proposed at all. **These are two distinct, non-
overlapping candidate mechanisms that happen to both produce solver
`converged=false` rows; nothing in this window's data extends, confirms,
or was predicted by OPEN ITEM #8's own documented pattern.**

**Causal direction, stated plainly per the task's own instruction: neither
"non-convergence causes the jump" nor "the jump causes the non-
convergence" is supported — they are temporally and mechanistically
separate events that happen to share one 1,327-frame window.**
Non-convergence cannot cause the jump: the jump comes first (frame
16847) and is itself `converged=true`, ruling out reverse causation
outright. The jump does not directly cause the later non-convergence
either: 1,011 frames (~24s) of clean `converged=true` separate them, and
what immediately precedes each of the 4 non-converged runs is a
kink-angle descent into near-degenerate territory driven by the ROV's own
independent movement, not a further via-point coordinate discontinuity —
no second jump-like event appears anywhere near frame 17858 in the
`via_point_world_y` trace (item 1-2 above; the descent there is smooth,
frame-to-frame deltas under 0.02m throughout). The most accurate
description is an **indirect, enabling relationship**: the jump switches
the via-point out of its 1,846-frame-static pre-jump placement into the
new, unstable ~0.54m wobble-band regime documented by the entry above;
non-convergence only shows up much later, when the ROV's own flight
motion happens to sweep the geometry through that regime's near-degenerate
kink-angle extreme. Remove either factor (no jump → no wobble regime to
enter; no near-degenerate kink excursion → no observed non-convergence
even inside the wobble regime, as the ~1,000 clean frames right after the
jump demonstrate) and the 108 non-converged rows would plausibly not
appear — but that is a precondition relationship, not a direct one-step
causal trigger in either direction.

**Source:** `live_flight_20260812_0217.csv`, `frame_index` `[16820-18200]`
pulled in full per-row detail on leg `DEFAULT_0_ANCHOR_to_TMS
TopFrameCollision` (848 rows), cross-referenced against
`TETHER_INVESTIGATION_LOG.md`'s own OPEN ITEM #8 sections (2026-08-10,
2026-08-11 entries) and the 2026-08-12 entry immediately above this one.
Analyzed via a standalone Python 3.14 script (`csv.DictReader`, not
`awk`), scratch script not committed to this repo. No code changes made
this task.

---

## Pooled multi-file test of the `kink_angle_deg<35°` non-convergence correlate: does NOT hold at scale, reverses in the naive pooled total, and shows no consistent direction file-to-file — a genuine negative, same shape as OPEN ITEM #8's own via-point-volatility/duration sub-hypotheses (2026-08-17, READ-ONLY, no code changes)

**Read-only CSV analysis, no code changes.** The entry immediately above
found an 86.5%-vs-1.7% non-convergence split at `kink_angle_deg`<35° vs
>=35° inside ONE window (`[16847-18173]`) of ONE file
(`live_flight_20260812_0217.csv`, commit `ee6c706`). This task tests
whether that split holds up as a general predictor across every other
available `live_flight_*.csv` at the tracker root, pooling the same way
OPEN ITEM #8's own 2026-08-11 pooled verdict did — i.e. treating the
single-window finding as exactly what it was labeled, a candidate from one
event, and checking it against a larger sample before trusting the
magnitude.

### 1. File inventory and usability

**15 `live_flight_*.csv` files at the tracker root, all sharing the same
column names for the needed fields** (`kink_angle_deg`, `converged`,
`router`, `member_id`) even across the schema-version range documented in
prior entries (88 to 153 columns) — the older/narrower files never dropped
these specific columns, only added new ones over time. Of the 15:

- **11 usable** (valid `kink_angle_deg`/`converged` pairs present):
  `live_flight_20260809_2033.csv`, `_2106.csv`, `_20260810_0042.csv`,
  `_0103.csv`, `_1810.csv`, `_2025.csv`, `_20260811_0003.csv`, `_2308.csv`,
  `_20260812_0041.csv`, `_0120.csv`, `_0217.csv` (the origin file).
- **1 empty**, header-only: `live_flight_20260809_2212.csv` (0 data rows,
  not a usable-vs-unusable question, nothing to analyze).
- **3 skipped, checked directly, not assumed:** `live_flight_20260809_
  2151.csv` (106,484 rows), `live_flight_20260810_2315.csv` (790 rows),
  `live_flight_stage13_full.csv` (1,296 rows). All three read
  `kink_angle_deg="nan"` on literally every row and `member_id="NONE"` on
  literally every row — confirmed by direct inspection, not a parsing
  gap. **The tether never routed through any via-point at all during these
  three flights** (straight-line ANCHOR-to-ROV the entire time), so there
  is no kink angle to have ever been defined and `converged` reads
  trivially `true` throughout (nothing for the solver to fail to converge
  on). A real, disclosed reason to exclude them, not a data-quality
  problem.
- **Router check, all 11 usable files:** every valid (non-NaN-kink) row
  is `router=DEFAULT`; `NEW_SOLVER` contributes zero valid rows in any
  file — the NaN-filter alone reproduces the "NEW_SOLVER carries no real
  kink signal" finding every prior entry in this log has made explicitly,
  with no separate router filter needed.

### 2-3. The pooled result: reverses at raw scale, and the per-file direction is close to a coin flip

**Pooled totals across all 11 usable files, 222,357 valid rows:** low
(kink<35°) = 19,435/184,351 non-converged = **10.54%**; high (kink>=35°)
= 4,785/38,006 non-converged = **12.59%**. **The split does not merely
weaken — it reverses**, with the "high" bucket now showing the higher
non-convergence rate, the opposite of the 86.5%-vs-1.7% direction found
in the single window.

**Per-file breakdown, all 11 files:**

| file | low% | high% | direction |
|---|---|---|---|
| `_20260809_2033` | 12.6 | 17.8 | high>low |
| `_20260809_2106` | 0.1 | 1.0 | high>low |
| `_20260810_0042` | 12.3 | 3.3 | low>high |
| `_20260810_0103` | 18.3 | 33.0 | high>low |
| `_20260810_1810` | 30.2 | 11.8 | low>high |
| `_20260810_2025` | 22.0 | 13.2 | low>high |
| `_20260811_0003` | 6.7 | 1.2 | low>high |
| `_20260811_2308` | 28.3 | 11.3 | low>high |
| `_20260812_0041` | 0.0 | 10.1 | high>low |
| `_20260812_0120` | 1.0 | 5.6 | high>low |
| `_20260812_0217` (origin file, WHOLE file not just the TRANSITION window) | 1.3 | 0.5 | low>high |

**`low>high` in 6/11 files, `high>low` in 5/11 files — statistically
indistinguishable from a coin flip.** Individual per-file magnitudes also
swing wildly regardless of direction (0.0% to 33.0%), with no visible
relationship to flight length, schema version, or date.

**Sensitivity checks, both confirming the raw pooled number is not a
fluke of one large file dominating:**
- Unweighted mean of the 11 per-file rates (equal weight per file, not per
  row): low=12.06%, high=9.87% — direction flips back to `low>high` here,
  underscoring how unstable the aggregate direction is depending on
  whether one file's row count is allowed to dominate.
- Pooled totals with the single largest file (`_20260809_2106.csv`,
  85,299 of the 222,357 valid rows, 38%) excluded: low=19.03%,
  high=13.43% — `low>high` restored, but at ~1.4x, nowhere near the
  origin window's ~50x (86.5%/1.7%).
- **Within the origin file itself** (`live_flight_20260812_0217.csv`),
  the whole-file rate is 1.3% vs 0.5% — same direction as the TRANSITION
  window's own finding, but a ~2.6x gap, not the ~50x gap the window-
  restricted numbers showed. **The window-specific magnitude was
  substantially inflated by cherry-picking the one anomalous episode**,
  not representative even of its own source file's general behavior.

### 4. Verdict

**Stated plainly, per this task's own explicit instruction: the
`kink_angle_deg<35°` correlate does NOT hold up at pooled scale — it
weakens, reverses under naive row-weighted pooling, and shows no
consistent per-file direction (6-vs-5, effectively random).** This is not
promoted to a confirmed candidate mechanism. The magnitude and reliability
seen in the single TRANSITION window (86.5%/1.7%, and internally
consistent with zero-velocity persistence, a smooth kink descent, and no
router/axis-flip confound — see the entry above) is real for THAT episode
but does not generalize as "low kink angle predicts non-convergence" in
general, across files or even across the rest of its own source file.

**This is the same shape of outcome OPEN ITEM #8's own two sub-hypotheses
(via-point-set volatility, episode duration) produced when pooled past
n=3** — locally compelling from one event, not confirmed and in one case
actively contradicted by direction once tested against a larger sample.
Per that entry's own established pattern for this investigation branch:
report the negative plainly and move on, rather than forcing the single-
window finding into a general mechanism it doesn't support. **What DOES
remain true and undisturbed by this task:** the TRANSITION window's own
internal account (item 4-5 of the entry above — the specific frame-by-
frame mechanics of that one episode, the ROV-motion-driven kink descent,
the zero-velocity persistence, the axis lock) is unaffected — this task
only tested whether that account's kink-angle threshold generalizes as a
predictive rule elsewhere, and found that it does not.

**Source:** all 15 `live_flight_*.csv` files at
`C:\ROV SIMULATOR WITH ADVANCED TRACKER\`, full-file scans (not
frame-windowed), analyzed via a standalone Python 3.14 script
(`csv.DictReader`), scratch script not committed to this repo. No code
changes made this task.

---

## OPEN ITEM #8 broad multivariate scan, pooled across all 11 usable files: a real, source-confirmed, majority-consistent combined signal DOES emerge (tether winch state × wide-axis choice), but the single strongest raw effect is circular and the second-largest categorical effect is flight-confounded — synthetic repro now the better-justified next step (2026-08-17, READ-ONLY, no code changes)

**Read-only CSV + source-code-reading analysis (no code edited).** Three
single-variable thresholds tried so far this branch (episode duration,
via-point-set volatility, `kink_angle_deg`<35°) all failed to survive
pooling. This task stops guessing individual variables pre-selected by
hand and instead scans every available numeric/categorical column in the
same 11-file pool as commit `041bde2`, ranks by effect size (not
significance alone, per this branch's own already-learned lesson that
tiny-but-"significant" effects don't generalize), and checks per-file
directional consistency before trusting anything.

### 1. File set and per-frame collapse

**Same 11 usable files as `041bde2`**, same 4 exclusions (1 empty header-
only file, 3 files where `kink_angle_deg`="nan" and `member_id`="NONE" on
every row — the tether never routed through a via-point in those flights).
Loaded via `pandas` 3.0.5 (installed into this session's Python via `pip
install pandas`, a scratch-environment change only, not a repo
dependency). Each file's `router=DEFAULT` rows were collapsed from two
leg-rows per frame (one per active via-point leg, one trailing
`_to_END` leg, confirmed identical `converged` values across both —
0/14,294 frames disagree, checked directly on the origin file before
trusting the collapse) down to one row per `frame_index`, preferring the
leg with a real `member_id` when one exists. Pooled result: **161,293
frame-rows, 12,559 non-converged (7.79% pooled base rate)**, spanning 35
numeric and 12 categorical candidate columns (the task's own named list —
velocity, `kink_angle_delta_deg`, `wide_axis_a_vote_fraction`,
`correction_local_dominant_axis`, tether payout length, route/straight-
line ratio, `member_id`, `reseed_count`, frame-to-frame via-point
coordinate delta, plus every other varying numeric/categorical column in
the 153-column schema). Two engineered columns were added:
`via_point_delta_mag` (frame-to-frame Euclidean delta of
`via_point_world_x/y/z`) and `route_ratio`
(`leg_allocated_length`/`leg_straight_line_distance`).

**The oscillation flag was computed but excluded from ranking by
construction, not by finding**: per every prior entry's own formula
(`converged AND |kink_angle_delta_deg|>1.0`), `OSC=true` is only ever
possible when `converged=true` — splitting by `converged` would trivially
show `OSC` reading `false` on 100% of the `converged=false` side by
definition, a tautology, not a discovered relationship.

### 2-3. Ranked results: one huge circular effect, a family of related solver-internal effects, and two real, non-circular candidates

**Top numeric effect, `max_correction_this_iteration`, Cohen's d=+2.88,
10/10 file agreement — confirmed CIRCULAR, not a finding.** Checked both
statistically and against the source: `converged=true` rows read
0-0.000997 (98.7% within 1e-6 of zero); `converged=false` rows read
0.001-0.142 (0% within 1e-6 of zero) — a hard split at exactly 0.001.
Read `tms.gd` directly (read-only, not edited) and confirmed why: line
4090, `var converged: bool = max_correction_this_iteration <
LEG_TRACE_CONVERGENCE_EPSILON_METERS`, with `LEG_TRACE_CONVERGENCE_
EPSILON_METERS` = `0.001` (line 1669). **`converged` is LITERALLY defined
as a threshold on this column** — ranking it as a "predictor" of itself
was the scan surfacing its own ground truth, not a mechanism. Reported
here explicitly so it isn't mistaken for a finding by a future task
re-running a similar scan.

**A cluster of solver-internal state columns cluster just below it**
(`route_ratio` d=-0.373 at 10/10 file agreement, `tension_deficit`
d=-0.353 at 9/10, `penetration_depth_meters` d=-0.319 at 8/10,
`margin_to_threshold` d=+0.319 at 8/10, `cumulative_correction_applied_
magnitude` d=+0.273 at 7/10) — real, moderate, reasonably-consistent
effects, but checked directly and two of them (`penetration_depth_
meters`, `margin_to_threshold`) show **near-identical medians between
the converged/non-converged groups** (0.494975 vs 0.494974;
-0.194975 vs -0.194974) despite a real mean-level Cohen's d — meaning the
effect is being driven by tail/outlier skew, not a clean central-tendency
separation. All five are solver-computed outputs describing the CURRENT
solve state (allocated length, tension, penetration, margin, cumulative
correction) — the same general family as item 1 above, not independent,
externally-manipulable variables. Reported for completeness, not
promoted.

**Two genuinely external, non-circular candidates emerge with real
pooled effect AND majority per-file consistency:**

- **`tms_payout_state`**: `HOLDING`=8.7% non-converged, `PAYING_OUT`=1.5%,
  `REELING_IN`=2.0% (pooled, active-via-point rows). Computed straight
  from raw pilot input (`Input.is_action_pressed("tether_pay_out"/
  "tether_reel_in")`, confirmed reading `tms.gd` lines 4876-4885) —
  **completely independent of the routing/correction geometry**, the
  cleanest non-circular candidate in the whole scan. File-agreement 9/11.
  Reading it plainly: **actively operating the winch, either direction,
  associates with dramatically lower non-convergence than holding the
  winch idle** — not specifically a "paying out helps" story, a "winch
  motion vs. static hold" one.
- **`chosen_wide_axis`='x'**: 16.8% non-converged vs. 8.5% for `z`
  (pooled). File-agreement 8/10 on the `x`-vs-rest split. **Read the
  computation in `tms.gd` before trusting this one — it is NOT
  independent of the correction geometry.** `chosen_wide_axis` is decided
  by the same margin-based tie-break the wrap-correction pass itself uses
  (`wide_axis_a_margin`/`wide_axis_b_margin`, `tms.gd` ~line 5086 and the
  `_ston_wide_axis_selected_side`/large corner-tie-break block ~lines
  8896-9098), and that same source file's own comments (~lines 9038-9061)
  document a KNOWN instability of this exact tie-break specifically in
  corner regions — two points on the same box's own corner picking
  different `chosen_wide_axis` values independently, "even though both
  are being corrected against the exact same box in the same frame."
  **The most defensible reading: `chosen_wide_axis`='x' is a MARKER of
  corner-proximity geometry, not an independent cause of non-convergence
  — corner geometry plausibly drives both the axis tie-break instability
  and the convergence difficulty from the same underlying tightness, not
  one causing the other.**

**Two large categorical effects were found and explicitly downgraded for
a confound this task's own per-file check caught, not missed:**
`member_id`/structure family (`ManifoldStructure`=18.9% vs `TMS`=6.8%
pooled, active-via-point rows, a big gap) and `boundary_classification`
(`ON_BOUNDARY`=47.5% vs `FLOATING`=12.3% baseline among active rows).
**Checked directly: only 1 of 11 files (`live_flight_20260809_2106.csv`)
ever has BOTH structure families active with enough data to compare
within the same flight — every other file's tether only ever visited ONE
family the entire session.** This is a between-flight comparison wearing
pooled-total clothing, not a within-flight-controlled one — the same
"locally compelling, doesn't replicate independently" trap this branch
already learned from OPEN ITEM #8's own via-point-volatility sub-
hypothesis, caught here before being reported as confirmed.
`boundary_classification`'s `ON_BOUNDARY`/`INSIDE` levels are similarly
thin — only 4 of 11 files ever reach them at all (3 to 762 rows each,
1,361 rows total, under 1% of the pool). Both are reported as real,
suggestive, currently-unvalidatable-by-more-real-flight-data signals, not
confirmed candidates.

**`kink_angle_deg` (d=-0.178), `abs_kink_delta` (d=+0.010), and
`via_point_delta_mag` (d=-0.007)** all read as negligible-to-nonexistent
effects by this method too — corroborating, via a completely different
statistic (standardized effect size + per-file sign count, not raw
percentage split), the entry immediately above's own finding that none of
these generalize past their one origin window. `rov_velocity_magnitude`
(d=-0.230, 8/10 file agreement) is small but real and genuinely external —
consistent in direction, if not magnitude, with the TRANSITION window's
own account of ROV-motion-driven kink excursions.

### 4. Interaction check: `tms_payout_state` × `chosen_wide_axis`

The two non-circular, majority-consistent candidates, combined (pooled,
all 11 files):

| `chosen_wide_axis`='x' | `PAYING_OUT` | non-converged | n |
|---|---|---|---|
| No | No (holding/reeling) | 4.9% | 108,501 |
| No | Yes | 0.6% | 10,338 |
| Yes | No (holding/reeling) | **17.7%** | 39,590 |
| Yes | Yes | 5.1% | 2,864 |

**A real, non-trivial interaction: the worst cell (`axis`='x' AND NOT
paying out) reads 17.7%, over 30x the best cell (`axis`≠'x' AND paying
out, 0.6%), and each factor moves the rate in the same direction within
both levels of the other** (axis='x' raises the rate ~3.6-9x whether or
not paying out; paying out lowers it ~3-3.5x whether or not axis='x').
**Per-file check of the worst cell against the rest of each file:** 6 of
8 files with adequate data (n≥20 both sides) show the cell reading clearly
above the file's own remaining rate (`_2033`: 24.2% vs 3.2%; `_0042`:
24.7% vs 0.4%; `_0103`: 28.4% vs 8.2%; `_2025`: 12.3% vs 5.7%; `_0003`:
7.8% vs 0.0%; `_2308`: 22.6% vs 6.4%); 1 file (`_1810`) shows the cell
essentially tied with the rest (20.0% vs 21.9%, both already elevated —
that file's own base rate is 21.6%, the highest of any file, so the
"rest" bucket is itself unusually bad); 1 file (`_0120`) shows a small
reversal at low support (cell n=169, 0.0% vs 1.0%); 2 files (`_0041`,
`_0217`) lack adequate data in the worst cell at all (`_0217` — the
origin TRANSITION-window file — has ZERO `axis='x' AND NOT paying out`
rows in its entire span). **6-7 of 8 usable files agree in direction, not
a clean unanimous 10/10 like the circular/solver-internal columns above,
but a real majority on the strongest-magnitude combination found in this
entire scan.**

### 5. Verdict

**Stated plainly, per this task's own explicit question: something real
DOES emerge — this is not the same "no simple pattern exists" outcome as
the three single-variable tests before it.** The winch-state × wide-axis
combination is the strongest, most consistent, and most mechanistically
interpretable signal found across every test this investigation branch
has run to date (kink threshold, duration, via-point volatility, and now
this 47-column scan). It clears both bars the task set: a real pooled
effect size (>30x spread between best/worst cells) AND majority per-file
consistency (6-7/8, not 1/11 like the structure-family confound). **But
it comes with two disclosed, load-bearing caveats, not a clean "cause
found":** (1) the `chosen_wide_axis` half is most defensibly a MARKER of
corner-proximity geometry per the source code's own documented tie-break
instability there, not an independently pullable lever; (2) it remains
correlational, gathered from passive real-flight logging, at exactly the
sample sizes (per-file, per-combination) that this branch's own repeated
experience (via-point volatility, structure-family confound) has shown
can look compelling and not hold up.

**Recommendation: a synthetic repro harness (flagged as a future task by
the 2026-08-11 OPEN ITEM #8 pooled verdict, never built) is now
BETTER-justified than before, not because nothing was found here but
because something WAS** — a repro that can hold the ROV near a structure
corner (to vary `chosen_wide_axis` while controlling for real geometric
tightness directly, rather than inferring it from the tie-break's own
noisy proxy) and independently vary winch state (paying-out vs. holding
vs. reeling-in, at matched geometry) would finally let duration,
geometry, and winch-state be manipulated independently — exactly the
controlled-variable capability real-flight data has now failed to provide
across four consecutive tests on this branch. **Not pursued further this
task, per its own read-only/report-only scope.**

**Source:** all 11 usable `live_flight_*.csv` files (same set as commit
`041bde2`), `tms.gd` (read-only, lines ~1669, ~4076-4098, ~4876-4886,
~5086-5141, ~8896-9141 — confirming `converged`'s own definition, the
raw-input basis of `tms_payout_state`, and the corner-tie-break mechanics
of `chosen_wide_axis`; no edits made). Analyzed via `pandas` 3.0.5
(installed into this session only) in standalone scratch scripts, not
committed to this repo. No code changes made this task.

---

## Synthetic repro harness built and run: margin-tightness threshold CONFIRMED and cross-validated against real flight; winch-state × non-convergence interaction INCONCLUSIVE — a second, previously-undiscovered test-harness gap found, not a disconfirmation (2026-08-17)

**Implements and runs the Stage 23 design proposed in
`LEG_TRACE_TRACKER_SPEC.md` (commit `1ccd5a4`).** That design identified
one gap in existing test infrastructure — `_debug_rope_test.gd`'s obstacle
mode had no way to simulate an actively-working winch (`Input.action_
press` was never called there) — and proposed closing it. This task closes
that gap, verifies it, and runs the two comparisons the design called for:
the winch-state × corner-tie-break interaction (this investigation's own
primary target, from commit `0388461`'s pooled real-flight scan) and the
margin-tightness sweep (the design's own revised bias-risk control). Full
numeric detail lives in `LEG_TRACE_TRACKER_SPEC.md`'s own Stage 23 section
8, added this task — this entry summarizes the findings for the
investigation log specifically, per this task's own instruction that this
is a finding, not just tooling.

### 1. Flag built, verified correct on its own terms

`--rope-test-obstacle-winch-state=idle|payout|reel_in` added to
`_debug_rope_test.gd`, porting `_debug_tether_test.gd`'s own already-
proven-headless-safe `Input.action_press`/`action_release` pattern.
Checked directly against CSV output (not just the console startup line):
all three states produce the exactly-expected `tms_payout_state` value on
100% of rows (`idle`→`HOLDING`, `payout`→`PAYING_OUT`, `reel_in`→
`REELING_IN`). Purely additive — `idle` (default) presses nothing,
identical to every pre-existing `--rope-test` mode. Headless smoke test
(`--quit`, full scene load) run both after the edit and again after the
full verification pass, zero parse/script errors either time.

### 2. Margin-tightness sweep: CONFIRMED, and sharper than the design assumed

Six offsets along the diagonal `(x, 8.34, x)` from `TMS`'s own anchor,
approaching `TMS TopFrameCollision`'s `+X/+Z` corner, held at `idle`
winch state, 10s/~220-300 logged frames each:

| offset | non-converged | `wide_axis_a_margin` | `wide_axis_b_margin` |
|---|---|---|---|
| 0.0 (dead-center baseline) | 0.00% | -0.0750 | 1.3125 |
| 0.5 | 0.00% | -0.1630 | 1.0847 |
| 1.0 | **99.59%** | -0.3500 | 0.8569 |
| 1.5 | 99.55% | -0.3500 | 0.6290 |
| 2.0 | 99.53% | -0.3500 | 0.4012 |
| 2.5 | 99.55% | -0.3500 | 0.1734 |

**Real, reproducible, and sharper than the design's own "monotonic or
threshold-like" framing anticipated: this is a hard STEP, not a ramp.**
Non-convergence sits flat at 0% for the loose half of the sweep and flat
at ~99.5% for the tight half, with the entire transition occurring between
offsets 0.5 and 1.0 (`wide_axis_a_margin` crossing from -0.163 to -0.350)
and NO intermediate rate anywhere sampled. `wide_axis_b_margin` keeps
declining smoothly and monotonically across all 6 points and never crosses
zero, yet has no further effect on the rate once `wide_axis_a_margin` has
already made its own jump — **the transition tracks `wide_axis_a_margin`
specifically, not overall corner tightness in general.** The precise
threshold value (somewhere between -0.163 and -0.350) is not pinned down
by this pass — a finer sweep (offsets 0.6-0.9) is flagged as follow-up,
not resolved here.

**Independent cross-validation, not planned in advance:** `wide_axis_a_
margin`'s own floor value once past the transition, exactly `-0.350`,
matches the identical figure independently read off real
`live_flight_20260812_0217.csv` data in this investigation's own earlier
TRANSITION-window entry (`frame_index`=16844, `wide_axis_a_margin`=
`-0.350000`). The synthetic harness is reproducing the same underlying
geometric constant real flight data already showed, not a scaffolding
artifact.

### 3. Winch-state × corner interaction: INCONCLUSIVE — traced to a second, real gap, not a failed hypothesis

The same two corner offsets that hit 97-99% non-convergence at `idle`
(Stage 23's own section 4), re-run at `payout` and `reel_in`:

| offset | idle | payout | reel_in |
|---|---|---|---|
| `(2.5, 8.34, 2.5)` | 99.6% | 99.6% | 99.5% |
| `(2.5, 8.34, -2.5)` | 99.5% | 99.5% | 99.5% |

**Flat across all three winch states, at both corners — but checked WHY
before reporting this as a disconfirmation of the real-flight signal, and
the reason rules that reading out.** `tms_commanded_tether_length_meters`
never changes at all during the `payout` runs (constant to 6 decimal
places for the entire 10s), despite `tms_payout_state` correctly reading
`PAYING_OUT` throughout (section 1 confirms the flag itself works). Traced
into `rov_controller.gd`: `_apply_tether_system` — the ONLY function that
actually applies pay-out/reel-in to `tether_length_meters` and everything
physically downstream — opens with `if RovState.docked: return`.
`RovState.docked` defaults `true` and `_debug_rope_test.gd`'s obstacle
mode never calls `RovState.undock()` (only its separate `_jitter_mode`
branch does, for an unrelated pre-existing reason). **The new flag changes
the raw input state `tms_payout_state` reads correctly; it cannot yet make
that input have any physical consequence in obstacle-mode tests, because
the one function that would apply it never runs there at all, regardless
of this flag.** This is a second, previously-undiscovered infrastructure
gap, not a property of the tether-routing/convergence mechanism this
investigation is actually about — **not implemented this task**, since
fixing it (calling `RovState.undock()` in obstacle mode, and reconsidering
that mode's own `_rov.freeze` assumption alongside it) risks changing
behavior for every OTHER existing obstacle-mode test built and validated
under the current docked/frozen assumption, judged out of this task's own
narrower scope.

### 4. Verdict

**Stated plainly, per this task's own instruction — confirmed, weakened,
or more complicated than the design assumed, item by item:**

- **Margin-tightness mechanism (the design's own revised bias-risk
  control, section 5 of Stage 23): CONFIRMED**, real and reproducible, now
  characterized more precisely (a sharp threshold, not a gradual ramp) than
  the design's own hypothesis specified, and independently cross-validated
  against real-flight data collected in an earlier, unrelated task.
- **Winch-state × axis-tie-break interaction (commit `0388461`'s own
  primary real-flight signal, the thing this whole harness was built to
  test): INCONCLUSIVE, not weakened and not confirmed.** The test built to
  check it is not yet capable of exercising the code path the real-flight
  correlation would depend on — a genuinely more complicated outcome than
  the design assumed ("once the flag works, run the comparison"), since
  the flag working correctly (section 1) turned out not to be sufficient
  on its own. **This does NOT retract commit `0388461`'s own real-flight
  finding** — that finding stands on its own real-flight evidence,
  unaffected by this task; what's now known is specifically that this
  particular synthetic test cannot yet speak to it either way.
- **Next concrete step, not vague:** extend `RovState.undock()` into
  obstacle mode (with its own `_rov.freeze` interaction considered
  explicitly, not assumed harmless) as its own follow-up task, scoped and
  verified against the FULL existing suite of obstacle-mode tests before
  being trusted, then re-run this exact winch-state comparison.

**Source:** `_debug_rope_test.gd` (edited this task, `--rope-test-
obstacle-winch-state=` flag only), `rov_controller.gd`/`rov_state.gd`
(read-only, tracing the `docked` gap). 12 headless runs (6 corner×winch-
state, 6 margin sweep, 10s/300-frame-cap each) plus the 3 flag-verification
runs from section 1, all via `--rope-test --rope-test-obstacle
--rope-test-obstacle-target=topframe` combined with `--leg-trace
--leg-trace-csv=`, output to this session's own scratch directory only.
Full numeric tables also recorded in `LEG_TRACE_TRACKER_SPEC.md`'s Stage
23 section 8.

---

## Margin-tightness threshold narrowed to 0.05m — turns out to be an axis-tie-break flip, not a single crossing (2026-08-17, READ-ONLY, brief follow-up)

**Follow-up to the entry above, narrowing its own `[0.5, 1.0]` transition
window (11 runs, 0.05 steps, same corner/member/idle-winch setup).**
Result: `[0.55, 0.60]` (last 0%-rate sample at 0.55, `wide_axis_a_margin`=
`-0.2533`; first elevated sample at 0.60, a genuinely intermediate
**77.47%**, margin `-0.3436`). **Not a clean single-point step and not a
smooth ramp — the window itself is real and narrow, but the mechanism
inside it is an unstable axis-tie-break flip** (`chosen_wide_axis`
alternates `z`/`x` almost every 0.05m step from offset 0.60 onward,
confirmed via `wide_axis_a_vote_fraction` only ever reading decisive `0.0`
or `1.0` — never a genuine near-tie fraction, just an unpredictable choice
between two decisive outcomes), the same corner tie-break instability
`tms.gd`'s own comments already document at the per-point level. Also
explains the `-0.3500` floor value (cross-validated against real flight
data in the prior entry): it is a clamp, not a continuous limit —
`_closest_point_on_box_boundary_3d` returns a fixed clamped point once a
via-point falls fully outside the box's own extended margin, so fully-
transitioned samples read a pinned constant rather than approaching one.
Full detail and the 11-row table in `LEG_TRACE_TRACKER_SPEC.md`'s Stage 23
"Fine-sweep follow-up" section. No code changes this task.

---

## `RovState.docked` gap fixed and regression-verified; the real winch-state × corner comparison finally obtained: payout CONFIRMED protective, reel_in NOT — a partial match to the real-flight signal, not a full one (2026-08-17)

**Closes the gap found in commit `3573263`.** Fix in `_debug_rope_test.gd`:
`RovState.undock()` now fires when `--rope-test-obstacle-winch-state=` is
`payout`/`reel_in` (not `idle`) — scoped so every pre-existing obstacle-
mode scenario, which never sets that flag, is provably unaffected (the new
branch is a no-op for all of them by construction). `_rov.freeze` left
untouched; checked directly (not assumed) that `rov_controller.gd`'s own
`_apply_tether_system` force-based reel pull is a no-op under freeze while
its direct-position hard clamp is not, then verified empirically that the
clamp never actually fires in this test's own geometry — `rov_position`
showed exactly zero drift across every payout/reel_in run checked,
including at the actual comparison offsets.

**Regression check (git-stashed the fix for a true before/after,
not assumed safe): all 5 existing obstacle-mode scenarios** (default post,
`-target=topframe`/`manifold-topframe`/`manifold-baseplate`,
`--rope-test-jitter`) **read identically PASS before and after**, with one
pre-existing, unrelated source of numeric noise identified and ruled out
(jitter mode's own tick-count timing varies run-to-run even on unmodified
code — confirmed via two consecutive pre-fix runs differing from each
other by a similar margin).

**The winch-state × corner comparison, finally real:**

| offset | idle | payout | reel_in |
|---|---|---|---|
| `(2.5, 8.34, 2.5)` | 99.61% | **39.84%** | 99.66% |
| `(2.5, 8.34, -2.5)` | 99.61% | **40.89%** | 99.65% |

**`payout` CONFIRMED protective** — cuts non-convergence by more than half
at both corners, a real physical effect now that `tether_length_meters`
actually grows (9.36m→59.28m over the 10s run). **`reel_in` shows NO
effect** at either corner (statistically indistinguishable from idle) —
its own reel-in floor logic prevents `tether_length_meters` from shrinking
enough to matter (9.36m→9.11m only). **Partial match to commit `0388461`'s
own real-flight pooled signal** (`HOLDING`=8.7%, `PAYING_OUT`=1.5%,
`REELING_IN`=2.0%): direction agrees for `payout` (magnitude differs, as
expected for one fixed worst-case corner vs. a pooled real-flight average)
but `reel_in` diverges in KIND, not just degree — real flight shows it
roughly as protective as `payout`; this harness shows it doing nothing.
**Mechanistically consistent with everything else this Stage has found**:
`payout` adds real slack, which the margin-tightness sections already
established relieves the tight-corner bind; `reel_in`'s floor prevents it
from removing enough slack to do the same. Also noted, not pursued to
conclusion: non-convergence during the `payout` run is NOT a smooth
decline as slack grows (`100,100,100,4,0,41,29,77,0,0`% per second) — the
same "unstable, not a smooth function" signature the fine-sweep entry
above already found in the axis-tie-break flip.

Full tables, the freeze/undock verification detail, and the regression
comparison table are in `LEG_TRACE_TRACKER_SPEC.md`'s Stage 23 section 9.

---

## Real-flight `reel_in` protective signal DISCONFIRMED — H2, a file × member composition confound; the Stage 23 harness stands and OPEN ITEM #8 narrows to `payout` only (2026-08-19, READ-ONLY analysis)

**Closes the mismatch opened by the entry above.** That entry ended with
`reel_in` diverging in KIND between the synthetic harness (no effect at
either tight corner) and the pooled real-flight signal (`REELING_IN`
roughly as protective as `PAYING_OUT`), and flagged it as unresolved. The
question this task asked was deliberately narrow: **before rebuilding any
synthetic geometry, does the real-flight `reel_in` signal itself survive
the same per-file / per-confound scrutiny that killed the previous three
locally-compelling correlations?** It does not.

No code was changed, no engine was run. Pure analysis over all 15
`live_flight_*.csv` captures (738,771 usable rows across 14 files; the
15th, `live_flight_20260809_2212.csv`, is header-only with zero data rows).

### Verdict: H2 — the protection is a confound, not a physical effect

The evidence chain, in the order it arrives, matters more than the
conclusion, because the signal looks real for two of the three steps:

1. **Pooled, it reproduces.** `REELING_IN` 3.54% non-convergence vs.
   `HOLDING` 10.45% (`PAYING_OUT` 2.68%) — a −6.91 pp effect, the same
   shape commit `0388461` originally reported (8.7 / 1.5 / 2.0; this pass
   reads ~1.3–1.5 pp higher uniformly across all three states, presumably a
   different file subset in that earlier pass — the ordering and the
   `reel_in`≈`payout` near-parity are identical).
2. **Within-member, it SURVIVES.** Restricting to members with ≥200 rows in
   both states: **5 of 5 members protective**, median −4.31 pp, mean
   −6.03 pp. Member composition alone explains only ~0.9 pp of the 6.91 pp
   pooled gap. Anyone stopping here would report a real effect.
3. **Within-FILE × within-MEMBER, it DIES.** 12 (file, member) pairs
   qualify: **6 protective / 6 none-or-inverse, median difference
   −0.02 pp.** And the failure is diagnostic, not merely null — **the same
   member reverses sign between flights:**
   - `member_id=NONE`: **−15.69 pp** in `20260810_0103` vs. **+3.95 pp** in
     `20260810_2025`
   - `TMS TopFrameCollision`: **−27.90 pp** in `20260811_2308` vs.
     **+0.60 pp** in `20260812_0217`

   A physical mechanism does not reverse sign between two recordings of the
   same member under the same winch state. Per-flight composition does
   exactly that. The split falls along FLIGHT lines, not member lines.

### The `payout` control — why this is a real asymmetry, not "everything is noise"

`payout` was put through the **identical** within-file × within-member
test, as a control:

| | pairs protective | median diff | largest consistent effects |
|---|---|---|---|
| `PAYING_OUT` | **14 of 22** | **−0.96 pp** | −33.42, −19.35, −14.46, −12.96, −10.41 pp |
| `REELING_IN` | 6 of 12 | −0.02 pp | −27.90 pp, cancelled by +3.95/+0.60 elsewhere |

`payout` survives the bar that `reel_in` fails, on the same data, with the
same code, in the same test. This is what makes the disconfirmation
specific rather than a general statement about the data being too weak to
show anything. It is also mechanistically consistent with the harness
finding directly above: `payout` grows `tether_length_meters` 9.36m→59.28m
and genuinely relieves the tight-corner bind; `reel_in`'s own floor logic
holds it to 9.36m→9.11m and it cannot.

**The synthetic harness result stands. No geometry rebuild is warranted.
OPEN ITEM #8 narrows to `payout` only. Thread #1 (the `reel_in` mismatch)
is CLOSED as resolved-by-disconfirmation.**

### Structural facts about `reel_in` exposure — do not re-derive these

- `REELING_IN` is **3.285%** of all rows (24,267 of 738,771). `HOLDING`
  91.186%, `PAYING_OUT` 5.529%.
- **Only 8 of 14 files contain any `reel_in` rows at all.** Six contain
  none (`..._2151`, `..._0042`, `..._2315`, `..._0041`, `..._0120`,
  `live_flight_stage13_full`).
- **Two files supply 64.3%** of all `reel_in` rows (`20260811_2308` with
  8,107 and `20260812_0217` with 7,500) — and those two land on OPPOSITE
  sides of the verdict. `..._0217`, which has the highest `reel_in` share
  of any flight (17.57% of its own rows), is INVERSE in every cell it
  contributes.
- **The effective sample is ~104 contiguous episodes, not 24,267 rows.**
  Splitting `reel_in` runs on frame gaps >5 gives 5–54 episodes per file,
  ~104 with ≥20 rows in total. Non-convergence inside them is BURSTY — e.g.
  `..._1810`'s reel episodes read 100%, 66.67%, 75%, 70%, 100%, 53.33%, 25%
  with fourteen others at exactly 0.00%; `..._2033`'s 129 non-converged
  reel rows are essentially two episodes out of 25.
- **Consequence: row-level p-values in this space are inflated by roughly
  two orders of magnitude.** None are quoted in this entry or in the
  underlying analysis, deliberately.

### The composition skew that manufactures the pooled effect

**67.05% of all `reel_in` rows carry `member_id = NONE`** (no boundary
member engaged), against 57.53% of `HOLDING` rows. `NONE` has an intrinsic
non-convergence of **5.81%** against a pooled base rate of 9.79%. So
`reel_in` is over-represented by ~10 pp of composition on the single
easiest population in the dataset.

Symmetrically, **all five of the hardest members are UNDER-represented
under `reel_in`** relative to `HOLDING`: `Valve5Guard` (38.96% intrinsic
nc), `ManifoldStructure PostBackRight` (29.71%), `ManifoldStructure
PostFrontRight` (26.88%), `ManifoldStructure PostFrontLeft` (24.38%),
`ManifoldStructure BasePlatform` (22.21%).

A naive pooled comparison is therefore biased toward "`reel_in` is
protective" before any physics enters the picture.

### Phase separation (context for why the confound exists at all)

`reel_in` is not sampled from the same flight envelope as `HOLDING`:

| | HOLDING | PAYING_OUT | REELING_IN |
|---|---|---|---|
| `frame_index` median | 20,629 | 6,282 | **32,337** (late-flight) |
| `elapsed_time_seconds` median | 346.7 | 108.4 | **542.2** |
| `live_clearance_meters` median | 0.722 | 1.543 | **2.086** |
| rows within 0.30 m of a member | **31.38%** | 7.15% | **16.61%** |
| anchor→ROV distance IQR (m) † | 13.9–44.8 | 7.4–28.6 | **12.3–17.7** |

† `leg_straight_line_distance` restricted to `leg_id` containing
`ANCHOR_to_END`. **NOTE FOR REUSE: there is no anchor-to-ROV distance
column in the schema** under that or any equivalent name — this is a proxy.
`tms_commanded_tether_length_meters` is a *commanded* value, and the TMS
anchor world position is not logged, so `rov_position_*` cannot be turned
into a distance.

`reel_in` is a late-flight manoeuvre held at a narrow standoff band (5.3 m
wide vs. 30.9 m for holding) and systematically further from structure.
That is the shape of the confound.

### The honest qualification — two stratifications did NOT die

This is not a clean sweep and should not be cited as one:

- **Frame-window-matched** (restrict `HOLDING` to the exact frame span each
  file's `reel_in` rows occupy): **7 of 8 files still protective**, median
  −1.78 pp.
- **Episode-level** (contiguous episode as the unit, % of episodes
  containing any non-convergence): **6 of 8 files still protective**.

Neither controls for member, which is why both are weighted below the
within-file × within-member result — but neither is being hidden. If a
residual real `reel_in` effect exists, it is **small, and it lives OUTSIDE
the tight-corner regime**: non-convergence in the non-tight regime is 3.53%
(`reel_in`) vs. 10.06% (`holding`), which is essentially the entire pooled
effect, while inside the tight regime the stratified comparison gives 1
protective / 3 none-inverse, median **+0.84 pp**, with the only adequately
powered cell inverse.

### H3 (different-regimes) cannot be settled with the current schema

H3's strong form — "real flights rarely enter the tight-corner regime under
`reel_in`" — is **FALSE**. They enter it routinely: 51.84% of `reel_in`
rows with a defined `wide_axis_a_margin` sit at or past −0.350, 2,488 of
them on `TMS TopFrameCollision`, the synthetic harness's own member (vs.
36.82% for `HOLDING` — `reel_in` is if anything MORE concentrated there).

But the regimes are not the same severity and the schema cannot see the
difference. Inside the nominally-identical tight regime on the same member,
real-flight idle non-convergence is **10.80%** while the synthetic corner
at the same nominal value is **99.61%** — a nine-fold gap. The cause is
saturation of `wide_axis_a_margin` at −0.350: every geometry from "just
past the transition" to "catastrophically pinched" logs the same value, so
the column can prove non-overlap (it did not) but cannot prove overlap.
**Settling H3 requires an unclamped tightness observable that does not
currently exist.** A Stage 24 design for one was requested in the same
session as this entry and is **BLOCKED, not written**: determining the call
graph first (as that task itself required) showed
`_closest_point_on_box_boundary_3d` is reached from BOTH `_find_via_points`
and `_first_crossing_in_segment`, which are not authorized for
modification. Nothing has been added to `LEG_TRACE_TRACKER_SPEC.md`. The
same investigation also established that the −0.350 value is **not** an
early-return clamp inside `_closest_point_on_box_boundary_3d` — it is the
0.35 m PLACEMENT margin (`tether_tube_radius` 0.05 +
`CROSSING_DETECTION_MARGIN_METERS` 0.30) measured against the RAW
half-extents by `_log_leg_trace_router`. Details in that session's report;
recorded here only so the mechanism is not re-derived from the wrong
premise.

### Corrections for the record

**1. Winch-state value names.** The CSV values are **`HOLDING` /
`PAYING_OUT` / `REELING_IN`**. There is no value spelled `idle`, `payout`,
or `reel_in` anywhere in the data — those are the
`--rope-test-obstacle-winch-state=` flag spellings and they have been
drifting into prose. Cross-checked against `tms_winch_speed`, which is
exactly 0.0 on every `HOLDING` row and exactly 5.0 on every `PAYING_OUT`
and `REELING_IN` row, so `HOLDING` genuinely means "winch not working" and
is not a fourth state.

**2. CORRECTED FIGURE — the `kink_angle_deg` NaN claim.** Prior notes carry
"`PostBackLeftCollision` reads `kink_angle_deg=NaN` on ~86% of its own
rows." **This does not reproduce across this file set under either
spelling.** Measured over all 738,771 rows:

- `ManifoldStructure PostBackLeftCollision` — **15.99%** NaN (1,576 rows)
- `TMS PostBackLeftCollision` — **55.83%** NaN (2,760 rows)

Neither is ~86%. The genuinely NaN-heavy populations are:

- `member_id = NONE` — **100.00%** NaN, and it is **58.6% of all rows**
- `ManifoldStructure Valve6GuardCollision` — 97.72%
- `ManifoldStructure PostFrontLeftCollision` — 73.94%
- `TMS PostBackLeftCollision` — 55.83%
- (for contrast: `TMS TopFrameCollision` 8.01%, `TMS PostFrontLeft` 3.97%)

**The ~86% figure should stop being cited.** Separately, NaN was tested as
a driver of the `reel_in` result and ruled out: NaN rates are broadly
balanced across winch states within each member, and dropping every
kink-NaN row leaves the within-member picture essentially unchanged
(`TMS TopFrameCollision` −14.50 pp vs. −18.65 pp with them, `ManifoldStructure
TopFrame` −3.99 vs. −4.79). NaN is not what drives, or what kills, this
signal.

### Method note for reuse — the bar is DOUBLE stratification

**Single stratification is not sufficient evidence in this dataset.** Four
correlations have now looked compelling pooled, survived one stratification
level, and died at file × member:

1. episode duration
2. via-point-set volatility
3. `kink_angle_deg < 35`
4. `reel_in` winch state (this entry)

One has passed it: **`payout`**. The operative test is
**within-FILE × within-MEMBER, with a per-pair direction count and a median
paired difference — never a pooled effect size alone**, and never a
row-level n where the underlying events are episodic. Any future
single-variable claim over `live_flight_*.csv` should be taken to that bar
before it is written up.

### Reproduction

All analysis scripts and intermediate column extracts are outside the repo
at `%TEMP%\reelin_audit\` (`extract.py`, `an1.py`–`an8.py`). Read-only
throughout; no repo file other than this log was modified by the analysis.

---

## ABOVE-the-pin DISCONFIRMED (sixth correlation killed at the bar); the DEFAULT-vs-NEW_SOLVER router signal REFUTED at source — `converged` is a FRAME-level flag both routers share, not a per-router outcome (2026-08-19, READ-ONLY analysis)

Two findings from one session. The first is another null at the now-standard
double-stratification bar. The second is a **schema fact that invalidates a
whole class of comparison** and should be read before any future work touches
the `router` column.

### 1. ABOVE-the-pin: V2, dies at the bar

Following the Stage 24 closure entry above, the surviving lead was that via
points ABOVE the pin (`wide_axis_a/b_margin > -0.349`, i.e. the point sits
INSIDE the 0.35 m inflated box) showed much higher non-convergence than pinned
points — 36.47% vs 8.77% on axis A within `TMS TopFrameCollision`. That region
is already unsaturated in the current schema, so it needed no new column. It
does not survive.

| test | result |
|---|---|
| axis A, within-FILE × within-MEMBER | **15 pairs, 7 harder / 8 easier, median −0.11 pp** (all 15 adequately powered) |
| axis B, within-FILE × within-MEMBER | **16 pairs, 8 / 8, median −0.72 pp** (10 powered: 5 / 5) |
| triple-stratified (+ `router`) | 27 pairs, 13 / 14, median −0.17 pp |

**B2 and B3 AGREE, and that agreement is what makes this a clean null rather
than a thin one.** The gradient test is independent of the stratification test
and reaches the same place: binning margin across the ABOVE band gives
non-monotonic, roughly U-shaped non-convergence on both axes (axis A:
11.82 / 32.05 / 22.89 / 7.98 / 6.58 / 25.10 / 22.52 %; axis B peaks at 49.94% in
`(0.5,1.0]` then collapses to 1.17% in `(1.5,2.0]`), and the per-file Spearman
rho between margin and non-convergence **flips sign from −0.86 to +0.73**. The
two axes disagree in sign on all three contributing members. A real geometric
mechanism does not do that; a composition artifact does.

**NOT a winch-state proxy — this explicitly does NOT fold into OPEN ITEM #8.**
Restricted to `HOLDING` rows only, axis A gives **15 pairs, 6 harder / 9 easier,
median −0.04 pp**. The association is already null before winch state is
reachable, so #8 stays narrowed to `payout` and gains nothing here.

**The lead's apparent strength was one file.** The +27.69 pp within-member
effect for `TMS TopFrameCollision` on axis A came from `20260811_2308`
(+46.30 pp); `20260812_0217`, at comparable cell size (9,288 vs 13,576 pinned
rows), reverses to −2.17 pp, and `20260812_0120` gives +0.80 pp.

**Same-member sign reversal between flights recurs, on both axes** — the
signature that has now identified six of these. `ManifoldStructure
BasePlatformCollision`: +33.40 pp (0103) vs −18.93 pp (1810) vs −15.83 pp
(2025). `ManifoldStructure TopFrameCollision`: +23.90 pp (2033) vs −56.18 pp
(0042) vs −29.53 pp (1810).

Structural facts worth not re-deriving:
- **The ABOVE band on axis A is a genuine continuum**, not another mode — the
  single most common value accounts for only **2.60%** of the band (93,796 rows,
  margin −0.3489 to 1.7499). The unsaturated resolution the lead was built on is
  real; it simply carries no signal. Axis B is partly clustered (modal value
  15.39% of its 17,668 rows).
- **Axis-A-ABOVE and axis-B-ABOVE are statistically independent.** P(A above)
  61.81%, P(B above) 11.64%, P(both) **7.11%** against 7.20% expected under
  independence. Knowing one tells you nothing about the other.
- **Effective sample is ~86 episodes on axis A and ~63 on axis B**, not 93,796
  and 17,668 rows. `20260809_2033`'s entire 9,922-row axis-A ABOVE population is
  **TWO contiguous episodes**.

### 2. SCHEMA CAVEAT — `converged` is FRAME-level, and both routers share it

**This is the most important thing in this entry. Read it before writing any
analysis over `router`, and before trusting any per-leg reading of
`converged`.**

`tms.gd:4090`:

```
var converged: bool = max_correction_this_iteration < LEG_TRACE_CONVERGENCE_EPSILON_METERS
```

It is computed **once per frame**, from the ONE physically-simulated
`_rope_points` solver pass. It is then passed **as the same variable, unchanged**
to both logging calls — `_log_leg_trace_router("DEFAULT", …)` at `tms.gd:4177`
and `_log_leg_trace_router("NEW_SOLVER", …)` at `tms.gd:4185`. So are
`solver_iteration_count`, `max_correction_this_iteration`, `hit_iteration_cap`,
`physics_dt`, `segment_length`, `contact_analysis`, and
`estimated_current_acceleration`.

Verified empirically as well as by reading: across all 738,771 rows there are
212,486 distinct `(file, frame_index)` groups and **ZERO** in which `converged`
differs between rows. Not a small number — zero.

**Consequences:**

1. **Neither router's own convergence is measured anywhere in this schema.**
   `find_taut_via_points_sag_aware` runs in parallel as an observational
   computation; unless `taut_solver_drive_visible_rope` is set it does not even
   drive the rope that `converged` describes. There is no per-router convergence
   outcome to compare.
2. **`converged` is replicated once per LEG**, and the two routers emit
   different numbers of legs per frame — mean **2.0646 rows/frame for DEFAULT
   vs 1.4122 for NEW_SOLVER** (DEFAULT emits more in 68,473 frames, NEW_SOLVER
   more in 6,998, equal in 137,015). Any apparent per-router or per-member
   difference in "non-convergence rate" is row multiplicity and member
   attribution, not solver behaviour.
3. **`member_id = NONE` rows are byte-identical between the two routers** —
   same n, same non-convergence to 4 dp (e.g. `20260809_2106`: DEFAULT 34,195
   rows @ 0.1287%, NEW_SOLVER 34,195 @ 0.1287%). When neither router finds a via
   point both emit one anchor-to-end row carrying the same frame flag. **`NONE`
   is 58.6% of all rows**, so every pooled DEFAULT-vs-NEW_SOLVER comparison is
   majority-duplicate and understated. **Any router analysis must exclude
   `NONE` — and per point 1, must not use `converged` as the outcome at all.**

**ANY ROUTER COMPARISON MADE IN AN EARLIER SESSION NEEDS RE-CHECKING AGAINST
THIS.** Flagged as needing re-check, not as confirmed wrong — this entry has not
audited prior entries. Anything that compared DEFAULT to NEW_SOLVER using
`converged`, or that pooled router rows without excluding `NONE`, is suspect
until re-read.

**What is NOT affected:** comparisons made *within* one router between row
bands (winch state, margin band, member) do not share a flag by construction —
there `converged` is a coarse frame-level attribution, which is a real
limitation on precision but not a circular one. The six nulls in this log are
unaffected in direction; a null stays null. The one PASS was re-checked
directly: **`payout` survives frame-level de-duplication** (one row per
`(file, frame_index)`, 212,486 rows) — 13 files, **9 protective / 4 not, median
−3.74 pp**, pooled `PAYING_OUT` 1.43% vs `HOLDING` 6.41%. Note that frame-level
de-duplication dissolves the member dimension entirely and so cannot re-run the
file × member test that killed `reel_in`; at the coarser file-only frame level
`reel_in` reads 4 protective / 2 not, which is consistent with the
frame-window-matched and episode-level results already recorded above and does
not disturb that entry's verdict.

### 3. The router "lead": REFUTED, not merely unconfirmed

A DEFAULT-vs-NEW_SOLVER signal surfaced while auditing the ABOVE band —
excluding `NONE`, **19 of 27 (file, member) pairs had NEW_SOLVER worse, median
+3.33 pp, mean +10.54 pp**, with two large unexplained contrary pairs
(`ManifoldStructure Valve5GuardCollision` −30.08 pp and −15.34 pp). At 70%
directional agreement it was the first candidate in six to come out of the bar
non-null, and it was carried forward as suggestive.

**Section 2 refutes it at source.** The two routers cannot differ in
`converged` because they are handed the same frame-level flag; measured, they
never do, in 212,486 frames. The 19/27 split is entirely row multiplicity ×
member attribution: whichever router places more via-points on a given member
replicates that frame's single flag more times against that member. The
Valve5Guard reversals need no special explanation — they are the same artifact
with the multiplicity running the other way.

**Do not cite the router result as a finding.** It is not "unconfirmed pending a
confound audit"; the outcome variable is not a property of the thing being
compared. A genuine router comparison would need a per-router convergence
measurement that the schema does not currently contain.

### Scoreboard — the double-stratification bar

**SIX correlations killed, one passed.**

Killed at within-FILE × within-MEMBER: episode duration; via-point-set
volatility; `kink_angle_deg < 35`; `reel_in` winch state; pin-band membership;
ABOVE-the-pin (this entry).

Passed: **`payout`** — and now additionally verified to survive frame-level
de-duplication, so it is not a leg-multiplicity artifact either.

The router candidate did not reach the bar as a valid comparison at all, so it
is not counted on either side of this scoreboard.


## OPEN ITEM #8 — payout protection tracks CABLE ACTUALLY PAID OUT, not the payout flag: the button hypothesis is REFUTED and `payout` upgrades from association to mechanism (2026-08-20, READ-ONLY analysis; tunable winch speed implemented same session)

**Context for a reader with none.** `payout` is the sole survivor of the
double-stratification bar — six correlations have been killed against it, one
passed (see the preceding entry's scoreboard). Up to now `payout` was an
ASSOCIATION: frames in which the pilot was holding the pay-out button showed
less router non-convergence than frames in which the winch was holding, and that
survived every confound audit thrown at it, but no MECHANISM was demonstrated.
The obvious rival explanation was that the flag itself was the marker of
something else about those frames, not that paying cable out does anything.

This entry runs the test that separates the two, at frame level across all
212,486 frames (one row per `(file, frame_index)`), leg count as a stratum
throughout. Non-convergence is structurally impossible below 4 legs, so every
comparison that matters is restricted to `n_legs >= 4`.

**The predictor.** `tms_commanded_tether_length_meters` is commanded rather than
actual, so it was validated before use: it is constant within a frame (0 of
212,486 frames disagree between legs), it never moves during `HOLDING`
(dL == 0 in 100.00% of frames), and during `PAYING_OUT` it is strictly
non-decreasing (dL > 0 in 95.74%, dL < 0 in 0.00%). A payout EPISODE is a
maximal run of consecutive logged rows in `PAYING_OUT`; `cable_added` is that
frame's tether length minus the episode's first frame's. 261 episodes,
14,174 payout frames, zero frames with negative cable added.

### THE RESULT — leg-matched EARLY / HOLDING / LATE

EARLY = `cable_added <= 0.5 m`. LATE = `cable_added > 5 m`. Same flag value in
both; the only difference is how much cable has actually gone out.

| leg bin | HOLDING | EARLY (<=0.5 m) | LATE (>5 m) | EARLY-HOLD | LATE-HOLD |
|---|---|---|---|---|---|
| 4 | 14.83% | 24.84% | 0.00% | **+10.00 pp** | **-14.83 pp** |
| 5-6 | 13.47% | 18.23% | 0.98% | **+4.76 pp** | **-12.49 pp** |
| 7-10 | 25.36% | 32.04% | 1.58% | **+6.68 pp** | **-23.78 pp** |

**The button hypothesis makes one sharp prediction — that EARLY and LATE look
alike, because the flag is identically set in both — and that prediction fails
in every stratum.** EARLY and LATE are on OPPOSITE SIDES of the holding
baseline. Protection is not a property of the flag; it is a property of cable
having actually moved.

### EARLY PAYOUT IS WORSE THAN HOLDING — never recorded before

For roughly the first **0.5 m** of a payout episode, non-convergence sits
**ABOVE** the holding baseline in **all three** leg strata (+10.00, +4.76,
+6.68 pp). **Paying out briefly makes routing worse before it makes it better.**

This is the most immediately actionable thing in this entry and it has not
appeared anywhere in this log before. It is also the one finding here that is
**checkable against real piloting experience**: if brief taps of pay-out
correlate with the tether misbehaving where a sustained pay-out does not, that
is independent confirmation from the cockpit. It predicts that a short
corrective blip of cable is the worst thing to do — either commit to a real
pay-out or leave the winch alone.

### DOSE-RESPONSE — full tables, with independent-episode counts

Flat/elevated to ~0.5 m, crosses the baseline between 0.5 and 1 m, monotone to
near zero by 5 m. `episodes` is the number of INDEPENDENT payout episodes
contributing to that cell — the honest unit, since frame counts overstate
independence badly.

**leg bin 4 — HOLDING baseline 14.83% (n=16,849)**

| cable bin | n | nc% | vs HOLD | episodes |
|---|---|---|---|---|
| 0 | 38 | 26.32% | +11.49 | 37 |
| (0, 0.25] | 51 | 23.53% | +8.70 | 41 |
| (0.25, 0.5] | 64 | 25.00% | +10.17 | 41 |
| (0.5, 1] | 57 | 19.30% | +4.47 | 33 |
| (1, 2] | 62 | 19.35% | +4.52 | 19 |
| (2, 5] | 101 | 8.91% | -5.92 | 18 |
| >5 | 257 | 0.00% | -14.83 | 13 |

**leg bin 5-6 — HOLDING baseline 13.47% (n=44,009)**

| cable bin | n | nc% | vs HOLD | episodes |
|---|---|---|---|---|
| 0 | 119 | 17.65% | +4.18 | 103 |
| (0, 0.25] | 131 | 17.56% | +4.09 | 92 |
| (0.25, 0.5] | 123 | 19.51% | +6.04 | 76 |
| (0.5, 1] | 111 | 10.81% | -2.66 | 39 |
| (1, 2] | 134 | 0.75% | -12.72 | 22 |
| (2, 5] | 242 | 0.00% | -13.47 | 18 |
| >5 | 306 | 0.98% | -12.49 | 9 |

**leg bin 7-10 — HOLDING baseline 25.36% (n=14,650)**

| cable bin | n | nc% | vs HOLD | episodes |
|---|---|---|---|---|
| 0 | 40 | 32.50% | +7.14 | 40 |
| (0, 0.25] | 26 | 34.62% | +9.26 | 26 |
| (0.25, 0.5] | 37 | 29.73% | +4.37 | 33 |
| (0.5, 1] | 32 | 18.75% | -6.61 | 21 |
| (1, 2] | 11 | 9.09% | -16.27 | 7 |
| (2, 5] | 42 | 9.52% | -15.84 | 7 |
| >5 | 253 | 1.58% | -23.78 | 6 |

**THE CROSSING POINT IS CONSISTENT ACROSS ALL THREE INDEPENDENTLY SIZED
STRATA** — every one of them crosses its own holding baseline between 0.5 m and
1 m of cable. **That is the main reason to believe this.** The three strata have
very different baselines (14.83 / 13.47 / 25.36) and very different sizes
(16,849 / 44,009 / 14,650 holding frames), and a composition artifact would not
be expected to place its crossing at the same DOSE in all three.

### WHAT IT SURVIVED

- **Leg matching.** The unstratified dose curve is confounded — mean leg count
  falls 3.99 -> 2.67 across the same cable bins — so nothing here is read
  unstratified. Every table above is within a leg bin.
- **file x leg-bin, structural 0.00-vs-0.00 ties separated** (the E2 lesson).
  The two halves of the payout population SPLIT at the bar:
  **EARLY: 20 informative cells, 11 protective / 9 not, median -0.82 pp, and
  ZERO powered cells** (a coin flip).
  **LATE: 10 informative cells, 9 protective / 1 not, median -3.62 pp.**
- **Matched calm pre-window** (see the indication-bias section below):
  **LATE protective in 3/3 leg strata, EARLY in only 1/3.**
- **Within-episode paired control** — the one control that between-episode
  composition cannot fake. Same episode, split at its own cable midpoint, then
  leg-matched: **3/3 strata protective, -1.7 to -4.0 pp** (leg bin 4 -3.97,
  5-6 -1.69, 7-10 -3.42), 25 episodes across 7 files. Effects are much smaller
  than the cross-episode figures because the episodes that qualify are the
  well-behaved ones, but the sign is 3/3.

### CONFIDENCE: MODERATE — both sides, verbatim

**For:** monotone in 3/3 leg strata; crossing point consistent across all three;
direction splits cleanly at the file x leg-bin bar between EARLY and LATE; holds
against a calm comparator; survives the within-episode control.

**Against:** only **1,376 payout frames fleet-wide have >=4 legs** (9.71% of all
payout frames) — that is the real sample size for this entire question; the LATE
cells draw on only **13 / 9 / 6 independent episodes** respectively; only one
powered cell in the file x leg-bin LATE table and one in the within-episode
control; and **the effect lives WITHIN episodes, not across them** — the
episode-level all-converged rate is flat at 66-89% with no trend across cable
bins, so what varies is the FRACTION of an episode's frames that are bad, not
whether an episode has any bad frames at all.

### M3 RESIDUE — METRES vs SECONDS, structurally undecidable in this data

`tms_winch_speed` is a hard-coded **5.0** — one distinct value, zero variance,
across all 40,848 payout rows (and reel-in is the same 5.0). Therefore, in every
flight logged to date:

```
cable_added  ==  5.0 x seconds_since_episode_onset      EXACTLY
```

**Metres and seconds are not merely correlated here — they are the same variable
in different units.** No analysis of this dataset can distinguish "protection
scales with metres of cable" from "protection scales with seconds of winch
motion". The cable-bin x episode-age cross-tab is very nearly diagonal, which is
the same fact seen from the other side.

**This does NOT reopen the button hypothesis.** Both readings require the winch
to have ACTUALLY MOVED, and both are refuted by a flag that is set identically
in EARLY and LATE frames. The residue affects how the mechanism is DESCRIBED,
not whether there is one.

**WITHDRAWN AS ARTEFACTUAL:** a rate-stratified sub-analysis run before this
constant was checked appeared to show ~1.84x spread in payout rate and used it
to argue for metres over seconds. That spread was an artifact of logging cadence
and episode-edge effects, not real winch-speed variation. **Do not cite it.** It
was measuring noise, and it is retracted here by the same session that produced
it.

### SCHEMA CAVEAT — LOGGED ROWS ARE SUBSAMPLED, WINDOW IN SECONDS

Consecutive logged rows are **1-8 physics frames apart** (60% gap=1, 30% gap=2,
median dt **0.022 s**). A window of N logged ROWS is therefore not N/60 seconds:
**a "600-frame" window is ~13 s, not 10 s.**

`e1.py`'s E3 onset analysis used row offsets and so measured spans longer than
its labels claimed. **This does not change E3's conclusion** — the effect it
found is not window-length-sensitive in that range — but **it must not
propagate.** All windowing in this and future analyses is defined in **SECONDS**,
taken from `elapsed_time_seconds`, never in row counts.

### F5 LONG WINDOW — UNINFORMATIVE, NOT COUNTER-EVIDENCE

The 10 s / 20 s post-onset analysis (matched calm pre-window, >=10 onsets per
file) returned 4 evaluable files, 2 better / 2 worse, median +0.99 pp and
+2.88 pp. **This is not evidence against the dose-response.** It is a test this
dataset cannot run, for a structural reason:

- a 10 s post-onset window is only **26.47%** payout frames
- a 20 s post-onset window is only **16.84%** payout frames

Episodes are far shorter than the harness timescale, so a long window mostly
measures what happened AFTER the winch stopped. Only **9 episodes fleet-wide**
are both long enough (>=5 s) and geometrically loaded enough (reaching >=4 legs)
to speak to that timescale, spread over 6 files, at most 3 in any one file.
Where F2/F4 and F5 disagree, **F2/F4 and the within-episode control are
weighted**, for that reason.

### INDICATION BIAS — quantified, and it does NOT generalise

Pre-onset non-convergence had been observed at 68.76% in `20260809_2033` and
50.79% in `20260810_1810`, raising the worry that payout is commanded INTO
already-deteriorating geometry. Measured across all files (run-up = holding
frames in `[onset-2.0s, onset)`, baseline = that file's holding frames >10 s
from any onset, >=4 legs):

| file | onsets | nc% base | nc% run-up | run-up - base |
|---|---|---|---|---|
| 20260809_2033 | 24 | 1.06% | 68.88% | **+67.82** |
| 20260809_2106 | 38 | 0.26% | 0.00% | -0.26 |
| 20260810_0103 | 31 | 21.67% | 10.56% | -11.11 |
| 20260810_1810 | 27 | 28.20% | 41.69% | +13.49 |
| 20260810_2025 | 74 | 17.37% | 18.05% | +0.68 |
| 20260811_2308 | 25 | 44.15% | 7.66% | **-36.49** |

(6 powered files shown; 6 further files were under-powered.) **Powered bar:
3 worse / 3 better, median +0.21 pp — null.** Both original observations
reproduce, and `20260812_0217` matches them (+68.75), but `2308` and `0103` run
just as hard the other way. **Payout is not systematically commanded into
deteriorating geometry across this fleet; two flights do that and they are not
representative.**

Re-running the core comparison against a **matched calm pre-window**
(`[onset-40s, onset-20s]`, required to be entirely `HOLDING`; 87 windows,
20,041 unique frames, 9 files) rather than the deteriorating run-up:

| leg bin | nc% CALM | nc% EARLY | nc% LATE | EARLY-CALM | LATE-CALM |
|---|---|---|---|---|---|
| 4 | 5.27% | 24.84% | 0.00% | +19.57 | -5.27 |
| 5-6 | 22.86% | 18.23% | 0.98% | -4.63 | -21.88 |
| 7-10 | 16.11% | 32.04% | 1.58% | +15.93 | -14.53 |

**The effect HOLDS** — same sign in all three strata, comparable magnitude
(shrinks in two, grows in one), and the EARLY/LATE contrast survives intact.
Swapping the run-up for a genuinely calm comparator does not rescue the button
hypothesis.

### MECHANISM CANDIDATES

1. **Slack relief (leading).** Paid-out cable relaxes the taut-route constraint;
   the router needs fewer via points and converges. Consistent with mean leg
   count falling 3.99 -> 2.67 across cable bins — though the dose SURVIVES leg
   stratification, so slack relief would have to act beyond simply reducing leg
   count.
2. **Solver transient.** The elevated EARLY non-convergence may partly be the
   router re-converging after a state change, with LATE being nothing more than
   the solver having caught up. The within-episode control argues against this
   being the whole story but does not eliminate it.
3. **Within-episode survivorship.** Later frames exist only in episodes that
   continued. No mechanism was found by which this biases non-convergence, but
   it was not ruled out.

### SCOREBOARD

**SIX correlations killed, one passed** — unchanged in count. Killed at
within-FILE x within-MEMBER: episode duration; via-point-set volatility;
`kink_angle_deg < 35`; `reel_in` winch state; pin-band membership;
ABOVE-the-pin.

**`payout` PASSES and now UPGRADES from association to MECHANISM on the
button-vs-cable question** — protection tracks cable actually paid out, not the
flag, at moderate confidence, with the metres-vs-seconds sub-question parked as
M3.

**`axis` PASSES WEAKENED** — 5/6 powered non-tie cells, median +4.58 pp.
D4b's 8/8 at +18.84 pp is retracted as the headline figure (recorded here for
continuity; established in the preceding entry).

### IMPLEMENTED THIS SESSION — tunable winch speed breaks the collinearity

Because the hard-coded 5.0 is what makes metres and seconds the same variable,
**payout and reel-in speed were made independently adjustable at runtime in this
same session** (SPEED CONTROLS panel, F8; both 0.5-10 m/s, both defaulting to
5.0 so nothing changes until a slider is moved):

- `rov_controller.gd` — `tether_reel_rate_meters_per_sec` is now an `@export`
  alongside the already-exported `tether_pay_rate_meters_per_sec`. The
  `TETHER_REEL_RATE_METERS_PER_SEC` const is gone.
- `tms.gd` — the `LEG_TRACE_REEL_IN_RATE_METERS_PER_SEC` const, a hand-
  maintained MIRROR of that const, is gone. `tms_winch_speed` now reads BOTH
  rates reflectively off the ROV, so the CSV column reports the rate **actually
  in force on that frame** in both winch directions. Without this the column
  would have frozen at 5.0 while the winch ran at whatever the slider said.

**The CSV schema is UNCHANGED — still one `tms_winch_speed` column, still 153
columns.** No new column was needed: `tms_payout_state` already disambiguates
which direction the frame's rate belongs to (`PAYING_OUT` vs `REELING_IN`), so
the single column remains unambiguous.

**For a future session: this is what makes the metres-vs-seconds experiment
possible.** Fly the same scenario twice at different payout speeds — e.g. 1.0
and 5.0 m/s. At a matched 2 s into an episode the slow run has 2 m of cable and
the fast run has 10 m. If non-convergence tracks the 2-vs-10 m split it is
METRES; if both look alike at matched seconds it is TIME. Until such a run
exists, the M3 residue stands and no amount of re-analysis of the existing CSVs
will close it.


## THREE SEPARABLE PHENOMENA (FOLD / FLICKER / ZIGZAG), and the finding that the leg-trace schema is BLIND to one of them (2026-08-20, READ-ONLY analysis of live_flight_20260820_2149.csv)

**Context for a reader with none.** Two live flights on 2026-08-20 chased a
visible tether defect. The first (`live_flight_20260820_2042.csv`) produced a
static folded rope. The second (`live_flight_20260820_2110.csv`) produced a
never-clearing oscillation. The third (`live_flight_20260820_2149.csv`,
113,613 rows / 41,677 frames / 958.6 s) was flown specifically to find out
whether ANYTHING clears that oscillation. It does. But the more important
result is about the instrument.

### THE SCHEMA IS BLIND TO THE ROPE

**`kink_angle_deg` is a property of the ROUTE POLYLINE at a via point.** It is
the angle between the incoming and outgoing legs where the route bends around a
member. It says nothing whatsoever about the shape of the simulated rope
BETWEEN via points.

The pilot reported a loop flickering continuously across frames 30117-31149.
Across that entire span the log reads:

| column | value across all 593 frames / 1,186 rows |
|---|---|
| `kink_angle_deg` | 2 distinct values, 0.268528 .. 0.268532, **std 2e-06** |
| `max_correction_this_iteration` | 1 distinct value, **exactly 0.0** |
| `cumulative_correction_applied_magnitude` | 1 distinct value, **exactly 0.0** |
| `position_delta_magnitude` | 3 distinct, max 0.000002 |
| `leg_correction_magnitude` | 3 distinct, max 0.000002 |
| `solver_iteration_count` | 1 distinct value, 16 |
| `reseed_count` | 1 distinct value (zero reseeds in the span) |
| `converged` | **True on all 1,186 rows** |
| ROV position x / z | **1 distinct value each**, velocity max 0.0000 |
| `tms_commanded_tether_length_meters` | 1 distinct value |
| via-point coordinates | **1 distinct triple** |

Every diagnostic in the file says the system is perfectly still, perfectly
straight and perfectly converged, while the screen shows a rope folding and
flickering.

**"NO SIGNAL IN THE CSV" DOES NOT MEAN "NOTHING IS WRONG."**

**This invalidates an implicit assumption behind the whole investigation to
date: the primary diagnostic could not observe the primary symptom.** Every
prior entry in this log that concluded "no effect", "null", or "does not
reproduce" using `converged` or `kink_angle_deg` as the outcome was measuring
the ROUTE, not the ROPE. Those conclusions are not thereby wrong, but their
scope is narrower than it was written to be: they are statements about route
geometry only. Anything that lives between via points was never in view.

### ONE VIA POINT, 281 METRES OF SURPLUS

Via-point count does not respond to surplus cable. At all. Whole flight,
DEFAULT router, by cable band:

| cable band | frames | mean via pts | max | median slack ratio | median surplus | surplus per via point |
|---|---|---|---|---|---|---|
| <10 m | 1,830 | 0.00 | 1 | 1.00 | 0.00 m | 0.00 m |
| 10-25 m | 4,264 | 0.05 | 1 | 2.14 | 8.49 m | 161.61 m |
| 25-50 m | 1,879 | 0.16 | 1 | 4.67 | 27.37 m | 170.86 m |
| 50-100 m | 9,664 | 0.05 | 4 | 8.50 | 58.60 m | 1095.38 m |
| 100-150 m | 3,684 | 0.60 | 1 | 15.16 | 116.90 m | 195.31 m |
| 150-200 m | 13,135 | 1.16 | 4 | 19.76 | 171.00 m | 146.90 m |
| 200-300 m | 7,221 | 0.43 | 1 | 37.61 | 281.47 m | 653.12 m |

**Mean via-point count never exceeds 1.16 while median surplus climbs from 0 to
281 m.** Surplus per via point runs 147-1095 m. Nothing in the router adds
points as surplus grows, so the entire surplus must be absorbed by the rope
simulation in the spans BETWEEN a fixed, essentially single, via point.

### THREE SEPARABLE PHENOMENA

They look similar on screen and are three different failures.

**FOLD** — the router places a genuinely folded ROUTE. Kink ~130 deg, static,
`converged` True, entry angle == departure angle to 5 decimal places (the rope
reflecting back on itself). **Visible in the CSV.** Cleared by reeling in.
(Established in the 2026-08-20 payout/cable entry above.)

**FLICKER** — the router alternates between MULTIPLE VALID ROUTES. Kink hops
between DISCRETE attractors — approximately **148 deg, 47 deg and 0.1 deg** —
with `converged` True on essentially every frame throughout. **This is not a
convergence failure.** It is a solver that has several fixed points and no
memory of which one it chose on the previous frame. **Visible in the CSV**
(as discrete hopping, not as non-convergence). Cleared by paying out past slack
ratio ~14.

**ZIGZAG** — the rope simulation folding surplus cable between fixed via
points. **INVISIBLE to the schema.** At both pilot-identified zigzag frames the
router is stable and nearly straight: frame 32540 neighbourhood reads
`kink_angle_deg` 0.41 constant (5 distinct values), hop rate 0.0%, one via
point, one distinct coordinate, `converged` True on all 338 rows,
`insert_remove_reason` NONE on all 338 rows, ROV velocity 0.0000, cable one
distinct value — while carrying **52.0 m of surplus on a 2.77 m leg and
123.2 m on a 6.57 m leg**, roughly 175 m of surplus on a ~9.3 m path.
**Nothing tried has cleared it.** It grows and shrinks with the winch because
the surplus does.

### THE ESCAPE — frames 29484-29653, during PAYING_OUT

The first recorded escape from the flicker. Frame by frame, the high state
drops out first, then the middle, leaving only the low:

| frame | kink | cable | ratio | state | |
|---|---|---|---|---|---|
| 29400 | 148.17 | 108.63 | 11.63 | PAYING_OUT | steady high |
| 29484 | 149.43 | 115.63 | 12.38 | PAYING_OUT | |
| 29490 | **46.41** | 116.13 | 12.43 | PAYING_OUT | first drop to MIDDLE |
| 29500 | 149.35 | 116.97 | 12.52 | PAYING_OUT | back to high |
| 29505 | 47.06 | 117.38 | 12.57 | PAYING_OUT | |
| 29516 | 159.48 | 118.30 | 12.66 | PAYING_OUT | back to high |
| 29521 | 47.27 | 118.72 | 12.71 | PAYING_OUT | |
| 29526-29574 | ~46.6-47.4 | | | PAYING_OUT | settled on MIDDLE |
| 29579 | **0.17** | 123.55 | 13.23 | PAYING_OUT | first drop to LOW |
| 29584 | 145.37 | 123.97 | 13.27 | PAYING_OUT | back to high |
| 29589 | 0.27 | 124.38 | 13.32 | PAYING_OUT | |
| 29595 | 46.83 | 124.88 | 13.37 | PAYING_OUT | middle again |
| 29600 | 0.17 | 125.30 | 13.41 | PAYING_OUT | |
| 29610 | 148.57 | 126.13 | 13.50 | PAYING_OUT | |
| 29616 | 0.24 | 126.63 | 13.56 | PAYING_OUT | |
| 29621 | 147.61 | 127.05 | 13.60 | PAYING_OUT | **LAST high excursion** |
| 29626 | 0.09 | 127.47 | 13.65 | PAYING_OUT | |
| 29632+ | 0.08-0.28 | | | PAYING_OUT | **LOW ONLY — CLEARED** |

It cleared **while still paying out** — payout continued to frame ~29689
(cable 132.6 m) and only then went to HOLDING.

**VIA-POINT COUNT DID NOT CHANGE: 1 before, 1 after, one coordinate
throughout. This is NOT a topology change.** What changed is the slack ratio,
crossing out of the 2-5 band (worst) and past ~14 into the calm regime.

Why flight 2110 never escaped: it was parked at **slack ratio 4.17** with the
cable **frozen at 43.72 m** for the last 150 s of the flight. Dead centre of
the bad band with no cable movement, so the route ambiguity was permanent and
nothing the solver could do internally would resolve it. The escape is not
something clever done to the solver — it is outrunning the ambiguity by adding
enough cable that the folded solutions stop being feasible.

**THIS IS N=1.** One escape, in one flight, on one member. It is consistent
with the slack dose curve and with 2110's failure to escape, but it rests on a
single instance and should be treated that way.

### DISCRIMINATOR NOTE — and a trap to guard against

Flight 2110's flicker discriminator was `correction_local_dominant_axis`
change-rate (63% in the flicker vs 0.1% when calm). **That column is 92.1% NULL
on DEFAULT and 98.2% NULL on NEW_SOLVER in flight 2149** — populated only on
frames 43048-45647. The discriminator was simply unavailable.

Replacement, used throughout this entry:

```
hop_rate = fraction of consecutive logged frames where |delta kink_angle_deg| > 20 deg
```

Cross-validated against flight 2110's known cases:
- 2110 known flicker window (frames 76088-79068): **60.7%**
- 2110 known calm span (frames 44000-54000): **0.0%**

**THE TRAP, recorded so it is never repeated: `NaN != NaN`.** A naive change
detector of the form `(series != series.shift())` returns **True on every row of
an all-NULL block**, reporting a 100% change rate on data that contains no
values at all. This produced a false positive on every block of flight 2149
before it was caught. **Any future block-rate metric must either fill nulls
before comparing or report the non-null count alongside the rate.**

### SHELL PIN — holds, but not on a fixed axis; and the "36-degree floor" is RETRACTED

**96.00% of member rows flight-wide (20,792 of 21,658) carry at least one axis
margin at exactly `-0.350000`** — the placement shell (`tether_tube_radius`
0.05 + `CROSSING_DETECTION_MARGIN_METERS` 0.30). The pin is essentially
universal.

**But WHICH axis is pinned changes with approach geometry.** `margin_z` alone is
pinned on 79.21% of rows under 10 m range and **0.00%** of rows beyond 20 m; at
52 m range it is `margin_x` that reads exactly -0.35 while `margin_z` reads
0.1067. **A test that checks only `margin_z` will miss the pin entirely at
range.**

**RETRACTION: the "36-degree floor" is NOT a constant.** It was recorded from
the close-in 10.5 m geometry. At 52 m range on a multi-leg chain the kink is
**18.91 deg**. The durable claim is that the shell imposes a **non-zero
geometric floor** on kink that slack cannot remove — not that the floor equals
any particular value. The value depends on the local path geometry the detour
is embedded in and on how many legs the chain carries.

### HUD / LOG MISMATCH — now observed twice

| frame | HUD kink | logged kink |
|---|---|---|
| 43569 | 36.8 deg | **18.91 deg** (all rows) |
| 18322 (flight 2110) | 83.4 deg | **17.1 deg** |

**Anchor frames for analysis are being chosen from the HUD readout.** What that
readout actually aggregates — which router, which leg, which time window, and
whether it lags the logged frame index — **is not established.** Until it is,
a HUD-sourced frame number should be treated as approximate and the
surrounding window inspected rather than the exact frame.

### DATA QUALITY — degraded control input for this whole flight

The gamepad right stick was dead. **35 `[GAMEPAD] Right stick reports no
movement -- check the controller's Mode LED` warnings** across the session log.
The consequence is visible in the data: heading took effectively **two values
for the entire flight** — 126.70 deg on 30,607 frames and 155.66 deg on 9,769
frames (plus 0.00 on 438). Across frames 18000-27000 heading has exactly ONE
distinct value and a span of 0.00 deg, while translation still worked.

Nothing is invalidated by this — the escape was winch-driven with the ROV
stationary — but **the member and axis findings in this entry come from only
TWO approach headings and must not be generalised across approach angles.**

### WHAT THIS MEANS FOR THE NEXT SESSION

The schema gap is the actionable item. Two of the three phenomena above are
either invisible (ZIGZAG) or only incidentally visible (FLICKER, as discrete
kink hopping rather than as anything named). Closing it requires measuring rope
shape BETWEEN via points, which is what Stage 25 of
`LEG_TRACE_TRACKER_SPEC.md` addresses.


## Stage 25 REFUTED as a zigzag detector — the rope_* columns are a geometric restatement of SLACK RATIO; plus the clearance "discontinuity" resolved as the wrap transition (2026-08-21, READ-ONLY analysis)

**Context for a reader with none.** Stage 25 (commit `b117001`, spec section
"Stage 25" in `LEG_TRACE_TRACKER_SPEC.md`) added eight `rope_*` columns to the
leg-trace CSV to make a pilot-visible ZIGZAG observable, because
`kink_angle_deg` is a property of the ROUTE POLYLINE at a via point and is
structurally blind to rope shape BETWEEN via points. The columns were designed,
implemented, verified behaviour-neutral, shipped, and then **refuted as a zigzag
detector two days later** by calibration against pilot-labelled frames. This
entry records the refutation and the reasoning, because the reasoning is the
part worth keeping.

**The implementation is NOT being reverted.** The columns are correct
measurements of what they actually measure, the implementation is
behaviour-neutral (proven by a join-based before/after comparison with a
same-binary control) and its cost is below the measurement noise floor. What is
retracted is the CLAIM that they detect zigzagging.

Data: `live_flight_20260821_0922.csv` (126,895 rows, 161 columns, frames
9440-72098, elapsed 159.4-1203.9 s, cable 2.00-45.17 m). Frame-level, DEFAULT
router: 43,934 frames, of which 33,709 are wrapped (via point present).

### STAGE 25 IS REFUTED AS A ZIGZAG DETECTOR

**The columns measure slack, expressed geometrically.** Spearman correlations
across all 33,709 wrapped frames:

| column | vs SLACK RATIO | vs CLEARANCE |
|---|---|---|
| `rope_arc_length_meters` | **+0.7912** | — |
| `rope_max_sagitta_meters` | **+0.6654** | — |
| `rope_total_turning_deg` | **+0.6418** | +0.0699 |
| `rope_max_segment_angle_deg` | **+0.6132** | +0.0504 |
| `rope_arc_chord_ratio` | **+0.5318** | +0.0018 |
| `rope_inflection_count` | **+0.5254** | — |

Every column is strongly tied to slack ratio and essentially independent of
clearance.

**THE DECISIVE TEST — the matched-slack control.** Pilot-labelled
WRAPPED+CLEAN frame **17844** carries slack ratio **1.063**, while the three
labelled WRAPPED+ZIGZAG frames carry 2.37, 5.55 and 5.78. On raw values the
columns separate them perfectly. Compared instead against the **1,422 wrapped
frames in its own slack band (ratio 0.9-1.3)**:

| column | CLEAN 17844 | band median | band p10 | band p90 | CLEAN percentile |
|---|---|---|---|---|---|
| `rope_max_segment_angle_deg` | 28.970 | **28.970** | 26.647 | 29.211 | 52.3% |
| `rope_total_turning_deg` | 164.302 | **164.301** | 131.071 | 165.664 | 62.0% |
| `rope_arc_chord_ratio` | 1.084 | **1.084** | 1.021 | 1.084 | 39.3% |
| `rope_max_sagitta_meters` | 0.669 | **0.669** | 0.295 | 0.669 | 41.6% |

**The band medians equal the clean frame's values to three decimal places.**
17844 is the exact median of its own slack band on every column. The columns do
not single it out as clean — they report its slack.

**`rope_inflection_count` — the column the entire stage was designed around —
is refuted outright, with an overlap in the WRONG direction:**

```
WRAPPED + CLEAN   17844 :  5
WRAPPED + ZIGZAG  24739 :  4     <-- FEWER inflections than the clean frame
WRAPPED + ZIGZAG  49505 :  6
WRAPPED + ZIGZAG  44052 : 11
```

**AT SCALE.** The best separator on the labelled set is
`rope_max_segment_angle_deg` with a threshold near 47 deg (midway between CLEAN
28.97 and the lowest ZIGZAG 65.48). Applied to all 33,709 wrapped frames it
classifies **32,257 (95.69%) as zigzagging** — not credible. Broken down, it is
a **step function on slack ratio at ~1.25**, not a shape classifier:

| slack ratio band | wrapped frames | classified ZIGZAG |
|---|---|---|
| <1.25 | 1,383 | **0.00%** |
| 1.25-1.5 | 3,682 | 98.13% |
| 1.5-2 | 244 | 100.00% |
| 2-3 | 3,798 | 100.00% |
| 3-5 | 1,065 | 100.00% |
| 5-7 | 23,537 | 100.00% |

By clearance band within wrapped frames it is flat and noisy by comparison
(0.0-0.3: 98.99%, 0.3-0.4: 69.33%, 0.4-0.5: 99.98%, 0.5-0.6: 99.97%) — no trend.

**AND THE BLUNT POINT: slack ratio was already available before Stage 25
existed**, as `leg_allocated_length / leg_straight_line_distance`, both columns
present in the schema since long before. Stage 25 did not add a new observable;
it added a more expensive geometric re-derivation of one already logged.

### WHY THE FIRST CALIBRATION LOOKED LIKE IT WORKED — a two-layer confound

This is the methodological lesson and it is the reason this entry exists.

**LAYER 1 (2026-08-20 calibration).** The original ground truth had **every**
ZIGZAG frame wrapped on a member and **every** CLEAN frame free of the
structure. The columns therefore could not be distinguished from "does this
frame have a via point at all": the detector `rope_inflection_count >= 2`
agreed with via-point presence on **94%** of frames and fired on **99.99%** of
wrapped frames, classifying **85%** of that flight as zigzagging. The six
zigzag anchors sat at percentiles 23.5-83.4 among wrapped frames — entirely
undistinguished.

**LAYER 2 (2026-08-21 calibration).** Frame 17844 was flown and labelled
specifically to break Layer 1: WRAPPED, clearance 0.36 m, rope visibly clean.
It did break it. And in doing so it revealed a **second confound underneath** —
the only clean-wrapped frame obtainable was also the **tautest** frame in the
labelled set (ratio 1.063 against 2.37-5.78). Removing the via-point confound
exposed a slack confound that had been hidden behind it.

**THE REFUTATION DOES NOT REST ON ONE FRAME.** Recording this explicitly so the
finding is not later dismissed as n=1. It rests on three independent legs:

1. the **matched-slack control**, which uses **1,422** comparison frames, not one;
2. the **correlations**, computed over **33,709** wrapped frames;
3. the **95.69% prevalence** at scale, which no plausible threshold repairs.

Frame 17844 was necessary to find the problem. It is not what proves it.

**The general lesson:** when a labelled set separates perfectly on the target
column, check whether it also separates perfectly on a nuisance variable. Here
it separated on THREE (via-point presence, slack ratio, clearance) and the
target column was the least explanatory of them.

### CLEARANCE: NO DISCONTINUITY — IT IS THE WRAP TRANSITION

The pilot reported `live_clearance_meters` jumping from ~1.2 to ~0.55 with
nothing in between, and zigzagging starting as soon as it dropped below ~1.2.

**There is no gap.** Measured across 43,934 frames:

| clearance band | frames | share |
|---|---|---|
| 0.30 - 0.60 m | 31,246 | 71.12% |
| **0.60 - 1.15 m** | **1,003** | **2.28%** |
| 1.15 - 1.80 m | 9,751 | 22.19% |

Every 0.02 m sub-bin between 0.40 and 1.40 m is populated. The **largest gap
between consecutive observed values** anywhere in 0.55-1.30 m is **0.0214 m**,
across 3,518 distinct values. It is a **sparsely-occupied transit band**, not a
discontinuity — the rope crosses it fast enough to look instantaneous.

**The bimodality either side of it IS the wrap state:**

| | n | p05 | median | p95 |
|---|---|---|---|---|
| WRAPPED (nvia>=1) | 33,709 | 0.320 | **0.466** | 0.560 |
| UNWRAPPED (nvia=0) | 10,225 | 1.171 | **1.522** | 1.777 |

**Frame-to-frame jumps** greater than 0.3 m occur on **56 of 43,934 frames
(0.127%)**; greater than 0.5 m on 7; greater than 1.0 m on 2. At those jumps
`nvia` changed in only **16.1%** and `member_id` in **12.5%** — so most large
jumps are the nearest-point clearance MEASUREMENT moving as the rope shifts,
not a topology change.

**"Zigzag starts below 1.2 m" resolves as: below ~1.2 m the tether is WRAPPED.**
Within wrapped frames, clearance carries essentially no information about
severity — Spearman(`rope_max_segment_angle_deg`, clearance) = **+0.0504**,
against **+0.6132** for slack ratio. (The −0.3055 seen over ALL frames is just
the wrap-state split reappearing.)

### THE 0.466 m CLEARANCE MODE IS UNEXPLAINED — OPEN

Three of the four wrapped clearance modes land **exactly** on the shell
constants:

| observed mode | frames | matches |
|---|---|---|
| 0.208 / 0.212 m | 460 / 220 | correction shell **0.20** = `tether_tube_radius` 0.05 + `ROPE_VISUAL_STANDOFF_METERS` 0.15 |
| 0.353 / 0.355 m | 2,321 / 979 | placement shell **0.35** = `tether_tube_radius` 0.05 + `CROSSING_DETECTION_MARGIN_METERS` 0.30 |
| 0.555 / 0.560 m | 3,202 / 893 | **0.55** = both shells stacked (0.35 + 0.20) |
| **0.466 m** | **15,662** | *** NOTHING *** |

**The DOMINANT mode — 0.466 m, 15,662 frames, 36% of the entire flight —
matches no combination of the known constants.** It is where the rope actually
sits most of the time.

Recorded as **OPEN and unexplained**. No fit is speculated here deliberately:
three neighbouring modes land on constants to within 5 mm, so a fourth standing
apart is likely to mean something specific rather than to be noise.
**This is the single most worthwhile thing to chase in source next.**

### SLACK RATIO IS THE CONTROL VARIABLE — three findings converge

Three independent investigations now point at the same lever:

1. **The FOLD** is a band phenomenon peaking at slack ratio **2-5** (inverted-U;
   low below ~1.25 and, contrary to the first flight's reading, low again above
   ~10 — see the 2026-08-20 three-phenomena entry).
2. **The FLICKER escape** was achieved by paying out past slack ratio **~14**
   (frames 29484-29653, cable 116->128 m, during PAYING_OUT). Flight 2110 never
   escaped because it sat parked at ratio 4.17 with the cable frozen.
3. **The lateral orbit "improvement"** (2026-08-21) was slack ratio
   **5.78 -> 3.86**, achieved incidentally by flying OUT to 10.2 m range — the
   straight-line distance grows while cable length is fixed, so the ratio falls.

**The orbit itself is NOT a mechanism.** Measured about the member centre the
flight contains **1,160.7 deg of cumulative angular travel (~3.2 laps)**, with
the main sweeps at frames 36000-38000 (~385 deg) and 45000-48000 (~224 deg).
Across the second orbit the rope improved and the columns recorded it —
`rope_total_turning_deg` fell 738.2 -> 255.4 and `rope_max_segment_angle_deg`
157 -> 77 — but **coming back in undid it worse than before**: at frame 47941,
range 1.04 m, ratio 6.18, turning **736.6**, max segment **178.7**. Range, and
therefore ratio, is doing the work; circling is not.

### SUPPORTING FINDINGS RECORDED THIS SESSION

**HUD kink formula CONFIRMED.** The HUD's `KINK` readout is

```
max(kink_angle_deg, rope_max_segment_angle_deg)
```

Mean absolute error **0.014 deg** across the seven anchors of this flight
(1.015 deg across the ten anchors of the previous one). **Both historical
"HUD vs log kink mismatch" puzzles are now closed** — they were frames where
the ROUTE was straight but the ROPE was sharply bent, and the HUD was correctly
showing the rope. Frame 44052 is the clearest case: `kink_angle_deg` 0.3 while
the HUD read 156.8.

**The Stage 25 gap this exposes:** the per-leg spans **exclude the via-point
vertex** (it is a span endpoint, and the angle formula needs an interior index).
So the turn AT a via point is measured only by `kink_angle_deg`, and turns
between via points only by `rope_max_segment_angle_deg`. **No single logged
column reports the rope's true worst bend — take `max()` of the two** until a
column exists.

**HUD MEMBER LABEL IS UNRELIABLE — do not use it as ground truth.** Wrong on
two consecutive calibrations. This flight logged **all four** wrapped anchors as
`TMS TopFrameCollision` while the HUD showed PostFrontLeft / PostBackRight. For
scale, `TMS PostFrontLeftCollision` has **70 rows** and
`TMS PostBackRightCollision` **294 rows** in the entire 126,895-row flight,
against 35,697 for TopFrameCollision.

**HUD COLUMN COUNT is a stale hard-coded literal.** `hud_telemetry.gd:760`
reads `"TRACKER: ACTIVE (103 cols)"` — a literal, not derived, last hand-updated
2026-08-12, understating the real schema by **58** (103 vs 161). Cosmetic only;
the CSV is correct. Not fixed.

**F9 TOGGLE HAZARD.** Pressing F9 twice turns leg-trace logging off and back on;
the OFF branch clears `_leg_trace_csv_path`, so the ON branch auto-generates
`user://leg_trace_runtime_<unix>.csv` and **the launch-supplied path is silently
forgotten**. Documented intended behaviour (never clobber a previous session's
CSV), but the side effect is that the operator's requested location is lost with
no way to restore it from inside the running session. On 2026-08-21 this split a
flight across two files and cost about one second of logging.

### WHAT WOULD SETTLE IT

**A clean-wrapped frame at HIGH slack** — via point present, clearance < 0.6 m,
slack ratio > 4, and the rope visibly clean. **Every clean-wrapped example
obtained so far is taut** (ratio ~1.06).

- If such a frame exists and reads LOW on the rope columns, Stage 25 is
  vindicated after all and the threshold can be set from it.
- If it exists and reads HIGH, the refutation is confirmed independently.
- **If such a frame genuinely cannot be produced — if at high slack the rope
  always folds — that is itself the finding**: slack ratio predicts the fold
  without any shape column, and Stage 25 is not merely refuted but unnecessary.

### STATUS OF THE STAGE 25 CODE

**KEPT, NOT REVERTED.** The eight columns remain in the schema (161 columns
total). They are correct measurements of what they measure; the implementation
is behaviour-neutral (proven, not asserted — join-based before/after comparison
with a same-binary control, zero differing columns beyond wall-clock
nondeterminism); the FPS cost is below the run-to-run noise floor (55.71 vs
55.44 median, stdev 0.29-0.37). What is withdrawn is the interpretation, not the
data.

---

## The 0.466 m recommendation is WITHDRAWN; shell "modes" re-tested against duration weighting (2026-08-21, READ-ONLY analysis)

Read-only re-analysis of all 21 `live_flight_*.csv` in the repo root
(1,313,696 member-rows, 8,004.7 logged seconds). No source touched, no columns
added. Time base is the real `elapsed_time_seconds` column — nothing was
reconstructed from frame index. Every window below is in SECONDS.

### WITHDRAWAL — the 0.466 m mode is a parked-ROV coordinate

The previous entry recorded the 0.466 m clearance mode as OPEN, "the DOMINANT
mode ... where the rope actually sits most of the time", and called it **"the
single most worthwhile thing to chase in source next."** **That recommendation
is withdrawn.** It is not a rope geometry. It is one number the ROV sat on
while parked.

Measured, in `live_flight_20260821_0922.csv`, member `TMS TopFrameCollision`:

| quantity | measured |
|---|---|
| rows at exactly 0.466214 | 15,307 (15,669 in the 0.001 m bin; log recorded 15,662 — confirmed) |
| distinct ROV positions producing them | **1** (one 0.01 m cell) |
| ROV net displacement across all 15,307 rows | **0.000021 m** — 21 micrometres |
| episodes contributing | **1** (episode 5013) |
| elapsed span | 382.21 s — the "382 seconds" is real, and is the whole finding |
| continuous dwell in that one cell | 385.2 s |
| occurrences in flights 0808 / 2149 / 2110 | **0 / 0 / 0** at the exact value (0 / 2 / 12 rows at 0.001 m bin width) |

The confirmatory case behaves identically. In `live_flight_20260820_2110.csv`,
member `TMS PostFrontLeftCollision`, value 0.431665: **43,308 rows** (the
recorded count, exactly), **1** distinct position cell, ROV net displacement
**0.000000000 m**, **1** episode, 253.84 s span, 254.0 s dwell, and zero
occurrences in 0922. Two flights, two different parked coordinates, the same
artifact. Neither number means anything about the tether.

### METHOD RULE — duration masquerades as structure

**A frame-count histogram counts sitting still as data.** A parked ROV emits
tens of thousands of identical rows and manufactures a mode with no geometric
content. Any clearance histogram weighted by rows is a histogram of where the
pilot rested. This is not a small correction: the two artifacts above are
58,615 rows, 4.5% of the entire corpus, from **two** ROV positions.

**The obvious fix does not work, and this is worth recording.** The definition
tried first was: episode = maximal run of consecutive rows moving < 0.01 m
between rows; STATIC = episode path length < 0.05 m AND duration >= 5.0 s.
**Under that definition both known artifacts survive 100% intact** —
15,307/15,307 and 43,308/43,308 rows retained, zero removed. The reason is that
the 0.01 m step threshold never breaks the run during a slow approach, so the
glide-in and the park merge into a single episode: episode 5013 accumulates
0.1853 m of path over 387.97 s, all of it in the first 39 s, and then 349 s of
absolute stillness — but the episode as a whole fails the 0.05 m path test.
Substituting net displacement for path length also fails (0.0961 m and
0.0566 m). **Episode-level classification cannot separate an approach from a
park**, because it averages them.

**What works is position, not episodes.** Two filters pass the controls:

- **Cell-dwell:** segment the timeline into runs occupying the same 0.01 m ROV
  cell; a run of >= 5.0 s is PARKED. Both artifacts collapse to **0 of 15,307**
  and **0 of 43,308**.
- **Distinct-position weighting:** count each (member, 0.01 m cell) pair once.
  Both artifacts collapse to **1 count each**.

Corpus-wide, cell-dwell marks parked frames in 12 of 20 non-empty flights;
the specified episode-path rule marked static time in only 3, and missed both
known artifacts. **The episode-path definition is refuted as an artifact
filter and should not be reused.**

### SHELL MODE VERDICT — the mode table does not survive, but a real constant appears

Re-testing the three shell-constant modes with `member_id=NONE` excluded
(byte-identical between routers) and with distinct-position weighting, against
a local background estimated over +/- 10 bins rather than inside the mode
window:

| mode | claimed constant | ratio to local background (all flights, cell-weighted) | z | verdict |
|---|---|---|---|---|
| 0.208 / 0.212 | 0.05 + 0.15 correction shell | **0.71** | **-8.74** | **REFUTED** — below background |
| 0.353 / 0.355 | 0.05 + 0.30 placement shell | 1.14 | +1.37 | **AMBIGUOUS** — not significant |
| 0.555 / 0.560 | both shells stacked | 1.27 | +3.78 | **WEAK** — small but consistent |

An earlier pass of this same analysis reported all three as SURVIVING. That
pass was wrong and the error is instructive: it searched for the peak bin
*inside* a 3-6 bin window and reported where the argmax landed. **A flat
distribution always yields a peak bin under that procedure.** Widened to 23-25
bins under distinct-position weighting, the histograms around 0.353 and 0.555
are flat to within counting noise (bin counts 28-56 across 25 bins). The
apparent modes were the window, plus dwell.

Restricted to flight 0922 alone — the flight the original mode table came
from — 0.353/0.355 does reach ratio 2.22 (z = +5.12) and 0.555/0.560 reaches
1.46 (z = +4.15). **These are flight-specific, not corpus-wide.** One flight is
not enough to call a constant.

**The one thing that does survive is not in the table.** There is a sharp spike
at **exactly 0.200000 m** — the correction shell value itself, not the
0.208/0.212 band:

- 8,943 rows, **3,636 of them un-parked**
- **563 distinct (member, position) cells**
- **295 distinct episodes**, **9 flights**, **13 members**
- bin density 726 cells against a local background of ~180

That is drawn from hundreds of positions across nine separate flights, so it is
not duration and not one park. Clearance is **not** hard-clamped there —
5.67% of member-rows fall below 0.200000, minimum 0.066526 — so it reads as a
strong attractor at the constant, not a floor. **The shell constant shows up at
the constant, not offset 8-12 mm above it.** The 0.208/0.212 band was the
offset artifact of dwell weighting on a steeply rising distribution.

### MEMBER SPECIFICITY — not established, in either direction

Inside the narrow mode windows the peak centres spread 0.0040 / 0.0020 /
0.0040 m across members, which meets or exceeds the 0.002 m criterion — but
that spread **saturates the window** (the windows are only 5, 3 and 6 bins
wide), so it measures the window, not the data. Widened, the peak spread grows
to 0.021 / 0.018 / 0.012 m, which is what a flat histogram does: the argmax
wanders. The window-restricted mean spread is 0.0011 / 0.0006 / 0.0011 m,
*below* the criterion.

**These disagree, and the honest conclusion is that member specificity cannot
be decided from this test.** For 0.353 and 0.555 the cell-weighted
distributions are too flat to locate a centre per member at all. The 0.200000
spike is the exception and points the other way: it is an exact shared value
across all 13 members, which is what a genuine global constant looks like.

Logged as ambiguous, not as a finding.

### CONSISTENCY CHECK — the surface column is not independent

`live_clearance_surface_meters` = `live_clearance_meters` - 0.050000000 on
**all 1,313,696 rows, zero exceptions**, to within 1e-6. Every histogram
reproduces exactly, shifted 0.05 m down, as expected. **This confirms nothing**
— the column is an arithmetic restatement and carries no independent
information about the geometry. Recorded so it is not mistaken for
corroboration later.

### WHAT THIS DOES AND DOES NOT LICENSE

- The 0.466 m mode needs no source investigation. It is a parked coordinate.
- The `0.208 / 0.212` row of the previous mode table is withdrawn.
  `0.353 / 0.355` and `0.555 / 0.560` are downgraded from "land exactly on the
  shell constants" to "present in flight 0922, not established corpus-wide."
- The exactly-0.200000 attractor is new, robust to both filters, and is the
  only shell-constant claim currently supported by the data.
- Nothing here says the shells are absent from the physics. It says the
  **evidence previously offered for them was dwell time**, and that only the
  0.20 correction shell leaves a signature that survives removing it.

---

## CLOSEOUT — tether investigation PAUSED (2026-09-20)

**Status: PAUSED, NOT ABANDONED.** No hypothesis is closed out by this entry and
nothing below is a retraction. Work stops here because the next block of effort
moves to game-world build work (subsea structures, seabed/sea environment, fault
diagnostics, and an ROV model import). This entry is written so that a reader who
opens *only this section* has everything needed to restart the investigation
without consulting another file.

Repo state at closeout: branch `tether-taut-route-solver`, HEAD `ccb84aa` at the
time this entry was drafted. No source code, routing rule or CSV column was
changed by the closeout.

### THE THREE SEPARABLE PHENOMENA

They look alike on screen and are three distinct failures. (Full derivation:
"THREE SEPARABLE PHENOMENA" entry, 2026-08-20.)

- **FOLD** — the ROUTER places a genuinely folded route. Kink ~130 deg, static,
  `converged` True, entry angle == departure angle to 5 dp. **Visible in the
  CSV.** Cleared by reeling in.
- **FLICKER** — the router alternates between MULTIPLE VALID ROUTES, hopping
  between discrete kink attractors (~148 deg / ~47 deg / ~0.1 deg) with
  `converged` True throughout. Not a convergence failure — a solver with several
  fixed points and no memory of which one it chose on the previous frame.
  **Visible in the CSV** as discrete hopping. Cleared by paying out past slack
  ratio ~14.
- **ZIGZAG** — the ROPE SIMULATION folding surplus cable between fixed via
  points. **INVISIBLE to the schema.** At both pilot-identified zigzag frames the
  router is stable and near-straight (one via point, one distinct coordinate,
  `converged` True on all rows, ROV velocity 0.0000) while carrying ~175 m of
  surplus on a ~9.3 m path. **Nothing tried has cleared it.**

### THE CONTROL VARIABLE

**slack ratio = `leg_allocated_length` / `leg_straight_line_distance`.**

This is the variable everything else tracks. It was available in the schema long
before Stage 25 existed. Mean via-point count never exceeds 1.16 while median
surplus climbs from 0 to 281 m, so the whole surplus is absorbed by the rope in
the spans between a fixed, effectively single, via point — which is precisely
where the route-level columns measure nothing.

### STAGE 25 — BUILT, VERIFIED, REFUTED AS A ZIGZAG DETECTOR, KEPT

The eight `rope_*` columns (154-161 of 161) were built to make the ZIGZAG
observable. They do not.

- **Refuted as a zigzag detector.** Spearman correlation with slack ratio runs
  **+0.53 to +0.79** across 33,709 wrapped frames; with clearance, **+0.00 to
  +0.07**. They are a geometric restatement of slack ratio, not a shape measure.
- In the decisive matched-slack control the one pilot-labelled WRAPPED+CLEAN
  frame (17844) is the **exact median of its own slack band on every column**,
  band medians equal to its values to three decimal places, n=1,422.
- `rope_inflection_count` — the column the stage was designed around — overlaps
  in the **wrong direction** (CLEAN 5 vs ZIGZAG 4, 11, 6). At scale the best
  threshold fires on **95.69%** of wrapped frames and is a step function on slack
  ratio at ~1.25.
- **THE CODE AND THE SPEC SECTION ARE KEPT DELIBERATELY. DO NOT REVERT EITHER.**
  The columns are correct measurements of what they actually measure; the
  implementation is behaviour-neutral (proven by a join-based before/after
  comparison against a same-binary control, zero differing columns beyond
  wall-clock nondeterminism); the FPS cost is below the run-to-run noise floor
  (55.71 vs 55.44 median, stdev 0.29-0.37). **What is withdrawn is the
  interpretation, not the data.** `LEG_TRACE_TRACKER_SPEC.md`'s Stage 25 section
  carries the same REFUTED/KEPT banner at its head.

### THE 0.466 WITHDRAWAL AND THE SHELL-MODE VERDICTS

- **The 0.466 m clearance recommendation is WITHDRAWN.** It is a parked-ROV
  coordinate: 15,307 rows from ONE position, 21 micrometres of motion, 382 s of
  stillness. It needs no source investigation. Flight 2110 carries the identical
  artifact at 0.431665 (43,308 rows, exactly zero net motion).
- Shell-mode verdicts, re-tested with `member_id=NONE` excluded, distinct-position
  weighting, and a local background estimated over +/- 10 bins rather than inside
  the mode window:

  | mode | claimed constant | ratio to local background | z | verdict |
  |---|---|---|---|---|
  | 0.208 / 0.212 | 0.05 + 0.15 correction shell | 0.71 | -8.74 | **REFUTED** — below background |
  | 0.353 / 0.355 | 0.05 + 0.30 placement shell | 1.14 | +1.37 | **AMBIGUOUS** — not significant |
  | 0.555 / 0.560 | both shells stacked | 1.27 | +3.78 | **WEAK** — small but consistent |

  0.353 and 0.555 reach significance **only within flight 0922** (ratio 2.22 /
  z +5.12 and 1.46 / z +4.15). One flight is not enough to call a constant.
- **The one real spike is at EXACTLY 0.200000 m** — the correction shell value
  itself, not the 0.208/0.212 band: 8,943 rows (3,636 un-parked), **563 distinct
  (member, position) cells, 295 distinct episodes, 9 flights, 13 members**, bin
  density 726 against a local background of ~180. Clearance is not hard-clamped
  there (5.67% of member-rows fall below it, minimum 0.066526), so it reads as a
  strong attractor at the constant, not a floor. The 0.208/0.212 band was the
  offset artifact of dwell weighting on a steeply rising distribution.
- Member specificity is **undecidable** from that test, and the narrow-window
  spread figure must not be quoted — it saturates its own window.
- `live_clearance_surface_meters` = `live_clearance_meters` - 0.05 on all
  1,313,696 rows, zero exceptions. It is an arithmetic restatement and **confirms
  nothing**; do not mistake it for corroboration.

### THE 0.200000 ATTRACTOR FOLLOW-UP — NOT RUN

A follow-up task to chase the exactly-0.200000 attractor to its source was
anticipated after `ccb84aa`. **At closeout it had produced no commit, no log
entry and no artifact**, and the reflog shows `ccb84aa` as the tip with no
successor. The attractor therefore stands exactly as recorded above: **the only
shell-constant claim currently supported by the data, source not yet
identified.** That is the first thing to pick up on resumption.

### THE OPEN EXPERIMENT — UNRESOLVED

**A clean-wrapped frame at HIGH slack.** Via point present, clearance < 0.6 m,
**slack ratio > 4**, and the rope visibly smooth. Every clean-wrapped example
obtained so far is taut (ratio ~1.06), so the decisive comparison has never been
made.

- If such a frame exists and reads LOW on the `rope_*` columns, Stage 25 is
  vindicated after all and a threshold can be set from it.
- If it exists and reads HIGH, the refutation is confirmed independently.
- **If it genuinely cannot be produced — if at high slack the rope always folds —
  that is itself the finding**: slack ratio predicts the fold with no shape column
  at all, and Stage 25 is not merely refuted but unnecessary.

This experiment is the single highest-value thing left undone.

### THE VALIDATED ANALYSIS METHOD — USE THIS, NOT THE OBVIOUS ONE

A frame-count histogram counts sitting still as data. A parked ROV emits tens of
thousands of identical rows and manufactures a mode with no geometric content —
two ROV positions alone account for 58,615 rows, 4.5% of the whole corpus.

- **PARKED := cell-dwell >= 5.0 s.** Segment the timeline into runs occupying the
  same 0.01 m ROV cell; a run of >= 5.0 s is PARKED. Collapses both known
  artifacts to **0 of 15,307** and **0 of 43,308**.
- **Weight by distinct (member, 0.01 m cell) pairs**, counted once each. Collapses
  both artifacts to **1 count each**.
- **EPISODE-LEVEL FILTERING DOES NOT WORK — do not reuse it.** The definition
  tried first (episode = maximal run of consecutive rows moving < 0.01 m between
  rows; STATIC = episode path length < 0.05 m AND duration >= 5.0 s) left **both
  known artifacts 100% intact** — 15,307/15,307 and 43,308/43,308 retained, zero
  removed. The 0.01 m step threshold never breaks the run during a slow approach,
  so the glide-in and the park merge into one episode and the episode-level test
  averages them together. Substituting net displacement for path length fails
  identically. Corpus-wide, cell-dwell marks parked frames in 12 of 20 non-empty
  flights; the episode-path rule marked static time in only 3 and missed both
  known artifacts.

### INSTRUMENT QUIRKS THAT SURVIVE THE PAUSE

- **The schema cannot see the ZIGZAG.** Every prior conclusion of "no effect",
  "null" or "does not reproduce" that used `converged` or `kink_angle_deg` as the
  outcome was measuring the ROUTE, not the ROPE. Those conclusions are not thereby
  wrong, but their scope is narrower than it was written to be.
- **`converged` is a FRAME-level flag both routers share**, not a per-router
  outcome. Any DEFAULT-vs-NEW_SOLVER comparison built on it is refuted at source.
- **`ROPE_POINT_COUNT` is 27 for the whole tether at every length.** A zigzag
  finer than roughly two point spacings is invisible to the `rope_*` columns
  because it is invisible to the rope simulation itself. At 300 m of cable the
  spacing is ~11.5 m. A null result there means "not resolvable", NOT "not
  present". `rope_span_point_count` is logged on every row so this can be checked
  rather than assumed.
- **F9 toggle hazard.** Pressing F9 twice turns leg-trace logging off and back on;
  the OFF branch clears `_leg_trace_csv_path`, so the ON branch auto-generates
  `user://leg_trace_runtime_<unix>.csv` and the launch-supplied path is silently
  forgotten, with no way to restore it from inside the running session. On
  2026-08-21 this split a flight across two files.
- **Column count varies across the corpus** — 88 to 161 columns depending on
  flight date; only the three 2026-08-21 flights and the two 2026-09-12 flights
  carry the full 161. Index by column NAME, never by fixed position, when pooling
  files.

### WHAT IS NOT CLAIMED

Nothing here says the correction/placement shells are absent from the physics. It
says the evidence previously offered for them was dwell time, and that only the
0.20 correction shell leaves a signature that survives removing it. The ZIGZAG
remains unexplained and uncleared.
