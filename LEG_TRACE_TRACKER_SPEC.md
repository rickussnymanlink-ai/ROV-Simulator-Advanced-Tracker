# Leg-Trace Diagnostic Tracker — Master Spec

Durable design reference for the `--leg-trace` / `--leg-trace-csv` diagnostic
system, built for OPEN ITEM #1 (Manifold settling flicker) but generally
useful for OPEN ITEM #2 and future tether investigations. Companion to
`TETHER_INVESTIGATION_LOG.md` — that file logs what was tried and found;
this file specifies what the tracker itself captures and why.

Designed 2026-08-06, tether-taut-route-solver branch. IMPLEMENTED
2026-08-06/07, all 5 core stages plus follow-on fixes, each its own
commit, each preceded by a regression battery proving zero behavior
change with the flag off, per this file's own staging plan:

- Stage 1 (Foundation): `06b5a60`
- Stage 2 (Tension & length accounting): `fcdc4dc`
- Stage 3 (Angles & surface interaction): `ba34c34`
- Stage 4 (Solver health & numerical stability): `78f1391`, corrected by
  `41a3979` (segment_residual_error_meters/pct's own true per-segment
  output — the first cut shipped a per-leg rollup only)
- Stage 5 (Decision-logic traceability): `abc75fd`
- Empty-set silent gap fix (NEW_SOLVER rows going silent instead of
  tracing an "EMPTY" state, same as DEFAULT): `9226490`
- Verify-before-implementing section resolved (max-bend-angle constraint
  confirmed absent; velocity-damping coefficient confirmed real and
  documented): `791a63f`
- Deferred section, position_delta + estimated_current_acceleration:
  `df4ce8a`

**SHELVED, not implemented, not design-proposed in detail:** Stage 4's
correction_by_pass three-way split (eased-pass / safety-margined-pass /
safety-raw-pass) and hit_iteration_cap. Both require touching
`_apply_segment_wrap_correction`/`_apply_wrap_safety_pass` — the most
sensitive shared code on this branch — and are deferred pending a live-
testing finding that specifically requires resolving them, not attempted
speculatively. See `TETHER_INVESTIGATION_LOG.md`'s closing entry
(`5891ca5`) for the full reasoning and the design-review-checkpoint
process required before any future attempt.

Staged so it can be built and verified incrementally rather than as one
large change — each stage should be its own commit, each preceded by a
regression battery proving zero behavior change with the flag off.

## Global rules (apply to every stage)

- Diagnostic-only. Never modify existing physics/solver logic to gather a
  value — compute redundantly in the new code path instead of touching
  shared code.
- Zero cost when `--leg-trace` is not passed. Gate everything behind an
  early boolean check.
- GDScript uses TABS for indentation throughout this project. Match
  existing file indentation exactly; do not let an editor auto-convert to
  spaces. A parse error will surface immediately as a hard failure on the
  headless smoke test if this is violated — treat any smoke-test parse
  error as an indentation problem first.
- `--leg-trace` = human-readable console prints (same convention as
  `--tether-debug` / `--flicker-trace`). `--leg-trace-csv=<path>` =
  additionally write one row per leg per frame to CSV (header once, then
  append), for statistical post-processing (transition counts, sustained
  durations) that manual log-reading can't practically do.
- Tag every line/row with `router` (DEFAULT or NEW_SOLVER) — never
  special-case behavior between routers, this is observation only.
- Each stage: implement, `git diff --stat` (confirm additive-only), smoke
  test (short headless run, confirm no crash / clean parse), full
  regression battery with flag OFF (confirm bit-for-bit/clearance-identical
  to current committed baseline), then commit standalone.

## Stage 1 — Foundation (identity, schema, context)

Everything else depends on this. Build first.

- `router`: DEFAULT or NEW_SOLVER
- `leg_id`: stable identifier for a specific leg across frames (not just
  member name — multiple simultaneous legs can touch the same member)
- `frame_index` / `tick`: for exact CSV row correlation, detecting
  skipped frames
- `elapsed_time_seconds`: real (`Time.get_ticks_msec()`-based, matching
  Phase A2's own real-time convention), not frame count
- `current_strength`, `current_direction_degrees`: whatever's active
- `rov_velocity`: real per-frame displacement / delta, magnitude + vector
- CSV header schema + append-only write path

## Stage 2 — Tension & length accounting

- `member_id`: structure member this leg is bound to
- `via_point_world`, `via_point_local`: both coordinate spaces
- `boundary_classification`: INSIDE / ON_BOUNDARY / FLOATING, via signed
  distance to collision hull surface, epsilon = 0.01m
  (`LEG_TRACE_BOUNDARY_EPSILON_METERS`)
- `penetration_depth_meters`: the raw signed distance value itself, not
  just the three-way classification label above (negative = depth inside
  the surface). Pairs with `tunneling_risk` in Stage 4 — tunneling_risk
  predicts a CCD failure before it happens (displacement vs. thickness),
  this confirms it happened and by how much. A massive single-frame
  penetration spike is the after-the-fact signature of the same failure
  tunneling_risk is trying to catch in advance.
- `leg_straight_line_distance`
- `leg_allocated_length`
- `tension_deficit`: `allocated_length - straight_line_distance`, logged
  as an explicit signed column EVERY frame (not just on breach) — filter
  the CSV for any value < 0.0 to pinpoint the exact frame a leg goes
  dangerously taut
- `[TENSION_STARVATION]` tagged warning line when deficit < -0.001m,
  impossible to miss even skimming console output
- Deferred/optional, add only if Stage 2's core doesn't already explain
  what we're chasing: whole-rope length conservation check (sum of all
  leg allocated lengths vs `RovState.tether_length_meters`), and per-leg
  allocated-length rate of change frame-to-frame (a "hunting" signature
  independent of position)

## Stage 3 — Angles & surface interaction

- `entry_angle_deg`, `departure_angle_deg`: leg direction vs local surface
  normal/tangent (reuse existing angle-calc code if present — don't
  reimplement)
- `[SHALLOW_DEPARTURE_HELD]` warning: departure angle stays below
  `LEG_TRACE_SHALLOW_ANGLE_DEG` (15.0) for 5+ consecutive frames while
  still held — the "cable slipping off an edge but engine still holding
  it" symptom
- `kink_angle_deg`: angle between incoming and outgoing rope SEGMENTS at
  this via-point (distinct from entry/departure vs surface — this is the
  rope's own bend). Reuse the existing `max_kink_angle_deg` calculation
  already used by the incremental-payout test mode rather than
  reimplementing; just make it available per-leg per-frame in every test
  mode, not only incremental-payout
- `collision_normal_dot`: dot product of the tether's pull direction
  against the structural face's normal vector. Positive = pulling into
  the surface (bind/explosion risk), negative = pulling away (slide/
  release risk) — a signed, continuous version of the bind-vs-slide
  question
- `margin_to_threshold`: continuous distance from whichever detection
  tier fired to its own threshold (e.g. "0.023m from the 0.05m hysteresis
  threshold"), not just pass/fail — exposes near-threshold coin-flip
  zones directly instead of requiring inference

## Stage 4 — Solver health & numerical stability

- `solver_iteration_count` (once per frame)
- `max_correction_this_iteration` (once per frame)
- `converged`: bool, final-iteration max correction below
  `LEG_TRACE_CONVERGENCE_EPSILON_METERS` (0.001, or the solver's own
  epsilon if one already exists)
- `hit_iteration_cap`: bool, distinct from `converged` — did the solver
  hit its hard iteration ceiling and stop while corrections were still
  large, vs merely not-yet-converged for other reasons
- `leg_correction_magnitude`: per-LEG (not just per-frame global), so a
  spike is attributable to a specific leg
- `correction_by_pass`: split `leg_correction_magnitude` into contribution
  from eased-pass / safety-margined-pass / safety-raw-pass separately.
  This is the exact breakdown a one-off manual trace had to be hand-built
  for earlier this investigation (to disprove the "safety pass
  re-converges independently" hypothesis) — baking it in permanently means
  that class of question never needs bespoke debug code again
- `physics_dt`: actual delta this frame; `[STUTTER_FRAME]` flag when dt
  exceeds the expected fixed timestep by a meaningful margin — taut-line
  physics is vulnerable to a single long frame creating a gap the tether
  can't span
- `implicit_verlet_velocity`: per point, `(current_position -
  previous_position) / dt`. Verlet has no explicit velocity state; this
  derived value is the precursor signal to a correction spike or kink,
  not just the after-the-fact fix applied. (Grounded in Verlet-rope
  stability research: undamped Verlet can destabilize fast, and this is
  the standard way to see it coming.)
- `tunneling_risk`: per-substep displacement magnitude vs. the thinnest
  dimension of any nearby collider (e.g. Manifold topframe/baseplate are
  0.3m thick — half_extents.y = 0.15m). Flag when displacement approaches
  or exceeds that thickness. This is the standard Continuous-Collision-
  Detection diagnostic (a fast-moving point can be on one side of a thin
  object one frame and the other side the next, with no collision ever
  registering in between) — directly relevant given how thin the Manifold
  plates are and that this is exactly the geometry item #1 is chasing.
- `segment_residual_error_meters`, `segment_overstretch_pct`: PER-SEGMENT
  (each adjacent rope-point pair — a finer granularity than per-leg, since
  one leg can span several internal segments), measured after the FINAL
  iteration of a frame: `actual_distance - target_length`, both as a raw
  meters value and as a percentage of target_length. This is the honest,
  single answer to three overlapping questions that came up in review
  ("overstretch percentage," "final iteration residual error," and
  whether the solver actually converged or gave up) — rather than
  logging the same underlying number three times under three different
  names, log it once at the correct granularity. Optionally roll up to a
  per-leg max for convenience in Stage 4's leg-level view, but the
  segment-level number is the source of truth — this is also the same
  granularity the confirmed double-counting mechanism (Stage 5) operates
  at, so the two are naturally comparable.

## Verify-before-implementing (do NOT assume these exist)

Two more candidate metrics came up in review that are real, established
techniques in PBD/cloth cable solvers generally — but this is a custom
via-point router with distance constraints and correction passes, not a
generic bend-constrained cloth/hair engine, and nothing read from
`tms.gd` this session confirms either mechanism actually exists here.
Grep the solver code for these BEFORE adding fields for them:

- **Explicit max-bend-angle constraint.** If the solver enforces its own
  hard bend-angle limit as a distinct constraint (separate from `kink_
  angle_deg` in Stage 3, which just measures the raw angle without
  implying any enforced limit), log violations against that actual limit.
  If no such constraint exists in code, do not fabricate one — `kink_
  angle_deg` is the honest substitute, and the spec should say so in a
  comment rather than silently omitting the idea.
- **Explicit velocity-damping coefficient.** If there's a distinct
  artificial-damping/energy-bleed multiplier applied in the rope solve
  loop (separate from the already-tracked eased-pass corrections in
  Stage 4's `correction_by_pass`), log the actual per-frame damping force
  removed. If the "easing" in the existing eased-pass IS the closest
  analog and no separate damping coefficient exists, say so explicitly
  rather than inventing a field for a mechanism that isn't there.

## Stage 5 — Decision-logic traceability (highest complexity, do last)

Touches the actual Phase A/B/C insert/remove decision paths, so needs the
most care to keep read-only.

- `insert_remove_reason`: when a leg appears/disappears this frame, tag
  WHY — `PHASE_A_NEW_CROSSING`, `PHASE_A2_GRACE_EXPIRED`,
  `PHASE_C_LIVE_CLEARANCE_TRIGGER`, `PHASE_B_REMOVED`, etc. Turns the
  trace into root-cause data directly instead of requiring re-inference
  from surrounding state every time
- `is_grace_bridging`, `grace_remaining_ms`: Phase A2 real-time grace
  window state (new-solver legs only, N/A for DEFAULT)
- `via_point_set_signature`: hash/sorted-list of the current active
  member set, with a `[TRANSITION]` flag when it changes from the
  previous frame. Turns "flicker duration" into something directly
  greppable/countable instead of manual diffing across thousands of
  frames — likely the single highest-leverage field for actually
  measuring the reported 18s/114s sustained durations
- `contact_multiplicity`, `cumulative_correction_applied`: per rope
  point, how many segments are simultaneously registering a "hit" against
  it this frame, and the actual summed correction applied. Directly
  targets the already-confirmed double-counting mechanism behind item
  #2's kink (points touching 2 hit segments get corrected twice) — makes
  that mechanism visible in every future trace instead of needing
  bespoke debug code again
- Optional, lower priority: `blend_t` — if this via-point currently falls
  inside the 014eba2 plate-edge blend zone, its interpolation position
  (0.0-1.0). Useful only if item #2 work resumes using this same tracker.

## Stage 6 — Kink-angle rate-of-change + oscillation detection

Targets a pattern this session confirmed TWICE independently (a live free-
flight screenshot event, 76° peak, and an earlier headless 57.4m-repro
"bonus finding", 95.78° peak): `converged=true` and
`max_correction_this_iteration=0.000000` held on every single frame in
both windows, while `kink_angle_deg` itself swung wildly frame to frame
(e.g. 25°→94.7°→22.7°→74.5°→92.8°→95.8°→89.8° within ~1.3s) — invisible
to every existing Stage 1-5 column, since all of them describe whether
the CORRECTION math converged, not whether the resulting ANGLE is stable
frame to frame. Purely additive: reads/diffs `kink_angle_deg`, a value
already computed and logged every frame — does not touch
`_apply_segment_wrap_correction`/`_apply_wrap_safety_pass` or any other
shared solver code.

- **Identity/keying — reuses `leg_id` exactly as-is, no new duplicate-
  handling logic.** `leg_id` (Stage 1) is already documented as "stable
  identifier for a specific leg across frames... not just member name,"
  built from `%s_%d_%s_to_%s` % [router, leg INDEX this frame,
  prev_member, target_member] — DEFAULT's known same-member-4x-duplicate
  quirk (OPEN ITEM #3) already gets 4 DISTINCT leg_id strings (index 1/
  2/3/4) for the 4 duplicate via-points on one member, so keying the new
  per-leg history dictionaries by plain `leg_id` already disambiguates
  every duplicate instance correctly — confirmed by reading the existing
  `_leg_trace_shallow_departure_streaks` dictionary (Stage 3), which
  already uses this exact same "keyed by leg_id, never explicitly
  pruned — a leg_id that stops appearing simply stops being touched"
  pattern for a different consecutive-frame counter. Stage 6 reuses that
  same established pattern rather than inventing a new one.

- **`kink_angle_delta_deg`**: current frame's `kink_angle_deg` minus the
  previous LOGGED frame's, for the SAME `leg_id`. Two new per-leg-id
  dictionaries: `_leg_trace_prev_kink_angle_deg` (the value) and
  `_leg_trace_prev_kink_frame_index` (the `frame_index` it was logged
  at, so a large gap can be detected — see below).
  - **First-frame handling (explicit, not silently 0.0)**: NAN whenever
    the current or previous `kink_angle_deg` is itself NAN (no bound
    via-point this leg — already-established NAN-sentinel convention,
    same as `via_point_local`/`penetration_depth_meters`/`kink_angle_deg`
    itself), OR no dictionary entry exists yet for this exact `leg_id`
    (true first appearance), OR the gap between this frame's
    `frame_index` and the stored previous one exceeds
    `LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES` (20) — treating a real
    reappearance-after-a-gap the same as a fresh first frame, rather
    than silently diffing across a physically-discontinuous jump. 20 was
    chosen from real observed data (this session's own CSV pulls):
    normal consecutive logged rows for one leg_id step `frame_index` by
    roughly 2-4 (real-time cadence, not fixed-tick), while every genuine
    gap observed (a via-point set actually dropping and later
    re-forming) spanned hundreds of frames/multiple seconds — 20 sits
    cleanly between the two with wide margin on both sides, using real
    numbers rather than a guessed constant.
  - A real, non-NAN 0.0 delta (kink genuinely unchanged frame to frame)
    remains fully distinguishable from the NAN sentinel — NAN prints as
    the literal text `nan` via the same `%.4f`-style formatting already
    used elsewhere in this tracer for other NAN-sentinel fields, never
    silently coerced to `0.0000`.

- **`kink_angle_oscillation_range_deg`**: rolling max-min spread of
  `kink_angle_deg` over the last `LEG_TRACE_KINK_OSCILLATION_WINDOW_SIZE`
  (8) LOGGED samples for this `leg_id`, via a small fixed-size ring
  buffer per leg_id (`_leg_trace_kink_history: Dictionary`, leg_id ->
  `Array[float]`, capped at 8 entries, oldest dropped on push). Chosen
  over a sign-reversal-count design (the task's other suggested option)
  because it's simpler to implement correctly — no per-frame sign
  bookkeeping, no ambiguity about what counts as a "reversal" when a
  delta is exactly 0.0 — and it reports a single number in real degrees
  that's immediately interpretable on its own ("43° of swing in the
  recent window"), rather than a bare count that still needs
  cross-referencing against magnitude to know if it's a big swing or
  noise. A leg_id that vanishes (via-point dropped) and later reappears
  gets a FRESH ring buffer (cleared using the same
  `LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES` gap check as the delta field
  above), not a spread computed across the gap.
  - Window size 8 justified against the CONFIRMED real event, not
    guessed: the free-flight screenshot #8 climb from 30.1° to its
    76.19° peak spanned exactly 9 logged rows (~0.41s real time) for
    that leg_id; a window of 8 captures effectively that entire rise
    with one frame of margin, while staying short enough not to blur
    together separate, unrelated maneuvers happening seconds apart. Sits
    in the middle of this task's own suggested 5-10 range.
  - With fewer than 8 samples collected so far for a given leg_id (early
    in its life), the spread is computed over however many samples
    exist — this is a real, correct value, not a placeholder (e.g.
    genuinely `0.0` with exactly 1 sample collected, since a single
    value has no spread) — distinct from the delta field's NAN case,
    documented here explicitly so it isn't mistaken for the same kind of
    "not yet available" sentinel.

- New constants: `LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES` (20),
  `LEG_TRACE_KINK_OSCILLATION_WINDOW_SIZE` (8) — both named/valued
  exactly as this section names them, same convention every prior
  stage's own named constants already follow.

## Stage 7 — HUD-clock parity (`hud_run_elapsed_seconds`)

Fixes a root-caused screenshot-correlation break: the HUD's own "WORST
THIS RUN @ T+Ns" readout (`hud_telemetry.gd`'s `_run_elapsed_seconds`)
and this tracer's own `elapsed_time_seconds` (Stage 1) are two
GENUINELY DIFFERENT clocks, not the same clock read two ways —
confirmed by reading both, not inferred. `elapsed_time_seconds` =
`Time.get_ticks_msec() / 1000.0`, Godot's own engine-uptime clock: zero
at process launch, never resets again for that process's lifetime.
`_run_elapsed_seconds` is a plain `+= delta` accumulator, reset to
`0.0` on the falling edge of `RovState.docked` (i.e. exactly at
undock) — see `hud_telemetry.gd`'s own comment, "a fresh mission run
shouldn't inherit the previous run's... elapsed-time clock." Two live-
flight sessions this branch has captured showed `elapsed_time_seconds`
starting at ~112s and ~357s respectively (however long the operator
took to undock after each Godot launch) while screenshots from the
SAME sessions showed HUD `T+Ns` values as low as `T+49.4s` — fully
explained by this: the offset between the two clocks equals the wall-
clock time between process launch and that session's own undock
moment, which is NOT a fixed constant (varies session to session) and
was NEVER logged anywhere, making exact screenshot correlation
impossible after the fact.

- **Fix chosen: log the HUD's own clock value directly, not an inferred
  offset.** `elapsed_time_seconds`'s own existing meaning is NOT
  redefined — multiple past sessions' CSVs and log entries already
  depend on it meaning "seconds since this Godot process launched,"
  and silently changing that would invalidate every prior analysis.
  Instead, add ONE new column, `hud_run_elapsed_seconds`, logged every
  frame alongside it — a reader can now correlate a screenshot's own
  `T+Ns` figure against this new column directly (exact match, not a
  guessed offset) while `elapsed_time_seconds` keeps meaning exactly
  what it always has.
- **Computed redundantly inside tms.gd itself, not read from
  `hud_telemetry.gd` across a new cross-script dependency** — per this
  file's own Global Rule ("compute redundantly... instead of touching
  shared code"), and because `tms.gd` has no existing reference to the
  HUD (the dependency today runs the other way: `hud_telemetry.gd`
  holds a `tms_path` and reads FROM `tms.gd`, never the reverse).
  Adding a new `tms.gd` → HUD reference would be a real, unnecessary
  architecture change for a diagnostic-only value that's trivial to
  reproduce independently: `RovState.docked` is a global autoload,
  already readable from any script including `tms.gd`, with zero new
  wiring. Two new tracker-only vars, mirroring `_run_elapsed_seconds`'s
  own exact logic (`+= delta` every frame, reset to `0.0` on the
  falling edge of `RovState.docked`, `_leg_trace_prev_docked`
  initialized from `RovState.docked` in `_ready()` — not a hardcoded
  literal — matching `hud_telemetry.gd`'s own established
  `_prev_docked` initialization pattern exactly): `_leg_trace_hud_run_
  elapsed_seconds: float` and `_leg_trace_prev_docked: bool`.
- **Known, disclosed limitation, not hidden:** `hud_telemetry.gd`'s own
  `_process(delta)` runs unconditionally every rendered frame from
  scene start (confirmed by reading it — no early return before its
  own `_run_elapsed_seconds += delta`), so it starts accumulating the
  instant the scene loads, docked or not. This tracer's own logging
  path (`_log_leg_trace`) is only ever reached once `_update_tether_
  visual` passes its own `distance >= MIN_VISIBLE_LENGTH` (0.05m) gate
  — meaning the redundant accumulator here does NOT tick during the
  brief docked-to-first-real-movement window right after undock. This
  causes zero practical discrepancy (no CSV rows exist during that
  window to compare against a screenshot anyway — the tracer is silent
  while docked, as already established), but is disclosed here rather
  than silently assumed identical in every last millisecond.

## Stage 8 — `live_clearance_meters` (closes OPEN ITEM #5's own scope gap)

Answers the exact question OPEN ITEM #5 (post anti-clip investigation)
left open: that task found the ROUTER's own via-point candidate sitting
up to 13.4cm inside a post's volume for 23 consecutive live-flight
frames, but `penetration_depth_meters` (Stage 2) measures the router's
candidate point, not the final rendered rope — so it couldn't confirm
whether the actual VISIBLE rope ever got that close. This stage closes
that gap.

- **Step 1 finding, quoted and confirmed — this IS the true rendered-
  rope signal, not a router candidate.** `_update_live_clearance`
  (tms.gd) is called from `_update_tether_visual` at
  `_update_live_clearance(points)`, where `points` is the direct return
  value of `_simulate_rope(...)` — the SAME array immediately handed to
  `_add_tube_triangles(points)` to build the actual rendered mesh two
  lines later. The function's own header comment states this plainly:
  "runs strictly AFTER `_simulate_rope` has already produced this
  frame's final `points`... reading, not participating in, this frame's
  simulation." This is unambiguous: `live_clearance_meters` (and
  `live_clearance_member_name`) measure the TRUE final, post-correction,
  post-safety-pass rope against every `_wrap_members` box, via
  `_point_to_box_clearance` (negative = penetrating, confirmed from that
  static function's own code: `-minf(per_axis_clearance...)` when
  inside, `excess.length()` when outside) — not a router candidate.
  Nothing in Step 1 changed what this new column proves.
- **New columns: `live_clearance_meters`, `live_clearance_member_name`**
  — logging BOTH (not just the bare number) so a reader can tell which
  member a given reading is actually against, matching every other
  per-frame-repeated field in this schema (e.g. `current_strength`) that
  already pairs a value with its own context.
- **CRITICAL ordering catch, found during design, not glossed over:**
  reading the CACHED `live_clearance_meters` var directly from inside
  `_log_leg_trace` would silently log a ONE-FRAME-STALE value.
  `_log_leg_trace` is called from deep inside `_simulate_rope`, on the
  line immediately before `return _rope_points` — meaning it runs
  BEFORE `_update_live_clearance(points)` is called back in
  `_update_tether_visual`, which only happens AFTER `_simulate_rope`
  itself returns. A direct var-read would therefore report the
  PREVIOUS frame's clearance, not this frame's. **Fix: redundant
  recomputation, not a var-read** — same "compute redundantly instead
  of touching shared code" rule every prior stage already follows, and
  actually simpler here than Stage 7's own cross-script case, since
  `live_clearance_meters` lives on `tms.gd` itself (no new file
  coupling needed at all, just the wrong CALL TIMING to avoid). The
  tracer re-runs `_update_live_clearance`'s own exact algorithm — same
  `range(1, _rope_points.size() - 1)` loop, same `_wrap_members` list,
  same static `_point_to_box_clearance` helper, called fresh with
  `_rope_points` at the exact point `_log_leg_trace` runs (already in
  its final, fully-settled state for this frame at that point — nothing
  mutates `_rope_points` between the `_log_leg_trace` call and
  `_simulate_rope`'s own return) — a byte-for-byte algorithmic mirror,
  timed correctly, not a cached read.
- Logged once per frame (not per leg), repeated across every leg row
  that frame — same convention `current_strength`/
  `hud_run_elapsed_seconds` already use.
- Does not touch `_apply_segment_wrap_correction`/`_apply_wrap_safety_
  pass`/`_update_tether_visual`'s own call ordering — purely an
  additional, independent read of `_rope_points` after it's already
  finalized for the frame.

## Stage 9 — `live_clearance_surface_meters` (visible-tube-surface clearance)

Closes the exact gap identified at the end of the operator-witnessed
flicker investigation: `live_clearance_meters` (Stage 8) measures the
tracked rope CENTERLINE's distance to the nearest structure surface —
but the RENDERED, VISIBLE tube has its own radius
(`@export var tether_tube_radius: float = 0.05`, tms.gd), so the tube's
own outer surface sits `tether_tube_radius` closer to any obstacle than
the centerline reading alone shows. A centerline reading of 0.07-0.09m
(the closest approaches recorded to date) leaves only 2-4cm of TRUE
visible clearance — close enough to plausibly explain a real visual
"brush" an operator could see, that centerline math alone can't surface
directly without doing the subtraction by hand every time.

- **New column: `live_clearance_surface_meters` = `live_clearance_
  meters` - `tether_tube_radius`.** Trivial, no new geometry computation
  — both operands are already available at the exact point in
  `_log_leg_trace` where Stage 8's `_leg_trace_live_clearance_meters` is
  computed: `tether_tube_radius` is an existing `@export var` on this
  same script, read directly, no cross-file coupling, no redundant
  recomputation loop needed (simpler than every prior stage in this
  respect — Stage 8 needed a fresh geometry loop only because of its own
  frame-ordering problem; this stage just does arithmetic on a value
  Stage 8 already produced correctly-timed).
- Sign convention carries through unchanged: negative =
  `live_clearance_surface_meters` says the tube's own rendered surface
  is estimated to already be past (inside) the obstacle's surface —
  still an ESTIMATE (a sphere-radius offset from a single centerline
  point, not a true tube-vs-box collision query), disclosed as such
  rather than presented as a second, equally rigorous ground-truth
  measurement. `live_clearance_meters` remains the authoritative
  centerline reading; this column is a cheap, useful derived visual-
  plausibility indicator layered on top of it, not a replacement.
- Logged once per frame (not per leg), same convention every prior
  per-frame-repeated field in this schema already uses.
- Does not touch `_apply_segment_wrap_correction`/`_apply_wrap_safety_
  pass`/rendering code in any way — a pure, additional arithmetic
  derivation of an already-logged value.

## Stage 10 — plate wide-axis tie-break instrumentation (`wide_axis_a_margin`, `wide_axis_b_margin`, `margin_difference`, `chosen_wide_axis`, `path_along_wide_axis_a`, `path_along_wide_axis_b`)

Answers two open questions raised by `POST_EDGE_CONSISTENCY_DESIGN.md`'s
own Gap 2 (no stated numeric "in contention" threshold for the plate
branch's wide-axis tie-break) and by a real symptom Snyman has observed
live: tether paid in/out through the CENTER of the top plate should stay
centered but instead appears to jump to one side.

- **Step 1 finding, quoted and confirmed — no contention threshold
  exists.** `_closest_point_on_box_boundary_3d`'s `is_plate_like` branch
  computes `chosen_wide_axis`'s underlying tie-break UNCONDITIONALLY on
  every call — there is no margin-closeness gate before it runs. The
  only numeric thresholds anywhere in that function
  (`threshold = thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO`,
  `blend_half_width`) gate a DIFFERENT decision entirely (edge-vs-face-
  vs-blend routing outcome, based on the smaller margin vs. a thickness-
  derived threshold), not whether the tie-break itself engages. Gap 2's
  premise (an unstated closeness threshold gating the tie-break) does
  not match the real code — the tie-break always runs; what varies is
  only which axis it picks.
- **New columns, plate-only (NAN/"NONE" sentinel on every other leg,
  same convention as every other Stage 2+ field in this schema):**
  - `wide_axis_a_margin`, `wide_axis_b_margin` — the point-in-box
    margin (`half_extent - abs(local_coord)`) on each of the plate's two
    wide axes (i.e. the two axes that are not `thin_axis`), same formula
    the real branch's own face-margin computation uses.
  - `margin_difference` — `abs(wide_axis_a_margin - wide_axis_b_margin)`,
    the direct empirical quantity Gap 2 asks about.
  - `chosen_wide_axis` — `"x"`/`"y"`/`"z"`, whichever wide axis this
    leg's redundant recomputation picked, using the SAME rule the real
    tie-break uses: prefer whichever wide axis the tether travels LESS
    along (smaller `path_along_wide_axis_*`), falling back to whichever
    has the smaller margin only in the degenerate case where the escape
    direction is exactly zero (matches the real branch's own fallback).
  - `path_along_wide_axis_a`, `path_along_wide_axis_b` — the escape-
    direction magnitude along each wide axis
    (`abs(escape_dir_local[axis])`), the two numbers the tie-break
    itself compares.
- **Redundant recomputation, not a var read or a routing-code change.**
  Same "compute redundantly instead of touching shared code" rule every
  prior stage follows. The block mirrors
  `_closest_point_on_box_boundary_3d`'s own `is_plate_like` branch
  exactly: same `wide_axis_a`/`wide_axis_b` derivation from `thin_axis`
  (`(thin_axis + 1) % 3`, `(thin_axis + 2) % 3`), same per-axis margin
  formula, and the same escape-direction computation the real correction
  call site (`_apply_segment_wrap_correction`) uses —
  `overall_dir_world = global_transform.basis * (_rope_points[ROPE_POINT_COUNT - 1] - _rope_points[0])`,
  then that member's own `transform.basis.inverse()` applied to get the
  local escape direction. Reads `member["is_plate_like"]`,
  `member["thin_axis"]`, `member["half_extents"]`, `member["transform"]`,
  and `point_in_box_local` — all values the plate branch already
  computes or has available — and touches none of
  `_closest_point_on_box_boundary_3d`, `_apply_segment_wrap_correction`,
  `_apply_wrap_safety_pass`, or `_compute_exit_point_3d`.
- Per-leg fields (unlike Stage 7-9's per-frame fields): each leg may be
  bound to a different member, or none, so these six columns vary by
  leg, not just by frame — logged as `NAN`/`"NONE"` for any leg not
  currently bound to an `is_plate_like` member, matching the existing
  sentinel convention `boundary_classification`/`penetration_depth_
  meters` already use for the same reason.
- **Verification:** header-column-count / print-format-specifier-count /
  store_line-format-specifier-count cross-checked at 73 = 73 = 73 (up
  from Stage 9's 67). Smoke-tested headless (`--quit`, then the known
  57.4m repro, `--rope-test-offset=-0.8,-15.5,-46.0`): 909 plate-engaged
  rows, 0 `margin_difference` arithmetic mismatches (`abs(wide_axis_a_
  margin - wide_axis_b_margin)` recomputed independently from the two
  logged margins and compared), `chosen_wide_axis` consistently `"x"`,
  matching the repro's own dominant-Z offset (`path_along_wide_axis_b`
  ≈46.0 vs. `path_along_wide_axis_a` ≈0.8 — the branch correctly prefers
  the axis the tether travels LESS along).
- **Process note, disclosed rather than silently corrected:** this
  section was written after the code was implemented and smoke-tested,
  not before, despite this stage's own task instructions calling for the
  spec section to precede implementation (the pattern every prior stage
  in this document actually followed). The implementation itself was
  not affected — code, columns, and verification are all exactly as
  described above — but the ordering deviated from the established
  process and is recorded here rather than glossed over.
- Steps 3-5 (targeted centered-payout headless test, `margin_difference`
  distribution analysis, and the corresponding updates to
  `POST_EDGE_CONSISTENCY_DESIGN.md`'s Gap 2 and `TETHER_INVESTIGATION_
  LOG.md`) are tracked and reported separately once run — this section
  covers the instrumentation itself (Steps 1-2).

## Deferred / only add if the above doesn't explain what we're seeing

- Per-leg position delta since last frame (partially redundant with
  `implicit_verlet_velocity` above)
- Estimated per-leg current/drag force (would require new estimative
  computation, not just observation of existing state — higher cost,
  lower confidence of value until proven necessary)

## Stage 11/12 — HUD status indicator + runtime keyboard toggle (tether-taut-route-solver clone only)

Not part of this master spec's own staging (both are clone-only, outside
`tether-taut-route-solver`'s shared history) — recorded here only as a
pointer so Stage 13's own numbering below doesn't look like it skips
11/12. Stage 11 added `hud_telemetry.gd`'s `TRACKER: ACTIVE/OFF` status
label; Stage 12 added the `toggle_leg_trace_logging` (F9) runtime
on/off toggle in `tms.gd`. See those commits' own messages for full
detail — this section is a pointer, not a duplicate spec.

## Stage 13 — comprehensive gap-fill (ROV state, TMS commanded state, generalized per-axis margins, length-delta/conservation) (tether-taut-route-solver clone only)

Clone-only, same as Stage 11/12. Full inventory pass requested to close
every remaining tracked gap this session identified. Same global rules
as every prior stage (diagnostic-only, zero cost when the flag is off,
additive-only column ordering, redundant computation instead of
touching shared solver code). Explicitly out of bounds for this stage:
`_apply_segment_wrap_correction`, `_apply_wrap_safety_pass`,
`_closest_point_on_box_boundary_3d`, `_first_crossing_in_segment`,
`_find_via_points` — every item below is a pure read or a redundant
recomputation of values those functions already produce, never a
change to them.

### Item 1 — ROV world position + orientation

New columns: `rov_position_x/y/z`, `rov_heading_deg`, `rov_pitch_deg`,
`rov_roll_deg`. Frame-level (repeated per row, same convention as
`current_strength`) but computed independently inside
`_log_leg_trace_router` itself rather than threaded down as a new
parameter from `_log_leg_trace` — safe because, unlike
`_leg_trace_hud_run_elapsed_seconds` (a stateful `+=` accumulator that
would double-count if run once per router per frame), these are plain
point-in-time reads with no accumulated state, so computing them twice
a frame (once per router call) is idempotent and produces the exact
same value both times.

- **Position**: `_rov.global_position` — the SAME node/property
  `rov_velocity` (Stage 1) already reads
  (`_leg_trace_prev_rov_position`/`_rov.global_position` in
  `_log_leg_trace`), confirmed by grep before writing this rather than
  assumed.
- **Heading/pitch/roll**: `RovState.heading_degrees` /
  `RovState.pitch_degrees` / `RovState.roll_degrees`, NOT a redundant
  Euler-angle re-derivation from `_rov.rotation`. `rov_state.gd`'s own
  header comment states its heading/pitch/roll fields are "the" data
  and instructs "do not duplicate this data locally in the controller
  or HUD" — reading (not mutating) these existing autoload fields is
  fully consistent with that, and avoids introducing a second angle
  convention that could silently disagree with what the HUD compass
  already shows for the same moment (different sign/axis-order
  choices are an easy way for a from-scratch Euler extraction to
  subtly diverge from an existing one).

### Item 2 — TMS commanded state

New columns: `tms_commanded_tether_length_meters`, `tms_payout_state`,
`tms_winch_speed`. Frame-level, same "computed independently inside
`_log_leg_trace_router`" reasoning as Item 1 — all three are stateless
reads/derivations, safe to compute twice a frame.

- `tms_commanded_tether_length_meters` = `RovState.tether_length_meters`
  directly — confirmed via `rov_controller.gd`'s own
  `_apply_tether_system` this IS the real commanded total (what
  pay-out/reel-in/the taut-distance clamp all read and write), not a
  per-leg sum.
- `tms_payout_state` = `"PAYING_OUT"` / `"REELING_IN"` / `"HOLDING"`,
  derived from **raw** `Input.is_action_pressed("tether_pay_out")` /
  `("tether_reel_in")` — deliberately the raw action state, not a
  redundant mirror of `rov_controller.gd`'s own
  `TETHER_INPUT_DEBOUNCE_FRAMES` (3-frame) debounce counters. Those
  counters are local variables inside `_apply_tether_system`, not
  externally readable, and reimplementing a SECOND stateful debounce
  mirror in `tms.gd` (which would have to be computed exactly once
  per frame, not once per router call, to avoid double-incrementing)
  was judged materially more implementation risk for a diagnostic
  field than the alternative the task itself explicitly allowed
  ("derived from whatever tether_pay_out/tether_reel_in input actions
  **or** their resulting state already drive" — raw input is the
  first of those two, not a fallback). **Disclosed limitation**: for
  up to 2 frames after a fresh press, this column can read
  `PAYING_OUT`/`REELING_IN` while `tms_commanded_tether_length_meters`
  hasn't moved yet, because the real system is still inside its own
  debounce window — a reader cross-referencing both columns should
  expect that short lag, not read it as a contradiction.
- `tms_winch_speed` = the real COMMANDED rate for whichever state is
  active this row: `tether_pay_rate_meters_per_sec` (an existing
  `@export` on the ROV script, read via the same `_rov.get(...)`
  reflection pattern `current_strength` already uses — this IS the
  live TETHER PAYOUT SPEED slider value, confirmed via
  `speed_control_panel.gd`) when `PAYING_OUT`; a new
  `LEG_TRACE_REEL_IN_RATE_METERS_PER_SEC` const (5.0) when
  `REELING_IN`; `0.0` when `HOLDING`. The reel-in rate is NOT
  slider-adjustable in this project (`rov_controller.gd`'s own
  `TETHER_REEL_RATE_METERS_PER_SEC` is a plain `const`, not an
  `@export`) and GDScript consts aren't reflectable cross-script via
  `.get()` (confirmed the same way the Stage 12 CSV-header-string
  extraction already worked around this for a different constant) —
  so this is a manually-mirrored literal, disclosed as such rather
  than silently assumed to stay in sync; if `rov_controller.gd`'s own
  const ever changes, this one needs a matching update.

### Item 3 — actual applied current force (investigated, NOT added)

**Finding: no daylight exists between "estimate" and "actual" for this
system — confirmed by reading, not assumed.** `_simulate_rope`'s own
`current_accel` (the REAL, applied value: `Vector3(sin(dir_rad), 0,
-cos(dir_rad)) * current_strength`, combined with gravity into
`acceleration`, scaled by `perturbation_scale`, and actually integrated
into the Verlet substep) and Stage 5's existing
`estimated_current_acceleration` use the exact same formula AND the
exact same inputs (`total_length`/`anchor`/`end`, from which both
`slack` and `estimated_current_slack` independently derive an
identical `direct_distance`) — already disclosed as such in that
field's own header comment ("REDUNDANT, EXACT recomputation of the
real formula... not a new estimative model with real uncertainty").
`perturbation_scale` is a single per-frame scalar (not per-point), and
is confirmed applied "to every free point identically" (same comment)
— so the real applied force truly is uniform across the whole rope,
with nothing a genuinely-separate `actual_current_force_applied_x/y/z`
column could show that `estimated_current_acceleration` doesn't
already show exactly. **No column added** — would be a pure duplicate
of an existing column, which this stage's own task explicitly said not
to add.

### Item 4 — per-axis margins for ALL engaged members (`margin_x`, `margin_y`, `margin_z`)

Generalizes Stage 10's plate-only `wide_axis_a_margin`/
`wide_axis_b_margin` (NAN for every non-plate member, including valve
guards and posts — both repeatedly the worst-clearance member this
session) to all three axes, for any engaged member regardless of shape
classification.

- **Confirmed reusable piece exists, per this stage's own instruction
  to check first**: `_closest_point_on_box_boundary_3d`'s own
  `margin_x`/`margin_y`/`margin_z` locals
  (`half_extents.axis - absf(point.axis)`, per axis) are exactly this
  formula already, and Stage 10's own redundant recomputation block
  already mirrors it for two of the three axes on plates. This stage
  is a direct, mechanical generalization of that same already-proven
  redundant-recomputation block to all three axes, unconditionally
  (not gated on `is_plate_like`) — computed right where
  `point_in_box_local`/`member["half_extents"]` are already in scope
  (the same `if not member.is_empty():` block Stage 2's
  `penetration_depth_meters` and Stage 10's own block already use),
  immediately after `margin_to_threshold`, before Stage 10's own
  plate-only block.
- NAN sentinel for any leg not bound to a member (`member_id ==
  "NONE"`), same convention every other per-leg field in this schema
  already uses.
- **Cross-check built into the validation step**: for any plate-like
  engaged row, two of `margin_x/y/z` (whichever two correspond to that
  plate's own `wide_axis_a`/`wide_axis_b`) must equal
  `wide_axis_a_margin`/`wide_axis_b_margin` EXACTLY (not just
  approximately) — both are now computed from the identical
  `point_in_box_local`/`half_extents` inputs via the identical
  formula, so any mismatch would indicate a bug, not expected
  floating-point noise.

### Item 5 — `leg_allocated_length_delta`

Exact same pattern as Stage 6's `kink_angle_delta_deg`, reusing that
stage's own established gap-detection constant
(`LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES`, 20) rather than defining a new
one, per this stage's own instruction. Two new `leg_id`-keyed
dictionaries, same "keyed by leg_id, never explicitly pruned"
convention Stage 6/3 already established:
`_leg_trace_prev_leg_allocated_length`,
`_leg_trace_prev_leg_allocated_length_frame_index`. Unlike
`kink_angle_deg`, `leg_allocated_length` is never itself NAN (every
leg index always has a real geometric length in `leg_lengths`,
bound or not), so the only NAN case is the delta itself on first
appearance or a >20-frame gap — no `is_nan(current)` guard needed,
just the gap check.

### Item 6 — whole-rope length conservation check

New columns: `total_allocated_length_all_legs`,
`length_conservation_error`. Spec's own Stage 2 deferred item, finally
added.

- `total_allocated_length_all_legs` = `sum(leg_lengths)` for THIS
  router this frame, computed once near the top of
  `_log_leg_trace_router` (where `leg_lengths` is already pulled from
  `split["leg_lengths"]`, before the per-leg loop) and repeated across
  every leg row for that router — **per-router, not summed across both
  routers together**: DEFAULT and NEW_SOLVER route independently and
  can have different leg counts/lengths the same frame, so a
  combined total would conflate two unrelated routings into one
  meaningless number. Router tagging (`router` column, Stage 1) already
  lets a reader separate the two if a combined view is ever wanted.
- `length_conservation_error` = `total_allocated_length_all_legs -
  tms_commanded_tether_length_meters` (Item 2's own new column, read
  directly rather than re-fetched).

### Item 7 — tension at TMS end vs. ROV end (investigated, NOT added)

**Finding: this physics model has no force-based tension anywhere —
confirmed by reading, not assumed.** Grepped for
tension/spring/stiffness-as-extension-force first, per this stage's
own instruction. The only "stiffness" constant in `tms.gd`,
`BEND_STIFFNESS`, is an angular bend-correction strength
(`correction_strength = clampf(angle/PI, 0, 1) * BEND_STIFFNESS`,
nudging a point based on the ANGLE between its neighboring segments) —
unrelated to axial stretch/extension along the rope's own length.
`tension_deficit` (Stage 2) is already explicitly documented in this
file as "a length-based proxy," and `collision_normal_dot`'s own
existing header comment discloses the model's "equal-tension
simplification" — i.e. tension is ASSUMED equal on both sides of a
via-point for that approximation's purposes, never actually computed
as a force anywhere. `rov_controller.gd`'s `TETHER_WINCH_FORCE` (8N)
is a real, distinct force, but it's a fixed constant applied only
while reel-in is held — not derived from extension/slack, so it isn't
"tension" in the sense this item asks about (a force that responds to
how taut the tether currently is). **No columns added** — this is a
genuine "not trackable without a real physics model change" finding,
not a failure to find an existing value, exactly as this stage's own
task anticipated as a legitimate possible outcome.

### Column count

73 (Stage 10 baseline) + 6 (Item 1) + 3 (Item 2) + 0 (Item 3, not
added) + 3 (Item 4) + 1 (Item 5) + 2 (Item 6) + 0 (Item 7, not added)
= **88 columns**. Header / print-format-specifier-count /
store_line-format-specifier-count cross-checked at 88 = 88 = 88 before
running anything, same discipline as Stage 10's own verification.

## Stage 14 — HUD worst-clearance mirror (`hud_worst_clearance_meters`, `hud_worst_clearance_member`, `hud_worst_clearance_elapsed_seconds`) (tether-taut-route-solver clone only)

Clone-only, same as Stage 11-13. Fixes the ~1.9-2.0s gap a real flight's
own screenshot correlation surfaced between the HUD's own displayed
"WORST THIS RUN @ T+Ns" reading and this tracer's own logged clearance-
record moment (`live_clearance_meters` + `hud_run_elapsed_seconds`,
Stage 7/8). Diagnostic-side only — adds a read of existing HUD state,
touches no routing/solver logic, same risk class as Stage 7's own
clock fix.

### Step 1 — exact mechanism, confirmed by reading both scripts side by side

**Not a per-frame value staleness or a growing drift. A single,
CONSTANT offset fixed at the undock moment, then carried unchanged for
the rest of the run.** Both hypotheses considered up front, both ruled
out by reading the real code:

- **Same-frame value staleness between the two clearance readings?
  Ruled out.** `_update_tether_visual` (tms.gd) calls `_simulate_rope`
  (which runs `_log_leg_trace` — Stage 8's own redundant
  `_leg_trace_live_clearance_meters` computation — internally, using
  `_rope_points` in their final, fully-settled state for the frame)
  and immediately, with the SAME unmutated `points` return value and
  zero intervening mutation, calls `_update_live_clearance(points)`
  (which sets the plain, non-underscore `live_clearance_meters` HUD
  reads) — confirmed by reading `_update_tether_visual`'s own body:
  `var points = _simulate_rope(...); _update_live_clearance(points)`,
  back to back, nothing in between. Both values are computed from the
  IDENTICAL frame's rope points via the IDENTICAL algorithm — bit-
  identical within a frame, not one-frame-stale relative to each
  other.
- **Node processing order — does HUD ever read a previous frame's
  cached value? Ruled out.** `TMS` and `HUD` are both direct children
  of `Main` in `scenes/main.tscn`, with `TMS` declared BEFORE `HUD` —
  Godot processes siblings in scene-declaration order, so `TMS._process`
  (which includes the `_update_live_clearance` call above) always
  completes before `HUD/Control._process` (which calls
  `_update_clearance_readout`, reading `_tms.get("live_clearance_meters")`)
  runs, in the SAME frame. HUD reads the current frame's already-
  updated value, not a stale one.
- **REAL cause, confirmed: the two "elapsed seconds since undock"
  clocks reset at genuinely different real-world moments.**
  `hud_telemetry.gd`'s own `_run_elapsed_seconds` resets to `0.0`
  inside `_update_clearance_readout`, gated only on
  `RovState.docked`'s falling edge, checked directly every `_process`
  frame with no other precondition:
  ```
  var docked_now: bool = RovState.docked
  if _prev_docked and not docked_now:
      ...
      _run_elapsed_seconds = 0.0
  ```
  `tms.gd`'s own Stage 7 mirror, `_leg_trace_hud_run_elapsed_seconds`,
  resets the SAME way but the reset check only runs from INSIDE
  `_log_leg_trace` — which is only ever reached when `_simulate_rope`
  runs, which is gated by `_update_tether_visual`'s own
  `if distance < MIN_VISIBLE_LENGTH (0.05m): ... return` at its very
  top (confirmed by reading that function). Critically, confirmed by
  reading `rov_controller.gd`'s own `_undock()`: it flips
  `RovState.docked` to `false` and sets `tether_length_meters = 2.0`,
  but does NOT move `global_position` at all — the ROV stays exactly
  where it was (distance ≈ 0 from the anchor, well under 0.05m) until
  real physics/thrust actually moves it. So there is a REAL, PILOT-
  BEHAVIOR-DEPENDENT gap, on every single undock, between the instant
  `RovState.docked` flips false (HUD's clock resets to 0.0 immediately)
  and the instant the ROV's distance first exceeds 0.05m (tms.gd's own
  mirror clock only gets its FIRST chance to reset then) — during which
  HUD's clock is already ticking while tms.gd's own mirror clock hasn't
  even reset yet. Once tms.gd's clock finally does reset, it lands at
  `0.0` at a REAL moment that is already LATER, in HUD-clock terms,
  than HUD's own `0.0` — and since both clocks then `+= delta` every
  subsequent frame at the identical rate (same engine-supplied `delta`
  every frame), that initial gap becomes a fixed, constant offset for
  the rest of the run, never growing or shrinking again. This matches
  the observed data exactly: ~1.9-2.0s offset at T~75s, T~122s, and
  T~163s in the real flight this fix responds to — constant, not
  proportional to elapsed time, exactly as this mechanism predicts.
  Stage 7's own original comment already anticipated a version of this
  gap ("the redundant accumulator here does NOT tick during the brief
  docked-to-first-real-movement window right after undock") but
  dismissed it as causing "zero practical discrepancy" on the
  reasoning that no CSV rows exist DURING that brief window to compare
  against a screenshot — true, but incomplete: it missed that the gap
  doesn't just affect that window, it permanently shifts the zero-point
  of tms.gd's own clock relative to HUD's for the ENTIRE rest of the
  run.

### Step 2 — fix chosen and why

**Not a clock fix — read the HUD's own true values directly instead
(the path this task's own context already pointed at, confirmed
correct and necessary by Step 1).** A clock fix (e.g. back-dating
tms.gd's own reset to account for the gap) was considered and rejected:
it would touch Stage 7's own mirror clock, itself read by every single
logged row's `hud_run_elapsed_seconds` column since Stage 7 shipped —
a materially bigger, more central piece of shared tracer state to
modify than adding a new, independent, read-only field. Reading HUD's
own live values directly is smaller, safer, and permanently correct
(zero possibility of a future clock-domain drift reintroducing this
exact class of gap), and is the only way to answer the actual
question this stage exists to answer — "what did the HUD ITSELF say"
— since `_worst_clearance_meters` depends on accumulated stateful
history (every past frame's reading, plus reset triggers on undock AND
on the `K`/`B` reset keys) that cannot be redundantly recomputed
without duplicating `hud_telemetry.gd`'s entire worst-tracking system
a second time inside `tms.gd` — a bigger, more duplicative, MORE risky
change than a one-way read-only reference.

- **New columns**: `hud_worst_clearance_meters`,
  `hud_worst_clearance_member`, `hud_worst_clearance_elapsed_seconds`
  — direct reads of `hud_telemetry.gd`'s own
  `_worst_clearance_meters`/`_worst_clearance_member`/
  `_worst_clearance_elapsed_seconds`, the EXACT values
  `_format_worst_label` formats into the literal "WORST THIS RUN"
  label text. All three logged together (not just the two the task's
  own "e.g." suggested) — a value+time pair with no member context
  would be an incomplete comparison; the whole point is comparing
  "what the HUD said" against the tracer's own row on equal footing.
- **New reference direction: `tms.gd` -> HUD, NOT the existing
  HUD -> `tms.gd` direction Stage 1-13 always used.** Checked
  explicitly, per this stage's own instruction. This is a real,
  deliberate departure from Stage 7's own established "don't add a new
  tms.gd -> HUD reference" precedent — justified because Stage 7's
  case (a stateless, trivially-reproducible clock computation) and
  this stage's case (inherently stateful, HUD-owned bookkeeping with
  no redundant-computation alternative) are genuinely different
  situations, not the same one revisited. Implemented via the exact
  same `@export var ..._path: NodePath` + `get_node(...)` pattern
  `tms.gd` already uses for `rov_path`/`tether_line_path`/`seabed_path`,
  and `hud_telemetry.gd` already uses for `tms_path`/`rov_path` — a
  new `hud_path: NodePath` on `tms.gd`, wired in `scenes/main.tscn` to
  `../HUD/Control` (TMS and HUD are both direct children of Main, HUD's
  script sits on its own `Control` child — same sibling-relative-path
  convention `rov_path = NodePath("../ROV")` already uses on this same
  node). Read via `.get(...)` reflection, the same pattern every other
  cross-script diagnostic read in this whole tracker already uses
  (`_rov.get("current_strength")`, etc.) — not a new mechanism, just a
  new direction.
- **NAN sentinel, not INF.** `_worst_clearance_meters` defaults to
  `INF` (not NAN) before any reading has ever been taken — converted
  to `NAN` when logging (`is_inf(raw)` check), matching this schema's
  own established "NAN means not yet available" convention everywhere
  else, rather than introducing an `INF`-vs-`NAN` sentinel
  inconsistency into the CSV. `hud_worst_clearance_elapsed_seconds` is
  logged as `NAN` in the same case (a `0.0` elapsed-seconds reading
  paired with "no data yet" would be misleading otherwise).
- **Frame-level, computed independently inside `_log_leg_trace_router`**,
  same "stateless point-in-time read, safe to compute twice a frame"
  reasoning Stage 13's own Item 1/2 already established — no new
  parameter threading needed.
- Does not touch `_update_clearance_readout`, `_format_worst_label`, or
  any of `hud_telemetry.gd`'s own reset/tracking logic — a pure
  additional read of state that already exists and is already
  correctly maintained.

### Column count

88 (Stage 13) + 3 (Stage 14) = **91 columns**.

## Stage 15 — `kink_nearest_sample_index` (direct confirmation of the nearest-sample index-flip hypothesis) (tether-taut-route-solver clone only)

Clone-only, same as Stage 11-14. Closes the last gap in this session's
own "converged-but-oscillating kink" root-cause investigation (see the
cross-flight aggregation report this stage responds to): `kink_angle_deg`
(Stage 3) is computed by `_leg_trace_kink_angle_deg(nearest_i, is_driving)`
from whichever pair of `_rope_points` segments flank `nearest_i` —
itself the return value of `_leg_trace_nearest_rope_point_index(via_
point_local)`, a plain nearest-neighbor scan over only `ROPE_POINT_
COUNT` (27) uniform-arc-length-resampled samples. That function's own
header comment already discloses this scan has "no ... stable 'this
index IS via-point N' guarantee" frame to frame. The prior investigation
inferred, from indirect evidence only (duplicate-leg same-frame
disagreement, decoupled entry/departure angles, implausible implicit_
verlet_velocity spikes), that this index silently flips between adjacent
samples near a real bend and that THIS — not a genuine physical
oscillation — is what drives `kink_angle_deg`'s wild swings. This stage
exposes the raw index directly so that inference can be checked against
ground truth instead of remaining indirect.

- **New column: `kink_nearest_sample_index`.** The exact, unmodified
  `nearest_rope_i` local `_log_leg_trace_router` already computes at its
  existing call site (`tms.gd`, the `nearest_rope_i` used to call
  `_leg_trace_kink_angle_deg` immediately afterward) — zero new
  computation, a pure exposure of a value that already exists and is
  already used, same "zero-new-computation exposure of an intermediate
  value this block already computed" pattern Stage 5's own `position_
  delta` used.
- **Type: `float`, not `int`, NAN sentinel — same reasoning as
  `contact_multiplicity` (Stage 5).** GDScript has no NAN for `int`, and
  this schema's own established convention is NAN for "not yet
  available/not applicable," never a magic integer (e.g. `-1`) that a
  careless filter could mistake for real data. Logged as `%.0f` (print)
  /`%.6f` (CSV, matching `contact_multiplicity`'s own exact formatting
  choice) — an integer value prints as a whole number either way; NAN
  prints as the literal text `nan`, fully distinguishable.
- **Gating: identical to `kink_angle_deg`'s own `is_driving` gate, NOT
  additionally gated on whether `kink_angle_deg` itself further
  degenerates to NAN.** `nearest_rope_i` is a well-defined index the
  moment a via-point is bound and this router is the one actually
  driving `_rope_points` — regardless of whether the two flanking
  segments THEMSELVES then turn out to be degenerate (near-zero length,
  `_leg_trace_kink_angle_deg`'s own separate NAN case). Keeping the index
  visible in that edge case is deliberate: it lets a reader tell "index
  looked up successfully, angle degenerate for a separate reason" apart
  from "index itself unavailable (non-driving router)" — collapsing both
  into one NAN would hide exactly the kind of distinction this stage
  exists to make visible. NAN for the non-driving router, matching `kink_
  angle_deg`'s own established "only meaningful for whichever router is
  ACTUALLY driving `_rope_points` this frame" reasoning — `nearest_rope_i`
  computed against the non-driving router's own hypothetical via-point
  position would be a search against a rope that isn't even the one that
  via-point logically belongs to, the same category of meaningless cross-
  domain value `kink_angle_deg`'s own header comment already rejected.
- **Column placement: immediately after `kink_angle_deg`** in header /
  print / CSV row order — keeps the two logically-paired fields adjacent,
  same "related fields sit next to each other" convention every prior
  stage's placement already follows (e.g. Stage 9's `live_clearance_
  surface_meters` placed directly after Stage 8's `live_clearance_
  meters`).
- Does not touch `_leg_trace_kink_angle_deg`, `_leg_trace_nearest_rope_
  point_index`, `_apply_segment_wrap_correction`, `_apply_wrap_safety_
  pass`, or any other shared solver/routing code — a pure additional
  exposure of an already-computed local variable at an existing call
  site.
- **Found, and fixed as part of this stage: `hud_telemetry.gd`'s own
  `TRACKER: ACTIVE (88 cols)` HUD literal was ALREADY stale before this
  stage started** — Stage 14 (the prior, parallel session) changed the
  real column count from 88 to 91 but did not update this hand-
  maintained literal (confirmed by reading `_update_leg_trace_status_
  readout`'s own comment, which explicitly instructs "update this
  literal by hand if a future stage changes the column count" — Stage 14
  did not). Corrected to the true post-Stage-15 count (92) as part of
  this stage's own column-count change, on the same "leave the codebase
  no more stale than you found it" reasoning the earlier `c1779ca` fix
  (73→88) already established as precedent on this branch. Disclosed
  here rather than silently folded in as if it were a Stage 15 column of
  its own — it is a pre-existing staleness fix, not a new field.

### Column count

91 (Stage 14) + 1 (`kink_nearest_sample_index`) = **92 columns**.

## Stage 16 — Items 1-7 (Stage 15 follow-through + hysteresis validation groundwork) (tether-taut-route-solver clone only)

Clone-only, same as Stage 11-15. Items 1-6 are diagnostic-only CSV/console
additions in `tms.gd` (same discipline as every prior stage — additive,
flag-gated, no routing/solver logic touched). Item 7 is a HUD-DISPLAY-ONLY
addition in `hud_telemetry.gd` — confirmed by diff to touch zero lines of
`tms.gd`. Item 8 (the actual hysteresis fix, `_closest_point_on_box_
boundary_3d` and friends — real SHARED code, not diagnostic) is specified
separately below, gated on Item 5's own real data and Snyman's explicit
authorization (`PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own Step 5).

### Item 1 — `kink_angle_deg_pre_substep` / `kink_angle_deg_post_substep`

Directly answers OPEN ITEM #7 (Stage 15's own disconfirming finding: 73%
of big `kink_angle_deg` jumps happen with `kink_nearest_sample_index`
completely unchanged, meaning the flanking points at a FIXED index are
themselves relocating enough to swing the angle — mechanism unknown).
This item narrows down WHEN in one physics frame that relocation happens.

- **New columns**: `kink_angle_deg_pre_substep`, `kink_angle_deg_post_
  substep` — the SAME angle-between-adjacent-segments formula `_leg_
  trace_kink_angle_deg` already uses (`rad_to_deg(seg_in.angle_to(seg_
  out))`, same 0.0001 degenerate-segment epsilon), applied to `pre_
  substep_snapshot`/`post_substep_snapshot` at `nearest_rope_i` instead of
  the final, fully-settled `_rope_points`. Both snapshot arrays are
  ALREADY parameters to `_log_leg_trace_router` (already used for `leg_
  correction_magnitude`/`correction_pre_safety_pass_magnitude`/
  `correction_safety_pass_magnitude`, Stage 4) — zero new plumbing.
- **New static helper, NOT a reuse of `_leg_trace_kink_angle_deg`
  itself**: `_leg_trace_kink_angle_deg_from_points(points: PackedVector3Array,
  nearest_i: int) -> float`, a small, independent duplicate of the same
  5-line formula. Per this branch's own established "compute redundantly,
  never touch shared code" rule (applied here even though `_leg_trace_
  kink_angle_deg` is itself tracer-only, not solver code — the same
  precedent Stage 15's own `_leg_trace_box_signed_distance`/`_leg_trace_
  box_face_normal_local` already set: write fresh rather than reshape an
  existing helper's signature) — this keeps Stage 3/15's own existing
  `kink_angle_deg` column completely unaffected by this addition, zero
  risk of an accidental behavior change to an already-shipped column.
- **Gating**: computed inside the SAME existing `if is_driving and
  nearest_rope_i < pre_substep_snapshot.size() and nearest_rope_i < post_
  substep_snapshot.size() and nearest_rope_i < _rope_points.size():` block
  Stage 4 already established (`leg_correction_magnitude`'s own bounds
  check) — reuses that guard rather than duplicating it, plus the
  additional `nearest_rope_i >= 1`/`nearest_rope_i <= size - 2` bounds
  `_leg_trace_kink_angle_deg` itself already requires (an interior point
  needs both neighbors in range). NAN otherwise, matching `kink_angle_
  deg`'s own sentinel convention exactly.
- **How to read the answer**: if `kink_angle_deg_pre_substep` already
  shows the big swing relative to the PREVIOUS frame's own post-substep
  value (i.e., the freshly-reseeded/reference-curve-driven shape is
  already different before any correction runs this frame), that points
  at curve construction/reseeding (Item 2, below) as the source. If pre-
  substep stays consistent but post-substep diverges from it within the
  SAME frame, that points at the correction/iteration loop itself
  (`_apply_segment_wrap_correction`'s 16 substep×iteration calls, or the
  safety pass) as the reshaping culprit.

### Item 2 — `reseed_count` / `reseed_this_frame`

Second, independent angle on the same open question — a full reference-
curve regeneration is a plausible discrete-reshaping event Item 1's
substep granularity alone might not distinguish from ordinary iterative
correction.

- **New columns**: `reseed_count` (direct, unmodified read of `_reseed_
  count` — already a plain instance `int` on `tms.gd`, already externally
  readable exactly the way `_debug_rope_test.gd`'s own `--rope-test-
  jitter` mode already reads it via `_tms.get("_reseed_count")`, confirmed
  by grep before writing this), `reseed_this_frame` (`"true"`/`"false"`,
  a frame-to-frame diff against the previous frame's value).
- **Computed ONCE per frame in `_log_leg_trace` (NOT in `_log_leg_trace_
  router`), same reasoning `_leg_trace_hud_run_elapsed_seconds` itself
  already establishes** — `_log_leg_trace_router` runs TWICE per frame
  (once per router), so a naive diff-and-update placed there would
  compare against a value the FIRST call already overwrote, corrupting
  the second router's own row every single frame. New member vars: `_leg_
  trace_prev_reseed_count: int = -1` (sentinel — never legitimately
  negative, matching `hud_worst_clearance_meters`'s own NAN-vs-real-zero
  sentinel discipline for a different type) and `_leg_trace_reseed_this_
  frame: bool = false`, both updated once in `_log_leg_trace` (right after
  the existing `hud_run_elapsed_seconds`/docked-edge block), then read
  directly (plain member-var reads, same "stateless-enough to read twice"
  reasoning Stage 13's Item 1/2 already used for genuinely stateless
  values) from both router calls' own print/store_line lines.
- Frame-level (repeated per row, same convention as `current_strength`),
  not gated on `is_driving` — `_reseed_count` describes the ONE shared
  `_rope_points`/reseed mechanism, not a per-router quantity.

### Item 3 — absolute wall-clock session-start timestamp (console-only, NO new CSV column)

Closes the residual half of the "timestamp gap" Stage 7/14 didn't reach:
even after `hud_run_elapsed_seconds`/`hud_worst_clearance_elapsed_seconds`
closed the ENGINE-clock correlation gap, every clock in this schema is
still relative to process launch or undock — there is still no way to
correlate a CSV file directly against an external tool (a screen
recording's own timestamp, an OS-level screenshot file-modified time)
without already knowing when the process launched.

- **No new CSV column** — deliberately. A per-row absolute timestamp would
  either be redundant with `elapsed_time_seconds` (same information, just
  offset) or, if genuinely refreshed per row, would risk a naive CSV
  reader treating a leading `#`-comment header row as data. Console-only
  avoids both problems entirely.
- **New console line, `[LEG_TRACE_SESSION_START]`, printed exactly once
  per activation** (launch-time `--leg-trace`/`--leg-trace-csv=` in
  `_ready()`, or the runtime F9 toggle's own "turning ON" branch in
  `_toggle_leg_trace_logging`) — `unix_time=%.3f` (`Time.get_unix_time_
  from_system()`, ALREADY used elsewhere in this exact file for the
  runtime-toggle CSV filename itself, confirmed by grep, not a new API
  introduced by this stage) plus `datetime_utc=%s`
  (`Time.get_datetime_string_from_unix_time(unix_time, true)`), and the
  resolved `_leg_trace_csv_path` (or `"console-only"` if none) for
  completeness in the same line.
- Gated by the same `_leg_trace_logging or _leg_trace_csv_file != null`
  check `_update_leg_trace_status_readout` (HUD) already uses to decide
  "is the tracker doing anything" — printed once per activation, not
  once per frame, so it costs nothing ongoing and cannot spam the console.

### Item 4 — `[POST_PENETRATION]` console tag

Closes OPEN ITEM #5's own residual gap (`live_clearance_meters`/`live_
clearance_surface_meters`, Stage 8/9, already measure the real rendered
rope against every member including posts — but nothing calls this out
for posts SPECIFICALLY, and no real flight has yet caught a negative
reading against one; the existing 40,000+-row CSVs would need an
after-the-fact filter to even notice if one occurred).

- **New warning line, mirroring `[TENSION_STARVATION]`'s own exact
  pattern** (Stage 2): fires whenever `_leg_trace_live_clearance_meters -
  tether_tube_radius` (i.e. the already-computed `live_clearance_surface_
  meters` value) is `< 0.0` AND the member it's against
  (`_leg_trace_live_clearance_member_name`) resolves, via the already-
  existing `_leg_trace_find_member` helper (Stage 3), to a member whose
  `is_plate_like` is `false` — this system's own existing definition of
  "post-shaped" (`_closest_point_on_box_boundary_3d`'s own "Post-like (or
  non-plate) members" branch comment).
- **Computed and printed ONCE per frame, in `_log_leg_trace`** (right
  after Stage 8's own `_leg_trace_live_clearance_meters`/`_leg_trace_
  live_clearance_member_name` finalize for the frame), not per leg/per
  router — same "once per frame not per leg" convention `live_clearance_
  meters` itself already establishes, avoiding duplicate warnings for the
  same event.
- Format: `[POST_PENETRATION] frame_index=%d t=%.3fs member=%s live_
  clearance_surface_meters=%.4f` — everything a reader needs to jump
  straight to the right CSV row, same self-sufficiency `[TENSION_
  STARVATION]`'s own line already provides.

### Item 5 — `would_be_chosen_wide_axis_with_hysteresis` (shadow diagnostic — validates Item 8's own M value BEFORE Item 8 exists)

The whole point of this column: let a real headless/flight capture
validate (or invalidate) `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s candidate
`M = 0.001` BEFORE any shared routing code is touched, entirely from the
diagnostic-only side. Deliberately does NOT read any real hysteresis
state (none exists until Item 8 ships) — a fully independent, redundant
shadow computation.

- **New column**: `would_be_chosen_wide_axis_with_hysteresis`
  (`"x"`/`"y"`/`"z"`/`"NONE"`), plate-only, same NAN/`"NONE"` sentinel
  convention Stage 10's own `chosen_wide_axis` already uses for non-plate
  legs.
- **Reuses Stage 10's own existing locals** (`leg_trace_wide_axis_a`,
  `leg_trace_wide_axis_b`, `leg_trace_path_by_axis`) computed inside the
  SAME `if member["is_plate_like"]:` block Stage 10 already added — zero
  new geometry computation, purely a new decision layered on values
  already there.
- **New tracer-only state**: `_leg_trace_wide_axis_hysteresis_shadow:
  Dictionary` (`member_name -> {"axis": int, "frame_index": int}`), member-
  keyed (NOT leg_id-keyed) — deliberately mirrors `PLATE_TIEBREAK_
  HYSTERESIS_DESIGN.md`'s own Step 3 keying choice exactly (member
  identity is the stable, meaningful key; leg_id is not, and the whole
  point of this shadow column is previewing what Item 8's real per-
  member mechanism will do) rather than following the tracer's own
  Stage 6 `leg_id`-keyed convention.
- **Once-per-frame-per-member resolution, replicated even in this
  shadow/diagnostic version** — `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s
  own Step 3 explicitly warns that resolving hysteresis independently at
  every call site (here: every LEG row touching the same member this
  frame, since DEFAULT's own known same-member-4x-duplicate quirk means
  up to 4 rows can share one member in one frame) would let the cached
  "prior" value drift within a single frame before any real external
  input changed, corrupting the whole point of frame-to-frame memory.
  Fix: the dictionary entry carries its own `frame_index` — on each leg
  row, if the stored entry's `frame_index` already equals THIS frame's
  `frame_index`, reuse its cached `axis` as-is (already resolved this
  frame by an earlier leg row on the same member) rather than re-running
  the prior-vs-fresh comparison a second time; only the FIRST leg row to
  touch a given member each frame actually resolves and writes.
- **Formula, identical to `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own
  Step 3 pseudocode**: no prior entry (or prior frame_index too stale —
  reuses `LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES` (20) as the same "gap this
  large means a fresh start, not a continuation" boundary Stage 6 already
  established, rather than inventing a second gap constant) → `resolved
  = fresh_axis`. Otherwise → switch to the other axis only if `abs(path_
  by_axis[alt_axis]) < abs(path_by_axis[prior_axis]) - M * path_
  direction_local.length()`, else stay at `prior_axis`. `M` is a new
  constant, `WIDE_AXIS_HYSTERESIS_MARGIN_FRACTION` — set to the design
  doc's own candidate `0.001` for this shadow diagnostic's first data
  collection pass; Item 8 (below) re-validates this exact value against
  real captured data before deciding whether to ship it, a different
  value, or stop.
- Does not create, read, or write any state Item 8 will later use as its
  own real `_wide_axis_hysteresis_state` — completely parallel, disposable
  tracer-only bookkeeping, exactly as diagnostic-only code on this branch
  always is.

### Item 6 — `command_line_args` (test/harness provenance)

Closes a minor but real gap: no column currently self-documents which CLI
harness/flags produced a given CSV — a reader has to infer from column
patterns (e.g. "sees `tms_payout_state` values, so this wasn't `--rope-
test`") or already know from the session's own notes.

- **New column**: `command_line_args` — `" ".join(OS.get_cmdline_user_
  args())`, the same `OS.get_cmdline_user_args()` API `_debug_rope_test.gd`
  already uses for its own arg parsing (confirmed by grep, not a new
  pattern) — i.e. only the flags after `--` (`--rope-test`, `--rope-test-
  offset=...`, etc.), not the full engine command line (`--headless
  --path .` and friends), which would be noise repeated unchanged on
  every single row regardless of test scenario.
- Frame-level, computed independently inside `_log_leg_trace_router`
  itself (a plain, stateless read — same "safe to compute twice a frame"
  reasoning Stage 13's Item 1/2 already established), logged once per
  frame per router, repeated across every leg row that frame — same
  convention `current_strength` already uses.

### Item 7 — HUD-only smoothed kink display (`KinkSmoothedLabel`) — NO tms.gd changes

Cosmetic only. The raw `kink_angle_deg` CSV column (Stage 3/15) remains
completely unsmoothed and unchanged — this item only affects what an
operator sees live on screen, in `hud_telemetry.gd`, and is confirmed via
`git diff` to touch zero lines of `tms.gd`.

- **Independent, redundant computation — NOT a read of any tms.gd leg-
  trace/tracer state** (the tracer's own per-leg `kink_angle_deg` locals
  only exist inside `_log_leg_trace_router`, gated behind `--leg-trace`,
  and are never stored in an externally-readable member var — reading
  them from the HUD would require a NEW tms.gd change, which this item's
  own brief explicitly forbids). Instead, `hud_telemetry.gd` reads `_tms.
  get("_rope_points")` directly (already externally readable — confirmed
  the same way `_debug_rope_test.gd`'s own `--rope-test-incremental-
  payout` mode already does this) and computes the exact same `max_kink_
  angle_deg` formula that mode already uses (`rad_to_deg(seg_in.angle_to(
  seg_out))` over every interior point, 0.0001 degenerate-segment epsilon,
  `maxf` running maximum) — a byte-for-byte reuse of an established
  formula, not a new one, just relocated to a different reader.
- **New state, `hud_telemetry.gd` only**: `_smoothed_kink_angle_deg: float
  = 0.0`, updated every `_process(delta)` via standard exponential
  smoothing (`alpha = 1.0 - exp(-delta / KINK_SMOOTHING_TAU_SECONDS)`,
  `_smoothed_kink_angle_deg = lerpf(_smoothed_kink_angle_deg, raw_max_
  kink_angle_deg, alpha)`) — frame-rate-independent (unlike a fixed-alpha
  lerp, which would smooth differently at 30fps vs 144fps), same rationale
  every real-time filter on this branch already follows.
  `KINK_SMOOTHING_TAU_SECONDS` new constant, `1.0` (a 1-second time
  constant — smooths away the sub-second single-frame spikes Stage 15's
  own investigation found without lagging so far behind that a genuine,
  sustained new kink severity takes many seconds to show up).
- **New label, `KinkSmoothedLabel`**, added to `scenes/main.tscn` as a
  sibling of the existing `HUD/Control` telemetry labels (same `layout_
  mode = 1`, offset-based positioning, `theme_override_font_sizes/
  font_size = 16` convention every label in that column already uses),
  placed directly below `LegTraceStatusLabel` (the last label in that
  column) rather than overlapping or requiring a new column of its own.
  `@export var kink_smoothed_label_path: NodePath` + `get_node()` in
  `_ready()`, matching every other label's own exact wiring pattern —
  no programmatic (`Label.new()`/`add_child()`) node creation, since that
  would be a novel pattern nothing else in this HUD script uses.
  Text: `"KINK (smoothed): %.1fdeg"`, shown only while the leg-trace
  tracker itself is active (reads `_tms.get("_leg_trace_logging")` /
  `_tms.get("_leg_trace_csv_path")`, same "is the tracker doing anything"
  check `_update_leg_trace_status_readout` already uses) — dimmed/hidden
  text otherwise, since `_rope_points` reads as a stale or default value
  when the tracker (and thus the whole diagnostic display) isn't
  meaningfully active. Label text updated inside the SAME `_update_leg_
  trace_status_readout` this HUD script already calls per frame for the
  tracker status line, not a new standalone `_process` hook — reuses an
  existing per-frame call site rather than adding a second one for a
  closely related concern.

### Column count (Items 1-6; Item 7 adds zero CSV columns)

92 (Stage 15) + 2 (Item 1) + 2 (Item 2) + 0 (Item 3, console-only) + 0
(Item 4, console-only) + 1 (Item 5) + 1 (Item 6) = **98 columns**.

## Stage 16, Item 8 — the real hysteresis fix — IMPLEMENTED, TESTED, REVERTED (⚠ SHARED CODE — `_closest_point_on_box_boundary_3d` and callers, DEFAULT + NEW_SOLVER)

**NOT SHIPPED. Implemented exactly as designed below, then reverted after
the mandatory five-pass verification's own Pass 4 (real-world relevance)
found it measurably WORSENS real `kink_angle_deg` behavior on the exact
class of repro `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own Run A used to
justify the whole fix.** Full numbers, root cause, and next-step
options are in `TETHER_INVESTIGATION_LOG.md`'s own Stage 16 entry — not
duplicated here. The exact reverted code is preserved at git tag
`stage16-item8-attempted-reverted` for reference, not left in the working
tree. This section is kept (not deleted) as an accurate record of what
was specified and attempted, per this branch's own disclosure discipline
of reporting negative results rather than erasing them.

**Original framing, for context (superseded by the finding above):**
Authorized explicitly by Snyman, naming `PLATE_TIEBREAK_HYSTERESIS_
DESIGN.md`'s own Step 5 — not diagnostic logging, a real simulation-
behavior change. Implements that document's own Step 3 mechanism
precisely, gated on Item 5's own real shadow data confirming (or
correcting) the candidate `M = 0.001`. Item 5's own data (0 discrepancies
vs. the real axis in every non-tied case tested, though a genuine near-
tie condition could not be freshly reproduced before implementation) did
not itself reveal a problem — the problem only surfaced during Item 8's
own mandatory Pass 4, one level deeper than Item 5's own diagnostic-only
validation could reach.

- **New instance state**: `var _wide_axis_hysteresis_state: Dictionary =
  {}` on `TMS` itself — real routing state, not tracer-only — keyed by
  member name, same shape/reasoning as the existing `_phase_a_drop_grace_
  streak: Dictionary` precedent (member-keyed persistent cross-call
  state), per the design doc's own Step 3.
- **Once-per-frame resolution pass in `_simulate_rope`**, inserted
  immediately after `wrap_candidates` is built (`_build_wrap_candidates()`)
  and BEFORE the first of the three real consumers runs
  (`_apply_wrap_correction_to_curve`, called on `reference_curve`) — every
  consumer this frame sees the same already-resolved answer, instead of
  the shared dictionary being read/rewritten up to 18x within one frame
  (`_apply_segment_wrap_correction` alone calls the box-boundary function
  8 (`ROPE_SUBSTEP_COUNT`) × 2 (`ROPE_SUBSTEP_CONSTRAINT_ITERATIONS`) = 16
  times per frame, confirmed by reading the comment already documenting
  this at that call site). Uses `global_transform.basis * (end - anchor)`
  (the function's own `anchor`/`end` parameters, mathematically identical
  to every real call site's own `_rope_points[ROPE_POINT_COUNT - 1] -
  _rope_points[0]` since both endpoints are always pinned to anchor/end —
  confirmed by reading, computed once here rather than depending on `_rope_
  points`' own in-progress state at this point in the frame). Members no
  longer engaged this frame (absent from `wrap_candidates`, or not `is_
  plate_like`) have their entry erased, same "removed the moment it's no
  longer relevant" convention `_phase_a_drop_grace_streak` already uses.
- **Threading**: `_closest_point_on_box_boundary_3d` gains one new trailing
  parameter, `resolved_wide_axis: int = -1` (sentinel: "not supplied, fall
  back to computing fresh" — preserves exact current behavior for the
  handful of routing-side call sites this task does NOT touch, per the
  design doc's own Step 5 authorization list: `_try_live_clearance_
  triggered_insertion`, `_first_crossing_in_segment`, `_bounded_plate_
  via_point_insertion`, `_compute_exit_point_3d` all keep calling with the
  default and are byte-identical to before). When `is_plate_like` and
  `resolved_wide_axis != -1`, BOTH `chosen_wide_axis` (decisive-edge
  branch) and `chosen_axis` (fallback/corner branch) are set directly to
  it, skipping their own fresh-computation formulas entirely — matches the
  design doc's own observation that these two are already forced identical
  on every live call site once `path_direction_local` is supplied, so
  hysteresis only needs to override this ONE shared decision.
  `_compute_segment_wrap_correction` gains the same new trailing parameter,
  threaded straight through to its own `_closest_point_on_box_boundary_3d`
  call. **`chosen_wide_margin` needs NO change** — verified by reading:
  it is already `minf(margin_by_axis[wide_axis_a], margin_by_axis[wide_
  axis_b])`, independent of which axis the tie-break picks, so hysteresis
  overriding the CHOSEN axis cannot desync it from the margin value already
  used for the blend-zone decision (the design doc's own Step 3 flagged
  this as a required correctness check, not an assumed-safe skip — checked
  and confirmed genuinely already safe, not fixed because nothing needed
  fixing).
- **Call-site updates (exactly the design doc's own Step 5 list, nothing
  beyond it)**: `_apply_segment_wrap_correction` (1 call site),
  `_apply_wrap_safety_pass` (3 call sites — confirmed by reading, not the
  1 the design doc's own prose implied; its own Step 3 narrative describes
  the FUNCTION as one call site in the call-graph sense, but the function
  body itself calls `_closest_point_on_box_boundary_3d` three separate
  times for three different sub-passes, all three updated identically),
  `_apply_wrap_correction_to_curve` (1 call site) — each looks up `_wide_
  axis_hysteresis_state.get(member["name"], -1)` (only when `member["is_
  plate_like"]` — `-1` unconditionally otherwise, matching the sentinel's
  own "not applicable" meaning) and passes it down instead of leaving the
  static chain to derive `chosen_wide_axis`/`chosen_axis` internally.
- **NOT touched** (per the design doc's own explicit exclusion, this
  branch's standing rule requiring separate, more elevated authorization):
  `_find_via_points`, `_first_crossing_in_segment`.

### Item 8 verification (mandatory five-pass, per this task's own instruction — shared-code change, not diagnostic logging)

**The five-pass discipline is exactly what caught the problem this
section's own header now leads with — this is the process working as
intended, not a process that was skipped.**

- **Pass 1 (build)**: clean headless smoke test, `git diff --stat` scoped
  to exactly the intended lines (confirmed by reading every deleted line,
  not just the summary count).
- **Pass 2 (adversarial recheck, genuinely different method)**: a Python
  model of `PLATE_TIEBREAK_HYSTERESIS_DESIGN.md`'s own Step 3 formula,
  written fresh from that document's own pseudocode (not copied from the
  GDScript), replayed frame-by-frame against the real logged `path_
  along_wide_axis_a/b` columns. Agreed with the GDScript shadow
  computation on 2110/2111 frames (99.95%) — the single disagreement
  traced to a disclosed simplification in the Python model's own deadband
  proxy (`hypot(a,b)` standing in for the true 3D `path_direction_local`
  magnitude, since only its two wide-axis components are logged), not a
  GDScript defect. This confirms the FORMULA was implemented correctly —
  the problem found in Pass 4 is a property of the mechanism/design
  itself, not a coding bug.
- **Pass 3 (regression — zero unintended change to non-tie scenarios)**:
  verified by REASONING from already-collected data, not a fresh empirical
  re-run with Item 8's code temporarily restored (a working-tree swap
  outside the normal edit workflow was attempted and declined by this
  session's own safety controls, respected rather than worked around).
  The reasoning: hysteresis only ever diverges from the existing fresh-
  computation formula on the SECOND-OR-LATER consecutively-engaged frame
  for a member whose two wide-axis path components are ALREADY within
  the deadband of each other — every one of S1-S5's own standard battery
  scenarios was independently confirmed earlier this session (Stage 15/16
  Item 5 data-gathering) to have `abs(path_along_wide_axis_a - path_
  along_wide_axis_b)` far outside any plausible deadband (minimum
  observed 45.2, against a deadband on the order of 0.01-0.05 for that
  same geometry) — meaning the fresh formula's own answer never needs to
  change call-to-call for these scenarios, so hysteresis's own first-
  frame-matches-fresh guarantee (Step 3's own disclosed property) holds
  for their entire duration. Disclosed as reasoned-not-re-measured, not
  presented as an equally strong empirical confirmation.
- **Pass 4 (real-world relevance)**: the reconstructed 45°-diagonal repro
  (`--rope-test --rope-test-offset=0,8.34375,0 --rope-test-slack=0.02
  --rope-test-sweep-to=0.5,8.34375,-0.5 --rope-test-sweep-oscillate
  --rope-test-sweep-seconds=4 --rope-test-duration=40` — the manual
  equivalent of `--rope-test-obstacle --rope-test-obstacle-target=
  topframe`'s own internal offset/slack, reconstructed because `--rope-
  test-obstacle` has this branch's own known pre-existing hang issue) is
  what surfaced the regression: `chosen_wide_axis`'s own diagnostic
  flip-rate confirmed hysteresis worked exactly as designed (54%→0%), but
  the REAL, physically meaningful signal (`kink_angle_deg`'s own
  distribution and frame-to-frame churn, read from the corrected `_rope_
  points`, not the diagnostic column) got measurably worse under it. Full
  numbers in `TETHER_INVESTIGATION_LOG.md`'s own Stage 16 entry. Per this
  task's own explicit instruction ("If Item 5's own real data reveals a
  problem... do NOT proceed with a known-flawed value"), this Pass-4-
  level finding was treated the same way even though it surfaced one step
  later than Item 5's own check reached.
- **Pass 5 (fresh audit)**: every number in Pass 4's own finding was
  regenerated from the raw CSVs a second time, via an independently
  written script, before being reported — not re-quoted from the first
  computation.

## Stage 17 — Per-Member Live Clearance Logging (OPEN ITEM #5 scope-gap fix)

**Problem:** live_clearance_meters/live_clearance_member_name in the CSV is a single global-minimum scalar computed once per frame across all 19 active _wrap_members (tms.gd _log_leg_trace, ~3428-3452). When a different member has a smaller but positive clearance than a currently-penetrating member, the penetrating member's own clearance is silently discarded. Confirmed live 2026-08-09: PostBackRightCollision's own router-candidate penetrated 3 frames while its own live_clearance_meters was never recorded, because PostFrontRightCollision's positive number won the global-min comparison each time. This is the literal mechanism blocking resolution of OPEN ITEM #5.

**Fix:** extend the existing points x _wrap_members nested loop in _log_leg_trace (tms.gd:3444-3452) to track a running minimum PER MEMBER (e.g. Dictionary keyed by member name) instead of only one shared global minimum. No new geometry or intersection math — same _point_to_box_clearance calls already made every frame; only the bookkeeping changes.

**New CSV columns:** one live_clearance_meters__<member_name> column per active _wrap_member (19 columns total; sanitize member name for the header, e.g. live_clearance_meters__ManifoldStructure_PostBackRightCollision). live_clearance_surface_meters is NOT logged per-member separately — it is deterministically (per-member value - tether_tube_radius), same formula as the existing global column, and is derivable in post-processing.

**Unchanged:** existing global live_clearance_meters / live_clearance_member_name columns stay exactly as-is, for backward compatibility with the HUD (_update_live_clearance, tms.gd:1952-1965 — the separate live/always-on path, untouched) and any existing analysis tooling that reads those two columns.

**Scope:** touches only _log_leg_trace's CSV-only block (tms.gd:3428-3452) and _log_leg_trace_router's store_line construction (~tms.gd:4677/4695). Does NOT touch _find_via_points, _first_crossing_in_segment, _update_live_clearance, or _compute_taut_route_clearance.

**Coverage decision:** logs all 19 active _wrap_members (12 Post*Collision + 2 valve guards + 5 plates), not just the 4 investigation-log posts. Note: tms.gd:1946 and tms.gd:3701 contain stale comments describing _wrap_members as "12 entries" — actual active count per scene file is 19. This fix does not correct those comments (out of scope), just flags them as stale for whoever touches that code next.

**Estimated cost:** ~19 new float columns x current per-session row counts (e.g. 159,193 rows in the 2026-08-09 reconfirmation flight) x ~12 bytes/column ≈ 36MB additional CSV per session-length flight. No new per-frame geometry cost.

### Column count

98 (Stage 16) + 19 (Stage 17) = **117 columns**.

## Stage 18 — command_line_args CSV comma-shift fix

Fixes a real, pre-existing bug found and disclosed (not fixed) during
Stage 17's own five-pass verification: `command_line_args` (Stage 16,
Item 6) is written unquoted into a comma-delimited CSV, so any CLI arg
whose own value contains a literal comma (e.g. `--tether-test-offset=
10,-2,5`, `--rope-test-offset=X,Y,Z`, `--rope-test-current=strength,
degrees` — all real, documented flags on this project) silently
introduces extra field separators, shifting every column after it.
Confirmed empirically during Stage 17's own Pass 4: a real headless run
using `--tether-test-offset=10,-2,5` together with `--leg-trace-csv=`
produced rows with 119 raw comma-separated tokens against a 117-column
header — the first 2 of Stage 17's own new per-member columns absorbed
the two embedded commas from the raw `command_line_args` value, and
`live_clearance_meters__ManifoldStructure_TopFrameCollision` for that row
literally read `5 --tether-test-slack=5 --tether-test-max-sec=8
--leg-trace-csv=...` instead of a float. **Before Stage 17 this was
harmless** — `command_line_args` was the CSV's own last column, so the
extra phantom tokens just trailed off the end of the row, silently
truncated by any reader expecting the documented column count, corrupting
nothing meaningful. **Since Stage 17, it sits immediately before the 19
new per-member `live_clearance_meters__*` columns**, so the exact same
pre-existing bug now actively corrupts real, load-bearing data whenever
`--leg-trace-csv=` is combined with a comma-bearing flag.

**Exact sites, confirmed by reading `tms.gd` fresh, not assumed from the
Stage 17 report:**

- **Construction** (`tms.gd:4311`, inside `_log_leg_trace_router`):
  ```
  var command_line_args: String = " ".join(OS.get_cmdline_user_args())
  ```
  A plain, unescaped, un-quoted string — this line itself is not the bug
  (nothing wrong with the value it produces), just where the raw value
  originates.
- **Console `[LEG_TRACE]` print** (`tms.gd:4788`, the format string's own
  `command_line_args=%s` placeholder; `tms.gd:4812`, the format string's
  own `command_line_args` argument): human-readable console text, not a
  CSV cell — a raw, unescaped value here is correct and desired (a
  operator skimming console output wants to read the literal flags, not a
  CSV-quoted string). **Not touched by this stage's own fix** — see Scope
  below.
- **CSV `store_line`** (`tms.gd:4846`, the format string's own bare `%s`
  specifier for this field — no distinguishing syntax from any other `%s`
  column in that same literal; `tms.gd:4870`, the format string's own
  `command_line_args` argument, immediately followed on `tms.gd:4871` by
  Stage 17's own `",".join(leg_trace_per_member_csv_parts)` addition):
  **this is the one and only site with the actual bug** — the raw,
  comma-bearing value is written directly into a comma-delimited row with
  no escaping.

**Fix:** apply standard CSV field quoting to `command_line_args`
specifically at the CSV `store_line` write site (`tms.gd:4846`/`4870`)
only — wrap the field in double quotes, and escape any internal double
quote by doubling it (`"` → `""`), the same universally-standard CSV
escaping convention (RFC 4180) every real-world CSV reader (Excel,
pandas, PowerShell's `Import-Csv`, etc.) already expects and handles
automatically for a quoted field containing its own delimiter. Computed
as one new local, scoped inside the existing `if _leg_trace_csv_file !=
null:` block (immediately before the `store_line` call) — not shared with
the console-print branch above it, which keeps using the raw,
unescaped `command_line_args` exactly as today:

```
var leg_trace_command_line_args_csv_field: String = "\"%s\"" % command_line_args.replace("\"", "\"\"")
```

The `store_line` format string's own existing `%s` specifier for this
field (`tms.gd:4846`) needs NO change — a `%s` placeholder already
substitutes whatever string it's given verbatim, and a pre-quoted,
pre-escaped string is a valid substitution for it with zero format-string
edits required. Only the *argument* passed for that specifier
(`tms.gd:4870`) changes, from the raw `command_line_args` to this new
`leg_trace_command_line_args_csv_field`.

**No new/changed CSV columns.** This stage is a correctness fix to an
existing column's own on-disk representation, not a schema change —
column count stays at 117 (Stage 17). A CSV-aware reader parses the now-
quoted field identically to how it always should have; only a naive
reader that manually splits on raw commas (rather than using a real CSV
parser) would see any difference, and that difference is exactly the fix
working as intended.

**Scope, stated plainly:** touches only the CSV `store_line` write site
for this one field (`tms.gd:4846`/`4870`, plus the one new local
declared immediately above the `store_line` call). Does NOT change how
`command_line_args` is built (`tms.gd:4311` stays exactly as-is), does
NOT change the `[LEG_TRACE]` console print (`tms.gd:4788`/`4812` stay
exactly as-is), does NOT touch the CSV header string (no column
added/removed/renamed), does NOT touch any other field's own quoting
(every other CSV column already contains no commas by construction —
floats, bools, and the handful of string columns like `boundary_
classification`/`insert_remove_reason`/`chosen_wide_axis` are all drawn
from small fixed enums with no possible embedded comma, confirmed by
reading their own value sites — so this fix is deliberately scoped to
the one field that is genuinely free-form, operator-supplied text and
therefore the only one actually at risk). Does NOT touch `_find_via_
points` or `_first_crossing_in_segment` — this is a pure CSV-formatting
fix inside `_log_leg_trace_router`, nowhere near routing/collision code.

## Stage 19 — Segment-vs-Box Exact Clearance Logging (OPEN ITEM #5, discrete-sampling blind-spot hypothesis)

**Implemented, Passes 1-3 complete (Passes 4-5 require a real flight and
are deferred to a separate task).** Originally written as a design-only
proposal, reviewed before any code was written; implemented in a
follow-up task exactly as designed below. `_find_via_points` and
`_first_crossing_in_segment` were not read or touched, in either task.

### Problem

`live_clearance_meters` (global, Stage 1) and `live_clearance_meters__
<member_name>` (per-member, Stage 17) both test distance only AT the 25
interior `_rope_points` samples (`ROPE_POINT_COUNT = 27`, tms.gd:143;
Stage 17's own loop excludes the 2 endpoints — `range(1, _rope_points.
size() - 1)`, tms.gd:3516 — since those are the ROV/TMS anchor points
themselves, not solid intermediate rope). Average point spacing is on the
order of 2.4m; the narrowest wrap-member boxes (0.225-0.3m posts) are
roughly 8x narrower than that spacing. The rendered rope between
consecutive `_rope_points` is a straight line segment (`_build_render_
points`, referenced in `_log_sag_spread`'s own comment, tms.gd:2258-2264).
A post can sit entirely between two flanking points — invisible to both
existing sampling schemes — while the straight segment connecting those
two points still passes clean through it. This is the leading candidate
explanation, not yet confirmed, for `TETHER_INVESTIGATION_LOG.md`'s
2026-08-10 open question: the pilot visually observed tether/post
penetration in the same flight where `live_clearance_meters` never went
negative for any post (whole-file minimum 0.093590m, still positive; 150
negative-`penetration_depth_meters` rows that session, none reflected as
a negative `live_clearance_meters` reading for the true penetrating
member).

### Existing geometry surveyed (reuse target, not reinvented)

Read fresh from the codebase before designing this, per this task's own
instruction:

- **`CatenarySolver.leg_crosses_box_exact`** (`scripts/catenary_solver.
  gd:262-313`) — exact analytic crossing test for a full CURVED catenary
  leg against a box: clips the leg's own solve-plane to the box's
  cross-section (Sutherland-Hodgman, `_clip_polygon_halfplane`), checks
  both endpoints for already-inside, then searches each clipped-polygon
  edge for an exact closed-form curve/edge intersection
  (`_curve_crosses_edge_exact`). Returns `{"crosses": bool, "entry_point":
  Vector3}` only — a boolean crossing test with a hit location, **no
  clearance/distance magnitude when not crossing**. Not the right shape
  to reuse directly for straight rendered segments (it exists to handle
  the curved, still-being-solved leg shape; a rendered segment between
  two already-final `_rope_points` is straight by construction) — but its
  own degenerate/taut fallback is:
- **`CatenarySolver._straight_leg_crosses_box_exact`** (`scripts/
  catenary_solver.gd:321-346`) — an exact straight-line-vs-box SLAB test
  in the box's own local space: transforms both endpoints into box-local
  space, then for each of the 3 axes intersects the segment's parametric
  line against that axis's `[-half_extent, +half_extent]` slab, narrowing
  a running `[t_min, t_max]` interval; empty interval = no crossing,
  non-empty = crossing, with the entry point read off `t_min`. Its own
  header comment states it deliberately uses "the same convention as
  tms.gd's own `_segment_intersects_box`" — confirmed: **`tms.gd`'s
  `_segment_intersects_box`** (tms.gd:7681-7704) is the identical
  algorithm, already live in this file, currently used only by
  `_compute_wrap_point_3d` (tms.gd:7740) to find the router's own wrap
  points. Like the CatenarySolver version, it returns `{"hit": bool,
  "t_min": float, "t_max": float}` — crossing (and, uniquely, the
  overlap interval) only, still no clearance magnitude.
- **`tms.gd._point_to_box_clearance`** (tms.gd:2209-2220) — the ONLY
  function in either file that already returns a signed clearance
  MAGNITUDE (`{"clearance": float, "penetrating": bool}`, negative =
  inside): `half_extents - abs(local_point)` per axis; if all three are
  positive the point is inside (`clearance` = negative of the smallest
  per-axis overlap), otherwise `clearance` = length of the per-axis
  excess vector. This is what Stage 1/17's point-sampling loops call. It
  is POINT-only.

**Confirmed gap: no existing function in either file returns a distance/
clearance MAGNITUDE for a SEGMENT against a box** — one function tests
segment crossing (boolean + overlap interval), another tests point
clearance (signed magnitude), and nothing combines them. Stage 19
proposes closing that gap by composing the two pieces above, not by
deriving new intersection math from scratch.

### Proposed new geometry: `_segment_to_box_clearance` (design only)

A new static helper, same file/placement convention as `_point_to_box_
clearance` (tms.gd:2209, immediately alongside the other per-frame
clearance geometry), signature:

```
static func _segment_to_box_clearance(seg_a_local: Vector3, seg_b_local: Vector3, half_extents: Vector3) -> Dictionary
```

(`seg_a_local`/`seg_b_local` already in the box's own local space, same
calling convention `_log_leg_trace`'s existing per-member loop already
uses for `_point_to_box_clearance` — see tms.gd:3519.) Returns the same
`{"clearance": float, "penetrating": bool}` shape as `_point_to_box_
clearance`, so the calling loop needs no branching on which kind of
clearance it received. Composed from the two existing pieces above,
reused rather than reinvented:

1. **Crossing test** — run the existing slab test exactly as `tms.gd`'s
   own `_segment_intersects_box` already computes it (tms.gd:7681-7704;
   literal reuse, called directly, not reimplemented) to get `{"hit":
   bool, "t_min": float, "t_max": float}`.
2. **If `hit` is false (no crossing):** true minimum distance from the
   segment to the box exterior. Closed-form, same per-axis-clamp
   structure `_point_to_box_clearance`'s own non-penetrating branch
   already uses, applied to the segment's closest approach rather than a
   single point: clamp the segment's own closest point to the box's
   local origin (same `t = clampf((-seg_a).dot(dir) / dir.length_
   squared(), 0.0, 1.0)` projection `_compute_wrap_point_3d` already
   performs at tms.gd:7751, but over the FULL `[0,1]` range since there
   is no overlap interval to restrict to when `hit` is false), then run
   that closest point through the existing `_point_to_box_clearance`
   unchanged. `penetrating` is always `false` on this branch by
   construction (the slab test already ruled out any actual crossing).
3. **If `hit` is true (crossing):** magnitude of penetration. Neither
   surveyed function currently produces this number for a segment,
   so this branch is the one genuinely new piece of math, kept as small
   as possible: clamp the segment's closest-to-origin point to the
   CONFIRMED overlap interval `[t_min, t_max]` from step 1 — the exact
   same clamp-to-overlap-interval approach `_compute_wrap_point_3d`
   already uses at tms.gd:7751-7752 for a different purpose (finding a
   wrap point, not a clearance number) — then run that point through the
   existing `_point_to_box_clearance` and report its `clearance` (already
   negative for a point inside the box) and `penetrating = true`. This is
   an approximation (the interior point of a segment closest to the box's
   local origin is not guaranteed to be the single deepest-penetrating
   point along the whole chord), disclosed as such — adequate for a
   "how far past the surface, roughly" logging signal, not claimed to be
   the exact maximum penetration depth. If a tighter bound is wanted
   later, `_curve_crosses_edge_exact`'s own bisection approach
   (`catenary_solver.gd`, used for the curved case) could be adapted to
   search `[t_min, t_max]` for the true deepest point — explicitly out of
   scope for this design, flagged here for whoever revisits it.

No change to `_segment_intersects_box`, `_point_to_box_clearance`,
`_compute_wrap_point_3d`, `leg_crosses_box_exact`, or `_straight_leg_
crosses_box_exact` themselves — all four are called/read, none modified.

### New CSV columns

Same per-member convention Stage 17 established: iterate the existing
`LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES` const (tms.gd:1456, 19 fixed
names, already the shared ordering source between header/print/CSV) —
reused directly, not duplicated, so the two stages' per-member columns
can never drift out of order relative to each other. For each member,
compute the MINIMUM `_segment_to_box_clearance(...).clearance` across all
26 rendered segments (`_rope_points[i]` to `_rope_points[i+1]`, for `i`
in `range(0, ROPE_POINT_COUNT - 1)` — i.e. `range(0, 26)`, ALL 26
segments, endpoints included unlike Stage 17's point loop; see "Endpoint
coverage" note below for why) against that member's box, mirroring Stage
17's own per-member running-minimum bookkeeping exactly (same reset-to-
`INF`-at-frame-start pattern, tms.gd:3513-3515).

| Column | Type | Computation |
|---|---|---|
| `live_segment_clearance_meters__<member_name>` (19 columns, one per `LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES` entry, same sanitization as Stage 17's `_leg_trace_sanitize_member_name_for_header`) | float, `%.6f` | `min` over `i in range(0, 26)` of `_segment_to_box_clearance(seg_a_local_i, seg_b_local_i, member.half_extents).clearance`, where `seg_a_local_i`/`seg_b_local_i` are `_rope_points[i]`/`_rope_points[i+1]` transformed into that member's local space via `member["transform_inverse"]`, same transform call Stage 17's point loop already uses (tms.gd:3519) |
| `live_segment_clearance_meters` | float, `%.6f` | global minimum of the 19 per-member values above this frame — same relationship Stage 1's global `live_clearance_meters` already has to Stage 17's per-member columns |
| `live_segment_clearance_member_name` | string | name of the member (from `LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES`) that produced the global minimum above |
| `live_segment_clearance_segment_index` | int, `%d` (0-25) | the segment index `i` (segment = `_rope_points[i]` to `_rope_points[i+1]`) that produced the global minimum — NEW, no Stage-17 equivalent; needed because unlike a point clearance (self-locating, the point's own index tells you where), a segment clearance needs its own index logged to let post-hoc CSV analysis identify exactly which stretch of rendered rope came closest, without which the new columns would confirm "somewhere between two points" without saying which two |

`live_segment_clearance_surface_meters` is deliberately NOT logged, same
Stage 17 precedent and same reasoning: deterministically `(value -
tether_tube_radius)`, derivable in post-processing.

**Endpoint coverage note:** Stage 17's point loop excludes the 2 endpoint
`_rope_points` (indices 0 and 26) because those points ARE the ROV/TMS
anchor locations, not solid rope. Segments are different: segment 0
(`_rope_points[0]` to `_rope_points[1]`) and segment 25 (`_rope_points[25]`
to `_rope_points[26]`) each still sweep through real space between an
anchor and the first/last genuinely free interior point, and a post could
plausibly sit in that stretch same as any other. This design therefore
tests all 26 segments, not 24 — a deliberate, disclosed difference from
Stage 17's own endpoint-exclusion convention, not an oversight.

### Column count

117 (Stage 18) + 22 (Stage 19: 19 per-member + global value + global
member name + global segment index) = **139 columns**. Implemented and
confirmed live: header column count and every parsed CSV row both
measured at exactly 139 during Pass 1 (see "Implementation and Pass 1-3
results" below) — no longer a projection, the actual current schema
width.

### How this differs from and complements Stage 1/17's point-based columns

**Both coexist. Neither replaces the other; this is additive-only, per
this task's own instruction.** `live_clearance_meters` / `live_clearance_
meters__<member_name>` (Stage 1/17) remain exactly as-is — same columns,
same computation, same call sites, still the columns `_update_live_
clearance`'s separate always-on HUD path reads (untouched, same as Stage
17's own "Unchanged" clause). The new `live_segment_clearance_meters*`
columns are a second, independent measurement:

- **Point-based (existing):** answers "how close is the rope AT each of
  its 25 interior sampled locations." Cheap (already-computed points,
  no new geometry per Stage 17). Blind to anything that happens strictly
  between two samples.
- **Segment-based (Stage 19, proposed):** answers "how close does the
  straight rendered line BETWEEN each pair of consecutive samples come."
  Closes exactly the blind spot above. More expensive (26 segment-vs-box
  tests per member per frame vs. 25 point-vs-box tests — comparable
  order of magnitude, not a new complexity class, but every segment test
  does strictly more work than a point test).
- **The two are expected to usually agree** (both positive, comparable
  magnitude) in ordinary clear-passage flight. **The specific,
  actionable disagreement this stage exists to detect** is: point-based
  stays positive (as it always has, to date, on this branch) while
  segment-based goes negative for the same member/frame — that specific
  pattern is the direct, falsifiable signature of the "point sampling
  missed a between-points penetration" hypothesis from `TETHER_
  INVESTIGATION_LOG.md`'s 2026-08-10 entry. Neither column alone can
  show this; both must be read together, which is the reason this is
  designed as new additive columns rather than a replacement for the
  existing ones.
- Does not address `TETHER_INVESTIGATION_LOG.md`'s OTHER 2026-08-10 open
  hypothesis (tube-radius-vs-centerline accounting) at all — that remains
  a fully separate open question, not touched by this design.

### Scope (once implemented — not yet)

Would touch only: one new static helper near `_point_to_box_clearance`
(tms.gd:2209), one new per-member/global running-minimum block inside
`_log_leg_trace` alongside Stage 17's existing block (tms.gd:3516-3535),
the CSV header string, and `_log_leg_trace_router`'s per-row CSV/console
fragment construction (tms.gd:4780-4785 pattern) — all inside the same
diagnostic-only, zero-cost-when-disabled `_leg_trace_logging`/
`_leg_trace_csv_file` gate every prior stage already uses. Would NOT
touch `_find_via_points`, `_first_crossing_in_segment`, `_update_live_
clearance`, `_compute_taut_route_clearance`, `_segment_intersects_box`,
`_point_to_box_clearance`, `_compute_wrap_point_3d`,
`leg_crosses_box_exact`, or `_straight_leg_crosses_box_exact` — all
read/reused, none modified. No change to routing, wrap-point selection,
or any live physics/collision decision — purely additive logging, same
class of change as Stage 17.

### Verification plan (once implemented — mandatory five-pass, same discipline as Stage 16 Item 8, not yet run)

- **Pass 1 (build):** clean headless smoke test; `git diff --stat` scoped
  to exactly the intended lines (the new helper, the new per-member/
  global block, header/CSV row construction) — confirmed by reading every
  changed line, not just the summary count.
- **Pass 2 (adversarial recheck, genuinely different method):** a
  standalone script (not GDScript, mirroring Stage 16 Item 8's own Python
  reimplementation approach) implementing the same segment-vs-AABB
  closest-distance/penetration formula from scratch against synthetic
  segment/box geometry with known analytic answers (e.g. a segment
  passing exactly through a box center, a segment grazing a corner, a
  segment entirely outside with a hand-computed nearest distance) —
  agreement required before trusting any real-flight number.
- **Pass 3 (regression):** confirm Stage 1/17's existing `live_clearance_
  meters*` columns are byte-for-byte unchanged in both value and column
  position for a replayed scenario pre/post this stage's change — this
  stage must be provably additive-only, not just claimed so.
- **Pass 4 (real-world relevance) — the specific check this task asked
  for:** re-run the exact flight condition already logged in `TETHER_
  INVESTIGATION_LOG.md`'s 2026-08-10 entry (`ManifoldStructure
  PostBackRightCollision`, the 150-row negative-`penetration_depth_
  meters` session, whole-file minimum `live_clearance_meters` =
  0.093590m, still positive throughout) with Stage 19 logging active, and
  read the new `live_segment_clearance_meters__ManifoldStructure_
  PostBackRightCollision` column across that same time range
  (t=117.775-118.858s Episode 1, t=120.810-121.195s Episode 2,
  t=346.209-350.965s Episode 3, plus the whole-file-minimum row at
  t=262.287s). Before/after framing: "before" = the existing point-based
  columns from that already-logged session (never went negative); "after"
  = whether the new segment-based column, computed from the SAME
  underlying `_rope_points` history, goes negative anywhere point-based
  didn't. A negative segment-based reading during those windows would be
  the first direct, quantified confirmation of the discrete-sampling
  hypothesis; an all-positive result across the same windows would argue
  for the OTHER open hypothesis (tube-radius accounting) instead, or for
  a still-undiagnosed third cause.
- **Pass 5 (fresh audit):** every number surfaced in Pass 4 regenerated
  from the raw CSV a second time via an independently written script
  before being reported, same "not re-quoted from the first computation"
  discipline Stage 16 Item 8's own Pass 5 used.

### Implementation and Pass 1-3 results (Passes 4-5 deferred to a real-flight follow-up task)

**Pass 1 (build):** clean headless smoke test (`--headless --path . --quit`,
exit code 0, only the engine version banner printed, no parse/script
errors) plus a real functional run (`--rope-test --rope-test-offset=
25,-2,0 --rope-test-slack=10 --rope-test-duration=3 --leg-trace-csv=...`,
exit code 0) to actually exercise the new per-frame code path, not just
parse it. `git diff --stat` scoped to exactly `scripts/tms.gd` (123
insertions, 3 deletions — the 3 deletions are the single-line header
`return` and the two format-string/args-list lines extended with new
trailing fields, not existing logic removed); every changed line read,
confirmed as either a new declaration/function/block or a pure append at
the end of an existing header/console/CSV construct, with zero edits
inside any pre-existing Stage 1-17 line. CSV structurally verified with a
real parser (respecting Stage 18's own quoting fix): header = 139
columns, every data row = 139 columns, matching this stage's own
projected count exactly.

**Pass 2 (adversarial recheck):** independent Python reimplementation
(`stage19_pass2_adversarial.py`, written fresh from this section's own
algorithm description, not copied from `tms.gd`) cross-checked against a
verbatim-copied GDScript reference (`stage19_gdscript_reference.gd`, a
scratchpad-only standalone `SceneTree` script, not part of the repo) run
headless against 5 synthetic segment/box cases. All 5 agree between
Python and GDScript to float32 precision. The 3 required case types all
match hand-computed analytic answers exactly: segment through box center
→ -1.0 (point lands exactly at the box's own center, nearest face 1.0m
away); segment grazing an edge/corner → 0.0 (two variants tested); segment
entirely outside → `sqrt(3 × 4²) = 6.9282032`, the exact hand-computed
nearest distance from a corner-approaching segment. **Adversarial finding
beyond the 3 required cases:** a diagonal, non-crossing case (box
half-extents `(2,5,1)`, an intentionally non-axis-favorable segment) shows
the algorithm's own result (1.938462) disagreeing with a 4,000,001-sample
brute-force numeric search along the same segment (true minimum
1.364382) by 42.08%. Python and GDScript agree WITH EACH OTHER on this
case too (1.9384615385 vs. 1.9384615421, float32 rounding only) — this
confirms the algorithm was implemented faithfully and correctly in both
languages; the gap is between the algorithm's actual behavior and this
section's own "Proposed new geometry" text above, which called the
non-crossing branch "true minimum distance." **Correction to that
text, disclosed here rather than silently edited away:** the non-crossing
branch, like the already-disclosed crossing branch, is a real-valued
APPROXIMATION (closest-point-to-box-center, not closest-point-to-box-
surface) — exact for axis-favorable/perpendicular approach segments
(confirmed by the 3 required cases and this project's own real
`--rope-test` data, where segment-based clearance tracked point-based
clearance sensibly), but can overstate true clearance for diagonal
segment orientations relative to a non-cube box. Not fixed in this task
(implementation matches the reviewed design exactly, as instructed); this
is real information for whoever next revisits `_segment_to_box_clearance`
or reads its own per-branch header comments, which already disclosed the
crossing branch as approximate but not the non-crossing one.

**Pass 3 (regression):** confirmed at the source level first — the `git
diff` reviewed in Pass 1 shows zero existing Stage 1-17 lines edited,
only new declarations/a new function/a new block and pure end-of-
construct appends, so Stage 1/17's own computation logic is provably
byte-identical code to before this stage. Empirical cross-run value
comparison (`--rope-test`, identical arguments, before vs. after this
change, rows joined on the deterministic `(frame_index, router)` key
rather than row order, since real-time process launches don't produce
identical row counts) found 3,914 of 58,986 compared Stage 1/17 cells
(~6.6%) differing, all at ~1e-5-1e-6 magnitude. **Decisive control
experiment:** the SAME post-Stage-19 code run twice in a row, zero code
change between runs, shows the identical class of drift (2,070 of 61,372
cells, same ~1e-5 magnitude) — proving this is pre-existing real-time
physics/substep non-determinism inherent to comparing two separate
process launches (documented elsewhere in this file as the reason
`elapsed_time_seconds` etc. are real-time-based, not a frame count), not
a regression this stage introduced. Column POSITION confirmed identical:
the first 117 header columns match name-for-name and order-for-order
between the pre- and post-change runs, 0 mismatches.

**All 3 passes: PASS.** Committed with pathspec scoped to `scripts/
tms.gd` and this spec file only.

## Stage 20 — OPEN ITEM #3 root-cause trace (duplicate-via-point silent drop / `insert_remove_reason="NONE"`) — READ-ONLY, no code changes

**Design/diagnostic entry only — no implementation, no fix proposed here.**
Read-only trace of `scripts/tms.gd`, following on from the prior task's
whole-file CSV correlation check (`TETHER_INVESTIGATION_LOG.md`, 2026-08-10
entry), which confirmed the frame-45595-style duplicate-via-point drop is a
real, recurring mechanism (74 occurrences whole-file, 11 on the
TopFrameCollision leg), not a one-off. This entry answers *where in the
code* it happens. `_find_via_points` and `_first_crossing_in_segment` were
read for this trace but not edited, per standing instruction.

### The chain, traced end to end

**1. Where the duplicate via-point comes from.** `default_obstacle =
_find_via_points(anchor, end, total_length, reference_force)`
(`tms.gd:2654`) is called completely fresh every physics frame — DEFAULT
has no persisted via-point state of its own between frames, only the
hysteresis layer described in step 2. `_find_via_points`
(`tms.gd:5370-5597`) walks leg-by-leg, up to `MAX_VIA_POINT_WALK_LEGS`
times, testing a straight line then a sampled catenary curve
(`_first_crossing_in_segment`, called at `tms.gd:5475` and `5489`) against
`_wrap_members` each leg. This walk can legitimately re-discover the SAME
member's box more than once in one walk — this is the already-documented,
already-named OPEN ITEM #3 "same-member-4x quirk." It is not a new
finding: `tms.gd:5498-5530` carries a "TRIED AND REVERTED" comment from an
earlier task (stationary-payout-kink, 2026-08-03 investigation) describing
an attempt to collapse consecutive same-member via-points down to one,
confirming it reduced via-point count as intended but did NOT reliably
reduce `max_kink_angle_deg` — and made it measurably worse at some tether
lengths (e.g. 55.6m: 15.8° baseline → 26.3° with the change), root-caused
to a DIFFERENT, independent mechanism (adjacent live rope segments settling
on different plate escape-axes at a corner, `_closest_point_on_box_
boundary_3d`'s own margin-based branch) that exists independent of
via-point count. Reverted rather than shipped as a partial, net-mixed fix.
**This part of the chain is fully understood and deliberately left alone —
not touched by this trace, not proposed for change here.**

**2. Where the duplicate silently disappears frame-to-frame.**
`_find_via_points`' own "route-continuity hysteresis" block
(`tms.gd:5570-5597`) optionally substitutes the PREVIOUS frame's chosen
via-point sequence (`_prev_via_points_local`/`_prev_via_point_members`)
for this frame's freshly-walked one, gated on two things only: whether the
old polyline is still curve-clear against current geometry
(`_polyline_curve_clear`), and whether its length is within
`VIA_POINT_HYSTERESIS_MARGIN_METERS` of the new one. **Neither gate
considers via-point multiplicity/count at all** — hysteresis is a
length/validity comparison, not a duplicate-preservation mechanism. So
whenever this frame's sampled-curve walk happens to resolve one fewer
crossing against the same member than last frame did (a natural
consequence of tiny ROV/geometry motion interacting with the walk's
sample-count-based detection resolution — the same class of sampling
sensitivity already flagged by the 2026-07-19 straight-line-vs-curve bug
comment at `tms.gd:5434-5471` and by Stage 19's own discrete-sampling
hypothesis above), and hysteresis doesn't override it that frame (either
because the old sequence no longer tests curve-clear, or its length no
longer beats the new one by the margin), the duplicate silently vanishes.
There is no dedicated "was this a real removal or a walk-resolution
artifact" distinction anywhere in this path — `chosen_via_point_members`
just is whatever the gated choice produces, frame by frame.

**3. Why `insert_remove_reason` stays `"NONE"` for this specific drop.**
The only place `insert_remove_reason` is computed is
`_leg_trace_process_insert_remove_events` (`tms.gd:4130-4184`), which diffs
`current_members` against its own shadow `_leg_trace_prev_via_point_
members` using plain `Dictionary`s keyed by member name (`tms.gd:4131-
4137`) — i.e. SET semantics. `["TopFrameCollision","TopFrameCollision"]`
and `["TopFrameCollision"]` collapse to the identical single key in both
the current-frame set and the previous-frame set, so neither the APPEARED
loop (`tms.gd:4140-4153`) nor the DISAPPEARED loop (`tms.gd:4156-4166`)
produces an entry for it in `appeared_reasons` — the member's presence in
the route didn't change, only its count. Back in the per-leg row builder,
`insert_remove_reason` is declared with a default of `"NONE"`
(`tms.gd:4532`) and only ever overwritten by `if appeared_reasons.has(
member_id): insert_remove_reason = String(appeared_reasons[member_id])`
(`tms.gd:4781-4782`). Since `appeared_reasons` never gets a key for a
member whose count changed without its set-presence changing, that
`if` never fires for this row, and the `"NONE"` default survives untouched
into the CSV.

Critically, **this is not an overlooked bug** — it is an already-disclosed,
deliberate scope limitation, stated in `_leg_trace_process_insert_remove_
events`'s own header comment (`tms.gd:4123-4129`): *"diffing is SET-based
(deduplicated member NAMES), not multiset — a plate cluster's own
via-point COUNT changing (e.g. 2->3 same-member via-points) is invisible
to `insert_remove_reason` specifically (though NOT to `via_point_set_
signature` above, which keeps duplicates). A member entering or leaving
the route ENTIRELY — this field's actual chartered use, per the spec's own
'turns flicker duration into something greppable' framing — IS captured
correctly."* `via_point_set_signature` itself (`_leg_trace_via_point_set_
signature`, `tms.gd:4077-4080`) is a plain pipe-join of `via_point_members`
with no deduplication, which is exactly why it DOES show the drop (this is
how the prior task's CSV scan was able to detect all 74/11 occurrences at
all) even though `insert_remove_reason` stays blind to it.

### Does a fix require touching `_find_via_points` or `_first_crossing_in_segment`?

Two genuinely different things could be called "the fix" here, with two
different answers:

- **Making `insert_remove_reason` multiset-aware** (so a same-member
  count-only change gets its own tagged reason — e.g. something like
  `INFERRED_DUPLICATE_DROPPED`/`INFERRED_DUPLICATE_ADDED` — instead of
  silently defaulting to `"NONE"`) is a **pure logging/diagnostic change,
  fully confined to `_leg_trace_process_insert_remove_events` (`tms.gd:
  4130-4184`) and its caller's existing `appeared_reasons.has(member_id)`
  check (`tms.gd:4781-4782`)**. It requires counting occurrences per member
  name (multiset diff) instead of boolean presence, reading only
  externally-visible state this function already reads (`current_members`,
  its own `_leg_trace_prev_via_point_members` shadow) — the same
  "no taps inside `find_taut_via_points_sag_aware`/`_find_via_points`/any
  Phase A/B/C body" rule this stage already committed to
  (`tms.gd:4093-4095`). **Zero changes to `_find_via_points` or
  `_first_crossing_in_segment` needed for this option.**
- **Reducing/eliminating the underlying duplicate-via-point walk artifact
  itself** (making the "up to 4x" quirk not happen, rather than just
  logging it correctly) WOULD require touching `_find_via_points` (and
  possibly `_first_crossing_in_segment`, since it's the crossing test
  called inside the walk) — but per step 1 above, this was already tried
  (2026-08-03) and reverted for a confirmed regression, and the revert
  comment (`tms.gd:5525-5530`) explicitly names the real fix as belonging
  in the per-point plate escape-axis choice (`_closest_point_on_box_
  boundary_3d`'s margin-based branch) instead, "left as documented
  follow-up rather than attempted here without full regression
  re-validation." That is a separate, already-scoped, already-attempted
  problem — out of scope for "why does `insert_remove_reason` say `NONE`."

**Conclusion:** a fix for the specific gap this task was asked to root-
cause (why `insert_remove_reason` stays `"NONE"` on this drop) does NOT
require touching either `_find_via_points` or `_first_crossing_in_segment`
— it is a self-contained change to `_leg_trace_process_insert_remove_
events`'s diff logic and its caller. A fix for the underlying visual
duplicate-via-point artifact itself is a different, already-attempted-and-
reverted problem whose next step (per the existing revert comment) points
at `_closest_point_on_box_boundary_3d`, not at either of the two
protected functions either. No fix is proposed or implemented in this
entry — design/root-cause trace only, per standing instruction that
designs precede implementation.

## Stage 21 — OPEN ITEM #6 design proposal: local rope direction at the plate crossing, replacing the global anchor-to-ROV vector as the wide-axis tie-break input — DESIGN ONLY, no code changes

**Design entry only — no implementation, no fix applied here.** Follows on directly
from two prior read-only sessions this same day: the CSV diagnosis of why the new HUD
wide-axis gauge stayed visually frozen across an 8.4m real POS sweep (root-caused to
`path_direction_local`'s own scale mismatch — the ~46m anchor-to-ROV reach dominates the
~0.1-2.7m lateral component for any member this far from the TMS anchor), and the
earlier OPEN ITEM #6 history trace (`stage16-item8-attempted-reverted` tag). This entry
proposes a concrete alternative input and reasons about its own failure modes; it does
not implement it. `_find_via_points` and `_first_crossing_in_segment` were not opened
this task (the mechanism lives entirely in `_closest_point_on_box_boundary_3d` and its
four correction-pass callers, confirmed by re-reading all four below).

### 1. Every current call site, confirmed by re-reading each one directly

All four call sites build `path_direction_local`/`escape_tie_break_direction_local` the
identical way — `global_transform.basis * (<end-of-array> - <start-of-array>)`, computed
**once** per function call (not per point/segment), then reused unchanged for every
point/segment × member combination that function touches this call. This "compute once,
share within the call" structure is deliberate — see each site's own comment, all
tracing back to the `ce12bad` "escape-axis-consistency" fix, which replaced an EARLIER
per-point/per-segment local tangent specifically because adjacent points independently
picking their own local direction caused them to disagree on which wide axis to escape
toward for the SAME box in the SAME frame (`_closest_point_on_box_boundary_3d`'s own
header comment, tms.gd:8171-8189). **Any replacement must preserve this "one direction,
shared by everyone touching this member this call" invariant, or it reopens that exact,
already-fixed bug — this is the single most important constraint on the design below.**

- **`_compute_segment_wrap_correction`** (tms.gd:6965-6996, static, shared helper) —
  receives `escape_tie_break_direction_local` as a parameter (default `Vector3.ZERO`),
  passes it straight through to `_closest_point_on_box_boundary_3d` at tms.gd:6989. Its
  own `dir_local` (tms.gd:6985, `seg_b_local - seg_a_local`) is the TRUE per-segment
  direction — already computed here, used only for `t_closest` (tms.gd:6986-6987),
  explicitly not reused for the tie-break.
- **`_apply_segment_wrap_correction`** (tms.gd:6999-7070ish) — computes `overall_dir_
  world` once at tms.gd:7012 from `_rope_points[ROPE_POINT_COUNT-1] - _rope_points[0]`
  (the FULL anchor-to-end array). Per member inside the per-segment loop, transforms it
  to that member's local space (`escape_tie_break_direction_local`, tms.gd:7026) and
  passes it into `_compute_segment_wrap_correction` (tms.gd:7058).
- **`_apply_wrap_safety_pass`** (tms.gd:7289-7782ish) — computes ONE `overall_dir_world`
  at tms.gd:7302, shared by all three of its own internal sub-passes:
  - Point loop (tms.gd:7349-7380ish): `tangent_local` at tms.gd:7376, `via_local` call at
    tms.gd:7377.
  - Margined segment loop (tms.gd:7465-7503ish): `seg_dir_local` (tms.gd:7484, the true
    per-segment direction, used only for `t_closest`, tms.gd:7491-7492 — same pattern as
    `_compute_segment_wrap_correction`'s own `dir_local`) vs. `seg_tangent_local`
    (tms.gd:7499, from the shared global `overall_dir_world`), `seg_via_local` call at
    tms.gd:7500.
  - Raw hard-safety-net segment loop (tms.gd:7660-7734ish, the file's own documented
    "true last word" guarantee): `raw_dir_local` (tms.gd:7692, again used only for
    `raw_t_closest`, tms.gd:7716-7717) vs. `raw_escape_tie_break_direction_local`
    (tms.gd:7724, from the same shared `overall_dir_world`), `raw_via_local` call at
    tms.gd:7725.
- **`_apply_wrap_correction_to_curve`** (tms.gd:7782-7826ish) — a separate, independent
  `overall_dir_world` at tms.gd:7793, this time from `curve[curve.size()-1] - curve[0]`
  (the REFERENCE curve's own pinned endpoints, not `_rope_points` — a different array,
  confirming today's design already tolerates each function computing its own
  independent copy rather than sharing one value across functions). `tangent_local` at
  tms.gd:7813, `via_local` call at tms.gd:7814.
- **`_closest_point_on_box_boundary_3d`** (tms.gd:8151-8368) itself is unchanged by any
  of the four callers above — it only ever receives `path_direction_local` as a plain
  `Vector3` parameter (default `Vector3.ZERO`, tms.gd:8151) and uses it identically
  regardless of caller, at its own decisive-edge branch (tms.gd:8211-8218) and
  fallback/corner branch (tms.gd:8249-8271). This entry's proposal changes ONLY what
  value each caller computes for this same existing parameter — the function's own
  signature and internal logic need no change at all.
- **`_build_wrap_candidates`** (tms.gd:6855-6891) — confirmed, by reading it fully, that
  `candidates`/`member` dictionaries carry ONLY static per-member geometry (`transform`,
  `half_extents`, `is_plate_like`, `thin_axis`, `name`, sourced unchanged from
  `_wrap_members`) — no association with any specific rope point/segment/via-point index
  at all. Any "which rope segment is actually touching this member right now" answer has
  to be discovered fresh by whichever caller needs it; nothing upstream already tracks it.

### 2. Proposed replacement: one local tangent per member per call, resolved once, reused everywhere within that call

**Core idea:** replace the single, function-wide `overall_dir_world` (spanning the FULL
`_rope_points`/`curve` array) with a small `Dictionary` — `member_name -> local_escape_
dir_world` — resolved once per candidate member at the TOP of each of the four functions
above (the exact same position `overall_dir_world` sits today), then looked up per
member inside the existing inner loops exactly where `escape_tie_break_direction_local`/
`tangent_local`/`seg_tangent_local`/`raw_escape_tie_break_direction_local` are built
today. **This preserves the "one direction, shared within this one call" invariant
`ce12bad` established — it changes WHERE the direction is measured, not WHETHER every
point/segment touching a given member this call agrees on it.** No new persistent
(cross-frame) TMS state is introduced anywhere — the dictionary is function-local,
rebuilt fresh every call, discarded at the end of it, structurally simpler than Stage 16
Item 8's own reverted fix (which added a real, persistent, cross-frame `_wide_axis_
hysteresis_state` member var). No new parameters need threading through `_closest_
point_on_box_boundary_3d`/`_compute_segment_wrap_correction` either — both already
accept a plain `Vector3` for exactly this purpose; only the VALUE callers compute for it
changes.

**Concrete resolution formula, for each candidate member, computed once at the top of
each function** (eager pre-pass over `candidates`, not lazily resolved on first hit —
see the "why eager, not lazy" note below):

```
for member in candidates:
    var nearest_i: int = -1
    var nearest_dist_sq: float = INF
    for i in range(_rope_points.size()):  # or curve.size(), in _apply_wrap_correction_to_curve
        var point_world: Vector3 = global_transform * _rope_points[i]
        var d: float = (point_world - member["transform"].origin).length_squared()
        if d < nearest_dist_sq:
            nearest_dist_sq = d
            nearest_i = i
    var lo: int = max(nearest_i - 1, 0)
    var hi: int = min(nearest_i + 1, _rope_points.size() - 1)
    local_escape_dir_world_by_member[member["name"]] = global_transform.basis * (_rope_points[hi] - _rope_points[lo])
```

Then, at each existing tie-break call site, replace e.g. `escape_tie_break_direction_
local = member_transform.basis.inverse() * overall_dir_world` (tms.gd:7026) with
`escape_tie_break_direction_local = member_transform.basis.inverse() * local_escape_
dir_world_by_member[member["name"]]` — a one-line substitution at each of the 4 sites
listed in section 1 (7026, 7376, 7499, 7724, 7813), nothing else in any of those
functions changes.

- **"Nearest point to member ORIGIN," not nearest to the member's own box SURFACE** — a
  deliberate simplification for this design's first cut, not an oversight: correct
  enough given candidate members' own boxes are generally small relative to rope-point
  spacing (confirmed throughout this branch's own prior investigations — e.g. Stage 19's
  own ~2.4m average point spacing vs. 0.225-0.3m post widths), so nearest-to-origin and
  nearest-to-surface pick the same or an adjacent rope index in the overwhelming
  majority of real cases. Flagged as the first place to look if this design, once built,
  turns out to pick a surprising/wrong index in some real repro — the fix would be
  swapping to `_point_to_box_clearance`-based nearest-to-surface search (already an
  existing, reusable function, tms.gd:2234), not a new geometric primitive.
- **Central-difference (`hi - lo`, one point either side) rather than a one-sided
  segment direction** — matches the file's own existing convention for exactly this kind
  of local-tangent measurement (`_leg_trace_kink_angle_deg_from_points`'s own `seg_in`/
  `seg_out` pair, tms.gd:4006-4025 area) and gives a small amount of built-in smoothing
  against a single noisy segment, directly relevant to the noise risk in section 3 below.
- **Why an eager pre-pass over ALL candidates, not a lazy "resolve on first hit"**: a
  lazy version (resolve a member's local direction only the first time some point/
  segment against it is found penetrating, inside the existing inner loops) would make
  the resolved direction depend on iteration order — WHICH point/segment happens to be
  checked first this call, not necessarily the one closest to the member. For the
  shared-across-3-sub-passes case inside `_apply_wrap_safety_pass` specifically, this
  would also make the resolved direction depend on which of the three sub-passes (point,
  margined segment, raw segment) runs first and finds a hit first — a real, avoidable
  source of frame-to-frame or even call-to-call non-determinism the eager, geometry-
  driven pre-pass above avoids entirely by construction. The (cheap, since `candidates`
  is typically 1-3 members per frame per this branch's own prior sessions' data)
  up-front nearest-point search costs a little more up front in exchange for a
  deterministic, order-independent result.

### 3. Failure-mode analysis (read/reasoning only — nothing below is tested or implemented)

**Risk A — members close to the anchor: LOW, reasoned through, not assumed safe.** Near
the anchor, the OLD global vector (anchor-to-ROV) and the proposed local tangent (near
whichever rope point sits closest to that member) are geometrically close to begin with
— a member near the anchor is, by construction, also near where `_rope_points[0]` sits,
so `nearest_i` would itself be small (an early index), and the local tangent there
already substantially resembles the old global one. Real risk exists, but it's the
INVERSE of what the task asked to check: a local tangent measured over just 2 rope-point
spacings (roughly `_rope_points.size()` ≈ `ROPE_POINT_COUNT` = 27 points across the WHOLE
tether, tms.gd:143) is a much SHORTER, less-averaged baseline than today's full-span
vector — near the anchor specifically, where slack/sag is often most pronounced (closest
to the TMS's own payout mechanism), a short local baseline could in principle be
NEAR-DEGENERATE (two adjacent rope points nearly coincident during an unsettled
correction pass) in a way the always-well-conditioned ~45m+ global vector never was.
**Guard proposed, not implemented:** fall back to today's existing full-span
`overall_dir_world` whenever the resolved local tangent's own length is below a small
epsilon (matching the file's own established degenerate-segment convention, e.g. the
`0.0001` epsilon already used by `_leg_trace_kink_angle_deg`/`_leg_trace_kink_angle_deg_
from_points`, tms.gd:3980-4025 area) — a graceful, already-precedented fallback shape,
not a new invention.

**Risk B — instability where the local direction itself is noisy near a kink: THE
PRIMARY, MOST SERIOUS RISK, directly connected to Stage 16 Item 8's own already-reverted
finding, not a generic caveat.** `ce12bad` fixed adjacent points DISAGREEING on axis
choice by making everyone share ONE direction per call; this proposal's central risk is
different and arguably worse: making that ONE shared direction itself track the EXACT
local region most likely to be actively kinked/unsettled, since "nearest rope point to
this member" IS, almost by definition, wherever the rope is currently bending around it.
A kink is, by this file's own established characterization throughout this branch's
investigation history (Stage 6's own `kink_angle_oscillation_range_deg`, the Stage 16
Item 8 finding itself), the region where local rope shape changes fastest frame to
frame — using that as the tie-break's OWN input risks a feedback loop: local shape near
the crossing → resolved tangent → chosen wide axis → correction target → local shape
changes again, now potentially oscillating in lock-step with (rather than damping) the
kink itself, at the exact same tether length/geometry Stage 16 Item 8's own real
before/after numbers already showed a "more locally-reactive" tie-break mechanism making
kink WORSE, not better, under a genuinely persistent tie (median `kink_angle_deg` 8.4deg
-> 27.2deg, TETHER_INVESTIGATION_LOG.md's own Stage 16 entry). This design does not
claim to avoid that risk — it is flagged here as the reason this must not be implemented
without its own full five-pass verification (Item 8's own discipline: build, independent
reimplementation cross-check, non-tie-scenario regression, a real-world repro battery
INCLUDING a persistent-tie case specifically, fresh audit) before shipping, exactly the
standard this branch already applies to any shared-code routing change.
**Mitigations to consider in a follow-up design, NOT proposed as part of this entry's own
scope:**
  1. Widen the central-difference window (more than ±1 point) to average over a larger,
     less locally-reactive span — trades some of this proposal's own scale-fix benefit
     back for stability, a real tension to resolve empirically, not assumed away.
  2. Temporal (frame-to-frame) smoothing of the resolved local direction per member —
     this would be new PERSISTENT cross-frame state, the same shape of change Item 8's
     own reverted `_wide_axis_hysteresis_state` was, and would need that same full
     five-pass discipline if pursued; not casually equivalent to this entry's own
     stateless, function-local design.
  3. **Directly reuses Stage 16 Item 8's own already-proposed, never-tried follow-up
     idea #3** (TETHER_INVESTIGATION_LOG.md's Stage 16 entry, "Not evaluated this task"
     list): gate which direction source is used by whether the existing `kink_angle_
     oscillation_range_deg` (Stage 6) signal for this member/leg indicates a settled
     approach (use the new, better-scaled local tangent) vs. an actively oscillating one
     (fall back to today's stable global vector) — directly targets the persistent-vs-
     brief-tie distinction Item 8's own root-cause hypothesis named as the likely reason
     rigid hysteresis backfired, using data (`kink_angle_oscillation_range_deg`) this
     schema already logs, not a new signal.

### 4. Scope discipline

Design/reasoning only. `_find_via_points` and `_first_crossing_in_segment` were not
opened this task. No file other than this spec entry was modified — confirmed via `git
status` at the end of this task.

## Stage 22 — OPEN ITEM #6 design proposal: taut-string/elastic-band path tightening via dense uniform resampling (STON, arXiv 2012.06513) — DESIGN ONLY, no code changes

**Design entry only — no implementation, no fix applied here, per Snyman's own
standing committed task for this specific design.** Motivated directly by two
independently reverted attempts at OPEN ITEM #6 (Stage 16 Item 8's stateful
hysteresis; Stage 21's stateless local-tangent tie-break — see both entries
above and `TETHER_INVESTIGATION_LOG.md`'s own Stage 21 finding entry) hitting
the identical failure mode: a DISCRETE per-member "which wide axis to escape
toward" decision that, under a persistent/held near-tie, feeds back on itself
and makes the rendered rope shape MORE kinked, not less, regardless of
whether the decision is held via explicit state (Item 8) or re-derived from
local geometry every call (Stage 21). This entry asks a different question:
can the discrete decision be eliminated entirely, rather than patched or
re-timed? **This entry does NOT address, and is explicitly NOT scoped to fix,
OPEN ITEM #5** (post penetration) — that thread was investigated separately
this same day (four ruled-out clearance-math hypotheses, then OPEN ITEM #8's
own inconclusive-but-real non-convergence signal, see
`TETHER_INVESTIGATION_LOG.md`) and kink angle was directly found NOT to
correlate with tight clearance in real flight data. Any secondary effect this
design might have on #5 is unverified and irrelevant to this entry's own
scope.

### 1. Algorithm summary

**STON = String Tightening Self-Organizing Neural Network** (Banerjee,
originally *IEEE Transactions on Neural Networks* v18n5 2007, this arXiv
version 2012.06513, resubmitted 2020/2021). Verbatim abstract, retrieved and
quoted in full rather than paraphrased from a partial read: "Given a set of
obstacles and a string with two fixed terminal points in a two dimensional
space, the STON model continuously tightens the given string until the
unique shortest configuration in terms of the Euclidean metric is reached.
The STON minimizes the total length of a string on convergence by
dynamically creating and selecting feature vectors in a competitive manner...
Proof of correctness of this anytime algorithm and experimental results
obtained by its deployment are presented in the paper."

**UPDATE, this session: verified directly against the paper's own full text,
not just its abstract.** The arXiv PDF, unreadable in the environment that
produced this entry's own first draft (binary/compressed stream, no
PDF-to-text tool available at the time), has since been read in full. The
algorithm identity, its self-organizing-map lineage, its "anytime"
character, its explicit 2D/point-obstacle scope, and its "homotopic path"
framing are all confirmed directly from the paper's own words — as they
already were from the abstract alone. What's NEW this update: the section 2
sample-spacing bound below is now CONFIRMED against the paper's own Theorem
3 by name (see that section), not merely presented as the standard bound
for this general algorithm class. Two further, MORE SPECIFIC gaps were also
found on this full read, upgraded from this entry's own earlier generic
"unverified 2D-to-3D extension" framing into concrete, named requirements —
see section 7's own open risks 1 (the paper's proofs are point-obstacle
specific, not a general solid-geometry extension — a real derivation gap,
not just an unverified one) and 2 (STON's own convergence is iterative and
schedule-sensitive, not closed-form, with a documented real correctness
failure mode — not just a performance concern).

**Core mechanism, in terms this codebase's own vocabulary already uses:**
rather than the wrap-correction system deciding ONE discrete escape axis per
member per call (the `_closest_point_on_box_boundary_3d` wide-axis tie-break
Stage 16 Item 8 and Stage 21 both targeted), a taut-string/elastic-band
tightening pass represents the rope as a DENSE, roughly uniformly-spaced
point set (far denser than today's `ROPE_POINT_COUNT`=27) and repeatedly
relaxes it toward the locally shortest configuration: each point is pulled
toward the straight line between its own neighbors (string tension) while
being pushed off any obstacle surface it currently penetrates (the same
per-point `_point_to_box_clearance`/`_closest_point_on_box_boundary_3d`-style
correction this codebase already has, just applied far more densely). With
enough points, adjacent points near a thin plate's edge can independently
settle on whichever side is locally shorter — the WHOLE-MEMBER "one shared
escape axis" concept that both Item 8 and Stage 21 needed (and that
`ce12bad`'s own escape-axis-consistency fix specifically introduced to stop
adjacent points disagreeing) is no longer needed, because there is no longer
a single coarse decision for adjacent points to disagree about — the dense
point set's own local relaxation naturally produces a smooth, consistent
wrap without ever comparing two candidate axes and picking one. **This is
the concrete mechanism by which the failure class is eliminated rather than
patched: there is no discrete choice left to get stuck on a persistent tie.**

**Family clarification, for technical accuracy:** "taut-string" and "elastic
band" (Quinlan & Khatib 1993, "Elastic Bands: Connecting Path Planning and
Control") name a broader FAMILY of continuous, local-energy-minimization
path-deformation techniques, historically distinct from STON's own specific
self-organizing-map/competitive-learning mechanism. STON is the SPECIFIC
algorithm this entry adopts (per the task's own explicit citation); "elastic
band" is used here as the general descriptive category it belongs to, not
as a second, separate algorithm being proposed alongside it.

### 2. Correctness bound: sample spacing ≤ half the minimum obstacle gap

**Stated explicitly, per this task's own requirement:** for a piecewise-linear
(or piecewise-relaxed) discretized path to be GUARANTEED not to miss a real
obstacle sitting entirely between two consecutive sample points — the same
"discrete-sampling blind-spot" class of failure OPEN ITEM #5's own Stage 19
investigation already tested for (and ruled out, in that case, for the
EXISTING `_rope_points` segment-vs-box check) — sample spacing must not
exceed HALF the smallest gap or obstacle cross-section the path might need
to route through or around. Below that spacing, no possible obstacle of that
minimum size can sit undetected between two samples that both test clear.

**CONFIRMED against the paper's own Theorem 3 by name, not merely asserted
as the standard bound for this algorithm class (an update from this entry's
own first draft, whose PDF access had failed):** the paper's own Theorem 3
proves that sampling at half the minimum distance between obstacles
guarantees AT MOST ONE obstacle falls inside the triangle formed by any
three consecutive string points — an exact match to the bound already
written above; this is not a coincidence, it is where the bound came from.
**This confirmation carries an important scope caveat, not glossed over:**
Theorem 3, like the rest of the paper's own formal algorithm, is proved for
POINT obstacles in a 2D plane (see section 7's own open risk 1). The bound
itself — spacing ≤ half the minimum gap — is verified as STATED; whether it
applies unchanged to this codebase's own solid, 3D `BoxShape3D` obstacles
without further derivation is a separate, still-open question, not resolved
by this confirmation.

**Verification against this codebase's own actual obstacle geometry (from
`scenes/main.tscn`, cross-referenced against `OPEN ITEM #5`'s own
investigation history):**

| Member | `BoxShape3D` size | Thinnest single dimension |
|---|---|---|
| TMS post (`BoxShape3D_tms_post`) | 0.225 × 3 × 0.225 | **0.225m** (smallest in this scene) |
| TMS plate (`BoxShape3D_tms_plate`) | 2.625 × 0.225 × 2.625 | 0.225m |
| Manifold post (`BoxShape3D_structure_post`) | 0.3 × 4 × 0.3 | 0.3m |
| Manifold plate (`BoxShape3D_structure_plate`) | 3.5 × 0.3 × 3.5 | 0.3m |
| Jacket post (`BoxShape3D_jacket_post`) | 0.3 × 5.2 × 0.3 | 0.3m |
| Jacket plate (`BoxShape3D_jacket_plate`) | 4.55 × 0.3 × 4.55 | 0.3m |

The thinnest single obstacle dimension anywhere in the currently-modeled
scene is **TMS's own 0.225m** (post diameter / plate thickness) — giving a
worst-case required sample spacing of **0.225 / 2 = 0.1125m**, before even
accounting for `tether_tube_radius` (0.05m, which effectively shrinks every
real clear gap by 0.1m total). **This entry does NOT additionally claim to
know the smallest OBSTACLE-TO-OBSTACLE gap** (distance between two separate
members' own surfaces, as opposed to one obstacle's own thickness) — one
concrete real example is known from existing code comments (Manifold's own
front-left/front-right posts, 2.8m apart center-to-center, 0.3m wide each,
2.5m clear), but no exhaustive pairwise scan across every member pair in
every structure has been performed. **Concrete, proposed verification step
(design only, not built this task):** a new READ-ONLY diagnostic function,
mirroring this branch's own established pattern (Stage 8/9/17/19/the
miter-joint diagnostic, all pure redundant recomputations touching no
solver/routing code), that computes every pairwise surface-to-surface gap
across `_wrap_members` once at `_ready()` and logs the minimum — replacing
the "known thinnest single obstacle" proxy above with the TRUE governing
figure (whichever is smaller: half the thinnest single obstacle, or half
the tightest obstacle-to-obstacle gap) before any spacing value is
hardcoded into an implementation.

**BUILT AND RUN, Stage 22 Steps 1-2 (2026-08-11) — the diagnostic above is
no longer just proposed, it has been implemented, run, and its result
confirmed.** `_log_obstacle_gap_diagnostic` (`tms.gd`), read-only, called
once from `_ready()` — see `TETHER_INVESTIGATION_LOG.md`'s own Stage 22
Step 1/Step 2 entries for the full build/verification detail. Two
findings, not one, came out of actually building this rather than
estimating it in the abstract:

1. **The literal "every pairwise gap" reading of this section's own
   proposal text is degenerate.** Of the 171 pairs across `_wrap_members`'
   19 auto-discovered members, 22 come back at exactly 0.0000m — every one
   of them a DIRECTLY-JOINED structural connection (a post meeting the
   plate it physically supports, a valve guard meeting its mounting
   post), not an open corridor the tether could ever need to route
   through. This section's own original text did not anticipate that
   distinction. A `JOINED_MEMBER_GAP_THRESHOLD_METERS` = 0.05m was added
   (Step 2) to classify and exclude these from the "governing corridor
   gap" minimum, while still computing and printing every one of them
   (tagged `JOINED`, not silently dropped). Safe at this scene's current
   scale with a wide margin: every genuine joined pair measures 0.0000m
   exactly (these are literally touching/overlapping boxes by
   construction, not near-zero), and the smallest genuine corridor is
   0.7600m — a 15x gap for the threshold to sit inside. Would need
   re-deriving, not reused unchanged, if a future member's real corridor
   could plausibly measure under ~0.05m.
2. **Confirmed governing figure: the existing 0.225m thinnest-single-
   obstacle proxy (TMS post/plate) still governs — the obstacle-to-
   obstacle term does NOT tighten it.** The smallest non-joined
   obstacle-to-obstacle gap, auto-computed (not eyeballed) by the
   diagnostic, is **0.7600m** (`ManifoldStructure TopFrameCollision <->
   ManifoldStructure Valve6GuardCollision`), well above 0.225m. So
   `min(0.225m, 0.7600m) = 0.225m` remains the governing figure, and
   **Theorem 3's own sample-spacing bound stays spacing ≤ 0.1125m** (half
   of 0.225m) — unchanged from the figure this section's own table
   already gave, now confirmed rather than assumed, and confirmed the
   obstacle-to-obstacle scan this section itself called for does not
   change it.

**Still not done:** no spacing value has been hardcoded into any
implementation — this remains a design/verification-only figure per this
section's own scope. Whether/how a real STON implementation should itself
re-derive `JOINED_MEMBER_GAP_THRESHOLD_METERS` or the 0.225m/0.1125m
figures if scene geometry changes later is not addressed here.

### 3. Pipeline integration point

**Replaces the discrete wide-axis tie-break specifically — the 4 call sites
Stage 21 touched (`_apply_segment_wrap_correction`, `_apply_wrap_safety_
pass`'s 3 shared sub-passes, `_apply_wrap_correction_to_curve`) and their
shared `_closest_point_on_box_boundary_3d` wide-axis branch — NOT
`_find_via_points`' own upstream role.** This distinction is grounded
directly in the paper's own terminology: STON tightens toward the shortest
**homotopic** path — i.e., the shortest path WITHIN a fixed topological
class (a fixed choice of which side of each obstacle the path already
passes on). It does not itself decide WHICH homotopy class to use. In this
codebase's own architecture, that "which class" decision — which members
the tether routes past at all, and roughly in what order — is exactly what
`_find_via_points`' own sag-aware via-point walk already does (`_find_via_
points`, tms.gd:5414 and its own header comment on the multi-point
walk/exit-point method). Taut-string tightening would take that walk's own
OUTPUT (the coarse via-point sequence / `reference_curve`) as its fixed
topological starting condition and refine the SHAPE within it — exactly the
role today's `_simulate_rope` Verlet correction plus the 4 wrap-correction
call sites already play, just replacing their own discrete tie-break
sub-step with continuous relaxation. `_find_via_points` and
`_first_crossing_in_segment` are NOT proposed for modification by this
design (see section 4).

**Concretely, relative to the existing pipeline (`_update_tether_visual` →
`_simulate_rope` → `_update_live_clearance`/`_add_tube_triangles`, all
reading the same final `_rope_points`):** this design would sit INSIDE
`_simulate_rope`, downstream of the reference-curve blend and the distance-
constraint sweep, in the same position the wrap-correction/safety-pass
block already occupies — receiving the same `wrap_candidates` list `_build_
wrap_candidates` already produces, and producing the same shape of output
(a corrected `PackedVector3Array` of points later fed to both clearance and
rendering, unchanged consumers). It sits ALONGSIDE, not instead of, the
existing distance-constraint/length-conservation machinery — see the
sag/target-length conflict flagged as a real open risk in section 7, which
is the main reason this cannot simply be "swap in STON's own raw output as
the new `_rope_points`."

### 4. What would change vs. stay untouched

**Would change (design proposes retiring or replacing), NOT implemented
this task:**
- The wide-axis tie-break branch inside `_closest_point_on_box_boundary_3d`
  (tms.gd:8219 and its `is_plate_like` decisive-edge/fallback logic) —
  the actual discrete decision point both Item 8 and Stage 21 targeted.
- The 4 call sites' own `escape_tie_break_direction_local` plumbing
  (`_apply_segment_wrap_correction`, `_apply_wrap_safety_pass`'s 3
  sub-passes, `_apply_wrap_correction_to_curve`) — these would no longer
  need to compute or pass a tie-break direction at all, since the
  replacement mechanism has no discrete choice to feed one into.
- `ROPE_POINT_COUNT` (currently a flat 27) would need to become variable/
  much larger, at minimum near obstacles — see section 5 for why a flat
  global increase is likely impractical.

**Would stay untouched, explicitly, per this task's own requirement:**
- `_find_via_points` (tms.gd:5414) — its own sag-aware crossing-detection
  walk, exit-point placement, and via-point-member SEQUENCE selection are
  a separate, upstream, discrete-topology decision this design does not
  replace (see section 3). **Not modified. Would require its own fresh
  authorization, naming this function specifically, before any change —
  none is proposed here.**
- `_first_crossing_in_segment` (tms.gd:6466) — a helper within the same
  discrete via-point-insertion machinery (`_bounded_plate_via_point_
  insertion`/live-clearance-triggered insertion), same reasoning as above.
  **Not modified. Would require its own fresh authorization, naming this
  function specifically, before any change — none is proposed here.**
- `_build_wrap_candidates`, `_point_to_box_clearance`, `_segment_to_box_
  clearance`, `_update_live_clearance` — the underlying box-geometry
  primitives this design would reuse (the same "compute redundantly,
  touch no unrelated code" precedent every diagnostic addition on this
  branch has already followed), not replace.
- The distance-constraint sweep and reference-curve blend that establish
  `total_length`/sag before wrap correction runs — see section 7's own
  sag-vs-shortest-path tension for why these stay load-bearing.

### 5. Performance consideration (Godot 4.3 Mobile renderer, RTX 3050 Laptop 4GB VRAM)

**Rendering cost is not the concern — CPU-side correction cost is.** The
visible tube mesh already subdivides via `_build_render_points`
(`TUBE_MAX_RENDER_SEGMENT_METERS`=2.0m) independent of `ROPE_POINT_COUNT`,
so GPU vertex/triangle throughput at a few thousand points × `tether_tube_
sides`=8 is trivial for an RTX 3050's own several-teraflop budget regardless
of this design — VRAM is not a meaningfully constraining resource here at
any point count this design would realistically propose.

**The real cost is the CPU-side, single-threaded, interpreted-GDScript
correction loop, which runs every idle `_process` tick (target 60Hz).**
Applying the section 2 bound (0.1125m spacing) UNIFORMLY across a real
operational tether length quickly becomes impractical:

| Tether length (real examples from live-flight data) | Points at flat 0.1125m spacing | vs. today's 27 |
|---|---|---|
| 62m (`0103` file's own B1/B2) | ~551 | ~20x |
| 113m (Stage 8's own reference length) | ~1005 | ~37x |
| 300m (`TETHER_MAX_METERS`, worst case) | ~2667 | ~99x |

`_apply_wrap_safety_pass` alone already runs up to `WRAP_SAFETY_PASS_MAX_
ITERATIONS`=50 passes over every point × every candidate member per frame
today at 27 points; a 20-99x point-count increase, even before accounting
for however many relaxation iterations STON's own "anytime" convergence
needs, is a real, not hand-waved, risk of exceeding a 16.67ms frame budget
in interpreted GDScript. **This is not assumed either way — it would need
direct profiling once built, not estimated from first principles alone.**

**This codebase has already faced an structurally identical tradeoff and
chose adaptive-density over flat dense sampling, directly relevant
precedent:** `_find_via_points`' own `CROSSING_DETECTION_SAMPLE_COUNT_MIN`/
`_MAX`/`_METERS_PER_SAMPLE` (tms.gd:5279-5295) scales its own sample count
with the ACTUAL remaining curve length (~1 sample per 1.5m, clamped
14-48) specifically because a flat dense count was judged impractical for
a 300m worst-case span, backed by an explicit `CROSSING_DETECTION_MARGIN_
METERS` (0.3m) safety margin rather than raw density alone to cover the
resulting gaps. **The same philosophy strongly suggests this design should
NOT apply dense uniform resampling across the WHOLE tether length** — most
of a real 60-300m tether run is open water nowhere near an obstacle and
gains nothing from sub-0.1125m resolution — **but should instead apply
dense resampling ADAPTIVELY, only in the region actually near an active
wrap candidate** (the same `wrap_candidates` list already computed once per
frame), keeping the far-field representation at or near today's coarse
27-point density. This is flagged as the load-bearing design refinement
that makes this practical, not an optional nicety — a flat "always dense
everywhere" implementation is not recommended and was not what this
section's own cost estimate above assumed favorably.

**Incremental/cached, not purely per-frame-from-scratch, is also strongly
implied as necessary, not just possible:** re-relaxing a dense point set
from a fresh straight-line seed every single frame (the same "if this is
the first call ever or the end point just teleported, reset the whole
chain" pattern `_simulate_rope`'s own header comment already documents for
the CURRENT 27-point chain) would be far more expensive for a much denser
set. An incremental design — starting each frame's relaxation from LAST
frame's own already-converged shape (the same persistent-state pattern
`_rope_points`/`_rope_prev_points` already use) and running only a few
correction iterations per frame rather than a full from-scratch tightening
— is the natural fit, consistent with how the existing Verlet integration
already works, but is a real design decision to make explicitly, not an
assumed given. **This whole mitigation now carries its own open risk, not
just an implementation detail — see section 7's own risk 2:** the paper's
own experiments needed roughly 5,000 sweeps to converge from a cold start
using a specifically-tuned, non-fixed learning-rate schedule; whether a
warm start (last frame's shape) genuinely needs far fewer sweeps, or
whether a schedule tuned for fast per-frame convergence reintroduces the
paper's own documented "clings to the obstacle instead of fully
tightening" failure mode, is unverified and requires real profiling once
built, not assumed favorable here.

### 6. Validation plan

**Concrete before/after case: Stage 21's own persistent-tie repro,
scenario (a).** `--rope-test --rope-test-offset=2.0,8.34375,2.0
--rope-test-slack=3 --rope-test-duration=15 --tether-debug`, the same
diagonal near-anchor crossing through `TMS TopFrameCollision` used to
find the Stage 21 regression (`TETHER_INVESTIGATION_LOG.md`'s own Stage 21
finding entry). Known baselines from that investigation, to compare
against once this design is built:

| | BEFORE (old global vector) | Stage 21 (local tangent, REVERTED) | This design's own target |
|---|---|---|---|
| `kink_angle_deg` (settled) | 74.8° | 129.6° (worse) | **should not exceed 74.8°, ideally well below it** |
| flip-rate (dominant-axis alternation) | 0.00 | 0.64 (worse) | **should not be meaningfully worse than 0.00** |

**Important methodological note, not glossed over:** the flip-rate metric
used for Stage 21/Item 8 (dominant axis of `correction_local`, x vs. z,
across consecutive `--tether-debug` `[EASED_PASS_DEBUG]` lines) is
DEFINED IN TERMS OF the discrete per-member escape-axis choice this design
removes — it may not be directly meaningful once there is no longer a
single shared axis decision per member per call. An ANALOGOUS replacement
metric (e.g., whether each individual dense point's own side-of-obstacle
assignment changes frame to frame, or simply relying on `kink_angle_deg`'s
own already-logged `kink_angle_oscillation_range_deg`, Stage 6, as the
primary stability signal) would need to be defined as part of building
this design, not assumed to carry over unchanged. **The core acceptance
bar, regardless of which stability metric is used, is unchanged from both
prior attempts' own standard: BOTH the stability signal AND the resulting
kink angle must improve together, or at minimum neither may regress — a
design that trades one for the other (exactly what both Item 8 and Stage
21 did, in opposite directions) does not pass.** Per the standing five-pass
discipline already established on this branch (build, independent
reimplementation cross-check, non-tie-scenario regression, this real-world
repro battery including the persistent-tie case specifically, fresh
audit), the same battery of non-tie scenarios already used for Stage 21
(headless smoke test, `--rope-test`, `--tether-test` × 3) would need to
pass unchanged before this could be considered for shipping, in addition
to the persistent-tie case above.

### 7. Open risks and unknowns — not presented as risk-free

1. **UPDATED, this session, from "unverified 2D-to-3D extension" to a more
   specific and more serious finding: STON's formal algorithm and ALL its
   proofs (including Theorem 3, section 2 above) are defined for POINT
   obstacles in a 2D plane — not solid geometry with volume, in any
   dimension.** Confirmed by reading the paper's own full text this
   session, not just its abstract. The paper's own experiments handle
   structured/extended shapes by treating them as a CLOUD OF BOUNDARY
   POINTS, not as solid geometry — the algorithm never reasons about a
   "shape," only about a set of points. Implementing this against this
   codebase's own `BoxShape3D` members therefore requires TWO things the
   paper does not provide, not one:
   (a) a genuine 3D extension of the containment/triangle test — Theorem
   3's own "at most one obstacle per triangle formed by three consecutive
   string points" guarantee is a statement about a PLANAR triangle in 2D;
   its 3D analogue, if a clean one even exists, requires new derivation,
   not adaptation of the existing proof; and
   (b) a concrete point-sampling strategy to convert each `BoxShape3D`'s
   own surface into the point-obstacle cloud the algorithm expects — how
   many points, at what density, distributed how across 6 faces/12
   edges/8 corners — not designed here, and itself subject to the SAME
   section 2 spacing bound (a too-sparse surface point cloud reintroduces
   exactly the discrete-sampling blind spot the bound exists to prevent).
   **This is a real, unresolved algorithmic gap requiring new derivation —
   not a confirmable-later assumption, and not softened from how the paper
   itself scopes its own proofs.**
2. **NEW, this session: STON is a sweep-based iterative optimization, not
   a closed-form geometric calculation — and its own convergence depends
   on a carefully-tuned, non-trivial learning-rate schedule, not a fixed
   step size, with a documented REAL CORRECTNESS FAILURE MODE if that
   schedule is wrong, not merely a slowness concern.** Confirmed by
   reading the paper's own full text this session. The paper's own
   experiments targeted roughly 5,000 sweeps for convergence, using a
   schedule that runs FAST when a new point is first introduced and then
   SLOW, increasing gradually over time, while that point is pulled toward
   an obstacle. The paper is explicit that too aggressive a learning rate
   causes the path to get stuck — "cling" — to an obstacle instead of
   fully tightening past it: a wrong, non-taut result that can still look
   converged, not just a slower one. Two direct, unresolved consequences
   for this design: (a) any implementation needs its own carefully-tuned
   schedule, not a single fixed step size, or it risks silently producing
   an incorrectly-clinging result; (b) this directly undercuts section 5's
   own incremental-per-frame mitigation — starting each frame's relaxation
   from last frame's already-converged shape SHOULD need far fewer sweeps
   than the paper's own 5,000-sweep cold-start figure, but this is an
   ASSUMPTION requiring real profiling once implemented, not a given,
   since a schedule tuned aggressively for a fast per-frame warm start
   could reintroduce the same clinging failure the paper's own slow-start
   schedule was specifically designed to avoid.
3. **Length-target vs. shortest-path conflict — the most significant open
   risk, not a minor detail.** STON minimizes TOTAL STRING LENGTH. This
   codebase's rope does NOT want the shortest possible path — `total_
   length` (`RovState.tether_length_meters`, generally longer than the
   direct taut distance) is a deliberately-maintained TARGET the existing
   distance-constraint sweep enforces, with the excess length draping into
   intentional visual/physical sag. A naive application of STON's own pure
   length-minimization objective would pull the rope perfectly taut,
   eliminating sag entirely — the opposite of what this system needs.
   **This is why section 3 scopes this design to REPLACING the discrete
   wide-axis tie-break specifically, not the whole rope-shape pipeline**
   — the existing sag/catenary length-allocation machinery
   (`_compute_piecewise_split_multi`/`_solve_piecewise_catenary_multi`)
   would need to stay load-bearing and interact correctly with a dense,
   continuously-relaxing point set, a combination not directly addressed
   by the paper and not designed in detail here.
4. **TMS anchor / continuous re-tightening, not a single converge-once
   computation.** STON's own "anytime algorithm" framing describes
   iterative convergence toward a single fixed problem instance (fixed
   obstacles, fixed terminal points). This codebase's own terminal points
   move every frame (the ROV end continuously, under real player input)
   while the anchor end stays fixed at the TMS's own unmoving global
   position — meaning any real implementation runs as CONTINUOUS
   incremental re-tightening as the problem instance itself changes every
   frame, not a single converge-and-stop computation. Whether starting
   each frame's relaxation from the PREVIOUS frame's own converged shape
   (the natural, incremental approach, per section 5) risks getting stuck
   in a stale topological configuration as the ROV moves — versus properly
   tracking a genuinely changing shortest-homotopic-path answer — is not
   addressed by the paper's own single-instance convergence proof and is
   flagged as unverified.
5. **Interaction with the existing winch/payout mechanics.** No separate
   "drum planning" roadmap item was found in this repository's own current
   docs (`CLAUDE.md`, this file, `TETHER_INVESTIGATION_LOG.md` all
   searched) — this risk is stated in terms of the REAL, confirmed system
   instead: `tms_winch_speed`/`tms_payout_state`/commanded `tether_length_
   meters` (the pay-out/reel-in mechanics `rov_controller.gd`/`tms.gd`
   already implement). Since `total_length` is a hard input this design's
   own tightening pass must respect exactly (see risk 3), any interaction
   between a per-frame-varying commanded length (active pay-out or
   reel-in, not just a static held length) and a dense, incrementally-
   relaxing point set is unverified — does the point count/spacing itself
   need to be re-derived every time length changes materially, and if so,
   how expensive is that specifically, on top of the steady-state cost in
   section 5.
6. **Performance is estimated, not measured (see section 5).** The
   20-99x point-count multiplier and the adaptive-density mitigation are
   both reasoned from this codebase's own existing precedent and stated
   costs, not from a working prototype — real profiling on the actual
   target hardware, once built, is required before any performance claim
   here is trusted. Risk 2 above further compounds this: the sweep count
   itself, not just the point count, is now also an unverified factor in
   that same profiling requirement.

---

## Stage 23 — OPEN ITEM #8 synthetic repro harness design: winch-idle-hold × corner-tie-break geometry — DESIGN ONLY, no code changes

**Design entry only — no implementation, no new test-harness code, no routing
code touched, per Snyman's own standing instruction for this specific design
task.** Motivated directly by `TETHER_INVESTIGATION_LOG.md`'s own commit
`0388461` entry (2026-08-17), which pooled a 47-column multivariate scan
across 11 real-flight files and found the strongest, most-consistent signal
this whole investigation branch has produced: a `tms_payout_state`
(winch idle-hold vs. active motion) × `chosen_wide_axis`='x' interaction
showing a >30x non-convergence spread (0.6% best cell to 17.7% worst cell,
6-7/8 files agreeing in direction) — real, but still correlational, gathered
passively from real flight, at exactly the sample sizes this branch's own
repeated experience (OPEN ITEM #3's via-point-volatility confound, this
entry's own structure-family confound) has shown can look compelling without
holding up. That entry explicitly recommended a synthetic repro harness as
the better-justified next step. This entry scopes what that harness would
need to look like, using ONLY infrastructure this task read directly
(`tms.gd`, `_debug_rope_test.gd`, `_debug_tether_test.gd`,
`_debug_geometry_audit.gd`) and, where a design claim could be checked by
simply RUNNING existing headless tooling (no code written or edited), did so
rather than guessing — see section 4.

### 1. Target mechanism, re-derived from source before designing anything — and one correction to the origin entry's own framing

**Read `tms.gd` again for this task specifically (the origin entry already
did this once; re-confirmed here since a harness has to target the RIGHT
live code path, not just the right CSV column name).** Two things worth
flagging before any geometry is proposed:

- **`tms_payout_state`** (`tms.gd` lines 4876-4885) is computed straight
  from `Input.is_action_pressed("tether_pay_out"/"tether_reel_in")` —
  `"HOLDING"` is simply the state where NEITHER is pressed. No test-harness
  changes are needed to produce a genuine idle-hold: every existing
  `--rope-test` mode already leaves both actions unpressed for the whole
  run (confirmed by reading `_debug_rope_test.gd` in full — it never calls
  `Input.action_press` on either action anywhere). **This half of the
  target condition is free with existing infrastructure.**
- **`chosen_wide_axis` (the CSV column the origin entry's own top surviving
  categorical candidate was measured against) is explicitly flagged, IN
  THE SOURCE'S OWN COMMENTS, as legacy/stale since Stage 22** (`tms.gd`
  ~lines 5044-5063, "STAGE 22 DISCLOSED LIMITATION, NOT UPDATED THIS
  STAGE... no longer describes what the live routing actually does"). The
  4 live correction call sites now all pass `wide_axis_a_vote_fraction`
  into `_closest_point_on_box_boundary_3d` (`tms.gd` line 9008,
  9076-9077), which decides the SAME x/y/z choice via
  `wide_axis_a_vote_fraction >= 0.5` instead of the older
  `wide_axis_a_margin <= wide_axis_b_margin` comparison
  `chosen_wide_axis`'s own CSV logging block still uses. **A harness
  built to target `chosen_wide_axis` specifically would be targeting a
  diagnostic-only column already disconnected from the mechanism it
  measures.** This entry's harness design therefore treats
  `wide_axis_a_vote_fraction`/`wide_axis_selected_side` (the live Stage 22
  fields) as the PRIMARY variable to control and observe, logging
  `chosen_wide_axis` alongside only for continuity with the real-flight
  dataset already analyzed — and requires the harness's own first pass to
  explicitly check whether the two agree at the tested geometry (not
  assumed; see section 4's own empirical check, where they did agree, but
  that was checked, not assumed going in).

### 2. Existing infrastructure survey — what already covers this, what doesn't

Read `_debug_rope_test.gd` in full (1,401 lines) and `_debug_tether_test.gd`
(partially, targeted at its winch-input mechanism) before proposing anything
new, per this task's own instruction to identify gaps rather than assume
them.

**Already covers (a) — positioning near a corner where the tie-break is
live:** `--rope-test-obstacle --rope-test-obstacle-target=topframe` already
exists and targets EXACTLY `TMS TopFrameCollision` (`TMS_TOPFRAME_LOCAL_
CENTER`/`TMS_TOPFRAME_HALF_EXTENTS` constants, `_debug_rope_test.gd` lines
108-118) — the same plate-like member bound as the routing via-point across
all three TMS-post-loop occurrences this log has now documented
(2026-08-10, 2026-08-11 x2, 2026-08-12). `--rope-test-obstacle-offset=X,Y,Z`
lets any approach angle/offset be tested against that SAME target box
(overrides the default dead-center aim point, `_debug_rope_test.gd` lines
192-199, 610-627) — exactly the mechanism needed to sweep across different
corner-approach geometries. `--rope-test-obstacle-slack=` controls tautness
independently.

**Already covers (c) — frame-by-frame logging comparable to real flight:**
`--leg-trace --leg-trace-csv=<path>` (the same system that produced every
`live_flight_*.csv` this whole investigation has analyzed) runs completely
independently of `_debug_rope_test.gd`'s own scripted-position/freeze
mechanism — `tms.gd`'s own per-frame router logging has no dependency on
where the ROV's position came from (player input vs. a test script
overwriting `global_position`). **Confirmed by actually running both
together** (section 4) — no conflict, no gap here.

**Gap identified — (b), a genuine sustained idle-hold IS free (see section
1), but there is no existing way to simulate the OPPOSITE condition (winch
actively paying out/reeling in) inside `_debug_rope_test.gd`'s own obstacle
mode, which the harness also needs for a proper A/B against idle-hold.**
`--rope-test-continuous-payout` exists, but it drives `RovState.tether_
length_meters` directly (`_debug_rope_test.gd` line 842,
`REAL_PAY_RATE_METERS_PER_SEC * delta`) — it does NOT call `Input.action_
press("tether_pay_out")`, so `tms_payout_state` would keep reading
`"HOLDING"` throughout a continuous-payout run despite the tether length
actually changing, since that field reads raw input state, not length
change (section 1). **This is a real, disclosed gap, not assumed:**
`_debug_tether_test.gd`, a sibling script, already proves the correct
mechanism works headlessly — `Input.action_press("tether_pay_out"/
"tether_reel_in")` / `Input.action_release(...)`, used at that file's own
lines 189, 372-391, 414-424, to simulate a held winch input for its own
docking-recovery tests. **Proposed (not implemented): port this exact
`Input.action_press`/`action_release` pattern into `_debug_rope_test.gd`'s
obstacle mode as a new flag**, e.g.
`--rope-test-obstacle-winch-state=PAYING_OUT|REELING_IN|HOLDING` (default
`HOLDING`, i.e. today's existing free behavior, so this is additive and
changes no existing test's behavior). A future implementation task would
need to hold the simulated action pressed for the run's own duration (or a
configurable sub-window of it) the same way `_debug_tether_test.gd`'s own
reel-in mode holds it.

### 3. Concrete corner/member/offset combinations — real geometry, not estimated

**Geometry pulled directly from this scene, not assumed**, via the
existing `--tms-dump` diagnostic (`_debug_geometry_audit.gd`, already
built, total no-op unless passed — run headlessly this task, read-only, no
code changes):

```
"C:/GEMINI ROV SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --tms-dump --quit-after=5
```

- TMS anchor (`TMS` node's own `global_position`, confirmed against
  `scenes/main.tscn`'s own `[node name="TMS"]` transform): world
  `(0, -25, 20)`.
- `TMS TopFrameCollision`: world half-extents `(1.3125, 0.1125, 1.3125)`
  (X/Z wide, Y thin — confirmed plate-like), world center
  `(0, -21.6625, 20)`, i.e. TMS-local center `(0, 3.3375, 0)` — matching
  `_debug_rope_test.gd`'s own already-hardcoded `TMS_TOPFRAME_LOCAL_
  CENTER`/`TMS_TOPFRAME_HALF_EXTENTS` constants exactly, cross-checked
  independently rather than trusted blindly.
- All 4 of TMS's own posts sit at gap=0.0000m against this exact plate
  (confirmed via `_debug_geometry_audit.gd`'s sibling `--geometry-audit`
  obstacle-gap output, run the same session) — every corner of
  `TopFrameCollision` is structurally adjacent to a post, matching the
  real occurrences already logged (bound via-point member ≠ pilot's own
  visually-reported member, one post over) rather than being an
  artificial confound to avoid.

**Two treatment offsets, empirically checked this task (not just proposed —
see section 4), both anchor-relative in TMS-local space
(`--rope-test-offset=` convention):**

1. `(2.5, 8.34, 2.5)` — approaches the +X/+Z corner region of
   `TopFrameCollision`, near `PostBackRightCollision`.
2. `(2.5, 8.34, -2.5)` — the mirrored +X/-Z corner, near
   `PostFrontRightCollision`.

**One baseline/negative-control offset:** `(0, 8.34, 0)` — the existing
default dead-center aim point `--rope-test-obstacle-target=topframe`
already uses when no `--rope-test-obstacle-offset=` override is given.

### 4. Empirical pilot check of the above (read-only execution of EXISTING tooling — no code written, no harness built)

**Per this task's own instruction to design against the exact mechanism
already identified, not a generic guess, the three offsets above were
actually run this task** (`--rope-test --rope-test-obstacle --rope-test-
obstacle-target=topframe --rope-test-obstacle-offset=... --rope-test-
obstacle-slack=0.3 --leg-trace --leg-trace-csv=<scratch path>`, output
written to this session's own scratch directory, never the repo — nothing
committed or staged from this) — this is running the engine with existing,
already-built flags, not implementing a new harness; no `.gd` file was
touched.

| offset | `chosen_wide_axis` | `wide_axis_a_vote_fraction` (mean) | non-converged | `kink_angle_deg` range |
|---|---|---|---|---|
| `(2.5, 8.34, 2.5)` | `z` (100%) | 0.949 | **97.4%** (38/39 frames) | 23.5°-46.3° |
| `(2.5, 8.34, -2.5)` | `z` (100%) | 0.983 | **99.2%** (118/119 frames) | 23.5°-46.3° |
| `(0, 8.34, 0)` (baseline) | `z` (100%) | 0.988 | **0.0%** (0/163 frames) | 0.3°-27.1° |

**Two findings, both load-bearing for this design, neither assumed going
in:**

1. **The mechanism is real and reproduces on demand at a rate far ABOVE
   the real-flight aggregate (97-99% vs. the pooled 17.7%), not just a
   marginal elevation.** This is the strongest confirmation available
   short of building the full harness — a genuinely difficult corner
   geometry, held at a fixed offset with idle-hold (free, per section 1),
   produces near-total non-convergence within seconds, on the very member
   this whole investigation branch has centered on.
2. **`chosen_wide_axis` read `z` in ALL THREE runs, including the 0%
   baseline** — directly disproving, empirically, this task's own original
   plan to use "same corner, different axis label" as the bias-risk
   control (item 5 below). The axis LABEL did not move at all between a
   97-99%-non-convergent corner and a 0%-non-convergent dead-center
   approach; what moved was `wide_axis_a_margin`/`wide_axis_b_margin`
   (roughly `-0.35`/`+0.17` in both corner runs vs. `-0.075`/`+1.31` at
   baseline) — i.e. **margin TIGHTNESS, not the axis choice itself, is
   what actually separates the 0% and 97-99% cases here.** This is exactly
   the source-code-grounded caveat section 1 raised (`chosen_wide_axis` as
   a marker, not an independent cause) — now empirically demonstrated on
   this task's own pilot runs, not just theorized from reading comments.
   **Section 5 revises the bias-risk control accordingly.**

**Explicitly NOT claimed from this pilot check:** the exact 97-99% figures
are 3 data points from one plate, one slack value, one duration — not a
characterized transition curve. A real implementation would need a proper
sweep across the margin space (see section 5) to map where the transition
actually sits, not treat these 3 points as the full picture.

### 5. Bias-risk control — revised from the task's own original framing based on section 4's empirical result

**The task's own original concern (item 5): a harness that can only
construct `'x'`-tie-break scenarios wouldn't be a fair test.** Section 4's
own pilot check found something more specific than that concern
anticipated: at this member (`thin_axis`=Y, so `wide_axis_a`=Z per
`tms.gd`'s own `(thin_axis+1)%3` derivation), the corner approaches tested
so far all resolve to the SAME axis label (`z`) regardless of whether they
are tight (97-99% non-converged) or loose (0%) — meaning axis LABEL was
never actually the varying factor across the one pilot comparison run so
far, margin tightness was. **Revised control design:**

- **Primary control: a margin-tightness SWEEP, not a same-corner-different-
  axis-label control.** Vary `--rope-test-obstacle-offset=` across a range
  from the `(0,8.34,0)` baseline (confirmed 0%) out to the
  `(2.5,8.34,±2.5)` corners (confirmed 97-99%), in several intermediate
  steps, logging `wide_axis_a_margin`/`wide_axis_b_margin` alongside
  `converged` for each — directly answers "how tight does it have to get"
  rather than assuming a binary corner/no-corner split.
  Success/failure of this design's own hypothesis is a monotonic (or at
  least clearly threshold-like) relationship between margin tightness and
  non-convergence rate across this sweep, not a specific target percentage
  (see section 6).
  Section 4's own two treatment points already found the tight ends;
  finding the actual transition zone is unimplemented work for the real
  harness build, not this design task.
- **Secondary control, still worth keeping (the axis-label question isn't
  fully closed by 2 data points): approach the SAME corner region from a
  direction more aligned along X than Z**, e.g. an offset with a much
  larger X-component relative to Z than the two treatment offsets above
  (untested this task — `_closest_point_on_box_boundary_3d`'s own
  `path_direction_local`/vote-fraction tie-break, `tms.gd` lines 9076-9084,
  explicitly depends on which wide axis the approach path has the SMALLER
  component along, so a sufficiently X-dominant approach direction should
  be ABLE to flip the label even at this same member — this just wasn't
  found within this task's own 3-probe budget and is flagged as the first
  thing the real implementation should attempt, not asserted to be
  impossible).
- **Tertiary/stretch control (not core scope): repeat the tightness sweep
  against a DIFFERENT plate-like member entirely** — Manifold's own
  `TopFrameCollision`/`BasePlatformCollision` are both already available
  via `--rope-test-obstacle-target=manifold-topframe`/`manifold-baseplate`
  (pre-existing flags, `_debug_rope_test.gd` lines 108-141) and both showed
  their own elevated non-convergence rates in commit `0388461`'s
  `member_id` breakdown — checks whether the tightness relationship found
  on TMS's own plate is a general plate-corner phenomenon or specific to
  this one member's exact dimensions.

### 6. Success criteria

**Not a demand to match 17.7% exactly — that number is itself a heavily
pooled, cross-file, confounded real-flight aggregate (commit `0388461`'s
own disclosed caveats: `chosen_wide_axis` legacy, only 6-7/8 files agreeing
in direction, not unanimous), not a precise physical constant a
deterministic synthetic scenario should be expected to reproduce on the
nose.** A synthetic scenario differs from real flight in ways that would
shift the exact number regardless of whether the mechanism is confirmed
(no pilot noise, a single fixed geometry vs. an averaged mix of easy and
hard approaches across a whole flight, deterministic vs. organic ROV
motion). **Proposed success bar, in order of how convincing each level is:**

1. **Minimum bar:** the treatment condition (tight corner, idle-hold) shows
   a non-convergence rate CLEARLY and REPEATEDLY elevated above the
   baseline/negative-control condition (dead-center or a loose-margin point
   from the sweep) — order-of-magnitude, not just statistically
   distinguishable. **Already met by this task's own pilot check** (97-99%
   vs. 0%) — but 3 points from one session isn't "repeatedly" on its own.
2. **Real bar for calling this confirmed rather than suggestive:** the
   SAME elevated-vs-baseline pattern holds across the full margin-tightness
   sweep (section 5's primary control) in the expected monotonic/threshold
   direction, AND across the secondary axis-direction control once run,
   AND (if the tertiary stretch control is attempted) on at least one
   non-TMS plate too. Because even a frozen-ROV `--rope-test` run still
   produces many frames of iteratively-solving rope state per run (not one
   static answer — matching how real `HOLDING` episodes generate thousands
   of frames each), "repeatedly" here means checking robustness ACROSS the
   offset sweep's own multiple points, not literally re-running one
   identical deterministic scenario multiple times for a different answer.
3. **Explicitly NOT required for "confirmed":** matching real flight's own
   17.7%/0.6% figures numerically, or unanimous agreement across every
   possible corner/member — commit `0388461`'s own real-flight result
   wasn't unanimous either (6-7/8 files), and holding a synthetic repro to
   a stricter bar than the real-flight evidence that motivated it would be
   inconsistent.

### 7. Scope discipline — what this entry does NOT do

**No `.gd` file was edited.** The 3 pilot runs in section 4 used only
already-existing, already-built CLI flags (`--rope-test`,
`--rope-test-obstacle`, `--rope-test-obstacle-target=`,
`--rope-test-obstacle-offset=`, `--rope-test-obstacle-slack=`,
`--leg-trace`, `--leg-trace-csv=`) exactly as `_debug_rope_test.gd` and
`tms.gd` already implement them — reading their output is equivalent to
reading a CSV file, not writing code. **No routing/correction logic was
read with intent to modify** — `_find_via_points`/`_first_crossing_in_
segment` were not opened this task, consistent with this branch's own
standing rule. **Not implemented, left for a future task (at the time this
section was first written — see section 8 below for what changed):** the
`--rope-test-obstacle-winch-state=` flag proposed in section 2, the full
margin-tightness sweep proposed in section 5, the X-dominant-approach
control, the tertiary non-TMS-member control, and any CSV/log-based
pass/fail aggregation script analogous to `--tether-test`'s own
`RESULT=PASS`/`FAIL` convention (not designed here — this entry stops at
proposing WHAT to build and WHY, not the harness's own internal
pass/fail-printing implementation).

### 8. `--rope-test-obstacle-winch-state=` BUILT, section 2's gap closed, and a SECOND, previously-undiscovered gap found while verifying it (2026-08-17)

**The flag proposed in section 2 is now implemented in
`_debug_rope_test.gd`** — `--rope-test-obstacle-winch-state=idle|payout|
reel_in`, parsed alongside the other `--rope-test-obstacle-*` flags,
applied once at test start via the exact `Input.action_press("tether_pay_
out"/"tether_reel_in")` mechanism `_debug_tether_test.gd` already proved
headless-safe (that file's own lines 189, 372-391), held for the run's
whole duration, never released before `get_tree().quit()` — same
precedent `_run_hold_repro` there already established. `idle` (the
default) presses nothing, byte-identical to every pre-existing
`--rope-test` mode's own behavior — purely additive, confirmed via a
headless smoke test (`--headless --path . --quit`, zero parse/script
errors) both after this change and by direct diff review (the only
touched pre-existing line is one `print()` format string gaining a
trailing `%s` field, not a reordering of any existing field).

**Item 3's own instruction — verify `tms_payout_state` actually reads
correctly, don't assume — checked directly against the CSV, not the
console log alone:** all three states read exactly as intended, 100% of
rows, at a plain baseline offset: `idle`→`{'HOLDING'}`, `payout`→
`{'PAYING_OUT'}`, `reel_in`→`{'REELING_IN'}`. **This half of the
verification is a clean, unambiguous PASS.**

**Item 4's own comparison — the same corner offsets that hit 97-99%
non-convergence in section 4's own idle runs, re-run under `payout` and
`reel_in` — came back INCONCLUSIVE, not confirmed and not weakened, for a
specific, identified reason, not a shrug:**

| offset | winch state | non-converged | `tms_commanded_tether_length_meters` |
|---|---|---|---|
| `(2.5, 8.34, 2.5)` (corner A) | idle | 99.6% (224/225) | constant, 9.358455 the whole run |
| `(2.5, 8.34, 2.5)` (corner A) | payout | 99.6% (225/226) | constant, 9.358455 the whole run |
| `(2.5, 8.34, 2.5)` (corner A) | reel_in | 99.5% (216/217) | constant, 9.358455 the whole run |
| `(2.5, 8.34, -2.5)` (corner B) | idle | 99.5% (218/219) | constant, unchanged |
| `(2.5, 8.34, -2.5)` (corner B) | payout | 99.5% (217/218) | constant, unchanged |
| `(2.5, 8.34, -2.5)` (corner B) | reel_in | 99.5% (215/216) | constant, unchanged |

**Non-convergence does not move at all across winch state, at either
corner — but this is NOT a disconfirmation of the real-flight signal.**
Traced why directly rather than accepting the flat result at face value:
`tms_commanded_tether_length_meters` never changes AT ALL across the whole
`payout` run despite `tms_payout_state` correctly reading `PAYING_OUT` the
entire time. Read `rov_controller.gd` to find out why:
`_apply_tether_system` (the function that actually applies pay-out/
reel-in to `tether_length_meters`, tension, and everything physically
downstream) opens with `if RovState.docked: return` (line 459). `RovState.
docked` defaults `true` at scene start (`rov_state.gd:43`) and is only
ever set `false` by `RovState.undock()` — which `_debug_rope_test.gd`'s
own obstacle mode NEVER calls (only its separate `_jitter_mode` branch
does, for an unrelated reason predating this task — see that mode's own
comment). **`Input.action_press` correctly changes the raw input state
`tms_payout_state` reads (a direct, unmediated read, section 1), but
`_apply_tether_system` — the ONLY code path that would make that input
press have any physical consequence — never runs in obstacle mode at all,
regardless of this flag, because the ROV is never undocked.** The flag
does exactly what section 2 asked for (make `tms_payout_state` read
correctly); it does NOT yet make winch state have any real effect on the
simulated tether in this specific test mode, because that requires a
SECOND, separate fix (calling `RovState.undock()` in obstacle mode too,
mirroring jitter mode's own existing precedent) that was not part of this
task's own named scope and is NOT implemented here — flagged as the
next concrete step, not assumed to be a quick add: obstacle mode's own
`_rov.freeze = not _jitter_mode` line would also need reconsidering
alongside it, since a frozen `RigidBody3D` and an undocked, physically-live
tether system may not be a combination every other existing obstacle-mode
test (built and validated years of commits ago under the current
docked/frozen assumption) was designed to tolerate — touching it now,
inside this task's own narrower ask, was judged higher-risk than
reporting the gap plainly and stopping.

**Item 5's own margin-tightness sweep — this one DID run to completion
and produced a real, clean result, unaffected by the docked-state gap
above (pure geometry, no winch/tether-length involvement):**

| offset (diagonal, `(x,8.34,x)`) | non-converged | `wide_axis_a_margin` | `wide_axis_b_margin` |
|---|---|---|---|
| `0.0` (baseline) | 0.00% (0/300) | -0.0750 | 1.3125 |
| `0.5` | 0.00% (0/295) | -0.1630 | 1.0847 |
| `1.0` | **99.59%** (244/245) | -0.3500 | 0.8569 |
| `1.5` | 99.55% (221/222) | -0.3500 | 0.6290 |
| `2.0` | 99.53% (213/214) | -0.3500 | 0.4012 |
| `2.5` (corner A) | 99.55% (219/220) | -0.3500 | 0.1734 |

**A real, threshold-like (not gradual/monotonic) relationship, confirming
section 5's own hypothesis in the qualified form that section already
allowed for ("monotonic OR at least clearly threshold-like"), while adding
a specific, previously-unknown detail: the transition is an abrupt STEP
between offset `0.5` and `1.0`** (`wide_axis_a_margin` moving from `-0.163`
to `-0.350`), not a smooth ramp across the 6 sampled points — non-
convergence is flat at 0% for the whole loose half of the sweep and flat
at ~99.5% for the whole tight half, with no intermediate rate anywhere
sampled. `wide_axis_b_margin` keeps declining smoothly and monotonically
across ALL 6 points (`1.31→1.08→0.86→0.63→0.40→0.17`, never crossing zero)
while non-convergence stays pinned at ~99.5% for the last 4 of those —
**`wide_axis_b_margin`'s own continued tightening past the initial jump has
no further effect once `wide_axis_a_margin` has already crossed whatever
its own critical value is; the transition tracks `wide_axis_a_margin`
specifically, not overall corner tightness generally.** The exact
threshold value itself sits somewhere between `-0.163` and `-0.350` —
narrowing it further (e.g. offsets `0.6`-`0.9`) is unimplemented follow-up
work, not resolved by this pass. **Cross-check, not planned in advance:**
`wide_axis_a_margin`'s own floor value once past the transition, `-0.350`
exactly, matches the exact same figure independently read off real
`live_flight_20260812_0217.csv` rows in this investigation's own earlier
TRANSITION-window deep-dive entry (`frame_index`=16844,
`wide_axis_a_margin`=`-0.350000`) — the synthetic harness is reproducing
the same underlying geometric constant real flight data already showed,
not an artifact specific to this test scaffolding.

**Verdict, per this task's own explicit instruction to report plainly:**
**CONFIRMED** — the margin-tightness mechanism (section 5's primary
control): real, reproducible, now characterized as a sharp threshold
rather than assumed-smooth, and cross-validated against independently-
collected real-flight data. **INCONCLUSIVE, not disconfirmed** — the
winch-state interaction (this task's own primary target, commit `0388461`'s
real-flight signal): the flag built for it works exactly as specified, but
a second, previously-undiscovered gap in `_debug_rope_test.gd`'s own
obstacle mode (never undocking the ROV) means no test run through this
harness has yet actually exercised the code path the real-flight
correlation would need to be tested against. **Not a case of the design's
own hypothesis failing a fair test — the test itself was not yet fair,
and that limitation is now disclosed rather than silently producing a
misleading flat result.**

**Source:** `_debug_rope_test.gd` (edited this task — the winch-state flag
only), `rov_controller.gd`/`rov_state.gd` (read-only, to trace the docked-
state gap; not edited). 12 headless runs this task (6 corner×winch-state,
6 margin sweep), 10s duration / 300-frame cap each, `--leg-trace
--leg-trace-csv=` output to this session's own scratch directory only,
analyzed via a standalone Python script, not committed to this repo.
Findings also logged to `TETHER_INVESTIGATION_LOG.md` as a new dated
entry, per this task's own instruction that this is a finding, not just
tooling.

### Fine-sweep follow-up (2026-08-17, READ-ONLY, no code changes): the transition window narrows to 0.05m, but turns out to be an axis-tie-break flip, not a single margin threshold

**Section 8's own coarse sweep bounded the transition to offset window
`0.5`-`1.0` (`wide_axis_a_margin` `-0.163`→`-0.350`) and explicitly flagged
narrowing it further as unresolved follow-up work.** This entry runs that
follow-up: the same diagonal `(x, 8.34, x)` offset, same target/slack/idle
winch state, in 11 steps of 0.05 from `0.50` to `1.00`.

| offset | rate | `chosen_wide_axis` | chosen-axis margin |
|---|---|---|---|
| 0.50 | 0.00% | `z` | -0.1630 |
| 0.55 | 0.00% | `z` | -0.2533 |
| **0.60** | **77.47%** | `x` | **-0.3436** |
| 0.65 | 97.94% | `z` | -0.3500 |
| 0.70 | 98.66% | `x` | -0.3500 |
| 0.75-1.00 | 98.96%-99.67% | alternates `z`/`x` every step | -0.3500 (pinned) |

**Not a clean single-offset step, and not a smooth ramp either — a real,
narrow (0.05m) transition zone, complicated by something the coarse sweep
couldn't see at its own resolution: the wide-axis tie-break itself becomes
UNSTABLE across this exact window, flipping between `z` and `x` at
consecutive 0.05m samples** (0.50-0.55 always `z`; from `0.60` onward it
alternates almost every step). Checked directly, not assumed: `wide_axis_
a_vote_fraction` only ever reads `-1.0` (no-vote sentinel, the 5 untouched
via-point-insertion call sites), `1.0`, or `0.0` within any single run —
never a genuine fractional near-tie — so the underlying per-frame decision
is always decisive, but WHICH of the two decisive outcomes occurs flips
unpredictably between adjacent offsets. This is the same corner-region
tie-break instability already documented in `tms.gd`'s own source comments
(Stage 23 section 1/5's own citation, `tms.gd` ~lines 9038-9061 — two
points on the same corner independently picking different axes) — now
observed directly at the offset-sweep level, not just the per-point level
that comment originally described.

**Best available pin, stated with its own real uncertainty rather than
false precision:** the last 0%-rate sample is offset `0.55`
(`wide_axis_a_margin`=`-0.2533`, axis `z`); the first sample showing ANY
elevated rate is offset `0.60` (`77.47%`, the one genuinely intermediate
rate found in either sweep, axis `x`, margin `-0.3436` — close to but not
yet at the `-0.3500` floor every fully-transitioned sample settles on).
**The transition window narrows from the coarse sweep's `[0.5, 1.0]`
(margin `[-0.163, -0.350]`) down to `[0.55, 0.60]`** (margin roughly
`[-0.2533, -0.3436]`, on whichever axis is actually chosen at each point,
since that identity itself is what's unstable) — a real, meaningful
narrowing, even though the mechanism inside that narrower window turns out
to be entangled with axis-choice instability rather than one coordinate
crossing one fixed threshold. Also newly explained by this pass: the
`-0.3500` floor value already cross-validated against real flight data in
section 8 above is not something margin approaches continuously — once a
via-point's raw position falls fully outside the box's own extended
margin, `_closest_point_on_box_boundary_3d`'s own first check
(`if not clamped.is_equal_approx(point): return clamped`) clamps it
directly, so the fully-transitioned samples read a pinned constant, not a
smoothly-varying value — `0.60`'s own `-0.3436` is the one sample caught
still short of that clamp.

**Not pursued further this task, per its own assigned granularity (0.05m
steps, as instructed):** resolving the `[0.55, 0.60]` window to its own
single flip point would need a sub-0.05m sweep (e.g. `0.56`-`0.59`) and,
separately, would need to characterize the axis-tie-break instability
itself (is it deterministic-but-chaotic in this offset, or genuinely
floating-point-noise-sensitive) before a single "exact offset" could be
reported with confidence — flagged as further follow-up, not attempted
here.

**Source:** same `--rope-test-obstacle-target=topframe` / `--leg-trace
--leg-trace-csv=` approach as section 8 above, 11 headless runs (10s /
300-frame cap each), output to this session's own scratch directory only,
analyzed via a standalone Python script, not committed to this repo. No
code changes this task (read-only, existing tooling only, per this task's
own explicit scope).

### 9. `RovState.docked` gap CLOSED, scoped narrowly, regression-verified — and the real winch-state × corner comparison is finally obtainable (2026-08-17)

**Fixes the gap section 8 identified: obstacle mode never called
`RovState.undock()`, so `_apply_tether_system` — the only code path that
gives `--rope-test-obstacle-winch-state=payout`/`reel_in` any physical
effect — never ran.** Fix, in `_debug_rope_test.gd`'s shared obstacle-mode
setup block: `if _obstacle_winch_state != "HOLDING": RovState.undock()`.
**Scoped as narrowly as the task itself requested** — every pre-existing
obstacle-mode scenario (`--rope-test-obstacle` default/`-target=topframe`/
`manifold-topframe`/`manifold-baseplate`, all 4 of which this codebase's
own comments already cite as real regression scenarios, plus
`--rope-test-jitter`, which forces `_obstacle_mode=true` and already had
its own separate, pre-existing `undock()` call) never sets `_obstacle_
winch_state` away from its default `"HOLDING"`, so this new branch is a
complete no-op for all of them — unaffected by construction, not just by
assumption.

**`_rov.freeze` deliberately left untouched (still `true`, unconditional)
rather than also unfreezing for non-idle winch states** — read `_apply_
tether_system` directly first (line 458-608 in `rov_controller.gd`) rather
than guessing: its `apply_central_force` reel-in pull (line 525) is
physics-engine-mediated and correctly becomes a no-op under freeze
(confirmed: `_apply_tether_system` is called unconditionally from `_physics_
process`, with no freeze gate before it — freeze only affects the physics
server's own force/collision integration, not whether the script callback
runs at all); its position hard clamp (line 535,
`global_position = anchor + direction * tether_length_meters`) is a direct
Node3D property write, NOT physics-mediated, so freeze does NOT block it in
principle — **checked empirically, not assumed:** `rov_position_x/y/z`
never moved at all (`max drift = 0.0`) across every payout/reel_in run
tested, at both the dead-center baseline and the actual corner offsets
used for the comparison below, over the full 10s duration each. The reason,
traced directly: the clamp only fires when `distance > tether_length_
meters`, and `tether_length_meters`'s own reel-in floor (`rov_controller.
gd:518-520`, `max(distance, wrap_detour_length_meters)`) structurally
prevents it from ever dropping below the ROV's own current fixed distance
in this test's own geometry — so the theoretical drift risk section 8 (and
this task's own assigned brief) flagged turned out, once actually measured,
not to occur here at all.

**Regression check, per this task's own explicit demand not to guess:**
git-stashed the fix to get a true pre-fix baseline, ran all 5 obstacle-mode
scenarios both before and after, compared directly.

| scenario | before | after |
|---|---|---|
| `--rope-test-obstacle` (default post) | `PASS`, clearance 0.1883 | `PASS`, clearance 0.1883 (identical) |
| `-target=topframe` | `PASS`, clearance 0.2241 | `PASS`, clearance 0.2241 (identical) |
| `-target=manifold-topframe` | `PASS`, clearance 0.8561 | `PASS`, clearance 0.8561 (identical) |
| `-target=manifold-baseplate` | `PASS`, clearance 1.0223 | `PASS`, clearance 1.0223 (identical) |
| `--rope-test-jitter` | `PASS`, 0 penetrations, 1 block-engagement | `PASS`, 0 penetrations, 1 block-engagement (qualitatively identical; tick-count/timing figures — `max_jitter_seen`, `safety_pass_engaged_count` — vary by a small amount, but confirmed this is PRE-EXISTING run-to-run timing noise unrelated to this fix: two consecutive runs of the unmodified pre-fix code differ from EACH OTHER by a similar margin, e.g. `physics_ticks` 303 vs 301, `safety_pass_engaged_count` 170 vs 164) |

**Zero regressions, one pre-existing (unrelated) source of numeric noise
identified and explicitly ruled out as a cause of concern, not silently
ignored.**

**The winch-state × corner comparison from commit `17c0a89`, now finally
obtainable, both corners re-run at all 3 states:**

| offset | idle | payout | reel_in |
|---|---|---|---|
| `(2.5, 8.34, 2.5)` (corner A) | 99.61% | **39.84%** | 99.66% |
| `(2.5, 8.34, -2.5)` (corner B) | 99.61% | **40.89%** | 99.65% |

**A real, large, and reproducible effect — but only for `payout`, not
`reel_in`, and weaker in magnitude than the real-flight aggregate.**
`payout` cuts non-convergence by more than half at both corners (99.6%→
~40%), a genuine, physically-caused effect now that the tether mechanic
actually runs (`tether_length_meters` grows from 9.36m to 59.28m over the
10s run, `tether_pay_rate_meters_per_sec`=5.0 × 10s ≈ 50m of added
length). `reel_in` shows NO effect at either corner (99.66%/99.65%,
statistically indistinguishable from idle's 99.61%) — `tether_length_
meters` only drops slightly under reel_in (9.36m→9.11m, the same reel-in-
floor mechanism discussed above preventing it from shrinking further,
since the routed detour needs at least that much cable) — nowhere near
enough change to relieve the tight-corner geometry the margin-tightness
sections above already characterized.

**Directly comparable to, and partially diverging from, commit `0388461`'s
own real-flight finding** (`HOLDING`=8.7%, `PAYING_OUT`=1.5%, `REELING_
IN`=2.0%, pooled across real flights): **direction agrees for `payout`**
(both show it substantially protective) **but magnitude does not** (real
flight: 1.5%, near-elimination; this synthetic corner: ~40%, a large
reduction but nowhere near elimination) — expected, since real flight's
figure pools many geometries of varying tightness, not one held-fixed
worst-case corner. **`reel_in` diverges in kind, not just degree**: real
flight shows it roughly as protective as `payout` (2.0% vs 1.5%); this
synthetic test shows it having NO effect at all. **Plausible mechanism,
consistent with every other finding in this Stage**: `payout` genuinely
adds slack, which is what the margin-tightness sections above already
established relieves the tight-corner bind; `reel_in`'s own floor logic
prevents it from removing enough slack to change anything, so it leaves
the ROV in essentially the same tight geometry the whole run — a real,
mechanistically-grounded explanation, not just an unexplained asymmetry,
though NOT independently verified beyond this reasoning (e.g. by directly
correlating slack amount against rate within the payout run — see below).

**One more finding, not asked for but surfaced while checking the payout
run's own timeline:** non-convergence during `payout` is NOT a smooth
decline as slack grows — bucketed by second: `100%, 100%, 100%, 4%, 0%,
41%, 29%, 77%, 0%, 0%` across the 10s run (tether length growing
~9→~55m throughout) — swinging non-monotonically even as slack
increases substantially, the same qualitative "unstable, not a smooth
function of any single parameter" signature the margin-tightness sweep's
own axis-tie-break flip-flopping already showed. Not characterized further
this task — flagged as a further-follow-up data point, not a new finding
pursued to conclusion here.

**Verdict:** the `RovState.docked` gap is closed, scoped narrowly, and
verified regression-free by direct before/after comparison, not
assumption. The winch-state × corner interaction — this whole harness's
original target — is now **CONFIRMED for `payout` specifically** (real,
large, reproducible at both corners, mechanistically explained) and
**NOT CONFIRMED for `reel_in`** (no effect, diverging from the real-flight
aggregate's own equally-protective reading for that state) — a more
precise, only-partially-matching picture than commit `0388461`'s pooled
real-flight signal alone could offer, exactly the kind of clarification a
synthetic repro was built to provide.

**Source:** `_debug_rope_test.gd` (edited this task — the scoped `RovState.
undock()` fix only), `rov_controller.gd` (read-only, `_apply_tether_
system`'s full body, lines 458-608). 5 before/after regression pairs (10
headless runs) plus 2 position-drift verification runs plus 6 winch-state
× corner comparison runs (10s/300-frame cap each), all via existing
`--rope-test-obstacle`/`--leg-trace` flags, output to this session's own
scratch directory only, analyzed via standalone Python scripts, not
committed to this repo. Headless smoke test (`--quit`, full scene load)
run 3 times this task (immediately after the edit, after the stash/pop
round-trip, and again at the end before committing), zero parse/script
errors every time. Findings also logged to `TETHER_INVESTIGATION_LOG.md`.


## Stage 25 — Rope shape BETWEEN via points (closing the schema's blind spot on the ZIGZAG)

> **REFUTED AS A ZIGZAG DETECTOR (2026-08-21) — SECTION KEPT, CODE KEPT.**
>
> Calibration against pilot-labelled frames showed these eight columns are a
> geometric restatement of **slack ratio**, not a shape measure. Spearman
> correlation with slack ratio runs **+0.53 to +0.79** across 33,709 wrapped
> frames; with clearance, **+0.00 to +0.07**. In the decisive matched-slack
> control the one pilot-labelled WRAPPED+CLEAN frame is the **exact median of
> its own slack band on every column** (band medians equal its values to three
> decimal places, n=1,422). `rope_inflection_count` — the column this stage
> was designed around — fails with an overlap in the wrong direction
> (CLEAN 5 vs ZIGZAG 4, 11, 6). At scale the best threshold fires on **95.69%**
> of wrapped frames and is a step function on slack ratio at ~1.25.
>
> Slack ratio was already available before this stage existed, as
> `leg_allocated_length / leg_straight_line_distance`.
>
> **The implementation is deliberately NOT reverted.** The columns are correct
> measurements of what they measure, the implementation is behaviour-neutral
> (proven by a join-based before/after comparison with a same-binary control),
> and the FPS cost is below the run-to-run noise floor. What is withdrawn is
> the interpretation, not the data.
>
> **Known gap in this stage:** the per-leg spans exclude the via-point vertex,
> so no single column reports the rope's true worst bend. Use
> `max(kink_angle_deg, rope_max_segment_angle_deg)` — that combination is
> also what the HUD's own KINK readout displays (confirmed to 0.014 deg mean
> error).
>
> Full reasoning, tables and the two-layer confound that made the first
> calibration look successful: see **`TETHER_INVESTIGATION_LOG.md`**, entry
> *"Stage 25 REFUTED as a zigzag detector"* (2026-08-21).
>
> **SPEC-vs-CODE VERIFICATION (2026-09-20).** The shipped header
> (`tms.gd:_leg_trace_csv_header_string`) was re-checked against this section at
> the tether-investigation closeout. **The column contract MATCHES exactly:**
> 161 columns total, the eight `rope_*` columns occupying positions 154-161 in
> the order tabled below, confirmed against the header rows of
> `live_flight_20260821_0922.csv` and `live_flight_20260912_1338.csv`.
> Two spec-side inaccuracies were found and **corrected in this section, in the
> spec only** — no code was changed: the function was named `_leg_trace_header()`
> here but ships as **`_leg_trace_csv_header_string()`** (no `_leg_trace_header`
> exists), and every `tms.gd:NNN` line reference in sections 1, 2 and 5 had
> drifted by 8-130 lines through later edits and is now re-verified.

**Why this stage exists.** `kink_angle_deg` is a property of the ROUTE
POLYLINE at a via point. It measures the angle between the incoming and
outgoing LEGS where the route bends around a member. It says nothing about the
shape of the simulated rope BETWEEN via points.

On 2026-08-20 that gap became load-bearing. Across the pilot-reported flicker
span (frames 30117-31149 of `live_flight_20260820_2149.csv`) every logged
column reads still and converged — `kink_angle_deg` std 2e-06,
`max_correction_this_iteration` and `cumulative_correction_applied_magnitude`
exactly 0.0, `solver_iteration_count` 16, `reseed_count` unchanged, `converged`
True on all 1,186 rows, ROV position / cable / via-point coordinate each a
SINGLE distinct value — while the pilot watched a loop fold and flicker on
screen. See `TETHER_INVESTIGATION_LOG.md`'s "THE SCHEMA IS BLIND TO THE ROPE"
entry. **The primary diagnostic could not observe the primary symptom.**

Compounding it: via-point count never exceeds a mean of 1.16 in any cable band
while median surplus climbs to 281 m, i.e. 147-1095 m of surplus cable per via
point. The router does not add points as surplus grows, so the ENTIRE surplus
is absorbed by the rope in the spans between a fixed, effectively single, via
point. That is precisely where nothing is measured.

### 1. Source survey — what is reachable, with line numbers

- `var _rope_points: PackedVector3Array` — **`tms.gd:1086`**. The simulated
  rope. Class-level member, so directly in scope of every method in the script.
- `const ROPE_POINT_COUNT: int = 27` — **`tms.gd:143`**. The rope carries 27
  points for the WHOLE tether, anchor to ROV, regardless of length.
- `_log_leg_trace_router(...)` — **`tms.gd:4961`**, called from `tms.gd:4192`
  (DEFAULT) and `tms.gd:4200` (NEW_SOLVER).
- **The logger ALREADY reads `_rope_points` directly** — `tms.gd:5341`,
  `tms.gd:5387` and `tms.gd:5400` (`_rope_points[nearest_rope_i]`). Precedent
  established; no new access pattern is being introduced.
- `_rope_points` holds the CURRENT frame's settled rope at logger time. Proven
  by `tms.gd:5400`, which differences it against
  `_leg_trace_prev_rope_points` to obtain a one-frame displacement; and by
  `tms.gd:4243`, where that shadow is refreshed AFTER the two logger calls.
- `_leg_trace_nearest_rope_point_index(via_point_local) -> int` —
  **`tms.gd:4551`**, maps a via point to its nearest INTERIOR rope index
  (search range `1 .. size-2`; endpoints excluded because index 0 and
  `ROPE_POINT_COUNT-1` are pinned to anchor/end).
- `_leg_trace_kink_angle_deg_from_points(points, i) -> float` —
  **`tms.gd:4417`**, `static`, returns the turn angle at index `i` of any
  points array. This is exactly the per-rope-segment angle primitive Stage 25
  needs, already written and already in use.
- The per-leg loop is `for i in range(polyline.size() - 1)` at **`tms.gd:5040`**,
  where `polyline` is `[anchor] + via_points + [end]`. Leg `i` runs from
  `polyline[i]` to `polyline[i+1]`.

**PER-LEG SEGMENTATION OF THE ROPE IS DERIVABLE IN THE LOGGER, with zero new
state and no coupling to solver internals.** For leg `i`, the rope index span
is `[idx(polyline[i]), idx(polyline[i+1])]`, where `idx` is
`_leg_trace_nearest_rope_point_index` for interior via points, `0` for the
anchor, and `ROPE_POINT_COUNT - 1` for the end. Nothing new needs to be
plumbed in from the solver.

### 2. CSV header structure — where new columns join

`_leg_trace_csv_header_string()` returns, at **`tms.gd:2182`**:

```
base_header (98 columns, tms.gd:2121)
  + per_member_header_columns          (19 -- live_clearance_meters__<member>)
  + per_member_segment_header_columns  (19 -- live_segment_clearance_meters__<member>)
  + a 17-column tail literal, ending ... ,perf_tether_mesh_rebuild_usec,perf_csv_flush_usec
= 98 + 19 + 19 + 17 = 153 columns
```

**Stage 25's columns join the 17-column TAIL LITERAL, appended after
`perf_csv_flush_usec`, at the very end of the row.** They are never inserted
mid-row. This is a hard requirement, not a preference: the analysis pickles and
scripts in `%TEMP%\kink_audit\` index by column POSITION, and any mid-row
insertion corrupts them silently rather than loudly. Stage 17's and the
miter-diagnostic's own comments at `tms.gd:2122-2181` already establish this
discipline; Stage 25 follows it.

### 3. The columns

Eight columns. **153 -> 161.**

| # | column | type | unit | NaN semantics |
|---|---|---|---|---|
| 154 | `rope_span_point_count` | float | count | NaN if the span cannot be resolved |
| 155 | `rope_arc_length_meters` | float | m | NaN if span < 2 points |
| 156 | `rope_chord_length_meters` | float | m | NaN if span < 2 points |
| 157 | `rope_arc_chord_ratio` | float | dimensionless | NaN if chord < 1e-4 m |
| 158 | `rope_max_sagitta_meters` | float | m | NaN if span < 3 points |
| 159 | `rope_max_segment_angle_deg` | float | deg | NaN if span < 3 points |
| 160 | `rope_inflection_count` | float | count | NaN if span < 4 points |
| 161 | `rope_total_turning_deg` | float | deg | NaN if span < 3 points |

`float` throughout, including the two counts, for the same NAN-sentinel reason
`contact_multiplicity` (Stage 5) and `kink_nearest_sample_index` (Stage 15)
already use float: an int column has no way to say "not available".

Definitions, over the rope points `p[a..b]` belonging to this leg:

- **`rope_span_point_count`** = `b - a + 1`.
- **`rope_arc_length_meters`** = sum of `|p[i+1] - p[i]|` for `i` in `a..b-1`.
  The rope's ACTUAL length through this leg.
- **`rope_chord_length_meters`** = `|p[b] - p[a]|`. The straight-line distance.
- **`rope_arc_chord_ratio`** = arc / chord. **1.0 = dead straight; >1 = the
  rope is taking up slack somewhere in this span.**
- **`rope_max_sagitta_meters`** = max over `i` in `a..b` of the perpendicular
  distance from `p[i]` to the chord line `p[a]->p[b]`.
- **`rope_max_segment_angle_deg`** = max over interior `i` of
  `_leg_trace_kink_angle_deg_from_points(_rope_points, i)`. The rope-level
  analogue of `kink_angle_deg`.
- **`rope_inflection_count`** = number of times the rope's turn direction
  REVERSES along the span. For each interior `i`, the turn vector is
  `t[i] = (p[i] - p[i-1]) x (p[i+1] - p[i])`. An inflection is counted when
  `t[i] . t[i-1] < 0` and both magnitudes exceed 1e-8 (degenerate/collinear
  turns are skipped, not counted as reversals). **This is what a zigzag
  literally IS.**
- **`rope_total_turning_deg`** = sum of all interior turn angles in the span.

### 4. Why each was chosen, and what was rejected

**`rope_inflection_count` — the primary column.** A zigzag is, by definition, a
sequence of direction reversals. Nothing currently logged counts them. A smooth
catenary sag has ZERO inflections no matter how deep it hangs; a zigzag has
several. This is the single column most likely to make the ZIGZAG observable,
and it is the reason this stage exists.

**`rope_total_turning_deg` — the discriminator that separates a bow from a
zigzag.** A single deep smooth bow and a tight zigzag can produce a SIMILAR
`rope_max_segment_angle_deg`. They cannot produce similar total turning: the
bow's turning is spread thin and sums small, the zigzag's accumulates. Chosen
specifically because max-angle alone is ambiguous.

**`rope_arc_chord_ratio` — the folding ratio.** ACCEPTED, and note carefully
that it is NOT a duplicate of the existing
`leg_allocated_length / leg_straight_line_distance`. That existing pair is the
router's BUDGET — what the solver DECIDED this leg should get. `arc/chord` is
what the rope ACTUALLY DID. **The disagreement between the two is itself the
diagnostic**: a leg allocated 54.8 m for a 2.77 m span whose rope arc measures
only 6 m is a leg where the surplus went somewhere the router does not know
about.

**`rope_max_segment_angle_deg` — the direct analogue of the existing metric,
at rope level.** Nearly free: `_leg_trace_kink_angle_deg_from_points` already
exists, is `static`, and is already called twice per leg for the pre/post
substep snapshots. Chosen because it makes ROUTE-level and ROPE-level angles
directly comparable in the same row — which is exactly the comparison that was
impossible on 2026-08-20.

**`rope_max_sagitta_meters` — ACCEPTED, with a stated limitation.** It does NOT
discriminate a fold from a smooth sag on its own; both give large sagitta. It
is included as a SCALE REFERENCE — "how far off the straight line is the rope
at all" — against which the inflection count and total turning are interpreted.
Recorded here so a future reader does not over-read it in isolation.

**`rope_arc_length_meters` and `rope_chord_length_meters` — ACCEPTED as the raw
inputs to the ratio.** Logging the ratio alone would make a degenerate chord
indistinguishable from a genuinely straight rope. Both raw terms are cheap and
make the ratio auditable.

**`rope_span_point_count` — ACCEPTED as mandatory resolution disclosure.**
Without it, every other column in this block is uninterpretable — see section 6.

**REJECTED — per-rope-point coordinate dump.** 27 points x 3 axes = 81 columns
per row, on a file that already reaches 375 MB in a 24-minute flight. The
aggregate shape metrics above capture what the eye sees without that cost. If a
specific frame ever needs the full polyline, it can be reproduced from a
targeted repro rather than logged continuously for every frame of every flight.

**REJECTED — curvature and torsion.** Numerically fragile at 27-point
resolution and hard to interpret; total turning is the robust,
discretisation-tolerant stand-in.

**REJECTED — anything requiring the rope to be re-simulated, re-solved, or
re-sampled.** Stage 25 is strictly diagnostic. Any candidate that cannot be
computed by a read-only pass over the existing `_rope_points` is out of scope
by construction, because computing it would alter control flow. No candidate
considered here needed that.

### 5. Cost and safety

**Behaviourally inert by construction.** Every column is computed by a
read-only pass over a slice of `_rope_points`. Nothing is written; no solver
state, no shared state, no new member variables. No control flow changes.
Stage 25 touches ONLY `_log_leg_trace_router` and
`_leg_trace_csv_header_string`.

**`_find_via_points` and `_first_crossing_in_segment` are NOT touched.** Both
were read to confirm this (authorised for reading). Neither is on Stage 25's
path: the logger receives `via_points` as a parameter and never re-derives
them.

**Per-frame cost is bounded and small.** The rope is 27 points TOTAL. Per leg
the span is at most 27 points; summed across a router's legs it is at most 27
points, since the legs partition the rope. Two routers gives at most ~54 point
visits per frame, each a handful of float operations. For scale, the
already-present per-member clearance block does 19 member x box-distance
computations per leg per frame — an order of magnitude more work than Stage 25
adds.

**No new flag is needed, and none is added.** `_log_leg_trace_router` only runs
when `--leg-trace` is active, so the cost is exactly zero in normal play.
**`--tether-debug` is NOT reused and NOT enabled** — its print-flood bug makes
it unusable for this purpose, and it stays absent. If measurement later shows a
real per-frame cost, the correct response is a new dedicated flag, not
borrowing that one.

### 6. LIMITATION THAT MUST BE STATED WITH ANY RESULT

**`ROPE_POINT_COUNT` is 27 for the entire tether, at every length.** The
spatial resolution of every Stage 25 column is therefore the rope's own point
spacing:

| cable length | spacing | finest zigzag observable (Nyquist, ~2 spacings) |
|---|---|---|
| 10 m | ~0.4 m | ~0.8 m |
| 43.7 m (the flicker case) | ~1.7 m | ~3.4 m |
| 150 m | ~5.8 m | ~11.5 m |
| 300 m | ~11.5 m | ~23 m |

**A zigzag finer than roughly two point-spacings is invisible to these columns,
because it is invisible to the rope simulation itself.** At the 43.7 m flicker
geometry the resolution is adequate. At 300 m it is not, and a null result
there means "not resolvable", NOT "not present". `rope_span_point_count` is
logged on every row so this can always be checked rather than assumed.

This is a genuine bound on what Stage 25 can deliver and it is stated up front
rather than discovered later. Raising `ROPE_POINT_COUNT` would change the
simulation and is explicitly NOT part of this stage.

### 7. Success criteria

1. Headless smoke test passes.
2. **Behaviour neutrality PROVEN, not asserted:** a matched scenario run before
   and after the change produces byte-identical values in all 153 pre-existing
   columns.
3. New columns populate with plausible values on an existing `--rope-test`
   scenario.
4. The columns DISCRIMINATE: a taut run and a slack run differ in
   `rope_arc_chord_ratio`, `rope_inflection_count` and `rope_total_turning_deg`
   in the expected direction.
5. FPS impact measured, not estimated.

---

## Research basis

- Continuous Collision Detection / tunneling: [Tunneling | GDQuest](https://school.gdquest.com/glossary/tunneling), [Continuous Collision Detection (CCD) | GDQuest](https://www.gdquest.com/library/glossary/continuous_collision_detection/), [Collision detection modes in Unity's Rigidbody component](https://blog.terresquall.com/2019/12/collision-detection-modes-in-unitys-rigidbody-component/)
- Verlet rope stability / damping: [Stiffness in a Verlet Rope — GameDev.net](https://gamedev.net/forums/topic/541337-stiffness-in-a-verlet-rope/), [Verlet Integration: Simulating Rope Physics in Unity](https://blog.devgenius.io/verlet-integration-simulating-rope-physics-in-unity-b4f0ffde38fb)
- PBD/XPBD convergence and iteration-count tradeoffs: [XPBD: Position-Based Simulation of Compliant Constrained Dynamics](https://matthias-research.github.io/pages/publications/XPBD.pdf), [Hierarchical Position Based Dynamics](https://matthias-research.github.io/pages/publications/hpbd.pdf)
- Real-world ROV tether management (tension/length/angle monitored
  continuously through a dive): [ROV Tether Management: A Guide to Safer Underwater Missions](https://eyerov.com/blogs/rov-tether-management/), [Tracking data of a Remotely Operated Vehicle and its tether using a motion capture system and a tension sensor](https://pmc.ncbi.nlm.nih.gov/articles/PMC12808086/)
- Taut-string/elastic-band path tightening (Stage 22, OPEN ITEM #6):
  [String Tightening as a Self-Organizing Phenomenon: Computation of Shortest Homotopic Path, Smooth Path, and Convex Hull (arXiv:2012.06513)](https://arxiv.org/abs/2012.06513)
