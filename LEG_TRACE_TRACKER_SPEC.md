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

## Deferred / only add if the above doesn't explain what we're seeing

- Per-leg position delta since last frame (partially redundant with
  `implicit_verlet_velocity` above)
- Estimated per-leg current/drag force (would require new estimative
  computation, not just observation of existing state — higher cost,
  lower confidence of value until proven necessary)

## Research basis

- Continuous Collision Detection / tunneling: [Tunneling | GDQuest](https://school.gdquest.com/glossary/tunneling), [Continuous Collision Detection (CCD) | GDQuest](https://www.gdquest.com/library/glossary/continuous_collision_detection/), [Collision detection modes in Unity's Rigidbody component](https://blog.terresquall.com/2019/12/collision-detection-modes-in-unitys-rigidbody-component/)
- Verlet rope stability / damping: [Stiffness in a Verlet Rope — GameDev.net](https://gamedev.net/forums/topic/541337-stiffness-in-a-verlet-rope/), [Verlet Integration: Simulating Rope Physics in Unity](https://blog.devgenius.io/verlet-integration-simulating-rope-physics-in-unity-b4f0ffde38fb)
- PBD/XPBD convergence and iteration-count tradeoffs: [XPBD: Position-Based Simulation of Compliant Constrained Dynamics](https://matthias-research.github.io/pages/publications/XPBD.pdf), [Hierarchical Position Based Dynamics](https://matthias-research.github.io/pages/publications/hpbd.pdf)
- Real-world ROV tether management (tension/length/angle monitored
  continuously through a dive): [ROV Tether Management: A Guide to Safer Underwater Missions](https://eyerov.com/blogs/rov-tether-management/), [Tracking data of a Remotely Operated Vehicle and its tether using a motion capture system and a tension sensor](https://pmc.ncbi.nlm.nih.gov/articles/PMC12808086/)
