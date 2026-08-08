# Plate Wide-Axis Tie-Break Hysteresis Design

**UPDATE (Stage 16, 2026-08-09): IMPLEMENTED, TESTED, REVERTED — this
design's own Step 4 risk analysis is CONTRADICTED by real data.**
Implemented exactly as specified below, then reverted after the mandatory
five-pass verification's own Pass 4 (the real 45°-diagonal repro, same
class as this document's own Run A) found it measurably WORSENS real
`kink_angle_deg` behavior: median kink 8.4°→27.2°, fraction of frames
>20° kink 31%→80%, moderate frame-to-frame churn (>5° delta) 17%→58%,
even though the diagnostic flip-rate dropped exactly as designed
(54%→0%). This directly contradicts Step 4's own assumption below
("near-tied choices are visually and physically close to equivalent") —
for a PERSISTENTLY (not just momentarily) tied approach, like a plate
approached along its own exact diagonal for an extended duration, locking
onto one arbitrary early choice for the whole engagement produces a
measurably worse rope shape than continuing to re-pick every frame, even
though each individual re-pick is itself noise-driven. See
`TETHER_INVESTIGATION_LOG.md`'s own Stage 16 entry for full numbers and
`LEG_TRACE_TRACKER_SPEC.md`'s own Stage 16 Item 8 section for the
implementation/verification detail. The reverted code is preserved at
git tag `stage16-item8-attempted-reverted`. **This document's own
mechanism (Steps 1-3) should not be re-attempted as specified without
first addressing this finding** — see the investigation log's own entry
for candidate directions (e.g. hysteresis that also accounts for the
corner-blend geometry rather than rigidly locking one wide axis, or a
much narrower/adaptive deadband) that were not evaluated this task.

---

Design-only document. Read-only follow-up to OPEN ITEM #6
(2026-08-08, `TETHER_INVESTIGATION_LOG.md`): Stage 10's own tracer data
showed the plate branch's existing wide-axis tie-break
(`_closest_point_on_box_boundary_3d`'s `is_plate_like` branch) has zero
deadband against noise-level path-direction ties, producing a measured
54% frame-to-frame flip rate and ~1.9m via-point relocations under real
motion near a plate's own center — likely the mechanism behind
Snyman's live-witnessed "paid in/out through the center, jumps to one
side" report. No implementation exists yet. This document specifies
what a future implementation task should build, precisely enough that
no further design work should be needed first — only the explicit
authorization named in Step 5 below.

## Step 1 — Stateless threshold vs. stateful hysteresis: which is
actually needed

**Verdict: stateful hysteresis (memory of the last chosen axis), not a
stateless threshold.** Reasoned through both concretely, with fresh
data (the original Stage 10 capture was already cleaned up; a shorter
re-run of the same diagonal-approach repro plus two new comparison runs
were captured for this task — see each claim's own evidence below).

**What was tested:**
- **Run A — the degenerate 45° diagonal repro** (same shape as Stage
  10's own flicker finding, shorter duration): ROV oscillates from the
  plate's exact geometric center toward a point offset equally in +X
  and -Z, re-deriving `tether_length_meters` live each frame. 589
  plate-engaged rows (DEFAULT), 354 live `chosen_wide_axis` flips
  (60%). `abs(path_along_wide_axis_a - path_along_wide_axis_b)` stayed
  at the solver's own noise floor throughout (median 0.0, max
  0.000001) — the true underlying difference is essentially exactly
  zero for the whole run; what flips is float noise.
- **Run B — an asymmetric approach** (offset `0.8, Y, -0.3`, a real,
  non-tied geometry): 587 plate rows, 0 flips, `chosen_wide_axis`
  constant the entire run. `abs(path_along_wide_axis_a -
  path_along_wide_axis_b)` ranged from p10=0.048 to p99=0.495 — real,
  legitimate separations are on the order of centimeters to tens of
  centimeters, several orders of magnitude above the Run A noise floor.
- **Run C — a slow real crossing** (start `1.0, Y, -0.1`, strongly
  favoring one axis; sweep to `-0.1, Y, 1.0`, strongly favoring the
  other; 8s sweep period, oscillating): 1099 plate rows, exactly 4 live
  flips, matching the 4 genuine quadrant crossings the sweep geometry
  produces. `abs(path_along_wide_axis_a - path_along_wide_axis_b)`
  p1=0.0116 — even the SMALLEST real value seen near an actual
  crossing was over an order of magnitude above the Run A noise floor.
  This run's own transitions happened to be fast relative to the
  logging interval, so it does not directly demonstrate multi-flip
  chatter AT a real crossing — a genuine limitation of this specific
  repro, disclosed rather than presented as ruling that scenario out.

**Simulated a stateless rule** (`chosen = wide_axis_a if along_a <=
along_b + M else wide_axis_b`, recomputed fresh every frame, no memory)
against Run A's real data at several M values:

| M | simulated flips (Run A, 588 transitions) |
|---|---|
| 0.0 (today's actual code) | 248 |
| 0.0001 | 0 |
| 0.001 | 0 |
| 0.01 – 0.3 | 0 |

A stateless threshold with any `M >= 0.0001` fully suppresses Run A's
measured flicker. **This is real, disclosed evidence that a stateless
threshold would appear to fix the specific symptom this session
measured.** But it is not evidence that a stateless threshold is the
architecturally correct fix, for two concrete reasons:

1. **It is not actually a deadband — it is a fixed, permanent bias
   toward whichever axis happens to be `wide_axis_a` by construction
   (`(thin_axis + 1) % 3`).** Run A's own near-zero-forever signal is a
   degenerate case: because the true difference never leaves the tie
   zone for the whole run, a fixed bias toward `wide_axis_a` looks
   identical to real hysteresis (a constant, non-flipping output) — but
   the two are NOT the same mechanism, and they diverge the moment a
   real, small-but-genuine asymmetry favors `wide_axis_b` while staying
   under `M`: a stateless rule would still pick `wide_axis_a` (wrong,
   ignoring real signal below the threshold), whereas true hysteresis
   would correctly keep whichever axis was ALREADY chosen, symmetric
   with respect to history rather than biased toward one axis's array
   index.
2. **A stateless single-boundary comparison is not symmetric hysteresis
   in the control-theory sense (a Schmitt trigger).** Real hysteresis
   requires two thresholds whose meaning depends on the CURRENT state —
   switching A→B requires clearing `+M`, switching B→A requires
   clearing `-M` FROM THE CURRENT CHOICE. A stateless rule of the form
   above has an asymmetric "return" cost: once it reports `b` (because
   `along_a > along_b + M`), reporting `a` again only requires
   `along_a <= along_b + M` — a single boundary, not a `2M`-wide band
   relative to the last decision. This means a stateless rule provides
   measurably less resistance to a slowly-oscillating REAL (not noise)
   signal straddling the boundary than genuine per-choice hysteresis
   does — it can still chatter on real slow drift near the boundary,
   just less often than with `M=0`. Run C did not capture this
   directly (see its own disclosed limitation above), so this point is
   architectural reasoning, not something this session's own data
   proves empirically — flagged as such, not overstated.

**Conclusion:** implement stateful hysteresis (Step 3), not a stateless
threshold. The stateless approach is cheaper and would likely resolve
the EXACT measured Run A symptom, but it trades a real bug (noise-level
flicker) for a subtler, unmeasured one (a permanent axis-index bias
plus weaker resistance to real slow-drift oscillation) rather than
fixing the actual defect (a tie-break with no memory at all).

## Step 2 — The margin value M

**Proposed: M as a fraction of `path_direction_local`'s own magnitude
(a relative/angular threshold), not a fixed absolute distance —
concrete starting value 0.001 (0.1%) of `|path_direction_local|`.**

**Why relative, not absolute:** `path_along_wide_axis_a`/`b` are
components of `path_direction_local`, which is the tether's raw
anchor→end displacement vector rotated into the member's local space —
NOT a normalized/unit direction. Its magnitude scales with the total
anchor-to-end span, which varies enormously across real scenarios on
this branch (roughly 8.3m in every Stage 10/this-task repro, but this
investigation log's own regression battery routinely exercises 25-60m
spans). A FIXED absolute M calibrated against an ~8m span would be
proportionally far too loose (easy to exceed, so it stops protecting
against noise) for a much longer span where the same physical angular
wobble produces a proportionally larger absolute
`path_along_wide_axis` swing, or far too tight (never cleared even for
a real, legitimate asymmetry) for a much shorter one. A margin scaled
to a FRACTION OF THE PLATE'S OWN SIZE was also considered and rejected:
the plate's `half_extents` do not appear anywhere in how
`path_direction_local`'s magnitude is determined (it is the RAW anchor-
to-end vector, unrelated to any one member's own dimensions), so a
plate-size-relative M would not track the actual quantity being
compared any better than a fixed absolute one does.

**Deriving the concrete number from this session's own data:**
- Noise floor (Run A, degenerate tie): `abs(path_along_wide_axis_a -
  path_along_wide_axis_b)` maxes out at `0.000001`, against a
  `path_direction_local` magnitude of roughly 8.3-8.4m for that run
  (dominated by its ~8.34m vertical component; Stage 10 does not log
  the thin-axis component directly, so this is a bound derived from the
  known offset geometry, not a directly-logged figure — disclosed as an
  estimate, not a measured column). As a fraction of magnitude: roughly
  `1e-7`.
- Real, legitimate separations (Run B, asymmetric): p10 = 0.048m, over
  a similarly ~8.3m-magnitude path — roughly `0.006` (0.6%) as a
  fraction.
- Real near-crossing separations (Run C): p1 = 0.0116m over a
  comparable magnitude — roughly `0.0014` (0.14%) as a fraction, the
  smallest real (non-degenerate) fraction observed in any run this
  session.

Noise sits at ~`1e-7` relative, the smallest real observed signal at
~`0.0014` relative — four orders of magnitude apart. **M = 0.001 (0.1%
of `|path_direction_local|`)** sits comfortably inside that gap: about
4 orders of magnitude above the measured noise floor, and roughly 1.4x
below the smallest real separation this session observed (Run C's own
p1), leaving real margin without needing to sit right at the edge of
either bound.

**Caveat, disclosed plainly:** this is a candidate value derived from
three headless runs sharing a similar ~8.3m total span (this session's
own obstacle-target=topframe geometry) — it has NOT been validated
against a genuinely different span (e.g. a 50m+ scenario from this
branch's existing regression battery) or against real, piloted flight
data. Before implementation ships this value as a real constant, it
should be re-checked against at least one long-span synthetic repro
(e.g. the existing 57.4m/S1 battery scenario, engaging a plate member
if one is reachable at that range) to confirm the relative form holds
up outside the geometry this session tested.

## Step 3 — The exact mechanism

**New persistent state:** `var _wide_axis_hysteresis_state: Dictionary
= {}` — a NEW instance-level dictionary on the `TMS` node itself (not
static, not tracer-only), declared alongside this file's other real
routing-state dictionaries.

**Keyed by member name (String), NOT leg_id — a deliberate departure
from the leg-trace tracer's own Stage 6 convention, reasoned through,
not just copied.** Two independent reasons:

1. **The tie-break's own inputs are already guaranteed identical across
   every leg touching the same member in the same frame.** Per the
   existing `path_direction_local` fix (ce12bad): every point/segment
   correcting against a given member this frame is handed the SAME
   `escape_tie_break_direction_local`. Reading the live code confirms
   the DECISIVE branch's `chosen_wide_axis` (tms.gd ~7480-7485) and the
   fallback branch's `chosen_axis` (~7518-7529), when
   `path_direction_local != Vector3.ZERO` (true on every live call
   site), depend ONLY on `path_by_axis` — never on the individual
   point's own position — so they are ALREADY identical for every leg
   on that member this frame, by construction. A per-leg cache would
   either redundantly duplicate the same value across every leg
   touching one member (wasteful, and a latent inconsistency risk if a
   future edit breaks the "always identical" invariant without anyone
   noticing), or worse, could KEY BY leg_id VALUES THAT AREN'T STABLE
   ACROSS FRAMES — a "leg" is defined by adjacent via-points in the
   CURRENT frame's walk, and the same physical member can correspond to
   a different leg_id after a via-point-set churn event even though
   nothing changed about how that member should be escaped. Member
   identity is the stable, meaningful key; leg_id is not.
2. **Precedent already exists in real (non-tracer) routing code for
   member-keyed persistent hysteresis state**: `_phase_a_drop_grace_
   streak: Dictionary = {}` (tms.gd ~973, `member_name -> timestamp`,
   read/written by `find_taut_via_points_sag_aware`) is exactly this
   pattern — a member-keyed dictionary holding cross-call state for a
   different (time-based, not value-based) hysteresis need. This
   design follows that established shape, not the tracer's leg_id
   convention, because this is REAL routing state serving the same
   general purpose (smoothing a decision over time for a stable real-
   world object), not a diagnostic log keyed to a transient leg
   identity.

**A single per-frame resolution pass, not per-call-site hysteresis
logic.** Reading the real call graph (not assumed) surfaced a critical
detail: `_closest_point_on_box_boundary_3d` is reached from THREE
independent call sites within one `_simulate_rope` frame, in this
execution order:
1. `_apply_wrap_correction_to_curve` (line ~2707, reference-curve pass)
2. `_apply_segment_wrap_correction`, via the static
   `_compute_segment_wrap_correction` wrapper (line ~3151) — **called
   ONCE PER SUBSTEP × ITERATION, i.e. 16x per physics frame** at this
   file's current `ROPE_SUBSTEP_COUNT`/
   `ROPE_SUBSTEP_CONSTRAINT_ITERATIONS` (confirmed by reading the
   comment directly above this call site, which states this explicitly
   for an unrelated reason — the Stage 4 tracer snapshot's own
   scoping note).
3. `_apply_wrap_safety_pass` (line ~3180, true last word for the frame)

If hysteresis were applied independently at each of these three call
sites (or worse, independently at each of the 16 sub-iteration calls
inside #2 alone), the cached "last choice" would be read and
rewritten up to 18 times within a SINGLE physics frame, before any
REAL external input (rope points settling, ROV moving) had a chance to
change — turning the hysteresis dictionary into a bookkeeping hazard
(order-of-calls-within-a-frame dependent) rather than the simple
across-frame memory it's meant to be. **Fix: resolve the sticky axis
for every currently-engaged `is_plate_like` member EXACTLY ONCE per
physics frame**, in a new step inserted into `_simulate_rope` BEFORE
the substep/iteration loop begins (i.e. before call site #1 above, so
every consumer this frame sees the same already-resolved answer):　

```
# once per frame, before the substep/iteration loop, for each
# currently-engaged is_plate_like member:
fresh_axis = <existing formula: prefer smaller abs(path_by_axis[axis])>
prior = _wide_axis_hysteresis_state.get(member_name, null)
if prior == null:
    # first frame this member has been engaged (or first frame since
    # its last engagement ended and its entry was cleared -- see below)
    resolved_axis = fresh_axis
else:
    alt_axis = the wide axis NOT equal to prior
    if abs(path_by_axis[alt_axis]) < abs(path_by_axis[prior]) - M * path_direction_local.length():
        resolved_axis = alt_axis   # real evidence clears the deadband -- switch
    else:
        resolved_axis = prior      # stay put, noise/small evidence isn't enough
_wide_axis_hysteresis_state[member_name] = resolved_axis

# members no longer engaged this frame (no crossing detected against
# them): erase their entry, so a later, unrelated re-approach starts
# fresh rather than inheriting stale history -- same "removed the
# moment it's no longer relevant, never a stale/unbounded history"
# convention _phase_a_drop_grace_streak already uses.
```

**First-frame edge case:** identical in spirit to Stage 6's own
`.has(leg_id)` check (`_leg_trace_prev_kink_angle_deg`) — no cached
entry means no hysteresis is applied yet; the fresh, un-modified
formula runs exactly as it does today, and its result becomes the
first cached value. This also means the FIRST frame of any new
engagement (including a fresh re-engagement after a prior one was
cleared) behaves byte-identically to today's code — hysteresis only
changes behavior from the SECOND consecutive engaged frame onward.

**Threading the resolved value down:** `_closest_point_on_box_
boundary_3d` and `_compute_segment_wrap_correction` each gain one new
parameter (e.g. `resolved_wide_axis: int = -1`, sentinel `-1` meaning
"not supplied, fall back to computing fresh from
`path_direction_local`/margin" — preserving exact existing behavior for
any caller not updated, matching this file's own established default-
preserving convention for `path_direction_local` itself). All three
real call sites pass `_wide_axis_hysteresis_state[member_name]`
(already resolved for this frame) instead of leaving the static
function to derive `chosen_wide_axis`/`chosen_axis` internally.

**Interaction with the corner-blend machinery (`full_edge_point`/
`corner_point`/`fallback_point`/`blend_t`) — independent concern,
confirmed by reading the code, not assumed.** On every live call site,
`path_direction_local != Vector3.ZERO`, which means today's code
already computes `chosen_wide_axis` (decisive branch) and `chosen_axis`
(fallback branch) via the IDENTICAL formula and inputs — they are
ALREADY the same value on the live path, which is exactly why the
`if chosen_axis != chosen_wide_axis:` early-return (tms.gd ~7603) is
effectively dead code today. Hysteresis only needs to override this
ONE shared decision; `full_edge_point`, `corner_point`, and
`fallback_point` all consume whichever axis was decided (fresh or
sticky) identically to today, and the blend fraction (`blend_t`, driven
by `chosen_wide_margin` vs. `threshold`/`blend_half_width`) is a
SEPARATE, margin-based decision about HOW FAR the escape point sits
from the box — completely orthogonal to WHICH axis was chosen. The one
required correctness detail: `chosen_wide_margin` must be computed
against the FINAL (hysteresis-resolved) axis
(`margin_by_axis[resolved_axis]`), not the pre-hysteresis fresh one —
otherwise the blend fraction could describe a different axis than the
one actually being escaped toward. No other change to the blend
interpolation logic is needed.

## Step 4 — Regression risk analysis

**Does the M = 0.001 (relative) deadband risk delaying a legitimate
axis switch enough to be visible?** No, by a wide margin, using this
session's own measured numbers. Real, legitimate separations (Run B:
p10=0.048m / ~0.6% relative; Run C: p1=0.0116m / ~0.14% relative) are
5-100x LARGER than the proposed M's 0.1% relative threshold. This means
for any position change that is genuinely, unambiguously better served
by the other axis, the real `path_along` separation would already
exceed M well before it reaches the FULL, clearly-correct value the
un-hysteresis'd code would have picked anyway — the delay is bounded by
however long it takes real motion to grow the separation from 0 to
`0.001 * |path_direction_local|` (roughly a centimeter, for this
session's ~8.3m-span geometry), which for any non-glacial ROV motion is
on the order of a single physics frame or a small handful of them
(~0.02-0.1s at this file's own physics_dt), not a perceptible visual
lag. **Hysteresis only ever holds the PRIOR choice in cases that were,
by construction, genuinely near-tied** (both axes within M of each
other) — for those cases, the two candidate escape points are
themselves geometrically close (that closeness is exactly what "near-
tied" means), so persisting the earlier choice a little longer trades
an imperceptible, bounded suboptimality for eliminating the measured
54%-per-frame flicker. This is a deliberate, disclosed tradeoff, not a
hidden regression: a member sitting EXACTLY at a persistent, static
near-tie (not just transiently, e.g. an ROV parked motionless at the
plate's true diagonal) will keep whichever axis it first engaged with,
indefinitely, even though a fresh per-frame computation might
occasionally have preferred the other by a hair — accepted because, by
the same near-tie definition, the two outcomes are visually and
physically close to equivalent.

**No risk identified to the FIRST-frame/fresh-engagement case** — see
Step 3's first-frame edge case above, byte-identical to today's code.

**No risk identified to non-plate (post-shaped) members or to any
caller that doesn't pass the new `resolved_wide_axis` parameter** — the
`-1` sentinel default preserves the exact current fresh-computation
behavior for anyone not updated, same pattern `path_direction_local`
itself already established.

## Step 5 — Authorization language

A future implementation task must name these functions specifically,
not just reference "the OPEN ITEM #6 fix" generally — all of the
following are SHARED code, reached by both DEFAULT
(`_find_via_points`) and NEW_SOLVER
(`find_taut_via_points_sag_aware`), per the same call-graph tracing
Stage 9/Part B's own scope check already established for this general
code region:

- `_closest_point_on_box_boundary_3d` (static) — new
  `resolved_wide_axis` parameter, used in place of the internal fresh
  computation when supplied.
- `_compute_segment_wrap_correction` (static) — threads the new
  parameter through to the call above.
- `_apply_segment_wrap_correction` (instance) — reads the frame's
  already-resolved value from `_wide_axis_hysteresis_state` and passes
  it down, instead of leaving the static chain to derive it.
- `_apply_wrap_safety_pass` (instance) — same.
- `_apply_wrap_correction_to_curve` (instance) — same.
- `_simulate_rope` (instance) — gains the new once-per-frame resolution
  step (Step 3's pseudocode block), inserted before the substep/
  iteration loop, plus the new `_wide_axis_hysteresis_state` dictionary
  declaration.

**This does NOT touch `_find_via_points` or `_first_crossing_in_segment`
themselves** — the two functions this branch's standing rule treats as
needing its OWN, more elevated, explicitly-named authorization
separate from general shared-code changes (per the Part B scope-stop
precedent). This design's changes sit in the same tier as the existing
ce12bad (path-direction-consistency) and 014eba2 (corner-blend) fixes —
shared, but not touching the two router-entry-point functions — and
should be disclosed with the same "⚠ SHARED CODE" convention those
commits already established, not treated as equivalent to touching
`_find_via_points` itself.
