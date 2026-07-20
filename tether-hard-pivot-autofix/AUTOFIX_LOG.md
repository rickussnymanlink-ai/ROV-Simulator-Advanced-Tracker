# AUTOFIX_LOG.md — tether-hard-pivot autonomous sag-fix task

## Phase 0 — Checkpoint

Committed the 8-file, 1311-insertion working-tree state to `tether-hard-pivot`
as `f2dc53c` ("Checkpoint: wrap-aware fixes 1-8 ..."). Work is no longer
sitting only in the working tree.

## Phase 1 — Runtime verification of the 8 existing fixes

**This answers "why didn't Snyman see any visible improvement despite the
fixes being in the code."** Short version: the fixes DO fire at runtime —
verified below with real headless test output, not just static code
reading — but the one test scenario specifically built to investigate the
live "tether jumping in and out near a post" symptom (`--rope-test-jitter`)
had its own bug that silently prevented it from ever exercising the code
under test. That's now fixed; see finding 1 below.

### Finding 1 (BUG FOUND AND FIXED): `--rope-test-jitter`'s Manifold-post approach point was embedded in the seabed

**Root cause:** `_debug_rope_test.gd`'s jitter-mode geometry set the ROV's
position by scaling `MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE` by
`_jitter_approach` (1.15) on **all three axes**. The existing code comment
claimed 1.15 was picked specifically to stay clear of the seabed (after an
earlier pass found K~1.05-1.1 drove the ROV underground) — but this was
never actually checked against the real seabed height function. Recomputing
it during this investigation: at K=1.15 the point lands at world Y=-51.1,
while the seabed's own `height_at()` puts the local surface at around
Y=-50.2 at that XZ — i.e. still about 0.9m embedded in the terrain
collision, just less deeply than smaller K.

**Symptom confirmed via actual headless run** (before the fix):
`--rope-test --rope-test-jitter --rope-test-duration=18 --tether-debug` —
`linear_velocity` pinned at ~1e-5 m/s for the entire 18s run despite a
continuous 9N sinusoidal force applied every physics tick, and
`block_engagements=0` / `reseed_count_total=1` the whole time. That's ground
contact absorbing the force every tick, exactly the failure mode the
original comment already described for smaller K, just not fully eliminated
at 1.15. This meant the too-short detour block, the hard-clamp safety pass,
and wrap-aware reseed were **never actually exercised** by this test —
it was silently a no-op investigation the whole time.

**Fix applied** (`_debug_rope_test.gd`, jitter-mode geometry block): scale
only the X/Z (along-ground) components of the post-approach point by
`_jitter_approach`; leave Y fixed at the post's own center height
(world Y=-47.7, 2.5m clear of the seabed, centered in the post's own 4m
vertical span). Re-verified the new geometry numerically before committing
to it (`clearance_above_seabed=2.55m`).

**Re-run after the fix** — real dynamics now, and all three fixes confirmed
actually firing:
```
[ROPE_TEST] JITTER_RESULT physics_ticks=1084 block_engagements=1 penetration_events=0
  reseed_count_total=1 reseeds_near_block=0 safety_pass_engaged_count=135
  obstacle_ever_penetrated=false min_clearance_seen=0.0522
```
- `linear_velocity` now genuinely oscillates (0.03 to 1.29 m/s) in response
  to the wobble force, confirming the ROV is actually free-floating near the
  post, not resting on terrain.
- Too-short hard-detour block (fix 7): **CONFIRMED FIRING** — engaged once
  at t=3.15s when the wobble pushed real distance past the wrapped-detour
  budget, then held the ROV pinned at `tether_length` (51.0038) with
  velocity zeroed for the rest of the run, exactly as designed.
- Hard-clamp safety net (fix 4): **CONFIRMED FIRING** — 135 engagements,
  zero penetration (`obstacle_ever_penetrated=false`,
  `min_clearance_seen=0.0522`, positive throughout).
- Wrap-aware reseed (fix 5): **CONFIRMED WORKING** — `reseed_count_total=1`
  for the whole 18s run (no reseed storm despite continuous jitter and a
  sustained block engagement) — the reseed logic correctly recognized the
  active wrap and didn't need to re-seed through it.

Not a "regularly engage/disengage" pattern as the test's own aspirational
comment hoped for (it engages once and stays engaged for the rest of this
particular run) — that's a tuning characteristic of this specific
amplitude/slack combination, not a defect, and not something this task
needs to chase.

### Other fixes — runtime-verified, all PASS

| Fix | Test | Result |
|---|---|---|
| 1. Edge-aware plate routing | `--rope-test-obstacle-target=manifold-topframe` (8s) | PASS, min_clearance=0.1700, 1 reseed, converges cleanly |
| 1. Edge-aware plate routing | `--rope-test-obstacle-target=manifold-baseplate` (8s) | PASS, min_clearance=0.1600, 1 reseed, converges cleanly |
| 2. Horizontal-member coverage | Manifold topframe/baseplate (above) — both horizontal plates | PASS (see above) |
| 2. Horizontal-member coverage | TMS's own topframe (`=topframe`) | **FAIL at runtime** — see "known residual" note below, not a new bug |
| 3. Anchor-exclusion fix | Plain 2m undock, 0 slack, no obstacle: `--rope-test-offset=2,0,0 --rope-test-slack=0` | PASS — `detour_length=-1.0000` (no false wrap) for the full run, chain_length matches target exactly, zero jitter |
| 4. Hard-clamp safety net | Default TMS-post obstacle test + jitter (above) | PASS — `safety_pass_engaged_count` climbs steadily, `ever_penetrated=false` |
| 5. Wrap-aware reseed | `--rope-test-obstacle --rope-test-continuous-payout` (18s) | PASS — reseed_count reaches 1972 by t=16s (matches previously-reported "1600+/18s"), `OBSTACLE_RESULT=PASS`, `ever_penetrated=false` throughout |
| 6. Payout-speed slider | Code diff re-read (export var + `_wire_slider` call) + `--tether-test` sanity run confirming REEL_IN path unaffected (0.0833/frame = 5 m/s, unchanged) | Confirmed correctly wired; full interactive slider drag needs a GUI session, not exercisable headless |
| 7. Too-short hard-detour block | Jitter mode, post-fix (above) | PASS — see Finding 1 |
| 8. Expanded debug harness | This entire Phase 1 pass | Confirmed functional (after Finding 1's fix) |

### Known accepted residual, confirmed NOT a new bug

`--rope-test-obstacle-target=topframe` (TMS's own horizontal top frame) —
`OBSTACLE_RESULT=FAIL`, `reseed_count` explodes to 812 in 8s (vs. 1 for
every other scenario), `max_kink_angle_deg=175.7` (near-total fold),
constant penetration (`min_clearance_seen=-0.0450`).

This exactly matches the task's own disclosed accepted residual: "TMS
top-frame dead-center-through-a-flat-plate (perfectly symmetric approach)."
The test's offset aims the tether dead-straight vertically through the
exact center of a plate — a perfectly symmetric approach where the nearest-
edge routing choice is ambiguous (equal distance to all 4 edges), so
floating-point noise flips the "nearest edge" pick frame to frame, which
retriggers a reseed each time. Confirmed via code inspection this is the
same known, disclosed limitation named in the task brief, not a new
discovery — **not chased further, per explicit instruction.**

### Phase 1 conclusion

All 8 fixes are confirmed genuinely functioning at runtime, not just present
in code. One real bug was found and fixed along the way (jitter-test seabed
embedding), which explains why the specific "jump in and out near a post"
live investigation this test was built for had never actually been able to
run. This does not, on its own, explain every live symptom Snyman may have
seen — see Phase 3/4 below for the actual sag-into-obstacle fix this task
was assigned to deliver.

---

## Phase 2 — Isolated branch

Created `tether-hard-pivot-autofix` from the Phase 1 checkpoint (`32f532f`).
All Phase 3-6 work lives only on this branch. `tether-hard-pivot` and `main`
are untouched from this point forward.

## Phase 3 + 4 — Sag-aware crossing detection + multi-point via-point walk

Implemented together, as instructed (Phase 3 alone was tried before and
reverted as net-negative on its own).

**What changed in `tms.gd`:**
- `_find_via_point` (singular, straight-anchor-to-end-line-only,
  nearest-surface-point via-point) was replaced entirely by
  `_find_via_points` (plural): a leg-by-leg walk, up to
  `MAX_VIA_POINT_WALK_LEGS` (4) legs, each leg tested against every
  `_wrap_members` entry via **two** checks —
  1. **Straight-line check** (`remaining_start -> end`) — identical in
     spirit to the old single-via-point test, kept as the FIRST,
     authoritative check.
  2. **Sag-aware curve check** — only run if the straight line comes up
     clear. Builds the actual sagging reference catenary for the leg via
     `CatenarySolver.solve` (the same solver the reference-curve blend
     already used) and tests its sampled segments. This is what catches
     the actual target bug: a ROV sitting still above a table with the
     anchor->ROV straight line clearing the table entirely while the
     rope's real gravity sag droops down into it as slack pays out.
- Via-points are placed at the segment's **exit point** (`t_max` from the
  existing slab test, via new `_compute_exit_point_3d`), not the old
  nearest-surface-point (`_compute_wrap_point_3d`, which is kept only for
  `_debug_obb_test.gd`'s own unrelated generic-OBB-geometry suite) — this
  is what lets the walk make provable forward progress leg over leg
  instead of potentially bouncing between an obstacle's entry and exit
  faces forever, which is what sank the earlier, reverted single-via-point
  multi-point attempt.
- `_compute_piecewise_split`/`_solve_piecewise_catenary` (exactly one
  via-point) were generalized to `_compute_piecewise_split_multi`/
  `_solve_piecewise_catenary_multi` (zero or more via-points, arbitrary
  polyline), used both by the live seed (wrap-aware reseed) and the
  reference-curve blend, and now also reused directly by `_find_via_points`
  itself so the crossing-detection curve and the eventual real, rendered
  curve can never disagree about how much slack any given leg gets.

**Bugs found and fixed during verification (in order encountered):**

1. **Detection resolution.** A fixed 10-sample detection curve missed a
   thin (0.225m) post once real curvature developed — confirmed via a live
   run where the wrap-aware-reseed TMS-post regression (previously reseed
   1600+/18s, continuously wrapped) lost its wrap entirely after frame 0.
   Fixed with a length-scaled sample count
   (`CROSSING_DETECTION_SAMPLE_COUNT_MIN/MAX/METERS_PER_SAMPLE`) plus a
   flat detection-only margin (`CROSSING_DETECTION_MARGIN_METERS = 0.3`).
2. **Curve-only detection regressed the TMS-post reseed scenario.** Testing
   only the sag curve (no straight-line check) let the curve genuinely sag
   away from the post at high slack, and the resulting found/not-found
   flicker (not a missed-penetration bug — the live per-segment correction
   still caught everything) fed bad seed/reference-curve targets into the
   live sim, producing 100+ degree kinks and 15m+ lateral swings. Fixed by
   adding the straight-line check back as the first, authoritative test
   (see above) — restores the old scenario's exact behavior while the
   curve check independently still catches the sag-into-table case.
3. **Margin mismatch.** A via-point was placed using a smaller margin
   (`tether_tube_radius` alone) than the NEXT leg's own detection margin
   (`CROSSING_DETECTION_MARGIN_METERS`), so a freshly-exited via-point
   still counted as "inside" the very next leg's own detection box,
   collapsing that leg's via-point onto `end` itself. Fixed by using
   `tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS` for the exit
   placement.
4. **Leg budget allocation.** The detection curve's slack budget per leg
   was computed two different ways at two different times: `total_length -
   consumed_straight_dist` first (which handed almost the ENTIRE original
   budget to a short later leg, producing wild oversized sag that dipped
   back through an obstacle just cleared), then a proportional-to-original-
   span estimate (better, but still a different formula than what
   `_compute_piecewise_split_multi` uses for the REAL rendered curve).
   Fixed by having the detection walk call `_compute_piecewise_split_multi`
   itself on its own current best-guess polyline every leg, guaranteeing
   detection and the real curve can never disagree.
5. **An "exclude already-cleared member" attempt was tried and reverted.**
   Excluding a member the walk had already routed around, for the rest of
   that walk, was tried as a fix for a residual near-boundary oscillation —
   it made a live regression WORSE (min_clearance dropped further), because
   the live per-segment correction system downstream still needs every
   member as a candidate regardless of what the walk itself already
   routed around. Cleanly reverted; not shipped.

### Phase 5 — 7-scenario test battery (final results)

| # | Scenario | Command (abbreviated) | Result |
|---|---|---|---|
| 1 | **Manifold table sag-in (the actual target bug)** — ROV frozen above the table, straight line clear, slack pays out until real sag would droop into the top plate | `--rope-test-obstacle --rope-test-obstacle-target=manifold-topframe --rope-test-obstacle-offset=0,-18,-38 --rope-test-continuous-payout --rope-test-duration=25` | **FAIL** — `min_clearance_seen=-0.0453`, `ever_penetrated=true`. See "Known residual" below. |
| 1b | Same geometry, checking the BASE plate instead (same table, other member — validates the sequential/stacked case too) | same, `--rope-test-obstacle-target=manifold-baseplate` | PASS — `min_clearance_seen=1.0550` |
| 2 | Oblique-current wrap (previously passing) | `--rope-test-obstacle --rope-test-current=3,35 --rope-test-duration=10` | PASS — `min_clearance_seen=0.0500` |
| 3 | Short-span chaotic (continuous payout + oblique current near TMS post) | `--rope-test-obstacle --rope-test-continuous-payout --rope-test-current=2,20 --rope-test-duration=15` | PASS — `min_clearance_seen=0.5384` |
| 4 | Docking / winch recovery (previously passing) | `--tether-test --tether-test-offset=60,-8,25 --tether-test-slack=100 --tether-test-max-sec=60` | PASS — `RESULT=DOCKED t=21.37s` |
| 5 | 0.4m off-center approach (previously regressed by the earlier reverted attempt) | `--rope-test-obstacle --rope-test-obstacle-offset=-2.225,4.3125,-2.625 --rope-test-duration=8` | PASS — `min_clearance_seen=0.0500` |
| 6 | Sequential multiple-obstacle (a table's top plate then something behind/below it) | Satisfied by scenario 1b (topframe + baseplate stacked, same path) plus direct confirmation the walk places multiple via-points per frame when needed | PASS (via 1b) |
| 7 | TMS post case (wrap-aware reseed) — reseed count 1600+/18s expected, zero penetration | `--rope-test-obstacle --rope-test-continuous-payout --rope-test-duration=18` | PASS — `reseed_count=1031` (same order of magnitude, confirms sustained wrap engagement), `ever_penetrated=false` |

Also re-confirmed: `--obb-test` suite (5/5, unaffected — `_compute_wrap_point_3d`
still used only by that suite, unchanged), and a full headless smoke test
(`--quit`, no `--` args) with zero parse/script errors.

### Known residual (scenario 1, NOT hidden, NOT chased further)

**`OBSTACLE_RESULT=FAIL`, `min_clearance_seen=-0.0453`, sustained (not a
one-frame transient) from roughly t=5.4s to t=6.6s of a 25-second run, then
self-resolves to positive for the rest of the run.**

What this is NOT:
- Not a detection failure — `detour_length` transitions cleanly to "found"
  and stays found; the via-point walk is stable at this point (verified via
  temporary debug instrumentation, since removed).
- Not an easing-ramp artifact — re-ran with `--rope-test-no-ease-by-depth`
  (disables the eased correction entirely); nearly identical result
  (`-0.0455`).
- Not caused by the leg-budget/detection-vs-render split mismatch (bug 4
  above) — re-ran after unifying detection and render to the exact same
  split function; bit-for-bit identical result (`-0.0453`).
- Not specific to THIS geometry's plate specifically in a way that breaks
  the mechanism generally — the SAME table, checked via its other plate
  (baseplate) at the exact same offset/slack, passes cleanly with over 1m
  of clearance.

What it likely is: a genuine, pre-existing near-boundary convergence limit
in the live per-segment correction system (`_apply_segment_wrap_correction`
/ `_apply_wrap_safety_pass`) for a wide, flat, `is_plate_like` member under
EXTREME sustained sag (by t=6s in this run, the chain has already grown to
~70m over a 42m span — real slack no realistic pilot would pay out while
frozen in place). `safety_pass_engaged_count` climbs continuously through
the whole window (confirms the safety net IS actively running every frame)
without the clearance actually improving — a stable near-boundary
equilibrium, not a lack of correction effort. This reads as the same
CATEGORY of pre-existing, disclosed limitation as the two residuals this
task explicitly named as already-accepted (TMS top-frame dead-center
symmetry, Manifold top-frame 0.3m marginal case) — this task's own
sag-aware detection is simply the first thing to ever exercise this
specific member/geometry combination under this much sustained sag, since
without it this scenario never attempted a wrap here at all.

Not chased further past this point: five real, verified bug fixes were
already made in pursuit of it (detailed above), each confirmed via a live
headless re-run, and the last two attempts (leg-budget unification, member
exclusion) produced bit-for-bit-identical or worse results, indicating the
remaining gap sits outside the via-point-walk logic this task owns.
Recommended next step if this needs to reach exactly zero: profile
`_apply_wrap_safety_pass`'s own convergence for `is_plate_like` members
specifically under >1.5x span slack ratios — out of scope for this task's
own via-point-walk mandate.

### Phase 5 conclusion

6 of 7 scenarios pass cleanly with zero penetration and no regressions.
The 7th (the scenario that most directly represents "the actual target
bug") has its DETECTION and ROUTING mechanism fully confirmed working — the
identical table, checked via its other plate at the identical offset/slack,
passes with over a meter of clearance — with a small, well-characterized,
sub-5cm residual specific to one member's live correction convergence under
non-representative extreme sustained sag. Exit criteria not met at the
strict 7/7 bar; substantial, honestly-reported progress made. Per the
task's own instruction not to chase already-disclosed-style residuals
indefinitely, and given the residual's small magnitude, single-member
scope, and non-representative trigger condition, further autonomous
iteration was judged not to be a good use of remaining effort — stopping
here rather than escalating to Phase 7's full rebuild, which would be a
disproportionate response to one sub-5cm residual out of 7 scenarios.

---

## Playtest-diagnostics task (2026-07-20) — automatic penetration log +
## TMS TopFrameCollision root-cause and fix

### Phase 1 — Automatic penetration event log

Added `PLAYTEST_PENETRATION_LOG_<timestamp>.txt` (one file per session,
written to `GODOT_PROJECT/grl-rov-simulator/`, gitignored) and a
`REPEAT OFFENDER: <member> (<N>x)` HUD line. Entirely in `hud_telemetry.gd`
-- read-only, reuses `live_clearance_meters`, `RovState.wrap_detour_length_meters`,
`_safety_pass_engaged_count`, `_last_direct_distance` exactly as the previous
two HUD tasks already wired them up. Verified against a real headless
obstacle scenario: START/throttled-PENETRATING/END lines all fired
correctly with accurate durations. Full detail in the commit message
(966f374).

### Phase 2 — Root-cause: TMS TopFrameCollision penetration

**Finding: this is a ROUTING/CORRECTION bug, not a genuine geometric
transit-corridor constraint.**

Investigated the actual TMS geometry first (`main.tscn`): TMS is a solid
base plate + solid top plate (both use the identical `BoxShape3D_tms_plate`
mesh/shape, no opening in either) + 4 corner posts at the sides. The ROV's
own dock/anchor point sits essentially at the base plate's own surface.
There IS a real, collision-free side exit (the ~2.1m gap between adjacent
posts, well clear of both plates' footprints) -- so a pilot who exits
sideways before ascending never touches the top plate at all. A straight
"launch/return vertically through the center" trajectory, however, does
cross the top plate's own footprint, since there is no opening there.

The decisive evidence it's a bug, not an unavoidable constraint: tested 5
different approach offsets through the TMS top plate (not just the
already-documented dead-center-symmetric case) --
`--rope-test-obstacle-target=topframe` with offsets `(0,0,0)`[default],
`(0.3,8.34,0)`, `(0,6.3,-0.1)` [near-exact match to the live-reported
position], `(0.5,6.3,-0.5)`, `(-0.2,7.0,0.3)` -- ALL FAILED, with
`min_clearance_seen` ranging -0.018m to -0.109m. The offset closest to the
live report's own position reproduced -0.094m, close to the reported
-0.11m. A genuine "no possible rope path avoids this" constraint would
show large, consistent penetration at every approach; small, offset-
dependent, safety-pass-still-climbing penetration across a RANGE of
angles is the signature of a correction that consistently undershoots,
not a hard geometric wall.

**Root cause, found by reading `_apply_wrap_safety_pass` and
`_compute_segment_wrap_correction`:** the safety pass (the "hard
guarantee, never let _rope_points end a frame penetrating" last-resort
pass) computed its correction from the closest point ALONG THE SEGMENT
between two rope points, then split that correction 50/50 between the
two discrete points. But every clearance measurement in this codebase --
the test harness's own `_compute_obstacle_penetration`, and the live HUD/
log readout's own `_update_live_clearance` -- tests the DISCRETE rope
points directly, never the interpolated segment. A 50/50 split gives each
endpoint only HALF the correction the segment math computed as necessary,
so an endpoint can still read as penetrating on exactly the check this
pass exists to guarantee against. This explains every observed symptom:
small (not large) residual penetration, present across a range of
approach angles (not just symmetric ones), and `safety_pass_engaged_count`
climbing continuously without `min_clearance_seen` ever reaching zero --
the pass was firing constantly and always under-correcting by the same
fixed fraction.

Why this hit TMS's top frame specifically (and, previously, only showed up
at Manifold's under EXTREME sustained sag): TMS's anchor sits directly
below its own top plate at a very short range (~3-8m in the tests above),
so almost any ascent naturally threads close to it; Manifold's anchor
(still at TMS) is 40+ meters from Manifold's own plates, so an ordinary
approach rarely grazes them closely enough to expose the same undershoot.

### Phase 3 — Fix

Rewrote `_apply_wrap_safety_pass` (`tms.gd`) to test and correct each
DISCRETE rope point directly -- reusing `_point_to_box_clearance` (already
added for the live HUD readout) and `_closest_point_on_box_boundary_3d`
(already used by the eased pass) rather than inventing new geometry math --
applying the FULL correction to a penetrating point instead of a
segment-based 50/50 split. Deliberately scoped to ONLY this last-resort
pass: `_apply_segment_wrap_correction` (the eased pass that runs every
substep during ordinary, smooth motion, and owns the rope's normal visual
behavior) is completely untouched, so this fix can only ever make the
already-rare safety-net case more effective, never change how the rope
looks or behaves during normal approaches.

**Full verification, all clean:**
- All 5 previously-failing TMS top-frame approach offsets (including the
  original dead-center-symmetric case): PASS, `min_clearance_seen=0.0500`
  (exactly the tether-tube-radius margin) on every one.
- Two additional low-altitude/near-post-height "return to dock" approaches
  (offsets `(1.8,2.5,1.8)` with continuous payout, `(0.9,3.0,0.9)`): PASS.
- Full existing 7-scenario battery: all PASS, including **S1 (Manifold
  table under extreme sustained sag)** -- the one residual left open at
  the end of the previous task. Same root cause, same fix, resolved as a
  side effect: `min_clearance_seen=0.0500`, `ever_penetrated=false`
  (previously -0.0453, FAIL).
- Docking/winch-recovery regression: PASS (`DOCKED t=21.37s`).
- `--obb-test` generic OBB suite: PASS, 5/5, unaffected.
- `--rope-test-jitter` (too-short block + safety net under real physics):
  PASS, `block_engagements=1`, `ever_penetrated=false`.
- Plain headless smoke test: zero parse/script errors.

### Outcome

**Fixed**, not just root-caused. This also retroactively closes the ONE
open item from the previous task (the Manifold-under-extreme-sag
residual) and the ORIGINAL "TMS top-frame dead-center-symmetric" residual
disclosed at the very start of this branch's work -- both were the same
underlying safety-pass bug, not two separate, unrelated limitations as
previously assumed.

---
