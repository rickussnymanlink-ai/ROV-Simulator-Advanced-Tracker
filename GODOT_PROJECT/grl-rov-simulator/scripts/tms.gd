extends StaticBody3D
## Tether Management System (TMS): a fixed cage the ROV docks inside at
## scene start. Placeholder box/cylinder geometry only -- built from
## the same BoxMesh_structure_plate/BoxMesh_structure_post primitives
## ManifoldStructure already uses, refined once reference photos/
## drawings are available.
##
## Two SCRIPT jobs only: publish this fixture's own transform into
## RovState once (RovState doesn't normally track full 3D transforms,
## but the tether system needs this anchor from both
## rov_controller.gd's taut-constraint math and this script's own line
## draw below -- see RovState.tms_anchor_transform), and redraw the
## visual tether line to the ROV's live position every frame via
## _update_tether_visual(). All the actual tether-length/docking
## behavior lives in rov_controller.gd's tether system instead -- it
## needs direct RigidBody3D access this script has no reason to have.
##
## extends StaticBody3D (changed from Node3D 2026-07-13) purely to give
## the cage real per-member collision -- matches every other
## structure's own StaticBody3D-root pattern. global_transform, used
## for RovState.tms_anchor_transform above, is unaffected by this
## change (StaticBody3D is still a Node3D underneath). TopFrame and all
## 4 posts collide via plain CollisionShape3D children, no script
## involvement.
##
## BasePlatformCollision is the one exception, and DOES need a third
## script job (_update_base_platform_collision(), called from
## _process()): rov_controller.gd's _dock()/_undock() snap the ROV's
## own position exactly onto this node's origin, which sits inside
## BasePlatform's own volume (the plate spans local Y 0 to 0.225, dead
## center under where the ROV rests while docked). A permanently-on
## collider there would leave the ROV overlapping solid geometry the
## instant it unfreezes on undock, which Godot's physics would then
## need to violently resolve -- so BasePlatformCollision starts
## disabled and only re-enables once the ROV has actually flown clear
## of it (see BASE_PLATFORM_CLEAR_RADIUS_METERS below), rather than
## being permanently pass-through.

## Absolute catenary reference curve (added 2026-07-18, see
## REFERENCE_BLEND_STRENGTH's own comment and _simulate_rope's
## reference_curve local for how this gets used). Explicit preload rather
## than relying on CatenarySolver's class_name global registration --
## see _debug_catenary_test.gd's own comment for why (a fresh headless
## run doesn't reliably populate the global script class cache).
const CatenarySolver = preload("res://scripts/catenary_solver.gd")

@export var rov_path: NodePath
@export var tether_line_path: NodePath
## LEG_TRACE_TRACKER_SPEC.md Stage 14 -- the one new tms.gd -> HUD
## reference this whole tracker has ever needed (every prior stage's
## own cross-script reads went the other direction, HUD -> tms.gd; see
## Stage 14's own spec section for why this direction was justified
## here specifically). Points at the Control node hud_telemetry.gd's
## script actually sits on, same sibling-relative-path convention
## rov_path above already uses.
@export var hud_path: NodePath
## Excluded from the tether-structure collision query below (see
## _apply_structure_collision) -- the tether sagging into the seabed
## is a separate, unaddressed terrain-collision question, out of scope
## for this pass, which is deliberately scoped to structure geometry
## only.
@export var seabed_path: NodePath

## ISOLATED-BRANCH FEATURE (tether-structure-collision, not yet merged
## to main): gates _apply_structure_collision() entirely. Flip to
## false to fully restore pre-collision rope behavior with zero other
## code changes -- the whole point of this export, for fast A/B
## comparison during testing rather than needing a git revert. See
## _apply_structure_collision's own comment for what the pass does and
## the specific instability risk (adversarial interaction with the
## geometry-blind catenary reference blend) it was scoped to guard
## against; this toggle is the mitigation for that risk during
## evaluation, not a permanent feature flag.
@export var tether_structure_collision_enabled: bool = true

## Tube rendering is temporarily disabled (see _update_tether_visual --
## reverted to a plain PRIMITIVE_LINE_STRIP through _rope_points while
## a "huge, rigid, oversized, zero-sag" rendering bug in the tube path
## gets tracked down) but these stay as live Inspector tunables rather
## than consts so re-enabling and tuning it doesn't need a new code
## change/redeploy each time. tether_tube_radius previously defaulted
## to 0.15m (30cm diameter) and was reported as looking roughly 50%
## too large -- 0.05m is a new, smaller starting guess, still
## unverified visually.
@export var tether_tube_radius: float = 0.05
## Hexagon-plus-a-bit cross-section -- reads as round at any normal
## camera distance and keeps per-frame vertex count trivial (17
## segments * 8 sides * 6 verts = 816 for the whole cable, generated
## fresh every frame with no index buffer).
@export var tether_tube_sides: int = 8
## Unshaded, bright, saturated by default -- depth_lighting_controller.gd
## darkens ambient/fog with depth, which would otherwise dim an
## ordinary lit material's default gray to near-invisible at any real
## depth. Exported so the pilot can retune it live without a code
## change, same reasoning as the tube properties above.
@export var tether_color: Color = Color(1.0, 0.85, 0.2, 1.0)
## Was a const (0.1) -- promoted to a live Inspector/runtime tunable so
## the Speed Controls panel's SAG AMOUNT slider (speed_control_panel.gd)
## can drive it directly via reflection (the same _wire_slider-style
## pattern current_strength/current_direction_degrees already use, just
## targeting this node instead of the ROV), letting the pilot sweep sag
## live while flying instead of guessing at numbers through code
## round-trips.
##
## REPURPOSED (see _simulate_rope()'s gravity_multiplier local): this
## USED to be the fraction-of-span term feeding a hard, span-only
## target_sag position clamp that capped visible depth regardless of
## how much tether was actually paid out -- confirmed via DebugRopeTest
## to plateau chain_length/sag completely once paid-out slack exceeded
## a small, span-derived ceiling (e.g. bit-for-bit identical sag whether
## a 15m-span tether had 5m or 150m of slack paid out). Real weight is
## now what determines depth (see ROPE_GRAVITY_ACCEL, integrated into
## the chain's own Verlet step every physics frame, same continuous-
## force pattern as rov_controller.gd's _apply_negative_buoyancy(), not
## a per-frame snap toward this slider's value). This slider is now a
## MULTIPLIER on that weight (normalized around its own default, 0.1,
## via ROPE_SAG_FRACTION_BASELINE) -- it changes how heavy the cable
## FEELS, not how deep it's allowed to hang, so paying out more slack at
## a fixed SAG AMOUNT now visibly deepens the belly instead of hitting a
## cap.
@export var rope_sag_fraction_of_span: float = 0.1

## Below this, anchor and ROV are close enough that direction is
## meaningless to compute -- hide the line rather than draw a
## degenerate sliver (this is also exactly the docked state).
const MIN_VISIBLE_LENGTH: float = 0.05

## Chain points between anchor and ROV -- originally 18 (within the
## suggested 15-20 range: enough to read as a smooth drape, cheap enough
## to Verlet-integrate and constraint-solve every frame on the project's
## Mobile renderer target). Raised to 27 (+50%, 2026-07-19) after a
## diagnostic point-count sweep (18/27/36) against the two headline kink
## scenarios found the ratio~1x case's max kink angle shrinks
## meaningfully with resolution (39.2 -> 30.8 -> 23.5deg) while cost
## stayed unmeasurable at every count tested (this chain is far too
## small for point count to register against fixed engine overhead) --
## 27 was chosen as capturing most of that benefit plus a real
## improvement to the current-parallel case's kinks_over_20deg count and
## chain_length accuracy, without chasing 36+ for a case whose residual
## kink that sweep also found is NOT resolution-driven (a genuine sharp
## turn in that scenario's own catenary shape, not a discretization
## artifact -- see that sweep's own report for the full breakdown).
const ROPE_POINT_COUNT: int = 27
## LEG_TRACE_TRACKER_SPEC.md Stage 25 -- minimum turn angle before a
## rope vertex is considered to HAVE a turn direction at all, for
## rope_inflection_count. Below this the incoming/outgoing segments are
## collinear to within floating-point noise and their cross product
## points in a random direction -- see _leg_trace_rope_span_metrics for
## the inverted-count bug this guards against. Diagnostic-only: nothing
## in the routing, correction or rendering path reads this.
const ROPE_INFLECTION_MIN_TURN_DEG: float = 1.0
## Bisection iteration count for _solve_seed_sag_for_length (tether-hard-
## pivot, 2026-07-22, free-hang seed arc-length accuracy fix -- see that
## function's own comment and the seed block's "BUG FOUND AND FIXED"
## comment for the full story). Each iteration halves the search
## interval, which starts at the isoceles-triangle sag (up to hundreds of
## meters for the longest realistic tethers, e.g. near TETHER_MAX_METERS)
## -- 30 halvings shrinks even a 1000m starting interval to under 1e-6m,
## comfortably past any meaningful float precision, confirmed via a
## from-scratch Python model converging to sub-micrometer error at every
## span/slack combination tried. Cheap regardless (each iteration is one
## ROPE_POINT_COUNT-point polyline-length sample, and this only runs once
## per free-hang reseed event, not per frame or per constraint iteration).
const SEED_SAG_BISECTION_ITERATIONS: int = 30
## Timestep subdivision (Macklin et al., "Small Steps in Physics
## Simulation"): the per-frame update now runs ROPE_SUBSTEP_COUNT
## independent Verlet-predict-then-constrain passes, each using
## delta/ROPE_SUBSTEP_COUNT instead of the whole frame's delta,
## rather than one big prediction for the whole frame followed by
## many correction passes fighting the SAME large predicted error --
## see the substep loop in _simulate_rope for the full mechanics
## (including how ROPE_VELOCITY_DAMPING is re-derived per substep so
## changing this count doesn't silently change how much the chain
## damps per frame).
##
## Swept empirically (2026-07-14) via DebugRopeTest, crossed with
## ROPE_SUBSTEP_CONSTRAINT_ITERATIONS at 4/8/16/32 substeps x 1/2
## iterations, against both frozen-endpoint holds (zero/moderate/
## oblique current, ratios from ~1x to ~7x) and genuinely dynamic
## forcing (--rope-test-continuous-payout, --rope-test-current-flip-interval,
## where the target is still changing every frame instead of the chain
## just relaxing toward one fixed shape). Two honest findings, neither
## of which matched the paper's own headline claim cleanly:
##
## 1) The paper's central result -- for a FIXED total iteration
## budget, many substeps at 1 iteration each beats few substeps at
## many iterations, because iterations only reduce Gauss-Seidel
## RESIDUAL while substeps reduce the prediction error itself -- did
## NOT reproduce here. Directly isolated via 1x16 vs 16x1 and 1x32 vs
## 32x1 (same total pass count, only one side doing genuine timestep
## subdivision): max_jitter_seen came back statistically
## indistinguishable both times (20.62 vs 20.59; 13.64 vs 13.63, on
## the 15m/105m 7x-ratio case) -- what actually drove jitter down was
## the TOTAL pass count (substeps * iterations), not how that budget
## was split. Most likely explanation: this chain is a soft, heavily-
## damped cosmetic drape with an already-small clamped per-frame delta
## (ROPE_MAX_DELTA = 0.05s), not the stiffer, larger-delta systems the
## paper's own benchmark targets, so the O(delta^2) prediction error
## substepping specifically attacks was already small relative to
## Gauss-Seidel's own convergence rate here.
##
## 2) Raising the total pass count DOES help, substantially and
## consistently, across every scenario tested except the oblique-
## current collapse (see _simulate_rope's needs_reset -- that case's
## own chaotic dynamics, already root-caused as a constraint-math
## issue, not an integration-accuracy one, showed no reliable
## improvement from more passes and still needed the divergence-
## reseed safety net every run). At the frozen-endpoint 15m/105m 7x
## case, max_jitter_seen fell from 27.2 (original 6-pass budget) to
## 20.6 (16 passes) to 13.6 (32 passes); continuous-payout and
## current-flip scenarios showed the same pattern (roughly 24.4 -> 22.0
## and 18.1 -> 18.0 respectively going from 6 to 16 passes). Cost was
## unmeasurable even at 32 passes (`user` CPU time stayed in the
## 70-95ms range for a 60-simulated-second run regardless of budget --
## this project's 18-point chain is simply too small for pass count to
## register against fixed engine overhead), so the limiting factor
## here was diminishing returns, not measured cost.
##
## Chose 8 substeps x 2 iterations (16 total passes, ~2.7x the
## original ROPE_CONSTRAINT_ITERATIONS=6) as a middle ground: captures
## most of the available jitter reduction (16 passes got most of the
## way from 6 to 32 passes' own improvement) while keeping genuine
## multi-substep subdivision rather than dumping the whole budget into
## iterations -- finding (1) above is specific to the scenarios this
## pass could actually test headlessly, and real substep subdivision
## is the theoretically safer choice for conditions not covered here
## (e.g. a real, larger, not-yet-clamped frame delta from a hitch).
const ROPE_SUBSTEP_COUNT: int = 8
## Constraint iterations run per SUBSTEP, not per frame -- see
## ROPE_SUBSTEP_COUNT's own comment for the empirical sweep this and
## that constant were chosen from together.
const ROPE_SUBSTEP_CONSTRAINT_ITERATIONS: int = 2
## Position-Based Dynamics bending constraint (Muller et al.) --
## replaces the old magnitude-gated Laplacian smoothing pass (see git
## history for ROPE_SMOOTHING_FACTOR/ROPE_KINK_TRIGGER_FRACTION, the
## two consts this superseded). That pass judged displacement SIZE,
## which doesn't generalize across slack-to-span ratios (a fixed
## trigger fraction that killed short-span kinks also ate long-span
## sag, and vice versa -- see the removed consts' own history for the
## specific numbers). This instead judges the actual bend ANGLE at
## each interior point (e1.angle_to(e2) between the two segments either
## side of it): a smooth catenary has small per-segment angles at ANY
## UNIFORM scale, while a fold/zigzag has a large angle at one vertex
## regardless of scale, so this generalizes across span length far
## better than the old magnitude gate did -- confirmed via DebugRopeTest
## across 25/100/250m spans at the default SAG AMOUNT (0.1): zero kinks
## over 20 degrees anywhere, chain shape close to the old pass's own
## baseline (see BEND_STIFFNESS's own comment for the specific numbers).
## Applied every constraint iteration, same as the pass it replaced,
## including at the two points adjacent to the pinned endpoints
## (previously the weakest point of the old smoothing pass, since only
## THAT point's deviation had to cross the flat trigger for the old
## code to act on it, and the endpoint fold-back guard below exists
## specifically because it sometimes didn't in time).
##
## HONEST LIMITATION (found during this pass's own verification, not
## inherited from the old code): angle alone is NOT scale-invariant
## across different SAG-TO-SPAN RATIOS the way it is across different
## SPAN lengths at a fixed ratio -- a legitimately smooth curve at a
## deep sag-to-span ratio (SAG AMOUNT >= ~0.25 on a 100m span, or the
## pre-existing short-span/high-relative-slack corner case below) has
## genuinely larger natural per-vertex angles than a shallow one, so
## the SAME correction that leaves shallow curves untouched isn't
## automatically strong enough to tell a deep-but-smooth curve apart
## from an actual zigzag at that same depth. See BEND_STIFFNESS.
##
## WIDENED by the 2026-07-10 gravity/sag-clamp investigation (see the
## removed ROPE_SAG_FLOOR_METERS/friends comment above): now that real
## paid-out slack is never capped away, a pilot paying out well beyond
## the direct span (a Position Hold 10-20m from the TMS with 100m+ paid
## out is the explicit case this fix targets) routinely reaches
## slack-to-span ratios far past anything this constraint was
## originally tuned against. Confirmed via DebugRopeTest point-position
## dumps at ratios from ~2x up to ~30x (matching DebugLiveReproTest's
## own real-pilot-input repro, which saw max_kink_angle_deg readings up
## to 174) that the resulting shape is a genuine, COHERENT, SETTLED
## (zero point-jitter) large hairpin/loop -- Y and X/Z trace smoothly
## and monotonically point-to-point with no erratic jumps between
## neighbors -- not a tangle or divergence. The high kink-angle reading
## itself is CORRECT and expected: a real rope with many times its span
## in excess length genuinely does fold back sharply on itself, and
## DebugRopeTest's kink metric (calibrated to catch unwanted zigzag in
## what should be a gently-curving cable) has no way to tell that apart
## from a bad fold by angle alone.
##
## ESCALATED (2026-07-11, ROV-end-kink investigation) from a disclosed
## quality gap into a confirmed, more severe bug: what was measured as
## "chain_length settles 20-35% short of target" at gravity-only/
## cardinal-current extreme ratios turned out to have a much worse
## cousin at OBLIQUE current directions (current with BOTH an
## along-span and a cross-span component at once, e.g. 45/132 degrees
## relative to the span, as opposed to a pure 0/90/180) -- confirmed via
## DebugRopeTest: a 20m span/97.2m slack tether under current=5.0 at
## direction=132 didn't just settle short, it CATASTROPHICALLY COLLAPSED
## (chain_length 108m -> 33m within the first second, max_kink_angle_deg
## pegged at 180.0, permanently) at the pass's own default strength --
## while the SAME span/slack under a cardinal-direction current stayed
## in the bounded, coherent-loop regime. Bisected via ablation
## (ROPE_AZIMUTHAL_DAMPING forced to 0 -- no change, still collapsed;
## BEND_STIFFNESS forced to 0 -- landed exactly on the true target
## length, no collapse) to confirm THIS constraint, not the azimuthal
## pass or iteration order in either of the other two passes (both
## re-checked with the same reverse-the-loop proof method used for this
## pass's own original iteration-order fix, and neither showed any
## sensitivity to direction), is what runs away.
##
## A RATIO-ONLY taper (scaling this constant's effective strength down
## purely as a function of slack/direct_distance, once that ratio passed
## where BEND_STIFFNESS was validated) was designed, implemented, and
## then DISPROVEN by further testing rather than shipped: the exact same
## ratio (~4.8, the 20m/97.2m case above) is PERFECTLY CLEAN at this
## constant's full, untapered strength under cardinal current (exact
## target length, uniform segments) and only collapses under OBLIQUE
## current -- and a zero-current sweep at the same span found FULL
## strength reaches the exact target with clean uniform segments all
## the way out to ratio ~5 (a moderately tapered value, tried at ratio
## ~1.33, actively made a previously-perfect result WORSE: full strength
## there reproduces the exact target with 3 legitimate high-angle points
## at the loop's own turn; 83% strength instead undershot to 62% of
## target with all 16 points kinked). A single ratio value that is
## simultaneously "perfectly fine at full strength" (cardinal current)
## and "must be tapered toward zero" (oblique current) makes a
## ratio-only threshold mathematically unable to fix the oblique case
## without actively regressing the cardinal one -- confirming the real
## trigger is the COMBINED gravity+current force direction relative to
## the span, not slack-to-span ratio alone. Left as a confirmed,
## precisely-characterized, but NOT YET FIXED bug rather than shipping a
## taper proven to trade one regression for another -- a direction-
## aware criterion (or a different mitigation entirely) needs live
## pilot testing to validate before landing, per this file's established
## practice of not guessing at a fix of this scope blind.
const BEND_STIFFNESS: float = 1.0
## How strongly the bending constraint above pulls each interior point
## toward its neighbor-midpoint at a full 180-degree fold (correction_
## strength = clampf(angle/PI, 0, 1) * BEND_STIFFNESS -- this is the
## value that angle/PI, itself already clamped to [0, 1], gets
## multiplied by). Tuned via DebugRopeTest against two competing
## requirements that turned out to be in genuine tension:
##
## 1) Don't visibly flatten NORMAL sag (default SAG AMOUNT 0.1) at
## 25/100/250m spans, weak/moderate/max current. At 1.0, sag comes out
## at 0.99m/2.07-2.38m/5.12m respectively against the OLD smoothing
## pass's own baseline of 0.80m/3.28m/8.22m -- close at 25m (even
## slightly deeper), a real but moderate ~35-38% reduction at 100m/250m.
## Every value tried above 1.0 (1.5/2.0/3.0/4.0) measurably worsened
## this, up to an 82% sag reduction at 4.0 -- clearly disqualifying,
## since visibly flattening normal sag was the one hard constraint this
## tuning pass was told not to cross.
##
## 2) Fully suppress the "lightning bolt" zigzag at every scenario,
## including SAG AMOUNT >= ~0.25 on longer spans and the pre-existing
## short-span (~6.4m)/high-relative-slack (~3m slack) corner case under
## a current-direction flip or a fast SAG AMOUNT drag. 1.0 does NOT
## achieve this: DebugRopeTest still shows a STABLE (non-worsening,
## jitter settles to 0) zigzag at SAG AMOUNT 0.25+ on a 100m span
## (24.9 degrees, 15 of 16 interior points over the 20-degree line),
## and a STABLE ~45-50 degree kink at the known short-span corner case
## under either stress test -- reproduced identically across 5 repeated
## runs each (deterministic, not the old code's chaotic 50/50 bistable
## fold). Getting requirement 2 fully clean needed BEND_STIFFNESS ~4.0
## (confirmed: 15-18 degrees at the short-span corner case, 0 kinks
## over 20deg) -- but 4.0 fails requirement 1 badly (82% sag reduction
## at 100m/250m default SAG AMOUNT), and going further, BEND_STIFFNESS
## 6.0-8.0, doesn't help either: instead of converging, the correction
## itself overshoots past the neighbor midpoint every iteration and
## DIVERGES at the short-span corner case (chain_length ballooning to
## 3x the target, max_kink_angle_deg pegged at 179.9 -- a full fold,
## just now caused by this constraint's own instability instead of by
## the zigzag it's supposed to prevent).
##
## Chose 1.0: satisfies the explicit "don't flatten normal sag"
## requirement with the least sag reduction of any value that also
## meaningfully improves (though does not fully eliminate) the
## known-hard corner case's WORST failure mode -- the old code's
## chaotic 50% chance of a catastrophic 150-180 degree permanent fold
## -- into a bounded, deterministic ~45-50 degree kink every single
## run. The residual zigzag at SAG AMOUNT >= 0.25 and the short-span
## corner case's still-elevated kink angle are real, disclosed
## limitations of this value, not silently accepted -- consistent with
## ROPE_AZIMUTHAL_DAMPING and the removed ROPE_KINK_TRIGGER_FRACTION's
## own history of leaving this exact short-span/high-slack corner case
## as a known, follow-up-needed edge case rather than chasing it
## further without live pilot testing available to catch a bad
## tuning choice in the one direction (higher BEND_STIFFNESS) that's
## confirmed to also actively break normal sag and, past a point,
## the solver's own stability.
## XPBD compliance (Muller et al., "XPBD: Position-Based Simulation of
## Compliant Constraints") for the bending constraint above -- 0.0
## reproduces the pre-XPBD hard correction EXACTLY (see the derivation
## in _simulate_rope's bending pass), positive values relax it toward a
## genuine compliant spring instead of an unbounded per-iteration snap.
## Substep testing (see ROPE_SUBSTEP_COUNT) proved the ratio~1x and
## current-parallel-to-span kinks are CONVERGED EQUILIBRIA of the hard
## correction's own math -- identical across every substep/iteration
## budget from 1x6 to 32x1 -- so more solver passes cannot touch them;
## only changing what the correction converges TO can.
##
## alpha_tilde = BEND_COMPLIANCE / substep_delta^2 (the SUBSTEP dt, not
## the frame dt -- see _simulate_rope's substep loop), and the
## Lagrange multiplier lambda accumulates across every substep*
## iteration within one frame, reset to 0 at the start of the next
## frame (a fresh local array each _simulate_rope() call already does
## this for free) -- both exactly per the paper's own algorithm.
##
## C and grad_C here are NOT a literal analytic derivative of the bend
## angle (that would also need to differentiate correction_strength's
## own angle-dependence, which this treats as fixed for the duration
## of one iteration, same Gauss-Seidel-style "use the current value"
## shortcut the rest of this solver already takes throughout). Instead
## C := correction_strength * |d|^2 and grad_C := -d (d = mid -
## p_curr, the SAME direction the pre-XPBD hard pass already pulled
## along) were chosen SPECIFICALLY so that at BEND_COMPLIANCE = 0
## (alpha_tilde = 0) the XPBD update algebraically collapses to exactly
## `d * correction_strength` -- bit-for-bit the old, already-validated
## hard behavior -- while BEND_COMPLIANCE > 0 shrinks the correction by
## a factor of d_len_sq / (d_len_sq + alpha_tilde) on top of whatever
## the accumulated lambda still owes, a real compliant spring rather
## than a differently-shaped hard clamp.
##
## Left at 0.0 (no-op) after an empirical sweep (2026-07-14, DebugRopeTest
## --rope-test-dump-points) of 1e-6/1e-5/1e-4 found the OPPOSITE of the
## hoped-for effect on both target kinks (ratio~1x and current-parallel-
## to-span): raw kink-angle numbers got WORSE with more compliance (e.g.
## ratio~1.9 case: 36.3deg at 0.0 -> 74-76deg at 1e-6/1e-5), and point
## dumps confirmed this wasn't a false alarm from a benign smooth-loop
## turnaround -- the chain's X-coordinate trajectory genuinely reverses
## direction every segment at 1e-6+ (a real "lightning bolt" zigzag),
## where the hard (0.0) chain's X-coordinate was monotonic the whole way
## down. Root cause, in hindsight: relaxing THIS bend correction doesn't
## let the chain relax toward a smoother energy minimum, because there
## isn't one to relax toward -- the distance constraints alone have no
## opinion on angle at all (a zigzag satisfies segment length exactly as
## well as a smooth curve), so weakening the ONE constraint type that
## fights the zigzag just hands more relative influence back to the
## constraint that's indifferent to it. Compliance DID fix a real,
## separate, previously-disclosed bug as a side effect -- chain_length
## reaching its true target almost exactly instead of settling 15-45%
## short (see BEND_STIFFNESS's own comment) -- but that gain isn't worth
## reintroducing the zigzag this constraint exists to prevent. Oblique-
## current collapse, docking, and the standard matrix were all
## unaffected either way (as expected -- compliance was never expected
## to touch those). The corner case regressed at 1e-4 specifically (0
## kinks over 20deg at 0.0/1e-6 -> 2 at 1e-4), consistent with the same
## story. Left at 0.0 rather than shipping a value that trades one
## defect for a worse version of the defect it was meant to fix --
## the XPBD machinery below is real and correct at this compliance
## (bit-for-bit equivalent to the pre-XPBD hard pass, re-verified), so a
## future attempt can reuse it with a different C/grad_C formulation
## without redoing this plumbing, but simply weakening this SAME
## correction is the wrong lever for the ratio~1x/current-parallel kinks.
const BEND_COMPLIANCE: float = 0.0

## Rollback toggle (tether-hard-pivot, 2026-07-26) for the "reference-
## curve-driven bend target" fix -- see _simulate_rope's bending pass
## for the actual change. Redefines the bending constraint's target from
## flat-0 (perfectly straight) to the reference curve's OWN local bend at
## each point, aimed at the oblique-current ratio~4.8 collapse this
## file's own BEND_STIFFNESS comment (above) leaves as a confirmed,
## disclosed, NOT-yet-fixed bug -- and, separately, at whether it helps
## or hurts the short-span (6.4m)/high-slack (~3m) corner case the same
## comment also names. Defaulted to FALSE (old flat-0 behavior,
## unchanged) because this landed with catenary_solver.gd's own
## non-degeneracy verified independently (Python re-implementation, no
## live Godot run -- see this task's own report) but WITHOUT the 8-run
## A/B this file's established practice requires before trusting a
## change to this constraint (the headless test harness was hung/broken
## the entire session this was written, see that same report) -- do not
## flip this to true in a real build without running that A/B (or
## Snyman's own live test) first, per the standing "don't guess at a fix
## of this scope blind" practice already established for this exact
## constant pairing above.
##
## @export, not const (tether-hard-pivot, A/B-validation task) -- same
## "fast A/B without a git revert" reasoning segment_correction_ease_by_depth's
## own comment gives: this is a per-run debug OVERRIDE point, not a
## design knob for the scene file, so the default below (false) is what
## actually ships whenever nothing sets it -- identical compiled
## behavior to the const this replaced. DebugRopeTest's
## --rope-test-bend-target-from-reference flag (see that file) is the
## only thing that ever flips it, via `_tms.set(...)`, exactly the same
## mechanism --rope-test-no-ease-by-depth already uses for
## segment_correction_ease_by_depth.
@export var bend_target_from_reference_curve: bool = false

## Added 2026-07-18 (see _simulate_rope's reference_curve local):
## fraction each interior point is lerped toward its corresponding
## CatenarySolver reference-curve point, once per iteration, AFTER the
## existing distance+bend+azimuthal+endpoint-guard passes already run --
## an ADDITIVE final nudge, not a replacement for any of them.
## Deliberately layered on top of the UNMODIFIED flat-0 bend-angle
## target (BEND_STIFFNESS above) and BEND_COMPLIANCE=0.0, both left
## exactly as originally validated, so this isolates whether an
## ABSOLUTE positional pull toward a real catenary shape fixes the
## ratio~1x/current-parallel-to-span kinks -- independent of every
## local/relative rest-angle attempt already ruled out (see
## BEND_TARGET_WINDOW_RADIUS's git history: immediate-neighbor and
## radius-2 window versions both failed for the same proven reason, a
## period-2 zigzag being self-consistent from any local vantage no
## matter how wide the window). A real catenary, recomputed fresh each
## frame from just the two anchors/length/force -- never reading the
## rope's own current point positions -- has no such blind spot.
##
## 0.3 chosen after an empirical sweep (0.1/0.3/0.5) against the two
## headline kink scenarios -- all three read as clean (smooth, single-
## minimum, catenary-tracking shapes confirmed via point-position dumps,
## not just the kink-angle summary metric), 0.3 taken as a reasonable
## middle value rather than the sweep singling out one as strictly
## best. Validated across the full 8-scenario regression matrix with no
## regressions against documented baselines for any case.
const REFERENCE_BLEND_STRENGTH: float = 0.3
## Eased route transitions (tether-hard-pivot, 2026-07-22) -- see
## _prev_reference_curve's own comment for the full root-cause story and
## _simulate_rope's own call site for the reseed-frame exclusion this
## works alongside. Applied ONCE per frame (not per-iteration like
## REFERENCE_BLEND_STRENGTH above, which this is a companion to, not a
## duplicate of -- that one gradually pulls the LIVE rope points toward
## whatever reference_curve already is; this one gradually moves
## reference_curve's OWN target when the via-point walk hands it a
## genuinely different shape, so the live points are never chasing a
## target that itself just teleported). Reuses REFERENCE_BLEND_STRENGTH's
## own validated 0.3 value rather than introducing an independently-tuned
## number -- both are "how fast should X approach a fresh target"
## questions of the same rough visual character, and 0.3 already has an
## empirical sweep (0.1/0.3/0.5) behind it for this file's own catenary-
## tracking use case. At 0.3/frame, a fresh target is ~95% reached within
## 8-9 frames (0.7^9 =~ 0.04) -- fast enough to still read as a prompt,
## deliberate hand-off rather than a sluggish drift, slow enough to
## visibly smooth out the snap a same-frame jump previously produced.
const REFERENCE_CURVE_EASE_RATE: float = 0.3
## TRIED AND REVERTED (tether-hard-pivot, 2026-07-22, stationary-payout
## live-play investigation, continued) -- REFERENCE_CURVE_EASE_RATE above
## is explicitly skipped on any needs_reset frame (see that const's own
## comment), and needs_reset's own "slack grew" trigger fires roughly
## 9-10 times/second under continuous payout (ROPE_RESEED_SLACK_DELTA_
## METERS), so that skip applies almost every frame in exactly the
## window that matters -- confirmed via instrumentation that
## REFERENCE_CURVE_EASE_RATE alone has no effect on the stationary-payout
## snap. Tried fixing this directly at the reseed itself: a new
## RESEED_EASE_RATE constant blended the reseed's own fresh seed shape in
## from the existing _rope_points (instead of overwriting outright)
## whenever needs_reset fired ONLY because of slack growth (not first-
## ever/teleport/current-redirect/divergence, which kept an instant snap).
## Ran a PROPER controlled A/B to check it (5 repro runs at the real 0.3
## rate vs. 3 runs with the rate forced to 1.0, i.e. a no-op instant
## snap, since this repro's real-time-driven continuous payout has
## genuine run-to-run timing jitter -- an earlier single-run comparison
## had been misread as a real improvement before this controlled check
## caught that it wasn't): peak kink angle spanned 45.0-52.8deg across
## the eased runs and 38.4-52.2deg across the un-eased runs -- heavily
## overlapping, no reliable difference. Root cause of why it couldn't
## have worked: the per-ITERATION REFERENCE_BLEND_STRENGTH pull further
## down in this same function runs every substep of every frame,
## reset or not, always pulling _rope_points toward the FRESH, un-eased
## reference_curve -- with several iterations per frame, that pull alone
## converges most of the way back to the fresh (un-eased) target within
## the SAME frame the reseed just eased away from, silently erasing
## the reseed's own easing before the frame even finishes. Also tried
## easing reference_curve itself on slack-only reset frames too (so the
## per-iteration pull would chase an eased target instead of erasing the
## reseed's own easing) -- this made a specific transition MEASURABLY
## WORSE (max_kink_angle_deg spiked to 80.8deg, worse than either
## no-easing baseline), because both reference_curve and the reseed
## target were then independently chasing the SAME continuously-moving
## slack-growth target at the same lag, and that stacked lag between
## chain_length and its true target (2.6m undershoot vs the usual
## <1m) resolved in one large catch-up jump. Reverted both attempts --
## a real fix for the topology-change kink jump (genuinely different
## via-point counts producing genuinely different curve shapes, not a
## flicker or a penetration bug -- see this task's own report) likely
## needs to act on the per-ITERATION blend itself during a detected
## route-topology-change window (a bigger, more delicate change, since
## that same blend is also what keeps reference_curve's own obstacle-
## clearance correction from being fought -- see this curve's "kink
## swings between adjacent tether lengths" fix comment above) or a
## per-via-point weighted fade rather than a whole-curve/whole-seed
## lerp -- neither attempted here, left as the concrete next step.
## Gentle -- this is a placeholder-scale cosmetic drape, not a heavy
## real cable, so a small acceleration keeps the sag looking like slack
## cable rather than something falling.
const ROPE_GRAVITY_ACCEL: float = 3.0
## Per-step velocity damping (see _simulate_rope's Verlet step) --
## comfortably below 1.0 so any perturbation bleeds off over a handful
## of frames instead of ringing indefinitely; the main stabilizer
## against jitter, together with the taut-scaling below.
const ROPE_VELOCITY_DAMPING: float = 0.96
## Clamp on the delta fed into the Verlet step -- _process() can hand
## this an arbitrarily large delta after a hitch/frame stall, and
## acceleration scales with delta^2, so an unclamped spike would throw
## the chain across the scene for a frame instead of just skipping
## smoothly over the stall.
const ROPE_MAX_DELTA: float = 0.05
## A single-frame jump in the ROV-end position past this counts as a
## teleport (docking snap, menu-driven structure warp, undocking right
## after one of those) rather than normal flight -- resetting straight
## between the new endpoints reads as an intentional "tether just paid
## back out" pop instead of the chain visibly flinging itself across
## the gap over several frames while constraints try to catch up.
const ROPE_TELEPORT_RESET_DISTANCE: float = 8.0
## How much the geometrically-capped visual_slack target (see the
## max_smooth_slack derivation in _simulate_rope) has to grow past
## what was seeded last time before the chain gets RE-seeded toward
## the new shape, on top of the existing teleport-reset trigger above.
## Exists to fix a real reaction-speed bug: a pilot starting pay-out
## from a taut tether begins with visual_slack == 0, so the ONE-TIME
## seed at that moment is a flat line with zero bow -- and measured
## via DebugRopeTest's --rope-test-continuous-payout mode (which
## grows tether_length_meters at the real 5 m/s pay-out rate instead
## of jumping to a fixed target once, unlike every other rope-test
## scenario), a flat-seeded chain does NOT visibly catch up to a
## fast-growing target on its own: max_vertical_sag peaked at 0.11m
## by t=0.3s then collapsed back to ~0.005m and stayed there for the
## rest of a 6-second run, even with ROPE_GRAVITY_ACCEL raised 5x (3.0
## -> 15.0) as an isolated test -- gravity's contribution per frame
## (acceleration * delta^2, a few mm at most) simply can't outrun the
## bending/smoothing pass's own position-based correction (up to 0.6
## of the deviation, applied up to ROPE_CONSTRAINT_ITERATIONS times
## every single frame) once a nascent, still-tiny sag crosses the
## smoothing trigger threshold -- confirmed by ablating
## ROPE_SMOOTHING_FACTOR to 0 in the same scenario, which let sag grow
## normally (reaching the geometric cap's shape) but of course brought
## the zigzag back, same tradeoff as before. Since raising the RAW
## force clearly isn't the lever (isolated 5x gravity test above
## changed nothing), and the existing per-frame integration genuinely
## can't win that tug-of-war fast enough, RE-seeding -- jumping
## straight to the new target's approximate parabolic shape, the same
## mechanism the teleport-reset already uses and already accepts as a
## visually-fine "snap to approximate, refine over a few frames" -- is
## what actually closes the gap, and only fires early (visual_slack
## caps out and stops growing within a fraction of a second at the
## real 5 m/s pay-out rate, so there's nothing left to trigger a
## second reseed after that). 0.5m is comfortably above ordinary
## frame-to-frame float noise in visual_slack's own deterministic
## computation, while still catching the fast initial ramp promptly.
const ROPE_RESEED_SLACK_DELTA_METERS: float = 0.5
## Dot-product threshold (against the last-seeded force direction) below
## which a change in combined gravity+current direction triggers a
## reseed, same mechanism as ROPE_RESEED_SLACK_DELTA_METERS above but
## for a REDIRECT instead of a slack increase. Found necessary during
## the 2026-07-10 gravity/sag-clamp investigation: once the length cap
## was removed (see the removed ROPE_SAG_FLOOR_METERS/friends comment
## near ROPE_SLACK_FOR_FULL_EFFECT_METERS), a real, meaningful amount of
## excess length became available at completely ordinary spans/slack
## (not just the high-SAG-AMOUNT/short-span cases already known to
## stress the bending constraint) -- and DebugRopeTest's
## --rope-test-current-flip-interval showed a SUDDEN reversal settling
## into a stable but zigzagged shape (25m span/10m slack/default SAG:
## 46 degree kink, all 16 interior points over the 20-degree line) that
## a STATIC current at the same strength never produces (10 degree kink,
## clean, confirmed via the same scenario with no flip). Raising
## BEND_STIFFNESS to compensate was tried and rejected -- at 1.5/2.0 the
## kink only dropped to 31.3/29.2 degrees (still zigzagged) while ALSO
## collapsing chain_length back down near the bare span (25.5-25.8m
## against a 35.08m target), i.e. it fights the reversal by suppressing
## the real sag/slack this whole investigation exists to restore,
## rather than resolving it. The chain's OWN pre-flip shape is simply a
## bad starting point for the NEW force direction -- exactly the same
## "per-frame integration can't win that tug-of-war fast enough" problem
## ROPE_RESEED_SLACK_DELTA_METERS already solves for slack, just for a
## direction change instead of a magnitude change. 0.0 (a full 90-degree
## swing) reseeds on an actual reversal/hard turn without re-triggering
## on the kind of gentle drift a slowly-rotating current already handles
## fine via ordinary per-frame integration.
##
## NOT 0.0 (a bare 90-degree swing) despite that being the intuitive
## "reversal" threshold -- gravity is a CONSTANT contributor to the
## combined direction this actually measures, so a full 180-degree
## CURRENT reversal only swings the COMBINED gravity+current direction
## by exactly 90 degrees when gravity and current happen to have equal
## magnitude (confirmed via DebugRopeTest: ROPE_GRAVITY_ACCEL=3.0 and
## current_strength=3.0, dir 0->180, combined direction dot product
## landed EXACTLY on 0.0 and, being a strict `<` comparison, missed
## triggering by that exact boundary). 0.3 (~72.5 degrees) keeps clear
## margin below that real 90-degree case instead of sitting exactly on
## a boundary a slightly different gravity/current ratio could land
## right on the wrong side of again.
const ROPE_REDIRECT_RESEED_DOT_THRESHOLD: float = 0.3
## Sustained-divergence reseed trigger (2026-07-12 investigation): three
## independent attempts to fix the oblique-current catastrophic collapse
## by tuning BEND_STIFFNESS and/or ROPE_AZIMUTHAL_DAMPING (a ratio-based
## taper, a solo BEND_STIFFNESS sweep, and a joint sweep of both
## constants) all found the same pattern -- no static-constant
## combination in that space resolves it without either failing
## outright, being non-deterministic between otherwise-identical runs,
## or silently trading it for a NEW collapse in a different, previously
## -healthy scenario (confirmed: BEND_STIFFNESS=0.98 fixed the original
## 20m/97.2m/oblique-current repro deterministically across 8/8 runs,
## but caused a fresh, non-deterministic collapse at the 15m span/150m
## slack/zero-current Position-Hold-payout case that BEND_STIFFNESS=1.0
## already handled fine). Routing through DETECTION instead: the
## collapse's own signature, confirmed via frame-by-frame logging, is
## qualitatively different from a legitimate settled extreme-ratio loop
## -- a real loop's max bend angle rises and then holds bit-for-bit
## stable around 73-80 degrees indefinitely, while the collapse
## oscillates chaotically for ~25-30 frames before locking into a
## monotonic climb through 150-180+ degrees that never comes back down.
## This constant is the threshold (in degrees) for the per-frame max
## bend angle across ALL interior points (see max_bend_angle_deg in
## _simulate_rope). NOT 130 (the first value tried): the "~80-degree
## legitimate ceiling" the initial design was based on turned out to be
## specific to the scenarios it was measured from -- re-checked with
## detection disabled against the EXACT oblique-current repro's own
## non-collapsing control (BEND_STIFFNESS forced to 0, confirmed stable
## bit-for-bit out to 30 seconds), that legitimate equilibrium itself
## sits at ~134 degrees, ABOVE 130 -- so a 130 threshold caught the
## chain's own legitimate seed/settled shape every single frame and
## reseeded in an infinite loop (confirmed: divergence_count climbing
## every frame for 180+ consecutive frames, never once dropping back to
## 0). 145 sits with real margin above that re-measured ~134-degree
## ceiling (also re-confirmed clean, no cardinal-direction control
## spuriously triggers it) while still comfortably below the 150+ zone
## the actual collapse locks into.
const ROPE_DIVERGENCE_ANGLE_THRESHOLD_DEG: float = 145.0
## How many CONSECUTIVE frames the max bend angle has to stay above
## ROPE_DIVERGENCE_ANGLE_THRESHOLD_DEG before it's treated as
## needs_reset -- see _divergence_frame_count, incremented/reset once
## per frame at the end of _simulate_rope and read at the start of the
## NEXT call, same persistent-state pattern _seeded_slack/
## _seeded_force_dir already use for their own reseed triggers.
##
## HONEST LIMITATION: this does NOT turn the oblique-current case into a
## single pop-and-settle fix. Frame-by-frame logging of the raw,
## undetected max_bend_angle_deg trajectory shows the underlying
## per-frame dynamics (with BEND_STIFFNESS/ROPE_AZIMUTHAL_DAMPING left
## untouched, per instruction) are genuinely, continuously chaotic under
## sustained oblique current -- not just during an initial settling
## window -- swinging between calm (~90-100 degree) and severe
## (150-180 degree) readings repeatedly for as long as the current
## keeps blowing at that angle. Any reseed only re-anchors the chain to
## a fresh, better starting shape; it can't stop the same chaotic map
## from carrying that shape back into the danger zone again later. A
## low count (3, tried first) re-triggers every ~1-3 seconds (13-20
## reseeds observed in 30 seconds) -- a visibly distracting repeated
## "pop." Empirically, raising the count reduces that frequency with
## real but diminishing returns (3 in 30s at count=20 or count=50, no
## further improvement past ~20) without ever letting the chain lock
## into the permanent 150-180-degree fold in any run tested (up to 60
## seconds sustained). 20 is chosen as the point past which more
## patience stopped buying a lower pop rate -- roughly one visible
## reseed every ~15-20 seconds of sustained oblique current, not once
## and done. Whether that cadence is acceptable player-facing behavior
## is a product judgment call, not an engineering one -- flagged for
## explicit sign-off rather than silently deciding it's fine.
const ROPE_DIVERGENCE_FRAME_COUNT: int = 20
## How much slack (see _update_tether_visual) it takes for gravity/
## current to reach their full effect on the chain -- scaled down
## toward 0 as slack approaches 0 rather than left constant, which is
## what keeps an at-or-near-zero-slack (taut) tether reading as a
## clean straight line instead of visibly vibrating: with segment rest
## lengths equal to the straight-line spacing, ANY gravity/current
## nudge on a free point stretches its two segments, so the constraint
## solver spends every frame pulling it back -- fine physically (a
## taut line resists lateral displacement far more than a slack one),
## but a constant un-scaled nudge would still show as a faint per-frame
## twitch under fixed iteration counts. Scaling it out at low slack
## removes the nudge instead of relying on the solver to fully cancel
## it every single frame.
const ROPE_SLACK_FOR_FULL_EFFECT_METERS: float = 2.0
## REMOVED (2026-07-10 live-pilot investigation): this file used to
## carry four consts here -- ROPE_SAG_FLOOR_METERS (4.0),
## ROPE_SAG_CEILING_METERS (25.0), ROPE_SLACK_SAFETY_MARGIN (0.8), and
## ROPE_MAX_SLACK_FRACTION_OF_SPAN (0.4) -- that together derived a
## span-scaled "target_sag" and a matching "max_smooth_slack" length
## budget from the shallow-arc approximation (excess ~= 8*sag^2/(3*L)),
## then used target_sag as a hard RADIAL POSITION CLAMP every
## constraint iteration and max_smooth_slack as a hard CEILING on how
## much of the real paid-out slack the distance constraint would even
## try to enforce.
##
## Confirmed via DebugRopeTest that this makes achievable sag depth a
## function of SPAN and SAG AMOUNT only, with ZERO dependence on how
## much tether is actually paid out once slack exceeds that budget:
## sweeping slack from 5m to 150m at a fixed 15m span produced a
## bit-for-bit IDENTICAL chain_length/max_vertical_sag every time
## (max_smooth_slack computed to ~2.27m there and never grew), matching
## a live pilot report of TETHER climbing 137.9m -> 201.6m (+64m paid
## out) with no visible shape change at all. Real weight (see
## ROPE_GRAVITY_ACCEL, integrated every Verlet step) was already
## present but functionally irrelevant -- this cap decided depth, not
## gravity, the same "slider/cap-driven instead of continuous-force"
## failure mode the ROV's own hull had before its negative-buoyancy fix
## (see rov_controller.gd's _apply_negative_buoyancy).
##
## _simulate_rope() no longer caps visual_length at all -- it uses the
## REAL total_length outright, so the distance constraint always tries
## to enforce every meter actually paid out, and depth is now
## determined by the real integrated weight force converging against
## that real length target (see gravity_multiplier, seed_sag's new
## V-shape depth formula, and the removed radial-clamp pass, all in
## _simulate_rope() below) rather than by a span-only, slack-blind
## ceiling. rope_sag_fraction_of_span (SAG AMOUNT) is repurposed as a
## multiplier on the weight force instead (see
## ROPE_SAG_FRACTION_BASELINE) -- it changes how heavy the cable feels,
## not how deep it's allowed to hang.
const ROPE_SAG_FRACTION_BASELINE: float = 0.1
## Fraction of each free point's out-of-plane (azimuthal) offset from
## the anchor->end line that gets pulled back toward zero every
## iteration -- see the pass in _simulate_rope for the full
## explanation of the bug this fixes (the rope's bow slowly
## precessing/rotating around its own axis with nothing to stop it,
## confirmed via DebugRopeTest point-position dumps showing a chain
## point swinging over 1.5m repeatedly with no sign of settling).
##
## Tuned empirically via DebugRopeTest's --rope-test-continuous-payout
## mode, not guessed: 0.6 (matching ROPE_SMOOTHING_FACTOR's own
## magnitude) fixed the reported flapping cleanly at the 25m/low-slack
## span and at MOST short-span (6.4m, high-relative-slack)/current
## combinations, but left one specific combination (6.4m span,
## moderate current) settling into a STABLE equilibrium with exactly
## one point sitting persistently at ~20.1 degrees -- just over the
## existing 20-degree kink-safety line, not a transient blip. Tried
## 0.35 (weaker) first, expecting a gentler pull to help -- instead
## it was dramatically WORSE (a stable ~178 degree fold, essentially
## the chain doubled back on itself), proving this needs to be a
## STRONG correction, not a soft one: too little restoring force
## leaves the solver enough freedom to settle into a badly-kinked
## local configuration instead of a smooth bowed one. 0.8 (still
## short of a full, instantaneous 1.0 snap, leaving the distance/
## smoothing passes some room to negotiate) resolved that combination
## cleanly (14.6-15.2 degrees, stable, zero kinks over 20 degrees)
## without reopening the flapping fixed at 0.6.
##
## One residual, HONESTLY-DISCLOSED limitation even at 0.8: the same
## 6.4m-span/high-relative-slack continuous-payout scenario still
## shows an occasional isolated kink reading a hair over 20 degrees
## (20.0-20.6, never sustained/growing) at SOME current levels -- e.g.
## weak current settles into a stable ~20.0-20.2 degree single-point
## reading, matching what moderate current did at 0.6. Ablation-tested
## (temporarily forcing this to 0.0) confirmed this is NOT something
## 0.8 introduces: the exact same scenario collapses into a severe,
## PERMANENT ~178 degree fold without this pass at all -- i.e. this
## was already part of the original flapping/kinking bug, and 0.8
## reduces it from "catastrophic, unstable fold" to "a stable, mild,
## right-at-the-boundary single-point reading," a dramatic net
## improvement, just not a mathematically perfect one for every
## current level at this specific short-span geometry. Chasing full
## safety margin here as well would mean re-opening the
## ROPE_KINK_TRIGGER_FRACTION trade-off the previous session already
## found to be a hard, unresolved balance between short-span and
## long-span behavior -- left as a known limitation rather than
## guessed at further.
const ROPE_AZIMUTHAL_DAMPING: float = 0.8

## BasePlatformCollision (see scenes/main.tscn) starts disabled and only
## re-enables once the ROV is this far from TMS's own origin -- see
## _update_base_platform_collision(). Derived from the plate's own
## bounding-sphere radius from that origin (half-diagonal of
## 2.625x0.225x2.625, ~1.87m) plus the ROV's own capsule bounding
## radius (default CapsuleShape3D, ~1.0m tip-to-center), ~2.87m total,
## rounded up -- deliberately lands on the same number as
## rov_controller.gd's TETHER_DOCK_PROXIMITY_METERS (not read from
## there directly; that's a different script's const), which is a
## reasonable coincidence rather than a forced match: both numbers
## independently mean roughly "clear of the cage's immediate
## vicinity."
const BASE_PLATFORM_CLEAR_RADIUS_METERS: float = 3.0

var _rov: Node3D
## LEG_TRACE_TRACKER_SPEC.md Stage 14 -- see hud_path's own comment.
var _hud: Node
var _tether_line: MeshInstance3D
var _base_platform_collision: CollisionShape3D
var _tether_mesh: ImmediateMesh

## Tether-vs-structure collision (see tether_structure_collision_enabled
## and _apply_structure_collision). Query object/shape built once in
## _ready() and reused every frame -- only its per-point transform
## changes -- rather than allocating a new PhysicsShapeQueryParameters3D/
## SphereShape3D per point per frame.
var _rov_rid: RID
var _seabed_rid: RID
var _structure_collision_query: PhysicsShapeQueryParameters3D
var _structure_collision_shape: SphereShape3D

## Geometry-aware catenary routing (see _find_via_point). Auto-
## discovered wrap-testable members -- every CollisionShape3D in the
## "structure_wrap_posts" scene group (the 12 TMS/Manifold/Jacket
## posts, see scenes/main.tscn's own groups=[...] tags), read directly
## from each node's own global_transform + BoxShape3D.size at _ready()
## rather than hand-copied into hardcoded per-structure constants.
## Generalizes cleanly to ANY member orientation (rotated/diagonal/
## horizontal, not just the axis-aligned-in-structure-local-space posts
## that exist today) because global_transform already captures
## whatever position/rotation/scale that node actually has -- no
## per-structure special-casing needed, and no risk of these numbers
## silently drifting out of sync with the scene the way hand-copied
## constants could (see this branch's own task-1 investigation, which
## checked exactly that risk for the current posts and found it hadn't
## happened yet, but flagged it as a real risk for future authoring
## changes). Each entry: {"transform": Transform3D, "transform_inverse":
## Transform3D, "half_extents": Vector3, "is_plate_like": bool,
## "thin_axis": int} -- inverse and shape classification both cached
## once here rather than recomputed every frame, same reasoning as
## every other cached-transform var in this file. Members the tether's
## own anchor point sits inside (within ANCHOR_EXCLUSION_MARGIN_METERS)
## are filtered out entirely at _ready() -- see that filter's own
## comment.
var _wrap_members: Array[Dictionary] = []
## See the plate-like/post-like classification in _ready() for what
## this gates. 3.0 -- comfortably separates every member currently in
## the scene (a post's smallest-vs-largest ratio is ~13:1, a plate's
## thin-vs-wide ratio is ~11.7:1, but the ACTUAL test compares the
## smallest axis against BOTH others, which cleanly tells a post
## (two small axes) from a plate (one small axis) regardless of the
## exact ratio -- see that classification's own comment for why a
## post-vs-plate SHAPE test, not a raw ratio, is what actually matters
## here).
const PLATE_ASPECT_RATIO_THRESHOLD: float = 3.0
## See _wrap_members' own comment on the anchor-exclusion filter.
## 0.05m -- comfortably bigger than ordinary float rounding on a
## boundary-touching comparison (the case this exists for), while
## still far too small to accidentally exclude a member the anchor is
## merely near rather than actually inside/touching.
const ANCHOR_EXCLUSION_MARGIN_METERS: float = 0.05

## Previous frame's `end`, in WORLD space (converted once at the top
## of _find_via_point, not TMS-local like the caller's own anchor/end
## params -- world space is what every member's own transform_inverse
## expects) -- used only to build the swept-AABB expansion in
## _find_via_point, guarding against tunneling through a thin (0.225m)
## post in one large frame-step at high ROV speed (the same
## "speculative contacts" idea used to stop tunneling in rope/collision
## literature generally, implemented here as AABB growth rather than a
## second shape query). Updated at the end of _find_via_point itself
## (both its found and not-found return paths), not by the caller --
## seeded on first use rather than defaulting to Vector3.ZERO so frame
## 1 doesn't compute a spurious huge "delta" against an arbitrary seed.
var _prev_end_world_for_sweep: Vector3
var _has_prev_end_for_sweep: bool = false

## LIVE-CLEARANCE-DRIVEN TRIGGER (tether-taut-route-solver, live-clearance-
## trigger task) -- NEW-SOLVER-ONLY state, read/written exclusively by
## find_taut_via_points_sag_aware's own Phase C block (see that function's
## own comment on why this exists: its Phase A crossing test, above, tests
## an IDEALIZED reference catenary that this branch's own live-flight-log
## analysis confirmed can sit outside CROSSING_DETECTION_MARGIN_METERS from
## a member's real surface while the ACTUAL, physics-simulated rope
## (live_clearance_meters/live_clearance_member_name) sits well inside it,
## for as long as 19 continuous seconds in the confirmed repro, with zero
## compensating via-point). _find_via_points (default) and every other
## function in this file never read or write these two fields -- confirmed
## by a full-file grep before commit, see this task's own commit message.
## Cross-frame (not local to one call) exactly like _prev_end_world_for_
## sweep above, since "N CONSECUTIVE frames" is meaningless within a
## single call -- find_taut_via_points_sag_aware runs once per _process().
var _live_clearance_trigger_streak_member: String = ""
var _live_clearance_trigger_streak_count: int = 0

## PHASE_A_DROP_HYSTERESIS_METERS's own cross-call state (via-point-
## flicker-fix task) -- NEW-SOLVER-ONLY, same "cross-frame, not local to
## one call" reasoning as _live_clearance_trigger_streak_member/_count
## above: Phase A's own crossing test needs to know what LAST call's
## final via_point_members contained, and via_points/via_point_members
## themselves are rebuilt from scratch every single call (see this
## function's own top), so nothing local to one call can carry that
## forward. Read only by _first_exact_crossing_in_leg's own hysteresis
## widening, stacked onto both its margined and raw tiers (via the
## represented_members-shaped Dictionary Phase A's loop passes it);
## written ONLY at the very end of find_taut_via_points_
## sag_aware, from that same call's own FINAL (post-Phase-C)
## via_point_members -- so a member Phase C itself just inserted also
## gets the drop-hysteresis benefit starting next call, not just members
## Phase A found on its own.
var _prev_sag_aware_represented_members: Dictionary = {}

## PHASE_A_DROP_GRACE_MILLISECONDS's own cross-call state (via-point-
## flicker-settling-investigation task) -- member_name -> Time.get_ticks_
## msec() of the FIRST call at which that member (previously in the
## PREVIOUS call's FINAL via_point_members) failed Phase A's own crossing
## test (margined-or-raw, WITH PHASE_A_DROP_HYSTERESIS_METERS already
## applied). A TIMESTAMP, not a call count -- see PHASE_A_DROP_GRACE_
## MILLISECONDS' own comment for why a call-count version was tried FIRST
## and confirmed, via a live headless --rope-test-sweep-oscillate repro, to
## give an unpredictable and often near-zero real bridging window (idle
## _process() rate swings with CPU load -- observed as low as ~8 calls/sec
## during a geometrically busy window in the ORIGINAL confirming repro,
## where a member (ManifoldStructure PostBackLeftCollision) whose idealized
## curve grazed its margined-plus-hysteresis box for exactly ONE call was
## dropped again the VERY NEXT call, cascading into the reported multi-
## config via-point-list churn). This dict lets a recently-represented
## member survive a bounded REAL-TIME window of consecutive failures (see
## PHASE_A_DROP_GRACE_MILLISECONDS) before Phase A actually lets it go, on
## top of (not instead of) the existing distance-based margin -- a genuine,
## long-sustained hand-off (the ROV actually flying past a member for
## good) still clears the grace window and drops normally; only a brief
## graze gets bridged. Read/written by Phase A2 (find_taut_via_points_
## sag_aware, immediately after Phase A's own insertion loop, before Phase
## B) -- entries are removed the moment a member is genuinely represented
## again (grace reset) or once its grace window is exhausted (real drop),
## so this dict only ever holds members currently mid-grace, never a
## stale/unbounded history.
var _phase_a_drop_grace_streak: Dictionary = {}

## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to main)
## -- segment-based multi-point contact (2026-07-15, replaces the
## single hard-pinned via-point from the two prior attempts on this
## branch). See _apply_segment_wrap_correction's own comment for the
## full mechanics. Deliberately holds NO persistent per-episode state
## (no active/index/strength/via-point fields like the pin version
## had) -- detection and correction both run fresh, from scratch,
## every iteration, directly off _rope_points' own live positions.
## This is a genuine complexity reduction, not just a different
## mechanism: the old pin needed an episode/ramp state machine
## specifically to avoid a snap when ONE point jumped to a fixed
## target; per-segment correction never jumps a point further than
## that segment's own current overlap with a box, so nothing analogous
## to "episode start/end" exists for it to track.
##
## SEGMENT_CORRECTION_EASE_BY_DEPTH / SEGMENT_CORRECTION_EASE_DEPTH_METERS
## resolve the open question from this branch's own segment-contact
## design proposal ("does dropping the ramp reintroduce a snap the
## moment a segment first registers as penetrating?") -- tested via a
## dedicated approach-and-wrap scenario (see this task's own test
## report), comparing full-strength-immediately correction against a
## correction scaled by how deep the segment's own closest point
## currently sits past the box surface, eased from 0 up to full
## strength over EASE_DEPTH_METERS of penetration depth. Kept as a
## live toggle (same "fast A/B without a git revert" reasoning as
## tether_structure_collision_enabled above) rather than deleting the
## losing variant outright, since the losing variant was still a
## reasonable engineering hypothesis, not a mistake.
@export var segment_correction_ease_by_depth: bool = true
const SEGMENT_CORRECTION_EASE_DEPTH_METERS: float = 0.1
## Playtest-visual-clipping investigation (2026-07-20) -- Snyman
## reported the tether visibly cutting through TMS/Manifold despite the
## clearance HUD/log never reading negative. Root cause: the live
## correction system's own target margin was bare tether_tube_radius
## (0.05m) -- meaning a "fully converged, zero-clearance-violation" rope
## point sits with its OWN CENTERLINE exactly tether_tube_radius from
## the structure's surface, which means the RENDERED TUBE's own outer
## skin (which has that SAME radius) sits at effectively ZERO clearance
## from the surface -- touching, not clipping through, but reading as
## contact/clipping to the eye at normal viewing distance regardless of
## the numerically-correct clearance value. This constant is ADDED on
## top of tether_tube_radius everywhere the live correction system
## (_apply_segment_wrap_correction, _apply_wrap_safety_pass) computes
## its own target margin, so the corrected rope centerline -- and
## therefore the rendered tube's own outer surface -- settles with a
## real, visible gap from the structure instead of hugging it at the
## bare minimum. 0.15m chosen empirically: confirmed via a live
## headless sweep of the full 7-scenario battery (this constant's own
## PR) that it's comfortably clear of the TMS post-cluster's own
## tightest routing gap (~2.1m between adjacent posts) without breaking
## any existing routing case, while being large enough to read as a
## real, deliberate standoff rather than sub-pixel noise at typical
## play-camera distance (rov_controller.gd's own
## TETHER_DOCK_PROXIMITY_METERS, 3.0m -- roughly the closest the ROV
## itself is ever expected to sit next to structure geometry -- puts
## 0.15m in perspective as a small fraction of that scale, not a
## disproportionate one).
const ROPE_VISUAL_STANDOFF_METERS: float = 0.15
## Cheap frame-level prefilter (see _build_wrap_candidates) -- the
## tether's own bounding region (built from LAST frame's settled
## _rope_points, since this frame's points don't exist yet when the
## prefilter runs) gets expanded by this flat safety margin before
## testing against each member's own conservative world AABB, to cover
## both this frame's own point motion since last frame AND the
## conservative-AABB approximation error from a possibly-rotated OBB.
## Deliberately generous -- false positives (a member that gets tested
## per-segment this frame but was never actually close enough to hit)
## only cost a few extra cheap slab tests; false negatives (skipping a
## member that a fast-moving point actually reaches) would silently
## reopen exactly the tunneling risk _find_via_point's own sweep-expand
## guard exists to close.
const PREFILTER_MARGIN_METERS: float = 1.0

## Ceiling on the per-segment tunneling-guard expansion in
## _apply_segment_wrap_correction (see that function's own comment) --
## a real point-to-point delta from normal per-substep motion should
## never approach this; it exists specifically to bound the delta on a
## RESEED frame, where _rope_prev_points can differ from _rope_points
## by many meters (the old, discarded shape vs. the brand-new seeded
## one) for reasons that have nothing to do with how far a point
## actually needs a tunneling guard to cover this frame. 2.0m is
## generous relative to any real single-substep displacement this
## simulation produces (see ROPE_SUBSTEP_COUNT's own comment on typical
## motion scale) while still well below the multi-meter jumps a reseed
## on a long-span tether can produce.
const MAX_SWEEP_EXPAND_METERS: float = 2.0

## Persistent Verlet state -- current and previous-frame positions per
## chain point, in TMS-local space. Unlike the flat, stateless formula
## this replaced, a real integration inherently needs to remember
## where each point was; _update_tether_visual() still doesn't need to
## know that, it only ever hands _simulate_rope() two endpoints, a
## target length, and a delta, and reads back a flat point array.
var _rope_points: PackedVector3Array = PackedVector3Array()
var _rope_prev_points: PackedVector3Array = PackedVector3Array()
## Route-continuity fix (tether-hard-pivot, 2026-07-22, "sharp kink at
## near-floor clearance during rapid via-point handoffs reads as visual
## contact" investigation, folded into the standing cut-through mandate
## this session). See VIA_POINT_HYSTERESIS_MARGIN_METERS' own comment
## for the full root-cause story and fix design. _prev_via_point_members
## records which member each of THIS frame's chosen via-points exited
## from (after hysteresis has already decided whether "this frame's
## chosen via-points" means the fresh walk's own result or the carried-
## forward previous sequence) -- read by the [ROUTE_DEBUG] print to log
## real, DECIDED sequence changes rather than the fresh walk's own raw,
## pre-hysteresis output. _prev_via_points_local is the actual
## TMS-local via-point positions from that same decision, tested each
## frame for continued validity before a fresh walk result is allowed to
## override it.
var _prev_via_point_members: Array[String] = []
var _prev_via_points_local: Array[Vector3] = []
## Observational only (tether-taut-route-solver, stage 1) -- last frame's
## own anchor/end params, TMS-local, exactly as _find_via_points itself
## already sees them. Written once at the top of _simulate_rope, read by
## nothing else in this file; exists purely so an external comparison
## harness (DebugRopeTest's --rope-test-taut-solver-compare) can call the
## new standalone find_taut_via_points() with the SAME live inputs
## _find_via_points is actually driving the simulation with this frame,
## without that harness having to re-derive TMS's own anchor/end
## convention from outside. Does not feed back into any live behavior.
var _last_anchor_local: Vector3 = Vector3.ZERO
var _last_end_local: Vector3 = Vector3.ZERO
## Observational only, same purpose/status as _last_anchor_local above --
## added for find_taut_via_points_sag_aware's own comparison harness,
## which additionally needs total_length/reference_force (sag depends on
## both) to reproduce this frame's live sag exactly, not just anchor/end.
var _last_total_length_for_taut_solver: float = 0.0
var _last_reference_force_for_taut_solver: Vector3 = Vector3.ZERO
## Eased route transitions (tether-hard-pivot, 2026-07-22, stationary-
## payout live-play investigation -- see REFERENCE_CURVE_EASE_RATE's own
## comment for the full story). Last frame's own FINAL (already-eased)
## reference_curve, blended toward each new frame's freshly-built target
## a little at a time rather than jumping straight to it -- smooths a
## GENUINE, necessary via-point sequence change (one the route-
## continuity hysteresis correctly did NOT suppress, since the fresh
## result really is a meaningfully better/different route) into a
## gradual pass-off over a handful of frames instead of an instant snap.
## Cleared (see needs_reset's own block) on any genuine reseed, since a
## reseed is a deliberate "start fresh" event this easing shouldn't drag
## down with stale pre-reseed shape.
var _prev_reference_curve: PackedVector3Array = PackedVector3Array()
## Real slack value the chain was last (re)seeded toward -- see
## ROPE_RESEED_SLACK_DELTA_METERS. -1.0 so the very first call always
## reseeds regardless of this check (the point-count mismatch already
## covers that on its own, this is just a belt-and-braces initial
## value that can't accidentally suppress it).
var _seeded_slack: float = -1.0
## Combined gravity+current direction the chain was last (re)seeded
## toward -- see ROPE_REDIRECT_RESEED_DOT_THRESHOLD. Vector3.ZERO so the
## very first call's dot-product check is skipped (zero-length vectors
## have no meaningful direction to compare against) rather than
## reseeding spuriously; the point-count mismatch already forces that
## first reseed on its own.
var _seeded_force_dir: Vector3 = Vector3.ZERO
## Consecutive frames the max bend angle has stayed above
## ROPE_DIVERGENCE_ANGLE_THRESHOLD_DEG -- see that const's own comment.
## Updated once per frame at the very end of _simulate_rope (from the
## settled chain that frame produced) and read at the start of the NEXT
## call's needs_reset check. 0 initially -- a brand-new chain hasn't had
## a chance to diverge yet, and the point-count mismatch already forces
## the very first call's reseed regardless.
var _divergence_frame_count: int = 0

## Diagnostic-only counter (tether-hard-pivot branch, 2026-07-15 live-
## visual-check investigation): incremented every time needs_reset
## fires below, regardless of which condition triggered it. Exists so
## a headless test can directly observe reseed FREQUENCY (via
## _tms.get("_reseed_count")) instead of inferring it indirectly --
## read by _debug_rope_test.gd's --rope-test-jitter mode to test the
## hypothesis that rov_controller.gd's "too short" detour-block revert
## (a same-frame position snap-back) routinely exceeds
## ROPE_RESEED_SLACK_DELTA_METERS and retriggers a full reseed, which
## would explain reported live-play symptoms ("tether jumping in and
## out near a post, cutting through") that the smooth-scripted-sweep
## test scenarios never reproduced.
var _reseed_count: int = 0

## Diagnostic-only counter (tether-hard-pivot branch, 2026-07-15
## catch-up-rate fix): incremented every time _apply_wrap_safety_pass
## actually corrects a segment -- i.e., every time the eased per-
## iteration correction alone did NOT fully resolve a penetration by
## the end of the frame, and the hard-guarantee pass had to step in.
## Exists so a headless test can tell "never needed the safety net"
## apart from "needed it and it held" (_tms.get("_safety_pass_engaged_count")),
## rather than only being able to observe that min_clearance_seen never
## went negative, which doesn't distinguish those two cases.
var _safety_pass_engaged_count: int = 0

## Live tether-clearance HUD readout (tether-hard-pivot-autofix,
## read-only diagnostic addition -- see _update_live_clearance's own
## comment for the guarantee that this never feeds back into anything
## the physics/routing/correction passes read). Updated once per frame
## in _update_tether_visual, from the SAME `points` array that frame's
## tube render already used, so this always matches exactly what's on
## screen. INF until the first real reading exists (mirrors
## _obstacle_min_clearance_seen's own "no reading yet" convention in
## _debug_rope_test.gd) -- hud_telemetry.gd is expected to check
## is_inf() before formatting this for display.
var live_clearance_meters: float = INF
## Human-readable "<parent structure> <collision node>" name of
## whichever _wrap_members entry produced live_clearance_meters this
## frame (see that dict entry's own "name" comment in _ready()). Empty
## string alongside live_clearance_meters == INF before the first
## reading.
var live_clearance_member_name: String = ""

## LIVE GUI TESTING (tether-taut-route-solver) -- master enable for the
## parallel taut-path solver comparison. OFF by default; same @export-
## toggle pattern as bend_target_from_reference_curve/endpoint_sign_
## correction_enabled elsewhere in this file (a plain editor-Inspector
## toggle, not a runtime keybind -- this is the "turn the whole
## experimental feature on for a testing session" switch, flipped once
## before/during play via the TMS node's own Inspector panel, same as
## every other rollback toggle on this branch). When true,
## find_taut_via_points_sag_aware (see that function's own header
## comment) runs every frame ALONGSIDE the completely untouched
## _find_via_points call below, storing its result in
## _parallel_taut_result (and the resulting reference-curve clearance in
## _parallel_taut_clearance_meters/_parallel_taut_clearance_member_name,
## computed the same way _update_live_clearance computes live_clearance_
## meters/live_clearance_member_name below) for the HUD/manual-flight-log
## to read -- purely observational on its own. Does NOT change what
## drives the visible rope unless taut_solver_drive_visible_rope (below)
## is ALSO on. Zero cost when false: the entire block this gates is
## skipped.
##
## BOTH-ROUTERS-ALWAYS-COMPUTED (tether-taut-route-solver, both-routers-
## always-computed task): _find_via_points' own via-points were already
## computed every frame regardless of taut_solver_drive_visible_rope's
## state (see _simulate_rope's own swap-site comment -- only the LOCAL
## `obstacle` variable that feeds the visible rope gets swapped, never
## whether _find_via_points itself runs). What this task adds is the
## missing counterpart on the CLEARANCE side: _update_default_taut_
## clearance now also runs every frame this toggle is on (writing
## _default_taut_clearance_meters/_default_taut_clearance_member_name,
## same "mirrors live_clearance_meters, but for a reference curve
## instead of the actual settled rope" role _update_parallel_taut_
## clearance already plays for the new solver), so a moment-for-moment
## default-vs-new-solver comparison is available in BOTH driving states,
## not just while taut_solver_drive_visible_rope is off. Gated on this
## toggle ONLY, same as everything else in this comment -- still zero
## cost when taut_solver_parallel_enabled is false.
@export var taut_solver_parallel_enabled: bool = false
## Only has any effect when taut_solver_parallel_enabled is also true.
## OFF by default. Controls ONLY which router's output feeds the
## VISIBLE rope's reference-curve/wrap-aware-reseed target (and
## RovState.wrap_detour_length_meters) -- find_taut_via_points_sag_
## aware's output when true, _find_via_points' own when false -- see
## _simulate_rope's own comment at the swap site for exactly what this
## does and doesn't touch. Does NOT gate whether either router's own
## via-points/clearance get COMPUTED (see taut_solver_parallel_enabled's
## own comment above, both-routers-always-computed task) -- both are
## always computed whenever the master toggle is on, this only decides
## which one drives what's actually on screen. Flippable LIVE via
## the toggle_taut_solver_drive input action (Q), not just at scene-load
## time -- see _process below for where that keypress is read (same
## "poll every frame, no signal" convention _update_base_platform_collision
## already uses).
##
## CRITICAL SAFETY GUARANTEE, stated explicitly and confirmed by
## construction, not just by intent: this toggle does NOT touch, gate,
## disable, or otherwise affect _apply_segment_wrap_correction or
## _apply_wrap_safety_pass in any way. Both still run every single
## frame, unconditionally, testing _rope_points directly against
## _wrap_members -- neither function reads `obstacle`, `reference_curve`,
## or any variable this toggle changes. Swapping which dictionary feeds
## the SOFT reference-curve blend target/reseed shape can never bypass
## that hard, unconditional per-frame correction; an actual rope-point
## penetration is caught and corrected the same way today regardless of
## which router is active. See this branch's own live-GUI-testing report
## for the explicit code-level confirmation of this claim.
@export var taut_solver_drive_visible_rope: bool = false
## Observational only -- see taut_solver_parallel_enabled's own comment.
## Set every frame _simulate_rope runs while that toggle is on; empty
## ({}) otherwise, so a reader can tell "toggle is off" from "toggle is
## on but nothing computed yet this frame" at a glance.
var _parallel_taut_result: Dictionary = {}
## Mirrors live_clearance_meters/live_clearance_member_name above, but
## for the PARALLEL solver's own reference curve instead of the live
## rope's actual settled points -- see _update_parallel_taut_clearance's
## own comment. INF/"" (same "no reading yet" convention) whenever
## taut_solver_parallel_enabled is off.
var _parallel_taut_clearance_meters: float = INF
var _parallel_taut_clearance_member_name: String = ""
## DEFAULT-router counterpart to _parallel_taut_result above (both-
## routers-always-computed task) -- default's own via-points were
## already computed every frame regardless of either toggle (see
## _simulate_rope's own swap-site comment), but nothing exposed that
## result under its own name for a reader (HUD/manual-flight-log) to
## pull the via-point COUNT from independent of driving state, the same
## way _parallel_taut_result already does for the new solver. Set
## alongside _default_taut_clearance_meters below -- just default_
## obstacle handed back out under a stable instance-var name instead of
## being a purely local variable. Only "found"/"via_points" keys
## (_find_via_points' own return shape, unlike find_taut_via_points_
## sag_aware's "via_point_members" -- _find_via_points tracks member
## NAMES separately, via _prev_via_point_members below, not inline in
## its own return dict) -- a reader wanting default's own via-point
## MEMBER list should read _prev_via_point_members instead, already set
## unconditionally at the end of every _find_via_points call, same
## "this frame's default sequence" guarantee _default_taut_result itself
## has.
var _default_taut_result: Dictionary = {}
## DEFAULT-router counterpart to the two vars above (both-routers-always-
## computed task) -- see _update_default_taut_clearance's own comment.
## Same "INF/'' whenever taut_solver_parallel_enabled is off" convention;
## unlike the parallel vars, populated in BOTH driving states whenever
## the master toggle is on, not just while taut_solver_drive_visible_
## rope is off, since default's own via-points were already computed
## regardless -- this just adds the missing clearance reading to match.
var _default_taut_clearance_meters: float = INF
var _default_taut_clearance_member_name: String = ""

## Same --tether-debug flag rov_controller.gd/structure_selector.gd
## read, checked independently here per this project's established
## per-script debug-flag convention -- gates the once-a-second sag
## readout in _update_tether_visual (see _next_sag_log below), which
## exists specifically to separate "the rope DATA has no sag" from
## "the rope data is fine but rendering is still broken" the next
## time this gets reported.
var _tether_debug_logging: bool = false
## --flicker-trace (via-point-flicker-settling-investigation task) --
## dedicated, lean trace flag for find_taut_via_points_sag_aware's own
## Phase A/A2/B/C decision points, separate from _tether_debug_logging
## (which also gates many unrelated, extremely verbose per-segment prints
## like CROSSING_DEBUG/EASED_PASS_DEBUG/SEGMENT_SAFETY_DEBUG -- sharing
## that flag made a 150s repro run produce tens of megabytes of unrelated
## output). Same "permanent, silent-unless-flagged diagnostic" convention
## _tether_debug_logging itself already established (see that var's own
## CROSSING_DEBUG call site comment) -- kept in rather than stripped out,
## for the next time this specific via-point-membership-churn class of
## issue needs re-diagnosing.
var _flicker_trace_logging: bool = false
## --leg-trace / --leg-trace-csv=<path> (LEG_TRACE_TRACKER_SPEC.md, Stage 1
## of 5) -- per-leg-per-frame diagnostic tracker, own dedicated flag(s)
## separate from _tether_debug_logging and _flicker_trace_logging (same
## "own flag per concern" reasoning _flicker_trace_logging's own comment
## already establishes). --leg-trace gates human-readable [LEG_TRACE]
## console prints; --leg-trace-csv=<path> additionally/independently opens
## a CSV file (header once, then one appended row per leg per frame) for
## statistical post-processing a manual log-read can't practically do.
## Diagnostic-only: never read by anything else in this file, never
## influences via-point selection for either router.
var _leg_trace_logging: bool = false
var _leg_trace_csv_path: String = ""
var _leg_trace_csv_file: FileAccess = null
## Diagnostic-only, additive tooling (perf-trace task, 2026-08-12) --
## microsecond timings for the two candidate subsystems this file owns
## directly (unlike the other 4 candidates, which publish through
## RovState.perf_* -- see that field's own declaring comment for why).
## -1.0 sentinel means "not measured this frame", same convention as
## RovState.perf_*. _perf_csv_flush_usec specifically reports the
## PREVIOUS row's flush() duration, not the current row's -- see its own
## read site in _log_leg_trace_router for why.
var _perf_tether_mesh_rebuild_usec: float = -1.0
var _perf_csv_flush_usec: float = -1.0
## Redundant, leg-trace-only shadow of the ROV's own position (per this
## tracker's "compute redundantly, never touch shared state" rule --
## RovState has no existing per-frame velocity field to reuse). Only
## meaningful once _leg_trace_prev_rov_position_valid is true (the first
## traced frame has no prior sample to diff against yet).
var _leg_trace_prev_rov_position: Vector3 = Vector3.ZERO
var _leg_trace_prev_rov_position_valid: bool = false
## LEG_TRACE_TRACKER_SPEC.md Stage 2 -- boundary_classification's own
## INSIDE/ON_BOUNDARY/FLOATING tolerance band around a via-point's signed
## distance to its bound member's collision-hull surface. Named exactly as
## the spec names it (searchable), value fixed by the spec (0.01m).
const LEG_TRACE_BOUNDARY_EPSILON_METERS: float = 0.01
## LEG_TRACE_TRACKER_SPEC.md Stage 3 -- [SHALLOW_DEPARTURE_HELD]'s own
## threshold, named/valued exactly as the spec names it (15.0 degrees).
const LEG_TRACE_SHALLOW_ANGLE_DEG: float = 15.0
## Consecutive-frame counter for [SHALLOW_DEPARTURE_HELD], keyed by leg_id
## (already router+index+member-qualified, see leg_id's own comment) --
## only meaningful while --leg-trace/--leg-trace-csv= is active; never
## read by anything outside this tracker. Incremented while a leg's own
## departure_angle_deg stays under LEG_TRACE_SHALLOW_ANGLE_DEG, reset the
## frame it doesn't -- a leg_id that stops appearing at all (its via-point
## was dropped/the set changed) simply stops being touched, which is the
## correct "held" semantics without needing explicit pruning.
var _leg_trace_shallow_departure_streaks: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 6 -- kink_angle_delta_deg's own gap
## threshold: a leg_id reappearing after more than this many frame_index
## units of absence is treated as a fresh first-appearance (NAN delta,
## fresh oscillation-window history) rather than diffed across a
## physically-discontinuous jump. Named/valued exactly as the spec names
## it (20 -- see that section's own comment for the real observed-data
## justification).
const LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES: int = 20
## LEG_TRACE_TRACKER_SPEC.md Stage 6 -- kink_angle_oscillation_range_deg's
## own rolling-window size. Named/valued exactly as the spec names it (8
## -- see that section's own comment for the real confirmed-event
## justification).
const LEG_TRACE_KINK_OSCILLATION_WINDOW_SIZE: int = 8
## LEG_TRACE_TRACKER_SPEC.md Stage 6 -- both keyed by leg_id, same
## established "keyed by leg_id, never explicitly pruned" pattern
## _leg_trace_shallow_departure_streaks above already uses.
## _leg_trace_prev_kink_angle_deg / _leg_trace_prev_kink_frame_index:
## this leg_id's last-logged kink_angle_deg and the frame_index it was
## logged at, for computing kink_angle_delta_deg and detecting a
## too-large gap. _leg_trace_kink_history: a small per-leg_id ring
## buffer (Array[float], capped at LEG_TRACE_KINK_OSCILLATION_WINDOW_SIZE
## entries) of recent kink_angle_deg values, for the rolling max-min
## spread.
var _leg_trace_prev_kink_angle_deg: Dictionary = {}
var _leg_trace_prev_kink_frame_index: Dictionary = {}
var _leg_trace_kink_history: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 13, Item 5 -- leg_allocated_length_
## delta's own history, same "keyed by leg_id, never explicitly pruned"
## convention as _leg_trace_prev_kink_angle_deg/_leg_trace_prev_kink_
## frame_index right above, reusing LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES
## for the same too-large-a-gap check rather than a new constant.
## Unlike kink_angle_deg, leg_allocated_length is never itself NAN, so
## there is no oscillation-window history here -- only the delta.
var _leg_trace_prev_leg_allocated_length: Dictionary = {}
var _leg_trace_prev_leg_allocated_length_frame_index: Dictionary = {}
## Item #6 live-flight-test HUD diagnostics (2026-08-11) -- vote_fraction/
## selected-side, exposed for hud_telemetry.gd's own FLIGHT DATA box
## (that panel's own layout task already made room for this) and to fix
## the stale Stage 10 CSV columns (see _leg_trace_csv_header_string's own
## comment). Populated ADDITIVELY, read-only, at the exact point each of
## the 4 live wrap-correction call sites (the eased pass in
## _apply_segment_wrap_correction/_compute_segment_wrap_correction, and
## the three loops inside _apply_wrap_safety_pass -- see each site's own
## inline comment for the exact insertion point) already computes
## wide_axis_a_vote_fraction for a plate-like member, via a NEW static
## helper (_ston_wide_axis_selected_side, added right after _ston_wide_
## axis_vote_fraction) that classifies the SAME margin/threshold/blend
## decision _closest_point_on_box_boundary_3d already makes internally --
## reads that function's own inputs, calls nothing, changes nothing.
## Keyed by member name (not global), same "look up whichever member
## live_clearance_member_name currently reports" pattern the rest of
## this HUD-facing state already uses. Last-write-wins within a frame
## when more than one pass touches the same member this frame -- the raw
## safety-net loop (the last of the three _apply_wrap_safety_pass loops,
## itself this file's own documented "true last word... hard guarantee")
## runs last among the three, so a member touched by more than one pass
## ends up showing that pass's own reading, the most authoritative one
## anyway. Deliberately NOT "_leg_trace_"-prefixed and NOT gated by
## _leg_trace_logging/_leg_trace_csv_file -- these correction passes run
## every frame regardless of that flag (unlike the CSV/console tracer
## below), same "always-on" naming convention live_clearance_meters
## itself already uses for exactly this reason.
var _live_wide_axis_vote_fraction_by_member: Dictionary = {}
var _live_wide_axis_selected_side_by_member: Dictionary = {}
## TETHER_INVESTIGATION_LOG.md gap (2026-08-11 flight-CSV analysis,
## OPEN ITEM task item 2) -- that investigation's own Task item 2
## ("correction_local dominant axis") could not be filled in from any
## CSV window because the data only ever existed in [EASED_PASS_DEBUG]/
## [SAFETY_PASS_DEBUG] console prints gated behind --tether-debug, which
## was confirmed not active that flight. Closes that gap the SAME way
## Item #6 above closed the equivalent wide_axis_a_vote_fraction gap:
## always-on instance state per member, updated at each of the SAME 4
## live wrap-correction call sites (the eased pass in
## _apply_segment_wrap_correction/_compute_segment_wrap_correction, and
## the three loops inside _apply_wrap_safety_pass), right after each site
## already computes correction_local -- see _ston_correction_dominant_
## axis's own header comment for the metric itself, which is the SAME
## "largest-magnitude axis of correction_local" definition Stage 21/22's
## own Pass 4 verification computed by hand from grepped console lines
## for flip-rate counting (there scoped to x-vs-z for one plate member
## with a vertical thin axis; generalized to all 3 axes here so it means
## the same thing for any member, not just a plate one). Same last-
## write-wins-within-a-frame convention as the vote_fraction/selected_
## side dicts above, for the same reason (the raw safety-net loop runs
## last among the three _apply_wrap_safety_pass loops).
##
## _live_correction_dominant_axis_flip_by_member is the actual flip-rate
## signal Pass 4 cared about, made live: true when this member's
## dominant axis differs from the LAST TIME a correction was computed
## for this same member (tracked in _live_prev_correction_dominant_axis_
## by_member, a separate dict so the "current reading" and "previous
## reading" can't be conflated) -- i.e. "did consecutive corrections for
## this member disagree on which axis dominates," the exact question
## Pass 4's own manual consecutive-[EASED_PASS_DEBUG]-line comparison
## answered for one member/scenario. Not frame-index-gapped like the CSV-
## only wide_axis_a_vote_fraction_delta below (that pattern exists to
## skip stale comparisons across a logging gap; this dict is always-on,
## so "last time this member was corrected" is always the right prior
## reading to compare against, gap or not).
var _live_correction_dominant_axis_by_member: Dictionary = {}
var _live_correction_dominant_axis_flip_by_member: Dictionary = {}
var _live_prev_correction_dominant_axis_by_member: Dictionary = {}
## Item #6 -- raw (unsmoothed), always-on instantaneous max kink angle
## across the live rope this frame, updated unconditionally once per
## _simulate_rope() call. Byte-for-byte the SAME formula hud_telemetry.
## gd's own kink_raw_max_deg local (_update_leg_trace_status_readout)
## already computes redundantly from _rope_points -- NOT read from
## there, since that copy is itself gated on the leg-trace tracker being
## active (see that function's own comment); this is a SEPARATE, always-
## on copy so the live-flight HUD field works whether or not --leg-trace/
## --leg-trace-csv= was passed this session. NAN before the first
## _simulate_rope frame.
var _live_kink_angle_deg: float = NAN
## Item #6 -- converged flag and per-member oscillation flag, exposed
## for the HUD. UNLIKE the vars above, these genuinely only update while
## the leg-trace tracker itself is running -- both are sourced from
## _log_leg_trace/_log_leg_trace_router, which early-return unless
## _leg_trace_logging or _leg_trace_csv_file is set (see _log_leg_trace's
## own first line) -- so, like _leg_trace_live_clearance_meters before
## them, these keep the "_leg_trace_" prefix to disclose that gating
## honestly rather than implying an always-on guarantee they can't keep.
## _leg_trace_live_converged is the SAME `converged` local _log_leg_trace
## already computes (see that var's own comment there for the "redundant,
## read-only would-be-correction analysis" it represents) -- not
## recomputed a second way, just additionally stashed. oscillation is
## defined per this task's own brief: converged this frame, AND this
## member's own live kink_angle_delta_deg (already computed in
## _log_leg_trace_router, Stage 6) exceeds the threshold below --
## i.e. the safety-pass analysis considers the rope settled, yet this
## member's own kink angle is still visibly moving frame to frame.
var _leg_trace_live_converged: bool = false
var _leg_trace_live_oscillation_by_member: Dictionary = {}
## TETHER_INVESTIGATION_LOG.md stale-reading bug (live-flight analysis,
## 2026-08-11/12) -- _leg_trace_live_oscillation_by_member above is
## never pruned, same "never explicitly pruned" convention _leg_trace_
## prev_kink_angle_deg/_leg_trace_prev_wide_axis_vote_fraction already
## establish elsewhere in this file, so a member not revisited by any
## leg row for thousands of frames keeps reporting whatever oscillation
## state it had the LAST time it WAS visited, however long ago that was,
## as if it were still current -- confirmed live-flight (a stale
## kink_angle_delta_deg=-43.16 TRUE reading from frame_index 25941 still
## reads as OSC=YES 8,600+ frames later, at frame_index 35259, with no
## via-point rebinding to that member in between). Companion dict,
## frame_index recorded alongside the oscillation flag at the SAME write
## site (_log_leg_trace_router, right below), so a consumer can apply
## the SAME frame-index-recency gap check kink_angle_delta_deg's own
## _leg_trace_prev_kink_frame_index/LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES
## already use, rather than trusting an arbitrarily old entry -- see
## _leg_trace_oscillation_display_for_member's own header comment (this
## dict's only reader) for why the gating lives there instead of at this
## write site.
var _leg_trace_live_oscillation_frame_index_by_member: Dictionary = {}
## Threshold picked to sit comfortably above ordinary frame-to-frame
## floating-point/solver noise (sub-0.1deg on a settled rope, confirmed
## by eye against existing kink_angle_delta_deg CSV columns from past
## sessions) while still catching a real, visible multi-degree wobble --
## not derived from a formal bound the way WRAP_RELAXATION_MAX_SAMPLE_
## SPACING_METERS was, since no equivalent theorem exists for this
## question; disclosed as a judgment call, not a proven bound.
const LEG_TRACE_OSCILLATION_KINK_DELTA_THRESHOLD_DEG: float = 1.0
## Item #6 -- wide_axis_a_vote_fraction's own frame-to-frame delta, CSV/
## console column only (the HUD computes its own delta client-side from
## the always-on _live_wide_axis_vote_fraction_by_member above -- see
## hud_telemetry.gd's own comment for why). Same "keyed by leg_id,
## gap-checked via LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES, never explicitly
## pruned" pattern _leg_trace_prev_kink_angle_deg/_leg_trace_prev_kink_
## frame_index above already establish.
var _leg_trace_prev_wide_axis_vote_fraction: Dictionary = {}
var _leg_trace_prev_wide_axis_vote_fraction_frame_index: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 13, Item 2 -- tms_winch_speed's own
## REELING_IN-state rate.
##
## SUPERSEDED 2026-08-20. This used to be a hand-maintained mirror of
## rov_controller.gd's own TETHER_REEL_RATE_METERS_PER_SEC, because
## that was a plain const there and GDScript consts aren't exposed via
## .get() across scripts -- so the value had to be copied, with a
## standing warning that the two could silently drift apart. Reel-in
## rate is now an @export (tether_reel_rate_meters_per_sec, a SPEED
## CONTROLS panel slider), so the mirror is both unnecessary and
## actively WRONG: a pilot moving that slider would leave this frozen
## at 5.0 and the CSV would report a rate the winch is not using.
## Read reflectively instead, exactly as the PAYING_OUT branch already
## reads tether_pay_rate_meters_per_sec -- one convention, no mirror
## to keep in sync, and tms_winch_speed now reports the rate ACTUALLY
## in force on that frame in both winch directions. That fidelity is
## the whole point: it is what lets a future run vary the rate and so
## separate metres-of-cable from seconds-of-winch-motion (see
## TETHER_INVESTIGATION_LOG.md's own "M3 RESIDUE" section).
## LEG_TRACE_TRACKER_SPEC.md Stage 7 -- hud_run_elapsed_seconds. Mirrors
## hud_telemetry.gd's own _run_elapsed_seconds exactly (+= delta every
## frame, reset to 0.0 on the falling edge of RovState.docked), computed
## redundantly here rather than reading across a new tms.gd -> HUD
## dependency (see this stage's own spec section for why). _leg_trace_
## prev_docked is initialized from RovState.docked in _ready(), not a
## hardcoded literal -- matching hud_telemetry.gd's own _prev_docked
## initialization pattern exactly.
var _leg_trace_hud_run_elapsed_seconds: float = 0.0
var _leg_trace_prev_docked: bool = true
## LEG_TRACE_TRACKER_SPEC.md Stage 8 -- live_clearance_meters/
## live_clearance_member_name. Recomputed fresh every frame inside
## _log_leg_trace (see that call site's own comment on why a direct
## read of the cached live_clearance_meters member var would be
## one-frame-stale) -- declared here as member vars, same as every
## other Stage 6/7 tracker-only field, purely so _log_leg_trace_router
## (a different function than the one that computes these) can read
## the CURRENT frame's value without a new parameter threaded through
## every call site.
var _leg_trace_live_clearance_meters: float = INF
var _leg_trace_live_clearance_member_name: String = ""
## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- per-member counterpart to the
## two vars above (closes OPEN ITEM #5's scope gap: a penetrating
## member's own clearance no longer gets silently discarded just
## because a different, merely-near member's clearance happened to be
## numerically smaller the same frame). Same "compute redundantly, once
## per frame in _log_leg_trace, read directly from _log_leg_trace_router"
## pattern the two vars above already establish -- keyed by the exact
## _wrap_members "name" string. See LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES'
## own header comment below for why that const, not _wrap_members
## itself, drives CSV column order/naming.
var _leg_trace_live_clearance_by_member: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- fixed, scene-defined list of
## active _wrap_members "name" strings (parent+node, the exact same
## "%s %s" % [node.get_parent().name, node.name] construction
## _wrap_members' own discovery loop uses -- see that loop's own
## comment), used as the single shared ordering/naming source between
## the CSV header (_leg_trace_csv_header_string) and each frame's
## per-member live-clearance columns (_log_leg_trace_router) so the two
## can never drift apart. Hardcoded here rather than derived from
## _wrap_members at header-write time because the CSV header is written
## in _ready() BEFORE _wrap_members is populated (confirmed by reading
## _ready()'s own call order: the CSV file/header open at ~line 1566
## precedes the "structure_wrap_posts" group-discovery loop at ~line
## 1623). Matches scenes/main.tscn's own current "structure_wrap_posts"
## group membership exactly: 19 entries (TMS's own anchor-excluded
## BasePlatformCollision -- see _wrap_members' own anchor_inside_member
## check -- deliberately NOT included, since it never actually appears
## in _wrap_members at runtime either). Disclosed limitation, same class
## already flagged elsewhere in this file (the stale "12 entries"
## comments _update_live_clearance/_leg_trace_find_member carry): if a
## future scene change adds/removes/renames a wrap member, this list
## needs a matching manual update, or the new/renamed member's own
## per-member column will silently go missing/stale.
const LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES: PackedStringArray = [
	"ManifoldStructure BasePlatformCollision",
	"ManifoldStructure TopFrameCollision",
	"ManifoldStructure PostFrontLeftCollision",
	"ManifoldStructure PostFrontRightCollision",
	"ManifoldStructure PostBackLeftCollision",
	"ManifoldStructure PostBackRightCollision",
	"ManifoldStructure Valve5GuardCollision",
	"ManifoldStructure Valve6GuardCollision",
	"JacketStructure BasePlatformCollision",
	"JacketStructure TopPlatformCollision",
	"JacketStructure PostFrontLeftCollision",
	"JacketStructure PostFrontRightCollision",
	"JacketStructure PostBackLeftCollision",
	"JacketStructure PostBackRightCollision",
	"TMS TopFrameCollision",
	"TMS PostFrontLeftCollision",
	"TMS PostFrontRightCollision",
	"TMS PostBackLeftCollision",
	"TMS PostBackRightCollision",
]
## LEG_TRACE_TRACKER_SPEC.md Stage 19 -- segment-vs-box counterpart to
## the three point-based vars above: same "compute redundantly, once per
## frame in _log_leg_trace, read directly from _log_leg_trace_router"
## pattern, keyed by the same _wrap_members "name" string / driven by the
## same LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES const, but testing the 26
## rendered SEGMENTS between _rope_points rather than the points
## themselves -- closes the discrete-sampling blind spot the point-based
## columns above cannot see. _leg_trace_live_segment_clearance_segment_
## index has no point-based equivalent: a segment clearance needs its own
## index logged to identify which of the 26 segments produced the global
## minimum, since (unlike a point) a segment isn't self-locating from the
## clearance value alone.
var _leg_trace_live_segment_clearance_meters: float = INF
var _leg_trace_live_segment_clearance_member_name: String = ""
var _leg_trace_live_segment_clearance_segment_index: int = -1
var _leg_trace_live_segment_clearance_by_member: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 2 -- reseed_count/reseed_
## this_frame. Computed ONCE per frame in _log_leg_trace (not in _log_
## leg_trace_router, which runs twice per frame -- see that stage's own
## spec section for why a naive diff placed there would corrupt the
## second router's own row). -1 sentinel for _leg_trace_prev_reseed_
## count -- _reseed_count itself never legitimately goes negative, same
## "impossible real value as first-frame sentinel" convention this
## schema already uses elsewhere for different types.
var _leg_trace_prev_reseed_count: int = -1
var _leg_trace_reseed_this_frame: bool = false
## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 5 -- would_be_chosen_wide_
## axis_with_hysteresis shadow diagnostic. Member-keyed (NOT leg_id-keyed
## -- see that stage's own spec section for why), value is {"axis": int,
## "frame_index": int} so a member touched by multiple duplicate legs the
## same frame (DEFAULT's own known quirk) resolves once and every other
## leg row that frame reuses the cached result instead of re-deriving it
## against an already-this-frame-mutated "prior".
var _leg_trace_wide_axis_hysteresis_shadow: Dictionary = {}
## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 5's own shadow M -- see that
## stage's own spec section for the derivation (PLATE_TIEBREAK_HYSTERESIS_
## DESIGN.md Step 2's candidate 0.001, a fraction of path_direction_
## local's own magnitude, re-validated against real captured data before
## Item 8 decides whether to actually ship this value).
const WIDE_AXIS_HYSTERESIS_MARGIN_FRACTION: float = 0.001
## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- converged's own epsilon. Grepped
## for an existing solver convergence-epsilon before adding this (matches
## every prior stage's own "check before assuming" discipline) -- no such
## constant exists; the closest hits (phase1_converged/insert_converged
## in _try_remove_one_via_point/_bounded_plate_via_point_insertion) are a
## different concept entirely (via-point insert/remove decision logic,
## not iteration-residual convergence). Named/valued exactly as the spec
## names it (0.001m).
const LEG_TRACE_CONVERGENCE_EPSILON_METERS: float = 0.001
## Redundant, leg-trace-only shadow of last TRACED frame's _rope_points --
## same "compute redundantly, never touch shared state" rule Stage 1's
## _leg_trace_prev_rov_position already established, applied to the rope
## chain itself for Stage 4's implicit_verlet_velocity/tunneling_risk.
## Deliberately NOT reading the solver's own _rope_prev_points (which
## genuinely exists and holds a similar-sounding value) -- that array is
## updated mid-substep, multiple times per frame, and by the time this
## tracker's own hook runs (after every substep AND the safety pass) it
## only reflects the START of the LAST substep, not a clean "one frame
## ago" reference -- dividing by the full frame delta against that stale,
## partial-frame reference would be dimensionally inconsistent. A fresh,
## once-per-TRACED-frame shadow copy (matching rov_velocity's own full-
## frame-delta convention exactly) is the honest, consistent choice.
var _leg_trace_prev_rope_points: PackedVector3Array = PackedVector3Array()
var _leg_trace_prev_rope_points_valid: bool = false
## LEG_TRACE_TRACKER_SPEC.md Stage 5 -- redundant, leg-trace-only shadow
## state for insert_remove_reason/via_point_set_signature/[TRANSITION],
## all keyed by router name (String) so DEFAULT/NEW_SOLVER never collide.
## Deliberately NOT reading _prev_via_point_members/_prev_sag_aware_
## represented_members (the solver's OWN internal hysteresis state) for
## this tracker's own frame-to-frame diffing -- same "compute
## redundantly, never couple to shared internal state" rule Stage 1's
## _leg_trace_prev_rov_position/Stage 4's _leg_trace_prev_rope_points
## already established, applied here to avoid this tracker's own output
## silently changing meaning if those internal vars' own format/timing
## ever changes for reasons unrelated to this tracker.
var _leg_trace_prev_via_point_members: Dictionary = {}
var _leg_trace_prev_via_point_set_signature: Dictionary = {}
## Own redundant shadow of _phase_a_drop_grace_streak's own KEYS (a READ,
## never a write, of that real member var -- see is_grace_bridging's own
## comment at the call site for why reading it directly is correct here,
## unlike the two vars above) -- needed to tell "this member's grace
## window just expired" apart from "this member was removed outright,
## never graced at all" when it disappears, per router.
var _leg_trace_prev_grace_bridging_members: Dictionary = {}
## Own redundant shadow of _live_clearance_trigger_streak_member/_count
## (also a real, externally-readable pair of member vars) captured at the
## END of the LAST traced frame -- i.e. their value BEFORE this frame's
## find_taut_via_points_sag_aware call could have reset them. Needed
## because Phase C resets both to ""/0 immediately after firing (see that
## reset's own comment in the real code), so reading them AFTER this
## frame's call would always see the just-reset state, never the fired
## one -- this shadow is the only way to see "was Phase C's own trigger
## condition satisfied going INTO this call."
var _leg_trace_prev_live_clearance_streak_member: String = ""
var _leg_trace_prev_live_clearance_streak_count: int = 0
var _next_sag_log: float = 0.0
## Snapshot of _simulate_rope()'s own local gravity_multiplier/seed_sag/
## current-reading each call -- captured here purely so _log_sag_spread
## can print them alongside the resulting point spread. Live-gameplay
## report (2026-07-10): pilot paid tether out to 271m then flew closer
## with current varied 0-5, and reported the rendered tether staying a
## perfectly straight line throughout -- root-caused (see the removed
## ROPE_SAG_FLOOR_METERS/ROPE_SAG_CEILING_METERS/friends' own comment)
## to a span-only depth cap that made real paid-out slack irrelevant
## past a small budget, not a rendering bug -- these numbers are what
## let a future report like that distinguish "the simulation itself
## computed near-zero sag" from "the simulation computed healthy sag
## and the renderer just isn't showing it", the same distinction
## _log_sag_spread's own vertical-spread number was already built to
## make, just one level higher up the pipeline.
var _last_gravity_multiplier: float = 0.0
var _last_seed_sag: float = 0.0
var _last_current_strength: float = 0.0
var _last_current_direction_degrees: float = 0.0
var _last_direct_distance: float = 0.0
var _last_total_length: float = 0.0


func _ready() -> void:
	_rov = get_node(rov_path)
	_hud = get_node(hud_path)
	_tether_line = get_node(tether_line_path)
	_tether_mesh = ImmediateMesh.new()
	_tether_line.mesh = _tether_mesh
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()
	_flicker_trace_logging = "--flicker-trace" in OS.get_cmdline_user_args()
	_leg_trace_logging = "--leg-trace" in OS.get_cmdline_user_args()
	## LEG_TRACE_TRACKER_SPEC.md Stage 7 -- matches hud_telemetry.gd's own
	## _prev_docked initialization (set from RovState.docked in _ready(),
	## not a hardcoded literal) exactly.
	_leg_trace_prev_docked = RovState.docked
	## LEG_TRACE_TRACKER_SPEC.md "Verify-before-implementing," Sub-task
	## B-Part-1 (2026-08-07) -- ROPE_VELOCITY_DAMPING IS a real, distinct,
	## explicit velocity-damping coefficient (confirmed: applied every
	## substep to Verlet's own implicit velocity in _simulate_rope,
	## `implicit_velocity = (current_pos - _rope_prev_points[i]) *
	## substep_damping`, substep_damping = pow(ROPE_VELOCITY_DAMPING,
	## 1.0/ROPE_SUBSTEP_COUNT) -- entirely separate from the eased-pass
	## wrap-correction easing (a different mechanism, different code
	## path, different purpose). Printed ONCE here rather than as a
	## per-frame CSV column: ROPE_VELOCITY_DAMPING is a `const`, not an
	## `@export`/settable value, so it is IDENTICAL on every single frame
	## of every run -- a repeating CSV column holding the same constant
	## thousands of times would be pure noise, not diagnostic signal. A
	## genuinely ISOLATED "per-frame damping velocity/force removed,"
	## cleanly separated from the SAME frame's acceleration/correction
	## contributions, is NOT achievable from outside the solver without
	## inserting a read between the Verlet-predict line and the
	## acceleration-add line inside _simulate_rope's own substep loop --
	## exactly the kind of shared-solver-body edit the global rules
	## forbid, so it is NOT approximated here as a contaminated, possibly
	## misleading number. The exact coefficient (a verified fact, zero
	## estimation error) is the honest, useful thing to expose.
	if _leg_trace_logging:
		var substep_damping_factor: float = pow(ROPE_VELOCITY_DAMPING, 1.0 / float(ROPE_SUBSTEP_COUNT))
		print("[LEG_TRACE_DAMPING_COEFFICIENT] rope_velocity_damping=%.4f (per-frame, cumulative over %d substeps) substep_damping_factor=%.6f (per-substep) -- ROPE_VELOCITY_DAMPING is a compile-time const, not a live/settable value, so this is printed once at startup, not per-frame" % [ROPE_VELOCITY_DAMPING, ROPE_SUBSTEP_COUNT, substep_damping_factor])
	for user_arg in OS.get_cmdline_user_args():
		if user_arg.begins_with("--leg-trace-csv="):
			_leg_trace_csv_path = user_arg.substr(len("--leg-trace-csv="))
	if _leg_trace_csv_path != "":
		_leg_trace_csv_file = FileAccess.open(_leg_trace_csv_path, FileAccess.WRITE)
		if _leg_trace_csv_file != null:
			## Stage 2/3/4 columns APPENDED after every earlier stage's column --
			## each stage's own column set/order is unchanged
			## (LEG_TRACE_TRACKER_SPEC.md's own "additive, don't reorder/
			## rename what's already shipped" rule), so a Stage-1/2/3-only
			## CSV parser reading this Stage-4 file still finds every field
			## it expects at the same position. Stage 4's own correction_by_
			## pass is realized as TWO real columns (correction_pre_safety_
			## pass_magnitude, correction_safety_pass_magnitude), not the
			## three the spec names -- see _log_leg_trace_router's own header
			## comment for why the finer eased/margined/raw split is not
			## separable from outside the solver without editing shared
			## physics code, which the global rules forbid. hit_iteration_cap
			## is always "UNKNOWN" for the same class of reason -- see that
			## column's own header comment.
			## Stage 5 columns APPENDED after every earlier stage's column,
			## same additive rule as always. insert_remove_reason is
			## INFERRED (not a literal internal reason code -- see
			## _leg_trace_process_insert_remove_events' own header comment
			## for the full disclosure); is_grace_bridging is the STRING
			## "N/A" for DEFAULT (the spec's own words: "N/A for DEFAULT"),
			## not a fabricated true/false. blend_t (spec: optional, lower
			## priority) was skipped -- disclosed in this stage's own
			## commit/report, not silently omitted. Deferred-section columns
			## (Sub-task C): position_delta (zero-new-computation exposure of
			## the same raw_displacement Stage 4's own tunneling_risk/
			## implicit_verlet_velocity already derive from) and
			## estimated_current_acceleration_* (FRAME-level, not per-leg --
			## repeated on every row for one router/frame, since the real
			## solver applies current uniformly to every point; see that
			## field's own header comment for why "acceleration," not
			## "force," and why an EXACT redundant recomputation was possible
			## instead of the spec's own anticipated rough estimate).
			_leg_trace_csv_file.store_line(_leg_trace_csv_header_string())
			_leg_trace_csv_file.flush()
		else:
			push_warning("tms.gd: could not open leg-trace CSV at %s (error %d) -- this session will not be logged to CSV" % [_leg_trace_csv_path, FileAccess.get_open_error()])
	if _leg_trace_logging or _leg_trace_csv_file != null:
		_leg_trace_print_session_start()
	_base_platform_collision = get_node("BasePlatformCollision")
	_rov_rid = (_rov as CollisionObject3D).get_rid()
	_seabed_rid = (get_node(seabed_path) as CollisionObject3D).get_rid()
	_structure_collision_query = PhysicsShapeQueryParameters3D.new()
	_structure_collision_shape = SphereShape3D.new()
	_structure_collision_shape.radius = tether_tube_radius
	_structure_collision_query.shape = _structure_collision_shape
	_structure_collision_query.exclude = [_rov_rid, _seabed_rid]
	_structure_collision_query.collide_with_bodies = true
	_structure_collision_query.collide_with_areas = false

	## Auto-discovery (see _wrap_members' own comment) -- built once
	## here, not read live each frame, same "static, never moves after
	## scene load" assumption every other cached transform in this file
	## already makes. get_tree().get_nodes_in_group() only works once
	## this node is inside the tree, which _ready() already guarantees.
	for node in get_tree().get_nodes_in_group("structure_wrap_posts"):
		if node is CollisionShape3D and (node as CollisionShape3D).shape is BoxShape3D:
			var member_transform: Transform3D = (node as CollisionShape3D).global_transform
			var member_transform_inverse: Transform3D = member_transform.affine_inverse()
			var half_extents: Vector3 = ((node as CollisionShape3D).shape as BoxShape3D).size * 0.5
			## Excludes any member the tether's own ANCHOR point sits
			## inside (with ANCHOR_EXCLUSION_MARGIN_METERS of slop, not a
			## bare <= comparison -- the case this exists for is exactly
			## boundary-touching, not comfortably inside, so float
			## rounding on either side of the boundary can't be trusted
			## to land on the "excluded" side reliably without one).
			## Horizontal-member wrap-coverage task, 2026-07-15: adding
			## TMS's own BasePlatformCollision to this group made EVERY
			## tether calculation register a spurious detour around the
			## plate the tether is physically mounted to and starts
			## inside of -- confirmed via a plain, obstacle-free
			## --rope-test run reporting wrap_detour_length_meters >
			## direct distance, and confirmed this crosses the too-short
			## block's own threshold immediately on a fresh undock (2m
			## paid out, zero slack): detour_length 2.0506 > tether_length
			## 2.00, which would block ALL movement right after undocking
			## with no real obstacle anywhere nearby. A member enclosing
			## the anchor can never be a genuine routing obstacle for a
			## rope that starts inside it, so this is a permanent,
			## once-at-_ready() exclusion (the anchor -- this node's own
			## global position -- never moves during gameplay), not a
			## per-frame check. Only ever actually excludes TMS's own
			## BasePlatformCollision in practice, since every other
			## member (including Manifold's/Jacket's own base plates) sits
			## many meters from the anchor, which always lives at TMS.
			var anchor_local: Vector3 = member_transform_inverse * global_transform.origin
			var margined_half_extents: Vector3 = half_extents + Vector3.ONE * ANCHOR_EXCLUSION_MARGIN_METERS
			var anchor_inside_member: bool = (
				absf(anchor_local.x) <= margined_half_extents.x
				and absf(anchor_local.y) <= margined_half_extents.y
				and absf(anchor_local.z) <= margined_half_extents.z
			)
			if anchor_inside_member:
				continue
			## Plate-like/post-like classification (2026-07-15
			## wide-flat-plate edge-routing fix) -- see this task's own
			## root-cause report: a post (two axes small relative to the
			## third, e.g. TMS's own 0.1125/1.5/0.1125) only ever needs a
			## single-face push to clear a whole rope segment, since its
			## cross-section is small in every horizontal direction. A
			## plate (exactly ONE axis small relative to the other two,
			## e.g. Manifold's 1.75/0.15/1.75) does not -- its "face" is
			## enormous relative to its thickness, so pushing one point to
			## sit exactly on that face doesn't get the ROPE (the curve
			## around it) clear of the plate's much wider footprint.
			## Computed once here, not per-frame -- a member's shape never
			## changes after scene load, same assumption every other
			## cached field on this dict already makes. min_extent*3 <
			## BOTH other extents is a simple, scale-invariant test:
			## correctly classifies every member currently in the scene
			## (verified against TMS/Manifold/Jacket's actual post and
			## plate dimensions) without hand-tuning per structure.
			var extents_by_axis: PackedFloat32Array = PackedFloat32Array([half_extents.x, half_extents.y, half_extents.z])
			var thin_axis: int = 0
			for axis_index in range(1, 3):
				if extents_by_axis[axis_index] < extents_by_axis[thin_axis]:
					thin_axis = axis_index
			var min_extent: float = extents_by_axis[thin_axis]
			var other_extent_a: float = extents_by_axis[(thin_axis + 1) % 3]
			var other_extent_b: float = extents_by_axis[(thin_axis + 2) % 3]
			var is_plate_like: bool = min_extent * PLATE_ASPECT_RATIO_THRESHOLD < other_extent_a and min_extent * PLATE_ASPECT_RATIO_THRESHOLD < other_extent_b
			## "name" is display-only (live HUD clearance readout, see
			## live_clearance_member_name's own comment) -- parent
			## structure name + this collision node's own name, since
			## several structures reuse the same collision-node naming
			## ("TopFrameCollision" exists on both TMS and Manifold) and
			## the parent alone would be ambiguous between e.g. a
			## structure's base plate and top frame.
			_wrap_members.append({
				"transform": member_transform,
				"transform_inverse": member_transform_inverse,
				"half_extents": half_extents,
				"is_plate_like": is_plate_like,
				"thin_axis": thin_axis,
				"name": "%s %s" % [node.get_parent().name, node.name],
			})

	## LEG_TRACE_TRACKER_SPEC.md Stage 22 Steps 1-2 -- read-only
	## diagnostic, no routing/tie-break code touched. See _log_obstacle_
	## gap_diagnostic's own header comment for what this computes and
	## why.
	_log_obstacle_gap_diagnostic()

	## Unshaded -- depth_lighting_controller.gd darkens ambient/fog
	## with depth, which would otherwise dim an ordinary lit material's
	## default gray to near-invisible at any real depth, on top of an
	## ImmediateMesh line already being thin.
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = tether_color
	## Cull disabled rather than trusting the tube mesh's own winding
	## order (see _add_tube_triangles, currently unused -- see
	## _update_tether_visual) -- this project's sandbox can't render a
	## screenshot to visually confirm which side is front-facing, so
	## this is a deliberate belt-and-braces choice: a generated tube is
	## watertight and should already present an outward face
	## everywhere, but disabling culling costs nothing visible on a
	## fully-enclosed, unshaded, single-color mesh this thin and
	## guarantees no face silently disappears from some camera angle if
	## the winding is ever wrong. Left on even with the tube path
	## disabled since it's a no-op for a plain line strip and saves
	## re-adding it if/when the tube comes back.
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	_tether_line.material_override = material

	RovState.tms_anchor_transform = global_transform


## LEG_TRACE_TRACKER_SPEC.md Stage 22 ("OPEN ITEM #6 design proposal:
## taut-string/elastic-band path tightening") section 2's own "concrete,
## proposed verification step": computes the TRUE governing sample-
## spacing input for STON's own Theorem 3 (spacing <= half the minimum
## gap) -- not just the thinnest SINGLE _wrap_members box (the "known
## thinnest single obstacle" proxy figure that section's own table
## already tabulates, 0.225m/TMS post-or-plate), but the smallest real
## surface-to-surface gap between any TWO DISTINCT members. A single-
## obstacle-thickness figure cannot see a case like a post sitting close
## beneath a wide plate, where the governing bound is set by the GAP
## between two members, not by how thin either one is on its own.
##
## READ-ONLY / DIAGNOSTIC ONLY -- Stage 22 Steps 1-2's own explicit scope.
## Mirrors this branch's own established diagnostic pattern (Stage
## 8/9/17/19, the miter-joint diagnostic): a pure, redundant
## recomputation over already-populated _wrap_members that touches no
## solver/routing/tie-break code. Does not call, is not called by, and
## shares no state with _find_via_points or _first_crossing_in_segment
## (grepped for before commit -- neither name appears in this function).
## Runs exactly ONCE, from the end of _ready(), immediately after
## _wrap_members' own population loop above -- console-only output (same
## "print once at activation, cost nothing ongoing" precedent as
## _leg_trace_print_session_start), no new CSV column, because unlike
## the Stage 8/9/17/19 per-frame clearance figures, obstacle-to-obstacle
## gap is static scene geometry that cannot change frame to frame, so a
## per-row CSV column would just repeat the same numbers forever.
##
## EXACT, not an approximation -- for AXIS-ALIGNED members only. Every
## structure_wrap_posts node's own transform AND every one of TMS's/
## ManifoldStructure's/JacketStructure's own root transforms use an
## identity Basis (translation-only) in the actual scene as authored
## (scenes/main.tscn, confirmed by reading every one of the 20 relevant
## transform lines directly before writing this, not assumed) -- so
## every _wrap_members entry's world-space box IS its own AABB, and two
## axis-aligned boxes' true minimum surface distance is the closed-form
## per-axis formula used below (no rotated-OBB edge-edge case exists to
## miss for boxes that are actually axis-aligned). This is checked per
## pair via basis.is_equal_approx(IDENTITY), not silently assumed: a
## member added later with real rotation would make this diagnostic
## under-scoped for that pair, so it logs a warning and skips that
## pair's own gap figure rather than reporting a number that could be
## silently wrong.
##
## Deliberately NOT plain corner-sampling (testing each of box A's 8
## corners against box B via the existing _point_to_box_clearance, and
## vice versa) despite that function already existing and being reused
## by nearly everything else in this file -- corner-sampling alone is
## NOT exact for two axis-aligned boxes whose footprints are nested
## rather than merely offset (e.g. a narrow post's small footprint
## sitting entirely inside a wide plate's footprint, offset only along
## the vertical axis -- exactly TMS's/Manifold's/Jacket's own actual
## post-under-plate geometry). In that configuration NONE of either
## box's corners sit anywhere near the other box's nearest face -- the
## true closest points lie in the interior of a face, nowhere near a
## vertex -- so corner-sampling would report a large, WRONG, dangerously
## optimistic gap for exactly the member pairs most likely to be
## geometrically tight. The explicit per-axis-then-combine formula below
## has no such blind spot for axis-aligned boxes.
##
## JOINED_MEMBER_GAP_THRESHOLD_METERS (Stage 22 Step 2) -- Step 1's own
## first run of this function surfaced a real finding the section 2
## proposal text didn't anticipate: 22 of the 171 pairs come back at
## EXACTLY 0.0000m, and every one of them is a direct structural joint
## (a post meeting the plate it physically supports, a valve guard
## meeting its mounting post) -- not an open corridor the tether could
## ever need to route through. Folding those into the "governing
## corridor gap" minimum makes it degenerate (half of 0.0000m =
## 0.0000m, an unusable spacing bound). This threshold formalizes the
## exclusion Step 1's own report already did by eyeball: any pair whose
## gap is below it is classified JOINED -- still computed and printed
## in full below, just excluded from the non-joined minimum. 0.05m is
## chosen with a large margin on both sides for THIS scene as currently
## authored, not a generic constant: every real joined pair measures
## 0.0000m exactly (float-exact, not near-zero -- these are literally
## touching/overlapping boxes by construction) and the smallest real
## corridor is 0.7600m, so there is a 15x gap between "largest joined
## reading" and "smallest genuine corridor" for this threshold to sit
## inside -- no risk of misclassifying a real narrow corridor at
## current scene scale. Would need re-deriving, not just reused
## unchanged, if a future member is ever added whose real corridor gap
## could plausibly fall under ~0.05m.
const JOINED_MEMBER_GAP_THRESHOLD_METERS: float = 0.05
func _log_obstacle_gap_diagnostic() -> void:
	var pair_gaps: Array[Dictionary] = []
	var skipped_pairs: int = 0
	for i in range(_wrap_members.size()):
		for j in range(i + 1, _wrap_members.size()):
			var member_a: Dictionary = _wrap_members[i]
			var member_b: Dictionary = _wrap_members[j]
			var transform_a: Transform3D = member_a["transform"]
			var transform_b: Transform3D = member_b["transform"]
			if not transform_a.basis.is_equal_approx(Basis.IDENTITY) or not transform_b.basis.is_equal_approx(Basis.IDENTITY):
				skipped_pairs += 1
				push_warning("tms.gd: obstacle-gap diagnostic skipped non-axis-aligned pair \"%s\" / \"%s\" -- exact axis-aligned formula does not apply to a rotated member" % [member_a["name"], member_b["name"]])
				continue
			var half_a: Vector3 = member_a["half_extents"]
			var half_b: Vector3 = member_b["half_extents"]
			var min_a: Vector3 = transform_a.origin - half_a
			var max_a: Vector3 = transform_a.origin + half_a
			var min_b: Vector3 = transform_b.origin - half_b
			var max_b: Vector3 = transform_b.origin + half_b
			## Per-axis separation: positive only where the two boxes'
			## own projections onto that axis don't overlap; 0.0 where
			## they do (that axis contributes nothing to the gap, exactly
			## the standard AABB-vs-AABB minimum-distance formula).
			var gap_x: float = maxf(maxf(min_a.x - max_b.x, min_b.x - max_a.x), 0.0)
			var gap_y: float = maxf(maxf(min_a.y - max_b.y, min_b.y - max_a.y), 0.0)
			var gap_z: float = maxf(maxf(min_a.z - max_b.z, min_b.z - max_a.z), 0.0)
			var gap: float = Vector3(gap_x, gap_y, gap_z).length()
			pair_gaps.append({
				"pair": "%s <-> %s" % [member_a["name"], member_b["name"]],
				"gap": gap,
				"joined": gap < JOINED_MEMBER_GAP_THRESHOLD_METERS,
			})
	pair_gaps.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return (a["gap"] as float) < (b["gap"] as float))
	print("[OBSTACLE_GAP_DIAGNOSTIC] Stage 22 Step 2 -- %d member pairs tested, %d skipped (non-axis-aligned), joined-pair threshold=%.4fm" % [pair_gaps.size(), skipped_pairs, JOINED_MEMBER_GAP_THRESHOLD_METERS])
	var joined_count: int = 0
	for entry in pair_gaps:
		var joined: bool = entry["joined"] as bool
		if joined:
			joined_count += 1
		print("[OBSTACLE_GAP_DIAGNOSTIC] gap=%.4fm %s: %s" % [entry["gap"] as float, "JOINED" if joined else "corridor", entry["pair"]])
	## Non-joined minimum -- pair_gaps is already sorted ascending, so
	## this is the first entry NOT tagged joined, not a second full scan
	## needing its own sort.
	var non_joined_min_entry: Dictionary = {}
	for entry in pair_gaps:
		if not (entry["joined"] as bool):
			non_joined_min_entry = entry
			break
	print("[OBSTACLE_GAP_DIAGNOSTIC] %d of %d pairs classified JOINED (direct structural connection, excluded from corridor minimum)" % [joined_count, pair_gaps.size()])
	if not non_joined_min_entry.is_empty():
		var min_gap: float = non_joined_min_entry["gap"] as float
		## 0.225m is this scene's own thinnest SINGLE _wrap_members box
		## (Stage 22 section 2's own table, TMS post/plate) -- compared
		## directly here so the console output states, without requiring
		## a second manual step, which of the two candidate bounds
		## (thinnest single obstacle vs. tightest NON-JOINED obstacle-
		## to-obstacle gap) actually governs, per that section's own
		## "whichever is smaller" framing.
		var thinnest_single_obstacle_meters: float = 0.225
		var governing_meters: float = minf(min_gap, thinnest_single_obstacle_meters)
		print("[OBSTACLE_GAP_DIAGNOSTIC] MINIMUM non-joined (real corridor) obstacle-to-obstacle gap: %.4fm (%s)" % [min_gap, non_joined_min_entry["pair"] as String])
		print("[OBSTACLE_GAP_DIAGNOSTIC] governing figure = min(thinnest single obstacle %.4fm, tightest non-joined obstacle-to-obstacle gap %.4fm) = %.4fm -> Theorem 3 sample-spacing bound (half of governing) = %.4fm" % [thinnest_single_obstacle_meters, min_gap, governing_meters, governing_meters * 0.5])
	else:
		push_warning("tms.gd: obstacle-gap diagnostic found NO non-joined pairs -- every tested pair classified JOINED, cannot compute a corridor minimum")


## Single source of truth for the leg-trace CSV header -- used by both
## _ready() (launch-time --leg-trace-csv=) and _toggle_leg_trace_logging
## (the runtime F9 toggle) so the two file-opening call sites can never
## drift apart on column set/order. See _ready()'s own long comment
## block above (Stage 2-5 columns) for the header's own history; this
## function is a pure extraction of that literal, not a new column
## change.
func _leg_trace_csv_header_string() -> String:
	var base_header: String = "router,leg_id,frame_index,elapsed_time_seconds,current_strength,current_direction_degrees,rov_velocity_x,rov_velocity_y,rov_velocity_z,rov_velocity_magnitude,member_id,via_point_world_x,via_point_world_y,via_point_world_z,via_point_local_x,via_point_local_y,via_point_local_z,boundary_classification,penetration_depth_meters,leg_straight_line_distance,leg_allocated_length,tension_deficit,entry_angle_deg,departure_angle_deg,kink_angle_deg,kink_nearest_sample_index,collision_normal_dot,margin_to_threshold,physics_dt,solver_iteration_count,max_correction_this_iteration,converged,hit_iteration_cap,leg_correction_magnitude,correction_pre_safety_pass_magnitude,correction_safety_pass_magnitude,implicit_verlet_velocity_x,implicit_verlet_velocity_y,implicit_verlet_velocity_z,implicit_verlet_velocity_magnitude,tunneling_risk_displacement_meters,tunneling_risk_thinnest_dimension_meters,tunneling_risk_ratio,segment_residual_error_meters,segment_overstretch_pct,via_point_set_signature,insert_remove_reason,is_grace_bridging,grace_remaining_ms,contact_multiplicity,cumulative_correction_applied_x,cumulative_correction_applied_y,cumulative_correction_applied_z,cumulative_correction_applied_magnitude,position_delta_x,position_delta_y,position_delta_z,position_delta_magnitude,estimated_current_acceleration_x,estimated_current_acceleration_y,estimated_current_acceleration_z,estimated_current_acceleration_magnitude,kink_angle_delta_deg,kink_angle_oscillation_range_deg,hud_run_elapsed_seconds,live_clearance_meters,live_clearance_member_name,live_clearance_surface_meters,wide_axis_a_margin,wide_axis_b_margin,margin_difference,chosen_wide_axis,path_along_wide_axis_a,path_along_wide_axis_b,rov_position_x,rov_position_y,rov_position_z,rov_heading_deg,rov_pitch_deg,rov_roll_deg,tms_commanded_tether_length_meters,tms_payout_state,tms_winch_speed,margin_x,margin_y,margin_z,leg_allocated_length_delta,total_allocated_length_all_legs,length_conservation_error,hud_worst_clearance_meters,hud_worst_clearance_member,hud_worst_clearance_elapsed_seconds,kink_angle_deg_pre_substep,kink_angle_deg_post_substep,reseed_count,reseed_this_frame,would_be_chosen_wide_axis_with_hysteresis,command_line_args"
	## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- one live_clearance_meters__
	## <sanitized_member_name> column per LEG_TRACE_PER_MEMBER_CLEARANCE_
	## NAMES entry, built from that single shared const so this header can
	## never drift out of order/name-sync with _log_leg_trace_router's own
	## per-member row values below.
	var per_member_header_columns: PackedStringArray = PackedStringArray()
	for leg_trace_header_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
		per_member_header_columns.append("live_clearance_meters__%s" % _leg_trace_sanitize_member_name_for_header(leg_trace_header_member_name))
	## LEG_TRACE_TRACKER_SPEC.md Stage 19 -- one live_segment_clearance_
	## meters__<sanitized_member_name> column per LEG_TRACE_PER_MEMBER_
	## CLEARANCE_NAMES entry (same shared const/order as the Stage 17
	## columns above), plus the 3 global columns (value, member name,
	## segment index) -- same "single shared const drives header/row
	## order" discipline Stage 17's own comment above already documents.
	var per_member_segment_header_columns: PackedStringArray = PackedStringArray()
	for leg_trace_header_segment_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
		per_member_segment_header_columns.append("live_segment_clearance_meters__%s" % _leg_trace_sanitize_member_name_for_header(leg_trace_header_segment_member_name))
	## OPEN ITEM #5 miter-joint diagnostic (task: "Miter-joint diagnostic
	## (READ-ONLY, additive only)", 2026-08-11) -- appended at the very
	## end rather than interleaved into base_header, so no existing
	## column's own fixed index shifts for any prior session's analysis
	## tooling. See _log_leg_trace_router's own computation site (right
	## after kink_angle_deg) for the full design rationale.
	##
	## Item #6 live-flight-test HUD diagnostics (2026-08-11) --
	## wide_axis_a_vote_fraction/wide_axis_a_vote_fraction_delta/
	## wide_axis_selected_side. FIXES the stale Stage 10 columns above
	## (chosen_wide_axis/path_along_wide_axis_a/path_along_wide_axis_b --
	## see that block's own "STAGE 22 DISCLOSED LIMITATION" comment in
	## _log_leg_trace_router, which flagged these as no longer describing
	## what the live routing actually does since Stage 22's dense-vote
	## mechanism replaced the old shared-direction tie-break). The old
	## columns are left in place, unrenamed -- removing/renaming an
	## existing CSV column would break any prior session's own analysis
	## tooling column-index assumptions, same reasoning the miter-joint
	## columns' own append-only placement already established -- these
	## new ones are the columns to actually trust going forward. Also
	## appended at the very end for the same reason.
	##
	## TETHER_INVESTIGATION_LOG.md gap (tooling task, 2026-08-12) --
	## correction_local_dominant_axis/correction_local_dominant_axis_flip,
	## columns 146/147, appended after the existing 145 for the same
	## "never shift an existing index" reason as every prior append above.
	## See _live_correction_dominant_axis_by_member's own header comment
	## (near the wide_axis_a_vote_fraction dicts) for what these mean and
	## _log_leg_trace_router's own computation site (right after the
	## vote_fraction/selected_side block) for the row-side logic.
	##
	## Perf-trace tooling (2026-08-12) -- perf_thruster_force_usec,
	## perf_camera_update_usec, perf_hud_update_usec,
	## perf_terrain_collision_usec, perf_tether_mesh_rebuild_usec,
	## perf_csv_flush_usec, columns 148-153, appended after the existing
	## 147 for the same reason. DIAGNOSTIC-ONLY, additive, never read by
	## routing/correction logic -- see RovState.perf_thruster_force_usec's
	## own declaring comment for what each measures and
	## _log_leg_trace_router's own computation site for the row-side
	## logic, including the one-row lag disclosed there for
	## perf_csv_flush_usec specifically. All 6 are -1.0 (not a real
	## microsecond count) whenever --tether-debug was not active for a
	## given row.
	return base_header + "," + ",".join(per_member_header_columns) + "," + ",".join(per_member_segment_header_columns) + ",live_segment_clearance_meters,live_segment_clearance_member_name,live_segment_clearance_segment_index,miter_extension_meters,miter_adjusted_clearance_meters,miter_crosses_zero,wide_axis_a_vote_fraction,wide_axis_a_vote_fraction_delta,wide_axis_selected_side,correction_local_dominant_axis,correction_local_dominant_axis_flip,perf_thruster_force_usec,perf_camera_update_usec,perf_hud_update_usec,perf_terrain_collision_usec,perf_tether_mesh_rebuild_usec,perf_csv_flush_usec,rope_span_point_count,rope_arc_length_meters,rope_chord_length_meters,rope_arc_chord_ratio,rope_max_sagitta_meters,rope_max_segment_angle_deg,rope_inflection_count,rope_total_turning_deg"


## Runtime keyboard toggle for the leg-trace tracker (toggle_leg_trace_
## logging, F9 -- see project.godot's own [input] entry for why that
## key was picked: every letter/digit key on the left+right hand is
## already bound to something else in this project, so a function key,
## nowhere near WASD-style flight input or the many right-hand utility
## keys already in use, was the only genuinely free, hard-to-fumble
## choice). Lets logging be started/stopped DURING a flight instead of
## only via the launch-time --leg-trace/--leg-trace-csv= flags.
##
## Design (real file I/O, not pure display, so handled with the same
## care as any other runtime-behavior change):
##   - OFF -> ON with no CSV path currently set (a cold launch with
##     neither flag, OR a re-toggle after a previous OFF -- see below,
##     OFF always clears the path): auto-generates a timestamped path
##     under user:// (Godot's own per-user data directory -- there is
##     no other "sensible default location" convention already
##     established elsewhere in this project to reuse, and user:// is
##     the standard Godot-native choice for a runtime-generated file
##     with no operator-supplied path) and opens a NEW file there.
##   - OFF -> ON with a CSV path already set but no file handle open
##     (the one real way this happens: --leg-trace-csv=<path> was
##     passed at launch but FileAccess.open failed there -- see the
##     push_warning branch above in _ready() -- so _leg_trace_csv_path
##     survived the failed attempt but _leg_trace_csv_file stayed
##     null): reuses that SAME path, retrying the operator's own
##     requested location rather than silently substituting a generated
##     one.
##   - Both cases above are one branch, keyed on `_leg_trace_csv_path ==
##     ""` below -- "auto-generate" and "reuse the launch path" differ
##     only in whether that var already holds something.
##   - ON -> OFF: flush()s and drops the FileAccess reference.
##     FileAccess is RefCounted, so releasing the last reference closes
##     the underlying handle -- the SAME implicit-close mechanism this
##     file already relied on everywhere else (there is no dedicated
##     .close() call anywhere in tms.gd; every existing write site
##     already just flush()es after each row/header and lets the
##     RefCounted lifetime handle the rest). The flush() immediately
##     before is redundant with the flush() already done after every
##     row/header write, but cheap and removes any doubt. Also clears
##     _leg_trace_csv_path -- not cosmetic: hud_telemetry.gd's
##     _update_leg_trace_status_readout gates its "ACTIVE" display on
##     `_leg_trace_csv_path != ""`, not on the file handle, so leaving a
##     stale non-empty path here would make the HUD keep reporting
##     ACTIVE with a path to a file no longer being written.
##   - Re-toggling ON after an OFF: because OFF (above) always clears
##     _leg_trace_csv_path, the next ON unconditionally falls into the
##     auto-generate branch and gets a brand-new timestamp -- never
##     appends to or overwrites a previous session's CSV.
##   - The existing HUD indicator needs no changes to reflect this
##     immediately: hud_telemetry.gd's _update_leg_trace_status_readout
##     already re-reads _leg_trace_logging/_leg_trace_csv_path fresh via
##     _tms.get(...) every frame (confirmed by reading that function),
##     the same live-poll convention _process's own toggle_taut_solver_
##     drive (Q) handling below already established for a different
##     runtime toggle.
func _toggle_leg_trace_logging() -> void:
	if _leg_trace_logging or _leg_trace_csv_file != null:
		if _leg_trace_csv_file != null:
			_leg_trace_csv_file.flush()
			_leg_trace_csv_file = null
		_leg_trace_logging = false
		_leg_trace_csv_path = ""
		print("[LEG_TRACE_RUNTIME_TOGGLE] logging OFF")
		return
	if _leg_trace_csv_path == "":
		_leg_trace_csv_path = "user://leg_trace_runtime_%d.csv" % Time.get_unix_time_from_system()
	_leg_trace_csv_file = FileAccess.open(_leg_trace_csv_path, FileAccess.WRITE)
	if _leg_trace_csv_file != null:
		_leg_trace_csv_file.store_line(_leg_trace_csv_header_string())
		_leg_trace_csv_file.flush()
		print("[LEG_TRACE_RUNTIME_TOGGLE] logging ON -> %s" % _leg_trace_csv_path)
	else:
		push_warning("tms.gd: could not open leg-trace CSV at %s (error %d) -- this session will not be logged to CSV" % [_leg_trace_csv_path, FileAccess.get_open_error()])
	_leg_trace_logging = true
	_leg_trace_print_session_start()


## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 3 -- absolute wall-clock
## session-start timestamp, console-only, NO new CSV column (see this
## stage's own spec section for why: a per-row timestamp would either be
## redundant with elapsed_time_seconds or risk a naive CSV reader
## mistaking a leading comment line for the header). Time.get_unix_time_
## from_system() is ALREADY used elsewhere in this exact file (the
## runtime-toggle CSV filename itself, _toggle_leg_trace_logging above) --
## not a new API introduced by this stage. Printed once per activation
## (launch-time _ready() and the runtime F9 toggle's own "turning ON"
## branch both call this), not once per frame, so it costs nothing
## ongoing.
func _leg_trace_print_session_start() -> void:
	var unix_time: float = Time.get_unix_time_from_system()
	var datetime_utc: String = Time.get_datetime_string_from_unix_time(int(unix_time), true)
	var csv_path_label: String = _leg_trace_csv_path if _leg_trace_csv_path != "" else "console-only"
	print("[LEG_TRACE_SESSION_START] unix_time=%.3f datetime_utc=%s csv_path=%s" % [unix_time, datetime_utc, csv_path_label])


func _process(delta: float) -> void:
	## LIVE GUI TESTING (tether-taut-route-solver) -- toggle_taut_solver_
	## drive (Q) flips taut_solver_drive_visible_rope at runtime, so which
	## router feeds the visible rope can be switched mid-flight without
	## touching the editor -- same "poll every frame, no signal" pattern
	## _update_base_platform_collision below already uses for RovState.
	## docked. Only has any observable effect once taut_solver_parallel_
	## enabled is ALSO on (see that export's own comment) -- pressing Q
	## with the master switch off just flips a var nothing reads yet,
	## harmless either way.
	if Input.is_action_just_pressed("toggle_taut_solver_drive"):
		taut_solver_drive_visible_rope = not taut_solver_drive_visible_rope
	## Stage 12 runtime leg-trace toggle (F9) -- see
	## _toggle_leg_trace_logging's own header comment for the full
	## design. Same "poll Input.is_action_just_pressed in this same
	## per-frame _process" convention as toggle_taut_solver_drive
	## immediately above.
	if Input.is_action_just_pressed("toggle_leg_trace_logging"):
		_toggle_leg_trace_logging()
	_update_tether_visual(delta)
	_update_base_platform_collision()


## See BASE_PLATFORM_CLEAR_RADIUS_METERS' own comment for why
## BasePlatformCollision can't just stay enabled: the ROV's own dock
## point sits inside its volume, so a naive always-on collider would
## leave the ROV overlapping solid geometry the instant it unfreezes on
## undock. Polled every frame here rather than driven off a
## dock/undock event, since RovState exposes docked as a plain bool
## with no signal, and this project's own convention (see
## rov_controller.gd's _apply_tether_system, speed_control_panel.gd's
## reflection-based wiring) already leans on cheap per-frame polling
## over event plumbing for exactly this kind of state.
func _update_base_platform_collision() -> void:
	var distance: float = _rov.global_position.distance_to(global_position)
	_base_platform_collision.disabled = RovState.docked or distance < BASE_PLATFORM_CLEAR_RADIUS_METERS


## Entry point for the tether's visual line -- everything in this
## function (slack/length math, visibility, feeding the mesh) is what
## stays put if the rope simulation is ever swapped for something more
## sophisticated still. _simulate_rope() below is the part a future
## upgrade would replace: it only cares about two endpoints, a target
## chain length, and a timestep, not tether length, docking state, or
## anything else this script tracks.
func _update_tether_visual(delta: float) -> void:
	## _tether_line sits at TMS's own origin (see scenes/main.tscn --
	## no local offset of its own), so in its local space the anchor is
	## simply the zero vector and the ROV is just its offset from the
	## anchor -- no world/local conversion needed either.
	var offset: Vector3 = _rov.global_position - global_position
	var distance: float = offset.length()

	if distance < MIN_VISIBLE_LENGTH:
		_tether_line.visible = false
		## No rope this frame (docked/near-dock) -- reset rather than
		## leave the live clearance readout stuck showing a stale value
		## from before docking.
		live_clearance_meters = INF
		live_clearance_member_name = ""
		return
	_tether_line.visible = true

	## The chain's target length is tether_length_meters, not the
	## direct distance -- the extra length beyond what a taut line
	## needs is exactly what the simulation drapes into visible slack.
	## Defensively floored at distance (rather than trusting
	## tether_length_meters alone) so a stale/lagging value can never
	## request a chain shorter than the gap it has to span, which would
	## leave the constraint solver fighting a target it can't reach.
	var total_length: float = maxf(RovState.tether_length_meters, distance)
	_last_direct_distance = distance
	_last_total_length = total_length
	var points: PackedVector3Array = _simulate_rope(Vector3.ZERO, offset, total_length, distance, delta)
	_update_live_clearance(points)

	if _tether_debug_logging:
		_log_sag_spread(points)

	## Tube rendering RE-ENABLED -- the "huge, rigid, oversized,
	## zero-sag straight beam" reported against the original tube
	## version turned out to be a reaction-speed bug in the rope
	## simulation itself (see ROPE_RESEED_SLACK_DELTA_METERS), proven
	## by the fact that the same flat-seeded-then-stuck sag showed up
	## identically with the plain PRIMITIVE_LINE_STRIP this temporarily
	## fell back to -- not something specific to the tube-building
	## code. _add_tube_triangles/_tube_ring were also hardened with a
	## parallel-transport basis (frame-continuity between consecutive
	## rings) since a naive independent-per-ring basis was a real,
	## if unconfirmed, risk factor while the actual bug was still
	## unidentified. tether_tube_radius now defaults to a modest 0.05m
	## (down from the original 0.15m reported as ~50% too large) and
	## stays an Inspector-tunable @export for further live adjustment.
	## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
	## _perf_tether_mesh_rebuild_usec's own declaring comment. This is the
	## length-scaling render-mesh-rebuild cost already identified (READ-
	## ONLY) two log entries ago -- timed directly now instead of
	## estimated from vertex-add call counts.
	var _perf_mesh_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
	_tether_mesh.clear_surfaces()
	_tether_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	_add_tube_triangles(points)
	_tether_mesh.surface_end()
	if _tether_debug_logging:
		_perf_tether_mesh_rebuild_usec = float(Time.get_ticks_usec() - _perf_mesh_t0)


## READ-ONLY diagnostic (tether-hard-pivot-autofix, live tether-clearance
## HUD readout task) -- computes the minimum distance from every FREE
## rope point (anchor/end excluded, same range(1, size-1) convention
## _debug_rope_test.gd's own _compute_obstacle_penetration and
## _apply_structure_collision both already use) to the nearest
## _wrap_members surface, and stores it in live_clearance_meters/
## live_clearance_member_name for hud_telemetry.gd to poll. Deliberately
## does NOT return anything the caller acts on, does NOT write to
## _rope_points or any var the physics/routing/correction passes read,
## and runs strictly AFTER _simulate_rope has already produced this
## frame's final `points` -- reading, not participating in, this
## frame's simulation. Scoped to _wrap_members (the 12 thin members the
## whole via-point/correction system already tracks) rather than the
## broader set of dense structure colliders _apply_structure_collision
## also pushes out of -- the same scope _compute_obstacle_penetration
## itself was always limited to (a single member at a time, in its
## case), and the natural "obstacle" set for a tether-specific readout.
func _update_live_clearance(points: PackedVector3Array) -> void:
	var min_clearance: float = INF
	var closest_member_name: String = ""
	for i in range(1, points.size() - 1):
		var point_world: Vector3 = global_transform * points[i]
		for member in _wrap_members:
			var local_point: Vector3 = (member["transform_inverse"] as Transform3D) * point_world
			var result: Dictionary = _point_to_box_clearance(local_point, member["half_extents"])
			var clearance: float = result["clearance"]
			if clearance < min_clearance:
				min_clearance = clearance
				closest_member_name = member["name"]
	live_clearance_meters = min_clearance
	live_clearance_member_name = closest_member_name


## LIVE GUI TESTING (tether-taut-route-solver) -- parallel-solver
## counterpart to _update_live_clearance above. That function measures
## clearance against the ROPE'S OWN ACTUAL, already-corrected points
## (_rope_points, post safety-pass); this one measures clearance against
## the PARALLEL SOLVER'S OWN REFERENCE CURVE instead -- i.e. what the
## new router's route/sag decision would look like BEFORE any live per-
## segment correction ever touches it, the same thing _find_via_points'
## own reference_curve represents for the default router (see
## _simulate_rope's own reference_curve local). Deliberately does NOT
## read _rope_points and does NOT write anything _simulate_rope's own
## physics/routing/correction passes read -- purely a second, parallel
## "what would this route look like" readout, exactly like
## live_clearance_meters is for the default one. Solves Layer 2
## (_compute_piecewise_split_multi/_solve_piecewise_catenary_multi) fresh
## here, same as the comparison harness (--rope-test-taut-solver-shape-
## compare) already does headlessly -- this is the live-GUI equivalent of
## that same read, not a new computation path.
##
## BUG FOUND AND FIXED while building this (tether-taut-route-solver,
## live-GUI-testing task): _point_to_box_clearance's own "clearance"
## field is ALREADY signed (negative = penetrating -- see that
## function's own code), so this reads it completely unmodified, exactly
## as _update_live_clearance above already does. An EARLIER version of
## the comparison harness's own equivalent helper
## (_debug_rope_test.gd's _min_clearance) re-negated this value whenever
## penetrating was true, flipping a real penetration to read as a
## positive, safe-looking number -- found and fixed as part of this same
## task, before this new live readout could inherit the same bug. See
## this task's own report for the full disclosure, including what it
## revealed once fixed (both routers' own reference curves DO dip
## negative at some sampled moments in current-bearing scenarios -- this
## is exactly why _apply_wrap_safety_pass exists and stays untouched
## regardless of which router is active, not a new problem this task
## introduces).
## EXACT crossing check added (tether-taut-route-solver, exact-
## intersection task) -- this is the function that actually produced the
## live flight test's own reported parallel_clearance numbers, including
## the negative-while-default-stayed-positive instances that motivated
## this task. Per LEG of the polyline, per member, CatenarySolver.
## leg_crosses_box_exact (see that function's own header comment for the
## full plane-clip + bisection algorithm) tests the leg's exact closed-
## form catenary shape directly against the box -- never discretizing it
## into samples first, so a confirmed crossing here is a REAL, exact
## penetration, not a sampling artifact, and a confirmed-clear leg/member
## pair genuinely never crosses anywhere along its own continuous domain.
##
## Scope, stated plainly (see this branch's own report for the full
## reasoning): the exact test settles the CROSSING/negative-vs-positive
## DECISION exactly -- that is the actual defect this task fixes, per
## the live flight test's own finding. It does NOT attempt to find the
## single deepest point of penetration when a crossing IS confirmed
## (entry_clearance below is read at the exact confirmed ENTRY point,
## a real negative number, not necessarily the most-negative point along
## the whole penetrating region) -- and for a leg/member pair the exact
## test confirms is genuinely clear everywhere, this function falls back
## to the OLD sampled-curve min-distance approach (still built from
## _solve_piecewise_catenary_multi's own curve, unchanged) to produce a
## continuous "how much margin" reading, since precision of an ALREADY-
## exactly-confirmed-clear margin was never what tonight's finding was
## about.
func _update_parallel_taut_clearance(anchor: Vector3, end: Vector3, total_length: float, reference_force: Vector3) -> void:
	if not _parallel_taut_result.get("found", false):
		_parallel_taut_clearance_meters = INF
		_parallel_taut_clearance_member_name = ""
		return
	var result: Dictionary = _compute_taut_route_clearance(anchor, end, total_length, reference_force, _parallel_taut_result["via_points"])
	_parallel_taut_clearance_meters = result["clearance"]
	_parallel_taut_clearance_member_name = result["member_name"]


## DEFAULT-router counterpart to _update_parallel_taut_clearance above --
## added (both-routers-always-computed task, tether-taut-route-solver) to
## close the gap that task's own report flagged: _find_via_points (the
## default router) already runs EVERY frame regardless of which toggle
## state is active (see _simulate_rope's own swap-site comment -- its
## result was always computed, just sometimes discarded afterward by the
## obstacle-variable swap), but nothing ever read ITS OWN reference-curve
## clearance the way _update_parallel_taut_clearance already does for the
## new solver -- so there was no way to compare "what would default show
## right now" against "what would the new solver show right now" at the
## same instant once taut_solver_drive_visible_rope flipped on and
## live_clearance_meters started tracking the new solver's own driven
## rope instead. This function measures default's OWN reference curve
## (built from default_obstacle's own via-points, passed in by the
## caller -- this frame's _find_via_points result, already computed
## regardless of driving state) as a genuinely independent reading,
## exactly mirroring what _update_parallel_taut_clearance already does
## for the new solver's own route -- same shared helper
## (_compute_taut_route_clearance), same exact-crossing-first/sampled-
## fallback scope. Gated behind taut_solver_parallel_enabled only (see
## caller), never behind taut_solver_drive_visible_rope -- that toggle
## controls what DRIVES the visible rope, not what gets computed for
## comparison, per this task's own brief.
func _update_default_taut_clearance(anchor: Vector3, end: Vector3, total_length: float, reference_force: Vector3, default_obstacle: Dictionary) -> void:
	if not default_obstacle.get("found", false):
		_default_taut_clearance_meters = INF
		_default_taut_clearance_member_name = ""
		return
	var result: Dictionary = _compute_taut_route_clearance(anchor, end, total_length, reference_force, default_obstacle["via_points"])
	_default_taut_clearance_meters = result["clearance"]
	_default_taut_clearance_member_name = result["member_name"]


## Shared clearance computation, factored out (both-routers-always-
## computed task) so _update_parallel_taut_clearance and
## _update_default_taut_clearance can never independently drift on the
## same math -- see _update_parallel_taut_clearance's own header comment
## for the full scope/rationale (exact-crossing-first, sampled-curve
## fallback only for legs/members the exact test confirms are genuinely
## clear everywhere). via_points is whichever router's own via-point
## list the caller wants measured; everything else about the computation
## is router-agnostic.
func _compute_taut_route_clearance(anchor: Vector3, end: Vector3, total_length: float, reference_force: Vector3, via_points: Array) -> Dictionary:
	var polyline: Array[Vector3] = [anchor]
	polyline.append_array(via_points)
	polyline.append(end)
	var split: Dictionary = _compute_piecewise_split_multi(polyline, total_length)
	var leg_lengths: Array = split["leg_lengths"]

	var min_clearance: float = INF
	var closest_member_name: String = ""

	for leg_i in range(polyline.size() - 1):
		var leg_start: Vector3 = polyline[leg_i]
		var leg_end: Vector3 = polyline[leg_i + 1]
		var leg_length: float = maxf(float(leg_lengths[leg_i]), leg_start.distance_to(leg_end))
		var leg_start_world: Vector3 = global_transform * leg_start
		var leg_end_world: Vector3 = global_transform * leg_end

		for member in _wrap_members:
			var member_transform_inverse: Transform3D = member["transform_inverse"]
			var half_extents: Vector3 = member["half_extents"]
			var cross_result: Dictionary = CatenarySolver.leg_crosses_box_exact(leg_start_world, leg_end_world, leg_length, reference_force, member_transform_inverse, half_extents)
			if cross_result["crosses"]:
				var entry_local: Vector3 = member_transform_inverse * (cross_result["entry_point"] as Vector3)
				var entry_clearance: Dictionary = _point_to_box_clearance(entry_local, half_extents)
				if entry_clearance["clearance"] < min_clearance:
					min_clearance = entry_clearance["clearance"]
					closest_member_name = member["name"]

	## Fallback -- see _update_parallel_taut_clearance's own header
	## comment on scope. Only runs when NO leg/member pair above
	## confirmed a real crossing (the whole route is exactly confirmed
	## clear everywhere), in which case the old sampled-curve min-
	## distance reading is still a reasonable, honest "how much margin"
	## number for the HUD/log.
	if is_inf(min_clearance):
		var curve: PackedVector3Array = _solve_piecewise_catenary_multi(polyline, total_length, reference_force, split)
		for i in range(curve.size()):
			var point_world: Vector3 = global_transform * curve[i]
			for member in _wrap_members:
				var local_point: Vector3 = (member["transform_inverse"] as Transform3D) * point_world
				var clearance_result: Dictionary = _point_to_box_clearance(local_point, member["half_extents"])
				var clearance: float = clearance_result["clearance"]
				if clearance < min_clearance:
					min_clearance = clearance
					closest_member_name = member["name"]

	return {"clearance": min_clearance, "member_name": closest_member_name}


## Single-point-vs-single-AABB clearance, in the box's own local space
## (box centered at local origin, same assumption every other box test
## in this file already makes) -- the EXACT SAME formula
## _debug_rope_test.gd's own _compute_obstacle_penetration already uses
## per-point inside its own loop (negative = actually inside the box,
## magnitude = penetration depth on the shallowest axis; positive =
## true Euclidean distance to the nearest surface if outside), factored
## out here as its own reusable static function rather than copied with
## any variation, specifically so _update_live_clearance (which needs
## to test one point against MULTIPLE differently-oriented member boxes
## every frame, not the single fixed-frame box the debug harness tests)
## can reuse the identical algorithm instead of a second, potentially-
## drifting implementation of the same distance formula. Not wired into
## _debug_rope_test.gd's own version -- that function is part of the
## already-validated Phase 5 test battery and is left untouched; this
## is a from-scratch static function with the same math, not a
## refactor of the original.
static func _point_to_box_clearance(local_point: Vector3, half_extents: Vector3) -> Dictionary:
	var abs_point: Vector3 = Vector3(absf(local_point.x), absf(local_point.y), absf(local_point.z))
	var per_axis_clearance: Vector3 = half_extents - abs_point
	var penetrating: bool = per_axis_clearance.x > 0.0 and per_axis_clearance.y > 0.0 and per_axis_clearance.z > 0.0
	if penetrating:
		return {"clearance": -minf(per_axis_clearance.x, minf(per_axis_clearance.y, per_axis_clearance.z)), "penetrating": true}
	var excess: Vector3 = Vector3(
		maxf(abs_point.x - half_extents.x, 0.0),
		maxf(abs_point.y - half_extents.y, 0.0),
		maxf(abs_point.z - half_extents.z, 0.0),
	)
	return {"clearance": excess.length(), "penetrating": false}


## LEG_TRACE_TRACKER_SPEC.md Stage 19 -- segment-vs-box exact clearance,
## composed from two already-existing pieces rather than new intersection
## math (see that stage's own spec section): the crossing test is the
## same slab test _segment_intersects_box already performs (reused
## directly below, not reimplemented), and the magnitude on both branches
## is this file's own _point_to_box_clearance above, applied to the
## segment's own closest-approach point instead of a single sampled
## point. seg_a_local/seg_b_local already in the box's own local space,
## same calling convention _log_leg_trace's existing per-member point
## loop already uses for _point_to_box_clearance. Returns the identical
## {"clearance": float, "penetrating": bool} shape _point_to_box_
## clearance returns, so callers need no branching on which kind of
## clearance they received.
static func _segment_to_box_clearance(seg_a_local: Vector3, seg_b_local: Vector3, half_extents: Vector3) -> Dictionary:
	var hit_result: Dictionary = _segment_intersects_box(seg_a_local, seg_b_local, -half_extents, half_extents)
	var dir: Vector3 = seg_b_local - seg_a_local
	var dir_length_squared: float = dir.length_squared()
	if not hit_result["hit"]:
		## No crossing -- true minimum distance from the segment to the
		## box exterior: closest point on the FULL [0,1] segment to the
		## box's own local origin (same projection _compute_wrap_point_3d
		## already uses, here unrestricted since there is no confirmed
		## overlap interval to clamp to), run through the existing point
		## clearance formula unchanged. Always non-penetrating by
		## construction (the slab test above already ruled out crossing).
		var t_closest: float = clampf(-seg_a_local.dot(dir) / maxf(dir_length_squared, 0.000001), 0.0, 1.0)
		var closest_point: Vector3 = seg_a_local + dir * t_closest
		return _point_to_box_clearance(closest_point, half_extents)
	## Crossing -- clamp the closest-to-origin point to the CONFIRMED
	## overlap interval from the slab test above (same clamp-to-overlap
	## approach _compute_wrap_point_3d already uses for a different
	## purpose -- finding a wrap point, not a clearance number), then
	## reuse _point_to_box_clearance for the magnitude. Disclosed
	## approximation (see Stage 19's own spec section): the interior point
	## closest to the box's local origin is not guaranteed to be the
	## single deepest-penetrating point along the whole chord.
	var t_min: float = float(hit_result["t_min"])
	var t_max: float = float(hit_result["t_max"])
	var t_penetrating: float = clampf(-seg_a_local.dot(dir) / maxf(dir_length_squared, 0.000001), t_min, t_max)
	var penetrating_point: Vector3 = seg_a_local + dir * t_penetrating
	return _point_to_box_clearance(penetrating_point, half_extents)


## Once-a-second (while --tether-debug is active) readout of the rope
## chain's actual vertical spread (max Y minus min Y across every
## point in the chain, in TMS-local space, so gravity's own droop
## reads as a straightforward positive number regardless of the
## anchor/ROV's absolute world height). Exists specifically to
## disambiguate two different failure modes if "no visible sag" gets
## reported again: a near-zero spread here means the SIMULATION itself
## has no sag in that scenario (something environment-specific not
## yet reproduced in DebugRopeTest), while a healthy spread here with
## still-flat on-screen rendering means the data is fine and the
## renderer is still the problem.
func _log_sag_spread(points: PackedVector3Array) -> void:
	_next_sag_log -= get_process_delta_time()
	if _next_sag_log > 0.0 or points.is_empty():
		return
	_next_sag_log = 1.0

	var min_y: float = points[0].y
	var max_y: float = points[0].y
	for point in points:
		min_y = minf(min_y, point.y)
		max_y = maxf(max_y, point.y)
	## Full picture, not just the point-spread result: gravity_multiplier/
	## seed_sag are what _simulate_rope() computed for this frame's real
	## weight force and last reseed target, current_strength/
	## current_direction_degrees are exactly what it read off _rov (the
	## same node speed_control_panel.gd's sliders write to -- see
	## _wire_slider), and direct_distance/total_length/real slack are
	## the raw inputs driving all of it. A healthy real_slack with a
	## near-zero rope_vertical_spread means the real weight force/
	## constraint solver isn't producing sag it should be (a genuine
	## bug); real_slack itself near zero means there's nothing to sag
	## with in this exact scenario (working as intended).
	var real_slack: float = _last_total_length - _last_direct_distance

	## Verifies the TUBE_MAX_RENDER_SEGMENT_METERS subdivision (see
	## _build_render_points) is actually holding in this exact scenario
	## -- the fix for the confirmed "huge flat wedge" Onboard-camera bug
	## -- by rebuilding the same render-point array and reporting its
	## own worst-case ring spacing, not just asserting the constant
	## exists.
	var render_points: PackedVector3Array = _build_render_points(points)
	var max_render_segment: float = 0.0
	for i in range(render_points.size() - 1):
		max_render_segment = maxf(max_render_segment, render_points[i].distance_to(render_points[i + 1]))

	print("[TETHER_DEBUG] rope_vertical_spread=%.4f (min_y=%.3f max_y=%.3f point_count=%d) sag_fraction=%.3f gravity_multiplier=%.3f seed_sag=%.3f real_slack=%.2f direct_distance=%.2f total_length=%.2f current_strength=%.2f current_direction_degrees=%.1f render_point_count=%d max_render_segment=%.3f" % [
		max_y - min_y, min_y, max_y, points.size(), rope_sag_fraction_of_span,
		_last_gravity_multiplier, _last_seed_sag, real_slack, _last_direct_distance, _last_total_length,
		_last_current_strength, _last_current_direction_degrees, render_points.size(), max_render_segment,
	])


## Turns the same flat point chain _simulate_rope() already produced
## into a cylindrical tube instead of a single-pixel line -- purely a
## rendering choice layered on top, the rope simulation itself doesn't
## know or care how its output gets drawn. Builds one ring of
## tether_tube_sides vertices per chain point, then stitches each pair
## of consecutive rings into a band of quads (2 triangles each)
## running the length of the cable.
##
## Rings are built SEQUENTIALLY, each one's "angle zero" reference
## (side_a) derived by parallel-transporting the PREVIOUS ring's
## side_a onto the new tangent's perpendicular plane (see the loop
## below), rather than each ring independently re-deriving its own
## basis from scratch. Independent per-ring bases have no guaranteed
## continuity with their neighbors -- nothing stops ring i's angle
## zero from sitting at a different rotation than ring i+1's, which
## twists the tube between them, the classic pitfall of naive
## tube-along-a-curve generation. This was flagged as a real risk
## (not confirmed, since this sandbox can't render/screenshot) when a
## "huge, rigid, oversized, zero-sag straight beam" was first reported
## against the original per-ring-independent version -- that specific
## bug turned out to be a reaction-speed issue in the rope simulation
## itself (see ROPE_RESEED_SLACK_DELTA_METERS), not this renderer, but
## fixing the frame-continuity gap here anyway removes a real
## remaining risk before re-enabling this path. A full Frenet frame or
## double-reflection method would only matter for much sharper turns
## than this gently-curving rope chain ever produces, so a cheap
## project-and-renormalize step is enough.
## Rendering-only subdivision -- inserts linearly-interpolated points
## between consecutive _rope_points so no single tube ring-to-ring quad
## spans more than this, regardless of how few physics points span the
## total length. Fixes a confirmed live-testing bug (2026-07-10,
## multiple screenshots): at long tether spans, ROPE_POINT_COUNT's own
## 17 physics segments can each be many meters long (e.g. ~14-20m at
## 250m span), so the single quad nearest the ROV -- exactly where the
## Onboard camera sits, ~0.6m from the ROV's own origin (see
## OnboardCameraPivot's local offset in main.tscn) -- filled almost the
## entire view as one huge flat-shaded triangle/wedge instead of
## reading as a thin round cable, even though the SAME underlying curve
## rendered as a fine, correctly-thin line from Chase view (far enough
## away that one oversized quad's on-screen size was still small).
## Confirms the tube's own ring/tangent math isn't degenerating near the
## endpoint (it isn't -- each ring is still centered exactly on its
## source point with a well-defined perpendicular basis); the actual
## problem was axial resolution, not correctness.
const TUBE_MAX_RENDER_SEGMENT_METERS: float = 2.0


## Purely a rendering-time interpolation over the already-simulated
## points -- doesn't touch _rope_points itself or its physics/
## performance cost (ROPE_POINT_COUNT stays 18 either way), so
## DebugRopeTest/DebugTetherTest/DebugAddonRopeTest's own point-array
## metrics are entirely unaffected by this.
func _build_render_points(points: PackedVector3Array) -> PackedVector3Array:
	var point_count: int = points.size()
	if point_count < 2:
		return points

	var result: PackedVector3Array = PackedVector3Array()
	result.append(points[0])
	for i in range(point_count - 1):
		var segment_start: Vector3 = points[i]
		var segment_end: Vector3 = points[i + 1]
		var segment_length: float = segment_start.distance_to(segment_end)
		var subdivisions: int = maxi(1, int(ceil(segment_length / TUBE_MAX_RENDER_SEGMENT_METERS)))
		for s in range(1, subdivisions + 1):
			result.append(segment_start.lerp(segment_end, float(s) / float(subdivisions)))
	return result


func _add_tube_triangles(raw_points: PackedVector3Array) -> void:
	var points: PackedVector3Array = _build_render_points(raw_points)
	var point_count: int = points.size()
	if point_count < 2:
		return

	var rings: Array[PackedVector3Array] = []
	rings.resize(point_count)

	var tangent: Vector3 = _tube_tangent(points, 0)
	var side_a: Vector3 = _tube_initial_side_a(tangent)
	rings[0] = _tube_ring(points[0], tangent, side_a)

	for i in range(1, point_count):
		tangent = _tube_tangent(points, i)
		var projected: Vector3 = side_a - tangent * side_a.dot(tangent)
		if projected.length() < 0.0001:
			## Only reachable on a near-180-degree turn between
			## consecutive tangents -- not something this rope chain
			## produces in practice (points move gradually frame to
			## frame under Verlet integration), but re-deriving from
			## scratch here rather than normalizing a near-zero vector
			## is what makes this safe even in that theoretical case.
			side_a = _tube_initial_side_a(tangent)
		else:
			side_a = projected.normalized()
		rings[i] = _tube_ring(points[i], tangent, side_a)

	for i in range(point_count - 1):
		var ring_a: PackedVector3Array = rings[i]
		var ring_b: PackedVector3Array = rings[i + 1]
		for side in range(tether_tube_sides):
			var next_side: int = (side + 1) % tether_tube_sides
			var a0: Vector3 = ring_a[side]
			var a1: Vector3 = ring_a[next_side]
			var b0: Vector3 = ring_b[side]
			var b1: Vector3 = ring_b[next_side]
			## Two triangles per quad, wound so the face normal points
			## outward (away from the tube's own centerline) given
			## Godot's counter-clockwise-front convention -- backup
			## cull_mode = CULL_DISABLED on the material (see _ready())
			## means a winding mistake here would cost nothing visible
			## anyway, but getting it right avoids relying on that.
			_tether_mesh.surface_add_vertex(a0)
			_tether_mesh.surface_add_vertex(b0)
			_tether_mesh.surface_add_vertex(a1)
			_tether_mesh.surface_add_vertex(a1)
			_tether_mesh.surface_add_vertex(b0)
			_tether_mesh.surface_add_vertex(b1)


## Local tangent at chain point i -- central difference for interior
## points, one-sided at the two ends, falling back to an arbitrary
## fixed direction only in the degenerate case of two coincident
## points (shouldn't happen given MIN_VISIBLE_LENGTH gates the whole
## visual off well before points could collapse onto each other).
func _tube_tangent(points: PackedVector3Array, i: int) -> Vector3:
	var point_count: int = points.size()
	var tangent: Vector3
	if i == 0:
		tangent = points[1] - points[0]
	elif i == point_count - 1:
		tangent = points[i] - points[i - 1]
	else:
		tangent = points[i + 1] - points[i - 1]
	if tangent.length() < 0.0001:
		tangent = Vector3.FORWARD
	return tangent.normalized()


## Seed basis for the very first ring only -- every subsequent ring
## parallel-transports this forward instead of calling this again (see
## _add_tube_triangles). Picking Vector3.RIGHT as the seed whenever
## tangent is close to world-up avoids the degenerate near-zero cross
## product a pure Vector3.UP seed would hit for a near-vertical tether
## segment.
func _tube_initial_side_a(tangent: Vector3) -> Vector3:
	var seed_axis: Vector3 = Vector3.RIGHT if absf(tangent.dot(Vector3.UP)) > 0.99 else Vector3.UP
	return tangent.cross(seed_axis).normalized()


## Ring of tether_tube_sides points forming a circle of radius
## tether_tube_radius around center, in the plane perpendicular to
## tangent -- side_a is supplied by the caller (already guaranteed
## perpendicular to tangent, see _add_tube_triangles) rather than
## derived here, since keeping that continuity across rings is the
## whole point of the parallel-transport scheme above.
func _tube_ring(center: Vector3, tangent: Vector3, side_a: Vector3) -> PackedVector3Array:
	var side_b: Vector3 = tangent.cross(side_a).normalized()

	var ring: PackedVector3Array = PackedVector3Array()
	ring.resize(tether_tube_sides)
	for side in range(tether_tube_sides):
		var angle: float = TAU * float(side) / float(tether_tube_sides)
		ring[side] = center + (side_a * cos(angle) + side_b * sin(angle)) * tether_tube_radius
	return ring


## Verlet-integrated rope chain between anchor and end. Owns its own
## persistent state (_rope_points/_rope_prev_points) between calls --
## unlike the pure, stateless formula this replaced, a real
## integration inherently has to remember where each point was a
## moment ago, which is exactly what makes it a simulation instead of
## a shape formula.
##
## Per frame: reset the whole chain to a straight line if this is the
## first call ever or the end point just teleported (see
## ROPE_TELEPORT_RESET_DISTANCE); apply gravity + the same water
## current the ROV itself feels (read via get() off the ROV's script,
## same reflection speed_control_panel.gd already uses to reach its
## exported tuning values, since _rov's declared type here is plain
## Node3D) to every free point, scaled down toward zero as slack
## approaches zero so a taut tether doesn't visibly twitch; pin both
## endpoints to their live positions; then run a handful of distance-
## constraint passes so the chain's total length tracks total_length
## instead of the direct anchor->end distance, which is what actually
## produces the drape.
## Shared by the free-hang seed block below -- see that block's own "BUG
## FOUND AND FIXED" comment for the full root-cause story. Samples the
## SAME quadratic bow formula the seed loop itself uses (point = lerp(
## anchor, end, t) + bow_dir * sag * 4*t*(1-t)) at ROPE_POINT_COUNT
## points and sums consecutive point-to-point distances -- i.e. exactly
## what the seed's own resulting _rope_points polyline's true length
## would be for the given sag, computed here WITHOUT mutating any real
## state, purely to let the bisection search below evaluate candidate
## sag values.
static func _sampled_bow_length(anchor: Vector3, end: Vector3, bow_dir: Vector3, sag: float) -> float:
	var prev: Vector3 = anchor
	var total: float = 0.0
	for i in range(1, ROPE_POINT_COUNT):
		var t: float = float(i) / float(ROPE_POINT_COUNT - 1)
		var point: Vector3 = anchor.lerp(end, t) + bow_dir * sag * 4.0 * t * (1.0 - t)
		total += prev.distance_to(point)
		prev = point
	return total


## Bisection search for the sag value whose own _sampled_bow_length
## equals visual_length -- see the free-hang seed block's own "BUG FOUND
## AND FIXED" comment for the full story and the from-scratch Python
## verification this was checked against before shipping. upper_bound is
## the caller's own isoceles-triangle-derived sag (always a safe upper
## bound -- that shape is the shortest straight-legged path reaching
## that peak depth, so ANY smooth curve reaching at least as deep,
## including this same bow shape at that same sag, is at least as long);
## 0 is always a safe lower bound (a flat, unbowed line's own length is
## just direct_distance, which is <= visual_length whenever there's any
## real slack -- the only case this function is ever called for).
## Sampled length is monotonically increasing in sag for this bow family
## (more bow depth strictly means more curve to travel between the same
## two fixed endpoints), so bisection between these two bounds always
## converges regardless of the specific span/slack combination.
static func _solve_seed_sag_for_length(anchor: Vector3, end: Vector3, bow_dir: Vector3, visual_length: float, upper_bound: float) -> float:
	var lo: float = 0.0
	var hi: float = upper_bound
	for _iteration in range(SEED_SAG_BISECTION_ITERATIONS):
		var mid: float = (lo + hi) * 0.5
		if _sampled_bow_length(anchor, end, bow_dir, mid) > visual_length:
			hi = mid
		else:
			lo = mid
	return (lo + hi) * 0.5


func _simulate_rope(anchor: Vector3, end: Vector3, total_length: float, direct_distance: float, delta: float) -> PackedVector3Array:
	## Observational only -- see _last_anchor_local's own comment.
	_last_anchor_local = anchor
	_last_end_local = end
	_last_total_length_for_taut_solver = total_length
	## Real slack (uncapped) drives perturbation_scale -- a taut tether
	## should read as taut regardless of the visual cap below, and a
	## tether with 50m of real slack should still feel fully "loose"
	## (full gravity/current effect) even though the CHAIN itself only
	## visually drapes a bounded amount of it.
	var slack: float = maxf(0.0, total_length - direct_distance)
	var perturbation_scale: float = clampf(slack / ROPE_SLACK_FOR_FULL_EFFECT_METERS, 0.0, 1.0)
	## NO length cap here -- see the removed ROPE_SAG_FLOOR_METERS/
	## ROPE_SAG_CEILING_METERS/friends' own comment (near
	## ROPE_SLACK_FOR_FULL_EFFECT_METERS above) for the confirmed bug
	## this replaces: capping "visual" length at a span-only budget made
	## real paid-out slack irrelevant past that budget. The distance
	## constraint below now always targets the REAL total_length, so
	## depth is whatever the real weight force (see gravity_multiplier)
	## converges to against that real length, not an artificial ceiling.
	var visual_length: float = total_length
	## rope_sag_fraction_of_span (SAG AMOUNT) is now a MULTIPLIER on the
	## rope's own weight, normalized around the value it was originally
	## tuned/validated at (ROPE_SAG_FRACTION_BASELINE = 0.1, the
	## slider's own default) so leaving the slider at its default
	## reproduces ROPE_GRAVITY_ACCEL unmodified. Higher settings make the
	## cable behave as if heavier (more real sag for the same slack),
	## lower settings lighter/stiffer -- it no longer places any ceiling
	## on achievable depth.
	var gravity_multiplier: float = rope_sag_fraction_of_span / ROPE_SAG_FRACTION_BASELINE
	_last_gravity_multiplier = gravity_multiplier

	## Moved above the needs_reset/seed block below (used to sit after
	## it) so the seed's own bow direction can match the SAME combined
	## gravity+current direction the azimuthal restoring pass (further
	## down) uses to define its allowed plane -- see the seed block's
	## own comment for the bug this fixes.
	var current_strength: float = _rov.get("current_strength")
	var current_direction_degrees: float = _rov.get("current_direction_degrees")
	_last_current_strength = current_strength
	_last_current_direction_degrees = current_direction_degrees
	var current_direction_rad: float = deg_to_rad(current_direction_degrees)
	## Same heading convention as rov_controller.gd's own
	## _apply_water_current(): 0 deg = -Z, sin/cos giving the world-
	## space direction the current flows toward.
	var current_accel: Vector3 = Vector3(sin(current_direction_rad), 0.0, -cos(current_direction_rad)) * current_strength
	var acceleration: Vector3 = (Vector3.DOWN * ROPE_GRAVITY_ACCEL * gravity_multiplier + current_accel) * perturbation_scale

	var current_force_dir: Vector3 = acceleration.normalized() if acceleration.length() > 0.0001 else Vector3.ZERO

	## Reference-curve blend force (added 2026-07-18) -- see
	## REFERENCE_BLEND_STRENGTH's own comment for what this is testing.
	## gravity_accel here is ROPE_GRAVITY_ACCEL * gravity_multiplier
	## (the SAME scaled weight the live Verlet step below actually
	## integrates, see acceleration above), not the bare constant --
	## keeps the reference curve's own force model consistent with what
	## the chain is actually being pulled by, rather than a different,
	## unscaled physical assumption. Computed here, BEFORE the via-point
	## walk below (moved up on tether-hard-pivot-autofix, 2026-07-19) --
	## the walk's own sag-aware crossing detection solves this SAME
	## sagging catenary per leg (see _find_via_points' own comment), so
	## it needs this force available before it runs, not just the
	## blend/seed steps further down that used to be its only consumers.
	var reference_force: Vector3 = CatenarySolver.compute_effective_force(ROPE_GRAVITY_ACCEL * gravity_multiplier, current_strength, current_direction_degrees)
	## Observational only -- see _last_anchor_local's own comment.
	_last_reference_force_for_taut_solver = reference_force

	## Geometry-aware routing (tether-hard-pivot branch, extended to a
	## sag-aware multi-point walk on tether-hard-pivot-autofix,
	## 2026-07-19 -- see _find_via_points' own header comment for both
	## changes) -- computed once per frame, reused for three things
	## below: (1) the piecewise-catenary REFERENCE curve's soft blend
	## target, (2) the SEED when a wrap is already active (wrap-aware
	## reseed), and (3) RovState.wrap_detour_length_meters, published
	## here directly -- rov_controller.gd's "genuinely too short"
	## detour-distance block needs the FULL polyline distance through
	## every via-point the walk found, not just a single leg.
	var default_obstacle: Dictionary = _find_via_points(anchor, end, total_length, reference_force)
	var obstacle: Dictionary = default_obstacle
	## LIVE GUI TESTING (tether-taut-route-solver) -- see
	## taut_solver_parallel_enabled/taut_solver_drive_visible_rope's own
	## comments near their declaration for the full design/safety
	## reasoning; summarized here at the actual swap site. _find_via_points
	## above is called EVERY frame regardless, completely unmodified --
	## this block never touches it, only optionally substitutes what
	## `obstacle` (a plain local variable) points to AFTERWARD, for
	## everything below that reads it (detour_polyline, the reference-
	## curve/wrap-aware-reseed blocks further down, and
	## RovState.wrap_detour_length_meters). Both find_taut_via_points_
	## sag_aware's return dict and _find_via_points' own share the three
	## keys ("found", "via_points", "via_point_members") anything
	## downstream of this point actually reads (confirmed by grepping
	## every `obstacle[` site in this file) -- a safe drop-in swap, not a
	## partial/lossy one. "via_point_members" was added (tether-taut-
	## route-solver, stationary-payout-kink task) so the shared reference-
	## curve/reseed length-allocation below (_compute_piecewise_split_
	## multi_cluster_floored) can identify same-member via-point clusters
	## regardless of which router actually produced them.
	##
	## BOTH-ROUTERS-ALWAYS-COMPUTED (both-routers-always-computed task):
	## _update_default_taut_clearance/_update_parallel_taut_clearance
	## BOTH run here, unconditionally within this `if`, regardless of
	## taut_solver_drive_visible_rope below -- that toggle only decides
	## which result `obstacle` ends up holding for the rest of this
	## function, never whether either router's own clearance gets
	## computed. default_obstacle is captured BEFORE this block (not
	## re-read from `obstacle`, which the drive branch below reassigns)
	## so this call is correct regardless of code order beneath it.
	if taut_solver_parallel_enabled:
		_default_taut_result = default_obstacle
		_update_default_taut_clearance(anchor, end, total_length, reference_force, default_obstacle)
		_parallel_taut_result = find_taut_via_points_sag_aware(anchor, end, total_length, reference_force)
		_update_parallel_taut_clearance(anchor, end, total_length, reference_force)
		if taut_solver_drive_visible_rope:
			obstacle = _parallel_taut_result
	else:
		_default_taut_result = {}
		_default_taut_clearance_meters = INF
		_default_taut_clearance_member_name = ""
		_parallel_taut_result = {}
		_parallel_taut_clearance_meters = INF
		_parallel_taut_clearance_member_name = ""
	## detour_polyline -- anchor, then every via-point the walk placed
	## (in travel order, empty if none), then end. Built once here and
	## reused by both the seed block and the reference-curve block below
	## instead of each re-deriving it, so they can never disagree about
	## which via-points are actually active this frame.
	var detour_polyline: Array[Vector3] = [anchor]
	if obstacle["found"]:
		detour_polyline.append_array(obstacle["via_points"])
	detour_polyline.append(end)
	if obstacle["found"]:
		var detour_length: float = 0.0
		for i in range(detour_polyline.size() - 1):
			detour_length += detour_polyline[i].distance_to(detour_polyline[i + 1])
		RovState.wrap_detour_length_meters = detour_length
	else:
		RovState.wrap_detour_length_meters = -1.0

	## Frame-level prefilter (see PREFILTER_MARGIN_METERS' own comment)
	## -- built ONCE per frame, off last frame's settled _rope_points,
	## and reused by every iteration's segment-vs-box pass below rather
	## than re-testing all 12 members from scratch 16 times/frame.
	var wrap_candidates: Array[Dictionary] = _build_wrap_candidates()

	var needs_reset: bool = (
		_rope_points.size() != ROPE_POINT_COUNT
		or _rope_points[ROPE_POINT_COUNT - 1].distance_to(end) > ROPE_TELEPORT_RESET_DISTANCE
		or slack > _seeded_slack + ROPE_RESEED_SLACK_DELTA_METERS
		or (current_force_dir != Vector3.ZERO and _seeded_force_dir != Vector3.ZERO and current_force_dir.dot(_seeded_force_dir) < ROPE_REDIRECT_RESEED_DOT_THRESHOLD)
		or _divergence_frame_count >= ROPE_DIVERGENCE_FRAME_COUNT
	)
	if needs_reset:
		_reseed_count += 1
		## Seeded with an approximate parabolic droop (the same shape
		## the previous, non-simulated version of this tether drew)
		## rather than a flat straight line -- a flat start requires
		## gravity to build the ENTIRE sag shape a fraction of a
		## millimeter at a time, which under DebugRopeTest was still
		## visibly deepening a full minute later even though the
		## chain's total length itself converges in about a second.
		## Seeding close to the expected equilibrium means the
		## simulation only has to REFINE the shape (settle the last
		## bit of droop, billow it under current) rather than discover
		## the whole thing from scratch. Originally this only ran on
		## the first frame ever or right after a teleport -- both
		## already-conspicuous moments where a shape that's initially
		## approximate and sharpens up over the next few frames reads
		## as fine -- but the third condition above (see
		## ROPE_RESEED_SLACK_DELTA_METERS) extends that same reasoning
		## to "target grew substantially since the last seed," which is
		## exactly what happens moments into a real pay-out: the first
		## seed (at slack==0) is a flat line with nothing to build
		## from, and per-frame gravity alone can't out-muscle the
		## bending/smoothing pass fast enough to catch up on its own
		## (see that constant's comment for the measurements that ruled
		## out raising gravity instead).
		##
		## seed_bow_dir -- bows along the combined gravity+current
		## direction, NOT a hardcoded straight-down -- fixes a real,
		## confirmed bug: the azimuthal restoring pass (further down)
		## confines the chain to the plane containing the line and this
		## SAME combined force direction. A pure-vertical seed is
		## correctly in-plane when current is weak (force direction is
		## nearly straight down anyway), but when current DOMINATES
		## gravity, straight-down is now mostly OUT of the actual
		## force-plane -- so the azimuthal pass, seeing almost the
		## entire seeded bow as "wrong," yanked it back toward flat
		## within the first couple of frames, landing the chain right
		## back in the original flat-start trap this seeding exists to
		## avoid. Confirmed via DebugRopeTest + ablation: max current
		## (5.0) at 150m span collapsed to ~0.004m sag (from a 1.605m
		## seed) within 2 seconds with the azimuthal pass active and
		## this bug present; forcing ROPE_AZIMUTHAL_DAMPING to 0
		## recovered ~1.6m of sag in the same scenario, proving the
		## azimuthal pass (reacting to the wrongly-aligned seed) was
		## the direct cause, not the reseed logic or the radial clamp.
		_rope_points.resize(ROPE_POINT_COUNT)
		## Wrap-aware reseed (2026-07-15, generalized to N via-points on
		## tether-hard-pivot-autofix) -- if a wrap is currently active
		## (obstacle["found"], the same _find_via_points result already
		## computed at the top of this function and already driving the
		## reference curve further down), seed straight from the
		## existing piecewise-catenary machinery instead of the flat,
		## obstacle-blind parabola below. Confirmed live: under
		## continuous payout, reseed fires ~9-10 times/second (see
		## ROPE_RESEED_SLACK_DELTA_METERS), and every one of those
		## previously discarded whatever wrap-corrected shape existed in
		## favor of a fresh parabola with zero knowledge of the obstacle
		## -- a wrap held fine at moderate slack, then visibly degraded
		## as more slack paid out, exactly matching that reseed rate.
		## _compute_piecewise_split_multi/_solve_piecewise_catenary_multi
		## are the SAME functions the reference curve already uses a few
		## lines down -- not new geometry, just reused one call earlier,
		## for the SEED instead of only the blend target. Every other
		## needs_reset trigger (teleport, current-redirect, divergence)
		## still fires exactly as before; only what gets seeded, when a
		## wrap happens to already be active, changes.
		if obstacle["found"]:
			## _cluster_floored -- see that function's own header comment
			## (stationary-payout-kink task) for why the plain unweighted
			## split starves this leg's real, long legs of sag-length
			## whenever a single obstacle is represented by several
			## closely-clustered same-member via-points.
			var wrap_split: Dictionary = _compute_piecewise_split_multi_cluster_floored(detour_polyline, obstacle["via_point_members"], visual_length)
			_rope_points = _solve_piecewise_catenary_multi(detour_polyline, visual_length, reference_force, wrap_split)
		else:
			## seed_sag -- peak parabola depth, sized from the actual chain
			## geometry rather than a flat visual_slack*0.5 guess (that guess
			## predates real, uncapped slack and badly undershoots once
			## slack can be many times the span). Modeled as an isoceles
			## triangle: two straight sides of length visual_length/2 running
			## from each pinned endpoint down to a single shared low point,
			## spanning the same direct_distance base -- solving for the
			## triangle's own height via Pythagoras (half_chain^2 = half_span^2
			## + seed_sag^2) gives a depth that stays a good approximation of
			## the old shallow-arc seed for small excess length (both scale
			## as roughly sqrt(direct_distance * slack) there) while also
			## staying well-defined and physically sane for excess length many
			## times the span, unlike the shallow-arc formula it replaces
			## (only valid for sag << span).
			##
			## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-22, "route-
			## transition smoothing" follow-up -- see this task's own report
			## for the full story): triangle_sag above is the height of the
			## SHORTEST path reaching that depth (two straight V-legs); the
			## actual seed shape sampled below is a smooth QUADRATIC bow
			## reaching that SAME peak depth, which necessarily travels
			## FURTHER than the straight-legged V for the same depth --
			## confirmed via a from-scratch Python model sweeping span 1-
			## 250m and slack ratio 0.01%-1000% of span: the sampled
			## polyline's own true length OVERSHOOTS visual_length by up to
			## 4.64% (peaking around slack==0.5x span, scaling with absolute
			## span -- e.g. ~7m overshoot at a 150m span), confirmed NOT
			## negligible anywhere a real tether operates. This was tolerated
			## as "only an initial guess, the constraint solve refines it
			## every frame after" -- true for a single, one-off reseed event,
			## but the route-transition smoothing investigation found this
			## same approximate, uncorrected shape gets directly RE-APPLIED
			## every frame of a multi-frame window, never letting the
			## constraint solve's own correction actually take effect before
			## being overwritten again, compounding the overshoot into a
			## visible jitter/length-overshoot artifact.
			##
			## Fixed via _solve_seed_sag_for_length: a bisection search for
			## the ACTUAL sag value whose own sampled quadratic-bow polyline
			## length equals visual_length exactly, using triangle_sag itself
			## as a guaranteed-safe upper bound (always overshoots, per the
			## above) and 0 as a guaranteed-safe lower bound (a flat line's
			## own length is direct_distance, always <= visual_length
			## whenever real slack exists) -- sampled length is monotonically
			## increasing in sag for this bow family (more bow depth always
			## means strictly more curve to travel between the same fixed
			## endpoints), so bisection between these two bounds always
			## converges. Confirmed via the same from-scratch Python model:
			## worst-case remaining error after 30 iterations, across the
			## same 1-250m span / 0.01%-1000% slack-ratio sweep, was
			## 0.0000026m (2.6 micrometers) -- see SEED_SAG_BISECTION_
			## ITERATIONS' own comment for the iteration-count reasoning.
			## Only an initial GUESS in the sense that the constraint solve
			## below still refines the LIVE shape every frame after this
			## (current/bending/azimuthal forces still apply exactly as
			## before) -- but the SEED's own arc length is now genuinely
			## exact, not just "close enough to let the solver paper over,"
			## closing the specific gap the route-transition investigation's
			## sixth and final failure mode traced back to (see BEND_
			## STIFFNESS's own comment for the separate, still-disclosed
			## "converged length can settle measurably short of target at
			## extreme slack-to-span ratios" limitation -- that's about the
			## LIVE solve's own convergence quality over many frames under
			## bending/current forces, an unrelated, unaffected concern from
			## this seed-accuracy fix).
			var half_chain: float = visual_length * 0.5
			var half_span: float = direct_distance * 0.5
			var seed_sag_upper_bound: float = sqrt(maxf(half_chain * half_chain - half_span * half_span, 0.0))
			var seed_bow_dir: Vector3 = current_force_dir if current_force_dir != Vector3.ZERO else Vector3.DOWN
			var seed_sag: float = _solve_seed_sag_for_length(anchor, end, seed_bow_dir, visual_length, seed_sag_upper_bound)
			_last_seed_sag = seed_sag
			for i in range(ROPE_POINT_COUNT):
				var t: float = float(i) / float(ROPE_POINT_COUNT - 1)
				var point: Vector3 = anchor.lerp(end, t)
				point += seed_bow_dir * seed_sag * 4.0 * t * (1.0 - t)
				_rope_points[i] = point
		_rope_prev_points = _rope_points
		_seeded_slack = slack
		_seeded_force_dir = current_force_dir

	## Alternates sweep direction each pass (forward, then backward,
	## then forward again...) rather than always sweeping the same way.
	## A same-direction-only sweep only propagates a length change one
	## segment further along the chain per pass, so with a 17-segment
	## chain and only a handful of iterations, redistributing slack
	## toward wherever gravity/current is currently pulling hardest
	## visibly lagged for several seconds under DebugRopeTest.
	## Alternating directions roughly doubles the propagation distance
	## per pass at zero extra cost (same number of segment updates
	## either way). Uses the REAL visual_length (== total_length, no
	## cap -- see the removed ROPE_SAG_FLOOR_METERS/friends comment) so
	## the chain's total length always converges toward everything
	## actually paid out; how deep that settles is now down to the real
	## weight force (gravity_multiplier) and the bending/azimuthal
	## passes below, not a position clamp.
	var segment_length: float = visual_length / float(ROPE_POINT_COUNT - 1)
	var line_vec: Vector3 = end - anchor
	var line_length: float = line_vec.length()
	var line_dir: Vector3 = line_vec / line_length if line_length > 0.0001 else Vector3.ZERO

	## Azimuthal restoring direction (see the pass inside the loop
	## below, and ROPE_AZIMUTHAL_DAMPING) -- computed once per frame,
	## outside the substep loop, since it only depends on line_dir and
	## acceleration, neither of which change across substeps/iterations.
	## force_dir is gravity+current combined (the SAME acceleration
	## vector already driving the Verlet step below), not gravity alone,
	## so a current billowing the chain sideways redefines "the plane it
	## should stay in" rather than fighting it. Falls back to Vector3.UP
	## as the plane seed whenever that direction is itself (near-)
	## parallel to line_dir -- e.g. a chain hanging straight down its
	## own span -- since there's no physically meaningful "which way
	## should it lean" in that case, and world-up is as good an
	## arbitrary, FRAME-TO-FRAME-CONSISTENT choice as any (consistency,
	## not any particular direction, is what matters here).
	var azimuthal_dir: Vector3 = Vector3.ZERO
	if line_length > 0.0001:
		var force_dir: Vector3 = acceleration.normalized() if acceleration.length() > 0.0001 else Vector3.DOWN
		var plane_seed: Vector3 = force_dir - line_dir * force_dir.dot(line_dir)
		if plane_seed.length() < 0.0001:
			plane_seed = Vector3.UP - line_dir * Vector3.UP.dot(line_dir)
		if plane_seed.length() > 0.0001:
			azimuthal_dir = line_dir.cross(plane_seed.normalized()).normalized()

	## Geometry-aware routing (tether-structure-collision branch, see
	## _find_via_points' own header comment) -- `obstacle` and
	## `detour_polyline` were already computed at the top of this
	## function (see that call site's own comment for why), reused here
	## rather than calling _find_via_points a second time. Checked
	## before the single-segment solve below so a genuine obstacle gets
	## a curve that actually routes around it (through however many
	## via-points the walk found) instead of straight through it.
	var reference_curve: PackedVector3Array
	if obstacle["found"]:
		## _cluster_floored -- see that function's own header comment
		## (stationary-payout-kink task): the plain unweighted split
		## dilutes the real, long legs' share of visual_length whenever a
		## single obstacle (e.g. a wide plate like ManifoldStructure's
		## TopFrameCollision) gets represented by several closely-
		## clustered same-member via-points instead of one -- confirmed
		## via a live headless repro (stationary ROV, current=0, tether
		## length swept 55m->58m) that this starved the leg leaving the
		## via-point cluster toward `end` of nearly all its own sag,
		## producing a visible kink (sags normally, then goes almost dead
		## straight) that grew worse the more slack was paid out. Tried
		## _compute_piecewise_split_multi_local_weighted's own cosine-
		## discount first (see its header comment); it barely moved this
		## exact repro since the cluster's own via-points already progress
		## in a near-straight line, so the cluster-floored version instead
		## gives cluster-internal legs EXACTLY their own straight distance
		## (removed from the competing pool entirely) rather than a
		## direction-based discount. Keeps every leg outside a same-member
		## cluster at its original, unweighted share (byte-for-byte
		## identical to today whenever only ONE via-point per member gets
		## placed, the common case).
		var wrap_split: Dictionary = _compute_piecewise_split_multi_cluster_floored(detour_polyline, obstacle["via_point_members"], visual_length)
		reference_curve = _solve_piecewise_catenary_multi(detour_polyline, visual_length, reference_force, wrap_split)
		if _tether_debug_logging:
			print("[LEG_SPLIT_DEBUG] visual_length=%.4f leg_n=%s leg_lengths=%s via_points=%s" % [visual_length, wrap_split["leg_n"], wrap_split["leg_lengths"], obstacle["via_points"]])
	else:
		reference_curve = CatenarySolver.solve(anchor, end, visual_length, reference_force, ROPE_POINT_COUNT)

	## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, "kink swings
	## between adjacent tether lengths, same member, live incremental
	## pay-in/pay-out" investigation -- see this task's own report for
	## the full ablation evidence). Root cause: reference_curve above is
	## built ONLY from the via-point WALK's own polyline (anchor, each
	## via-point, end) run through a free-hanging piecewise catenary
	## solve -- the via-points themselves sit on an obstacle's real
	## boundary, but the catenary curve BETWEEN them is never itself
	## checked against that (or any other) obstacle. Confirmed via
	## ablation (temporarily forcing REFERENCE_BLEND_STRENGTH to 0,
	## reverted after confirming): with the blend off, two tether
	## lengths only 0.1m apart converged to nearly identical, smooth
	## kink angles (~78deg both); with the blend at its normal strength,
	## the SAME two lengths diverged to 49.2deg vs 31.2deg -- proving
	## the blend was pulling the live, already-correctly-routed rope
	## point back toward a reference shape that itself cuts back through
	## the obstacle for one of those two lengths (the piecewise
	## catenary's own sag shape is not obstacle-aware, so a barely-
	## different total_length can genuinely produce a qualitatively
	## different, sometimes box-violating, free-hang shape even though
	## the via-points bounding it are both on the real boundary). Every
	## live rope point downstream fights this blend, every iteration,
	## every frame, for as long as the disagreement exists -- exactly
	## the "safety_pass_engaged_count climbing continuously, never
	## resting" signature already used elsewhere in this file to name
	## a correction that structurally can't converge, not one that's
	## occasionally wrong.
	##
	## Fix: run reference_curve itself through the SAME obstacle-
	## clearance correction the live points get (_closest_point_on_box_
	## boundary_3d/_point_to_box_clearance, the same path-direction-aware
	## tie-break from this branch's own prior Manifold fix) before it's
	## used as the blend target for the rest of this frame -- so the
	## reference the live points get pulled TOWARD can never itself
	## violate clearance, and the blend can only ever help converge
	## faster, never fight the wrap correction it used to periodically
	## undo. Applied to BOTH branches above (not just the obstacle
	## ["found"] one) for defense-in-depth -- the AABB-based
	## wrap_candidates prefilter below can still legitimately flag a
	## nearby member the via-point walk's own single-first-crossing
	## logic didn't route around, and correcting the reference curve
	## against it costs nothing extra when there's truly nothing to
	## correct (the per-point test is a no-op unless already
	## penetrating).
	reference_curve = _apply_wrap_correction_to_curve(reference_curve, wrap_candidates)
	## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-22, "point-level
	## flicker"/"safety pass engaged climbing at rest" investigation).
	## _apply_wrap_correction_to_curve moves EACH point independently to
	## clear an obstacle -- it has no notion of preserving the UNIFORM
	## segment spacing (visual_length / (ROPE_POINT_COUNT-1)) the live
	## rope's own distance constraint enforces every iteration, so a
	## corrected curve routinely comes out with non-uniform segment
	## lengths near the correction (confirmed via a temporary debug print
	## at TMS's own static TopFrameCollision repro -- position hold,
	## tether fixed at 9.5m: reference_curve's own segments near the
	## correction measured 0.437531/0.362870/0.372699m against a required
	## uniform 0.365529m, a real, persistent ~20% stretch on one side).
	## This created a genuine, unresolvable tug-of-war: the reference
	## blend pulls live points toward these non-uniformly-spaced
	## positions every iteration, while the distance constraint (which
	## MUST run every iteration to keep chain_length tracking
	## visual_length) pulls the SAME points back toward uniform spacing,
	## undoing part of the blend's own progress -- confirmed this is the
	## actual dominant mechanism (not bending, not easing, not a hit-test
	## margin gap) via direct ablation: forcing BEND_STIFFNESS to 0.1,
	## disabling segment_correction_ease_by_depth outright, and fixing an
	## unrelated, genuinely-real margin gap in _apply_segment_wrap_
	## correction's own hit-test box (see that function's own call site
	## comment) each individually left the resulting safety_pass_engaged_
	## count's growth rate completely unchanged (~19-21 engagements/
	## second in every single variant) -- only re-uniformizing THIS
	## curve's own spacing actually addresses the conflicting invariant.
	## Fixed by resampling the corrected curve back to uniform arc length
	## via _resample_polyline_uniform_arc_length (the SAME helper the
	## wrap-aware seed/reference machinery already uses for exactly this
	## "same point count, evenly spaced along the path" need elsewhere in
	## this file) -- reparametrizes points ALONG the identical, already-
	## corrected (non-penetrating) path, so the curve's own shape and
	## clearance are unchanged; only which exact points along it get used
	## as blend targets changes, now evenly spaced to match what the
	## distance constraint itself wants. Even in the rare case a locally
	## sharp correction means a straight sub-segment between two
	## resampled points grazes back toward the obstacle, _apply_wrap_
	## safety_pass remains the same unconditional, independent hard
	## guarantee on the LIVE points regardless -- this fix only removes a
	## wasteful, invisible (see this investigation's own report:
	## max_point_jitter measured 0.0000 throughout) tug-of-war, it does
	## not touch or weaken that separate guarantee.
	reference_curve = _resample_polyline_uniform_arc_length(reference_curve, ROPE_POINT_COUNT)
	## TRIED AND REVERTED: also re-running _apply_wrap_correction_to_curve
	## a second time here, in case resampling itself reintroduced a tiny
	## graze on a straight sub-segment (see the comment above for that
	## disclosed risk) -- confirmed via direct re-test that this made no
	## measurable difference (safety_pass_engaged_count's own growth rate
	## was identical with or without it), so the small residual disclosed
	## in this task's own report is NOT coming from a resampling
	## artifact; it's a separate, smaller-scale remainder this fix didn't
	## fully close. Not kept, to avoid unnecessary complexity for zero
	## measured benefit.

	## Eased route transitions (tether-hard-pivot, 2026-07-22, stationary-
	## payout live-play investigation: "position+heading+altitude hold,
	## just paying tether out/in, tether still jumps around and cuts
	## through the top AND bottom plates"). Root cause, confirmed via a
	## dedicated --rope-test-continuous-payout repro with the ROV frozen
	## and only tether_length_meters growing (Snyman's own exact real
	## setup -- the previous route-continuity fix was only verified
	## against ORBIT motion, never pure stationary payout): even after
	## fixing the straight-line-vs-curve validity-check bug in the
	## hysteresis added earlier this same investigation (see
	## VIA_POINT_HYSTERESIS_MARGIN_METERS' own comment), the via-point
	## walk still legitimately finds a genuinely DIFFERENT via-point count
	##/member sequence several times over just a couple of seconds of
	## pure slack growth (2 points -> 1 -> 2 -> 3 -> 2 -> 1 -> 0,
	## cycling through TopFrame/PostBackRight/PostFrontRight/BasePlatform/
	## Valve5Guard) -- these are each individually REAL, confirmed via
	## the hysteresis's own curve-clear check (the fresh result actually
	## is a meaningfully different, valid route, not a near-tie the
	## hysteresis should suppress), but reference_curve previously jumped
	## to each new shape INSTANTLY the moment the walk found it, which
	## REFERENCE_BLEND_STRENGTH's per-iteration pull then drags the live
	## rope points toward within a frame or two -- a real, necessary
	## transition rendered as a visible snap rather than a smooth pass-
	## off. Fixed by blending reference_curve itself toward its own fresh
	## target a little at a time (REFERENCE_CURVE_EASE_RATE) instead of
	## using it outright -- _prev_reference_curve holds last frame's own
	## already-eased result, both arrays are always exactly ROPE_POINT_
	## COUNT long (via _solve_piecewise_catenary_multi's own uniform-
	## arc-length resampling, or CatenarySolver.solve's own point_count
	## argument for the no-obstacle branch), so a per-point lerp is always
	## well-defined with no resampling of my own needed. Originally
	## skipped entirely on any needs_reset frame -- a reseed rebuilds
	## _rope_points itself fresh from the CURRENT via-points, so easing
	## the reference curve at the same moment would make REFERENCE_BLEND_
	## STRENGTH drag those freshly-reseeded, already-correct points back
	## toward a deliberately-lagging target, fighting the reseed's own
	## fresh-start guarantee -- same "one system dragging another back
	## toward a stale target" failure pattern this file has already
	## documented and fixed for a different mismatch once before (see
	## this same reference_curve's own "kink swings between adjacent
	## tether lengths" fix comment above).
	##
	## TRIED AND REVERTED, twice (tether-hard-pivot, 2026-07-22, same
	## stationary-payout investigation -- see REFERENCE_CURVE_EASE_RATE's
	## own comment for the full story of both attempts and the controlled
	## A/B methodology that caught the first one being a misread of this
	## repro's own real-time-driven run-to-run jitter, not a real effect).
	## Attempt 1: a since-removed RESEED_EASE_RATE constant blended the
	## reseed's own fresh seed shape in from the existing _rope_points,
	## for the slack-growth-only reset trigger specifically, instead of
	## overwriting outright. A proper multi-run controlled A/B (not a
	## single before/after pair) showed peak kink angle overlapping
	## heavily whether that easing was on or off -- no reliable effect --
	## because the per-ITERATION REFERENCE_BLEND_STRENGTH pull further
	## down runs every substep of every frame regardless of needs_reset,
	## always toward the fresh, un-eased reference_curve, and converges
	## most of the way back to it within the SAME frame the reseed had
	## just eased away from. Attempt 2 (this block, tried and reverted):
	## also eased reference_curve itself on slack-only reset frames, so
	## the per-iteration pull would chase an eased target instead of
	## erasing attempt 1's easing. This measurably made a specific
	## transition WORSE: max_kink_angle_deg spiked to 80.8deg (worse than
	## either the no-easing baseline or attempt 1 alone), because
	## reference_curve and the reseed target were then both independently
	## chasing the SAME continuously-moving slack-growth target at the
	## same lag, and that stacked lag between chain_length and its true
	## target (2.6m undershoot vs. the usual <1m) resolved in one large
	## catch-up jump. Both attempts reverted -- this block is back to its
	## original "not needs_reset, full stop" skip condition. A real fix
	## for the topology-change kink jump (genuinely different via-point
	## counts producing genuinely different curve shapes -- confirmed
	## real and necessary, not flicker or penetration, see this task's
	## own report) likely needs to act on the per-iteration blend itself
	## during a detected route-topology-change window (delicate, since
	## that same blend is also what keeps reference_curve's own obstacle-
	## clearance correction from being fought -- see this curve's "kink
	## swings between adjacent tether lengths" fix comment above), or a
	## per-via-point weighted fade rather than a whole-curve/whole-seed
	## lerp -- neither attempted here, left as the concrete next step.
	if not needs_reset and _prev_reference_curve.size() == reference_curve.size():
		for i in range(reference_curve.size()):
			reference_curve[i] = _prev_reference_curve[i].lerp(reference_curve[i], REFERENCE_CURVE_EASE_RATE)
	_prev_reference_curve = reference_curve

	## Substepping (Macklin et al., "Small Steps in Physics Simulation"):
	## splits the frame's own delta into ROPE_SUBSTEP_COUNT smaller
	## steps, each with its OWN fresh Verlet prediction (using
	## delta/N, not the full frame delta) followed by
	## ROPE_SUBSTEP_CONSTRAINT_ITERATIONS constraint passes -- rather
	## than one big prediction for the whole frame followed by many
	## passes all fighting to correct the same, larger predicted error.
	## The paper's finding, re-confirmed here (see these two consts'
	## own comments for the numbers): since acceleration's contribution
	## scales with delta^2, N substeps shrink that per-step error by
	## 1/N^2 each, while a Gauss-Seidel pass only ever reduces the
	## RESIDUAL of whatever error the prediction already has -- so more,
	## smaller predictions beat more passes chasing a single large one.
	##
	## sweep_toggle is a FRAME-level counter (not reset every substep)
	## so the distance sweep's forward/backward alternation still
	## progresses continuously across the whole frame's worth of
	## substeps*iterations, rather than restarting at "forward" every
	## substep and biasing the total sweep count toward that direction.
	##
	## substep_damping is ROPE_VELOCITY_DAMPING re-derived to apply once
	## per SUBSTEP instead of once per frame: ROPE_VELOCITY_DAMPING was
	## tuned assuming a single damping multiply per frame, so naively
	## applying it N times per frame (once per substep) would compound
	## to ROPE_VELOCITY_DAMPING^N of damping per frame -- e.g. 0.96^8 =
	## 0.72, 0.96^16 = 0.52 -- silently making the chain far more
	## sluggish/overdamped the more substeps are used, entangling this
	## timestep-subdivision change with a damping-tuning change. Taking
	## the Nth root here keeps the CUMULATIVE per-frame damping pinned
	## to exactly ROPE_VELOCITY_DAMPING regardless of ROPE_SUBSTEP_COUNT,
	## which is what isolates substepping's own effect (smaller-delta
	## Verlet predictions, per the paper) from any change in how quickly
	## motion decays.
	var clamped_delta: float = minf(delta, ROPE_MAX_DELTA)
	var substep_delta: float = clamped_delta / float(ROPE_SUBSTEP_COUNT)
	var substep_delta_squared: float = substep_delta * substep_delta
	var substep_damping: float = pow(ROPE_VELOCITY_DAMPING, 1.0 / float(ROPE_SUBSTEP_COUNT))
	var sweep_toggle: int = 0

	## XPBD Lagrange multiplier for the bending constraint (see
	## BEND_COMPLIANCE), one slot per interior point -- accumulates
	## across every substep*iteration within THIS frame (see the
	## bending pass below) and is naturally reset to 0 next frame since
	## this is a fresh local array every _simulate_rope() call, matching
	## XPBD's own "reset lambda once per timestep" convention.
	var bend_lambda: PackedFloat32Array = PackedFloat32Array()
	bend_lambda.resize(ROPE_POINT_COUNT)

	## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- leg_correction_magnitude/
	## correction_by_pass need a BEFORE snapshot of _rope_points, taken
	## from OUTSIDE the substep/iteration loop and the later safety pass,
	## to measure what those passes actually DO without touching either
	## of their own function bodies (per this tracker's "never modify
	## existing physics/solver logic" rule -- a pure .duplicate() read
	## here changes nothing about what runs below). Gated behind the same
	## flag check _log_leg_trace's own early-return uses, so this is
	## genuinely zero-cost (no duplicate() call at all) on every frame
	## neither --leg-trace nor --leg-trace-csv= was passed.
	var leg_trace_pre_substep_snapshot: PackedVector3Array = PackedVector3Array()
	if _leg_trace_logging or _leg_trace_csv_file != null:
		leg_trace_pre_substep_snapshot = _rope_points.duplicate()

	for substep in range(ROPE_SUBSTEP_COUNT):
		## Position Verlet: velocity is implicit in how far a point
		## moved since last substep, so there's no separate velocity
		## state to keep in sync -- just the two position snapshots,
		## updated every substep so implicit velocity/damping stays
		## correct across the whole chain of substeps, not just once per
		## frame. Endpoints (index 0 and the last) are excluded here and
		## pinned outright below instead, so they never pick up a
		## gravity/current drift of their own.
		for i in range(1, ROPE_POINT_COUNT - 1):
			var current_pos: Vector3 = _rope_points[i]
			var implicit_velocity: Vector3 = (current_pos - _rope_prev_points[i]) * substep_damping
			_rope_prev_points[i] = current_pos
			_rope_points[i] = current_pos + implicit_velocity + acceleration * substep_delta_squared

		_rope_points[0] = anchor
		_rope_points[ROPE_POINT_COUNT - 1] = end
		_rope_prev_points[0] = anchor
		_rope_prev_points[ROPE_POINT_COUNT - 1] = end

		for iteration in range(ROPE_SUBSTEP_CONSTRAINT_ITERATIONS):
			var forward: bool = sweep_toggle % 2 == 0
			sweep_toggle += 1
			## tether-hard-pivot (2026-07-15): back to the single,
			## unmodified distance sweep -- the pin-aware split sweep
			## from the two prior attempts on this branch is gone along
			## with the rest of the pin/episode state machine (see
			## segment_correction_ease_by_depth's own comment). Live
			## wrap enforcement now happens entirely in
			## _apply_segment_wrap_correction, at the end of this same
			## iteration, not here.
			_apply_distance_constraint_sweep(forward, segment_length, anchor, end)

			## Bending constraint (Position-Based Dynamics, Muller et al.) --
			## replaces the old magnitude-gated Laplacian smoothing pass. THIS
			## is what actually fixes the "lightning bolt" zigzag reported at
			## higher current strengths. Root cause: the distance constraints
			## above only ever enforce how FAR apart adjacent points are,
			## never the ANGLE between consecutive segments, so a maximally
			## jagged zigzag satisfies "every segment is exactly
			## segment_length" exactly as well as a smooth curve does --
			## nothing in a pure distance solve prefers one over the other.
			## Confirmed via DebugRopeTest's kink-angle metric with the
			## radius clamp fully disabled, iteration count raised 10x (4 ->
			## 40), damping halved, and sweep direction forced one-way: none
			## of those changed the zigzag at all (same ~87-98 degree kink
			## angle every time), which is what pointed at a missing
			## constraint TYPE rather than insufficient iteration/damping/
			## ordering of the existing ones -- and reproduced identically
			## under pure gravity with zero current, ruling out current
			## itself as the cause too (it just happened to be the scenario
			## that made it visible).
			##
			## Judges the actual bend ANGLE at each interior point
			## (e1.angle_to(e2) between the two segments either side of it,
			## 0 = perfectly straight), not displacement magnitude like the
			## smoothing pass this replaced. A smooth catenary has small
			## per-segment angles at ANY scale, so correction_strength
			## self-limits toward zero on an already-smooth curve without
			## needing a separate magnitude gate; a fold/zigzag has a large
			## angle at one vertex regardless of scale, and gets pulled hard
			## back toward straight. The old magnitude-gated pass judged
			## displacement SIZE, which doesn't generalize across
			## slack-to-span ratios (a flat trigger fraction that killed
			## short-span kinks also ate long-span sag, and vice versa) --
			## this generalizes because bend angle, unlike displacement, has
			## the same meaning at any scale. Runs at every interior point
			## including the two adjacent to the pinned endpoints (index 1
			## and ROPE_POINT_COUNT-2), unlike the old pass where those two
			## points were the ones most likely to have a large-enough
			## deviation to fold BEHIND their own pinned neighbor before a
			## flat trigger caught it -- see the endpoint fold-back guard
			## further down, kept as a belt-and-braces safety net rather than
			## removed now that this constraint should make its job easier.
			for j in range(1, ROPE_POINT_COUNT - 1):
				var p_prev: Vector3 = _rope_points[j - 1]
				var p_curr: Vector3 = _rope_points[j]
				var p_next: Vector3 = _rope_points[j + 1]
				var e1_vec: Vector3 = p_curr - p_prev
				var e2_vec: Vector3 = p_next - p_curr
				if e1_vec.length() < 0.0001 or e2_vec.length() < 0.0001:
					continue
				var e1: Vector3 = e1_vec.normalized()
				var e2: Vector3 = e2_vec.normalized()
				var angle: float = e1.angle_to(e2)
				var mid: Vector3 = (p_prev + p_next) * 0.5
				var d: Vector3 = mid - p_curr
				## bend_target_from_reference_curve (rollback toggle, see
				## its own comment -- default false, this block is a
				## no-op until deliberately enabled). d above is the
				## LIVE segment's own deviation-from-straight (mid minus
				## the actual point); reference_curve is index-aligned
				## with _rope_points (both resampled to ROPE_POINT_COUNT
				## by uniform arc length off the same total rope length,
				## see reference_curve's own resample call above this
				## function), so the identical mid-minus-point formula
				## applied to reference_curve[j-1..j+1] gives d_ref, the
				## IDEAL curve's own deviation-from-straight at this same
				## index -- an apples-to-apples quantity. Subtracting it
				## from d changes what this constraint drives to zero:
				## instead of "any bend at all" (d == 0), it becomes "any
				## bend that doesn't already match the reference curve's
				## own natural shape here" (d == d_ref) -- collapsing
				## back to the existing flat-0 target exactly whenever
				## the reference curve is itself locally straight
				## (d_ref == 0, e.g. a taut span), and only diverging
				## from the old behavior where the reference curve is
				## genuinely, natively curved (ordinary catenary sag).
				if bend_target_from_reference_curve and reference_curve.size() == ROPE_POINT_COUNT:
					var mid_ref: Vector3 = (reference_curve[j - 1] + reference_curve[j + 1]) * 0.5
					var d_ref: Vector3 = mid_ref - reference_curve[j]
					d -= d_ref
				var d_len_sq: float = d.length_squared()
				if d_len_sq < 0.0001:
					continue
				var correction_strength: float = clampf(angle / PI, 0.0, 1.0) * BEND_STIFFNESS
				## XPBD (Muller et al.) -- see BEND_COMPLIANCE's own
				## comment for the full derivation. C := correction_strength
				## * d_len_sq and grad_C := -d specifically so
				## BEND_COMPLIANCE = 0 collapses this exactly to the old
				## `d * correction_strength` hard pass; BEND_COMPLIANCE > 0
				## softens it via the accumulated per-point Lagrange
				## multiplier in bend_lambda.
				var alpha_tilde: float = BEND_COMPLIANCE / substep_delta_squared
				var c_val: float = correction_strength * d_len_sq
				var prev_lambda: float = bend_lambda[j]
				var d_lambda: float = (-c_val - alpha_tilde * prev_lambda) / (d_len_sq + alpha_tilde)
				bend_lambda[j] = prev_lambda + d_lambda
				_rope_points[j] -= d_lambda * d

			## Azimuthal restoring pull -- pulls each free point's
			## out-of-plane (see azimuthal_dir above) offset from the
			## anchor->end line back toward zero, every iteration,
			## alongside the radial clamp above. This is the fix for a
			## real, confirmed rope-simulation bug: gravity (and current)
			## only ever define which way DOWN is, never which HORIZONTAL
			## direction a bowed chain should lean, so nothing previously
			## stopped the chain's bow from slowly precessing/rotating
			## around its own anchor->end axis once a large amount of
			## excess length was forced into a short span -- confirmed via
			## DebugRopeTest point-position dumps showing a chain point
			## swinging over 1.5m, repeatedly, well past any startup
			## transient, specifically in short-span/high-relative-slack
			## scenarios (a 25m span with low relative slack was already
			## rock-stable; only short spans with the fraction-of-span cap
			## dominating showed this). Confining each point to the plane
			## containing the line and the net external force (see
			## azimuthal_dir's own comment) gives the system a single,
			## stable "which way it leans" answer instead of a whole
			## family of equally-valid bowed shapes at different azimuthal
			## angles with nothing to prefer one over another.
			if azimuthal_dir != Vector3.ZERO:
				for j in range(1, ROPE_POINT_COUNT - 1):
					var to_point: Vector3 = _rope_points[j] - anchor
					var along: float = clampf(to_point.dot(line_dir), 0.0, line_length)
					var closest_on_line: Vector3 = anchor + line_dir * along
					var perpendicular: Vector3 = _rope_points[j] - closest_on_line
					var azimuthal_offset: float = perpendicular.dot(azimuthal_dir)
					_rope_points[j] -= azimuthal_dir * azimuthal_offset * ROPE_AZIMUTHAL_DAMPING
	
			## Endpoint-adjacent fold-back guard -- keeps the point
			## immediately next to each PINNED endpoint (index 1 next to
			## anchor, index ROPE_POINT_COUNT-2 next to end) from ever
			## swinging to the far side of that endpoint along the primary
			## line direction. Found via the new SAG AMOUNT slider
			## (2026-07-10): unlike every other interior point, points 1
			## and ROPE_POINT_COUNT-2 sit next to a FIXED neighbor that
			## never moves to help share the distance-constraint correction
			## (see _apply_distance_constraint_sweep's `if i != 0`/
			## `if i + 1 != ...` skips), so a large per-sweep correction can
			## push one of these two points past its own pinned neighbor --
			## confirmed via point-position dumps: point 1 landing BEHIND
			## the anchor (negative along-line component) within 2-3
			## frames. Originally, once that happened, the (since-removed)
			## radial sag-clamp stopped helping too -- its `along` term
			## clamped to [0, line_length], so a point behind the anchor got
			## treated as if its FULL distance from the anchor were the
			## perpendicular-from-line term, a much larger, non-restrictive
			## allowance, so nothing pulled it back out on its own. Kept
			## unchanged (per Step 3 of the 2026-07-10 gravity/sag-clamp
			## investigation, see the removed consts' own comment above) as
			## its own belt-and-braces guard rather than assumed redundant
			## after the radial clamp's removal -- re-verified via
			## DebugRopeTest's full matrix with the clamp gone.
			##
			## Measured improvement, NOT a complete fix, for a fast SAG
			## AMOUNT slider drag (0.1->0.3 over 1s) at 6.4m span/3m slack/
			## zero current: before this guard, every run folded
			## permanently to 150-180 degrees within 0.3s. With the guard,
			## repeated identical runs land on EITHER a stable ~14 degrees
			## OR a still-folded 155-165 degrees, roughly evenly -- headless
			## re-runs of the exact same scripted scenario produce different
			## outcomes purely from real-time delta-time jitter between
			## engine invocations, meaning this specific corner is
			## genuinely CHAOTIC/bistable, not just slow to converge. This
			## guard measurably improves the odds (0% stable -> roughly 50%
			## stable across repeated runs) but does not guarantee it.
			##
			## A STATIC (non-ramped) sag fraction at zero current, and a
			## current-direction FLIP mid-flight, both still fold
			## CONSISTENTLY at this same short-span/high-relative-slack
			## combination even with this guard active -- and, importantly,
			## BOTH ALSO ALREADY folded identically at the pre-existing
			## default (0.1) and even at 0.0, before the SAG AMOUNT slider
			## existed at all. That's a separate, previously-undiscovered,
			## deterministic instability in this exact corner (apparently
			## never covered by the original azimuthal-damping validation,
			## which tested weak/moderate/max CURRENT at this span but not
			## zero current or a flip), not something this slider introduces
			## or worsens in kind, and not something a slider-range clamp
			## would help with either, since it reproduces at every fraction
			## tried -- left as a disclosed, out-of-scope limitation
			## needing dedicated follow-up, rather than guessed at further
			## here. A simple directional floor/ceiling -- not a magnitude-
			## tuned correction -- so what it DOES fix stays robust
			## regardless of span, slack ratio, or SAG AMOUNT.
			if line_length > 0.0001 and ROPE_POINT_COUNT > 3:
				var anchor_neighbor_along: float = (_rope_points[1] - anchor).dot(line_dir)
				if anchor_neighbor_along < 0.0:
					_rope_points[1] -= line_dir * anchor_neighbor_along
				var end_neighbor_along: float = (_rope_points[ROPE_POINT_COUNT - 2] - end).dot(line_dir)
				if end_neighbor_along > 0.0:
					_rope_points[ROPE_POINT_COUNT - 2] -= line_dir * end_neighbor_along

			## Reference-curve blend (added 2026-07-18) -- see
			## REFERENCE_BLEND_STRENGTH's own comment. ADDITIVE final nudge
			## after every existing pass this iteration (distance, bend,
			## azimuthal, endpoint guard) has already run -- none of those
			## are touched or reordered, this only adds one more step at the
			## end of each iteration.
			for j in range(1, ROPE_POINT_COUNT - 1):
				_rope_points[j] = _rope_points[j].lerp(reference_curve[j], REFERENCE_BLEND_STRENGTH)

			## tether-hard-pivot (2026-07-15, segment-based multi-point
			## contact) -- true last word each iteration, after
			## distance, bend, azimuthal, endpoint guard, AND the
			## reference blend have all already run. Same "nothing runs
			## after it to undo it" lesson the single-pin reorder fix
			## (prior task on this branch) already proved necessary --
			## kept here even though the mechanism it's protecting is
			## now completely different (many possible live-corrected
			## segments instead of one fixed pinned point).
			_apply_segment_wrap_correction(wrap_candidates)

	## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- AFTER snapshot for the
	## substep/iteration loop above, BEFORE the safety pass below. See
	## leg_trace_pre_substep_snapshot's own comment for why this is a
	## pure, gated, zero-cost-when-off read, not a solver modification.
	## IMPORTANT SCOPE NOTE (disclosed in the Stage 4 commit/report): the
	## eased wrap correction (_apply_segment_wrap_correction, called
	## INSIDE this same loop, once per substep*iteration -- 16x/frame at
	## this file's current ROPE_SUBSTEP_COUNT/ROPE_SUBSTEP_CONSTRAINT_
	## ITERATIONS) is NOT separable from the distance/bend/azimuthal/
	## endpoint-guard/reference-blend passes it's interleaved with inside
	## THIS loop -- there is no clean "before eased pass only" boundary
	## reachable from outside the loop without inserting a read inside
	## it (which would be exactly the kind of solver-body edit the
	## global rules forbid). This snapshot's own delta against
	## leg_trace_pre_substep_snapshot is therefore honestly labeled
	## "pre-safety-pass" (covers ALL of those fused mechanisms together),
	## not "eased-pass" alone.
	var leg_trace_post_substep_snapshot: PackedVector3Array = PackedVector3Array()
	if _leg_trace_logging or _leg_trace_csv_file != null:
		leg_trace_post_substep_snapshot = _rope_points.duplicate()

	## True last word for the WHOLE frame, after every substep and every
	## iteration within it -- see _apply_wrap_safety_pass' own comment
	## for why the eased pass above, despite running many times per
	## frame already, still isn't a hard guarantee under fast enough
	## real motion. Reuses the same wrap_candidates prefilter built once
	## at the top of this function.
	_apply_wrap_safety_pass(wrap_candidates)

	## Sustained-divergence detection (see ROPE_DIVERGENCE_ANGLE_THRESHOLD_DEG/
	## ROPE_DIVERGENCE_FRAME_COUNT's own comments) -- computed once per
	## frame from the settled chain THIS frame produced, across ALL
	## interior points (not just one measured end), so the collapse gets
	## caught wherever it actually starts rather than only at the ROV end
	## it happened to be observed at during diagnosis. Feeds
	## _divergence_frame_count, read by needs_reset at the START of the
	## NEXT call -- one frame of lag between "this frame diverged" and
	## "next frame reseeds" is inherent to that persistent-state pattern
	## (same as _seeded_slack/_seeded_force_dir) and immaterial given the
	## confirmed ~25-30 frame runway before an actual collapse locks in.
	var max_bend_angle_deg: float = 0.0
	for j in range(1, ROPE_POINT_COUNT - 1):
		var e1_div: Vector3 = _rope_points[j] - _rope_points[j - 1]
		var e2_div: Vector3 = _rope_points[j + 1] - _rope_points[j]
		if e1_div.length() < 0.0001 or e2_div.length() < 0.0001:
			continue
		var angle_div_deg: float = rad_to_deg(e1_div.normalized().angle_to(e2_div.normalized()))
		max_bend_angle_deg = maxf(max_bend_angle_deg, angle_div_deg)
	if max_bend_angle_deg > ROPE_DIVERGENCE_ANGLE_THRESHOLD_DEG:
		_divergence_frame_count += 1
	else:
		_divergence_frame_count = 0

	_apply_structure_collision()

	## Item #6 live-flight-test HUD diagnostics (2026-08-11) -- see
	## _live_kink_angle_deg's own header comment for why this is a
	## separate, always-on copy of hud_telemetry.gd's own kink_raw_max_
	## deg formula rather than a read of that gated copy. Placed here
	## (after _apply_structure_collision, before the leg-trace block
	## below) so it reflects THIS frame's fully-settled _rope_points,
	## same as everything the leg-trace block below reads.
	var live_kink_raw_max_deg: float = 0.0
	for live_kink_i in range(1, ROPE_POINT_COUNT - 1):
		var live_kink_seg_in: Vector3 = _rope_points[live_kink_i] - _rope_points[live_kink_i - 1]
		var live_kink_seg_out: Vector3 = _rope_points[live_kink_i + 1] - _rope_points[live_kink_i]
		if live_kink_seg_in.length() < 0.0001 or live_kink_seg_out.length() < 0.0001:
			continue
		live_kink_raw_max_deg = maxf(live_kink_raw_max_deg, rad_to_deg(live_kink_seg_in.angle_to(live_kink_seg_out)))
	_live_kink_angle_deg = live_kink_raw_max_deg

	## LEG_TRACE_TRACKER_SPEC.md Stage 1 -- see _log_leg_trace's own header
	## comment. default_obstacle (this frame's LOCAL result, not the
	## _default_taut_result member var, which is blanked to {} whenever
	## taut_solver_parallel_enabled is off -- see that block's own comment
	## above) is always accurate regardless of the parallel-enabled toggle,
	## so DEFAULT rows are traced every frame; NEW_SOLVER rows only trace
	## the frames find_taut_via_points_sag_aware was actually called.
	_log_leg_trace(anchor, end, total_length, default_obstacle["via_points"], default_obstacle["via_point_members"], current_strength, current_direction_degrees, delta, segment_length, wrap_candidates, leg_trace_pre_substep_snapshot, leg_trace_post_substep_snapshot)

	return _rope_points


## LEG_TRACE_TRACKER_SPEC.md Stage 1 (Foundation) -- diagnostic-only,
## zero-cost when neither --leg-trace nor --leg-trace-csv= was passed (the
## early-return below is the ONLY new work done on every other frame; no
## existing physics/solver code above was touched to gather any of this).
## Called once per _simulate_rope() frame, after both routers' via-points
## for THIS frame are already known. NEW_SOLVER rows only emitted when
## taut_solver_parallel_enabled is on (the only time find_taut_via_points_
## sag_aware is ever called) -- honest silence rather than fabricating
## stale/duplicate data the frames it wasn't computed.
func _log_leg_trace(anchor: Vector3, end: Vector3, total_length: float, default_via_points: Array[Vector3], default_via_point_members: Array[String], current_strength: float, current_direction_degrees: float, delta: float, segment_length: float, wrap_candidates: Array[Dictionary], pre_substep_snapshot: PackedVector3Array, post_substep_snapshot: PackedVector3Array) -> void:
	if not _leg_trace_logging and _leg_trace_csv_file == null:
		return
	var frame_index: int = Engine.get_physics_frames()
	## Same Time.get_ticks_msec()-based real-time convention Phase A2's own
	## grace-window state already uses (see LEG_TRACE_TRACKER_SPEC.md Stage
	## 1's elapsed_time_seconds bullet) -- real elapsed time, not a frame
	## count, so CSV rows stay comparable across runs with different
	## physics-frame rates.
	var elapsed_time_seconds: float = Time.get_ticks_msec() / 1000.0
	## LEG_TRACE_TRACKER_SPEC.md Stage 7 -- hud_run_elapsed_seconds.
	## Mirrors hud_telemetry.gd's own _run_elapsed_seconds update order
	## exactly: accumulate by delta FIRST, then reset to 0.0 if this is
	## the exact frame the falling edge (docked -> not docked) occurs,
	## so an undock frame's own logged value is 0.0, same as the HUD's.
	_leg_trace_hud_run_elapsed_seconds += delta
	var docked_now: bool = RovState.docked
	if _leg_trace_prev_docked and not docked_now:
		_leg_trace_hud_run_elapsed_seconds = 0.0
	_leg_trace_prev_docked = docked_now
	## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 2 -- reseed_count/reseed_
	## this_frame. Computed ONCE here (not in _log_leg_trace_router, which
	## runs twice per frame -- see this stage's own spec section for why
	## a naive diff placed there would corrupt the second router's own
	## row). _reseed_count is a plain, already-existing instance int, read
	## directly -- not a new value, just a new exposure of one.
	_leg_trace_reseed_this_frame = _leg_trace_prev_reseed_count != -1 and _reseed_count != _leg_trace_prev_reseed_count
	_leg_trace_prev_reseed_count = _reseed_count
	## LEG_TRACE_TRACKER_SPEC.md Stage 8 -- live_clearance_meters/
	## live_clearance_member_name. REDUNDANT recomputation, NOT a read of
	## the cached live_clearance_meters member var -- see this stage's
	## own spec section for why a direct var-read here would be
	## one-frame-stale (_update_live_clearance runs AFTER _simulate_rope
	## returns, but this function runs BEFORE it returns, from deep
	## inside _simulate_rope itself). Byte-for-byte mirrors
	## _update_live_clearance's own algorithm, against THIS frame's
	## already-final _rope_points (nothing mutates it between here and
	## _simulate_rope's own return) instead of last frame's cached
	## result. Same _wrap_members list, same static
	## _point_to_box_clearance helper (negative = penetrating, positive
	## = outside), same range(1, size-1) endpoint-exclusion convention
	## _update_live_clearance itself already uses.
	_leg_trace_live_clearance_meters = INF
	_leg_trace_live_clearance_member_name = ""
	## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- per-member running minimum,
	## reset to INF for every known member at the top of each frame (same
	## sentinel the global min above uses) so a member that happens not to
	## be literally closest to ANY sampled point this frame still logs a
	## real (large, positive) clearance number rather than a leftover
	## value from a previous frame.
	_leg_trace_live_clearance_by_member.clear()
	for leg_trace_reset_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
		_leg_trace_live_clearance_by_member[leg_trace_reset_member_name] = INF
	for leg_trace_clearance_i in range(1, _rope_points.size() - 1):
		var leg_trace_clearance_point_world: Vector3 = global_transform * _rope_points[leg_trace_clearance_i]
		for leg_trace_clearance_member in _wrap_members:
			var leg_trace_clearance_local_point: Vector3 = (leg_trace_clearance_member["transform_inverse"] as Transform3D) * leg_trace_clearance_point_world
			var leg_trace_clearance_result: Dictionary = _point_to_box_clearance(leg_trace_clearance_local_point, leg_trace_clearance_member["half_extents"])
			var leg_trace_clearance_value: float = leg_trace_clearance_result["clearance"]
			if leg_trace_clearance_value < _leg_trace_live_clearance_meters:
				_leg_trace_live_clearance_meters = leg_trace_clearance_value
				_leg_trace_live_clearance_member_name = leg_trace_clearance_member["name"]
			## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- same loop, same already-
			## computed leg_trace_clearance_value, zero new geometry/
			## intersection math: track a running minimum PER MEMBER
			## alongside the single shared global minimum above, so a
			## penetrating member's own clearance can no longer be silently
			## discarded just because a different, merely-near member's
			## clearance happens to be numerically smaller the same frame
			## (the exact OPEN ITEM #5 scope gap this stage closes).
			var leg_trace_clearance_member_name: String = leg_trace_clearance_member["name"]
			if _leg_trace_live_clearance_by_member.has(leg_trace_clearance_member_name) and leg_trace_clearance_value < float(_leg_trace_live_clearance_by_member[leg_trace_clearance_member_name]):
				_leg_trace_live_clearance_by_member[leg_trace_clearance_member_name] = leg_trace_clearance_value
	## LEG_TRACE_TRACKER_SPEC.md Stage 19 -- segment-vs-box per-member/
	## global running minimum, testing all 26 rendered segments (_rope_
	## points[i] to _rope_points[i+1], i in range(0, ROPE_POINT_COUNT - 1))
	## against each active _wrap_member's box, closing the discrete-point-
	## sampling blind spot the point-based loop above cannot see (a post
	## entirely between two flanking _rope_points). Same reset-to-INF-per-
	## member convention the point-based block above uses. Deliberately
	## tests ALL 26 segments, not just the 24 fully interior ones -- see
	## Stage 19's own spec section "Endpoint coverage note" for why the
	## two segments touching the anchor/end points are still tested even
	## though the point loop above excludes those two points themselves.
	_leg_trace_live_segment_clearance_meters = INF
	_leg_trace_live_segment_clearance_member_name = ""
	_leg_trace_live_segment_clearance_segment_index = -1
	_leg_trace_live_segment_clearance_by_member.clear()
	for leg_trace_segment_reset_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
		_leg_trace_live_segment_clearance_by_member[leg_trace_segment_reset_member_name] = INF
	for leg_trace_segment_i in range(0, ROPE_POINT_COUNT - 1):
		var leg_trace_segment_a_world: Vector3 = global_transform * _rope_points[leg_trace_segment_i]
		var leg_trace_segment_b_world: Vector3 = global_transform * _rope_points[leg_trace_segment_i + 1]
		for leg_trace_segment_member in _wrap_members:
			var leg_trace_segment_a_local: Vector3 = (leg_trace_segment_member["transform_inverse"] as Transform3D) * leg_trace_segment_a_world
			var leg_trace_segment_b_local: Vector3 = (leg_trace_segment_member["transform_inverse"] as Transform3D) * leg_trace_segment_b_world
			var leg_trace_segment_clearance_result: Dictionary = _segment_to_box_clearance(leg_trace_segment_a_local, leg_trace_segment_b_local, leg_trace_segment_member["half_extents"])
			var leg_trace_segment_clearance_value: float = leg_trace_segment_clearance_result["clearance"]
			if leg_trace_segment_clearance_value < _leg_trace_live_segment_clearance_meters:
				_leg_trace_live_segment_clearance_meters = leg_trace_segment_clearance_value
				_leg_trace_live_segment_clearance_member_name = leg_trace_segment_member["name"]
				_leg_trace_live_segment_clearance_segment_index = leg_trace_segment_i
			var leg_trace_segment_member_name: String = leg_trace_segment_member["name"]
			if _leg_trace_live_segment_clearance_by_member.has(leg_trace_segment_member_name) and leg_trace_segment_clearance_value < float(_leg_trace_live_segment_clearance_by_member[leg_trace_segment_member_name]):
				_leg_trace_live_segment_clearance_by_member[leg_trace_segment_member_name] = leg_trace_segment_clearance_value
	## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 4 -- [POST_PENETRATION]
	## console tag, mirroring [TENSION_STARVATION]'s own exact pattern
	## (Stage 2). Computed/printed ONCE per frame here (same "once per
	## frame not per leg" convention live_clearance_meters itself already
	## establishes), not per leg/per router, to avoid duplicate warnings
	## for the same event. "Post-shaped" = this system's own existing
	## is_plate_like == false definition (_closest_point_on_box_boundary_
	## 3d's own "Post-like (or non-plate) members" branch), looked up via
	## the already-existing _leg_trace_find_member helper (Stage 3) --
	## empty Dictionary (member not found / member_name == "") is falsy
	## for .get("is_plate_like", true) below, so a "no member" case reads
	## as NOT post-shaped and is correctly skipped rather than misfiring.
	if _leg_trace_logging and _leg_trace_live_clearance_member_name != "":
		var leg_trace_post_check_surface_meters: float = _leg_trace_live_clearance_meters - tether_tube_radius
		if leg_trace_post_check_surface_meters < 0.0:
			var leg_trace_post_check_member: Dictionary = _leg_trace_find_member(_leg_trace_live_clearance_member_name)
			if not leg_trace_post_check_member.is_empty() and not bool(leg_trace_post_check_member.get("is_plate_like", true)):
				print("[POST_PENETRATION] frame_index=%d t=%.3fs member=%s live_clearance_surface_meters=%.4f" % [
					frame_index, elapsed_time_seconds, _leg_trace_live_clearance_member_name, leg_trace_post_check_surface_meters,
				])
	## LEG_TRACE_TRACKER_SPEC.md Stage 9 -- live_clearance_surface_meters
	## is computed inline at the print/store_line call sites below as
	## `_leg_trace_live_clearance_meters - tether_tube_radius`, not a
	## separate member var here -- both operands are already correctly-
	## timed member/export vars readable from any function on this
	## script, so no new state or redundant computation is needed. An
	## ESTIMATE (sphere-radius offset from a single centerline point),
	## not a true tube-vs-box query -- see this stage's own spec section.
	## Redundant per-frame displacement/delta -- see
	## _leg_trace_prev_rov_position's own declaration comment for why this
	## is a fresh, tracker-only sample rather than a reused existing value.
	var rov_velocity: Vector3 = Vector3.ZERO
	if _leg_trace_prev_rov_position_valid and delta > 0.0:
		rov_velocity = (_rov.global_position - _leg_trace_prev_rov_position) / delta
	_leg_trace_prev_rov_position = _rov.global_position
	_leg_trace_prev_rov_position_valid = true

	## LEG_TRACE_TRACKER_SPEC.md Stage 3's kink_angle_deg reads _rope_points
	## (the ONE live, actually-simulated rope chain -- see
	## _log_leg_trace_router's own header comment on why this is only
	## trustworthy for whichever router is ACTUALLY driving it this frame).
	## Mirrors _simulate_rope's own drive-selection exactly (see that
	## block's "obstacle = _parallel_taut_result if taut_solver_drive_
	## visible_rope" line above in this same function) rather than
	## re-deriving a different rule. Stage 4's own _rope_points-dependent
	## fields (correction_by_pass, implicit_verlet_velocity, tunneling_
	## risk, segment_residual_error_meters/pct) reuse this SAME gate.
	var default_is_driving: bool = not (taut_solver_parallel_enabled and taut_solver_drive_visible_rope)
	var new_solver_is_driving: bool = taut_solver_parallel_enabled and taut_solver_drive_visible_rope

	## --- LEG_TRACE_TRACKER_SPEC.md Stage 4 -- frame-level fields, same
	## value on every row this frame regardless of router (there is
	## exactly one physically-simulated rope; its own solver-health stats
	## don't depend on which router's via-points fed into it) ---
	var physics_dt: float = delta
	## [STUTTER_FRAME] threshold -- reuses ROPE_MAX_DELTA (0.05s) rather
	## than inventing a new arbitrary number: that existing constant is
	## THE point this file's own author already identified as "long
	## enough a frame that the solver needs to clamp delta to stay
	## stable" (see clamped_delta's own comment, "Substepping" section,
	## above in this function) -- exactly the failure mode Stage 4's own
	## spec text describes ("a single long frame creating a gap the
	## tether can't span"). A raw, unclamped delta crossing this same
	## line is the most directly-justified, already-reasoned-about
	## threshold available, not a fresh guess.
	if _leg_trace_logging and delta > ROPE_MAX_DELTA:
		print("[STUTTER_FRAME] frame_index=%d t=%.3fs physics_dt=%.4f exceeds ROPE_MAX_DELTA=%.4f" % [frame_index, elapsed_time_seconds, delta, ROPE_MAX_DELTA])
	## solver_iteration_count -- SCOPE-DISCLOSED: covers only the core,
	## fixed-count distance/bend substep solve (ROPE_SUBSTEP_COUNT x
	## ROPE_SUBSTEP_CONSTRAINT_ITERATIONS, both constant, no early exit,
	## so this is exactly knowable without touching solver internals).
	## Does NOT include _apply_wrap_safety_pass's own separate, DYNAMIC
	## iteration count (up to WRAP_SAFETY_PASS_MAX_ITERATIONS=50, with an
	## internal early-exit this tracker has no way to observe from
	## outside without editing that function's own body -- forbidden by
	## the global rules). See hit_iteration_cap's own comment below for
	## the direct consequence of this gap.
	var solver_iteration_count: int = ROPE_SUBSTEP_COUNT * ROPE_SUBSTEP_CONSTRAINT_ITERATIONS
	## max_correction_this_iteration/converged -- a redundant, READ-ONLY
	## analysis pass (_leg_trace_max_would_be_correction below) over the
	## FINAL, already-settled _rope_points against wrap_candidates, using
	## the same _point_to_box_clearance (existing, pure, static, already
	## used by _apply_wrap_safety_pass itself) and the same margined-box
	## formula that function already uses -- this measures "if the safety
	## pass ran one more analysis pass right now, how much correction
	## would it still find," an honest residual/converged reading, NOT a
	## replay of the pass's own actually-recorded internal history (which
	## isn't observable from outside -- see hit_iteration_cap below).
	var max_correction_this_iteration: float = _leg_trace_max_would_be_correction(wrap_candidates)
	var converged: bool = max_correction_this_iteration < LEG_TRACE_CONVERGENCE_EPSILON_METERS
	## Item #6 -- see _leg_trace_live_converged's own header comment.
	_leg_trace_live_converged = converged
	## hit_iteration_cap -- GENUINELY NOT OBSERVABLE from outside
	## _apply_wrap_safety_pass without editing that function's own body to
	## record its final safety_iteration count/exit reason, which the
	## global rules explicitly forbid ("never modify existing physics/
	## solver logic to gather a value"). Always "UNKNOWN" rather than
	## fabricating True/False from converged above -- converged==false
	## could mean EITHER "hit the cap" OR "a genuinely unresolvable
	## geometric conflict," and conflating the two is exactly what Stage
	## 4's own spec text says this field must NOT do ("distinct from
	## converged"). Disclosed prominently in this stage's own report.
	var hit_iteration_cap: String = "UNKNOWN"

	## --- LEG_TRACE_TRACKER_SPEC.md Stage 5 -- frame-level fields ---
	## via_point_set_signature/[TRANSITION]/insert_remove_reason/
	## [INSERT_REMOVE], one call per router (each diffs THAT router's own
	## via_point_members against its own dedicated shadow) -- see
	## _leg_trace_process_insert_remove_events' own header comment for the
	## full inference design and its disclosed INFERRED-not-literal
	## limitation.
	var default_events: Dictionary = _leg_trace_process_insert_remove_events("DEFAULT", default_via_point_members, false, frame_index, elapsed_time_seconds)
	## Only diffed the frames NEW_SOLVER is actually COMPUTED (gated on
	## taut_solver_parallel_enabled alone) -- diffing against an
	## artificial empty set on an un-computed frame would falsely tag
	## every previously-active member as "DISAPPEARED" and desync the
	## shadow from reality; skipping entirely leaves the shadow exactly
	## where it was, so the diff correctly resumes from the real prior
	## state whenever NEW_SOLVER genuinely runs again.
	##
	## FIX (empty-set silent gap, found live during the OPEN ITEM #1
	## investigation, 2026-08-07): this used to ALSO require
	## _parallel_taut_result.get("found", false), which meant a genuinely
	## EMPTY via-point set (a real, valid outcome -- the route is clear)
	## produced NO row/event at all for NEW_SOLVER, unlike DEFAULT (always
	## diffed/traced, gets an explicit "EMPTY" via_point_set_signature
	## when it has no via-points either). _parallel_taut_result is always
	## the full, direct return of find_taut_via_points_sag_aware (with
	## "via_points"/"via_point_members" always present, possibly empty)
	## whenever taut_solver_parallel_enabled is true -- confirmed by
	## reading _simulate_rope's own "if taut_solver_parallel_enabled:"
	## block, which unconditionally assigns _parallel_taut_result to that
	## call's return value every frame it runs, regardless of found --
	## so it's safe to read via_point_members here without the found
	## check. Gating on taut_solver_parallel_enabled alone now gives
	## NEW_SOLVER the SAME "always diffed, EMPTY is a real state" treatment
	## DEFAULT already had, closing the asymmetry.
	var new_solver_events: Dictionary = {}
	if taut_solver_parallel_enabled:
		new_solver_events = _leg_trace_process_insert_remove_events("NEW_SOLVER", _parallel_taut_result["via_point_members"], true, frame_index, elapsed_time_seconds)

	## contact_multiplicity/cumulative_correction_applied -- ONE shared,
	## read-only reanalysis of the ONE physically-simulated _rope_points
	## (not per-router -- see _leg_trace_contact_analysis' own header
	## comment for the full design/disclosed limitations), computed once
	## regardless of which router ends up reading from it per-leg below.
	var contact_analysis: Dictionary = _leg_trace_contact_analysis(wrap_candidates)

	## LEG_TRACE_TRACKER_SPEC.md "Deferred" section, Sub-task C --
	## estimated current/drag force. VERIFIED before implementing (grepped
	## for "drag"/relative-velocity terms first): this project's actual
	## current model has NO drag/relative-velocity component at all --
	## _simulate_rope's own current_accel depends ONLY on current_strength/
	## current_direction_degrees, applied as a UNIFORM acceleration to
	## every free point identically (scaled by perturbation_scale, itself
	## a function of real slack vs. ROPE_SLACK_FOR_FULL_EFFECT_METERS),
	## never on any point's own velocity or orientation -- so "drag force"
	## is not the physically accurate name for what exists here, and this
	## is labeled "acceleration," not "force" (this whole simulation has
	## no explicit mass/force units anywhere -- Verlet adds acceleration
	## directly to position). This is a REDUNDANT, EXACT recomputation of
	## the real formula (same constant, same inputs already available to
	## this function), not a new estimative model with real uncertainty --
	## despite the spec's own "higher cost, lower confidence" caution for
	## this field in general, THIS specific project's current model turned
	## out simple enough (uniform, not per-point-varying) that an exact
	## redundant computation was possible instead of a rough estimate.
	## FRAME-LEVEL, not per-leg (repeated on every row, same convention
	## current_strength/current_direction_degrees already use) -- the real
	## solver applies this UNIFORMLY to every point, so a per-leg
	## breakdown would fabricate variation that does not exist.
	var estimated_current_slack: float = maxf(0.0, total_length - anchor.distance_to(end))
	var estimated_current_perturbation_scale: float = clampf(estimated_current_slack / ROPE_SLACK_FOR_FULL_EFFECT_METERS, 0.0, 1.0)
	var estimated_current_direction_rad: float = deg_to_rad(current_direction_degrees)
	var estimated_current_acceleration: Vector3 = Vector3(sin(estimated_current_direction_rad), 0.0, -cos(estimated_current_direction_rad)) * current_strength * estimated_current_perturbation_scale

	_log_leg_trace_router("DEFAULT", anchor, end, total_length, default_via_points, default_via_point_members, frame_index, elapsed_time_seconds, current_strength, current_direction_degrees, rov_velocity, default_is_driving, delta, physics_dt, solver_iteration_count, max_correction_this_iteration, converged, hit_iteration_cap, segment_length, pre_substep_snapshot, post_substep_snapshot, default_events, contact_analysis, estimated_current_acceleration)
	## FIX (empty-set silent gap) -- gated on taut_solver_parallel_enabled
	## alone now, same reasoning as new_solver_events' own comment above.
	## A genuinely empty _parallel_taut_result["via_points"] (found=false)
	## now produces a real row (an anchor-to-end direct leg, member_id=
	## "NONE", via_point_set_signature="EMPTY") instead of no row at all --
	## matching DEFAULT's own long-standing behavior for the same state.
	if taut_solver_parallel_enabled:
		_log_leg_trace_router("NEW_SOLVER", anchor, end, total_length, _parallel_taut_result["via_points"], _parallel_taut_result["via_point_members"], frame_index, elapsed_time_seconds, current_strength, current_direction_degrees, rov_velocity, new_solver_is_driving, delta, physics_dt, solver_iteration_count, max_correction_this_iteration, converged, hit_iteration_cap, segment_length, pre_substep_snapshot, post_substep_snapshot, new_solver_events, contact_analysis, estimated_current_acceleration)

	## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- segment_residual_error_meters/
	## segment_overstretch_pct's own TRUE per-segment output (the spec's
	## own "PER-SEGMENT... the segment-level number is the source of
	## truth" requirement). _log_leg_trace_router's own per-LEG rollup
	## (segment_residual_error_meters/segment_overstretch_pct columns,
	## a MAX over the segments spanning one leg) is exactly the spec's
	## OWN "optionally roll up to a per-leg max for convenience" -- a
	## companion view, not a substitute for the source-of-truth number
	## itself, which needs its own place to actually be inspected. Added
	## here, after a user follow-up caught that the rollup was the ONLY
	## thing shipped in the original Stage 4 commit (78f1391) -- the
	## per-segment number was computed transiently inside that rollup's
	## own loop but never itself surfaced anywhere.
	##
	## One line per actual _rope_points segment (26 at this file's
	## current ROPE_POINT_COUNT=27), console-only (gated by
	## _leg_trace_logging, NOT tied to _leg_trace_csv_file) -- segments
	## belong to the ONE physically-simulated rope, not to the per-leg-
	## row CSV schema Stages 1-3 already established, so this is a
	## genuinely different granularity/shape of output, matching how
	## [TENSION_STARVATION]/[SHALLOW_DEPARTURE_HELD]/[STUTTER_FRAME] are
	## ALSO console-only signals layered on top of the CSV's coarser
	## columns rather than forced into that row schema. Tagged with
	## whichever router is ACTUALLY driving _rope_points this frame (same
	## is_driving determination _log_leg_trace_router's own kink_angle_deg
	## already uses) since there is exactly one rope, not one per router.
	if _leg_trace_logging:
		var driving_router_name: String = "NEW_SOLVER" if new_solver_is_driving else "DEFAULT"
		for seg_i in range(_rope_points.size() - 1):
			var actual_distance: float = _rope_points[seg_i].distance_to(_rope_points[seg_i + 1])
			var seg_residual: float = actual_distance - segment_length
			var seg_overstretch_pct: float = (seg_residual / segment_length) * 100.0 if segment_length > 0.0001 else NAN
			print("[SEGMENT_RESIDUAL] router=%s frame_index=%d t=%.3fs segment_index=%d actual_distance=%.6f target_length=%.6f segment_residual_error_meters=%.6f segment_overstretch_pct=%.4f" % [
				driving_router_name, frame_index, elapsed_time_seconds, seg_i, actual_distance, segment_length, seg_residual, seg_overstretch_pct,
			])

	## Own redundant rope-points shadow for implicit_verlet_velocity/
	## tunneling_risk -- updated AFTER both router calls above have
	## already read the OLD value via _leg_trace_prev_rope_points, same
	## "read old value, then overwrite" ordering _leg_trace_prev_rov_
	## position already uses a few lines up.
	_leg_trace_prev_rope_points = _rope_points.duplicate()
	_leg_trace_prev_rope_points_valid = true


## Standard box signed-distance-field formula (Inigo Quilez's `sdBox`) --
## LEG_TRACE_TRACKER_SPEC.md Stage 2's boundary_classification/
## penetration_depth_meters need a signed distance to a member's collision-
## hull surface, and no such helper already exists in this file to reuse
## (grepped for one before writing this -- every existing box-boundary
## helper here, e.g. _closest_point_on_box_boundary_3d, returns a POINT on
## the surface, not a signed DISTANCE to it). Written fresh, self-contained,
## and static rather than adapting an existing solver function, per this
## tracker's own "compute redundantly, never touch shared code" rule.
## point_local must already be in the member's own box-local space (i.e.
## already transformed by that member's transform_inverse); half_extents is
## that same box's half-size. Negative = inside the box.
static func _leg_trace_box_signed_distance(point_local: Vector3, half_extents: Vector3) -> float:
	var q: Vector3 = point_local.abs() - half_extents
	var outside_dist: float = Vector3(maxf(q.x, 0.0), maxf(q.y, 0.0), maxf(q.z, 0.0)).length()
	var inside_dist: float = minf(maxf(q.x, maxf(q.y, q.z)), 0.0)
	return outside_dist + inside_dist


## Linear scan over _wrap_members (12 entries -- see that var's own
## comment) by "name", the exact same string via_point_members already
## carries. Read-only lookup, called only while --leg-trace/--leg-trace-
## csv= is active -- never touches _wrap_members' own contents. Empty
## Dictionary if not found, which should not happen (member_name always
## comes from via_point_members, itself always drawn from _wrap_members),
## same defensive-fallback convention _try_live_clearance_triggered_
## insertion's own member lookup already uses nearby in this file.
func _leg_trace_find_member(member_name: String) -> Dictionary:
	for member in _wrap_members:
		if member["name"] == member_name:
			return member
	return {}


## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- turns a _wrap_members "name"
## string (e.g. "ManifoldStructure PostBackRightCollision", a display
## string that always contains a literal space) into a CSV-header-safe
## column suffix (e.g. "ManifoldStructure_PostBackRightCollision").
## Trivial, but factored out as its own function so the header
## construction and the per-frame row construction can never apply the
## substitution inconsistently.
static func _leg_trace_sanitize_member_name_for_header(member_name: String) -> String:
	return member_name.replace(" ", "_")


## TETHER_INVESTIGATION_LOG.md stale-reading fix -- gated reader for
## _leg_trace_live_oscillation_by_member, this dict's only consumer
## (hud_telemetry.gd's OSC field, called via the same `_tms.call(...)`
## reflection idiom the debug/test scripts already use elsewhere in this
## codebase). The bug: that dict is never pruned, so a member not
## revisited by any leg row in a long time keeps reporting an
## arbitrarily old reading as if it were live. Fixed with the SAME
## frame-index-recency gap check kink_angle_delta_deg's own
## _leg_trace_prev_kink_frame_index/LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES
## already use elsewhere in this file (reused verbatim, not a new
## threshold) -- applied HERE, at the point of use, rather than at the
## write site, because the write side is always fresh by construction
## (it only ever runs for the member THIS row is bound to); it is the
## ABSENCE of a recent write for some OTHER, currently-displayed member
## that makes the old entry stale, which only the reader (who knows
## which member is being asked about right now) can detect. Returns
## "YES"/"NO" only when member_id was written within the last
## LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES frames of current_frame_index,
## "" (unknown/stale) otherwise -- callers show that as "--", same
## distinct-absence convention every other sentinel in this system uses.
func _leg_trace_oscillation_display_for_member(member_id: String, current_frame_index: int) -> String:
	if not _leg_trace_live_oscillation_frame_index_by_member.has(member_id):
		return ""
	var last_frame_index: int = int(_leg_trace_live_oscillation_frame_index_by_member[member_id])
	if current_frame_index - last_frame_index > LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES:
		return ""
	return "YES" if bool(_leg_trace_live_oscillation_by_member.get(member_id, false)) else "NO"


## LEG_TRACE_TRACKER_SPEC.md Stage 3 -- entry_angle_deg/departure_angle_
## deg/collision_normal_dot all need "the structural face's normal
## vector" at a via-point; grepped for an existing face-normal helper
## before writing this (none exists -- _closest_point_on_box_boundary_3d
## and friends return a POINT on the boundary, never a normal DIRECTION).
## Standard nearest-face selection for an axis-aligned box: q = |p| -
## half_extents is exactly the same vector _leg_trace_box_signed_distance
## above already computes (recomputed here, not shared, to keep these two
## small static helpers independently readable) -- its LARGEST component
## identifies the dominant/nearest axis whether point_local is outside
## the box (that axis's q is the most positive) or inside it (that axis's
## q is the least negative, i.e. closest to the surface). Returns a unit
## vector along that axis, signed to point outward from the box center.
## Box-local space in, box-local space out -- the caller is responsible
## for rotating this into whatever space it actually needs (matches
## _leg_trace_box_signed_distance's own "point_local must already be in
## the member's own box-local space" convention).
static func _leg_trace_box_face_normal_local(point_local: Vector3, half_extents: Vector3) -> Vector3:
	var q: Vector3 = point_local.abs() - half_extents
	var axis: int = 0
	if q.y > q.x:
		axis = 1
	if q.z > (q.y if axis == 1 else q.x):
		axis = 2
	var normal: Vector3 = Vector3.ZERO
	var sign_on_axis: float = 1.0 if point_local[axis] >= 0.0 else -1.0
	normal[axis] = sign_on_axis
	return normal


## LEG_TRACE_TRACKER_SPEC.md Stage 3's kink_angle_deg -- "reuse the
## existing max_kink_angle_deg calculation already used by the
## incremental-payout test mode rather than reimplementing." That
## calculation (scripts/_debug_rope_test.gd, _run_incremental_payout_
## step) is test-mode-scoped there (only runs under --rope-test-
## incremental-payout) and reads _rope_points directly, so it can't be
## called from here as-is -- its own FORMULA is reused verbatim instead
## (rad_to_deg(seg_in.angle_to(seg_out)), same 0.0001 degenerate-segment
## epsilon), applied at whichever _rope_points index sits closest to this
## via-point, since _rope_points is resampled to GLOBAL uniform arc
## length (see _solve_piecewise_catenary_multi's own header comment) and
## no longer has a stable "this index IS via-point N" guarantee the way
## it did before that fix -- nearest-point is the honest, closest
## available reading, not a fabricated exact one.
##
## Only meaningful for whichever router is ACTUALLY driving _rope_points
## this frame (see is_driving's own parameter comment on the caller) --
## _rope_points reflects ONE physically-simulated rope, not each
## router's own independent hypothetical shape, so this returns NAN for
## the non-driving router's rows rather than silently reporting the
## OTHER router's own kink as if it were this one's.
##
## VERIFIED, DEFINITIVE (LEG_TRACE_TRACKER_SPEC.md "Verify-before-
## implementing," Sub-task B-Part-1, 2026-08-07): this project's actual
## bend constraint (the XPBD pass in _simulate_rope's own substep loop,
## BEND_STIFFNESS/BEND_COMPLIANCE/bend_lambda) is a CONTINUOUS,
## PROPORTIONAL restoring force -- correction_strength scales linearly
## with clampf(angle/PI, 0, 1) * BEND_STIFFNESS, nudging every interior
## point toward straighter every iteration -- NOT a hard, discrete
## max-bend-angle LIMIT. There is no threshold/cap anywhere in that pass
## that clamps the angle itself or blocks a correction once some angle
## value is exceeded; it only ever pulls proportionally harder as the
## angle grows, with no ceiling. Read the entire pass (not skimmed) to
## confirm this before concluding it. kink_angle_deg above (Stage 3) is
## therefore CONFIRMED the correct, honest field for this project -- it
## measures the actual angle without implying an enforced limit that
## does not exist, exactly matching the spec's own fallback guidance. No
## separate "violations against an actual limit" field was added, since
## fabricating a limit that isn't real would be worse than this
## disclosure.
func _leg_trace_kink_angle_deg(nearest_i: int, is_driving: bool) -> float:
	if not is_driving or _rope_points.size() < 3 or nearest_i < 1 or nearest_i > _rope_points.size() - 2:
		return NAN
	var seg_in: Vector3 = _rope_points[nearest_i] - _rope_points[nearest_i - 1]
	var seg_out: Vector3 = _rope_points[nearest_i + 1] - _rope_points[nearest_i]
	if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
		return NAN
	return rad_to_deg(seg_in.angle_to(seg_out))


## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 1 -- kink_angle_deg_pre_
## substep/kink_angle_deg_post_substep. A deliberately SEPARATE, freshly-
## written duplicate of _leg_trace_kink_angle_deg's own formula (rather
## than adding a "which points array" parameter to that existing,
## already-shipped function) -- same "compute redundantly instead of
## touching shared code" rule this branch applies even to its own tracer-
## internal helpers (Stage 15's _leg_trace_box_signed_distance/_leg_
## trace_box_face_normal_local already set this precedent), so this
## addition carries zero risk of an accidental behavior change to Stage
## 3/15's own existing kink_angle_deg column. Static + points-array
## parameter (not tied to _rope_points specifically) so the identical
## formula can run against pre_substep_snapshot and post_substep_snapshot
## alike from the same call site. is_driving/bounds gating is the
## CALLER's responsibility (mirrors _leg_trace_kink_angle_deg's own
## nearest_i bounds check, done once by the caller for both pre and post
## rather than duplicated inside this static twice).
static func _leg_trace_kink_angle_deg_from_points(points: PackedVector3Array, nearest_i: int) -> float:
	if points.size() < 3 or nearest_i < 1 or nearest_i > points.size() - 2:
		return NAN
	var seg_in: Vector3 = points[nearest_i] - points[nearest_i - 1]
	var seg_out: Vector3 = points[nearest_i + 1] - points[nearest_i]
	if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
		return NAN
	return rad_to_deg(seg_in.angle_to(seg_out))


## LEG_TRACE_TRACKER_SPEC.md Stage 25 -- rope shape BETWEEN via points.
##
## kink_angle_deg is a property of the ROUTE POLYLINE at a via point: the
## angle between the incoming and outgoing LEGS. It says nothing about what
## the rope does in the span BETWEEN two via points, and on 2026-08-20 that
## turned out to matter -- across a pilot-observed flicker EVERY logged
## column read still and converged (kink std 2e-06, corrections exactly 0.0,
## converged true on all 1,186 rows, one distinct ROV position, one distinct
## via-point coordinate) while a loop folded on screen. See Stage 25 in
## LEG_TRACE_TRACKER_SPEC.md and the "THE SCHEMA IS BLIND TO THE ROPE" entry
## in TETHER_INVESTIGATION_LOG.md.
##
## Pure function of the points array it is handed -- reads nothing, writes
## nothing, allocates one Dictionary. static for the same reason
## _leg_trace_kink_angle_deg_from_points above is: it must be impossible for
## this to touch solver or tracker state.
##
## RESOLUTION LIMIT, disclosed rather than discovered later: ROPE_POINT_COUNT
## is 27 for the WHOLE tether at every length, so spacing is ~1.7m at the
## 43.7m flicker geometry but ~11.5m at 300m. A zigzag finer than about two
## spacings is invisible here because it is invisible to the rope simulation
## itself. point_count is returned on every row so a null can be read as
## "not resolvable" rather than "not present".
##
## NAN (not 0.0) wherever a metric is undefined for the span, matching this
## schema own established NAN-means-not-available convention -- a straight
## rope and an unmeasurable one must not be indistinguishable.
static func _leg_trace_rope_span_metrics(points: PackedVector3Array, span_a: int, span_b: int) -> Dictionary:
	var out: Dictionary = {
		"point_count": NAN, "arc": NAN, "chord": NAN, "arc_chord": NAN,
		"sagitta": NAN, "max_angle": NAN, "inflections": NAN, "total_turning": NAN,
	}
	if points.size() < 2:
		return out
	var lo: int = clampi(mini(span_a, span_b), 0, points.size() - 1)
	var hi: int = clampi(maxi(span_a, span_b), 0, points.size() - 1)
	var n: int = hi - lo + 1
	out["point_count"] = float(n)
	if n < 2:
		return out

	var arc: float = 0.0
	for i in range(lo, hi):
		arc += points[i].distance_to(points[i + 1])
	out["arc"] = arc
	var chord: float = points[lo].distance_to(points[hi])
	out["chord"] = chord
	## Guarded rather than assumed: a doubled-back span can put its two
	## endpoints on top of each other, and arc/chord would blow up.
	if chord > 0.0001:
		out["arc_chord"] = arc / chord
	if n < 3:
		return out

	## Sagitta -- perpendicular distance from each interior point to the
	## chord. Accepted as a SCALE REFERENCE only: a deep smooth sag and a
	## tight fold both produce a large sagitta, so it does not discriminate
	## between them on its own. The inflection count below is what does.
	if chord > 0.0001:
		var chord_dir: Vector3 = (points[hi] - points[lo]) / chord
		var max_sagitta: float = 0.0
		for i in range(lo + 1, hi):
			var rel: Vector3 = points[i] - points[lo]
			max_sagitta = maxf(max_sagitta, (rel - chord_dir * rel.dot(chord_dir)).length())
		out["sagitta"] = max_sagitta

	var max_angle: float = 0.0
	var total_turning: float = 0.0
	var inflections: int = 0
	var prev_turn: Vector3 = Vector3.ZERO
	var have_prev_turn: bool = false
	for i in range(lo + 1, hi):
		var seg_in: Vector3 = points[i] - points[i - 1]
		var seg_out: Vector3 = points[i + 1] - points[i]
		## Same degenerate-segment guard _leg_trace_kink_angle_deg_from_points
		## above already uses, and for the same reason: a zero-length segment
		## has no direction, so its "angle" is noise, not zero.
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		var ang: float = rad_to_deg(seg_in.angle_to(seg_out))
		max_angle = maxf(max_angle, ang)
		total_turning += ang
		## An inflection is a REVERSAL of turn direction -- which is what a
		## zigzag literally is. A smooth catenary has zero of them however
		## deep it hangs.
		##
		## BUG FOUND AND FIXED before this ever shipped (Stage 25 bring-up,
		## 2026-08-21): the first cut guarded this on the raw cross-product
		## MAGNITUDE (turn.length_squared() > 1e-16). That is an ABSOLUTE
		## test, and on a DEAD STRAIGHT rope the cross product is a
		## near-zero vector whose DIRECTION is pure floating-point noise
		## while its magnitude still clears any fixed epsilon at metre-scale
		## segment lengths -- so the noise direction flipped sign essentially
		## every point and the counter reported 21 inflections on a perfectly
		## taut rope and 0 on a sagging one, exactly inverted. Confirmed
		## against a --rope-test-slack=0 vs =60 pair before the fix.
		##
		## Gate on the TURN ANGLE instead, which is scale-free: below
		## ROPE_INFLECTION_MIN_TURN_DEG the pair is collinear to within
		## numerical noise, carries no meaningful direction, and must be
		## skipped rather than counted.
		var turn: Vector3 = seg_in.cross(seg_out)
		if ang >= ROPE_INFLECTION_MIN_TURN_DEG and turn.length_squared() > 0.0:
			if have_prev_turn and turn.dot(prev_turn) < 0.0:
				inflections += 1
			prev_turn = turn
			have_prev_turn = true
	out["max_angle"] = max_angle
	out["total_turning"] = total_turning
	## Needs at least two interior turns for a reversal to be possible.
	if n >= 4:
		out["inflections"] = float(inflections)
	return out


## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- extracted out of Stage 3's own
## _leg_trace_kink_angle_deg (which used to do this same scan internally)
## so Stage 4's own leg_correction_magnitude/implicit_verlet_velocity/
## tunneling_risk/segment_residual_error_meters can all share ONE nearest-
## point search per via-point instead of each re-scanning independently.
## Same nearest-INTERIOR-point convention kink_angle_deg's own header
## comment already establishes (endpoints 0/ROPE_POINT_COUNT-1 excluded --
## they're always pinned exactly to anchor/end, never a real "nearest via-
## point" candidate).
func _leg_trace_nearest_rope_point_index(via_point_local: Vector3) -> int:
	var nearest_i: int = 1
	var nearest_dist: float = INF
	for i in range(1, _rope_points.size() - 1):
		var d: float = _rope_points[i].distance_to(via_point_local)
		if d < nearest_dist:
			nearest_dist = d
			nearest_i = i
	return nearest_i


## LEG_TRACE_TRACKER_SPEC.md Stage 4's max_correction_this_iteration/
## converged -- a redundant, READ-ONLY analysis pass over the ALREADY-
## SETTLED _rope_points (this tracker's own hook only ever runs after
## _apply_wrap_safety_pass has already finished), using the exact same
## _point_to_box_clearance (existing, pure, static -- grepped for and
## found already used by _apply_wrap_safety_pass itself, not a
## reimplementation) and the exact same margined-box formula
## (half_extents + tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS) that
## function's own point loop uses, so this measures against the SAME
## standard the real pass tested against. Returns the MAX "would still
## need this much correction" magnitude across every interior point vs.
## every candidate member -- an honest residual reading of the FINAL
## state, not a replay of the real pass's own internal iteration history
## (which isn't observable from outside -- see hit_iteration_cap's own
## comment at the call site for why).
func _leg_trace_max_would_be_correction(wrap_candidates: Array[Dictionary]) -> float:
	var max_correction: float = 0.0
	for i in range(1, _rope_points.size() - 1):
		var point_world: Vector3 = global_transform * _rope_points[i]
		for member in wrap_candidates:
			var margined_half_extents: Vector3 = (member["half_extents"] as Vector3) + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)
			var point_local: Vector3 = (member["transform_inverse"] as Transform3D) * point_world
			var clearance_result: Dictionary = _point_to_box_clearance(point_local, margined_half_extents)
			if clearance_result["penetrating"]:
				max_correction = maxf(max_correction, -float(clearance_result["clearance"]))
	return max_correction


## LEG_TRACE_TRACKER_SPEC.md Stage 5's via_point_set_signature -- sorted,
## PIPE-joined via_point_members (this router's own, this frame), NOT
## deduplicated -- a plate cluster's own via-point COUNT (e.g. 2 vs 3
## same-member points) stays visible this way, which set-deduplication
## would hide. Pipe ("|"), NOT comma -- CAUGHT LIVE during this stage's
## own Pass-2 verification: a comma-joined signature corrupts the CSV row
## structure outright the moment 2+ via-points are active for one router
## (this tracker writes plain, unquoted CSV, same as every field since
## Stage 1), silently shifting every later column in that row -- and
## multi-via-point rows are EXACTLY the plate-cluster scenarios this
## whole tracker exists to observe, so this would have broken the most
## important case, not an edge one. "EMPTY" sentinel (not an empty
## string) so an empty field never gets misread as missing/corrupt.
static func _leg_trace_via_point_set_signature(via_point_members: Array[String]) -> String:
	var sorted_members: Array = via_point_members.duplicate()
	sorted_members.sort()
	return "|".join(sorted_members) if sorted_members.size() > 0 else "EMPTY"


## LEG_TRACE_TRACKER_SPEC.md Stage 5's insert_remove_reason/via_point_
## set_signature/[TRANSITION]/[INSERT_REMOVE] -- diffs THIS router's own
## via_point_members against this tracker's OWN dedicated shadow (see
## _leg_trace_prev_via_point_members' own declaration comment for why
## NOT the solver's internal _prev_via_point_members/_prev_sag_aware_
## represented_members).
##
## insert_remove_reason is INFERRED, not a literal internal reason code --
## same honest-disclosure standard Stage 4 already set for its 2-way
## correction split and hit_iteration_cap=UNKNOWN. Built ENTIRELY from
## externally-readable state; NO taps inside find_taut_via_points_sag_
## aware/_find_via_points/any Phase A/B/C body, per this stage's own non-
## negotiable rule:
##   APPEARED this frame (in current_members, not in the shadow):
##     - is_new_solver and _phase_a_drop_grace_streak.has(member) (a real,
##       externally-readable member var, read directly -- grepped for
##       "grace" first, confirmed externally readable, per this stage's
##       own explicit instruction, before deciding this was even possible)
##       -> INFERRED_PHASE_A2_GRACE_BRIDGE
##     - is_new_solver and member == this tracker's OWN shadow of
##       _live_clearance_trigger_streak_member/_count AS THEY STOOD AT THE
##       END OF THE LAST TRACED FRAME (Phase C resets both to ""/0
##       immediately after firing, so reading them AFTER this call would
##       always see the reset value, never the fired one -- the shadow is
##       the only way to see "was Phase C's own trigger condition
##       satisfied going INTO this call") with count already >=
##       LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES -> INFERRED_PHASE_C_
##       LIVE_CLEARANCE_TRIGGER
##     - otherwise -> INFERRED_PHASE_A_NEW_CROSSING (new_solver) /
##       INFERRED_NEW_CROSSING (DEFAULT, which has no Phase A2/C at all)
##   DISAPPEARED this frame (in the shadow, not in current_members) --
##   printed as its own [INSERT_REMOVE] console line since there is no
##   leg ROW left to attach a CSV column value to once a member is gone:
##     - is_new_solver and this tracker's OWN shadow of _phase_a_drop_
##       grace_streak's own KEYS had this member LAST frame, and
##       _phase_a_drop_grace_streak does NOT have it now -> INFERRED_
##       PHASE_A2_GRACE_EXPIRED
##     - otherwise -> INFERRED_PHASE_B_REMOVED (new_solver) / INFERRED_
##       REMOVED (DEFAULT)
##
## LEG_TRACE_TRACKER_SPEC.md Stage 20 -- multiset (count-based) pass, added
## after the two set-based loops above: catches a member whose PRESENCE
## didn't change (invisible to both APPEARED/DISAPPEARED, which only see
## whether a member's name entered/left the SET) but whose own via-point
## COUNT did -- e.g. a plate cluster going from 2 duplicate via-points down
## to 1, OPEN ITEM #3's "same-member-4x" quirk collapsing between two
## traced frames (see Stage 20's own root-cause trace for the full via-
## point-walk/hysteresis mechanism; NOT re-derived here, this pass only
## observes the already-externally-readable member ARRAYS, same "no taps
## inside _find_via_points/find_taut_via_points_sag_aware/any Phase A/B/C
## body" rule this whole function already committed to). Tagged
## INFERRED_COUNT_CHANGE regardless of direction (count went up OR down) --
## deliberately NOT mirroring APPEARED/DISAPPEARED's own direction-specific
## Phase A/B/C inference, because there is no known phase mechanism tied to
## a same-member count change specifically (this is a walk/hysteresis-
## resolution artifact, not a route decision), so a richer reason here
## would be fabricated precision this function's own "INFERRED, not
## literal" standard doesn't support.
##
## FORMER KNOWN LIMITATION, now addressed by this pass: diffing above is
## still SET-based (deduplicated member NAMES) for the APPEARED/DISAPPEARED
## classification itself, so a plate cluster's own via-point COUNT changing
## is still invisible to THOSE two loops specifically -- but it is no
## longer invisible to insert_remove_reason overall, since this third pass
## catches exactly that case and tags it distinctly. via_point_set_
## signature (unchanged by this pass) already kept duplicates visible.
func _leg_trace_process_insert_remove_events(router: String, current_members: Array[String], is_new_solver: bool, frame_index: int, elapsed_time_seconds: float) -> Dictionary:
	var current_set: Dictionary = {}
	for m in current_members:
		current_set[m] = true
	var prev_members: Array = _leg_trace_prev_via_point_members.get(router, [])
	var prev_set: Dictionary = {}
	for m in prev_members:
		prev_set[m] = true

	var appeared_reasons: Dictionary = {}
	for m in current_set.keys():
		if prev_set.has(m):
			continue
		var reason: String = "INFERRED_NEW_CROSSING"
		if is_new_solver:
			if _phase_a_drop_grace_streak.has(m):
				reason = "INFERRED_PHASE_A2_GRACE_BRIDGE"
			elif m == _leg_trace_prev_live_clearance_streak_member and _leg_trace_prev_live_clearance_streak_count >= LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES:
				reason = "INFERRED_PHASE_C_LIVE_CLEARANCE_TRIGGER"
			else:
				reason = "INFERRED_PHASE_A_NEW_CROSSING"
		appeared_reasons[m] = reason
		if _leg_trace_logging:
			print("[INSERT_REMOVE] router=%s frame_index=%d t=%.3fs event=APPEARED member=%s reason=%s" % [router, frame_index, elapsed_time_seconds, m, reason])

	var prev_grace_set: Dictionary = _leg_trace_prev_grace_bridging_members.get(router, {})
	for m in prev_set.keys():
		if current_set.has(m):
			continue
		var reason: String = "INFERRED_REMOVED"
		if is_new_solver:
			if prev_grace_set.has(m) and not _phase_a_drop_grace_streak.has(m):
				reason = "INFERRED_PHASE_A2_GRACE_EXPIRED"
			else:
				reason = "INFERRED_PHASE_B_REMOVED"
		if _leg_trace_logging:
			print("[INSERT_REMOVE] router=%s frame_index=%d t=%.3fs event=DISAPPEARED member=%s reason=%s" % [router, frame_index, elapsed_time_seconds, m, reason])

	## Stage 20 multiset pass -- see this function's own header comment
	## above. current_counts/prev_counts built from the member ARRAYS
	## (current_members/prev_members), not current_set/prev_set, since the
	## sets above are exactly the deduplication that hides a count-only
	## change in the first place. Only members present in BOTH sets are
	## considered here -- true appear/disappear is already fully handled by
	## the two loops above and left untouched.
	var current_counts: Dictionary = {}
	for m in current_members:
		current_counts[m] = int(current_counts.get(m, 0)) + 1
	var prev_counts: Dictionary = {}
	for m in prev_members:
		prev_counts[m] = int(prev_counts.get(m, 0)) + 1
	for m in current_set.keys():
		if not prev_set.has(m):
			continue
		var new_count: int = int(current_counts.get(m, 0))
		var old_count: int = int(prev_counts.get(m, 0))
		if new_count == old_count:
			continue
		var reason: String = "INFERRED_COUNT_CHANGE"
		appeared_reasons[m] = reason
		if _leg_trace_logging:
			print("[INSERT_REMOVE] router=%s frame_index=%d t=%.3fs event=COUNT_CHANGED member=%s prev_count=%d new_count=%d reason=%s" % [router, frame_index, elapsed_time_seconds, m, old_count, new_count, reason])

	var signature: String = _leg_trace_via_point_set_signature(current_members)
	var had_prev_signature: bool = _leg_trace_prev_via_point_set_signature.has(router)
	var prev_signature: String = String(_leg_trace_prev_via_point_set_signature.get(router, ""))
	if had_prev_signature and signature != prev_signature and _leg_trace_logging:
		print("[TRANSITION] router=%s frame_index=%d t=%.3fs prev_signature=%s new_signature=%s" % [router, frame_index, elapsed_time_seconds, prev_signature, signature])

	## Update every shadow for the NEXT traced frame -- AFTER all reads
	## above, same "read old value, then overwrite" ordering every prior
	## stage's own redundant shadow already uses.
	_leg_trace_prev_via_point_members[router] = current_members.duplicate()
	_leg_trace_prev_via_point_set_signature[router] = signature
	var new_grace_set: Dictionary = {}
	for m in _phase_a_drop_grace_streak.keys():
		new_grace_set[m] = true
	_leg_trace_prev_grace_bridging_members[router] = new_grace_set

	return {"appeared_reasons": appeared_reasons, "signature": signature}


## LEG_TRACE_TRACKER_SPEC.md Stage 5's contact_multiplicity/cumulative_
## correction_applied -- a redundant, READ-ONLY reanalysis of the FINAL,
## already-settled _rope_points, using the exact same existing pure/
## static _compute_segment_wrap_correction/_point_to_box_clearance the
## REAL eased pass (_apply_segment_wrap_correction) already uses -- NOT a
## tap inside that function. Same "analyze the final state, don't replay
## live history" approach Stage 4's max_correction_this_iteration already
## established. Mirrors the real pass's own per-segment loop, first-hit-
## per-segment early exit, endpoint-pin exclusion, and depth-weighted
## endpoint split as closely as possible from outside, so a point
## registering multiplicity=2 here means the SAME mechanism the
## double-counting investigation found (a point that is simultaneously
## some segment's "b" endpoint AND its neighbor segment's "a" endpoint,
## each independently registering its own hit) would still find work to
## do at this point if the eased pass ran once more right now.
##
## DISCLOSED LIMITATIONS (same "honest proxy, not a byte-exact replay"
## standard Stage 4's own converged field already used):
##   - Omits the real pass's own sweep_expand (built from _rope_prev_
##     points' per-substep motion delta) -- there is no motion history to
##     sweep across in a static, post-hoc analysis of the already-settled
##     state, so this can UNDER-detect a fast-moving-point contact the
##     real pass's own tunneling guard would have caught mid-frame.
##   - escape_tie_break_direction_local is passed as Vector3.ZERO (that
##     parameter's own existing default) -- HISTORICAL as of Stage 22:
##     _compute_segment_wrap_correction now always computes its own
##     wide_axis_a_vote_fraction internally for a plate-like member
##     (see that function's own Stage 22 comment), which takes priority
##     over this parameter regardless of what's passed here, so this
##     call site's escape_tie_break_direction_local argument is inert --
##     kept only because removing the parameter would require touching
##     this diagnostic's own call site for no behavioral reason. This
##     diagnostic therefore now automatically mirrors the real pass's
##     Stage 22 tie-break mechanism exactly (previously a documented
##     simplification vs. the real pass's own per-frame anchor->end
##     direction; no longer a divergence at all, live pass and this
##     mirror use the identical dense-vote computation).
func _leg_trace_contact_analysis(wrap_candidates: Array[Dictionary]) -> Dictionary:
	var contact_multiplicity: Array = []
	var cumulative_correction: Array = []
	contact_multiplicity.resize(_rope_points.size())
	cumulative_correction.resize(_rope_points.size())
	for i in range(_rope_points.size()):
		contact_multiplicity[i] = 0
		cumulative_correction[i] = Vector3.ZERO

	for seg_i in range(_rope_points.size() - 1):
		var seg_a_world: Vector3 = global_transform * _rope_points[seg_i]
		var seg_b_world: Vector3 = global_transform * _rope_points[seg_i + 1]
		for member in wrap_candidates:
			var member_transform: Transform3D = member["transform"]
			var member_transform_inverse: Transform3D = member["transform_inverse"]
			var half_extents: Vector3 = member["half_extents"]
			var seg_a_local: Vector3 = member_transform_inverse * seg_a_world
			var seg_b_local: Vector3 = member_transform_inverse * seg_b_world
			var margined_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)
			var result: Dictionary = _compute_segment_wrap_correction(seg_a_local, seg_b_local, margined_half_extents, half_extents, tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS, segment_correction_ease_by_depth, SEGMENT_CORRECTION_EASE_DEPTH_METERS, member["is_plate_like"], member["thin_axis"], Vector3.ZERO)
			if not result["hit"]:
				continue
			var correction_local: Vector3 = result["correction"]
			if correction_local.length() < 0.00001:
				break
			var correction_world: Vector3 = member_transform.basis * correction_local
			var correction_tms_local: Vector3 = global_transform.basis.inverse() * correction_world

			var move_a: bool = seg_i != 0
			var move_b: bool = (seg_i + 1) != (_rope_points.size() - 1)
			var clearance_a: Dictionary = _point_to_box_clearance(seg_a_local, margined_half_extents)
			var clearance_b: Dictionary = _point_to_box_clearance(seg_b_local, margined_half_extents)
			var depth_a: float = -clearance_a["clearance"] if clearance_a["penetrating"] else 0.0
			var depth_b: float = -clearance_b["clearance"] if clearance_b["penetrating"] else 0.0
			var total_depth: float = depth_a + depth_b
			var weight_a: float = depth_a / total_depth if total_depth > 0.00001 else 0.5
			var weight_b: float = 1.0 - weight_a
			if move_a and move_b:
				cumulative_correction[seg_i] += correction_tms_local * weight_a
				cumulative_correction[seg_i + 1] += correction_tms_local * weight_b
				contact_multiplicity[seg_i] += 1
				contact_multiplicity[seg_i + 1] += 1
			elif move_a:
				cumulative_correction[seg_i] += correction_tms_local
				contact_multiplicity[seg_i] += 1
			elif move_b:
				cumulative_correction[seg_i + 1] += correction_tms_local
				contact_multiplicity[seg_i + 1] += 1
			break

	return {"contact_multiplicity": contact_multiplicity, "cumulative_correction": cumulative_correction}


## One row per LEG (the segment between two consecutive polyline points --
## anchor, then every via-point in travel order, then end) for ONE router.
## leg_id combines this frame's leg INDEX with the via-point member names
## bounding it (ANCHOR/END for the two ends of the whole polyline) -- per
## LEG_TRACE_TRACKER_SPEC.md Stage 1, "stable across frames, not just
## member name" (multiple simultaneous legs can touch the same member, so
## member name alone can't disambiguate them within one frame).
##
## LEG_TRACE_TRACKER_SPEC.md Stage 2 fields added here: member_id (this
## leg's OWN target member -- the via-point it walks toward, "NONE" for
## the final anchor-less/member-less leg to END, same convention leg_id's
## own target_member already uses), via_point_world/via_point_local (NAN-
## filled when this leg has no bound via-point), boundary_classification/
## penetration_depth_meters (signed distance from that via-point to its
## OWN member's box, via _leg_trace_box_signed_distance above -- "NONE"/
## NAN when there is no bound via-point), leg_straight_line_distance
## (plain distance between this leg's own two polyline endpoints),
## leg_allocated_length (this router's piecewise-catenary length split,
## RECOMPUTED here via the same static, side-effect-free
## _compute_piecewise_split_multi_cluster_floored _simulate_rope's own
## seed/reference-curve blocks already call -- not read from any shared
## state, a fresh, redundant call with this frame's own polyline/members/
## total_length, per this tracker's "compute redundantly" rule), and
## tension_deficit (allocated - straight-line, signed, every frame).
##
## LEG_TRACE_TRACKER_SPEC.md Stage 3 fields added here, all computed only
## for a leg with a bound via-point (NONE/NaN otherwise, same convention
## Stage 2 already established): entry_angle_deg/departure_angle_deg
## (elevation of the incoming/outgoing leg direction above the via-
## point's own nearest-face TANGENT plane -- 0 deg = running flat along
## the surface, the spec's own "cable slipping off an edge" shallow case;
## 90 deg = departing straight along the normal), kink_angle_deg (see
## _leg_trace_kink_angle_deg's own header comment -- is_driving-gated,
## NaN for the non-driving router), collision_normal_dot (net rope-pull
## direction at this via-point, approximated as -entry_dir + departure_
## dir on the assumption of roughly equal tension in both adjacent
## segments -- a diagnostic simplification, not a real per-segment
## tension read -- dotted against the same face normal), and margin_to_
## threshold. margin_to_threshold's own tier choice, DISCLOSED here since
## more than one real tier exists in this file: CROSSING_DETECTION_
## MARGIN_METERS (0.3) is the constant that governs BOTH Phase A's
## idealized-curve crossing test AND Phase C's live-clearance-triggered
## insertion (confirmed by reading both call sites -- they share this
## exact constant), so it's reported here as this via-point's OWN
## post-placement raw-hull clearance (reusing penetration_depth_meters
## above, not a second geometry pass) relative to that same constant --
## NOT a literal re-derivation of either phase's own internal test (which
## run on different geometric objects -- the idealized reference curve
## and the live rope respectively, a real, previously-confirmed-buggy
## distinction, see 11de55d). PHASE_A_DROP_HYSTERESIS_METERS (0.05) and
## VIA_POINT_HYSTERESIS_MARGIN_METERS (0.5) are OTHER real tiers this
## field does NOT cover -- full multi-tier "which mechanism actually
## fired" tracing is Stage 5's own explicit job (insert_remove_reason),
## not this stage's.
## LEG_TRACE_TRACKER_SPEC.md Stage 4 fields added here, ALL gated by
## is_driving (same reasoning as kink_angle_deg above -- _rope_points is
## the ONE physically-simulated rope): leg_correction_magnitude/
## correction_pre_safety_pass_magnitude/correction_safety_pass_magnitude
## (via pre_substep_snapshot/post_substep_snapshot/final _rope_points, all
## at this leg's own nearest rope-point index), implicit_verlet_velocity
## (this tracker's own redundant frame-to-frame _rope_points shadow,
## divided by the full frame delta -- see _leg_trace_prev_rope_points'
## own declaration comment), tunneling_risk (the SAME per-frame
## displacement magnitude vs. this leg's own bound member's thinnest
## dimension), and segment_residual_error_meters/segment_overstretch_pct
## (a per-leg MAX rollup over the _rope_points segments spanning this
## leg's own two nearest indices, per the spec's own "optionally roll up
## to a per-leg max" guidance).
##
## SCOPE LIMITATION, DISCLOSED (correction_by_pass): the spec asks for a
## THREE-way split (eased-pass / safety-margined-pass / safety-raw-pass).
## Only a TWO-way split is achievable from outside the solver without
## editing shared physics code (forbidden by the global rules) --
## _apply_segment_wrap_correction (the "eased" pass) runs INSIDE the
## substep*iteration loop, interleaved with the distance/bend/azimuthal/
## endpoint-guard/reference-blend passes 16 times a frame at this file's
## current constants, with no snapshot boundary reachable from outside
## that loop; _apply_wrap_safety_pass's own internal margined-vs-raw
## split is similarly fused within one function call. What IS honestly,
## separately measurable: everything up to and including the substep
## loop combined (correction_pre_safety_pass_magnitude -- NOT "eased-pass
## alone," it's Verlet+distance+bend+azimuthal+endpoint-guard+reference-
## blend+eased-wrap all fused) vs. the safety pass as a whole
## (correction_safety_pass_magnitude, itself combining the margined and
## raw sub-passes). No column is fabricated for the finer split this
## can't reach.
##
## LEG_TRACE_TRACKER_SPEC.md Stage 5 fields added here, all computed only
## for a leg with a bound via-point (NONE/NaN otherwise, same convention
## every prior stage already established): insert_remove_reason (looked
## up from `events["appeared_reasons"]`, already computed once per
## router in _log_leg_trace -- see _leg_trace_process_insert_remove_
## events' own header comment for the full INFERRED-not-literal design;
## "NONE" for a leg that already existed last traced frame, not a new
## appearance), is_grace_bridging/grace_remaining_ms (a DIRECT read of
## the real, externally-readable _phase_a_drop_grace_streak member var --
## grepped for "grace" first per this stage's own explicit instruction,
## confirmed externally readable, so no shadow/inference needed here at
## all, unlike insert_remove_reason; "N/A" string for DEFAULT, the spec's
## own literal words, not a fabricated true/false), and contact_
## multiplicity/cumulative_correction_applied (looked up from
## `contact_analysis`, already computed once per FRAME in _log_leg_trace
## -- see _leg_trace_contact_analysis' own header comment -- at this
## leg's own nearest_rope_i, is_driving-gated same as every other
## _rope_points-dependent field since there is exactly one physically-
## simulated rope). via_point_set_signature is looked up from
## `events["signature"]` and repeated on every leg row this router owns
## this frame, same frame-level-value-repeated-per-row convention Stage
## 1's own current_strength/current_direction_degrees already established.
##
## blend_t (spec: optional, lower priority -- "only useful if item #2
## work resumes") was SKIPPED, per the task's own explicit instruction to
## deprioritize it given this stage's already-large scope -- disclosed
## here and in this stage's own commit/report, not silently omitted.
func _log_leg_trace_router(router: String, anchor: Vector3, end: Vector3, total_length: float, via_points: Array[Vector3], via_point_members: Array[String], frame_index: int, elapsed_time_seconds: float, current_strength: float, current_direction_degrees: float, rov_velocity: Vector3, is_driving: bool, delta: float, physics_dt: float, solver_iteration_count: int, max_correction_this_iteration: float, converged: bool, hit_iteration_cap: String, segment_length: float, pre_substep_snapshot: PackedVector3Array, post_substep_snapshot: PackedVector3Array, events: Dictionary, contact_analysis: Dictionary, estimated_current_acceleration: Vector3) -> void:
	var estimated_current_acceleration_magnitude: float = estimated_current_acceleration.length()
	var via_point_set_signature: String = String(events.get("signature", "EMPTY"))
	var appeared_reasons: Dictionary = events.get("appeared_reasons", {})
	var polyline: Array[Vector3] = [anchor]
	polyline.append_array(via_points)
	polyline.append(end)
	var rov_velocity_magnitude: float = rov_velocity.length()
	var split: Dictionary = _compute_piecewise_split_multi_cluster_floored(polyline, via_point_members, total_length)
	var leg_lengths: Array = split["leg_lengths"]

	## LEG_TRACE_TRACKER_SPEC.md Stage 13, Items 1/2/6 -- frame-level
	## values, repeated on every leg row this router owns this frame
	## (same convention current_strength/current_direction_degrees
	## already established), computed independently right here rather
	## than threaded down as new parameters from _log_leg_trace -- safe
	## because, unlike _leg_trace_hud_run_elapsed_seconds (a stateful
	## += accumulator that would double-count if run once per router
	## per frame), every value below is a stateless point-in-time read
	## or a pure derivation of one, so computing it twice a frame (once
	## per router call) is idempotent. See this stage's own spec
	## section for the full design/rationale on each field.
	## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 6 -- command_line_args.
	## Only the flags after "--" (OS.get_cmdline_user_args(), the same API
	## _debug_rope_test.gd's own arg parsing already uses), not the full
	## engine command line -- avoids repeating unchanging engine-launch
	## noise on every single row. Stateless, safe to compute twice a frame
	## (once per router call), same reasoning every other Stage 13+
	## frame-level field here already uses.
	var command_line_args: String = " ".join(OS.get_cmdline_user_args())
	var rov_position: Vector3 = _rov.global_position
	var rov_heading_deg: float = RovState.heading_degrees
	var rov_pitch_deg: float = RovState.pitch_degrees
	var rov_roll_deg: float = RovState.roll_degrees
	var tms_commanded_tether_length_meters: float = RovState.tether_length_meters
	## Deliberately RAW input, not a redundant mirror of rov_controller.
	## gd's own TETHER_INPUT_DEBOUNCE_FRAMES-gated counters (those are
	## local to _apply_tether_system, not externally readable, and a
	## second stateful debounce mirror here would have the same
	## once-per-frame-only requirement as _leg_trace_hud_run_elapsed_
	## seconds above, adding real complexity for a diagnostic field --
	## see this stage's own spec section for the full tradeoff). Can
	## read PAYING_OUT/REELING_IN for up to TETHER_INPUT_DEBOUNCE_FRAMES
	## frames before tms_commanded_tether_length_meters actually moves --
	## a disclosed, expected lag, not a bug.
	var raw_pay_out_pressed: bool = Input.is_action_pressed("tether_pay_out")
	var raw_reel_in_pressed: bool = Input.is_action_pressed("tether_reel_in")
	var tms_payout_state: String = "HOLDING"
	var tms_winch_speed: float = 0.0
	if raw_pay_out_pressed:
		tms_payout_state = "PAYING_OUT"
		tms_winch_speed = float(_rov.get("tether_pay_rate_meters_per_sec"))
	elif raw_reel_in_pressed:
		tms_payout_state = "REELING_IN"
		tms_winch_speed = float(_rov.get("tether_reel_rate_meters_per_sec"))
	## total_allocated_length_all_legs -- per-ROUTER (this call's own
	## leg_lengths), not summed across DEFAULT+NEW_SOLVER together, since
	## the two route independently and can disagree on leg count/lengths
	## the same frame -- see this stage's own spec section.
	var total_allocated_length_all_legs: float = 0.0
	for leg_length_i in leg_lengths:
		total_allocated_length_all_legs += float(leg_length_i)
	var length_conservation_error: float = total_allocated_length_all_legs - tms_commanded_tether_length_meters

	## LEG_TRACE_TRACKER_SPEC.md Stage 14 -- direct reads of hud_telemetry.
	## gd's own live worst-clearance bookkeeping (the EXACT values
	## _format_worst_label formats into the literal "WORST THIS RUN"
	## label), not a redundant recomputation -- see Stage 14's own spec
	## section for why a clock-based mirror (Stage 7's own approach)
	## isn't viable for inherently stateful, HUD-owned history like this.
	## Stateless point-in-time reads, same "safe to compute twice a
	## frame" reasoning Item 1/2 above already established. NAN sentinel
	## (not INF) before any reading has ever been taken, matching this
	## schema's own established NAN-means-not-yet-available convention.
	var hud_worst_clearance_meters_raw: float = _hud.get("_worst_clearance_meters")
	var hud_worst_clearance_meters: float = NAN if is_inf(hud_worst_clearance_meters_raw) else hud_worst_clearance_meters_raw
	var hud_worst_clearance_member: String = "NONE" if is_inf(hud_worst_clearance_meters_raw) else String(_hud.get("_worst_clearance_member"))
	var hud_worst_clearance_elapsed_seconds: float = NAN if is_inf(hud_worst_clearance_meters_raw) else float(_hud.get("_worst_clearance_elapsed_seconds"))

	for i in range(polyline.size() - 1):
		var prev_member: String = "ANCHOR" if i == 0 else via_point_members[i - 1]
		var target_member: String = via_point_members[i] if i < via_point_members.size() else "END"
		var leg_id: String = "%s_%d_%s_to_%s" % [router, i, prev_member, target_member]

		## LEG_TRACE_TRACKER_SPEC.md Stage 25 -- this leg own slice of the
		## simulated rope. The legs partition the rope, so mapping each polyline
		## vertex to its nearest rope index gives this leg span. Anchor and END
		## are pinned to rope index 0 and size-1 exactly, so they are taken
		## directly rather than searched -- _leg_trace_nearest_rope_point_index
		## deliberately excludes both endpoints from its scan (see its own
		## comment), which is right for a via point and wrong for the two
		## pinned ends.
		##
		## Recomputed here rather than reusing the member block own
		## nearest_rope_i below: that one is is_driving-gated and only exists
		## for member rows, and Stage 25 has to populate the final leg to END
		## too -- which is exactly the leg carrying the surplus that nothing
		## else measures.
		var rope_span_a: int = 0 if i == 0 else _leg_trace_nearest_rope_point_index(polyline[i])
		var rope_span_b: int = (_rope_points.size() - 1) if i >= polyline.size() - 2 else _leg_trace_nearest_rope_point_index(polyline[i + 1])
		var rope_metrics: Dictionary = _leg_trace_rope_span_metrics(_rope_points, rope_span_a, rope_span_b)

		## member_id / via_point_world / via_point_local / boundary_
		## classification / penetration_depth_meters -- only meaningful
		## when this leg actually terminates at a bound via-point (i.e.
		## NOT the final leg to the pinned END, which belongs to no
		## member). NAN/"NONE" sentinels for the unbound case rather than
		## a fabricated point, so a CSV filter can tell the two cases
		## apart unambiguously instead of silently reading a wrong zero.
		var member_id: String = "NONE"
		var via_point_world: Vector3 = Vector3(NAN, NAN, NAN)
		var via_point_local: Vector3 = Vector3(NAN, NAN, NAN)
		var boundary_classification: String = "NONE"
		var penetration_depth_meters: float = NAN
		var entry_angle_deg: float = NAN
		var departure_angle_deg: float = NAN
		var kink_angle_deg: float = NAN
		## LEG_TRACE_TRACKER_SPEC.md Stage 15 -- raw nearest_rope_i index
		## kink_angle_deg itself is computed from, exposed directly to
		## confirm/disconfirm the index-flip hypothesis. float (not int)
		## for the same NAN-sentinel reasoning contact_multiplicity (Stage
		## 5) already established -- see this stage's own spec section for
		## why this is gated identically to kink_angle_deg's is_driving
		## check but NOT additionally gated on kink_angle_deg's own
		## separate degenerate-segment NAN case.
		var kink_nearest_sample_index: float = NAN
		## OPEN ITEM #5 miter-joint diagnostic (task: "Miter-joint
		## diagnostic (READ-ONLY, additive only)", 2026-08-11) -- see the
		## computation site below (right after kink_angle_deg itself) for
		## the full design rationale. Same NAN/"N/A" is_driving-gated
		## sentinel convention every other field in this row already uses.
		var miter_extension_meters: float = NAN
		var miter_adjusted_clearance_meters: float = NAN
		var miter_crosses_zero: String = "N/A"
		## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 1 -- kink_angle_deg
		## computed at the pre-/post-substep snapshots instead of the
		## final, fully-settled _rope_points -- see that stage's own spec
		## section for how this narrows down OPEN ITEM #7. Same NAN
		## sentinel/is_driving gating as kink_angle_deg itself.
		var kink_angle_deg_pre_substep: float = NAN
		var kink_angle_deg_post_substep: float = NAN
		var collision_normal_dot: float = NAN
		var margin_to_threshold: float = NAN
		## LEG_TRACE_TRACKER_SPEC.md Stage 13, Item 4 -- generalizes Stage
		## 10's plate-only wide_axis_a/b_margin to all three axes, for
		## EVERY engaged member regardless of shape classification. NAN
		## sentinel for any leg not bound to a member, same convention as
		## every other Stage 2+ field.
		var margin_x: float = NAN
		var margin_y: float = NAN
		var margin_z: float = NAN
		## LEG_TRACE_TRACKER_SPEC.md Stage 10 -- plate wide-axis tie-break
		## state. NAN/"NONE" sentinels for any leg not bound to an
		## is_plate_like member, same convention every other Stage 2+
		## field in this block already uses.
		var wide_axis_a_margin: float = NAN
		var wide_axis_b_margin: float = NAN
		var margin_difference: float = NAN
		var chosen_wide_axis: String = "NONE"
		var path_along_wide_axis_a: float = NAN
		var path_along_wide_axis_b: float = NAN
		## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 5 -- shadow hysteresis
		## diagnostic. "NONE" sentinel for any leg not bound to an is_
		## plate_like member, same convention every Stage 10+ plate-only
		## field already uses.
		var would_be_chosen_wide_axis_with_hysteresis: String = "NONE"
		var leg_correction_magnitude: float = NAN
		var correction_pre_safety_pass_magnitude: float = NAN
		var correction_safety_pass_magnitude: float = NAN
		var implicit_verlet_velocity: Vector3 = Vector3(NAN, NAN, NAN)
		var implicit_verlet_velocity_magnitude: float = NAN
		var tunneling_risk_displacement_meters: float = NAN
		var tunneling_risk_thinnest_dimension_meters: float = NAN
		var tunneling_risk_ratio: float = NAN
		var segment_residual_error_meters: float = NAN
		var segment_overstretch_pct: float = NAN
		var insert_remove_reason: String = "NONE"
		var is_grace_bridging: String = "N/A" if router != "NEW_SOLVER" else "false"
		var grace_remaining_ms: float = NAN
		var contact_multiplicity: float = NAN
		var cumulative_correction_applied: Vector3 = Vector3(NAN, NAN, NAN)
		var cumulative_correction_applied_magnitude: float = NAN
		var position_delta: Vector3 = Vector3(NAN, NAN, NAN)
		var position_delta_magnitude: float = NAN
		if i < via_point_members.size():
			member_id = target_member
			via_point_local = polyline[i + 1]
			via_point_world = global_transform * via_point_local
			var member: Dictionary = _leg_trace_find_member(member_id)
			if not member.is_empty():
				var point_in_box_local: Vector3 = (member["transform_inverse"] as Transform3D) * via_point_world
				penetration_depth_meters = _leg_trace_box_signed_distance(point_in_box_local, member["half_extents"])
				if penetration_depth_meters < -LEG_TRACE_BOUNDARY_EPSILON_METERS:
					boundary_classification = "INSIDE"
				elif penetration_depth_meters <= LEG_TRACE_BOUNDARY_EPSILON_METERS:
					boundary_classification = "ON_BOUNDARY"
				else:
					boundary_classification = "FLOATING"
				margin_to_threshold = CROSSING_DETECTION_MARGIN_METERS - penetration_depth_meters

				## LEG_TRACE_TRACKER_SPEC.md Stage 13, Item 4 -- redundant
				## recomputation of _closest_point_on_box_boundary_3d's own
				## margin_x/margin_y/margin_z locals (half_extents.axis -
				## absf(point.axis)), unconditional on is_plate_like (Stage
				## 10's own wide_axis_a/b_margin below stays plate-only,
				## unchanged) -- reuses point_in_box_local/member["half_
				## extents"], already in scope from the boundary_
				## classification block just above. For a plate-engaged
				## row, two of these three values are BIT-IDENTICAL to
				## wide_axis_a_margin/wide_axis_b_margin below (same
				## formula, same inputs) -- checked in this stage's own
				## validation pass, not just asserted.
				var leg_trace_half_extents_all_axes: Vector3 = member["half_extents"]
				margin_x = leg_trace_half_extents_all_axes.x - absf(point_in_box_local.x)
				margin_y = leg_trace_half_extents_all_axes.y - absf(point_in_box_local.y)
				margin_z = leg_trace_half_extents_all_axes.z - absf(point_in_box_local.z)

				## LEG_TRACE_TRACKER_SPEC.md Stage 10 -- plate wide-axis
				## tie-break state. REDUNDANT recomputation mirroring
				## _closest_point_on_box_boundary_3d's own is_plate_like
				## branch (tms.gd, that function's own header comment for
				## the full context) -- same wide_axis_a/wide_axis_b
				## derivation from thin_axis, same margin_by_axis formula,
				## same escape-direction computation the real correction
				## call sites USED TO use (overall_dir_world =
				## global_transform.basis * (_rope_points[ROPE_POINT_
				## COUNT-1] - _rope_points[0]), then that member's own
				## transform.basis.inverse() applied). Read-only: touches
				## no correction/routing code, just reproduces its own
				## decision for logging using the same inputs.
				##
				## STAGE 22 DISCLOSED LIMITATION, NOT UPDATED THIS STAGE:
				## the real correction call sites (_apply_segment_wrap_
				## correction, _apply_wrap_safety_pass, _apply_wrap_
				## correction_to_curve) no longer use overall_dir_world at
				## all -- see _ston_wide_axis_vote_fraction's own header
				## comment. This block below still computes and logs the
				## OLD global-vector-based chosen_wide_axis/path_along_
				## wide_axis_a/path_along_wide_axis_b figures, which no
				## longer describe what the live routing actually does.
				## Deliberately NOT updated to mirror the new dense-vote
				## mechanism this task -- out of this stage's own named
				## 4-call-site scope, and re-deriving a dense vote a THIRD
				## time (real pass, _leg_trace_contact_analysis, and now
				## this CSV logger) purely for a logging column was judged
				## more scope/risk than this task's own mandate covers.
				## Whoever next touches Stage 10's own CSV columns should
				## either update this block to call _ston_wide_axis_vote_
				## fraction directly or rename/re-document these columns
				## as "pre-Stage-22 legacy tie-break state," not silently
				## assume they still reflect live behavior.
				if member["is_plate_like"]:
					var leg_trace_thin_axis: int = member["thin_axis"]
					var leg_trace_wide_axis_a: int = (leg_trace_thin_axis + 1) % 3
					var leg_trace_wide_axis_b: int = (leg_trace_thin_axis + 2) % 3
					var leg_trace_half_extents: Vector3 = member["half_extents"]
					var leg_trace_margin_by_axis: PackedFloat32Array = PackedFloat32Array([
						leg_trace_half_extents.x - absf(point_in_box_local.x),
						leg_trace_half_extents.y - absf(point_in_box_local.y),
						leg_trace_half_extents.z - absf(point_in_box_local.z),
					])
					wide_axis_a_margin = leg_trace_margin_by_axis[leg_trace_wide_axis_a]
					wide_axis_b_margin = leg_trace_margin_by_axis[leg_trace_wide_axis_b]
					margin_difference = absf(wide_axis_a_margin - wide_axis_b_margin)
					var leg_trace_overall_dir_world: Vector3 = global_transform.basis * (_rope_points[ROPE_POINT_COUNT - 1] - _rope_points[0])
					var leg_trace_escape_dir_local: Vector3 = (member["transform"] as Transform3D).basis.inverse() * leg_trace_overall_dir_world
					var leg_trace_path_by_axis: PackedFloat32Array = PackedFloat32Array([leg_trace_escape_dir_local.x, leg_trace_escape_dir_local.y, leg_trace_escape_dir_local.z])
					path_along_wide_axis_a = absf(leg_trace_path_by_axis[leg_trace_wide_axis_a])
					path_along_wide_axis_b = absf(leg_trace_path_by_axis[leg_trace_wide_axis_b])
					var leg_trace_chosen_axis_index: int
					if leg_trace_escape_dir_local != Vector3.ZERO:
						leg_trace_chosen_axis_index = leg_trace_wide_axis_a if path_along_wide_axis_a <= path_along_wide_axis_b else leg_trace_wide_axis_b
					else:
						leg_trace_chosen_axis_index = leg_trace_wide_axis_a if wide_axis_a_margin <= wide_axis_b_margin else leg_trace_wide_axis_b
					match leg_trace_chosen_axis_index:
						0: chosen_wide_axis = "x"
						1: chosen_wide_axis = "y"
						_: chosen_wide_axis = "z"

					## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 5 -- shadow
					## hysteresis diagnostic. Reuses leg_trace_wide_axis_a/b,
					## leg_trace_path_by_axis, leg_trace_escape_dir_local,
					## path_along_wide_axis_a/b, all already computed just
					## above for chosen_wide_axis -- no new geometry, only a
					## new decision layered on top. Skipped (stays "NONE")
					## when leg_trace_escape_dir_local is exactly zero, same
					## degenerate case the real tie-break formula already
					## has no meaningful signal for.
					if leg_trace_escape_dir_local != Vector3.ZERO:
						var leg_trace_shadow_member_name: String = member["name"]
						var leg_trace_fresh_axis_index: int = leg_trace_wide_axis_a if path_along_wide_axis_a <= path_along_wide_axis_b else leg_trace_wide_axis_b
						var leg_trace_shadow_entry: Dictionary = _leg_trace_wide_axis_hysteresis_shadow.get(leg_trace_shadow_member_name, {})
						var leg_trace_shadow_prev_frame: int = int(leg_trace_shadow_entry.get("frame_index", -999999)) if not leg_trace_shadow_entry.is_empty() else -999999
						var leg_trace_resolved_axis_index: int
						if leg_trace_shadow_entry.is_empty() or (frame_index - leg_trace_shadow_prev_frame) > LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES:
							## First time this member has ever been seen, or
							## the gap since it was last seen is large enough
							## to treat as a fresh start (same
							## LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES boundary
							## Stage 6 already established for the same
							## "continuation vs. fresh start" question).
							leg_trace_resolved_axis_index = leg_trace_fresh_axis_index
						elif leg_trace_shadow_prev_frame == frame_index:
							## Already resolved THIS exact frame by an
							## earlier leg row touching the same member
							## (DEFAULT's own known same-member-4x-duplicate
							## quirk) -- reuse as-is rather than re-running
							## the comparison against an already-this-frame-
							## mutated "prior", per this stage's own spec
							## section.
							leg_trace_resolved_axis_index = int(leg_trace_shadow_entry["axis"])
						else:
							## Real per-choice hysteresis, PLATE_TIEBREAK_
							## HYSTERESIS_DESIGN.md's own Step 3 formula:
							## only switch away from the prior choice when
							## the alternative axis clears a relative
							## deadband, not on any smaller difference.
							var leg_trace_prior_axis_index: int = int(leg_trace_shadow_entry["axis"])
							var leg_trace_alt_axis_index: int = leg_trace_wide_axis_b if leg_trace_prior_axis_index == leg_trace_wide_axis_a else leg_trace_wide_axis_a
							var leg_trace_deadband: float = WIDE_AXIS_HYSTERESIS_MARGIN_FRACTION * leg_trace_escape_dir_local.length()
							if absf(leg_trace_path_by_axis[leg_trace_alt_axis_index]) < absf(leg_trace_path_by_axis[leg_trace_prior_axis_index]) - leg_trace_deadband:
								leg_trace_resolved_axis_index = leg_trace_alt_axis_index
							else:
								leg_trace_resolved_axis_index = leg_trace_prior_axis_index
						_leg_trace_wide_axis_hysteresis_shadow[leg_trace_shadow_member_name] = {"axis": leg_trace_resolved_axis_index, "frame_index": frame_index}
						match leg_trace_resolved_axis_index:
							0: would_be_chosen_wide_axis_with_hysteresis = "x"
							1: would_be_chosen_wide_axis_with_hysteresis = "y"
							_: would_be_chosen_wide_axis_with_hysteresis = "z"

				## Face normal -- box-local -> world (member's own
				## transform, rotation only) -> TMS-local (this node's own
				## global_transform, rotation only) -- matching space with
				## entry_dir/departure_dir below, both already in TMS-local
				## space (polyline is anchor/end/via_points, never
				## converted to world anywhere in this tracker).
				var normal_local_box: Vector3 = _leg_trace_box_face_normal_local(point_in_box_local, member["half_extents"])
				var normal_world: Vector3 = (member["transform"] as Transform3D).basis * normal_local_box
				var normal_tms_local: Vector3 = (global_transform.affine_inverse().basis * normal_world).normalized()

				var entry_dir: Vector3 = (polyline[i + 1] - polyline[i]).normalized()
				var departure_dir: Vector3 = (polyline[i + 2] - polyline[i + 1]).normalized()
				## Elevation above the tangent plane: asin(|dot(dir, normal)|)
				## -- 0 deg when dir lies flat in the tangent plane (grazing/
				## shallow), 90 deg when dir runs straight along the normal.
				entry_angle_deg = rad_to_deg(asin(clampf(absf(entry_dir.dot(normal_tms_local)), 0.0, 1.0)))
				departure_angle_deg = rad_to_deg(asin(clampf(absf(departure_dir.dot(normal_tms_local)), 0.0, 1.0)))

				var nearest_rope_i: int = _leg_trace_nearest_rope_point_index(via_point_local)
				kink_angle_deg = _leg_trace_kink_angle_deg(nearest_rope_i, is_driving)
				## OPEN ITEM #5 miter-joint diagnostic (task: "Miter-joint
				## diagnostic (READ-ONLY, additive only)", 2026-08-11) --
				## tests TETHER_INVESTIGATION_LOG.md's own OPEN ITEM #5
				## proposal entry: the RENDERED tube mesh (_add_tube_
				## triangles/_tube_ring/_tube_tangent, tms.gd) builds a full
				## circular ring around each _rope_points sample, oriented by
				## that point's own local tangent, connected ring-to-ring by
				## flat quads -- at a real bend, that mitre joint can extend
				## to tether_tube_radius / cos(kink_angle_deg/2) from the
				## centerline, not tether_tube_radius. No existing clearance
				## metric (point-based, segment-based, or flat-radius-
				## subtracted) ever models this. READ-ONLY: reads _rope_
				## points/member geometry already in scope here via the same
				## _point_to_box_clearance helper _update_live_clearance
				## itself uses, writes nothing back, and does not call or
				## modify _add_tube_triangles/_tube_ring/_tube_tangent (the
				## actual render functions this mirrors) or any solver/
				## routing function -- a pure redundant recomputation, same
				## "compute redundantly, touch no solver/routing code" rule
				## every prior diagnostic addition in this function already
				## follows. Scoped to THIS leg's own bound member (not the
				## frame-global closest member live_clearance_meters reports)
				## specifically to avoid the router-candidate-vs-rendered-
				## rope AND globally-closest-member scope gaps OPEN ITEM #5's
				## own history already found repeatedly (see that item's own
				## 2026-08-09/2026-08-10 entries) -- an apples-to-apples
				## pairing of kink angle and clearance for the same member at
				## the same point, not a mix of two different members' own
				## numbers.
				if is_driving and not is_nan(kink_angle_deg):
					var miter_point_world: Vector3 = global_transform * _rope_points[nearest_rope_i]
					var miter_point_local: Vector3 = (member["transform_inverse"] as Transform3D) * miter_point_world
					var miter_baseline_clearance: float = (_point_to_box_clearance(miter_point_local, member["half_extents"]) as Dictionary)["clearance"]
					## cos(90 deg)=0 at a full 180 deg fold (the rope
					## doubling straight back on itself) -- the true mitre
					## extension is infinite there, a real degenerate case,
					## not a formula bug. Clamped to a large-but-finite
					## stand-in (10x tether_tube_radius, comfortably past any
					## real clearance ever logged on this branch) rather than
					## dividing by exactly zero -- same "guard the degenerate
					## case, don't pretend it doesn't exist" convention this
					## file's own 0.0001-epsilon guards already established
					## elsewhere (e.g. _leg_trace_kink_angle_deg_from_points).
					var half_angle_rad: float = deg_to_rad(kink_angle_deg) * 0.5
					var cos_half_angle: float = cos(half_angle_rad)
					miter_extension_meters = (tether_tube_radius / cos_half_angle) if cos_half_angle > 0.01 else (tether_tube_radius * 10.0)
					miter_adjusted_clearance_meters = miter_baseline_clearance - (miter_extension_meters - tether_tube_radius)
					miter_crosses_zero = "true" if miter_adjusted_clearance_meters < 0.0 else "false"
				## LEG_TRACE_TRACKER_SPEC.md Stage 15 -- same is_driving gate
				## as kink_angle_deg immediately above (this via-point's
				## nearest-sample search against the non-driving router's own
				## rope would be as meaningless as that router's own kink_
				## angle_deg would be), deliberately NOT further gated on
				## whether kink_angle_deg itself went on to degenerate to NAN
				## for its own separate reason (a zero-length flanking
				## segment) -- see this stage's own spec section.
				if is_driving:
					kink_nearest_sample_index = float(nearest_rope_i)

				## Net rope-pull direction at this via-point, approximated
				## as -entry_dir + departure_dir (see this function's own
				## header comment on the equal-tension simplification).
				## Degenerate (near-zero magnitude) when entry/departure are
				## opposite, i.e. the rope runs dead straight through this
				## via-point with no real bend to pull against -- NaN rather
				## than a meaningless near-zero-vector dot product.
				var pull_dir: Vector3 = -entry_dir + departure_dir
				if pull_dir.length() > 0.0001:
					collision_normal_dot = pull_dir.normalized().dot(normal_tms_local)

				## LEG_TRACE_TRACKER_SPEC.md Stage 4 -- see this function's
				## own header comment for the full field-by-field design and
				## the disclosed correction_by_pass scope limitation.
				if is_driving and nearest_rope_i < pre_substep_snapshot.size() and nearest_rope_i < post_substep_snapshot.size() and nearest_rope_i < _rope_points.size():
					var pre_pt: Vector3 = pre_substep_snapshot[nearest_rope_i]
					var post_pt: Vector3 = post_substep_snapshot[nearest_rope_i]
					var final_pt: Vector3 = _rope_points[nearest_rope_i]
					leg_correction_magnitude = pre_pt.distance_to(final_pt)
					correction_pre_safety_pass_magnitude = pre_pt.distance_to(post_pt)
					correction_safety_pass_magnitude = post_pt.distance_to(final_pt)
					## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 1 -- see
					## this stage's own spec section for how comparing
					## these two against each other and against the
					## PREVIOUS frame's own kink_angle_deg narrows down
					## OPEN ITEM #7.
					kink_angle_deg_pre_substep = _leg_trace_kink_angle_deg_from_points(pre_substep_snapshot, nearest_rope_i)
					kink_angle_deg_post_substep = _leg_trace_kink_angle_deg_from_points(post_substep_snapshot, nearest_rope_i)

				if is_driving and _leg_trace_prev_rope_points_valid and nearest_rope_i < _leg_trace_prev_rope_points.size() and nearest_rope_i < _rope_points.size():
					var raw_displacement: Vector3 = _rope_points[nearest_rope_i] - _leg_trace_prev_rope_points[nearest_rope_i]
					## LEG_TRACE_TRACKER_SPEC.md "Deferred" section, Sub-task
					## C -- position_delta is the SAME raw_displacement vector
					## tunneling_risk_displacement_meters' own magnitude and
					## implicit_verlet_velocity (= raw_displacement / delta)
					## already derive from -- the spec's own words, "partially
					## redundant with implicit_verlet_velocity," confirmed:
					## this is a zero-new-computation exposure of an
					## intermediate value this block already computed for
					## Stage 4, not a new estimative model.
					position_delta = raw_displacement
					position_delta_magnitude = raw_displacement.length()
					tunneling_risk_displacement_meters = raw_displacement.length()
					if delta > 0.0:
						implicit_verlet_velocity = raw_displacement / delta
						implicit_verlet_velocity_magnitude = implicit_verlet_velocity.length()
					## Thinnest dimension of THIS leg's own bound member
					## (e.g. Manifold topframe/baseplate: half_extents.y=
					## 0.15m, thin_axis=1, thickness=0.3m -- the spec's own
					## example). "member"/point_in_box_local are already in
					## scope from the boundary_classification block above.
					if not member.is_empty():
						tunneling_risk_thinnest_dimension_meters = 2.0 * (member["half_extents"] as Vector3)[member["thin_axis"]]
						if tunneling_risk_thinnest_dimension_meters > 0.0001:
							tunneling_risk_ratio = tunneling_risk_displacement_meters / tunneling_risk_thinnest_dimension_meters

				## segment_residual_error_meters/segment_overstretch_pct --
				## per-leg MAX rollup (spec's own "optionally roll up to a
				## per-leg max" guidance) over the _rope_points SEGMENTS
				## spanning this leg's own two nearest indices. Leg 0's own
				## START is _rope_points[0] exactly (the pinned anchor, not
				## a nearest-search candidate -- same "endpoints are always
				## pinned" reasoning _leg_trace_nearest_rope_point_index's
				## own comment already states); every other leg's start
				## reuses the SAME nearest-point search its own via-point
				## end already ran.
				if is_driving:
					var nearest_start_i: int = 0 if i == 0 else _leg_trace_nearest_rope_point_index(polyline[i])
					var lo: int = mini(nearest_start_i, nearest_rope_i)
					var hi: int = maxi(nearest_start_i, nearest_rope_i)
					if hi > lo:
						var residual_at_max: float = 0.0
						var max_abs_residual: float = -1.0
						for seg_i in range(lo, hi):
							var actual_dist: float = _rope_points[seg_i].distance_to(_rope_points[seg_i + 1])
							var residual: float = actual_dist - segment_length
							if absf(residual) > max_abs_residual:
								max_abs_residual = absf(residual)
								residual_at_max = residual
						segment_residual_error_meters = residual_at_max
						if segment_length > 0.0001:
							segment_overstretch_pct = (residual_at_max / segment_length) * 100.0

				## LEG_TRACE_TRACKER_SPEC.md Stage 5 -- see this function's
				## own header comment for the full field-by-field design.
				if appeared_reasons.has(member_id):
					insert_remove_reason = String(appeared_reasons[member_id])

				## is_grace_bridging/grace_remaining_ms -- a DIRECT read of
				## _phase_a_drop_grace_streak (a real, externally-readable
				## member var this stage confirmed by grepping for "grace"
				## first, per its own explicit instruction -- no shadow or
				## inference needed for this one, unlike insert_remove_
				## reason). NEW_SOLVER only; that dict is only ever
				## populated inside find_taut_via_points_sag_aware.
				if router == "NEW_SOLVER":
					if _phase_a_drop_grace_streak.has(member_id):
						is_grace_bridging = "true"
						var grace_start_msec: int = int(_phase_a_drop_grace_streak[member_id])
						grace_remaining_ms = float(PHASE_A_DROP_GRACE_MILLISECONDS - (Time.get_ticks_msec() - grace_start_msec))
					else:
						is_grace_bridging = "false"

				## contact_multiplicity/cumulative_correction_applied --
				## looked up from contact_analysis (computed once per FRAME
				## in _log_leg_trace, not per leg) at this leg's own
				## nearest_rope_i. is_driving-gated, same reasoning as
				## kink_angle_deg/implicit_verlet_velocity above.
				if is_driving:
					var cm_array: Array = contact_analysis["contact_multiplicity"]
					var cc_array: Array = contact_analysis["cumulative_correction"]
					if nearest_rope_i < cm_array.size():
						contact_multiplicity = float(cm_array[nearest_rope_i])
						cumulative_correction_applied = cc_array[nearest_rope_i]
						cumulative_correction_applied_magnitude = cumulative_correction_applied.length()

		## LEG_TRACE_TRACKER_SPEC.md Stage 6 -- kink_angle_delta_deg/
		## kink_angle_oscillation_range_deg. Reuses leg_id exactly as Stage
		## 1 already defined it (see this stage's own spec section for why
		## that already disambiguates DEFAULT's same-member-4x-duplicate
		## quirk correctly, no new identity logic needed). Purely additive:
		## reads/diffs kink_angle_deg, already computed above -- touches no
		## shared solver code.
		var kink_angle_delta_deg: float = NAN
		var kink_angle_oscillation_range_deg: float = NAN
		if not is_nan(kink_angle_deg):
			if _leg_trace_prev_kink_angle_deg.has(leg_id):
				var prev_kink: float = float(_leg_trace_prev_kink_angle_deg[leg_id])
				var prev_frame: int = int(_leg_trace_prev_kink_frame_index[leg_id])
				if not is_nan(prev_kink) and (frame_index - prev_frame) <= LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES:
					kink_angle_delta_deg = kink_angle_deg - prev_kink
				else:
					## Gap too large (or previous value was itself NAN) --
					## treat this as a fresh first-appearance: delta stays
					## NAN, oscillation history restarts rather than
					## spreading across a physically-discontinuous jump.
					_leg_trace_kink_history[leg_id] = []
			_leg_trace_prev_kink_angle_deg[leg_id] = kink_angle_deg
			_leg_trace_prev_kink_frame_index[leg_id] = frame_index
			var kink_history: Array = _leg_trace_kink_history.get(leg_id, [])
			kink_history.append(kink_angle_deg)
			if kink_history.size() > LEG_TRACE_KINK_OSCILLATION_WINDOW_SIZE:
				kink_history.pop_front()
			_leg_trace_kink_history[leg_id] = kink_history
			var hist_min: float = kink_history[0]
			var hist_max: float = kink_history[0]
			for hist_v in kink_history:
				hist_min = minf(hist_min, hist_v)
				hist_max = maxf(hist_max, hist_v)
			kink_angle_oscillation_range_deg = hist_max - hist_min

		## Item #6 live-flight-test HUD diagnostics (2026-08-11) --
		## oscillation flag, per this task's own definition: the safety-
		## pass analysis considers the rope settled (converged, computed
		## once per frame above this function, in _log_leg_trace) AND
		## THIS member's own live kink_angle_delta_deg (just computed
		## above) is still moving more than a small-noise amount. member_id
		## == "NONE" (the final leg to the pinned END, bound to no member)
		## is skipped, same as every other member-scoped field in this row.
		if is_driving and member_id != "NONE" and not is_nan(kink_angle_delta_deg):
			_leg_trace_live_oscillation_by_member[member_id] = converged and absf(kink_angle_delta_deg) > LEG_TRACE_OSCILLATION_KINK_DELTA_THRESHOLD_DEG
			## TETHER_INVESTIGATION_LOG.md stale-reading fix -- see this
			## companion dict's own header comment (near the oscillation
			## dict's own declaration) for why it exists.
			_leg_trace_live_oscillation_frame_index_by_member[member_id] = frame_index

		## Item #6 -- vote_fraction/selected_side/vote_fraction_delta CSV/
		## console columns, FIXING the stale Stage 10 chosen_wide_axis/
		## path_along_wide_axis_a/b block above (see _leg_trace_csv_header_
		## string's own comment). Read from _live_wide_axis_vote_fraction_
		## by_member/_live_wide_axis_selected_side_by_member -- already
		## freshly populated THIS frame by the real correction passes
		## (_apply_segment_wrap_correction/_apply_wrap_safety_pass, both
		## called earlier in _simulate_rope, before _log_leg_trace runs),
		## not recomputed a third way. -1.0/"N/A" sentinel when this
		## member wasn't actually touched by any correction pass this
		## frame (e.g. comfortably clear, nothing to correct) -- same
		## "distinct absence, not a fabricated reading" convention every
		## other NAN/"NONE" sentinel in this function already follows.
		var vote_fraction: float = float(_live_wide_axis_vote_fraction_by_member.get(member_id, -1.0))
		var wide_axis_selected_side: String = String(_live_wide_axis_selected_side_by_member.get(member_id, "N/A"))
		var vote_fraction_delta: float = NAN
		if vote_fraction >= 0.0:
			if _leg_trace_prev_wide_axis_vote_fraction.has(leg_id):
				var prev_vote: float = float(_leg_trace_prev_wide_axis_vote_fraction[leg_id])
				var prev_vote_frame: int = int(_leg_trace_prev_wide_axis_vote_fraction_frame_index[leg_id])
				if prev_vote >= 0.0 and (frame_index - prev_vote_frame) <= LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES:
					vote_fraction_delta = vote_fraction - prev_vote
			_leg_trace_prev_wide_axis_vote_fraction[leg_id] = vote_fraction
			_leg_trace_prev_wide_axis_vote_fraction_frame_index[leg_id] = frame_index

		## TETHER_INVESTIGATION_LOG.md gap -- correction_local_dominant_
		## axis/correction_local_dominant_axis_flip CSV/console columns.
		## Read from tms.gd's own always-on _live_correction_dominant_
		## axis_by_member/_live_correction_dominant_axis_flip_by_member --
		## already freshly populated THIS frame by the real correction
		## passes (same "not recomputed a third way" reasoning the
		## vote_fraction block right above already documents). "N/A"
		## sentinel when this member wasn't actually touched by any
		## correction pass this frame -- same distinct-absence convention
		## as wide_axis_selected_side above; the flip flag reads false in
		## that case too (gate on the axis column, not a separate flag,
		## same as vote_fraction/selected_side's own established pairing).
		var correction_local_dominant_axis: String = String(_live_correction_dominant_axis_by_member.get(member_id, "N/A"))
		var correction_local_dominant_axis_flip: bool = bool(_live_correction_dominant_axis_flip_by_member.get(member_id, false))

		var leg_straight_line_distance: float = polyline[i].distance_to(polyline[i + 1])
		var leg_allocated_length: float = float(leg_lengths[i])
		var tension_deficit: float = leg_allocated_length - leg_straight_line_distance

		## LEG_TRACE_TRACKER_SPEC.md Stage 13, Item 5 -- leg_allocated_
		## length_delta. Exact same pattern as Stage 6's kink_angle_delta_
		## deg above (reusing LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES, not a
		## new constant), keyed by leg_id. leg_allocated_length is never
		## itself NAN (every leg index always has a real geometric length,
		## bound or not), so unlike kink_angle_delta_deg there is no
		## is_nan(current) guard -- only the gap check gates the delta.
		var leg_allocated_length_delta: float = NAN
		if _leg_trace_prev_leg_allocated_length.has(leg_id):
			var prev_leg_length: float = float(_leg_trace_prev_leg_allocated_length[leg_id])
			var prev_leg_length_frame: int = int(_leg_trace_prev_leg_allocated_length_frame_index[leg_id])
			if (frame_index - prev_leg_length_frame) <= LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES:
				leg_allocated_length_delta = leg_allocated_length - prev_leg_length
		_leg_trace_prev_leg_allocated_length[leg_id] = leg_allocated_length
		_leg_trace_prev_leg_allocated_length_frame_index[leg_id] = frame_index

		## LEG_TRACE_TRACKER_SPEC.md Stage 17 -- per-member live-clearance
		## console/CSV fragments, built once per leg row (shared by both
		## the [LEG_TRACE] print below and the CSV store_line further
		## down, same "compute once, use in both" approach every other
		## per-leg field in this function already follows) from
		## _leg_trace_live_clearance_by_member (Stage 17's own frame-level
		## dict, computed once per frame in _log_leg_trace -- see that
		## var's own header comment). Looping over the shared
		## LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES const (rather than hand-
		## writing 19 named format specifiers) guarantees the header/
		## print/CSV column counts can never drift out of sync by
		## construction, the same "N=N=N" cross-check discipline every
		## prior stage's own verification pass already applied by hand.
		var leg_trace_per_member_console_parts: PackedStringArray = PackedStringArray()
		var leg_trace_per_member_csv_parts: PackedStringArray = PackedStringArray()
		for leg_trace_row_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
			var leg_trace_row_member_value: float = float(_leg_trace_live_clearance_by_member.get(leg_trace_row_member_name, NAN))
			leg_trace_per_member_console_parts.append("live_clearance_meters__%s=%.4f" % [_leg_trace_sanitize_member_name_for_header(leg_trace_row_member_name), leg_trace_row_member_value])
			leg_trace_per_member_csv_parts.append("%.6f" % leg_trace_row_member_value)

		## LEG_TRACE_TRACKER_SPEC.md Stage 19 -- segment-vs-box per-member
		## live-clearance console/CSV fragments, same "compute once, use
		## in both" approach the Stage 17 fragments above already follow,
		## built from _leg_trace_live_segment_clearance_by_member (Stage
		## 19's own frame-level dict, computed once per frame in
		## _log_leg_trace). Same shared LEG_TRACE_PER_MEMBER_CLEARANCE_
		## NAMES const drives column order here too, so the point-based
		## columns, these segment-based columns, and the header can never
		## drift out of sync.
		var leg_trace_per_member_segment_console_parts: PackedStringArray = PackedStringArray()
		var leg_trace_per_member_segment_csv_parts: PackedStringArray = PackedStringArray()
		for leg_trace_row_segment_member_name in LEG_TRACE_PER_MEMBER_CLEARANCE_NAMES:
			var leg_trace_row_segment_member_value: float = float(_leg_trace_live_segment_clearance_by_member.get(leg_trace_row_segment_member_name, NAN))
			leg_trace_per_member_segment_console_parts.append("live_segment_clearance_meters__%s=%.4f" % [_leg_trace_sanitize_member_name_for_header(leg_trace_row_segment_member_name), leg_trace_row_segment_member_value])
			leg_trace_per_member_segment_csv_parts.append("%.6f" % leg_trace_row_segment_member_value)

		if _leg_trace_logging:
			print("[LEG_TRACE] router=%s leg_id=%s frame_index=%d t=%.3fs current_strength=%.2f current_direction_degrees=%.1f rov_velocity=(%.4f,%.4f,%.4f) rov_velocity_mag=%.4f member_id=%s via_point_world=(%.4f,%.4f,%.4f) via_point_local=(%.4f,%.4f,%.4f) boundary_classification=%s penetration_depth_meters=%.4f leg_straight_line_distance=%.4f leg_allocated_length=%.4f tension_deficit=%.4f entry_angle_deg=%.2f departure_angle_deg=%.2f kink_angle_deg=%.2f kink_nearest_sample_index=%.0f collision_normal_dot=%.4f margin_to_threshold=%.4f physics_dt=%.4f solver_iteration_count=%d max_correction_this_iteration=%.4f converged=%s hit_iteration_cap=%s leg_correction_magnitude=%.4f correction_pre_safety_pass_magnitude=%.4f correction_safety_pass_magnitude=%.4f implicit_verlet_velocity=(%.4f,%.4f,%.4f) implicit_verlet_velocity_mag=%.4f tunneling_risk_displacement_meters=%.4f tunneling_risk_thinnest_dimension_meters=%.4f tunneling_risk_ratio=%.4f segment_residual_error_meters=%.4f segment_overstretch_pct=%.2f via_point_set_signature=%s insert_remove_reason=%s is_grace_bridging=%s grace_remaining_ms=%.1f contact_multiplicity=%.0f cumulative_correction_applied=(%.4f,%.4f,%.4f) cumulative_correction_applied_mag=%.4f position_delta=(%.4f,%.4f,%.4f) position_delta_mag=%.4f estimated_current_acceleration=(%.4f,%.4f,%.4f) estimated_current_acceleration_mag=%.4f kink_angle_delta_deg=%.4f kink_angle_oscillation_range_deg=%.4f hud_run_elapsed_seconds=%.4f live_clearance_meters=%.4f live_clearance_member_name=%s live_clearance_surface_meters=%.4f wide_axis_a_margin=%.4f wide_axis_b_margin=%.4f margin_difference=%.4f chosen_wide_axis=%s path_along_wide_axis_a=%.4f path_along_wide_axis_b=%.4f rov_position=(%.4f,%.4f,%.4f) rov_heading_deg=%.2f rov_pitch_deg=%.2f rov_roll_deg=%.2f tms_commanded_tether_length_meters=%.4f tms_payout_state=%s tms_winch_speed=%.4f margin_x=%.4f margin_y=%.4f margin_z=%.4f leg_allocated_length_delta=%.4f total_allocated_length_all_legs=%.4f length_conservation_error=%.4f hud_worst_clearance_meters=%.4f hud_worst_clearance_member=%s hud_worst_clearance_elapsed_seconds=%.4f kink_angle_deg_pre_substep=%.2f kink_angle_deg_post_substep=%.2f reseed_count=%d reseed_this_frame=%s would_be_chosen_wide_axis_with_hysteresis=%s command_line_args=%s %s live_segment_clearance_meters=%.4f live_segment_clearance_member_name=%s live_segment_clearance_segment_index=%d %s miter_extension_meters=%.4f miter_adjusted_clearance_meters=%.4f miter_crosses_zero=%s wide_axis_a_vote_fraction=%.4f wide_axis_a_vote_fraction_delta=%.4f wide_axis_selected_side=%s correction_local_dominant_axis=%s correction_local_dominant_axis_flip=%s" % [
				router, leg_id, frame_index, elapsed_time_seconds, current_strength, current_direction_degrees,
				rov_velocity.x, rov_velocity.y, rov_velocity.z, rov_velocity_magnitude,
				member_id, via_point_world.x, via_point_world.y, via_point_world.z, via_point_local.x, via_point_local.y, via_point_local.z,
				boundary_classification, penetration_depth_meters, leg_straight_line_distance, leg_allocated_length, tension_deficit,
				entry_angle_deg, departure_angle_deg, kink_angle_deg, kink_nearest_sample_index, collision_normal_dot, margin_to_threshold,
				physics_dt, solver_iteration_count, max_correction_this_iteration, converged, hit_iteration_cap,
				leg_correction_magnitude, correction_pre_safety_pass_magnitude, correction_safety_pass_magnitude,
				implicit_verlet_velocity.x, implicit_verlet_velocity.y, implicit_verlet_velocity.z, implicit_verlet_velocity_magnitude,
				tunneling_risk_displacement_meters, tunneling_risk_thinnest_dimension_meters, tunneling_risk_ratio,
				segment_residual_error_meters, segment_overstretch_pct,
				via_point_set_signature, insert_remove_reason, is_grace_bridging, grace_remaining_ms,
				contact_multiplicity, cumulative_correction_applied.x, cumulative_correction_applied.y, cumulative_correction_applied.z, cumulative_correction_applied_magnitude,
				position_delta.x, position_delta.y, position_delta.z, position_delta_magnitude,
				estimated_current_acceleration.x, estimated_current_acceleration.y, estimated_current_acceleration.z, estimated_current_acceleration_magnitude,
				kink_angle_delta_deg, kink_angle_oscillation_range_deg, _leg_trace_hud_run_elapsed_seconds,
				_leg_trace_live_clearance_meters, _leg_trace_live_clearance_member_name,
				_leg_trace_live_clearance_meters - tether_tube_radius,
				wide_axis_a_margin, wide_axis_b_margin, margin_difference, chosen_wide_axis, path_along_wide_axis_a, path_along_wide_axis_b,
				rov_position.x, rov_position.y, rov_position.z, rov_heading_deg, rov_pitch_deg, rov_roll_deg,
				tms_commanded_tether_length_meters, tms_payout_state, tms_winch_speed,
				margin_x, margin_y, margin_z,
				leg_allocated_length_delta, total_allocated_length_all_legs, length_conservation_error,
				hud_worst_clearance_meters, hud_worst_clearance_member, hud_worst_clearance_elapsed_seconds,
				kink_angle_deg_pre_substep, kink_angle_deg_post_substep, _reseed_count, _leg_trace_reseed_this_frame, would_be_chosen_wide_axis_with_hysteresis, command_line_args,
				" ".join(leg_trace_per_member_console_parts),
				_leg_trace_live_segment_clearance_meters, _leg_trace_live_segment_clearance_member_name, _leg_trace_live_segment_clearance_segment_index,
				" ".join(leg_trace_per_member_segment_console_parts),
				miter_extension_meters, miter_adjusted_clearance_meters, miter_crosses_zero,
				vote_fraction, vote_fraction_delta, wide_axis_selected_side,
				correction_local_dominant_axis, correction_local_dominant_axis_flip,
			])
			## [TENSION_STARVATION] -- LEG_TRACE_TRACKER_SPEC.md Stage 2's own
			## "impossible to miss even skimming console output" tagged
			## warning. Printed IN ADDITION to the [LEG_TRACE] line above
			## (not instead of it) -- the CSV's tension_deficit column
			## already carries this value every frame for filtering; this
			## is the console-skim-friendly signal, gated by the same
			## _leg_trace_logging flag as every other console line here.
			if tension_deficit < -0.001:
				print("[TENSION_STARVATION] router=%s leg_id=%s frame_index=%d t=%.3fs tension_deficit=%.4f (allocated=%.4f straight_line=%.4f)" % [
					router, leg_id, frame_index, elapsed_time_seconds, tension_deficit, leg_allocated_length, leg_straight_line_distance,
				])
			## [SHALLOW_DEPARTURE_HELD] -- LEG_TRACE_TRACKER_SPEC.md Stage 3's
			## "cable slipping off an edge but engine still holding it"
			## symptom: departure_angle_deg stays under LEG_TRACE_SHALLOW_
			## ANGLE_DEG for 5+ CONSECUTIVE frames while this leg is still
			## held (this whole loop body only runs for legs that exist
			## THIS frame, so "still held" is automatic -- a dropped via-
			## point simply never reaches this code at all). Only tracked
			## for legs with a bound via-point (member_id != "NONE");
			## departure_angle_deg is NaN otherwise and the comparison
			## below is false for NaN either way, so no extra guard needed.
			if departure_angle_deg < LEG_TRACE_SHALLOW_ANGLE_DEG:
				var streak: int = int(_leg_trace_shallow_departure_streaks.get(leg_id, 0)) + 1
				_leg_trace_shallow_departure_streaks[leg_id] = streak
				if streak >= 5:
					print("[SHALLOW_DEPARTURE_HELD] router=%s leg_id=%s frame_index=%d t=%.3fs departure_angle_deg=%.2f consecutive_frames=%d" % [
						router, leg_id, frame_index, elapsed_time_seconds, departure_angle_deg, streak,
					])
			else:
				_leg_trace_shallow_departure_streaks.erase(leg_id)
		if _leg_trace_csv_file != null:
			## LEG_TRACE_TRACKER_SPEC.md Stage 18 -- command_line_args gets
			## real CSV field quoting HERE, and ONLY here (RFC 4180: wrap in
			## double quotes, double any internal double quote) -- not the
			## [LEG_TRACE] console print above, which stays reading the raw,
			## unescaped command_line_args exactly as before. Fixes a real,
			## pre-existing bug (found during Stage 17's own five-pass
			## verification): a comma inside a CLI flag's own value (e.g.
			## --tether-test-offset=10,-2,5) was silently shifting every
			## column after this one -- harmless while command_line_args was
			## the CSV's own last column, actively corrupting Stage 17's own
			## 19 new per-member columns now that it no longer is. The
			## store_line format string's own existing %s specifier for this
			## field needs no change -- only the argument substituted into it
			## does.
			var leg_trace_command_line_args_csv_field: String = "\"%s\"" % command_line_args.replace("\"", "\"\"")
			## Perf-trace tooling (2026-08-12) -- this row's own trailing
			## perf_csv_flush_usec value has to be baked into this
			## store_line call BEFORE the flush() a few lines below
			## happens, so it necessarily reports the PREVIOUS row's
			## flush() duration, not this row's own -- there is no way to
			## time and log a single flush() within the same row it
			## belongs to. Read here (before the call), overwritten after
			## the call below. -1.0 (never a real duration) on the very
			## first logged row.
			var this_row_perf_csv_flush_usec: float = _perf_csv_flush_usec
			_leg_trace_csv_file.store_line("%s,%s,%d,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.6f,%s,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%s,%s,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%d,%s,%s,%s,%s,%s,%.6f,%s,%d,%.6f,%.6f,%s,%.6f,%.6f,%s,%s,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f" % [
				router, leg_id, frame_index, elapsed_time_seconds, current_strength, current_direction_degrees,
				rov_velocity.x, rov_velocity.y, rov_velocity.z, rov_velocity_magnitude,
				member_id, via_point_world.x, via_point_world.y, via_point_world.z, via_point_local.x, via_point_local.y, via_point_local.z,
				boundary_classification, penetration_depth_meters, leg_straight_line_distance, leg_allocated_length, tension_deficit,
				entry_angle_deg, departure_angle_deg, kink_angle_deg, kink_nearest_sample_index, collision_normal_dot, margin_to_threshold,
				physics_dt, solver_iteration_count, max_correction_this_iteration, converged, hit_iteration_cap,
				leg_correction_magnitude, correction_pre_safety_pass_magnitude, correction_safety_pass_magnitude,
				implicit_verlet_velocity.x, implicit_verlet_velocity.y, implicit_verlet_velocity.z, implicit_verlet_velocity_magnitude,
				tunneling_risk_displacement_meters, tunneling_risk_thinnest_dimension_meters, tunneling_risk_ratio,
				segment_residual_error_meters, segment_overstretch_pct,
				via_point_set_signature, insert_remove_reason, is_grace_bridging, grace_remaining_ms,
				contact_multiplicity, cumulative_correction_applied.x, cumulative_correction_applied.y, cumulative_correction_applied.z, cumulative_correction_applied_magnitude,
				position_delta.x, position_delta.y, position_delta.z, position_delta_magnitude,
				estimated_current_acceleration.x, estimated_current_acceleration.y, estimated_current_acceleration.z, estimated_current_acceleration_magnitude,
				kink_angle_delta_deg, kink_angle_oscillation_range_deg, _leg_trace_hud_run_elapsed_seconds,
				_leg_trace_live_clearance_meters, _leg_trace_live_clearance_member_name,
				_leg_trace_live_clearance_meters - tether_tube_radius,
				wide_axis_a_margin, wide_axis_b_margin, margin_difference, chosen_wide_axis, path_along_wide_axis_a, path_along_wide_axis_b,
				rov_position.x, rov_position.y, rov_position.z, rov_heading_deg, rov_pitch_deg, rov_roll_deg,
				tms_commanded_tether_length_meters, tms_payout_state, tms_winch_speed,
				margin_x, margin_y, margin_z,
				leg_allocated_length_delta, total_allocated_length_all_legs, length_conservation_error,
				hud_worst_clearance_meters, hud_worst_clearance_member, hud_worst_clearance_elapsed_seconds,
				kink_angle_deg_pre_substep, kink_angle_deg_post_substep, _reseed_count, _leg_trace_reseed_this_frame, would_be_chosen_wide_axis_with_hysteresis, leg_trace_command_line_args_csv_field,
				",".join(leg_trace_per_member_csv_parts),
				",".join(leg_trace_per_member_segment_csv_parts),
				_leg_trace_live_segment_clearance_meters, _leg_trace_live_segment_clearance_member_name, _leg_trace_live_segment_clearance_segment_index,
				miter_extension_meters, miter_adjusted_clearance_meters, miter_crosses_zero,
				vote_fraction, vote_fraction_delta, wide_axis_selected_side,
				correction_local_dominant_axis, correction_local_dominant_axis_flip,
				RovState.perf_thruster_force_usec, RovState.perf_camera_update_usec, RovState.perf_hud_update_usec, RovState.perf_terrain_collision_usec, _perf_tether_mesh_rebuild_usec, this_row_perf_csv_flush_usec,
				## LEG_TRACE_TRACKER_SPEC.md Stage 25 -- appended at the very END
				## of the row, never interleaved, so no existing column fixed
				## index shifts. The analysis pickles in this session scratch
				## index by POSITION and would corrupt silently, not loudly, if
				## this block were inserted mid-row. CSV-only, matching the perf_*
				## columns above -- deliberately NOT added to the console
				## [LEG_TRACE] line, which is already the dominant term in
				## --leg-trace own log-volume cost.
				rope_metrics["point_count"], rope_metrics["arc"], rope_metrics["chord"], rope_metrics["arc_chord"],
				rope_metrics["sagitta"], rope_metrics["max_angle"], rope_metrics["inflections"], rope_metrics["total_turning"],
			])
			## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
			## _perf_csv_flush_usec's own declaring comment and
			## this_row_perf_csv_flush_usec's own comment above for the
			## one-row lag this necessarily introduces. Also directly
			## times the per-row flush() anti-pattern flagged (READ-ONLY)
			## in the entry two log entries ago, instead of only inferring
			## it from before/after comparisons.
			var _perf_flush_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
			_leg_trace_csv_file.flush()
			if _tether_debug_logging:
				_perf_csv_flush_usec = float(Time.get_ticks_usec() - _perf_flush_t0)


## ISOLATED-BRANCH FEATURE (tether-structure-collision, not yet merged
## to main) -- see tether_structure_collision_enabled's own comment for
## the toggle and the risk this is scoped to guard against.
##
## Additive, ONCE-PER-FRAME final pass, called after the whole
## substep/iteration nest above (NOT once per substep/iteration like
## the reference-curve blend's own lerp) -- this only needs to react to
## the chain's final settled shape for the frame, matching the
## reference curve's own once-per-frame cost reasoning (see that
## local's comment above). Pushes every free point (endpoints 0 and
## ROPE_POINT_COUNT-1 stay pinned to anchor/end, untouched, same as
## every other pass in this file) out of whatever structure geometry
## it's ended up inside, via a single depenetration query per point --
## same positional-correction family as the distance/bend/azimuthal
## passes, not a force or velocity change.
##
## Query excludes the ROV itself and the seabed (see seabed_path's own
## comment) -- scoped deliberately to STRUCTURE geometry only, per the
## proposal this implements. Reuses one PhysicsShapeQueryParameters3D/
## SphereShape3D built in _ready() rather than allocating fresh ones
## per point per frame; only the query's own transform changes here.
##
## Depenetration math: PhysicsDirectSpaceState3D.get_rest_info returns
## the deepest contact as a world-space point on the OTHER collider's
## surface plus a separating normal (points away from that surface,
## toward where the query shape should move) -- placing the query
## sphere's center at contact_point + normal * radius guarantees its
## surface exactly touches that contact point with zero remaining
## overlap, regardless of how deep the original penetration was
## (robust to a single bad frame teleporting a point deep inside
## geometry, not just a small per-frame nudge).
## STRUCTURE_COLLISION_SUB_ITERATIONS -- tuning attempt #1 tried 3
## here (running the whole per-point pass 3x in immediate succession
## before returning). RESULT (see this branch's commit history):
## min_clearance improved only marginally (-0.0564m vs -0.0672m at 1x,
## still net penetrating) while max_kink_angle_deg jumped from ~16deg
## to 41deg with 4 points over the 20deg threshold -- a real new shape
## distortion that wasn't present at 1x, for a small gain. Reverted to
## 1 (this constant now a no-op multiplier, kept rather than removed
## so the next person doesn't have to re-derive why 3 looked tempting
## and re-discover the same regression). Confirms the earlier
## reasoning: repeating this function's OWN loop doesn't touch the
## actual fight, which happens in the reference blend's 16 per-frame
## pulls between one call of this function and the next -- it just
## adds extra per-point query cost for a fraction of a percent of
## improvement, at the cost of a real kink-angle regression.
const STRUCTURE_COLLISION_SUB_ITERATIONS: int = 1

## Tuning attempt #2 (tested after #1 was reverted, not stacked on top
## of it, to keep the comparison clean against the original 1x
## baseline rather than against #1's already-regressed shape): push
## the corrected point PAST the surface by this extra margin, not
## exactly onto it, so it starts each frame's 16 blend-pulls further
## from the boundary and needs a larger pull to re-penetrate before
## this pass catches it again next frame. RESULT: tested at 0.1 --
## min_clearance came back bit-for-bit identical to attempt #1's
## result (-0.0564m either way), while max_kink_angle_deg got WORSE
## (69.5deg/5 points over threshold vs 41deg/4) -- decisive evidence
## the reference blend's fixed-strength pull toward its fixed,
## geometry-blind target dominates the outcome regardless of how far
## out this pass starts each frame, so extra margin only pays a bigger
## single-frame jump for zero additional penetration resistance.
## Reverted to 0.0 (exact-surface, matching the original design) --
## this constant is a no-op at that value, kept for the same reason as
## STRUCTURE_COLLISION_SUB_ITERATIONS above.
const STRUCTURE_COLLISION_MARGIN_METERS: float = 0.0

## Deliberately left as an unconditional, un-eased full correction
## (tether-taut-route-solver, 2026-07-31 shared-snap-pop investigation,
## same task that added easing to _apply_wrap_safety_pass's margined-
## tier case above) -- checked and confirmed this function has NO
## margined-vs-raw distinction to ease across in the first place.
## STRUCTURE_COLLISION_MARGIN_METERS is 0.0 (a no-op left over from an
## already-tested-and-reverted tuning attempt, see its own comment
## above), and the query itself is a real PhysicsDirectSpaceState3D
## get_rest_info() call against the actual collision shape -- it only
## ever returns a result on genuine contact with real geometry, not a
## buffer zone the way _apply_wrap_safety_pass's margined-box tests
## are. There is no "penetrating the margin but not the real surface"
## case here to ease; every correction this function ever applies is
## already the raw-surface hard-safety-net case, so it stays exactly as
## it was: full, immediate, unconditional.
func _apply_structure_collision() -> void:
	if not tether_structure_collision_enabled:
		return

	var space_state: PhysicsDirectSpaceState3D = get_world_3d().direct_space_state

	for _sub_iteration in range(STRUCTURE_COLLISION_SUB_ITERATIONS):
		for j in range(1, ROPE_POINT_COUNT - 1):
			var world_point: Vector3 = global_transform * _rope_points[j]
			_structure_collision_query.transform = Transform3D(Basis.IDENTITY, world_point)
			var rest: Dictionary = space_state.get_rest_info(_structure_collision_query)
			if rest.is_empty():
				continue
			var normal: Vector3 = rest["normal"]
			if normal.length() < 0.0001:
				continue
			var contact_point: Vector3 = rest["point"]
			var corrected_world_point: Vector3 = contact_point + normal * (tether_tube_radius + STRUCTURE_COLLISION_MARGIN_METERS)
			_rope_points[j] = global_transform.affine_inverse() * corrected_world_point


## === Geometry-aware catenary routing (tether-structure-collision
## branch, generalized to full segment-vs-OBB per this branch's own
## design-proposal report, follow-up task; extended to multi-point
## sag-aware routing on tether-hard-pivot-autofix, 2026-07-19) ===
##
## Only the 12 auto-discovered members in _wrap_members are wrap-
## tested (see that var's own comment) -- the other 12 (compact)
## structures Phase 1 gave colliders to are dense, roughly-convex
## single-volume assemblies with no thin member a cable would catch
## on (a line through them is either fully clear or fully blocked,
## never "wraps"); they stay on _apply_structure_collision's general
## push-out pass alone, unchanged by anything below. Flat base/top
## plates on the three covered structures are excluded the same way.
##
## Max via-points a single walk will ever place before giving up and
## returning whatever it's found so far -- a safety net against a
## pathological/degenerate geometry chain (e.g. a cluster of members
## packed edge-to-edge) looping indefinitely, not a limit expected to
## bind in any real scene today (the densest real case this task's own
## regression scenarios exercise is 2 sequential obstacles).
const MAX_VIA_POINT_WALK_LEGS: int = 4
## Point count for the WALK's OWN per-leg crossing-detection curve --
## deliberately much coarser than ROPE_POINT_COUNT (the live chain's
## own resolution): this curve only needs enough samples to reliably
## catch a real sag-into-obstacle crossing along each leg, not to look
## good rendered. Kept separate from ROPE_POINT_COUNT so tuning one
## doesn't silently perturb the other.
##
## BUG FOUND AND FIXED (tether-hard-pivot-autofix, 2026-07-19): a FIXED
## low count here (originally 10) is not resolution-independent -- with
## points spread evenly BY ARC LENGTH, a long curve (this project's
## real spans run from ~5m up to 100m+) puts many meters between
## consecutive samples, and the thinnest real members (a post's
## 0.225m-wide cross-section) can fall entirely between two samples:
## neither the sample points themselves nor the straight CHORD
## connecting them needs to pass anywhere near where the true smooth
## curve actually threads through the post. Confirmed via a live
## headless regression: the default TMS-post continuous-payout scenario
## (previously a clean, continuously-active wrap the whole run) found
## the wrap on frame 0 (near-zero slack, curve ~= a straight line) and
## then LOST it every frame after slack started accumulating, well
## before the sag genuinely cleared the post -- confirmed not a
## no-longer-crosses case (the post's 3m vertical span and the sag
## depth at that point in the run made a genuine miss implausible) by
## the resulting chain immediately swinging into an unrelated, chaotic
## 15m+ lateral deviation / 100+ degree kink pattern, the live
## per-segment correction system fighting a seed/reference curve that
## had silently stopped accounting for the post at all.
##
## Fix: scale sample count with the actual curve length being tested
## (~1 sample per 1.5m of remaining_length) instead of a fixed count,
## clamped to a sane [MIN, MAX] range -- cheap short legs (most real
## frames, see MAX_VIA_POINT_WALK_LEGS' own comment on real scenario
## density) stay near the floor; only a genuinely long remaining span
## pays for the extra samples it actually needs. See
## CROSSING_DETECTION_MARGIN_METERS below for the second, complementary
## half of this fix.
const CROSSING_DETECTION_SAMPLE_COUNT_MIN: int = 14
const CROSSING_DETECTION_SAMPLE_COUNT_MAX: int = 48
const CROSSING_DETECTION_METERS_PER_SAMPLE: float = 1.5
## Belt-and-suspenders companion to the scaled sample count above --
## expands each member's half-extents by this much for the DETECTION
## test only (never for the final exit-point placement in
## _compute_exit_point_3d, which still uses the member's true size plus
## tether_tube_radius) so a true crossing that still falls in the
## residual gap between two samples at the MAX sample count on a very
## long curve still registers. 0.3m is comfortably bigger than half the
## sample spacing at the worst realistic case this project's real spans
## produce at CROSSING_DETECTION_SAMPLE_COUNT_MAX (a 300m max-length
## tether, TETHER_MAX_METERS, at 48 samples is ~6.25m/sample -- 0.3m
## alone wouldn't close a gap that wide on its own, which is exactly
## why this is a companion to the scaled count above, not a
## replacement for it).
const CROSSING_DETECTION_MARGIN_METERS: float = 0.3
##
## PHASE_A_DROP_HYSTERESIS_METERS (tether-taut-route-solver, via-point-
## flicker-fix task) -- root-cause analysis of the new solver's own
## via-point-list flicker (11de55d follow-up) traced it to
## _first_exact_crossing_in_leg sitting right on a coin-flip for certain
## borderline geometries (confirmed via a headless --rope-test-sweep
## repro + temporary per-phase tracing: the SAME member's crossing result
## toggled true/false call-to-call against an UNCHANGED reference_force
## with only a few cm of ROV drift between calls, while the ACTUAL
## physics-simulated rope's own clearance to that member stayed steady
## around 0.22-0.44m the whole time -- the planning curve's own crossing
## test is simply more sensitive to this exact geometry than either tier
## below tolerates on its own).
## FIRST ATTEMPT, FOUND INSUFFICIENT (disclosed rather than silently
## replaced): only adding this margin as a THIRD tier after the margined-
## then-raw fallback both failed measured ZERO improvement in the
## repro (0/756 third-tier attempts ever succeeded, even tested up to
## 0.29m -- flicker count unchanged at 29 events over the same 41s
## window). Re-tracing confirmed the actual coin-flip for this repro's
## geometry sits at the MARGINED tier's own boundary, not only the raw
## one -- there's no single tier that's universally "the marginal one"
## across different geometries. Fixed by stacking this margin on BOTH
## tiers (hysteresis_extra below), not just as a third fallback -- this
## dropped the same repro from 29 flicker events to 0.
## Used ONLY for a member that was ALSO in the PREVIOUS call's final
## via_point_members (_prev_sag_aware_represented_members below) -- a
## member with no prior state still needs a real margined-or-raw-box
## crossing to be inserted at all, same as before this fix (hysteresis_
## extra is exactly 0.0 for it, both tiers literally unchanged). This
## makes DROPPING a member measurably harder than GAINING one, which is
## the asymmetry an anti-flicker hysteresis needs (see VIA_POINT_
## HYSTERESIS_MARGIN_METERS's own comment, above _find_via_points, for
## the same idea applied to DEFAULT's total-polyline-length tie-break --
## this is the equivalent for the new solver's own per-member crossing
## test, not a shared mechanism with that one).
## 0.05m chosen: an order of magnitude smaller than CROSSING_DETECTION_
## MARGIN_METERS (0.3m, the margin used to GAIN a member in the first
## place) and smaller than VIA_POINT_HYSTERESIS_MARGIN_METERS (0.5m), so
## it can only ever mask a coin-flip-scale geometry change, never a real
## route transition -- a genuine member hand-off (the ROV actually moving
## past/away from a post) changes the crossing result by multiple
## centimeters to meters, not fractions of a centimeter, so this margin
## cannot suppress that. Matches tether_tube_radius's own default (0.05m)
## in order of magnitude -- not a coincidence, both exist to absorb "the
## rope has some real physical thickness/slop," just applied to different
## tests. Confirmed empirically sufficient at this value (repro's own
## flicker count: 29 -> 0) without needing to go any larger.
const PHASE_A_DROP_HYSTERESIS_METERS: float = 0.05
##
## PHASE_A_DROP_GRACE_MILLISECONDS (via-point-flicker-settling-
## investigation task) -- see _phase_a_drop_grace_streak's own declaration
## comment for the full root-cause trace this fixes (PHASE_A_DROP_
## HYSTERESIS_METERS above, a pure distance margin, confirmed insufficient
## against genuine per-call ROV displacement during realistic-speed
## transit). A companion, not a replacement -- both stack: a member still
## gets the distance margin's benefit on every individual test, AND (new)
## survives failing that test for up to this many REAL milliseconds
## (Time.get_ticks_msec(), not a call count) before Phase A2 actually lets
## it drop. MEASURED IN TIME, not calls, deliberately -- a first version of
## this fix used a fixed CONSECUTIVE-CALLS count instead, and a live
## headless --rope-test-sweep-oscillate repro (60s, a scripted 3s-per-leg
## oscillation directly through a confirmed graze zone, 40 via-point-set
## transitions measured) showed ZERO reduction with that version: idle
## _process() rate during a geometrically busy window was confirmed (same
## repro family) to run as low as ~8 calls/sec, so even a generous few-call
## threshold amounted to well under a second of real bridging time --
## nowhere near enough to survive a multi-second oscillation, while at a
## quieter, higher frame rate the SAME call count would cover a much
## SHORTER real time, making the call-count version's actual protection
## window swing unpredictably with unrelated CPU load. A real-time
## threshold is immune to that. 1500ms chosen: comfortably longer than the
## confirmed one-call graze this fix was built for (well under 200ms even
## at the observed slow ~8 calls/sec busy rate), while staying well short
## of the multi-second-to-many-second absence a genuine hand-off leaves
## once the ROV has actually moved past a member for good -- same "smaller
## than a real transition, large enough to bridge a coin-flip" design
## intent PHASE_A_DROP_HYSTERESIS_METERS's own comment states for its
## distance margin, just measured in time instead of meters.
const PHASE_A_DROP_GRACE_MILLISECONDS: int = 1500
##
## LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES (tether-taut-route-solver,
## live-clearance-trigger task) -- find_taut_via_points_sag_aware's own
## Phase C debounce: how many CONSECUTIVE _process() calls
## live_clearance_member_name must keep naming the same not-yet-
## represented member, with live_clearance_meters continuously under
## CROSSING_DETECTION_MARGIN_METERS, before Phase C forces a via-point
## for it (see that block's own comment for the full mechanism). _process()
## runs once per rendered frame (not a fixed physics step), so 5 frames is
## on the order of 80ms at a typical 60fps -- long enough that one noisy/
## transient frame (a single-frame live_clearance_meters dip, or the
## member name flickering between two nearby posts for one frame) can't
## trigger an insertion on its own, but negligibly short next to the
## multi-second (up to 19s confirmed) stagnant windows this is meant to
## catch -- the debounce costs at most a fraction of a second of the
## existing gap, not a meaningful fraction of it.
const LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES: int = 5
##
## LIVE_CLEARANCE_TRIGGER_MAX_INSERTIONS_PER_CALL -- see Phase C's own
## comment (find_taut_via_points_sag_aware) for why this is 1, by
## construction, not a while-loop bound like PLATE_VIA_POINT_INSERTION_CAP.
const LIVE_CLEARANCE_TRIGGER_MAX_INSERTIONS_PER_CALL: int = 1
##
## Route-continuity hysteresis (tether-hard-pivot, 2026-07-22) -- see
## _prev_via_point_members/_prev_via_points_local's own comment for the
## fields this drives. Root cause investigation: added a new
## [ROUTE_DEBUG] print logging this function's own chosen via-point
## member sequence every call, then re-ran Snyman's exact reported
## Manifold 60-67m incremental-payout sequence (both the front-left/
## back-left and front-right/back-right offsets) with it live. Confirmed
## directly: the via-point member sequence changes 10 separate times
## across a 30-sample sweep (roughly one change every 3 samples) --
## this function has NO memory of last frame's own result at all before
## this fix (it re-derives the walk from scratch every single call,
## purely from the current anchor/end/reference_force), so two
## consecutive frames with only a tiny geometry change (a few cm of ROV
## drift, or a fraction of a degree of catenary-force change) can land
## on genuinely DIFFERENT via-point counts or different members entirely
## whenever the walk's own deterministic-but-sensitive crossing search
## happens to tip either way. The elevated-kink region (60-67m, kinks
## 23-56deg) and the region showing frequent via-point sequence changes
## overlap heavily, though not every single logged change lines up with
## the exact discrete sample showing the highest kink reading -- some of
## the sharpest kinks are a real, converged, non-flickering artifact of
## a genuinely tight two-post pinch (already confirmed penetration-free
## last task), not every one is a flicker. Both are real; this fix
## targets the flicker specifically, not the separate tight-pinch kink
## geometry (which is a converged equilibrium, not a stability bug).
## Fix: _find_via_points now tests whether the PREVIOUS frame's own
## chosen via-point sequence (_prev_via_points_local) is STILL valid
## against this frame's current anchor/end (every leg re-tested via the
## same _first_crossing_in_segment check the walk itself uses, so
## "valid" here means the exact same standard a fresh walk would apply)
## before accepting a freshly-recomputed sequence that differs from it.
## If the old sequence is still valid AND its own total polyline length
## isn't more than this margin longer than the freshly-recomputed one's,
## the old sequence wins -- the fresh walk's different answer is treated
## as noise around a near-tie, not a genuine improvement worth a visible
## jump for. 0.5m chosen empirically: large enough to comfortably absorb
## the sub-meter length differences observed between competing via-point
## solutions in the confirmed-flickering region above (typically well
## under 0.5m apart in total polyline length), while remaining far
## smaller than any genuine detour-shortening improvement a real,
## deliberate route change should produce (the smallest REAL member
## handoff in the same repro still changes total detour length by
## multiple meters, not centimeters) -- verified this doesn't suppress
## real, necessary transitions via the same repro re-run after the fix
## (see this const's own follow-up verification in this task's report).
const VIA_POINT_HYSTERESIS_MARGIN_METERS: float = 0.5
##
## Returns {"found": bool, "via_points": Array[Vector3]} (each via_point
## in the SAME TMS-local/world-aligned space _simulate_rope's own
## anchor/end params use). Unlike the single-via-point version this
## replaced, TWO things changed:
##
## 1) SAG-AWARE crossing detection -- each leg of the walk tests the
## actual SAGGING reference catenary curve for that leg (via
## CatenarySolver.solve, the same solver the reference-curve blend
## already uses) against every wrap member, not just the straight
## anchor->end line. A straight-line-only test misses the real bug
## this task exists to fix: a ROV sitting still above a table with the
## anchor->ROV straight line clearing the table entirely, while the
## rope's own real gravity sag droops down INTO the table as more
## slack pays out -- the straight line never crosses it, but the curve
## the rope actually takes does.
##
## 2) MULTI-POINT WALK using the EXIT point, not nearest-surface-point
## -- the prior single-via-point attempt placed the via-point at the
## nearest point on the obstacle's own surface, which has no concept
## of travel direction: for a straight-through crossing this can
## resolve to the ENTRY face, so continuing the walk from there
## re-discovers the same obstacle and bounces forever. The slab method
## in _segment_intersects_box already computes t_max (where the
## segment EXITS the box) alongside t_min (where it enters) -- using
## the point at t_max instead (see _compute_exit_point_3d) means each
## new leg starts already past whatever it just crossed, so the walk
## provably makes forward progress leg over leg (each leg's remaining
## budget only shrinks) instead of potentially cycling.
##
## Checked once per frame, same cost tier as the reference-curve solve
## itself (which this now shares call inputs with) -- MAX_VIA_POINT_WALK_LEGS
## catenary solves against a fixed, small, known member list, no
## PhysicsServer round-trip.
func _find_via_points(anchor: Vector3, end: Vector3, total_length: float, reference_force: Vector3) -> Dictionary:
	var anchor_world: Vector3 = global_transform * anchor
	var end_world: Vector3 = global_transform * end
	var delta_world: Vector3 = (end_world - _prev_end_world_for_sweep) if _has_prev_end_for_sweep else Vector3.ZERO
	_prev_end_world_for_sweep = end_world
	_has_prev_end_for_sweep = true

	var via_points: Array[Vector3] = []
	var via_point_members: Array[String] = []
	var remaining_start: Vector3 = anchor

	for _leg_index in range(MAX_VIA_POINT_WALK_LEGS):
		var remaining_straight_dist: float = remaining_start.distance_to(end)
		## BUG FOUND AND FIXED (tether-hard-pivot-autofix, 2026-07-19,
		## two revisions): this leg's detection curve MUST use the exact
		## same length this leg will actually get in the FINAL rendered/
		## corrected curve -- anything else lets detection and the real,
		## live curve disagree about how much this leg sags. Two earlier
		## versions of this line got that wrong in different ways: (1)
		## `total_length - consumed_straight_dist` handed almost the
		## ENTIRE original slack budget to any later leg that happened to
		## follow short earlier legs (the common case -- a via-point sits
		## right at an obstacle's surface), producing wild, unrealistic
		## sag for a short remaining span; (2) a fixed proportional split
		## against the single ORIGINAL anchor->end distance fixed that,
		## but is still a DIFFERENT formula than what
		## _compute_piecewise_split_multi actually uses to build the real
		## curve once every via-point is known -- confirmed via a live
		## headless run that this mismatch alone (detection curve clean,
		## FINAL curve still sagging back into the very member the walk
		## had just "cleared") produced a sustained ~0.045m penetration
		## for over a full second once real slack grew large, not a
		## one-frame transient: the live per-segment correction system
		## and the reference-curve BLEND (REFERENCE_BLEND_STRENGTH) were
		## fighting each other every frame, one pushing the point out,
		## the SOFT blend pulling it back toward a reference curve that
		## was itself still slightly penetrating, settling into a stable
		## near-boundary equilibrium instead of clearing. Fixed by
		## calling _compute_piecewise_split_multi -- the SAME function
		## that will build the real curve -- on the walk's own
		## current best-guess polyline (anchor, every via-point found so
		## far, then end) and reading off its LAST leg's own length,
		## guaranteeing detection and the eventual real curve can never
		## disagree about how much slack this leg gets.
		var trial_polyline: Array[Vector3] = [anchor]
		trial_polyline.append_array(via_points)
		trial_polyline.append(end)
		## _cluster_floored (not the plain unweighted split) -- see this
		## file's own _compute_piecewise_split_multi_cluster_floored header
		## comment (stationary-payout-kink task) for why: keeps this trial
		## sizing consistent with the real reference curve below, which
		## uses the same cluster-floored split for exactly this reason
		## (this function's own comment two lines up already requires
		## detection and the real curve to never disagree about leg
		## length).
		var trial_split: Dictionary = _compute_piecewise_split_multi_cluster_floored(trial_polyline, via_point_members, total_length)
		var trial_leg_lengths: Array = trial_split["leg_lengths"]
		var remaining_length: float = maxf(trial_leg_lengths[trial_leg_lengths.size() - 1], remaining_straight_dist)
		## See CROSSING_DETECTION_SAMPLE_COUNT_MIN's own comment for why
		## this scales with remaining_length rather than using a fixed
		## count.
		var sample_count: int = clampi(int(remaining_length / CROSSING_DETECTION_METERS_PER_SAMPLE) + 2, CROSSING_DETECTION_SAMPLE_COUNT_MIN, CROSSING_DETECTION_SAMPLE_COUNT_MAX)
		var detection_curve: PackedVector3Array = CatenarySolver.solve(remaining_start, end, remaining_length, reference_force, sample_count)

		## Straight-line check FIRST, curve check only if that comes up
		## clear -- BUG FOUND AND FIXED (tether-hard-pivot-autofix,
		## 2026-07-19, same investigation as CROSSING_DETECTION_SAMPLE_COUNT_MIN's
		## own comment): testing ONLY the sagging curve regressed the
		## wrap-aware-reseed TMS-post scenario (a live headless
		## regression this task's own Phase 5 acceptance criteria
		## requires stay passing) -- that scenario deliberately aims the
		## frozen ROV so the anchor->end line sits DEAD ON the post
		## regardless of slack, and previously stayed wrapped
		## continuously (reseed_count climbing past 1600 over 18s,
		## confirmed in AUTOFIX_LOG.md's Phase 1 section) because the
		## OLD single-via-point version tested only that fixed straight
		## line, which never stops crossing the post no matter how much
		## slack accumulates. Testing only the REAL sag curve instead
		## lost this: once enough slack piled up, the actual catenary
		## genuinely sags away from the post's tiny 0.225m cross-section
		## (confirmed via a live headless run: detour_length went from
		## "found" on frame 0 straight to "not found" by well under a
		## second in), and the resulting found/not-found FLICKER (the
		## curve crosses again briefly as more samples happen to land
		## near it, then doesn't) fed directly into the wrap-aware
		## reseed/reference-curve-blend logic further up the caller,
		## which is what actually produced the observed 100+ degree
		## kinks and 15m+ lateral swings -- not a missed-penetration
		## bug (min_clearance_seen never went negative even mid-flicker,
		## the live per-segment correction system's own separate,
		## exact test still caught everything), a SEED/REFERENCE-CURVE
		## quality regression from an unstable detection signal. Keeping
		## the straight-line check as the FIRST, authoritative test
		## restores that scenario's exact old behavior (a fixed line
		## either crosses or it doesn't, no slack-dependent flicker
		## possible) while the curve check below still independently
		## catches the sag-into-obstacle case a straight-line-only test
		## would miss entirely (this task's own actual target bug,
		## confirmed via a separate live headless run: ROV frozen well
		## above the Manifold table, straight line clear throughout,
		## wrap engages only once real sag develops, holds cleanly, zero
		## penetration for the rest of a 25s continuous-payout run).
		var hit_via_point: Vector3 = Vector3.ZERO
		var hit_found: bool = false
		var hit_member_name: String = ""
		var straight_result: Dictionary = _first_crossing_in_segment(global_transform * remaining_start, global_transform * end, delta_world)
		if straight_result["hit_found"]:
			hit_via_point = straight_result["via_point"]
			hit_found = true
			hit_member_name = straight_result["member_name"]
		else:
			## First crossing along the curve, in TRAVEL order (segment 0
			## first) -- not the first member in _wrap_members' own
			## declaration order -- so a multi-obstacle leg (e.g. a
			## table's top plate then something behind it) always
			## resolves the NEARER obstacle first, matching what a rope
			## actually encounters first as it sags from remaining_start
			## toward end.
			for seg_i in range(detection_curve.size() - 1):
				var curve_result: Dictionary = _first_crossing_in_segment(global_transform * detection_curve[seg_i], global_transform * detection_curve[seg_i + 1], delta_world)
				if curve_result["hit_found"]:
					hit_via_point = curve_result["via_point"]
					hit_found = true
					hit_member_name = curve_result["member_name"]
					break

		if not hit_found:
			break
		## TRIED AND REVERTED (tether-taut-route-solver, stationary-
		## payout-kink task): collapsing consecutive same-member via-
		## points down to just the latest one (rather than appending each
		## refinement step _find_via_points' own walk produces -- already
		## disclosed behavior, see _first_exact_crossing_in_leg's own
		## comment: "unlike default's own _find_via_points, whose leg-by-
		## leg walk incidentally re-discovers and re-inserts the same
		## member up to 4 times"). Confirmed via a live headless repro
		## (stationary ROV, current=0, tether length swept 55m->58m
		## against ManifoldStructure's TopFrameCollision) that this
		## reduced the route's own detour_length and via-point count as
		## intended, but did NOT reliably reduce max_kink_angle_deg across
		## the sweep -- and made it measurably WORSE at some lengths
		## (e.g. 55.6m: 15.8deg baseline/cluster-floored-only -> 26.3deg
		## with this change), a real, confirmed regression at those
		## points, not noise. Root cause traced further (via --tether-
		## debug on the live _apply_segment_wrap_correction pass, not just
		## the reference curve): the actual kink comes from adjacent
		## LIVE rope segments settling on DIFFERENT escape axes against
		## the SAME plate ([EASED_PASS_DEBUG] showed seg=20 persistently
		## correcting along Z while adjacent seg=21 persistently corrected
		## along X, both stable, neither converging toward the other) --
		## a per-point/per-segment "nearest edge" plate-escape choice
		## (_closest_point_on_box_boundary_3d's own margin-based branch)
		## that can legitimately differ between two points straddling a
		## plate's CORNER region, independent of via-point count entirely
		## -- confirmed still present with only ONE via-point via this
		## same repro. Reverted rather than kept as a partial, net-mixed
		## change; see this file's own report for why the real fix
		## belongs in that per-point escape-axis choice (a single,
		## consistent escape-edge decision for the whole crossing, not
		## independently per point), left as documented follow-up rather
		## than attempted here without full regression re-validation.
		via_points.append(hit_via_point)
		via_point_members.append(hit_member_name)
		remaining_start = hit_via_point

	## Route-continuity hysteresis (tether-hard-pivot, 2026-07-22) -- see
	## VIA_POINT_HYSTERESIS_MARGIN_METERS' own comment for the full
	## root-cause story, INCLUDING the straight-line-vs-curve bug found
	## and fixed in a second pass at this same investigation (stationary-
	## payout live-play report, same day): prefer the previous frame's
	## own chosen via-point sequence over this frame's freshly-walked one
	## whenever the old one is STILL a valid (non-crossing) path against
	## the CURRENT anchor/end/total_length and isn't meaningfully longer
	## than the new one. "Still valid" is checked against the SAME
	## SAGGING CATENARY CURVE _compute_piecewise_split_multi/
	## _solve_piecewise_catenary_multi would actually build for these via-
	## points right now (see _polyline_curve_clear below) -- an earlier
	## version of this check tested plain STRAIGHT LINES between via-
	## points instead, which is a real, confirmed mismatch: a via-point
	## is normally discovered via a SAGGING curve segment's own crossing
	## (see this whole function's own "SAG-AWARE crossing detection"
	## comment above), so the straight chord from the anchor (or a prior
	## via-point) to it can clip back through the very box it was placed
	## to clear, even though the real sagging curve through it never
	## does. Confirmed via a live stationary-payout repro (ROV frozen,
	## only tether_length_meters growing continuously, Snyman's own real
	## reported setup): the straight-line check reported the previous
	## frame's own via-points as "no longer valid" on EVERY SINGLE call
	## once real sag existed, so hysteresis could never actually engage
	## for this scenario at all -- confirmed via a temporary [POLYLINE_
	## LEG_DEBUG_TEMP] print showing the straight anchor-to-via-point
	## chord itself re-crossing the SAME member the via-point was placed
	## to exit. Self-correcting, same as before: once an obstacle is
	## genuinely cleared, routing via stale via-points as an unnecessary
	## detour costs real, multi-meter length against the new straight/
	## shorter path, comfortably beyond the small hysteresis margin, so
	## the fresh (shorter) result still wins whenever the old route is
	## genuinely no longer needed -- this only suppresses near-ties
	## between two competing valid routes, not real, necessary
	## transitions.
	var chosen_via_points: Array[Vector3] = via_points
	var chosen_via_point_members: Array[String] = via_point_members
	if _prev_via_points_local.size() > 0:
		var prev_polyline: Array[Vector3] = [anchor]
		prev_polyline.append_array(_prev_via_points_local)
		prev_polyline.append(end)
		if _polyline_curve_clear(prev_polyline, total_length, reference_force, delta_world):
			var new_polyline: Array[Vector3] = [anchor]
			new_polyline.append_array(via_points)
			new_polyline.append(end)
			var prev_length: float = _polyline_length(prev_polyline)
			var new_length: float = _polyline_length(new_polyline)
			if prev_length <= new_length + VIA_POINT_HYSTERESIS_MARGIN_METERS:
				chosen_via_points = _prev_via_points_local
				chosen_via_point_members = _prev_via_point_members

	## Logs this frame's DECIDED via-point member sequence (after
	## hysteresis, not the fresh walk's own raw pre-hysteresis result)
	## and flags any change from the previous frame's decided sequence --
	## silent unless --tether-debug, matching every other XXX_DEBUG print
	## in this file.
	if _tether_debug_logging:
		var sequence_changed: bool = chosen_via_point_members != _prev_via_point_members
		print("[ROUTE_DEBUG] via_members=%s changed=%s" % [chosen_via_point_members, sequence_changed])
	_prev_via_point_members = chosen_via_point_members
	_prev_via_points_local = chosen_via_points

	return {"found": chosen_via_points.size() > 0, "via_points": chosen_via_points, "via_point_members": chosen_via_point_members}


## ============================================================
## LAYER 1 TAUT-PATH SOLVER (tether-taut-route-solver, stage 1)
## ============================================================
## STANDALONE -- callable independently of _find_via_points above, which
## stays completely untouched and still drives every live consumer this
## stage (the reference-curve blend target, the wrap-aware reseed shape,
## RovState.wrap_detour_length_meters). Nothing below is called from
## _simulate_rope or anywhere else in the live per-frame path; the only
## caller this stage is DebugRopeTest's own --rope-test-taut-solver-
## compare, which logs a comparison and does not feed this function's
## result back into the simulation. See this branch's own stage-0 design
## report for the full motivation (why _find_via_points' sampled-curve
## walk + bolted-on VIA_POINT_HYSTERESIS_MARGIN_METERS patch don't
## implement a real "funnel reopening/collapsing" event, and why that
## matters for regime-B-style degraded geometry).
##
## This is a first concrete implementation of that report's Layer 1
## sketch: an EXACT, sag-free, straight-line taut-path solver over the
## SAME _wrap_members set _find_via_points already uses, built from an
## insert-to-closure phase followed by a remove-to-fixed-point phase,
## using the SAME exact _segment_intersects_box predicate (via
## _first_crossing_in_segment/_compute_exit_point_3d, reused UNCHANGED)
## every time -- never a sampled curve, so there is nothing here for a
## detection-resolution bug (the kind CROSSING_DETECTION_SAMPLE_COUNT_MIN
## exists to paper over) to hide in.
##
## SCOPE DELIBERATELY NARROWED FROM THE DESIGN REPORT'S SKETCH -- flagged
## here rather than silently downgraded:
##
## 1. CANDIDATE PLACEMENT: the design report imagined enumerating several
##    candidate corners/edges per box and picking the shortest. This
##    implementation instead reuses the EXISTING single-candidate rule
##    (_compute_exit_point_3d -- exit-point/t_max, with its own
##    is_plate_like edge-routing special case) for every INSERTION. The
##    genuinely new piece is the REMOVAL phase plus a provable
##    termination argument for both phases together -- not a richer
##    candidate search. Reusing the trusted existing insertion primitive
##    was a deliberate choice to isolate what's actually new (removal +
##    termination) from a second, independent source of geometric risk.
##    If the 5-scenario/regime comparison this stage's own report runs
##    shows the single-candidate INSERTION rule itself (not just the
##    lack of removal) is inadequate, richer candidate search is the
##    next thing to build here -- not assumed unnecessary.
##
## 2. ITERATION STRUCTURE: the design report imagined one general
##    interleaved insert/remove loop (inserting a corner could in
##    principle un-block a shortcut elsewhere, needing another insert
##    pass after a removal). Implemented instead as two STRICT PHASES,
##    each run once: insert-to-closure (Phase 1 below, structurally
##    identical to _find_via_points' own core loop, straight-line only,
##    no sag), then remove-to-fixed-point (Phase 2). Phase 2 only ever
##    ACCEPTS a removal after re-testing the single new MERGED chord
##    against EVERY _wrap_members entry (not just the box the removed
##    via-point was originally placed for) -- which guarantees the
##    polyline coming out of Phase 2 is still fully clear against every
##    member, so Phase 1 provably never needs to run again afterward.
##    This is a real, deliberate restriction, not a proven-equivalent
##    simplification: a genuinely adversarial packed-obstacle cluster
##    could in principle need more than one insert/remove round to reach
##    the true shortest taut path. None of the 5 real regression
##    scenarios on this project need more than 2 sequential obstacles
##    (see MAX_VIA_POINT_WALK_LEGS' own comment on real scene density),
##    so this restriction isn't expected to bind today -- flagged as a
##    known scope limit for later, not assumed away.
##
## 3. FACE/PLATE BROADSIDE-WRAP GEODESICS: explicitly NOT attempted, per
##    task instruction. is_plate_like members get exactly today's
##    existing exit-point/edge-routing placement (_compute_exit_point_3d,
##    byte-for-byte unchanged) when INSERTED. They ARE still eligible
##    for REMOVAL in Phase 2 below -- removal is a plain exact segment-
##    vs-box test on the merged chord ("is this detour still needed"),
##    which is well-defined regardless of member shape and doesn't
##    depend on face-geodesic placement quality at all.
##
## TERMINATION PROOF -- both phases provably finite, no epsilon-gated or
## asymptotic argument needed for either:
##
## - PHASE 1 is bounded by MAX_VIA_POINT_WALK_LEGS, the SAME const and
##   SAME forward-progress argument _find_via_points already relies on
##   (each inserted via-point sits at the segment's EXIT point -- t_max,
##   strictly past whatever it just crossed -- not re-derived here, just
##   reused unchanged via _compute_exit_point_3d). If the loop exhausts
##   its leg budget without the final leg coming up clear,
##   phase1_converged is left false and this function returns the best-
##   known (partial, still possibly penetrating) via-point prefix found
##   so far -- exactly the "hard cap with detection of non-convergence,
##   returning best-known and flagging it" fallback this stage's own
##   task asked for as the honest alternative to an unproven loop.
##
## - PHASE 2 is bounded by the CURRENT via-point count, an exact integer
##   bound, not a real-valued or probabilistic one: every ACCEPTED
##   removal decreases that count by exactly 1 (removals are applied one
##   at a time, never batched), and a removal is only ever accepted when
##   it strictly shortens the polyline by more than REMOVE_EPSILON_METERS
##   (triangle inequality guarantees the direct chord between two points
##   is always <= the two-leg detour through a third point not exactly
##   on that chord -- equality only in the degenerate exactly-collinear
##   case, which this epsilon excludes from counting as a "removal" at
##   all, rather than looping on a zero-gain no-op). Since via-point
##   count is a non-negative integer that strictly decreases every
##   accepted removal, Phase 2 terminates in at most (via-point count
##   after Phase 1) iterations -- always <= MAX_VIA_POINT_WALK_LEGS. This
##   is a materially easier proof than the design report's original
##   sketch anticipated needing (which imagined a general length-based
##   invariant across an interleaved loop); restricting to two strict
##   phases (point 2 above) is what makes an exact integer-count bound
##   possible instead of an epsilon/analytic one.
##
## _visited_removal_signatures below is a DEFENSIVE assertion only, not
## load-bearing for the proof above: given the strict per-iteration
## count decrease, no two Phase 2 iterations can ever share a via-point
## count, so no two iterations can ever produce the same member-sequence
## signature either -- oscillation_detected should be provably
## unreachable. Kept anyway as defense-in-depth against an implementation
## bug in this loop, exactly as the task asked for ("don't silently trust
## an unproven loop") -- see this stage's own report for confirmation it
## never actually triggered across the validation battery.
const TAUT_SOLVER_MAX_REMOVE_ITERATIONS: int = MAX_VIA_POINT_WALK_LEGS
const TAUT_SOLVER_REMOVE_EPSILON_METERS: float = 0.000001

func find_taut_via_points(anchor: Vector3, end: Vector3) -> Dictionary:
	## ---- Phase 1: insert-to-closure (straight-line only, no sag) ----
	var via_points: Array[Vector3] = []
	var via_point_members: Array[String] = []
	var remaining_start: Vector3 = anchor
	var insert_iterations: int = 0
	var phase1_converged: bool = false

	for _leg_index in range(MAX_VIA_POINT_WALK_LEGS):
		insert_iterations += 1
		var straight_result: Dictionary = _first_crossing_in_segment(global_transform * remaining_start, global_transform * end, Vector3.ZERO)
		if not straight_result["hit_found"]:
			phase1_converged = true
			break
		via_points.append(straight_result["via_point"])
		via_point_members.append(straight_result["member_name"])
		remaining_start = straight_result["via_point"]

	## ---- Phase 2: remove-to-fixed-point ----
	var remove_iterations: int = 0
	var visited_removal_signatures: Dictionary = {}
	var oscillation_detected: bool = false

	while remove_iterations < TAUT_SOLVER_MAX_REMOVE_ITERATIONS and via_points.size() > 0:
		var full_polyline: Array[Vector3] = [anchor]
		full_polyline.append_array(via_points)
		full_polyline.append(end)

		var best_remove_index: int = -1
		var best_delta: float = 0.0
		for i in range(via_points.size()):
			var prev_point: Vector3 = full_polyline[i]
			var mid_point: Vector3 = full_polyline[i + 1]
			var next_point: Vector3 = full_polyline[i + 2]
			var merged_clear: bool = not _first_crossing_in_segment(global_transform * prev_point, global_transform * next_point, Vector3.ZERO)["hit_found"]
			if not merged_clear:
				continue
			var delta: float = prev_point.distance_to(next_point) - (prev_point.distance_to(mid_point) + mid_point.distance_to(next_point))
			if delta < best_delta - TAUT_SOLVER_REMOVE_EPSILON_METERS:
				best_delta = delta
				best_remove_index = i

		if best_remove_index < 0:
			break  ## converged -- no via-point can be removed without either re-penetrating something or only trading a degenerate, non-strict-improving no-op

		remove_iterations += 1
		via_points.remove_at(best_remove_index)
		via_point_members.remove_at(best_remove_index)

		var signature: String = ",".join(via_point_members)
		if visited_removal_signatures.has(signature):
			oscillation_detected = true
			break
		visited_removal_signatures[signature] = true

	return {
		"found": via_points.size() > 0,
		"via_points": via_points,
		"via_point_members": via_point_members,
		"insert_iterations": insert_iterations,
		"remove_iterations": remove_iterations,
		"converged": phase1_converged,
		"oscillation_detected": oscillation_detected,
	}


## ============================================================
## LAYER 1 <-> LAYER 2 BOUNDED INTERLEAVE (tether-taut-route-solver,
## Direction 1 from this branch's own stage-1 follow-up report)
## ============================================================
## STANDALONE -- same status as find_taut_via_points above: not called
## from _simulate_rope or any live consumer this stage. Only caller is
## DebugRopeTest's own --rope-test-taut-solver-compare, which logs a
## comparison and does not feed the result back into the simulation.
##
## Closes the gap find_taut_via_points (the SAG-FREE solver above) was
## found to have in scenarios 4/5 of this branch's own stage-1 report: a
## straight-line-only route decision cannot detect the "sag-into-
## obstacle" case, where the straight anchor->end line clears an
## obstacle entirely but the real, SAGGING catenary droops into it once
## enough slack exists -- exactly the original bug _find_via_points' own
## sag-aware curve check (far above) was built to catch, which the
## sag-free rebuild above had dropped.
##
## STRUCTURE (bounded interleave, per the stage-1 follow-up report's own
## Direction-1 design):
##
## PHASE A -- insertion-with-sag, bounded by _wrap_members.size() (N):
## build the candidate polyline (anchor, current via-points, end), solve
## Layer 2's EXISTING sag through it (_compute_piecewise_split_multi /
## the same machinery the live reference curve and wrap-aware reseed
## already use), then scan EACH LEG's own dense catenary sub-curve (via
## CatenarySolver.solve, the SAME per-leg sampling convention
## _find_via_points' own sag-aware check already uses --
## CROSSING_DETECTION_SAMPLE_COUNT_MIN/MAX/METERS_PER_SAMPLE, reused
## unchanged) for a penetration against any member NOT YET represented
## in the via-point list. Deliberately excludes ALREADY-represented
## members from re-triggering an insertion here -- a curve segment
## re-grazing a member that already has a via-point is the SEPARATE,
## already-disclosed "reference curve between via-points isn't checked
## against the SAME obstacle" gap (see _simulate_rope's own
## REFERENCE_BLEND_STRENGTH comment) -- out of scope for this function,
## and including it would break the clean "at most N insertions" bound
## below (the same member could otherwise be re-inserted arbitrarily many
## times as sag shifts a hair back and forth across its own boundary).
##
## Bound: each accepted insertion represents a member that had NO
## via-point before and gets exactly one now -- represented_members
## strictly grows by 1 and can never exceed _wrap_members.size() (an
## exact integer count enforced by the loop itself -- `for _round in
## range(_wrap_members.size())` -- not just a comment's promise).
##
## PHASE B -- removal-to-fixed-point, run once after Phase A converges,
## bounded by via_points.size() (<= N): same ACCEPTANCE-BY-SELECTION
## structure as find_taut_via_points' own Phase 2 above (pick whichever
## removal shortens the STRAIGHT polyline the most, among all that
## qualify) -- but the QUALIFICATION test is now _polyline_curve_clear
## (below, already used by the route-continuity hysteresis for exactly
## this "is the real sagging shape still clear" question) instead of a
## single straight merged chord. Bounded exactly as find_taut_via_points'
## own Phase 2: via-point count strictly decreases by 1 per accepted
## removal, so this terminates in at most via_points.size() (<= N)
## iterations.
##
## TOTAL BOUND: at most 2N rounds (N insertion + N removal), an exact
## integer argument carried over unchanged from find_taut_via_points' own
## proof -- not a new kind of unproven loop. See this branch's own
## stage-1 follow-up report for the honest caveat this does NOT resolve:
## Phase A's own per-leg detection is still the EXISTING SAMPLED curve
## check (CatenarySolver.solve at a finite sample count), not the
## bisection-based exact test that same report separately staged as
## follow-up work -- this function is explicitly the "reuse existing
## sampled detection" half of that report's own staged recommendation,
## not the full combined design.
func find_taut_via_points_sag_aware(anchor: Vector3, end: Vector3, total_length: float, reference_force: Vector3) -> Dictionary:
	var via_points: Array[Vector3] = []
	var via_point_members: Array[String] = []
	var represented_members: Dictionary = {}

	## ---- Phase A: insertion-with-sag ----
	var insert_rounds: int = 0
	var insert_converged: bool = false
	for _round in range(_wrap_members.size()):
		insert_rounds += 1
		var polyline: Array[Vector3] = [anchor]
		polyline.append_array(via_points)
		polyline.append(end)
		var split: Dictionary = _compute_piecewise_split_multi(polyline, total_length)
		var leg_lengths: Array = split["leg_lengths"]

		var found_new: bool = false
		for leg_i in range(polyline.size() - 1):
			var leg_start: Vector3 = polyline[leg_i]
			var leg_end: Vector3 = polyline[leg_i + 1]

			## STRAIGHT-LINE CHECK FIRST, curve check only if that comes up
			## clear -- REGRESSION FOUND AND FIXED during this task's own
			## validation (scenario 1, TMS post default): an earlier
			## version of this loop tested ONLY the sagging leg_curve
			## below, which re-triggered the EXACT regression
			## _find_via_points' own "Straight-line check FIRST" comment
			## already documents and fixed once (see that comment, far
			## above, for the full story) -- confirmed via
			## --rope-test-taut-solver-compare directly: with the curve-
			## only version, this scenario's own dead-straight-through-the-
			## post geometry started reporting empty (new=[]) against
			## live's correctly-found via-point within the first second,
			## because the sagging catenary curve, sampled, can slip
			## around the post's thin (0.225m) cross-section even though
			## the straight line runs dead through its center. Restoring
			## the straight-line-first check (identical in spirit to
			## _find_via_points' own) fixed it -- re-verified clean after.
			var straight_result: Dictionary = _first_crossing_in_segment(global_transform * leg_start, global_transform * leg_end, Vector3.ZERO)
			if straight_result["hit_found"] and not represented_members.has(straight_result["member_name"]):
				via_points.insert(leg_i, straight_result["via_point"])
				via_point_members.insert(leg_i, straight_result["member_name"])
				represented_members[straight_result["member_name"]] = true
				found_new = true
				break
			if straight_result["hit_found"]:
				## Hit, but against an ALREADY-represented member -- out
				## of scope for this round (see this function's own header
				## comment) -- don't ALSO run the curve check for this leg
				## (it would just re-find the same already-known member),
				## move on to the next leg.
				continue

			## maxf against the straight distance -- same safety net
			## _find_via_points' own sag-aware check uses (see that
			## function's own "BUG FOUND AND FIXED" comment on
			## remaining_length) against a degenerate leg-length/straight-
			## distance mismatch.
			var leg_length: float = maxf(float(leg_lengths[leg_i]), leg_start.distance_to(leg_end))
			## EXACT curve check (tether-taut-route-solver, exact-
			## intersection task) -- replaces the old CatenarySolver.solve()
			## + per-sample _first_crossing_in_segment loop that used to sit
			## here (see _first_exact_crossing_in_leg's own header comment
			## for the full rationale/algorithm and the one deliberate,
			## flagged behavioral difference from the old sampled version).
			var exact_result: Dictionary = _first_exact_crossing_in_leg(leg_start, leg_end, leg_length, reference_force, represented_members, _prev_sag_aware_represented_members)
			if exact_result["hit_found"]:
				## PLATE-MULTI-VIA-POINT (tether-taut-route-solver,
				## plate-multi-via-point task) -- exact_result["via_points"]
				## is now potentially MORE than one point for the SAME
				## member (see _first_exact_crossing_in_leg's own header
				## comment and _bounded_plate_via_point_insertion): for
				## posts/edges this is still always exactly one point,
				## unchanged from before. Inserted in order at leg_i,
				## leg_i+1, ... so they land between leg_start and
				## leg_end in the same travel order
				## _bounded_plate_via_point_insertion itself produced.
				var new_via_points: Array = exact_result["via_points"]
				for i in range(new_via_points.size()):
					via_points.insert(leg_i + i, new_via_points[i])
					via_point_members.insert(leg_i + i, exact_result["member_name"])
				represented_members[exact_result["member_name"]] = true
				found_new = true
				break

		if not found_new:
			insert_converged = true
			break

	if _flicker_trace_logging:
		print("[FLICKER_TRACE] PhaseA_end members=%s" % [via_point_members])

	## ---- Phase A2: drop-grace (real-time hysteresis on TOP of Phase A's
	## own distance-based PHASE_A_DROP_HYSTERESIS_METERS) -- see
	## PHASE_A_DROP_GRACE_MILLISECONDS' own comment for the confirmed root
	## cause this fixes (a live headless --rope-test-sweep-fixed-length
	## repro at a realistic transit speed showed the distance margin alone
	## is too small to survive genuine per-call ROV displacement, letting a
	## member Phase A's walk grazed for a single call get silently dropped
	## the very next one). Runs once per call, AFTER Phase A's own
	## insertion loop (never fights that loop's own represented_members-
	## guards-against-re-testing invariant -- this only considers members
	## Phase A's fresh walk did NOT re-find) and BEFORE Phase B, so Phase
	## B's own, already-proven _polyline_curve_clear criterion (a fuller
	## test against the real sagging piecewise curve, not just one
	## idealized leg) still gets the final say on whether a grace-bridged
	## via-point is genuinely still needed -- this block does not force a
	## via-point to stick around regardless of geometry, it only stops
	## Phase A's OWN single-leg test from being treated as the final word
	## after just one marginal call.
	var phase_a2_now_msec: int = Time.get_ticks_msec()
	for prev_member_name in _prev_sag_aware_represented_members:
		if represented_members.has(prev_member_name):
			## Phase A found it again on its own this round -- fully
			## recovered, no grace owed.
			_phase_a_drop_grace_streak.erase(prev_member_name)
			continue
		var grace_start_msec: int = int(_phase_a_drop_grace_streak.get(prev_member_name, -1))
		if grace_start_msec < 0:
			grace_start_msec = phase_a2_now_msec
		if phase_a2_now_msec - grace_start_msec > PHASE_A_DROP_GRACE_MILLISECONDS:
			## Grace window exhausted -- a genuine, long-sustained hand-off,
			## not a graze. Let it drop for real.
			_phase_a_drop_grace_streak.erase(prev_member_name)
			continue
		_phase_a_drop_grace_streak[prev_member_name] = grace_start_msec
		## Same placement fallback Phase C below already uses for exactly
		## this "member known but this round's own crossing walk didn't
		## (re-)place it" situation -- no new placement method invented.
		var grace_result: Dictionary = _try_live_clearance_triggered_insertion(anchor, via_points, end, total_length, reference_force, prev_member_name)
		if grace_result["inserted"]:
			via_points.insert(grace_result["leg_i"], grace_result["via_point"])
			via_point_members.insert(grace_result["leg_i"], prev_member_name)
			represented_members[prev_member_name] = true

	if _flicker_trace_logging:
		print("[FLICKER_TRACE] PhaseA2_end members=%s" % [via_point_members])

	## ---- Phase B: removal-to-fixed-point (once, sag-aware acceptance) ----
	var remove_rounds: int = 0
	var visited_removal_signatures: Dictionary = {}
	var oscillation_detected: bool = false

	while via_points.size() > 0:
		var full_polyline: Array[Vector3] = [anchor]
		full_polyline.append_array(via_points)
		full_polyline.append(end)

		var best_remove_index: int = -1
		var best_delta: float = 0.0
		for i in range(via_points.size()):
			var prev_point: Vector3 = full_polyline[i]
			var mid_point: Vector3 = full_polyline[i + 1]
			var next_point: Vector3 = full_polyline[i + 2]
			var candidate_polyline: Array[Vector3] = full_polyline.duplicate()
			candidate_polyline.remove_at(i + 1)
			if not _polyline_curve_clear(candidate_polyline, total_length, reference_force, Vector3.ZERO):
				continue
			var delta: float = prev_point.distance_to(next_point) - (prev_point.distance_to(mid_point) + mid_point.distance_to(next_point))
			if delta < best_delta - TAUT_SOLVER_REMOVE_EPSILON_METERS:
				best_delta = delta
				best_remove_index = i

		if best_remove_index < 0:
			break

		remove_rounds += 1
		via_points.remove_at(best_remove_index)
		via_point_members.remove_at(best_remove_index)

		var signature: String = ",".join(via_point_members)
		if visited_removal_signatures.has(signature):
			oscillation_detected = true
			break
		visited_removal_signatures[signature] = true

	if _flicker_trace_logging:
		print("[FLICKER_TRACE] PhaseB_end members=%s live_clearance_member=%s live_clearance_meters=%.4f streak_member=%s streak_count=%d" % [via_point_members, live_clearance_member_name, live_clearance_meters, _live_clearance_trigger_streak_member, _live_clearance_trigger_streak_count])

	## ---- Phase C: live-clearance-driven trigger (tether-taut-route-
	## solver, live-clearance-trigger task) -- NEW-SOLVER-ONLY (this whole
	## block lives inside find_taut_via_points_sag_aware and touches only
	## via_points/via_point_members, both local to THIS call --
	## _find_via_points, default's own routing function, neither calls nor
	## is called by anything in this block; confirmed by grep, see this
	## task's own commit message).
	##
	## WHY: Phase A above tests an IDEALIZED, quasi-static reference
	## catenary (leg_crosses_box_exact against reference_force) -- this
	## branch's own live-flight-log analysis confirmed that curve can sit
	## outside CROSSING_DETECTION_MARGIN_METERS of a member's real surface
	## while the ACTUAL, physics-simulated, already-rendered rope
	## (live_clearance_meters/live_clearance_member_name, computed by
	## _update_live_clearance against the real _rope_points with NO
	## margin at all) sits well inside that margin -- for as long as 19
	## continuous seconds in the confirmed repro (PostBackLeftCollision,
	## manual_flight_log_20260728_210439.txt, t=502.6-521.6s), with Phase A
	## above never once finding a crossing to insert against, because on
	## the idealized curve's own terms there genuinely never was one. This
	## block is a SEPARATE, ADDITIONAL trigger keyed directly off that
	## already-computed live measurement -- it does not change Phase A's
	## own crossing test above in any way.
	##
	## MUST run AFTER Phase B, not between Phase A and Phase B -- BUG
	## FOUND AND FIXED during this task's own validation: an earlier
	## version of this block ran between Phase A and Phase B (immediately
	## after Phase A converged). Confirmed via a live headless repro
	## (--rope-test-taut-solver-parallel against the exact 19s-stagnant
	## scenario this block exists to fix) that Phase A2 WAS correctly
	## firing and inserting every call (confirmed via a temporary
	## [A2_DEBUG_TMP] print showing inserted=true every time), yet the
	## function's own FINAL RETURNED via_point_members never gained the
	## member -- Phase B's own removal criterion (_polyline_curve_clear,
	## the same idealized-curve-vs-margined-box test Phase A itself uses)
	## necessarily reports "still clear" for removing a via-point that
	## exists ONLY because the idealized curve never crossed it in the
	## first place -- so Phase B was silently un-inserting this block's
	## own work on every single call, before the caller ever saw it.
	## Running this block AFTER Phase B's own while-loop instead removes
	## that race entirely: nothing runs after this block that could
	## reconsider its insertion.
	##
	## Runs ONCE per call -- "N consecutive frames" is a cross-CALL concept
	## (_live_clearance_trigger_streak_member/_count, both declared next to
	## _prev_end_world_for_sweep, persist across _process() calls the same
	## way), not something Phase B's own per-call removal loop above needs
	## to interact with.
	##
	## Checks against via_point_members FRESH here (not the Phase-A-time
	## represented_members dictionary, which Phase B's own removals above
	## can make stale -- a member Phase A inserted and represented_members
	## still marks true could have been removed again by Phase B by this
	## point) -- a member already present in the FINAL via_point_members
	## list needs no help from this trigger regardless of how it got
	## there.
	##
	## SOFTER-RESET FIX (via-point-flicker-fix task): whether the member is
	## currently_represented no longer feeds _update_live_clearance_trigger_
	## streak itself -- see that function's own comment for why. It's still
	## used here, in THIS call's own fire condition, to decide whether
	## Phase C actually needs to insert anything (no-op if some other path
	## already represents the member) -- that half of the old behavior is
	## unchanged, only the STREAK's own reset condition moved.
	var currently_represented: Dictionary = {}
	for existing_member_name in via_point_members:
		currently_represented[existing_member_name] = true
	_update_live_clearance_trigger_streak()
	if (
		_live_clearance_trigger_streak_member != ""
		and _live_clearance_trigger_streak_count >= LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES
		and not currently_represented.has(_live_clearance_trigger_streak_member)
	):
		## Bounded exactly like c627a7c's own PLATE_VIA_POINT_INSERTION_CAP,
		## just a simpler bound: this trigger only ever targets ONE member
		## (whichever live_clearance_member_name currently names) per call,
		## so LIVE_CLEARANCE_TRIGGER_MAX_INSERTIONS_PER_CALL is 1 by
		## construction -- named/asserted here rather than left as an
		## unstated assumption, per this task's own instruction, even
		## though (unlike the plate cap's own while-loop) there is no loop
		## here that could otherwise run away.
		var insertions_this_call: int = 0
		var triggered: Dictionary = _try_live_clearance_triggered_insertion(anchor, via_points, end, total_length, reference_force, _live_clearance_trigger_streak_member)
		if triggered["inserted"]:
			via_points.insert(triggered["leg_i"], triggered["via_point"])
			via_point_members.insert(triggered["leg_i"], _live_clearance_trigger_streak_member)
			insertions_this_call += 1
		assert(insertions_this_call <= LIVE_CLEARANCE_TRIGGER_MAX_INSERTIONS_PER_CALL)
		if _flicker_trace_logging:
			print("[FLICKER_TRACE] PhaseC_FIRE member=%s inserted=%s members_now=%s" % [_live_clearance_trigger_streak_member, triggered["inserted"], via_point_members])
		## Deliberately does NOT reset the streak here -- BUG FOUND AND
		## FIXED during this task's own validation: an earlier version
		## reset _live_clearance_trigger_streak_member/_count to ""/0
		## unconditionally right after firing, on the reasoning that a
		## REPEAT trigger for the same member should need its own fresh
		## streak. Confirmed via a live headless repro
		## (--rope-test-taut-solver-parallel) that this made the inserted
		## via-point FLICKER in and out of the returned via_point_members
		## every LIVE_CLEARANCE_TRIGGER_CONSECUTIVE_FRAMES calls instead of
		## holding steady: since every call rebuilds via_points from
		## scratch (Phase A starts from an empty array each time -- see
		## this function's own top), this block's insertion is a SINGLE-
		## CALL-ONLY effect regardless of what the streak counter does --
		## resetting it after firing just forced ANOTHER full N-frame wait
		## before the NEXT call could also insert it, so the post via-
		## point existed on only 1 call out of every N instead of every
		## qualifying call. _update_live_clearance_trigger_streak's own
		## "not qualifies" branch already resets to ""/0 the moment the
		## underlying LIVE-CLEARANCE condition genuinely stops holding
		## (member changes or clearance recovers -- see that function's own
		## comment for why "becomes represented some other way" no longer
		## belongs on this list, via-point-flicker-fix task) -- that is the
		## only reset this needs; once past the threshold, the streak count
		## simply keeps climbing every qualifying call, and >= (not ==)
		## above keeps firing on every one of them, giving continuous
		## coverage for as long as the real close-approach persists instead
		## of a 1-in-N flicker.
	## PHASE_A_DROP_HYSTERESIS_METERS's own cross-call state (via-point-
	## flicker-fix task) -- updated from THIS call's own FINAL result
	## (after Phase C), so the drop-hysteresis benefit covers a member
	## regardless of whether Phase A, Phase C, or both put it there. See
	## _prev_sag_aware_represented_members' own declaration comment.
	_prev_sag_aware_represented_members = {}
	for final_member_name in via_point_members:
		_prev_sag_aware_represented_members[final_member_name] = true
	if _flicker_trace_logging:
		print("[FLICKER_TRACE] FINAL members=%s" % [via_point_members])
	return {
		"found": via_points.size() > 0,
		"via_points": via_points,
		"via_point_members": via_point_members,
		"insert_rounds": insert_rounds,
		"remove_rounds": remove_rounds,
		"converged": insert_converged,
		"oscillation_detected": oscillation_detected,
	}


## Debounce bookkeeping for Phase C above (tether-taut-route-solver,
## live-clearance-trigger task) -- NEW-SOLVER-ONLY, called from nowhere
## but find_taut_via_points_sag_aware's own Phase C. Advances
## _live_clearance_trigger_streak_member/_count by one whenever
## live_clearance_member_name/live_clearance_meters (this frame's
## already-computed live-rope reading -- see _update_live_clearance's own
## comment; one frame stale relative to THIS call, since _update_live_
## clearance runs after _simulate_rope returns each _process(), same
## trailing-signal convention RovState.wrap_detour_length_meters and every
## other via-point-walk output already accepts) still names the SAME
## member under CROSSING_DETECTION_MARGIN_METERS, resets to zero the
## moment either condition breaks (member changes, or clearance recovers).
##
## SOFTER-RESET FIX (via-point-flicker-fix task) -- no longer takes a
## represented_members param and no longer resets on "member becomes
## represented some other way." Root-cause trace (headless --rope-test-
## sweep repro + temporary per-phase tracing) confirmed Phase A's OWN
## crossing test can flip a member in and out of representedness call-to-
## call on its own, for borderline geometry, while live_clearance_member_
## name/live_clearance_meters (the ACTUAL physics-simulated rope's own
## reading -- a completely separate signal from Phase A's idealized
## curve) stayed unchanged the whole time. The old "represented_members
## resets the streak" rule meant every one of Phase A's own transient
## flickers wiped this streak's progress too, forcing a full rebuild from
## zero before Phase C could next cover the gap Phase A leaves -- Phase A
## flickers, and Phase C never gets to steadily catch up, giving a worse
## combined flicker than either alone. The underlying real-world signal
## this streak tracks (is the ACTUAL rope still sitting close to this
## member) is independent of whatever Phase A/B's idealized walk decides
## on any given call, so this function now tracks ONLY that signal.
## Represented-ness still matters for whether Phase C needs to fire at
## all (see the caller's own fire condition, just below this function's
## call site) -- if the member's already represented, there's nothing to
## insert -- but that's a separate question from whether the STREAK
## should keep counting, and conflating the two was the bug.
func _update_live_clearance_trigger_streak() -> void:
	var qualifies: bool = (
		live_clearance_member_name != ""
		and live_clearance_meters < CROSSING_DETECTION_MARGIN_METERS
	)
	if _flicker_trace_logging:
		print("[FLICKER_TRACE] streak_update qualifies=%s live_member=%s live_clearance=%.4f" % [qualifies, live_clearance_member_name, live_clearance_meters])
	if not qualifies:
		_live_clearance_trigger_streak_member = ""
		_live_clearance_trigger_streak_count = 0
		return
	if _live_clearance_trigger_streak_member == live_clearance_member_name:
		_live_clearance_trigger_streak_count += 1
	else:
		_live_clearance_trigger_streak_member = live_clearance_member_name
		_live_clearance_trigger_streak_count = 1


## Placement for Phase C's triggered member (tether-taut-route-solver,
## live-clearance-trigger task) -- NEW-SOLVER-ONLY. Deliberately does NOT
## reproduce _first_exact_crossing_in_leg's own represented_members-skip
## loop over _wrap_members -- the caller already knows exactly which ONE
## member to place (member_name, from live_clearance_member_name), so
## there is nothing to search for.
##
## Two-tier placement, in order, reusing the SAME two functions every
## other via-point placement in this file already uses -- no new geometry
## invented:
##   1. CatenarySolver.leg_crosses_box_exact, margined then unmargined,
##      against EVERY leg of the current polyline -- byte-identical
##      pattern to _first_exact_crossing_in_leg's own two-step margined/
##      unmargined call (tms.gd, that function's own body). If any leg's
##      idealized curve DOES cross this member's box on this exact call
##      (possible if Phase A's own via-point insertions this round shifted
##      the polyline enough to newly cross it, even though the member
##      never won Phase A's own per-round race against whichever other
##      member got inserted first), its exit_point is used exactly the
##      way Phase A already uses one, is_plate_like-routed through
##      _closest_point_on_box_boundary_3d exactly like the plate branch of
##      _first_exact_crossing_in_leg (this member is always a post/edge in
##      the confirmed repro, but this stays general rather than assuming
##      that).
##   2. If no leg ever crosses (the expected, common case for this
##      trigger -- see this function's own header on Phase C above for
##      why: this trigger exists PRECISELY for members whose idealized
##      curve never crosses, margined or not, which step 1 above will
##      therefore also (correctly) report as no-crossing on every leg,
##      every time): fall back to _point_to_box_clearance (the SAME
##      unmargined point-to-box measurement live_clearance_meters itself
##      is built from) to find which leg's closer endpoint sits nearest
##      this member's raw box, then _closest_point_on_box_boundary_3d
##      (same helper as step 1, same is_plate_like/thin_axis routing) to
##      refine that endpoint onto the box's own boundary. This is the path
##      that actually fires in the confirmed 19-second repro -- flagged
##      explicitly here and in this task's own report, since a strict
##      reading of "reuse leg_crosses_box_exact's own entry point" alone
##      cannot fire in that scenario by construction (a margined-box test
##      is a superset of the unmargined one -- if the idealized curve
##      never enters box+CROSSING_DETECTION_MARGIN_METERS, it structurally
##      cannot enter the smaller raw box either), so step 1 alone would be
##      a no-op for the exact case this task asks the fix to resolve.
##
## Returns {"inserted": false} (never partially-applies) if member_name
## isn't found in _wrap_members at all (should not happen -- it always
## comes from live_clearance_member_name, itself always a _wrap_members
## entry's own "name" -- checked anyway rather than trusting that
## invariant silently) or if via_points/end together somehow produce zero
## legs (anchor == end, never observed but checked rather than assumed).
func _try_live_clearance_triggered_insertion(anchor: Vector3, via_points: Array[Vector3], end: Vector3, total_length: float, reference_force: Vector3, member_name: String) -> Dictionary:
	var member: Dictionary = {}
	for candidate in _wrap_members:
		if candidate["name"] == member_name:
			member = candidate
			break
	if member.is_empty():
		return {"inserted": false}

	var polyline: Array[Vector3] = [anchor]
	polyline.append_array(via_points)
	polyline.append(end)
	if polyline.size() < 2:
		return {"inserted": false}

	## SAME split Phase A's own leg-length computation uses (tms.gd, Phase
	## A body's own "leg_length" local) -- a leg's real allocated slack
	## budget, not its bare straight-line distance, so Tier 1's crossing
	## test below solves the identical catenary shape Phase A itself would
	## for this same polyline, not an artificially taut (zero-sag)
	## approximation of it.
	var split: Dictionary = _compute_piecewise_split_multi(polyline, total_length)
	var leg_lengths: Array = split["leg_lengths"]

	var member_transform: Transform3D = member["transform"]
	var member_transform_inverse: Transform3D = member["transform_inverse"]
	var half_extents: Vector3 = member["half_extents"]
	var margined_half_extents: Vector3 = half_extents + Vector3.ONE * CROSSING_DETECTION_MARGIN_METERS
	## PLACEMENT margin (escape-margin-consistency task) -- see
	## _first_exact_crossing_in_leg's own identical local for the full
	## rationale: default's own placement margin (tether_tube_radius +
	## CROSSING_DETECTION_MARGIN_METERS), applied here regardless of
	## which detection tier below fires, instead of the bare (zero-
	## margin) half_extents this function used for BOTH tiers' own
	## placement before this fix -- confirmed via live headless repro
	## (--rope-test-taut-solver-parallel, sweep-based settling-transient
	## reproduction of the exact live-flight-log flicker) that this
	## function is where "ManifoldStructure Valve6GuardCollision" -- the
	## specific member cycling in and out of the observed flicker --
	## actually gets placed, a call site the earlier pass of this same
	## task's fix (_first_exact_crossing_in_leg/_bounded_plate_via_point_
	## insertion) missed entirely.
	var placement_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS)

	## ---- Tier 1: exact crossing, same margined/unmargined pattern as
	## _first_exact_crossing_in_leg ----
	for leg_i in range(polyline.size() - 1):
		var leg_start_world: Vector3 = global_transform * polyline[leg_i]
		var leg_end_world: Vector3 = global_transform * polyline[leg_i + 1]
		var leg_length: float = maxf(float(leg_lengths[leg_i]), polyline[leg_i].distance_to(polyline[leg_i + 1]))
		var result: Dictionary = CatenarySolver.leg_crosses_box_exact(leg_start_world, leg_end_world, leg_length, reference_force, member_transform_inverse, margined_half_extents)
		if not result["crosses"]:
			result = CatenarySolver.leg_crosses_box_exact(leg_start_world, leg_end_world, leg_length, reference_force, member_transform_inverse, half_extents)
			if not result["crosses"]:
				continue
		var exit_point_local: Vector3 = member_transform_inverse * (result["entry_point"] as Vector3)
		var dir_local: Vector3 = member_transform.basis.inverse() * (leg_end_world - leg_start_world)
		## Unconditional now (previously only plate-like members got any
		## clamp at all here -- a non-plate/post member fell through to
		## the raw, un-clamped entry_point, an even narrower margin gap
		## than the plate case, same fix already applied in _first_exact_
		## crossing_in_leg).
		exit_point_local = _closest_point_on_box_boundary_3d(exit_point_local, placement_half_extents, member["is_plate_like"], member["thin_axis"], dir_local)
		var via_world: Vector3 = member_transform * exit_point_local
		return {"inserted": true, "leg_i": leg_i, "via_point": global_transform.affine_inverse() * via_world}

	## ---- Tier 2: no crossing anywhere (the expected case here) -- place
	## against whichever leg endpoint sits closest to the member's raw
	## box, same unmargined _point_to_box_clearance live_clearance_meters
	## itself already uses ----
	var best_leg_i: int = -1
	var best_endpoint_local: Vector3 = Vector3.ZERO
	var best_clearance: float = INF
	var best_dir_local: Vector3 = Vector3.ZERO
	for leg_i in range(polyline.size() - 1):
		var leg_start_world: Vector3 = global_transform * polyline[leg_i]
		var leg_end_world: Vector3 = global_transform * polyline[leg_i + 1]
		var start_local: Vector3 = member_transform_inverse * leg_start_world
		var end_local: Vector3 = member_transform_inverse * leg_end_world
		var start_clearance: float = (_point_to_box_clearance(start_local, half_extents)["clearance"] as float)
		var end_clearance: float = (_point_to_box_clearance(end_local, half_extents)["clearance"] as float)
		var dir_local: Vector3 = member_transform.basis.inverse() * (leg_end_world - leg_start_world)
		if start_clearance < best_clearance:
			best_clearance = start_clearance
			best_leg_i = leg_i
			best_endpoint_local = start_local
			best_dir_local = dir_local
		if end_clearance < best_clearance:
			best_clearance = end_clearance
			best_leg_i = leg_i
			best_endpoint_local = end_local
			best_dir_local = dir_local

	if best_leg_i < 0:
		return {"inserted": false}

	var refined_local: Vector3 = _closest_point_on_box_boundary_3d(best_endpoint_local, placement_half_extents, member["is_plate_like"], member["thin_axis"], best_dir_local)
	var refined_world: Vector3 = member_transform * refined_local
	return {"inserted": true, "leg_i": best_leg_i, "via_point": global_transform.affine_inverse() * refined_world}


## Shared by the route-continuity hysteresis above -- tests whether the
## REAL, SAGGING piecewise-catenary curve _compute_piecewise_split_multi/
## _solve_piecewise_catenary_multi would actually build for the given
## polyline (anchor, zero or more via-points, end, in travel order) RIGHT
## NOW, at the current total_length, is still crossing-free against
## every _wrap_members entry. Deliberately builds and tests the real
## CURVE, not the straight chords between via-points -- see this
## function's own call site (the route-continuity hysteresis above) for
## the confirmed bug a straight-line-only version of this check had:
## a via-point is normally discovered via a SAGGING curve segment's own
## crossing, so the straight chord from the anchor (or a prior via-
## point) to it can clip back through the very box it was placed to
## clear even when the real sagging curve through it never does. Uses
## the SAME two functions that build the live reference curve/wrap-aware
## reseed shape elsewhere in this file, so "still valid" is measured
## against the identical real shape those consumers would use, not a
## cheaper approximation of it.
func _polyline_curve_clear(polyline: Array[Vector3], total_length: float, reference_force: Vector3, delta_world: Vector3) -> bool:
	if polyline.size() < 2:
		return true
	var split: Dictionary = _compute_piecewise_split_multi(polyline, total_length)
	var curve: PackedVector3Array = _solve_piecewise_catenary_multi(polyline, total_length, reference_force, split)
	for i in range(curve.size() - 1):
		var leg_result: Dictionary = _first_crossing_in_segment(global_transform * curve[i], global_transform * curve[i + 1], delta_world)
		if leg_result["hit_found"]:
			return false
	return true


## Total straight-segment length of a polyline (anchor, via-points, end,
## in travel order) -- the "cost" the route-continuity hysteresis above
## compares between the previous frame's still-valid sequence and this
## frame's freshly-walked one.
static func _polyline_length(polyline: Array[Vector3]) -> float:
	var total: float = 0.0
	for i in range(polyline.size() - 1):
		total += polyline[i].distance_to(polyline[i + 1])
	return total


## Shared by _find_via_points' straight-line check and its curve-segment
## walk (see that function's own comment on why both exist) -- tests one
## WORLD-space segment against every _wrap_members entry, returning the
## first hit (in _wrap_members' own order; see the caller's comment on
## why that ordering doesn't matter across MEMBERS the way it matters
## across the curve's own SEGMENTS) with its exit point already computed,
## or {"hit_found": false} if the segment clears every member.
func _first_crossing_in_segment(seg_a_world: Vector3, seg_b_world: Vector3, delta_world: Vector3) -> Dictionary:
	for member in _wrap_members:
		var member_transform: Transform3D = member["transform"]
		var member_transform_inverse: Transform3D = member["transform_inverse"]
		var half_extents: Vector3 = member["half_extents"]

		var seg_a: Vector3 = member_transform_inverse * seg_a_world
		var seg_b: Vector3 = member_transform_inverse * seg_b_world
		## Sweep delta converted into this member's OWN local frame via
		## its basis inverse (direction/magnitude only, no translation)
		## -- correct for ANY member rotation/scale. Applied to every
		## segment tested against this member (not just the first/last),
		## same tunneling guard the single-via-point version used for
		## its one straight-line test.
		var delta_local: Vector3 = member_transform.basis.inverse() * delta_world
		var sweep_expand: Vector3 = Vector3(absf(delta_local.x), absf(delta_local.y), absf(delta_local.z))
		## CROSSING_DETECTION_MARGIN_METERS stacks with sweep_expand here
		## -- see that const's own comment for why the scaled sample
		## count in _find_via_points isn't sufficient on its own at the
		## longer end of this project's real spans.
		var expanded_half_extents: Vector3 = half_extents + sweep_expand + Vector3.ONE * CROSSING_DETECTION_MARGIN_METERS

		var hit: Dictionary = _segment_intersects_box(seg_a, seg_b, -expanded_half_extents, expanded_half_extents)
		## Same gated-print convention as EASED_PASS_DEBUG/SAFETY_PASS_DEBUG
		## below -- added during the Manifold "WRAP: INACTIVE despite
		## visible clipping" investigation (tether-hard-pivot, 2026-07-21)
		## to see the raw per-member slab-test inputs/outputs directly
		## rather than inferring crossing detection's own behavior from
		## its downstream effects; left in as a permanent, silent-unless-
		## flagged diagnostic for the next time this needs re-checking.
		if _tether_debug_logging:
			print("[CROSSING_DEBUG] member=%s seg_a_local=%s seg_b_local=%s expanded_half=%s hit=%s" % [member["name"], seg_a, seg_b, expanded_half_extents, hit["hit"]])
		if not hit["hit"]:
			continue

		## BUG FOUND AND FIXED (tether-hard-pivot-autofix, 2026-07-19):
		## this margin MUST be at least CROSSING_DETECTION_MARGIN_METERS,
		## not just tether_tube_radius -- otherwise a freshly-placed
		## via-point sits OUTSIDE the small tether_tube_radius margin but
		## still INSIDE the larger CROSSING_DETECTION_MARGIN_METERS
		## expansion the very NEXT leg's own detection test (this same
		## function, called again with remaining_start == this via-point)
		## uses. Confirmed via a live headless run: leg 1 placed a via-
		## point just past a plate's tether_tube_radius-margined surface,
		## then leg 2's detection immediately re-hit the SAME plate
		## (its start point still inside the more generous detection
		## margin), with t_max clamping to the leg's own far endpoint --
		## collapsing that via-point onto `end` itself and corrupting the
		## rest of the walk. Using the larger margin here guarantees each
		## via-point clears whatever box the NEXT leg will test it
		## against, so the walk can't immediately re-discover the member
		## it just exited.
		var exit_result: Dictionary = _compute_exit_point_3d(seg_a, seg_b, half_extents, tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS, member["is_plate_like"], member["thin_axis"])
		var via_world: Vector3 = member_transform * exit_result["exit_point"]
		return {"hit_found": true, "via_point": global_transform.affine_inverse() * via_world, "member_name": member["name"]}
	return {"hit_found": false}


## Exact curve-vs-box crossing test for ONE leg (tether-taut-route-solver,
## exact-intersection task) -- CURVE-CHECK counterpart to
## _first_crossing_in_segment above, called from find_taut_via_points_
## sag_aware's own Phase A. Replaces the old CatenarySolver.solve() +
## per-sample _first_crossing_in_segment loop that used to sit at Phase
## A's own curve-check site: CatenarySolver.leg_crosses_box_exact (see
## that function's own header comment in catenary_solver.gd for the full
## plane-clip + bisection algorithm) tests the leg's exact closed-form
## catenary shape directly against each member's box, never discretizing
## it into samples first -- this is what actually fixes the sampled-
## curve defect this branch's live-flight test found.
##
## Mirrors _first_crossing_in_segment's own margined-then-unmargined-
## fallback and plate-edge-routing behavior (CROSSING_DETECTION_MARGIN_
## METERS, _closest_point_on_box_boundary_3d) so the returned via-point
## carries the same clearance margin/plate-edge quality a straight-line
## hit would, not a bare zero-margin surface point -- see
## _compute_exit_point_3d's own comment for why that margin is required,
## not cosmetic.
##
## Deliberately narrower than pure bug-for-bug parity with the OLD
## sampled version in one respect, flagged rather than silently changed:
## represented_members is skipped INSIDE this function's own _wrap_members
## walk (the first not-yet-represented member whose curve crosses
## ANYWHERE on the leg, in _wrap_members' own priority order), rather
## than reproducing the old per-sample loop's order-dependent quirk
## (which could, for an already-represented member's box overlapping
## only PART of a leg, in principle stop checking before a later sample
## would have found a different, unrepresented member). This function
## answers the actually-intended question -- "does this leg need a via-
## point for some obstacle it doesn't already have one for" -- directly
## and exactly, rather than replicating a sampling-order artifact of the
## check it replaces.
##
## PLATE-MULTI-VIA-POINT (tether-taut-route-solver, plate-multi-via-point
## task) -- returns "via_points" (PLURAL, an Array[Vector3]), not a
## single point, because a single via-point per member turned out to be
## architecturally insufficient for large plate-like members
## (TopFrameCollision/BasePlatformCollision): this branch's own live-
## flight-log analysis confirmed real (exact-intersection-confirmed, not
## sampling-artifact) residual crossings in a meaningful fraction of
## plate-member cases even after the single plate-edge-routed via-point
## was placed. Because represented_members (above) prevents this
## function from ever revisiting the SAME member on a later Phase A
## round, that residual crossing would otherwise never get a second
## chance -- unlike default's own _find_via_points, whose leg-by-leg walk
## incidentally re-discovers and re-inserts the same member up to 4
## times. See _bounded_plate_via_point_insertion's own comment for the
## bounded loop that closes this gap, ONLY for is_plate_like members --
## posts/edges below always return exactly one point, byte-identical to
## this function's own pre-plate-multi-via-point behavior.
##
## leg_start_local/leg_end_local are in the ROPE'S OWN LOCAL frame (same
## convention every other via-point-walk call site already uses);
## leg_length is this leg's own allocated visual length (from
## _compute_piecewise_split_multi's own leg_lengths, the same value the
## old sampled version fed to CatenarySolver.solve).
## prev_represented_members (via-point-flicker-fix task, added alongside
## PHASE_A_DROP_HYSTERESIS_METERS's own comment above): the PREVIOUS
## call's final via_point_members, shaped identically to represented_
## members (member name -> true) but never mutated here -- purely a
## lookup for the hysteresis widening below, stacked onto BOTH the
## margined and raw tiers. A member with no prior state (not in this
## dict) is completely unaffected: it still needs the margined or raw
## box test to pass at its ORIGINAL size, exactly as before this fix.
func _first_exact_crossing_in_leg(leg_start_local: Vector3, leg_end_local: Vector3, leg_length: float, reference_force: Vector3, represented_members: Dictionary, prev_represented_members: Dictionary) -> Dictionary:
	var leg_start_world: Vector3 = global_transform * leg_start_local
	var leg_end_world: Vector3 = global_transform * leg_end_local
	for member in _wrap_members:
		if represented_members.has(member["name"]):
			continue
		var member_transform: Transform3D = member["transform"]
		var member_transform_inverse: Transform3D = member["transform_inverse"]
		var half_extents: Vector3 = member["half_extents"]

		## HYSTERESIS (via-point-flicker-fix task) -- ONLY for a member the
		## PREVIOUS call already represented: stacks PHASE_A_DROP_
		## HYSTERESIS_METERS on top of EITHER tier below, not just the raw
		## one -- empirically confirmed via a headless --rope-test-sweep
		## repro (temporary per-tier tracing) that for some geometries the
		## coin-flip this fix targets happens at the MARGINED tier's own
		## boundary, not only the raw one, so a member with prior state
		## needs the extra buffer wherever the flip actually occurs. Zero
		## for a member with no prior state -- both tiers behave exactly
		## as before this fix for that case.
		var hysteresis_extra: float = PHASE_A_DROP_HYSTERESIS_METERS if prev_represented_members.has(member["name"]) else 0.0
		var margined_half_extents: Vector3 = half_extents + Vector3.ONE * (CROSSING_DETECTION_MARGIN_METERS + hysteresis_extra)
		var result: Dictionary = CatenarySolver.leg_crosses_box_exact(leg_start_world, leg_end_world, leg_length, reference_force, member_transform_inverse, margined_half_extents)
		if not result["crosses"]:
			var raw_test_half_extents: Vector3 = half_extents + Vector3.ONE * hysteresis_extra
			result = CatenarySolver.leg_crosses_box_exact(leg_start_world, leg_end_world, leg_length, reference_force, member_transform_inverse, raw_test_half_extents)
			if not result["crosses"]:
				continue

		## PLACEMENT margin (escape-margin-consistency task) -- ALWAYS
		## tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS, matching
		## _compute_exit_point_3d/_first_crossing_in_segment's own placement
		## margin for the DEFAULT router exactly, regardless of which
		## DETECTION tier above (margined or raw) actually caught this
		## crossing. Root cause this fixes (confirmed via live-flight-log
		## analysis, stationary-payout-flicker-diagnostic task): this used
		## to reuse whichever box the detection tier happened to test
		## against (used_half_extents) as the PLACEMENT target too --
		## CROSSING_DETECTION_MARGIN_METERS alone (0.3m, missing
		## tether_tube_radius) on the margined tier, or effectively the RAW
		## box (0.0m + hysteresis_extra, usually 0) on the raw-fallback
		## tier -- both smaller, and inconsistent with each other, compared
		## to default's own single, always-0.35m placement margin.
		## Confirmed via live-flight-log statistics this produced
		## new_solver_clearance readings sitting within 2cm of zero in 68%
		## of sampled frames (vs 3% for default), and was implicated in a
		## live-observed via-point-membership flicker at a held-constant
		## tether length. Detection tiers themselves are UNCHANGED --
		## CROSSING_DETECTION_MARGIN_METERS/hysteresis_extra sizing there is
		## a SENSITIVITY/hysteresis decision (whether a crossing exists at
		## all), unrelated to how far out the resulting via-point should
		## sit once one is found -- default's own detection (_first_
		## crossing_in_segment's expanded_half_extents) and placement
		## (_compute_exit_point_3d's margin) are likewise two separate
		## values today, not one reused for both.
		var placement_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS)
		var exit_point_local: Vector3 = member_transform_inverse * (result["entry_point"] as Vector3)
		var dir_local: Vector3 = member_transform.basis.inverse() * (leg_end_world - leg_start_world)
		## Unconditional now (previously only plate-like members got this
		## clamp at all -- a non-plate/post member fell through to the raw,
		## un-clamped entry_point untouched, an even narrower margin gap
		## than the plate case). _closest_point_on_box_boundary_3d already
		## has its own non-plate ("original 3-way smallest-absolute-margin
		## face push") branch, so this is safe and correct for both shapes.
		exit_point_local = _closest_point_on_box_boundary_3d(exit_point_local, placement_half_extents, member["is_plate_like"], member["thin_axis"], dir_local)
		var via_points_world: Array[Vector3]
		if member["is_plate_like"]:
			via_points_world = _bounded_plate_via_point_insertion(leg_start_world, leg_end_world, leg_length, reference_force, member, member_transform * exit_point_local)
		else:
			via_points_world = [member_transform * exit_point_local]

		var via_points_rope_local: Array[Vector3] = []
		for p_world in via_points_world:
			via_points_rope_local.append(global_transform.affine_inverse() * p_world)
		return {"hit_found": true, "via_points": via_points_rope_local, "member_name": member["name"]}
	return {"hit_found": false}


## Bounded plate multi-via-point insertion (tether-taut-route-solver,
## plate-multi-via-point task) -- see _first_exact_crossing_in_leg's own
## comment for the full motivation. ONLY called for is_plate_like members
## (call site above) -- posts/edges never reach this function at all, so
## it cannot change their behavior; that's a structural guarantee from
## the call site's own `if member["is_plate_like"]:` gate, not just this
## function's own intent.
##
## Re-tests BOTH resulting sub-legs (leg_start->first via-point,
## via-point->leg_end, and further splits as more points are added)
## against the RAW (unmargined) box -- if any sub-leg still crosses,
## places ONE more via-point on the WORST (first found) still-crossing
## sub-leg by reusing the exact same two-step mechanism the first via-
## point already used: CatenarySolver.leg_crosses_box_exact for the
## exact crossing point on that sub-leg, then _closest_point_on_box_
## boundary_3d (same helper, same is_plate_like/thin_axis routing) for
## the plate-edge refinement -- no new placement method invented, per
## task instruction. Repeats against the newly split legs.
##
## Capped at PLATE_VIA_POINT_INSERTION_CAP (3) TOTAL via-points for this
## member (matching the fixed, non-adaptive termination-bound style
## find_taut_via_points_sag_aware's own Layer 1<->Layer 2 interleave
## above already uses -- a plain loop-count cap, not a while-loop
## chasing full convergence). If a sub-leg is STILL crossing once the
## cap is reached, this function stops and returns whatever via-points
## it has -- it does NOT loop further, and does NOT claim the route is
## clear when it isn't: no field here asserts "clear," and the actual
## clearance NUMBER (_compute_taut_route_clearance, called later in the
## pipeline from these exact same via-points) will report the true,
## still-possibly-negative result honestly, exactly as it already does
## for any other unresolved crossing.
##
## sub-leg length: uses the SAME leg_length the caller was given for the
## WHOLE original (pre-split) leg, for every sub-leg's own crossing
## check -- a deliberate, disclosed approximation (each real sub-leg is
## shorter than the original, so this allocates MORE slack to the check
## than the sub-leg will actually get once Phase A's own next round
## re-runs _compute_piecewise_split_multi on the full, updated polyline
## -- i.e. this errs toward finding MORE residual crossings than the
## true final route would have, not fewer, which is the safe direction
## for a "should another via-point be inserted" gate). The FINAL route's
## real per-leg length allocation always comes from that later,
## authoritative split -- this function only decides placement, never
## reports a length-accurate shape of its own.
const PLATE_VIA_POINT_INSERTION_CAP: int = 3

func _bounded_plate_via_point_insertion(leg_start_world: Vector3, leg_end_world: Vector3, leg_length: float, reference_force: Vector3, member: Dictionary, first_via_point_world: Vector3) -> Array[Vector3]:
	var member_transform: Transform3D = member["transform"]
	var member_transform_inverse: Transform3D = member["transform_inverse"]
	var half_extents: Vector3 = member["half_extents"]
	var thin_axis: int = member["thin_axis"]
	## PLACEMENT margin (escape-margin-consistency task) -- see
	## _first_exact_crossing_in_leg's own identical local for the full
	## rationale. The RAW half_extents (bare, no margin at all) stays as
	## the DETECTION test just below (deliberately -- this function's own
	## header comment: "Re-tests BOTH resulting sub-legs... against the
	## RAW (unmargined) box" is the genuine "is another via-point still
	## needed at all" question, unrelated to placement); only the
	## PLACEMENT call further down switches to this margined box, so an
	## inserted via-point lands with the same comfortable clearance
	## default's own placement always has, not flush against the raw
	## surface.
	var placement_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + CROSSING_DETECTION_MARGIN_METERS)

	var via_points: Array[Vector3] = [first_via_point_world]

	while via_points.size() < PLATE_VIA_POINT_INSERTION_CAP:
		var sub_leg_points: Array[Vector3] = [leg_start_world]
		sub_leg_points.append_array(via_points)
		sub_leg_points.append(leg_end_world)

		var worst_sub_leg_i: int = -1
		var worst_entry_point: Vector3 = Vector3.ZERO
		for sub_i in range(sub_leg_points.size() - 1):
			var sub_start: Vector3 = sub_leg_points[sub_i]
			var sub_end: Vector3 = sub_leg_points[sub_i + 1]
			var sub_result: Dictionary = CatenarySolver.leg_crosses_box_exact(sub_start, sub_end, leg_length, reference_force, member_transform_inverse, half_extents)
			if sub_result["crosses"]:
				worst_sub_leg_i = sub_i
				worst_entry_point = sub_result["entry_point"]
				break

		if worst_sub_leg_i < 0:
			## Every sub-leg now clears the raw box -- done, converged
			## before hitting the cap. This is the common case (see this
			## function's own header comment): most plate approaches
			## only ever need this loop's FIRST iteration (0 extra
			## points beyond the one the caller already placed).
			break

		var sub_start: Vector3 = sub_leg_points[worst_sub_leg_i]
		var sub_end: Vector3 = sub_leg_points[worst_sub_leg_i + 1]
		var new_point_local: Vector3 = member_transform_inverse * worst_entry_point
		var dir_local: Vector3 = member_transform.basis.inverse() * (sub_end - sub_start)
		new_point_local = _closest_point_on_box_boundary_3d(new_point_local, placement_half_extents, true, thin_axis, dir_local)
		via_points.insert(worst_sub_leg_i, member_transform * new_point_local)

	return via_points


## Exit-point computation (see _find_via_points' own header comment for
## why exit, not nearest-surface-point) -- re-runs the same slab test
## _find_via_points already used for detection, but against the
## MARGINED box (half_extents + margin) specifically, so the returned
## point sits margin-clear of the member's real surface rather than
## exactly on it (same clearance role `margin` played in the old
## _compute_wrap_point_3d). Falls back to the un-margined box's own
## t_max, and failing that to seg_b outright, if the margined box
## somehow isn't hit despite the caller's own (sweep-expanded) box
## being hit -- possible right at the boundary when sweep_expand alone
## produced the original detection hit on a fast-moving frame; either
## fallback still returns a point ON the traveled segment rather than
## an undefined one.
## is_plate_like/thin_axis (tether-hard-pivot, 2026-07-21, live-play
## "messy/kinked tether under oblique current near TMS" investigation):
## added so a plate-like member's via-point can be routed to the SAME
## plate-edge target _closest_point_on_box_boundary_3d already computes
## for the live per-rope-point wrap correction (_apply_segment_wrap_
## correction/_apply_wrap_safety_pass) -- previously this always
## returned the raw straight-through slab exit point regardless of
## plate-vs-post shape, with no plate-edge awareness of its own (see
## PLATE_EDGE_ROUTE_MAX_RATIO's own "SECOND fix" comment, which
## diagnosed exactly this gap for the dead-center/no-current case:
## "the SEPARATE via-point walk has no plate-edge awareness of its
## own"). That gap is what THIS via-point feeds into three places every
## frame -- the reference-curve blend target, the wrap-aware reseed
## shape, and RovState.wrap_detour_length_meters -- all three staying
## anchored to the old thin, near-straight-through exit point while the
## live correction pulled the actual rope points out to the real,
## much-bigger plate edge (up to ~1.5m for TMS, vs. the exit point's own
## near-zero lateral offset). Confirmed via a live headless repro
## (--rope-test-obstacle --rope-test-obstacle-target=topframe
## --rope-test-current=4,200, the exact strength/direction from a live-
## play report): max_kink_angle_deg 61.6 -> 129.3 (kinks_over_20deg 2 ->
## 3) across the plate-edge-routing/dead-center-escape commits, re-
## verified identical on the commit immediately before those two fixes
## (2130009) to rule out anything else in the same window -- a real,
## confirmed regression, not a pre-existing/disclosed limitation (that
## disclosed limitation, BEND_STIFFNESS's own oblique-current collapse,
## is a separate, already-known issue this task does NOT attempt to
## fix). Root cause: with the reference curve and reseed still targeting
## the old thin exit point while the live correction insists on the new,
## much farther edge point, REFERENCE_BLEND_STRENGTH's per-iteration
## pull toward the (wrong) reference curve fights the live correction
## every frame -- the same "per-frame integration can't win that tug-of-
## war fast enough" pattern already documented for slack growth
## (ROPE_RESEED_SLACK_DELTA_METERS) and current redirects
## (ROPE_REDIRECT_RESEED_DOT_THRESHOLD), just for a target-geometry
## mismatch neither of those existing reseed triggers watches for. Fix:
## route the via-point through the exact same
## _closest_point_on_box_boundary_3d call the live correction uses,
## so all three consumers agree with the live points about where the
## rope actually routes -- removing the mismatch instead of taping over
## its symptom. Re-verified: max_kink_angle_deg drops back to single
## digits at the same current/offset (see this fix's own commit message
## for exact numbers), full battery still green.
static func _compute_exit_point_3d(seg_a: Vector3, seg_b: Vector3, half_extents: Vector3, margin: float, is_plate_like: bool = false, thin_axis: int = 0) -> Dictionary:
	var margined_half_extents: Vector3 = half_extents + Vector3.ONE * margin
	var hit: Dictionary = _segment_intersects_box(seg_a, seg_b, -margined_half_extents, margined_half_extents)
	if not hit["hit"]:
		hit = _segment_intersects_box(seg_a, seg_b, -half_extents, half_extents)
		if not hit["hit"]:
			return {"exit_point": seg_b, "hit": false}
	var dir: Vector3 = seg_b - seg_a
	var t_exit: float = clampf(hit["t_max"], 0.0, 1.0)
	var exit_point: Vector3 = seg_a + dir * t_exit
	if is_plate_like:
		exit_point = _closest_point_on_box_boundary_3d(exit_point, margined_half_extents, is_plate_like, thin_axis, dir)
	return {"exit_point": exit_point, "hit": true}


## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to main)
## -- frame-level prefilter for segment-based multi-point contact (see
## segment_correction_ease_by_depth's own comment for the branch
## history). Called once per frame, before the substep loop, off LAST
## frame's settled _rope_points (this frame's own points don't exist
## yet) -- returns the subset of _wrap_members whose conservative world
## AABB overlaps the tether's own (expanded) bounding region, so
## _apply_segment_wrap_correction's per-iteration, per-segment loop
## only tests real nearby candidates instead of all 12 members
## unconditionally, 16 times/frame. Both AABBs are conservative
## (OVER-approximations, built from a box's local half-extents pushed
## through the absolute value of its own transform's basis columns --
## the standard OBB-to-AABB bound) rather than exact, which is exactly
## right for a prefilter: false positives (a member tested per-segment
## this frame that was never actually close enough to hit) only cost a
## few extra cheap slab tests; the conservative bound guarantees no
## false negatives.
func _build_wrap_candidates() -> Array[Dictionary]:
	var candidates: Array[Dictionary] = []
	if _rope_points.size() < 2:
		return candidates

	var local_min: Vector3 = _rope_points[0]
	var local_max: Vector3 = _rope_points[0]
	for i in range(1, _rope_points.size()):
		local_min = local_min.min(_rope_points[i])
		local_max = local_max.max(_rope_points[i])
	var local_center: Vector3 = (local_min + local_max) * 0.5
	var local_half: Vector3 = (local_max - local_min) * 0.5

	var tether_basis: Basis = global_transform.basis
	var tether_world_center: Vector3 = global_transform * local_center
	var tether_world_half: Vector3 = Vector3(
		absf(tether_basis.x.x) * local_half.x + absf(tether_basis.y.x) * local_half.y + absf(tether_basis.z.x) * local_half.z,
		absf(tether_basis.x.y) * local_half.x + absf(tether_basis.y.y) * local_half.y + absf(tether_basis.z.y) * local_half.z,
		absf(tether_basis.x.z) * local_half.x + absf(tether_basis.y.z) * local_half.y + absf(tether_basis.z.z) * local_half.z,
	) + Vector3.ONE * PREFILTER_MARGIN_METERS

	for member in _wrap_members:
		var member_transform: Transform3D = member["transform"]
		var member_half: Vector3 = member["half_extents"]
		var member_basis: Basis = member_transform.basis
		var member_world_half: Vector3 = Vector3(
			absf(member_basis.x.x) * member_half.x + absf(member_basis.y.x) * member_half.y + absf(member_basis.z.x) * member_half.z,
			absf(member_basis.x.y) * member_half.x + absf(member_basis.y.y) * member_half.y + absf(member_basis.z.y) * member_half.z,
			absf(member_basis.x.z) * member_half.x + absf(member_basis.y.z) * member_half.y + absf(member_basis.z.z) * member_half.z,
		) + Vector3.ONE * tether_tube_radius

		var center_delta: Vector3 = (tether_world_center - member_transform.origin).abs()
		var combined_half: Vector3 = tether_world_half + member_world_half
		if center_delta.x <= combined_half.x and center_delta.y <= combined_half.y and center_delta.z <= combined_half.z:
			candidates.append(member)

	return candidates


## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to main)
## -- segment-based multi-point contact (2026-07-15), replacing the
## single hard-pinned via-point from the two prior attempts on this
## branch. Called once per ITERATION (not per substep), as the true
## last word after every other constraint pass this iteration -- see
## its own call site's comment for why that ordering matters.
##
## Tests every adjacent live-point pair against every candidate member
## using the SAME _segment_intersects_box slab test _find_via_point
## already uses for the single anchor-end line -- fully generic, no
## changes needed to reuse it per live segment instead. Any segment
## found penetrating gets BOTH its endpoints corrected (split the same
## way _apply_distance_constraint_sweep splits its own corrections,
## excluding the true anchor/end endpoints), toward the nearest
## box-boundary point (with tether_tube_radius margin) to that
## segment's own closest-approach point -- not toward one point
## pre-designated as "the" contact. However many consecutive segments
## actually touch a surface this frame get corrected; the "contact
## region" this implements is whatever that turns out to be, not a
## fixed size decided in advance.
##
## Tunneling guard: per-segment sweep_expand, built from each
## ENDPOINT's own _rope_prev_points delta (same swept-AABB idea
## _find_via_point already uses for the whole anchor-end line, just
## computed per point instead of only at the tether's own end).
## _rope_prev_points is updated once per SUBSTEP, not per iteration, so
## both iterations within one substep read the same snapshot -- the
## delta still grows correctly within the substep as _rope_points
## itself gets corrected by iteration 1 before iteration 2 reads it,
## just coarser than a true per-iteration history would be. Verified
## via this task's own tunneling-guard-granularity test (see test
## report) rather than assumed adequate.
##
## No persistent state, no ramp -- see segment_correction_ease_by_depth
## for how the "does dropping the ramp reintroduce a snap" question was
## resolved.
## Shared segment-vs-box correction geometry -- used by both
## _apply_segment_wrap_correction (eased, runs every iteration inside
## every substep, the ongoing "smoother" role) and _apply_wrap_safety_pass
## (unconditional, runs once at the true end of the whole frame, the
## "hard guarantee" role added by this task, 2026-07-15). Neither
## duplicates this geometry -- see each caller's own comment for why a
## single eased pass, however many times it runs per frame, still can't
## promise a non-penetrating END-OF-FRAME result under fast enough real
## motion (confirmed via --rope-test-jitter: up to -0.15m surviving to
## end-of-frame despite dozens of eased iterations already having run).
##
## hit_test_half_extents is whatever the intersection test itself runs
## against -- the eased caller expands this for its own tunneling guard
## (mid-substep sweep), the safety-pass caller passes the member's real,
## unexpanded half_extents (it's checking an already-settled shape, not
## sweeping across a substep, so there's nothing left to tunnel through).
## target_half_extents is ALWAYS the member's real half_extents -- the
## corrected position should land on the real surface regardless of
## whatever the hit test itself was expanded by. ease=true reproduces
## segment_correction_ease_by_depth's own depth-scaled ramp; ease=false
## (the safety pass) returns the full correction regardless of depth.
## escape_tie_break_direction_local (escape-axis-consistency task) --
## the STABLE, per-member, per-frame direction (the tether's own overall
## anchor->end vector, transformed into this member's own local space by
## the caller) used ONLY for _closest_point_on_box_boundary_3d's wide-
## axis tie-break below -- deliberately NOT the same as dir_local (this
## SEGMENT's own local direction), which is still used for t_closest/
## closest_on_segment_local exactly as before (that's genuinely
## per-segment math, finding where along THIS segment the box sits
## closest, unrelated to which edge the whole crossing should escape
## toward). Defaults to Vector3.ZERO, which _closest_point_on_box_
## boundary_3d already treats as "no direction supplied" -- see this
## function's own call site for why passing the segment's own dir_local
## here (the pre-fix behavior) let adjacent segments disagree on escape
## axis.
static func _compute_segment_wrap_correction(seg_a_local: Vector3, seg_b_local: Vector3, hit_test_half_extents: Vector3, target_half_extents: Vector3, tube_radius: float, ease: bool, ease_depth_meters: float, is_plate_like: bool, thin_axis: int, escape_tie_break_direction_local: Vector3 = Vector3.ZERO) -> Dictionary:
	var hit: Dictionary = _segment_intersects_box(seg_a_local, seg_b_local, -hit_test_half_extents, hit_test_half_extents)
	if not hit["hit"]:
		return {"hit": false}

	## Same [t_min, t_max] widening _compute_wrap_point_3d does
	## internally (WRAP_MIN_T_RANGE) -- duplicated here (rather than
	## calling that function directly) because this also needs the
	## intermediate closest-point-on-SEGMENT value for the correction-
	## vector math below, which _compute_wrap_point_3d doesn't expose
	## to its caller. Keeping both searches over the same widened range
	## is what keeps "the point being corrected" and "the target it's
	## corrected toward" describing the same neighborhood.
	var t_min: float = hit["t_min"]
	var t_max: float = hit["t_max"]
	if t_max - t_min < WRAP_MIN_T_RANGE:
		var mid: float = (t_min + t_max) * 0.5
		t_min = clampf(mid - WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
		t_max = clampf(mid + WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)

	var dir_local: Vector3 = seg_b_local - seg_a_local
	var t_closest: float = clampf((-seg_a_local).dot(dir_local) / maxf(dir_local.length_squared(), 0.000001), t_min, t_max)
	var closest_on_segment_local: Vector3 = seg_a_local + dir_local * t_closest
	var margined_half_extents: Vector3 = target_half_extents + Vector3.ONE * tube_radius

	## STAGE 22 (LEG_TRACE_TRACKER_SPEC.md Stage 22, OPEN ITEM #6) --
	## dense-sampled wide-axis vote, computed over the SAME [t_min,t_max]
	## widened overlap interval already established above, TAKES PRIORITY
	## over escape_tie_break_direction_local inside _closest_point_on_
	## box_boundary_3d (see that parameter's own header comment) --
	## escape_tie_break_direction_local is still accepted and still
	## passed through below for the ONE other caller of this function
	## (_leg_trace_contact_analysis, a read-only diagnostic that
	## deliberately passes Vector3.ZERO -- see that function's own
	## DISCLOSED LIMITATIONS comment) so its own call signature needs no
	## change, but it is never actually consulted for a plate-like
	## member now that a vote fraction is always computed for one.
	## Post-like members don't reach the wide-axis tie-break at all
	## (_closest_point_on_box_boundary_3d's plate-like branch gates on
	## is_plate_like), so the vote is only computed when it would
	## actually be used.
	var wide_axis_a_vote_fraction: float = -1.0
	if is_plate_like:
		wide_axis_a_vote_fraction = _ston_wide_axis_vote_fraction(seg_a_local + dir_local * t_min, seg_a_local + dir_local * t_max, margined_half_extents, thin_axis)
	var via_local: Vector3 = _closest_point_on_box_boundary_3d(closest_on_segment_local, margined_half_extents, is_plate_like, thin_axis, escape_tie_break_direction_local, wide_axis_a_vote_fraction)
	var correction_local: Vector3 = via_local - closest_on_segment_local

	if ease and correction_local.length() > 0.00001:
		var ease_factor: float = clampf(correction_local.length() / ease_depth_meters, 0.0, 1.0)
		correction_local *= ease_factor

	## Item #6 -- additive return keys, read by _apply_segment_wrap_
	## correction below to stash into the always-on _live_wide_axis_*_by_
	## member dicts (this function is static, so it cannot write instance
	## state itself). Existing "hit"/"correction" keys and every existing
	## caller reading only those two are unaffected.
	var wide_axis_selected_side: String = _ston_wide_axis_selected_side(closest_on_segment_local, margined_half_extents, is_plate_like, thin_axis, wide_axis_a_vote_fraction) if is_plate_like else "N/A"
	return {"hit": true, "correction": correction_local, "wide_axis_a_vote_fraction": wide_axis_a_vote_fraction, "wide_axis_selected_side": wide_axis_selected_side}


func _apply_segment_wrap_correction(candidates: Array[Dictionary]) -> void:
	if candidates.is_empty():
		return

	## STAGE 22 UPDATE: the STABLE per-frame escape-tie-break direction
	## (escape-axis-consistency task) this comment used to compute here
	## -- the tether's own overall anchor->end vector -- is HISTORICAL.
	## _compute_segment_wrap_correction now computes its own dense wide-
	## axis vote internally per segment/member (see that function's own
	## Stage 22 comment and _ston_wide_axis_vote_fraction's own header),
	## so there is no shared direction left to compute once here.

	for i in range(0, ROPE_POINT_COUNT - 1):
		var seg_a_local_tms: Vector3 = _rope_points[i]
		var seg_b_local_tms: Vector3 = _rope_points[i + 1]
		var seg_a_world: Vector3 = global_transform * seg_a_local_tms
		var seg_b_world: Vector3 = global_transform * seg_b_local_tms
		var delta_a_world: Vector3 = global_transform.basis * (seg_a_local_tms - _rope_prev_points[i])
		var delta_b_world: Vector3 = global_transform.basis * (seg_b_local_tms - _rope_prev_points[i + 1])

		for member in candidates:
			var member_transform: Transform3D = member["transform"]
			var member_transform_inverse: Transform3D = member["transform_inverse"]
			var half_extents: Vector3 = member["half_extents"]

			var seg_a_local: Vector3 = member_transform_inverse * seg_a_world
			var seg_b_local: Vector3 = member_transform_inverse * seg_b_world
			var delta_a_local: Vector3 = member_transform.basis.inverse() * delta_a_world
			var delta_b_local: Vector3 = member_transform.basis.inverse() * delta_b_world
			## Clamped -- see MAX_SWEEP_EXPAND_METERS' own comment. A
			## real bug found via this task's own regression run (not
			## the tunneling-guard-granularity test that was actually
			## targeting it): _rope_prev_points can jump by many meters
			## on a reseed frame (a point's stale pre-reset position vs.
			## its brand-new seeded-shape position), producing a
			## sweep_expand so large the detection box balloons well
			## past the member's real size -- _segment_intersects_box
			## then reports a spurious hit for a segment nowhere near
			## the box, and the correction math below (which targets the
			## box's REAL, unexpanded surface) computes a multi-meter
			## bogus correction toward it. Confirmed via a plain
			## current-flip regression scenario, far from any obstacle
			## (max_point_jitter=11.13 at the exact frame after a
			## current-reversal-triggered reseed).
			var sweep_expand: Vector3 = Vector3(
				clampf(maxf(absf(delta_a_local.x), absf(delta_b_local.x)), 0.0, MAX_SWEEP_EXPAND_METERS),
				clampf(maxf(absf(delta_a_local.y), absf(delta_b_local.y)), 0.0, MAX_SWEEP_EXPAND_METERS),
				clampf(maxf(absf(delta_a_local.z), absf(delta_b_local.z)), 0.0, MAX_SWEEP_EXPAND_METERS),
			)
			var expanded_half_extents: Vector3 = half_extents + sweep_expand + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)

			## tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS, not bare
			## tether_tube_radius -- see that constant's own comment for
			## why (a bare-tube-radius target reads as visible contact,
			## not clipping, but contact all the same).
			var result: Dictionary = _compute_segment_wrap_correction(seg_a_local, seg_b_local, expanded_half_extents, half_extents, tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS, segment_correction_ease_by_depth, SEGMENT_CORRECTION_EASE_DEPTH_METERS, member["is_plate_like"], member["thin_axis"], Vector3.ZERO)
			if not result["hit"]:
				continue

			## Item #6 -- see _compute_segment_wrap_correction's own
			## comment for why these two extra keys exist on its return.
			if member["is_plate_like"]:
				_live_wide_axis_vote_fraction_by_member[member["name"]] = result["wide_axis_a_vote_fraction"]
				_live_wide_axis_selected_side_by_member[member["name"]] = result["wide_axis_selected_side"]

			var correction_local: Vector3 = result["correction"]
			if correction_local.length() < 0.00001:
				break

			## TETHER_INVESTIGATION_LOG.md gap -- see _live_correction_
			## dominant_axis_by_member's own header comment above.
			var correction_dominant_axis: String = _ston_correction_dominant_axis(correction_local)
			_live_correction_dominant_axis_flip_by_member[member["name"]] = _live_prev_correction_dominant_axis_by_member.has(member["name"]) and String(_live_prev_correction_dominant_axis_by_member[member["name"]]) != correction_dominant_axis
			_live_correction_dominant_axis_by_member[member["name"]] = correction_dominant_axis
			_live_prev_correction_dominant_axis_by_member[member["name"]] = correction_dominant_axis

			if _tether_debug_logging:
				print("[EASED_PASS_DEBUG] seg=%d member_origin=%s correction_local=%s is_plate_like=%s" % [i, member_transform.origin, correction_local, member["is_plate_like"]])

			var correction_world: Vector3 = member_transform.basis * correction_local
			var correction_tms_local: Vector3 = global_transform.basis.inverse() * correction_world

			## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, live-play
			## Manifold "same member, nearly identical tether length, kink
			## severity swings wildly frame to frame" investigation): a
			## blind 50/50 split is the EXACT same undershoot b915313
			## already found and fixed for the safety pass below -- "each
			## endpoint, receiving only half, can still read as penetrating
			## on the very check this pass exists to guarantee against" --
			## except b915313 deliberately left THIS pass (the eased one)
			## untouched ("that pass's own segment-based, gradually-eased
			## behavior is untouched"), a conscious scope limit at the
			## time, not an oversight. Confirmed via a live headless repro
			## (--rope-test-incremental-payout, new mode this task,
			## stepping RovState.tether_length_meters by 0.1m at a
			## stationary Manifold-adjacent ROV): at tether_length=55.4m
			## point 25 sits genuinely INSIDE ManifoldStructure's
			## TopFrameCollision while its neighbor point 24 is comfortably
			## clear -- the 50/50 split handed point 25 only HALF of what
			## the segment's own closest-point math computed as necessary,
			## so it stayed penetrating every single frame indefinitely
			## (safety_pass_engaged_count climbing continuously, the same
			## "consistently undershoots by a fixed fraction" signature
			## b915313's own report already named), leaving the SAFETY
			## PASS's full, unconditional, un-eased correction as the ONLY
			## thing actually resolving point 25 -- a hard snap applied to
			## one isolated point while its neighbor sits untouched, the
			## visible kink. At tether_length=55.5m (0.1m more slack),
			## point 25's natural position happens to sit just OUTSIDE the
			## box instead, needing no correction at all -- confirmed via
			## point dumps this is a real, ROBUST threshold crossing (same
			## result whether reached by 60s of settling, a cold reseed, or
			## incremental refinement -- not history-dependent hysteresis,
			## a genuine non-monotonic response to a continuous slack
			## change), not solver noise. Not fixed by more resolution
			## either -- doubling ROPE_POINT_COUNT (tested, reverted)
			## still showed the same-shaped spike, worse if anything, since
			## the same absolute correction distance subtends a SHARPER
			## angle across shorter segments.
			##
			## Fix: weight the split by each endpoint's OWN penetration
			## depth (via the same _point_to_box_clearance already used
			## elsewhere in this file for exactly this point-vs-box
			## question) instead of a blind 50/50 -- a point that's
			## genuinely deep in the box gets most of the correction, a
			## point that isn't penetrating at all gets none, so a
			## genuinely isolated single-point penetration (like point 25
			## here) gets the FULL correction it needs from THIS pass
			## alone, matching what a next-frame safety-pass catch would
			## have forced anyway but arriving smoothly (eased, ramped by
			## depth) instead of as a sudden hard jump. Falls back to
			## 50/50 whenever neither endpoint's own point-test reads as
			## penetrating (both weights would be zero) -- same as before
			## for the ordinary "segment grazes the box but neither
			## discrete endpoint is inside it" case this split already
			## handled fine.
			var move_a: bool = i != 0
			var move_b: bool = (i + 1) != (ROPE_POINT_COUNT - 1)
			var clearance_a: Dictionary = _point_to_box_clearance(seg_a_local, expanded_half_extents)
			var clearance_b: Dictionary = _point_to_box_clearance(seg_b_local, expanded_half_extents)
			var depth_a: float = -clearance_a["clearance"] if clearance_a["penetrating"] else 0.0
			var depth_b: float = -clearance_b["clearance"] if clearance_b["penetrating"] else 0.0
			var total_depth: float = depth_a + depth_b
			var weight_a: float = depth_a / total_depth if total_depth > 0.00001 else 0.5
			var weight_b: float = 1.0 - weight_a
			if move_a and move_b:
				_rope_points[i] += correction_tms_local * weight_a
				_rope_points[i + 1] += correction_tms_local * weight_b
			elif move_a:
				_rope_points[i] += correction_tms_local
			elif move_b:
				_rope_points[i + 1] += correction_tms_local

			## First-hit early exit per segment -- same convention
			## _find_via_point already uses for the whole anchor-end
			## line, not a new design decision.
			break


## Hard-guarantee safety net (tether-hard-pivot, 2026-07-15 catch-up-
## rate investigation) -- called ONCE, at the true end of _simulate_rope(),
## after the entire substep/iteration loop above has already finished
## (see that call site's own comment). segment_correction_ease_by_depth's
## eased pass runs many times per frame (every iteration, every substep)
## and is deliberately gentle for shallow penetration to avoid a visual
## snap on ordinary, slower approaches -- confirmed via --rope-test-jitter
## that this is still not a hard guarantee: fast enough real player
## motion can leave a segment genuinely penetrating (not the cold-start-
## only transient the ORIGINAL hard-gate investigation found) at the
## point the frame's simulation stops. This pass re-tests the FRAME'S
## FINAL, SETTLED segments (no sweep/tunneling expansion -- there's
## nothing left to sweep across once the substeps are done) and applies
## the FULL, unescaped correction (ease=false) to anything still
## penetrating, guaranteeing the _rope_points this function publishes --
## the same array the HUD, renderer, and obstacle-clearance checks all
## read -- never has negative clearance, regardless of how fast anything
## moved this frame. In the ordinary/slow case the eased passes above
## have already fully resolved everything, so this finds nothing to do
## and is a no-op; it only ever actually corrects anything in exactly the
## case that would otherwise have been visible clipping. _safety_pass_engaged_count
## increments whenever it actually corrects a segment, so a test can tell
## "never needed it" apart from "needed it and it held."
## WRAP_SAFETY_PASS_MAX_ITERATIONS -- a single sweep over segments
## isn't enough on its own: a real regression run (dense Manifold post
## cluster -- 4 posts + the top frame this same task's own Task 1 just
## added, all close enough together to be simultaneous candidates for
## the same segment) showed a segment fixed against one member's box
## still left penetrating a DIFFERENT nearby member's box that the
## single pass's first-hit-then-break convention never got to test that
## same call -- confirmed via --tether-debug: _safety_pass_engaged_count
## climbed continuously (1491 engagements over a 20s run) while
## min_clearance_seen stayed negative the whole time, because each call
## resolved whichever conflict it happened to test first and left the
## other one for a LATER frame, never both within the same frame.
## Looping here, re-testing everything each pass until nothing needs
## correcting (or this cap), resolves multi-member conflicts within the
## SAME frame instead of shuffling them across frames. 6 is generous
## headroom above the largest realistic simultaneous-conflict count on
## any structure in this scene (4 posts + 1 top frame = 5) while still
## being a small, bounded, cheap loop in the common case, where it exits
## after the first pass finds nothing left to correct.
## RAISED from 6 to 20 (tether-hard-pivot, 2026-07-21, "Manifold tether
## visibly enters TopFrameCollision" investigation) once the SEGMENT-
## level check below was added to this same pass -- unlike the point
## check's one-shot full correction, the segment check's own closest-
## point-on-segment recomputes fresh each iteration (its target
## necessarily shifts as the segment's endpoints move), so it converges
## geometrically rather than in one shot: confirmed via
## [SEGMENT_SAFETY_DEBUG] at the exact Manifold repro this fix targets,
## the residual crossing shrank by roughly two-thirds each iteration
## (0.77m -> 0.26m -> 0.09m -> ...) but was still a measurable few
## millimeters short of zero after only 6. Still a small, bounded, cheap
## loop in the common (nothing-to-correct) case, where it exits
## immediately after the first pass finds nothing left to do -- the
## extra iterations only cost anything on the rare frames that actually
## need them, once per frame, not per substep.
const WRAP_SAFETY_PASS_MAX_ITERATIONS: int = 50

## Frame-easing for the margined-tier-only case (tether-taut-route-
## solver, 2026-07-31 shared-snap-pop investigation) -- prior diagnostic
## work (no code changed) confirmed the visible "pull to a side, jump
## into structure, re-align" pattern reported live is SHARED by both
## routers (identical whether NEW SOLVER -- LIVE or DEFAULT drives),
## because both feed the same _simulate_rope pipeline. Root cause:
## this pass's point-loop and segment-loop below (and
## _apply_structure_collision, separately -- see that function's own
## STRUCTURE_COLLISION_MARGIN_METERS comment for why it does NOT get
## the same treatment) applied their full correction unconditionally,
## in ONE step, the instant a point/segment was found penetrating the
## MARGINED box (half_extents + tether_tube_radius +
## ROPE_VISUAL_STANDOFF_METERS) -- correct (never lets the rope actually
## penetrate) but visible as a snap, since only the end-of-frame result
## is ever rendered.
##
## Fix: when a point/segment penetrates the MARGINED box but NOT the
## RAW box (half_extents + tether_tube_radius alone, no standoff -- the
## same distinction the raw-surface hard-safety-net pass below already
## draws), only this fraction of the correction is applied per real
## _simulate_rope() FRAME, not per safety_iteration -- easing is gated
## to at most once per point/segment per CALL (see
## margin_eased_points_this_call/margin_eased_segments_this_call below),
## otherwise the up-to-WRAP_SAFETY_PASS_MAX_ITERATIONS inner loop would
## simply re-apply the same eased step enough times to converge to the
## exact same one-frame snap this fix removes. The remaining distance
## carries over to next frame's call via _rope_points itself (a live
## instance field), producing a per-frame geometric decay instead of an
## instant jump.
##
## HARD SAFETY FLOOR, unconditional, never eased: any point/segment ALSO
## found penetrating the RAW box gets the FULL, immediate correction
## exactly as before this fix -- easing only ever applies to the buffer
## zone between the margined and raw box, never to a real crossing. The
## separate raw-surface pass at the true end of this function was
## already unconditional every frame and is left completely untouched,
## so it remains an independent backstop regardless of anything above.
##
## 0.35 chosen against ROPE_VISUAL_STANDOFF_METERS (0.15m, the entire
## width of the buffer this eases across): remaining penetration decays
## as (1-0.35)^n -- ~13% left after 5 frames, ~2% after 9 (roughly
## 80-150ms at 60Hz) -- a handful of frames rather than a perceptible
## multi-frame lag, while still small enough per step that no single
## frame's own motion reads as a snap.
const WRAP_SAFETY_MARGIN_EASE_FRACTION: float = 0.35

## BUG FOUND AND FIXED (tether-hard-pivot-autofix, 2026-07-20, TMS
## TopFrameCollision playtest-penetration investigation): this used to
## test each SEGMENT (the closest point ALONG the line between rope
## points i and i+1) and split the resulting correction 50/50 between
## the two discrete points -- but every clearance measurement in this
## codebase (this test harness's own _compute_obstacle_penetration,
## and _update_live_clearance's own per-frame HUD/log readout) tests
## the DISCRETE ROPE POINTS directly, never the interpolated segment
## between them. A 50/50 split only gives each endpoint HALF the
## correction the segment's own closest-point math computed as
## necessary -- for a segment whose closest-point-on-segment sits deep
## enough in a box that the FULL correction would just barely clear it,
## each individual endpoint, receiving only half, can still read as
## penetrating on the very check this pass exists to guarantee against.
## Confirmed via a live headless regression sweep: --rope-test-obstacle
## -target=topframe (TMS's own top plate) failed by -0.02m to -0.11m
## across FIVE different approach offsets (not just the already-
## disclosed dead-center-symmetric case), with safety_pass_engaged_count
## climbing continuously the whole run without ever reaching zero
## penetration -- the classic signature of a correction that
## consistently undershoots by a fixed fraction rather than one that's
## occasionally wrong. Fixed by testing and correcting each DISCRETE
## rope point directly (via the same _point_to_box_clearance/
## _closest_point_on_box_boundary_3d functions already used elsewhere
## in this file for exactly this kind of point-vs-box math) instead of
## a segment-then-split approximation -- the corrected point moves the
## FULL distance to clear the box, not half. This changes ONLY this
## last-resort safety pass, deliberately not
## _apply_segment_wrap_correction (the eased pass that runs every
## substep during ordinary, smooth motion) -- that pass's own segment-
## based, gradually-eased behavior is untouched, so normal-approach
## visual smoothness carries over exactly as before; only the rare
## case where the eased pass hasn't fully resolved something by frame
## end is affected, and only made MORE effective at the guarantee this
## function's own name already promises.
func _apply_wrap_safety_pass(candidates: Array[Dictionary]) -> void:
	if candidates.is_empty():
		return

	## STAGE 22 UPDATE: the STABLE per-frame escape-tie-break direction
	## this comment used to compute here (shared by all three loops
	## below) is HISTORICAL -- each loop now computes its own dense
	## wide-axis vote from its own local segment/window (see
	## _ston_wide_axis_vote_fraction's own header comment), so there is
	## no shared per-call direction left to compute once here.

	var engaged_this_call: bool = false
	## Tug-of-war fix (tether-hard-pivot, 2026-07-21, "PostBackLeft/
	## PostBackRight breach stuck at 0.1277m clearance indefinitely"
	## investigation) -- see this same function's segment-loop comment
	## below for the full root-cause story. Deliberately persists across
	## ALL safety_iterations of this one call (reset once here, NOT
	## per-iteration) -- index i holds a Dictionary mapping
	## member["name"] -> the MOST RECENT correction_local Vector3 the
	## POINT loop has applied to _rope_points[i] against that member,
	## from whichever iteration last touched it. An earlier version of
	## this fix reset this map every iteration, which only suppressed a
	## conflicting segment correction in the EXACT SAME iteration a point
	## correction fired -- confirmed via live debug output that this
	## left a destructive 2-iteration oscillation completely intact: the
	## point correction resolves point i's OWN penetration in iteration N
	## (so the point loop has nothing left to fix there in iteration
	## N+1), but the segment loop's own independent, still-contradictory
	## pull -- now unopposed since there's no "this iteration" point
	## correction to compare against -- reapplies in iteration N+1 anyway
	## and undoes the fix, reintroducing the exact same penetration for
	## the point loop to "fix" again in N+2, forever. Persisting the
	## record for the whole safety pass (not just one iteration) is what
	## actually breaks that cycle: the segment loop keeps deferring to
	## whichever direction the point loop most recently established for
	## that same point/member pair, for the rest of THIS frame's safety
	## pass, however many iterations that takes.
	var point_corrections_this_iteration: Array[Dictionary] = []
	point_corrections_this_iteration.resize(ROPE_POINT_COUNT)
	for i in range(ROPE_POINT_COUNT):
		point_corrections_this_iteration[i] = {}
	## WRAP_SAFETY_MARGIN_EASE_FRACTION's own comment (above this
	## function): gates margin-only easing to at most once per
	## point/segment per CALL (i.e. per real frame), keyed by point
	## index / segment start-index respectively -- reset once here, NOT
	## per-safety_iteration, same "persist for the whole pass" reasoning
	## point_corrections_this_iteration already uses above, just for a
	## different purpose (rate-limiting the ease, not conflict
	## direction).
	var margin_eased_points_this_call: Dictionary = {}
	var margin_eased_segments_this_call: Dictionary = {}
	for safety_iteration in range(WRAP_SAFETY_PASS_MAX_ITERATIONS):
		var corrected_this_iteration: bool = false
		## Anchor (0) and end (ROPE_POINT_COUNT-1) excluded -- pinned,
		## never move, same range(1, size-1) convention every clearance
		## check in this codebase already uses for exactly that reason.
		for i in range(1, ROPE_POINT_COUNT - 1):
			var point_world: Vector3 = global_transform * _rope_points[i]

			for member in candidates:
				var member_transform: Transform3D = member["transform"]
				var member_transform_inverse: Transform3D = member["transform_inverse"]
				var half_extents: Vector3 = member["half_extents"]
				## Margined by tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS
				## -- the SAME clearance target _compute_segment_wrap_correction's
				## own margined_half_extents now uses (see that constant's
				## own comment), so this pass's idea of "clear" matches
				## the eased pass's idea of "clear" exactly, not a
				## stricter or looser standard.
				var margined_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)

				var point_local: Vector3 = member_transform_inverse * point_world
				var clearance_result: Dictionary = _point_to_box_clearance(point_local, margined_half_extents)
				if not clearance_result["penetrating"]:
					continue

				## STAGE 22 UPDATE: dense wide-axis vote over a LOCAL
				## window around this point instead of a shared per-
				## member direction (see _ston_wide_axis_vote_fraction's
				## own header comment). Window built from this point's own
				## two rope-curve neighbors (i-1/i+1, always valid indices
				## since this loop's own range excludes the true anchor/
				## end) transformed into this member's local space, then
				## bounded to within this box's own largest half-extent of
				## point_local on each side -- sampling further than the
				## box's own size away can't add any information about
				## which side of THIS box is locally shorter, only dilute
				## the vote with irrelevant far-away samples.
				var window_radius: float = maxf(maxf(half_extents.x, half_extents.y), half_extents.z)
				var prev_local: Vector3 = member_transform_inverse * (global_transform * _rope_points[i - 1])
				var next_local: Vector3 = member_transform_inverse * (global_transform * _rope_points[i + 1])
				var dist_to_prev: float = point_local.distance_to(prev_local)
				var dist_to_next: float = point_local.distance_to(next_local)
				var window_a_local: Vector3 = point_local.lerp(prev_local, minf(1.0, window_radius / maxf(dist_to_prev, 0.000001)))
				var window_b_local: Vector3 = point_local.lerp(next_local, minf(1.0, window_radius / maxf(dist_to_next, 0.000001)))
				var wide_axis_a_vote_fraction: float = -1.0
				if member["is_plate_like"]:
					wide_axis_a_vote_fraction = _ston_wide_axis_vote_fraction(window_a_local, window_b_local, margined_half_extents, member["thin_axis"])
				var via_local: Vector3 = _closest_point_on_box_boundary_3d(point_local, margined_half_extents, member["is_plate_like"], member["thin_axis"], Vector3.ZERO, wide_axis_a_vote_fraction)
				## Item #6 -- see _live_wide_axis_vote_fraction_by_member's
				## own header comment for why this is stashed here (this is
				## the LIVE rope's own point-loop, unlike the near-identical
				## block in _apply_wrap_correction_to_curve below, which
				## operates on the reference curve and is deliberately left
				## unstashed -- the HUD wants what's actually rendered).
				if member["is_plate_like"]:
					_live_wide_axis_vote_fraction_by_member[member["name"]] = wide_axis_a_vote_fraction
					_live_wide_axis_selected_side_by_member[member["name"]] = _ston_wide_axis_selected_side(point_local, margined_half_extents, true, member["thin_axis"], wide_axis_a_vote_fraction)
				var correction_local: Vector3 = via_local - point_local
				if correction_local.length() < 0.00001:
					continue

				## TETHER_INVESTIGATION_LOG.md gap -- see _live_correction_
				## dominant_axis_by_member's own header comment (near the
				## wide_axis_a_vote_fraction dicts above).
				var correction_dominant_axis: String = _ston_correction_dominant_axis(correction_local)
				_live_correction_dominant_axis_flip_by_member[member["name"]] = _live_prev_correction_dominant_axis_by_member.has(member["name"]) and String(_live_prev_correction_dominant_axis_by_member[member["name"]]) != correction_dominant_axis
				_live_correction_dominant_axis_by_member[member["name"]] = correction_dominant_axis
				_live_prev_correction_dominant_axis_by_member[member["name"]] = correction_dominant_axis

				## WRAP_SAFETY_MARGIN_EASE_FRACTION's own comment: only
				## ease when this point is NOT also inside the RAW box
				## (half_extents + tether_tube_radius, no standoff) --
				## a genuine raw-surface penetration still gets the FULL,
				## unconditional correction below, exactly as before this
				## fix. Margin-only case is further gated to at most one
				## eased step per point per CALL (this pass runs once per
				## real frame; letting the up-to-50-iteration inner loop
				## re-ease the same point repeatedly would just reconverge
				## to the same one-frame snap).
				var raw_half_extents: Vector3 = half_extents + Vector3.ONE * tether_tube_radius
				var point_in_raw_box: bool = _point_to_box_clearance(point_local, raw_half_extents)["penetrating"]
				if not point_in_raw_box:
					if margin_eased_points_this_call.has(i):
						continue
					correction_local *= WRAP_SAFETY_MARGIN_EASE_FRACTION
					margin_eased_points_this_call[i] = true

				if _tether_debug_logging:
					print("[SAFETY_PASS_DEBUG] safety_iter=%d point=%d member_origin=%s correction_local=%s is_plate_like=%s" % [safety_iteration, i, member_transform.origin, correction_local, member["is_plate_like"]])

				var correction_world: Vector3 = member_transform.basis * correction_local
				var correction_tms_local: Vector3 = global_transform.basis.inverse() * correction_world

				## FULL correction to this one point -- no 50/50 split
				## (see this function's own header comment for why the
				## old split undermined the exact guarantee this pass
				## exists to provide). Refresh point_world so a second
				## candidate member (a real, if rare, possibility right
				## at a post/top-frame junction) tests this point's
				## NEW position, not its stale pre-correction one.
				_rope_points[i] += correction_tms_local
				point_world = global_transform * _rope_points[i]
				engaged_this_call = true
				corrected_this_iteration = true
				## Recorded in MEMBER-local space (the same frame the
				## segment loop below computes its own seg_correction_local
				## in, for the same member) -- see this function's own
				## point_corrections_this_iteration comment and the segment
				## loop's conflict check right below for why.
				point_corrections_this_iteration[i][member["name"]] = correction_local

		## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, live-play
		## "Manifold tether visibly enters TopFrameCollision despite
		## WRAP: ACTIVE, positive clearance, ROUTE > STRAIGHT" investigation).
		## The per-POINT loop above only ever asks "is this DISCRETE rope
		## point inside the box" -- it has no idea whether the STRAIGHT
		## LINE between two individually-clear points still cuts through
		## the box's interior somewhere in between. Confirmed via a live
		## point dump at Manifold's own reported repro (offset
		## 0,-21.5,-38.85, TopFrameCollision): two adjacent points ~1.7-1.8m
		## apart (TMS's own equivalent points sit ~0.25m apart over its
		## much shorter route, never triggering this) both individually
		## cleared the margined box on the axis nearest their own
		## position, yet the segment between them, parametrized and
		## checked by hand, passes through the box's actual volume at
		## t~0.4 along its length -- exactly the kind of coarse-
		## discretization "tunneling" a purely per-point test can never
		## catch, however hard-guaranteed that per-point test itself is.
		## This is a real, independent gap from the eased pass's own
		## segment-vs-box check (_compute_segment_wrap_correction,
		## _apply_segment_wrap_correction) -- that pass DOES test
		## segments, but its correction is depth-EASED (deliberately, for
		## smooth ordinary motion) and split between endpoints, so a
		## shallow, corner-clipping crossing like this one can converge
		## to a small, incomplete nudge every frame without ever fully
		## resolving -- and nothing downstream ever re-checks the
		## SEGMENT itself with a hard, unconditional guarantee, unlike
		## the discrete-point case b915313 already covers. Fixed by
		## giving this pass -- the one place in the file already
		## documented as "the true last word... hard guarantee" -- its
		## own segment-vs-box check, using the exact same
		## _segment_intersects_box slab test and _closest_point_on_box_
		## boundary_3d/path-direction tie-break as everywhere else in
		## this file, with the FULL (not eased, not blindly 50/50-split)
		## correction distributed between the segment's two endpoints
		## weighted by which one is closer to the actual crossing point
		## along the segment -- so the endpoint nearer the obstacle does
		## most of the work of clearing it, rather than an arbitrary or
		## blind split. Deliberately scoped to ONLY this last-resort
		## pass, same "leave the eased pass's own smooth, ongoing
		## behavior untouched" precedent b915313 already set for the
		## point-level fix.
		for i in range(0, ROPE_POINT_COUNT - 1):
			var seg_a_local_tms: Vector3 = _rope_points[i]
			var seg_b_local_tms: Vector3 = _rope_points[i + 1]
			var seg_a_world: Vector3 = global_transform * seg_a_local_tms
			var seg_b_world: Vector3 = global_transform * seg_b_local_tms

			for member in candidates:
				var seg_member_transform: Transform3D = member["transform"]
				var seg_member_transform_inverse: Transform3D = member["transform_inverse"]
				var seg_half_extents: Vector3 = member["half_extents"]
				var seg_margined_half_extents: Vector3 = seg_half_extents + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)

				var seg_a_local: Vector3 = seg_member_transform_inverse * seg_a_world
				var seg_b_local: Vector3 = seg_member_transform_inverse * seg_b_world

				var seg_hit: Dictionary = _segment_intersects_box(seg_a_local, seg_b_local, -seg_margined_half_extents, seg_margined_half_extents)
				if not seg_hit["hit"]:
					continue

				var seg_dir_local: Vector3 = seg_b_local - seg_a_local
				var t_min: float = seg_hit["t_min"]
				var t_max: float = seg_hit["t_max"]
				if t_max - t_min < WRAP_MIN_T_RANGE:
					var mid: float = (t_min + t_max) * 0.5
					t_min = clampf(mid - WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
					t_max = clampf(mid + WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
				var t_closest: float = clampf((-seg_a_local).dot(seg_dir_local) / maxf(seg_dir_local.length_squared(), 0.000001), t_min, t_max)
				var closest_on_segment_local: Vector3 = seg_a_local + seg_dir_local * t_closest

				## STAGE 22 UPDATE: dense wide-axis vote over the SAME
				## [t_min,t_max] widened overlap interval already
				## established above (see _ston_wide_axis_vote_fraction's
				## own header comment), same rationale as the point-loop
				## above's window -- NOT seg_dir_local (this segment's own
				## direction, still used above for t_closest, which is
				## genuinely per-segment math).
				var seg_wide_axis_a_vote_fraction: float = -1.0
				if member["is_plate_like"]:
					seg_wide_axis_a_vote_fraction = _ston_wide_axis_vote_fraction(seg_a_local + seg_dir_local * t_min, seg_a_local + seg_dir_local * t_max, seg_margined_half_extents, member["thin_axis"])
				var seg_via_local: Vector3 = _closest_point_on_box_boundary_3d(closest_on_segment_local, seg_margined_half_extents, member["is_plate_like"], member["thin_axis"], Vector3.ZERO, seg_wide_axis_a_vote_fraction)
				## Item #6 -- see _live_wide_axis_vote_fraction_by_member's
				## own header comment for why this is stashed here.
				if member["is_plate_like"]:
					_live_wide_axis_vote_fraction_by_member[member["name"]] = seg_wide_axis_a_vote_fraction
					_live_wide_axis_selected_side_by_member[member["name"]] = _ston_wide_axis_selected_side(closest_on_segment_local, seg_margined_half_extents, true, member["thin_axis"], seg_wide_axis_a_vote_fraction)
				var seg_correction_local: Vector3 = seg_via_local - closest_on_segment_local
				if seg_correction_local.length() < 0.00001:
					continue

				## TETHER_INVESTIGATION_LOG.md gap -- see _live_correction_
				## dominant_axis_by_member's own header comment (near the
				## wide_axis_a_vote_fraction dicts above).
				var seg_correction_dominant_axis: String = _ston_correction_dominant_axis(seg_correction_local)
				_live_correction_dominant_axis_flip_by_member[member["name"]] = _live_prev_correction_dominant_axis_by_member.has(member["name"]) and String(_live_prev_correction_dominant_axis_by_member[member["name"]]) != seg_correction_dominant_axis
				_live_correction_dominant_axis_by_member[member["name"]] = seg_correction_dominant_axis
				_live_prev_correction_dominant_axis_by_member[member["name"]] = seg_correction_dominant_axis

				## WRAP_SAFETY_MARGIN_EASE_FRACTION's own comment (point-
				## loop above): same margined-vs-raw distinction, applied
				## to this segment instead of a discrete point. A segment
				## also crossing the RAW box (seg_half_extents +
				## tether_tube_radius, no standoff) still gets the FULL
				## correction below, unconditional, exactly as before this
				## fix -- easing only ever covers the margin-only case,
				## gated to one eased step per segment (keyed by i) per
				## CALL.
				var seg_raw_half_extents: Vector3 = seg_half_extents + Vector3.ONE * tether_tube_radius
				var seg_in_raw_box: bool = _segment_intersects_box(seg_a_local, seg_b_local, -seg_raw_half_extents, seg_raw_half_extents)["hit"]
				if not seg_in_raw_box:
					if margin_eased_segments_this_call.has(i):
						continue
					seg_correction_local *= WRAP_SAFETY_MARGIN_EASE_FRACTION
					margin_eased_segments_this_call[i] = true

				## Same-member direction-conflict guard (tether-hard-pivot,
				## 2026-07-21, "PostBackLeft/PostBackRight breach stuck at
				## 0.1277m clearance indefinitely, 51.7deg kink frozen for
				## 12+ real seconds" investigation). Root cause, confirmed
				## via [SAFETY_PASS_DEBUG]/[SEGMENT_SAFETY_DEBUG]: in a
				## tight multi-post corridor (Manifold's front/back post
				## pairs, only 2.8m apart), a segment can span from sitting
				## near ONE post to near its NEIGHBOR, crossing that post's
				## own center-plane along the way -- so this segment's own
				## t_closest-selected "closest point on the segment" can
				## land on the OPPOSITE side of the post's center from
				## where one of its own ENDPOINTS actually sits, making
				## this segment's correction and the POINT-level correction
				## already established for that endpoint against the SAME
				## member (see point_corrections_this_iteration above --
				## a running record for the whole safety pass, not just one
				## iteration; an earlier same-iteration-only version left a
				## destructive 2-iteration oscillation fully intact) point
				## in flatly opposite directions. Applying both anyway
				## produces a genuine, confirmed DIVERGING tug-of-war (both
				## corrections' magnitudes were observed GROWING iteration
				## over iteration), which the 50-iteration budget can never
				## resolve -- confirmed stuck at max_kink_angle_deg=51.6/
				## clearance=0.1277 for 12+ real seconds, safety_pass_
				## engaged_count still climbing the whole time (it WAS
				## doing work every frame, just never net-converging).
				## Fixed by deferring to the POINT-level correction (it's
				## anchored to the endpoint's own real, unambiguous
				## position, not an interpolated segment point that can
				## drift across a center-plane crossing): an endpoint with
				## an on-record point-level hit against this same member
				## whose correction disagrees in direction (negative dot
				## product) with THIS segment correction does not get moved
				## by it -- its share redirects to the OTHER endpoint
				## instead (see the weight logic below), same as a true
				## anchor/end endpoint's own share redirecting rather than
				## being lost. conflict_a/conflict_b are tracked SEPARATELY
				## per endpoint, not collapsed into one bool -- an earlier
				## version skipped the WHOLE segment correction on any
				## single-endpoint conflict, which stopped the oscillation
				## but silently reopened 7dc379a's own tunneling-catch
				## guarantee (confirmed via a from-scratch Python segment-
				## vs-RAW-box check: the segment could still thread through
				## a post's real, unmargined volume at an interior point
				## even after both endpoints individually cleared it,
				## because the non-conflicting endpoint never got its own
				## share of the correction that would have reshaped the
				## segment's interior). Only when BOTH endpoints conflict
				## does this segment's correction get skipped entirely this
				## iteration (nothing safe left to redirect to) -- an
				## ordinary segment hit with no point-level correction on
				## record for either endpoint against this member (the
				## normal tunneling-catch case 7dc379a added this whole
				## segment loop for) is completely unaffected. See the
				## raw-surface hard-safety-net pass right after this whole
				## candidates loop for the remaining gap
				## this conflict-redirect fix alone doesn't close -- two
				## posts only 2.8m apart, one rope point between them, can
				## still leave that ONE point's two segments individually
				## satisfying their own margined-box targets while jointly
				## threading through a few centimeters of one post's real
				## (unmargined) volume, since a single point has only one
				## position to satisfy two competing nearby-obstacle
				## constraints from.
				var conflict_a: bool = false
				if point_corrections_this_iteration[i].has(member["name"]):
					var prior_a: Vector3 = point_corrections_this_iteration[i][member["name"]]
					if prior_a.dot(seg_correction_local) < 0.0:
						conflict_a = true
				var conflict_b: bool = false
				if point_corrections_this_iteration[i + 1].has(member["name"]):
					var prior_b: Vector3 = point_corrections_this_iteration[i + 1][member["name"]]
					if prior_b.dot(seg_correction_local) < 0.0:
						conflict_b = true
				if conflict_a and conflict_b:
					if _tether_debug_logging:
						print("[SEGMENT_SAFETY_CONFLICT_DEBUG] safety_iter=%d seg=%d member_origin=%s seg_correction_local=%s skipped (disagrees with same-member point-level correction on BOTH endpoints)" % [safety_iteration, i, seg_member_transform.origin, seg_correction_local])
					continue

				if _tether_debug_logging:
					print("[SEGMENT_SAFETY_DEBUG] safety_iter=%d seg=%d t_closest=%.3f member_origin=%s correction_local=%s is_plate_like=%s conflict_a=%s conflict_b=%s" % [safety_iteration, i, t_closest, seg_member_transform.origin, seg_correction_local, member["is_plate_like"], conflict_a, conflict_b])

				var seg_correction_world: Vector3 = seg_member_transform.basis * seg_correction_local
				var seg_correction_tms_local: Vector3 = global_transform.basis.inverse() * seg_correction_world

				## Weighted by proximity to the crossing point along the
				## segment (1-t_closest for point i, t_closest for point
				## i+1) rather than a blind 50/50 -- the endpoint NEARER
				## the actual crossing does most of the work of clearing
				## it, same "don't starve whichever end actually needs
				## it" principle as the point-level fix's own penetration-
				## depth weighting above, just weighted by position along
				## the segment instead of by depth (there's only one
				## shared crossing point here, not two independent
				## penetration depths to compare). A true anchor/end
				## endpoint (index 0 or ROPE_POINT_COUNT-1) never moves,
				## same convention every other pass in this file uses --
				## its share goes to the other endpoint instead of being
				## lost, exactly like the eased pass's own split. A
				## conflicting endpoint (conflict_a/conflict_b above) is
				## treated the same way -- not movable THIS correction, its
				## share redirected to the other endpoint instead of lost.
				var move_seg_a: bool = i != 0 and not conflict_a
				var move_seg_b: bool = (i + 1) != (ROPE_POINT_COUNT - 1) and not conflict_b
				var weight_b: float = clampf(t_closest, 0.0, 1.0)
				var weight_a: float = 1.0 - weight_b
				if move_seg_a and move_seg_b:
					_rope_points[i] += seg_correction_tms_local * weight_a
					_rope_points[i + 1] += seg_correction_tms_local * weight_b
				elif move_seg_a:
					_rope_points[i] += seg_correction_tms_local
				elif move_seg_b:
					_rope_points[i + 1] += seg_correction_tms_local

				seg_a_world = global_transform * _rope_points[i]
				seg_b_world = global_transform * _rope_points[i + 1]
				engaged_this_call = true
				corrected_this_iteration = true

			## Raw-surface hard safety net (tether-hard-pivot, 2026-07-21,
			## same investigation as the conflict-redirect fix right above
			## -- see that fix's own comment for the RAW_SURFACE_SAFETY_
			## MARGIN_METERS forward-reference). Two posts only 2.8m apart
			## with a single rope point between them can leave that ONE
			## point genuinely unable to satisfy BOTH neighbors' full
			## margined (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)
			## standoff at once -- confirmed via a from-scratch Python
			## worst-penetration scan of the settled shape that even after
			## the conflict-redirect fix above, one segment still dipped
			## up to 0.1176m INTO a post's real, unmargined volume (the
			## solid geometry a player actually sees), while the other
			## stayed a comfortably small 0.0109m in. The margined-box
			## correction above is doing real, necessary work reshaping
			## the wider standoff zone, but the CONFLICT-REDIRECT weight
			## split it depends on isn't guaranteed to fully clear the
			## much smaller real surface every time two obstacles compete
			## for the same one or two points between them.
			## Standing mandate for this whole investigation is "actually
			## solved, not reduced" -- reducing the aesthetic 0.20m
			## standoff to whatever an ultra-tight corridor can spare is
			## an acceptable trade; the tether visibly passing THROUGH
			## real structure geometry is not, under any circumstance.
			## So this second, independent pass re-tests the (now
			## possibly already-corrected) segment against a MUCH
			## smaller box -- real half_extents plus bare tether_tube_
			## radius only, no ROPE_VISUAL_STANDOFF_METERS -- and if it
			## still hits, pushes to clear THAT surface unconditionally,
			## no conflict-tracking needed: the real gap between two
			## raw post volumes (2.8m apart, 0.3m wide each -- 2.5m clear)
			## is wider than the gap between their MARGINED volumes
			## (2.1m clear), so a correction aimed at the smaller,
			## nearer boundary has strictly more room to avoid the same
			## kind of cross-obstacle contradiction the margined pass
			## can run into. Deliberately scoped to a hard floor
			## (tube_radius alone, not the full standoff) -- this is a
			## last-resort "never actually clip through geometry"
			## guarantee, not a replacement for the margined pass's own
			## "keep a comfortable, visible gap" target above it.
			for member in candidates:
				var raw_member_transform: Transform3D = member["transform"]
				var raw_member_transform_inverse: Transform3D = member["transform_inverse"]
				var raw_half_extents: Vector3 = member["half_extents"] + Vector3.ONE * tether_tube_radius

				var raw_seg_a_local: Vector3 = raw_member_transform_inverse * seg_a_world
				var raw_seg_b_local: Vector3 = raw_member_transform_inverse * seg_b_world

				var raw_hit: Dictionary = _segment_intersects_box(raw_seg_a_local, raw_seg_b_local, -raw_half_extents, raw_half_extents)
				if not raw_hit["hit"]:
					continue

				var raw_dir_local: Vector3 = raw_seg_b_local - raw_seg_a_local
				var raw_t_min: float = raw_hit["t_min"]
				var raw_t_max: float = raw_hit["t_max"]
				if raw_t_max - raw_t_min < WRAP_MIN_T_RANGE:
					var raw_mid: float = (raw_t_min + raw_t_max) * 0.5
					raw_t_min = clampf(raw_mid - WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
					raw_t_max = clampf(raw_mid + WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
				## Midpoint of the confirmed [t_min, t_max] hit interval --
				## deliberately NOT the margined pass's own "closest point
				## to box origin, clamped to [t_min,t_max]" formula (see
				## this whole pass's own comment above for why it exists).
				## Confirmed via a temporary debug trace that the origin-
				## closest formula frequently clamps to EXACTLY t_min or
				## t_max for this much smaller box -- t_min/t_max are BY
				## DEFINITION where the slab test found the segment
				## crossing the box's own boundary plane, so landing
				## exactly there computes a correction of exactly zero
				## (already "at" the surface), even though the segment's
				## true deepest interior point (anywhere strictly between
				## t_min and t_max) is still genuinely penetrating. The
				## midpoint is guaranteed strictly inside the confirmed-hit
				## interval (never at either edge), so it always
				## corresponds to a genuinely interior, non-zero-correction
				## point whenever a hit exists.
				var raw_t_closest: float = (raw_t_min + raw_t_max) * 0.5
				var raw_closest_on_segment_local: Vector3 = raw_seg_a_local + raw_dir_local * raw_t_closest

				## STAGE 22 UPDATE: dense wide-axis vote over the SAME
				## [raw_t_min,raw_t_max] confirmed-hit interval already
				## established above (see _ston_wide_axis_vote_fraction's
				## own header comment) -- raw_dir_local itself (this
				## segment's own direction) is still used above for
				## raw_t_closest, genuinely per-segment math; only the
				## tie-break argument changes. SAFETY NOTE: this is the
				## "true last word... hard guarantee" pass -- the vote
				## fraction only decides WHICH of the two already-boundary-
				## safe candidate constructions inside _closest_point_on_
				## box_boundary_3d gets used (see that function's own
				## SAFETY CONSTRAINT comment), never synthesizes a new,
				## unverified position, so this pass's own guarantee that
				## raw_via_local always lands exactly on the box's real
				## surface is unchanged by this update.
				var raw_wide_axis_a_vote_fraction: float = -1.0
				if member["is_plate_like"]:
					raw_wide_axis_a_vote_fraction = _ston_wide_axis_vote_fraction(raw_seg_a_local + raw_dir_local * raw_t_min, raw_seg_a_local + raw_dir_local * raw_t_max, raw_half_extents, member["thin_axis"])
				var raw_via_local: Vector3 = _closest_point_on_box_boundary_3d(raw_closest_on_segment_local, raw_half_extents, member["is_plate_like"], member["thin_axis"], Vector3.ZERO, raw_wide_axis_a_vote_fraction)
				## Item #6 -- see _live_wide_axis_vote_fraction_by_member's
				## own header comment for why this is stashed here (this is
				## the "true last word... hard guarantee" pass, so it runs
				## last among the three _apply_wrap_safety_pass loops and
				## its own reading wins the last-write-wins convention that
				## comment describes for a member touched by more than one
				## loop this frame).
				if member["is_plate_like"]:
					_live_wide_axis_vote_fraction_by_member[member["name"]] = raw_wide_axis_a_vote_fraction
					_live_wide_axis_selected_side_by_member[member["name"]] = _ston_wide_axis_selected_side(raw_closest_on_segment_local, raw_half_extents, true, member["thin_axis"], raw_wide_axis_a_vote_fraction)
				var raw_correction_local: Vector3 = raw_via_local - raw_closest_on_segment_local
				if raw_correction_local.length() < 0.00001:
					continue

				## TETHER_INVESTIGATION_LOG.md gap -- see _live_correction_
				## dominant_axis_by_member's own header comment (near the
				## wide_axis_a_vote_fraction dicts above). Runs last among
				## the three _apply_wrap_safety_pass loops, so its own
				## reading wins the same last-write-wins convention that
				## comment describes.
				var raw_correction_dominant_axis: String = _ston_correction_dominant_axis(raw_correction_local)
				_live_correction_dominant_axis_flip_by_member[member["name"]] = _live_prev_correction_dominant_axis_by_member.has(member["name"]) and String(_live_prev_correction_dominant_axis_by_member[member["name"]]) != raw_correction_dominant_axis
				_live_correction_dominant_axis_by_member[member["name"]] = raw_correction_dominant_axis
				_live_prev_correction_dominant_axis_by_member[member["name"]] = raw_correction_dominant_axis

				if _tether_debug_logging:
					print("[SEGMENT_RAW_SAFETY_DEBUG] safety_iter=%d seg=%d t_closest=%.3f member_origin=%s correction_local=%s" % [safety_iteration, i, raw_t_closest, raw_member_transform.origin, raw_correction_local])

				var raw_correction_world: Vector3 = raw_member_transform.basis * raw_correction_local
				var raw_correction_tms_local: Vector3 = global_transform.basis.inverse() * raw_correction_world

				var raw_move_a: bool = i != 0
				var raw_move_b: bool = (i + 1) != (ROPE_POINT_COUNT - 1)
				var raw_weight_b: float = clampf(raw_t_closest, 0.0, 1.0)
				var raw_weight_a: float = 1.0 - raw_weight_b
				if raw_move_a and raw_move_b:
					_rope_points[i] += raw_correction_tms_local * raw_weight_a
					_rope_points[i + 1] += raw_correction_tms_local * raw_weight_b
				elif raw_move_a:
					_rope_points[i] += raw_correction_tms_local
				elif raw_move_b:
					_rope_points[i + 1] += raw_correction_tms_local

				seg_a_world = global_transform * _rope_points[i]
				seg_b_world = global_transform * _rope_points[i + 1]
				engaged_this_call = true
				corrected_this_iteration = true

		if not corrected_this_iteration:
			break

	if engaged_this_call:
		_safety_pass_engaged_count += 1


## Obstacle-clearance correction applied to the REFERENCE CURVE itself
## (tether-hard-pivot, 2026-07-21) -- see reference_curve's own call-site
## comment in _simulate_rope for the full root-cause investigation this
## fixes. Deliberately near-identical in shape to _apply_wrap_safety_
## pass right above (same per-point test, same margin, same path-
## direction-aware tie-break) -- this is the SAME "is this point
## actually clear of every candidate member" question, just asked of a
## freshly-solved catenary curve instead of the live, physically-
## simulated rope points. Takes and returns a plain PackedVector3Array
## (GDScript's Packed*Array has value semantics, so mutating a
## parameter in place would not be visible to the caller) rather than
## mutating _rope_points directly, since reference_curve is a local,
## not the instance's own live chain.
##
## A handful of iterations (WRAP_SAFETY_PASS_MAX_ITERATIONS, the same
## cap the live safety pass already uses) so a point straddling two
## candidate members' margins (a real, if rare, possibility right at a
## post/top-frame junction) can settle against both rather than only
## whichever is tested first -- this runs ONCE per frame (see
## reference_curve's own "computed once, not per substep/iteration"
## cost reasoning), so paying for a few extra iterations here is cheap
## relative to the 16-iteration live correction budget it protects.
func _apply_wrap_correction_to_curve(curve: PackedVector3Array, candidates: Array[Dictionary]) -> PackedVector3Array:
	if candidates.is_empty():
		return curve

	## STAGE 22 UPDATE: the STABLE per-frame escape-tie-break direction
	## this comment used to compute here is HISTORICAL -- the point loop
	## below now computes its own dense wide-axis vote from a local
	## window around each point instead (see _ston_wide_axis_vote_
	## fraction's own header comment and _apply_wrap_safety_pass's own
	## identical point-loop update), so there is no shared per-call
	## direction left to compute once here.

	for correction_iteration in range(WRAP_SAFETY_PASS_MAX_ITERATIONS):
		var corrected_this_iteration: bool = false
		## Anchor (0) and end (curve.size()-1) excluded -- pinned, same
		## convention every clearance check in this file already uses.
		for i in range(1, curve.size() - 1):
			var point_world: Vector3 = global_transform * curve[i]

			for member in candidates:
				var member_transform: Transform3D = member["transform"]
				var member_transform_inverse: Transform3D = member["transform_inverse"]
				var half_extents: Vector3 = member["half_extents"]
				var margined_half_extents: Vector3 = half_extents + Vector3.ONE * (tether_tube_radius + ROPE_VISUAL_STANDOFF_METERS)

				var point_local: Vector3 = member_transform_inverse * point_world
				var clearance_result: Dictionary = _point_to_box_clearance(point_local, margined_half_extents)
				if not clearance_result["penetrating"]:
					continue

				## STAGE 22 UPDATE: dense wide-axis vote over a local
				## window built from this point's own two curve
				## neighbors (i-1/i+1, always valid indices for this
				## loop's own range), bounded to this box's own largest
				## half-extent -- identical construction and rationale to
				## _apply_wrap_safety_pass's own point-loop update (see
				## that loop's own comment).
				var window_radius: float = maxf(maxf(half_extents.x, half_extents.y), half_extents.z)
				var prev_local: Vector3 = member_transform_inverse * (global_transform * curve[i - 1])
				var next_local: Vector3 = member_transform_inverse * (global_transform * curve[i + 1])
				var dist_to_prev: float = point_local.distance_to(prev_local)
				var dist_to_next: float = point_local.distance_to(next_local)
				var window_a_local: Vector3 = point_local.lerp(prev_local, minf(1.0, window_radius / maxf(dist_to_prev, 0.000001)))
				var window_b_local: Vector3 = point_local.lerp(next_local, minf(1.0, window_radius / maxf(dist_to_next, 0.000001)))
				var wide_axis_a_vote_fraction: float = -1.0
				if member["is_plate_like"]:
					wide_axis_a_vote_fraction = _ston_wide_axis_vote_fraction(window_a_local, window_b_local, margined_half_extents, member["thin_axis"])
				var via_local: Vector3 = _closest_point_on_box_boundary_3d(point_local, margined_half_extents, member["is_plate_like"], member["thin_axis"], Vector3.ZERO, wide_axis_a_vote_fraction)
				var correction_local: Vector3 = via_local - point_local
				if correction_local.length() < 0.00001:
					continue

				var correction_world: Vector3 = member_transform.basis * correction_local
				var correction_tms_local: Vector3 = global_transform.basis.inverse() * correction_world

				curve[i] += correction_tms_local
				point_world = global_transform * curve[i]
				corrected_this_iteration = true
				if _tether_debug_logging:
					print("[REFCURVE_DEBUG] iter=%d point=%d member_origin=%s correction_local=%s new_curve_point=%s" % [correction_iteration, i, member_transform.origin, correction_local, curve[i]])

		if not corrected_this_iteration:
			break

	return curve


## Standard slab-method segment-vs-AABB test (seg_a/seg_b in the box's
## OWN local space, where a BoxShape3D is always centered at its local
## origin by definition -- box_min/box_max are simply -half_extents/
## +half_extents in that same space) -- pure arithmetic against a
## known, static box, not general mesh raycasting, per this branch's
## own design-proposal report. Returns t_min/t_max (the parametric
## overlap interval along the segment, [0,1] scale) alongside the hit
## bool -- reused by _compute_wrap_point_3d to search only the
## CONFIRMED-overlapping portion of the segment rather than its whole
## [0,1] length, which matters once members can be long/thin/diagonal
## rather than just a squat vertical post.
static func _segment_intersects_box(seg_a: Vector3, seg_b: Vector3, box_min: Vector3, box_max: Vector3) -> Dictionary:
	var dir: Vector3 = seg_b - seg_a
	var t_min: float = 0.0
	var t_max: float = 1.0
	for axis in range(3):
		var a: float = seg_a[axis]
		var d: float = dir[axis]
		var lo: float = box_min[axis]
		var hi: float = box_max[axis]
		if absf(d) < 0.000001:
			if a < lo or a > hi:
				return {"hit": false}
		else:
			var t1: float = (lo - a) / d
			var t2: float = (hi - a) / d
			if t1 > t2:
				var tmp: float = t1
				t1 = t2
				t2 = tmp
			t_min = maxf(t_min, t1)
			t_max = minf(t_max, t2)
			if t_min > t_max:
				return {"hit": false}
	return {"hit": true, "t_min": t_min, "t_max": t_max}


## Minimum width (in the segment's own [0,1] parametric range) the
## [t_min, t_max] overlap interval gets widened to before searching it
## for a wrap point -- see _compute_wrap_point_3d's own comment for
## why: a segment that only grazes a corner produces a very narrow (or
## numerically near-zero) overlap interval, and searching within an
## overly tight range risks the wrap point landing exactly on that
## same corner repeatedly (an ambiguous nearest-face tie, see this
## branch's own risk assessment) rather than finding a stable nearby
## surface point.
const WRAP_MIN_T_RANGE: float = 0.05

## Wrap-point computation, generalized to full 3D (see this branch's
## own design-proposal report's OBB-generalization section): unlike
## the previous vertical-prism-only 2D version, this makes NO
## assumption about which axis is "up" -- seg_a/seg_b/half_extents are
## all already in the member's own local space (a BoxShape3D is always
## centered at its own local origin), so the closest-point search and
## the boundary push below both work identically regardless of the
## member's real-world orientation. `margin` is passed explicitly
## rather than read as an instance var, purely so this function has NO
## dependency on `self` at all and can be marked `static` -- lets
## _debug_obb_test.gd's own isolated unit tests call it directly with
## synthetic geometry, the same way that file already tests
## CatenarySolver, without needing a live TMS node instance.
## No longer called from the live routing path (tether-hard-pivot-autofix,
## 2026-07-19: _find_via_points' own multi-point walk uses
## _compute_exit_point_3d instead -- nearest-surface-point, which this
## function computes, is exactly what made the earlier single-via-point
## walk attempt bounce forever on a straight-through crossing; see that
## function's own header comment) -- kept as-is for _debug_obb_test.gd's
## own generic OBB-geometry regression coverage, which tests this
## function's own nearest-boundary-point math in isolation, unrelated to
## via-point routing/travel direction.
static func _compute_wrap_point_3d(seg_a: Vector3, seg_b: Vector3, half_extents: Vector3, t_min: float, t_max: float, margin: float, is_plate_like: bool, thin_axis: int) -> Vector3:
	if t_max - t_min < WRAP_MIN_T_RANGE:
		var mid: float = (t_min + t_max) * 0.5
		t_min = clampf(mid - WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)
		t_max = clampf(mid + WRAP_MIN_T_RANGE * 0.5, 0.0, 1.0)

	var dir: Vector3 = seg_b - seg_a
	## Closest point on the segment to the box's own local origin
	## (its center, by BoxShape3D definition), restricted to
	## [t_min, t_max] -- the CONFIRMED overlap interval from the slab
	## test -- rather than the whole [0,1] segment.
	var t: float = clampf((-seg_a).dot(dir) / maxf(dir.length_squared(), 0.000001), t_min, t_max)
	var closest: Vector3 = seg_a + dir * t
	var margined_half_extents: Vector3 = half_extents + Vector3.ONE * margin
	return _closest_point_on_box_boundary_3d(closest, margined_half_extents, is_plate_like, thin_axis)


## Closest point on a 3D axis-aligned box's own BOUNDARY (not just
## clamped into its interior) to the given point, both already in the
## box's own local space (box centered at local origin, so no
## separate "center" parameter is needed): if point is outside,
## clamping alone already lands exactly on the boundary; if point is
## inside, clamping is a no-op (still inside, per definition not on
## the boundary), so push along whichever of the 3 axes has the
## smaller remaining margin to its nearest face. Direct 3D
## generalization of the previous 2D version -- same algorithm, one
## more axis to compare.
##
## is_plate_like/thin_axis (2026-07-15 wide-flat-plate edge-routing
## fix -- history only, see PLATE_EDGE_ROUTE_MAX_RATIO's own comment
## below for the CURRENT behavior of the fallback this originally
## added): the face push above is correct and sufficient for post-like
## members (both OTHER axes are already small, so a face push alone
## clears a whole rope segment) but not for plate-like ones -- a
## plate's face is enormous relative to its thickness, so parking one
## point exactly on that huge flat surface doesn't get the rope (the
## curve around that point) clear of the plate's much wider footprint.
## Confirmed via a live-reported bug: a dead-center approach to a wide
## flat plate converged fine with perfectly symmetric input, but a WEAK
## current was enough to break it into real, persistent penetration --
## the face-only logic above never looks at the point's lateral (wide-
## axis) position at all once the thin axis wins the margin comparison,
## so a small, real asymmetry was simply being ignored rather than
## acted on. The ORIGINAL version of this fix reinforced whichever wide
## axis the point already leaned toward (even marginally) with a small
## nudge, but ONLY within 15% of true lateral center (previously named
## EDGE_BIAS_DEAD_ZONE_FRACTION, now removed as dead code -- see
## PLATE_EDGE_ROUTE_MAX_RATIO's own comment for why that turned out to
## be far too narrow and too weak a fix, and what replaced it).

## Plate-edge routing fix (2026-07-20 visual-clipping investigation --
## see this task's own root-cause report). The ORIGINAL is_plate_like
## dead-zone nudge above only helped a point already within
## EDGE_BIAS_DEAD_ZONE_FRACTION of true center on BOTH wide axes --
## everywhere else, the plain "smallest absolute margin wins" face
## selection below picks the THIN axis almost unconditionally. That's
## because a wide plate's thin-axis margin is hard-capped at its own
## small half-extent (0.3125m for TMS's TopFrame, margined), while a
## wide-axis margin can be many times larger even when the point sits
## well off-center -- e.g. a point 69% of the way toward a 2.625m-wide
## plate's own edge still has ~0.46m of wide-axis margin left, which
## STILL beats the thin axis's 0.3125m ceiling. Net effect: a rope
## point crossing a wide, thin plate almost always got pushed straight
## through the plate's own thin axis (a vertical hop for TMS/Manifold's
## horizontal tables) instead of routed sideways to the plate's nearest
## edge -- correct by the numbers (clearance was still respected) but
## reads as the rope passing straight through the table from any top-
## down or near-top-down camera angle, since the point's lateral (X/Z)
## position barely moved.
##
## FIRST fix (below): for is_plate_like members, prefer the nearer
## WIDE-axis edge over the thin-axis hop whenever that wide escape
## isn't drastically more expensive than hopping through the thin axis
## -- bounded by PLATE_EDGE_ROUTE_MAX_RATIO times the thin axis's own
## half-extent. This fixed genuinely off-center approaches (confirmed
## via a live reproduction of a reported case) but NOT the dead-center
## approach -- which for TMS specifically is the NORMAL case, not a
## rare edge case, since the ROV launches/returns by moving straight
## up/down from the dock.
##
## SECOND fix, this task: reproducing the exact dead-center case
## (ROV directly above TMS, X~=0) showed the OLD small dead-zone nudge
## (0.227m, EDGE_BIAS_DEAD_ZONE_FRACTION-sized) firing every single
## substep/iteration, computing the SAME correction magnitude frame
## after frame without ever decaying OR growing -- the signature of a
## losing tug-of-war, not a converging one. Root cause: the reference-
## curve BLEND (REFERENCE_BLEND_STRENGTH, applied every iteration, many
## times per frame) pulls every point back toward the reference curve,
## which stays perfectly straight here because the SEPARATE via-point
## walk (_find_via_points/_compute_exit_point_3d) has no plate-edge
## awareness of its own and returns a colinear via-point for a straight
## vertical approach -- so the reference curve never bows sideways.
## Against that continuous pull, the OLD small nudge (0.227m) was too
## weak to make lasting progress; the FIRST fix's full-edge target
## (which off-center approaches get, e.g. ~0.46m-1.5m for TMS) was
## strong enough specifically because it's much bigger. So: within the
## fallback branch below (chosen_wide_margin too large for a full-edge
## route to be reasonable), the correction is no longer capped at
## EDGE_BIAS_DEAD_ZONE_FRACTION (15%) -- it now pushes out to
## PLATE_EDGE_ROUTE_MAX_RATIO times the thin axis's own half-extent
## instead (0.9375m for TMS, ~4x bigger than the old value), applied
## UNCONDITIONALLY whenever this branch is reached (not gated behind
## chosen_fraction < 15% any more -- a moderately off-center point that
## still lands in this branch, e.g. 20% toward an edge, used to get
## ZERO lateral correction at all under the old gate; it now gets the
## same deterministic push everything else in this branch gets).
## Direction is still whichever wide axis the point already leans
## toward (even marginally, via the SAME chosen_axis tie-break as
## before -- unchanged, so a real weak-current asymmetry still gets
## reinforced exactly as the original 2026-07-15 fix intended), just
## with a decisively larger, consistent magnitude instead of a token
## one -- deterministic every call, so it doesn't oscillate frame to
## frame the way an arbitrary or noise-sensitive choice would. Verified
## via the exact dead-center reproduction: rope points now hold a real
## lateral position at the plate's own edge instead of resetting to
## X=Z=0 every frame (see this task's own root-cause report for the
## before/after point dump).
##
## Fix: for is_plate_like members, prefer the nearer WIDE-axis edge
## over the thin-axis hop whenever that wide escape isn't drastically
## more expensive than hopping through the thin axis -- bounded by
## PLATE_EDGE_ROUTE_MAX_RATIO times the thin axis's own half-extent, so
## a genuinely near-dead-center point (where the true nearest wide edge
## is far away) still falls back to a bounded partial escape (see
## SECOND fix above) rather than the true, possibly much farther, edge.
const PLATE_EDGE_ROUTE_MAX_RATIO: float = 3.0

## PLATE_EDGE_BLEND_HALF_WIDTH_RATIO (tether-taut-route-solver,
## threshold-discontinuity follow-up to ce12bad -- OPEN ITEM #2 in
## TETHER_INVESTIGATION_LOG.md). ce12bad fixed adjacent points picking
## DIFFERENT wide escape axes for the same member/frame, but confirmed
## (in that same task, disclosed as a separate remaining cause) a
## SECOND, independent mechanism: `chosen_wide_margin <=
## thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO` below is a hard step.
## The two branches don't just differ in magnitude on the same axis --
## the "full edge" branch exits through the plate's WIDE face (leaves
## the thin axis at the point's own original, still-interior value) while
## the "too centered" fallback exits through the plate's THIN face (hops
## the thin axis to its own boundary) AND only partially pushes the wide
## axis (capped at PLATE_EDGE_ROUTE_MAX_RATIO * thin_half_extent, not the
## true edge). So a point one hair inside the threshold and its immediate
## neighbor one hair outside it get pushed toward two DIFFERENT FACES of
## the box entirely -- a genuine step discontinuity in the target point,
## not just noise, producing its own sharp bend independent of the axis-
## agreement ce12bad already fixed.
##
## Fix: blend the two branches' own full candidate points (not just one
## axis' scalar) by chosen_wide_margin's own distance from the threshold,
## over a zone spanning this many multiples of thin_half_extent on
## EITHER side of the threshold. Strictly outside the zone, behavior is
## BIT-IDENTICAL to before this fix (same two branches, same formulas) --
## this only smooths the immediate neighborhood of the step itself.
## 0.5 was the first value tried -- A/B-tested this task via a live
## headless verification battery (5-scenario regression + the exact
## stationary-payout kink repro, before/after via git stash) and found a
## genuine, if double-edged, result: Manifold topframe/baseplate
## regression scenarios both settled into a materially BETTER converged
## shape (kink 23.9->20.2deg / 34.5->24.8deg, the baseplate case going
## from never-fully-converging in 15s to a clean settle by t=10s), but
## the kink repro ALSO picked up a new, previously-absent member handoff
## to ManifoldStructure PostBackLeftCollision at tether_length=58.000m
## (kink 30.8->50.4deg there specifically) that didn't exist before this
## fix. Root cause, confirmed by hand: the box's wide face and thin face
## only share a boundary at the box's own geometric EDGE (both axes at
## their extreme simultaneously) -- ANY continuous path between a wide-
## face point and a thin-face point that stays strictly ON the box's own
## boundary the entire way (the safety constraint documented above)
## MUST pass through that edge, and for TopFrameCollision specifically
## that edge sits close to a real corner post (PostBackLeftCollision),
## so transiently visiting it is geometrically unavoidable, not an
## implementation bug -- confirmed the pre-existing (pre-this-fix) full-
## edge branch ALONE already reaches this same edge_value laterally
## (unchanged, bit-identical there); it's specifically the ADDED partial
## thin-axis excursion happening AT that same full lateral extension
## (only possible during the blend, never before) that newly grazes the
## post.
##
## Re-A/B-tested at 0.15 (this same task, same battery, fresh before/
## after via git stash again): the tether_length=58.000m PostBackLeft
## regression is GONE entirely (back to the pre-fix 30.8deg, no handoff,
## bit-identical to baseline) at this width, and the kink repro picked
## up its OWN new improvement at tether_length=55.400m UP (46.8->18.3deg)
## that 0.5 didn't show. Manifold topframe's improvement HOLDS (actually
## slightly better at 0.15: kink 23.9->19.4deg vs 0.5's 23.9->20.2deg).
## The one real cost: Manifold baseplate's clean-convergence win from 0.5
## does NOT survive narrowing -- at 0.15 it reverts to roughly the same
## oscillating, never-fully-settled behavior the pre-fix baseline already
## had (kink 37.5/34.5/37.5 before vs 37.2/37.2/33.6 after, jitter still
## nonzero at t=15s both ways) -- not WORSE than baseline, just no longer
## the bonus fix 0.5 happened to provide. Kept at 0.15 over 0.5: this
## task's actual chartered target (OPEN ITEM #2, the kink repro) comes
## out clean at this width with zero new regressions, whereas 0.5 fixes
## a scenario (baseplate convergence) that was never this task's own
## diagnosed symptom, at the cost of a new regression in the one this
## task WAS chartered for. Manifold baseplate's own convergence-speed
## behavior remains open (never penetrates -- clearance stays positive
## in every sample either way -- just doesn't fully settle within 15s),
## a candidate for its own separate, dedicated follow-up if it's ever
## actually reported as a symptom on its own.
const PLATE_EDGE_BLEND_HALF_WIDTH_RATIO: float = 0.15

## Stage 22 (LEG_TRACE_TRACKER_SPEC.md Stage 22, OPEN ITEM #6) -- dense-
## sampling replacement for the wide-axis tie-break's SHARED per-member
## direction (path_direction_local below), which both Stage 16 Item 8
## (stateful hysteresis) and Stage 21 (stateless local tangent) tried and
## reverted after the SAME failure mode: TETHER_INVESTIGATION_LOG.md's
## own Stage 21 finding entry root-caused both regressions to "locally-
## committing the tie-break input under a persistent tie" -- whether via
## persistent state (Item 8) or a single noisy local measurement (Stage
## 21) -- making the rope shape MORE kinked exactly when a real tie is
## sustained. This entry's own mechanism is different in kind, not
## degree: instead of ONE measurement (a point's own margin, a local
## tangent, or the whole-tether anchor->end vector this file currently
## falls back to) deciding the axis outright, _ston_wide_axis_vote_
## fraction below takes MANY independent local measurements -- one per
## dense sample along the crossing, spaced no more than
## WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS apart -- and returns their
## AVERAGE preference. Averaging many spatially-distributed samples is a
## low-pass filter on the tie-break input: a persistent near-50/50 tie
## still resolves to a value near 0.5, but that value now moves smoothly
## as the crossing geometry itself moves smoothly, instead of a single
## noisy measurement (or a single shared vector) flipping a discrete pick
## back and forth. Stateless, like Stage 21 (recomputed fresh from
## CURRENT geometry alone every call, nothing persists across frames) --
## but spatially averaged instead of single-point, which is the actual
## mechanism difference this stage's own design (LEG_TRACE_TRACKER_SPEC.md
## Stage 22 sections 1 and 3) proposes and this implements.
##
## WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS = 0.1125m -- Theorem 3's own
## CONFIRMED sample-spacing bound (Stage 22 section 2, "sample spacing
## must not exceed HALF the smallest gap"), using the TRUE governing
## figure the Stage 22 Steps 1-2 obstacle-gap diagnostic already computed
## and logged (min(0.225m thinnest single obstacle, 0.7600m tightest
## non-joined obstacle-to-obstacle gap) = 0.225m -> 0.1125m), not an
## assumed value -- see TETHER_INVESTIGATION_LOG.md's own Stage 22 Step
## 1/Step 2 entries and this file's own _log_obstacle_gap_diagnostic.
const WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS: float = 0.1125

## Returns the FRACTION (0.0-1.0) of dense samples along the straight
## local segment [window_a_local, window_b_local] that independently
## prefer wide_axis_a over wide_axis_b -- each sample decided by the
## exact same per-point margin comparison _closest_point_on_box_
## boundary_3d's own no-vote fallback already used (reused here, not
## reinvented: margin_a <= margin_b prefers wide_axis_a), just evaluated
## at up to WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS-spaced intervals
## across a real local span instead of once at a single point. Deliberately
## returns a VOTE FRACTION, not a blended position: this file's own
## SAFETY CONSTRAINT precedent (PLATE_EDGE_BLEND_HALF_WIDTH_RATIO's own
## comment above, "a straight line between two points on different faces
## of a box generally cuts through the box's INTERIOR") already
## established that averaging two different-face BOUNDARY points does
## NOT generally produce another boundary point -- so this function
## blends the DECISION (a scalar in [0,1], fed back into a >= 0.5
## threshold by the caller) rather than the geometry, letting every
## existing boundary-safety-proven construction in _closest_point_on_
## box_boundary_3d (full_edge_point/fallback_point/corner_point, all
## already guaranteed on the box's real surface) stay completely
## unchanged -- this only replaces WHICH of the two already-safe wide-
## axis candidates gets chosen, never how either one is built.
## sample_count is always >= 2 (both window endpoints, at minimum) even
## for a window narrower than the spacing bound, so this never divides
## by zero and always returns a well-defined fraction.
static func _ston_wide_axis_vote_fraction(window_a_local: Vector3, window_b_local: Vector3, half_extents: Vector3, thin_axis: int) -> float:
	var wide_axis_a: int = (thin_axis + 1) % 3
	var wide_axis_b: int = (thin_axis + 2) % 3
	var half_extent_by_axis: PackedFloat32Array = PackedFloat32Array([half_extents.x, half_extents.y, half_extents.z])
	var dir_local: Vector3 = window_b_local - window_a_local
	var span_length: float = dir_local.length()
	var sample_count: int = maxi(2, int(ceil(span_length / WRAP_RELAXATION_MAX_SAMPLE_SPACING_METERS)) + 1)
	var votes_for_a: float = 0.0
	for sample_index in range(sample_count):
		var t_sample: float = float(sample_index) / float(sample_count - 1)
		var sample_point: Vector3 = window_a_local + dir_local * t_sample
		var sample_by_axis: PackedFloat32Array = PackedFloat32Array([sample_point.x, sample_point.y, sample_point.z])
		var margin_a: float = half_extent_by_axis[wide_axis_a] - absf(sample_by_axis[wide_axis_a])
		var margin_b: float = half_extent_by_axis[wide_axis_b] - absf(sample_by_axis[wide_axis_b])
		if margin_a <= margin_b:
			votes_for_a += 1.0
	return votes_for_a / float(sample_count)

## Item #6 live-flight-test HUD diagnostics (2026-08-11) -- read-only
## classification mirroring _closest_point_on_box_boundary_3d's own
## FULL_EDGE / BLEND / FALLBACK three-way split (see that function's own
## SAFETY CONSTRAINT comment for the corner_point blend this reproduces).
## Takes exactly the inputs a live call site already has in scope at the
## point it calls _ston_wide_axis_vote_fraction/_closest_point_on_box_
## boundary_3d, reproduces that function's own chosen_wide_axis/chosen_
## wide_margin/threshold/blend_half_width path, and returns which
## candidate it lands on -- for diagnostic/HUD display only. Calls
## nothing, mutates nothing, never fed back into any correction.
##
## Only valid for wide_axis_a_vote_fraction >= 0.0 (a real vote was
## supplied) -- every live call site on the Stage 22 path always supplies
## one for a plate-like member (see that parameter's own header comment
## above _closest_point_on_box_boundary_3d), which is also exactly the
## case where that function's own chosen_axis == chosen_wide_axis
## invariant holds (its own comment: "MUST use the same >= 0.5 threshold
## so chosen_axis == chosen_wide_axis holds whenever a vote fraction is
## supplied") -- so this helper can skip reproducing the separate
## chosen_axis != chosen_wide_axis early-return branch that function
## only takes when NO vote fraction was supplied.
static func _ston_wide_axis_selected_side(point_local: Vector3, half_extents: Vector3, is_plate_like: bool, thin_axis: int, wide_axis_a_vote_fraction: float) -> String:
	if not is_plate_like or wide_axis_a_vote_fraction < 0.0:
		return "N/A"
	var wide_axis_a: int = (thin_axis + 1) % 3
	var wide_axis_b: int = (thin_axis + 2) % 3
	var point_by_axis: PackedFloat32Array = PackedFloat32Array([point_local.x, point_local.y, point_local.z])
	var half_extent_by_axis: PackedFloat32Array = PackedFloat32Array([half_extents.x, half_extents.y, half_extents.z])
	var margin_by_axis: PackedFloat32Array = PackedFloat32Array([
		half_extent_by_axis[0] - absf(point_by_axis[0]),
		half_extent_by_axis[1] - absf(point_by_axis[1]),
		half_extent_by_axis[2] - absf(point_by_axis[2]),
	])
	var chosen_wide_axis: int = wide_axis_a if wide_axis_a_vote_fraction >= 0.5 else wide_axis_b
	var chosen_wide_margin: float = minf(margin_by_axis[wide_axis_a], margin_by_axis[wide_axis_b])
	var thin_half_extent: float = half_extent_by_axis[thin_axis]
	var threshold: float = thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO
	var blend_half_width: float = minf(thin_half_extent * PLATE_EDGE_BLEND_HALF_WIDTH_RATIO, threshold)
	if chosen_wide_margin <= threshold - blend_half_width:
		return "FULL_EDGE"
	if chosen_wide_margin >= threshold + blend_half_width:
		return "FALLBACK"
	return "BLEND"

## TETHER_INVESTIGATION_LOG.md gap -- correction_local's own dominant
## axis, the SAME metric Stage 21/22's own Pass 4 verification used for
## flip-rate counting (there computed by hand: "dominant axis (x vs z)
## of correction_local ... transitions between consecutive logged
## corrections counted as a flip when the dominant axis changes",
## scoped to x-vs-z because the member analyzed there is plate-like with
## a vertical thin_axis, so y stays ~0 throughout). Generalized to all 3
## axes here (largest-magnitude component wins) rather than hardcoding
## x-vs-z, so this means the same thing for a post-like member too, not
## only a plate. Pure function of the vector itself -- reads nothing,
## calls nothing, safe to call for any correction_local regardless of
## is_plate_like.
static func _ston_correction_dominant_axis(correction_local: Vector3) -> String:
	var abs_v: Vector3 = correction_local.abs()
	if abs_v.x >= abs_v.y and abs_v.x >= abs_v.z:
		return "X"
	if abs_v.y >= abs_v.z:
		return "Y"
	return "Z"

## path_direction_local (Manifold dead-center/off-center "clips/kinks
## despite WRAP: ACTIVE" investigation, tether-hard-pivot, 2026-07-21):
## the tether's own local direction of travel through this member's
## local space at the point being corrected -- Vector3.ZERO (the
## default) means "unknown/not supplied," which every existing call
## site kept doing until this task, preserving the exact prior
## behavior everywhere it wasn't explicitly threaded through.
##
## BUG FOUND AND FIXED: the "too centered for a full-edge escape"
## fallback's own wide-axis tie-break (see chosen_axis below) picks
## between the two WIDE axes purely by which one the point already
## leans toward -- it has NO idea which of those two axes the tether
## is actually TRAVELING along at this point. For TMS's own dead-center
## approach (anchor sits almost directly below the table, so the
## tether's path there is nearly pure vertical, i.e. nearly zero
## component along EITHER wide axis) this blind spot never showed up --
## either wide axis is equally perpendicular to the path, so pushing
## along whichever one the tie-break picks is always a genuine sideways
## step. Manifold breaks that coincidence: it sits far from the anchor
## in a mostly-horizontal direction (TMS-space offset ~(0,-20.55,-38),
## a steep diagonal dominated by its OWN wide-Z component), so the
## tether's local path through Manifold's TopFrameCollision is itself
## heavily Z-aligned. Confirmed via a live headless repro
## (--rope-test-obstacle-target=manifold-topframe, dead-center offset,
## current=0, --tether-debug): correction_local came back as (0, 0.2,
## -0.32ish) every frame, engaged and steady (WRAP: ACTIVE, a real
## detour_length > straight distance) -- pushing along Z, the SAME axis
## the approach itself travels along, not a real lateral escape at all.
## Net effect: max_kink_angle_deg 117.6, min_clearance sitting right at
## the 0.2m visual-standoff floor (grazing, not clearing) -- visually
## exactly "WRAP: ACTIVE but still clips/kinks," the second reported
## Manifold symptom, reproduced with a real detour genuinely being
## computed (ruling out the crossing-detection-never-fires theory for
## THIS specific case -- detection fires correctly here; the escape
## direction it computes just doesn't actually clear anything).
##
## Fix: when a real path direction is supplied, prefer whichever wide
## axis the path has the SMALLER absolute component along (more nearly
## perpendicular to actual travel, so pushing along it is a genuine
## step to the side) as the tie-break, instead of the point's own lean.
## Falls back to the original lean-toward-point rule whenever no
## direction is supplied (Vector3.ZERO) -- every call site that hasn't
## been updated to pass one keeps its exact prior behavior, and TMS's
## own already-validated dead-center convergence is untouched either
## way (there, both wide axes are comparably near-zero along the path,
## so this new criterion and the old one pick the same axis).
##
## wide_axis_a_vote_fraction (Stage 22, added, NOT replacing path_
## direction_local's own parameter/behavior -- see _ston_wide_axis_
## vote_fraction's own header comment above for the mechanism this
## implements): a NEW, ADDITIVE trailing parameter, default -1.0
## ("no vote supplied"). When >= 0.0, it takes PRIORITY over path_
## direction_local for BOTH chosen_wide_axis and chosen_axis below --
## every call site not updated to pass one keeps its EXACT prior
## behavior (path_direction_local-based, or the original per-point
## margin fallback), same backward-compatibility guarantee path_
## direction_local's own addition already established. Deliberately
## additive rather than replacing path_direction_local's type/position:
## this function has 5 OTHER call sites outside Stage 22's own 4-call-
## site scope (_try_live_clearance_triggered_insertion,
## _first_exact_crossing_in_leg, _bounded_plate_via_point_insertion,
## _compute_exit_point_3d -- all part of the discrete via-point-
## insertion machinery Stage 22 section 4 explicitly requires stay
## untouched, same family as the standing-rule-protected _find_via_
## points/_first_crossing_in_segment), all of which pass a real
## path_direction_local Vector3 and none of which pass a 6th argument --
## an incompatible signature change here would have broken every one of
## them; this additive design cannot, by construction (they never read
## past their own 5th argument).
static func _closest_point_on_box_boundary_3d(point: Vector3, half_extents: Vector3, is_plate_like: bool = false, thin_axis: int = 0, path_direction_local: Vector3 = Vector3.ZERO, wide_axis_a_vote_fraction: float = -1.0) -> Vector3:
	var clamped: Vector3 = Vector3(
		clampf(point.x, -half_extents.x, half_extents.x),
		clampf(point.y, -half_extents.y, half_extents.y),
		clampf(point.z, -half_extents.z, half_extents.z),
	)
	if not clamped.is_equal_approx(point):
		return clamped

	var margin_x: float = half_extents.x - absf(point.x)
	var margin_y: float = half_extents.y - absf(point.y)
	var margin_z: float = half_extents.z - absf(point.z)

	if is_plate_like:
		var wide_axis_a: int = (thin_axis + 1) % 3
		var wide_axis_b: int = (thin_axis + 2) % 3
		var point_by_axis: PackedFloat32Array = PackedFloat32Array([point.x, point.y, point.z])
		var half_extent_by_axis: PackedFloat32Array = PackedFloat32Array([half_extents.x, half_extents.y, half_extents.z])
		var margin_by_axis: PackedFloat32Array = PackedFloat32Array([margin_x, margin_y, margin_z])

		## PER-MEMBER-CONSISTENT ESCAPE AXIS (tether-taut-route-solver,
		## escape-axis-consistency task) -- see this function's own
		## path_direction_local comment above for the ORIGINAL fix this
		## extends (that one only ever reached the "too centered" fallback
		## below, never this decisive-edge branch). Root cause, confirmed
		## via a live --tether-debug repro (stationary ROV, current=0,
		## tether swept 55m->58m over ManifoldStructure's TopFrameCollision,
		## the same stationary-payout-kink investigation this task
		## continues): margin_by_axis is computed from THIS ONE POINT's own
		## local position, so two adjacent rope points/segments straddling
		## the SAME plate's CORNER region -- one a hair closer to the wide-
		## A edge, its immediate neighbor a hair closer to wide-B -- pick
		## DIFFERENT chosen_wide_axis values independently, even though
		## both are being corrected against the exact same box in the same
		## frame. Confirmed directly: [EASED_PASS_DEBUG] showed segment 20
		## correcting steadily along Z while adjacent segment 21 corrected
		## steadily along X, neither ever converging toward the other --
		## a persistent, non-oscillating disagreement between two points
		## that should be routing around the SAME corner the SAME way.
		##
		## Fix: when a caller supplies path_direction_local, use the exact
		## same "smaller absolute component along the path" tie-break the
		## fallback branch below already uses (whichever wide axis the
		## tether travels LESS along is the one that actually separates it
		## from the obstacle) -- but reused HERE too, for the decisive-edge
		## branch. Every call site on this branch's own live correction
		## path (_apply_segment_wrap_correction, _apply_wrap_safety_pass,
		## _apply_wrap_correction_to_curve) now passes the SAME per-member,
		## per-frame direction (the tether's own overall anchor->end
		## vector transformed into that member's local space, not any one
		## point's own local neighbor-delta) for every point/segment
		## touching that member this frame -- so this tie-break, and
		## therefore chosen_wide_axis, comes out IDENTICAL for all of them
		## regardless of which specific point is being corrected, closing
		## the disagreement at its source rather than patching its
		## symptom. Falls back to the ORIGINAL per-point-margin tie-break
		## whenever path_direction_local is Vector3.ZERO (the default),
		## preserving exact prior behavior for any caller not part of this
		## fix (there are none left on the live path after this task, but
		## the safe fallback costs nothing to keep).
		## STAGE 22 UPDATE: the shared-direction mechanism the long
		## comment above describes is HISTORICAL as of Stage 22 for
		## every live call site -- all 4 now pass wide_axis_a_vote_
		## fraction instead (see that parameter's own header comment
		## above _closest_point_on_box_boundary_3d). path_direction_
		## local survives below ONLY as the fallback for the 5
		## untouched via-point-insertion call sites.
		var chosen_wide_axis: int
		if wide_axis_a_vote_fraction >= 0.0:
			chosen_wide_axis = wide_axis_a if wide_axis_a_vote_fraction >= 0.5 else wide_axis_b
		elif path_direction_local != Vector3.ZERO:
			var path_by_axis: PackedFloat32Array = PackedFloat32Array([path_direction_local.x, path_direction_local.y, path_direction_local.z])
			var along_a: float = absf(path_by_axis[wide_axis_a])
			var along_b: float = absf(path_by_axis[wide_axis_b])
			chosen_wide_axis = wide_axis_a if along_a <= along_b else wide_axis_b
		else:
			chosen_wide_axis = wide_axis_a if margin_by_axis[wide_axis_a] <= margin_by_axis[wide_axis_b] else wide_axis_b
		var chosen_wide_margin: float = minf(margin_by_axis[wide_axis_a], margin_by_axis[wide_axis_b])
		var thin_half_extent: float = half_extent_by_axis[thin_axis]
		var threshold: float = thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO

		## Full-edge candidate point -- UNCHANGED formula from the
		## original single-branch version, just computed into a local
		## instead of returned immediately, so the blend below (only
		## reached near `threshold`) can read it. Any point that ends up
		## strictly outside the blend zone gets exactly this value,
		## byte-identical to before this fix.
		var full_edge_point: Vector3 = clamped
		var edge_value: float = half_extent_by_axis[chosen_wide_axis] if point_by_axis[chosen_wide_axis] >= 0.0 else -half_extent_by_axis[chosen_wide_axis]
		match chosen_wide_axis:
			0: full_edge_point.x = edge_value
			1: full_edge_point.y = edge_value
			_: full_edge_point.z = edge_value

		## Fallback candidate point -- UNCHANGED formula from the
		## original "too centered" branch (see PLATE_EDGE_ROUTE_MAX_
		## RATIO's own "SECOND fix" comment for why it's unconditional
		## and RATIO-derived), likewise just computed into a local.
		var fallback_point: Vector3 = clamped
		var thin_value: float = thin_half_extent if point_by_axis[thin_axis] >= 0.0 else -thin_half_extent
		match thin_axis:
			0: fallback_point.x = thin_value
			1: fallback_point.y = thin_value
			_: fallback_point.z = thin_value

		var lateral_fraction_a: float = absf(point_by_axis[wide_axis_a]) / maxf(half_extent_by_axis[wide_axis_a], 0.000001)
		var lateral_fraction_b: float = absf(point_by_axis[wide_axis_b]) / maxf(half_extent_by_axis[wide_axis_b], 0.000001)
		var chosen_axis: int
		if wide_axis_a_vote_fraction >= 0.0:
			## STAGE 22 UPDATE -- same rationale as chosen_wide_axis's
			## own identical check above; MUST use the same >= 0.5
			## threshold so chosen_axis == chosen_wide_axis holds
			## whenever a vote fraction is supplied, preserving the
			## corner-safety-blend precondition below exactly the way
			## the path_direction_local branch already had to.
			chosen_axis = wide_axis_a if wide_axis_a_vote_fraction >= 0.5 else wide_axis_b
		elif path_direction_local != Vector3.ZERO:
			## Path-direction-aware tie-break (see this function's own
			## header comment for the Manifold repro this fixes) --
			## whichever wide axis the tether travels LESS along is the
			## one pushing along it actually separates the rope from the
			## obstacle; the axis it travels heavily along just slides
			## the point further down the same line it's already on.
			var path_by_axis: PackedFloat32Array = PackedFloat32Array([path_direction_local.x, path_direction_local.y, path_direction_local.z])
			var along_a: float = absf(path_by_axis[wide_axis_a])
			var along_b: float = absf(path_by_axis[wide_axis_b])
			chosen_axis = wide_axis_a if along_a <= along_b else wide_axis_b
		else:
			## Reinforces whichever wide axis the point is already
			## (even marginally) closer to being off-center in, rather
			## than an arbitrary tie-break -- deterministic every call
			## (ties resolve to wide_axis_a), so a real weak-current
			## asymmetry gets reinforced instead of ignored, and a
			## perfectly symmetric (exactly zero on both wide axes)
			## approach still gets a consistent, non-oscillating direction
			## rather than an arbitrary one that could differ frame to
			## frame. Only reached when no path direction was supplied.
			chosen_axis = wide_axis_a if lateral_fraction_a >= lateral_fraction_b else wide_axis_b
		var chosen_point_value: float = point_by_axis[chosen_axis]
		var escape_target: float = thin_half_extent * PLATE_EDGE_ROUTE_MAX_RATIO
		var target_value: float = escape_target if chosen_point_value >= 0.0 else -escape_target
		match chosen_axis:
			0: fallback_point.x = target_value
			1: fallback_point.y = target_value
			_: fallback_point.z = target_value

		## Threshold-discontinuity blend (see PLATE_EDGE_BLEND_HALF_
		## WIDTH_RATIO's own comment above for the root cause this
		## closes). Strictly outside [threshold - blend_half_width,
		## threshold + blend_half_width], return exactly the branch the
		## original single-step version would have -- bit-identical.
		##
		## SAFETY CONSTRAINT (found and fixed DURING this task's own
		## build, before any test was run): this function's whole
		## contract is a point ON the box's boundary -- callers include
		## the raw-surface hard-safety-net pass in _apply_wrap_safety_
		## pass (the file's own documented "true last word" guarantee
		## against the rope visibly clipping through real geometry). A
		## plain `full_edge_point.lerp(fallback_point, t)` was tried
		## first and REJECTED: full_edge_point and fallback_point sit on
		## two DIFFERENT faces (wide vs. thin), and a straight line
		## between two points on different faces of a box generally cuts
		## through the box's INTERIOR partway along it -- confirmed by
		## hand for this exact geometry (thin axis goes from interior to
		## boundary while the wide axis simultaneously goes from boundary
		## to interior, so the midpoint has BOTH strictly inside their
		## extents, i.e. genuinely inside the box, not on its surface).
		## Handing an interior point to the raw hard-safety pass would
		## have meant the correction it applies doesn't necessarily clear
		## real geometry in one step, undermining the one guarantee this
		## whole investigation (see TETHER_INVESTIGATION_LOG.md's own
		## "Hard safety floor unchanged" line in every prior commit) is
		## not allowed to weaken.
		##
		## Fix: route through `corner_point` (both the wide-axis edge AND
		## the thin-axis face hit at once, i.e. the box's own geometric
		## edge) as a via-point, in two sub-segments. Segment 1
		## (full_edge_point -> corner_point) only ever changes the thin-
		## axis coordinate; the wide axis stays pinned at edge_value the
		## entire way, so every point on it is still exactly on the wide
		## face -- on the boundary throughout, not just at the ends.
		## Segment 2 (corner_point -> fallback_point) only ever changes
		## the wide-axis coordinate; the thin axis stays pinned at
		## thin_value the entire way, on the thin face throughout. Net
		## result: continuous (no jump at the threshold, closing the
		## reported discontinuity) AND on the box's real boundary at
		## every single interpolated point (no safety regression) --
		## both properties held at once, not traded off.
		##
		## Only valid when chosen_axis == chosen_wide_axis (the two
		## branches agree on WHICH wide axis is involved) -- true on
		## every live call site after ce12bad (all three now supply
		## path_direction_local, and both branches use the identical
		## tie-break formula off it). Falls back to the untouched
		## original two-branch hard step -- exactly this function's
		## pre-this-task behavior, at every margin -- on the rare
		## Vector3.ZERO/no-path-direction caller, since chosen_axis there
		## can legitimately differ from chosen_wide_axis (different tie-
		## break rule) and the corner-path safety proof above depends on
		## them being the same axis.
		if chosen_axis != chosen_wide_axis:
			if chosen_wide_margin <= threshold:
				return full_edge_point
			return fallback_point

		var blend_half_width: float = minf(thin_half_extent * PLATE_EDGE_BLEND_HALF_WIDTH_RATIO, threshold)
		if chosen_wide_margin <= threshold - blend_half_width:
			return full_edge_point
		if chosen_wide_margin >= threshold + blend_half_width:
			return fallback_point

		var corner_point: Vector3 = clamped
		match chosen_wide_axis:
			0: corner_point.x = edge_value
			1: corner_point.y = edge_value
			_: corner_point.z = edge_value
		match thin_axis:
			0: corner_point.x = thin_value
			1: corner_point.y = thin_value
			_: corner_point.z = thin_value

		var blend_t: float = (chosen_wide_margin - (threshold - blend_half_width)) / maxf(2.0 * blend_half_width, 0.000001)
		if blend_t <= 0.5:
			return full_edge_point.lerp(corner_point, blend_t / 0.5)
		return corner_point.lerp(fallback_point, (blend_t - 0.5) / 0.5)

	## Post-like (or non-plate) members: original 3-way smallest-
	## absolute-margin face push, unchanged.
	if margin_x <= margin_y and margin_x <= margin_z:
		clamped.x = half_extents.x if point.x >= 0.0 else -half_extents.x
	elif margin_y <= margin_z:
		clamped.y = half_extents.y if point.y >= 0.0 else -half_extents.y
	else:
		clamped.z = half_extents.z if point.z >= 0.0 else -half_extents.z
	return clamped


## Piecewise catenary through zero or more via-points (see
## _find_via_points) -- generalized on tether-hard-pivot-autofix
## (2026-07-19) from the original single-via-point version to however
## many legs `polyline` (anchor, via-points in travel order, end) has,
## since the multi-point walk can now find more than one. Each leg is
## its own independent, UNMODIFIED CatenarySolver.solve() call, stitched
## into one ROPE_POINT_COUNT-length array. Length and point-count split
## proportionally to each leg's own straight-line distance (see this
## branch's design-proposal report, section 3, for the original
## 2-leg reasoning -- unchanged here, just applied per-leg instead of
## to exactly 2), not a fixed even split -- gives each leg a physically
## reasonable share of the real slack. Recomputed fresh every frame
## from `polyline` alone, no persistent state -- same principle the
## original version already followed, which is also what makes
## "unwrapping" free: the moment _find_via_points stops finding any
## obstacle, next frame's caller just goes back to the plain
## CatenarySolver.solve() call with no explicit transition code needed
## anywhere.
## sum(leg_n) == ROPE_POINT_COUNT + (leg_count - 1) -- each of the
## (leg_count - 1) interior via-points is shared as the previous leg's
## last point AND the next leg's first point, de-duplicated by the
## caller, same "+1" reasoning the original 2-leg version used (there,
## leg_count - 1 == 1). The LAST leg absorbs whatever's left of the
## point budget after every earlier leg's own independently-rounded
## share, rather than being independently rounded itself -- guarantees
## the sum comes out exactly right regardless of rounding on the
## earlier legs, same trick the original version's n_b = ROPE_POINT_COUNT
## + 1 - n_a used for its one other leg.
static func _compute_piecewise_split_multi(polyline: Array[Vector3], visual_length: float) -> Dictionary:
	var leg_count: int = polyline.size() - 1
	var leg_dists: Array[float] = []
	var total_dist: float = 0.0
	for i in range(leg_count):
		var d: float = polyline[i].distance_to(polyline[i + 1])
		leg_dists.append(d)
		total_dist += d
	total_dist = maxf(total_dist, 0.0001)

	var n_target_total: int = ROPE_POINT_COUNT + leg_count - 1
	var leg_lengths: Array[float] = []
	var leg_n: Array[int] = []
	var n_allocated: int = 0
	for i in range(leg_count):
		var length_i: float = visual_length * leg_dists[i] / total_dist
		leg_lengths.append(length_i)
		var n_i: int
		if i == leg_count - 1:
			n_i = clampi(n_target_total - n_allocated, 2, ROPE_POINT_COUNT - 1)
		else:
			n_i = clampi(roundi(float(n_target_total) * length_i / visual_length), 2, ROPE_POINT_COUNT - 1)
		leg_n.append(n_i)
		n_allocated += n_i
	return {"leg_n": leg_n, "leg_lengths": leg_lengths}


## Weighted variant of _compute_piecewise_split_multi above (tether-taut-
## route-solver, weighted-split follow-up) -- STANDALONE, not called by
## any live consumer. _simulate_rope's own reference-curve/wrap-aware-
## reseed calls still use the original, completely unmodified
## _compute_piecewise_split_multi above; this exists only to test a
## specific, mechanistically-confirmed hypothesis via the comparison
## harness (--rope-test-taut-solver-shape-compare).
##
## MECHANISM CONFIRMED (not inferred from correlation -- read directly
## from _compute_piecewise_split_multi's own code above): that function's
## length allocation is PURELY `visual_length * leg_dists[i] / total_dist`,
## where total_dist is the SUM of every leg's own straight-line distance
## across the WHOLE polyline. Every leg competes for a share of the same
## fixed visual_length pool in proportion to its own raw distance. Adding
## MORE legs -- e.g. representing one obstacle with several closely-
## clustered via-points instead of one, live's own _find_via_points
## pattern -- adds more terms to total_dist, diluting the share every
## OTHER leg gets, even when the added legs are geometrically tiny. Since
## a leg's catenary SAG is driven by (allocated length - its own straight
## distance), under-allocating the route's big legs measurably reduces
## how much they can sag relative to a polyline that represents the same
## obstacle with fewer (or one) via-point instead -- confirmed directly
## as the root cause of the arc-length/clearance differences between
## live's repeated-member sequences and the new solver's flat ones
## (see this branch's own report for the full derivation and the 14-
## event data this fix is validated against).
##
## FIX TESTED HERE: weight each leg's contribution to the competing total
## by how much genuine FORWARD PROGRESS it makes along the route's own
## overall direction (anchor -> end) -- a plain cosine projection of the
## leg's own direction onto that overall direction, clamped to
## [WEIGHTED_SPLIT_MIN_WEIGHT, 1.0]. A leg that advances substantially
## toward `end` keeps close to its full, unweighted distance and
## competes for length-share exactly as today. A leg that's mostly a
## sideways or backward micro-adjustment -- exactly what a spurious
## repeated-via-point zigzag produces, since consecutive near-coincident
## via-points for the same obstacle bounce back and forth rather than
## making forward progress -- gets discounted toward a small floor
## instead of competing on equal footing with the legs that actually
## carry the route's own real span. Deliberately computed from plain leg
## geometry and the route's own anchor/end ONLY -- no special-casing on
## member names, via-point count, or "is this the same obstacle as the
## last via-point": a genuinely-needed multi-point wrap (e.g. tracing a
## believable curved detour around a wide corner, where each successive
## via-point still advances meaningfully toward `end`) keeps its full
## share under this rule exactly as a single-via-point detour would;
## only near-zero/backward-progress legs -- the artifact case -- get
## discounted. WEIGHTED_SPLIT_MIN_WEIGHT (not 0.0) keeps every leg's
## allocated length strictly positive regardless of direction, so a
## fully backward-facing degenerate leg still gets a small, valid,
## nonzero length rather than a zero/negative one a catenary solve can't
## use.
##
## Known, disclosed limitation shared with the original, unweighted
## function above (not a new gap introduced here): neither version
## floors a leg's allocated length at its own straight-line distance, so
## a near-taut polyline (visual_length only barely exceeding the
## polyline's own total distance) could in principle allocate a leg less
## length than its own straight span requires. Not observed in any of
## this branch's own test scenarios (all real payout/sag scenarios carry
## substantial slack), and sharing the exact same limitation the
## existing, already-shipping function has rather than introducing a
## new, asymmetric risk.
const WEIGHTED_SPLIT_MIN_WEIGHT: float = 0.05

static func _compute_piecewise_split_multi_weighted(polyline: Array[Vector3], visual_length: float, anchor: Vector3, end: Vector3) -> Dictionary:
	var leg_count: int = polyline.size() - 1
	var overall_vec: Vector3 = end - anchor
	var overall_length: float = overall_vec.length()
	var overall_dir: Vector3 = (overall_vec / overall_length) if overall_length > 0.0001 else Vector3.ZERO

	var leg_dists: Array[float] = []
	var leg_weights: Array[float] = []
	var total_weighted_dist: float = 0.0
	for i in range(leg_count):
		var leg_vec: Vector3 = polyline[i + 1] - polyline[i]
		var d: float = leg_vec.length()
		leg_dists.append(d)
		var weight: float = 1.0
		if overall_dir != Vector3.ZERO and d > 0.0001:
			weight = clampf(leg_vec.normalized().dot(overall_dir), WEIGHTED_SPLIT_MIN_WEIGHT, 1.0)
		leg_weights.append(weight)
		total_weighted_dist += d * weight
	total_weighted_dist = maxf(total_weighted_dist, 0.0001)

	var n_target_total: int = ROPE_POINT_COUNT + leg_count - 1
	var leg_lengths: Array[float] = []
	var leg_n: Array[int] = []
	var n_allocated: int = 0
	for i in range(leg_count):
		var length_i: float = visual_length * (leg_dists[i] * leg_weights[i]) / total_weighted_dist
		leg_lengths.append(length_i)
		var n_i: int
		if i == leg_count - 1:
			n_i = clampi(n_target_total - n_allocated, 2, ROPE_POINT_COUNT - 1)
		else:
			n_i = clampi(roundi(float(n_target_total) * length_i / visual_length), 2, ROPE_POINT_COUNT - 1)
		leg_n.append(n_i)
		n_allocated += n_i
	return {"leg_n": leg_n, "leg_lengths": leg_lengths, "leg_weights": leg_weights}


## LOCAL-reference variant of _compute_piecewise_split_multi_weighted
## above (tether-taut-route-solver, weighted-split follow-up #2) --
## STANDALONE, not called by any live consumer. The global version above
## was tested and found to overcorrect broadly: weighting every leg by
## its alignment with the WHOLE ROUTE's anchor->end direction penalizes
## a genuine obstacle detour almost as much as an artifact zigzag, since
## a real detour necessarily deviates from that same global line too --
## that deviation is the entire point of a detour. See this branch's own
## report for the full negative result (11 of 12 tested events got
## WORSE, not better, under the global version).
##
## Fix tried here: reference each leg against a LOCAL chord instead of
## the global route direction. For each maximal run of 2+ CONSECUTIVE
## via-points sharing the same member name (a "cluster" -- exactly
## live's own repeated-member pattern, e.g. [TopFrame,TopFrame,TopFrame,
## TopFrame]), compute that cluster's own ENTRY point (its first via-
## point) and EXIT point (its last via-point), and weight only the legs
## STRICTLY BETWEEN consecutive via-points of that SAME cluster by their
## own alignment with the cluster's own entry->exit chord -- not the
## whole route's direction. Every other leg (the leg carrying the route
## INTO the cluster's first via-point, the leg carrying it OUT of the
## cluster's last via-point, and every leg outside any cluster entirely,
## which is every leg in the common single-via-point-per-member case)
## keeps weight 1.0, unchanged from today's plain, unweighted formula.
##
## Why this shouldn't reduce to the same failure mode: a genuine multi-
## point wrap (several via-points smoothly, monotonically tracing a
## believable path around one large obstacle) has each of its own
## internal legs roughly PARALLEL to that same cluster's own net entry-
## exit displacement, by definition of "smoothly progressing" -- so it
## self-consistently scores close to weight 1.0 against its OWN local
## reference, unlike the global version, which compared it against a
## mismatched whole-route direction it was never trying to align with.
## Only a genuine bounce-back-on-itself zigzag (an internal leg's own
## direction diverging from, or opposing, its own cluster's net
## displacement) gets discounted. Known, disclosed limitation: a
## 2-via-point cluster has exactly one internal leg, which trivially
## aligns with its own entry->exit chord (weight always ~1, no discount
## possible in that specific case) -- not observed to bind on any real
## data gathered on this branch so far, since every live cluster
## characterized here has been a 4-via-point run (3 internal legs, real
## room to discriminate), but a real gap in the scheme's own generality,
## not silently assumed away.
static func _compute_piecewise_split_multi_local_weighted(polyline: Array[Vector3], via_point_members: Array, visual_length: float) -> Dictionary:
	var leg_count: int = polyline.size() - 1
	var leg_dists: Array[float] = []
	for i in range(leg_count):
		leg_dists.append(polyline[i].distance_to(polyline[i + 1]))

	var leg_weights: Array[float] = []
	for i in range(leg_count):
		leg_weights.append(1.0)

	## Cluster scan -- via_point_members[k] corresponds to polyline[k+1]
	## (polyline[0] is anchor, polyline[1] is via_point_members[0]'s own
	## point, etc.).
	var vp_count: int = via_point_members.size()
	var cluster_start: int = 0
	while cluster_start < vp_count:
		var cluster_end: int = cluster_start
		while cluster_end + 1 < vp_count and via_point_members[cluster_end + 1] == via_point_members[cluster_start]:
			cluster_end += 1
		if cluster_end > cluster_start:
			var entry_point: Vector3 = polyline[cluster_start + 1]
			var exit_point: Vector3 = polyline[cluster_end + 1]
			var local_vec: Vector3 = exit_point - entry_point
			var local_len: float = local_vec.length()
			var local_dir: Vector3 = (local_vec / local_len) if local_len > 0.0001 else Vector3.ZERO
			## Internal legs only: from polyline[cluster_start+1] to
			## polyline[cluster_start+2], ..., polyline[cluster_end] to
			## polyline[cluster_end+1] -- leg indices cluster_start+1
			## through cluster_end inclusive. The leg INTO polyline[
			## cluster_start+1] (index cluster_start) and the leg OUT OF
			## polyline[cluster_end+1] (index cluster_end+1) are
			## deliberately left untouched at weight 1.0.
			for leg_idx in range(cluster_start + 1, cluster_end + 1):
				var leg_vec: Vector3 = polyline[leg_idx + 1] - polyline[leg_idx]
				var d: float = leg_vec.length()
				if local_dir != Vector3.ZERO and d > 0.0001:
					leg_weights[leg_idx] = clampf(leg_vec.normalized().dot(local_dir), WEIGHTED_SPLIT_MIN_WEIGHT, 1.0)
		cluster_start = cluster_end + 1

	var total_weighted_dist: float = 0.0
	for i in range(leg_count):
		total_weighted_dist += leg_dists[i] * leg_weights[i]
	total_weighted_dist = maxf(total_weighted_dist, 0.0001)

	var n_target_total: int = ROPE_POINT_COUNT + leg_count - 1
	var leg_lengths: Array[float] = []
	var leg_n: Array[int] = []
	var n_allocated: int = 0
	for i in range(leg_count):
		var length_i: float = visual_length * (leg_dists[i] * leg_weights[i]) / total_weighted_dist
		leg_lengths.append(length_i)
		var n_i: int
		if i == leg_count - 1:
			n_i = clampi(n_target_total - n_allocated, 2, ROPE_POINT_COUNT - 1)
		else:
			n_i = clampi(roundi(float(n_target_total) * length_i / visual_length), 2, ROPE_POINT_COUNT - 1)
		leg_n.append(n_i)
		n_allocated += n_i
	return {"leg_n": leg_n, "leg_lengths": leg_lengths, "leg_weights": leg_weights}


## Cluster-FLOORED split (tether-taut-route-solver, stationary-payout-
## kink task) -- supersedes _compute_piecewise_split_multi_local_weighted
## as this file's LIVE allocation (see that function's own via_point_
## members-cluster-scan, reused verbatim below): cosine-alignment
## discounting turned out to be the wrong lever for the specific bug this
## task investigated. Confirmed via a live headless repro (stationary
## ROV, current=0, REL TMS -0.8,-15.5,-46.0, tether length swept
## 55m->58m against ManifoldStructure's TopFrameCollision, both routers):
## _find_via_points placed FOUR via-points against this single member
## (0.14-0.29m apart, a near-straight progression along the plate's own
## near-tangent crossing, not a zigzag), and the local-weighted split's
## own cosine discount barely moved anything (max_kink_angle_deg
## 60.4->60.9 at the exact peak) because those internal legs already
## point almost exactly along their own cluster's entry->exit chord --
## the "zero effect... cluster's own internal legs already aligned well"
## case that function's own header comment already disclosed as a known,
## observed outcome, not a new discovery. A near-straight progression is
## the COMMON case for a shallow crossing of one wide, flat member, not a
## rare edge case, so this isn't a corner this task can leave unaddressed.
##
## Root cause (confirmed via [LEG_SPLIT_DEBUG] point dumps at the exact
## repro): _compute_piecewise_split_multi's plain formula treats every
## leg -- including these tiny, same-member cluster-internal ones -- as
## an equally real, independently-sagging span competing for a share of
## the SAME fixed visual_length pool. A same-member cluster's internal
## legs aren't that at all: they exist only because the walker needed
## more than one straight-line step to fully clear ONE obstacle, and
## physically represent the rope tracking that SAME surface across the
## whole cluster, not a free hang between two unrelated points. Letting
## them compete for slack by raw distance (or a direction-discounted
## version of it) dilutes the pool available to the REAL legs on either
## side of the cluster -- confirmed directly: leg 5 (last via-point to
## `end`, the ROV, 11.14m straight) was allocated only 11.70m under the
## plain formula, ~5% slack over an 11.14m span, visibly reading as
## "sags normally, then goes almost dead straight" exactly where the
## screenshots showed the kink flattening out past the table edge.
##
## Fix: a same-member cluster's own internal legs get EXACTLY their own
## straight-line distance (zero extra slack -- CatenarySolver draws a
## zero-slack leg dead straight, which is the physically correct shape
## for a short hop tracking one obstacle's own surface) and are removed
## from the competing pool entirely, rather than merely discounted. The
## REMAINING slack (visual_length minus the sum of every cluster-
## internal leg's own straight distance) is then split among every OTHER
## leg -- anchor to the route's first via-point, between via-points of
## DIFFERENT members, and the last via-point to `end` -- proportional to
## THEIR OWN raw distance only, exactly _compute_piecewise_split_multi's
## original formula but with the cluster-internal legs excluded from
## total_dist instead of counted in it. Reduces to that original,
## unweighted formula byte-for-byte whenever no cluster exists (a single
## via-point per member, or none at all) -- the overwhelmingly common
## case across this project's own regression battery -- since there is
## nothing to floor or exclude then.
static func _compute_piecewise_split_multi_cluster_floored(polyline: Array[Vector3], via_point_members: Array, visual_length: float) -> Dictionary:
	var leg_count: int = polyline.size() - 1
	var leg_dists: Array[float] = []
	for i in range(leg_count):
		leg_dists.append(polyline[i].distance_to(polyline[i + 1]))

	## Cluster scan -- identical convention to _compute_piecewise_split_
	## multi_local_weighted's own (via_point_members[k] corresponds to
	## polyline[k+1]); only marks INTERNAL legs (cluster_start+1 through
	## cluster_end inclusive), never the leg carrying the route INTO a
	## cluster's first via-point nor OUT of its last one, so those two
	## boundary legs always stay in the normal competing pool.
	var is_cluster_internal: Array[bool] = []
	for i in range(leg_count):
		is_cluster_internal.append(false)
	var vp_count: int = via_point_members.size()
	var cluster_start: int = 0
	while cluster_start < vp_count:
		var cluster_end: int = cluster_start
		while cluster_end + 1 < vp_count and via_point_members[cluster_end + 1] == via_point_members[cluster_start]:
			cluster_end += 1
		if cluster_end > cluster_start:
			for leg_idx in range(cluster_start + 1, cluster_end + 1):
				is_cluster_internal[leg_idx] = true
		cluster_start = cluster_end + 1

	var floored_length_sum: float = 0.0
	var competing_dist_sum: float = 0.0
	for i in range(leg_count):
		if is_cluster_internal[i]:
			floored_length_sum += leg_dists[i]
		else:
			competing_dist_sum += leg_dists[i]
	## Clamped to 0 (not left negative) for the pathological case where
	## the cluster legs' own combined straight distance somehow exceeds
	## visual_length outright (would require negative slack overall,
	## already nonsensical upstream of this function) -- every competing
	## leg then falls back to a bare straight line too, the same safe
	## degenerate behavior CatenarySolver's own TAUT_RELATIVE_SLACK_
	## EPSILON already gives a zero-slack leg, not a crash.
	var remaining_length: float = maxf(visual_length - floored_length_sum, 0.0)
	competing_dist_sum = maxf(competing_dist_sum, 0.0001)

	var n_target_total: int = ROPE_POINT_COUNT + leg_count - 1
	var leg_lengths: Array[float] = []
	var leg_n: Array[int] = []
	var n_allocated: int = 0
	for i in range(leg_count):
		var length_i: float = leg_dists[i] if is_cluster_internal[i] else remaining_length * leg_dists[i] / competing_dist_sum
		leg_lengths.append(length_i)
		var n_i: int
		if i == leg_count - 1:
			n_i = clampi(n_target_total - n_allocated, 2, ROPE_POINT_COUNT - 1)
		else:
			n_i = clampi(roundi(float(n_target_total) * length_i / visual_length), 2, ROPE_POINT_COUNT - 1)
		leg_n.append(n_i)
		n_allocated += n_i
	return {"leg_n": leg_n, "leg_lengths": leg_lengths}


## DENSE_SAMPLES_PER_LEG -- internal resolution each leg's own catenary
## gets solved at BEFORE the whole multi-leg curve is resampled down to
## ROPE_POINT_COUNT by GLOBAL arc length (see _solve_piecewise_catenary_
## multi's own header comment for the bug this fixes). Deliberately
## generous and NOT tied to ROPE_POINT_COUNT or leg count -- this is a
## cheap, once-per-frame intermediate representation, thrown away right
## after resampling, so its own resolution only needs to be fine enough
## that the resample step's linear interpolation between dense samples
## doesn't itself introduce visible faceting on the tightest realistic
## leg curvature (a via-point-to-via-point leg a few tens of cm long).
const DENSE_SAMPLES_PER_LEG: int = 24

func _solve_piecewise_catenary_multi(polyline: Array[Vector3], visual_length: float, reference_force: Vector3, split: Dictionary) -> PackedVector3Array:
	var leg_lengths: Array = split["leg_lengths"]

	## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, "kink swings
	## between adjacent tether lengths, same member" investigation --
	## see this task's own report for the full evidence trail). Root
	## cause: CatenarySolver.solve already distributes its own points at
	## UNIFORM ARC LENGTH within whatever span it's given -- confirmed by
	## reading its own point-placement loop (target_arc_length scales
	## linearly with point index). But split["leg_n"] (from
	## _compute_piecewise_split_multi, still used for leg_lengths above,
	## no longer for point counts) allocates each leg a POINT COUNT
	## proportional to that leg's own share of total length, clamped to a
	## 2-point MINIMUM regardless of how short the leg actually is. For a
	## detour with one long leg (e.g. 52m, anchor to the first via-point)
	## and several very short legs (e.g. 0.15-0.3m, between closely-
	## spaced via-points near a plate's own edge -- confirmed via a live
	## [LEG_SPLIT_DEBUG] dump: leg_n=[26,2,2,2,2], leg_lengths=[52.40,
	## 0.18,0.29,0.16,2.38] at one reported tether length), the resulting
	## curve is uniform WITHIN each leg but wildly non-uniform ACROSS legs
	## -- roughly 2m/point on the long leg vs ~0.09-0.15m/point on the
	## short ones. The LIVE rope's own points (_rope_points), by contrast,
	## are held at a single GLOBAL uniform segment length by the distance
	## constraint every substep. Blending _rope_points[j] toward
	## reference_curve[j] index-for-index therefore compared two curves
	## with fundamentally different parametrizations along the SAME path
	## -- index j could sit at a very different fraction of the total
	## route depending purely on how the via-point walk happened to slice
	## up that specific frame's detour, which is exactly why a 0.1m
	## change in total tether length (enough to shift which of several
	## near-tied via-point candidates the walk locks onto, or just to
	## nudge the piecewise catenary's own per-leg force balance) could
	## swing the blended result so differently between two barely-
	## different lengths: the MEANING of "index 25" itself was shifting,
	## not just its position along a shared parametrization.
	##
	## Fix: solve every leg at a generous, FIXED internal resolution
	## (DENSE_SAMPLES_PER_LEG, decoupled from ROPE_POINT_COUNT and leg
	## count entirely) to get an accurate dense polyline for the whole
	## multi-leg route, then resample THAT down to exactly
	## ROPE_POINT_COUNT points at GLOBAL uniform arc length (see
	## _resample_polyline_uniform_arc_length below) -- the same
	## parametrization convention the live rope's own distance constraint
	## already enforces, so reference_curve[j] and _rope_points[j] now
	## refer to the same relative position along the route regardless of
	## how many via-points or how unevenly-sized the legs between them
	## happen to be this frame.
	var dense: PackedVector3Array = PackedVector3Array()
	for leg_index in range(polyline.size() - 1):
		var leg_samples: int = maxi(DENSE_SAMPLES_PER_LEG, 2)
		var leg_curve: PackedVector3Array = CatenarySolver.solve(polyline[leg_index], polyline[leg_index + 1], leg_lengths[leg_index], reference_force, leg_samples)
		## Every leg after the first skips its own point 0 -- it's the
		## same shared via-point the previous leg's own last point
		## already wrote (both CatenarySolver.solve calls re-pin their
		## endpoints exactly), same de-duplication the original 2-leg
		## version's curve_b[1]-start used.
		var start_i: int = 0 if leg_index == 0 else 1
		for i in range(start_i, leg_curve.size()):
			dense.append(leg_curve[i])

	return _resample_polyline_uniform_arc_length(dense, ROPE_POINT_COUNT)


## Resamples an arbitrary dense polyline down to exactly target_count
## points at GLOBAL uniform arc length -- see _solve_piecewise_catenary_
## multi's own header comment for why this specific parametrization
## (matching the live rope's own distance-constraint convention) is what
## fixes the reference-curve/live-rope index mismatch. First and last
## points are preserved exactly (t=0 and t=1 land precisely on them by
## construction, not just approximately via interpolation). Falls back
## to repeating dense[0] (or Vector3.ZERO if dense is itself empty, which
## should never happen given every real caller passes a non-empty
## polyline) for a degenerate zero-length or single-point input, rather
## than dividing by a near-zero total length.
static func _resample_polyline_uniform_arc_length(dense: PackedVector3Array, target_count: int) -> PackedVector3Array:
	var result: PackedVector3Array = PackedVector3Array()
	result.resize(target_count)
	if dense.size() < 2 or target_count < 1:
		var fallback: Vector3 = dense[0] if dense.size() > 0 else Vector3.ZERO
		for i in range(target_count):
			result[i] = fallback
		return result

	var cumulative: PackedFloat32Array = PackedFloat32Array()
	cumulative.resize(dense.size())
	cumulative[0] = 0.0
	for i in range(1, dense.size()):
		cumulative[i] = cumulative[i - 1] + dense[i - 1].distance_to(dense[i])
	var total_length: float = cumulative[dense.size() - 1]

	if total_length < 0.0001 or target_count < 2:
		for i in range(target_count):
			result[i] = dense[0]
		return result

	var seg_index: int = 0
	for out_i in range(target_count):
		var target_dist: float = total_length * float(out_i) / float(target_count - 1)
		while seg_index < dense.size() - 2 and cumulative[seg_index + 1] < target_dist:
			seg_index += 1
		var seg_start_dist: float = cumulative[seg_index]
		var seg_end_dist: float = cumulative[seg_index + 1]
		var seg_len: float = seg_end_dist - seg_start_dist
		var t: float = (target_dist - seg_start_dist) / seg_len if seg_len > 0.0001 else 0.0
		result[out_i] = dense[seg_index].lerp(dense[seg_index + 1], clampf(t, 0.0, 1.0))
	result[target_count - 1] = dense[dense.size() - 1]
	return result


## One Gauss-Seidel sweep of the distance constraint across all 17
## segments, in the given direction, ending with both endpoints
## re-pinned. Factored out of _simulate_rope's iteration loop for
## readability -- the loop there calls it once per iteration,
## alternating sweep direction each time.
func _apply_distance_constraint_sweep(forward: bool, segment_length: float, anchor: Vector3, end: Vector3) -> void:
	var start_index: int = 0 if forward else ROPE_POINT_COUNT - 2
	var end_index: int = ROPE_POINT_COUNT - 2 if forward else 0
	var step: int = 1 if forward else -1
	var i: int = start_index
	while true:
		var segment_vector: Vector3 = _rope_points[i + 1] - _rope_points[i]
		var segment_dist: float = segment_vector.length()
		if segment_dist >= 0.0001:
			var correction: Vector3 = segment_vector * ((segment_dist - segment_length) / segment_dist) * 0.5
			if i != 0:
				_rope_points[i] += correction
			if i + 1 != ROPE_POINT_COUNT - 1:
				_rope_points[i + 1] -= correction
		if i == end_index:
			break
		i += step
	## Re-pinned every sweep, not just once at the very end -- with
	## segments longer than the direct distance (that's what slack
	## is), the free point nearest each end gets tugged away from the
	## pin by its neighbor's own correction within a single sweep, so
	## re-asserting the pin here keeps both ends locked exactly in
	## place through every sweep instead of drifting by a fraction of
	## a correction each time.
	_rope_points[0] = anchor
	_rope_points[ROPE_POINT_COUNT - 1] = end


