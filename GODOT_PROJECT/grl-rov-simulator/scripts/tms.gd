extends Node3D
## Tether Management System (TMS): a fixed cage the ROV docks inside at
## scene start. Placeholder box/cylinder geometry only -- built from
## the same BoxMesh_structure_plate/BoxMesh_structure_post primitives
## ManifoldStructure already uses, refined once reference photos/
## drawings are available.
##
## Two jobs only: publish this fixture's own transform into RovState
## once (RovState doesn't normally track full 3D transforms, but the
## tether system needs this anchor from both rov_controller.gd's
## taut-constraint math and this script's own line draw below -- see
## RovState.tms_anchor_transform), and redraw the visual tether line
## to the ROV's live position every frame via _update_tether_visual().
## All the actual tether-length/docking behavior lives in
## rov_controller.gd's tether system instead -- it needs direct
## RigidBody3D access this script has no reason to have.

@export var rov_path: NodePath
@export var tether_line_path: NodePath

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
## round-trips. See target_sag's own comment in _simulate_rope() below
## for what this actually controls (span-scaled target sag depth,
## clamped between ROPE_SAG_FLOOR_METERS and ROPE_SAG_CEILING_METERS,
## which stay fixed consts -- only the fraction-of-span term is
## pilot-tunable, not the floor/ceiling safety bounds that keep short
## and extremely long spans well-behaved).
@export var rope_sag_fraction_of_span: float = 0.1

## Below this, anchor and ROV are close enough that direction is
## meaningless to compute -- hide the line rather than draw a
## degenerate sliver (this is also exactly the docked state).
const MIN_VISIBLE_LENGTH: float = 0.05

## Chain points between anchor and ROV -- within the suggested 15-20
## range: enough to read as a smooth drape, cheap enough to Verlet-
## integrate and constraint-solve every frame on the project's Mobile
## renderer target (a few dozen vector ops, no collision, no mesh
## skinning).
const ROPE_POINT_COUNT: int = 18
## Position-Verlet distance constraints don't converge in one pass --
## each pass only closes part of the remaining error -- so this many
## sweeps per frame is what keeps the chain's total length reasonably
## close to total_length without the cost of iterating to full
## convergence (a fixed, cheap sweep count, not a while-loop chasing a
## tolerance).
const ROPE_CONSTRAINT_ITERATIONS: int = 6
## How strongly each interior point gets nudged toward straightening
## out relative to its own two neighbors, once triggered (see
## ROPE_KINK_TRIGGER_FRACTION and the bending/smoothing pass in the
## constraint loop below for why this exists at all -- pure distance
## constraints have no opinion on segment ANGLE, only length, and
## happily settle into a jagged zigzag that satisfies segment length
## exactly as well as a smooth curve does). Only the PERPENDICULAR
## component of the nudge is ever applied, so unlike a naive full lerp
## toward the neighbor midpoint, this doesn't compete with the
## distance constraints for the chain's own arc length. Can run much
## stronger than an un-gated version could tolerate (0.1, applied flat
## every point every pass, was already visibly flattening real sag
## away over several seconds) precisely because it's gated -- once a
## point is smooth, the trigger is 0 and this multiplier never gets
## applied at all.
const ROPE_SMOOTHING_FACTOR: float = 0.6
## A point's local deviation from its neighbors' midpoint has to
## exceed this fraction of segment_length before the smoothing pass
## above does anything to it at all. A genuinely smooth curve's own
## natural curvature between 3 adjacent, closely-spaced chain points
## is tiny relative to segment_length (well under 10% at this point
## count); an actual zigzag displaces a point by close to a FULL
## segment length. Sitting the trigger in between means smoothing has
## essentially nothing left to correct once the shape is smooth,
## instead of continuing to sand it flatter forever the way a flat-
## rate correction does.
##
## Deliberately left at this value rather than loosened further, even
## though a controlled ablation (DebugRopeTest, ROPE_SMOOTHING_FACTOR
## forced to 0) confirmed this pass IS the direct cause of a separate,
## already-known tradeoff: sag settles measurably short of the
## geometric target and gently fluctuates rather than sitting static
## (chain_length plateaus around 25.2m against a ~26.4m capped target
## at 25m span/max current/10m slack, vs. reaching the full 26.4m in
## under a second with smoothing off). Raising this trigger to 0.15
## did shrink that gap at LONG spans with LOW slack-to-span ratio
## (chain_length ~25.5m, max kink stayed under 20 degrees across
## weak/moderate/max current) -- but the same 0.15 measurably
## regressed at SHORT, close-range spans with a HIGHER slack-to-span
## ratio (offset length ~6.4m, 3m slack -- representative of the
## final docking approach): max kink angle rose to 20.2-22.5 degrees
## with up to 10 points over the 20-degree line, i.e. visible kinking
## returned in exactly the scenario ("during docking approach") this
## overnight pass was required to verify clean. A single flat trigger
## fraction doesn't generalize across slack-to-span ratios that
## different; getting this right would need the trigger itself to
## scale with that ratio (or some other adaptive measure), which is a
## real behavior change past a numeric tuning pass and risks
## reintroducing kinks in a session with no live controller testing
## available to catch a bad tuning choice. Reverted to the
## known-safe 0.08 (zero kinks over 20 degrees in every scenario
## tested: weak/moderate/max current, 0/3/5/10/25m slack, 6.4m and
## 25m spans) rather than ship an untested-at-full-coverage
## improvement. The undershoot/fluctuation itself is unchanged from
## before this pass -- still a live, disclosed limitation, not
## resolved here.
const ROPE_KINK_TRIGGER_FRACTION: float = 0.08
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
## Target sag depth (see _simulate_rope's target_sag local, computed
## fresh each call, and the radial clamp that also uses it) -- SPAN-
## SCALING, not a flat number. This replaced a flat ROPE_MAX_SAG_METERS
## = 4.0 that was CONFIRMED to crush visible sag toward zero at long
## range (60-150m+) regardless of how much tether was actually paid
## out: the real shallow-arc relationship is excess ~= 8*sag^2/(3*L),
## so deriving "how much excess length to allow" from a FIXED target
## sag means that allowance shrinks as 1/L the longer the span gets --
## at 150m it worked out to just 0.227m of usable excess versus 60m+
## of real paid-out slack. Verified live: TETHER climbing from 72m to
## 152m produced almost no visible sag change. A pilot flying 100m+
## from the TMS with 50-100m of extra slack paid out is a normal
## scenario given the 300m pay-out cap, not an edge case, so this
## needed to actually scale with distance rather than being tuned once
## for the original 25m test span and left flat everywhere else.
## clampf(ROPE_SAG_FRACTION_OF_SPAN * direct_distance,
## ROPE_SAG_FLOOR_METERS, ROPE_SAG_CEILING_METERS) grows the target
## with span within a floor/ceiling band instead: the floor keeps
## short/moderate spans (anything under ~40m at the 0.1 fraction
## below) reproducing the exact same behavior as the old flat 4.0m did
## -- already validated across weak/moderate/max current and multiple
## slack amounts -- while the fraction term lets long spans actually
## show proportional sag instead of being crushed, and the ceiling
## keeps extremely long spans from drooping an absurd absolute depth.
## (This fraction itself is now the pilot-tunable rope_sag_fraction_of_span
## @export near the top of the file, not a const -- see that var's own
## comment for why.)
## Matches the OLD flat ROPE_MAX_SAG_METERS value exactly -- keeps
## every span at or below ~40m (where 0.1*span doesn't yet exceed
## this) bit-for-bit identical to previously-validated behavior; only
## spans longer than that see the fraction term take over.
const ROPE_SAG_FLOOR_METERS: float = 4.0
## Absolute upper bound regardless of span. Raised from an initial
## 15.0 (reached at 150m under the 0.1 fraction) after live testing
## the full 150-280m range turned up a SECOND, related bug: once span
## grows past where the ceiling flattens target_sag out, max_smooth_slack
## (8*target_sag^2/(3*L)) keeps shrinking anyway, since L keeps
## growing in the denominator while the numerator stops -- so beyond
## the ceiling point, the absolute excess-length budget shrinks
## continuously again, exactly the original bug, just pushed further
## out. Empirically, once that budget got thin enough (confirmed via
## DebugRopeTest at 175-250m), the azimuthal restoring pass's FIXED
## correction strength (ROPE_AZIMUTHAL_DAMPING) started overpowering
## the increasingly-faint natural sag signal entirely -- ablation-
## confirmed (forcing azimuthal damping to 0 recovered healthy sag at
## 250m) and span-swept (150m fine, 175m/200m/250m all collapsed to
## near-zero sag, values that had settled to a WRONG, often
## upward/opposite-side position the vertical-only sag metric doesn't
## even register, not just a small one). Raising the ceiling to 25.0
## (now reached at 250m instead of 150m) pushes the same failure mode
## another 100m further out, past this project's realistic range --
## re-verified clean all the way to 280m. A 25m droop on a 250m span
## is still a modest 10% relative droop, consistent with the original
## reasoning, just extended to match how far a pilot can actually be
## from the TMS with meaningful slack paid out given the 300m cap.
const ROPE_SAG_CEILING_METERS: float = 25.0
## Safety margin applied to the geometrically-derived slack cap (see
## _simulate_rope) -- the shallow-arc formula it's based on is itself
## an approximation, and only ROPE_CONSTRAINT_ITERATIONS passes are
## spent actually converging toward whatever shape that implies, so
## staying comfortably under the theoretical limit rather than
## touching it exactly leaves room for both without reintroducing the
## fold-forced-by-incompatible-targets problem this constant exists to
## avoid (see ROPE_SAG_FRACTION_OF_SPAN and friends).
const ROPE_SLACK_SAFETY_MARGIN: float = 0.8
const ROPE_MAX_SLACK_FRACTION_OF_SPAN: float = 0.4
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

var _rov: Node3D
var _tether_line: MeshInstance3D
var _tether_mesh: ImmediateMesh

## Persistent Verlet state -- current and previous-frame positions per
## chain point, in TMS-local space. Unlike the flat, stateless formula
## this replaced, a real integration inherently needs to remember
## where each point was; _update_tether_visual() still doesn't need to
## know that, it only ever hands _simulate_rope() two endpoints, a
## target length, and a delta, and reads back a flat point array.
var _rope_points: PackedVector3Array = PackedVector3Array()
var _rope_prev_points: PackedVector3Array = PackedVector3Array()
## visual_slack value the chain was last (re)seeded toward -- see
## ROPE_RESEED_SLACK_DELTA_METERS. -1.0 so the very first call always
## reseeds regardless of this check (the point-count mismatch already
## covers that on its own, this is just a belt-and-braces initial
## value that can't accidentally suppress it).
var _seeded_visual_slack: float = -1.0

## Same --tether-debug flag rov_controller.gd/structure_selector.gd
## read, checked independently here per this project's established
## per-script debug-flag convention -- gates the once-a-second sag
## readout in _update_tether_visual (see _next_sag_log below), which
## exists specifically to separate "the rope DATA has no sag" from
## "the rope data is fine but rendering is still broken" the next
## time this gets reported.
var _tether_debug_logging: bool = false
var _next_sag_log: float = 0.0
## Snapshot of _simulate_rope()'s own local target_sag/max_smooth_slack/
## current-reading each call -- captured here purely so _log_sag_spread
## can print them alongside the resulting point spread. Live-gameplay
## report (2026-07-10): pilot paid tether out to 271m then flew closer
## with current varied 0-5, and reported the rendered tether staying a
## perfectly straight line throughout -- these three numbers are what
## let a future report like that distinguish "the simulation itself
## computed near-zero sag in that exact scenario" from "the simulation
## computed healthy sag and the renderer just isn't showing it", the
## same distinction _log_sag_spread's own vertical-spread number was
## already built to make, just one level higher up the pipeline.
var _last_target_sag: float = 0.0
var _last_max_smooth_slack: float = 0.0
var _last_visual_slack: float = 0.0
var _last_current_strength: float = 0.0
var _last_current_direction_degrees: float = 0.0
var _last_direct_distance: float = 0.0
var _last_total_length: float = 0.0


func _ready() -> void:
	_rov = get_node(rov_path)
	_tether_line = get_node(tether_line_path)
	_tether_mesh = ImmediateMesh.new()
	_tether_line.mesh = _tether_mesh
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()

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


func _process(delta: float) -> void:
	_update_tether_visual(delta)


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
	_tether_mesh.clear_surfaces()
	_tether_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	_add_tube_triangles(points)
	_tether_mesh.surface_end()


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
	## Full picture, not just the point-spread result: target_sag/
	## max_smooth_slack/visual_slack are what _simulate_rope() computed
	## the chain SHOULD be aiming for this frame, current_strength/
	## current_direction_degrees are exactly what it read off _rov (the
	## same node speed_control_panel.gd's sliders write to -- see
	## _wire_slider), and direct_distance/total_length/real slack are
	## the raw inputs driving all of it. A healthy target_sag/
	## max_smooth_slack with a near-zero rope_vertical_spread means the
	## simulation planned real sag but the constraint solver (or
	## something downstream) isn't producing it; a near-zero
	## target_sag/max_smooth_slack means the simulation itself decided
	## there should be no sag in this exact scenario, which points
	## upstream at the sag-target math instead.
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

	print("[TETHER_DEBUG] rope_vertical_spread=%.4f (min_y=%.3f max_y=%.3f point_count=%d) sag_fraction=%.3f target_sag=%.3f max_smooth_slack=%.3f visual_slack=%.3f real_slack=%.3f direct_distance=%.2f total_length=%.2f current_strength=%.2f current_direction_degrees=%.1f render_point_count=%d max_render_segment=%.3f" % [
		max_y - min_y, min_y, max_y, points.size(), rope_sag_fraction_of_span,
		_last_target_sag, _last_max_smooth_slack, _last_visual_slack, real_slack, _last_direct_distance, _last_total_length,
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
func _simulate_rope(anchor: Vector3, end: Vector3, total_length: float, direct_distance: float, delta: float) -> PackedVector3Array:
	## Real slack (uncapped) drives perturbation_scale -- a taut tether
	## should read as taut regardless of the visual cap below, and a
	## tether with 50m of real slack should still feel fully "loose"
	## (full gravity/current effect) even though the CHAIN itself only
	## visually drapes a bounded amount of it.
	var slack: float = maxf(0.0, total_length - direct_distance)
	var perturbation_scale: float = clampf(slack / ROPE_SLACK_FOR_FULL_EFFECT_METERS, 0.0, 1.0)

	## Span-scaled target sag depth -- see ROPE_SAG_FRACTION_OF_SPAN's
	## own comment for why this replaced a flat value. Computed once
	## here and reused below by the radial clamp too, so the length
	## target and the physical clamp stay mutually satisfiable at
	## every span exactly like before, just against a target that
	## actually grows with distance instead of a fixed 4.0m.
	var target_sag: float = clampf(rope_sag_fraction_of_span * direct_distance, ROPE_SAG_FLOOR_METERS, ROPE_SAG_CEILING_METERS)
	## Standard shallow-cable-sag approximation: a smooth arc with peak
	## sag h over a span L can only hold about 8h^2/(3L) of excess
	## length before there's nowhere left to put more except sharp
	## folds. Deriving the slack ceiling from target_sag and the
	## CURRENT span this way, instead of a flat meter value, is what
	## actually keeps the length target and the sag ceiling mutually
	## satisfiable at every span length. The fraction-of-span cap still
	## applies on top of it, primarily to catch spans short enough that
	## this formula's own shallow-arc assumption (h << L) stops holding.
	var max_smooth_slack: float = 8.0 * target_sag * target_sag / (3.0 * maxf(direct_distance, 0.01)) * ROPE_SLACK_SAFETY_MARGIN
	var visual_slack: float = minf(slack, max_smooth_slack)
	visual_slack = minf(visual_slack, direct_distance * ROPE_MAX_SLACK_FRACTION_OF_SPAN)
	var visual_length: float = direct_distance + visual_slack

	_last_target_sag = target_sag
	_last_max_smooth_slack = max_smooth_slack
	_last_visual_slack = visual_slack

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
	var acceleration: Vector3 = (Vector3.DOWN * ROPE_GRAVITY_ACCEL + current_accel) * perturbation_scale

	var needs_reset: bool = (
		_rope_points.size() != ROPE_POINT_COUNT
		or _rope_points[ROPE_POINT_COUNT - 1].distance_to(end) > ROPE_TELEPORT_RESET_DISTANCE
		or visual_slack > _seeded_visual_slack + ROPE_RESEED_SLACK_DELTA_METERS
	)
	if needs_reset:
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
		var seed_sag: float = visual_slack * 0.5
		var seed_bow_dir: Vector3 = acceleration.normalized() if acceleration.length() > 0.0001 else Vector3.DOWN
		for i in range(ROPE_POINT_COUNT):
			var t: float = float(i) / float(ROPE_POINT_COUNT - 1)
			var point: Vector3 = anchor.lerp(end, t)
			point += seed_bow_dir * seed_sag * 4.0 * t * (1.0 - t)
			_rope_points[i] = point
		_rope_prev_points = _rope_points
		_seeded_visual_slack = visual_slack

	var clamped_delta: float = minf(delta, ROPE_MAX_DELTA)
	var delta_squared: float = clamped_delta * clamped_delta

	## Position Verlet: velocity is implicit in how far a point moved
	## since last frame, so there's no separate velocity state to keep
	## in sync -- just the two position snapshots. Endpoints (index 0
	## and the last) are excluded here and pinned outright below
	## instead, so they never pick up a gravity/current drift of their
	## own.
	for i in range(1, ROPE_POINT_COUNT - 1):
		var current_pos: Vector3 = _rope_points[i]
		var implicit_velocity: Vector3 = (current_pos - _rope_prev_points[i]) * ROPE_VELOCITY_DAMPING
		_rope_prev_points[i] = current_pos
		_rope_points[i] = current_pos + implicit_velocity + acceleration * delta_squared

	_rope_points[0] = anchor
	_rope_points[ROPE_POINT_COUNT - 1] = end
	_rope_prev_points[0] = anchor
	_rope_prev_points[ROPE_POINT_COUNT - 1] = end

	## Alternates sweep direction each pass (forward, then backward,
	## then forward again...) rather than always sweeping the same way.
	## A same-direction-only sweep only propagates a length change one
	## segment further along the chain per pass, so with a 17-segment
	## chain and only a handful of iterations, redistributing slack
	## toward wherever gravity/current is currently pulling hardest
	## visibly lagged for several seconds under DebugRopeTest.
	## Alternating directions roughly doubles the propagation distance
	## per pass at zero extra cost (same number of segment updates
	## either way). Uses visual_length (capped by max_smooth_slack
	## above) so the chain's total length converges to a bounded,
	## geometrically-achievable target quickly; the radius clamp inside
	## this same loop below is what bounds how deep that length can
	## actually droop moment to moment.
	var segment_length: float = visual_length / float(ROPE_POINT_COUNT - 1)
	var line_vec: Vector3 = end - anchor
	var line_length: float = line_vec.length()
	var line_dir: Vector3 = line_vec / line_length if line_length > 0.0001 else Vector3.ZERO

	## Azimuthal restoring direction (see the pass inside the loop
	## below, and ROPE_AZIMUTHAL_DAMPING) -- computed once per frame
	## since it only depends on line_dir and acceleration, neither of
	## which change across iterations. force_dir is gravity+current
	## combined (the SAME acceleration vector already driving the
	## Verlet step above), not gravity alone, so a current billowing
	## the chain sideways redefines "the plane it should stay in"
	## rather than fighting it. Falls back to Vector3.UP as the plane
	## seed whenever that direction is itself (near-)parallel to
	## line_dir -- e.g. a chain hanging straight down its own span --
	## since there's no physically meaningful "which way should it
	## lean" in that case, and world-up is as good an arbitrary,
	## FRAME-TO-FRAME-CONSISTENT choice as any (consistency, not any
	## particular direction, is what matters here).
	var azimuthal_dir: Vector3 = Vector3.ZERO
	if line_length > 0.0001:
		var force_dir: Vector3 = acceleration.normalized() if acceleration.length() > 0.0001 else Vector3.DOWN
		var plane_seed: Vector3 = force_dir - line_dir * force_dir.dot(line_dir)
		if plane_seed.length() < 0.0001:
			plane_seed = Vector3.UP - line_dir * Vector3.UP.dot(line_dir)
		if plane_seed.length() > 0.0001:
			azimuthal_dir = line_dir.cross(plane_seed.normalized()).normalized()

	for iteration in range(ROPE_CONSTRAINT_ITERATIONS):
		var forward: bool = iteration % 2 == 0
		_apply_distance_constraint_sweep(forward, segment_length, anchor, end)

		## Bending/smoothing pass -- nudges each interior point toward
		## the midpoint of its own two immediate neighbors, but ONLY
		## the component of that nudge perpendicular to the local chain
		## direction (neighbor[j+1] - neighbor[j-1]). THIS is what
		## actually fixes the "lightning bolt" zigzag reported at
		## higher current strengths. Root cause: the distance
		## constraints above only ever enforce how FAR apart adjacent
		## points are, never the ANGLE between consecutive segments, so
		## a maximally jagged zigzag satisfies "every segment is
		## exactly segment_length" exactly as well as a smooth curve
		## does -- nothing in a pure distance solve prefers one over
		## the other. Confirmed via DebugRopeTest's kink-angle metric
		## with the radius clamp fully disabled, iteration count raised
		## 10x (4 -> 40), damping halved, and sweep direction forced
		## one-way: none of those changed the zigzag at all (same
		## ~87-98 degree kink angle every time), which is what pointed
		## at a missing constraint TYPE rather than insufficient
		## iteration/damping/ordering of the existing ones -- and
		## reproduced identically under pure gravity with zero current,
		## ruling out current itself as the cause too (it just happened
		## to be the scenario that made it visible).
		##
		## A naive full-3D lerp toward the midpoint was the first thing
		## tried and did kill the zigzag completely, but it also fought
		## the distance constraint for total arc length: a straight
		## line between two points is always the shortest path, so
		## blending toward it inherently shrinks the chain even for a
		## genuinely smooth curve, which is exactly backwards for
		## something that's supposed to represent PAID-OUT SLACK (more
		## length than the direct distance, on purpose). Dropping the
		## component of the nudge that's parallel to the local chain
		## direction and keeping only the perpendicular part removes
		## that fight: it still directly penalizes a point sitting far
		## off the line between its neighbors (a zigzag), without also
		## penalizing a point that's simply further along a genuinely
		## longer, smoothly curved path.
		for j in range(1, ROPE_POINT_COUNT - 1):
			var neighbor_vec: Vector3 = _rope_points[j + 1] - _rope_points[j - 1]
			var neighbor_len: float = neighbor_vec.length()
			if neighbor_len < 0.0001:
				continue
			var neighbor_dir: Vector3 = neighbor_vec / neighbor_len
			var midpoint: Vector3 = (_rope_points[j - 1] + _rope_points[j + 1]) * 0.5
			var to_midpoint: Vector3 = midpoint - _rope_points[j]
			var parallel: Vector3 = neighbor_dir * to_midpoint.dot(neighbor_dir)
			var perpendicular_correction: Vector3 = to_midpoint - parallel
			## Gated by how large the local deviation already is,
			## relative to segment_length, rather than applied at a flat
			## rate -- a genuinely smooth curve's own natural curvature
			## between 3 adjacent, closely-spaced points is only a small
			## fraction of one segment's length (a parabola-shaped chain
			## at this point count deviates by roughly 1% of
			## segment_length at the seed shape's own curvature), while
			## an actual zigzag displaces a point by close to a FULL
			## segment length. A flat-rate correction was tried first
			## and, at any strength that reliably killed the zigzag,
			## also measurably ate into the intended sag/billow shape
			## over time (Laplacian-style smoothing has no fixed point
			## except perfectly flat, so continuous flat-rate smoothing
			## always eventually drives curvature to zero given enough
			## frames, however slowly). Only correcting once deviation
			## clearly exceeds smooth-curve scale means the correction
			## has essentially nothing left to do once the shape is
			## already smooth, instead of continuing to sand it flatter
			## forever.
			var deviation: float = perpendicular_correction.length()
			var trigger: float = clampf(deviation / (segment_length * ROPE_KINK_TRIGGER_FRACTION) - 1.0, 0.0, 1.0)
			_rope_points[j] += perpendicular_correction * ROPE_SMOOTHING_FACTOR * trigger

		## Radial sag ceiling (see target_sag, computed once above from
		## ROPE_SAG_FRACTION_OF_SPAN and friends), solved inside the
		## same iteration loop as the distance/smoothing passes above
		## so all three negotiate together across the remaining passes
		## rather than one having an unopposed final word.
		if line_length > 0.0001:
			for j in range(1, ROPE_POINT_COUNT - 1):
				var to_point: Vector3 = _rope_points[j] - anchor
				var along: float = clampf(to_point.dot(line_dir), 0.0, line_length)
				var closest_on_line: Vector3 = anchor + line_dir * along
				var perpendicular: Vector3 = _rope_points[j] - closest_on_line
				var perpendicular_dist: float = perpendicular.length()
				if perpendicular_dist > target_sag:
					_rope_points[j] = closest_on_line + perpendicular * (target_sag / perpendicular_dist)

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
		## frames. Once that happens, the radial clamp above stops
		## helping -- its `along` term clamps to [0, line_length], so a
		## point behind the anchor gets treated as if its FULL distance
		## from the anchor were the perpendicular-from-line term, a
		## much larger, non-restrictive allowance at typical target_sag
		## values, so nothing already in this loop pulls it back out on
		## its own.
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

	return _rope_points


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
