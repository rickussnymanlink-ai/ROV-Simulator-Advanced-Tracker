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

## Below this, anchor and ROV are close enough that direction is
## meaningless to compute -- hide the line rather than draw a
## degenerate sliver (this is also exactly the docked state).
const MIN_VISIBLE_LENGTH: float = 0.05

## Visual-only tube radius the rope's point chain gets rendered as
## (see _build_tube_mesh) -- a bare PRIMITIVE_LINE_STRIP (the original
## implementation) renders at a fixed 1px regardless of camera
## distance on most backends and reads as a faint wire rather than a
## cable. 0.15m (30cm diameter) is deliberately oversized relative to
## a real ROV tether's actual few-cm diameter -- same reasoning as
## thickening cables/ropes in most games: legibility at typical camera
## distances matters more than literal real-world scale here, and this
## is still placeholder-scale geometry throughout (see TMS's own cage
## comment above).
const TETHER_TUBE_RADIUS: float = 0.15
## Hexagon-plus-a-bit cross-section -- reads as round at any normal
## camera distance and keeps per-frame vertex count trivial (17
## segments * 8 sides * 6 verts = 816 for the whole cable, generated
## fresh every frame with no index buffer).
const TETHER_TUBE_SIDES: int = 8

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
## Direct ceiling on how far any single point may drift from the
## straight anchor->end line -- in any direction, enforced inside the
## same iteration loop as the distance constraints (see
## _simulate_rope). Bounding the chain's total LENGTH alone doesn't
## bound how far a fixed-length chain can bow away from that line: a
## chain 6m longer than a 25m span has a true hanging equilibrium that
## can sag upwards of 9m if left long enough, so length has to be
## capped too -- see the geometrically-derived slack cap computed at
## the top of _simulate_rope, which is deliberately DERIVED from this
## value (and the live span) rather than tuned as an independent flat
## number.
const ROPE_MAX_SAG_METERS: float = 4.0
## Safety margin applied to the geometrically-derived slack cap (see
## _simulate_rope) -- the shallow-arc formula it's based on is itself
## an approximation, and only ROPE_CONSTRAINT_ITERATIONS passes are
## spent actually converging toward whatever shape that implies, so
## staying comfortably under the theoretical limit rather than
## touching it exactly leaves room for both without reintroducing the
## fold-forced-by-incompatible-targets problem this constant exists to
## avoid (see ROPE_MAX_SAG_METERS).
const ROPE_SLACK_SAFETY_MARGIN: float = 0.8
const ROPE_MAX_SLACK_FRACTION_OF_SPAN: float = 0.4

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


func _ready() -> void:
	_rov = get_node(rov_path)
	_tether_line = get_node(tether_line_path)
	_tether_mesh = ImmediateMesh.new()
	_tether_line.mesh = _tether_mesh

	## Unshaded and a bright, saturated color -- depth_lighting_controller.gd
	## darkens ambient/fog with depth, which would otherwise dim an
	## ordinary lit material's default gray to near-invisible at any
	## real depth, on top of an ImmediateMesh line already being thin.
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color(1.0, 0.85, 0.2, 1.0)
	## Cull disabled rather than trusting the tube mesh's own winding
	## order (see _build_tube_mesh) -- this project's sandbox can't
	## render a screenshot to visually confirm which side is front-
	## facing, so this is a deliberate belt-and-braces choice: a
	## generated tube is watertight and should already present an
	## outward face everywhere, but disabling culling costs nothing
	## visible on a fully-enclosed, unshaded, single-color mesh this
	## thin and guarantees no face silently disappears from some camera
	## angle if the winding is ever wrong.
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
	var points: PackedVector3Array = _simulate_rope(Vector3.ZERO, offset, total_length, distance, delta)

	_tether_mesh.clear_surfaces()
	_tether_mesh.surface_begin(Mesh.PRIMITIVE_TRIANGLES)
	_add_tube_triangles(points)
	_tether_mesh.surface_end()


## Turns the same flat point chain _simulate_rope() already produced
## into a cylindrical tube instead of a single-pixel line -- purely a
## rendering choice layered on top, the rope simulation itself doesn't
## know or care how its output gets drawn. Builds one ring of
## TETHER_TUBE_SIDES vertices per chain point (oriented to that
## point's local tangent, see _tube_ring), then stitches each pair of
## consecutive rings into a band of quads (2 triangles each) running
## the length of the cable.
func _add_tube_triangles(points: PackedVector3Array) -> void:
	var point_count: int = points.size()
	if point_count < 2:
		return

	var rings: Array[PackedVector3Array] = []
	rings.resize(point_count)
	for i in range(point_count):
		var tangent: Vector3
		if i == 0:
			tangent = points[1] - points[0]
		elif i == point_count - 1:
			tangent = points[i] - points[i - 1]
		else:
			tangent = points[i + 1] - points[i - 1]
		if tangent.length() < 0.0001:
			tangent = Vector3.FORWARD
		rings[i] = _tube_ring(points[i], tangent.normalized())

	for i in range(point_count - 1):
		var ring_a: PackedVector3Array = rings[i]
		var ring_b: PackedVector3Array = rings[i + 1]
		for side in range(TETHER_TUBE_SIDES):
			var next_side: int = (side + 1) % TETHER_TUBE_SIDES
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


## Ring of TETHER_TUBE_SIDES points forming a circle of radius
## TETHER_TUBE_RADIUS around center, in the plane perpendicular to
## tangent -- side_a/side_b are an arbitrary but consistent right-
## handed basis for that plane (picking Vector3.RIGHT as the seed
## whenever tangent is close to world-up avoids the degenerate
## near-zero cross product a pure Vector3.UP seed would hit for a
## near-vertical tether segment).
func _tube_ring(center: Vector3, tangent: Vector3) -> PackedVector3Array:
	var seed_axis: Vector3 = Vector3.RIGHT if absf(tangent.dot(Vector3.UP)) > 0.99 else Vector3.UP
	var side_a: Vector3 = tangent.cross(seed_axis).normalized()
	var side_b: Vector3 = tangent.cross(side_a).normalized()

	var ring: PackedVector3Array = PackedVector3Array()
	ring.resize(TETHER_TUBE_SIDES)
	for side in range(TETHER_TUBE_SIDES):
		var angle: float = TAU * float(side) / float(TETHER_TUBE_SIDES)
		ring[side] = center + (side_a * cos(angle) + side_b * sin(angle)) * TETHER_TUBE_RADIUS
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

	## Standard shallow-cable-sag approximation: a smooth arc with peak
	## sag h over a span L can only hold about 8h^2/(3L) of excess
	## length before there's nowhere left to put more except sharp
	## folds. Deriving the slack ceiling from ROPE_MAX_SAG_METERS and
	## the CURRENT span this way, instead of a flat meter value, is
	## what actually keeps the length target and the sag ceiling
	## mutually satisfiable at every span length -- see
	## ROPE_MAX_SAG_METERS's own comment for the bug this was written
	## to fix. The fraction-of-span cap still applies on top of it,
	## primarily to catch spans short enough that this formula's own
	## shallow-arc assumption (h << L) stops holding.
	var max_smooth_slack: float = 8.0 * ROPE_MAX_SAG_METERS * ROPE_MAX_SAG_METERS / (3.0 * maxf(direct_distance, 0.01)) * ROPE_SLACK_SAFETY_MARGIN
	var visual_slack: float = minf(slack, max_smooth_slack)
	visual_slack = minf(visual_slack, direct_distance * ROPE_MAX_SLACK_FRACTION_OF_SPAN)
	var visual_length: float = direct_distance + visual_slack

	var needs_reset: bool = (
		_rope_points.size() != ROPE_POINT_COUNT
		or _rope_points[ROPE_POINT_COUNT - 1].distance_to(end) > ROPE_TELEPORT_RESET_DISTANCE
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
		## the whole thing from scratch, and a reset only happens on
		## the first frame ever or right after a teleport -- both
		## already-conspicuous moments where a shape that's initially
		## approximate and sharpens up over the next few frames reads
		## as fine, unlike an ordinary frame-to-frame update doing the
		## same.
		_rope_points.resize(ROPE_POINT_COUNT)
		var seed_sag: float = visual_slack * 0.5
		for i in range(ROPE_POINT_COUNT):
			var t: float = float(i) / float(ROPE_POINT_COUNT - 1)
			var point: Vector3 = anchor.lerp(end, t)
			point.y -= seed_sag * 4.0 * t * (1.0 - t)
			_rope_points[i] = point
		_rope_prev_points = _rope_points

	var current_strength: float = _rov.get("current_strength")
	var current_direction_degrees: float = _rov.get("current_direction_degrees")
	var current_direction_rad: float = deg_to_rad(current_direction_degrees)
	## Same heading convention as rov_controller.gd's own
	## _apply_water_current(): 0 deg = -Z, sin/cos giving the world-
	## space direction the current flows toward.
	var current_accel: Vector3 = Vector3(sin(current_direction_rad), 0.0, -cos(current_direction_rad)) * current_strength
	var acceleration: Vector3 = (Vector3.DOWN * ROPE_GRAVITY_ACCEL + current_accel) * perturbation_scale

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

		## Radial sag ceiling (see ROPE_MAX_SAG_METERS), solved inside
		## the same iteration loop as the distance/smoothing passes
		## above so all three negotiate together across the remaining
		## passes rather than one having an unopposed final word.
		if line_length > 0.0001:
			for j in range(1, ROPE_POINT_COUNT - 1):
				var to_point: Vector3 = _rope_points[j] - anchor
				var along: float = clampf(to_point.dot(line_dir), 0.0, line_length)
				var closest_on_line: Vector3 = anchor + line_dir * along
				var perpendicular: Vector3 = _rope_points[j] - closest_on_line
				var perpendicular_dist: float = perpendicular.length()
				if perpendicular_dist > ROPE_MAX_SAG_METERS:
					_rope_points[j] = closest_on_line + perpendicular * (ROPE_MAX_SAG_METERS / perpendicular_dist)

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
