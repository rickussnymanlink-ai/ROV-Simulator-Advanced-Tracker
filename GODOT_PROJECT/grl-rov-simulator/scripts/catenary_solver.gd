class_name CatenarySolver
extends RefCounted
## Standalone absolute catenary-curve solver -- computes a real hanging-
## chain shape between two anchor points under a combined gravity+current
## force, independent of any rope simulation's own current point
## positions. Built specifically to replace the local/relative rest-angle
## approaches in tms.gd's bending constraint (see that file's own history
## for BEND_TARGET_WINDOW_RADIUS and friends): every local/relative
## comparison tried there (immediate neighbors, then a wider radius-2
## window) failed for the same proven reason -- a self-consistent period-2
## zigzag looks smooth from any single point's local vantage, no matter
## how wide the comparison window gets, because it has no EXTERNAL
## reference to deviate from. A real catenary shape, computed fresh from
## just the two anchors/length/force (never reading the rope's own current
## point positions), gives the constraint something external to compare
## against instead.
##
## Deliberately isolated from tms.gd's own Verlet/constraint state --
## every function here is a pure function of its arguments, no instance
## state, so it can be unit-tested standalone (see
## _debug_catenary_test.gd), independent of the live rope solve that
## calls into it (tms.gd's _simulate_rope, via the reference_curve local
## and REFERENCE_BLEND_STRENGTH -- see that const's own comment for how
## the blend is wired in and validated).
##
## This file only solves the curve and samples points; it never touches
## _rope_points directly. The blend itself lives in tms.gd.

## Bisection iteration counts -- fixed, cheap sweep counts (same
## established pattern as ROPE_CONSTRAINT_ITERATIONS/friends in tms.gd:
## a fixed count, not a while-loop chasing a tolerance). 80 halvings on
## an initial bracket takes the interval width down by a factor of
## 2^80 -- absurdly overkill for float precision, but bisection is cheap
## per-iteration (one sinh/cosh call) and this only runs once per frame
## per reference-curve rebuild in Part 2, not per constraint iteration.
const BISECTION_ITERATIONS: int = 80
## How many times _solve_catenary_a's initial bracket is allowed to
## double while searching for an upper bound with f(a) < target -- see
## that function's own comment for why doubling (not a fixed large
## constant) is what handles both very taut-ish and very slack spans
## without the bracket being needlessly wide (and therefore numerically
## imprecise) at the common, moderate-slack case.
const BRACKET_EXPAND_ITERATIONS: int = 60
## Relative slack-to-span threshold below which the span is treated as
## taut and the catenary solve is skipped entirely in favor of a straight
## line between anchors. Exists because the catenary parameter `a` this
## solver searches for approaches INFINITY as rope_length approaches the
## straight-line anchor distance (a taut line is the a->infinity limit of
## a catenary) -- rather than chase that asymptote with an ever-wider
## bisection bracket for diminishing-to-zero visual sag, this short-
## circuits to the exact, numerically trivial answer (a straight line)
## once the slack is small enough that the true sag would be
## imperceptible anyway. 1e-4 (0.01% of the straight-line distance) is
## comfortably below anything visually distinguishable from taut at this
## project's scale (meters), while still leaving genuine low-slack
## catenaries (a few % slack) solved as real curves, not snapped flat.
const TAUT_RELATIVE_SLACK_EPSILON: float = 0.0001


## Combined gravity+current effective force -- see this function's own
## call sites for why this exists as a separate step rather than being
## inlined: it's the ONE place this solver borrows sim-specific physics
## (reusing tms.gd's own current-direction convention) rather than
## inventing a new formula, kept here so a future caller only has to
## match ONE function's contract instead of re-deriving the convention.
## Mirrors tms.gd's _simulate_rope acceleration formula exactly (0 deg =
## -Z, sin/cos giving the world-space direction current flows toward),
## MINUS that function's own perturbation_scale slack-fade term -- this
## solver wants the TRUE physical force for shaping a reference curve,
## not the near-taut visual-twitch damping that's specific to the live
## Verlet sim.
static func compute_effective_force(gravity_accel: float, current_strength: float, current_direction_degrees: float) -> Vector3:
	var current_direction_rad: float = deg_to_rad(current_direction_degrees)
	var current_accel: Vector3 = Vector3(sin(current_direction_rad), 0.0, -cos(current_direction_rad)) * current_strength
	return Vector3.DOWN * gravity_accel + current_accel


## Solves the catenary's own plane/shape parameters for (anchor_a,
## anchor_b, rope_length, effective_force) WITHOUT sampling any points --
## factored out of solve() below so a caller needing the raw plane (not
## just sampled points along it), like leg_crosses_box_exact further
## down, shares this derivation BYTE-FOR-BYTE rather than risking a
## second, independently-maintained (and possibly divergent) copy of the
## same math. solve() itself is now a thin wrapper: call this, then
## sample. See solve()'s own comment for what each returned field means
## geometrically.
##
## {"straight": true} means the span is taut/degenerate (see
## TAUT_RELATIVE_SLACK_EPSILON's own comment) -- there is no real catenary
## plane to speak of, and callers should fall back to the exact straight-
## line-vs-whatever-they-need-to-test case (solve() itself falls back to
## _sample_straight_line; leg_crosses_box_exact below falls back to
## _straight_leg_crosses_box_exact), never treat this as a curve with a
## degenerate a.
static func solve_plane(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, effective_force: Vector3) -> Dictionary:
	var straight_distance: float = anchor_a.distance_to(anchor_b)
	var slack: float = rope_length - straight_distance
	if slack <= TAUT_RELATIVE_SLACK_EPSILON * maxf(straight_distance, 0.0001):
		return {"straight": true}

	var local_down: Vector3 = effective_force.normalized() if effective_force.length() > 0.0001 else Vector3.DOWN
	var line_vec: Vector3 = anchor_b - anchor_a
	var horizontal_vec: Vector3 = line_vec - local_down * line_vec.dot(local_down)
	var d_span: float = horizontal_vec.length()
	if d_span < 0.0001:
		return {"straight": true}
	var local_horizontal: Vector3 = horizontal_vec / d_span
	var up_dir: Vector3 = -local_down
	var h_offset: float = line_vec.dot(up_dir)

	var target: float = sqrt(maxf(rope_length * rope_length - h_offset * h_offset, 0.0))
	var a: float = _solve_catenary_a(d_span, target)
	var x0: float = d_span * 0.5 - a * _asinh(h_offset / target)
	var c: float = -a * cosh(-x0 / a)

	return {
		"straight": false,
		"origin": anchor_a,
		"local_horizontal": local_horizontal,
		"up_dir": up_dir,
		"d_span": d_span,
		"a": a,
		"x0": x0,
		"c": c,
	}


## Solves the catenary between anchor_a and anchor_b for the given total
## rope_length under effective_force, and samples point_count points
## evenly spaced BY ARC LENGTH (not by x) along the resulting curve.
## Returns a PackedVector3Array of exactly point_count points in WORLD
## space, point[0] == anchor_a and point[point_count-1] == anchor_b
## (re-pinned exactly at the end, not just approximately from the solve,
## same belt-and-braces re-pin spirit tms.gd's own distance sweep uses).
##
## Thin wrapper around solve_plane() (see that function's own comment) --
## refactored this way (tether-taut-route-solver, exact-intersection
## task) specifically so leg_crosses_box_exact below can share the
## identical plane/shape derivation instead of re-deriving it a second
## time; re-verified via _debug_catenary_test.gd after this refactor to
## confirm byte-for-byte identical output to the pre-refactor version.
static func solve(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, effective_force: Vector3, point_count: int) -> PackedVector3Array:
	var plane: Dictionary = solve_plane(anchor_a, anchor_b, rope_length, effective_force)
	if plane["straight"]:
		return _sample_straight_line(anchor_a, anchor_b, point_count)

	var origin: Vector3 = plane["origin"]
	var local_horizontal: Vector3 = plane["local_horizontal"]
	var up_dir: Vector3 = plane["up_dir"]
	var d_span: float = plane["d_span"]
	var a: float = plane["a"]
	var x0: float = plane["x0"]
	var c: float = plane["c"]
	## s0_offset makes s(0) == 0 exactly (arc length measured from
	## anchor_a), same role as c above but for the arc-length function
	## instead of the height function -- see _find_x_for_arc_length.
	var s0_offset: float = -a * sinh(-x0 / a)

	var points: PackedVector3Array = PackedVector3Array()
	points.resize(point_count)
	points[0] = anchor_a
	points[point_count - 1] = anchor_b
	for i in range(1, point_count - 1):
		var target_arc_length: float = rope_length * float(i) / float(point_count - 1)
		var x: float = _find_x_for_arc_length(target_arc_length, a, x0, s0_offset, d_span)
		var y: float = a * cosh((x - x0) / a) + c
		points[i] = origin + local_horizontal * x + up_dir * y
	return points


## ============================================================
## EXACT SEGMENT-VS-CATENARY INTERSECTION TEST (tether-taut-route-solver,
## replacing the sampled-curve crossing check)
## ============================================================
## Shared by BOTH of this branch's own sampled-curve consumers in tms.gd
## -- find_taut_via_points_sag_aware's Phase A routing check and
## _update_parallel_taut_clearance's clearance measurement -- see this
## branch's own report for the full design rationale/live-flight-test
## motivation. ONE function, wired into both call sites, not two
## independently-maintained copies of the same geometry.
##
## Never discretizes the curve into samples. Works directly from the
## curve's own exact closed-form definition (solve_plane's a/x0/c above,
## shared byte-for-byte with solve()) and the box's exact planar cross-
## section -- "does the curve enter the box anywhere along its
## continuous domain" is answered exactly, not sampled through finitely
## many points. This directly fixes the defect tms.gd's own
## CROSSING_DETECTION_SAMPLE_COUNT_MIN/MAX exists to paper over: a true
## crossing that dips into a box only BETWEEN two samples (up to ~1.5m
## apart, CROSSING_DETECTION_METERS_PER_SAMPLE) was invisible to the
## sampled check, and a straight chord between two samples can also
## cross a box FACE the true curve never touches (or fail to cross one
## the true curve does) -- both false negatives and false positives are
## possible from sampling alone, in either direction.
##
## ALGORITHM (plane-clip + bisection-per-monotonic-branch):
## 1. The leg's catenary lies entirely within ONE plane (solve_plane's
##    own local_horizontal/up_dir basis through anchor_a) -- transform
##    that plane's origin and basis into the target box's own LOCAL
##    frame (box_transform_inverse, the exact same convention every
##    other box test in tms.gd already uses), where the box is simply
##    [-half_extents, half_extents].
## 2. Each of the box's 6 faces becomes a LINEAR inequality in the
##    catenary's own native (x, y) plane-parameter coordinates (x =
##    distance along local_horizontal, y = a*cosh((x-x0)/a)+c along
##    up_dir). Clipping a generously large starting quad against all 6
##    half-planes (Sutherland-Hodgman, closed-form line/half-plane
##    intersection -- no bisection needed for this step, a linear edge
##    against a linear boundary has an exact algebraic solution) gives
##    the EXACT convex polygon = box INTERSECT leg's-own-solve-plane,
##    directly in (x, y).
## 3. Empty polygon -> the plane never touches the box -> exact "no
##    crossing", done, no further work.
## 4. Otherwise: check whether either curve endpoint already sits inside
##    the polygon (closed-form point-in-convex-polygon via consistent
##    edge cross-product signs). Then, per polygon EDGE (a straight 2D
##    segment), test the curve against that edge's own line: h(x) =
##    f(x) - line_y(x) is CONVEX everywhere (f is a*cosh(...)+c, convex
##    everywhere; line_y is linear) regardless of x0, so h has at most
##    ONE critical point x*, found by bisecting f'(x) = sinh((x-x0)/a)
##    (itself monotonic increasing, since f is convex) against the
##    edge's own slope. Splitting the edge's valid x-range at x* leaves
##    at most two MONOTONIC pieces, each searched by ordinary sign-
##    bracketed bisection for h(x) == 0 -- an exact root, not an
##    approximation between arbitrary samples.
## 5. The smallest crossing x found (across all edges, plus either
##    "already inside" endpoint) is the exact first entry point along
##    the leg, converted back to WORLD space via the ORIGINAL (non-box-
##    local) plane parametrization -- mirrors tms.gd's own
##    _first_crossing_in_segment return contract (hit_found/entry point)
##    so it drops into the same call sites with minimal surrounding
##    change.
##
## Bisection tolerance: LEG_BOX_BISECTION_ITERATIONS (30) per root
## search -- a FIXED iteration count, not a while-loop chasing an error
## bound, same convention as tms.gd's own SEED_SAG_BISECTION_ITERATIONS,
## whose own comment confirms 30 halvings shrinks even a very wide
## (hundreds of meters) starting bracket to sub-micrometer precision --
## absurdly overkill for float precision here too, and cheap: this only
## runs per (leg, member) pair when the parallel solver is actually
## enabled, not per frame globally regardless of toggle state.
const LEG_BOX_BISECTION_ITERATIONS: int = 30
## Starting Sutherland-Hodgman quad half-size, in the catenary's own
## (x, y) plane-parameter space (NOT world meters directly, though at
## this project's scale it's close). This project's real spans top out
## around 300m (see tms.gd's own CROSSING_DETECTION_SAMPLE_COUNT_MAX
## comment) -- 10000 is a >30x safety margin, cheap since it only sizes
## the INITIAL polygon before clipping and never appears in the final
## (already-clipped-down) result.
const LEG_BOX_CLIP_BOUND: float = 10000.0


## Exact segment-vs-catenary intersection test -- see this file's own
## header block above (EXACT SEGMENT-VS-CATENARY INTERSECTION TEST) for
## the full algorithm. box_transform_inverse/box_half_extents follow the
## exact same convention every box test in tms.gd already uses (a
## _wrap_members entry's own "transform_inverse"/"half_extents").
## Returns {"crosses": false} if the leg's true continuous curve never
## enters the box anywhere along its own span, or {"crosses": true,
## "entry_point": Vector3 (WORLD space, the exact first entry point in
## x/arc-length order)} if it does.
static func leg_crosses_box_exact(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, effective_force: Vector3, box_transform_inverse: Transform3D, box_half_extents: Vector3) -> Dictionary:
	var plane: Dictionary = solve_plane(anchor_a, anchor_b, rope_length, effective_force)
	if plane["straight"]:
		return _straight_leg_crosses_box_exact(anchor_a, anchor_b, box_transform_inverse, box_half_extents)

	var plane_origin: Vector3 = plane["origin"]
	var plane_local_horizontal: Vector3 = plane["local_horizontal"]
	var plane_up_dir: Vector3 = plane["up_dir"]
	var origin_local: Vector3 = box_transform_inverse * plane_origin
	var lh_local: Vector3 = box_transform_inverse.basis * plane_local_horizontal
	var ud_local: Vector3 = box_transform_inverse.basis * plane_up_dir
	var a: float = plane["a"]
	var x0: float = plane["x0"]
	var c: float = plane["c"]
	var d_span: float = plane["d_span"]

	## ---- Plane-clip: box ∩ leg's-own-solve-plane, in (x, y) ----
	var poly: PackedVector2Array = PackedVector2Array([
		Vector2(-LEG_BOX_CLIP_BOUND, -LEG_BOX_CLIP_BOUND), Vector2(LEG_BOX_CLIP_BOUND, -LEG_BOX_CLIP_BOUND),
		Vector2(LEG_BOX_CLIP_BOUND, LEG_BOX_CLIP_BOUND), Vector2(-LEG_BOX_CLIP_BOUND, LEG_BOX_CLIP_BOUND),
	])
	for axis in range(3):
		for sign_f in [1.0, -1.0]:
			var coeff_a: float = sign_f * lh_local[axis]
			var coeff_b: float = sign_f * ud_local[axis]
			var coeff_c: float = box_half_extents[axis] - sign_f * origin_local[axis]
			poly = _clip_polygon_halfplane(poly, coeff_a, coeff_b, coeff_c)
			if poly.size() == 0:
				return {"crosses": false}

	## ---- Endpoint-inside check (curve already starts/ends inside) ----
	var y0: float = a * cosh((0.0 - x0) / a) + c
	var y1: float = a * cosh((d_span - x0) / a) + c
	if _point_in_convex_polygon(Vector2(0.0, y0), poly):
		return {"crosses": true, "entry_point": plane_origin}
	if _point_in_convex_polygon(Vector2(d_span, y1), poly):
		return {"crosses": true, "entry_point": plane_origin + plane_local_horizontal * d_span + plane_up_dir * y1}

	## ---- Per-edge exact crossing search ----
	var best_x: float = INF
	var n: int = poly.size()
	for i in range(n):
		var v1: Vector2 = poly[i]
		var v2: Vector2 = poly[(i + 1) % n]
		var edge_x: float = _curve_crosses_edge_exact(v1, v2, a, x0, c, 0.0, d_span)
		if edge_x < best_x:
			best_x = edge_x

	if is_inf(best_x):
		return {"crosses": false}
	var entry_y: float = a * cosh((best_x - x0) / a) + c
	return {"crosses": true, "entry_point": plane_origin + plane_local_horizontal * best_x + plane_up_dir * entry_y}


## Degenerate (taut/zero-span) fallback -- an exact straight-line-vs-box
## slab test in the box's own local space, same convention as tms.gd's
## own _segment_intersects_box, kept self-contained here (not calling
## into tms.gd) since this file is deliberately standalone -- see this
## file's own header comment on why.
static func _straight_leg_crosses_box_exact(anchor_a: Vector3, anchor_b: Vector3, box_transform_inverse: Transform3D, box_half_extents: Vector3) -> Dictionary:
	var seg_a: Vector3 = box_transform_inverse * anchor_a
	var seg_b: Vector3 = box_transform_inverse * anchor_b
	var dir: Vector3 = seg_b - seg_a
	var t_min: float = 0.0
	var t_max: float = 1.0
	for axis in range(3):
		var origin_axis: float = seg_a[axis]
		var dir_axis: float = dir[axis]
		var lo: float = -box_half_extents[axis]
		var hi: float = box_half_extents[axis]
		if absf(dir_axis) < 0.0000001:
			if origin_axis < lo or origin_axis > hi:
				return {"crosses": false}
			continue
		var t1: float = (lo - origin_axis) / dir_axis
		var t2: float = (hi - origin_axis) / dir_axis
		if t1 > t2:
			var tmp: float = t1
			t1 = t2
			t2 = tmp
		t_min = maxf(t_min, t1)
		t_max = minf(t_max, t2)
		if t_min > t_max:
			return {"crosses": false}
	return {"crosses": true, "entry_point": anchor_a + (anchor_b - anchor_a) * t_min}


## Standard Sutherland-Hodgman: keeps the part of `poly` where
## coeff_a*x + coeff_b*y <= coeff_c, clipping any edge that crosses that
## boundary at the EXACT (closed-form) line/half-plane intersection
## point -- no bisection needed, a linear polygon edge against a linear
## boundary has an exact algebraic solution.
static func _clip_polygon_halfplane(poly: PackedVector2Array, coeff_a: float, coeff_b: float, coeff_c: float) -> PackedVector2Array:
	var result: PackedVector2Array = PackedVector2Array()
	var n: int = poly.size()
	if n == 0:
		return result
	for i in range(n):
		var cur: Vector2 = poly[i]
		var nxt: Vector2 = poly[(i + 1) % n]
		var cur_val: float = coeff_a * cur.x + coeff_b * cur.y - coeff_c
		var nxt_val: float = coeff_a * nxt.x + coeff_b * nxt.y - coeff_c
		var cur_inside: bool = cur_val <= 0.0
		var nxt_inside: bool = nxt_val <= 0.0
		if cur_inside:
			result.append(cur)
		if cur_inside != nxt_inside:
			var t: float = cur_val / (cur_val - nxt_val)
			result.append(cur.lerp(nxt, t))
	return result


## Point-in-convex-polygon via consistent edge cross-product signs --
## exact for a convex polygon with vertices in a consistent winding
## order (guaranteed by _clip_polygon_halfplane, which never reverses
## the starting quad's own winding).
static func _point_in_convex_polygon(p: Vector2, poly: PackedVector2Array) -> bool:
	var n: int = poly.size()
	if n < 3:
		return false
	var sign_seen: float = 0.0
	for i in range(n):
		var v1: Vector2 = poly[i]
		var v2: Vector2 = poly[(i + 1) % n]
		var edge: Vector2 = v2 - v1
		var to_p: Vector2 = p - v1
		var cross: float = edge.x * to_p.y - edge.y * to_p.x
		if absf(cross) < 0.000001:
			continue
		if sign_seen == 0.0:
			sign_seen = signf(cross)
		elif signf(cross) != sign_seen:
			return false
	return true


## Exact curve-vs-edge crossing search for ONE polygon edge (v1->v2, a
## straight 2D segment) -- see this file's own header block (step 4) for
## the h(x) convexity argument. Returns the smallest x in
## [domain_lo, domain_hi] INTERSECT the edge's own x-range where the
## curve crosses this edge, or INF if it never does.
static func _curve_crosses_edge_exact(v1: Vector2, v2: Vector2, a: float, x0: float, c: float, domain_lo: float, domain_hi: float) -> float:
	var edge_x_lo: float = minf(v1.x, v2.x)
	var edge_x_hi: float = maxf(v1.x, v2.x)
	var x_lo: float = maxf(domain_lo, edge_x_lo)
	var x_hi: float = minf(domain_hi, edge_x_hi)
	if x_lo > x_hi:
		return INF

	## Vertical edge (v1.x == v2.x): the edge isn't a function of x --
	## test the curve's own single point at that x directly against the
	## edge's y-span instead of dividing by a ~zero run.
	if absf(v2.x - v1.x) < 0.000001:
		var edge_x: float = v1.x
		if edge_x < domain_lo or edge_x > domain_hi:
			return INF
		var curve_y: float = a * cosh((edge_x - x0) / a) + c
		if curve_y >= minf(v1.y, v2.y) and curve_y <= maxf(v1.y, v2.y):
			return edge_x
		return INF

	var slope: float = (v2.y - v1.y) / (v2.x - v1.x)
	var intercept: float = v1.y - slope * v1.x

	## h(x) = f(x) - line(x) is CONVEX everywhere (f is a*cosh(...)+c,
	## convex everywhere; line is linear) -- find its own critical point
	## x_star by bisecting f'(x) - slope, since f'(x) = sinh((x-x0)/a) is
	## itself monotonic increasing (f convex), so f'(x) - slope has at
	## most one root, well-posed for bisection the same way
	## _solve_catenary_a's own monotonicity argument is.
	var x_star: float = _bisect_derivative_match(x_lo, x_hi, a, x0, slope)

	var h_lo: float = (a * cosh((x_lo - x0) / a) + c) - (slope * x_lo + intercept)
	var h_star: float = (a * cosh((x_star - x0) / a) + c) - (slope * x_star + intercept)
	var h_hi: float = (a * cosh((x_hi - x0) / a) + c) - (slope * x_hi + intercept)

	var best: float = INF
	if x_star > x_lo and (h_lo == 0.0 or h_star == 0.0 or (h_lo > 0.0) != (h_star > 0.0)):
		best = minf(best, _bisect_h(x_lo, x_star, a, x0, c, slope, intercept))
	if x_hi > x_star and (h_star == 0.0 or h_hi == 0.0 or (h_star > 0.0) != (h_hi > 0.0)):
		best = minf(best, _bisect_h(x_star, x_hi, a, x0, c, slope, intercept))
	return best


## Bisects f'(x) - slope = sinh((x-x0)/a) - slope for its single root --
## the x-position of h(x) = f(x) - line(x)'s own critical point (h is
## convex, see _curve_crosses_edge_exact's own comment). Monotonic
## increasing in x (f is convex, so f' is monotonic), well-posed for
## plain bisection. Clamps to x_lo/x_hi outright when the root falls
## outside the bracket (h is already monotonic across the whole range in
## that case -- no real critical point inside it).
static func _bisect_derivative_match(x_lo: float, x_hi: float, a: float, x0: float, slope: float) -> float:
	var lo: float = x_lo
	var hi: float = x_hi
	var f_lo: float = sinh((lo - x0) / a) - slope
	if f_lo >= 0.0:
		return lo
	var f_hi: float = sinh((hi - x0) / a) - slope
	if f_hi <= 0.0:
		return hi
	for _i in range(LEG_BOX_BISECTION_ITERATIONS):
		var mid: float = (lo + hi) * 0.5
		var f_mid: float = sinh((mid - x0) / a) - slope
		if f_mid < 0.0:
			lo = mid
		else:
			hi = mid
	return (lo + hi) * 0.5


## Bisects h(x) = f(x) - line(x) for its root on [x_lo, x_hi], given h is
## monotonic on this sub-range (caller already split the edge's own
## range at h's critical point) and its endpoints bracket (or touch)
## zero.
static func _bisect_h(x_lo: float, x_hi: float, a: float, x0: float, c: float, slope: float, intercept: float) -> float:
	var lo: float = x_lo
	var hi: float = x_hi
	var h_lo: float = (a * cosh((lo - x0) / a) + c) - (slope * lo + intercept)
	if absf(h_lo) < 0.0000001:
		return lo
	var increasing: bool = h_lo < 0.0
	for _i in range(LEG_BOX_BISECTION_ITERATIONS):
		var mid: float = (lo + hi) * 0.5
		var h_mid: float = (a * cosh((mid - x0) / a) + c) - (slope * mid + intercept)
		if (h_mid < 0.0) == increasing:
			lo = mid
		else:
			hi = mid
	return (lo + hi) * 0.5


## sqrt(L^2 - h^2) = 2a*sinh(D/(2a)) -- the standard catenary-between-
## unequal-height-supports identity (derived by eliminating x0 from the
## arc-length and height equations via sum-to-product identities), used
## here exactly as given rather than re-derived: it isolates `a` into a
## SINGLE equation, avoiding a coupled 2-unknown (a, x0) solve.
## Monotonic in a (confirmed via the limits used to build the bisection
## bracket below: as a->0+, 2a*sinh(D/2a)->infinity; as a->infinity,
## 2a*sinh(D/2a)->D from above, always > D since sinh(u) > u for u > 0)
## -- solved via bisection per the instruction to avoid Newton-Raphson
## derivative bugs, not because bisection is otherwise preferred here.
static func _solve_catenary_a(d_span: float, target: float) -> float:
	var a_lo: float = 0.0001
	var a_hi: float = maxf(d_span, 0.0001)
	## Expand the bracket by doubling until f(a_hi) < target -- doubling
	## rather than jumping straight to one large fixed constant keeps
	## the bracket no wider than the specific span/slack combination
	## actually needs, which matters because bisection precision is
	## limited by the INITIAL bracket width (each halving only removes
	## one bit of that starting uncertainty) -- an unnecessarily wide
	## bracket for an easy, low-slack case would waste precision on
	## exactly the cases where precision matters most (the taut-ish end,
	## already partly handled by the TAUT_RELATIVE_SLACK_EPSILON
	## short-circuit, but not entirely -- slack can be small without
	## being THAT small).
	var expand_count: int = 0
	while _catenary_f(a_hi, d_span) > target and expand_count < BRACKET_EXPAND_ITERATIONS:
		a_hi *= 2.0
		expand_count += 1
	for i in range(BISECTION_ITERATIONS):
		var a_mid: float = (a_lo + a_hi) * 0.5
		## f is DEcreasing in a (see the monotonicity note above) -- a
		## mid-value f still ABOVE target means a_mid is still on the
		## "a too small" side, so raise the lower bound; at or below
		## target means a_mid is on (or past) the "a too large" side,
		## so lower the upper bound.
		if _catenary_f(a_mid, d_span) > target:
			a_lo = a_mid
		else:
			a_hi = a_mid
	return (a_lo + a_hi) * 0.5


static func _catenary_f(a: float, d_span: float) -> float:
	return 2.0 * a * sinh(d_span / (2.0 * a))


## Inverts s(x) = a*sinh((x-x0)/a) + s0_offset for x via bisection --
## s(x) is strictly increasing (ds/dx = cosh((x-x0)/a) > 0 always), so
## bisection on x in [0, d_span] is well-posed the same way the `a`
## solve above is.
static func _find_x_for_arc_length(target_arc_length: float, a: float, x0: float, s0_offset: float, d_span: float) -> float:
	var x_lo: float = 0.0
	var x_hi: float = d_span
	for i in range(BISECTION_ITERATIONS):
		var x_mid: float = (x_lo + x_hi) * 0.5
		var s_mid: float = a * sinh((x_mid - x0) / a) + s0_offset
		if s_mid < target_arc_length:
			x_lo = x_mid
		else:
			x_hi = x_mid
	return (x_lo + x_hi) * 0.5


## asinh(x) = ln(x + sqrt(x^2+1)) -- GDScript's global scope has
## sinh/cosh/tanh but not the inverse hyperbolic functions, so this is
## implemented directly rather than assumed built-in. Well-defined and
## numerically stable for any real x (the sqrt argument is always >= 1,
## never negative, and x + sqrt(x^2+1) is always > 0 so ln never sees a
## non-positive argument).
static func _asinh(x: float) -> float:
	return log(x + sqrt(x * x + 1.0))


static func _sample_straight_line(anchor_a: Vector3, anchor_b: Vector3, point_count: int) -> PackedVector3Array:
	var points: PackedVector3Array = PackedVector3Array()
	points.resize(point_count)
	for i in range(point_count):
		var t: float = float(i) / float(point_count - 1)
		points[i] = anchor_a.lerp(anchor_b, t)
	return points
