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


## Solves the catenary between anchor_a and anchor_b for the given total
## rope_length under effective_force, and samples point_count points
## evenly spaced BY ARC LENGTH (not by x) along the resulting curve.
## Returns a PackedVector3Array of exactly point_count points in WORLD
## space, point[0] == anchor_a and point[point_count-1] == anchor_b
## (re-pinned exactly at the end, not just approximately from the solve,
## same belt-and-braces re-pin spirit tms.gd's own distance sweep uses).
static func solve(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, effective_force: Vector3, point_count: int) -> PackedVector3Array:
	var straight_distance: float = anchor_a.distance_to(anchor_b)
	var slack: float = rope_length - straight_distance

	## Degenerate/near-taut guard -- see TAUT_RELATIVE_SLACK_EPSILON's
	## own comment. Also catches straight_distance ~= 0 (coincident
	## anchors) via the maxf floor, which would otherwise divide by
	## ~zero in the relative-slack check.
	if slack <= TAUT_RELATIVE_SLACK_EPSILON * maxf(straight_distance, 0.0001):
		return _sample_straight_line(anchor_a, anchor_b, point_count)

	## local_down defines the catenary's own "which way is down" --
	## NOT necessarily world Vector3.DOWN, since current tilts the
	## effective force off vertical. Falls back to world DOWN if the
	## force is ~zero (shouldn't happen in practice, ROPE_GRAVITY_ACCEL
	## is never 0, but this is a pure function with no knowledge of the
	## caller's constants, so it defends itself anyway).
	var local_down: Vector3 = effective_force.normalized() if effective_force.length() > 0.0001 else Vector3.DOWN

	var line_vec: Vector3 = anchor_b - anchor_a
	## Horizontal (in-plane, perpendicular-to-down) component of the
	## anchor-to-anchor line -- this is D, the catenary's own x-span.
	## Degenerates toward zero when the anchors sit (nearly) directly
	## along the force direction from one another (a rope hanging
	## straight down its own force line has no "which way to bow"
	## question a 2D catenary plane can answer) -- falls back to a
	## straight line rather than dividing by a near-zero D below, same
	## reasoning as the taut-span guard above just for a different
	## degenerate axis.
	var horizontal_vec: Vector3 = line_vec - local_down * line_vec.dot(local_down)
	var d_span: float = horizontal_vec.length()
	if d_span < 0.0001:
		return _sample_straight_line(anchor_a, anchor_b, point_count)
	var local_horizontal: Vector3 = horizontal_vec / d_span

	## up_dir is the catenary plane's own "y increases away from sag"
	## axis -- opposite local_down, not world up, so the sampled curve
	## bows the right way even when current tilts the effective force.
	var up_dir: Vector3 = -local_down
	## h = height of anchor_b above anchor_a IN THE CATENARY PLANE
	## (can be negative -- the catenary math below is symmetric in sign,
	## the solve doesn't care which anchor is "higher").
	var h_offset: float = line_vec.dot(up_dir)

	var target: float = sqrt(maxf(rope_length * rope_length - h_offset * h_offset, 0.0))
	var a: float = _solve_catenary_a(d_span, target)

	## x0 -- the x-position (in the local frame, origin at anchor_a) of
	## the catenary's own lowest point. Derived from the h equation via
	## the sum-to-product identity cosh(A)-cosh(B) = 2 sinh((A+B)/2)
	## sinh((A-B)/2) applied the same way the `a`-only relation itself
	## is derived (see _solve_catenary_a) -- using asinh here instead of
	## the acosh alternative specifically because asinh is single-valued
	## (well-defined for any sign of h_offset) where acosh would need an
	## extra sign-disambiguation step.
	##
	## BUG FIXED (2026-07-18): originally had a `+` here, from a sign
	## error in the identity above (written down as -2 sinh(...)sinh(...)
	## instead of the correct +2 sinh(...)sinh(...)). Every case tried in
	## Part 1's isolated verification, and case (b) of Part 2's live-wired
	## sweep, happened to have h_offset == 0 (symmetric anchors, or
	## current-free gravity-only force) -- asinh(0) == 0 regardless of
	## sign, so the bug was invisible in all of them. Caught when case
	## (c) (current parallel to the span, which tilts the effective force
	## far enough off vertical to produce a large, genuinely nonzero
	## h_offset) produced a reference curve whose point 16 landed over
	## 11m from the pinned endpoint instead of the ~1.7m its arc-length
	## position implied -- traced by hand-deriving x0 against that
	## scenario's own actual numbers rather than trusting the formula.
	## Re-verify any future change to this derivation against a case with
	## h_offset != 0, specifically, not just the symmetric cases that let
	## this slip through once already.
	var x0: float = d_span * 0.5 - a * _asinh(h_offset / target)
	## c -- vertical offset so y(0) (anchor_a, at local x=0) lands
	## exactly on 0 in this frame (anchor_a is the local-frame origin).
	var c: float = -a * cosh(-x0 / a)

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
		points[i] = anchor_a + local_horizontal * x + up_dir * y
	return points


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
