extends Node
## Headless-only diagnostic: exercises CatenarySolver in complete isolation
## from the live rope simulation -- no _rope_points, no tms.gd, no scene
## dependency at all beyond this node existing. Prints the sampled point
## set for a fixed set of built-in test cases, then quits. Total no-op
## unless --catenary-test is passed. CatenarySolver is now wired into the
## live rope solve too (tms.gd's _simulate_rope, via REFERENCE_BLEND_STRENGTH)
## -- this harness stays as a fast, scene-independent regression check for
## the solver's own math (see Case 3 in particular, added specifically
## because it caught a real sign bug the live-wired tests alone didn't
## surface until later).
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --catenary-test --quit

## Matches ROPE_POINT_COUNT in tms.gd -- kept as a separate local const
## rather than importing it, since this script deliberately has zero
## dependency on tms.gd (that's the whole point of testing the solver in
## isolation from the live rope solve it feeds into). Keep this in sync
## by hand if ROPE_POINT_COUNT ever changes again (currently 27, raised
## from 18 after the point-count sweep documented on that const).
const POINT_COUNT: int = 27
## Matches ROPE_GRAVITY_ACCEL in tms.gd.
const GRAVITY_ACCEL: float = 3.0
## Explicit preload rather than relying on CatenarySolver's class_name
## global registration -- that requires a project rescan (editor launch)
## to populate res://.godot/global_script_class_cache.cfg that a fresh
## headless run doesn't reliably trigger on its own.
const CatenarySolver = preload("res://scripts/catenary_solver.gd")


func _ready() -> void:
	if not ("--catenary-test" in OS.get_cmdline_user_args()):
		return

	print("[CATENARY_TEST] === Case 1: zero-current, symmetric horizontal span ===")
	_run_case(
		Vector3(0, 0, 0), Vector3(20, 0, 0),
		30.0,  ## rope_length: 20m direct distance + 10m slack
		0.0, 0.0,
	)

	print("[CATENARY_TEST] === Case 2a: near-taut, BELOW epsilon (triggers straight-line short-circuit) ===")
	_run_case(
		Vector3(0, 0, 0), Vector3(20, 0, 0),
		20.001,  ## slack=0.001m, well under the 0.002m (0.01% of 20m) epsilon
		0.0, 0.0,
	)

	print("[CATENARY_TEST] === Case 2b: near-taut, ABOVE epsilon (forces the real bisection solve near its own asymptote) ===")
	_run_case(
		Vector3(0, 0, 0), Vector3(20, 0, 0),
		20.05,  ## slack=0.05m (0.25% of span) -- above the short-circuit threshold, so this exercises _solve_catenary_a itself right next to the a->infinity limit, not just the guard that avoids it
		0.0, 0.0,
	)

	## Case 3 was added AFTER a real bug slipped through -- Cases 1/2a/2b
	## above all happen to have h_offset == 0 (symmetric anchors, or a
	## current-free gravity-only force), which made an x0 sign error
	## invisible (asinh(0) == 0 regardless of the sign in front of it).
	## Reuses the exact scenario that caught it live: current parallel to
	## the span tilts the effective force far enough off vertical to
	## produce a large, genuinely nonzero anchor-height offset in the
	## catenary's own local frame. Any future change to the x0 derivation
	## MUST be re-checked against this case specifically, not just the
	## symmetric ones above.
	print("[CATENARY_TEST] === Case 3: ASYMMETRIC, current parallel to span (nonzero h_offset -- the case that caught the x0 sign bug) ===")
	_run_case(
		Vector3(0, 0, 0), Vector3(18.5, 0, 0),
		28.5,  ## 18.5m direct distance + 10m slack
		4.0, 90.0,
	)

	print("[CATENARY_TEST] RESULT=DONE")
	get_tree().quit()


func _run_case(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, current_strength: float, current_direction_degrees: float) -> void:
	var straight_distance: float = anchor_a.distance_to(anchor_b)
	var effective_force: Vector3 = CatenarySolver.compute_effective_force(GRAVITY_ACCEL, current_strength, current_direction_degrees)
	var points: PackedVector3Array = CatenarySolver.solve(anchor_a, anchor_b, rope_length, effective_force, POINT_COUNT)

	var min_y: float = points[0].y
	var max_y: float = points[0].y
	var chain_length: float = 0.0
	var max_segment_length: float = 0.0
	var min_segment_length: float = INF
	for i in range(points.size()):
		min_y = minf(min_y, points[i].y)
		max_y = maxf(max_y, points[i].y)
		if i > 0:
			var seg_len: float = points[i].distance_to(points[i - 1])
			chain_length += seg_len
			max_segment_length = maxf(max_segment_length, seg_len)
			min_segment_length = minf(min_segment_length, seg_len)

	print("[CATENARY_TEST] anchor_a=%s anchor_b=%s straight_distance=%.3f rope_length=%.3f slack=%.4f" % [anchor_a, anchor_b, straight_distance, rope_length, rope_length - straight_distance])
	print("[CATENARY_TEST] chain_length=%.4f (target=%.4f, error=%.6f) max_sag_depth=%.4f min_segment_length=%.4f max_segment_length=%.4f segment_length_spread=%.4f" % [
		chain_length, rope_length, absf(chain_length - rope_length),
		max_y - min_y, min_segment_length, max_segment_length, max_segment_length - min_segment_length,
	])
	for i in range(points.size()):
		var seg_len: float = points[i].distance_to(points[i - 1]) if i > 0 else 0.0
		print("  p[%d] = %s  seg_len=%.4f" % [i, points[i], seg_len])
	print("")
