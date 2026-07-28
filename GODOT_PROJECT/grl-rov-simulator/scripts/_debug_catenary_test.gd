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

	if "--catenary-box-test" in OS.get_cmdline_user_args():
		_run_box_tests()
	get_tree().quit()


## leg_crosses_box_exact validation (tether-taut-route-solver, exact-
## intersection task) -- --catenary-box-test, separate flag from the
## Case 1-3 baseline above so this doesn't disturb that existing,
## already-diffed regression output. Cross-validates the new exact
## primitive against a BRUTE-FORCE, very-high-resolution sampled
## reference (2000 points -- far finer than CROSSING_DETECTION_SAMPLE_
## COUNT_MAX's own 48, close enough to ground truth for this check's own
## purposes) rather than hand-derived catenary numbers, since that's a
## more reliable way to catch a real implementation bug than trusting
## hand arithmetic on a cosh curve.
func _run_box_tests() -> void:
	print("")
	print("[CATENARY_BOX_TEST] === Case A: box directly in the sag, unambiguous penetration ===")
	## Same anchors/current-free rope as Case 1 above (20m span, 30m
	## rope -- real, sizable sag). Box centered on the curve's own
	## midpoint (x=10, symmetric anchors -> deepest sag directly below
	## the midpoint), half-extents big enough that brute force is
	## unambiguously deep inside it.
	_run_box_case(Vector3(0, 0, 0), Vector3(20, 0, 0), 30.0, 0.0, 0.0,
		Transform3D(Basis.IDENTITY, Vector3(10, -8, 0)), Vector3(2, 2, 2))

	print("[CATENARY_BOX_TEST] === Case B: box far from the curve, unambiguous clear ===")
	_run_box_case(Vector3(0, 0, 0), Vector3(20, 0, 0), 30.0, 0.0, 0.0,
		Transform3D(Basis.IDENTITY, Vector3(10, 50, 0)), Vector3(2, 2, 2))

	print("[CATENARY_BOX_TEST] === Case C: box straddling the curve's own boundary (close call) ===")
	## Same curve as A/B; half-extents shrunk and positioned so the box's
	## own edge sits close to the curve's actual sag depth -- exercises
	## the bisection root-finding itself, not just an obviously-inside or
	## obviously-outside case.
	_run_box_case(Vector3(0, 0, 0), Vector3(20, 0, 0), 30.0, 0.0, 0.0,
		Transform3D(Basis.IDENTITY, Vector3(10, -8.6, 0)), Vector3(1.5, 0.3, 1.5))

	print("[CATENARY_BOX_TEST] === Case D: asymmetric (nonzero h_offset), same current-parallel-to-span setup as Case 3 ===")
	_run_box_case(Vector3(0, 0, 0), Vector3(18.5, 0, 0), 28.5, 4.0, 90.0,
		Transform3D(Basis.IDENTITY, Vector3(17, -6, 0)), Vector3(1.5, 1.5, 1.5))

	print("[CATENARY_BOX_TEST] === Case E: same curve as A, box given a NON-IDENTITY rotation (validates the basis-only vector transform path, not just axis-aligned boxes) ===")
	var rotated_box_transform: Transform3D = Transform3D(Basis(Vector3(0, 1, 0), deg_to_rad(35.0)), Vector3(10, -8, 0))
	_run_box_case(Vector3(0, 0, 0), Vector3(20, 0, 0), 30.0, 0.0, 0.0,
		rotated_box_transform, Vector3(2, 2, 2))

	print("[CATENARY_BOX_TEST] RESULT=DONE")


func _run_box_case(anchor_a: Vector3, anchor_b: Vector3, rope_length: float, current_strength: float, current_direction_degrees: float, box_transform: Transform3D, box_half_extents: Vector3) -> void:
	var effective_force: Vector3 = CatenarySolver.compute_effective_force(GRAVITY_ACCEL, current_strength, current_direction_degrees)
	var box_transform_inverse: Transform3D = box_transform.affine_inverse()

	var exact_result: Dictionary = CatenarySolver.leg_crosses_box_exact(anchor_a, anchor_b, rope_length, effective_force, box_transform_inverse, box_half_extents)

	## Brute-force reference: 2000-point dense sample, per-point signed
	## box clearance (same formula tms.gd's own _point_to_box_clearance
	## uses -- reimplemented locally rather than imported, matching this
	## file's own "zero dependency on tms.gd" isolation rule stated at
	## the top of this file), take the min.
	const BRUTE_FORCE_POINTS: int = 2000
	var brute_points: PackedVector3Array = CatenarySolver.solve(anchor_a, anchor_b, rope_length, effective_force, BRUTE_FORCE_POINTS)
	var min_clearance: float = INF
	var min_clearance_x_index: int = -1
	for i in range(brute_points.size()):
		var local_p: Vector3 = box_transform_inverse * brute_points[i]
		var abs_p: Vector3 = Vector3(absf(local_p.x), absf(local_p.y), absf(local_p.z))
		var per_axis: Vector3 = box_half_extents - abs_p
		var clearance: float
		if per_axis.x > 0.0 and per_axis.y > 0.0 and per_axis.z > 0.0:
			clearance = -minf(per_axis.x, minf(per_axis.y, per_axis.z))
		else:
			var excess: Vector3 = Vector3(maxf(abs_p.x - box_half_extents.x, 0.0), maxf(abs_p.y - box_half_extents.y, 0.0), maxf(abs_p.z - box_half_extents.z, 0.0))
			clearance = excess.length()
		if clearance < min_clearance:
			min_clearance = clearance
			min_clearance_x_index = i

	var brute_force_crosses: bool = min_clearance < 0.0
	var agree: bool = exact_result["crosses"] == brute_force_crosses
	print("[CATENARY_BOX_TEST] exact_crosses=%s brute_force_crosses=%s (brute_force_min_clearance=%.5f at sample %d/%d) AGREE=%s%s" % [
		exact_result["crosses"], brute_force_crosses, min_clearance, min_clearance_x_index, BRUTE_FORCE_POINTS, agree,
		"" if agree else "  <<< MISMATCH",
	])
	if exact_result["crosses"]:
		var entry_local: Vector3 = box_transform_inverse * (exact_result["entry_point"] as Vector3)
		print("[CATENARY_BOX_TEST] exact entry_point=%s (box-local=%s)" % [exact_result["entry_point"], entry_local])
	print("")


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
