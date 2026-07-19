extends Node
## Headless-only diagnostic: exercises tms.gd's generalized segment-vs-OBB
## wrap-point math (_segment_intersects_box/_compute_wrap_point_3d/
## _closest_point_on_box_boundary_3d) in complete isolation from the live
## rope simulation and from the scene -- no _rope_points, no TMS node
## instance, no structure geometry at all. Exists specifically because
## the CURRENT scene has zero rotated/diagonal/horizontal members (every
## real structure today only has axis-aligned, vertically-scaled posts --
## confirmed while auditing this branch's own task-1 investigation), so
## there is nothing in scenes/main.tscn that can exercise the diagonal/
## horizontal/raked code paths this generalization was built for. Same
## isolated-unit-test role _debug_catenary_test.gd already plays for
## CatenarySolver -- synthetic, hand-constructed geometry with an
## analytically-known correct answer, not scene content.
## Total no-op unless --obb-test is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --obb-test --quit

## _segment_intersects_box/_compute_wrap_point_3d/_closest_point_on_box_boundary_3d
## are `static func`s on tms.gd specifically so they can be called this
## way -- see their own comments for why. Explicit preload for the same
## reason _debug_catenary_test.gd preloads CatenarySolver rather than
## relying on class_name global registration (a fresh headless run
## doesn't reliably populate that cache).
const TmsScript = preload("res://scripts/tms.gd")

const MARGIN: float = 0.05  ## stand-in for tether_tube_radius, matches its live default
var _pass_count: int = 0
var _fail_count: int = 0


func _ready() -> void:
	if not ("--obb-test" in OS.get_cmdline_user_args()):
		return

	print("[OBB_TEST] === Case 1: horizontal brace (long along world X, no rotation) -- vertical approach ===")
	## A horizontal beam: half-extents (2, 0.15, 0.15) i.e. 4m long along
	## its own local X, thin in Y/Z, sitting flat (no rotation) at world
	## origin. A segment dropping straight down through its middle from
	## above should hit it and wrap on its own TOP face (+Y), not get
	## mishandled the way the old 2D-XZ-only version would have (that
	## version had no way to represent "the flat side is Y, not the
	## member's own long axis" at all for a beam like this).
	_run_case(
		"horizontal brace, vertical drop through center",
		Transform3D.IDENTITY, Vector3(2, 0.15, 0.15),
		Vector3(0, 5, 0), Vector3(0, -5, 0),
		true, Vector3(0, 0.15 + MARGIN, 0),
	)

	print("[OBB_TEST] === Case 2: diagonal brace (45deg around Y) -- straight-through approach ===")
	## A brace rotated 45 degrees around the vertical axis, elongated
	## along its own local X (half-extents 3, 0.15, 0.15) -- simulates a
	## diagonal cross-brace. Approach it with a segment that, in WORLD
	## space, runs straight through where its center sits.
	var diagonal_transform := Transform3D(Basis(Vector3.UP, deg_to_rad(45.0)), Vector3(10, 0, 0))
	_run_case(
		"diagonal brace, straight-through approach",
		diagonal_transform, Vector3(3, 0.15, 0.15),
		Vector3(10, 0, -5), Vector3(10, 0, 5),
		true, null,  ## null = don't check an exact expected point, just confirm a valid on-surface hit (see _run_case)
	)

	print("[OBB_TEST] === Case 3: raked/angled leg (20deg tilt around world X) -- approach near its base ===")
	## A "leg" tilted 20 degrees off vertical (rotated around world X),
	## half-extents (0.15, 2, 0.15) i.e. tall along its own local Y --
	## simulates an outward-raked jacket leg (see task-1's own
	## investigation, which confirmed no CURRENT structure actually has
	## this, but Snyman's own requirement anticipates it for the real
	## model import).
	var raked_transform := Transform3D(Basis(Vector3.RIGHT, deg_to_rad(20.0)), Vector3(0, 0, 20))
	_run_case(
		"raked leg, approach near its base",
		raked_transform, Vector3(0.15, 2, 0.15),
		Vector3(-5, 0.3, 20), Vector3(5, 0.3, 20),
		true, null,
	)

	print("[OBB_TEST] === Case 4: end-on approach to a long thin diagonal member (ambiguous-nearest-face risk case) ===")
	## Approaching a long thin box nearly along its OWN long axis --
	## this is the specific new risk flagged in this branch's own risk
	## assessment (a box viewed end-on could have two nearly-equal
	## margins, making the nearest-face tie-break sensitive to tiny
	## angle changes). Not asserting a single "correct" answer here
	## (there may legitimately be two similarly-valid nearest faces) --
	## instead confirming the result stays ON the box surface and
	## doesn't blow up/produce NaN or a wildly-off-surface point, which
	## is the actual failure mode that would matter.
	var thin_diagonal := Transform3D(Basis(Vector3.UP, deg_to_rad(30.0)), Vector3(0, 0, 40))
	_run_case(
		"end-on approach to long thin diagonal member",
		thin_diagonal, Vector3(4, 0.1, 0.1),
		Vector3(-3.9, 0.05, 40), Vector3(3.9, 0.05, 40),
		true, null,
	)

	print("[OBB_TEST] === Case 5: negative control -- segment that clearly misses ===")
	## X=10 is well outside this box's own X half-extent (2) -- a
	## vertical drop at that X can never cross its footprint, unlike
	## the original version of this case (X=0,Z=0, fixed after it
	## caught itself: that path actually ran straight through the
	## box's own center, an error in the test case, not the math it
	## was checking -- worth leaving this note rather than quietly
	## rewriting history, since it's a real example of why this test
	## has value even for the tests themselves).
	_run_case(
		"clear miss, well off to the side",
		Transform3D.IDENTITY, Vector3(2, 0.15, 0.15),
		Vector3(10, 10, 0), Vector3(10, -10, 0),
		false, null,
	)

	print("[OBB_TEST] RESULT=%s (%d passed, %d failed)" % ["PASS" if _fail_count == 0 else "FAIL", _pass_count, _fail_count])
	get_tree().quit()


## world_seg_a/world_seg_b: the test segment, in world space (same as a
## real anchor/end pair would be). box_transform/box_half_extents: the
## synthetic member's own world transform and LOCAL half-extents (i.e.
## un-scaled shape.size * 0.5, matching what _find_via_point's own
## auto-discovery would read off a real CollisionShape3D). expect_hit:
## whether this case should detect an intersection at all.
## expected_via_point_local: if non-null, the wrap point (in the box's
## OWN local space) is checked against this exact value -- used only
## for Case 1, where the correct answer is unambiguous by construction;
## every other case just sanity-checks the result lands on the box's
## own (margined) surface, since a single "correct" answer isn't always
## well-defined for a diagonal/end-on approach.
func _run_case(label: String, box_transform: Transform3D, box_half_extents: Vector3, world_seg_a: Vector3, world_seg_b: Vector3, expect_hit: bool, expected_via_point_local) -> void:
	var box_transform_inverse: Transform3D = box_transform.affine_inverse()
	var seg_a: Vector3 = box_transform_inverse * world_seg_a
	var seg_b: Vector3 = box_transform_inverse * world_seg_b

	var hit: Dictionary = TmsScript._segment_intersects_box(seg_a, seg_b, -box_half_extents, box_half_extents)
	var got_hit: bool = hit["hit"]

	if got_hit != expect_hit:
		_fail_count += 1
		print("[OBB_TEST] %s: FAIL -- expected hit=%s, got hit=%s" % [label, expect_hit, got_hit])
		return

	if not got_hit:
		_pass_count += 1
		print("[OBB_TEST] %s: PASS (correctly detected no intersection)" % label)
		return

	## is_plate_like=false, thin_axis=0 -- this suite tests the generic
	## OBB segment-intersection geometry with synthetic boxes, unrelated
	## to the plate/post shape classification (2026-07-15 edge-routing
	## fix), so it passes the no-op defaults to keep its own existing
	## pass/fail expectations unchanged.
	var via_local: Vector3 = TmsScript._compute_wrap_point_3d(seg_a, seg_b, box_half_extents, hit["t_min"], hit["t_max"], MARGIN, false, 0)
	var via_world: Vector3 = box_transform * via_local

	## Surface check: the wrap point should sit ON the margined box
	## boundary -- i.e. at least one axis's magnitude should equal its
	## margined half-extent (within tolerance), and no axis should
	## exceed it (the point must not end up OUTSIDE the margined box
	## either, which would mean the clamp logic pushed it too far).
	var margined: Vector3 = box_half_extents + Vector3.ONE * MARGIN
	var on_a_face: bool = (
		is_equal_approx(absf(via_local.x), margined.x)
		or is_equal_approx(absf(via_local.y), margined.y)
		or is_equal_approx(absf(via_local.z), margined.z)
	)
	var within_bounds: bool = (
		absf(via_local.x) <= margined.x + 0.001
		and absf(via_local.y) <= margined.y + 0.001
		and absf(via_local.z) <= margined.z + 0.001
	)
	var is_finite: bool = is_finite(via_local.x) and is_finite(via_local.y) and is_finite(via_local.z)

	var case_ok: bool = on_a_face and within_bounds and is_finite
	if expected_via_point_local != null:
		case_ok = case_ok and via_local.is_equal_approx(expected_via_point_local)

	if case_ok:
		_pass_count += 1
		print("[OBB_TEST] %s: PASS -- via_local=%s via_world=%s (on_face=%s within_bounds=%s finite=%s)" % [label, via_local, via_world, on_a_face, within_bounds, is_finite])
	else:
		_fail_count += 1
		print("[OBB_TEST] %s: FAIL -- via_local=%s via_world=%s (on_face=%s within_bounds=%s finite=%s expected=%s)" % [label, via_local, via_world, on_a_face, within_bounds, is_finite, expected_via_point_local])
