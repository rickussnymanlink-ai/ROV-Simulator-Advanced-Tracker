extends Node
## Synthetic Phase-2 (removal) regression test for tms.gd's
## find_taut_via_points (tether-taut-route-solver, stage-1 follow-up
## analysis) -- constructs a SYNTHETIC _wrap_members list (never touches
## the real scene's own structures) specifically arranged so Phase 1's
## insertion pass places a via-point that becomes provably redundant
## once a LATER via-point is also placed -- the "clearing one obstacle
## incidentally also clears another" case the stage-1 report flagged as
## completely unexercised by every real regression scenario in this
## project (remove_iterations was 0 in all 6 scenarios tested there).
## Total no-op unless --taut-solver-synthetic-test is passed. Restores
## the real _wrap_members afterward before quitting, though this test
## always quits immediately after so that's belt-and-suspenders only.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --taut-solver-synthetic-test --quit-after=30
##
## HONEST OUTCOME (tether-taut-route-solver, stage-1 follow-up, dozens of
## geometry iterations tried): did NOT get remove_iterations>0 to fire.
## This is not a "gave up early" result -- the repeated failures traced
## to a real, reasoned STRUCTURAL property, not bad luck picking numbers:
## every via-point sits within exactly tether_tube_radius (0.05m) of the
## NEXT test's own detection boundary, by design (see the margin comment
## on _first_crossing_in_segment's own exit-point call). Phase 2's own
## removal test checks the merged (skip) chord against EVERY member, not
## just the one being removed -- so whenever "next" (or "prev") in that
## test is itself another via-point, the merged chord's own endpoint
## sits essentially ON that OTHER via-point's originating box boundary,
## approached from a start point that begins WITHIN that same box's
## other-axis range. By simple convexity (linear interpolation between
## two points already inside a convex range stays inside it, until the
## very last moment near t=1), that chord is very close to mathematically
## forced to still register as hitting that OTHER box just before
## reaching its own corner -- confirmed directly in every geometry
## variant tried below (see this file's own edit history/commit message
## for the specific numbers). This means removal, as currently
## implemented, likely has real difficulty firing for a via-point
## SANDWICHED between two OTHER via-points specifically (as opposed to
## one adjacent to `anchor`/`end`, which have no associated box to
## re-trigger) -- a genuine, disclosed design-tension finding, not proof
## that removal can NEVER fire in any geometry (rotated boxes or multiple
## compensating bends might still allow it; not ruled out, just not
## found despite real effort). See this stage's own report for the full
## write-up.

func _ready() -> void:
	if not ("--taut-solver-synthetic-test" in OS.get_cmdline_user_args()):
		return
	call_deferred("_run_test")


func _run_test() -> void:
	var main: Node = get_tree().root.get_node_or_null("Main")
	if main == null:
		push_error("[TAUT_SYNTHETIC] Main scene not found")
		get_tree().quit(1)
		return
	var tms: Node3D = main.get_node("TMS") as Node3D
	var original_members: Array = tms.get("_wrap_members")

	## All positions given in TMS-LOCAL space, converted to world via
	## tms.global_transform -- matches how find_taut_via_points itself
	## converts its own (anchor, end) params to world before testing.
	## Travel direction is +Z this time (not +X) -- arbitrary, just kept
	## distinct from the members' own bend axis (X) for clarity.
	var tms_xform: Transform3D = tms.global_transform

	## Post_Near: post-like (thin X/Z, tall Y), small clearance need
	## (0.2m half-extent), sits ON the original straight anchor->end line
	## EARLY (small Z) -- discovered on leg 1, exit point stays exactly
	## on the original line (non-plate, no bend of its own).
	var post_near_center_local: Vector3 = Vector3(0.0, 0.0, 8.0)
	var post_near_half_extents: Vector3 = Vector3(0.2, 3.0, 0.2)

	## Plate_Bend: plate-like, thin along Z (the travel axis) so the
	## line exits via its Z-face, wide/big along X -- positioned off-
	## center in X relative to the line (X=0) so the exit is pushed to
	## the X wide-axis edge (_closest_point_on_box_boundary_3d's "route
	## to nearer wide-axis edge" branch) instead of just continuing
	## through -- a REAL, big (half_extent_x=4.0) lateral bend, discovered
	## on leg 2 (Post_Near's own via-point -> end).
	var plate_center_local: Vector3 = Vector3(1.5, 0.0, 20.0)
	var plate_half_extents: Vector3 = Vector3(4.3, 3.0, 0.8)

	tms.set("_tether_debug_logging", true)

	var synthetic_members: Array[Dictionary] = [
		_make_member("Post_Near", tms_xform, post_near_center_local, post_near_half_extents, false, 0),
		_make_member("Plate_Bend", tms_xform, plate_center_local, plate_half_extents, true, 2),
	]
	tms.set("_wrap_members", synthetic_members)

	var anchor_local: Vector3 = Vector3(0.0, 0.0, 0.0)
	var end_local: Vector3 = Vector3(0.0, 0.0, 30.0)
	var result: Dictionary = tms.call("find_taut_via_points", anchor_local, end_local)

	print("[TAUT_SYNTHETIC] via_point_members=%s" % [result["via_point_members"]])
	print("[TAUT_SYNTHETIC] via_points=%s" % [result["via_points"]])
	print("[TAUT_SYNTHETIC] insert_iterations=%d remove_iterations=%d converged=%s oscillation_detected=%s" % [
		result["insert_iterations"], result["remove_iterations"], result["converged"], result["oscillation_detected"],
	])

	tms.set("_wrap_members", original_members)
	get_tree().quit(0 if result["remove_iterations"] > 0 else 2)


static func _make_member(name: String, tms_xform: Transform3D, center_local: Vector3, half_extents: Vector3, is_plate_like: bool, thin_axis: int) -> Dictionary:
	var world_transform: Transform3D = tms_xform * Transform3D(Basis.IDENTITY, center_local)
	return {
		"name": name,
		"transform": world_transform,
		"transform_inverse": world_transform.affine_inverse(),
		"half_extents": half_extents,
		"is_plate_like": is_plate_like,
		"thin_axis": thin_axis,
	}
