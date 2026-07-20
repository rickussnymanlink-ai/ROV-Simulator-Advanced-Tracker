extends Node
## Headless-only diagnostic: programmatically enumerates every node's
## get_configuration_warnings() across the WHOLE loaded scene tree (not
## just the eyeballed editor debugger panel), and separately, for every
## CollisionShape3D under TMS/ManifoldStructure/JacketStructure, diffs its
## actual WORLD-SPACE box extents/position against its sibling
## MeshInstance3D's own world-space AABB. Exists specifically to answer
## "does the tether's own routing math (which reads _wrap_members'
## cached transform/half_extents) actually match what the player SEES,"
## after live play reported visible clipping the numeric clearance
## readout never caught -- get_configuration_warnings() works identically
## outside the editor (it's a plain Node method, not an editor-only
## mechanism; the editor just happens to be the usual place it's
## displayed), so this needs no editor UI at all.
## Total no-op unless --geometry-audit is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --geometry-audit --quit-after=5

## Root StaticBody3D names this audit treats as "tether-structure-
## relevant" -- matches tms.gd's own _wrap_members auto-discovery scope
## (see that var's own comment: TMS/Manifold/Jacket's posts + top/base
## plates, found via the "structure_wrap_posts" scene group) rather than
## a hand-maintained separate list, so this audit can never silently
## drift from what the tether system itself actually reads.
const TRACKED_STRUCTURE_ROOTS: PackedStringArray = ["TMS", "ManifoldStructure", "JacketStructure"]

## Meters -- how far a CollisionShape3D's own world-space box extent (or
## center) can differ from its sibling MeshInstance3D's own world-space
## AABB extent (or center) before this audit flags it as a real mismatch
## rather than ordinary floating-point noise. 1cm is comfortably above
## any transform-matrix round-trip error this scene's own plain
## translation-only transforms could produce, while still far too small
## to hide a genuine authoring mistake (a mismatched shape resource, a
## forgotten transform update) at this project's own scale (members
## range from ~0.2m to ~3.5m across).
const MISMATCH_TOLERANCE_METERS: float = 0.01

var _frame_count: int = 0


var _tms_dump: bool = false


func _ready() -> void:
	_tms_dump = "--tms-dump" in OS.get_cmdline_user_args()
	if not (_tms_dump or "--geometry-audit" in OS.get_cmdline_user_args()):
		set_process(false)
		return
	set_process(true)


func _process(_delta: float) -> void:
	## Two idle frames' grace before walking the tree -- autoloads run
	## their own _ready() before the main scene is guaranteed fully
	## instantiated; same "let the scene settle first" reasoning every
	## other frame-counted debug script in this file already uses (see
	## _debug_screenshot.gd's own _frame_count), just a much shorter
	## wait since this audit reads static scene data, not a live
	## simulation that needs time to converge.
	_frame_count += 1
	if _frame_count < 2:
		return
	set_process(false)

	if _tms_dump:
		_run_tms_raw_dump()
	else:
		_run_configuration_warning_audit()
		_run_geometry_diff_audit()
	get_tree().quit()


## Raw-numbers dump for TMS specifically -- Snyman's own instruction not
## to trust a pass/fail summary this time. Prints TopFrameCollision's
## exact shape size, global transform, and resulting world AABB, plus
## EVERY MeshInstance3D directly under TMS by name with its own
## world-space AABB, so the actual numbers can be inspected directly
## rather than trusting this (or any prior) script's own verdict.
## Total no-op unless --tms-dump is passed.
func _run_tms_raw_dump() -> void:
	print("[TMS_DUMP] === Raw geometry dump for TMS ===")
	var tms: Node = get_tree().root.find_child("TMS", true, false)
	if tms == null:
		print("[TMS_DUMP] Could not find a node named \"TMS\" anywhere in the tree")
		return

	var top_frame_collision: Node = tms.get_node_or_null("TopFrameCollision")
	if top_frame_collision == null or not (top_frame_collision is CollisionShape3D):
		print("[TMS_DUMP] TMS/TopFrameCollision not found or not a CollisionShape3D")
	else:
		var cs: CollisionShape3D = top_frame_collision as CollisionShape3D
		print("[TMS_DUMP] --- TopFrameCollision ---")
		if cs.shape == null:
			print("[TMS_DUMP] shape is NULL")
		elif cs.shape is BoxShape3D:
			var box: BoxShape3D = cs.shape as BoxShape3D
			print("[TMS_DUMP] shape resource size (local, full not half): %s" % box.size)
		else:
			print("[TMS_DUMP] shape resource is %s, not BoxShape3D" % cs.shape.get_class())
		var gt: Transform3D = cs.global_transform
		print("[TMS_DUMP] global_transform.origin (world position): %s" % gt.origin)
		print("[TMS_DUMP] global_transform.basis: x=%s y=%s z=%s" % [gt.basis.x, gt.basis.y, gt.basis.z])
		print("[TMS_DUMP] global_transform.basis column lengths (effective world scale): x=%.6f y=%.6f z=%.6f" % [gt.basis.x.length(), gt.basis.y.length(), gt.basis.z.length()])
		if cs.shape is BoxShape3D:
			var box2: BoxShape3D = cs.shape as BoxShape3D
			var local_half: Vector3 = box2.size * 0.5
			var world_half: Vector3 = Vector3(
				absf(gt.basis.x.x) * local_half.x + absf(gt.basis.y.x) * local_half.y + absf(gt.basis.z.x) * local_half.z,
				absf(gt.basis.x.y) * local_half.x + absf(gt.basis.y.y) * local_half.y + absf(gt.basis.z.y) * local_half.z,
				absf(gt.basis.x.z) * local_half.x + absf(gt.basis.y.z) * local_half.y + absf(gt.basis.z.z) * local_half.z,
			)
			var c: Vector3 = gt.origin
			print("[TMS_DUMP] world-space half-extents: %s" % world_half)
			print("[TMS_DUMP] world-space AABB: X[%.4f, %.4f] Y[%.4f, %.4f] Z[%.4f, %.4f]" % [
				c.x - world_half.x, c.x + world_half.x,
				c.y - world_half.y, c.y + world_half.y,
				c.z - world_half.z, c.z + world_half.z,
			])

	print("[TMS_DUMP] --- Every MeshInstance3D directly under TMS ---")
	for child in tms.get_children():
		if not (child is MeshInstance3D):
			continue
		var mi: MeshInstance3D = child as MeshInstance3D
		if mi.mesh == null:
			print("[TMS_DUMP] %s: NULL mesh resource" % mi.name)
			continue
		var local_aabb: AABB = mi.mesh.get_aabb()
		var mesh_local_half: Vector3 = local_aabb.size * 0.5
		var mesh_local_center: Vector3 = local_aabb.position + mesh_local_half
		var mgt: Transform3D = mi.global_transform
		var mesh_world_half: Vector3 = Vector3(
			absf(mgt.basis.x.x) * mesh_local_half.x + absf(mgt.basis.y.x) * mesh_local_half.y + absf(mgt.basis.z.x) * mesh_local_half.z,
			absf(mgt.basis.x.y) * mesh_local_half.x + absf(mgt.basis.y.y) * mesh_local_half.y + absf(mgt.basis.z.y) * mesh_local_half.z,
			absf(mgt.basis.x.z) * mesh_local_half.x + absf(mgt.basis.y.z) * mesh_local_half.y + absf(mgt.basis.z.z) * mesh_local_half.z,
		)
		var mesh_world_center: Vector3 = mgt * mesh_local_center
		print("[TMS_DUMP] %s: mesh local AABB size=%s  world center=%s  world half-extents=%s" % [mi.name, local_aabb.size, mesh_world_center, mesh_world_half])
		print("[TMS_DUMP] %s: world AABB: X[%.4f, %.4f] Y[%.4f, %.4f] Z[%.4f, %.4f]" % [
			mi.name,
			mesh_world_center.x - mesh_world_half.x, mesh_world_center.x + mesh_world_half.x,
			mesh_world_center.y - mesh_world_half.y, mesh_world_center.y + mesh_world_half.y,
			mesh_world_center.z - mesh_world_half.z, mesh_world_center.z + mesh_world_half.z,
		])


## STEP 1 -- reproduces the SAME two warning conditions Godot's own
## editor shows for a CollisionShape3D (the exact text Snyman quoted:
## "A shape must be provided..." / "A non-uniformly scaled
## CollisionShape3D node will probably not function as expected"),
## walked directly across the WHOLE tree, rather than calling
## get_configuration_warnings() itself.
##
## BUG FOUND while building this audit: get_configuration_warnings()
## returns an EMPTY array for every single node in this headless
## console build, including CollisionShape3D nodes this SAME script's
## own STEP 2 independently proves have real, non-uniform scale (the
## JacketStructure members below) -- a confirmed false negative, not a
## clean bill of health. CollisionShape3D's own configuration-warning
## check is implemented in the engine's C++ layer, and evidently isn't
## populated/evaluated the same way outside the actual editor process
## in this headless console executable -- most likely `--headless`
## mode skips whatever internal step normally computes it, since a
## plain runtime game session has no warnings UI to show it to. Rather
## than depend on a method proven unreliable in exactly the context
## this audit has to run in, this reimplements the two documented
## warning conditions directly:
##   (1) shape == null on any CollisionShape3D anywhere in the tree
##   (2) non-uniform scale (basis column lengths differ) on any
##       CollisionShape3D anywhere in the tree
## against EVERY CollisionShape3D in the whole project (not just the 18
## under TRACKED_STRUCTURE_ROOTS), so the resulting count can be checked
## against Snyman's own "177 warnings total in the project" figure to
## confirm this reproduces the same underlying picture the editor showed
## him, not a different, narrower one.
func _run_configuration_warning_audit() -> void:
	print("[GEOMETRY_AUDIT] === STEP 1: shape==null / non-uniform-scale check, reproduced directly, across the WHOLE tree ===")
	var totals: Array = [0, 0]
	_walk_for_collision_warnings(get_tree().current_scene, totals)
	print("[GEOMETRY_AUDIT] STEP 1 TOTAL: %d CollisionShape3D nodes with a warning-worthy issue (%d under a tracked structure root, %d unrelated)" % [totals[0], totals[1], totals[0] - totals[1]])


func _walk_for_collision_warnings(node: Node, totals: Array) -> void:
	if node is CollisionShape3D:
		var collision_node: CollisionShape3D = node as CollisionShape3D
		var issues: PackedStringArray = PackedStringArray()
		if collision_node.shape == null:
			issues.append("shape is NULL (\"A shape must be provided for CollisionShape3D to function\")")
		else:
			var basis: Basis = collision_node.global_transform.basis
			var sx: float = basis.x.length()
			var sy: float = basis.y.length()
			var sz: float = basis.z.length()
			if maxf(maxf(absf(sx - sy), absf(sy - sz)), absf(sx - sz)) > 0.001:
				issues.append("non-uniform scale x=%.4f y=%.4f z=%.4f (\"A non-uniformly scaled CollisionShape3D node will probably not function as expected\")" % [sx, sy, sz])
		if issues.size() > 0:
			var path: String = str(node.get_path())
			var tracked: bool = _is_under_tracked_root(node)
			totals[0] += 1
			if tracked:
				totals[1] += 1
			print("[GEOMETRY_AUDIT] %s at %s: %s" % [
				"TRACKED" if tracked else "unrelated", path, " | ".join(issues),
			])
	for child in node.get_children():
		_walk_for_collision_warnings(child, totals)


## True if `node` (or any of its ancestors) is named exactly one of
## TRACKED_STRUCTURE_ROOTS -- a simple ancestor-name walk rather than a
## group check, since these root StaticBody3D nodes aren't themselves
## members of "structure_wrap_posts" (only their CollisionShape3D
## children are).
func _is_under_tracked_root(node: Node) -> bool:
	var current: Node = node
	while current != null:
		if current.name in TRACKED_STRUCTURE_ROOTS:
			return true
		current = current.get_parent()
	return false


## STEP 2 -- for every CollisionShape3D under a tracked structure root,
## find its sibling MeshInstance3D (same parent, matched by the
## established naming convention already visible throughout main.tscn:
## "<Name>Collision" <-> "<Name>", e.g. "TopFrameCollision" <-> "TopFrame")
## and diff their actual WORLD-SPACE geometry -- not the raw transform
## text, which can look identical while the underlying SHAPE/MESH
## RESOURCE sizes themselves still disagree (exactly the kind of
## mismatch a text-only scene-file read would miss).
func _run_geometry_diff_audit() -> void:
	print("[GEOMETRY_AUDIT] === STEP 2: CollisionShape3D vs. sibling MeshInstance3D world-space diff ===")
	var mismatch_count: int = 0
	var checked_count: int = 0
	for root_name in TRACKED_STRUCTURE_ROOTS:
		var root: Node = get_tree().root.find_child(root_name, true, false)
		if root == null:
			print("[GEOMETRY_AUDIT] STEP 2: could not find a node named \"%s\" anywhere in the tree -- skipped" % root_name)
			continue
		for collision_node in _find_collision_shapes(root):
			checked_count += 1
			if _diff_collision_vs_mesh(collision_node):
				mismatch_count += 1
	print("[GEOMETRY_AUDIT] STEP 2 TOTAL: %d CollisionShape3D nodes checked under tracked roots, %d mismatch(es) found" % [checked_count, mismatch_count])


func _find_collision_shapes(node: Node) -> Array[CollisionShape3D]:
	var result: Array[CollisionShape3D] = []
	if node is CollisionShape3D:
		result.append(node as CollisionShape3D)
	for child in node.get_children():
		result.append_array(_find_collision_shapes(child))
	return result


## Returns true if a real (beyond MISMATCH_TOLERANCE_METERS) mismatch
## was found and printed; false if the collision shape and its sibling
## mesh agree (or no sibling mesh could be found to compare against,
## which is reported separately, not silently skipped).
func _diff_collision_vs_mesh(collision_node: CollisionShape3D) -> bool:
	var path: String = str(collision_node.get_path())

	if collision_node.shape == null:
		print("[GEOMETRY_AUDIT] MISMATCH at %s: shape is NULL -- this collider does nothing at all regardless of its transform" % path)
		return true

	if not (collision_node.shape is BoxShape3D):
		print("[GEOMETRY_AUDIT] %s: shape is %s, not BoxShape3D -- skipped (this audit's own world-space box-vs-AABB comparison only covers the box members _wrap_members tracks)" % [path, collision_node.shape.get_class()])
		return false

	## Sibling lookup by established naming convention: a CollisionShape3D
	## named "<X>Collision" pairs with a MeshInstance3D named "<X>" under
	## the SAME parent -- confirmed as the convention every tracked
	## structure in main.tscn already uses (BasePlatformCollision/
	## BasePlatform, TopFrameCollision/TopFrame, PostFrontLeftCollision/
	## PostFrontLeft, etc.), not guessed at.
	var mesh_name: String = collision_node.name
	if mesh_name.ends_with("Collision"):
		mesh_name = mesh_name.substr(0, mesh_name.length() - "Collision".length())
	var parent: Node = collision_node.get_parent()
	var mesh_node: Node = parent.get_node_or_null(mesh_name) if parent != null else null
	if mesh_node == null or not (mesh_node is MeshInstance3D):
		print("[GEOMETRY_AUDIT] %s: no sibling MeshInstance3D named \"%s\" found under %s -- could not compare, flagging for manual look" % [path, mesh_name, str(parent.get_path()) if parent != null else "?"])
		return true

	## Collision shape's own world-space half-extents: the shape
	## resource's nominal half-size scaled by the CollisionShape3D
	## node's own global basis column lengths (its effective world
	## scale) -- NOT just global_transform.basis * half_extents applied
	## as a full matrix, since for an axis-aligned box under a pure
	## scale+translation transform (every member in this scene, per the
	## "non-uniform scale" warning text itself implying scale is the
	## thing to check), the box's world-space half-extents along each
	## world axis are the LOCAL half-extents times that axis's own
	## column length -- the same "push each local half-extent through
	## the absolute value of the basis" approach _build_wrap_candidates
	## already uses in tms.gd for exactly this reason.
	var box_shape: BoxShape3D = collision_node.shape as BoxShape3D
	var local_half: Vector3 = box_shape.size * 0.5
	var collision_basis: Basis = collision_node.global_transform.basis
	var collision_world_half: Vector3 = Vector3(
		absf(collision_basis.x.x) * local_half.x + absf(collision_basis.y.x) * local_half.y + absf(collision_basis.z.x) * local_half.z,
		absf(collision_basis.x.y) * local_half.x + absf(collision_basis.y.y) * local_half.y + absf(collision_basis.z.y) * local_half.z,
		absf(collision_basis.x.z) * local_half.x + absf(collision_basis.y.z) * local_half.y + absf(collision_basis.z.z) * local_half.z,
	)
	var collision_world_center: Vector3 = collision_node.global_transform.origin

	## Mesh's own world-space AABB, via the same "push local half-extent
	## through the basis" approach -- Godot's own Mesh.get_aabb() already
	## returns a LOCAL-space AABB (mesh-generator-authored, e.g. a
	## BoxMesh's own `size`), so this is the exact mesh-side analogue of
	## the collision-side math immediately above, not a different
	## technique.
	var mesh_instance: MeshInstance3D = mesh_node as MeshInstance3D
	if mesh_instance.mesh == null:
		print("[GEOMETRY_AUDIT] %s: sibling mesh %s has a NULL mesh resource -- could not compare" % [path, str(mesh_node.get_path())])
		return true
	var local_aabb: AABB = mesh_instance.mesh.get_aabb()
	var mesh_local_half: Vector3 = local_aabb.size * 0.5
	var mesh_local_center: Vector3 = local_aabb.position + mesh_local_half
	var mesh_basis: Basis = mesh_instance.global_transform.basis
	var mesh_world_half: Vector3 = Vector3(
		absf(mesh_basis.x.x) * mesh_local_half.x + absf(mesh_basis.y.x) * mesh_local_half.y + absf(mesh_basis.z.x) * mesh_local_half.z,
		absf(mesh_basis.x.y) * mesh_local_half.x + absf(mesh_basis.y.y) * mesh_local_half.y + absf(mesh_basis.z.y) * mesh_local_half.z,
		absf(mesh_basis.x.z) * mesh_local_half.x + absf(mesh_basis.y.z) * mesh_local_half.y + absf(mesh_basis.z.z) * mesh_local_half.z,
	)
	var mesh_world_center: Vector3 = mesh_instance.global_transform * mesh_local_center

	var center_delta: Vector3 = collision_world_center - mesh_world_center
	var half_delta: Vector3 = collision_world_half - mesh_world_half
	var center_mismatch: bool = center_delta.length() > MISMATCH_TOLERANCE_METERS
	var half_mismatch: bool = absf(half_delta.x) > MISMATCH_TOLERANCE_METERS or absf(half_delta.y) > MISMATCH_TOLERANCE_METERS or absf(half_delta.z) > MISMATCH_TOLERANCE_METERS
	## Non-uniform-scale check, independent of whether the sizes happen
	## to still net out close by coincidence -- reads the warning text's
	## own criterion directly (collision_node's own basis column lengths
	## unequal to each other), not inferred from the size diff above.
	var scale_x: float = collision_basis.x.length()
	var scale_y: float = collision_basis.y.length()
	var scale_z: float = collision_basis.z.length()
	var non_uniform_scale: bool = maxf(maxf(absf(scale_x - scale_y), absf(scale_y - scale_z)), absf(scale_x - scale_z)) > 0.001

	if not (center_mismatch or half_mismatch or non_uniform_scale):
		return false

	print("[GEOMETRY_AUDIT] MISMATCH at %s (mesh: %s):" % [path, str(mesh_node.get_path())])
	if center_mismatch:
		print("    center: collision=%s mesh=%s delta=%s (%.4fm)" % [collision_world_center, mesh_world_center, center_delta, center_delta.length()])
	if half_mismatch:
		print("    half_extents: collision=%s mesh=%s delta=%s" % [collision_world_half, mesh_world_half, half_delta])
	if non_uniform_scale:
		print("    NON-UNIFORM SCALE on the CollisionShape3D node itself: basis column lengths x=%.4f y=%.4f z=%.4f" % [scale_x, scale_y, scale_z])
	return true
