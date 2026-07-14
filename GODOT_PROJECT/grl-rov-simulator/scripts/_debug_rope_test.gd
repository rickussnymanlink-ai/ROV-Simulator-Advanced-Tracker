extends Node
## Headless-only diagnostic: verifies the tether's Verlet rope
## simulation (tms.gd's _simulate_rope) sags/billows/stays stable,
## independent of the tether-length/docking behavior
## _debug_tether_test.gd exercises. Freezes the ROV at a fixed offset
## from the TMS (RigidBody3D.freeze holds it there with zero physics
## interference of its own) so the only thing moving is the rope, then
## periodically reads tms.gd's own rope-point state to report max
## vertical sag, lateral deviation in the current's push direction,
## chain length vs. target, and frame-to-frame point movement (the
## jitter signal). Total no-op unless --rope-test is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --rope-test --rope-test-offset=25,-2,0 --rope-test-slack=10 --rope-test-current=3,90 --rope-test-duration=10

const DEFAULT_OFFSET: Vector3 = Vector3(25.0, -2.0, 0.0)
const DEFAULT_DURATION_SECONDS: float = 10.0
const DEFAULT_LOG_INTERVAL_SECONDS: float = 1.0
## Matches rov_controller.gd's TETHER_PAY_RATE_METERS_PER_SEC -- the
## --rope-test-continuous-payout mode grows tether_length_meters at
## this same real rate instead of setting a fixed target once, so it
## reproduces the actual "paying out at a standstill" scenario a pilot
## sees rather than a single step change.
const REAL_PAY_RATE_METERS_PER_SEC: float = 5.0

var _active: bool = false
var _offset: Vector3 = DEFAULT_OFFSET
var _slack: float = 0.0
var _current_strength: float = 0.0
var _current_direction_degrees: float = 0.0
var _duration: float = DEFAULT_DURATION_SECONDS
var _dump_points: bool = false
## When > 0, flips current_direction_degrees by 180 every this many
## seconds -- proves an abrupt current reversal (a squall/wake change
## in the fiction, or just a pilot spinning current_direction_degrees
## in the editor for testing) can't destabilize the rope: acceleration
## magnitude stays bounded either way, delta is already clamped
## (ROPE_MAX_DELTA), and velocity is damped every step, so a flip
## should read as the billow direction swapping over a couple frames,
## not a spike/explosion in point movement.
var _current_flip_interval: float = 0.0
var _next_flip: float = 0.0
var _max_jitter_seen: float = 0.0
var _log_interval: float = DEFAULT_LOG_INTERVAL_SECONDS
## --rope-test-continuous-payout: starts at zero slack and grows
## tether_length_meters at REAL_PAY_RATE_METERS_PER_SEC every frame
## (mirroring rov_controller.gd's own pay-out branch) instead of
## jumping to a fixed target once -- see _run_continuous_payout.
var _continuous_payout: bool = false
## First timestamp at which max_vertical_sag crosses
## VISIBLE_SAG_THRESHOLD_METERS -- the quantitative "time to visually
## converge" figure this whole tuning pass is measured against.
## Negative until that happens.
var _time_to_visible_sag: float = -1.0
const VISIBLE_SAG_THRESHOLD_METERS: float = 0.5

## --rope-test-sag-fraction=X: overrides tms.gd's rope_sag_fraction_of_span
## (the same live value the Speed Controls panel's SAG AMOUNT slider now
## drives -- see speed_control_panel.gd) for this test run, so a sweep
## across values can be verified headlessly instead of only by eye in a
## live session. -1.0 means "leave tms.gd's own default (0.1) alone."
var _sag_fraction_override: float = -1.0
## --rope-test-sag-ramp-to=X (with --rope-test-sag-ramp-seconds=Y,
## default 1.0): ramps rope_sag_fraction_of_span linearly from
## _sag_fraction_override (or tms.gd's own default if that wasn't set)
## up to X over Y seconds, applied every frame -- simulates a pilot
## actually DRAGGING the SAG AMOUNT slider while flying, rather than a
## single step change at test start. Tests whether rapid fraction
## changes alone (via the resulting rapid target_sag/max_smooth_slack
## swings and their ROPE_RESEED_SLACK_DELTA_METERS-triggered reseeds)
## can destabilize the chain, independent of any current change.
## -1.0 means "no ramp, single step value only." (See also
## --rope-test-obstacle below for the tether-structure-collision
## branch's own dedicated scenario.)
var _sag_ramp_to: float = -1.0
var _sag_ramp_seconds: float = 1.0

## --rope-test-obstacle: turnkey scenario for the isolated
## tether-structure-collision branch -- aims the tether in a dead-
## straight line (via a small, nearly-taut _offset/_slack override,
## applied AFTER normal arg parsing so this owns both outright rather
## than depending on flag order) directly through TMS's own
## PostFrontLeft, at 2.5x that post's own local offset from TMS's
## origin (so the post sits exactly on the anchor-to-end line, at
## t=1/2.5=0.4 of the way along it) -- and reports, every log tick,
## whether any rope point currently sits inside that post's own
## collision box (OBSTACLE_POST_LOCAL_CENTER/HALF_EXTENTS below, taken
## directly from PostFrontLeftCollision's own shape/offset in
## scenes/main.tscn). With tether_structure_collision_enabled off,
## this is expected to clip straight through (a negative control); on,
## it should deflect around and never report a penetrating point.
var _obstacle_mode: bool = false
const OBSTACLE_POST_LOCAL_CENTER: Vector3 = Vector3(-1.05, 1.725, -1.05)
const OBSTACLE_POST_LOCAL_HALF_EXTENTS: Vector3 = Vector3(0.1125, 1.5, 0.1125)
var _obstacle_ever_penetrated: bool = false
var _obstacle_min_clearance_seen: float = INF
## --rope-test-obstacle-offset=X,Y,Z: overrides --rope-test-obstacle's
## own hardcoded (post-center * 2.5) target -- lets a test approach the
## SAME post (obstacle-stats tracking is always against
## OBSTACLE_POST_LOCAL_CENTER regardless of this override) from a
## different angle/side, for the multiple-wrap-angle scenario. -1e30
## sentinel (not a real ROV offset at this project's scale) means "use
## the default."
var _obstacle_offset_override: Vector3 = Vector3(-1e30, -1e30, -1e30)

## Scripted position sweep (tether-structure-collision branch): once
## started, the ROV's offset linearly interpolates from _offset (the
## normal start position) to _sweep_to over _sweep_seconds, instead of
## sitting fixed at _offset for the whole run -- lets a single headless
## pass exercise "approach an obstacle," "slide along a post," and
## "clean unwrap" scenarios (all just a straight-line position change
## over time) without needing a general waypoint-list system. If
## _sweep_oscillate is set, the sweep PING-PONGS between _offset and
## _sweep_to every _sweep_seconds for the rest of the run instead of
## holding at _sweep_to once reached -- the flicker/boundary-stress
## scenario this branch's own regression plan calls for (repeatedly
## crossing the obstacle-detection boundary rather than settling on
## one side of it).
var _sweep_to: Vector3 = Vector3.ZERO
var _sweep_seconds: float = 0.0
var _sweep_oscillate: bool = false
var _sweep_active: bool = false

var _rov: RigidBody3D
var _tms: Node
var _started: bool = false
var _elapsed: float = 0.0
var _next_log: float = 0.0
var _prev_points: PackedVector3Array = PackedVector3Array()


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg == "--rope-test":
			_active = true
		elif arg.begins_with("--rope-test-offset="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-offset=")).split(",")
			_offset = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--rope-test-slack="):
			_slack = float(arg.substr(len("--rope-test-slack=")))
		elif arg.begins_with("--rope-test-current="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-current=")).split(",")
			_current_strength = float(parts[0])
			_current_direction_degrees = float(parts[1])
		elif arg.begins_with("--rope-test-duration="):
			_duration = float(arg.substr(len("--rope-test-duration=")))
		elif arg == "--rope-test-dump-points":
			_dump_points = true
		elif arg.begins_with("--rope-test-current-flip-interval="):
			_current_flip_interval = float(arg.substr(len("--rope-test-current-flip-interval=")))
		elif arg.begins_with("--rope-test-log-interval="):
			_log_interval = float(arg.substr(len("--rope-test-log-interval=")))
		elif arg == "--rope-test-continuous-payout":
			_continuous_payout = true
		elif arg.begins_with("--rope-test-sag-fraction="):
			_sag_fraction_override = float(arg.substr(len("--rope-test-sag-fraction=")))
		elif arg.begins_with("--rope-test-sag-ramp-to="):
			_sag_ramp_to = float(arg.substr(len("--rope-test-sag-ramp-to=")))
		elif arg.begins_with("--rope-test-sag-ramp-seconds="):
			_sag_ramp_seconds = float(arg.substr(len("--rope-test-sag-ramp-seconds=")))
		elif arg == "--rope-test-obstacle":
			_obstacle_mode = true
		elif arg.begins_with("--rope-test-obstacle-offset="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-obstacle-offset=")).split(",")
			_obstacle_offset_override = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--rope-test-sweep-to="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-sweep-to=")).split(",")
			_sweep_to = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
			_sweep_active = true
		elif arg.begins_with("--rope-test-sweep-seconds="):
			_sweep_seconds = float(arg.substr(len("--rope-test-sweep-seconds=")))
		elif arg == "--rope-test-sweep-oscillate":
			_sweep_oscillate = true
	## Applied after the whole parse loop above, not inline in it, so
	## this owns _offset/_slack outright regardless of flag order on
	## the command line -- see _obstacle_mode's own comment.
	if _obstacle_mode:
		_offset = OBSTACLE_POST_LOCAL_CENTER * 2.5
		if _obstacle_offset_override.x > -1e29:
			_offset = _obstacle_offset_override
		## Deliberately tiny, not 1.0 -- verified empirically that 1.0m
		## of slack over this ~5.7m span let natural sag (~0.9m) droop
		## the chain clear of the post on its own, with or without the
		## collision pass, making it a no-op test either way. 0.02m
		## leaves almost no room to sag away from the dead-straight
		## anchor-to-end line the post sits exactly on, so the
		## UNCORRECTED path genuinely threads through solid geometry --
		## confirmed this actually penetrates with
		## tether_structure_collision_enabled=false before trusting a
		## PASS with it enabled.
		_slack = 0.02

	set_process(_active)


func _process(delta: float) -> void:
	if _tms == null:
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")

	if not _started:
		_started = true
		_rov.freeze = true
		_rov.global_position = _tms.global_position + _offset
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		_rov.set("current_strength", _current_strength)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		if _sag_fraction_override >= 0.0:
			_tms.set("rope_sag_fraction_of_span", _sag_fraction_override)
		## Continuous mode starts perfectly taut (zero slack) and grows
		## from there every frame below, rather than jumping straight
		## to _slack -- that's the whole point of this mode, reproducing
		## a pilot holding pay-out from a standstill rather than a
		## step change to an already-fixed target.
		RovState.tether_length_meters = _offset.length() if _continuous_payout else _offset.length() + _slack
		_next_flip = _current_flip_interval
		if _sweep_active and _sweep_seconds <= 0.0:
			_sweep_seconds = 3.0  ## sane default if the flag was passed with no explicit duration
		print("[ROPE_TEST] start distance=%.2f tether_length=%.2f current_strength=%.2f current_dir=%.1f flip_interval=%.1f continuous_payout=%s sweep_active=%s" % [_offset.length(), RovState.tether_length_meters, _current_strength, _current_direction_degrees, _current_flip_interval, _continuous_payout, _sweep_active])
		return  ## let tms.gd's own _process build the first frame of rope points before sampling

	_elapsed += delta

	## Scripted position sweep (see _sweep_active's own comment) --
	## re-derives tether_length_meters from the LIVE swept distance
	## plus the original _slack each frame, rather than leaving it
	## fixed at the start value, so slack stays roughly constant as the
	## ROV moves instead of silently going taut (or absurdly slack) as
	## distance changes -- matters most for the sliding-along-a-post
	## scenario, which wants to stay taut against the post throughout.
	if _sweep_active:
		var sweep_t_raw: float = _elapsed / _sweep_seconds
		var sweep_t: float
		if _sweep_oscillate:
			var cycle_t: float = fposmod(sweep_t_raw, 2.0)
			sweep_t = cycle_t if cycle_t <= 1.0 else 2.0 - cycle_t
		else:
			sweep_t = clampf(sweep_t_raw, 0.0, 1.0)
		var current_offset: Vector3 = _offset.lerp(_sweep_to, sweep_t)
		_rov.global_position = _tms.global_position + current_offset
		if not _continuous_payout:
			RovState.tether_length_meters = current_offset.length() + _slack

	if _sag_ramp_to >= 0.0:
		var ramp_start: float = _sag_fraction_override if _sag_fraction_override >= 0.0 else 0.1
		var ramp_t: float = clampf(_elapsed / _sag_ramp_seconds, 0.0, 1.0)
		_tms.set("rope_sag_fraction_of_span", lerpf(ramp_start, _sag_ramp_to, ramp_t))

	if _continuous_payout:
		RovState.tether_length_meters += REAL_PAY_RATE_METERS_PER_SEC * delta

	if _current_flip_interval > 0.0 and _elapsed >= _next_flip:
		_next_flip += _current_flip_interval
		_current_direction_degrees = fposmod(_current_direction_degrees + 180.0, 360.0)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		print("[ROPE_TEST] t=%.1fs FLIP current_dir -> %.1f" % [_elapsed, _current_direction_degrees])

	if _elapsed >= _next_log:
		_next_log += _log_interval
		_log_rope_stats()

	if _elapsed >= _duration:
		_log_rope_stats()
		print("[ROPE_TEST] RESULT=DONE t=%.2fs max_jitter_seen=%.4f time_to_visible_sag=%.2f" % [_elapsed, _max_jitter_seen, _time_to_visible_sag])
		if _obstacle_mode:
			print("[ROPE_TEST] OBSTACLE_RESULT=%s min_clearance_seen=%.4f ever_penetrated=%s" % [
				"FAIL" if _obstacle_ever_penetrated else "PASS", _obstacle_min_clearance_seen, _obstacle_ever_penetrated,
			])
		get_tree().quit()


func _log_rope_stats() -> void:
	var points: PackedVector3Array = _tms.get("_rope_points")
	if points.is_empty():
		print("[ROPE_TEST] t=%.1fs no rope points yet" % _elapsed)
		return

	var anchor: Vector3 = points[0]
	var end: Vector3 = points[points.size() - 1]
	var line_vec: Vector3 = end - anchor
	var line_length: float = line_vec.length()
	var line_dir: Vector3 = line_vec / line_length if line_length > 0.0001 else Vector3.ZERO

	## Horizontal push direction the current, if any, drives the chain
	## toward -- same convention as rov_controller.gd's own
	## _apply_water_current().
	var current_dir_rad: float = deg_to_rad(_current_direction_degrees)
	var current_push_dir: Vector3 = Vector3(sin(current_dir_rad), 0.0, -cos(current_dir_rad))

	var max_vertical_sag: float = 0.0
	var max_current_aligned_deviation: float = 0.0
	var chain_length: float = 0.0
	var max_point_jitter: float = 0.0

	for i in range(points.size()):
		var to_point: Vector3 = points[i] - anchor
		var projection: Vector3 = line_dir * to_point.dot(line_dir)
		var perpendicular: Vector3 = to_point - projection
		max_vertical_sag = maxf(max_vertical_sag, -perpendicular.y)
		max_current_aligned_deviation = maxf(max_current_aligned_deviation, perpendicular.dot(current_push_dir))

		if i > 0:
			chain_length += points[i].distance_to(points[i - 1])
		if _prev_points.size() == points.size():
			max_point_jitter = maxf(max_point_jitter, points[i].distance_to(_prev_points[i]))

	## .duplicate() is required here, not a plain assignment -- `points`
	## is a live reference into tms.gd's own _rope_points (returned by
	## _tms.get() above, not a copy), and Godot's PackedVector3Array
	## copy-on-write does NOT trigger on per-element mutation
	## (tms.gd's `_rope_points[i] = ...` assignments) the way it does
	## on a full reassignment -- so a bare `_prev_points = points`
	## leaves _prev_points silently aliased to the SAME live buffer,
	## meaning it "sees" tms.gd's later in-place edits too and the
	## jitter comparison below ends up diffing the current data
	## against itself, always reading ~0 regardless of how much the
	## rope actually moved. Confirmed via a direct --rope-test-dump-points
	## comparison that showed a chain point swinging by over 1.5m while
	## this metric still reported max_point_jitter=0.0000 the entire
	## time -- this duplicate() is the fix.
	_prev_points = points.duplicate()
	_max_jitter_seen = maxf(_max_jitter_seen, max_point_jitter)
	if _time_to_visible_sag < 0.0 and max_vertical_sag >= VISIBLE_SAG_THRESHOLD_METERS:
		_time_to_visible_sag = _elapsed

	## Smoothness: angle between consecutive segments at each interior
	## point -- 0 deg means that point sits exactly on the straight
	## line between its neighbors (a perfectly smooth run), large
	## angles mean a sharp kink at that point. A smooth drape/billow
	## should show small angles throughout; a "lightning bolt" zigzag
	## shows some angles spiking sharply higher than their neighbors.
	var max_kink_angle_deg: float = 0.0
	var kink_count_over_20deg: int = 0
	for i in range(1, points.size() - 1):
		var seg_in: Vector3 = points[i] - points[i - 1]
		var seg_out: Vector3 = points[i + 1] - points[i]
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		var angle_deg: float = rad_to_deg(seg_in.angle_to(seg_out))
		max_kink_angle_deg = maxf(max_kink_angle_deg, angle_deg)
		if angle_deg > 20.0:
			kink_count_over_20deg += 1

	print("[ROPE_TEST] t=%.1fs chain_length=%.2f (target=%.2f) max_vertical_sag=%.3f max_current_aligned_dev=%.3f max_point_jitter=%.4f max_kink_angle_deg=%.1f kinks_over_20deg=%d" % [_elapsed, chain_length, RovState.tether_length_meters, max_vertical_sag, max_current_aligned_deviation, max_point_jitter, max_kink_angle_deg, kink_count_over_20deg])

	if _obstacle_mode:
		_log_obstacle_stats(points)

	if _dump_points:
		for i in range(points.size()):
			var seg_len: float = points[i].distance_to(points[i - 1]) if i > 0 else 0.0
			print("  p[%d] = %s  seg_len=%.3f" % [i, points[i], seg_len])


## --rope-test-obstacle only. min_clearance is the signed distance from
## the nearest FREE rope point (anchor and end excluded -- they're
## pinned to fixed positions chosen well clear of the post, same
## range(1, size-1) convention _apply_structure_collision itself uses;
## an earlier version of this function included them and got a
## constant, meaningless reading permanently dominated by the far-away
## pinned end point) to OBSTACLE_POST_LOCAL_CENTER's own box: negative
## = actually inside the box (that many meters of penetration depth on
## the shallowest axis), positive = true Euclidean distance to the
## box's nearest surface if outside.
func _log_obstacle_stats(points: PackedVector3Array) -> void:
	var min_clearance: float = INF
	var any_penetrating: bool = false
	for i in range(1, points.size() - 1):
		var point: Vector3 = points[i]
		var offset_from_center: Vector3 = point - OBSTACLE_POST_LOCAL_CENTER
		var abs_offset: Vector3 = Vector3(absf(offset_from_center.x), absf(offset_from_center.y), absf(offset_from_center.z))
		var per_axis_clearance: Vector3 = OBSTACLE_POST_LOCAL_HALF_EXTENTS - abs_offset
		var point_penetrating: bool = per_axis_clearance.x > 0.0 and per_axis_clearance.y > 0.0 and per_axis_clearance.z > 0.0
		var point_clearance: float
		if point_penetrating:
			point_clearance = -minf(per_axis_clearance.x, minf(per_axis_clearance.y, per_axis_clearance.z))
			any_penetrating = true
		else:
			## Standard point-to-AABB distance: per-axis excess beyond
			## the half-extent (0 if that axis alone doesn't clear it),
			## then the Euclidean length of that excess vector.
			var excess: Vector3 = Vector3(
				maxf(abs_offset.x - OBSTACLE_POST_LOCAL_HALF_EXTENTS.x, 0.0),
				maxf(abs_offset.y - OBSTACLE_POST_LOCAL_HALF_EXTENTS.y, 0.0),
				maxf(abs_offset.z - OBSTACLE_POST_LOCAL_HALF_EXTENTS.z, 0.0),
			)
			point_clearance = excess.length()
		min_clearance = minf(min_clearance, point_clearance)

	_obstacle_min_clearance_seen = minf(_obstacle_min_clearance_seen, min_clearance)
	if any_penetrating:
		_obstacle_ever_penetrated = true
	print("[ROPE_TEST] t=%.1fs OBSTACLE min_clearance=%.4f (negative=penetrating) any_penetrating_this_frame=%s" % [_elapsed, min_clearance, any_penetrating])
