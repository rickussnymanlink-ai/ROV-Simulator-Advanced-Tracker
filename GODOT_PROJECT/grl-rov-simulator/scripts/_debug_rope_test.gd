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
## -1.0 means "no ramp, single step value only."
var _sag_ramp_to: float = -1.0
var _sag_ramp_seconds: float = 1.0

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
		print("[ROPE_TEST] start distance=%.2f tether_length=%.2f current_strength=%.2f current_dir=%.1f flip_interval=%.1f continuous_payout=%s" % [_offset.length(), RovState.tether_length_meters, _current_strength, _current_direction_degrees, _current_flip_interval, _continuous_payout])
		return  ## let tms.gd's own _process build the first frame of rope points before sampling

	_elapsed += delta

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

	if _dump_points:
		for i in range(points.size()):
			var seg_len: float = points[i].distance_to(points[i - 1]) if i > 0 else 0.0
			print("  p[%d] = %s  seg_len=%.3f" % [i, points[i], seg_len])
