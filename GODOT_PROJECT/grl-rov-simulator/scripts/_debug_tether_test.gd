extends Node
## Headless-only diagnostic: verifies the tether winch alone (zero
## manual thrust input) can drag a passive ROV from a set starting
## distance all the way into TMS docking range. Registered as an
## autoload like DebugScreenshot -- reads its own cmdline flag and is
## a total no-op unless explicitly invoked, so it costs nothing during
## normal play or the ordinary --quit smoke test.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --tether-test --tether-test-max-sec=60
##
## Runs as a regular autoload rather than a --script MainLoop so the
## ROV/TMS/RovState all come up through the project's own normal
## _ready() order and _physics_process pipeline -- the same one a real
## play session uses, not a hand-rolled substitute for it.

const DEFAULT_START_OFFSET: Vector3 = Vector3(15.0, -4.0, 10.0)
const DEFAULT_MAX_SECONDS: float = 60.0
const LOG_INTERVAL_SECONDS: float = 2.0

var _active: bool = false
var _max_seconds: float = DEFAULT_MAX_SECONDS
var _start_offset: Vector3 = DEFAULT_START_OFFSET
var _start_tether_length: float = -1.0
var _manual_fly: bool = false
var _rov: RigidBody3D
var _tms: Node3D
var _started: bool = false
var _elapsed: float = 0.0
var _next_log: float = 0.0
var _start_tether_length_snapshot: float = 0.0
## --tether-test-current=strength,degrees: applies a water current for
## the whole test, same convention as DebugRopeTest's --rope-test-current
## -- lets the default winch-recovery mode (below) be re-run with the
## current pushing straight against the winch, the worst case for
## "dead-stick recovery combined with current."
var _current_strength: float = 0.0
var _current_direction_degrees: float = 0.0

## --tether-test-debounce mode: proves TETHER_INPUT_DEBOUNCE_FRAMES
## (rov_controller.gd) both blocks a spurious 1-frame input blip AND
## still lets a genuine sustained hold through -- see _run_debounce_test.
var _debounce_test: bool = false
var _debounce_phase: int = 0
var _debounce_phase_frame: int = 0
var _debounce_length_before_blip: float = 0.0
var _debounce_length_before_hold: float = 0.0
var _debounce_failed: bool = false

## --tether-test-pay-out-cap mode: proves pay-out clamps exactly at
## the 300m TETHER_MAX_METERS cap rather than drifting past it -- see
## _run_pay_out_cap_test.
var _pay_out_cap_test: bool = false
var _pay_out_cap_frame: int = 0

## --tether-test-frame-log: prints RovState.tether_detour_blocked,
## RovState.wrap_detour_length_meters, RovState.tether_length_meters,
## and the ROV's own global_position/linear_velocity EVERY physics
## frame (not just the LOG_INTERVAL_SECONDS summary above), plus a
## frame-to-frame position-delta magnitude with a JUMP marker past
## _FRAME_LOG_JUMP_THRESHOLD_METERS -- for directly observing whether
## rov_controller.gd's detour-blocked hard-reset actually repositions
## the ROV discontinuously, live-play-symptom investigation (tether-
## hard-pivot, 2026-07-21), rather than inferring it from the source
## alone. A total no-op unless combined with the default (winch-
## recovery) or --tether-test-manual-fly mode above.
var _frame_log: bool = false
const _FRAME_LOG_JUMP_THRESHOLD_METERS: float = 0.3
var _frame_log_prev_position: Vector3 = Vector3.ZERO
var _frame_log_has_prev_position: bool = false
var _frame_log_prev_blocked: bool = false
var _manual_fly_reel: bool = false

## --tether-test-hold-repro: Position Hold + Heading Hold + Altitude
## Hold all engaged near the TMS under current, zero manual input --
## reproducing a live-play report of the ROV rapidly oscillating up/
## down in place near the TMS (ALT swinging ~30m<->~4m, WRAP flipping
## between TopFrameCollision/PostFrontLeftCollision) until manually
## moved (tether-hard-pivot, 2026-07-21). Hypothesis under test: this
## is the SAME root mechanism as the reel-in deadlock fixed earlier
## this branch (rov_controller.gd's detour-blocked hard reset being a
## binary revert-position-and-zero-velocity response rather than a
## graduated one) -- but manifesting as an OSCILLATION instead of a
## frozen deadlock because here it's a HOLD-MODE correction force
## (not the reel-in floor) repeatedly re-driving the ROV back across
## the block boundary every time it gets reverted, since holds re-apply
## their restoring force every physics frame regardless of the block.
## Unlike every mode above, tether_length_meters is left completely
## alone here (neither pay-out nor reel-in ever pressed) -- exactly
## matching a real pilot who has already stopped touching either
## control once holds are engaged.
var _hold_repro: bool = false
var _hold_repro_started_holds: bool = false
## --tether-test-hold-repro-delay=N: seconds of free drift under
## current before holds engage (default 0, i.e. next frame) -- see the
## engage-check's own comment.
var _hold_repro_engage_delay: float = 0.0


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg == "--tether-test":
			_active = true
		elif arg.begins_with("--tether-test-max-sec="):
			_max_seconds = float(arg.substr(len("--tether-test-max-sec=")))
		elif arg.begins_with("--tether-test-offset="):
			var parts: PackedStringArray = arg.substr(len("--tether-test-offset=")).split(",")
			_start_offset = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--tether-test-slack="):
			_start_tether_length = float(arg.substr(len("--tether-test-slack=")))
		elif arg.begins_with("--tether-test-current="):
			var parts: PackedStringArray = arg.substr(len("--tether-test-current=")).split(",")
			_current_strength = float(parts[0])
			_current_direction_degrees = float(parts[1])
		elif arg == "--tether-test-manual-fly":
			## Flies the ROV toward the anchor under plain thrust
			## (apply_central_force, same mechanism manual piloting
			## uses) with NEITHER tether_pay_out NOR tether_reel_in ever
			## pressed -- for verifying tether_length_meters stays
			## exactly constant while the pilot isn't touching either
			## control, as opposed to the default mode below (which
			## holds reel-in the whole time, to test winch recovery).
			_manual_fly = true
		elif arg == "--tether-test-debounce":
			_debounce_test = true
		elif arg == "--tether-test-pay-out-cap":
			_pay_out_cap_test = true
		elif arg == "--tether-test-frame-log":
			_frame_log = true
		elif arg == "--tether-test-hold-repro":
			_hold_repro = true
		elif arg.begins_with("--tether-test-hold-repro-delay="):
			_hold_repro_engage_delay = float(arg.substr(len("--tether-test-hold-repro-delay=")))
		elif arg == "--tether-test-manual-fly-reel":
			## Manual thrust toward the anchor AND reel-in held at the
			## same time -- a pilot actively flying home fast while also
			## winching in, not just dead-stick winch recovery. Higher
			## real speed at the moment a detour first becomes necessary
			## than either mode alone produces, for characterizing how
			## big rov_controller.gd's detour-blocked hard-reset jump
			## gets under realistic "actively piloting toward dock"
			## conditions (tether-hard-pivot live-play-symptom
			## investigation, 2026-07-21).
			_manual_fly = true
			_manual_fly_reel = true
	set_physics_process(_active)


func _physics_process(delta: float) -> void:
	if _rov == null:
		## Autoloads are added to the tree before the main scene, so
		## "Main" won't exist yet for at least the first physics tick --
		## keep polling instead of resolving this in _ready().
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")

	if _debounce_test:
		_run_debounce_test()
		return

	if _pay_out_cap_test:
		_run_pay_out_cap_test(delta)
		return

	if _hold_repro:
		_run_hold_repro(delta)
		return

	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = false
		_rov.global_position = _tms.global_position + _start_offset
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		_rov.set("current_strength", _current_strength)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		RovState.tether_length_meters = _start_tether_length if _start_tether_length >= 0.0 else _start_offset.length()
		_start_tether_length_snapshot = RovState.tether_length_meters
		if not _manual_fly or _manual_fly_reel:
			## Simulates the key/button being held for the entire test --
			## Input.action_press marks the action pressed for
			## Input.is_action_pressed() until action_release() is called,
			## same as a real held key would. Never pressing any movement
			## action is what stands in for "zero manual thrust" (plain
			## _manual_fly); _manual_fly_reel presses this ALONGSIDE the
			## manual thrust below instead of skipping it.
			Input.action_press("tether_reel_in")
		print("[TETHER_TEST] start distance=%.2f tether_length=%.2f manual_fly=%s current_strength=%.2f current_dir=%.1f" % [_start_offset.length(), RovState.tether_length_meters, _manual_fly, _current_strength, _current_direction_degrees])

	if _manual_fly:
		## Plain thrust toward the anchor -- the same apply_central_force
		## mechanism manual piloting uses, standing in for a pilot flying
		## home under their own control. Neither tether_pay_out nor
		## tether_reel_in is ever pressed in this mode.
		var to_anchor: Vector3 = _tms.global_position - _rov.global_position
		if to_anchor.length() > 0.5:
			## _manual_fly_reel uses surge_force-scale thrust (30N, matching
			## rov_controller.gd's own default) -- a pilot actively flying
			## home fast, not the weaker 6N placeholder plain _manual_fly
			## uses for its own narrower "does tether_length_meters drift"
			## check.
			var thrust: float = 30.0 if _manual_fly_reel else 6.0
			_rov.apply_central_force(to_anchor.normalized() * thrust)

	if _frame_log:
		_log_frame()

	_elapsed += delta
	if _elapsed >= _next_log:
		_next_log += LOG_INTERVAL_SECONDS
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] t=%.1fs distance=%.3f tether_length=%.3f vel=%.3f docked=%s" % [_elapsed, distance, RovState.tether_length_meters, _rov.linear_velocity.length(), RovState.docked])
		if _manual_fly and not _manual_fly_reel and not is_equal_approx(RovState.tether_length_meters, _start_tether_length_snapshot):
			print("[TETHER_TEST] FAIL: tether_length_meters changed from %.4f to %.4f with no reel-in/pay-out input" % [_start_tether_length_snapshot, RovState.tether_length_meters])

	if RovState.docked:
		print("[TETHER_TEST] RESULT=DOCKED t=%.2fs" % _elapsed)
		get_tree().quit()
		return

	if _elapsed >= _max_seconds:
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] RESULT=TIMEOUT distance=%.3f tether_length=%.3f" % [distance, RovState.tether_length_meters])
		get_tree().quit()


## --tether-test-frame-log body -- see that var's own comment. Runs
## AFTER _apply_tether_system for this physics frame has already
## executed (autoloads process before "Main"'s own children in the
## scene tree's _physics_process order, but this file's own
## _physics_process is what CALLS this, itself already after
## rov_controller.gd's own _physics_process this same frame in normal
## node-tree order -- confirmed by RovState.tether_detour_blocked
## reading the value _apply_tether_system just set, not last frame's).
func _log_frame() -> void:
	var position: Vector3 = _rov.global_position
	var velocity: Vector3 = _rov.linear_velocity
	var distance: float = position.distance_to(_tms.global_position)
	var blocked: bool = RovState.tether_detour_blocked
	var delta_mag: float = position.distance_to(_frame_log_prev_position) if _frame_log_has_prev_position else 0.0
	var jump_marker: String = " <<< JUMP" if delta_mag > _FRAME_LOG_JUMP_THRESHOLD_METERS else ""
	var edge_marker: String = " <<< BLOCK_RISING_EDGE" if (blocked and not _frame_log_prev_blocked) else (" <<< BLOCK_FALLING_EDGE" if (not blocked and _frame_log_prev_blocked) else "")
	print("[TETHER_FRAME] frame=%d t=%.4f distance=%.4f tether_length=%.4f wrap_detour=%.4f blocked=%s pos=(%.4f,%.4f,%.4f) vel=%.4f pos_delta=%.4f%s%s" % [
		Engine.get_physics_frames(), _elapsed, distance, RovState.tether_length_meters, RovState.wrap_detour_length_meters, blocked,
		position.x, position.y, position.z, velocity.length(), delta_mag, jump_marker, edge_marker,
	])
	_frame_log_prev_position = position
	_frame_log_has_prev_position = true
	_frame_log_prev_blocked = blocked


## --tether-test-hold-repro body -- see that var's own comment.
## Undocks, places the ROV at _start_offset with _start_tether_length
## (or offset.length() if unset) worth of slack -- deliberately NEVER
## touched again after this (neither tether_pay_out nor tether_reel_in
## is ever pressed, matching a real pilot who has stopped touching
## either control once holds are engaged) -- applies the given current,
## then engages Position/Heading/Altitude Hold with their targets
## captured from wherever the ROV actually is/faces/sits at that
## moment (the same "target = current state at toggle time" convention
## RovState.toggle_position_hold/toggle_auto_heading/toggle_auto_altitude
## already use, reproduced directly here rather than routed through
## simulated key events since those toggles are normally
## _unhandled_input-driven). Logs every physics frame -- altitude,
## detour-blocked state, wrap_detour_length_meters, tether_length_meters,
## and live_clearance_member_name (the same member name the HUD's own
## "WRAP: ACTIVE (member)" label reads, see hud_telemetry.gd's
## _update_wrap_status_readout) -- and tracks ALT local min/max swings
## plus block rising-edge count, to catch a live-play-reported
## oscillation (ALT swinging ~30m<->~4m, WRAP flipping between
## TopFrameCollision/PostFrontLeftCollision) directly rather than
## inferring it.
##   "...console.exe" --headless --path . -- --tether-test --tether-test-hold-repro --tether-test-offset=X,Y,Z --tether-test-current=4,200 --tether-test-max-sec=20
var _hold_repro_prev_blocked: bool = false
var _hold_repro_block_rising_edges: int = 0
var _hold_repro_alt_min: float = INF
var _hold_repro_alt_max: float = -INF
var _hold_repro_prev_alt: float = 0.0
var _hold_repro_alt_direction: int = 0
var _hold_repro_alt_reversal_count: int = 0
func _run_hold_repro(delta: float) -> void:
	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = false
		_rov.global_position = _tms.global_position + _start_offset
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		_rov.set("current_strength", _current_strength)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		RovState.tether_length_meters = _start_tether_length if _start_tether_length >= 0.0 else _start_offset.length()
		print("[TETHER_TEST] HOLD_REPRO start distance=%.2f tether_length=%.2f current_strength=%.2f current_dir=%.1f" % [_start_offset.length(), RovState.tether_length_meters, _current_strength, _current_direction_degrees])

	## Holds are engaged after a few seconds of free drift under current
	## (not on the very first frame) -- matching a real pilot who was
	## already flying/drifting near the TMS before flipping the three
	## hold toggles, rather than one who spawned frozen and immediately
	## engaged them. This also gives _apply_tether_system a chance to
	## already be reacting to the current (straight-line clamp and/or
	## detour block) BEFORE hold targets are captured, so the captured
	## targets reflect whatever real, possibly-already-perturbed state
	## the ROV organically reached, not an artificial frozen start.
	if not _hold_repro_started_holds and _elapsed > _hold_repro_engage_delay:
		_hold_repro_started_holds = true
		RovState.position_hold_enabled = true
		RovState.position_hold_target = _rov.global_position
		RovState.auto_heading_enabled = true
		RovState.auto_heading_target = RovState.heading_degrees
		RovState.auto_altitude_enabled = true
		RovState.auto_altitude_target = RovState.altitude_meters
		_hold_repro_alt_min = RovState.altitude_meters
		_hold_repro_alt_max = RovState.altitude_meters
		_hold_repro_prev_alt = RovState.altitude_meters
		print("[TETHER_TEST] HOLD_REPRO holds engaged: position_target=%s heading_target=%.1f altitude_target=%.2f" % [RovState.position_hold_target, RovState.auto_heading_target, RovState.auto_altitude_target])

	if _hold_repro_started_holds:
		var alt: float = RovState.altitude_meters
		var blocked: bool = RovState.tether_detour_blocked
		var rising_edge: bool = blocked and not _hold_repro_prev_blocked
		if rising_edge:
			_hold_repro_block_rising_edges += 1
		var alt_delta: float = alt - _hold_repro_prev_alt
		if absf(alt_delta) > 0.001:
			var direction: int = 1 if alt_delta > 0.0 else -1
			if _hold_repro_alt_direction != 0 and direction != _hold_repro_alt_direction:
				_hold_repro_alt_reversal_count += 1
			_hold_repro_alt_direction = direction
		_hold_repro_alt_min = minf(_hold_repro_alt_min, alt)
		_hold_repro_alt_max = maxf(_hold_repro_alt_max, alt)
		var member: String = _tms.get("live_clearance_member_name") if _tms != null else ""
		var edge_marker: String = " <<< BLOCK_RISING_EDGE" if rising_edge else (" <<< BLOCK_FALLING_EDGE" if (not blocked and _hold_repro_prev_blocked) else "")
		print("[HOLD_REPRO_FRAME] frame=%d t=%.4f alt=%.4f detour_blocked=%s wrap_detour=%.4f tether_length=%.4f member=%s pos=(%.4f,%.4f,%.4f)%s" % [
			Engine.get_physics_frames(), _elapsed, alt, blocked, RovState.wrap_detour_length_meters, RovState.tether_length_meters, member,
			_rov.global_position.x, _rov.global_position.y, _rov.global_position.z, edge_marker,
		])
		_hold_repro_prev_blocked = blocked
		_hold_repro_prev_alt = alt

	_elapsed += delta
	if _elapsed >= _max_seconds:
		print("[TETHER_TEST] HOLD_REPRO RESULT=DONE t=%.2fs alt_min=%.3f alt_max=%.3f alt_swing=%.3f block_rising_edges=%d alt_direction_reversals=%d" % [
			_elapsed, _hold_repro_alt_min, _hold_repro_alt_max, _hold_repro_alt_max - _hold_repro_alt_min, _hold_repro_block_rising_edges, _hold_repro_alt_reversal_count,
		])
		get_tree().quit()


## Proves rov_controller.gd's TETHER_INPUT_DEBOUNCE_FRAMES does its job
## both directions: a 1-frame reel-in blip must NOT move
## tether_length_meters at all, and a genuine sustained hold must still
## reel in normally (debounce isn't so aggressive it hurts real
## responsiveness). ROV is frozen (no winch/flight dynamics) so this
## purely isolates the input-gating logic in rov_controller.gd from
## everything else the tether system does.
##   "...console.exe" --headless --path . -- --tether-test --tether-test-debounce
func _run_debounce_test() -> void:
	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = true
		_rov.global_position = _tms.global_position + Vector3(10.0, 0.0, 0.0)
		RovState.tether_length_meters = 15.0  ## 5m of slack over the 10m gap
		print("[TETHER_TEST] DEBOUNCE_TEST start tether_length=%.2f" % RovState.tether_length_meters)

	_debounce_phase_frame += 1

	match _debounce_phase:
		0:  ## let input state settle before the blip
			if _debounce_phase_frame >= 3:
				_debounce_length_before_blip = RovState.tether_length_meters
				Input.action_press("tether_reel_in")
				_debounce_phase = 1
				_debounce_phase_frame = 0
		1:  ## held for exactly one physics frame -- shorter than the debounce window
			Input.action_release("tether_reel_in")
			_debounce_phase = 2
			_debounce_phase_frame = 0
		2:  ## give the (debounced) system several frames to react, then check
			if _debounce_phase_frame >= 10:
				var blip_changed: bool = not is_equal_approx(RovState.tether_length_meters, _debounce_length_before_blip)
				print("[TETHER_TEST] DEBOUNCE_TEST blip: tether_length %.4f -> %.4f changed=%s (expected false)" % [_debounce_length_before_blip, RovState.tether_length_meters, blip_changed])
				if blip_changed:
					_debounce_failed = true
				_debounce_length_before_hold = RovState.tether_length_meters
				Input.action_press("tether_reel_in")
				_debounce_phase = 3
				_debounce_phase_frame = 0
		3:  ## sustained hold, well past both the debounce window and a full second of real reeling
			if _debounce_phase_frame >= 90:
				Input.action_release("tether_reel_in")
				var hold_changed: bool = not is_equal_approx(RovState.tether_length_meters, _debounce_length_before_hold)
				print("[TETHER_TEST] DEBOUNCE_TEST sustained hold: tether_length %.4f -> %.4f changed=%s (expected true)" % [_debounce_length_before_hold, RovState.tether_length_meters, hold_changed])
				if not hold_changed:
					_debounce_failed = true
				print("[TETHER_TEST] RESULT=%s" % ("FAIL" if _debounce_failed else "PASS"))
				get_tree().quit()


## Proves pay-out clamps exactly at TETHER_MAX_METERS (300) rather
## than drifting past it under a long sustained hold, and that nothing
## downstream (the hard clamp, the visual rope) misbehaves sitting
## right at that ceiling. Frozen ROV, started already close to the
## cap so the hold only has to cross a few meters of real distance to
## reach it well within the test's run time.
##   "...console.exe" --headless --path . -- --tether-test --tether-test-pay-out-cap
func _run_pay_out_cap_test(delta: float) -> void:
	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = true
		_rov.global_position = _tms.global_position + Vector3(295.0, 0.0, 0.0)
		RovState.tether_length_meters = 297.0
		Input.action_press("tether_pay_out")
		print("[TETHER_TEST] PAY_OUT_CAP_TEST start tether_length=%.2f" % RovState.tether_length_meters)

	_elapsed += delta
	_pay_out_cap_frame += 1
	if _elapsed >= _next_log:
		_next_log += LOG_INTERVAL_SECONDS
		print("[TETHER_TEST] t=%.1fs tether_length=%.4f" % [_elapsed, RovState.tether_length_meters])

	if _elapsed >= 3.0:
		Input.action_release("tether_pay_out")
		var at_cap: bool = is_equal_approx(RovState.tether_length_meters, 300.0)
		var over_cap: bool = RovState.tether_length_meters > 300.0 + 0.0001
		print("[TETHER_TEST] PAY_OUT_CAP_TEST final tether_length=%.4f at_cap=%s over_cap=%s" % [RovState.tether_length_meters, at_cap, over_cap])
		print("[TETHER_TEST] RESULT=%s" % ("FAIL" if (over_cap or not at_cap) else "PASS"))
		get_tree().quit()
