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
		if not _manual_fly:
			## Simulates the key/button being held for the entire test --
			## Input.action_press marks the action pressed for
			## Input.is_action_pressed() until action_release() is called,
			## same as a real held key would. Never pressing any movement
			## action is what stands in for "zero manual thrust."
			Input.action_press("tether_reel_in")
		print("[TETHER_TEST] start distance=%.2f tether_length=%.2f manual_fly=%s current_strength=%.2f current_dir=%.1f" % [_start_offset.length(), RovState.tether_length_meters, _manual_fly, _current_strength, _current_direction_degrees])

	if _manual_fly:
		## Plain thrust toward the anchor -- the same apply_central_force
		## mechanism manual piloting uses, standing in for a pilot flying
		## home under their own control. Neither tether_pay_out nor
		## tether_reel_in is ever pressed in this mode.
		var to_anchor: Vector3 = _tms.global_position - _rov.global_position
		if to_anchor.length() > 0.5:
			_rov.apply_central_force(to_anchor.normalized() * 6.0)

	_elapsed += delta
	if _elapsed >= _next_log:
		_next_log += LOG_INTERVAL_SECONDS
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] t=%.1fs distance=%.3f tether_length=%.3f vel=%.3f docked=%s" % [_elapsed, distance, RovState.tether_length_meters, _rov.linear_velocity.length(), RovState.docked])
		if _manual_fly and not is_equal_approx(RovState.tether_length_meters, _start_tether_length_snapshot):
			print("[TETHER_TEST] FAIL: tether_length_meters changed from %.4f to %.4f with no reel-in/pay-out input" % [_start_tether_length_snapshot, RovState.tether_length_meters])

	if RovState.docked:
		print("[TETHER_TEST] RESULT=DOCKED t=%.2fs" % _elapsed)
		get_tree().quit()
		return

	if _elapsed >= _max_seconds:
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] RESULT=TIMEOUT distance=%.3f tether_length=%.3f" % [distance, RovState.tether_length_meters])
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
