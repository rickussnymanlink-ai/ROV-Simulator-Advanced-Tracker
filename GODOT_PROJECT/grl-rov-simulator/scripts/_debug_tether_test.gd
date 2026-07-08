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
var _rov: RigidBody3D
var _tms: Node3D
var _started: bool = false
var _elapsed: float = 0.0
var _next_log: float = 0.0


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

	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = false
		_rov.global_position = _tms.global_position + _start_offset
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		RovState.tether_length_meters = _start_tether_length if _start_tether_length >= 0.0 else _start_offset.length()
		## Simulates the key/button being held for the entire test --
		## Input.action_press marks the action pressed for
		## Input.is_action_pressed() until action_release() is called,
		## same as a real held key would. Never pressing any movement
		## action is what stands in for "zero manual thrust."
		Input.action_press("tether_reel_in")
		print("[TETHER_TEST] start distance=%.2f tether_length=%.2f" % [_start_offset.length(), RovState.tether_length_meters])

	_elapsed += delta
	if _elapsed >= _next_log:
		_next_log += LOG_INTERVAL_SECONDS
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] t=%.1fs distance=%.3f tether_length=%.3f vel=%.3f docked=%s" % [_elapsed, distance, RovState.tether_length_meters, _rov.linear_velocity.length(), RovState.docked])

	if RovState.docked:
		print("[TETHER_TEST] RESULT=DOCKED t=%.2fs" % _elapsed)
		get_tree().quit()
		return

	if _elapsed >= _max_seconds:
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[TETHER_TEST] RESULT=TIMEOUT distance=%.3f tether_length=%.3f" % [distance, RovState.tether_length_meters])
		get_tree().quit()
