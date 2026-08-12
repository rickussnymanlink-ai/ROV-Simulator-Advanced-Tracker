extends Node3D
## Pan/tilt for the Onboard first-person camera, like a real ROV's
## camera pan-tilt unit -- rotates independently of the ROV's own
## heading, and never touches the ROV RigidBody3D's transform at all
## (this node is just a child pivot; rotating it has no physics effect
## on its parent).
##
## Chosen input: left mouse button + drag. Arrow keys were the other
## candidate, but Up/Down arrows already drive heave_up/heave_down
## every physics frame regardless of camera mode, so binding them here
## too would fight with vertical thruster control. Mouse-drag has no
## such conflict. (RemoteCamera's orbit uses right-drag, so the two
## camera-manipulation schemes stay distinguishable.)
##
## Pan/tilt holds its position after the mouse button is released --
## real ROV pan-tilt units don't snap back on their own. Pressing
## recenter_camera (R) eases it back to forward-facing instead.
##
## Only processes input while Onboard is the active camera -- toggled
## externally via set_active().

@export var pan_range_degrees: float = 170.0
@export var tilt_min_degrees: float = -60.0
@export var tilt_max_degrees: float = 60.0
@export var mouse_sensitivity: float = 0.3
@export var recenter_speed_degrees_per_sec: float = 180.0

var _active: bool = false
var _dragging: bool = false
var _pan_degrees: float = 0.0
var _tilt_degrees: float = 0.0
var _recentering: bool = false
## Set once in _ready() from the --tether-debug cmdline flag, same
## pattern rov_controller.gd/tms.gd already use -- a real play session
## never passes it, so this is a zero-cost no-op outside of deliberate
## debugging. Gates RovState.perf_camera_update_usec (perf-trace task,
## 2026-08-12).
var _tether_debug_logging: bool = false


func _ready() -> void:
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()


func set_active(active: bool) -> void:
	_active = active
	_dragging = false


func _unhandled_input(event: InputEvent) -> void:
	if not _active:
		return

	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		_dragging = event.pressed

	elif event is InputEventMouseMotion and _dragging:
		_recentering = false
		_pan_degrees = clamp(
			_pan_degrees - event.relative.x * mouse_sensitivity,
			-pan_range_degrees,
			pan_range_degrees
		)
		_tilt_degrees = clamp(
			_tilt_degrees - event.relative.y * mouse_sensitivity,
			tilt_min_degrees,
			tilt_max_degrees
		)
		_apply_rotation()

	if event.is_action_pressed("recenter_camera"):
		_recentering = true


func _process(delta: float) -> void:
	## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
	## RovState.perf_camera_update_usec's own declaring comment. Bookends
	## BOTH exits (the early return below and the normal fall-through) so
	## idle frames report their real near-zero cost too, rather than
	## leaving a stale value from the last time this actually recentered.
	var _perf_cam_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
	if not _active or not _recentering:
		if _tether_debug_logging:
			RovState.perf_camera_update_usec = float(Time.get_ticks_usec() - _perf_cam_t0)
		return
	var step: float = recenter_speed_degrees_per_sec * delta
	_pan_degrees = move_toward(_pan_degrees, 0.0, step)
	_tilt_degrees = move_toward(_tilt_degrees, 0.0, step)
	_apply_rotation()
	if _pan_degrees == 0.0 and _tilt_degrees == 0.0:
		_recentering = false
	if _tether_debug_logging:
		RovState.perf_camera_update_usec = float(Time.get_ticks_usec() - _perf_cam_t0)


func _apply_rotation() -> void:
	rotation_degrees = Vector3(_tilt_degrees, _pan_degrees, 0.0)
