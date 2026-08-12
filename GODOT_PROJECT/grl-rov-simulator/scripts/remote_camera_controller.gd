extends Node3D
## Free-look RemoteCamera: orbits the ROV's own live position rather
## than flying freely in world space. Not attached to the ROV -- an
## independent observation viewpoint the pilot aims manually, similar
## to a diver or a fixed work-site camera, but the orbit FOCUS follows
## the ROV every frame (see _process()) instead of sitting at a fixed
## point.
##
## Originally orbited this node's own hardcoded scene position (near an
## unrelated structure elsewhere in the level) -- reported live
## (2026-07-10) as showing only that structure floating in empty space,
## with the ROV/tether never visible even after manually orbiting
## several full turns, since a fixed 3-60m orbit radius around a point
## unrelated to the ROV/TMS can never frame a vehicle that ranges up to
## 300m away depending on tether length. Re-centering this node's own
## global_position on the ROV every frame (rather than changing the
## orbit math itself) is the minimal fix: the camera is a rigid child
## at a fixed LOCAL offset/rotation from this pivot (see
## _update_camera_transform()), so moving the pivot in world space
## carries the camera along with it automatically through the normal
## scene-tree transform hierarchy, the same way SpringArm3D carries the
## Chase camera along with the ROV.
##
## Control scheme (chosen over WASD repositioning): the focus point
## itself isn't pilot-repositionable. Right mouse button + drag orbits
## (pan/tilt) around it; the scroll wheel zooms by changing orbit
## distance. Only active while RemoteCamera is the selected view --
## toggled externally via set_active().

@export var camera_path: NodePath
@export var rov_path: NodePath

## Flagged live (2026-07-10): with the orbit focus now following the
## ROV (see header comment) rather than the old fixed point near an
## unrelated, presumably larger structure, this leftover default read
## as "extremely close/zoomed in, fills most of the screen" -- no fov
## override exists anywhere in main.tscn (confirmed), so this was
## always just a starting orbit distance tuned for a different subject.
## Raised for a more establishing-shot default; still fully
## scroll-adjustable across min_distance/max_distance either way.
@export var distance: float = 25.0
@export var yaw_degrees: float = 90.0
@export var pitch_degrees: float = 7.0

@export var min_distance: float = 3.0
## Raised from 60 -- with the orbit focus now following the ROV (see
## header comment), the pilot may want to back off further to see a
## longer stretch of paid-out tether alongside the ROV itself, not just
## the vehicle in isolation.
@export var max_distance: float = 150.0
@export var min_pitch_degrees: float = -80.0
@export var max_pitch_degrees: float = 80.0
@export var mouse_sensitivity: float = 0.3
@export var zoom_speed: float = 1.5

var _camera: Camera3D
var _rov: Node3D
var _active: bool = false
var _dragging: bool = false
## Set once in _ready() from the --tether-debug cmdline flag, same
## pattern rov_controller.gd/tms.gd already use -- a real play session
## never passes it, so this is a zero-cost no-op outside of deliberate
## debugging. Gates RovState.perf_camera_update_usec (perf-trace task,
## 2026-08-12).
var _tether_debug_logging: bool = false


func _ready() -> void:
	_camera = get_node(camera_path)
	_rov = get_node(rov_path)
	global_position = _rov.global_position
	_update_camera_transform()
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()


func _process(_delta: float) -> void:
	## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
	## RovState.perf_camera_update_usec's own declaring comment. Shares
	## that field with onboard_camera_controller.gd -- only one of the
	## two is ever the ACTIVE view at a time, and the inactive one's own
	## per-frame cost is already near-zero, so last-writer-wins is an
	## acceptable diagnostic approximation here.
	var _perf_cam_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
	## Keeps the orbit focus locked onto the ROV every frame -- the
	## camera itself is a rigid child at a fixed local offset (see
	## _update_camera_transform()), so it's carried along automatically
	## without needing to recompute pitch/yaw/distance here.
	global_position = _rov.global_position
	if _tether_debug_logging:
		RovState.perf_camera_update_usec = float(Time.get_ticks_usec() - _perf_cam_t0)


func set_active(active: bool) -> void:
	_active = active
	_dragging = false


func _unhandled_input(event: InputEvent) -> void:
	if not _active:
		return

	if event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_RIGHT:
			_dragging = event.pressed
		elif event.button_index == MOUSE_BUTTON_WHEEL_UP and event.pressed:
			distance = clamp(distance - zoom_speed, min_distance, max_distance)
			_update_camera_transform()
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN and event.pressed:
			distance = clamp(distance + zoom_speed, min_distance, max_distance)
			_update_camera_transform()

	elif event is InputEventMouseMotion and _dragging:
		yaw_degrees -= event.relative.x * mouse_sensitivity
		pitch_degrees = clamp(
			pitch_degrees - event.relative.y * mouse_sensitivity,
			min_pitch_degrees,
			max_pitch_degrees
		)
		_update_camera_transform()


func _update_camera_transform() -> void:
	var yaw: float = deg_to_rad(yaw_degrees)
	var pitch: float = deg_to_rad(pitch_degrees)
	var offset := Vector3(
		cos(pitch) * sin(yaw),
		sin(pitch),
		cos(pitch) * cos(yaw)
	) * distance
	_camera.position = offset
	_camera.look_at(global_position, Vector3.UP)
