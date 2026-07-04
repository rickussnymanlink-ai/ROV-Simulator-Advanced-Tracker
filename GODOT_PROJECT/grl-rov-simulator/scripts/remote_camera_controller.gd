extends Node3D
## Free-look RemoteCamera: orbits a fixed focus point near the subsea
## structure rather than flying freely in world space. Not attached to
## the ROV -- an independent observation viewpoint the pilot aims
## manually, similar to a diver or a fixed work-site camera.
##
## Control scheme (chosen over WASD repositioning): the focus point never
## moves. Right mouse button + drag orbits (pan/tilt) around it; the
## scroll wheel zooms by changing orbit distance. Only active while
## RemoteCamera is the selected view -- toggled externally via set_active().

@export var camera_path: NodePath

@export var distance: float = 14.5
@export var yaw_degrees: float = 90.0
@export var pitch_degrees: float = 7.0

@export var min_distance: float = 3.0
@export var max_distance: float = 60.0
@export var min_pitch_degrees: float = -80.0
@export var max_pitch_degrees: float = 80.0
@export var mouse_sensitivity: float = 0.3
@export var zoom_speed: float = 1.5

var _camera: Camera3D
var _active: bool = false
var _dragging: bool = false


func _ready() -> void:
	_camera = get_node(camera_path)
	_update_camera_transform()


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
