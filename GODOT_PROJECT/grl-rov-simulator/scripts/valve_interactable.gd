extends Node3D
## First interactable object, proving out the core interaction mechanic
## before a full task system exists on top of it.
##
## Detection is proximity + a facing-angle check (dot product between
## the active camera's forward vector and the direction to the valve),
## not a physical raycast -- deliberately simple, no occlusion test, so
## looking "through" other structure geometry within the facing cone
## still counts. Only Chase and Onboard count as "looking" (checked by
## comparing get_viewport().get_camera_3d() against explicit
## references) -- RemoteCamera is a detached external observer, not the
## ROV's own viewpoint, so it doesn't trigger the prompt.

@export var rov_path: NodePath
@export var main_view_camera_path: NodePath
@export var onboard_camera_path: NodePath
@export var prompt_label_path: NodePath
@export var wheel_path: NodePath

@export var interaction_distance: float = 3.5
@export var facing_dot_threshold: float = 0.8  # ~37 degree half-angle cone
@export var wheel_open_rotation_degrees: float = 45.0

var _rov: Node3D
var _main_view_camera: Camera3D
var _onboard_camera: Camera3D
var _prompt_label: Label
var _wheel: Node3D

var _is_open: bool = false
var _prompt_showing: bool = false


func _ready() -> void:
	_rov = get_node(rov_path)
	_main_view_camera = get_node(main_view_camera_path)
	_onboard_camera = get_node(onboard_camera_path)
	_prompt_label = get_node(prompt_label_path)
	_wheel = get_node(wheel_path)
	_prompt_label.visible = false


func _process(_delta: float) -> void:
	var can_interact: bool = _check_can_interact()
	_prompt_showing = can_interact
	_prompt_label.visible = can_interact
	if can_interact:
		_prompt_label.text = "Press T to inspect valve — %s" % ("OPEN" if _is_open else "CLOSED")


func _unhandled_input(event: InputEvent) -> void:
	if _prompt_showing and event.is_action_pressed("interact"):
		_toggle_valve()


func _check_can_interact() -> bool:
	if _rov == null:
		return false
	if global_position.distance_to(_rov.global_position) > interaction_distance:
		return false

	var active_camera: Camera3D = get_viewport().get_camera_3d()
	if active_camera != _main_view_camera and active_camera != _onboard_camera:
		return false

	## Direction is measured from the ROV, not the camera. The chase
	## camera's position swings with the spring arm as the ROV turns, so
	## when a target is close (comparable to the arm length), using the
	## camera's own position as the origin can put it on the far side of
	## the target after a sharp turn -- still geometrically "looking
	## back" at it even though the ROV itself faces away. Measuring from
	## the ROV's stable position avoids that, while still using each
	## camera's own forward vector so Onboard's pan/tilt still matters.
	var to_valve: Vector3 = (global_position - _rov.global_position).normalized()
	var forward: Vector3 = -active_camera.global_transform.basis.z
	return forward.dot(to_valve) >= facing_dot_threshold


func _toggle_valve() -> void:
	_is_open = not _is_open
	if _wheel:
		_wheel.rotation_degrees.y = wheel_open_rotation_degrees if _is_open else 0.0
