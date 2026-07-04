extends Node3D
## Interactable valve. Detection algorithm proven on the first valve:
## distance + a facing-angle dot-product check (direction measured from
## the ROV's stable position, not the camera's -- see task_manager.gd
## for why), no physical raycast/occlusion test.
##
## With 6 of these sharing one on-screen prompt and one interact key,
## each valve no longer drives the prompt/input itself -- that would
## race across instances writing to the same Label every frame.
## Instead each valve just answers "can the pilot interact with me right
## now" when asked, and TaskManager (the single place that owns the
## shared prompt, the interact key, and the task list UI) picks the
## closest qualifying valve and calls toggle() on it.

@export var valve_name: String = "Valve"
@export var wheel_path: NodePath

## true = this valve's task target is OPEN, false = target is CLOSED.
## Different structures can mix targets (see task_manager.gd, which
## treats a valve as "satisfied" when is_open == target_state, not
## simply "closed = good").
@export var target_state: bool = false

@export var interaction_distance: float = 3.5
@export var facing_dot_threshold: float = 0.8  # ~37 degree half-angle cone
@export var wheel_open_rotation_degrees: float = 45.0

signal state_changed(valve: Node3D)

var is_open: bool = false

var _wheel: Node3D


func _ready() -> void:
	_wheel = get_node(wheel_path)


func can_interact(rov: Node3D, active_camera: Camera3D) -> bool:
	if rov == null or active_camera == null:
		return false
	if global_position.distance_to(rov.global_position) > interaction_distance:
		return false

	var to_valve: Vector3 = (global_position - rov.global_position).normalized()
	var forward: Vector3 = -active_camera.global_transform.basis.z
	return forward.dot(to_valve) >= facing_dot_threshold


func toggle() -> void:
	is_open = not is_open
	if _wheel:
		_wheel.rotation_degrees.y = wheel_open_rotation_degrees if is_open else 0.0
	state_changed.emit(self)


## Clears runtime state back to the default (closed), silently -- no
## signal emitted, since this is only called by structure_selector.gd
## right before handing a fresh valve list to task_manager.gd, which
## rebuilds the task list UI directly afterward anyway. Ensures
## switching structures never carries over a previous session's valve
## states.
func reset() -> void:
	is_open = false
	if _wheel:
		_wheel.rotation_degrees.y = 0.0
