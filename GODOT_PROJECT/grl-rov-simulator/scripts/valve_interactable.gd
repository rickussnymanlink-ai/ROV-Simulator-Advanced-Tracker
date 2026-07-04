extends Node3D
## Generic task interactable: started life as just a valve, now also
## backs flange bolt inspection points -- the mechanic (proximity +
## facing-angle detection, shared prompt/interact routing through
## TaskManager, task list tracking) is identical either way, only the
## state vocabulary differs (OPEN/CLOSED vs INSPECTED/NOT INSPECTED via
## state_true_label/state_false_label). "valve_name" stays the property
## name for the display label even when used as a bolt, to avoid a
## sweeping rename across every structure already built on it.
##
## Detection: distance + a facing-angle dot-product check (direction
## measured from the ROV's stable position, not the camera's -- see
## task_manager.gd for why), no physical raycast/occlusion test.
##
## With many of these sharing one on-screen prompt and one interact
## key, each instance no longer drives the prompt/input itself -- that
## would race across instances writing to the same Label every frame.
## Instead each one just answers "can the pilot interact with me right
## now" when asked, and TaskManager (the single place that owns the
## shared prompt, the interact key, and the task list UI) picks the
## closest qualifying one and calls toggle() on it.

@export var valve_name: String = "Valve"

## Optional: a T-handle mesh to rotate around its vertical axis when
## toggled, purely cosmetic -- perpendicular-to-flow at rest (CLOSED),
## rotated to wheel_open_rotation_degrees (parallel to flow) when OPEN.
## Bolts have no such part, so this can be left unset.
@export var wheel_path: NodePath

## Optional: a Label3D showing the first letter of the current state
## label ("O"/"C" for valves) directly on the model. Left unset for
## bolts -- this is a valve-specific readability aid, not part of the
## generic interactable mechanic.
@export var state_label_path: NodePath

## true = this item's task target is the "true" state, false = target is
## the "false" state. Different structures can mix targets (see
## task_manager.gd, which treats an item as "satisfied" when
## is_open == target_state, not simply "closed/uninspected = good").
@export var target_state: bool = false

## Display text for is_open == true / false. Valves: "OPEN"/"CLOSED"
## (the defaults). Bolts: "INSPECTED"/"NOT INSPECTED".
@export var state_true_label: String = "OPEN"
@export var state_false_label: String = "CLOSED"

@export var interaction_distance: float = 3.5
@export var facing_dot_threshold: float = 0.8  # ~37 degree half-angle cone
@export var wheel_open_rotation_degrees: float = 90.0
@export var handle_rotation_duration: float = 0.4

signal state_changed(valve: Node3D)

var is_open: bool = false

var _wheel: Node3D
var _state_label: Label3D


func _ready() -> void:
	if wheel_path != NodePath():
		_wheel = get_node(wheel_path)
	if state_label_path != NodePath():
		_state_label = get_node(state_label_path)
		_state_label.text = state_false_label.left(1)


func state_label() -> String:
	return state_true_label if is_open else state_false_label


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
		var target_degrees: float = wheel_open_rotation_degrees if is_open else 0.0
		var tween: Tween = create_tween()
		tween.set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT)
		tween.tween_property(_wheel, "rotation_degrees:y", target_degrees, handle_rotation_duration)
	if _state_label:
		_state_label.text = (state_true_label if is_open else state_false_label).left(1)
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
	if _state_label:
		_state_label.text = state_false_label.left(1)
