extends Node
## Central coordinator for the valve interactables of whichever
## structure is currently active -- structure_selector.gd calls
## load_valves() whenever the pilot switches structures. Each frame,
## asks every currently-loaded valve whether the pilot qualifies to
## interact with it (proximity + facing, see valve_interactable.gd),
## shows the shared on-screen prompt (prefixed with live distance in
## meters) for the single closest qualifying valve, and routes the
## interact key to that one valve only.
##
## Also drives the task list UI and the completion indicator.
## "Complete" means every loaded valve's is_open matches its own
## target_state -- not simply "all closed" -- since different
## structures can mix targets, and some "valves" loaded here are
## actually flange bolts tracking INSPECTED/NOT INSPECTED instead of
## OPEN/CLOSED (see valve_interactable.gd's state_label()). The status
## label pool is fixed-size (sized for the largest structure); entries
## beyond the current structure's valve count are hidden rather than
## removed -- but the completion label (and the camera mode label,
## repositioned here too since it sits directly below in the same
## top-left UI stack) are repositioned to sit right after however many
## slots are actually visible, so the block reads as one continuous
## list instead of leaving a gap sized for the largest structure.
##
## Only Chase and Onboard count as "looking" -- RemoteCamera is a
## detached external observer, not the ROV's own viewpoint.

@export var rov_path: NodePath
@export var main_view_camera_path: NodePath
@export var onboard_camera_path: NodePath
@export var prompt_label_path: NodePath
@export var completion_label_path: NodePath
@export var camera_mode_label_path: NodePath
@export var valve_status_label_paths: Array[NodePath] = []

const OK_COLOR: Color = Color(0.4, 1.0, 0.4)
const ATTENTION_COLOR: Color = Color(1.0, 0.5, 0.3)
const COMPLETE_COLOR: Color = Color(0.4, 1.0, 0.4)
const INCOMPLETE_COLOR: Color = Color(1.0, 1.0, 1.0)
const BLOCK_GAP: float = 2.0

var _rov: Node3D
var _main_view_camera: Camera3D
var _onboard_camera: Camera3D
var _prompt_label: Label
var _completion_label: Label
var _camera_mode_label: Control
var _valve_status_labels: Array[Label] = []
var _valves: Array[Node3D] = []

var _current_target: Node3D = null


func _ready() -> void:
	_rov = get_node(rov_path)
	_main_view_camera = get_node(main_view_camera_path)
	_onboard_camera = get_node(onboard_camera_path)
	_prompt_label = get_node(prompt_label_path)
	_completion_label = get_node(completion_label_path)
	_camera_mode_label = get_node(camera_mode_label_path)
	for path in valve_status_label_paths:
		_valve_status_labels.append(get_node(path))
	_prompt_label.visible = false


## Swaps in a new set of valves to track (the active structure's), tidying
## up signal connections from whatever was loaded before.
func load_valves(valves: Array[Node3D]) -> void:
	for valve in _valves:
		if valve.state_changed.is_connected(_on_valve_state_changed):
			valve.state_changed.disconnect(_on_valve_state_changed)

	_valves = valves
	_current_target = null

	for valve in _valves:
		valve.state_changed.connect(_on_valve_state_changed)

	_update_task_list()


func _process(_delta: float) -> void:
	var active_camera: Camera3D = get_viewport().get_camera_3d()
	var camera_allowed: bool = (
		active_camera == _main_view_camera or active_camera == _onboard_camera
	)

	_current_target = null
	var target_distance: float = INF
	if camera_allowed:
		for valve in _valves:
			if valve.can_interact(_rov, active_camera):
				var distance: float = valve.global_position.distance_to(_rov.global_position)
				if distance < target_distance:
					target_distance = distance
					_current_target = valve

	_prompt_label.visible = _current_target != null
	if _current_target:
		var target_number: int = _valves.find(_current_target) + 1
		_prompt_label.text = "%.1fm — Press T to inspect #%d %s — %s" % [
			target_distance,
			target_number,
			_current_target.valve_name,
			_current_target.state_label()
		]


func _unhandled_input(event: InputEvent) -> void:
	if _current_target and event.is_action_pressed("interact"):
		_current_target.toggle()


func _on_valve_state_changed(_valve: Node3D) -> void:
	_update_task_list()


func _update_task_list() -> void:
	var all_satisfied: bool = true
	var last_bottom: float = 0.0
	if _valve_status_labels.size() > 0:
		last_bottom = _valve_status_labels[0].position.y

	for i in range(_valve_status_labels.size()):
		var label: Label = _valve_status_labels[i]
		if i >= _valves.size():
			label.visible = false
			continue

		label.visible = true
		var valve: Node3D = _valves[i]
		var satisfied: bool = valve.is_open == valve.target_state
		if not satisfied:
			all_satisfied = false

		label.text = "%d. %s: %s" % [i + 1, valve.valve_name, valve.state_label()]
		label.add_theme_color_override("font_color", OK_COLOR if satisfied else ATTENTION_COLOR)
		last_bottom = label.position.y + label.size.y

	_completion_label.position.y = last_bottom + BLOCK_GAP
	_completion_label.text = "TASK: COMPLETE" if all_satisfied else "TASK: INCOMPLETE"
	_completion_label.add_theme_color_override(
		"font_color", COMPLETE_COLOR if all_satisfied else INCOMPLETE_COLOR
	)

	_camera_mode_label.position.y = _completion_label.position.y + _completion_label.size.y + BLOCK_GAP
