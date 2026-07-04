extends Node
## Lets the pilot pick which subsea structure/task-list is active.
##
## Menu toggles with M (toggle_structure_menu) rather than showing
## automatically at game start -- boots straight into Manifold so the
## simulator behaves exactly as before if the pilot never opens the
## menu, and stays reachable afterward via the key.
##
## Switching structures:
##   - shows the chosen structure's root node, hides the other's (both
##     stay loaded in the tree; nothing is instanced/freed at runtime)
##   - resets every valve on BOTH structures back to its default
##     (closed) state, so there's no leftover data from a previous
##     session even if you switch back to a structure you'd already
##     interacted with
##   - hands the chosen structure's valve list to TaskManager, which
##     rebuilds the task list UI and prompt/interact routing around it
##   - respawns the ROV at that structure's own designated spawn point

@export var rov_path: NodePath
@export var task_manager_path: NodePath
@export var task_list_header_label_path: NodePath

@export var manifold_structure_path: NodePath
@export var manifold_valve_paths: Array[NodePath] = []
@export var manifold_spawn_position: Vector3 = Vector3(0, -5, 0)

@export var wellhead_structure_path: NodePath
@export var wellhead_valve_paths: Array[NodePath] = []
@export var wellhead_spawn_position: Vector3 = Vector3(30, -5, 0)

@export var menu_panel_path: NodePath
@export var manifold_button_path: NodePath
@export var wellhead_button_path: NodePath

var _rov: RigidBody3D
var _task_manager: Node
var _task_list_header_label: Label
var _manifold_structure: Node3D
var _wellhead_structure: Node3D
var _manifold_valves: Array[Node3D] = []
var _wellhead_valves: Array[Node3D] = []
var _menu_panel: Control


func _ready() -> void:
	_rov = get_node(rov_path)
	_task_manager = get_node(task_manager_path)
	_task_list_header_label = get_node(task_list_header_label_path)
	_manifold_structure = get_node(manifold_structure_path)
	_wellhead_structure = get_node(wellhead_structure_path)
	_menu_panel = get_node(menu_panel_path)

	for path in manifold_valve_paths:
		_manifold_valves.append(get_node(path))
	for path in wellhead_valve_paths:
		_wellhead_valves.append(get_node(path))

	get_node(manifold_button_path).pressed.connect(_select_manifold)
	get_node(wellhead_button_path).pressed.connect(_select_wellhead)

	_menu_panel.visible = false
	_select_manifold()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_structure_menu"):
		_menu_panel.visible = not _menu_panel.visible


func _select_manifold() -> void:
	_select_structure(_manifold_structure, _wellhead_structure, _manifold_valves, manifold_spawn_position, "MANIFOLD")


func _select_wellhead() -> void:
	_select_structure(_wellhead_structure, _manifold_structure, _wellhead_valves, wellhead_spawn_position, "WELLHEAD")


func _select_structure(
	shown: Node3D, hidden: Node3D, valves: Array[Node3D], spawn_position: Vector3, label: String
) -> void:
	shown.visible = true
	hidden.visible = false

	for valve in _manifold_valves + _wellhead_valves:
		valve.reset()

	_task_manager.load_valves(valves)
	_task_list_header_label.text = "TASK LIST: %s" % label

	_rov.global_position = spawn_position
	_rov.rotation = Vector3.ZERO
	_rov.linear_velocity = Vector3.ZERO
	_rov.angular_velocity = Vector3.ZERO

	_menu_panel.visible = false
