extends Node
## Lets the pilot pick which subsea structure/task-list is active, from
## a data-driven list rather than one hardcoded function per structure --
## adding a new structure to the menu means adding scene nodes and one
## entry to each parallel array below, not new code.
##
## A structure's valves/bolts are auto-discovered from its root node's
## direct children (anything exposing can_interact()), in scene-tree
## declaration order -- that order is what numbers them 1, 2, 3... in
## both the world (NumberLabel) and the task list, so keep the
## interactables declared in the order they should be numbered.
##
## Menu toggles with M (toggle_structure_menu) rather than showing
## automatically at game start -- boots straight into the first entry
## (Manifold) so the simulator behaves exactly as before if the pilot
## never opens the menu, and stays reachable afterward via the key.
##
## Switching structures:
##   - shows the chosen structure's root node, hides every other's
##     (all stay loaded in the tree; nothing is instanced/freed at
##     runtime)
##   - resets every valve/bolt on EVERY structure back to its default
##     (closed/uninspected) state, so there's no leftover data from a
##     previous session even if you switch back to one you'd already
##     interacted with
##   - hands the chosen structure's interactable list to TaskManager,
##     which rebuilds the task list UI and prompt/interact routing
##     around it
##   - respawns the ROV at that structure's own designated spawn point

@export var rov_path: NodePath
@export var task_manager_path: NodePath
@export var task_list_header_label_path: NodePath
@export var menu_panel_path: NodePath

## Parallel arrays, one entry per structure, indexed identically.
@export var structure_display_names: Array[String] = []
@export var structure_root_paths: Array[NodePath] = []
@export var structure_spawn_positions: Array[Vector3] = []
@export var structure_button_paths: Array[NodePath] = []

var _rov: RigidBody3D
var _task_manager: Node
var _task_list_header_label: Label
var _menu_panel: Control

var _structure_roots: Array[Node3D] = []
var _structure_valves: Array = []  # Array[Array[Node3D]], one list per structure


func _ready() -> void:
	_rov = get_node(rov_path)
	_task_manager = get_node(task_manager_path)
	_task_list_header_label = get_node(task_list_header_label_path)
	_menu_panel = get_node(menu_panel_path)

	for path in structure_root_paths:
		var root: Node3D = get_node(path)
		_structure_roots.append(root)
		var valves: Array[Node3D] = []
		for child in root.get_children():
			if child.has_method("can_interact"):
				valves.append(child)
		_structure_valves.append(valves)

	for i in range(structure_button_paths.size()):
		var button: Button = get_node(structure_button_paths[i])
		button.pressed.connect(_select_structure.bind(i))

	_menu_panel.visible = false
	if _structure_roots.size() > 0:
		_select_structure(0)


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_structure_menu"):
		_menu_panel.visible = not _menu_panel.visible


func _select_structure(index: int) -> void:
	for i in range(_structure_roots.size()):
		_structure_roots[i].visible = (i == index)

	for valves in _structure_valves:
		for valve in valves:
			valve.reset()

	_task_manager.load_valves(_structure_valves[index])
	_task_list_header_label.text = "TASK LIST: %s" % structure_display_names[index]

	_rov.global_position = structure_spawn_positions[index]
	_rov.rotation = Vector3.ZERO
	_rov.linear_velocity = Vector3.ZERO
	_rov.angular_velocity = Vector3.ZERO
	## Turns persist across structure switches for the whole dive (only
	## the HUD's manual TURNS button zeroes it) -- this just re-arms
	## heading delta tracking so the rotation snap above isn't counted
	## as a phantom partial turn.
	RovState.resync_heading_baseline()

	_menu_panel.visible = false
