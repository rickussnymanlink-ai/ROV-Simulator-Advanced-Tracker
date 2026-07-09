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
##     (a menu-driven warp, not tethered flight -- undocks it from the
##     TMS if it was docked, and lets the tether out to match the new
##     distance exactly rather than the usual TETHER_MAX_METERS cap,
##     since several of these spawn points sit well beyond that on
##     their own; see rov_controller.gd's tether system). The initial
##     boot-time call skips this ROV warp entirely -- the ROV already
##     starts the scene docked at the TMS (see scenes/main.tscn), and
##     booting into the Manifold's task list shouldn't relocate it.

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

## Same --tether-debug flag rov_controller.gd's _log_tether_change()
## reads, checked independently here rather than shared -- this is
## the ONE other place in the codebase that writes tether_length_meters
## outside rov_controller.gd's own gated pay-out/reel-in/dock/undock
## paths, so without this the trace that flag promises ("every time
## tether_length_meters changes") would silently miss a menu-driven
## structure switch that happens to land mid-slack.
var _tether_debug_logging: bool = false


func _ready() -> void:
	_rov = get_node(rov_path)
	_task_manager = get_node(task_manager_path)
	_task_list_header_label = get_node(task_list_header_label_path)
	_menu_panel = get_node(menu_panel_path)
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()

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
		_select_structure(0, false)


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_structure_menu"):
		_menu_panel.visible = not _menu_panel.visible


## warp_rov false only for the one automatic boot-time call from
## _ready() -- every menu-button-driven call keeps the default true.
func _select_structure(index: int, warp_rov: bool = true) -> void:
	for i in range(_structure_roots.size()):
		_structure_roots[i].visible = (i == index)

	for valves in _structure_valves:
		for valve in valves:
			valve.reset()

	_task_manager.load_valves(_structure_valves[index])
	_task_list_header_label.text = "TASK LIST: %s" % structure_display_names[index]

	if warp_rov:
		_rov.global_position = structure_spawn_positions[index]
		_rov.rotation = Vector3.ZERO
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		## Turns persist across structure switches for the whole dive
		## (only the HUD's manual TURNS button zeroes it) -- this just
		## re-arms heading delta tracking so the rotation snap above
		## isn't counted as a phantom partial turn.
		RovState.resync_heading_baseline()

		## Undock (if docked) and let the tether out to match the new
		## distance exactly -- otherwise rov_controller.gd's taut
		## constraint would see distance > tether_length_meters next
		## physics frame and immediately yank the ROV back toward the
		## anchor, fighting this deliberate warp.
		if RovState.docked:
			_rov.freeze = false
			RovState.undock()
		var previous_tether_length: float = RovState.tether_length_meters
		RovState.tether_length_meters = RovState.tms_anchor_transform.origin.distance_to(_rov.global_position)
		if _tether_debug_logging and not is_equal_approx(RovState.tether_length_meters, previous_tether_length):
			print("[TETHER_DEBUG] physics_frame=%d t=%.3fs cause=STRUCTURE_WARP tether_length %.4f -> %.4f (delta=%+.4f) structure=%s" % [
				Engine.get_physics_frames(), Time.get_ticks_msec() / 1000.0,
				previous_tether_length, RovState.tether_length_meters,
				RovState.tether_length_meters - previous_tether_length, structure_display_names[index],
			])

	_menu_panel.visible = false
