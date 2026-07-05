extends Node
## Cycles through the three camera views on toggle_camera_view (Chase ->
## Onboard -> Remote -> Chase), updating whichever is Camera3D.current and
## the on-screen camera mode label to match.
##
## Also drives depth_lighting_controller.gd's camera-mode-aware
## supplementary lighting: Chase and Remote don't look down the ROV's
## own forward-facing lights the way Onboard does, so they get an
## automatic ambient/fill-light boost; Onboard doesn't need it.

const MODE_CHASE: int = 0
const MODE_ONBOARD: int = 1
const MODE_REMOTE: int = 2

@export var main_view_camera_path: NodePath
@export var onboard_camera_path: NodePath
@export var onboard_camera_controller_path: NodePath
@export var remote_camera_path: NodePath
@export var remote_camera_controller_path: NodePath
@export var camera_mode_label_path: NodePath
@export var depth_lighting_controller_path: NodePath

var main_view_camera: Camera3D
var onboard_camera: Camera3D
var onboard_camera_controller: Node
var remote_camera: Camera3D
var remote_camera_controller: Node
var camera_mode_label: Label
var depth_lighting_controller: Node

var _mode: int = MODE_CHASE


func _ready() -> void:
	main_view_camera = get_node(main_view_camera_path)
	onboard_camera = get_node(onboard_camera_path)
	onboard_camera_controller = get_node(onboard_camera_controller_path)
	remote_camera = get_node(remote_camera_path)
	remote_camera_controller = get_node(remote_camera_controller_path)
	camera_mode_label = get_node(camera_mode_label_path)
	depth_lighting_controller = get_node(depth_lighting_controller_path)
	_apply_mode()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_camera_view"):
		_mode = (_mode + 1) % 3
		_apply_mode()


func _apply_mode() -> void:
	match _mode:
		MODE_CHASE:
			main_view_camera.make_current()
			camera_mode_label.text = "CAMERA: CHASE"
		MODE_ONBOARD:
			onboard_camera.make_current()
			camera_mode_label.text = "CAMERA: ONBOARD"
		MODE_REMOTE:
			remote_camera.make_current()
			camera_mode_label.text = "CAMERA: REMOTE"
	onboard_camera_controller.set_active(_mode == MODE_ONBOARD)
	remote_camera_controller.set_active(_mode == MODE_REMOTE)
	depth_lighting_controller.set_external_view_active(_mode != MODE_ONBOARD)
