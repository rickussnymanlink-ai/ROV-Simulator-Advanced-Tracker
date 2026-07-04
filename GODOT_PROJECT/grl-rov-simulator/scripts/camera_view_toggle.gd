extends Node
## Switches which Camera3D is "current" between the chase cam mounted on
## the ROV and a fixed external observer camera, on toggle_camera_view.

@export var main_view_camera_path: NodePath
@export var observer_camera_path: NodePath

var main_view_camera: Camera3D
var observer_camera: Camera3D

var _observer_active: bool = false


func _ready() -> void:
	main_view_camera = get_node(main_view_camera_path)
	observer_camera = get_node(observer_camera_path)


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_camera_view"):
		_observer_active = not _observer_active
		if _observer_active:
			observer_camera.make_current()
		else:
			main_view_camera.make_current()
