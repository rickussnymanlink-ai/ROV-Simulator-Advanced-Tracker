extends Node
## Toggles all ROV-mounted headlights on/off together via toggle_lights
## (L key) -- one "ROV lights" system, not independently switchable
## fixtures, even with multiple SpotLight3D nodes now providing wider
## coverage than a single centered beam could.
##
## Basic on/off for now -- an intensity slider can follow later if a
## hard toggle proves too coarse.

@export var light_paths: Array[NodePath] = []

var _lights: Array[Light3D] = []
var _on: bool = true


func _ready() -> void:
	for path in light_paths:
		_lights.append(get_node(path))
	for light in _lights:
		light.visible = _on


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_lights"):
		_on = not _on
		for light in _lights:
			light.visible = _on
