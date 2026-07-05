extends Node
## Toggles the ROV-mounted headlight on/off via toggle_lights (L key).
## Basic on/off for now -- an intensity slider can follow later if a
## hard toggle proves too coarse.

@export var light_path: NodePath

var _light: Light3D
var _on: bool = true


func _ready() -> void:
	_light = get_node(light_path)
	_light.visible = _on


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_lights"):
		_on = not _on
		_light.visible = _on
