extends Node
## Six independently-toggleable ROV-mounted lights (keys 1-6, one per
## light_paths entry in order) plus L as a master kill/restore switch --
## not a seventh independent light, and not just "all on".
##
## Each light's own on/off state lives in _on[i], toggled directly by
## its number key regardless of what L last did. L itself never touches
## _on directly except to save/restore it wholesale:
##   - if any light is currently on, L remembers the exact combination
##     (_last_on_states) and turns all six off
##   - if all six are currently off, L restores exactly that remembered
##     combination rather than turning everything on unconditionally --
##     so if light 3 was off before a kill, it's still off after restore
##
## Starts with all six on, which also seeds _last_on_states so the very
## first L press (kill) followed by a second (restore) round-trips
## correctly even before any individual key has been touched.

@export var light_paths: Array[NodePath] = []

var _lights: Array[Light3D] = []
var _on: Array[bool] = []
var _last_on_states: Array[bool] = []


func _ready() -> void:
	for path in light_paths:
		_lights.append(get_node(path))
		_on.append(true)
	_last_on_states = _on.duplicate()
	_apply_all()


func _unhandled_input(event: InputEvent) -> void:
	for i in range(_lights.size()):
		if event.is_action_pressed("toggle_light_%d" % (i + 1)):
			_on[i] = not _on[i]
			_lights[i].visible = _on[i]
			return

	if event.is_action_pressed("toggle_lights"):
		if _on.has(true):
			_last_on_states = _on.duplicate()
			for i in range(_on.size()):
				_on[i] = false
		else:
			_on = _last_on_states.duplicate()
		_apply_all()


func _apply_all() -> void:
	for i in range(_lights.size()):
		_lights[i].visible = _on[i]
