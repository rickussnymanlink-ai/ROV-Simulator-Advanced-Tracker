extends Control
## Permanent, always-visible speed control panel -- lets the pilot
## readjust thruster force/torque at runtime, replacing the old
## temporary debug slider overlay that was removed once movement was
## first tuned. Directly drives the ROV's own exported force/torque
## properties (rov_controller.gd), not a separate copy of the values.
##
## Lateral and vertical share a 0.5-10 range; forward got a wider
## 0.5-30 (see the ForwardSlider node) for faster transit speeds, since
## surge is the axis the pilot actually travels distance on. Turn is on
## its own much finer 0.00-0.10 range (see the TurnSlider node) since
## rotation is far more sensitive to yaw_torque than the linear forces
## are to their own values -- small yaw_torque changes produce
## noticeably different turn rates. Each slider's label decimal
## precision follows its own range (1 place for the linear three, 2 for
## turn, since a step of 0.005 needs the extra digit to read cleanly).
##
## Current Strength (0-5) and Current Direction (0-359, same compass
## convention as heading) drive rov_controller.gd's constant water
## current force -- 0 strength is a no-op, so this stays fully
## backward compatible with the pre-current flight feel.

@export var rov_path: NodePath

@export var forward_slider_path: NodePath
@export var lateral_slider_path: NodePath
@export var vertical_slider_path: NodePath
@export var turn_slider_path: NodePath
@export var current_strength_slider_path: NodePath
@export var current_direction_slider_path: NodePath

@export var forward_value_label_path: NodePath
@export var lateral_value_label_path: NodePath
@export var vertical_value_label_path: NodePath
@export var turn_value_label_path: NodePath
@export var current_strength_value_label_path: NodePath
@export var current_direction_value_label_path: NodePath

var _rov: Node


func _ready() -> void:
	_rov = get_node(rov_path)

	_wire_slider(forward_slider_path, forward_value_label_path, "FORWARD SPEED", "surge_force", 1)
	_wire_slider(lateral_slider_path, lateral_value_label_path, "LATERAL SPEED", "sway_force", 1)
	_wire_slider(vertical_slider_path, vertical_value_label_path, "VERTICAL SPEED", "heave_force", 1)
	_wire_slider(turn_slider_path, turn_value_label_path, "TURN SPEED", "yaw_torque", 2)
	_wire_slider(current_strength_slider_path, current_strength_value_label_path, "CURRENT STRENGTH", "current_strength", 1)
	_wire_slider(current_direction_slider_path, current_direction_value_label_path, "CURRENT DIRECTION", "current_direction_degrees", 0)


func _wire_slider(slider_path: NodePath, label_path: NodePath, prefix: String, property_name: String, decimals: int) -> void:
	var slider: HSlider = get_node(slider_path)
	var label: Label = get_node(label_path)
	var format: String = "%s: %." + str(decimals) + "f"

	# Range clamps out-of-bounds values silently; write the (possibly
	# clamped) result back so the ROV's actual property always matches
	# what the slider displays, even if its stored default sits outside
	# this particular slider's configured range.
	slider.value = _rov.get(property_name)
	_rov.set(property_name, slider.value)
	label.text = format % [prefix, slider.value]

	slider.value_changed.connect(func(v: float) -> void:
		_rov.set(property_name, v)
		label.text = format % [prefix, v]
	)
