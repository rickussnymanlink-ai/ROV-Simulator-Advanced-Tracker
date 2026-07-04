extends Control
## Permanent, always-visible speed control panel -- lets the pilot
## readjust thruster force/torque at runtime, replacing the old
## temporary debug slider overlay that was removed once movement was
## first tuned. Directly drives the ROV's own exported force/torque
## properties (rov_controller.gd), not a separate copy of the values.
##
## All four sliders share a 0.5-10 range even though yaw_torque and the
## three linear forces aren't the same units -- the range was chosen so
## it brackets the tuned defaults we locked in (10.0 for surge/sway/heave,
## 0.5 for yaw), not because they're dimensionally comparable.

@export var rov_path: NodePath

@export var forward_slider_path: NodePath
@export var lateral_slider_path: NodePath
@export var vertical_slider_path: NodePath
@export var turn_slider_path: NodePath

@export var forward_value_label_path: NodePath
@export var lateral_value_label_path: NodePath
@export var vertical_value_label_path: NodePath
@export var turn_value_label_path: NodePath

var _rov: Node


func _ready() -> void:
	_rov = get_node(rov_path)

	_wire_slider(forward_slider_path, forward_value_label_path, "FORWARD SPEED", "surge_force")
	_wire_slider(lateral_slider_path, lateral_value_label_path, "LATERAL SPEED", "sway_force")
	_wire_slider(vertical_slider_path, vertical_value_label_path, "VERTICAL SPEED", "heave_force")
	_wire_slider(turn_slider_path, turn_value_label_path, "TURN SPEED", "yaw_torque")


func _wire_slider(slider_path: NodePath, label_path: NodePath, prefix: String, property_name: String) -> void:
	var slider: HSlider = get_node(slider_path)
	var label: Label = get_node(label_path)

	slider.value = _rov.get(property_name)
	label.text = "%s: %.1f" % [prefix, slider.value]

	slider.value_changed.connect(func(v: float) -> void:
		_rov.set(property_name, v)
		label.text = "%s: %.1f" % [prefix, v]
	)
