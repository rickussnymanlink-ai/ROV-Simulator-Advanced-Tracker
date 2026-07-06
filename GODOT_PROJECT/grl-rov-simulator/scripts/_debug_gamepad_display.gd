extends Label
## TEMPORARY DEBUG DISPLAY -- remove this node/script once the
## controller's actual axis/button numbering has been confirmed to
## match the InputMap bindings in project.godot.
##
## Those bindings assume Godot's standard SDL-mapped "Xbox-style"
## joypad abstraction: axis 0/1 = left stick X/Y, axis 2/3 = right
## stick X/Y, axis 4/5 = left/right trigger; button 0-3 = A/B/X/Y
## (Cross/Circle/Square/Triangle on a PlayStation-shaped pad), 4 =
## Back/Select, 6 = Start, 7/8 = L3/R3 (stick clicks), 9/10 = L1/R1,
## 11-14 = D-pad Up/Down/Left/Right. A generic/unbranded USB pad isn't
## guaranteed to match that layout -- push each stick to its extremes
## and press each button while watching this readout to confirm (or
## find and correct) which physical control produces which index.

const AXIS_COUNT: int = 6
const BUTTON_COUNT: int = 21


func _process(_delta: float) -> void:
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		text = "[GAMEPAD DEBUG] No joypad connected."
		return

	var device: int = joypads[0]
	var lines: PackedStringArray = []
	lines.append("[GAMEPAD DEBUG] Device %d: %s" % [device, Input.get_joy_name(device)])

	var axis_parts: PackedStringArray = []
	for axis in range(AXIS_COUNT):
		axis_parts.append("A%d=%+.2f" % [axis, Input.get_joy_axis(device, axis)])
	lines.append("Axes -- " + " ".join(axis_parts))

	var pressed_buttons: PackedStringArray = []
	for button in range(BUTTON_COUNT):
		if Input.is_joy_button_pressed(device, button):
			pressed_buttons.append(str(button))
	var pressed_text: String = ", ".join(pressed_buttons) if not pressed_buttons.is_empty() else "(none)"
	lines.append("Buttons pressed -- " + pressed_text)

	text = "\n".join(lines)
