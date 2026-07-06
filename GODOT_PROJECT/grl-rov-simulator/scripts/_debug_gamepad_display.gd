extends Label
## TEMPORARY DEBUG DISPLAY -- remove this node/script once the
## controller's actual axis/button numbering has been confirmed to
## match the InputMap bindings in project.godot.
##
## The connected test unit (VID 0079 / PID 0006, a very common
## unbranded "12-button" PlayStation-shaped USB pad) came back with
## Input.is_joy_known() == false, meaning Godot has no SDL gamepad-DB
## entry for it and is NOT applying its usual Xbox-style abstraction --
## axis/button indices are raw hardware values, not remapped.
##
## Finalized gamepad mapping (project.godot):
##   Axis 0/1 = left stick X/Y (yaw / heave, heave inverted -- see
##   rov_controller.gd), axis 2/3 = right stick X/Y (lateral / surge).
##   Button 0/1/2 = face buttons -> Position/Depth/Heading Hold.
##   Button 4 (L1) = interact (valve/bolt toggle).
##   Everything else (face button 3, R1, L2, R2, L3, R3, Select,
##   Start, D-pad) is intentionally left UNBOUND, reserved for future
##   functions (camera cycle, manipulator arm, etc.). Lights (1-6 and
##   master) are keyboard-only by design, not on the gamepad at all.
##
## Push each stick to its extremes and press each button while
## watching this readout to confirm which physical control produces
## which index still matches the above.

const AXIS_COUNT: int = 6
const BUTTON_COUNT: int = 21


func _process(_delta: float) -> void:
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		text = "[GAMEPAD DEBUG] No joypad connected."
		return

	var device: int = joypads[0]
	var lines: PackedStringArray = []
	## is_joy_known: whether Godot has a recognized SDL gamepad mapping
	## for this exact device. When false, the standard Xbox-style
	## abstraction (named A/B/X/Y, L1/R1, trigger axes, etc.) does NOT
	## apply -- axis/button indices below are raw hardware values, not
	## remapped, so they may not match the assumptions the InputMap
	## bindings in project.godot were built on.
	lines.append("[GAMEPAD DEBUG] Device %d: %s (known mapping: %s)" % [device, Input.get_joy_name(device), "YES" if Input.is_joy_known(device) else "NO -- raw/unmapped, indices below are hardware-raw"])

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
