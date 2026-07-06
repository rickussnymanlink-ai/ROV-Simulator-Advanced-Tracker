extends Label
## TEMPORARY RAW INPUT LISTENER/CAPTURE -- pure diagnostic. Reads raw
## joypad state directly (Input.get_joy_axis / Input.is_joy_button_pressed
## on every possible index) and only reports it -- it does NOT read or
## trigger any InputMap action, so nothing here can move the ROV, toggle
## a hold, or interfere with gameplay in any way. Remove this node/script
## once the controller's real axis/button indices have been captured and
## project.godot's bindings updated to match.
##
## HOW TO VIEW:
##  - On screen: this label, in the HUD (yellow text, upper-middle area).
##    Updates every frame with whatever axes are currently past the
##    threshold and whatever buttons are currently held.
##  - Console: Godot's Output panel if running from the editor, or this
##    process's stdout if running from the command line. Every axis
##    crossing +/-0.3 (in either direction, and back to rest) and every
##    button press/release is printed there the instant it happens, so
##    scrolling back gives an exact, ordered log of what fired.
##
## To capture a specific control: watch the console, perform ONE stick
## push or button press, release, then read back which axis/button index
## printed and its value -- the on-screen text only shows the current
## instant, but the console keeps every transition.

const AXIS_COUNT: int = 8
const BUTTON_COUNT: int = 21
const AXIS_THRESHOLD: float = 0.3

var _axis_active: Dictionary = {}
var _button_down: Dictionary = {}


func _process(_delta: float) -> void:
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		text = "[RAW INPUT LISTENER] No joypad connected."
		return

	var device: int = joypads[0]
	var active_axes: PackedStringArray = []

	for axis in range(AXIS_COUNT):
		var value: float = Input.get_joy_axis(device, axis)
		var is_active: bool = absf(value) > AXIS_THRESHOLD
		if is_active:
			active_axes.append("A%d=%+.2f" % [axis, value])
		if is_active != _axis_active.get(axis, false):
			_axis_active[axis] = is_active
			if is_active:
				print("[RAW INPUT] axis %d ACTIVE, value=%+.3f" % [axis, value])
			else:
				print("[RAW INPUT] axis %d back to rest" % axis)

	var pressed_buttons: PackedStringArray = []
	for button in range(BUTTON_COUNT):
		var is_down: bool = Input.is_joy_button_pressed(device, button)
		if is_down:
			pressed_buttons.append(str(button))
		if is_down != _button_down.get(button, false):
			_button_down[button] = is_down
			print("[RAW INPUT] button %d %s" % [button, "PRESSED" if is_down else "released"])

	var lines: PackedStringArray = []
	lines.append("[RAW INPUT LISTENER] Device %d: %s" % [device, Input.get_joy_name(device)])
	lines.append("Active axes (|value| > %.1f): %s" % [AXIS_THRESHOLD, ", ".join(active_axes) if not active_axes.is_empty() else "(none)"])
	lines.append("Buttons held: " + (", ".join(pressed_buttons) if not pressed_buttons.is_empty() else "(none)"))
	text = "\n".join(lines)
