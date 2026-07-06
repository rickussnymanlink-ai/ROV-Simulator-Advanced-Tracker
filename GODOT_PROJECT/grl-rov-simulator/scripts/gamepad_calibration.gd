extends Node
## Runtime gamepad axis auto-calibration.
##
## This unbranded controller has no recognized SDL gamepad mapping
## (Input.is_joy_known() == false -- see _debug_gamepad_display.gd),
## and its digital/analog Mode switch changes the USB HID report it
## sends, which has been observed to shuffle which raw axis index
## corresponds to which stick between sessions (right stick measured
## on axes 2/3 in one session, 0/1 in the next). Hardcoding axis
## indices in project.godot's InputMap is therefore fragile for this
## specific hardware -- this autoload detects the real mapping live,
## once per session (or on demand via the "recalibrate_gamepad"
## action), instead of assuming it.
##
## rov_controller.gd reads gamepad movement through get_surge() /
## get_sway() / get_heave() / get_yaw() below rather than through the
## static InputMap axis bindings. Keyboard movement is untouched --
## it still goes through the normal move_forward/move_back/etc.
## actions and Input.get_axis(), unaffected by any of this.

signal calibration_finished

enum Step { RIGHT_Y, RIGHT_X, LEFT_Y, LEFT_X, DONE }

const AXIS_COUNT: int = 8
const PRESS_THRESHOLD: float = 0.5
const RELEASE_THRESHOLD: float = 0.2
## Below this (post-calibration, sign-corrected) value, treat the
## stick as at rest -- matches the deadzone the old static InputMap
## axis bindings used, so idle jitter doesn't drive thrust.
const DEADZONE: float = 0.15

const STEP_PROMPTS: Dictionary = {
	Step.RIGHT_Y: "Push RIGHT stick FORWARD, then release.",
	Step.RIGHT_X: "Push RIGHT stick RIGHT, then release.",
	Step.LEFT_Y: "Push LEFT stick FORWARD, then release.",
	Step.LEFT_X: "Push LEFT stick RIGHT, then release.",
}

var active: bool = false
var prompt_text: String = ""

var _step: Step = Step.DONE
var _armed_axis: int = -1

## -1 means "not yet calibrated" (no joypad, or a step was skipped) --
## the corresponding get_*() below returns 0.0 in that case, same as
## if no gamepad were connected at all.
var _right_y_axis: int = -1
var _right_y_sign: float = 1.0
var _right_x_axis: int = -1
var _right_x_sign: float = 1.0
var _left_y_axis: int = -1
var _left_y_sign: float = 1.0
var _left_x_axis: int = -1
var _left_x_sign: float = 1.0


func _ready() -> void:
	if not Input.get_connected_joypads().is_empty():
		start_calibration()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("recalibrate_gamepad"):
		start_calibration()


func start_calibration() -> void:
	if Input.get_connected_joypads().is_empty():
		return
	active = true
	_step = Step.RIGHT_Y
	_armed_axis = -1
	prompt_text = STEP_PROMPTS[_step]


func _process(_delta: float) -> void:
	if not active:
		return
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		active = false
		return
	var device: int = joypads[0]

	## Waiting for the pilot to push past the threshold -- whichever
	## axis crosses it first is recorded, along with the sign it had
	## at that moment (this becomes the "reference sign" used to
	## normalize later readings so the requested direction is always
	## positive, regardless of this axis's raw polarity).
	if _armed_axis == -1:
		for axis in range(AXIS_COUNT):
			var value: float = Input.get_joy_axis(device, axis)
			if absf(value) > PRESS_THRESHOLD:
				_armed_axis = axis
				_store_result(_step, axis, signf(value))
				prompt_text = STEP_PROMPTS[_step] + "  [detected axis %d]" % axis
				break
	else:
		## Waiting for the stick to return to rest before moving on,
		## so one push doesn't bleed into the next step's detection.
		if absf(Input.get_joy_axis(device, _armed_axis)) < RELEASE_THRESHOLD:
			_advance_step()


func _advance_step() -> void:
	_armed_axis = -1
	match _step:
		Step.RIGHT_Y:
			_step = Step.RIGHT_X
		Step.RIGHT_X:
			_step = Step.LEFT_Y
		Step.LEFT_Y:
			_step = Step.LEFT_X
		Step.LEFT_X:
			_step = Step.DONE
	if _step == Step.DONE:
		active = false
		prompt_text = ""
		calibration_finished.emit()
	else:
		prompt_text = STEP_PROMPTS[_step]


func _store_result(step: Step, axis: int, reference_sign: float) -> void:
	match step:
		Step.RIGHT_Y:
			_right_y_axis = axis
			_right_y_sign = reference_sign
		Step.RIGHT_X:
			_right_x_axis = axis
			_right_x_sign = reference_sign
		Step.LEFT_Y:
			_left_y_axis = axis
			_left_y_sign = reference_sign
		Step.LEFT_X:
			_left_x_axis = axis
			_left_x_sign = reference_sign


## Positive = forward. 0.0 if uncalibrated or no gamepad connected.
func get_surge() -> float:
	return _read(_right_y_axis, _right_y_sign)


## Positive = right.
func get_sway() -> float:
	return _read(_right_x_axis, _right_x_sign)


## Positive = up -- inverted from the "push forward" calibration
## reference, matching the ROV-pilot heave convention (push the left
## stick away from you = descend, pull it toward you = ascend).
func get_heave() -> float:
	return -_read(_left_y_axis, _left_y_sign)


## Positive = right (yaw right).
func get_yaw() -> float:
	return _read(_left_x_axis, _left_x_sign)


func _read(axis: int, reference_sign: float) -> float:
	if axis < 0:
		return 0.0
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		return 0.0
	var value: float = Input.get_joy_axis(joypads[0], axis) * reference_sign
	if absf(value) < DEADZONE:
		return 0.0
	return value
