extends Node
## Gamepad axis mapping for this ROV's controller.
##
## The four movement axes below now default to indices CONFIRMED by a
## standalone diagnostic (axis_calibration_test.py, run completely
## outside Godot against the raw pygame joystick API -- not derived
## from in-game guessing):
##   Left stick  X (yaw)   -> axis 0, positive = right
##   Left stick  Y (heave) -> axis 1, positive = backward
##   Right stick X (sway)  -> axis 2, positive = right
##   Right stick Y (surge) -> axis 3, positive = backward
## The controller must be in ANALOG mode (Mode LED lit) for the right
## stick to report anything at all -- that's a hardware behavior of
## this pad, not a bug (see _check_mode_led_warning below).
##
## These are DEFAULTS, not a guarantee -- this controller has no
## recognized SDL gamepad mapping (Input.is_joy_known() == false, see
## _debug_gamepad_display.gd), so a different unit, or a different
## controller entirely, could still report axes differently. The old
## "detect largest range" runtime auto-calibration is kept as a manual
## fallback/override (press "0", the recalibrate_gamepad action) for
## exactly that case, but it no longer runs automatically at startup
## now that this hardware's real mapping is known.
##
## rov_controller.gd reads gamepad movement through get_surge() /
## get_sway() / get_heave() / get_yaw() below rather than through the
## static InputMap axis bindings. Keyboard movement is untouched --
## it still goes through the normal move_forward/move_back/etc.
## actions and Input.get_axis(), unaffected by any of this.
##
## Button reservations (see project.godot for the ones actually
## wired up):
##   Button 0/1/2/3 (all 4 face buttons) -> Position/Depth/Heading/
##     Altitude Hold toggles.
##   Button 4 (L1) -> interact/inspect (valve/bolt toggle).
##   Button 6 (L2) -> tether reel-in (hold).
##   Button 7 (R2) -> tether pay-out (hold).
##   Button 5 (R1) -> undock from the TMS (only takes effect while
##     docked).
##   The D-pad (reports as hat 0, not buttons -- up=(0,1), down=(0,-1),
##     left=(-1,0), right=(1,0)) -> RESERVED for future functions
##     (manipulator arm, camera cycle, etc.). No behavior yet.
## Lights (keys 1-6, master L) remain keyboard-only by design, not
## mapped to the gamepad at all.

signal calibration_finished

enum Step { RIGHT_Y, RIGHT_X, LEFT_Y, LEFT_X, DONE }

const AXIS_COUNT: int = 8
const BUTTON_COUNT: int = 21
const PRESS_THRESHOLD: float = 0.5
const RELEASE_THRESHOLD: float = 0.2
## Below this (sign-corrected) value, treat the stick as at rest --
## matches the deadzone the old static InputMap axis bindings used, so
## idle jitter doesn't drive thrust. Also used as _read()'s default
## deadzone/curve for get_surge()/get_yaw() (explicitly, see those
## functions) and by _check_mode_led_warning/_other_input_active,
## which must NOT track the tunable `deadzone` export below -- the
## pilot tuning lateral/vertical feel shouldn't change Mode-LED
## warning sensitivity.
const DEADZONE: float = 0.15

## Tunable deadzone/curve for get_sway()/get_heave() only, wired to the
## SPEED CONTROLS panel's DEADZONE/CURVE sliders. Pilot-confirmed
## baseline feel (tighter deadzone, softer center via curve > 1.0 --
## see _read()'s own comment for what curve actually does) -- no longer
## the pass-through-identical DEADZONE/1.0 defaults from before this
## baseline was tuned; DEADZONE above (used by _check_mode_led_warning)
## stays at its own original 0.15 regardless of these.
@export var deadzone: float = 0.03
@export var curve: float = 2.5

const STEP_PROMPTS: Dictionary = {
	Step.RIGHT_Y: "Push RIGHT stick FORWARD, then release.",
	Step.RIGHT_X: "Push RIGHT stick RIGHT, then release.",
	Step.LEFT_Y: "Push LEFT stick FORWARD, then release.",
	Step.LEFT_X: "Push LEFT stick RIGHT, then release.",
}

## How long the right stick has to report zero movement, while some
## other input is active, before we suspect the Mode LED isn't lit
## rather than the pilot just not touching that stick right now.
const MODE_WARNING_SECONDS: float = 1.0

var active: bool = false
var prompt_text: String = ""

## Set while _check_mode_led_warning's condition holds -- read by
## gamepad_calibration_display.gd to show it on screen. Empty string
## when there's nothing to warn about.
var mode_warning: String = ""

var _step: Step = Step.DONE
var _armed_axis: int = -1
var _right_stick_silent_time: float = 0.0
var _mode_warning_active: bool = false

## Confirmed defaults for this controller (see header comment). -1
## would mean "uncalibrated" (falls back to 0.0 from every get_*()
## below) -- only reachable now via a manual recalibration that gets
## interrupted, since these no longer start at -1.
var _right_y_axis: int = 3
var _right_y_sign: float = -1.0
var _right_x_axis: int = 2
var _right_x_sign: float = 1.0
var _left_y_axis: int = 1
var _left_y_sign: float = -1.0
var _left_x_axis: int = 0
var _left_x_sign: float = 1.0


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("recalibrate_gamepad"):
		start_calibration()


## Manual override/fallback for hardware other than the one this
## script's defaults were confirmed against -- no longer runs
## automatically at startup.
func start_calibration() -> void:
	if Input.get_connected_joypads().is_empty():
		return
	active = true
	_step = Step.RIGHT_Y
	_armed_axis = -1
	prompt_text = STEP_PROMPTS[_step]


func _process(delta: float) -> void:
	if active:
		_process_calibration_step()
	_check_mode_led_warning(delta)


func _process_calibration_step() -> void:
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
## Explicitly passes the fixed DEADZONE/linear-curve values -- surge is
## not affected by the tunable deadzone/curve exports above.
func get_surge() -> float:
	return _read(_right_y_axis, _right_y_sign, DEADZONE, 1.0)


## Positive = right. Uses the tunable deadzone/curve exports.
func get_sway() -> float:
	return _read(_right_x_axis, _right_x_sign, deadzone, curve)


## Positive = up -- inverted from the "push forward" calibration
## reference, matching the ROV-pilot heave convention (push the left
## stick away from you = descend, pull it toward you = ascend). Uses
## the tunable deadzone/curve exports.
func get_heave() -> float:
	return -_read(_left_y_axis, _left_y_sign, deadzone, curve)


## Positive = right (yaw right). Explicitly passes the fixed
## DEADZONE/linear-curve values -- yaw is not affected by the tunable
## deadzone/curve exports above.
func get_yaw() -> float:
	return _read(_left_x_axis, _left_x_sign, DEADZONE, 1.0)


## deadzone_value/curve_value default to the original hardcoded
## DEADZONE/linear behavior for any caller that doesn't pass them.
## Below deadzone_value the stick reads as exactly at rest; above it,
## remap's output range is anchored to [deadzone_value, 1.0] -- the
## SAME as its input range -- so at curve_value=1.0 this remap is a
## true identity (output == input) for any deadzone_value, matching
## the old raw-passthrough behavior exactly rather than rescaling the
## post-deadzone travel to fill 0..1. curve_value != 1.0 is what
## actually reshapes the response (pow bends the curve within that
## same anchored range); curve_value=1.0 always stays a no-op.
func _read(axis: int, reference_sign: float, deadzone_value: float = DEADZONE, curve_value: float = 1.0) -> float:
	if axis < 0:
		return 0.0
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		return 0.0
	var value: float = Input.get_joy_axis(joypads[0], axis) * reference_sign
	if absf(value) < deadzone_value:
		return 0.0
	return signf(value) * pow(remap(absf(value), deadzone_value, 1.0, deadzone_value, 1.0), curve_value)


## Confirmed hardware behavior: this pad only reports right-stick
## movement while in analog mode (Mode LED lit) -- in digital mode the
## right stick's axes stay at 0 no matter how it's moved. If the right
## stick's two calibrated axes both stay silent for a full second
## while *something else* on the pad is clearly active (left stick or
## any button), that's a strong sign the pilot is trying to fly with
## the Mode LED off rather than simply not touching that stick.
func _check_mode_led_warning(delta: float) -> void:
	var joypads: Array = Input.get_connected_joypads()
	if joypads.is_empty():
		_right_stick_silent_time = 0.0
		_mode_warning_active = false
		mode_warning = ""
		return
	var device: int = joypads[0]

	var right_silent: bool = (
		absf(Input.get_joy_axis(device, _right_x_axis)) < DEADZONE
		and absf(Input.get_joy_axis(device, _right_y_axis)) < DEADZONE
	)

	if right_silent and _other_input_active(device):
		_right_stick_silent_time += delta
	else:
		_right_stick_silent_time = 0.0

	var should_warn: bool = _right_stick_silent_time > MODE_WARNING_SECONDS
	if should_warn and not _mode_warning_active:
		mode_warning = "Right stick reports no movement -- check the controller's Mode LED is lit (analog mode required)."
		print("[GAMEPAD] " + mode_warning)
	elif not should_warn:
		mode_warning = ""
	_mode_warning_active = should_warn


func _other_input_active(device: int) -> bool:
	if absf(Input.get_joy_axis(device, _left_x_axis)) > DEADZONE:
		return true
	if absf(Input.get_joy_axis(device, _left_y_axis)) > DEADZONE:
		return true
	for button in range(BUTTON_COUNT):
		if Input.is_joy_button_pressed(device, button):
			return true
	return false
