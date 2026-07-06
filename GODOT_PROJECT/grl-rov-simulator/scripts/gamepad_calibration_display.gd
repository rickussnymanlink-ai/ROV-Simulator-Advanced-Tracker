extends Label
## Shows either the live calibration prompt or the Mode-LED warning
## from the GamepadCalibration autoload -- hidden entirely when
## neither applies (no gamepad connected, not calibrating, and the
## right stick is responding normally). Press "0" any time to re-run
## calibration (e.g. after toggling the controller's Mode switch or to
## calibrate a different controller), handled by GamepadCalibration
## itself.

func _process(_delta: float) -> void:
	if GamepadCalibration.active:
		visible = true
		text = "[GAMEPAD CALIBRATION] " + GamepadCalibration.prompt_text
	elif GamepadCalibration.mode_warning != "":
		visible = true
		text = "[GAMEPAD WARNING] " + GamepadCalibration.mode_warning
	else:
		visible = false
