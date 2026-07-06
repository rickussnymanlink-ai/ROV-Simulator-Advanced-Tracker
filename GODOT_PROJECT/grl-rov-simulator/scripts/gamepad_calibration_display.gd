extends Label
## Shows the live calibration prompt from the GamepadCalibration
## autoload -- hidden entirely once calibration finishes (or if no
## gamepad was connected to begin with). Press "0" any time to
## re-run calibration (e.g. after toggling the controller's Mode
## switch), handled by GamepadCalibration itself.

func _process(_delta: float) -> void:
	visible = GamepadCalibration.active
	if visible:
		text = "[GAMEPAD CALIBRATION] " + GamepadCalibration.prompt_text
