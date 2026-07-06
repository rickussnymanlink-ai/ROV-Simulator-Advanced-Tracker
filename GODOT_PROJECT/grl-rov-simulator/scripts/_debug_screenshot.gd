extends Node
## Headless-friendly screenshot capture for automated visual verification.
## Launch with, e.g.:
##   Godot.exe --path . -- --screenshot=out.png --quit-after=30
## Waits the given frame count for the scene to settle, saves the
## viewport as a PNG to the given path, then quits -- lets automated
## test runs confirm HUD layout visually without a human at the window.

var _screenshot_path: String = ""
var _quit_after_frames: int = 30
var _frame_count: int = 0


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--screenshot="):
			_screenshot_path = arg.substr(len("--screenshot="))
		elif arg.begins_with("--quit-after="):
			_quit_after_frames = int(arg.substr(len("--quit-after=")))
	if _screenshot_path.is_empty():
		set_process(false)


func _process(_delta: float) -> void:
	_frame_count += 1
	if _frame_count < _quit_after_frames:
		return
	var image: Image = get_viewport().get_texture().get_image()
	image.save_png(_screenshot_path)
	get_tree().quit()
