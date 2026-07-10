extends Node
## Headless-only diagnostic: reproduces a specific pilot bug report
## (2026-07-10) end to end through the project's REAL input/physics
## pipeline, not through the more synthetic state-setting
## DebugRopeTest/DebugTetherTest harnesses use (_rov.set(), direct
## RovState.tether_length_meters assignment). Report: pilot engaged
## Position Hold at a fixed distance from the TMS, paid tether out to
## 271.3m, then flew closer (growing real slack further) while varying
## water current 0-5.0 and its direction -- and the tether rendered as
## a perfectly straight line with zero visible curve throughout,
## directly contradicting DebugRopeTest's own findings that sag scales
## correctly at comparable distances/slack. This script drives that
## exact sequence via Input.action_press (tether_pay_out, move_forward
## -- same mechanism a held key/trigger produces), RovState.
## toggle_position_hold() (the same function rov_controller.gd's own
## _unhandled_input handler calls for that action -- Input.action_press
## only drives *polled* is_action_pressed() actions, not the
## edge-triggered event dispatch toggle actions rely on, so this is the
## direct equivalent rather than a shortcut), and the ACTUAL
## CurrentStrengthSlider/CurrentDirectionSlider nodes in the HUD (so
## current changes go through speed_control_panel.gd's real
## value_changed signal handler, not straight to rov_controller.gd's
## exported property). Run alongside --tether-debug to get tms.gd's
## own per-second target_sag/max_smooth_slack/vertical-spread readout
## throughout this exact sequence. Total no-op unless --live-repro-test
## is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --fixed-fps 240 --path . -- --live-repro-test --tether-debug

const START_OFFSET: Vector3 = Vector3(20.0, -5.0, 0.0)
const PAYOUT_TARGET_METERS: float = 265.0
const PAYOUT_TIMEOUT_SECONDS: float = 120.0
const APPROACH_SECONDS: float = 30.0
const LOG_INTERVAL_SECONDS: float = 1.0

enum Phase { SETUP, PAYOUT, APPROACH, DONE }

var _active: bool = false
var _rov: RigidBody3D
var _tms: Node3D
var _current_strength_slider: HSlider
var _current_direction_slider: HSlider
var _phase: int = Phase.SETUP
var _elapsed: float = 0.0
var _phase_elapsed: float = 0.0
var _next_log: float = 0.0
var _current_bumped: bool = false


func _ready() -> void:
	_active = "--live-repro-test" in OS.get_cmdline_user_args()
	set_physics_process(_active)


func _physics_process(delta: float) -> void:
	if _rov == null:
		## Autoloads come up before the main scene -- keep polling
		## instead of resolving this in _ready() (same pattern
		## _debug_tether_test.gd/_debug_rope_test.gd already use).
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")
		var speed_panel: Control = main.get_node("HUD/Control/SpeedControlPanel")
		_current_strength_slider = speed_panel.get_node("CurrentStrengthSlider")
		_current_direction_slider = speed_panel.get_node("CurrentDirectionSlider")

	match _phase:
		Phase.SETUP:
			_run_setup()
		Phase.PAYOUT:
			_run_payout(delta)
		Phase.APPROACH:
			_run_approach(delta)
		Phase.DONE:
			pass


func _run_setup() -> void:
	RovState.undock()
	_rov.freeze = false
	_rov.global_position = _tms.global_position + START_OFFSET
	_rov.linear_velocity = Vector3.ZERO
	_rov.angular_velocity = Vector3.ZERO
	## Faces the ROV at the TMS so holding move_forward later (the
	## "fly closer" phase) actually closes the distance, the same way
	## a pilot pointing their nose at the cage and pushing the stick
	## forward would.
	_rov.look_at(_tms.global_position, Vector3.UP)
	RovState.tether_length_meters = START_OFFSET.length()
	RovState.toggle_position_hold(_rov.global_position)
	_current_strength_slider.value = 0.0
	_current_direction_slider.value = 0.0
	print("[LIVE_REPRO] SETUP start_distance=%.2f position_hold_enabled=%s" % [START_OFFSET.length(), RovState.position_hold_enabled])

	## Real held input -- tether_length_meters is never written
	## directly from here on.
	Input.action_press("tether_pay_out")
	_phase = Phase.PAYOUT
	_phase_elapsed = 0.0


func _run_payout(delta: float) -> void:
	_elapsed += delta
	_phase_elapsed += delta
	_maybe_log("PAYOUT")

	if RovState.tether_length_meters >= PAYOUT_TARGET_METERS or _phase_elapsed >= PAYOUT_TIMEOUT_SECONDS:
		Input.action_release("tether_pay_out")
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[LIVE_REPRO] PAYOUT_DONE t=%.1fs tether_length=%.2f distance=%.2f timed_out=%s" % [
			_elapsed, RovState.tether_length_meters, distance, _phase_elapsed >= PAYOUT_TIMEOUT_SECONDS,
		])
		## Real held input toward the anchor -- Position Hold's own
		## override/re-lock branch (rov_controller.gd's
		## _apply_position_hold) only steps aside once surge_input
		## clears AUTO_HOLD_INPUT_DEADZONE, which is exactly what this
		## drives, same as a pilot's own stick/key would.
		Input.action_press("move_forward")
		## Matches the pilot's report: current varied from 0 up to
		## 5.0, direction changed too -- driven through the ACTUAL
		## slider nodes so this exercises speed_control_panel.gd's
		## real value_changed handler, not a direct property poke.
		_current_strength_slider.value = 2.5
		_current_direction_slider.value = 45.0
		print("[LIVE_REPRO] CURRENT_CHANGE t=%.1fs strength=%.2f direction=%.1f" % [_elapsed, _current_strength_slider.value, _current_direction_slider.value])
		_phase = Phase.APPROACH
		_phase_elapsed = 0.0


func _run_approach(delta: float) -> void:
	_elapsed += delta
	_phase_elapsed += delta
	_maybe_log("APPROACH")

	## Halfway through the approach, swap to max current strength and a
	## different direction -- proves the readout reacts live to a
	## slider change mid-flight, not just at scene start, matching the
	## report's "current strength varied ... and direction changed too."
	if not _current_bumped and _phase_elapsed >= APPROACH_SECONDS * 0.5:
		_current_bumped = true
		_current_strength_slider.value = 5.0
		_current_direction_slider.value = 200.0
		print("[LIVE_REPRO] CURRENT_CHANGE t=%.1fs strength=%.2f direction=%.1f" % [_elapsed, _current_strength_slider.value, _current_direction_slider.value])

	if _phase_elapsed >= APPROACH_SECONDS:
		Input.action_release("move_forward")
		_current_strength_slider.value = 0.0
		var distance: float = _rov.global_position.distance_to(_tms.global_position)
		print("[LIVE_REPRO] RESULT=DONE t=%.1fs final_distance=%.2f final_tether_length=%.2f final_slack=%.2f" % [
			_elapsed, distance, RovState.tether_length_meters, RovState.tether_length_meters - distance,
		])
		_phase = Phase.DONE
		get_tree().quit()


func _maybe_log(phase_name: String) -> void:
	if _elapsed < _next_log:
		return
	_next_log += LOG_INTERVAL_SECONDS
	var distance: float = _rov.global_position.distance_to(_tms.global_position)
	print("[LIVE_REPRO] phase=%s t=%.1fs distance=%.2f tether_length=%.2f real_slack=%.2f position_hold_enabled=%s current_strength=%.2f current_dir=%.1f" % [
		phase_name, _elapsed, distance, RovState.tether_length_meters, RovState.tether_length_meters - distance,
		RovState.position_hold_enabled, _current_strength_slider.value, _current_direction_slider.value,
	])
