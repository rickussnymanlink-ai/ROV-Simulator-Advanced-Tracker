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

## --live-repro-test-sag-fraction=X: sets the SagAmountSlider (the real
## UI node speed_control_panel.gd wires to tms.gd's
## rope_sag_fraction_of_span) to X at setup, so a zigzag reported at a
## specific SAG AMOUNT setting can be reproduced through an actually
## MOVING ROV (changing distance/direction every frame) instead of only
## DebugRopeTest's frozen-offset scenarios, which don't exercise the
## reseed-on-slack-growth path (see ROPE_RESEED_SLACK_DELTA_METERS)
## anywhere near as often as real flight does. -1.0 means "leave
## tms.gd's own default (0.1) alone."
var _sag_fraction_override: float = -1.0

var _active: bool = false
var _rov: RigidBody3D
var _tms: Node3D
var _current_strength_slider: HSlider
var _current_direction_slider: HSlider
var _sag_amount_slider: HSlider
var _phase: int = Phase.SETUP
var _elapsed: float = 0.0
var _phase_elapsed: float = 0.0
var _next_log: float = 0.0
var _current_bumped: bool = false
var _max_kink_angle_seen: float = 0.0
var _max_kinks_over_20deg_seen: int = 0


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg == "--live-repro-test":
			_active = true
		elif arg.begins_with("--live-repro-test-sag-fraction="):
			_sag_fraction_override = float(arg.substr(len("--live-repro-test-sag-fraction=")))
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
		_sag_amount_slider = speed_panel.get_node("SagAmountSlider")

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
	if _sag_fraction_override >= 0.0:
		_sag_amount_slider.value = _sag_fraction_override
	print("[LIVE_REPRO] SETUP start_distance=%.2f position_hold_enabled=%s sag_amount=%.2f" % [START_OFFSET.length(), RovState.position_hold_enabled, _sag_amount_slider.value])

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
		print("[LIVE_REPRO] RESULT=DONE t=%.1fs final_distance=%.2f final_tether_length=%.2f final_slack=%.2f max_kink_angle_seen=%.1f max_kinks_over_20deg_seen=%d" % [
			_elapsed, distance, RovState.tether_length_meters, RovState.tether_length_meters - distance,
			_max_kink_angle_seen, _max_kinks_over_20deg_seen,
		])
		_phase = Phase.DONE
		get_tree().quit()


func _maybe_log(phase_name: String) -> void:
	if _elapsed < _next_log:
		return
	_next_log += LOG_INTERVAL_SECONDS
	var distance: float = _rov.global_position.distance_to(_tms.global_position)

	## Same kink-angle metric _debug_rope_test.gd uses -- computed here
	## too since this harness moves the ROV every frame (changing
	## distance/direction continuously), unlike DebugRopeTest's frozen
	## offset, which is the scenario the reported zigzag needs to be
	## checked against.
	var points: PackedVector3Array = _tms.get("_rope_points")
	var max_kink_angle_deg: float = 0.0
	var kinks_over_20deg: int = 0
	for i in range(1, points.size() - 1):
		var seg_in: Vector3 = points[i] - points[i - 1]
		var seg_out: Vector3 = points[i + 1] - points[i]
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		var angle_deg: float = rad_to_deg(seg_in.angle_to(seg_out))
		max_kink_angle_deg = maxf(max_kink_angle_deg, angle_deg)
		if angle_deg > 20.0:
			kinks_over_20deg += 1
	_max_kink_angle_seen = maxf(_max_kink_angle_seen, max_kink_angle_deg)
	_max_kinks_over_20deg_seen = maxi(_max_kinks_over_20deg_seen, kinks_over_20deg)

	print("[LIVE_REPRO] phase=%s t=%.1fs distance=%.2f tether_length=%.2f real_slack=%.2f position_hold_enabled=%s current_strength=%.2f current_dir=%.1f sag_amount=%.2f max_kink_angle_deg=%.1f kinks_over_20deg=%d" % [
		phase_name, _elapsed, distance, RovState.tether_length_meters, RovState.tether_length_meters - distance,
		RovState.position_hold_enabled, _current_strength_slider.value, _current_direction_slider.value,
		_sag_amount_slider.value, max_kink_angle_deg, kinks_over_20deg,
	])
