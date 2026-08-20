extends Control
## Permanent, always-visible speed control panel -- lets the pilot
## readjust thruster force/torque at runtime, replacing the old
## temporary debug slider overlay that was removed once movement was
## first tuned. Directly drives the ROV's own exported force/torque
## properties (rov_controller.gd), not a separate copy of the values.
##
## Lateral and vertical share a 0.5-10 range; forward and turn both
## got a wider 0.5-30 range (see the ForwardSlider/TurnSlider nodes)
## for UI consistency -- surge because it's the axis the pilot
## actually travels distance on, turn just to match forward's feel
## even though its underlying yaw_torque doesn't scale 1:1 with the
## slider (see _turn_slider_to_yaw_torque). Current Strength (0-5) and
## Current Direction (0-359, same compass convention as heading) drive
## rov_controller.gd's constant water current force -- 0 strength is a
## no-op, so this stays fully backward compatible with the pre-current
## flight feel. Sag Amount (0.0-0.3) drives tms.gd's
## rope_sag_fraction_of_span directly (see that var's own comment) --
## added so the pilot can sweep the tether's target sag live while
## flying instead of guessing at numbers through code round-trips;
## defaults to 0.1, tms.gd's own pre-existing value, so nothing changes
## until the pilot actually moves it. Tether Payout Speed and Tether
## Reel-In Speed (both 0.5-10, default 5.0, same range/step convention
## as Lateral/Vertical) drive rov_controller.gd's own
## tether_pay_rate_meters_per_sec / tether_reel_rate_meters_per_sec --
## both exported specifically for these sliders (pay-out 2026-07-15,
## reel-in 2026-08-20), consts before, so the live winch rates
## (--rope-test-continuous-payout's own fixed 5 m/s in the headless
## harness is a separate, unrelated constant) can be tuned during play
## instead of only through a code round-trip, same reasoning as Sag
## Amount above. The two are deliberately INDEPENDENT rather than one
## shared "winch speed": paying out and reeling in are separately
## interesting, and holding one fixed while sweeping the other is
## exactly the manipulation the metres-vs-seconds question needs (see
## rov_controller.gd's own declaring comment, and
## TETHER_INVESTIGATION_LOG.md's "M3 RESIDUE" section). Both default to
## 5.0 -- the previous hard-coded value for each -- so flight feel is
## unchanged until a slider is actually moved.
## Deadzone (0.0-0.3, default 0.15) and Curve
## (1.0-3.0, default 1.0) drive GamepadCalibration's own exported
## `deadzone`/`curve` vars directly -- GamepadCalibration is an
## autoload singleton, so it's passed to _wire_slider as `target`
## without a NodePath, unlike _rov/_tms. Those two vars only affect
## GamepadCalibration.get_sway()/get_heave() (lateral/vertical gamepad
## axes) -- get_surge()/get_yaw() keep the original fixed 0.15/linear
## deadzone behavior untouched. Defaults match the old hardcoded
## deadzone value, and GamepadCalibration._read()'s remap is a true
## identity at curve=1.0 (see that function's own comment), so nothing
## on any axis changes until these two sliders are actually moved.
##
## Every slider here has focus_mode = FOCUS_NONE in the scene. Godot's
## built-in ui_left/ui_right/ui_up/ui_down actions carry default
## joypad-axis bindings (left stick X/Y), and a *focused* Slider
## consumes those actions directly to change its own value -- so a
## slider clicked once and left focused would silently get dragged
## around by whichever stick axis happens to double as ui_left/right
## or ui_up/down, independent of what the gamepad code does with that
## axis. That's exactly what was happening to TURN SPEED (yaw reads
## the same raw axis as ui_left/right). Disabling focus is the fix --
## mouse click-and-drag doesn't need focus, so manual adjustment is
## unaffected.

@export var rov_path: NodePath
## TMS reference for the Sag Amount slider -- rope_sag_fraction_of_span
## lives on tms.gd, not rov_controller.gd, so this panel needs a second
## reflection target alongside _rov (see _wire_slider's target
## parameter).
@export var tms_path: NodePath

@export var forward_slider_path: NodePath
@export var lateral_slider_path: NodePath
@export var vertical_slider_path: NodePath
@export var turn_slider_path: NodePath
@export var current_strength_slider_path: NodePath
@export var current_direction_slider_path: NodePath
@export var sag_amount_slider_path: NodePath
@export var tether_payout_slider_path: NodePath
@export var tether_reel_in_slider_path: NodePath
@export var deadzone_slider_path: NodePath
@export var curve_slider_path: NodePath

@export var forward_value_label_path: NodePath
@export var lateral_value_label_path: NodePath
@export var vertical_value_label_path: NodePath
@export var turn_value_label_path: NodePath
@export var current_strength_value_label_path: NodePath
@export var current_direction_value_label_path: NodePath
@export var sag_amount_value_label_path: NodePath
@export var tether_payout_value_label_path: NodePath
@export var tether_reel_in_value_label_path: NodePath
@export var deadzone_value_label_path: NodePath
@export var curve_value_label_path: NodePath

## TurnSlider's displayed range, matching ForwardSlider (see header
## comment above).
const TURN_SLIDER_MIN: float = 0.5
const TURN_SLIDER_MAX: float = 30.0

## yaw_torque's actual physics-sensible range. 4.3 on the slider (its
## configured default in the scene) maps to ~0.0496 here, matching
## rov_controller.gd's own yaw_torque default of 0.05.
const YAW_TORQUE_MIN: float = 0.02
const YAW_TORQUE_MAX: float = 0.25

var _rov: Node
var _tms: Node


func _ready() -> void:
	_rov = get_node(rov_path)
	_tms = get_node(tms_path)
	## Starts hidden -- toggle_speed_control_panel (F8, see
	## _unhandled_input below) shows/hides it. Purely visual: every
	## slider wired below keeps driving its target's live property via
	## its own value_changed connection regardless of this node's
	## `visible` state, since CanvasItem visibility only affects
	## drawing/mouse-targeted GUI input, not signal delivery or
	## _unhandled_input processing.
	visible = false

	_wire_slider(_rov, forward_slider_path, forward_value_label_path, "FORWARD SPEED", "surge_force", 1)
	_wire_slider(_rov, lateral_slider_path, lateral_value_label_path, "LATERAL SPEED", "sway_force", 1)
	_wire_slider(_rov, vertical_slider_path, vertical_value_label_path, "VERTICAL SPEED", "heave_force", 1)
	_wire_turn_slider(turn_slider_path, turn_value_label_path)
	_wire_slider(_rov, current_strength_slider_path, current_strength_value_label_path, "CURRENT STRENGTH", "current_strength", 1)
	_wire_slider(_rov, current_direction_slider_path, current_direction_value_label_path, "CURRENT DIRECTION", "current_direction_degrees", 0)
	_wire_slider(_tms, sag_amount_slider_path, sag_amount_value_label_path, "SAG AMOUNT", "rope_sag_fraction_of_span", 2)
	_wire_slider(_rov, tether_payout_slider_path, tether_payout_value_label_path, "TETHER PAYOUT SPEED", "tether_pay_rate_meters_per_sec", 1)
	_wire_slider(_rov, tether_reel_in_slider_path, tether_reel_in_value_label_path, "TETHER REEL-IN SPEED", "tether_reel_rate_meters_per_sec", 1)
	_wire_slider(GamepadCalibration, deadzone_slider_path, deadzone_value_label_path, "DEADZONE", "deadzone", 2)
	_wire_slider(GamepadCalibration, curve_slider_path, curve_value_label_path, "CURVE", "curve", 1)


## Same "_unhandled_input + event.is_action_pressed" single-key toggle
## convention as camera_view_toggle.gd's toggle_camera_view (C) --
## toggle_speed_control_panel is bound to F8 in project.godot (F9 is
## already toggle_leg_trace_logging, confirmed no collision).
func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_speed_control_panel"):
		visible = not visible


## target is whichever node actually owns property_name -- _rov for
## every thruster/current property, _tms for rope_sag_fraction_of_span
## (rope_sag_fraction_of_span lives on tms.gd since sag is a rope-
## simulation property, not a vehicle one).
func _wire_slider(target: Object, slider_path: NodePath, label_path: NodePath, prefix: String, property_name: String, decimals: int) -> void:
	var slider: HSlider = get_node(slider_path)
	var label: Label = get_node(label_path)
	var format: String = "%s: %." + str(decimals) + "f"

	# Range clamps out-of-bounds values silently; write the (possibly
	# clamped) result back so target's actual property always matches
	# what the slider displays, even if its stored default sits outside
	# this particular slider's configured range.
	slider.value = target.get(property_name)
	target.set(property_name, slider.value)
	label.text = format % [prefix, slider.value]

	slider.value_changed.connect(func(v: float) -> void:
		target.set(property_name, v)
		label.text = format % [prefix, v]
	)


## Turn is wired separately from _wire_slider: its slider displays and
## ranges like FORWARD SPEED (0.5-30, matched for a consistent feel),
## but that raw value can't be written to yaw_torque directly -- yaw
## needs to stay in a much smaller, physics-sensible range, since
## rotation is far more sensitive to yaw_torque than the linear forces
## are to their own values. _turn_slider_to_yaw_torque scales one to
## the other; the label still shows the slider's own 0.5-30 value, not
## yaw_torque, so it reads the same way FORWARD SPEED does.
func _wire_turn_slider(slider_path: NodePath, label_path: NodePath) -> void:
	var slider: HSlider = get_node(slider_path)
	var label: Label = get_node(label_path)
	var format: String = "TURN SPEED: %.1f"

	_rov.set("yaw_torque", _turn_slider_to_yaw_torque(slider.value))
	label.text = format % slider.value

	slider.value_changed.connect(func(v: float) -> void:
		_rov.set("yaw_torque", _turn_slider_to_yaw_torque(v))
		label.text = format % v
	)


func _turn_slider_to_yaw_torque(slider_value: float) -> float:
	var t: float = (slider_value - TURN_SLIDER_MIN) / (TURN_SLIDER_MAX - TURN_SLIDER_MIN)
	return lerpf(YAW_TORQUE_MIN, YAW_TORQUE_MAX, t)
