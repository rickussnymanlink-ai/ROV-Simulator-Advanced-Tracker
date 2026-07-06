extends Node
## Single source of truth for ROV state. Other scripts read from here —
## do not duplicate this data locally in the controller or HUD.

var depth_meters: float = 0.0
var heading_degrees: float = 0.0
var altitude_meters: float = 0.0
var tether_out_meters: float = 0.0
var pitch_degrees: float = 0.0
var roll_degrees: float = 0.0

## Cumulative signed tether twist, in full 360-degree turns --
## clockwise-positive, never reset by heading_degrees wrapping through
## 0/360 (see set_heading). Purely a readout for the HUD; nothing here
## enforces a limit.
var turns_accumulated: float = 0.0
var _heading_tracking_initialized: bool = false

var auto_depth_enabled: bool = false
var auto_heading_enabled: bool = false
var auto_altitude_enabled: bool = false
var station_keeping_enabled: bool = false
var position_keeping_enabled: bool = false
var position_hold_enabled: bool = false

var auto_depth_target: float = 0.0
var auto_heading_target: float = 0.0
var auto_altitude_target: float = 0.0
var position_hold_target: Vector3 = Vector3.ZERO

var tms_latched: bool = true
var tms_door_open: bool = false


func set_depth(m: float) -> void:
	depth_meters = m


## Also accumulates turns_accumulated from the shortest-path delta
## against the previous heading -- wrapf gives a signed delta in
## (-180, 180], so a step across the 0/360 boundary (e.g. 359 -> 1)
## comes out as a small +2, not a -358 discontinuity. Negated before
## accumulating: clockwise (yaw_right) measurably *decreases*
## heading_degrees in this project's convention (see the heading-hold
## comment in rov_controller.gd), so a negative wrapped delta is what
## a clockwise turn actually produces here, and turns_accumulated is
## defined clockwise-positive.
func set_heading(deg: float) -> void:
	var new_heading: float = fposmod(deg, 360.0)
	if _heading_tracking_initialized:
		var delta: float = wrapf(new_heading - heading_degrees, -180.0, 180.0)
		turns_accumulated -= delta / 360.0
	else:
		_heading_tracking_initialized = true
	heading_degrees = new_heading


func set_altitude(m: float) -> void:
	altitude_meters = m


func set_tether_out(m: float) -> void:
	tether_out_meters = m


func set_pitch(deg: float) -> void:
	pitch_degrees = deg


func set_roll(deg: float) -> void:
	roll_degrees = deg


func toggle_auto_depth() -> void:
	auto_depth_enabled = not auto_depth_enabled
	if auto_depth_enabled:
		auto_depth_target = depth_meters


func toggle_auto_heading() -> void:
	auto_heading_enabled = not auto_heading_enabled
	if auto_heading_enabled:
		auto_heading_target = heading_degrees


func toggle_auto_altitude() -> void:
	auto_altitude_enabled = not auto_altitude_enabled
	if auto_altitude_enabled:
		auto_altitude_target = altitude_meters


func toggle_station_keeping() -> void:
	station_keeping_enabled = not station_keeping_enabled


func toggle_position_keeping() -> void:
	position_keeping_enabled = not position_keeping_enabled


## current_position is passed in rather than read from local state since
## RovState only tracks depth/heading/altitude scalars, not the ROV's
## full 3D position -- rov_controller.gd is the one node that actually
## has it.
func toggle_position_hold(current_position: Vector3) -> void:
	position_hold_enabled = not position_hold_enabled
	if position_hold_enabled:
		position_hold_target = current_position


## Called by the HUD's manual TURNS reset button only -- turns persist
## across structure switches for the whole dive (see
## resync_heading_baseline for the respawn case), so this is the one
## deliberate, pilot-initiated zero point.
func reset_turns_counter() -> void:
	turns_accumulated = 0.0
	_heading_tracking_initialized = false


## Called by structure_selector.gd right after it snaps the ROV's
## rotation back to zero on respawn. Deliberately does NOT touch
## turns_accumulated -- unlike reset_turns_counter(), this only
## re-arms set_heading()'s delta tracking so the next call establishes
## a fresh baseline instead of computing a delta against whatever
## heading the ROV had a moment ago. Without this, that instantaneous
## teleport (not a real cable twist) would get counted as a phantom
## partial turn, quietly corrupting the persisted total every time the
## pilot switches structures.
func resync_heading_baseline() -> void:
	_heading_tracking_initialized = false
