extends Node
## Single source of truth for ROV state. Other scripts read from here —
## do not duplicate this data locally in the controller or HUD.

var depth_meters: float = 0.0
var heading_degrees: float = 0.0
var altitude_meters: float = 0.0
var pitch_degrees: float = 0.0
var roll_degrees: float = 0.0

## Live paid-out tether length -- how far the ROV is *allowed* to be
## from the TMS anchor right now, not a measurement of its actual
## distance. Mutated directly by rov_controller.gd's tether system
## every frame while paying out/reeling in (same direct-field pattern
## as position_hold_target below), since that's where the pay/reel
## rate constants and the ROV's own global_position already live.
var tether_length_meters: float = 0.0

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

## Starts true -- the ROV spawns docked at the TMS, not floating free.
## Toggled by rov_controller.gd's _dock()/_undock() (it owns the
## RigidBody3D directly, so it's the one that actually freezes/
## unfreezes and snaps the transform); this flag is what everything
## else -- HUD docked-status label, manual-flight gating -- reads.
var docked: bool = true
var tms_door_open: bool = false

## The TMS cage's own fixed transform, published once by tms.gd's
## _ready() (it's a static fixture, never moves). RovState doesn't
## normally track full 3D transforms -- see toggle_position_hold's
## comment below -- but the tether system needs this from more than
## one script (rov_controller.gd's taut-constraint math, tms.gd's own
## visual tether-line draw), so it lives here rather than forcing a
## direct node reference between two otherwise-unrelated scripts.
var tms_anchor_transform: Transform3D = Transform3D.IDENTITY

## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to main).
## Live "detour distance" the tether would need to actually reach the
## ROV's CURRENT position if a hard via-point wrap is active this
## frame (anchor->via_point->end, not the plain anchor->end straight-
## line distance) -- published every frame by tms.gd's
## _update_wrap_pin_state, read by rov_controller.gd's own tether
## distance clamp so a pilot can't fly somewhere the wrapped route
## doesn't have cable for, even when the STRAIGHT-LINE distance would
## still be within tether_length_meters. -1.0 means "no wrap detected
## this frame, use the ordinary straight-line distance instead" -- same
## "lives here rather than forcing a direct node reference between two
## otherwise-unrelated scripts" reasoning as tms_anchor_transform above.
var wrap_detour_length_meters: float = -1.0

## ISOLATED-BRANCH FEATURE (tether-hard-pivot). True while
## rov_controller.gd's own detour-distance clamp is actively blocking
## further ROV movement because wrap_detour_length_meters exceeds
## tether_length_meters (the wrapped route is genuinely too short to
## reach here) -- read by hud_telemetry.gd to show/hide the "TETHER
## TAUT" banner, same read-only-elsewhere pattern as `docked` above.
var tether_detour_blocked: bool = false

## Diagnostic-only, additive tooling (perf-trace task, 2026-08-12) -- one
## published value per candidate subsystem named in that task, in
## MICROSECONDS, written only while --tether-debug is active (see each
## writer's own _tether_debug_logging gate -- rov_controller.gd,
## onboard_camera_controller.gd, remote_camera_controller.gd,
## hud_telemetry.gd) and read by tms.gd's _log_leg_trace_router when
## building each leg-trace CSV row's trailing perf_* columns. -1.0
## sentinel means "not measured this frame" (--tether-debug inactive, or
## this subsystem hasn't run yet this session) -- same convention as
## wrap_detour_length_meters above. Lives here rather than a direct node
## reference for the same reason as every other cross-script field on
## this singleton: the writers above and tms.gd (the reader) are five
## otherwise-unrelated scripts with no existing reference to each other.
## The tether tube mesh rebuild and CSV flush() timings are NOT here --
## tms.gd already owns both directly and is also the CSV writer, so those
## two stay as tms.gd's own local vars with no cross-script hop needed.
var perf_thruster_force_usec: float = -1.0
var perf_camera_update_usec: float = -1.0
var perf_hud_update_usec: float = -1.0
var perf_terrain_collision_usec: float = -1.0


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


## Tether length always comes back to exactly 0 on dock -- rov_controller.gd
## only calls this once it's already confirmed the ROV is within docking
## proximity AND the tether was already at (or below) the docking
## epsilon, so this is just making that final state exact.
func dock() -> void:
	docked = true
	tether_length_meters = 0.0


func undock() -> void:
	docked = false
