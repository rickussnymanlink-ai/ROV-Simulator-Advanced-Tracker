extends RigidBody3D
## Thruster-based 6DOF ROV movement. Forces/torques are applied in the
## body's local orientation, not arcade-style world-space flight.
##
## Key bindings are currently hardcoded via Input Map. Future phase: build
## a settings menu allowing the user to rebind these at runtime.

## Default raised to FORWARD SPEED's own slider max (2026-07-13, see
## speed_control_panel.gd's _wire_slider) -- the pilot now starts with
## full forward authority and dials down, rather than starting at a
## conservative middle value and dialing up. sway_force/heave_force stay
## at 10.0 since that already equals their own sliders' max (LATERAL/
## VERTICAL SPEED are capped at 10.0, unlike FORWARD/TURN's 30.0 range).
@export var surge_force: float = 30.0
@export var sway_force: float = 10.0
@export var heave_force: float = 10.0
@export var yaw_torque: float = 0.05

@export var current_strength: float = 0.0
@export var current_direction_degrees: float = 0.0

@export var negative_buoyancy_force: float = 1.0

@export var upright_correction_strength: float = 8.0
@export var seabed_y: float = -50.0

const DEPTH_CORRECTION_GAIN: float = 40.0
const HEADING_CORRECTION_GAIN: float = 4.0
const POSITION_HOLD_GAIN: float = 20.0
const POSITION_HOLD_MAX_FORCE: float = 25.0
const ALTITUDE_HOLD_GAIN: float = 20.0
const ALTITUDE_HOLD_MAX_FORCE: float = 25.0
const AUTO_HOLD_INPUT_DEADZONE: float = 0.05

## Was 100m, an arbitrary placeholder -- raised to 300m to match a
## typical small/mid-sized real-world TMS tether capacity.
const TETHER_MAX_METERS: float = 300.0
## Exported, not consts -- both drive their own SPEED CONTROLS panel
## slider (speed_control_panel.gd), same reflection convention every
## other live-adjustable speed already uses, so the winch rates can be
## tuned live instead of only through a code round-trip.
##
## Pay-out was exported first (2026-07-15). Reel-in followed
## (2026-08-20) for a specific analytical reason worth recording here:
## with BOTH rates pinned at a hard-coded 5.0, the leg-trace CSV's own
## tms_winch_speed column had exactly one value and zero variance
## across every flight logged to date, which makes cable-paid-out
## algebraically identical to seconds-since-winch-onset
## (cable == 5.0 * t). That collinearity is what blocks deciding
## whether the payout/non-convergence dose-response found in the real-
## flight data tracks METRES OF CABLE or merely SECONDS OF WINCH
## MOTION -- see TETHER_INVESTIGATION_LOG.md's own "M3 RESIDUE"
## section. Two independently settable rates break it: fly the same
## scenario at 1.0 and at 5.0 and the two candidate predictors come
## apart. Both default to 5.0, so nothing changes until a slider moves.
@export var tether_pay_rate_meters_per_sec: float = 5.0
@export var tether_reel_rate_meters_per_sec: float = 5.0
## How close to the TMS anchor the ROV has to be, once the tether's
## fully reeled in, to count as docked rather than just taut at zero
## slack right next to it. Placeholder-geometry-scale, not tied to any
## real cage dimension yet -- see tms.gd.
const TETHER_DOCK_PROXIMITY_METERS: float = 3.0
## Below this, treat the tether as "at zero" -- avoids float-precision
## chatter around the exact dock/undock boundary.
const TETHER_ZERO_EPSILON: float = 0.01
## Undocking starts with a little slack already paid out rather than
## exactly 0 -- otherwise the very first physics frame after undocking
## would find the ROV instantly at the taut limit (0m allowed) and get
## clamped right back to the anchor before manual control even has a
## chance to move it.
const TETHER_UNDOCK_INITIAL_METERS: float = 2.0
## Real physical winch pull toward the anchor while reel-in is held --
## covers dead-stick recovery (thrust lost, nothing but the winch to
## bring the ROV home). Sized against this file's own default forces:
## comfortably clears negative_buoyancy_force (1.0, an 8x margin) so a
## fully passive ROV always gets reeled in, but stays below
## sway/heave_force (10.0 each, an 80%-of-thruster ratio) so a pilot
## actively flying away under full lateral/vertical thrust can still
## out-power it rather than being overridden outright. surge_force was
## raised to 30.0 (2026-07-13, see that export's own comment) to match
## FORWARD SPEED's default-to-max slider change -- against the new
## surge_force this is a looser ~27%-of-thruster ratio, so a pilot
## flying straight away under full forward thrust out-powers the winch
## even more easily than the original 80%-ratio reasoning intended, not
## a tighter margin. Not tied to any of these exports live, so changing
## them at runtime via speed_control_panel.gd's sliders shifts this
## balance rather than chasing it.
const TETHER_WINCH_FORCE: float = 8.0
## How many CONSECUTIVE physics frames tether_pay_out/tether_reel_in
## must read pressed before either is allowed to affect
## tether_length_meters -- a defensive hardening against analog
## trigger noise, not a confirmed fix for a specific reproduced bug.
## This project's gamepad has no recognized SDL mapping (see
## gamepad_calibration.gd), so L2/R2's raw-button-press synthesis is
## driver/hardware-dependent and unverified on this specific
## controller; a report of tether_length_meters drifting without the
## pilot touching either control could not be reproduced via code
## trace or an automated fly-toward-anchor test (DebugTetherTest
## --tether-test-manual-fly), but Godot's InputMap deadzone field only
## filters analog AXIS events -- InputEventJoypadButton is inherently
## binary, so any hardware-level chatter right at the trigger's
## digital threshold would reach Input.is_action_pressed() completely
## unfiltered. 3 frames is ~50ms at 60fps, well under human reaction
## time, so a genuine sustained hold is unaffected; only blips shorter
## than that are filtered. See _log_tether_change() for the paired
## diagnostic that would catch this in the act if it recurs.
const TETHER_INPUT_DEBOUNCE_FRAMES: int = 3

## "TMS shoots away" investigation (tether-hard-pivot, 2026-07-26) -- see
## _apply_tether_system's detour-block comment for the full root-cause
## trace. Same 3-frame/~50ms convention as TETHER_INPUT_DEBOUNCE_FRAMES
## above, applied to a different signal: RovState.wrap_detour_length_meters
## rather than raw player input.
const TETHER_DETOUR_BLOCK_DEBOUNCE_FRAMES: int = 3

## Current-induced weathervaning (see _apply_weathervaning_torque) --
## deliberately gentle relative to yaw_torque's own 0.02-0.25 range
## (see speed_control_panel.gd): at max CURRENT STRENGTH (5.0) this
## caps out at 0.075. Comparable to this file's own yaw_torque export
## default (0.05, left unchanged -- only relevant if TurnSlider's own
## wiring is ever bypassed), but TURN SPEED's slider now defaults to
## its own max (2026-07-13, see main.tscn's TurnSlider), which drives
## actual startup yaw_torque to 0.25 via _wire_turn_slider -- so at a
## fresh game start, weathervaning is a smaller fraction (30%) of the
## pilot's own turn authority than this comment's original comparison
## implies, not overpowering it any more than before.
const WEATHERVANE_GAIN: float = 0.01
const WEATHERVANE_MAX_TORQUE_PER_STRENGTH: float = 0.015

## linear_damp and angular_damp are native RigidBody3D properties —
## already tunable in the Inspector — set to ~2.5 / ~4.0 on the scene node.

## World-space Y currently treated as the zero-depth reference. 0.0 by
## default matches the original "world Y=0 is the surface" assumption
## exactly. Reset via reset_depth_reference() -- the HUD's DEPTH reset
## button -- simulating the real-world practice of zeroing a depth
## gauge at the surface right before a dive, rather than always
## reading true distance below world Y=0.
var _depth_zero_y: float = 0.0

## Consecutive-frame counters backing TETHER_INPUT_DEBOUNCE_FRAMES --
## see that constant's comment. Reset to 0 the instant the raw input
## reads not-pressed, so the debounce always measures an unbroken run,
## not a cumulative total.
var _pay_out_press_frames: int = 0
var _reel_in_press_frames: int = 0
## Set once in _ready() from the --tether-debug cmdline flag, same
## pattern the _debug_*.gd diagnostics use -- a real play session
## never passes it, so this is a zero-cost no-op outside of
## deliberate debugging.
var _tether_debug_logging: bool = false

## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to
## main). Last position confirmed NOT to exceed the current wrap's
## detour budget -- see _apply_tether_system's own comment for how
## this is used to block further movement without needing to solve an
## exact nearest-reachable-point projection along a bent path.
var _last_detour_reachable_position: Vector3 = Vector3.ZERO
var _has_last_detour_reachable_position: bool = false

## "TMS shoots away" investigation (tether-hard-pivot, 2026-07-26) --
## consecutive-frame counter for the detour-block debounce below, same
## pattern as _pay_out_press_frames/_reel_in_press_frames above.
var _detour_over_budget_frames: int = 0


func _ready() -> void:
	gravity_scale = 0.0
	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()


func _physics_process(delta: float) -> void:
	_apply_tether_system(delta)
	if not RovState.docked:
		## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
		## RovState.perf_thruster_force_usec's own declaring comment.
		## Wraps the whole force/torque application block below rather
		## than each call individually, matching this task's own
		## "thruster/RigidBody3D force application" granularity; the
		## conditional t0 (0 when off, real timestamp when on) means this
		## is a true zero-cost no-op outside of deliberate debugging, same
		## reasoning _tether_debug_logging's own declaring comment above
		## already established for print-based diagnostics.
		var _perf_thruster_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
		_apply_manual_and_auto_forces()
		_apply_water_current()
		_apply_negative_buoyancy()
		_apply_upright_correction()
		if _tether_debug_logging:
			RovState.perf_thruster_force_usec = float(Time.get_ticks_usec() - _perf_thruster_t0)
	_update_rov_state()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_position_hold"):
		RovState.toggle_position_hold(global_position)
	elif event.is_action_pressed("toggle_depth_hold"):
		RovState.toggle_auto_depth()
	elif event.is_action_pressed("toggle_heading_hold"):
		RovState.toggle_auto_heading()
	elif event.is_action_pressed("toggle_altitude_hold"):
		RovState.toggle_auto_altitude()
	elif event.is_action_pressed("undock_rov"):
		if RovState.docked:
			_undock()


func _apply_manual_and_auto_forces() -> void:
	var forward: Vector3 = -global_transform.basis.z
	var right: Vector3 = global_transform.basis.x
	var up: Vector3 = global_transform.basis.y

	## Keyboard still goes entirely through the normal named actions;
	## gamepad movement is added on top from GamepadCalibration instead
	## of a static InputMap axis binding, since this controller's raw
	## axis indices aren't stable across sessions (see
	## gamepad_calibration.gd). Clamped since a pilot holding a keyboard
	## key AND the stick in the same direction shouldn't be able to
	## exceed the normal +/-1 input range.
	var surge_input: float = clampf(Input.get_axis("move_back", "move_forward") + GamepadCalibration.get_surge(), -1.0, 1.0)
	var sway_input: float = clampf(Input.get_axis("move_left", "move_right") + GamepadCalibration.get_sway(), -1.0, 1.0)
	var heave_input: float = clampf(Input.get_axis("heave_down", "heave_up") + GamepadCalibration.get_heave(), -1.0, 1.0)
	var yaw_input: float = clampf(Input.get_axis("yaw_left", "yaw_right") + GamepadCalibration.get_yaw(), -1.0, 1.0)

	apply_central_force(forward * surge_input * surge_force)
	apply_central_force(right * sway_input * sway_force)

	## Depth/heading hold follow the same override/re-lock shape as
	## _apply_position_hold() below: input past the deadzone falls
	## through to plain manual control and keeps dragging the target to
	## the current value, so the moment input stops the target is
	## already correct and holds there instead of snapping back.
	if RovState.auto_depth_enabled and absf(heave_input) <= AUTO_HOLD_INPUT_DEADZONE:
		## _depth_zero_y, not a bare 0, converts the held depth back to a
		## world Y -- auto_depth_target is expressed in the *current*
		## depth-zero reference (see reset_depth_reference()), and this
		## has to stay in lockstep with however that reference last
		## moved or the hold pulls toward a stale world position instead
		## of the depth it's actually supposed to be holding.
		var target_y: float = _depth_zero_y - RovState.auto_depth_target
		var y_error: float = target_y - global_position.y
		var force_y: float = clamp(y_error * DEPTH_CORRECTION_GAIN, -heave_force, heave_force)
		apply_central_force(Vector3.UP * force_y)
	else:
		apply_central_force(up * heave_input * heave_force)
		if RovState.auto_depth_enabled:
			RovState.auto_depth_target = _depth_zero_y - global_position.y

	var current_heading: float = fposmod(rad_to_deg(atan2(forward.x, -forward.z)), 360.0)
	if RovState.auto_heading_enabled and absf(yaw_input) <= AUTO_HOLD_INPUT_DEADZONE:
		var heading_error: float = wrapf(RovState.auto_heading_target - current_heading, -180.0, 180.0)
		## Negated: a positive torque about +Y measurably *decreases*
		## heading in this project's convention (confirmed empirically --
		## holding yaw_right, which applies positive torque, drove heading
		## from 0 down to 349 rather than up), so closing a positive
		## heading_error (need to increase heading) requires negative
		## torque, not positive. Without this the correction pushed away
		## from the target instead of toward it, compounding drift instead
		## of arresting it.
		var torque_amount: float = clamp(-heading_error * HEADING_CORRECTION_GAIN, -yaw_torque, yaw_torque)
		apply_torque(Vector3.UP * torque_amount)
	else:
		apply_torque(Vector3.UP * yaw_input * yaw_torque)
		if RovState.auto_heading_enabled:
			RovState.auto_heading_target = current_heading
		else:
			_apply_weathervaning_torque(current_heading)

	_apply_position_hold(surge_input, sway_input, heave_input)
	_apply_altitude_hold(heave_input)


## Passive drag effect, not a thruster: with Heading Hold off, current
## slowly turns the nose to face into it (like a boat or any tethered
## body weathervanes), on top of whatever manual yaw input is doing --
## same always-on-and-stacks-with-manual-control shape as
## _apply_water_current()'s linear push. Only runs from the branch
## above where auto_heading_enabled is actually false, so Heading Hold
## being on always wins outright, exactly as before this was added.
func _apply_weathervaning_torque(current_heading: float) -> void:
	if current_strength <= 0.0:
		return

	## Facing INTO the current means facing the direction it's coming
	## FROM -- the reciprocal of current_direction_degrees, which is
	## where the current flows TOWARD (see _apply_water_current()).
	var target_heading: float = fposmod(current_direction_degrees + 180.0, 360.0)
	var heading_error: float = wrapf(target_heading - current_heading, -180.0, 180.0)

	## Same sign convention as the Heading Hold correction above:
	## closing a positive heading_error takes negative torque here too.
	## The gain is deliberately large relative to the clamp below, so
	## the clamp (not the gain) sets the actual turn rate for anything
	## but the last degree or so of approach -- a steady, gentle turn-
	## in that eases to a stop right at the target instead of either
	## crawling for a large initial error or snapping/overshooting a
	## small one.
	var max_torque: float = WEATHERVANE_MAX_TORQUE_PER_STRENGTH * current_strength
	var torque_amount: float = clamp(
		-heading_error * WEATHERVANE_GAIN * current_strength, -max_torque, max_torque
	)
	apply_torque(Vector3.UP * torque_amount)


## Holds RovState.position_hold_target against drift (current, residual
## momentum) with a simple clamped proportional force -- same style as
## the depth-hold branch above. While the pilot is actually giving
## surge/sway/heave input, the corrective force is suppressed entirely
## (so the pilot can freely push through the hold) and the target is
## continuously dragged to the ROV's current position; the moment input
## stops, the target is already wherever the ROV ended up, so it
## re-locks there instead of snapping back to the original point.
func _apply_position_hold(surge_input: float, sway_input: float, heave_input: float) -> void:
	if not RovState.position_hold_enabled:
		return

	var has_manual_input: bool = (
		absf(surge_input) > AUTO_HOLD_INPUT_DEADZONE
		or absf(sway_input) > AUTO_HOLD_INPUT_DEADZONE
		or absf(heave_input) > AUTO_HOLD_INPUT_DEADZONE
	)

	if has_manual_input:
		RovState.position_hold_target = global_position
		return

	var error: Vector3 = RovState.position_hold_target - global_position
	var force: Vector3 = error * POSITION_HOLD_GAIN
	if force.length() > POSITION_HOLD_MAX_FORCE:
		force = force.normalized() * POSITION_HOLD_MAX_FORCE
	apply_central_force(force)


## Holds RovState.auto_altitude_target against drift, same
## override/re-lock shape as _apply_position_hold() above -- but
## sourced from RovState.altitude_meters (the HUD's ALT readout,
## height above whatever's directly below the ROV via
## _measure_altitude()'s raycast) rather than depth-below-surface, so
## it tracks seabed terrain instead of a fixed world reference. While
## the pilot gives real heave input the correction is suppressed
## entirely and the target is continuously dragged to the current
## altitude, so releasing the stick re-locks at whatever height the
## ROV ended up instead of snapping back to the original one.
##
## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, live-play "ROV
## rapidly oscillates up/down near TMS with Position+Heading+Altitude
## Hold all engaged" investigation): skips entirely whenever
## position_hold_enabled is ALSO true -- _apply_position_hold's own
## `error = position_hold_target - global_position` already applies a
## force along ALL THREE axes, Y included, toward a single coherent
## WORLD-SPACE point. This function's own target is fundamentally a
## DIFFERENT kind of quantity -- height above WHATEVER'S DIRECTLY BELOW
## via a raycast, which silently changes meaning the moment the ROV
## drifts to a spot where a different surface is now underneath it.
## Near a small, tall structure like the TMS (a ~3-4m-wide table
## standing many meters above open seabed), a routine amount of lateral
## drift is enough to swap "what's below" between the structure and the
## seabed -- confirmed via a live headless repro (new
## --tether-test-hold-repro mode in _debug_tether_test.gd, engaging all
## three holds near TMS under current=4,200): with BOTH holds active,
## an altitude target captured relative to the structure (0.15m) versus
## the ROV's real starting altitude relative to open seabed (~28m, since
## the raycast missed the structure's small footprint) put these two
## holds' Y forces in direct, sustained opposition -- the ROV was
## dragged through a real, uncommanded ~23m vertical excursion over
## ~40 seconds before the two competing forces settled into an
## unrelated compromise altitude (~5.1-5.3m) that matched NEITHER
## hold's own target, with RovState.wrap_detour_length_meters at -1.0
## (tether wrap INACTIVE) for nearly the entire run -- proving this is
## a separate mechanism from the tether-detour hard-block deadlock
## fixed earlier this branch, not the same bug wearing a different
## face. The live-reported "WRAP flips between TopFrameCollision/
## PostFrontLeftCollision" detail reproduced too, but as a SIDE EFFECT
## of the ROV's real position sweeping across that large excursion
## (confirmed: live_clearance_member_name flipped between
## PostBackRight/PostBackLeftCollision as the ROV fell past them), not
## a separate cause. Could not force a literal, sustained back-and-forth
## (as opposed to this one-directional settle-to-a-new-equilibrium)
## to reproduce with a hand-picked synthetic offset in the time
## available -- if Snyman's own live test still shows genuine repeating
## oscillation after this fix (rather than the single large drift this
## fix targets), that residual is likely the SAME conflict compounding
## with the tether-detour block's own abrupt position/velocity resets
## (present in its general, non-reel-in form regardless of this
## branch's earlier reel-in-floor fix) repeatedly interrupting this
## same two-hold tug-of-war -- flagged here as a real, disclosed
## possibility, not fixed blind without a confirmed repro of that
## specific composite.
##
## Fix: Position Hold's own Y term is authoritative once it's active --
## it already targets a single, well-defined world-space point, so
## there is nothing left for a terrain-relative altitude target to
## usefully add, only a competing, occasionally wildly-wrong opinion to
## remove. The target is still kept CONTINUOUSLY re-baselined to the
## current altitude while suppressed (same "keep the target dragged to
## reality so re-locking doesn't snap" shape the manual-input branch
## below already uses) rather than just skipped outright -- otherwise
## it would go stale while Position Hold has sole control, and the
## moment Position Hold is turned back off, this function would resume
## correcting against a leftover target from before the excursion,
## reintroducing the exact same fight it was just suppressed to avoid.
## NOTE: the same double-authority conflict plausibly exists between
## Depth Hold and Position Hold (both can independently apply a Y force
## too, see the depth-hold branch in _apply_manual_and_auto_forces) --
## NOT fixed here, since that specific combination was not part of what
## was reported or reproduced this task; disclosed as an open follow-up
## rather than guessed at.
func _apply_altitude_hold(heave_input: float) -> void:
	if not RovState.auto_altitude_enabled:
		return

	if RovState.position_hold_enabled:
		RovState.auto_altitude_target = RovState.altitude_meters
		return

	if absf(heave_input) > AUTO_HOLD_INPUT_DEADZONE:
		RovState.auto_altitude_target = RovState.altitude_meters
		return

	var altitude_error: float = RovState.auto_altitude_target - RovState.altitude_meters
	var force_y: float = clamp(altitude_error * ALTITUDE_HOLD_GAIN, -ALTITUDE_HOLD_MAX_FORCE, ALTITUDE_HOLD_MAX_FORCE)
	apply_central_force(Vector3.UP * force_y)


## Tether Management System: pay-out/reel-in input, the hard distance
## constraint that keeps the ROV from ever flying further than the
## currently paid-out length, and the dock check. Runs every physics
## frame regardless of docked state (early-return covers that case) --
## called before the manual/auto force block in _physics_process, and
## that block is skipped entirely while docked, so this is the one
## place that needs to know about both states.
##
## The reel-in floor -- max(distance, ...) rather than a bare subtract
## clamped to 0 -- is what keeps reeling in from ever dragging the ROV
## toward the anchor by itself: with the ROV parked far away, this
## just stalls tether_length_meters taut at the current distance
## instead of counting down toward 0 out from under it. The pilot has
## to actually fly back in while reeling for the number to drop any
## further -- matching "stop at 0 taut, don't force-teleport from a
## distance" for the far-away case in the spec this implements.
##
## Docking checks the ROV's actual proximity to the anchor, not
## tether_length_meters -- distance <= TETHER_DOCK_PROXIMITY_METERS is
## the only physically meaningful signal that the ROV is at the cage.
## An earlier version additionally required tether_length_meters <=
## TETHER_DOCK_PROXIMITY_METERS too, reasoning it as a cheap
## "reeled in enough to try" gate -- but tether_length_meters only
## ever *follows* distance down (see the reel-in floor above), it
## never leads it, so requiring both was redundant on paper and
## actively harmful in practice: with real slack on the tether (paid
## out earlier, then winched from a dead stop), the winch can pull the
## ROV all the way to the anchor in seconds while tether_length_meters
## is still miles from 0, counting down from that old slack on its own
## fixed schedule with no connection to where the ROV actually is by
## then -- verified with DebugTetherTest starting 90m of slack: ROV
## reaches distance=0.05m by t=8s but tether_length_meters doesn't
## clear 3m until t=17s, nine seconds of the ROV just sitting at the
## cage not docking. Docking still additionally requires reel-in to be
## actively held, so it can't fire just from flying past close to the
## TMS on unrelated business.
##
## The winch force below is what actually shortens distance on its
## own when the pilot gives no manual input (dead-stick recovery) --
## the reel-in floor above only ever *follows* distance down, it never
## drags the ROV in by itself. With the winch pulling and nothing
## opposing it, distance shrinks each frame, so tether_length_meters's
## own max(distance, ...) floor naturally tracks it down in lockstep
## without any extra bookkeeping here -- it just doesn't need to
## finish catching up before docking is allowed to happen.
func _apply_tether_system(delta: float) -> void:
	if RovState.docked:
		return

	var anchor: Vector3 = RovState.tms_anchor_transform.origin
	var offset: Vector3 = global_position - anchor
	var distance: float = offset.length()
	var direction: Vector3 = offset / distance if distance > TETHER_ZERO_EPSILON else Vector3.ZERO

	## Raw per-frame input, then debounced against TETHER_INPUT_DEBOUNCE_FRAMES
	## before either is allowed to touch tether_length_meters/the winch/
	## docking below -- see that constant's comment. The counters reset
	## to 0 on any not-pressed frame, so only an UNBROKEN run of presses
	## counts.
	var raw_pay_out: bool = Input.is_action_pressed("tether_pay_out")
	var raw_reel_in: bool = Input.is_action_pressed("tether_reel_in")
	_pay_out_press_frames = _pay_out_press_frames + 1 if raw_pay_out else 0
	_reel_in_press_frames = _reel_in_press_frames + 1 if raw_reel_in else 0
	var pay_out_active: bool = _pay_out_press_frames >= TETHER_INPUT_DEBOUNCE_FRAMES
	var reeling_in: bool = _reel_in_press_frames >= TETHER_INPUT_DEBOUNCE_FRAMES

	var previous_tether_length: float = RovState.tether_length_meters
	if pay_out_active:
		RovState.tether_length_meters = minf(TETHER_MAX_METERS, RovState.tether_length_meters + tether_pay_rate_meters_per_sec * delta)
		_log_tether_change("PAY_OUT", previous_tether_length, raw_pay_out, raw_reel_in)
	elif reeling_in:
		## BUG FOUND AND FIXED (tether-hard-pivot, 2026-07-21, live-play
		## "ROV shoots away/freezes approaching TMS" investigation): the
		## floor here used to be bare `distance` (straight-line anchor-
		## to-ROV), which only ever tracks how much cable a TAUT STRAIGHT
		## line needs -- it has no idea a wrap detour around an obstacle
		## might need MORE cable than that straight line does. Whenever a
		## detour was active during reel-in, this floor kept re-pinning
		## tether_length_meters to the (too-small) straight-line distance
		## every single frame, immediately undoing any margin the detour
		## block below needs to NOT fire -- confirmed via a headless
		## --tether-test-frame-log repro (dead-center TMS approach, reel-
		## in held): the moment a detour was first detected, the block
		## engaged and then re-engaged identically every subsequent
		## frame for the rest of a 15s run, a permanent movement deadlock
		## disguised as the ROV being unable to approach at all -- NOT a
		## one-time "genuinely too short" catch, a self-inflicted one:
		## this floor was feeding the block below a value that could
		## never satisfy it while reeling in. Confirmed via the same
		## repro run unmodified against the commit before the last two
		## plate-edge-routing fixes (2130009) -- byte-identical output,
		## so this predates and is unrelated to those fixes; RovState.
		## wrap_detour_length_meters (the block's own gate, published by
		## tms.gd's _find_via_points/_compute_exit_point_3d) was never
		## touched by either of them.
		##
		## Fix: the floor now also respects wrap_detour_length_meters
		## whenever a detour is actually active (>= 0.0) -- reeling in
		## can never claim less cable is needed than the CURRENTLY
		## ROUTED path actually requires, so it stops manufacturing its
		## own "too short" condition. The detour block further down is
		## untouched and still does its real job: a genuinely fast,
		## large, single-frame jump in required detour (the actual
		## "too short" case it exists to catch) still exceeds even this
		## corrected floor and still blocks, exactly as designed.
		var reel_in_floor: float = distance
		if RovState.wrap_detour_length_meters >= 0.0:
			reel_in_floor = maxf(reel_in_floor, RovState.wrap_detour_length_meters)
		RovState.tether_length_meters = maxf(reel_in_floor, RovState.tether_length_meters - tether_reel_rate_meters_per_sec * delta)
		_log_tether_change("REEL_IN", previous_tether_length, raw_pay_out, raw_reel_in)

	if reeling_in and distance > TETHER_ZERO_EPSILON:
		apply_central_force(-direction * TETHER_WINCH_FORCE)

	## Hard clamp, not a spring force -- a proportional force can always
	## be pushed through by strong enough thrust, and the tether is
	## supposed to be a physical limit, not just a strong suggestion.
	## Only the outward-radial component of velocity is cancelled, not
	## all of it, so the ROV can still swing sideways at max tether
	## length instead of feeling like it hit a dead stop in every
	## direction.
	if distance > RovState.tether_length_meters and distance > TETHER_ZERO_EPSILON:
		global_position = anchor + direction * RovState.tether_length_meters
		var outward_speed: float = linear_velocity.dot(direction)
		if outward_speed > 0.0:
			linear_velocity -= direction * outward_speed
		distance = RovState.tether_length_meters

	## ISOLATED-BRANCH FEATURE (tether-hard-pivot) -- if a hard
	## via-point wrap is active this frame (tms.gd publishes
	## wrap_detour_length_meters whenever one is, -1.0 otherwise -- see
	## that var's own comment) and the resulting detour distance
	## (anchor->via_point->end) exceeds what's actually paid out, the
	## wrapped route is genuinely too short to reach here. Per this
	## branch's own design-proposal report (Q3): block movement rather
	## than letting the tether stretch or the rope clip through the
	## obstacle -- revert to the last position confirmed to fit within
	## the detour budget, rather than computing an exact nearest-
	## reachable-point projection along a bent path (a materially
	## harder continuous-optimization problem this task didn't scope
	## solving). Checked AFTER the straight-line clamp above so it can
	## further correct a position that clamp alone found acceptable but
	## the detour-aware distance doesn't. Zeroes the FULL velocity
	## (not just an outward-radial component like the clamp above) --
	## unlike a straight-line tether limit, a detour has no single
	## well-defined "outward" direction to partially cancel against,
	## so a full stop is the simplest correct behavior at this
	## boundary, not a design gap.
	##
	## "TMS shoots away" investigation (tether-hard-pivot, 2026-07-26):
	## wrap_detour_length_meters is republished from scratch EVERY frame by
	## tms.gd's _find_via_points, and that function's own route-continuity
	## hysteresis (801b71d) only compares against a previous sequence when
	## one exists AND is still geometrically valid -- on the very first
	## frame a wrap becomes necessary (_prev_via_points_local empty) or the
	## first frame a previously-valid route stops being valid, it falls
	## through unconditionally to the fresh walk's raw result, which can
	## differ from -1.0 (or from the prior detour length) by an arbitrary,
	## un-eased amount in a single frame -- confirmed by code trace, the
	## same genuine route-topology discontinuity already confirmed (via
	## kink-angle evidence) by ff5ccb7/4b88425. Reading that raw value here
	## with no debounce of its own meant ANY single-frame spike past
	## tether_length_meters immediately triggered the same hard revert-
	## and-zero-velocity response this comment already describes for a
	## genuinely sustained shortage -- reachable from ordinary flight or a
	## hold correction, not just the reel-in floor case f84da11 already
	## fixed. Could not runtime-verify this session (headless test harness
	## was hung environment-side, unrelated to this code path -- see task
	## report); this fix is a code-trace-confirmed, NOT live-verified,
	## change and should be re-tested against a real repro before being
	## considered done, per this project's own standing convention.
	##
	## Fix: require the over-budget condition to hold for
	## TETHER_DETOUR_BLOCK_DEBOUNCE_FRAMES consecutive frames (same
	## convention as TETHER_INPUT_DEBOUNCE_FRAMES above) before actually
	## engaging the block, so a one-frame route-recompute spike that
	## resolves itself is absorbed instead of snapping the ROV. A genuine,
	## sustained shortage (the block's real job) still trips it a few
	## frames later, unchanged in effect. _last_detour_reachable_position
	## keeps updating through the grace window (the "else" branch below),
	## so the eventual revert target is still wherever the ROV organically
	## was, not stale.
	var detour_length: float = RovState.wrap_detour_length_meters
	var detour_over_budget: bool = detour_length >= 0.0 and detour_length > RovState.tether_length_meters
	_detour_over_budget_frames = _detour_over_budget_frames + 1 if detour_over_budget else 0
	var detour_blocked: bool = _detour_over_budget_frames >= TETHER_DETOUR_BLOCK_DEBOUNCE_FRAMES
	if detour_blocked:
		if _has_last_detour_reachable_position:
			global_position = _last_detour_reachable_position
		linear_velocity = Vector3.ZERO
		distance = (global_position - anchor).length()
	else:
		_last_detour_reachable_position = global_position
		_has_last_detour_reachable_position = true
	RovState.tether_detour_blocked = detour_blocked

	if reeling_in and distance <= TETHER_DOCK_PROXIMITY_METERS:
		_dock()


## Prints only when --tether-debug was passed AND tether_length_meters
## actually changed -- so an idle session (holding neither control)
## produces zero output, and a real change is always traceable back to
## exactly which branch caused it, the raw (pre-debounce) input state
## at that instant, and both press-frame counters. This is the
## definitive trace for the spring-loading bug report if it recurs in
## real testing: any change NOT logged as PAY_OUT/REEL_IN/DOCK/UNDOCK
## would mean a write site outside rov_controller.gd (see
## structure_selector.gd's menu-warp handler, the only other one).
func _log_tether_change(cause: String, previous: float, raw_pay_out: bool, raw_reel_in: bool) -> void:
	if not _tether_debug_logging or is_equal_approx(RovState.tether_length_meters, previous):
		return
	print("[TETHER_DEBUG] physics_frame=%d t=%.3fs cause=%s tether_length %.4f -> %.4f (delta=%+.4f) raw_pay_out=%s raw_reel_in=%s pay_out_frames=%d reel_in_frames=%d" % [
		Engine.get_physics_frames(), Time.get_ticks_msec() / 1000.0, cause,
		previous, RovState.tether_length_meters, RovState.tether_length_meters - previous,
		raw_pay_out, raw_reel_in, _pay_out_press_frames, _reel_in_press_frames,
	])


## Freezes the RigidBody3D (immune to forces/collisions pushing it
## around, but still directly repositionable by script -- see
## undock() below) and snaps it exactly onto the TMS anchor's own
## transform, position AND orientation, for a tidy "sucked in" look
## rather than whatever angle it happened to arrive at. Manual flight
## input is disabled as a side effect of RovState.docked gating the
## whole force-application block in _physics_process, not by anything
## in here.
func _dock() -> void:
	var previous_tether_length: float = RovState.tether_length_meters
	global_transform = RovState.tms_anchor_transform
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	freeze = true
	RovState.dock()
	RovState.resync_heading_baseline()
	_log_tether_change("DOCK", previous_tether_length, false, false)
	## tether-hard-pivot: _apply_tether_system returns early while
	## docked, so the detour-block check never runs to naturally clear
	## these -- reset explicitly here rather than leaving a stale
	## block state (and its HUD banner) from before this dock.
	RovState.tether_detour_blocked = false
	_has_last_detour_reachable_position = false
	_detour_over_budget_frames = 0


func _undock() -> void:
	var previous_tether_length: float = RovState.tether_length_meters
	freeze = false
	RovState.undock()
	RovState.tether_length_meters = TETHER_UNDOCK_INITIAL_METERS
	_log_tether_change("UNDOCK", previous_tether_length, false, false)


## Constant horizontal push, same heading convention as
## RovState.heading_degrees (0 deg = -Z, sin/cos giving the world-space
## direction the current flows toward) -- current_strength at 0 yields
## a zero-length force vector, so this is a no-op rather than needing a
## separate enabled flag.
func _apply_water_current() -> void:
	var direction_rad: float = deg_to_rad(current_direction_degrees)
	var current_direction: Vector3 = Vector3(sin(direction_rad), 0.0, -cos(direction_rad))
	apply_central_force(current_direction * current_strength)


## A gentle constant downward pull, same as gravity_scale=0 means there
## is otherwise none at all -- the ROV should slowly sink unless
## something actively counters it (manual heave, Depth Hold, Position
## Hold), matching a real ROV that's slightly negatively buoyant rather
## than perfectly neutral. Unconditional, like the water current force:
## any active hold naturally cancels it out as just another disturbance
## rather than needing special-cased handling.
func _apply_negative_buoyancy() -> void:
	apply_central_force(Vector3.DOWN * negative_buoyancy_force)


func _apply_upright_correction() -> void:
	var current_up: Vector3 = global_transform.basis.y
	var correction_axis: Vector3 = current_up.cross(Vector3.UP)
	apply_torque(correction_axis * upright_correction_strength)


## Called by hud_telemetry.gd's DEPTH reset button. If Depth Hold is
## active, its target is re-expressed as 0.0 in the new reference --
## since the ROV is (to within the hold's own tolerance) already
## sitting at the position that's about to become the new zero, this
## holds it right where it already was rather than fighting to reach
## a stale target computed against the old reference. Re-engaging the
## hold on its own doesn't work here: auto_depth_target is expressed
## in whatever reference was active when it was captured, and
## _depth_zero_y is about to change out from under it.
func reset_depth_reference() -> void:
	_depth_zero_y = global_position.y
	if RovState.auto_depth_enabled:
		RovState.auto_depth_target = 0.0


func _update_rov_state() -> void:
	RovState.set_depth(clamp(_depth_zero_y - global_position.y, 0.0, INF))

	var forward: Vector3 = -global_transform.basis.z
	var right: Vector3 = global_transform.basis.x
	var heading: float = fposmod(rad_to_deg(atan2(forward.x, -forward.z)), 360.0)
	RovState.set_heading(heading)

	## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
	## RovState.perf_terrain_collision_usec's own declaring comment.
	## _measure_altitude()'s intersect_ray call is the one script-side
	## terrain/structure collision QUERY in this codebase (as opposed to
	## the physics server's own internal contact resolution, which
	## GDScript has no per-call visibility into) -- exactly this task's
	## "terrain/structure collision detection" candidate.
	var _perf_terrain_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
	var altitude: float = _measure_altitude()
	if _tether_debug_logging:
		RovState.perf_terrain_collision_usec = float(Time.get_ticks_usec() - _perf_terrain_t0)
	RovState.set_altitude(altitude)

	## Pitch from forward.y and roll from right.y rather than
	## Basis.get_euler() -- each is a direct, unambiguous geometric
	## readout decoupled from the other two rotation axes (pitching
	## doesn't move the right vector; rolling doesn't move the forward
	## vector; yaw doesn't move either one's Y component), so there's no
	## Euler-order/sign convention to get backwards. forward.y > 0 means
	## the nose is literally pointing above horizontal -- nose up.
	## right.y < 0 means the right side has dropped below horizontal --
	## rolled right -- hence the negation.
	var pitch: float = rad_to_deg(asin(clamp(forward.y, -1.0, 1.0)))
	var roll: float = rad_to_deg(asin(clamp(-right.y, -1.0, 1.0)))
	RovState.set_pitch(pitch)
	RovState.set_roll(roll)


## Casts straight down to whatever's actually below the ROV (seabed
## terrain, or a structure if hovering over one) rather than assuming a
## fixed, flat seabed_y -- stays accurate now that the seabed has gentle
## height variation instead of being a perfectly flat plane. Falls back
## to the old fixed-offset calculation if the ray hits nothing (e.g.
## seabed_y itself, kept as a sane default rather than reachable code).
func _measure_altitude() -> float:
	var space_state := get_world_3d().direct_space_state
	var query := PhysicsRayQueryParameters3D.create(
		global_position, global_position + Vector3.DOWN * 200.0
	)
	query.exclude = [self]
	var result: Dictionary = space_state.intersect_ray(query)
	if result.is_empty():
		return clamp(global_position.y - seabed_y, 0.0, INF)
	return clamp(global_position.y - result.position.y, 0.0, INF)
