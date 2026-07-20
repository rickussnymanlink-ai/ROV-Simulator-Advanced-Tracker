extends Control
## Reads live values from RovState and updates the HUD telemetry Labels
## every frame. Attach to a Control node inside the HUD CanvasLayer.
##
## Pitch/roll and the three auto-hold indicators are drawn directly by
## heading_sphere.gd instead of as separate Labels here -- they're all
## part of the heading instrument cluster (hold status dots above the
## heading number, roll/pitch below the sphere), so they need the same
## tightly-coupled, scale-aware layout math as the sphere itself
## rather than independently-anchored Control nodes.
##
## TURNS is the one exception: it sits in this Control's own telemetry
## block (directly under TETHER), not the heading cluster, but still
## gets a trailing colored status dot like the hold rows do -- drawn
## here in _draw() rather than as a separate node, same reasoning as
## heading_sphere.gd's dots (a plain node has no cheap way to draw a
## circle next to text it doesn't own the layout of).
##
## DEPTH and TURNS each get a small flat reset Button beside their
## readout (mouse-only, deliberately no keyboard binding), plus a
## Label that flashes a confirmation ("DEPTH RESET"/"TURNS RESET") for
## FLASH_DURATION_SECONDS -- the only feedback either reset gives,
## since neither has a persistent on/off state like the hold rows do.
## DEPTH's reset lives on rov_controller.gd (reset_depth_reference()),
## since it needs the ROV's own current global_position -- same
## reasoning as RovState.toggle_position_hold() taking position as a
## parameter instead of tracking it locally. TURNS's reset is just
## RovState.reset_turns_counter(), already used by structure_selector.gd.

@export var rov_path: NodePath
## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix, live tether-
## clearance readout task) -- needed to poll TMS.live_clearance_meters/
## live_clearance_member_name every frame; see that pair's own comment
## in tms.gd.
@export var tms_path: NodePath
@export var depth_label_path: NodePath
@export var heading_label_path: NodePath
@export var altitude_label_path: NodePath
@export var tether_label_path: NodePath
@export var turns_label_path: NodePath
@export var depth_reset_button_path: NodePath
@export var turns_reset_button_path: NodePath
@export var depth_reset_flash_label_path: NodePath
@export var turns_reset_flash_label_path: NodePath
@export var docked_status_label_path: NodePath
## ISOLATED-BRANCH FEATURE (tether-hard-pivot, not yet merged to
## main). See RovState.tether_detour_blocked's own comment.
@export var tether_taut_label_path: NodePath
## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix). See
## _update_clearance_readout's own comment.
@export var tether_clearance_label_path: NodePath
@export var tether_clearance_worst_label_path: NodePath

const TURNS_DOT_RADIUS: float = 5.0
const TURNS_DOT_GAP: float = 8.0

## Same on/off colors heading_sphere.gd uses for its hold dots, plus an
## amber mid-warning step turns doesn't need a boolean for.
const TURNS_OK_COLOR: Color = Color(0.18, 0.8, 0.44, 1.0)
const TURNS_WARNING_COLOR: Color = Color(1.0, 0.75, 0.2, 1.0)
const TURNS_DANGER_COLOR: Color = Color(0.91, 0.3, 0.24, 1.0)

## Warning/danger bands, in absolute full turns. No lockout tied to
## these -- purely a visual risk indicator, the pilot can still exceed
## the danger threshold.
const TURNS_WARNING_THRESHOLD: float = 2.0
const TURNS_DANGER_THRESHOLD: float = 3.0

const FLASH_DURATION_SECONDS: float = 1.0

## Yellow/red bands for the tether-clearance readout (tether-hard-
## pivot-autofix) -- 0.10m sits at the top of the 0.05-0.1m near-
## contact margin band tms.gd's own wrap-correction code already uses
## elsewhere (tether_tube_radius = 0.05, SEGMENT_CORRECTION_EASE_DEPTH_METERS
## = 0.1), not a new, independently-chosen number. <= 0 is genuine
## penetration, reusing TURNS_DANGER_COLOR; the green/yellow bands
## reuse TURNS_OK_COLOR/TURNS_WARNING_COLOR -- same three colors as the
## TURNS dot above, not a fourth palette.
const CLEARANCE_YELLOW_THRESHOLD_METERS: float = 0.10
## Shown for both readouts before any real reading exists yet (TMS
## hasn't run a frame, or the tether isn't paid out far enough to
## render at all -- see tms.gd's live_clearance_meters own comment).
const CLEARANCE_UNKNOWN_COLOR: Color = Color(0.7, 0.7, 0.7, 1.0)

var depth_label: Label
var heading_label: Label
var altitude_label: Label
var tether_label: Label
var turns_label: Label
var depth_reset_button: Button
var turns_reset_button: Button
var depth_reset_flash_label: Label
var turns_reset_flash_label: Label
var docked_status_label: Label
var tether_taut_label: Label
var tether_clearance_label: Label
var tether_clearance_worst_label: Label

var _rov: Node3D
var _tms: Node
var _turns_dot_color: Color = TURNS_OK_COLOR

## Running minimum of tms.gd's live_clearance_meters since the last
## reset (undock, or the manual reset_tether_clearance key) -- exists
## specifically to catch brief sub-2-second dips that are easy to miss
## just watching the 3D view (see this task's own brief). INF (shown as
## CLEARANCE_UNKNOWN_COLOR / "--") until either a real reading comes in
## or a reset happens.
var _worst_clearance_meters: float = INF
## Tracks RovState.docked's own falling edge (true -> false, i.e. an
## undock) to auto-reset _worst_clearance_meters -- RovState exposes
## docked as a plain bool with no signal (same reasoning
## _update_base_platform_collision's own comment already gives for
## polling it per-frame instead), so this is a plain frame-to-frame
## diff, not an event subscription. Set from the real RovState.docked
## in _ready(), not hardcoded, so an unusual start state (mid-mission
## save/reload, if this project ever grows one) can't misfire a reset
## on the very first frame.
var _prev_docked: bool = false


func _ready() -> void:
	_rov = get_node(rov_path)
	_tms = get_node(tms_path)
	depth_label = get_node(depth_label_path)
	heading_label = get_node(heading_label_path)
	altitude_label = get_node(altitude_label_path)
	tether_label = get_node(tether_label_path)
	turns_label = get_node(turns_label_path)
	depth_reset_button = get_node(depth_reset_button_path)
	turns_reset_button = get_node(turns_reset_button_path)
	depth_reset_flash_label = get_node(depth_reset_flash_label_path)
	turns_reset_flash_label = get_node(turns_reset_flash_label_path)
	docked_status_label = get_node(docked_status_label_path)
	tether_taut_label = get_node(tether_taut_label_path)
	tether_clearance_label = get_node(tether_clearance_label_path)
	tether_clearance_worst_label = get_node(tether_clearance_worst_label_path)

	depth_reset_flash_label.visible = false
	turns_reset_flash_label.visible = false
	depth_reset_button.pressed.connect(_on_depth_reset_pressed)
	turns_reset_button.pressed.connect(_on_turns_reset_pressed)
	_prev_docked = RovState.docked


func _process(_delta: float) -> void:
	depth_label.text = "DEPTH: %.1f M" % RovState.depth_meters
	heading_label.text = "HDG: %03d°" % (int(round(RovState.heading_degrees)) % 360)
	altitude_label.text = "ALT: %.1f M" % RovState.altitude_meters
	tether_label.text = "TETHER: %.1f M" % RovState.tether_length_meters
	docked_status_label.visible = RovState.docked
	tether_taut_label.visible = RovState.tether_detour_blocked

	var turns: float = RovState.turns_accumulated
	turns_label.text = "TURNS: %+.1f" % turns
	var turns_abs: float = absf(turns)
	if turns_abs >= TURNS_DANGER_THRESHOLD:
		_turns_dot_color = TURNS_DANGER_COLOR
	elif turns_abs >= TURNS_WARNING_THRESHOLD:
		_turns_dot_color = TURNS_WARNING_COLOR
	else:
		_turns_dot_color = TURNS_OK_COLOR
	queue_redraw()

	_update_clearance_readout()


## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix) -- live tether-
## clearance HUD readout. Pure display/tracking logic: reads
## tms.gd's own read-only live_clearance_meters/live_clearance_member_name
## (see that pair's own comment for the guarantee those never feed back
## into simulation/routing/correction) and formats them, plus owns the
## "worst this run" running-minimum state and its two reset paths --
## none of that state lives in tms.gd, keeping the production
## simulation script free of HUD-only bookkeeping.
func _update_clearance_readout() -> void:
	var live: float = _tms.get("live_clearance_meters")
	var live_member: String = _tms.get("live_clearance_member_name")

	if is_inf(live):
		tether_clearance_label.text = "TETHER CLEARANCE: --"
		tether_clearance_label.add_theme_color_override("font_color", CLEARANCE_UNKNOWN_COLOR)
	else:
		var member_suffix: String = " (%s)" % live_member if live_member != "" else ""
		tether_clearance_label.text = "TETHER CLEARANCE: %.2fm%s" % [live, member_suffix]
		tether_clearance_label.add_theme_color_override("font_color", _clearance_color(live))

	## Auto-reset on undock (falling edge of RovState.docked) -- a
	## fresh mission run shouldn't inherit the previous run's worst
	## reading. Checked every frame alongside the live reading above
	## rather than via a signal -- see _prev_docked's own comment.
	var docked_now: bool = RovState.docked
	if _prev_docked and not docked_now:
		_worst_clearance_meters = INF
	_prev_docked = docked_now

	## Manual reset -- see this task's own report for which key.
	if Input.is_action_just_pressed("reset_tether_clearance"):
		_worst_clearance_meters = INF

	if not is_inf(live):
		_worst_clearance_meters = minf(_worst_clearance_meters, live)

	if is_inf(_worst_clearance_meters):
		tether_clearance_worst_label.text = "WORST THIS RUN: --"
		tether_clearance_worst_label.add_theme_color_override("font_color", CLEARANCE_UNKNOWN_COLOR)
	else:
		tether_clearance_worst_label.text = "WORST THIS RUN: %.2fm" % _worst_clearance_meters
		tether_clearance_worst_label.add_theme_color_override("font_color", _clearance_color(_worst_clearance_meters))


## Shared by both clearance labels above -- see CLEARANCE_YELLOW_THRESHOLD_METERS'
## own comment for the band values.
func _clearance_color(value: float) -> Color:
	if value <= 0.0:
		return TURNS_DANGER_COLOR
	elif value <= CLEARANCE_YELLOW_THRESHOLD_METERS:
		return TURNS_WARNING_COLOR
	else:
		return TURNS_OK_COLOR


## Trailing dot placed just after TURNS's actual rendered text width
## (not a fixed offset), same reasoning as heading_sphere.gd's PITCH/
## ROLL row -- so it never overlaps the number regardless of sign or
## how many digits it grows to.
func _draw() -> void:
	var font: Font = turns_label.get_theme_font("font")
	var font_size: int = turns_label.get_theme_font_size("font_size")
	var text_size: Vector2 = font.get_string_size(
		turns_label.text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size
	)
	var dot_center: Vector2 = turns_label.position + Vector2(
		text_size.x + TURNS_DOT_GAP + TURNS_DOT_RADIUS, turns_label.size.y / 2.0
	)
	draw_circle(dot_center, TURNS_DOT_RADIUS, _turns_dot_color)


func _on_depth_reset_pressed() -> void:
	_rov.reset_depth_reference()
	_flash(depth_reset_flash_label)


func _on_turns_reset_pressed() -> void:
	RovState.reset_turns_counter()
	_flash(turns_reset_flash_label)


func _flash(label: Label) -> void:
	label.visible = true
	await get_tree().create_timer(FLASH_DURATION_SECONDS).timeout
	label.visible = false
