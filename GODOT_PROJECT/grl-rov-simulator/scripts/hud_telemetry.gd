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
## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix, clearance-
## readout expansion task). See _update_clearance_readout's own
## comment.
@export var tether_clearance_session_label_path: NodePath
@export var tether_wrap_status_label_path: NodePath
@export var tether_safety_pass_label_path: NodePath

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

## On/off status colors for the WRAP/SAFETY PASS indicators (clearance-
## readout expansion task) -- a simple dim/bright pair, not the
## red/amber/green distance scale above, since these are boolean
## status flags, not distances (see this task's own brief). Bright
## reuses TURNS_OK_COLOR (green already reads as "something the pilot
## should notice is working," not alarming) rather than introducing a
## fourth color into the HUD's palette.
const STATUS_IDLE_COLOR: Color = Color(0.6, 0.6, 0.6, 1.0)
const STATUS_ACTIVE_COLOR: Color = TURNS_OK_COLOR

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
var tether_clearance_session_label: Label
var tether_wrap_status_label: Label
var tether_safety_pass_label: Label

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
## Snapshot of live_clearance_member_name/_rov.global_position/
## _run_elapsed_seconds taken at the exact moment _worst_clearance_meters
## was last SET (i.e. whenever a new reading beats the current worst),
## not read independently afterward -- clearance-readout expansion task,
## exists so a bad reading is traceable to where/when it happened, not
## just that it happened (see this task's own brief: the previous
## version's "WORST THIS RUN" alone couldn't answer either question).
## Only meaningful once _worst_clearance_meters is no longer INF.
var _worst_clearance_member: String = ""
var _worst_clearance_position: Vector3 = Vector3.ZERO
var _worst_clearance_elapsed_seconds: float = 0.0
## Elapsed seconds since the last undock (or scene start, before the
## first undock) -- a plain per-frame accumulator, not wall-clock time,
## so it pauses correctly if the game itself is ever paused. Reset
## alongside _worst_clearance_meters on undock; read (not reset) by the
## session-worst capture below, which needs "how far into THIS run"
## even though it doesn't reset with the run itself.
var _run_elapsed_seconds: float = 0.0

## Same fields as the run-worst trio above, but for the SESSION-worst
## (clearance-readout expansion task) -- deliberately does NOT reset on
## undock (see this var's own reset key, different from
## reset_tether_clearance, in _update_clearance_readout), so a bad
## reading survives a redock instead of being silently lost the moment
## _worst_clearance_meters resets.
var _session_worst_clearance_meters: float = INF
var _session_worst_clearance_member: String = ""
var _session_worst_clearance_position: Vector3 = Vector3.ZERO
var _session_worst_clearance_elapsed_seconds: float = 0.0

## Tracks tms.gd's own _safety_pass_engaged_count (a lifetime total,
## never reset there -- see that var's own comment in tms.gd) frame to
## frame, purely to derive two THIS-SCRIPT-OWNED things from it without
## ever writing back to tms.gd: (1) whether it changed since the last
## frame this script checked (an "engaged this frame" edge, at this
## script's own _process cadence -- tms.gd's own rope sim already runs
## on the same idle-frame cadence, via _update_tether_visual, so this
## lines up with "this frame" at the resolution the HUD itself updates
## anyway), and (2) a running count for "this run" derived as
## current_total - _safety_pass_count_baseline, where the baseline gets
## re-captured on every undock -- same "baseline offset, not an
## independently-maintained counter" approach _worst_clearance_meters'
## own reset already uses in spirit, so this script never needs to
## increment anything itself, only read tms.gd's own authoritative
## total.
var _prev_safety_pass_total: int = 0
var _safety_pass_count_baseline: int = 0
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
	tether_clearance_session_label = get_node(tether_clearance_session_label_path)
	tether_wrap_status_label = get_node(tether_wrap_status_label_path)
	tether_safety_pass_label = get_node(tether_safety_pass_label_path)

	depth_reset_flash_label.visible = false
	turns_reset_flash_label.visible = false
	depth_reset_button.pressed.connect(_on_depth_reset_pressed)
	turns_reset_button.pressed.connect(_on_turns_reset_pressed)
	_prev_docked = RovState.docked
	## Baseline, not zero -- tms.gd's _safety_pass_engaged_count may
	## already be nonzero by the time this HUD node's own _ready() runs
	## (autoload/scene init order isn't something this script should
	## assume), so "this run's" count starts genuinely at zero relative
	## to whatever tms.gd's own lifetime total already was, not
	## accidentally counting everything that happened before this HUD
	## existed.
	_safety_pass_count_baseline = _tms.get("_safety_pass_engaged_count")
	_prev_safety_pass_total = _safety_pass_count_baseline


func _process(delta: float) -> void:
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

	_update_clearance_readout(delta)


## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix) -- live tether-
## clearance HUD readout. Pure display/tracking logic: reads
## tms.gd's own read-only live_clearance_meters/live_clearance_member_name
## (see that pair's own comment for the guarantee those never feed back
## into simulation/routing/correction) and formats them, plus owns the
## "worst this run"/"worst this session" running-minimum state (see
## those vars' own comments), the WRAP and SAFETY PASS status readouts,
## and every reset path for all of it -- none of that state lives in
## tms.gd, keeping the production simulation script free of HUD-only
## bookkeeping.
func _update_clearance_readout(delta: float) -> void:
	var live: float = _tms.get("live_clearance_meters")
	var live_member: String = _tms.get("live_clearance_member_name")

	if is_inf(live):
		tether_clearance_label.text = "TETHER CLEARANCE: --"
		tether_clearance_label.add_theme_color_override("font_color", CLEARANCE_UNKNOWN_COLOR)
	else:
		var member_suffix: String = " (%s)" % live_member if live_member != "" else ""
		tether_clearance_label.text = "TETHER CLEARANCE: %.2fm%s" % [live, member_suffix]
		tether_clearance_label.add_theme_color_override("font_color", _clearance_color(live))

	_run_elapsed_seconds += delta

	## Auto-reset on undock (falling edge of RovState.docked) -- a
	## fresh mission run shouldn't inherit the previous run's worst
	## reading, elapsed-time clock, or safety-pass "this run" baseline.
	## Checked every frame alongside the live reading above rather than
	## via a signal -- see _prev_docked's own comment. Deliberately does
	## NOT touch the session-worst state -- that's the entire point of
	## it existing separately, see its own comment.
	var docked_now: bool = RovState.docked
	if _prev_docked and not docked_now:
		_worst_clearance_meters = INF
		_worst_clearance_member = ""
		_worst_clearance_position = Vector3.ZERO
		_worst_clearance_elapsed_seconds = 0.0
		_run_elapsed_seconds = 0.0
		_safety_pass_count_baseline = _tms.get("_safety_pass_engaged_count")
	_prev_docked = docked_now

	## Manual resets -- reset_tether_clearance (K) resets ONLY the run-
	## worst (same scope as the undock auto-reset above, minus the
	## elapsed-clock/safety-pass-baseline reset, since those are tied to
	## the RUN itself continuing, not to the worst-reading record within
	## it); reset_tether_clearance_session (B) resets ONLY the session-
	## worst. See this task's own report for confirmation these are two
	## different keys.
	if Input.is_action_just_pressed("reset_tether_clearance"):
		_worst_clearance_meters = INF
		_worst_clearance_member = ""
		_worst_clearance_position = Vector3.ZERO
		_worst_clearance_elapsed_seconds = 0.0
	if Input.is_action_just_pressed("reset_tether_clearance_session"):
		_session_worst_clearance_meters = INF
		_session_worst_clearance_member = ""
		_session_worst_clearance_position = Vector3.ZERO
		_session_worst_clearance_elapsed_seconds = 0.0

	## Captured at the moment each record is actually SET, not read back
	## independently later -- see this task's own brief: knowing WHERE/
	## WHEN a bad reading happened is the whole point of these fields.
	if not is_inf(live):
		if live < _worst_clearance_meters:
			_worst_clearance_meters = live
			_worst_clearance_member = live_member
			_worst_clearance_position = _rov.global_position
			_worst_clearance_elapsed_seconds = _run_elapsed_seconds
		if live < _session_worst_clearance_meters:
			_session_worst_clearance_meters = live
			_session_worst_clearance_member = live_member
			_session_worst_clearance_position = _rov.global_position
			_session_worst_clearance_elapsed_seconds = _run_elapsed_seconds

	_format_worst_label(tether_clearance_worst_label, "WORST THIS RUN", _worst_clearance_meters, _worst_clearance_member, _worst_clearance_position, _worst_clearance_elapsed_seconds)
	_format_worst_label(tether_clearance_session_label, "WORST THIS SESSION", _session_worst_clearance_meters, _session_worst_clearance_member, _session_worst_clearance_position, _session_worst_clearance_elapsed_seconds)

	_update_wrap_status_readout(live)
	_update_safety_pass_readout()


## Shared by the run-worst and session-worst labels -- both display the
## same four captured fields (value, member, world position, elapsed
## time since the capturing run's own last undock), just from different
## backing state (see _worst_clearance_meters vs.
## _session_worst_clearance_meters's own comments for what resets each).
func _format_worst_label(label: Label, prefix: String, value: float, member: String, position: Vector3, elapsed_seconds: float) -> void:
	if is_inf(value):
		label.text = "%s: --" % prefix
		label.add_theme_color_override("font_color", CLEARANCE_UNKNOWN_COLOR)
		return
	var member_suffix: String = " (%s)" % member if member != "" else ""
	label.text = "%s: %.2fm%s\n  @ T+%.1fs  pos(%.1f, %.1f, %.1f)" % [prefix, value, member_suffix, elapsed_seconds, position.x, position.y, position.z]
	label.add_theme_color_override("font_color", _clearance_color(value))


## Reads RovState.wrap_detour_length_meters -- the SAME source of truth
## rov_controller.gd's own "too short" detour block already reads (see
## that var's own comment in rov_state.gd), not an independently
## recomputed value. -1.0 there is that var's own established
## convention for "no wrap active this frame." STRAIGHT reads tms.gd's
## own _last_direct_distance, the exact anchor->end distance
## _update_tether_visual already computed this same frame for the live
## rope sim -- again read, not recomputed, so this display can never
## disagree with what the routing system itself is actually working
## from. The member name shown next to ACTIVE is live_clearance_member_name
## (the CLOSEST member to the rope this frame, already established by
## the previous clearance-readout task) reused as a practical proxy for
## "the member being routed around" -- tms.gd's via-point walk doesn't
## currently expose a dedicated "which member(s) this wrap is routing
## via" name of its own, and adding one would mean touching the live
## routing function itself for a purely informational label, which this
## read-only task explicitly avoids. In practice these coincide: the
## closest rope-to-structure point is, overwhelmingly, the point the
## wrap is actively correcting.
##
## `live` is passed in from the caller's own already-fetched
## live_clearance_meters (not re-fetched here) purely so this function
## can tell "no rope this frame" (docked/near-dock, is_inf(live)) apart
## from "rope exists but is genuinely far from everything" -- in the
## first case ROUTE/STRAIGHT would otherwise show a stale
## _last_direct_distance left over from before docking (see
## tms.gd's own MIN_VISIBLE_LENGTH early-return, which resets
## live_clearance_meters but, being simulation code, is deliberately
## NOT touched here to also reset _last_direct_distance).
func _update_wrap_status_readout(live: float) -> void:
	if is_inf(live):
		tether_wrap_status_label.text = "WRAP: --\nROUTE -- / STRAIGHT --"
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)
		return

	var detour_length: float = RovState.wrap_detour_length_meters
	var straight_length: float = _tms.get("_last_direct_distance")
	var wrap_active: bool = detour_length >= 0.0
	var route_length: float = detour_length if wrap_active else straight_length

	if wrap_active:
		var live_member: String = _tms.get("live_clearance_member_name")
		var member_suffix: String = " (%s)" % live_member if live_member != "" else ""
		tether_wrap_status_label.text = "WRAP: ACTIVE%s\nROUTE %.1fm / STRAIGHT %.1fm" % [member_suffix, route_length, straight_length]
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_ACTIVE_COLOR)
	else:
		tether_wrap_status_label.text = "WRAP: INACTIVE\nROUTE %.1fm / STRAIGHT %.1fm" % [route_length, straight_length]
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)


## Reads tms.gd's own _safety_pass_engaged_count (a lifetime total that
## script never resets on its own -- see that var's own comment there)
## -- see _prev_safety_pass_total/_safety_pass_count_baseline's own
## comments for how "engaged this frame" and "this run" are both
## derived from that single total without reimplementing or duplicating
## anything _apply_wrap_safety_pass itself already tracks.
func _update_safety_pass_readout() -> void:
	var total: int = _tms.get("_safety_pass_engaged_count")
	var engaged_this_frame: bool = total != _prev_safety_pass_total
	_prev_safety_pass_total = total
	var this_run_count: int = total - _safety_pass_count_baseline

	if engaged_this_frame:
		tether_safety_pass_label.text = "SAFETY PASS: ENGAGED  (this run: %d)" % this_run_count
		tether_safety_pass_label.add_theme_color_override("font_color", STATUS_ACTIVE_COLOR)
	else:
		tether_safety_pass_label.text = "SAFETY PASS: idle  (this run: %d)" % this_run_count
		tether_safety_pass_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)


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
