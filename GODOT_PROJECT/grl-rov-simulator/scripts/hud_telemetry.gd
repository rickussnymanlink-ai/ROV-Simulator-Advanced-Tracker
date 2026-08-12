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
## ISOLATED-BRANCH FEATURE (tether-hard-pivot-autofix, penetration-log
## task). See _update_repeat_offender_readout's own comment.
@export var repeat_offender_label_path: NodePath
## Manual-testing repeatability task (tether-hard-pivot) -- raw world
## position and position relative to the TMS anchor (the one real
## tether attachment point RovState.tms_anchor_transform already
## publishes; there is no second physical anchor at Manifold or any
## other structure -- see _process's own comment), so a pilot can read
## off exact coordinates to return to a specific test spot instead of
## eyeballing the 3D view.
@export var position_label_path: NodePath
@export var rel_tms_label_path: NodePath
## LIVE GUI TESTING (tether-taut-route-solver) -- shows which router is
## actually driving the visible rope this frame. See
## _update_taut_solver_mode_readout's own comment for the three states.
@export var taut_solver_mode_label_path: NodePath
## Experimental-clone-only HUD indicator -- shows whether the leg-trace
## tracker (tms.gd's own --leg-trace/--leg-trace-csv= diagnostic
## logging) is active this session. See
## _update_leg_trace_status_readout's own comment.
@export var leg_trace_status_label_path: NodePath
## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 7 -- HUD-only smoothed kink
## display. See _update_leg_trace_status_readout's own comment.
@export var kink_smoothed_label_path: NodePath
## HUD-only diagnostic panel (Phase 1) -- compact grouped "flight data
## recorder"-style block (see _update_diagnostics_panel's own comment
## for exactly which already-established values it reuses, and why
## none of it is new tms.gd state).
@export var diagnostics_panel_label_path: NodePath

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

## Automatic penetration event log (playtest-diagnostics task) -- how
## often a "still penetrating" line gets written while a single
## penetration event is ongoing, so a multi-second dip doesn't spam one
## line per frame. The transition-to-penetrating and transition-to-
## clear lines are ALWAYS written regardless of this throttle -- only
## the in-between "still going" lines are rate-limited.
const PENETRATION_LOG_THROTTLE_SECONDS: float = 0.5

## Manual-flight frame logger (manual-testing repeatability task) -- one
## line every this-many _process calls, not every single one: at the
## project's ~60fps idle-frame rate, logging literally every frame would
## mean ~60 store_line+flush calls/sec for a session that can run
## unbounded (this is a live-piloting aid, not a short automated test),
## which is more file-I/O than a continuously-written log actually
## needs to still catch "where was I a moment ago." 6 gives ~10 lines/
## sec -- fine resolution for correlating a HUD readout to a log line
## after the fact, without the write volume of full-rate.
const MANUAL_FLIGHT_LOG_FRAME_INTERVAL: int = 6
## Rotate to a new part file after this many lines (~83 minutes at the
## ~10 lines/sec rate above) rather than letting one file grow
## unbounded across an arbitrarily long manual session -- see this
## task's own brief ("cap or rotate").
const MANUAL_FLIGHT_LOG_MAX_LINES_PER_FILE: int = 50000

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
var repeat_offender_label: Label
var position_label: Label
var rel_tms_label: Label
var taut_solver_mode_label: Label
var leg_trace_status_label: Label
var kink_smoothed_label: Label
var diagnostics_panel_label: Label

var _rov: Node3D
var _tms: Node
var _turns_dot_color: Color = TURNS_OK_COLOR
## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 7 -- HUD-only smoothed kink
## display. Time constant for the frame-rate-independent exponential
## smoothing (1 second -- smooths away the sub-second single-frame
## spikes the "converged-but-oscillating kink" investigation found,
## without lagging so far behind that a genuine sustained new severity
## takes many seconds to show up). Purely cosmetic -- never read by any
## solver/routing/tracer-logging code, only this HUD readout.
const KINK_SMOOTHING_TAU_SECONDS: float = 1.0
var _smoothed_kink_angle_deg: float = 0.0

## Item #6 live-flight-test HUD diagnostics (2026-08-11) -- this script's
## own frame-to-frame vote_fraction history, for the VOTE Δ field in
## _update_diagnostics_panel. Independent of tms.gd's own CSV-only delta
## (keyed by leg_id there -- see _leg_trace_prev_wide_axis_vote_fraction's
## own comment in tms.gd for why that copy exists separately): this one
## is keyed by whichever member live_clearance_member_name currently
## reports, reset whenever that member itself changes (a member SWITCH
## must never read as a fake vote-fraction jump). NAN/"" until the first
## real reading.
var _prev_vote_fraction: float = NAN
var _prev_vote_fraction_member: String = ""
## Pass 2's own disclosed jump range (0.52-0.57) was the direct trigger
## for this task -- 0.3 sits comfortably below that observed range while
## still well above the ordinary frame-to-frame drift a slowly-moving
## tie zone produces (see _ston_wide_axis_vote_fraction's own header
## comment in tms.gd: it's a spatial AVERAGE over many samples, which by
## construction changes smoothly as geometry moves smoothly -- a jump
## this large in one frame is the anomaly the investigation is chasing,
## not normal signal).
const VOTE_FRACTION_JUMP_THRESHOLD: float = 0.3

## Diagnostic-panel Phase 1 -- the "visible" (actually-routed) tether
## length, shared between _update_wrap_status_readout's own existing
## ROUTE/STRAIGHT line and the new diagnostics panel's TETHER line, set
## ONCE per frame inside _update_wrap_status_readout (the function that
## already computes it) rather than recomputed a second time here --
## same "compute once, share via instance state" pattern
## _compute_safety_pass_status()'s own comment already established for
## engaged_this_frame/this_run_count. -1.0 sentinel (never a real route
## length at this project's scale) means "no rope this frame" (docked/
## near-dock, is_inf(live) in _update_wrap_status_readout's own early-
## return), distinct from a real, if small, positive length.
var _route_length_meters: float = -1.0

## Elapsed seconds since THIS SCRIPT's own _ready() (i.e. since the game
## session started) -- unlike _run_elapsed_seconds below, this never
## resets on undock. Exists specifically for the penetration log's own
## "session-relative timestamp" field (see this task's own brief), which
## needs a single continuously-increasing clock spanning the whole
## PLAYTEST_PENETRATION_LOG_*.txt file, not a per-run one that would
## restart at zero (and produce duplicate/out-of-order timestamps) every
## time the pilot redocks and undocks again.
var _session_elapsed_seconds: float = 0.0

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

## Automatic penetration event log (playtest-diagnostics task) -- opened
## once in _ready(), kept open (not reopened per write) for the whole
## session, one PLAYTEST_PENETRATION_LOG_<timestamp>.txt file per game
## session (see _ready()'s own comment for the exact path/naming). null
## if the file couldn't be opened (e.g. a locked/read-only project
## directory) -- _log_penetration_event guards every write on this so a
## logging failure degrades to "no log this session" rather than a
## script error interrupting actual gameplay.
var _log_file: FileAccess = null
## Read-only, per-frame state machine mirroring live_clearance_meters'
## own >0/<=0 sign -- NOT a duplicate of any simulation state, purely
## this script's own bookkeeping for when to write START/ongoing/END
## log lines. is_inf(live) (no rope this frame, e.g. docked) counts as
## "not penetrating" so a dangling event gets a clean END line instead
## of staying open forever across a dock.
var _log_prev_penetrating: bool = false
var _log_event_start_session_elapsed: float = 0.0
var _log_next_ongoing_write_session_elapsed: float = 0.0

## REPEAT OFFENDER tracking (playtest-diagnostics task) -- counts
## transitions into penetration (NOT every throttled log line) per
## member name, so "how many separate times has this member been hit"
## rather than "how many seconds total." Whichever member has the
## highest count drives the HUD line; see
## _update_repeat_offender_readout's own comment.
var _penetration_event_count_by_member: Dictionary = {}

## Manual-flight frame logger (manual-testing repeatability task) -- a
## continuous, timestamped record of the whole manual-piloting session
## (not just penetration events), for reproducing a specific live
## moment exactly rather than from memory. Gated on _manual_log_active
## (see _ready()'s own comment for why "not headless" is the signal
## used) so this never opens/writes during the automated --tether-test/
## --rope-test/etc. headless scenarios, which already have their own
## purpose-built logging -- the task's own brief is explicit this is
## for manual-fly sessions specifically.
var _manual_log_active: bool = false
var _manual_log_file: FileAccess = null
var _manual_log_base_timestamp: String = ""
var _manual_log_part_index: int = 1
var _manual_log_line_count: int = 0
## Counts _process calls (not seconds) since this is purely a sampling
## cadence against MANUAL_FLIGHT_LOG_FRAME_INTERVAL, independent of
## _session_elapsed_seconds (which is the actual T+ value WRITTEN into
## each line).
var _manual_log_frame_counter: int = 0
## Set once in _ready() from the --tether-debug cmdline flag, same
## pattern rov_controller.gd/tms.gd already use -- a real play session
## never passes it, so this is a zero-cost no-op outside of deliberate
## debugging. Gates RovState.perf_hud_update_usec (perf-trace task,
## 2026-08-12).
var _tether_debug_logging: bool = false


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
	repeat_offender_label = get_node(repeat_offender_label_path)
	position_label = get_node(position_label_path)
	rel_tms_label = get_node(rel_tms_label_path)
	taut_solver_mode_label = get_node(taut_solver_mode_label_path)
	leg_trace_status_label = get_node(leg_trace_status_label_path)
	kink_smoothed_label = get_node(kink_smoothed_label_path)
	diagnostics_panel_label = get_node(diagnostics_panel_label_path)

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

	## Timestamped filename (year/month/day_hour/minute/second, ":" -free
	## for Windows path safety) so a new session never overwrites a
	## previous one -- see this task's own brief ("one file per game
	## session, timestamped filename"). Written to res:// (the project
	## root, GODOT_PROJECT/grl-rov-simulator/ -- the exact location named
	## in this task's own brief) rather than user://: this project has no
	## export build yet (every FileAccess.open in this codebase already
	## assumes an editor/uncompiled run, same as e.g.
	## _debug_screenshot.gd's own output path), and the brief specifically
	## wants this sitting next to the project for Snyman to find directly,
	## not buried in Godot's per-OS user-data directory. WRITE mode
	## creates a fresh, empty file (there is no distinct "append" FileAccess
	## mode in Godot -- keeping this single handle open for the whole
	## session and never reopening it is what makes every subsequent
	## store_line/store_string call behave as an append). flush() is
	## called after every write (see _log_penetration_event) rather than
	## only at session end, so a crash or force-quit doesn't lose
	## already-recorded events.
	var dt: Dictionary = Time.get_datetime_dict_from_system()
	var log_path: String = "res://PLAYTEST_PENETRATION_LOG_%04d%02d%02d_%02d%02d%02d.txt" % [dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second]
	_log_file = FileAccess.open(log_path, FileAccess.WRITE)
	if _log_file != null:
		_log_file.store_line("=== PLAYTEST PENETRATION LOG === session start %04d-%02d-%02d %02d:%02d:%02d" % [dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second])
		_log_file.store_line("Columns: [T+session-seconds] EVENT clearance member pos vel wrap route/straight safety_pass tether_length")
		_log_file.flush()
	else:
		push_warning("hud_telemetry.gd: could not open penetration log at %s (error %d) -- this session will not be logged to file" % [log_path, FileAccess.get_open_error()])

	## Manual-flight frame logger -- reuses this same _ready() call's
	## `dt` timestamp as the log's base filename (both logs start their
	## "session" at the same moment, no reason to take a second, slightly
	## later Time reading just to name a different file). "Not headless"
	## is the gate rather than checking for absence of specific --tether-
	## test/--rope-test/etc. flags: every current AND future automated
	## debug scenario in this codebase runs under --headless (see
	## CLAUDE.md's own Commands section -- every one of them is invoked
	## with --headless), so this one check covers all of them at once
	## without needing to enumerate or maintain a blocklist of test flags
	## here.
	_manual_log_active = DisplayServer.get_name() != "headless"
	if _manual_log_active:
		_manual_log_base_timestamp = "%04d%02d%02d_%02d%02d%02d" % [dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second]
		_open_manual_flight_log(1)

	_tether_debug_logging = "--tether-debug" in OS.get_cmdline_user_args()


func _process(delta: float) -> void:
	## Diagnostic-only timing (perf-trace task, 2026-08-12) -- see
	## RovState.perf_hud_update_usec's own declaring comment. Wraps this
	## entire function (every label/text assignment below plus the four
	## _update_* calls at the bottom) rather than each piece individually,
	## matching this task's own "HUD label/string formatting" granularity.
	var _perf_hud_t0: int = Time.get_ticks_usec() if _tether_debug_logging else 0
	depth_label.text = "DEPTH: %.1f M" % RovState.depth_meters
	heading_label.text = "HDG: %03d°" % (int(round(RovState.heading_degrees)) % 360)
	altitude_label.text = "ALT: %.1f M" % RovState.altitude_meters
	tether_label.text = "TETHER: %.1f M" % RovState.tether_length_meters
	docked_status_label.visible = RovState.docked
	tether_taut_label.visible = RovState.tether_detour_blocked

	## Live position readout (manual-testing repeatability task) -- raw
	## world position plus position relative to the TMS anchor
	## (RovState.tms_anchor_transform.origin, the same single source of
	## truth tms.gd's own rope draw and rov_controller.gd's taut
	## constraint already read -- not recomputed here). REL TMS, not a
	## second REL MANIFOLD: Manifold (and every other structure_selector.gd
	## entry) is a task target with its own spawn position, not a second
	## physical tether attachment point -- TMS is the only anchor this
	## project's tether system actually has, so a "REL MANIFOLD" figure
	## would imply a second anchor that doesn't exist. Easy to add a
	## structure-root-relative readout later if that's still wanted.
	var pos: Vector3 = _rov.global_position
	position_label.text = "POS: %.1f, %.1f, %.1f" % [pos.x, pos.y, pos.z]
	var rel_tms: Vector3 = pos - RovState.tms_anchor_transform.origin
	rel_tms_label.text = "REL TMS: %.1f, %.1f, %.1f" % [rel_tms.x, rel_tms.y, rel_tms.z]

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
	_update_taut_solver_mode_readout()
	_update_leg_trace_status_readout(delta)
	## Called last -- reads _route_length_meters (set inside
	## _update_wrap_status_readout, called from _update_clearance_readout
	## above) and _smoothed_kink_angle_deg (set inside
	## _update_leg_trace_status_readout above), so both are already fresh
	## for this frame by the time the panel reads them.
	_update_diagnostics_panel(delta)

	if _tether_debug_logging:
		RovState.perf_hud_update_usec = float(Time.get_ticks_usec() - _perf_hud_t0)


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
	_session_elapsed_seconds += delta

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
	var safety_pass_status: Dictionary = _compute_safety_pass_status()
	_update_safety_pass_readout(safety_pass_status["engaged_this_frame"], safety_pass_status["this_run_count"])

	_update_penetration_log(live, live_member, safety_pass_status)
	_update_repeat_offender_readout()
	_update_manual_flight_log(live, live_member, safety_pass_status)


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
## LIVE GUI TESTING (tether-taut-route-solver) -- three states, checked
## against tms.gd's own taut_solver_parallel_enabled/taut_solver_drive_
## visible_rope exports directly (reflection, same pattern every other
## readout in this file already uses for tms.gd state):
##   1. Parallel solver off entirely -- "ROUTER: DEFAULT", dim/idle
##      color, the ordinary state with zero of this task's own code
##      doing anything.
##   2. Parallel solver on, but NOT driving the visible rope -- "ROUTER:
##      DEFAULT (comparing)", still dim/idle -- the new solver is
##      computing every frame in the background (see tms.gd's own
##      _parallel_taut_result/_parallel_taut_clearance_meters), but the
##      visible rope is still the completely unmodified default router.
##   3. Parallel solver on AND driving -- "ROUTER: NEW SOLVER -- LIVE",
##      the one state that actually changes what's on screen, given a
##      bright, hard-to-miss color so it's never mistaken for the
##      default/safe state at a glance.
## Second line added (both-routers-always-computed task) whenever the
## parallel solver is on, in EITHER driving state -- same DEF/NEW
## clearance pair the manual flight log now always logs (see
## _write_manual_log_line's own comment), surfaced live while flying
## rather than only recoverable after the fact from the log file. Kept
## to one compact extra line (not a second label, not per-member detail)
## specifically because the task asked for this only "if reasonably
## simple" -- reuses this file's own existing multi-line-label
## convention (e.g. tether_wrap_status_label's own "\n"-joined text)
## rather than adding new UI nodes.
func _update_taut_solver_mode_readout() -> void:
	var parallel_enabled: bool = _tms.get("taut_solver_parallel_enabled")
	var driving: bool = _tms.get("taut_solver_drive_visible_rope")
	if not parallel_enabled:
		taut_solver_mode_label.text = "ROUTER: DEFAULT"
		taut_solver_mode_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)
		return

	var default_clearance: float = _tms.get("_default_taut_clearance_meters")
	var new_solver_clearance: float = _tms.get("_parallel_taut_clearance_meters")
	var default_field: String = "--" if is_inf(default_clearance) else "%.2fm" % default_clearance
	var new_solver_field: String = "--" if is_inf(new_solver_clearance) else "%.2fm" % new_solver_clearance
	var clearance_line: String = "DEF %s / NEW %s" % [default_field, new_solver_field]

	if not driving:
		taut_solver_mode_label.text = "ROUTER: DEFAULT (comparing)\n%s" % clearance_line
		taut_solver_mode_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)
	else:
		taut_solver_mode_label.text = "ROUTER: NEW SOLVER -- LIVE\n%s" % clearance_line
		taut_solver_mode_label.add_theme_color_override("font_color", TURNS_WARNING_COLOR)


## Experimental-clone-only HUD indicator -- shows whether tms.gd's own
## leg-trace tracker (LEG_TRACE_TRACKER_SPEC.md) is actively logging
## this session. Pure display: reads tms.gd's own existing
## _leg_trace_logging (set true only when --leg-trace was passed at
## launch) and _leg_trace_csv_path (set independently, when
## --leg-trace-csv=<path> was passed) via the same _tms.get(...)
## reverse-reference pattern every other readout in this file already
## uses (e.g. _update_clearance_readout's own live_clearance_meters
## read) -- does not duplicate, recompute, or alter either flag.
## "Active" is deliberately `_leg_trace_logging OR csv path set`, not
## `_leg_trace_logging` alone -- matches tms.gd's own already-
## established "is the tracer doing anything" gate (used at its own
## _log_leg_trace/_log_leg_trace_router early-return checks), since the
## two flags are independent (console-only, CSV-only, or both are all
## real, valid combinations) and using only one would silently mislabel
## a CSV-only session as "OFF" while it was actively writing.
## "(101 cols)" is the current LEG_TRACE_TRACKER_SPEC.md Stage 16 header
## column count -- a literal, not derived from tms.gd's own header
## string (adding a queryable accessor there was judged out of scope
## for a purely-additive HUD display task) -- update this literal by
## hand if a future stage changes the column count.
##
## History: 73 (Stage 10) -> 88 (Stage 13: rov_position/heading/pitch/
## roll, tms_commanded_tether_length_meters/payout_state/winch_speed,
## margin_x/y/z, leg_allocated_length_delta, total_allocated_length_
## all_legs, length_conservation_error) -> 91 (Stage 14: hud_worst_
## clearance_meters/member/elapsed_seconds) -> 92 (Stage 15: kink_
## nearest_sample_index) -> 98 (Stage 16 Items 1/2/5/6: kink_angle_deg_
## pre_substep/post_substep, reseed_count/reseed_this_frame, would_be_
## chosen_wide_axis_with_hysteresis, command_line_args) -> 101 (Item #6
## live-flight-test task, 2026-08-11: wide_axis_a_vote_fraction/wide_
## axis_a_vote_fraction_delta/wide_axis_selected_side, appended to fix
## the stale chosen_wide_axis/path_along_wide_axis_a/b columns -- see
## tms.gd's own _leg_trace_csv_header_string comment) -> 103 (TETHER_
## INVESTIGATION_LOG.md gap, tooling task, 2026-08-12: correction_local_
## dominant_axis/correction_local_dominant_axis_flip, closing the gap
## that investigation flagged -- this same data only ever existed in
## [EASED_PASS_DEBUG]/[SAFETY_PASS_DEBUG] console prints before). Kept
## in sync THIS time (see Stage 15's own comment above for the 88-cols
## staleness this exact literal was found with before) -- updated in the
## same task that changed the real count, not left for a future fix.
func _update_leg_trace_status_readout(delta: float) -> void:
	var console_active: bool = _tms.get("_leg_trace_logging")
	var csv_path: String = _tms.get("_leg_trace_csv_path")
	var csv_active: bool = csv_path != ""
	## LEG_TRACE_TRACKER_SPEC.md Stage 16, Item 7 -- HUD-only smoothed
	## kink display. See this stage's own spec section for why this is a
	## fully independent, redundant computation (reading _tms.get("_rope_
	## points") directly, the same byte-for-byte max_kink_angle_deg
	## formula _debug_rope_test.gd's own --rope-test-incremental-payout
	## mode already uses) rather than a read of any tms.gd tracer/CSV
	## state -- the raw kink_angle_deg CSV column (Stage 3/15) is
	## completely untouched by this addition. Only computed/shown while
	## the tracker itself is active (same console_active/csv_active check
	## above) -- _rope_points reads as stale/default otherwise and this
	## whole diagnostic display wouldn't be meaningful.
	if console_active or csv_active:
		var kink_rope_points: PackedVector3Array = _tms.get("_rope_points")
		var kink_raw_max_deg: float = 0.0
		for kink_i in range(1, kink_rope_points.size() - 1):
			var kink_seg_in: Vector3 = kink_rope_points[kink_i] - kink_rope_points[kink_i - 1]
			var kink_seg_out: Vector3 = kink_rope_points[kink_i + 1] - kink_rope_points[kink_i]
			if kink_seg_in.length() < 0.0001 or kink_seg_out.length() < 0.0001:
				continue
			kink_raw_max_deg = maxf(kink_raw_max_deg, rad_to_deg(kink_seg_in.angle_to(kink_seg_out)))
		## Frame-rate-independent exponential smoothing (alpha derived
		## from delta and KINK_SMOOTHING_TAU_SECONDS, not a fixed lerp
		## weight) -- smooths identically whether running at 30fps or
		## 144fps, same rationale every real-time filter on this branch
		## already follows.
		var kink_alpha: float = 1.0 - exp(-delta / KINK_SMOOTHING_TAU_SECONDS)
		_smoothed_kink_angle_deg = lerpf(_smoothed_kink_angle_deg, kink_raw_max_deg, kink_alpha)
		kink_smoothed_label.text = "KINK (smoothed): %.1f°" % _smoothed_kink_angle_deg
		kink_smoothed_label.add_theme_color_override("font_color", TURNS_OK_COLOR)
		kink_smoothed_label.visible = true
	else:
		kink_smoothed_label.visible = false

	if not console_active and not csv_active:
		leg_trace_status_label.text = "TRACKER: OFF"
		leg_trace_status_label.add_theme_color_override("font_color", TURNS_DANGER_COLOR)
		return

	var status_line: String = "TRACKER: ACTIVE (103 cols)"
	if csv_active:
		leg_trace_status_label.text = "%s\n%s" % [status_line, csv_path]
	else:
		leg_trace_status_label.text = "%s\n(console only, no CSV)" % status_line
	leg_trace_status_label.add_theme_color_override("font_color", TURNS_OK_COLOR)


## HUD-only diagnostic panel, Phase 1 (compact "flight data recorder"-
## style block, mirroring the STYLE of the Gemini-clone screenshot
## Snyman referenced -- not its content, which is a different project's
## own tracked data). Every field below is either a raw property read
## (pos, same single `_rov.global_position` read position_label's own
## code in _process already does), an existing tms.gd @export/state
## already read elsewhere in this file via the same `_tms.get(...)`
## reflection pattern (live_clearance_meters/live_clearance_member_name,
## same as _update_clearance_readout; tether_tube_radius, a plain
## @export in tms.gd; _leg_trace_logging/_leg_trace_csv_path, same as
## _update_leg_trace_status_readout), a value this file already computes
## once per frame for another label and shares via instance state
## (_route_length_meters, set in _update_wrap_status_readout;
## _smoothed_kink_angle_deg, set in _update_leg_trace_status_readout --
## both called earlier in _process than this function), or a pure Godot
## engine API (Engine.get_frames_per_second(), the frame's own delta) --
## zero new tms.gd state, zero recomputation of anything tms.gd itself
## already owns. Phase 2 fields (margin_x/margin_z, penetration_depth_
## meters, contact_multiplicity, is_plate_like/is_post_like) are NOT
## included here -- see this task's own report for the readability
## findings on those, not added to the panel without separate
## authorization per this task's own brief.
func _update_diagnostics_panel(delta: float) -> void:
	var pos: Vector3 = _rov.global_position
	var live: float = _tms.get("live_clearance_meters")
	var live_member: String = _tms.get("live_clearance_member_name")
	var tube_radius: float = _tms.get("tether_tube_radius")

	var member_field: String = live_member if live_member != "" else "--"
	var clearance_field: String = "--" if is_inf(live) else "%.2fm" % live
	var surface_field: String = "--" if is_inf(live) else "%.2fm" % (live - tube_radius)
	var visible_field: String = "--" if _route_length_meters < 0.0 else "%.1fm" % _route_length_meters
	var total_field: String = "%.1fm" % RovState.tether_length_meters

	## Same console_active/csv_active gate _update_leg_trace_status_readout
	## already uses to decide whether _smoothed_kink_angle_deg means
	## anything this frame -- read a second time here (cheap reflection,
	## same repeated-read convention this file already established for
	## e.g. live_clearance_member_name, read independently by both
	## _update_clearance_readout and _update_wrap_status_readout) rather
	## than threading a third value through, so this function stays
	## self-contained and reads its own gate directly.
	var console_active: bool = _tms.get("_leg_trace_logging")
	var csv_active: bool = (_tms.get("_leg_trace_csv_path") as String) != ""
	var kink_field: String = ("%.1f°" % _smoothed_kink_angle_deg) if (console_active or csv_active) else "--"

	## TEMPORARY DEBUG LINE (2026-08-10, OPEN ITEM #6 live-flight guidance
	## only -- Snyman's own next flight test decides whether this stays or
	## gets stripped, NOT committed yet). Fully independent, redundant
	## computation mirroring LEG_TRACE_TRACKER_SPEC.md Stage 10's own
	## wide_axis_a/wide_axis_b/chosen_wide_axis formula (tms.gd's
	## `_log_leg_trace_router`, itself mirroring `_closest_point_on_box_
	## boundary_3d`'s own `is_plate_like` branch) -- reads ONLY already
	## externally-readable tms.gd state (`_wrap_members`, `_rope_points`,
	## `global_transform`), same "compute redundantly, touch no solver/
	## routing code" rule Item 7's own smoothed-kink readout above already
	## established. Zero new tms.gd state added; `_find_via_points`/
	## `_first_crossing_in_segment` not touched. Bound to `live_member`
	## (the same currently-relevant member this panel's own MEMBER field
	## above already shows) rather than a specific via-point index -- see
	## this same comment's own prior revision (raw-number version) for why:
	## there is no externally-readable "which leg is via-point 0 this
	## frame" without adding new tms.gd state, and `live_member` is the
	## closest already-available proxy for "the member the tether is
	## currently routed against."
	##
	## Replaces the prior raw-number "WIDE AXIS A/B: <a> / <b>" line with a
	## visual centering gauge, per this task's own explicit instruction --
	## the pilot needs to visually center the ROV (drive path_along_wide_
	## axis_a/b toward a tie) BEFORE paying out tether, which a bar is
	## much faster to read at a glance mid-flight than two raw floats.
	var path_along_wide_axis_a: float = NAN
	var path_along_wide_axis_b: float = NAN
	var wide_axis_chosen_letter: String = "NONE"
	if live_member != "":
		var wrap_members: Array = _tms.get("_wrap_members")
		var bound_member: Dictionary = {}
		for m in wrap_members:
			if m["name"] == live_member:
				bound_member = m
				break
		if not bound_member.is_empty() and bound_member.get("is_plate_like", false):
			var thin_axis: int = bound_member["thin_axis"]
			var wide_axis_a: int = (thin_axis + 1) % 3
			var wide_axis_b: int = (thin_axis + 2) % 3
			var wide_axis_rope_points: PackedVector3Array = _tms.get("_rope_points")
			if wide_axis_rope_points.size() >= 2:
				var tms_global_transform: Transform3D = _tms.get("global_transform")
				var overall_dir_world: Vector3 = tms_global_transform.basis * (wide_axis_rope_points[wide_axis_rope_points.size() - 1] - wide_axis_rope_points[0])
				var member_transform: Transform3D = bound_member["transform"]
				var escape_dir_local: Vector3 = member_transform.basis.inverse() * overall_dir_world
				var path_by_axis: PackedFloat32Array = PackedFloat32Array([escape_dir_local.x, escape_dir_local.y, escape_dir_local.z])
				path_along_wide_axis_a = absf(path_by_axis[wide_axis_a])
				path_along_wide_axis_b = absf(path_by_axis[wide_axis_b])
				## Same path-direction tie-break `_closest_point_on_box_
				## boundary_3d`/Stage 10's own tracer use (tms.gd:8211-
				## 8218/4648-4656) -- "NONE" only in the degenerate
				## exactly-zero-escape-direction case, matching their own
				## fallback trigger condition (never reached on the live
				## correction path, kept here only so this redundant
				## HUD-side copy can't divide by zero / index garbage).
				if escape_dir_local != Vector3.ZERO:
					var chosen_axis_index: int = wide_axis_a if path_along_wide_axis_a <= path_along_wide_axis_b else wide_axis_b
					match chosen_axis_index:
						0: wide_axis_chosen_letter = "x"
						1: wide_axis_chosen_letter = "y"
						_: wide_axis_chosen_letter = "z"

	var wide_axis_gauge_field: String = _wide_axis_gauge_text(path_along_wide_axis_a, path_along_wide_axis_b, wide_axis_chosen_letter)

	## Item #6 live-flight-test HUD diagnostics (2026-08-11) -- the fields
	## flagged as missing in the layout task's own report. Real values,
	## not a redundant approximation: read from tms.gd's own always-on
	## _live_wide_axis_vote_fraction_by_member/_live_wide_axis_selected_
	## side_by_member (populated at the actual correction call sites, see
	## those dicts' own header comment in tms.gd), unlike the STALE
	## global-vector gauge above (still left untouched -- Snyman's own
	## call on whether it stays, per its own "NOT committed yet" comment).
	## -1.0/"N/A" sentinel (member not being corrected by any pass THIS
	## frame) shown as "--", not a fabricated reading.
	var vote_fraction_by_member: Dictionary = _tms.get("_live_wide_axis_vote_fraction_by_member")
	var selected_side_by_member: Dictionary = _tms.get("_live_wide_axis_selected_side_by_member")
	var vote_fraction: float = float(vote_fraction_by_member.get(live_member, -1.0)) if live_member != "" else -1.0
	var selected_side: String = String(selected_side_by_member.get(live_member, "N/A")) if live_member != "" else "N/A"
	var vote_field: String = "--" if vote_fraction < 0.0 else "%.3f" % vote_fraction

	## Frame-to-frame delta -- this SCRIPT's own state (see _prev_vote_
	## fraction's own header comment for why it's independent of tms.gd's
	## own CSV-only copy), reset on a member switch. The single most
	## important field per this task's own brief -- flagged both in text
	## (JUMP tag) and by flashing the WHOLE panel's font color, since this
	## plain Label (unlike a RichTextLabel) can't color one line alone
	## without a node-type change this layout-only panel doesn't warrant.
	var vote_delta: float = NAN
	if vote_fraction >= 0.0:
		if live_member == _prev_vote_fraction_member and _prev_vote_fraction >= 0.0:
			vote_delta = vote_fraction - _prev_vote_fraction
		_prev_vote_fraction = vote_fraction
	else:
		_prev_vote_fraction = NAN
	_prev_vote_fraction_member = live_member
	var vote_jumped: bool = not is_nan(vote_delta) and absf(vote_delta) > VOTE_FRACTION_JUMP_THRESHOLD
	var vote_delta_field: String = ("--" if is_nan(vote_delta) else "%+.3f" % vote_delta) + ("  *** JUMP ***" if vote_jumped else "")
	if vote_jumped:
		diagnostics_panel_label.add_theme_color_override("font_color", TURNS_DANGER_COLOR)
	else:
		diagnostics_panel_label.remove_theme_color_override("font_color")

	## Tie-proximity/asymmetry -- |vote_fraction - 0.5|, small = close to
	## the true 50/50 tie the chosen_wide_axis >= 0.5 threshold flips on
	## (tms.gd's own _closest_point_on_box_boundary_3d), i.e. the
	## geometric configuration most prone to a real flip next frame.
	## Reuses the same 0.05 near-tie band the wide-axis gauge's own "***
	## TIE ZONE ***" tag above already established (_wide_axis_gauge_text),
	## not a new, independently-chosen number.
	var tie_proximity: float = absf(vote_fraction - 0.5) if vote_fraction >= 0.0 else NAN
	var tie_proximity_field: String = "--" if is_nan(tie_proximity) else "%.3f%s" % [tie_proximity, ("  (TIE ZONE)" if tie_proximity < 0.05 else "")]

	## Raw (unsmoothed) live kink -- tms.gd's own always-on _live_kink_
	## angle_deg (see that var's own header comment for why it's a
	## separate copy from this script's own gated/smoothed kink_field
	## above), shown alongside the smoothed KINK line so a real oscillation
	## (raw bouncing while smoothed stays flat) is visible by comparison.
	var live_kink_raw: float = _tms.get("_live_kink_angle_deg")
	var live_kink_field: String = "--" if is_nan(live_kink_raw) else "%.1f°" % live_kink_raw

	## CONVERGED/OSCILLATION -- genuinely only meaningful while the leg-
	## trace tracker is running (see _leg_trace_live_converged/_leg_trace_
	## live_oscillation_by_member's own header comments in tms.gd for the
	## gating this reflects honestly rather than papering over), same
	## console_active/csv_active gate this function's own kink_field above
	## already uses.
	##
	## TETHER_INVESTIGATION_LOG.md stale-reading fix (2026-08-12) -- OSC
	## used to read the raw dict directly, which could show a real
	## oscillation event from thousands of frames ago as if it were
	## current (confirmed live-flight: a stale TRUE reading from one
	## member persisted 8,600+ frames after that member was last actually
	## visited). Routed through tms.gd's own _leg_trace_oscillation_
	## display_for_member (see that method's own header comment) instead,
	## via the same `_tms.call(...)` reflection idiom the debug/test
	## scripts already use elsewhere in this codebase -- the gating logic
	## and its LEG_TRACE_KINK_DELTA_MAX_GAP_FRAMES threshold live in
	## tms.gd (not duplicated here) since that constant has no reflection
	## path from this script. "" (stale/unknown) reads as "--", same as
	## every other sentinel this panel already shows.
	var converged_field: String = "--"
	var oscillation_field: String = "--"
	if console_active or csv_active:
		var converged: bool = _tms.get("_leg_trace_live_converged")
		converged_field = "YES" if converged else "NO"
		if live_member != "":
			var oscillation_display: String = String(_tms.call("_leg_trace_oscillation_display_for_member", live_member, Engine.get_physics_frames()))
			if oscillation_display != "":
				oscillation_field = oscillation_display

	## TETHER_INVESTIGATION_LOG.md gap (tooling task, 2026-08-12) --
	## dominant-axis/flip fields, same "real values, not a redundant
	## approximation" sourcing VOTE/SIDE above already established: read
	## from tms.gd's own always-on _live_correction_dominant_axis_by_
	## member/_live_correction_dominant_axis_flip_by_member (see those
	## dicts' own header comment in tms.gd, near the wide_axis_a_vote_
	## fraction dicts). "N/A" sentinel (member not corrected by any pass
	## THIS frame) shown as "--", same convention as MEMBER/VOTE/SIDE
	## above -- the flip field also reads "--" in that case rather than a
	## fabricated NO, since "no flip" and "no data" are different claims.
	var dominant_axis_by_member: Dictionary = _tms.get("_live_correction_dominant_axis_by_member")
	var dominant_axis_flip_by_member: Dictionary = _tms.get("_live_correction_dominant_axis_flip_by_member")
	var dominant_axis: String = String(dominant_axis_by_member.get(live_member, "N/A")) if live_member != "" else "N/A"
	var dominant_axis_field: String = "--" if dominant_axis == "N/A" else dominant_axis
	var dominant_axis_flip_field: String = "--" if dominant_axis == "N/A" else ("YES" if bool(dominant_axis_flip_by_member.get(live_member, false)) else "NO")

	## frame_index -- Engine.get_physics_frames() directly, the exact same
	## API tms.gd's own frame_index local (_log_leg_trace) already reads
	## (see that var's own line there) -- no tms.gd exposure needed, this
	## is a plain engine counter available anywhere, always-on regardless
	## of the leg-trace tracker.
	var frame_index_field: int = Engine.get_physics_frames()

	diagnostics_panel_label.text = "POS: %.1f, %.1f, %.1f\nMEMBER: %s\nCLEARANCE: %s\nCLEARANCE (SURF): %s\nTETHER: %s / %s\nKINK: %s\n%s\nVOTE: %s  SIDE: %s\nVOTE Δ: %s\nTIE PROX: %s\nKINK (live): %s\nCONVERGED: %s  OSC: %s\nAXIS: %s  FLIP: %s\nFRAME: %d\nFPS: %d  DT: %.1fms" % [
		pos.x, pos.y, pos.z, member_field, clearance_field, surface_field,
		visible_field, total_field, kink_field, wide_axis_gauge_field,
		vote_field, selected_side, vote_delta_field, tie_proximity_field, live_kink_field,
		converged_field, oscillation_field, dominant_axis_field, dominant_axis_flip_field, frame_index_field,
		Engine.get_frames_per_second(), delta * 1000.0,
	]


## TEMPORARY DEBUG HELPER (2026-08-10, OPEN ITEM #6 live-flight guidance
## only, NOT committed) -- pure string formatter for _update_diagnostics_
## panel's own "wide axis centering gauge" line above. Touches no tms.gd
## state at all; takes the two already-computed path_along_wide_axis_a/b
## magnitudes and the already-computed chosen-axis letter as plain
## arguments, per this task's own spec:
##   ratio = (a - b) / max(a + b, 0.001), clamped to [-1, 1]
##   21-char bar, "|" tick always at the middle character (index 10),
##   pointer "◆" at round((ratio + 1) / 2 * 20) -- overwrites the tick
##   when the pointer lands exactly on it (ratio == 0, a true tie), same
##   visual behavior the task's own first example shows (pointer alone,
##   no separate tick visible, when centered).
## NAN-input ("UNBOUND") bar width kept at the same 21 characters as the
## bound case for internal consistency -- the task's own UNBOUND example
## string has 23 dashes-plus-tick, one wider than its own stated "e.g. 21
## characters" spec; treated as a hand-typed inconsistency in the task's
## own illustrative text, not a real 23-vs-21 requirement, so normalized
## to 21 here rather than copied literally. Disclosed, not silently
## picked without a note.
static func _wide_axis_gauge_text(path_along_a: float, path_along_b: float, chosen_axis_letter: String) -> String:
	const BAR_WIDTH: int = 21
	const CENTER_INDEX: int = 10
	if is_nan(path_along_a) or is_nan(path_along_b):
		var unbound_bar: PackedStringArray = PackedStringArray()
		unbound_bar.resize(BAR_WIDTH)
		for i in range(BAR_WIDTH):
			unbound_bar[i] = "-"
		unbound_bar[CENTER_INDEX] = "|"
		return "A [%s] B  UNBOUND" % "".join(unbound_bar)

	var denom: float = maxf(path_along_a + path_along_b, 0.001)
	var ratio: float = clampf((path_along_a - path_along_b) / denom, -1.0, 1.0)
	var pointer_index: int = clampi(int(round((ratio + 1.0) / 2.0 * float(BAR_WIDTH - 1))), 0, BAR_WIDTH - 1)

	var bar: PackedStringArray = PackedStringArray()
	bar.resize(BAR_WIDTH)
	for i in range(BAR_WIDTH):
		bar[i] = "-"
	bar[CENTER_INDEX] = "|"
	bar[pointer_index] = "◆"

	var tie_tag: String = "  *** TIE ZONE ***" if absf(ratio) < 0.05 else ""
	return "A [%s] B  chosen=%s%s" % ["".join(bar), chosen_axis_letter, tie_tag]


func _update_wrap_status_readout(live: float) -> void:
	if is_inf(live):
		tether_wrap_status_label.text = "WRAP: --\nROUTE -- / STRAIGHT --"
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)
		_route_length_meters = -1.0
		return

	var detour_length: float = RovState.wrap_detour_length_meters
	var straight_length: float = _tms.get("_last_direct_distance")
	var wrap_active: bool = detour_length >= 0.0
	var route_length: float = detour_length if wrap_active else straight_length
	_route_length_meters = route_length

	if wrap_active:
		var live_member: String = _tms.get("live_clearance_member_name")
		var member_suffix: String = " (%s)" % live_member if live_member != "" else ""
		tether_wrap_status_label.text = "WRAP: ACTIVE%s\nROUTE %.1fm / STRAIGHT %.1fm" % [member_suffix, route_length, straight_length]
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_ACTIVE_COLOR)
	else:
		tether_wrap_status_label.text = "WRAP: INACTIVE\nROUTE %.1fm / STRAIGHT %.1fm" % [route_length, straight_length]
		tether_wrap_status_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)


## Pure formatter -- see _compute_safety_pass_status (the caller, in
## _update_clearance_readout) for where engaged_this_frame/this_run_count
## actually come from. Split into a compute step + this formatter
## (playtest-diagnostics task, was previously one function that both
## computed AND displayed) specifically so _update_penetration_log can
## read the exact same "engaged this frame" edge this label shows,
## without a second, independent read of tms.gd's own
## _safety_pass_engaged_count racing this one for who gets to consume
## the frame-to-frame diff first.
func _update_safety_pass_readout(engaged_this_frame: bool, this_run_count: int) -> void:
	if engaged_this_frame:
		tether_safety_pass_label.text = "SAFETY PASS: ENGAGED  (this run: %d)" % this_run_count
		tether_safety_pass_label.add_theme_color_override("font_color", STATUS_ACTIVE_COLOR)
	else:
		tether_safety_pass_label.text = "SAFETY PASS: idle  (this run: %d)" % this_run_count
		tether_safety_pass_label.add_theme_color_override("font_color", STATUS_IDLE_COLOR)


## Reads tms.gd's own _safety_pass_engaged_count (a lifetime total that
## script never resets on its own -- see that var's own comment there)
## -- see _prev_safety_pass_total/_safety_pass_count_baseline's own
## comments for how "engaged this frame" and "this run" are both
## derived from that single total without reimplementing or duplicating
## anything _apply_wrap_safety_pass itself already tracks. Called ONCE
## per frame from _update_clearance_readout, result shared by the HUD
## label (_update_safety_pass_readout) and the penetration log
## (_update_penetration_log).
func _compute_safety_pass_status() -> Dictionary:
	var total: int = _tms.get("_safety_pass_engaged_count")
	var engaged_this_frame: bool = total != _prev_safety_pass_total
	_prev_safety_pass_total = total
	var this_run_count: int = total - _safety_pass_count_baseline
	return {"engaged_this_frame": engaged_this_frame, "this_run_count": this_run_count}


## Automatic penetration event log (playtest-diagnostics task) -- three
## kinds of lines, all written through the same _write_log_line helper
## so their field layout can never drift apart:
##   START     -- the frame live crosses from >0 (or no reading) to <=0
##   PENETRATING (ongoing) -- while still <=0, throttled to at most once
##                            every PENETRATION_LOG_THROTTLE_SECONDS
##   END       -- the frame live crosses back to >0 (or is_inf, e.g. an
##                undock mid-penetration), includes the event's own
##                total duration
## Every field is read from an existing, already-established source of
## truth (live/live_member/safety_pass_status are the caller's own
## already-fetched values for THIS frame; _rov.global_position/
## get("linear_velocity"), RovState.wrap_detour_length_meters,
## RovState.tether_length_meters, and tms.gd's own _last_direct_distance
## are read exactly the same way the HUD labels above already read
## them) -- nothing here recomputes clearance, routing, or correction
## state independently; see this task's own brief.
func _update_penetration_log(live: float, live_member: String, safety_pass_status: Dictionary) -> void:
	## is_inf(live) (no rope this frame) counts as "not penetrating" --
	## see _log_prev_penetrating's own comment -- so a dock mid-
	## penetration still closes the event out with a clean END line
	## instead of leaving it open for the rest of the session.
	var penetrating_now: bool = not is_inf(live) and live <= 0.0

	if penetrating_now and not _log_prev_penetrating:
		_log_event_start_session_elapsed = _session_elapsed_seconds
		_log_next_ongoing_write_session_elapsed = _session_elapsed_seconds + PENETRATION_LOG_THROTTLE_SECONDS
		_write_log_line("START", live, live_member, safety_pass_status)
		_penetration_event_count_by_member[live_member] = _penetration_event_count_by_member.get(live_member, 0) + 1
	elif penetrating_now and _log_prev_penetrating:
		if _session_elapsed_seconds >= _log_next_ongoing_write_session_elapsed:
			_write_log_line("PENETRATING", live, live_member, safety_pass_status)
			_log_next_ongoing_write_session_elapsed = _session_elapsed_seconds + PENETRATION_LOG_THROTTLE_SECONDS
	elif not penetrating_now and _log_prev_penetrating:
		var duration: float = _session_elapsed_seconds - _log_event_start_session_elapsed
		## live_member is this FRAME's closest member, which may already
		## read "" /a different member the instant clearance recovers
		## past 0 -- the event's own member identity (who was actually
		## penetrated) is whatever START recorded, not necessarily
		## whatever's closest one frame later. is_inf(live) (cleared via
		## undock, not via distance) has no real clearance value to log;
		## 0.0 is printed for that case with an explicit note in the
		## END line's own event label rather than a fabricated distance.
		var end_live: float = live if not is_inf(live) else 0.0
		_write_log_line("END (undocked)" if is_inf(live) else "END", end_live, live_member, safety_pass_status, duration)

	_log_prev_penetrating = penetrating_now


## Shared formatter for every log line kind -- see _update_penetration_log's
## own comment for why every field here is a read of an already-
## established source, not a recomputation.
func _write_log_line(event_label: String, clearance: float, member: String, safety_pass_status: Dictionary, duration_seconds: float = -1.0) -> void:
	if _log_file == null:
		return
	var pos: Vector3 = _rov.global_position
	var vel: Vector3 = _rov.get("linear_velocity")
	var detour_length: float = RovState.wrap_detour_length_meters
	var wrap_active: bool = detour_length >= 0.0
	var straight_length: float = _tms.get("_last_direct_distance")
	var route_length: float = detour_length if wrap_active else straight_length
	var wrap_field: String = ("ACTIVE(%s)" % member) if wrap_active else "INACTIVE"
	var duration_suffix: String = "  duration=%.2fs" % duration_seconds if duration_seconds >= 0.0 else ""

	_log_file.store_line(
		"[T+%.3fs] %-10s clearance=%.4fm member=\"%s\" pos=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) wrap=%s route=%.2fm straight=%.2fm safety_pass_this_frame=%s safety_pass_total=%d tether_length=%.2fm%s" % [
			_session_elapsed_seconds, event_label, clearance, member,
			pos.x, pos.y, pos.z, vel.x, vel.y, vel.z,
			wrap_field, route_length, straight_length,
			"YES" if safety_pass_status["engaged_this_frame"] else "NO", safety_pass_status["this_run_count"],
			RovState.tether_length_meters, duration_suffix,
		]
	)
	## Flushed after every write, not just at session end -- see
	## _log_file's own comment: a crash/force-quit mid-session shouldn't
	## lose events that already happened.
	_log_file.flush()


## Opens (or re-opens, on rotation) the manual-flight log file -- shared
## by _ready()'s initial open and _write_manual_log_line's own rotation
## check, so there's exactly one place that builds the filename/header.
## part_index 1 gets the plain manual_flight_log_<timestamp>.txt name
## (matching this task's own brief); part_index >= 2 (a rotation) gets
## a _partN suffix instead, so a long session's later files are still
## obviously part of the same run rather than looking like separate
## sessions.
func _open_manual_flight_log(part_index: int) -> void:
	_manual_log_part_index = part_index
	var suffix: String = "" if part_index == 1 else "_part%d" % part_index
	var log_path: String = "res://manual_flight_log_%s%s.txt" % [_manual_log_base_timestamp, suffix]
	_manual_log_file = FileAccess.open(log_path, FileAccess.WRITE)
	_manual_log_line_count = 0
	if _manual_log_file != null:
		_manual_log_file.store_line("=== MANUAL FLIGHT LOG (part %d) === session start %s" % [part_index, _manual_log_base_timestamp])
		_manual_log_file.store_line("Columns: [WALL clock][T+session-seconds] EVENT depth alt hdg tether pos clearance member wrap safety_pass safety_pass_total repeat_offender taut_solver(default_clearance default_member default_via_points default_members new_solver_clearance new_solver_member new_solver_via_points new_solver_members driving) -- clearance/member above are whichever router is ACTUALLY DRIVING (see driving=); default_clearance/new_solver_clearance (and their own via_points/members) are BOTH routers' own reference-curve readings, always populated together when taut_solver!=OFF regardless of driving state")
		_manual_log_file.flush()
	else:
		push_warning("hud_telemetry.gd: could not open manual flight log at %s (error %d) -- this session will not be logged to file" % [log_path, FileAccess.get_open_error()])
		_manual_log_active = false


## Called once per _process frame from _update_clearance_readout, with
## the exact same live/live_member/safety_pass_status this frame's HUD
## labels already used -- no independent re-read of tms.gd, same
## "single source of truth per frame" pattern _update_penetration_log
## already follows. Two independent triggers write a line: the
## MANUAL_FLIGHT_LOG_FRAME_INTERVAL sampling cadence (the continuous
## background record), and the marker keybind (manual_flight_marker, N)
## firing unconditionally the instant it's pressed regardless of where
## the sampling cadence currently sits -- a marker press this task's
## brief wants flagged live must never be silently absorbed into the
## throttle and skipped.
func _update_manual_flight_log(live: float, live_member: String, safety_pass_status: Dictionary) -> void:
	if not _manual_log_active or _manual_log_file == null:
		return

	if Input.is_action_just_pressed("manual_flight_marker"):
		_write_manual_log_line("MARKER", live, live_member, safety_pass_status)

	_manual_log_frame_counter += 1
	if _manual_log_frame_counter >= MANUAL_FLIGHT_LOG_FRAME_INTERVAL:
		_manual_log_frame_counter = 0
		_write_manual_log_line("FRAME", live, live_member, safety_pass_status)


## Shared formatter for both line kinds (FRAME/MARKER) -- see
## _update_manual_flight_log's own comment for why both funnel through
## here rather than building their own text. Every field is read from
## an already-established source of truth exactly the way
## _write_log_line's own comment describes for the penetration log:
## RovState for depth/heading/altitude/tether length, _rov.global_position
## for world position, tms.gd's own live_clearance_meters/
## live_clearance_member_name/_last_direct_distance/
## _safety_pass_engaged_count (the last one read directly for the
## CUMULATIVE lifetime count this task's brief asks for, not the
## HUD label's "this run since last undock" figure), and
## _compute_worst_repeat_offender() for the same repeat-offender figure
## the HUD line itself shows.
func _write_manual_log_line(event_label: String, live: float, live_member: String, safety_pass_status: Dictionary) -> void:
	var pos: Vector3 = _rov.global_position
	var clearance_field: String = "--" if is_inf(live) else "%.4fm" % live
	var member_field: String = live_member if live_member != "" else "--"

	var detour_length: float = RovState.wrap_detour_length_meters
	var wrap_active: bool = detour_length >= 0.0
	var wrap_field: String = ("ACTIVE(%s)" % live_member) if wrap_active else "INACTIVE"

	var safety_pass_field: String = "ENGAGED" if safety_pass_status["engaged_this_frame"] else "idle"
	var safety_pass_total: int = _tms.get("_safety_pass_engaged_count")

	var worst: Dictionary = _compute_worst_repeat_offender()
	var repeat_offender_field: String = "--" if worst["count"] <= 0 else "%s(%dx)" % [worst["member"], worst["count"]]

	## LIVE GUI TESTING (tether-taut-route-solver) -- BOTH routers' own
	## reference-curve clearance, recorded on the SAME line as the live
	## PHYSICAL rope's own fields above (clearance_field/member_field,
	## whichever router actually drove _rope_points this frame), every
	## time a line is written (FRAME or MARKER).
	##
	## BOTH-ROUTERS-ALWAYS-COMPUTED (both-routers-always-computed task):
	## previously this block only ever exposed the NEW solver's own
	## reading (labeled "parallel_clearance") -- meaning "what default
	## would show" was only ever recoverable from this line while
	## driving=NO (since only then did clearance_field/member_field above
	## still reflect default). Once driving flipped to YES, clearance_
	## field/member_field started reflecting the NEW solver instead, and
	## nothing on this line any longer told you what default's own route
	## would have measured at that same instant -- exactly the format
	## ambiguity flagged in this branch's own live-flight-log analysis
	## report. tms.gd's own _default_taut_clearance_meters/_default_taut_
	## clearance_member_name (added by that same task) now give a
	## default_clearance/default_member reading that's independent of
	## driving state, printed unconditionally alongside new_solver_
	## clearance/new_solver_member -- so this line always has BOTH
	## readings, unambiguously labeled by WHICH ROUTER they're each from,
	## regardless of which one is actually driving. driving=YES/NO still
	## reflects taut_solver_drive_visible_rope, i.e. which of the two
	## this frame's clearance_field/member_field above actually came
	## from -- read alongside default_clearance/new_solver_clearance to
	## see both "what's actually on screen" and "what each router would
	## show" on one line.
	##
	## taut_solver=OFF when tms.gd's own master toggle is off (no
	## computation ran this frame at all for EITHER router beyond the
	## always-on default via-point walk -- see tms.gd's own
	## taut_solver_parallel_enabled comment) -- distinct from a real
	## reading of "--", which means "ran, found nothing to route around".
	var parallel_enabled: bool = _tms.get("taut_solver_parallel_enabled")
	var taut_solver_field: String
	if not parallel_enabled:
		taut_solver_field = "taut_solver=OFF"
	else:
		var default_clearance: float = _tms.get("_default_taut_clearance_meters")
		var default_clearance_member: String = _tms.get("_default_taut_clearance_member_name")
		var default_clearance_field: String = "--" if is_inf(default_clearance) else "%.4fm" % default_clearance
		var default_member_field: String = default_clearance_member if default_clearance_member != "" else "--"
		## default_via_points/default_members (both-routers-always-computed
		## task, follow-up addition) -- mirrors new_solver_via_points/
		## new_solver_members below exactly, same format, populated
		## whenever taut_solver_parallel_enabled is true regardless of
		## driving state, same as everything else in this block.
		## _default_taut_result only carries "found"/"via_points" (that's
		## _find_via_points' own return shape -- unlike find_taut_via_
		## points_sag_aware, it doesn't return member names inline), so
		## the member LIST here comes from _prev_via_point_members
		## instead -- set unconditionally at the end of every
		## _find_via_points call (tms.gd's own comment on that var
		## confirms this), so it's already exactly this frame's default
		## sequence by the time this line reads it.
		var default_result: Dictionary = _tms.get("_default_taut_result")
		var default_via_points: Array = default_result.get("via_points", [])
		var default_members: Array = _tms.get("_prev_via_point_members")

		var parallel_result: Dictionary = _tms.get("_parallel_taut_result")
		var new_solver_via_points: Array = parallel_result.get("via_points", [])
		var new_solver_members: Array = parallel_result.get("via_point_members", [])
		var new_solver_clearance: float = _tms.get("_parallel_taut_clearance_meters")
		var new_solver_clearance_member: String = _tms.get("_parallel_taut_clearance_member_name")
		var new_solver_clearance_field: String = "--" if is_inf(new_solver_clearance) else "%.4fm" % new_solver_clearance
		var new_solver_member_field: String = new_solver_clearance_member if new_solver_clearance_member != "" else "--"

		var driving: bool = _tms.get("taut_solver_drive_visible_rope")
		taut_solver_field = "default_clearance=%s default_member=\"%s\" default_via_points=%d default_members=%s new_solver_clearance=%s new_solver_member=\"%s\" new_solver_via_points=%d new_solver_members=%s driving=%s" % [
			default_clearance_field, default_member_field, default_via_points.size(), default_members,
			new_solver_clearance_field, new_solver_member_field, new_solver_via_points.size(), new_solver_members,
			"YES" if driving else "NO",
		]

	_manual_log_file.store_line(
		"[WALL %s][T+%.3fs] %-6s depth=%.2fm alt=%.2fm hdg=%05.1f tether=%.2fm pos=(%.2f,%.2f,%.2f) clearance=%s member=\"%s\" wrap=%s safety_pass=%s safety_pass_total=%d repeat_offender=%s %s" % [
			Time.get_datetime_string_from_system(), _session_elapsed_seconds, event_label,
			RovState.depth_meters, RovState.altitude_meters, RovState.heading_degrees, RovState.tether_length_meters,
			pos.x, pos.y, pos.z, clearance_field, member_field,
			wrap_field, safety_pass_field, safety_pass_total, repeat_offender_field, taut_solver_field,
		]
	)
	## Flushed after every write -- same crash/force-quit reasoning as
	## _log_file's own comment; a manual session has no defined "end"
	## the way an automated test's exit does, so there's no other
	## reliable point to flush at instead.
	_manual_log_file.flush()

	_manual_log_line_count += 1
	if _manual_log_line_count >= MANUAL_FLIGHT_LOG_MAX_LINES_PER_FILE:
		_open_manual_flight_log(_manual_log_part_index + 1)


## Compact HUD line (playtest-diagnostics task) -- whichever member has
## the most penetration-event STARTS this session (see
## _penetration_event_count_by_member's own comment: event count, not
## total seconds penetrating), so a member that's been hit many brief
## times outranks one hit once for a long time, which is the more
## actionable signal for "is this a repeatable bug at one specific
## spot." Shares the diagnostic column with the other clearance
## readouts, single line, dim gray (no reading yet) until the first
## penetration event of the session.
func _update_repeat_offender_readout() -> void:
	var worst: Dictionary = _compute_worst_repeat_offender()
	if worst["count"] <= 0:
		repeat_offender_label.text = "REPEAT OFFENDER: --"
		repeat_offender_label.add_theme_color_override("font_color", CLEARANCE_UNKNOWN_COLOR)
		return
	repeat_offender_label.text = "REPEAT OFFENDER: %s (%dx)" % [worst["member"], worst["count"]]
	repeat_offender_label.add_theme_color_override("font_color", TURNS_DANGER_COLOR)


## Pure read of _penetration_event_count_by_member, no side effects --
## split out of _update_repeat_offender_readout (manual-testing
## repeatability task) so the manual flight log's own "repeat_offender"
## column (see _write_manual_log_line) can read the exact same worst-
## member figure the HUD line shows, without duplicating this loop or
## risking the two ever disagreeing.
func _compute_worst_repeat_offender() -> Dictionary:
	var worst_member: String = ""
	var worst_count: int = 0
	for member_name in _penetration_event_count_by_member:
		var count: int = _penetration_event_count_by_member[member_name]
		if count > worst_count:
			worst_count = count
			worst_member = member_name
	return {"member": worst_member, "count": worst_count}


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
