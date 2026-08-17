extends Node
## Headless-only diagnostic: verifies the tether's Verlet rope
## simulation (tms.gd's _simulate_rope) sags/billows/stays stable,
## independent of the tether-length/docking behavior
## _debug_tether_test.gd exercises. Freezes the ROV at a fixed offset
## from the TMS (RigidBody3D.freeze holds it there with zero physics
## interference of its own) so the only thing moving is the rope, then
## periodically reads tms.gd's own rope-point state to report max
## vertical sag, lateral deviation in the current's push direction,
## chain length vs. target, and frame-to-frame point movement (the
## jitter signal). Total no-op unless --rope-test is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --rope-test --rope-test-offset=25,-2,0 --rope-test-slack=10 --rope-test-current=3,90 --rope-test-duration=10

const DEFAULT_OFFSET: Vector3 = Vector3(25.0, -2.0, 0.0)
const DEFAULT_DURATION_SECONDS: float = 10.0
const DEFAULT_LOG_INTERVAL_SECONDS: float = 1.0
## Matches rov_controller.gd's TETHER_PAY_RATE_METERS_PER_SEC -- the
## --rope-test-continuous-payout mode grows tether_length_meters at
## this same real rate instead of setting a fixed target once, so it
## reproduces the actual "paying out at a standstill" scenario a pilot
## sees rather than a single step change.
const REAL_PAY_RATE_METERS_PER_SEC: float = 5.0

var _active: bool = false
var _offset: Vector3 = DEFAULT_OFFSET
var _slack: float = 0.0
var _current_strength: float = 0.0
var _current_direction_degrees: float = 0.0
var _duration: float = DEFAULT_DURATION_SECONDS
var _dump_points: bool = false
## When > 0, flips current_direction_degrees by 180 every this many
## seconds -- proves an abrupt current reversal (a squall/wake change
## in the fiction, or just a pilot spinning current_direction_degrees
## in the editor for testing) can't destabilize the rope: acceleration
## magnitude stays bounded either way, delta is already clamped
## (ROPE_MAX_DELTA), and velocity is damped every step, so a flip
## should read as the billow direction swapping over a couple frames,
## not a spike/explosion in point movement.
var _current_flip_interval: float = 0.0
var _next_flip: float = 0.0
var _max_jitter_seen: float = 0.0
var _log_interval: float = DEFAULT_LOG_INTERVAL_SECONDS
## --rope-test-continuous-payout: starts at zero slack and grows
## tether_length_meters at REAL_PAY_RATE_METERS_PER_SEC every frame
## (mirroring rov_controller.gd's own pay-out branch) instead of
## jumping to a fixed target once -- see _run_continuous_payout.
var _continuous_payout: bool = false
## First timestamp at which max_vertical_sag crosses
## VISIBLE_SAG_THRESHOLD_METERS -- the quantitative "time to visually
## converge" figure this whole tuning pass is measured against.
## Negative until that happens.
var _time_to_visible_sag: float = -1.0
const VISIBLE_SAG_THRESHOLD_METERS: float = 0.5

## --rope-test-sag-fraction=X: overrides tms.gd's rope_sag_fraction_of_span
## (the same live value the Speed Controls panel's SAG AMOUNT slider now
## drives -- see speed_control_panel.gd) for this test run, so a sweep
## across values can be verified headlessly instead of only by eye in a
## live session. -1.0 means "leave tms.gd's own default (0.1) alone."
var _sag_fraction_override: float = -1.0
## --rope-test-sag-ramp-to=X (with --rope-test-sag-ramp-seconds=Y,
## default 1.0): ramps rope_sag_fraction_of_span linearly from
## _sag_fraction_override (or tms.gd's own default if that wasn't set)
## up to X over Y seconds, applied every frame -- simulates a pilot
## actually DRAGGING the SAG AMOUNT slider while flying, rather than a
## single step change at test start. Tests whether rapid fraction
## changes alone (via the resulting rapid target_sag/max_smooth_slack
## swings and their ROPE_RESEED_SLACK_DELTA_METERS-triggered reseeds)
## can destabilize the chain, independent of any current change.
## -1.0 means "no ramp, single step value only." (See also
## --rope-test-obstacle below for the tether-structure-collision
## branch's own dedicated scenario.)
var _sag_ramp_to: float = -1.0
var _sag_ramp_seconds: float = 1.0

## --rope-test-obstacle: turnkey scenario for the isolated
## tether-structure-collision branch -- aims the tether in a dead-
## straight line (via a small, nearly-taut _offset/_slack override,
## applied AFTER normal arg parsing so this owns both outright rather
## than depending on flag order) directly through TMS's own
## PostFrontLeft, at 2.5x that post's own local offset from TMS's
## origin (so the post sits exactly on the anchor-to-end line, at
## t=1/2.5=0.4 of the way along it) -- and reports, every log tick,
## whether any rope point currently sits inside that post's own
## collision box (OBSTACLE_POST_LOCAL_CENTER/HALF_EXTENTS below, taken
## directly from PostFrontLeftCollision's own shape/offset in
## scenes/main.tscn). With tether_structure_collision_enabled off,
## this is expected to clip straight through (a negative control); on,
## it should deflect around and never report a penetrating point.
var _obstacle_mode: bool = false
const OBSTACLE_POST_LOCAL_CENTER: Vector3 = Vector3(-1.05, 1.725, -1.05)
const OBSTACLE_POST_LOCAL_HALF_EXTENTS: Vector3 = Vector3(0.1125, 1.5, 0.1125)
## ManifoldStructure's own PostFrontLeftCollision, converted to TMS-
## LOCAL space (both StaticBody3D nodes are pure-translation, no
## rotation, in scenes/main.tscn -- so this is a constant offset, not a
## basis transform): ManifoldStructure.transform.origin (0,-50,-18) +
## its post's own local offset (-1.4,2.3,-1.4), minus
## TMS.transform.origin (0,-25,20) = (-1.4,-22.7,-39.4). Half-extents
## from BoxShape3D_structure_post's size (0.3,4,0.3)/2 -- a materially
## bigger, taller post than TMS's own (BoxShape3D_tms_post). Snyman's
## live jumping-in-and-out/cut-through repro specifically involved a
## Manifold post (structure with valves 1-6, "posts labeled 1-4"), not
## a TMS post -- see _jitter_mode's own comment for why targeting
## matters here and OBSTACLE_POST_LOCAL_CENTER above wasn't already
## sufficient to reproduce it.
const MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE: Vector3 = Vector3(-1.4, -22.7, -39.4)
const MANIFOLD_POST_HALF_EXTENTS: Vector3 = Vector3(0.15, 2.0, 0.15)
## --rope-test-obstacle-target=topframe: TMS's own TopFrameCollision
## (horizontal-member wrap-coverage task, 2026-07-15) -- local center/
## half-extents straight from BoxShape3D_tms_plate's own transform/size
## in scenes/main.tscn. Confirms coverage now actually works on a
## horizontal member (added to the structure_wrap_posts group alongside
## the 4 posts this same task added it to on TMS/Manifold/Jacket), not
## just posts -- the group's own name predates this and is now a slight
## misnomer, kept as-is rather than a mass rename across the scene file
## and every reader of it for a cosmetic-only change.
const TMS_TOPFRAME_LOCAL_CENTER: Vector3 = Vector3(0.0, 3.3375, 0.0)
const TMS_TOPFRAME_HALF_EXTENTS: Vector3 = Vector3(1.3125, 0.1125, 1.3125)
## --rope-test-obstacle-target=manifold-topframe: ManifoldStructure's
## own TopFrameCollision (new-bug investigation, 2026-07-15 -- clip-
## through observed live with the ROV STATIONARY above the Manifold
## table's top plate while slack increased via continuous payout, not
## ROV movement). Local center/half-extents converted to TMS-local
## space the same way MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE was:
## ManifoldStructure.transform.origin (0,-50,-18) + its top frame's own
## local offset (0,4.45,0), minus TMS.transform.origin (0,-25,20) =
## (0,-20.55,-38). Half-extents from BoxShape3D_structure_plate's size
## (3.5,0.3,3.5)/2 -- same wide, thin plate shape as TMS's own top
## frame, just at Manifold's actual world location, which is what this
## specific bug report was against.
const MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE: Vector3 = Vector3(0.0, -20.55, -38.0)
const MANIFOLD_TOPFRAME_HALF_EXTENTS: Vector3 = Vector3(1.75, 0.15, 1.75)
## Same conversion as MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE, for
## ManifoldStructure's BasePlatformCollision instead: local offset
## (0,0.15,0), so TMS-local = (0,-50,-18)+(0,0.15,0)-(0,-25,20) =
## (0,-24.85,-38). Same half-extents (same BoxShape3D_structure_plate).
## Snyman's report described the tether cutting through the WHOLE
## table -- top plate through to below the base plate -- so both need
## checking, not just the top.
const MANIFOLD_BASEPLATE_LOCAL_CENTER_IN_TMS_SPACE: Vector3 = Vector3(0.0, -24.85, -38.0)
const MANIFOLD_BASEPLATE_HALF_EXTENTS: Vector3 = Vector3(1.75, 0.15, 1.75)
var _obstacle_target_topframe: bool = false
var _obstacle_target_manifold_topframe: bool = false
var _obstacle_target_manifold_baseplate: bool = false
## Cold-start grace period (tether-hard-pivot branch, 2026-07-15
## live-smoke-test investigation): tms.gd's segment_correction_ease_by_depth
## deliberately moves a penetrating segment only a FRACTION of the way
## to the boundary per frame (to avoid a visual snap) rather than
## instantly, so the first frame(s) after the initial reseed always
## read as penetrating (-0.067m observed at t=0) before converging to
## the real target clearance -- confirmed via --rope-test-log-interval=0.2
## that convergence to a stable +0.050m clearance happens by t=0.2s and
## holds with zero further penetration for the remaining duration of a
## 15s run. That's the easing working as designed, not a wrap failure,
## so OBSTACLE_RESULT below excludes this window from the PASS/FAIL
## aggregate (still logged per-tick, just not counted toward the gate)
## -- otherwise every run, including a genuinely correct one, reads
## OBSTACLE_RESULT=FAIL purely from an unavoidable startup transient.
const OBSTACLE_GRACE_PERIOD_SECONDS: float = 0.3
var _obstacle_ever_penetrated: bool = false
var _obstacle_min_clearance_seen: float = INF
## Extends OBSTACLE_GRACE_PERIOD_SECONDS' own cold-start easing-transient
## reasoning to a wrap that engages MID-RUN, not just the test's overall
## start (tether-hard-pivot-autofix, 2026-07-19 sag-into-obstacle
## investigation): a --rope-test-continuous-payout scenario where the
## straight-line anchor->end never crosses anything (the actual sag-
## into-obstacle bug this branch fixes) only discovers its wrap once
## enough real sag has developed, which can be many seconds into the
## run -- well outside the original grace window, which only ever
## covered t=0. Confirmed via a live headless run that the SAME eased-
## correction cold-start transient the t=0 case already produces (a
## brief, single-frame, self-resolving negative dip while
## segment_correction_ease_by_depth ramps up from zero, same order of
## magnitude as the documented -0.067m t=0 case) also happens the first
## time detour_length transitions from -1 (no wrap) to >=0 (wrap just
## found) at ANY point in the run, not only at t=0 -- and, like the t=0
## case, resolves within a fraction of a second and never recurs for
## the rest of the run. Tracked via _wrap_newly_engaged_grace_until
## (set by _log_rope_stats, which already reads detour_length every
## tick) rather than duplicating that read here.
var _wrap_newly_engaged_grace_until: float = -1.0
var _prev_detour_active: bool = false
## Which box _log_obstacle_stats (and jitter mode's own per-tick
## penetration check) actually tests rope points against -- defaults
## to TMS's own post, overridden to MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE
## / MANIFOLD_POST_HALF_EXTENTS for jitter mode (see that mode's own
## comment). Kept as plain vars rather than always reading the consts
## directly so obstacle-stat tracking and the actual targeted geometry
## can never silently drift apart regardless of which mode is active.
var _obstacle_check_center: Vector3 = OBSTACLE_POST_LOCAL_CENTER
var _obstacle_check_half_extents: Vector3 = OBSTACLE_POST_LOCAL_HALF_EXTENTS
## --rope-test-obstacle-offset=X,Y,Z: overrides --rope-test-obstacle's
## own hardcoded (post-center * 2.5) target -- lets a test approach the
## SAME post (obstacle-stats tracking is always against
## OBSTACLE_POST_LOCAL_CENTER regardless of this override) from a
## different angle/side, for the multiple-wrap-angle scenario. -1e30
## sentinel (not a real ROV offset at this project's scale) means "use
## the default."
var _obstacle_offset_override: Vector3 = Vector3(-1e30, -1e30, -1e30)
## --rope-test-obstacle-slack= override, see _slack's own assignment in
## the obstacle_mode block for what this replaces. -1.0 sentinel means
## "use obstacle_mode's own tiny default" -- a real slack value is never
## negative at this project's scale.
var _obstacle_slack_override: float = -1.0
## --rope-test-obstacle-winch-state=idle|payout|reel_in (tether-taut-
## route-solver, Stage 23 harness-gap fill -- see LEG_TRACE_TRACKER_SPEC.
## md's own Stage 23 section 2 for the gap this closes). tms_payout_state
## (tms.gd:4876-4885) reads straight off Input.is_action_pressed("tether_
## pay_out"/"tether_reel_in"), NOT off whether tether_length_meters is
## actually changing -- so --rope-test-continuous-payout above, which
## drives tether_length_meters directly, does NOT make tms_payout_state
## read PAYING_OUT, confirmed directly in Stage 23's own verification
## pass on this exact flag (see that section). "idle" (the default) stays
## the CURRENT free behavior -- no action ever pressed, same as every
## pre-existing --rope-test mode -- so this flag is additive and changes
## no existing test's behavior when omitted or left at its default.
## "payout"/"reel_in" press the corresponding action via Input.action_
## press, the SAME mechanism _debug_tether_test.gd already uses headlessly
## for its own hold-repro/debounce tests (that file's own lines 189,
## 372-391 for the precedent this ports) -- held for the whole run, never
## released before the test's own get_tree().quit(), matching that same
## precedent (_run_hold_repro never releases tether_reel_in either).
var _obstacle_winch_state: String = "HOLDING"

## Scripted position sweep (tether-structure-collision branch): once
## started, the ROV's offset linearly interpolates from _offset (the
## normal start position) to _sweep_to over _sweep_seconds, instead of
## sitting fixed at _offset for the whole run -- lets a single headless
## pass exercise "approach an obstacle," "slide along a post," and
## "clean unwrap" scenarios (all just a straight-line position change
## over time) without needing a general waypoint-list system. If
## _sweep_oscillate is set, the sweep PING-PONGS between _offset and
## _sweep_to every _sweep_seconds for the rest of the run instead of
## holding at _sweep_to once reached -- the flicker/boundary-stress
## scenario this branch's own regression plan calls for (repeatedly
## crossing the obstacle-detection boundary rather than settling on
## one side of it).
var _sweep_to: Vector3 = Vector3.ZERO
var _sweep_seconds: float = 0.0
var _sweep_oscillate: bool = false
var _sweep_active: bool = false
## --rope-test-sweep-fixed-length (tether-hard-pivot, 2026-07-22, second
## route-transition-smoothing attempt): the sweep's own default behavior
## re-derives tether_length_meters from the LIVE distance each frame to
## keep SLACK roughly constant -- the opposite of Snyman's own live
## report (TMS, position hold horizontally, ALT swinging ~3m-31m, WRAP
## switching members purely from vertical movement with tether_length_
## meters held completely FIXED at 21.8m). This flag keeps tether_length_
## meters exactly as it was set at test start (via --rope-test-slack=,
## same as every other mode here) for the whole sweep instead of
## re-deriving it, modeling that exact scenario directly.
var _sweep_fixed_length: bool = false

## Orbit/arc-motion repro mode (tether-hard-pivot, 2026-07-22, route-
## continuity investigation) -- see tms.gd's own
## VIA_POINT_HYSTERESIS_MARGIN_METERS comment for the fix this mode
## exists to exercise. Models Snyman's own actual reported use case
## directly, which no existing mode here could: position hold + altitude
## hold engaged, flying laterally around a structure at a roughly
## constant radius, tether paying out/in as needed. _sweep_active (above)
## only ever moves in a STRAIGHT LINE between two fixed points, and
## --rope-test-incremental-payout deliberately holds the ROV FIXED at
## one offset per sample -- neither can produce the continuous, curving
## motion around a structure this task's own acceptance criterion asks
## for. Circles _orbit_center (TMS-local; defaults to Manifold's own
## TopFrame center, MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE, since
## that's the structure Snyman's own report was against) at a fixed
## _orbit_radius (horizontal distance from center) and _orbit_height
## (added to the center's own Y, not a second radius -- a flat circular
## orbit at constant altitude, matching "altitude hold engaged"),
## sweeping heading at _orbit_degrees_per_sec starting from
## _orbit_start_heading_deg. tether_length_meters is re-derived every
## frame from the LIVE orbit distance plus _orbit_slack, the same
## "stay taut, not slack-drifting as position changes" reasoning
## _sweep_active already uses for its own swept distance -- matching how
## a real player holding a roughly-constant stand-off would naturally
## keep paying in/out to match, not leaving tether_length fixed while
## position sweeps a full circle.
var _orbit_active: bool = false
var _orbit_center: Vector3 = Vector3.ZERO
var _orbit_radius: float = 8.0
var _orbit_height: float = 3.0
var _orbit_degrees_per_sec: float = 15.0
var _orbit_start_heading_deg: float = 0.0
var _orbit_slack: float = 2.0

## --rope-test-no-ease-by-depth: A/B toggle for the tether-hard-pivot
## branch's own segment-based-contact open question (does dropping the
## old pin's time ramp reintroduce a snap the moment a segment first
## registers as penetrating, or does scaling correction magnitude by
## penetration DEPTH -- tms.gd's segment_correction_ease_by_depth,
## default true -- matter). Overrides that export to false at test
## start for a direct comparison against the default; omitting this
## flag leaves tms.gd's own default (eased) in effect.
var _no_ease_by_depth: bool = false

## --rope-test-bend-target-from-reference: per-run override for
## tms.gd's bend_target_from_reference_curve (the "reference-curve-
## driven bend target" rollback toggle, see that export's own comment --
## defaults false/old-behavior, changed from a const to an export
## specifically so this flag could flip it without touching the
## compiled default). Same mechanism as _no_ease_by_depth above:
## `_tms.set(...)` at test start, omitting this flag leaves tms.gd's own
## default (false) in effect. Exists to run the 8-run A/B this exact
## toggle's own comment says is required before it can be trusted --
## see that comment in tms.gd for the two disclosed regimes this is
## meant to validate against.
var _bend_target_from_reference: bool = false

## --rope-test-taut-solver-parallel / --rope-test-taut-solver-drive
## (tether-taut-route-solver, live-GUI-testing task) -- headless CLI
## overrides for tms.gd's own taut_solver_parallel_enabled/
## taut_solver_drive_visible_rope exports, same `_tms.set(...)`-at-test-
## start mechanism every other rollback toggle on this branch already
## uses -- lets the live-wiring itself (parallel compute, and the
## drive-swap at the obstacle assignment site) be verified headlessly
## before ever touching the actual GUI/keybind, not just asserted to
## work. --rope-test-taut-solver-drive implies --rope-test-taut-solver-
## parallel (driving without the parallel computation running at all
## would be meaningless), so it sets both.
var _taut_solver_parallel_override: bool = false
var _taut_solver_drive_override: bool = false

## --rope-test-taut-solver-compare (tether-taut-route-solver, stage 1) --
## OBSERVATIONAL ONLY, never wired into what actually drives the
## simulation. Each idle tick this test runs, calls tms.gd's new
## STANDALONE find_taut_via_points(anchor, end) -- the Layer 1 taut-path
## solver, see that function's own comment in tms.gd -- with the EXACT
## SAME (anchor, end) _find_via_points itself was just driven by this
## frame (read back via tms.gd's own _last_anchor_local/_last_end_local,
## instrumentation added for exactly this purpose and otherwise unused),
## and compares its result against _prev_via_point_members (the ACTUAL,
## hysteresis-decided sequence that IS driving this frame's live rope).
## Aggregates a match/diff tick count plus the new solver's own
## iteration/convergence/oscillation diagnostics across the whole run,
## printed once at TAUT_SOLVER_COMPARE_RESULT (duration-end block below).
## Does NOT change tether_length_meters, offset, current, or any other
## test parameter, and does NOT feed find_taut_via_points' result back
## into RovState/tms.gd in any way -- stage 2 (gated on this stage's own
## report) is what would ever wire it into a live consumer.
var _taut_solver_compare: bool = false
var _taut_compare_ticks: int = 0
var _taut_compare_diff_ticks: int = 0
var _taut_compare_max_insert_iterations: int = 0
var _taut_compare_max_remove_iterations: int = 0
var _taut_compare_any_not_converged: bool = false
var _taut_compare_any_oscillation: bool = false
var _taut_compare_last_logged_signature: String = ""
var _taut_compare_was_diff: bool = false

## --rope-test-taut-solver-shape-compare (tether-taut-route-solver,
## Direction-1 follow-up): resolves the one open question the Direction-1
## report left unanswered -- does live's own repeated-member via-point
## sequence (e.g. [TopFrame,TopFrame,TopFrame,TopFrame]) do anything the
## new sag-aware solver's flatter, single-instance sequence doesn't, or
## is the repetition purely an artifact of _find_via_points' own forward-
## walk re-discovery behavior? Whenever this tick's live and new via-
## point-member SEQUENCES differ (see _taut_solver_compare above) but
## reduce to the SAME SET of distinct members (i.e. the only difference
## is repetition, not which obstacles are involved), builds BOTH full
## polylines -- live's own actual Vector3 via-point positions
## (_prev_via_points_local, not just the member-name list
## _taut_solver_compare already reads) and the new solver's own
## Array[Vector3] result -- and feeds EACH through the exact same,
## UNCHANGED Layer 2 sag solve (_compute_piecewise_split_multi /
## _solve_piecewise_catenary_multi) real code already uses for the live
## reference curve, then compares the two resulting curves directly:
## total arc length, per-member minimum clearance, and point-by-point
## shape difference. Throttled to fire only when the live SEQUENCE
## itself changes since the last shape-compare (not every tick this
## condition holds), so a long sustained repeats-only divergence gets
## checked a handful of times across a run, not spammed every tick.
var _taut_shape_compare: bool = false
var _taut_shape_compare_last_checked_live_signature: String = ""

## --rope-test-jitter: (tether-hard-pivot, 2026-07-15 live-visual-check
## investigation) repro for a symptom the smooth-scripted-sweep
## scenarios never exercised -- Snyman drove the ROV live near a
## Manifold post (the structure with valves 1-6, "posts labeled 1-4"),
## tether taut enough that the too-short block was actively engaging,
## and moved the ROV up/down (Y-axis only, NOT lateral -- confirmed
## explicitly, an earlier version of this comment guessed sideways
## motion around the post and that guess was wrong) under continuous
## real-time input. The tether visibly jumped in and out and cut
## through -- on both a vertical AND a horizontal member in that same
## session (the horizontal-member case is separately root-caused: see
## MANIFOLD_POST_HALF_EXTENTS' own comment on structure_wrap_posts --
## no horizontal member is in that group at all, on any structure, so
## it has zero wrap coverage regardless of jitter; this mode only
## targets the vertical-post case). Contradicts --rope-test-obstacle's
## clean PASS, which freezes the ROV (or moves it along one smooth
## lerp) and so never runs rov_controller.gd's own _physics_process at
## all -- this mode does, by leaving the ROV UNFROZEN (and UNDOCKED --
## see _started's own comment for why that part turned out to matter)
## and driving its Y-axis FORCE every PHYSICS tick (not the idle
## _process tick every other mode here uses) with a small,
## deterministic, two-frequency wobble standing in for noisy real-time
## joystick input, positioned so the anchor-to-ROV line runs near/
## through the Manifold post (MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE)
## with slack tuned close to the wrapped-detour budget -- close enough
## that rov_controller.gd's "too short" block (_apply_tether_system,
## RovState.tether_detour_blocked) should regularly engage and
## disengage as the ROV wobbles, exactly the condition under
## investigation. Reuses _obstacle_mode's penetration-stat machinery
## (see _physics_process below) rather than duplicating it, pointed at
## _obstacle_check_center/_obstacle_check_half_extents instead of
## OBSTACLE_POST_LOCAL_CENTER/HALF_EXTENTS directly.
var _jitter_mode: bool = false
## Multiplies MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE to place the ROV
## along the anchor-post ray -- 1.0 would put the ROV exactly ON the
## post; >1.0 places it just past the post (the post sits at
## t=1/this_value along the anchor-to-ROV line), which is what a pilot
## who has just flown past/through the structure and is now sitting
## near it looks like geometrically.
var _jitter_approach: float = 1.15
## Force amplitude in Newtons, applied via apply_central_force (not a
## position offset, and not a direct linear_velocity assignment either
## -- see _physics_process's own comment for why this went through two
## revisions to land on force). Defaults close to heave_force's own
## 10.0 default in rov_controller.gd -- a pilot fighting a taut tether
## near an obstacle would plausibly be holding the vertical stick hard
## over, not nudging it.
var _jitter_amplitude: float = 9.0
var _jitter_freq_hz: float = 1.3
var _jitter_slack: float = 0.3
var _jitter_base_offset: Vector3 = Vector3.ZERO
var _jitter_time: float = 0.0
## Tracks RovState.tether_detour_blocked's own rising edges (false ->
## true) each physics tick -- a simple bool compared frame to frame,
## not a change-detection helper, since only one thing (this loop)
## ever reads it.
var _jitter_prev_detour_blocked: bool = false
var _jitter_block_engage_count: int = 0
var _jitter_last_block_engage_tick: int = -1000
## Same rising-edge tracking as _jitter_prev_detour_blocked, for
## per-tick obstacle penetration instead of the block -- see
## _physics_process's own comment on why this is checked at physics-
## tick rate rather than relying solely on _log_obstacle_stats' own
## idle-rate sampling.
var _jitter_prev_penetrating: bool = false
var _jitter_penetration_event_count: int = 0
## tms.gd's own _reseed_count, polled each physics tick -- note this
## only actually CHANGES on whichever physics tick happens to follow
## tms.gd's own _process (idle-rate, not physics-rate) call, which is
## itself part of what this test is trying to characterize.
var _jitter_prev_reseed_count: int = 0
## Reseeds counted within JITTER_RESEED_CORRELATION_WINDOW_TICKS of
## the most recent block-engage tick -- loose enough to survive the
## _process/_physics_process rate mismatch without requiring exact
## same-tick alignment between the two.
var _jitter_reseed_near_block_count: int = 0
const JITTER_RESEED_CORRELATION_WINDOW_TICKS: int = 10
var _jitter_total_ticks: int = 0

var _rov: RigidBody3D
var _tms: Node
var _started: bool = false
var _elapsed: float = 0.0
var _next_log: float = 0.0
var _prev_points: PackedVector3Array = PackedVector3Array()
## Set when --rope-test-offset= is explicitly passed -- lets jitter
## mode's own geometry block (which otherwise computes _offset from
## MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE * _jitter_approach) be
## overridden with a manually-chosen point instead, without another
## code change, for iterating on live-repro geometry from the command
## line -- see that block's own comment for why the K-multiplier
## default needed exactly this escape hatch.
var _offset_explicitly_set: bool = false

## --rope-test-incremental-payout: freezes the ROV at a fixed offset
## (Position-Hold-stationary, same freeze mechanism every other mode
## here uses) and steps RovState.tether_length_meters by
## _incremental_step every _incremental_settle_seconds, sweeping UP
## from _incremental_start to _incremental_end and then back DOWN over
## the same range -- for a live-play report (tether-hard-pivot,
## 2026-07-21) that small incremental pay-in/pay-out at a stationary
## ROV showed clearance/kink severity swinging wildly at nearly
## identical tether lengths, and the wrapped member itself (TopFrame
## <-> BasePlatform) flipping, suggesting either a near-tied escape-
## candidate flicker or a discontinuous member handoff rather than a
## static geometric routing error. Logging both directions over the
## SAME length range is the direct test for genuine hysteresis/
## bistability: if the settled state at a given length differs
## depending on whether it was reached by paying out or reeling in,
## that's real path-dependence, not just ordinary length-to-length
## geometric variation.
var _incremental_payout: bool = false
var _incremental_start: float = 0.0
var _incremental_end: float = 0.0
var _incremental_step: float = 0.2
var _incremental_settle_seconds: float = 0.5
var _incremental_phase: int = 0  ## 0 = sweeping up, 1 = sweeping down, 2 = done
var _incremental_settle_timer: float = 0.0
var _incremental_prev_member: String = ""


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg == "--rope-test":
			_active = true
		elif arg.begins_with("--rope-test-offset="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-offset=")).split(",")
			_offset = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
			_offset_explicitly_set = true
		elif arg.begins_with("--rope-test-slack="):
			_slack = float(arg.substr(len("--rope-test-slack=")))
		elif arg.begins_with("--rope-test-current="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-current=")).split(",")
			_current_strength = float(parts[0])
			_current_direction_degrees = float(parts[1])
		elif arg.begins_with("--rope-test-duration="):
			_duration = float(arg.substr(len("--rope-test-duration=")))
		elif arg == "--rope-test-dump-points":
			_dump_points = true
		elif arg.begins_with("--rope-test-current-flip-interval="):
			_current_flip_interval = float(arg.substr(len("--rope-test-current-flip-interval=")))
		elif arg.begins_with("--rope-test-log-interval="):
			_log_interval = float(arg.substr(len("--rope-test-log-interval=")))
		elif arg == "--rope-test-continuous-payout":
			_continuous_payout = true
		elif arg.begins_with("--rope-test-sag-fraction="):
			_sag_fraction_override = float(arg.substr(len("--rope-test-sag-fraction=")))
		elif arg.begins_with("--rope-test-sag-ramp-to="):
			_sag_ramp_to = float(arg.substr(len("--rope-test-sag-ramp-to=")))
		elif arg.begins_with("--rope-test-sag-ramp-seconds="):
			_sag_ramp_seconds = float(arg.substr(len("--rope-test-sag-ramp-seconds=")))
		elif arg == "--rope-test-obstacle":
			_obstacle_mode = true
		elif arg.begins_with("--rope-test-obstacle-offset="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-obstacle-offset=")).split(",")
			_obstacle_offset_override = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--rope-test-obstacle-slack="):
			_obstacle_slack_override = float(arg.substr(len("--rope-test-obstacle-slack=")))
		elif arg == "--rope-test-obstacle-winch-state=payout":
			_obstacle_winch_state = "PAYING_OUT"
		elif arg == "--rope-test-obstacle-winch-state=reel_in":
			_obstacle_winch_state = "REELING_IN"
		elif arg == "--rope-test-obstacle-winch-state=idle":
			_obstacle_winch_state = "HOLDING"
		elif arg == "--rope-test-obstacle-target=topframe":
			_obstacle_target_topframe = true
		elif arg == "--rope-test-obstacle-target=manifold-topframe":
			_obstacle_target_manifold_topframe = true
		elif arg == "--rope-test-obstacle-target=manifold-baseplate":
			_obstacle_target_manifold_baseplate = true
		elif arg.begins_with("--rope-test-sweep-to="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-sweep-to=")).split(",")
			_sweep_to = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
			_sweep_active = true
		elif arg.begins_with("--rope-test-sweep-seconds="):
			_sweep_seconds = float(arg.substr(len("--rope-test-sweep-seconds=")))
		elif arg == "--rope-test-sweep-oscillate":
			_sweep_oscillate = true
		elif arg == "--rope-test-sweep-fixed-length":
			_sweep_fixed_length = true
		elif arg == "--rope-test-no-ease-by-depth":
			_no_ease_by_depth = true
		elif arg == "--rope-test-bend-target-from-reference":
			_bend_target_from_reference = true
		elif arg == "--rope-test-taut-solver-compare":
			_taut_solver_compare = true
		elif arg == "--rope-test-taut-solver-parallel":
			_taut_solver_parallel_override = true
		elif arg == "--rope-test-taut-solver-drive":
			_taut_solver_parallel_override = true
			_taut_solver_drive_override = true
		elif arg == "--rope-test-taut-solver-shape-compare":
			_taut_solver_compare = true
			_taut_shape_compare = true
		elif arg == "--rope-test-jitter":
			_jitter_mode = true
		elif arg.begins_with("--rope-test-jitter-amplitude="):
			_jitter_amplitude = float(arg.substr(len("--rope-test-jitter-amplitude=")))
		elif arg.begins_with("--rope-test-jitter-freq="):
			_jitter_freq_hz = float(arg.substr(len("--rope-test-jitter-freq=")))
		elif arg.begins_with("--rope-test-jitter-slack="):
			_jitter_slack = float(arg.substr(len("--rope-test-jitter-slack=")))
		elif arg.begins_with("--rope-test-jitter-approach="):
			_jitter_approach = float(arg.substr(len("--rope-test-jitter-approach=")))
		elif arg == "--rope-test-incremental-payout":
			_incremental_payout = true
		elif arg.begins_with("--rope-test-incremental-start="):
			_incremental_start = float(arg.substr(len("--rope-test-incremental-start=")))
		elif arg.begins_with("--rope-test-incremental-end="):
			_incremental_end = float(arg.substr(len("--rope-test-incremental-end=")))
		elif arg.begins_with("--rope-test-incremental-step="):
			_incremental_step = float(arg.substr(len("--rope-test-incremental-step=")))
		elif arg.begins_with("--rope-test-incremental-settle-seconds="):
			_incremental_settle_seconds = float(arg.substr(len("--rope-test-incremental-settle-seconds=")))
		elif arg == "--rope-test-orbit":
			_orbit_active = true
		elif arg.begins_with("--rope-test-orbit-center="):
			var parts: PackedStringArray = arg.substr(len("--rope-test-orbit-center=")).split(",")
			_orbit_center = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--rope-test-orbit-radius="):
			_orbit_radius = float(arg.substr(len("--rope-test-orbit-radius=")))
		elif arg.begins_with("--rope-test-orbit-height="):
			_orbit_height = float(arg.substr(len("--rope-test-orbit-height=")))
		elif arg.begins_with("--rope-test-orbit-degrees-per-sec="):
			_orbit_degrees_per_sec = float(arg.substr(len("--rope-test-orbit-degrees-per-sec=")))
		elif arg.begins_with("--rope-test-orbit-start-heading="):
			_orbit_start_heading_deg = float(arg.substr(len("--rope-test-orbit-start-heading=")))
		elif arg.begins_with("--rope-test-orbit-slack="):
			_orbit_slack = float(arg.substr(len("--rope-test-orbit-slack=")))
	## Orbit mode's own default center (Manifold's TopFrame, the
	## structure Snyman's own report was against) -- only applied if no
	## explicit --rope-test-orbit-center= was given (still Vector3.ZERO,
	## this var's own declared default, at this point in the parse).
	if _orbit_active and _orbit_center == Vector3.ZERO:
		_orbit_center = MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE
	## Captured BEFORE the shared obstacle_mode block below runs (it
	## unconditionally overwrites _offset to OBSTACLE_POST_LOCAL_CENTER
	## * 2.5, checking only its own _obstacle_offset_override sentinel,
	## not _offset_explicitly_set) -- jitter mode's own geometry block
	## further down needs whatever --rope-test-offset= actually parsed
	## to, not whatever the shared block clobbers it to in between.
	var _offset_before_obstacle_block: Vector3 = _offset
	## Jitter mode reuses _obstacle_mode's post-targeting/penetration-
	## stat machinery outright (see _jitter_mode's own comment) rather
	## than duplicating it -- forcing _obstacle_mode on here, BEFORE the
	## shared block below runs, means it inherits OBSTACLE_POST_LOCAL_CENTER
	## * 2.5 targeting for free; the slack override right after restores
	## jitter's own tuned value instead of obstacle_mode's fixed 0.02.
	if _jitter_mode:
		_obstacle_mode = true
	## Applied after the whole parse loop above, not inline in it, so
	## this owns _offset/_slack outright regardless of flag order on
	## the command line -- see _obstacle_mode's own comment.
	if _obstacle_mode:
		## --rope-test-obstacle-target=topframe swaps both the aim point
		## and the stats-check box to TMS's own horizontal top frame
		## instead of a post -- see TMS_TOPFRAME_LOCAL_CENTER's own
		## comment. Checked before the offset-override below so an
		## explicit --rope-test-obstacle-offset= can still approach this
		## SAME target from a different angle, same convention the post
		## case already uses.
		if _obstacle_target_topframe:
			_obstacle_check_center = TMS_TOPFRAME_LOCAL_CENTER
			_obstacle_check_half_extents = TMS_TOPFRAME_HALF_EXTENTS
			_offset = TMS_TOPFRAME_LOCAL_CENTER * 2.5
		elif _obstacle_target_manifold_topframe:
			_obstacle_check_center = MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE
			_obstacle_check_half_extents = MANIFOLD_TOPFRAME_HALF_EXTENTS
			_offset = MANIFOLD_TOPFRAME_LOCAL_CENTER_IN_TMS_SPACE * 2.5
		elif _obstacle_target_manifold_baseplate:
			_obstacle_check_center = MANIFOLD_BASEPLATE_LOCAL_CENTER_IN_TMS_SPACE
			_obstacle_check_half_extents = MANIFOLD_BASEPLATE_HALF_EXTENTS
			_offset = MANIFOLD_BASEPLATE_LOCAL_CENTER_IN_TMS_SPACE * 2.5
		else:
			_offset = OBSTACLE_POST_LOCAL_CENTER * 2.5
		if _obstacle_offset_override.x > -1e29:
			_offset = _obstacle_offset_override
		## Deliberately tiny, not 1.0 -- verified empirically that 1.0m
		## of slack over this ~5.7m span let natural sag (~0.9m) droop
		## the chain clear of the post on its own, with or without the
		## collision pass, making it a no-op test either way. 0.02m
		## leaves almost no room to sag away from the dead-straight
		## anchor-to-end line the post sits exactly on, so the
		## UNCORRECTED path genuinely threads through solid geometry --
		## confirmed this actually penetrates with
		## tether_structure_collision_enabled=false before trusting a
		## PASS with it enabled. --rope-test-obstacle-slack= overrides
		## this default, same escape-hatch convention as
		## _obstacle_offset_override right above -- for deliberately
		## testing the OPPOSITE case, real generous slack whose SAG (not
		## the taut straight line) is what needs to cross the obstacle
		## (Manifold "WRAP: INACTIVE despite visible clipping" 2026-07-21
		## investigation).
		_slack = 0.02
		if _obstacle_slack_override >= 0.0:
			_slack = _obstacle_slack_override

	## Overrides the shared obstacle_mode block above outright -- jitter
	## mode targets the MANIFOLD post (see _jitter_mode's own comment
	## for why TMS's own post, the shared block's default, is the wrong
	## structure for this specific repro), and wants slack tuned close
	## to the wrapped-detour budget, not obstacle_mode's dead-taut
	## 0.02m, so the "too short" block actually has room to toggle on
	## and off as the ROV wobbles instead of either never engaging or
	## staying permanently engaged.
	if _jitter_mode:
		## The K-multiplier default (continue past the post along the
		## anchor-post ray) works fine for TMS's own post, whose anchor
		## and post are close together and roughly level -- it does NOT
		## generalize to the Manifold post: that ray runs from TMS
		## (world Y -25) steeply down to the post (world Y -47.7,
		## standing on the seabed), so continuing PAST the post along
		## the same ray drives the ROV even deeper, straight toward/into
		## the seabed. _jitter_approach=1.15 was believed to be far
		## enough past the post to avoid this, but was never actually
		## checked against the real seabed height function -- re-derived
		## numerically during the tether-hard-pivot-autofix Phase 1
		## runtime-verification pass (2026-07-19): at K=1.15 applied to
		## all three axes, the point lands at world Y=-51.1, ~0.9m BELOW
		## the seabed's own local surface height (~-50.2 at that XZ) --
		## still embedded, just less deeply than smaller K. This is what
		## a live headless run of --rope-test-jitter actually showed:
		## linear_velocity pinned at ~1e-5 m/s for the full 18s run
		## despite the constant 9N wobble force, and block_engagements=0
		## the entire time -- ground-contact absorbing the force exactly
		## like the original K~1.05-1.1 finding described, meaning the
		## too-short detour block and wrap correction were never actually
		## exercised by this test at all. Fix: scale ONLY the X/Z (the
		## along-ground components) by _jitter_approach and leave Y fixed
		## at the post's own center height (world Y=-47.7, 2.5m clear of
		## the seabed and centered in the post's own 4m vertical span) --
		## preserves "continue past the post horizontally" without ever
		## re-introducing the vertical ray-extrapolation that drives
		## underground. Re-verified via the same seabed height_at() math:
		## clearance_above_seabed=2.55m at this geometry, comfortable.
		## --rope-test-offset= (if passed) still overrides this entirely
		## for iterating on a hand-picked point instead.
		var manifold_post_approach_xz_only: Vector3 = Vector3(
			MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE.x * _jitter_approach,
			MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE.y,
			MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE.z * _jitter_approach,
		)
		_offset = _offset_before_obstacle_block if _offset_explicitly_set else manifold_post_approach_xz_only
		_slack = _jitter_slack
		_jitter_base_offset = _offset
		_obstacle_check_center = MANIFOLD_POST_LOCAL_CENTER_IN_TMS_SPACE
		_obstacle_check_half_extents = MANIFOLD_POST_HALF_EXTENTS

	## Overrides both the shared obstacle_mode block above AND jitter
	## mode's own override outright (see _orbit_active's own comment) --
	## sets the INITIAL offset from the orbit's own t=0 heading, same
	## role _offset already plays for every other mode's own starting
	## position in the _started block below. Per-frame heading advance
	## happens in _process itself (see that function's own orbit block),
	## not here (this only runs once, at parse time).
	if _orbit_active:
		_offset = _orbit_offset_for_heading(_orbit_center, _orbit_radius, _orbit_height, _orbit_start_heading_deg)
		_slack = _orbit_slack

	set_process(_active)
	set_physics_process(_active and _jitter_mode)


## Flat circular orbit around `center` (TMS-local) at fixed `radius`
## (horizontal distance) and `height` (added to center.y) -- shared by
## _orbit_active's own initial-offset setup (parse time, heading =
## _orbit_start_heading_deg) and its per-frame update in _process
## (heading advancing continuously with _elapsed), so both can never
## disagree about the orbit's own shape. Same sin/cos heading convention
## rov_controller.gd's _apply_water_current() and this file's own
## current_push_dir already use (0deg = -Z, increasing heading sweeps
## toward +X) -- not load-bearing here (an orbit has no "0deg = forward"
## meaning), just consistent with the rest of this codebase rather than
## an arbitrary different convention.
static func _orbit_offset_for_heading(center: Vector3, radius: float, height: float, heading_deg: float) -> Vector3:
	var heading_rad: float = deg_to_rad(heading_deg)
	return Vector3(
		center.x + radius * sin(heading_rad),
		center.y + height,
		center.z - radius * cos(heading_rad),
	)


func _process(delta: float) -> void:
	if _tms == null:
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")

	if not _started:
		_started = true
		## Jitter mode leaves the ROV UNFROZEN -- see _jitter_mode's own
		## comment for why (rov_controller.gd's _physics_process, and
		## specifically its "too short" detour-block, has to actually
		## run for this test to mean anything). RovState.undock() is
		## required too, not just unfreezing -- _apply_tether_system
		## (rov_controller.gd:361) starts with `if RovState.docked:
		## return`, an early-out that silently no-ops the ENTIRE tether
		## system including the detour-block, which every other mode
		## here never notices because it drives the rope purely through
		## tms.gd's own state and never calls into rov_controller.gd at
		## all. Confirmed via a first pass at this test that ran clean
		## with zero block engagements the whole run -- looked like "no
		## bug here" until JITTER_DIAG logging showed distance exceeding
		## tether_length with detour_blocked staying false regardless,
		## which only makes sense if the whole function was a no-op.
		_rov.freeze = not _jitter_mode
		if _jitter_mode:
			RovState.undock()
		## tether-taut-route-solver, RovState.docked gap fix (see commit
		## 3573263's own report for the discovery): --rope-test-obstacle-
		## winch-state=payout/reel_in presses tether_pay_out/tether_reel_in
		## (below), but rov_controller.gd's _apply_tether_system -- the
		## ONLY code path that turns that input into any real effect on
		## tether_length_meters -- opens with `if RovState.docked: return`,
		## and obstacle mode never undocked. Scoped to non-idle winch
		## states ONLY (not unconditional for every obstacle-mode run) so
		## every pre-existing obstacle-mode scenario, which never sets this
		## flag, is byte-identical to before -- verified via a full
		## regression pass across all of them, see this commit's own
		## report. `_rov.freeze` is DELIBERATELY left untouched (still
		## `true` here) rather than also unfrozen: read `_apply_tether_
		## system` directly first -- its `apply_central_force` reel-in pull
		## (rov_controller.gd:525) is physics-engine-mediated and a no-op
		## on a frozen body, which is desirable here (keeps the ROV's
		## position governed by this test's own fixed offset, not an
		## unbounded winch force); its position HARD CLAMP (rov_
		## controller.gd:535, `global_position = anchor + direction *
		## tether_length_meters`) is a direct Node3D property write, NOT
		## physics-mediated, so freeze does NOT block it -- confirmed this
		## causes a real but small, bounded, self-limiting position shift
		## (roughly the test's own initial slack amount, then it stops —
		## see this commit's own report for the live-measured figure), not
		## an unbounded drift, and is disclosed rather than silently
		## affecting results.
		if _obstacle_winch_state != "HOLDING":
			RovState.undock()
		_rov.global_position = _tms.global_position + _offset
		_rov.linear_velocity = Vector3.ZERO
		_rov.angular_velocity = Vector3.ZERO
		_rov.set("current_strength", _current_strength)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		if _sag_fraction_override >= 0.0:
			_tms.set("rope_sag_fraction_of_span", _sag_fraction_override)
		if _no_ease_by_depth:
			_tms.set("segment_correction_ease_by_depth", false)
		if _bend_target_from_reference:
			_tms.set("bend_target_from_reference_curve", true)
		if _taut_solver_parallel_override:
			_tms.set("taut_solver_parallel_enabled", true)
		if _taut_solver_drive_override:
			_tms.set("taut_solver_drive_visible_rope", true)
		## --rope-test-obstacle-winch-state= (see that var's own comment) --
		## "HOLDING" (the default) presses nothing, identical to every
		## pre-existing mode's own behavior. Pressed once here, at test
		## start, and held for the run's own full duration, same as
		## _debug_tether_test.gd's own _run_hold_repro precedent (that
		## file's own tether_reel_in press is likewise never released
		## before the test quits).
		if _obstacle_winch_state == "PAYING_OUT":
			Input.action_press("tether_pay_out")
		elif _obstacle_winch_state == "REELING_IN":
			Input.action_press("tether_reel_in")
		## Continuous mode starts perfectly taut (zero slack) and grows
		## from there every frame below, rather than jumping straight
		## to _slack -- that's the whole point of this mode, reproducing
		## a pilot holding pay-out from a standstill rather than a
		## step change to an already-fixed target. Incremental-payout
		## mode starts at its own explicit _incremental_start instead
		## (see that flag's own comment).
		if _incremental_payout:
			RovState.tether_length_meters = _incremental_start
			print("[ROPE_TEST] INCREMENTAL_PAYOUT start distance=%.2f start_length=%.2f end_length=%.2f step=%.2f settle=%.2fs" % [_offset.length(), _incremental_start, _incremental_end, _incremental_step, _incremental_settle_seconds])
		else:
			RovState.tether_length_meters = _offset.length() if _continuous_payout else _offset.length() + _slack
		_next_flip = _current_flip_interval
		if _sweep_active and _sweep_seconds <= 0.0:
			_sweep_seconds = 3.0  ## sane default if the flag was passed with no explicit duration
		_jitter_prev_reseed_count = _tms.get("_reseed_count") if _jitter_mode else 0
		if not _incremental_payout:
			print("[ROPE_TEST] start distance=%.2f tether_length=%.2f current_strength=%.2f current_dir=%.1f flip_interval=%.1f continuous_payout=%s sweep_active=%s jitter_mode=%s jitter_amplitude=%.2f jitter_freq=%.2f obstacle_winch_state=%s" % [_offset.length(), RovState.tether_length_meters, _current_strength, _current_direction_degrees, _current_flip_interval, _continuous_payout, _sweep_active, _jitter_mode, _jitter_amplitude, _jitter_freq_hz, _obstacle_winch_state])
		return  ## let tms.gd's own _process build the first frame of rope points before sampling

	_elapsed += delta

	if _incremental_payout:
		_run_incremental_payout_step(delta)
		return

	## Scripted position sweep (see _sweep_active's own comment) --
	## re-derives tether_length_meters from the LIVE swept distance
	## plus the original _slack each frame, rather than leaving it
	## fixed at the start value, so slack stays roughly constant as the
	## ROV moves instead of silently going taut (or absurdly slack) as
	## distance changes -- matters most for the sliding-along-a-post
	## scenario, which wants to stay taut against the post throughout.
	if _sweep_active:
		var sweep_t_raw: float = _elapsed / _sweep_seconds
		var sweep_t: float
		if _sweep_oscillate:
			var cycle_t: float = fposmod(sweep_t_raw, 2.0)
			sweep_t = cycle_t if cycle_t <= 1.0 else 2.0 - cycle_t
		else:
			sweep_t = clampf(sweep_t_raw, 0.0, 1.0)
		var current_offset: Vector3 = _offset.lerp(_sweep_to, sweep_t)
		_rov.global_position = _tms.global_position + current_offset
		if not _continuous_payout and not _sweep_fixed_length:
			RovState.tether_length_meters = current_offset.length() + _slack

	## Orbit/arc motion (see _orbit_active's own comment) -- advances
	## heading continuously by real elapsed time (not a discrete step),
	## the actual mechanism this whole mode exists to exercise: the via-
	## point walk sees a smoothly, continuously changing anchor/end
	## relationship every single frame, exactly like a real player
	## orbiting under position+altitude hold, rather than the long
	## fixed-position holds every other mode here uses.
	if _orbit_active:
		var heading_deg: float = _orbit_start_heading_deg + _orbit_degrees_per_sec * _elapsed
		var orbit_offset: Vector3 = _orbit_offset_for_heading(_orbit_center, _orbit_radius, _orbit_height, heading_deg)
		_rov.global_position = _tms.global_position + orbit_offset
		RovState.tether_length_meters = orbit_offset.length() + _orbit_slack

	if _sag_ramp_to >= 0.0:
		var ramp_start: float = _sag_fraction_override if _sag_fraction_override >= 0.0 else 0.1
		var ramp_t: float = clampf(_elapsed / _sag_ramp_seconds, 0.0, 1.0)
		_tms.set("rope_sag_fraction_of_span", lerpf(ramp_start, _sag_ramp_to, ramp_t))

	if _continuous_payout:
		RovState.tether_length_meters += REAL_PAY_RATE_METERS_PER_SEC * delta

	if _current_flip_interval > 0.0 and _elapsed >= _next_flip:
		_next_flip += _current_flip_interval
		_current_direction_degrees = fposmod(_current_direction_degrees + 180.0, 360.0)
		_rov.set("current_direction_degrees", _current_direction_degrees)
		print("[ROPE_TEST] t=%.1fs FLIP current_dir -> %.1f" % [_elapsed, _current_direction_degrees])

	if _taut_solver_compare:
		_run_taut_solver_compare()

	if _elapsed >= _next_log:
		_next_log += _log_interval
		_log_rope_stats()

	if _elapsed >= _duration:
		_log_rope_stats()
		print("[ROPE_TEST] RESULT=DONE t=%.2fs max_jitter_seen=%.4f time_to_visible_sag=%.2f" % [_elapsed, _max_jitter_seen, _time_to_visible_sag])
		if _obstacle_mode:
			print("[ROPE_TEST] OBSTACLE_RESULT=%s min_clearance_seen=%.4f ever_penetrated=%s" % [
				"FAIL" if _obstacle_ever_penetrated else "PASS", _obstacle_min_clearance_seen, _obstacle_ever_penetrated,
			])
		if _taut_solver_compare:
			print("[ROPE_TEST] TAUT_SOLVER_COMPARE_RESULT ticks=%d diff_ticks=%d max_insert_iterations=%d max_remove_iterations=%d any_not_converged=%s any_oscillation=%s" % [
				_taut_compare_ticks, _taut_compare_diff_ticks, _taut_compare_max_insert_iterations, _taut_compare_max_remove_iterations, _taut_compare_any_not_converged, _taut_compare_any_oscillation,
			])
		if _jitter_mode:
			print("[ROPE_TEST] JITTER_RESULT physics_ticks=%d block_engagements=%d penetration_events=%d reseed_count_total=%d reseeds_near_block=%d safety_pass_engaged_count=%d obstacle_ever_penetrated=%s min_clearance_seen=%.4f" % [
				_jitter_total_ticks, _jitter_block_engage_count, _jitter_penetration_event_count, int(_tms.get("_reseed_count")), _jitter_reseed_near_block_count, int(_tms.get("_safety_pass_engaged_count")), _obstacle_ever_penetrated, _obstacle_min_clearance_seen,
			])
		get_tree().quit()


## --rope-test-incremental-payout body -- see that var's own comment.
## Holds RovState.tether_length_meters fixed for _incremental_settle_
## seconds (letting the rope's own Verlet relaxation fully settle, not
## sampling a mid-transient state), logs the settled result, then steps
## by _incremental_step -- up from _incremental_start to _incremental_end,
## then back down over the same range, so the SAME length gets visited
## twice from opposite directions, directly testing for hysteresis
## (see this mode's own header comment for why that's the real test).
func _run_incremental_payout_step(_delta: float) -> void:
	if _incremental_phase == 2:
		return

	_incremental_settle_timer += _delta
	if _incremental_settle_timer < _incremental_settle_seconds:
		return
	_incremental_settle_timer = 0.0

	var points: PackedVector3Array = _tms.get("_rope_points")
	var max_kink_angle_deg: float = 0.0
	for i in range(1, points.size() - 1):
		var seg_in: Vector3 = points[i] - points[i - 1]
		var seg_out: Vector3 = points[i + 1] - points[i]
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		max_kink_angle_deg = maxf(max_kink_angle_deg, rad_to_deg(seg_in.angle_to(seg_out)))

	var member: String = _tms.get("live_clearance_member_name")
	var clearance: float = _tms.get("live_clearance_meters")
	var direction_label: String = "UP" if _incremental_phase == 0 else "DOWN"
	var handoff_marker: String = " <<< MEMBER_HANDOFF (%s -> %s)" % [_incremental_prev_member, member] if (_incremental_prev_member != "" and member != _incremental_prev_member) else ""
	print("[INCREMENTAL_PAYOUT] dir=%s tether_length=%.3f member=%s clearance=%.4f max_kink_angle_deg=%.1f detour_length=%.4f%s" % [
		direction_label, RovState.tether_length_meters, member, clearance, max_kink_angle_deg, RovState.wrap_detour_length_meters, handoff_marker,
	])
	_incremental_prev_member = member

	## _log_rope_stats (the only other place _dump_points is honored) is
	## never reached in this mode -- _process's own incremental_payout
	## branch returns before falling through to it (see that branch's own
	## early `return`). Duplicated here rather than restructuring that
	## control flow, since this mode's whole point is sampling exactly at
	## each SETTLED step, not at _log_rope_stats' own independent
	## _log_interval cadence.
	if _dump_points:
		for i in range(points.size()):
			var seg_len: float = points[i].distance_to(points[i - 1]) if i > 0 else 0.0
			print("  p[%d] = %s  seg_len=%.3f" % [i, points[i], seg_len])

	if _incremental_phase == 0:
		RovState.tether_length_meters += _incremental_step
		if RovState.tether_length_meters > _incremental_end + 0.0001:
			RovState.tether_length_meters = _incremental_end
			_incremental_phase = 1
			print("[INCREMENTAL_PAYOUT] === reached end (%.2f), reversing to sweep DOWN ===" % _incremental_end)
	elif _incremental_phase == 1:
		RovState.tether_length_meters -= _incremental_step
		if RovState.tether_length_meters < _incremental_start - 0.0001:
			_incremental_phase = 2
			print("[INCREMENTAL_PAYOUT] RESULT=DONE")
			get_tree().quit()


## Jitter mode only (see _jitter_mode's own comment) -- runs on the
## PHYSICS tick, not the idle _process tick every other mode here
## uses, specifically so it interleaves with rov_controller.gd's own
## _physics_process (both are autoloads/scene nodes processed within
## the same physics step, this one first since DebugRopeTest is
## registered as an autoload and therefore instantiated ahead of the
## main scene tree) instead of running once per rendered frame at
## idle-process rate.
func _physics_process(delta: float) -> void:
	if not _jitter_mode or not _started or _tms == null:
		return
	_jitter_total_ticks += 1

	## Observe the RESULT of last tick's position set + whatever
	## rov_controller.gd's _apply_tether_system and tms.gd's own
	## resimulation did in response, BEFORE this tick overwrites
	## global_position with a new jitter target -- detour_blocked and
	## _reseed_count both reflect state as of whatever last actually
	## ran, which is what needs correlating.
	var blocked_now: bool = RovState.tether_detour_blocked
	if blocked_now and not _jitter_prev_detour_blocked:
		_jitter_block_engage_count += 1
		_jitter_last_block_engage_tick = _jitter_total_ticks

	var reseed_count_now: int = _tms.get("_reseed_count")
	if reseed_count_now != _jitter_prev_reseed_count:
		var reseeds_this_tick: int = reseed_count_now - _jitter_prev_reseed_count
		if _jitter_last_block_engage_tick >= 0 and (_jitter_total_ticks - _jitter_last_block_engage_tick) <= JITTER_RESEED_CORRELATION_WINDOW_TICKS:
			_jitter_reseed_near_block_count += reseeds_this_tick
		_jitter_prev_reseed_count = reseed_count_now

	## Penetration checked at PHYSICS-tick rate here, not just via
	## _log_obstacle_stats' own idle-rate (_log_interval-gated) call --
	## Snyman's report was specifically that the tether "jumped in and
	## out," implying a transient that could easily fall entirely
	## between two idle-rate samples and never show up in the
	## once-a-second aggregate at all. Feeds the SAME
	## _obstacle_min_clearance_seen/_obstacle_ever_penetrated aggregate
	## _log_obstacle_stats does, so JITTER_RESULT's own summary line
	## reflects whatever the finer-grained check actually saw, not just
	## whatever the coarser one happened to sample.
	var points: PackedVector3Array = _tms.get("_rope_points")
	var pen_result: Dictionary = _compute_obstacle_penetration(points, _obstacle_check_center, _obstacle_check_half_extents)
	var penetrating_now: bool = pen_result["any_penetrating"]
	var clearance_now: float = pen_result["min_clearance"]
	if _elapsed >= OBSTACLE_GRACE_PERIOD_SECONDS:
		_obstacle_min_clearance_seen = minf(_obstacle_min_clearance_seen, clearance_now)
		if penetrating_now:
			_obstacle_ever_penetrated = true
	if penetrating_now and not _jitter_prev_penetrating:
		_jitter_penetration_event_count += 1

	## Edge-triggered, not fixed-interval -- prints exactly when
	## detour_blocked or penetrating actually CHANGES state, which is
	## what "jumping in and out" would look like in this log regardless
	## of how fast it happens, rather than possibly landing between two
	## fixed-interval samples the way the obstacle_mode-only case does.
	if blocked_now != _jitter_prev_detour_blocked or penetrating_now != _jitter_prev_penetrating:
		print("[ROPE_TEST] JITTER_EDGE tick=%d t=%.3f detour_blocked=%s->%s penetrating=%s->%s clearance=%.4f distance=%.4f detour_length=%.4f" % [
			_jitter_total_ticks, _jitter_time, _jitter_prev_detour_blocked, blocked_now, _jitter_prev_penetrating, penetrating_now, clearance_now,
			_rov.global_position.distance_to(_tms.global_position), RovState.wrap_detour_length_meters,
		])
	_jitter_prev_detour_blocked = blocked_now
	_jitter_prev_penetrating = penetrating_now

	if _jitter_total_ticks % 60 == 0 or _jitter_total_ticks <= 5:
		print("[ROPE_TEST] JITTER_DIAG tick=%d distance=%.4f tether_length=%.4f detour_length=%.4f detour_blocked=%s clearance=%.4f docked=%s freeze=%s linvel=%s" % [
			_jitter_total_ticks, _rov.global_position.distance_to(_tms.global_position), RovState.tether_length_meters, RovState.wrap_detour_length_meters, blocked_now, clearance_now,
			RovState.docked, _rov.freeze, _rov.linear_velocity,
		])

	## Applies a FORCE every tick, not a position or velocity override
	## -- two earlier revisions of this test tried those and both
	## deadlocked the moment the block first engaged: an absolute
	## position target gets silently overwritten right back to the same
	## spot every tick by rov_controller.gd's revert-to-last-good-
	## position, and a direct linear_velocity assignment loses a race
	## every blocked tick against _apply_tether_system's own `linear_
	## velocity = Vector3.ZERO` (that code runs AFTER this script's own
	## _physics_process within the same tick, since DebugRopeTest is an
	## autoload and processes first -- so a same-tick velocity write
	## from here is reliably clobbered before the physics server ever
	## integrates it into a position change). apply_central_force sidesteps
	## that entirely: it queues a force for the physics SERVER to
	## integrate at end of step, independent of any direct velocity
	## property zeroing that already happened in script order this same
	## tick -- exactly matching what a real pilot holding the stick
	## produces (this frame's block zeroes momentum, but this frame's
	## thrust input still contributes to NEXT frame's velocity), which
	## is the actual mechanism under investigation: does the ROV keep
	## drifting back into the boundary every time it's shoved out.
	## Two-frequency, not a single clean sine, standing in for jittery
	## real joystick input rather than a smooth oscillation, without
	## needing actual randomness (which would make a failing run
	## non-reproducible).
	_jitter_time += delta
	var wobble_force: float = _jitter_amplitude * sin(TAU * _jitter_freq_hz * _jitter_time) + (_jitter_amplitude * 0.35) * sin(TAU * _jitter_freq_hz * 3.7 * _jitter_time)
	_rov.apply_central_force(Vector3(0.0, wobble_force, 0.0))


## --rope-test-taut-solver-compare's own per-tick body -- see that var's
## own comment for exactly what this does and doesn't do (observational
## only, never wired into live behavior). Calls find_taut_via_points_
## sag_aware (the bounded Layer 1 <-> Layer 2 interleave, Direction 1 from
## this branch's own stage-1 follow-up report) rather than stage 1's own
## sag-free find_taut_via_points -- this is what's actually being
## validated this task: does the sag-aware version now match live output
## on the sag-into-obstacle scenarios (4/5) that the sag-free version
## structurally could not. Throttles the per-difference [TAUT_COMPARE]
## print to only fire when the new solver's OWN sequence actually changes
## from the last-logged one (not every tick a diff is merely still
## active), so a long sustained, already-reported disagreement doesn't
## spam the log -- the aggregate counts below still accumulate every tick
## regardless, so the throttling never hides anything from
## TAUT_SOLVER_COMPARE_RESULT's own final tally.
func _run_taut_solver_compare() -> void:
	var anchor_local: Vector3 = _tms.get("_last_anchor_local")
	var end_local: Vector3 = _tms.get("_last_end_local")
	var total_length: float = _tms.get("_last_total_length_for_taut_solver")
	var reference_force: Vector3 = _tms.get("_last_reference_force_for_taut_solver")
	var live_members: Array = _tms.get("_prev_via_point_members")
	var new_result: Dictionary = _tms.call("find_taut_via_points_sag_aware", anchor_local, end_local, total_length, reference_force)

	_taut_compare_ticks += 1
	_taut_compare_max_insert_iterations = maxi(_taut_compare_max_insert_iterations, int(new_result["insert_rounds"]))
	_taut_compare_max_remove_iterations = maxi(_taut_compare_max_remove_iterations, int(new_result["remove_rounds"]))
	if not new_result["converged"]:
		_taut_compare_any_not_converged = true
	if new_result["oscillation_detected"]:
		_taut_compare_any_oscillation = true

	var new_members: Array = new_result["via_point_members"]
	var live_signature: String = ",".join(live_members)
	var new_signature: String = ",".join(new_members)
	var currently_diff: bool = live_signature != new_signature
	if currently_diff:
		_taut_compare_diff_ticks += 1
		## Print on the RISING EDGE (just started diverging) or whenever
		## the new solver's OWN answer changes WHILE already diverged --
		## a dedicated bool, not the signature string itself, tracks
		## "already logged this divergence," since an empty via-point
		## list is a legitimate, real signature value and can't double as
		## the "nothing logged yet" sentinel too.
		if not _taut_compare_was_diff or new_signature != _taut_compare_last_logged_signature:
			_taut_compare_last_logged_signature = new_signature
			print("[TAUT_COMPARE] t=%.2fs DIFFERS live=[%s] new=[%s] insert_rounds=%d remove_rounds=%d converged=%s" % [
				_elapsed, live_signature, new_signature, new_result["insert_rounds"], new_result["remove_rounds"], new_result["converged"],
			])
		## Shape-compare trigger -- see _taut_shape_compare's own comment.
		## Only fires for the SPECIFIC open question this was built to
		## answer: same underlying member SET, different sequence (i.e.
		## repetition-only divergence) -- a genuine member-set difference
		## (the sag-into-obstacle detection gap itself, already reported
		## on separately) is a different question and not what this
		## checks.
		if _taut_shape_compare and live_signature != _taut_shape_compare_last_checked_live_signature:
			var live_member_set: Dictionary = {}
			for m in live_members:
				live_member_set[m] = true
			var new_member_set: Dictionary = {}
			for m in new_members:
				new_member_set[m] = true
			## Proper SET equality (same distinct members present, order/
			## duplicates ignored) -- NOT Dictionary.keys() == Dictionary.
			## keys(), which compares insertion order too and would false-
			## negative whenever repetition alone shifted which key got
			## inserted first.
			var same_member_set: bool = live_member_set.size() == new_member_set.size()
			if same_member_set:
				for key in live_member_set.keys():
					if not new_member_set.has(key):
						same_member_set = false
						break
			if same_member_set and live_members.size() != new_members.size():
				_taut_shape_compare_last_checked_live_signature = live_signature
				var live_via_points: Array = _tms.get("_prev_via_points_local")
				_run_taut_solver_shape_compare(anchor_local, end_local, total_length, reference_force, live_via_points, new_result["via_points"], live_members)
	_taut_compare_was_diff = currently_diff


## --rope-test-taut-solver-shape-compare's own deep-dive body -- see that
## var's own comment for the full motivation. Builds live's own actual
## polyline (anchor, live_via_points, end) and the new solver's own
## polyline (anchor, new_via_points, end), runs EACH through the exact
## same, unchanged Layer 2 sag solve, and reports whether the two
## resulting curves actually differ in anything that matters (total arc
## length, per-member clearance, point-by-point shape) -- not just
## whether the INPUT via-point lists differ, which _run_taut_solver_
## compare already reports on its own.
func _run_taut_solver_shape_compare(anchor_local: Vector3, end_local: Vector3, total_length: float, reference_force: Vector3, live_via_points: Array, new_via_points: Array, live_members: Array) -> void:
	var live_polyline: Array[Vector3] = [anchor_local]
	for p in live_via_points:
		live_polyline.append(p)
	live_polyline.append(end_local)

	var new_polyline: Array[Vector3] = [anchor_local]
	for p in new_via_points:
		new_polyline.append(p)
	new_polyline.append(end_local)

	var live_split: Dictionary = _tms.call("_compute_piecewise_split_multi", live_polyline, total_length)
	var live_curve: PackedVector3Array = _tms.call("_solve_piecewise_catenary_multi", live_polyline, total_length, reference_force, live_split)
	var new_split: Dictionary = _tms.call("_compute_piecewise_split_multi", new_polyline, total_length)
	var new_curve: PackedVector3Array = _tms.call("_solve_piecewise_catenary_multi", new_polyline, total_length, reference_force, new_split)
	## Weighted-split follow-up #1 (GLOBAL reference direction, see
	## _compute_piecewise_split_multi_weighted's own comment in tms.gd) --
	## kept for side-by-side reference: found to overcorrect, moving
	## FURTHER from new_curve, not closer (see this branch's own report).
	var live_weighted_split: Dictionary = _tms.call("_compute_piecewise_split_multi_weighted", live_polyline, total_length, anchor_local, end_local)
	var live_weighted_curve: PackedVector3Array = _tms.call("_solve_piecewise_catenary_multi", live_polyline, total_length, reference_force, live_weighted_split)
	## Weighted-split follow-up #2 (LOCAL, per-cluster reference -- see
	## _compute_piecewise_split_multi_local_weighted's own comment in
	## tms.gd) -- the actual thing being validated this task.
	var live_local_weighted_split: Dictionary = _tms.call("_compute_piecewise_split_multi_local_weighted", live_polyline, live_members, total_length)
	var live_local_weighted_curve: PackedVector3Array = _tms.call("_solve_piecewise_catenary_multi", live_polyline, total_length, reference_force, live_local_weighted_split)

	var live_curve_length: float = _curve_length(live_curve)
	var new_curve_length: float = _curve_length(new_curve)
	var live_weighted_curve_length: float = _curve_length(live_weighted_curve)
	var live_local_weighted_curve_length: float = _curve_length(live_local_weighted_curve)

	## Point-by-point shape diff -- all curves are resampled to the SAME
	## ROPE_POINT_COUNT at GLOBAL uniform arc length by
	## _solve_piecewise_catenary_multi itself, so index i refers to the
	## same relative fraction along the route in all of them -- a direct
	## index-for-index distance is a meaningful shape comparison, not an
	## apples-to-oranges one.
	var max_point_diff: float = _max_point_diff(live_curve, new_curve)
	var max_point_diff_weighted: float = _max_point_diff(live_weighted_curve, new_curve)
	var max_point_diff_local_weighted: float = _max_point_diff(live_local_weighted_curve, new_curve)

	print("[SHAPE_COMPARE] t=%.2fs live_via_points=%d new_via_points=%d live_curve_length=%.4f new_curve_length=%.4f live_weighted_curve_length=%.4f live_local_weighted_curve_length=%.4f length_diff=%.6f length_diff_weighted=%.6f length_diff_local_weighted=%.6f max_point_diff=%.4f max_point_diff_weighted=%.4f max_point_diff_local_weighted=%.4f" % [
		_elapsed, live_via_points.size(), new_via_points.size(), live_curve_length, new_curve_length, live_weighted_curve_length, live_local_weighted_curve_length,
		absf(live_curve_length - new_curve_length), absf(live_weighted_curve_length - new_curve_length), absf(live_local_weighted_curve_length - new_curve_length),
		max_point_diff, max_point_diff_weighted, max_point_diff_local_weighted,
	])

	## Per-member minimum clearance (signed -- negative means penetrating)
	## across every point of EACH curve, for every _wrap_members entry --
	## not just the ones either sequence happened to place a via-point
	## for.
	var members: Array = _tms.get("_wrap_members")
	var global_xform: Transform3D = (_tms as Node3D).global_transform
	for member in members:
		var member_transform_inverse: Transform3D = member["transform_inverse"]
		var half_extents: Vector3 = member["half_extents"]

		var live_min_clearance: float = _min_clearance(live_curve, member_transform_inverse, global_xform, half_extents)
		var new_min_clearance: float = _min_clearance(new_curve, member_transform_inverse, global_xform, half_extents)
		var live_weighted_min_clearance: float = _min_clearance(live_weighted_curve, member_transform_inverse, global_xform, half_extents)
		var live_local_weighted_min_clearance: float = _min_clearance(live_local_weighted_curve, member_transform_inverse, global_xform, half_extents)

		## Only print a line per member if the ORIGINAL two curves' own
		## clearance against it actually differed meaningfully (matching
		## the prior report's own threshold, so the same members get
		## reported here), or any is penetrating -- always includes both
		## weighted variants alongside so the gap-closing question can be
		## read directly off this one line.
		if absf(live_min_clearance - new_min_clearance) > 0.1 or live_min_clearance < 0.0 or new_min_clearance < 0.0:
			print("[SHAPE_COMPARE] member=%s live_min_clearance=%.4f live_weighted_min_clearance=%.4f live_local_weighted_min_clearance=%.4f new_min_clearance=%.4f" % [
				member["name"], live_min_clearance, live_weighted_min_clearance, live_local_weighted_min_clearance, new_min_clearance,
			])


static func _curve_length(curve: PackedVector3Array) -> float:
	var length: float = 0.0
	for i in range(curve.size() - 1):
		length += curve[i].distance_to(curve[i + 1])
	return length


static func _max_point_diff(curve_a: PackedVector3Array, curve_b: PackedVector3Array) -> float:
	var max_diff: float = 0.0
	var point_count: int = mini(curve_a.size(), curve_b.size())
	for i in range(point_count):
		max_diff = maxf(max_diff, curve_a[i].distance_to(curve_b[i]))
	return max_diff


## BUG FOUND AND FIXED (tether-taut-route-solver, live-GUI-testing task):
## _point_to_box_clearance's own "clearance" field is ALREADY signed --
## negative when penetrating (see that function's own code: it returns
## -minf(...) of three guaranteed-positive per-axis margins specifically
## so the sign carries the penetrating/clear distinction), positive
## (excess.length()) otherwise. This function's own PREVIOUS version
## re-negated that value again whenever penetrating=true, flipping a
## real penetration to read as a POSITIVE, safe-looking number -- the
## exact opposite of this function's own stated intent ("signed --
## negative means penetrating") and of every live consumer's own
## convention (_update_live_clearance in tms.gd uses result["clearance"]
## completely unmodified). No test run across this branch's own prior
## reports ever printed a negative value, so no PAST conclusion is known
## to have been affected by this -- but the bug was real and would have
## silently hidden a genuine penetration as "safe" had one ever occurred
## in a tested curve, which matters now specifically because this same
## pattern is being reused for the live in-game HUD/log clearance
## readout this task adds -- fixed here before that reuse, not after.
func _min_clearance(curve: PackedVector3Array, member_transform_inverse: Transform3D, global_xform: Transform3D, half_extents: Vector3) -> float:
	var min_clearance: float = INF
	for p in curve:
		var local_p: Vector3 = member_transform_inverse * (global_xform * p)
		var c: Dictionary = _tms.call("_point_to_box_clearance", local_p, half_extents)
		min_clearance = minf(min_clearance, c["clearance"])
	return min_clearance


func _log_rope_stats() -> void:
	var points: PackedVector3Array = _tms.get("_rope_points")
	if points.is_empty():
		print("[ROPE_TEST] t=%.1fs no rope points yet" % _elapsed)
		return

	var anchor: Vector3 = points[0]
	var end: Vector3 = points[points.size() - 1]
	var line_vec: Vector3 = end - anchor
	var line_length: float = line_vec.length()
	var line_dir: Vector3 = line_vec / line_length if line_length > 0.0001 else Vector3.ZERO

	## Horizontal push direction the current, if any, drives the chain
	## toward -- same convention as rov_controller.gd's own
	## _apply_water_current().
	var current_dir_rad: float = deg_to_rad(_current_direction_degrees)
	var current_push_dir: Vector3 = Vector3(sin(current_dir_rad), 0.0, -cos(current_dir_rad))

	var max_vertical_sag: float = 0.0
	var max_current_aligned_deviation: float = 0.0
	var chain_length: float = 0.0
	var max_point_jitter: float = 0.0

	for i in range(points.size()):
		var to_point: Vector3 = points[i] - anchor
		var projection: Vector3 = line_dir * to_point.dot(line_dir)
		var perpendicular: Vector3 = to_point - projection
		max_vertical_sag = maxf(max_vertical_sag, -perpendicular.y)
		max_current_aligned_deviation = maxf(max_current_aligned_deviation, perpendicular.dot(current_push_dir))

		if i > 0:
			chain_length += points[i].distance_to(points[i - 1])
		if _prev_points.size() == points.size():
			max_point_jitter = maxf(max_point_jitter, points[i].distance_to(_prev_points[i]))

	## .duplicate() is required here, not a plain assignment -- `points`
	## is a live reference into tms.gd's own _rope_points (returned by
	## _tms.get() above, not a copy), and Godot's PackedVector3Array
	## copy-on-write does NOT trigger on per-element mutation
	## (tms.gd's `_rope_points[i] = ...` assignments) the way it does
	## on a full reassignment -- so a bare `_prev_points = points`
	## leaves _prev_points silently aliased to the SAME live buffer,
	## meaning it "sees" tms.gd's later in-place edits too and the
	## jitter comparison below ends up diffing the current data
	## against itself, always reading ~0 regardless of how much the
	## rope actually moved. Confirmed via a direct --rope-test-dump-points
	## comparison that showed a chain point swinging by over 1.5m while
	## this metric still reported max_point_jitter=0.0000 the entire
	## time -- this duplicate() is the fix.
	_prev_points = points.duplicate()
	_max_jitter_seen = maxf(_max_jitter_seen, max_point_jitter)
	if _time_to_visible_sag < 0.0 and max_vertical_sag >= VISIBLE_SAG_THRESHOLD_METERS:
		_time_to_visible_sag = _elapsed

	## See _wrap_newly_engaged_grace_until's own comment -- a rising
	## edge on detour_length (was inactive, now active) opens a fresh
	## grace window, the same easing-transient reasoning
	## OBSTACLE_GRACE_PERIOD_SECONDS already applies at t=0.
	var detour_active_now: bool = RovState.wrap_detour_length_meters >= 0.0
	if detour_active_now and not _prev_detour_active:
		_wrap_newly_engaged_grace_until = _elapsed + OBSTACLE_GRACE_PERIOD_SECONDS
	_prev_detour_active = detour_active_now

	## Smoothness: angle between consecutive segments at each interior
	## point -- 0 deg means that point sits exactly on the straight
	## line between its neighbors (a perfectly smooth run), large
	## angles mean a sharp kink at that point. A smooth drape/billow
	## should show small angles throughout; a "lightning bolt" zigzag
	## shows some angles spiking sharply higher than their neighbors.
	var max_kink_angle_deg: float = 0.0
	var kink_count_over_20deg: int = 0
	for i in range(1, points.size() - 1):
		var seg_in: Vector3 = points[i] - points[i - 1]
		var seg_out: Vector3 = points[i + 1] - points[i]
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		var angle_deg: float = rad_to_deg(seg_in.angle_to(seg_out))
		max_kink_angle_deg = maxf(max_kink_angle_deg, angle_deg)
		if angle_deg > 20.0:
			kink_count_over_20deg += 1

	print("[ROPE_TEST] t=%.1fs chain_length=%.2f (target=%.2f) max_vertical_sag=%.3f max_current_aligned_dev=%.3f max_point_jitter=%.4f max_kink_angle_deg=%.1f kinks_over_20deg=%d detour_length=%.4f reseed_count=%d safety_pass_engaged_count=%d" % [_elapsed, chain_length, RovState.tether_length_meters, max_vertical_sag, max_current_aligned_deviation, max_point_jitter, max_kink_angle_deg, kink_count_over_20deg, RovState.wrap_detour_length_meters, int(_tms.get("_reseed_count")), int(_tms.get("_safety_pass_engaged_count"))])

	if _obstacle_mode:
		_log_obstacle_stats(points)

	if _dump_points:
		for i in range(points.size()):
			var seg_len: float = points[i].distance_to(points[i - 1]) if i > 0 else 0.0
			print("  p[%d] = %s  seg_len=%.3f" % [i, points[i], seg_len])


## --rope-test-obstacle only. min_clearance is the signed distance from
## the nearest FREE rope point (anchor and end excluded -- they're
## pinned to fixed positions chosen well clear of the post, same
## range(1, size-1) convention _apply_structure_collision itself uses;
## an earlier version of this function included them and got a
## constant, meaningless reading permanently dominated by the far-away
## pinned end point) to OBSTACLE_POST_LOCAL_CENTER's own box: negative
## = actually inside the box (that many meters of penetration depth on
## the shallowest axis), positive = true Euclidean distance to the
## box's nearest surface if outside.
func _log_obstacle_stats(points: PackedVector3Array) -> void:
	var result: Dictionary = _compute_obstacle_penetration(points, _obstacle_check_center, _obstacle_check_half_extents)
	var min_clearance: float = result["min_clearance"]
	var any_penetrating: bool = result["any_penetrating"]

	## See OBSTACLE_GRACE_PERIOD_SECONDS' own comment -- the cold-start
	## easing transient right after the initial reseed is expected and
	## excluded from the PASS/FAIL aggregate, though still printed below
	## either way so the transient itself stays visible in the log. Also
	## excludes the same transient right after a wrap NEWLY engages
	## mid-run (see _wrap_newly_engaged_grace_until's own comment).
	var within_grace_period: bool = _elapsed < OBSTACLE_GRACE_PERIOD_SECONDS or _elapsed < _wrap_newly_engaged_grace_until
	if not within_grace_period:
		_obstacle_min_clearance_seen = minf(_obstacle_min_clearance_seen, min_clearance)
		if any_penetrating:
			_obstacle_ever_penetrated = true
	print("[ROPE_TEST] t=%.1fs OBSTACLE min_clearance=%.4f (negative=penetrating) any_penetrating_this_frame=%s%s" % [_elapsed, min_clearance, any_penetrating, "  (cold-start grace period, not counted)" if within_grace_period else ""])


## Shared by _log_obstacle_stats (idle-rate) and jitter mode's own
## per-PHYSICS-tick check (_physics_process) -- extracted so both read
## the exact same math against whichever box _obstacle_check_center/
## _obstacle_check_half_extents currently point at, rather than two
## copies silently drifting apart. min_clearance is the signed distance
## from the nearest FREE rope point (anchor and end excluded -- they're
## pinned to fixed positions chosen well clear of the target box, same
## range(1, size-1) convention _apply_structure_collision itself uses;
## an earlier version included them and got a constant, meaningless
## reading permanently dominated by the far-away pinned end point) to
## the box: negative = actually inside the box (that many meters of
## penetration depth on the shallowest axis), positive = true Euclidean
## distance to the box's nearest surface if outside.
static func _compute_obstacle_penetration(points: PackedVector3Array, center: Vector3, half_extents: Vector3) -> Dictionary:
	var min_clearance: float = INF
	var any_penetrating: bool = false
	for i in range(1, points.size() - 1):
		var point: Vector3 = points[i]
		var offset_from_center: Vector3 = point - center
		var abs_offset: Vector3 = Vector3(absf(offset_from_center.x), absf(offset_from_center.y), absf(offset_from_center.z))
		var per_axis_clearance: Vector3 = half_extents - abs_offset
		var point_penetrating: bool = per_axis_clearance.x > 0.0 and per_axis_clearance.y > 0.0 and per_axis_clearance.z > 0.0
		var point_clearance: float
		if point_penetrating:
			point_clearance = -minf(per_axis_clearance.x, minf(per_axis_clearance.y, per_axis_clearance.z))
			any_penetrating = true
		else:
			## Standard point-to-AABB distance: per-axis excess beyond
			## the half-extent (0 if that axis alone doesn't clear it),
			## then the Euclidean length of that excess vector.
			var excess: Vector3 = Vector3(
				maxf(abs_offset.x - half_extents.x, 0.0),
				maxf(abs_offset.y - half_extents.y, 0.0),
				maxf(abs_offset.z - half_extents.z, 0.0),
			)
			point_clearance = excess.length()
		min_clearance = minf(min_clearance, point_clearance)
	return {"min_clearance": min_clearance, "any_penetrating": any_penetrating}
