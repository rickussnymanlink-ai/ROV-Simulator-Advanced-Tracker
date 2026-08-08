extends Node
## Headless-only diagnostic: directly reproduces the exact undock-to-
## first-movement gap LEG_TRACE_TRACKER_SPEC.md's own Stage 14 section
## root-causes (see that section for the full mechanism) and shows
## Stage 14's new hud_worst_clearance_meters/member/elapsed_seconds
## columns actually closing it, on real data rather than a code-reading
## argument alone.
##
## Mechanism under test: hud_telemetry.gd's own _run_elapsed_seconds
## resets to 0.0 the instant RovState.docked flips false (checked every
## HUD _process frame, unconditionally). tms.gd's own Stage 7 mirror,
## _leg_trace_hud_run_elapsed_seconds, can only reset from INSIDE
## _log_leg_trace, itself only reached once _update_tether_visual's own
## `distance >= MIN_VISIBLE_LENGTH (0.05m)` gate passes -- and
## rov_controller.gd's own _undock() does NOT move global_position at
## all, so a real pilot sitting still for any real time after undock
## (exactly what a human reacting to "the game just loaded" does) opens
## a real gap between the two clocks' own zero-points that then stays
## constant for the rest of the run.
##
## This test reproduces that EXACT sequence under full control: undock
## (matching _undock()'s own real behavior -- freeze=false, position
## untouched), hold for a controlled, real GAP_HOLD_SECONDS of wall-
## clock-equivalent physics time doing nothing (standing in for a
## pilot's own reaction-time pause), THEN move to a real position and
## let a real clearance reading occur. Reads back hud_run_elapsed_
## seconds (tms.gd's own Stage 7 clock, expected to read LOW -- it
## only started counting once movement began) against hud_worst_
## clearance_elapsed_seconds (Stage 14's new direct HUD-state read,
## expected to read HIGH -- it's whatever hud_telemetry.gd's own real
## _run_elapsed_seconds was, which has been counting since the TRUE
## undock moment) -- the difference between the two IS the gap, and
## Stage 14's whole point is that it's now visible on the SAME CSV row
## instead of requiring a screenshot + manual cross-reference.
## Total no-op unless --hud-worst-clearance-gap-test is passed.
##   "...console.exe" --headless --path . -- --hud-worst-clearance-gap-test --leg-trace --leg-trace-csv=<path>

const GAP_HOLD_SECONDS: float = 2.0

var _active: bool = false
var _rov: Node3D
var _tms: Node
var _hud: Node
var _phase: int = 0
var _elapsed: float = 0.0
var _hold_start_elapsed: float = -1.0


func _ready() -> void:
	_active = "--hud-worst-clearance-gap-test" in OS.get_cmdline_user_args()
	set_process(_active)


func _process(delta: float) -> void:
	if _tms == null:
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")
		_hud = main.get_node("HUD/Control")

	match _phase:
		0:  ## real undock, same call rov_controller.gd's own _undock() makes,
			## position deliberately left untouched (matching real behavior)
			RovState.undock()
			_rov.freeze = false
			print("[HUD_WORST_GAP_TEST] undocked at rov_position=%s, holding for %.1fs before any movement (simulating pilot reaction time)" % [_rov.global_position, GAP_HOLD_SECONDS])
			_hold_start_elapsed = _elapsed
			_phase = 1
		1:  ## hold -- do nothing, let real time pass with the ROV sitting still
			if _elapsed - _hold_start_elapsed >= GAP_HOLD_SECONDS:
				_rov.freeze = true
				_rov.global_position = _tms.global_position + Vector3(20.0, -2.0, 0.0)
				RovState.tether_length_meters = 22.0
				print("[HUD_WORST_GAP_TEST] moved to rov_position=%s at t=%.3fs" % [_rov.global_position, _elapsed])
				_phase = 2
		2:  ## Same-frame capture, the instant the FIRST real (non-infinite)
			## clearance reading lands and _worst_clearance_meters makes its
			## own INF -> real transition -- this is the exact CSV row where
			## the WORST THIS RUN record is first set, so both clocks must
			## be read on THIS SAME frame for a valid comparison (reading
			## tms.gd's own clock even one frame later, after it has kept
			## ticking, would silently close part of the real gap being
			## measured here -- this is the mistake the first version of
			## this test made, caught by cross-checking its own live
			## snapshot against the CSV file's own row-level data directly).
			var live_worst: float = _hud.get("_worst_clearance_meters")
			if not is_inf(live_worst):
				var hud_run_elapsed: float = _tms.get("_leg_trace_hud_run_elapsed_seconds")
				var hud_worst_elapsed: float = _hud.get("_worst_clearance_elapsed_seconds")
				var hud_worst_member: String = _hud.get("_worst_clearance_member")
				var gap: float = hud_worst_elapsed - hud_run_elapsed
				print("[HUD_WORST_GAP_TEST] SAME-FRAME capture at the record-setting frame: tms.gd's own hud_run_elapsed_seconds=%.3f  hud_telemetry.gd's own _worst_clearance_elapsed_seconds=%.3f  gap=%.3fs (expected close to %.1fs)" % [hud_run_elapsed, hud_worst_elapsed, gap, GAP_HOLD_SECONDS])
				print("[HUD_WORST_GAP_TEST] hud_worst_clearance_meters=%.4f hud_worst_clearance_member=%s -- these are what Stage 14's new CSV columns now expose directly, on the SAME row as hud_run_elapsed_seconds" % [live_worst, hud_worst_member])
				print("[HUD_WORST_GAP_TEST] RESULT=%s" % ("PASS" if gap > 1.0 else "FAIL (gap smaller than expected -- mechanism may not have reproduced)"))
				get_tree().quit()

	_elapsed += delta
