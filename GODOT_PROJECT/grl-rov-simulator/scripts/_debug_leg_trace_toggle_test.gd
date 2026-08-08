extends Node
## Headless-only diagnostic: verifies tms.gd's runtime leg-trace toggle
## (toggle_leg_trace_logging, F9 -- see that action's own project.godot
## comment, and _toggle_leg_trace_logging's own header comment in
## tms.gd, for the full design) actually flips _leg_trace_logging,
## opens/closes a real CSV file with a valid 73-column header, and that
## the existing HUD indicator (hud_telemetry.gd's TRACKER: ACTIVE/OFF
## label) reflects each transition immediately -- WITHOUT relying on
## screenshot/window automation (both failed earlier this session: a
## SendKeys-based approach and a hung capture). Simulates the actual
## key via Input.action_press/action_release -- the SAME mechanism
## _debug_tether_test.gd's own debounce test already uses to fake a
## real keypress headlessly -- rather than calling the toggle function
## directly, so this exercises the REAL Input-action wiring end to end,
## not just the toggle logic in isolation. Positions the ROV itself
## (undocked, frozen, offset from TMS with real slack) the same way
## _debug_rope_test.gd's own _started block does, rather than depending
## on that file or requiring --rope-test alongside this flag -- row
## CONTENT correctness (via-point routing, margins, etc.) was already
## exhaustively verified in a prior task; this test only needs the CSV
## pipe to produce SOME real rows to prove write+flush actually
## happened before checking close integrity. Total no-op unless
## --leg-trace-toggle-test is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --leg-trace-toggle-test

var _active: bool = false
var _rov: RigidBody3D
var _tms: Node
var _hud: Node
var _started: bool = false
var _phase: int = 0
var _phase_frame: int = 0
var _captured_csv_path: String = ""
var _failed: bool = false
var _fail_reasons: Array[String] = []


func _ready() -> void:
	_active = "--leg-trace-toggle-test" in OS.get_cmdline_user_args()
	set_process(_active)


func _fail(reason: String) -> void:
	_failed = true
	_fail_reasons.append(reason)
	print("[LEG_TRACE_TOGGLE_TEST] FAIL: %s" % reason)


func _process(_delta: float) -> void:
	if _tms == null:
		var main: Node = get_tree().root.get_node_or_null("Main")
		if main == null:
			return
		_rov = main.get_node("ROV")
		_tms = main.get_node("TMS")
		_hud = main.get_node("HUD/Control")

	if not _started:
		_started = true
		RovState.undock()
		_rov.freeze = true
		_rov.global_position = _tms.global_position + Vector3(20.0, -2.0, 0.0)
		RovState.tether_length_meters = 22.0
		print("[LEG_TRACE_TOGGLE_TEST] start")
		return  ## let one settle frame pass before touching toggle state

	_phase_frame += 1

	match _phase:
		0:  ## verify starting-OFF state before touching anything
			if _phase_frame >= 2:
				var logging: bool = _tms.get("_leg_trace_logging")
				var path: String = _tms.get("_leg_trace_csv_path")
				var file: FileAccess = _tms.get("_leg_trace_csv_file")
				var label: String = _hud.get("leg_trace_status_label").text
				print("[LEG_TRACE_TOGGLE_TEST] initial: logging=%s path='%s' file_open=%s hud='%s'" % [logging, path, file != null, label])
				if logging or path != "" or file != null:
					_fail("expected fully-OFF initial state, got logging=%s path='%s' file_open=%s" % [logging, path, file != null])
				if label != "TRACKER: OFF":
					_fail("expected initial HUD label 'TRACKER: OFF', got '%s'" % label)
				Input.action_press("toggle_leg_trace_logging")
				_phase = 1
				_phase_frame = 0
		1:  ## single-frame tap, same convention _debug_tether_test.gd's own debounce blip uses
			Input.action_release("toggle_leg_trace_logging")
			_phase = 2
			_phase_frame = 0
		2:  ## give tms.gd's own idle _process a frame to react, then check ON state
			if _phase_frame >= 2:
				var logging: bool = _tms.get("_leg_trace_logging")
				var path: String = _tms.get("_leg_trace_csv_path")
				var file: FileAccess = _tms.get("_leg_trace_csv_file")
				var label: String = _hud.get("leg_trace_status_label").text
				print("[LEG_TRACE_TOGGLE_TEST] after ON tap: logging=%s path='%s' file_open=%s hud='%s'" % [logging, path, file != null, label])
				if not logging:
					_fail("expected _leg_trace_logging=true after toggle-ON")
				if path == "":
					_fail("expected an auto-generated CSV path after toggle-ON with no launch-time path")
				if file == null:
					_fail("expected an open CSV file handle after toggle-ON")
				elif file.get_position() <= 0:
					_fail("CSV file handle open but zero bytes written after toggle-ON (header not flushed)")
				if not label.begins_with("TRACKER: ACTIVE"):
					_fail("expected HUD label to start with 'TRACKER: ACTIVE' after toggle-ON, got '%s'" % label)
				if path != "" and not label.ends_with(path):
					_fail("expected HUD label to show the live CSV path '%s', got '%s'" % [path, label])
				_captured_csv_path = path
				_phase = 3
				_phase_frame = 0
		3:  ## let real idle frames pass so the CSV gets at least one data row, not just a header
			if _phase_frame >= 15:
				_phase = 4
				_phase_frame = 0
		4:  ## tap OFF
			Input.action_press("toggle_leg_trace_logging")
			_phase = 5
			_phase_frame = 0
		5:
			Input.action_release("toggle_leg_trace_logging")
			_phase = 6
			_phase_frame = 0
		6:  ## give tms.gd a frame to react, then check OFF state + on-disk file integrity
			if _phase_frame >= 2:
				var logging: bool = _tms.get("_leg_trace_logging")
				var path: String = _tms.get("_leg_trace_csv_path")
				var file: FileAccess = _tms.get("_leg_trace_csv_file")
				var label: String = _hud.get("leg_trace_status_label").text
				print("[LEG_TRACE_TOGGLE_TEST] after OFF tap: logging=%s path='%s' file_open=%s hud='%s'" % [logging, path, file != null, label])
				if logging:
					_fail("expected _leg_trace_logging=false after toggle-OFF")
				if path != "":
					_fail("expected CSV path cleared after toggle-OFF, got '%s'" % path)
				if file != null:
					_fail("expected CSV file handle to be null (closed) after toggle-OFF")
				if label != "TRACKER: OFF":
					_fail("expected HUD label 'TRACKER: OFF' after toggle-OFF, got '%s'" % label)

				## Readability/closure check: a SEPARATE FileAccess.READ
				## open on the SAME path only succeeds cleanly, and only
				## sees the complete flushed content, if tms.gd's own
				## write handle was actually released (not left open) --
				## the exact thing this check exists to prove.
				var read_file: FileAccess = FileAccess.open(_captured_csv_path, FileAccess.READ)
				if read_file == null:
					_fail("could not reopen CSV '%s' for reading after toggle-OFF (error %d) -- file may still be locked/open" % [_captured_csv_path, FileAccess.get_open_error()])
				else:
					var first_line: String = read_file.get_line()
					var expected_header: String = _tms.call("_leg_trace_csv_header_string")
					var header_ok: bool = first_line == expected_header
					if not header_ok:
						_fail("CSV header mismatch after close -- expected 73-col header, got: %s" % first_line)
					var data_line_count: int = 0
					while not read_file.eof_reached():
						var line: String = read_file.get_line()
						if line != "":
							data_line_count += 1
					read_file.close()
					print("[LEG_TRACE_TOGGLE_TEST] closed-file check: path=%s header_ok=%s data_rows=%d" % [_captured_csv_path, header_ok, data_line_count])
					if data_line_count == 0:
						_fail("closed CSV has a valid header but zero data rows -- expected at least one row from the 15-frame ON window")

				print("[LEG_TRACE_TOGGLE_TEST] RESULT=%s" % ("FAIL" if _failed else "PASS"))
				for reason in _fail_reasons:
					print("[LEG_TRACE_TOGGLE_TEST]   - %s" % reason)
				get_tree().quit()
