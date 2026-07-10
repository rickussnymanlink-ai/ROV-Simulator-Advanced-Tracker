extends Node
## Headless-only diagnostic: side-by-side comparison harness for the
## sanyabeast/verlet_rope_4_gd addon (res://addons/verlet_rope_4_gd/,
## MIT licensed, fetched for a direct comparison against this
## project's own hand-rolled rope simulation in tms.gd) -- NOT a
## replacement for anything, just a parallel test rig. Builds a
## minimal anchor+target+VerletRope setup entirely in code (no scene
## file, zero changes to main.tscn or tms.gd) and reports the SAME
## kind of stats DebugRopeTest does (sag, kink angle, chain length vs
## target) so the two systems' numbers are directly comparable.
## Total no-op unless --addon-rope-test is passed.
##   "C:/ROV_SIMULATOR/GODOT/Godot_v4.3-stable_win64_console.exe" --headless --path . -- --addon-rope-test --addon-rope-test-offset=25,-2,0 --addon-rope-test-slack=10 --addon-rope-test-wind=3,0 --addon-rope-test-duration=10

const ADDON_SCRIPT_PATH: String = "res://addons/verlet_rope_4_gd/verlet_rope.gd"

const DEFAULT_OFFSET: Vector3 = Vector3(25.0, -2.0, 0.0)
const DEFAULT_DURATION_SECONDS: float = 10.0
const LOG_INTERVAL_SECONDS: float = 1.0
## Matches this project's own ROPE_POINT_COUNT (tms.gd) so particle
## density isn't a confound in the comparison.
const DEFAULT_SIMULATION_PARTICLES: int = 18

var _active: bool = false
var _offset: Vector3 = DEFAULT_OFFSET
var _slack: float = 0.0
var _wind_strength: float = 0.0
var _wind_direction_degrees: float = 0.0
var _duration: float = DEFAULT_DURATION_SECONDS
var _simulation_particles: int = DEFAULT_SIMULATION_PARTICLES
## Overrides for the addon's own tunables -- -1 means "leave at the
## addon's own default." Exists to give the addon a genuinely fair
## shot with settings closer to this project's own tuning (default
## iterations=2 vs our ROPE_CONSTRAINT_ITERATIONS=6; default real-
## world gravity=9.8 vs our deliberately gentle cosmetic-drape
## ROPE_GRAVITY_ACCEL=3.0), not just an out-of-the-box run.
var _iterations_override: int = -1
var _gravity_scale_override: float = -1.0
var _stiffness_override: float = -1.0

var _anchor: Node3D
var _target: Node3D
var _rope: Node
var _started: bool = false
var _elapsed: float = 0.0
var _next_log: float = 0.0
var _prev_particle_positions: PackedVector3Array = PackedVector3Array()
var _max_jitter_seen: float = 0.0


func _ready() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg == "--addon-rope-test":
			_active = true
		elif arg.begins_with("--addon-rope-test-offset="):
			var parts: PackedStringArray = arg.substr(len("--addon-rope-test-offset=")).split(",")
			_offset = Vector3(float(parts[0]), float(parts[1]), float(parts[2]))
		elif arg.begins_with("--addon-rope-test-slack="):
			_slack = float(arg.substr(len("--addon-rope-test-slack=")))
		elif arg.begins_with("--addon-rope-test-wind="):
			var parts: PackedStringArray = arg.substr(len("--addon-rope-test-wind=")).split(",")
			_wind_strength = float(parts[0])
			_wind_direction_degrees = float(parts[1])
		elif arg.begins_with("--addon-rope-test-duration="):
			_duration = float(arg.substr(len("--addon-rope-test-duration=")))
		elif arg.begins_with("--addon-rope-test-particles="):
			_simulation_particles = int(arg.substr(len("--addon-rope-test-particles=")))
		elif arg.begins_with("--addon-rope-test-iterations="):
			_iterations_override = int(arg.substr(len("--addon-rope-test-iterations=")))
		elif arg.begins_with("--addon-rope-test-gravity-scale="):
			_gravity_scale_override = float(arg.substr(len("--addon-rope-test-gravity-scale=")))
		elif arg.begins_with("--addon-rope-test-stiffness="):
			_stiffness_override = float(arg.substr(len("--addon-rope-test-stiffness=")))
	set_process(_active)


func _process(delta: float) -> void:
	if not _started:
		_started = true
		_setup_scene()
		return

	_elapsed += delta
	if _elapsed >= _next_log:
		_next_log += LOG_INTERVAL_SECONDS
		_log_stats()

	if _elapsed >= _duration:
		_log_stats()
		print("[ADDON_ROPE_TEST] RESULT=DONE t=%.2fs max_jitter_seen=%.4f" % [_elapsed, _max_jitter_seen])
		get_tree().quit()


## All rope configuration happens BEFORE add_child(_rope) -- the
## addon's _ready() (triggered synchronously by add_child while the
## tree is already running) calls create_rope() immediately, which
## reads rope_length/attach_start/attach_end/global_position as they
## stand AT THAT MOMENT, so anything set afterward would be too late
## for the initial seed shape.
func _setup_scene() -> void:
	_anchor = Node3D.new()
	_anchor.name = "Anchor"
	add_child(_anchor)
	_anchor.global_position = Vector3.ZERO

	_target = Node3D.new()
	_target.name = "Target"
	add_child(_target)
	_target.global_position = _offset

	var rope_script: Script = load(ADDON_SCRIPT_PATH)
	_rope = rope_script.new()
	_rope.name = "AddonRope"

	var direct_distance: float = _offset.length()
	_rope.set("rope_length", direct_distance + _slack)
	_rope.set("simulation_particles", _simulation_particles)
	_rope.set("attach_start", true)
	_rope.set("attach_end", _target)
	## No camera exists in this headless harness -- draw/notifier are
	## both purely visual/rendering concerns the addon already
	## null-guards, but disabling them here avoids console warning
	## spam and keeps this test focused on the simulation data only,
	## same as DebugRopeTest never touching tms.gd's actual mesh.
	_rope.set("draw", false)
	_rope.set("use_visible_on_screen_notifier", false)
	_rope.set("apply_gravity", true)
	if _iterations_override >= 0:
		_rope.set("iterations", _iterations_override)
	if _gravity_scale_override >= 0.0:
		_rope.set("gravity_scale", _gravity_scale_override)
	if _stiffness_override >= 0.0:
		_rope.set("stiffness", _stiffness_override)

	if _wind_strength > 0.0:
		## Same heading convention as this project's own water current
		## (rov_controller.gd's _apply_water_current / tms.gd's
		## _simulate_rope): 0 deg = -Z.
		var rad: float = deg_to_rad(_wind_direction_degrees)
		var wind_dir: Vector3 = Vector3(sin(rad), 0.0, -cos(rad))
		_rope.set("apply_wind", true)
		_rope.set("wind", wind_dir)
		_rope.set("wind_scale", _wind_strength)
		## apply_wind is a no-op without a noise source (see the
		## addon's own apply_forces()), so this is required, not
		## optional, whenever wind is requested at all.
		_rope.set("wind_noise", FastNoiseLite.new())
	else:
		_rope.set("apply_wind", false)

	add_child(_rope)

	print("[ADDON_ROPE_TEST] start distance=%.2f rope_length=%.2f wind_strength=%.2f wind_dir=%.1f particles=%d stiffness=%.2f iterations=%d preprocess_iterations=%d" % [
		direct_distance, direct_distance + _slack, _wind_strength, _wind_direction_degrees,
		_simulation_particles, _rope.get("stiffness"), _rope.get("iterations"), _rope.get("preprocess_iterations"),
	])


## Same metrics DebugRopeTest reports (max_vertical_sag, chain_length
## vs target, max_kink_angle_deg, jitter via an explicit .duplicate()
## snapshot -- see _debug_rope_test.gd's own fix for why a bare
## assignment there was wrong) so the two systems' numbers read
## side by side without translation.
func _log_stats() -> void:
	if _rope == null:
		return
	var particle_data = _rope.get("_particle_data")
	if particle_data == null:
		print("[ADDON_ROPE_TEST] t=%.1fs no particle data yet" % _elapsed)
		return

	var particles: Array = particle_data.particles
	var count: int = particles.size()
	if count < 2:
		return

	var positions: PackedVector3Array = PackedVector3Array()
	positions.resize(count)
	for i in range(count):
		positions[i] = particles[i].position_current

	var anchor_pos: Vector3 = positions[0]
	var end_pos: Vector3 = positions[count - 1]
	var line_vec: Vector3 = end_pos - anchor_pos
	var line_length: float = line_vec.length()
	var line_dir: Vector3 = line_vec / line_length if line_length > 0.0001 else Vector3.ZERO

	var max_vertical_sag: float = 0.0
	var chain_length: float = 0.0
	var max_point_jitter: float = 0.0

	for i in range(count):
		var to_point: Vector3 = positions[i] - anchor_pos
		var projection: Vector3 = line_dir * to_point.dot(line_dir)
		var perpendicular: Vector3 = to_point - projection
		max_vertical_sag = maxf(max_vertical_sag, -perpendicular.y)

		if i > 0:
			chain_length += positions[i].distance_to(positions[i - 1])
		if _prev_particle_positions.size() == count:
			max_point_jitter = maxf(max_point_jitter, positions[i].distance_to(_prev_particle_positions[i]))

	_prev_particle_positions = positions.duplicate()
	_max_jitter_seen = maxf(_max_jitter_seen, max_point_jitter)

	var max_kink_angle_deg: float = 0.0
	var kinks_over_20deg: int = 0
	for i in range(1, count - 1):
		var seg_in: Vector3 = positions[i] - positions[i - 1]
		var seg_out: Vector3 = positions[i + 1] - positions[i]
		if seg_in.length() < 0.0001 or seg_out.length() < 0.0001:
			continue
		var angle_deg: float = rad_to_deg(seg_in.angle_to(seg_out))
		max_kink_angle_deg = maxf(max_kink_angle_deg, angle_deg)
		if angle_deg > 20.0:
			kinks_over_20deg += 1

	print("[ADDON_ROPE_TEST] t=%.1fs chain_length=%.2f (target=%.2f) max_vertical_sag=%.3f max_point_jitter=%.4f max_kink_angle_deg=%.1f kinks_over_20deg=%d" % [
		_elapsed, chain_length, _rope.get("rope_length"), max_vertical_sag, max_point_jitter, max_kink_angle_deg, kinks_over_20deg,
	])
