extends RigidBody3D
## Thruster-based 6DOF ROV movement. Forces/torques are applied in the
## body's local orientation, not arcade-style world-space flight.
##
## Key bindings are currently hardcoded via Input Map. Future phase: build
## a settings menu allowing the user to rebind these at runtime.

@export var surge_force: float = 400.0
@export var sway_force: float = 300.0
@export var heave_force: float = 300.0
@export var yaw_torque: float = 150.0

@export var upright_correction_strength: float = 8.0
@export var seabed_y: float = -50.0

const DEPTH_CORRECTION_GAIN: float = 40.0
const HEADING_CORRECTION_GAIN: float = 4.0

## linear_damp and angular_damp are native RigidBody3D properties —
## already tunable in the Inspector — set to ~2.5 / ~4.0 on the scene node.


func _ready() -> void:
	gravity_scale = 0.0


func _physics_process(delta: float) -> void:
	_apply_manual_and_auto_forces()
	_apply_upright_correction()
	_update_rov_state()


func _apply_manual_and_auto_forces() -> void:
	var forward: Vector3 = -global_transform.basis.z
	var right: Vector3 = global_transform.basis.x
	var up: Vector3 = global_transform.basis.y

	var surge_input: float = Input.get_axis("move_back", "move_forward")
	var sway_input: float = Input.get_axis("move_left", "move_right")
	var heave_input: float = Input.get_axis("heave_down", "heave_up")
	var yaw_input: float = Input.get_axis("yaw_left", "yaw_right")

	apply_central_force(forward * surge_input * surge_force)
	apply_central_force(right * sway_input * sway_force)

	if RovState.auto_depth_enabled:
		var target_y: float = -RovState.auto_depth_target
		var y_error: float = target_y - global_position.y
		var force_y: float = clamp(y_error * DEPTH_CORRECTION_GAIN, -heave_force, heave_force)
		apply_central_force(Vector3.UP * force_y)
	else:
		apply_central_force(up * heave_input * heave_force)

	if RovState.auto_heading_enabled:
		var heading_error: float = wrapf(RovState.auto_heading_target - RovState.heading_degrees, -180.0, 180.0)
		var torque_amount: float = clamp(heading_error * HEADING_CORRECTION_GAIN, -yaw_torque, yaw_torque)
		apply_torque(Vector3.UP * torque_amount)
	else:
		apply_torque(Vector3.UP * yaw_input * yaw_torque)


func _apply_upright_correction() -> void:
	var current_up: Vector3 = global_transform.basis.y
	var correction_axis: Vector3 = current_up.cross(Vector3.UP)
	apply_torque(correction_axis * upright_correction_strength)


func _update_rov_state() -> void:
	RovState.set_depth(clamp(-global_position.y, 0.0, INF))

	var forward: Vector3 = -global_transform.basis.z
	var heading: float = fposmod(rad_to_deg(atan2(forward.x, -forward.z)), 360.0)
	RovState.set_heading(heading)

	RovState.set_altitude(clamp(global_position.y - seabed_y, 0.0, INF))
