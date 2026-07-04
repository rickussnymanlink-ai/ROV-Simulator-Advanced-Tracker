extends Control
## TEMPORARY DEBUG OVERLAY -- delete this script and its HUD nodes once
## camera and movement values are locked in from live testing.
##
## Shows which camera is active and exposes live sliders for the ROV's
## movement tuning @export vars, so values can be dialed in during play
## without editing code and restarting.

@export var rov_path: NodePath
@export var main_view_camera_path: NodePath

@export var camera_mode_label_path: NodePath

@export var yaw_slider_path: NodePath
@export var yaw_value_label_path: NodePath
@export var surge_slider_path: NodePath
@export var surge_value_label_path: NodePath
@export var sway_slider_path: NodePath
@export var sway_value_label_path: NodePath
@export var heave_slider_path: NodePath
@export var heave_value_label_path: NodePath

var _rov: Node
var _main_view_camera: Camera3D
var _camera_mode_label: Label

var _yaw_slider: HSlider
var _yaw_value_label: Label
var _surge_slider: HSlider
var _surge_value_label: Label
var _sway_slider: HSlider
var _sway_value_label: Label
var _heave_slider: HSlider
var _heave_value_label: Label


func _ready() -> void:
	_rov = get_node(rov_path)
	_main_view_camera = get_node(main_view_camera_path)
	_camera_mode_label = get_node(camera_mode_label_path)

	_yaw_slider = get_node(yaw_slider_path)
	_yaw_value_label = get_node(yaw_value_label_path)
	_surge_slider = get_node(surge_slider_path)
	_surge_value_label = get_node(surge_value_label_path)
	_sway_slider = get_node(sway_slider_path)
	_sway_value_label = get_node(sway_value_label_path)
	_heave_slider = get_node(heave_slider_path)
	_heave_value_label = get_node(heave_value_label_path)

	_yaw_slider.value = _rov.yaw_torque
	_surge_slider.value = _rov.surge_force
	_sway_slider.value = _rov.sway_force
	_heave_slider.value = _rov.heave_force
	_update_all_value_labels()

	_yaw_slider.value_changed.connect(_on_yaw_changed)
	_surge_slider.value_changed.connect(_on_surge_changed)
	_sway_slider.value_changed.connect(_on_sway_changed)
	_heave_slider.value_changed.connect(_on_heave_changed)


func _process(_delta: float) -> void:
	_camera_mode_label.text = "CAMERA: CHASE" if _main_view_camera.current else "CAMERA: OBSERVER"


func _on_yaw_changed(value: float) -> void:
	_rov.yaw_torque = value
	_yaw_value_label.text = "YAW TORQUE: %.1f" % value


func _on_surge_changed(value: float) -> void:
	_rov.surge_force = value
	_surge_value_label.text = "SURGE: %d" % value


func _on_sway_changed(value: float) -> void:
	_rov.sway_force = value
	_sway_value_label.text = "SWAY: %d" % value


func _on_heave_changed(value: float) -> void:
	_rov.heave_force = value
	_heave_value_label.text = "HEAVE: %d" % value


func _update_all_value_labels() -> void:
	_yaw_value_label.text = "YAW TORQUE: %.1f" % _yaw_slider.value
	_surge_value_label.text = "SURGE: %d" % _surge_slider.value
	_sway_value_label.text = "SWAY: %d" % _sway_slider.value
	_heave_value_label.text = "HEAVE: %d" % _heave_slider.value
