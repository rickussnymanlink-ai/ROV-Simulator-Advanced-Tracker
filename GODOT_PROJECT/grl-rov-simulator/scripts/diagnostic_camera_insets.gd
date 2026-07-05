extends Node
## Two small picture-in-picture camera insets, purely to visually
## confirm Light5 (top-rear, TMS/docking) and Light6 (rear) actually
## illuminate what they're aimed at -- none of the main Chase/Onboard/
## Remote cameras look backward, so there was previously no way to see
## either light at all. Off by default; toggled together via
## toggle_camera_insets (V key). Not part of the main camera mode
## cycle -- purely a diagnostic/docking-assistance tool.
##
## Reuses the SubViewport + TextureRect pattern from
## camera_feed_manager.gd's earlier feed work: a Camera3D inside a
## SubViewport does not inherit its parent Node3D's transform through
## the tree (the SubViewport isn't a Node3D), so this node -- mounted
## on the ROV -- copies the ROV's world transform combined with each
## camera's own local mount offset onto the cameras every frame.

@export var rear_viewport_path: NodePath
@export var tms_viewport_path: NodePath
@export var rear_camera_path: NodePath
@export var tms_camera_path: NodePath
@export var rear_texture_rect_path: NodePath
@export var tms_texture_rect_path: NodePath
@export var rear_label_path: NodePath
@export var tms_label_path: NodePath

var _rear_viewport: SubViewport
var _tms_viewport: SubViewport
var _rear_camera: Camera3D
var _tms_camera: Camera3D
var _rear_texture_rect: TextureRect
var _tms_texture_rect: TextureRect
var _rear_label: Label
var _tms_label: Label

var _vehicle: Node3D
var _rear_local_transform: Transform3D
var _tms_local_transform: Transform3D

var _active: bool = false


func _ready() -> void:
	_rear_viewport = get_node(rear_viewport_path)
	_tms_viewport = get_node(tms_viewport_path)
	_rear_camera = get_node(rear_camera_path)
	_tms_camera = get_node(tms_camera_path)
	_rear_texture_rect = get_node(rear_texture_rect_path)
	_tms_texture_rect = get_node(tms_texture_rect_path)
	_rear_label = get_node(rear_label_path)
	_tms_label = get_node(tms_label_path)

	_vehicle = get_parent() as Node3D

	_rear_texture_rect.texture = _rear_viewport.get_texture()
	_tms_texture_rect.texture = _tms_viewport.get_texture()

	# Rear: facing straight backward, mounted near Light6.
	_rear_local_transform = Transform3D(Basis(Vector3.UP, PI), Vector3(0, 0.1, 0.5))
	# TMS/docking: facing backward and tilted ~20 degrees upward
	# (pitch applied before the yaw flip so it tilts up rather than
	# down once facing backward), mounted near Light5.
	_tms_local_transform = Transform3D(
		Basis(Vector3.UP, PI) * Basis(Vector3.RIGHT, deg_to_rad(20.0)),
		Vector3(0, 0.55, 0.25)
	)

	set_insets_active(false)


func _process(_delta: float) -> void:
	if _vehicle == null:
		return
	_rear_camera.global_transform = _vehicle.global_transform * _rear_local_transform
	_tms_camera.global_transform = _vehicle.global_transform * _tms_local_transform


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("toggle_camera_insets"):
		set_insets_active(not _active)


func set_insets_active(active: bool) -> void:
	_active = active
	_rear_viewport.render_target_update_mode = (
		SubViewport.UPDATE_WHEN_VISIBLE if active else SubViewport.UPDATE_DISABLED
	)
	_tms_viewport.render_target_update_mode = (
		SubViewport.UPDATE_WHEN_VISIBLE if active else SubViewport.UPDATE_DISABLED
	)
	_rear_texture_rect.visible = active
	_tms_texture_rect.visible = active
	_rear_label.visible = active
	_tms_label.visible = active
