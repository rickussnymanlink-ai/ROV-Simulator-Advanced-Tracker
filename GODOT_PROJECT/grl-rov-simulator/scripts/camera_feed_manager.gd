extends Node
## Wires SubViewport camera feeds to their HUD TextureRects and lets
## individual feeds be toggled off (via update mode) to save GPU cost.
##
## A SubViewport is not a Node3D, so a Camera3D parented inside one does
## not inherit the vehicle's transform through the tree — it renders the
## shared World3D but stays wherever its own local transform puts it.
## This node is expected to be mounted on the vehicle, so it copies the
## vehicle's transform onto each camera every frame to keep the feeds
## following it.

@export var main_viewport_path: NodePath
@export var downward_viewport_path: NodePath
@export var rear_viewport_path: NodePath
@export var tms_viewport_path: NodePath
@export var main_texture_rect_path: NodePath
@export var downward_texture_rect_path: NodePath
@export var rear_texture_rect_path: NodePath
@export var tms_texture_rect_path: NodePath
@export var main_camera_path: NodePath
@export var downward_camera_path: NodePath
@export var rear_camera_path: NodePath
@export var tms_camera_path: NodePath

const GRAYSCALE_SHADER_PATH: String = "res://shaders/grayscale.gdshader"

var main_viewport: SubViewport
var downward_viewport: SubViewport
var rear_viewport: SubViewport
var tms_viewport: SubViewport
var main_texture_rect: TextureRect
var downward_texture_rect: TextureRect
var rear_texture_rect: TextureRect
var tms_texture_rect: TextureRect
var main_camera: Camera3D
var downward_camera: Camera3D
var rear_camera: Camera3D
var tms_camera: Camera3D

var _vehicle: Node3D
var _downward_local_basis: Basis = Basis(Vector3.RIGHT, deg_to_rad(-90.0))
var _rear_local_basis: Basis = Basis(Vector3.UP, deg_to_rad(180.0))

## Placeholder offset for the TMS (Tether Management System) cage camera —
## there's no TMS cage model yet, so this just parks the camera near the
## top-rear of the ROV facing forward-ish until the real cage exists.
var _tms_local_offset: Vector3 = Vector3(0.0, 0.3, 0.4)

var _main_color_mode_grayscale: bool = false
var _grayscale_material: ShaderMaterial


func _ready() -> void:
	main_viewport = get_node(main_viewport_path)
	downward_viewport = get_node(downward_viewport_path)
	rear_viewport = get_node(rear_viewport_path)
	tms_viewport = get_node(tms_viewport_path)
	main_texture_rect = get_node(main_texture_rect_path)
	downward_texture_rect = get_node(downward_texture_rect_path)
	rear_texture_rect = get_node(rear_texture_rect_path)
	tms_texture_rect = get_node(tms_texture_rect_path)
	main_camera = get_node(main_camera_path)
	downward_camera = get_node(downward_camera_path)
	rear_camera = get_node(rear_camera_path)
	tms_camera = get_node(tms_camera_path)

	_vehicle = get_parent() as Node3D

	main_texture_rect.texture = main_viewport.get_texture()
	downward_texture_rect.texture = downward_viewport.get_texture()
	rear_texture_rect.texture = rear_viewport.get_texture()
	tms_texture_rect.texture = tms_viewport.get_texture()

	main_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE
	downward_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE
	rear_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE
	tms_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE

	_grayscale_material = ShaderMaterial.new()
	_grayscale_material.shader = load(GRAYSCALE_SHADER_PATH)


func _process(_delta: float) -> void:
	if _vehicle == null:
		return
	main_camera.global_transform = _vehicle.global_transform
	downward_camera.global_transform = Transform3D(
		_vehicle.global_transform.basis * _downward_local_basis,
		_vehicle.global_transform.origin
	)
	rear_camera.global_transform = Transform3D(
		_vehicle.global_transform.basis * _rear_local_basis,
		_vehicle.global_transform.origin
	)
	tms_camera.global_transform = Transform3D(
		_vehicle.global_transform.basis,
		_vehicle.global_transform.origin + _vehicle.global_transform.basis * _tms_local_offset
	)


func set_feed_active(feed_name: String, active: bool) -> void:
	var viewport: SubViewport
	var texture_rect: TextureRect

	match feed_name:
		"main":
			viewport = main_viewport
			texture_rect = main_texture_rect
		"downward":
			viewport = downward_viewport
			texture_rect = downward_texture_rect
		"rear":
			viewport = rear_viewport
			texture_rect = rear_texture_rect
		"tms":
			viewport = tms_viewport
			texture_rect = tms_texture_rect
		_:
			push_warning("CameraFeedManager: unknown feed '%s'" % feed_name)
			return

	viewport.render_target_update_mode = (
		SubViewport.UPDATE_WHEN_VISIBLE if active else SubViewport.UPDATE_DISABLED
	)
	texture_rect.visible = active


func toggle_main_camera_color_mode() -> void:
	_main_color_mode_grayscale = not _main_color_mode_grayscale
	main_texture_rect.material = _grayscale_material if _main_color_mode_grayscale else null
