extends Node
## Wires SubViewport camera feeds to their HUD TextureRects and lets
## individual feeds be toggled off (via update mode) to save GPU cost.

@export var main_viewport_path: NodePath
@export var downward_viewport_path: NodePath
@export var main_texture_rect_path: NodePath
@export var downward_texture_rect_path: NodePath

const GRAYSCALE_SHADER_PATH: String = "res://shaders/grayscale.gdshader"

var main_viewport: SubViewport
var downward_viewport: SubViewport
var main_texture_rect: TextureRect
var downward_texture_rect: TextureRect

var _main_color_mode_grayscale: bool = false
var _grayscale_material: ShaderMaterial


func _ready() -> void:
	main_viewport = get_node(main_viewport_path)
	downward_viewport = get_node(downward_viewport_path)
	main_texture_rect = get_node(main_texture_rect_path)
	downward_texture_rect = get_node(downward_texture_rect_path)

	main_texture_rect.texture = main_viewport.get_texture()
	downward_texture_rect.texture = downward_viewport.get_texture()

	main_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE
	downward_viewport.render_target_update_mode = SubViewport.UPDATE_WHEN_VISIBLE

	_grayscale_material = ShaderMaterial.new()
	_grayscale_material.shader = load(GRAYSCALE_SHADER_PATH)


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
