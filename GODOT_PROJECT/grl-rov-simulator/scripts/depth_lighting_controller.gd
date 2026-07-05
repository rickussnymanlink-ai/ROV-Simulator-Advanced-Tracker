extends Node
## Darkens the underwater fog/ambient lighting as RovState.depth_meters
## increases, instead of the fixed uniform tint the scene started with.
## Bright and clear in the shallows, fading to genuinely dark by the
## time the ROV reaches the seabed -- calibrated to this scene's actual
## depth range (structures and the seabed itself sit around 45-50m)
## rather than deeper values the ROV could never reach during normal
## play, since the seabed physically stops descent there.
##
## Also camera-mode aware: the ROV's own mounted lights (rov_lights.gd)
## point in the ROV's forward direction, which the Onboard camera looks
## down but Chase/Remote often don't -- switching to those views at
## depth would otherwise show near-total blackness even with the ROV
## lights on. camera_view_toggle.gd calls set_external_view_active()
## whenever the camera mode changes; while Chase or Remote is active,
## this adds a modest ambient/sun boost and eases off the fog on top of
## whatever the depth curve already set, plus switches on a
## non-directional OmniLight3D mounted on the ROV so nearby structure
## and seabed stay visible regardless of which way the ROV happens to
## be facing or where the external camera sits. Onboard leaves all of
## this off, since the ROV's own forward lights already handle it.
##
## Just a handful of float lerps and property writes per frame --
## negligible cost, no need to throttle or cache.

@export var environment_path: NodePath
@export var directional_light_path: NodePath
@export var fill_light_path: NodePath

const SHALLOW_DEPTH: float = 15.0
const DEEP_DEPTH: float = 48.0

const SHALLOW_FOG_DENSITY: float = 0.025
const DEEP_FOG_DENSITY: float = 0.35

const SHALLOW_BACKGROUND: Color = Color(0.12, 0.32, 0.42)
const DEEP_BACKGROUND: Color = Color(0.01, 0.02, 0.03)

const SHALLOW_AMBIENT_ENERGY: float = 1.3
const DEEP_AMBIENT_ENERGY: float = 0.05

const SHALLOW_SUN_ENERGY: float = 0.5
const DEEP_SUN_ENERGY: float = 0.02

## Added on top of the depth-based values only while Chase or Remote is
## the active camera.
const EXTERNAL_VIEW_AMBIENT_BOOST: float = 0.55
const EXTERNAL_VIEW_SUN_BOOST: float = 0.18
const EXTERNAL_VIEW_FOG_MULTIPLIER: float = 0.55

var _environment: Environment
var _directional_light: DirectionalLight3D
var _fill_light: OmniLight3D
var _external_view_active: bool = false


func _ready() -> void:
	var world_environment: WorldEnvironment = get_node(environment_path)
	_environment = world_environment.environment
	_environment.ambient_light_source = Environment.AMBIENT_SOURCE_BG
	_directional_light = get_node(directional_light_path)
	_fill_light = get_node(fill_light_path)
	_fill_light.visible = _external_view_active


## Called by camera_view_toggle.gd whenever the active camera changes --
## true for Chase/Remote, false for Onboard.
func set_external_view_active(active: bool) -> void:
	_external_view_active = active
	_fill_light.visible = active


func _process(_delta: float) -> void:
	var t: float = clamp(
		(RovState.depth_meters - SHALLOW_DEPTH) / (DEEP_DEPTH - SHALLOW_DEPTH), 0.0, 1.0
	)

	var fog_density: float = lerp(SHALLOW_FOG_DENSITY, DEEP_FOG_DENSITY, t)
	var tint: Color = SHALLOW_BACKGROUND.lerp(DEEP_BACKGROUND, t)
	var ambient_energy: float = lerp(SHALLOW_AMBIENT_ENERGY, DEEP_AMBIENT_ENERGY, t)
	var sun_energy: float = lerp(SHALLOW_SUN_ENERGY, DEEP_SUN_ENERGY, t)

	if _external_view_active:
		fog_density *= EXTERNAL_VIEW_FOG_MULTIPLIER
		ambient_energy += EXTERNAL_VIEW_AMBIENT_BOOST
		sun_energy += EXTERNAL_VIEW_SUN_BOOST

	_environment.fog_density = fog_density
	_environment.background_color = tint
	_environment.fog_light_color = tint
	_environment.ambient_light_energy = ambient_energy
	_directional_light.light_energy = sun_energy
