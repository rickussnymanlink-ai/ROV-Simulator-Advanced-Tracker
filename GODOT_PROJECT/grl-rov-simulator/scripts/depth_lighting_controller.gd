extends Node
## Darkens the underwater fog/ambient lighting as RovState.depth_meters
## increases, instead of the fixed uniform tint the scene started with.
## Bright and clear in the shallows, fading to genuinely dark by the
## time the ROV reaches the seabed -- calibrated to this scene's actual
## depth range (structures and the seabed itself sit around 45-50m)
## rather than deeper values the ROV could never reach during normal
## play, since the seabed physically stops descent there.
##
## Just a handful of float lerps and property writes per frame --
## negligible cost, no need to throttle or cache.

@export var environment_path: NodePath
@export var directional_light_path: NodePath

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

var _environment: Environment
var _directional_light: DirectionalLight3D


func _ready() -> void:
	var world_environment: WorldEnvironment = get_node(environment_path)
	_environment = world_environment.environment
	_environment.ambient_light_source = Environment.AMBIENT_SOURCE_BG
	_directional_light = get_node(directional_light_path)


func _process(_delta: float) -> void:
	var t: float = clamp(
		(RovState.depth_meters - SHALLOW_DEPTH) / (DEEP_DEPTH - SHALLOW_DEPTH), 0.0, 1.0
	)

	_environment.fog_density = lerp(SHALLOW_FOG_DENSITY, DEEP_FOG_DENSITY, t)
	var tint: Color = SHALLOW_BACKGROUND.lerp(DEEP_BACKGROUND, t)
	_environment.background_color = tint
	_environment.fog_light_color = tint
	_environment.ambient_light_energy = lerp(SHALLOW_AMBIENT_ENERGY, DEEP_AMBIENT_ENERGY, t)
	_directional_light.light_energy = lerp(SHALLOW_SUN_ENERGY, DEEP_SUN_ENERGY, t)
