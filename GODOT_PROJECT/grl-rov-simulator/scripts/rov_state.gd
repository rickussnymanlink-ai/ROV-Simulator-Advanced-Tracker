extends Node
## Single source of truth for ROV state. Other scripts read from here —
## do not duplicate this data locally in the controller or HUD.

var depth_meters: float = 0.0
var heading_degrees: float = 0.0
var altitude_meters: float = 0.0
var tether_out_meters: float = 0.0
var pitch_degrees: float = 0.0
var roll_degrees: float = 0.0

var auto_depth_enabled: bool = false
var auto_heading_enabled: bool = false
var auto_altitude_enabled: bool = false
var station_keeping_enabled: bool = false
var position_keeping_enabled: bool = false

var auto_depth_target: float = 0.0
var auto_heading_target: float = 0.0
var auto_altitude_target: float = 0.0

var tms_latched: bool = true
var tms_door_open: bool = false


func set_depth(m: float) -> void:
	depth_meters = m


func set_heading(deg: float) -> void:
	heading_degrees = fposmod(deg, 360.0)


func set_altitude(m: float) -> void:
	altitude_meters = m


func set_tether_out(m: float) -> void:
	tether_out_meters = m


func set_pitch(deg: float) -> void:
	pitch_degrees = deg


func set_roll(deg: float) -> void:
	roll_degrees = deg


func toggle_auto_depth() -> void:
	auto_depth_enabled = not auto_depth_enabled
	if auto_depth_enabled:
		auto_depth_target = depth_meters


func toggle_auto_heading() -> void:
	auto_heading_enabled = not auto_heading_enabled
	if auto_heading_enabled:
		auto_heading_target = heading_degrees


func toggle_auto_altitude() -> void:
	auto_altitude_enabled = not auto_altitude_enabled
	if auto_altitude_enabled:
		auto_altitude_target = altitude_meters


func toggle_station_keeping() -> void:
	station_keeping_enabled = not station_keeping_enabled


func toggle_position_keeping() -> void:
	position_keeping_enabled = not position_keeping_enabled
