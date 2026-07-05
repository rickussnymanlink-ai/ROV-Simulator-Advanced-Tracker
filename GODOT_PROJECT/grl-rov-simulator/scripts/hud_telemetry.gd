extends Control
## Reads live values from RovState and updates the HUD telemetry Labels
## every frame. Attach to a Control node inside the HUD CanvasLayer.

@export var depth_label_path: NodePath
@export var heading_label_path: NodePath
@export var altitude_label_path: NodePath
@export var tether_label_path: NodePath
@export var pitch_label_path: NodePath
@export var roll_label_path: NodePath
@export var position_hold_label_path: NodePath
@export var depth_hold_label_path: NodePath
@export var heading_hold_label_path: NodePath

var depth_label: Label
var heading_label: Label
var altitude_label: Label
var tether_label: Label
var pitch_label: Label
var roll_label: Label
var position_hold_label: Label
var depth_hold_label: Label
var heading_hold_label: Label


func _ready() -> void:
	depth_label = get_node(depth_label_path)
	heading_label = get_node(heading_label_path)
	altitude_label = get_node(altitude_label_path)
	tether_label = get_node(tether_label_path)
	pitch_label = get_node(pitch_label_path)
	roll_label = get_node(roll_label_path)
	position_hold_label = get_node(position_hold_label_path)
	depth_hold_label = get_node(depth_hold_label_path)
	heading_hold_label = get_node(heading_hold_label_path)


func _process(_delta: float) -> void:
	depth_label.text = "DEPTH: %.1f M" % RovState.depth_meters
	heading_label.text = "HDG: %03d°" % (int(round(RovState.heading_degrees)) % 360)
	altitude_label.text = "ALT: %.1f M" % RovState.altitude_meters
	tether_label.text = "TETHER: %.1f M" % RovState.tether_out_meters
	pitch_label.text = "PITCH: %+.1f°" % RovState.pitch_degrees
	roll_label.text = "ROLL: %+.1f°" % RovState.roll_degrees
	position_hold_label.text = "POSITION HOLD: %s" % ("ON" if RovState.position_hold_enabled else "OFF")
	depth_hold_label.text = "DEPTH HOLD: %s" % ("ON" if RovState.auto_depth_enabled else "OFF")
	heading_hold_label.text = "HEADING HOLD: %s" % ("ON" if RovState.auto_heading_enabled else "OFF")
