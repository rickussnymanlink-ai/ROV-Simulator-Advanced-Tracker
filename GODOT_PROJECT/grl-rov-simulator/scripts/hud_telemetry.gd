extends Control
## Reads live values from RovState and updates the HUD telemetry Labels
## every frame. Attach to a Control node inside the HUD CanvasLayer.
##
## Pitch/roll are drawn directly by heading_sphere.gd instead of as
## separate Labels here -- they're now part of the heading instrument
## cluster (roll above the sphere, pitch beside it), so they need the
## same tightly-coupled layout math as the sphere itself rather than
## independently-anchored Control nodes.

@export var depth_label_path: NodePath
@export var heading_label_path: NodePath
@export var altitude_label_path: NodePath
@export var tether_label_path: NodePath
@export var position_hold_label_path: NodePath
@export var depth_hold_label_path: NodePath
@export var heading_hold_label_path: NodePath

var depth_label: Label
var heading_label: Label
var altitude_label: Label
var tether_label: Label
var position_hold_label: Label
var depth_hold_label: Label
var heading_hold_label: Label


func _ready() -> void:
	depth_label = get_node(depth_label_path)
	heading_label = get_node(heading_label_path)
	altitude_label = get_node(altitude_label_path)
	tether_label = get_node(tether_label_path)
	position_hold_label = get_node(position_hold_label_path)
	depth_hold_label = get_node(depth_hold_label_path)
	heading_hold_label = get_node(heading_hold_label_path)


func _process(_delta: float) -> void:
	depth_label.text = "DEPTH: %.1f M" % RovState.depth_meters
	heading_label.text = "HDG: %03d°" % (int(round(RovState.heading_degrees)) % 360)
	altitude_label.text = "ALT: %.1f M" % RovState.altitude_meters
	tether_label.text = "TETHER: %.1f M" % RovState.tether_out_meters
	position_hold_label.text = "POSITION HOLD: %s" % ("ON" if RovState.position_hold_enabled else "OFF")
	depth_hold_label.text = "DEPTH HOLD: %s" % ("ON" if RovState.auto_depth_enabled else "OFF")
	heading_hold_label.text = "HEADING HOLD: %s" % ("ON" if RovState.auto_heading_enabled else "OFF")
