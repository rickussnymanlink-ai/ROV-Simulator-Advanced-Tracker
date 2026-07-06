extends Control
## Reads live values from RovState and updates the HUD telemetry Labels
## every frame. Attach to a Control node inside the HUD CanvasLayer.
##
## Pitch/roll are drawn directly by heading_sphere.gd instead of as
## separate Labels here -- they're now part of the heading instrument
## cluster (roll above the sphere, pitch beside it), so they need the
## same tightly-coupled layout math as the sphere itself rather than
## independently-anchored Control nodes.
##
## The three hold indicators are RichTextLabels rather than plain
## Labels so the status dot can be colored independently of the
## label text (a plain Label only has one font color for its whole
## string).

const HOLD_ON_COLOR: String = "#2ecc71"
const HOLD_OFF_COLOR: String = "#e74c3c"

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
var position_hold_label: RichTextLabel
var depth_hold_label: RichTextLabel
var heading_hold_label: RichTextLabel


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
	position_hold_label.text = "[color=%s]●[/color] POSITION HOLD" % (HOLD_ON_COLOR if RovState.position_hold_enabled else HOLD_OFF_COLOR)
	depth_hold_label.text = "[color=%s]●[/color] DEPTH HOLD" % (HOLD_ON_COLOR if RovState.auto_depth_enabled else HOLD_OFF_COLOR)
	heading_hold_label.text = "[color=%s]●[/color] HEADING HOLD" % (HOLD_ON_COLOR if RovState.auto_heading_enabled else HOLD_OFF_COLOR)
