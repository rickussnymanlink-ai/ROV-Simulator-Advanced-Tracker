extends Control
## Procedurally-drawn "heading sphere" gauge, replacing the flat 2D
## compass dial with something closer to a real ROV pilot console: a
## sphere split into a teal upper (sky) and brown lower (seabed) half,
## latitude-style gridlines every 10 degrees out to 50 (foreshortened
## the way lines of latitude are on an actual sphere viewed face-on,
## not evenly spaced), and compass-point labels printed on the
## sphere's rim that rotate as the vehicle turns -- current heading
## always sits at the top ("lubber line"), exactly like a real gyro
## heading ball, rather than a needle sweeping around a fixed card.
##
## The hemisphere split, rim, and gridlines never change once the
## Control's size is set, so they're computed once in _ready() and
## cached (_lower_hemisphere_polygon, _gridlines) rather than rebuilt
## every _draw() call -- only the compass labels, lubber line, and
## heading/reciprocal text actually depend on heading and need
## recomputing as it changes.

const UPPER_COLOR: Color = Color(0.05, 0.45, 0.55)
const LOWER_COLOR: Color = Color(0.42, 0.30, 0.16)
const RIM_COLOR: Color = Color(1, 1, 1, 0.7)
const RIM_WIDTH: float = 2.0

const GRIDLINE_COLOR: Color = Color(1, 1, 1, 0.45)
const GRIDLINE_WIDTH: float = 1.0
const GRIDLINE_STEP_DEGREES: int = 10
const GRIDLINE_MAX_DEGREES: int = 50
const GRIDLINE_LABEL_FONT_SIZE: int = 11
const GRIDLINE_LABEL_COLOR: Color = Color(1, 1, 1, 0.6)
const GRIDLINE_LABEL_INSET: float = 22.0

const COMPASS_POINTS: Array = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
const COMPASS_LABEL_FONT_SIZE: int = 16
const COMPASS_LABEL_COLOR: Color = Color(1, 1, 1, 0.9)
const COMPASS_LABEL_INSET: float = 20.0

const LUBBER_LINE_COLOR: Color = Color(1.0, 0.5, 0.3, 1.0)
const LUBBER_LINE_LENGTH: float = 14.0
const LUBBER_LINE_WIDTH: float = 4.0

const HEADING_FONT_SIZE: int = 28
const HEADING_COLOR: Color = Color(1, 1, 1, 1)
const RECIPROCAL_FONT_SIZE: int = 16
const RECIPROCAL_COLOR: Color = Color(1.0, 0.5, 0.3, 1.0)

const TOP_TEXT_HEIGHT: float = 34.0
const BOTTOM_TEXT_HEIGHT: float = 24.0
const CIRCLE_ARC_POINTS: int = 48

var _sphere_center: Vector2
var _sphere_radius: float
var _lower_hemisphere_polygon: PackedVector2Array
var _gridlines: Array
var _font: Font


func _ready() -> void:
	_font = ThemeDB.fallback_font
	_recompute_static_geometry()
	resized.connect(_recompute_static_geometry)


## Everything here depends only on this Control's rect size, never on
## heading, so it only needs to run once at startup (and again if the
## element is ever resized) rather than every frame.
func _recompute_static_geometry() -> void:
	var available_height: float = size.y - TOP_TEXT_HEIGHT - BOTTOM_TEXT_HEIGHT
	_sphere_radius = min(size.x, available_height) / 2.0 - 2.0
	_sphere_center = Vector2(size.x / 2.0, TOP_TEXT_HEIGHT + available_height / 2.0)

	_lower_hemisphere_polygon = PackedVector2Array()
	for i in range(CIRCLE_ARC_POINTS + 1):
		var t: float = float(i) / float(CIRCLE_ARC_POINTS)
		var theta: float = t * PI
		_lower_hemisphere_polygon.append(_sphere_center + Vector2(cos(theta), sin(theta)) * _sphere_radius)

	_gridlines = []
	var offset_degrees: int = GRIDLINE_STEP_DEGREES
	while offset_degrees <= GRIDLINE_MAX_DEGREES:
		var phi: float = deg_to_rad(float(offset_degrees))
		_gridlines.append({
			"y_offset": sin(phi) * _sphere_radius,
			"half_width": cos(phi) * _sphere_radius,
			"label": str(offset_degrees),
		})
		offset_degrees += GRIDLINE_STEP_DEGREES


func _process(_delta: float) -> void:
	queue_redraw()


func _draw() -> void:
	draw_circle(_sphere_center, _sphere_radius, UPPER_COLOR)
	draw_colored_polygon(_lower_hemisphere_polygon, LOWER_COLOR)

	for grid in _gridlines:
		_draw_gridline_row(_sphere_center.y - grid["y_offset"], grid["half_width"], grid["label"])
		_draw_gridline_row(_sphere_center.y + grid["y_offset"], grid["half_width"], grid["label"])

	draw_arc(_sphere_center, _sphere_radius, 0, TAU, CIRCLE_ARC_POINTS, RIM_COLOR, RIM_WIDTH)

	for i in range(COMPASS_POINTS.size()):
		var bearing: float = i * 45.0
		_draw_rim_label(bearing - RovState.heading_degrees, COMPASS_POINTS[i])

	var lubber_inner: Vector2 = _sphere_center + Vector2(0, -_sphere_radius)
	var lubber_outer: Vector2 = _sphere_center + Vector2(0, -_sphere_radius - LUBBER_LINE_LENGTH)
	draw_line(lubber_inner, lubber_outer, LUBBER_LINE_COLOR, LUBBER_LINE_WIDTH)

	var heading_text: String = "%03.1f°" % RovState.heading_degrees
	var heading_size: Vector2 = _font.get_string_size(heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, HEADING_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - heading_size.x / 2.0, TOP_TEXT_HEIGHT - 8.0),
		heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, HEADING_FONT_SIZE, HEADING_COLOR
	)

	var reciprocal_heading: float = fposmod(RovState.heading_degrees + 180.0, 360.0)
	var reciprocal_text: String = "%03.1f" % reciprocal_heading
	var reciprocal_size: Vector2 = _font.get_string_size(reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, RECIPROCAL_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - reciprocal_size.x / 2.0, size.y - 6.0),
		reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, RECIPROCAL_FONT_SIZE, RECIPROCAL_COLOR
	)


## A latitude line's chord shortens toward the rim exactly like it
## would on an actual sphere viewed face-on (half_width = radius *
## cos(offset)) rather than being evenly spaced -- the label sits
## inset from the line's own right end so it stays inside the circle
## rather than spilling past the rim.
func _draw_gridline_row(y: float, half_width: float, label: String) -> void:
	draw_line(
		Vector2(_sphere_center.x - half_width, y), Vector2(_sphere_center.x + half_width, y),
		GRIDLINE_COLOR, GRIDLINE_WIDTH
	)
	var label_size: Vector2 = _font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, GRIDLINE_LABEL_FONT_SIZE)
	var label_origin: Vector2 = Vector2(
		_sphere_center.x + half_width - GRIDLINE_LABEL_INSET, y + label_size.y / 4.0
	)
	draw_string(_font, label_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, GRIDLINE_LABEL_FONT_SIZE, GRIDLINE_LABEL_COLOR)


## Same clockwise, 0-degrees-up convention as the old compass needle --
## angle_degrees is the compass point's bearing minus current heading,
## so whichever point matches the current heading lands at the top,
## under the lubber line.
func _draw_rim_label(angle_degrees: float, text: String) -> void:
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = _sphere_center + Vector2(sin(angle_rad), -cos(angle_rad)) * (_sphere_radius - COMPASS_LABEL_INSET)
	var text_size: Vector2 = _font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, COMPASS_LABEL_FONT_SIZE)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 4.0)
	draw_string(_font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, COMPASS_LABEL_FONT_SIZE, COMPASS_LABEL_COLOR)
