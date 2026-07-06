extends Control
## Procedurally-drawn "heading sphere" gauge, replacing the flat 2D
## compass dial with something closer to a real ROV pilot console: a
## plain black instrument face with latitude-style gridlines every 10
## degrees out to 50 (foreshortened the way lines of latitude are on
## an actual sphere viewed face-on, not evenly spaced), fine 1-degree
## rim ticks, and compass-point labels printed just OUTSIDE the rim
## that rotate as the vehicle turns -- current heading always sits at
## the top ("lubber line"), exactly like a real gyro heading ball,
## rather than a needle sweeping around a fixed card. Gridlines/ticks
## stay inside the face (fine degree detail); N/NE/E/... sit outside
## it (coarse direction reference) so the two don't visually compete.
##
## Pitch and roll are drawn here too rather than as separate Labels
## elsewhere, since the whole point is one connected instrument
## cluster: heading number above the sphere, reciprocal heading below
## it, then PITCH and ROLL stacked underneath that -- all sharing this
## Control's own layout math instead of being independently positioned
## and drifting out of alignment with the sphere whenever it's resized.
## PITCH and ROLL each get their own color so the two numbers are
## distinguishable at a glance without reading the labels.
##
## The rim ticks and gridlines never change once the Control's size is
## set, so they're computed once in _ready() (and again only via the
## resized signal) rather than rebuilt every _draw() call -- only the
## compass labels, lubber line, and the five live text values actually
## depend on RovState and need recomputing as it changes.

const FACE_COLOR: Color = Color(0, 0, 0, 1)
const RIM_COLOR: Color = Color(1, 1, 1, 1)
const RIM_WIDTH: float = 3.0

const RIM_TICK_STEP_DEGREES: int = 1
const RIM_TICK_MAJOR_STEP_DEGREES: int = 10
const RIM_TICK_MINOR_LENGTH: float = 4.0
const RIM_TICK_MINOR_WIDTH: float = 1.0
const RIM_TICK_MINOR_COLOR: Color = Color(1, 1, 1, 0.55)
const RIM_TICK_MAJOR_LENGTH: float = 8.0
const RIM_TICK_MAJOR_WIDTH: float = 2.0
const RIM_TICK_MAJOR_COLOR: Color = Color(1, 1, 1, 0.95)

const GRIDLINE_COLOR: Color = Color(1, 1, 1, 0.45)
const GRIDLINE_WIDTH: float = 1.0
const GRIDLINE_STEP_DEGREES: int = 10
const GRIDLINE_MAX_DEGREES: int = 50
const GRIDLINE_LABEL_FONT_SIZE: int = 11
const GRIDLINE_LABEL_COLOR: Color = Color(1, 1, 1, 0.8)
## Further in from the line's rim-side end than before, so the number
## sits comfortably clear of the outer rim ticks and N/NE/... labels.
const GRIDLINE_LABEL_INSET: float = 22.0
## Clear space kept between a gridline and its number -- applied on
## the side of the line facing the sphere's center (see inward_sign in
## _draw_gridline_row), so the line never runs through the digits.
const GRIDLINE_LABEL_GAP: float = 3.0

const COMPASS_POINTS: Array = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
const COMPASS_LABEL_FONT_SIZE: int = 13
const COMPASS_LABEL_COLOR: Color = Color(1, 1, 1, 0.9)
const COMPASS_LABEL_OUTSET: float = 8.0

const LUBBER_LINE_COLOR: Color = Color(1.0, 0.5, 0.3, 1.0)
const LUBBER_LINE_LENGTH: float = 10.0
const LUBBER_LINE_WIDTH: float = 3.0

const HEADING_FONT_SIZE: int = 24
const HEADING_COLOR: Color = Color(1, 1, 1, 1)
const RECIPROCAL_FONT_SIZE: int = 16
const RECIPROCAL_COLOR: Color = Color(1, 1, 1, 0.85)
const PITCH_FONT_SIZE: int = 14
## Cyan -- distinct from ROLL_COLOR and from the orange lubber line.
const PITCH_COLOR: Color = Color(0.3, 0.85, 1.0, 1.0)
const ROLL_FONT_SIZE: int = 14
## Yellow -- distinct from PITCH_COLOR and from the orange lubber line.
const ROLL_COLOR: Color = Color(1.0, 0.85, 0.2, 1.0)

## Vertical space above/below the sphere reserved for the heading
## number and for the reciprocal+PITCH+ROLL stack respectively --
## the sphere itself fills whatever is left after these two are
## subtracted from the Control's size.
const HEADING_AREA_HEIGHT: float = 58.0
const BOTTOM_CLUSTER_HEIGHT: float = 76.0
## Keeps the rotating N/E/S/W rim labels (radius + COMPASS_LABEL_OUTSET
## plus their own text width) clear of this Control's own left/right
## edges now that the sphere is centered across the full width.
const SIDE_MARGIN: float = 30.0

## Heading text is positioned as an offset from the sphere's own top
## edge (computed at draw time) rather than from the top of the
## reserved area -- the rotating rim labels (N/NE/... at radius +
## COMPASS_LABEL_OUTSET) sit just outside that same top edge, so
## anchoring the baseline directly to the top edge keeps a consistent,
## correct gap regardless of how big the sphere ends up being, instead
## of an independent guess that only happens to not collide at one
## particular size. Reciprocal/PITCH/ROLL below the sphere follow the
## same reasoning, anchored to the sphere's bottom edge.
const HEADING_BASELINE_ABOVE_SPHERE_TOP: float = 42.0
## The rim's own "S" label sits just below the sphere's bottom edge
## too (radius + COMPASS_LABEL_OUTSET), so the reciprocal baseline
## needs enough clearance past that label's own extent to not overlap
## it -- 30px covers the label's ascent plus a small gap.
const RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM: float = 30.0
const PITCH_BASELINE_BELOW_SPHERE_BOTTOM: float = 48.0
const ROLL_BASELINE_BELOW_SPHERE_BOTTOM: float = 66.0

const CIRCLE_ARC_POINTS: int = 48

var _sphere_center: Vector2
var _sphere_radius: float
var _gridlines: Array
var _rim_ticks: Array
var _font: Font


func _ready() -> void:
	_font = ThemeDB.fallback_font
	_recompute_static_geometry()
	resized.connect(_recompute_static_geometry)


## Everything here depends only on this Control's rect size, never on
## heading, so it only needs to run once at startup (and again if the
## element is ever resized) rather than every frame.
func _recompute_static_geometry() -> void:
	var sphere_area_width: float = size.x - SIDE_MARGIN * 2.0
	var sphere_area_height: float = size.y - HEADING_AREA_HEIGHT - BOTTOM_CLUSTER_HEIGHT
	## Clamped to 0 rather than going negative -- the CompassDial's own
	## anchors already keep sphere_area_height positive at any sane
	## window size, but this keeps a pathologically squashed window
	## from feeding draw_circle/draw_arc a negative radius.
	_sphere_radius = max(min(sphere_area_width, sphere_area_height) / 2.0 - 2.0, 0.0)
	_sphere_center = Vector2(size.x / 2.0, HEADING_AREA_HEIGHT + sphere_area_height / 2.0)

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

	## Rim tick geometry only depends on _sphere_radius, not heading --
	## the rose rotation is applied at draw time as a per-frame angular
	## offset, not baked in here.
	_rim_ticks = []
	for tick_degrees in range(0, 360, RIM_TICK_STEP_DEGREES):
		var is_major: bool = tick_degrees % RIM_TICK_MAJOR_STEP_DEGREES == 0
		_rim_ticks.append({
			"bearing": float(tick_degrees),
			"length": RIM_TICK_MAJOR_LENGTH if is_major else RIM_TICK_MINOR_LENGTH,
			"width": RIM_TICK_MAJOR_WIDTH if is_major else RIM_TICK_MINOR_WIDTH,
			"color": RIM_TICK_MAJOR_COLOR if is_major else RIM_TICK_MINOR_COLOR,
		})


func _process(_delta: float) -> void:
	queue_redraw()


func _draw() -> void:
	draw_circle(_sphere_center, _sphere_radius, FACE_COLOR)

	## inward_sign points each label toward the sphere's center rather
	## than letting it straddle its own line -- above-center rows push
	## their label down, below-center rows push theirs up.
	for grid in _gridlines:
		_draw_gridline_row(_sphere_center.y - grid["y_offset"], grid["half_width"], grid["label"], 1.0)
		_draw_gridline_row(_sphere_center.y + grid["y_offset"], grid["half_width"], grid["label"], -1.0)

	## Rim ticks rotate with the compass rose (bearing - heading), same
	## as the compass point labels, since they're finer detail on the
	## same rotating card rather than a separate fixed reference.
	var heading: float = RovState.heading_degrees
	for tick in _rim_ticks:
		var angle_rad: float = deg_to_rad(tick["bearing"] - heading)
		var direction: Vector2 = Vector2(sin(angle_rad), -cos(angle_rad))
		var outer: Vector2 = _sphere_center + direction * _sphere_radius
		var inner: Vector2 = _sphere_center + direction * (_sphere_radius - tick["length"])
		draw_line(inner, outer, tick["color"], tick["width"])

	draw_arc(_sphere_center, _sphere_radius, 0, TAU, CIRCLE_ARC_POINTS, RIM_COLOR, RIM_WIDTH)

	for i in range(COMPASS_POINTS.size()):
		var bearing: float = i * 45.0
		_draw_rim_label(bearing - heading, COMPASS_POINTS[i])

	var lubber_inner: Vector2 = _sphere_center + Vector2(0, -_sphere_radius)
	var lubber_outer: Vector2 = _sphere_center + Vector2(0, -_sphere_radius - LUBBER_LINE_LENGTH)
	draw_line(lubber_inner, lubber_outer, LUBBER_LINE_COLOR, LUBBER_LINE_WIDTH)

	## Heading stacked above the sphere -- positioned as an offset from
	## the sphere's own top edge (not the reserved area's nominal
	## height) so it stays correctly clear of the rotating rim labels,
	## which sit just outside that same top edge.
	var sphere_top: float = _sphere_center.y - _sphere_radius
	var heading_text: String = "%03.1f°" % heading
	var heading_size: Vector2 = _font.get_string_size(heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, HEADING_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - heading_size.x / 2.0, sphere_top - HEADING_BASELINE_ABOVE_SPHERE_TOP),
		heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, HEADING_FONT_SIZE, HEADING_COLOR
	)

	## Reciprocal heading, then PITCH and ROLL stacked directly beneath
	## it, below the sphere -- one connected readout rather than PITCH
	## and ROLL floating elsewhere, each anchored to the sphere's own
	## bottom edge for the same resize-safe reasoning as the heading.
	var sphere_bottom: float = _sphere_center.y + _sphere_radius
	var reciprocal_heading: float = fposmod(heading + 180.0, 360.0)
	var reciprocal_text: String = "%03.1f" % reciprocal_heading
	var reciprocal_size: Vector2 = _font.get_string_size(reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, RECIPROCAL_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - reciprocal_size.x / 2.0, sphere_bottom + RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM),
		reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, RECIPROCAL_FONT_SIZE, RECIPROCAL_COLOR
	)

	var pitch_text: String = "PITCH: %+.1f°" % RovState.pitch_degrees
	var pitch_size: Vector2 = _font.get_string_size(pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, PITCH_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - pitch_size.x / 2.0, sphere_bottom + PITCH_BASELINE_BELOW_SPHERE_BOTTOM),
		pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, PITCH_FONT_SIZE, PITCH_COLOR
	)

	var roll_text: String = "ROLL: %+.1f°" % RovState.roll_degrees
	var roll_size: Vector2 = _font.get_string_size(roll_text, HORIZONTAL_ALIGNMENT_LEFT, -1, ROLL_FONT_SIZE)
	draw_string(
		_font, Vector2(_sphere_center.x - roll_size.x / 2.0, sphere_bottom + ROLL_BASELINE_BELOW_SPHERE_BOTTOM),
		roll_text, HORIZONTAL_ALIGNMENT_LEFT, -1, ROLL_FONT_SIZE, ROLL_COLOR
	)


## A latitude line's chord shortens toward the rim exactly like it
## would on an actual sphere viewed face-on (half_width = radius *
## cos(offset)) rather than being evenly spaced -- the label sits
## inset from the line's own right end so it stays inside the circle
## rather than spilling past the rim. Its baseline is offset using the
## font's actual ascent/descent (not a fraction-of-height guess) so
## the gridline never runs through the digits -- inward_sign picks
## which side of the line (+1 below, -1 above) keeps the label facing
## the sphere's center.
func _draw_gridline_row(y: float, half_width: float, label: String, inward_sign: float) -> void:
	draw_line(
		Vector2(_sphere_center.x - half_width, y), Vector2(_sphere_center.x + half_width, y),
		GRIDLINE_COLOR, GRIDLINE_WIDTH
	)
	var ascent: float = _font.get_ascent(GRIDLINE_LABEL_FONT_SIZE)
	var descent: float = _font.get_descent(GRIDLINE_LABEL_FONT_SIZE)
	var clearance: float = ascent if inward_sign > 0 else descent
	var baseline_y: float = y + inward_sign * (GRIDLINE_LABEL_GAP + clearance)
	## The innermost ring's two mirrored rows sit close enough to the
	## center that pushing both inward would run them into each other
	## -- clamp so each stays entirely on its own half of the sphere.
	if inward_sign > 0:
		baseline_y = min(baseline_y, _sphere_center.y - descent - GRIDLINE_LABEL_GAP)
	else:
		baseline_y = max(baseline_y, _sphere_center.y + ascent + GRIDLINE_LABEL_GAP)
	var label_origin: Vector2 = Vector2(_sphere_center.x + half_width - GRIDLINE_LABEL_INSET, baseline_y)
	draw_string(_font, label_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, GRIDLINE_LABEL_FONT_SIZE, GRIDLINE_LABEL_COLOR)


## Same clockwise, 0-degrees-up convention as the rim ticks --
## angle_degrees is the compass point's bearing minus current heading,
## so whichever point matches the current heading lands at the top,
## under the lubber line. Placed just OUTSIDE the rim (radius + outset)
## rather than inside, so the coarse compass points and the fine
## gridline/tick detail don't visually compete for the same space.
func _draw_rim_label(angle_degrees: float, text: String) -> void:
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = _sphere_center + Vector2(sin(angle_rad), -cos(angle_rad)) * (_sphere_radius + COMPASS_LABEL_OUTSET)
	var text_size: Vector2 = _font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, COMPASS_LABEL_FONT_SIZE)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 4.0)
	draw_string(_font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, COMPASS_LABEL_FONT_SIZE, COMPASS_LABEL_COLOR)
