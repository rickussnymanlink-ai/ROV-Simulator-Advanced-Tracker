extends Control
## Procedurally-drawn "heading sphere" gauge: a standard compass rose,
## the kind seen on any ship's compass or aircraft heading indicator --
## a plain black instrument face with 1-degree rim ticks (major every
## 10), a numbered degree scale every 30 degrees (000/030/060/.../330)
## just inside the rim, and compass-point letters (N/NE/E/...) just
## outside it. All three rotate together as the vehicle turns, in
## clockwise/true-bearing order -- current heading always sits at the
## top ("lubber line"), exactly like a real gyro heading ball, rather
## than a needle sweeping around a fixed card. Numbers sit inside the
## rim and letters outside it so the two don't visually compete.
##
## Pitch/roll and the four auto-hold indicators are drawn here too
## rather than as separate Labels elsewhere, since the whole point is
## one connected instrument cluster, top to bottom: hold status dots,
## heading number, sphere (with PITCH/ROLL stacked in its own open
## center, clear of the rim's ticks/labels), reciprocal heading -- all
## sharing this Control's own layout math instead of being
## independently positioned and drifting out of alignment whenever
## it's resized. The sphere's own West edge sits flush with the same
## left edge as the hold/telemetry text (TEXT_LEFT_X) so the whole
## cluster -- circle included -- reads as one flush-left column.
##
## Every size in the cluster (sphere radius, font sizes, gaps, tick
## lengths) is expressed as a BASE_* constant tuned at _scale == 1.0,
## then multiplied by _scale at draw/layout time. _scale itself is
## how much of the full design's total height actually fits in this
## Control's current size -- so on a short window the whole cluster
## shrinks together proportionally instead of clipping or overlapping
## while a small window keeps forcing full-size text into less room.
##
## The rim ticks only depend on _sphere_radius, not heading, so
## they're computed once in _ready() (and again only via the resized
## signal) rather than rebuilt every _draw() call -- only the degree
## scale, compass labels, lubber line, hold dots, and live text values
## actually depend on RovState (current heading) and need recomputing
## every frame.

const FACE_COLOR: Color = Color(0, 0, 0, 1)
const RIM_COLOR: Color = Color(1, 1, 1, 1)
const BASE_RIM_WIDTH: float = 3.0

const RIM_TICK_STEP_DEGREES: int = 1
const RIM_TICK_MAJOR_STEP_DEGREES: int = 10
const BASE_RIM_TICK_MINOR_LENGTH: float = 4.0
const BASE_RIM_TICK_MINOR_WIDTH: float = 1.0
const RIM_TICK_MINOR_COLOR: Color = Color(1, 1, 1, 0.55)
const BASE_RIM_TICK_MAJOR_LENGTH: float = 8.0
const BASE_RIM_TICK_MAJOR_WIDTH: float = 2.0
const RIM_TICK_MAJOR_COLOR: Color = Color(1, 1, 1, 0.95)

## Standard compass-rose degree scale -- 000/030/060/.../330, printed
## just inside the rim, rotating with the card the same as the rim
## ticks and compass-point letters (not a specialized gauge with
## foreshortened/mirrored gridlines).
const DEGREE_LABEL_STEP_DEGREES: int = 30
const BASE_DEGREE_LABEL_FONT_SIZE: int = 11
const DEGREE_LABEL_COLOR: Color = Color(1, 1, 1, 0.8)
const BASE_DEGREE_LABEL_INSET: float = 18.0

const COMPASS_POINTS: Array = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
const BASE_COMPASS_LABEL_FONT_SIZE: int = 13
const COMPASS_LABEL_COLOR: Color = Color(1, 1, 1, 0.9)
const BASE_COMPASS_LABEL_OUTSET: float = 8.0

const LUBBER_LINE_COLOR: Color = Color(1.0, 0.5, 0.3, 1.0)
const BASE_LUBBER_LINE_LENGTH: float = 10.0
const BASE_LUBBER_LINE_WIDTH: float = 3.0

const BASE_HEADING_FONT_SIZE: int = 24
const HEADING_COLOR: Color = Color(1, 1, 1, 1)
const BASE_RECIPROCAL_FONT_SIZE: int = 16
const RECIPROCAL_COLOR: Color = Color(1, 1, 1, 0.85)
const BASE_PITCH_FONT_SIZE: int = 14
## Cyan -- distinct from ROLL_COLOR and from the orange lubber line.
const PITCH_COLOR: Color = Color(0.3, 0.85, 1.0, 1.0)
const BASE_ROLL_FONT_SIZE: int = 14
## Yellow -- distinct from PITCH_COLOR and from the orange lubber line.
const ROLL_COLOR: Color = Color(1.0, 0.85, 0.2, 1.0)

## The four auto-hold indicators, stacked above the heading number --
## grouped into this same cluster (rather than floating elsewhere on
## the HUD) since they're all ROV-state readouts belonging with the
## heading/pitch/roll instrument, and need the same scaling.
const HOLD_ROWS: Array = ["POSITION HOLD", "DEPTH HOLD", "HEADING HOLD", "ALTITUDE HOLD"]
const BASE_HOLD_FONT_SIZE: int = 16
const HOLD_LABEL_COLOR: Color = Color(1, 1, 1, 1)
const HOLD_ON_COLOR: Color = Color(0.18, 0.8, 0.44, 1.0)
const HOLD_OFF_COLOR: Color = Color(0.91, 0.3, 0.24, 1.0)
const BASE_HOLD_DOT_RADIUS: float = 5.0
const BASE_HOLD_DOT_TEXT_GAP: float = 8.0
const BASE_HOLD_ROW_HEIGHT: float = 24.0

## "Design" (_scale == 1.0) dimensions this whole cluster is tuned
## for. _scale shrinks every one of these in lockstep when the
## available viewport height can't fit the full design, instead of
## letting a small window clip or overlap it.
## Bumped from 100 -- with PITCH/ROLL relocated into the dial's own
## open center (see _draw_center_attitude_readouts), the space that
## used to be reserved for them below the sphere goes toward a
## noticeably bigger, more legible dial instead. Capped at 120 rather
## than pushed further: the compass-point labels sit OUTSET from the
## rim (see BASE_COMPASS_LABEL_OUTSET / _draw_rim_label), so their
## reach grows with the radius -- past ~125 a diagonal label (NE/SE/
## SW/NW) rotating to due-east on screen starts overlapping the HUD's
## valve-status list column immediately to this cluster's right
## (scenes/main.tscn: CompassDial sits at x=20..285, valve labels
## start at x=290 -- only a few px of headroom).
const BASE_SPHERE_RADIUS: float = 120.0
## 4 rows * BASE_HOLD_ROW_HEIGHT (24) + a small fixed pad, same ratio
## the 3-row layout used (78 for 3 rows).
const BASE_HOLD_AREA_HEIGHT: float = 102.0
const BASE_HEADING_AREA_HEIGHT: float = 58.0
## Only needs to fit the reciprocal heading now -- PITCH/ROLL moved
## into the sphere's own center (was 60, sized for reciprocal + a
## PITCH/ROLL row, before that move).
const BASE_BOTTOM_CLUSTER_HEIGHT: float = 40.0
## Never shrink past this fraction of full size -- below it the text
## would stop being legible regardless of how little room is left.
const MIN_SCALE: float = 0.45

## Heading text is positioned as an offset from the sphere's own top
## edge (computed at draw time) rather than from the top of the
## reserved area -- the rotating rim labels (N/NE/... at radius +
## COMPASS_LABEL_OUTSET) sit just outside that same top edge, so
## anchoring the baseline directly to the top edge keeps a consistent,
## correct gap regardless of how big the sphere ends up being, instead
## of an independent guess that only happens to not collide at one
## particular size. The reciprocal heading below the sphere follows
## the same reasoning, anchored to the sphere's bottom edge. Heading
## and reciprocal use the same offset so both sit equally close to the
## sphere (N and S respectively) -- 30px clears the rotating N/S rim
## label's own ascent/descent plus a small gap regardless of which
## side it's on.
const BASE_HEADING_BASELINE_ABOVE_SPHERE_TOP: float = 30.0
const BASE_RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM: float = 30.0
## PITCH stacked above ROLL, the pair vertically centered on the
## sphere's own center point (see _draw_center_attitude_readouts) --
## stacked rather than side by side so the block stays narrow and
## clear of the degree-label ring even at MIN_SCALE, regardless of
## either live value's text width. The gap is measured between the
## two lines' rendered text heights, not a fixed line pitch, so it
## never collapses or overlaps regardless of font metrics.
const BASE_PITCH_ROLL_CENTER_GAP: float = 6.0

## This Control's own left edge coincides with DEPTH/HDG/ALT/TETHER's
## left edge in the scene (both offset_left = 20), so every text
## readout -- and the sphere's own West edge -- starts flush here for
## one clean left edge running the whole bottom-left cluster top to
## bottom.
const TEXT_LEFT_X: float = 0.0

const CIRCLE_ARC_POINTS: int = 48

var _sphere_center: Vector2
var _sphere_radius: float
var _scale: float = 1.0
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
	var base_total_height: float = BASE_HOLD_AREA_HEIGHT + BASE_HEADING_AREA_HEIGHT + BASE_SPHERE_RADIUS * 2.0 + BASE_BOTTOM_CLUSTER_HEIGHT
	## Capped at 1.0 so a generously tall window doesn't blow the
	## cluster up past its tuned design size -- only shrinking below
	## that design ever kicks in, on short windows.
	_scale = clamp(size.y / base_total_height, MIN_SCALE, 1.0)

	_sphere_radius = BASE_SPHERE_RADIUS * _scale
	var hold_area_height: float = BASE_HOLD_AREA_HEIGHT * _scale
	var heading_area_height: float = BASE_HEADING_AREA_HEIGHT * _scale
	## x = TEXT_LEFT_X + radius puts the sphere's West edge (center.x -
	## radius) exactly at TEXT_LEFT_X, flush with the rest of the
	## cluster's left edge, rather than centered across the Control's
	## full (wider, unused-space-on-the-right) width.
	_sphere_center = Vector2(TEXT_LEFT_X + _sphere_radius, hold_area_height + heading_area_height + _sphere_radius)

	## Rim tick geometry only depends on _sphere_radius, not heading --
	## the rose rotation is applied at draw time as a per-frame angular
	## offset, not baked in here.
	_rim_ticks = []
	for tick_degrees in range(0, 360, RIM_TICK_STEP_DEGREES):
		var is_major: bool = tick_degrees % RIM_TICK_MAJOR_STEP_DEGREES == 0
		_rim_ticks.append({
			"bearing": float(tick_degrees),
			"length": (BASE_RIM_TICK_MAJOR_LENGTH if is_major else BASE_RIM_TICK_MINOR_LENGTH) * _scale,
			## Floored at 1px -- below that a scaled-down minor tick's
			## line width rounds away to nothing and the fine 1-degree
			## detail visually disappears instead of just shrinking.
			"width": max(1.0, (BASE_RIM_TICK_MAJOR_WIDTH if is_major else BASE_RIM_TICK_MINOR_WIDTH) * _scale),
			"color": RIM_TICK_MAJOR_COLOR if is_major else RIM_TICK_MINOR_COLOR,
		})


func _process(_delta: float) -> void:
	queue_redraw()


func _scaled_font_size(base_size: int) -> int:
	return max(1, int(round(base_size * _scale)))


func _draw() -> void:
	_draw_hold_rows()

	draw_circle(_sphere_center, _sphere_radius, FACE_COLOR)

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

	draw_arc(_sphere_center, _sphere_radius, 0, TAU, CIRCLE_ARC_POINTS, RIM_COLOR, BASE_RIM_WIDTH * _scale)

	## Standard clockwise 000-330 degree scale, just inside the rim --
	## same rotating-card convention as the ticks and compass letters,
	## not tied to those letters' 45-degree spacing.
	var degree_label_font_size: int = _scaled_font_size(BASE_DEGREE_LABEL_FONT_SIZE)
	for bearing_degrees in range(0, 360, DEGREE_LABEL_STEP_DEGREES):
		var degree_text: String = "%03d" % bearing_degrees
		_draw_degree_label(bearing_degrees - heading, degree_text, degree_label_font_size)

	var compass_label_font_size: int = _scaled_font_size(BASE_COMPASS_LABEL_FONT_SIZE)
	for i in range(COMPASS_POINTS.size()):
		var bearing: float = i * 45.0
		_draw_rim_label(bearing - heading, COMPASS_POINTS[i], compass_label_font_size)

	var lubber_inner: Vector2 = _sphere_center + Vector2(0, -_sphere_radius)
	var lubber_outer: Vector2 = _sphere_center + Vector2(0, -_sphere_radius - BASE_LUBBER_LINE_LENGTH * _scale)
	draw_line(lubber_inner, lubber_outer, LUBBER_LINE_COLOR, BASE_LUBBER_LINE_WIDTH * _scale)

	_draw_center_attitude_readouts()

	## Heading stacked above the sphere -- positioned as an offset from
	## the sphere's own top edge (not the reserved area's nominal
	## height) so it stays correctly clear of the rotating rim labels,
	## which sit just outside that same top edge. Centered on the
	## sphere's own x-axis (like the reciprocal heading below it) so it
	## sits directly in line with the N mark, rather than left-aligned
	## with the telemetry text -- only the telemetry/hold readouts
	## share that left edge, not the heading numbers tied to the dial.
	## (The sphere's own West edge is what actually sits flush with
	## that shared left edge -- see _recompute_static_geometry.)
	var heading_font_size: int = _scaled_font_size(BASE_HEADING_FONT_SIZE)
	var sphere_top: float = _sphere_center.y - _sphere_radius
	var heading_text: String = "%03.1f°" % heading
	var heading_size: Vector2 = _font.get_string_size(heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, heading_font_size)
	draw_string(
		_font, Vector2(_sphere_center.x - heading_size.x / 2.0, sphere_top - BASE_HEADING_BASELINE_ABOVE_SPHERE_TOP * _scale),
		heading_text, HORIZONTAL_ALIGNMENT_LEFT, -1, heading_font_size, HEADING_COLOR
	)

	## Reciprocal heading below the sphere -- anchored to the sphere's
	## own bottom edge for the same resize-safe reasoning as the
	## heading above it, and centered on the sphere's own x-axis (in
	## line with S) to match.
	var sphere_bottom: float = _sphere_center.y + _sphere_radius
	var reciprocal_font_size: int = _scaled_font_size(BASE_RECIPROCAL_FONT_SIZE)
	var reciprocal_heading: float = fposmod(heading + 180.0, 360.0)
	var reciprocal_text: String = "%03.1f" % reciprocal_heading
	var reciprocal_size: Vector2 = _font.get_string_size(reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, reciprocal_font_size)
	draw_string(
		_font, Vector2(_sphere_center.x - reciprocal_size.x / 2.0, sphere_bottom + BASE_RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM * _scale),
		reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, reciprocal_font_size, RECIPROCAL_COLOR
	)


## PITCH stacked above ROLL, the two-line block vertically centered on
## the dial's own center point and horizontally centered on its
## x-axis -- the open black face inside the degree-label ring (which
## sits INSET from the rim, see _draw_degree_label) is otherwise
## unused space, and keeping both lines centered rather than pinned to
## a corner means neither one can drift into the ring regardless of
## how wide the live value/sign makes either string. Each line's
## baseline is placed using its own rendered text height rather than
## the font size directly, so the pair never overlaps regardless of
## font metrics.
func _draw_center_attitude_readouts() -> void:
	var pitch_font_size: int = _scaled_font_size(BASE_PITCH_FONT_SIZE)
	var pitch_text: String = "PITCH: %+.1f°" % RovState.pitch_degrees
	var pitch_size: Vector2 = _font.get_string_size(pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, pitch_font_size)

	var roll_font_size: int = _scaled_font_size(BASE_ROLL_FONT_SIZE)
	var roll_text: String = "ROLL: %+.1f°" % RovState.roll_degrees
	var roll_size: Vector2 = _font.get_string_size(roll_text, HORIZONTAL_ALIGNMENT_LEFT, -1, roll_font_size)

	var center_gap: float = BASE_PITCH_ROLL_CENTER_GAP * _scale
	var block_height: float = pitch_size.y + center_gap + roll_size.y
	var block_top: float = _sphere_center.y - block_height / 2.0

	var pitch_baseline_y: float = block_top + pitch_size.y
	draw_string(
		_font, Vector2(_sphere_center.x - pitch_size.x / 2.0, pitch_baseline_y),
		pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, pitch_font_size, PITCH_COLOR
	)

	var roll_baseline_y: float = pitch_baseline_y + center_gap + roll_size.y
	draw_string(
		_font, Vector2(_sphere_center.x - roll_size.x / 2.0, roll_baseline_y),
		roll_text, HORIZONTAL_ALIGNMENT_LEFT, -1, roll_font_size, ROLL_COLOR
	)


## The four auto-hold states, stacked in this Control's own top
## margin (above the heading number) and left-aligned at TEXT_LEFT_X
## like the rest of the cluster's text, with a trailing colored dot
## (green enabled, red disabled) after each label -- reads faster at
## a glance than an ON/OFF text suffix, without disrupting the shared
## left edge the way a leading dot would.
func _draw_hold_rows() -> void:
	var font_size: int = _scaled_font_size(BASE_HOLD_FONT_SIZE)
	var dot_radius: float = BASE_HOLD_DOT_RADIUS * _scale
	var dot_text_gap: float = BASE_HOLD_DOT_TEXT_GAP * _scale
	var row_height: float = BASE_HOLD_ROW_HEIGHT * _scale
	var states: Array = [RovState.position_hold_enabled, RovState.auto_depth_enabled, RovState.auto_heading_enabled, RovState.auto_altitude_enabled]
	for i in range(HOLD_ROWS.size()):
		var label: String = HOLD_ROWS[i]
		var row_center_y: float = row_height * (i + 0.5)
		var text_size: Vector2 = _font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
		var text_origin: Vector2 = Vector2(TEXT_LEFT_X, row_center_y + text_size.y / 4.0)
		draw_string(_font, text_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, HOLD_LABEL_COLOR)
		var dot_center: Vector2 = Vector2(TEXT_LEFT_X + text_size.x + dot_text_gap + dot_radius, row_center_y)
		draw_circle(dot_center, dot_radius, HOLD_ON_COLOR if states[i] else HOLD_OFF_COLOR)


## Same clockwise, 0-degrees-up convention as the rim ticks and
## compass-point letters -- angle_degrees is this bearing minus current
## heading, so the number matching the current heading lands at the
## top, under the lubber line. Placed just INSIDE the rim (radius -
## inset), the mirror image of _draw_rim_label's outside placement, so
## the numeric scale and the letter scale sit on opposite sides of the
## rim instead of competing for the same space.
func _draw_degree_label(angle_degrees: float, text: String, font_size: int) -> void:
	var inset: float = BASE_DEGREE_LABEL_INSET * _scale
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = _sphere_center + Vector2(sin(angle_rad), -cos(angle_rad)) * (_sphere_radius - inset)
	var text_size: Vector2 = _font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 4.0)
	draw_string(_font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, DEGREE_LABEL_COLOR)


## Same clockwise, 0-degrees-up convention as the rim ticks --
## angle_degrees is the compass point's bearing minus current heading,
## so whichever point matches the current heading lands at the top,
## under the lubber line. Placed just OUTSIDE the rim (radius + outset)
## rather than inside, so the letters and the numeric degree scale
## (just inside the rim) don't visually compete for the same space.
func _draw_rim_label(angle_degrees: float, text: String, font_size: int) -> void:
	var outset: float = BASE_COMPASS_LABEL_OUTSET * _scale
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = _sphere_center + Vector2(sin(angle_rad), -cos(angle_rad)) * (_sphere_radius + outset)
	var text_size: Vector2 = _font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 4.0)
	draw_string(_font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, COMPASS_LABEL_COLOR)
