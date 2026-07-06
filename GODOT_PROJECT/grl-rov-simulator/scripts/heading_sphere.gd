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
## Pitch/roll and the three auto-hold indicators are drawn here too
## rather than as separate Labels elsewhere, since the whole point is
## one connected instrument cluster, top to bottom: hold status dots,
## heading number, sphere, reciprocal heading, then PITCH and ROLL side
## by side -- all sharing this Control's own layout math instead of
## being independently positioned and drifting out of alignment
## whenever it's resized. The sphere's own West edge sits flush with
## the same left edge as the hold/telemetry text (TEXT_LEFT_X) so the
## whole cluster -- circle included -- reads as one flush-left column.
##
## Every size in the cluster (sphere radius, font sizes, gaps, tick
## lengths) is expressed as a BASE_* constant tuned at _scale == 1.0,
## then multiplied by _scale at draw/layout time. _scale itself is
## how much of the full design's total height actually fits in this
## Control's current size -- so on a short window the whole cluster
## shrinks together proportionally instead of clipping or overlapping
## while a small window keeps forcing full-size text into less room.
##
## The rim ticks and gridlines only depend on _sphere_radius, not
## heading, so they're computed once in _ready() (and again only via
## the resized signal) rather than rebuilt every _draw() call -- only
## the compass labels, lubber line, hold dots, and live text values
## actually depend on RovState and need recomputing as it changes.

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

const GRIDLINE_COLOR: Color = Color(1, 1, 1, 0.45)
const BASE_GRIDLINE_WIDTH: float = 1.0
const GRIDLINE_STEP_DEGREES: int = 10
const GRIDLINE_MAX_DEGREES: int = 50
const BASE_GRIDLINE_LABEL_FONT_SIZE: int = 11
const GRIDLINE_LABEL_COLOR: Color = Color(1, 1, 1, 0.8)
## Further in from the line's rim-side end than before, so the number
## sits comfortably clear of the outer rim ticks and N/NE/... labels.
const BASE_GRIDLINE_LABEL_INSET: float = 22.0
## Clear space kept between a gridline and its number -- applied on
## the side of the line facing the sphere's center (see inward_sign in
## _draw_gridline_row), so the line never runs through the digits.
const BASE_GRIDLINE_LABEL_GAP: float = 3.0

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

## The three auto-hold indicators, stacked above the heading number --
## grouped into this same cluster (rather than floating elsewhere on
## the HUD) since they're all ROV-state readouts belonging with the
## heading/pitch/roll instrument, and need the same scaling.
const HOLD_ROWS: Array = ["POSITION HOLD", "DEPTH HOLD", "HEADING HOLD"]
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
const BASE_SPHERE_RADIUS: float = 100.0
const BASE_HOLD_AREA_HEIGHT: float = 78.0
const BASE_HEADING_AREA_HEIGHT: float = 58.0
## Only needs to fit reciprocal + one PITCH/ROLL row now that they're
## side by side instead of stacked (was 76 when ROLL had its own row).
const BASE_BOTTOM_CLUSTER_HEIGHT: float = 60.0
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
## particular size. Reciprocal/PITCH/ROLL below the sphere follow the
## same reasoning, anchored to the sphere's bottom edge. Heading and
## reciprocal use the same offset so both sit equally close to the
## sphere (N and S respectively) -- 30px clears the rotating N/S rim
## label's own ascent/descent plus a small gap regardless of which
## side it's on.
const BASE_HEADING_BASELINE_ABOVE_SPHERE_TOP: float = 30.0
const BASE_RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM: float = 30.0
## PITCH and ROLL sit side by side on one row rather than stacked, to
## save vertical space -- ROLL's x is derived from PITCH's own text
## width at draw time (see _draw()) rather than a fixed offset, so it
## never overlaps PITCH regardless of the live pitch value's width.
const BASE_PITCH_ROLL_BASELINE_BELOW_SPHERE_BOTTOM: float = 48.0
const BASE_PITCH_ROLL_GAP: float = 16.0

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

	draw_arc(_sphere_center, _sphere_radius, 0, TAU, CIRCLE_ARC_POINTS, RIM_COLOR, BASE_RIM_WIDTH * _scale)

	var compass_label_font_size: int = _scaled_font_size(BASE_COMPASS_LABEL_FONT_SIZE)
	for i in range(COMPASS_POINTS.size()):
		var bearing: float = i * 45.0
		_draw_rim_label(bearing - heading, COMPASS_POINTS[i], compass_label_font_size)

	var lubber_inner: Vector2 = _sphere_center + Vector2(0, -_sphere_radius)
	var lubber_outer: Vector2 = _sphere_center + Vector2(0, -_sphere_radius - BASE_LUBBER_LINE_LENGTH * _scale)
	draw_line(lubber_inner, lubber_outer, LUBBER_LINE_COLOR, BASE_LUBBER_LINE_WIDTH * _scale)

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

	## Reciprocal heading, then PITCH and ROLL side by side beneath it,
	## below the sphere -- one connected readout rather than PITCH and
	## ROLL floating elsewhere, each anchored to the sphere's own
	## bottom edge for the same resize-safe reasoning as the heading.
	## Centered on the sphere's own x-axis, matching the heading number
	## above (in line with N) so this one lines up with S.
	var sphere_bottom: float = _sphere_center.y + _sphere_radius
	var reciprocal_font_size: int = _scaled_font_size(BASE_RECIPROCAL_FONT_SIZE)
	var reciprocal_heading: float = fposmod(heading + 180.0, 360.0)
	var reciprocal_text: String = "%03.1f" % reciprocal_heading
	var reciprocal_size: Vector2 = _font.get_string_size(reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, reciprocal_font_size)
	draw_string(
		_font, Vector2(_sphere_center.x - reciprocal_size.x / 2.0, sphere_bottom + BASE_RECIPROCAL_BASELINE_BELOW_SPHERE_BOTTOM * _scale),
		reciprocal_text, HORIZONTAL_ALIGNMENT_LEFT, -1, reciprocal_font_size, RECIPROCAL_COLOR
	)

	## PITCH and ROLL side by side on one row -- ROLL's x follows
	## PITCH's actual rendered text width so the two never overlap
	## regardless of live value/sign width, rather than a fixed offset
	## tuned for one particular string length.
	var pitch_roll_y: float = sphere_bottom + BASE_PITCH_ROLL_BASELINE_BELOW_SPHERE_BOTTOM * _scale
	var pitch_font_size: int = _scaled_font_size(BASE_PITCH_FONT_SIZE)
	var pitch_text: String = "PITCH: %+.1f°" % RovState.pitch_degrees
	var pitch_size: Vector2 = _font.get_string_size(pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, pitch_font_size)
	draw_string(
		_font, Vector2(TEXT_LEFT_X, pitch_roll_y),
		pitch_text, HORIZONTAL_ALIGNMENT_LEFT, -1, pitch_font_size, PITCH_COLOR
	)

	var roll_font_size: int = _scaled_font_size(BASE_ROLL_FONT_SIZE)
	var roll_text: String = "ROLL: %+.1f°" % RovState.roll_degrees
	var roll_x: float = TEXT_LEFT_X + pitch_size.x + BASE_PITCH_ROLL_GAP * _scale
	draw_string(
		_font, Vector2(roll_x, pitch_roll_y),
		roll_text, HORIZONTAL_ALIGNMENT_LEFT, -1, roll_font_size, ROLL_COLOR
	)


## The three auto-hold states, stacked in this Control's own top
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
	var states: Array = [RovState.position_hold_enabled, RovState.auto_depth_enabled, RovState.auto_heading_enabled]
	for i in range(HOLD_ROWS.size()):
		var label: String = HOLD_ROWS[i]
		var row_center_y: float = row_height * (i + 0.5)
		var text_size: Vector2 = _font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
		var text_origin: Vector2 = Vector2(TEXT_LEFT_X, row_center_y + text_size.y / 4.0)
		draw_string(_font, text_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, HOLD_LABEL_COLOR)
		var dot_center: Vector2 = Vector2(TEXT_LEFT_X + text_size.x + dot_text_gap + dot_radius, row_center_y)
		draw_circle(dot_center, dot_radius, HOLD_ON_COLOR if states[i] else HOLD_OFF_COLOR)


## A latitude line's chord shortens toward the rim exactly like it
## would on an actual sphere viewed face-on (half_width = radius *
## cos(offset)) rather than being evenly spaced -- a label sits inset
## from EACH end of the chord (mirrored left and right) so the numbers
## wrap symmetrically all the way around the face instead of only
## down one side. Each label's baseline is offset using the font's
## actual ascent/descent (not a fraction-of-height guess) so the
## gridline never runs through the digits -- inward_sign picks which
## side of the line (+1 below, -1 above) keeps the label facing the
## sphere's center.
func _draw_gridline_row(y: float, half_width: float, label: String, inward_sign: float) -> void:
	draw_line(
		Vector2(_sphere_center.x - half_width, y), Vector2(_sphere_center.x + half_width, y),
		GRIDLINE_COLOR, max(1.0, BASE_GRIDLINE_WIDTH * _scale)
	)
	var font_size: int = _scaled_font_size(BASE_GRIDLINE_LABEL_FONT_SIZE)
	var gap: float = BASE_GRIDLINE_LABEL_GAP * _scale
	var inset: float = BASE_GRIDLINE_LABEL_INSET * _scale
	var ascent: float = _font.get_ascent(font_size)
	var descent: float = _font.get_descent(font_size)
	var clearance: float = ascent if inward_sign > 0 else descent
	var baseline_y: float = y + inward_sign * (gap + clearance)
	## The innermost ring's two mirrored rows sit close enough to the
	## center that pushing both inward would run them into each other
	## -- clamp so each stays entirely on its own half of the sphere.
	if inward_sign > 0:
		baseline_y = min(baseline_y, _sphere_center.y - descent - gap)
	else:
		baseline_y = max(baseline_y, _sphere_center.y + ascent + gap)
	var label_width: float = _font.get_string_size(label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size).x
	var right_origin: Vector2 = Vector2(_sphere_center.x + half_width - inset, baseline_y)
	draw_string(_font, right_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, GRIDLINE_LABEL_COLOR)
	## Mirror of right_origin: same inset gap from the chord's left end,
	## but measured from the label's right edge (hence -label_width)
	## since draw_string still lays the text out left-to-right from
	## whatever origin it's given.
	var left_origin: Vector2 = Vector2(_sphere_center.x - half_width + inset - label_width, baseline_y)
	draw_string(_font, left_origin, label, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, GRIDLINE_LABEL_COLOR)


## Same clockwise, 0-degrees-up convention as the rim ticks --
## angle_degrees is the compass point's bearing minus current heading,
## so whichever point matches the current heading lands at the top,
## under the lubber line. Placed just OUTSIDE the rim (radius + outset)
## rather than inside, so the coarse compass points and the fine
## gridline/tick detail don't visually compete for the same space.
func _draw_rim_label(angle_degrees: float, text: String, font_size: int) -> void:
	var outset: float = BASE_COMPASS_LABEL_OUTSET * _scale
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = _sphere_center + Vector2(sin(angle_rad), -cos(angle_rad)) * (_sphere_radius + outset)
	var text_size: Vector2 = _font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 4.0)
	draw_string(_font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, COMPASS_LABEL_COLOR)
