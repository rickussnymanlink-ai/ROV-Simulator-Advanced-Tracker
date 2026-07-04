extends Control
## Small procedurally-drawn compass: a static rim circle with fixed
## cardinal heading marks, plus a needle that rotates to match
## RovState.heading_degrees. No external art -- drawn directly via
## _draw(), consistent with this project's simple placeholder-geometry
## style everywhere else.
##
## Needle tip is computed directly from heading via sin/cos rather than
## a Control transform's rotation, so the on-screen direction is
## unambiguous: 0 degrees points straight up, and it sweeps clockwise
## as heading increases, matching how a real compass reads (0=N up,
## 90=E right, 180=S down, 270=W left).
##
## The four cardinal marks (000/090/180/270) are fixed reference points
## on the rim -- a "north-up" card, not a rotating one -- since the
## needle already carries the rotating information. The reciprocal
## heading (heading + 180, wrapped) is drawn further out past the 180
## mark and updates live, matching the real gyro-repeater convention of
## always showing what's directly astern alongside the current heading.

const RIM_COLOR: Color = Color(1, 1, 1, 0.6)
const NEEDLE_COLOR: Color = Color(1.0, 0.5, 0.3)
const CARDINAL_COLOR: Color = Color(1, 1, 1, 0.85)
const CENTER_DOT_RADIUS: float = 6.0
const RIM_WIDTH: float = 3.0
const NEEDLE_WIDTH: float = 4.5
const CARDINAL_FONT_SIZE: int = 14
const CARDINAL_LABEL_MARGIN: float = 10.0
const RECIPROCAL_LABEL_MARGIN: float = 24.0


func _process(_delta: float) -> void:
	queue_redraw()


func _draw() -> void:
	var center: Vector2 = size / 2.0
	var radius: float = min(size.x, size.y) / 2.0 - 2.0
	var font: Font = ThemeDB.fallback_font

	draw_arc(center, radius, 0, TAU, 32, RIM_COLOR, RIM_WIDTH)

	_draw_dial_label(font, center, radius + CARDINAL_LABEL_MARGIN, 0.0, "000", CARDINAL_COLOR)
	_draw_dial_label(font, center, radius + CARDINAL_LABEL_MARGIN, 90.0, "090", CARDINAL_COLOR)
	_draw_dial_label(font, center, radius + CARDINAL_LABEL_MARGIN, 180.0, "180", CARDINAL_COLOR)
	_draw_dial_label(font, center, radius + CARDINAL_LABEL_MARGIN, 270.0, "270", CARDINAL_COLOR)

	var reciprocal_heading: int = int(round(fposmod(RovState.heading_degrees + 180.0, 360.0))) % 360
	_draw_dial_label(font, center, radius + RECIPROCAL_LABEL_MARGIN, 180.0, "%03d" % reciprocal_heading, NEEDLE_COLOR)

	var heading_rad: float = deg_to_rad(RovState.heading_degrees)
	var tip: Vector2 = center + Vector2(sin(heading_rad), -cos(heading_rad)) * radius
	draw_line(center, tip, NEEDLE_COLOR, NEEDLE_WIDTH)
	draw_circle(center, CENTER_DOT_RADIUS, NEEDLE_COLOR)


## Draws text centered on the point at the given angle (same clockwise,
## 0=up convention as the needle) and distance from center.
func _draw_dial_label(font: Font, center: Vector2, distance: float, angle_degrees: float, text: String, color: Color) -> void:
	var angle_rad: float = deg_to_rad(angle_degrees)
	var point: Vector2 = center + Vector2(sin(angle_rad), -cos(angle_rad)) * distance
	var text_size: Vector2 = font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, CARDINAL_FONT_SIZE)
	var origin: Vector2 = Vector2(point.x - text_size.x / 2.0, point.y + text_size.y / 2.0)
	draw_string(font, origin, text, HORIZONTAL_ALIGNMENT_LEFT, -1, CARDINAL_FONT_SIZE, color)
