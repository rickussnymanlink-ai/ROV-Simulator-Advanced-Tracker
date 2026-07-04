extends Control
## Small procedurally-drawn compass: a static rim circle plus a needle
## that rotates to match RovState.heading_degrees. No external art --
## drawn directly via _draw(), consistent with this project's simple
## placeholder-geometry style everywhere else.
##
## Needle tip is computed directly from heading via sin/cos rather than
## a Control transform's rotation, so the on-screen direction is
## unambiguous: 0 degrees points straight up, and it sweeps clockwise
## as heading increases, matching how a real compass reads (0=N up,
## 90=E right, 180=S down, 270=W left).

const RIM_COLOR: Color = Color(1, 1, 1, 0.6)
const NEEDLE_COLOR: Color = Color(1.0, 0.5, 0.3)
const CENTER_DOT_RADIUS: float = 6.0
const RIM_WIDTH: float = 3.0
const NEEDLE_WIDTH: float = 4.5


func _process(_delta: float) -> void:
	queue_redraw()


func _draw() -> void:
	var center: Vector2 = size / 2.0
	var radius: float = min(size.x, size.y) / 2.0 - 2.0

	draw_arc(center, radius, 0, TAU, 32, RIM_COLOR, RIM_WIDTH)

	var heading_rad: float = deg_to_rad(RovState.heading_degrees)
	var tip: Vector2 = center + Vector2(sin(heading_rad), -cos(heading_rad)) * radius
	draw_line(center, tip, NEEDLE_COLOR, NEEDLE_WIDTH)
	draw_circle(center, CENTER_DOT_RADIUS, NEEDLE_COLOR)
