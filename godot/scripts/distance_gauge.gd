## Large distance gauge across the top of the screen
class_name DistanceGauge
extends Control

const W := 620.0
const H := 92.0
const LO := 100.0
const HI := 200.0

var depth := 150.0         # m in front of the pilot (box x)
var line := 150.0          # flight line distance
var range_m := 150.0       # slant range, shown small

var _font: Font


func _ready() -> void:
	_font = UI.bold()
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	anchor_left = 0.5
	anchor_right = 0.5
	offset_left = -W * 0.5
	offset_right = W * 0.5
	offset_top = 40
	offset_bottom = 40 + H


func _process(_d: float) -> void:
	queue_redraw()


func _draw() -> void:
	var bg := StyleBoxFlat.new()
	bg.bg_color = UI.PANEL
	bg.set_corner_radius_all(12)
	draw_style_box(bg, Rect2(Vector2.ZERO, Vector2(W, H)))

	var off := depth - line
	var col := Color(0.4, 0.9, 0.55)
	if absf(off) > 20.0:
		col = Color(1.0, 0.35, 0.3)
	elif absf(off) > 8.0:
		col = Color(1.0, 0.75, 0.25)

	var big := "%d m" % roundi(depth)
	draw_string(_font, Vector2(18, 52), big, HORIZONTAL_ALIGNMENT_LEFT, -1, 40, col)
	var sub := "%+d from the line   range %d m" % [roundi(off), roundi(range_m)]
	draw_string(_font, Vector2(20, 78), sub, HORIZONTAL_ALIGNMENT_LEFT, -1, 14, UI.MUTED)

	var x0 := 255.0
	var x1 := W - 22.0
	var y := 46.0
	var to_x := func(m: float) -> float: return lerpf(x0, x1, clampf((m - LO) / (HI - LO), 0.0, 1.0))
	draw_rect(Rect2(Vector2(to_x.call(line - 20.0), y - 6), Vector2(to_x.call(line + 20.0) - to_x.call(line - 20.0), 12)),
		Color(1.0, 0.75, 0.25, 0.18))
	draw_rect(Rect2(Vector2(to_x.call(line - 8.0), y - 6), Vector2(to_x.call(line + 8.0) - to_x.call(line - 8.0), 12)),
		Color(0.4, 0.9, 0.55, 0.25))
	draw_line(Vector2(x0, y), Vector2(x1, y), Color(1, 1, 1, 0.35), 2.0)
	var m := LO
	while m <= HI + 0.1:
		var tx: float = to_x.call(m)
		var major := int(m) % 50 == 0
		draw_line(Vector2(tx, y - (10 if major else 5)), Vector2(tx, y + (10 if major else 5)),
			Color(1, 1, 1, 0.7 if major else 0.35), 2.0 if major else 1.0)
		if major:
			var t := "%d" % int(m) + (" line" if absf(m - line) < 0.5 else "")
			var w := _font.get_string_size(t, HORIZONTAL_ALIGNMENT_LEFT, -1, 14).x
			draw_string(_font, Vector2(tx - w * 0.5, y + 28), t, HORIZONTAL_ALIGNMENT_LEFT, -1, 14, UI.TEXT)
		m += 10.0
	var lx: float = to_x.call(line)
	draw_line(Vector2(lx, y - 16), Vector2(lx, y + 16), Color(1, 1, 1, 0.9), 2.0)
	var nx: float = to_x.call(depth)
	var pts := PackedVector2Array([Vector2(nx, y - 2), Vector2(nx - 9, y - 18), Vector2(nx + 9, y - 18)])
	draw_colored_polygon(pts, col)
	draw_line(Vector2(nx, y - 4), Vector2(nx, y + 12), col, 3.0)
