## Transmitter diagram (bottom right)
class_name RadioDisplay
extends Control

const W := 320.0
const H := 210.0
const GIMBAL := 86.0

var aileron := 0.0
var elevator := 0.0
var rudder := 0.0
var throttle := 0.0
var trims := Vector3.ZERO
var condition := "Normal"
var by_sticks := false             # the sticks switched it on
var marks: Array = []
var idle_up := false
var pilot := "You"                 # "You", "Autopilot", "Your radio"
var note := ""                     # e.g. the figure being flown

var _font: Font


func _ready() -> void:
	_font = UI.bold()
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	anchor_left = 1.0
	anchor_top = 1.0
	anchor_right = 1.0
	anchor_bottom = 1.0
	offset_left = -W - 16
	offset_top = -H - 16
	offset_right = -16
	offset_bottom = -16


func _process(_d: float) -> void:
	queue_redraw()


func _draw() -> void:
	var body := Rect2(Vector2.ZERO, Vector2(W, H))
	draw_style_box(_box(Color(0.10, 0.11, 0.13, 0.82), Color(0.45, 0.48, 0.52, 0.9), 18), body)
	draw_rect(Rect2(W * 0.5 - 3, -14, 6, 16), Color(0.25, 0.26, 0.28, 0.9))
	var who_col := Color(1.0, 0.75, 0.25) if pilot == "Autopilot" else Color(0.7, 0.85, 1.0)
	_text(Vector2(14, 22), pilot, 16, who_col)
	var sw := "%s%s%s" % [condition, " · sticks" if by_sticks else "", "  IDLE UP" if idle_up else ""]
	_text(Vector2(W - 14 - _font.get_string_size(sw, HORIZONTAL_ALIGNMENT_LEFT, -1, 14).x, 22), sw, 14,
		UI.ACCENT if by_sticks else Color(0.85, 0.9, 0.95))

	var g_l := Vector2(28, 40)
	var g_r := Vector2(W - 28 - GIMBAL, 40)
	_gimbal(g_l, Vector2(rudder, 1.0 - 2.0 * throttle), Color(0.35, 0.85, 0.55), "THR / RUD")
	_gimbal(g_r, Vector2(aileron, elevator), Color(0.35, 0.7, 1.0), "ELE / AIL")
	for m in marks:
		var at := float(m[1])
		match String(m[0]):
			"aileron": _mark(g_r, Vector2(at, 0), bool(m[2]))
			"elevator": _mark(g_r, Vector2(0, at), bool(m[2]))
			"rudder": _mark(g_l, Vector2(at, 0), bool(m[2]))
			"throttle": _mark(g_l, Vector2(0, 1.0 - 2.0 * at), bool(m[2]))
	_trim_h(Vector2(g_l.x, g_l.y + GIMBAL + 6), trims.z)
	_trim_h(Vector2(g_r.x, g_r.y + GIMBAL + 6), trims.x)
	_trim_v(Vector2(g_r.x - 10, g_r.y), trims.y)
	var mid := Vector2(W * 0.5, g_l.y + 16)
	_text_c(mid, "%d%%" % roundi(throttle * 100.0), 17, Color(0.35, 0.85, 0.55))
	_text_c(mid + Vector2(0, 17), "throttle", 14, UI.MUTED)
	if note != "":
		_text_c(Vector2(W * 0.5, H - 9), note, 14, UI.TEXT)


func _gimbal(at: Vector2, stick: Vector2, col: Color, label: String) -> void:
	var r := Rect2(at, Vector2(GIMBAL, GIMBAL))
	draw_style_box(_box(Color(0.05, 0.05, 0.06, 0.9), Color(0.3, 0.32, 0.35), 10), r)
	var c := r.get_center()
	draw_line(Vector2(r.position.x + 6, c.y), Vector2(r.end.x - 6, c.y), Color(1, 1, 1, 0.12), 1.0)
	draw_line(Vector2(c.x, r.position.y + 6), Vector2(c.x, r.end.y - 6), Color(1, 1, 1, 0.12), 1.0)
	var half := GIMBAL * 0.5 - 9.0
	var p := c + Vector2(clampf(stick.x, -1, 1), clampf(stick.y, -1, 1)) * half
	draw_line(c, p, Color(col, 0.6), 3.0)
	draw_circle(p, 7.5, col)
	draw_circle(p, 3.0, Color(1, 1, 1, 0.85))
	_text_c(Vector2(c.x, r.end.y + 28), label, 14, UI.MUTED)


func _mark(at: Vector2, point: Vector2, on: bool) -> void:
	var c := at + Vector2.ONE * GIMBAL * 0.5
	var p := c + point * (GIMBAL * 0.5 - 9.0)
	var col := UI.ACCENT if on else Color(UI.ACCENT, 0.45)
	var w := 3.0 if on else 2.0
	for side in [-1.0, 1.0]:
		var edge: float = side * GIMBAL * 0.5
		if point.x != 0.0:
			draw_line(Vector2(p.x, c.y + edge), Vector2(p.x, c.y + edge - side * 8.0), col, w)
		else:
			draw_line(Vector2(c.x + edge, p.y), Vector2(c.x + edge - side * 8.0, p.y), col, w)


func _trim_h(at: Vector2, v: float) -> void:
	draw_rect(Rect2(at, Vector2(GIMBAL, 3)), Color(1, 1, 1, 0.15))
	draw_rect(Rect2(at + Vector2(GIMBAL * 0.5 + v / 0.25 * GIMBAL * 0.5 - 2, -2), Vector2(4, 7)), Color(1, 0.8, 0.3))


func _trim_v(at: Vector2, v: float) -> void:
	draw_rect(Rect2(at, Vector2(3, GIMBAL)), Color(1, 1, 1, 0.15))
	draw_rect(Rect2(at + Vector2(-2, GIMBAL * 0.5 + v / 0.25 * GIMBAL * 0.5 - 2), Vector2(7, 4)), Color(1, 0.8, 0.3))


func _box(bg: Color, border: Color, radius: int) -> StyleBoxFlat:
	var s := StyleBoxFlat.new()
	s.bg_color = bg
	s.border_color = border
	s.set_border_width_all(1)
	s.set_corner_radius_all(radius)
	return s


func _text(at: Vector2, t: String, size: int, col: Color) -> void:
	draw_string(_font, at, t, HORIZONTAL_ALIGNMENT_LEFT, -1, size, col)


func _text_c(at: Vector2, t: String, size: int, col: Color) -> void:
	var w := _font.get_string_size(t, HORIZONTAL_ALIGNMENT_LEFT, -1, size).x
	draw_string(_font, at - Vector2(w * 0.5, 0), t, HORIZONTAL_ALIGNMENT_LEFT, -1, size, col)
