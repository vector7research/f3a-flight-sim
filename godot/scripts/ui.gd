## Shared look for every 2D screen
class_name UI
extends RefCounted

const SMALL := 14
const BODY := 17
const LARGE := 20
const TITLE := 26
const NUMBER := 30
const HERO := 84

const TEXT := Color(0.95, 0.96, 0.98)
const MUTED := Color(0.72, 0.76, 0.82)
const DIM := Color(0.52, 0.56, 0.62)
const ACCENT := Color(1.0, 0.73, 0.24)      # amber
const INFO := Color(0.48, 0.76, 1.0)        # blue
const GOOD := Color(0.42, 0.88, 0.56)       # green
const BAD := Color(1.0, 0.40, 0.36)         # red
const PANEL := Color(0.07, 0.08, 0.10, 0.86)
const PANEL_SOLID := Color(0.09, 0.10, 0.12, 0.96)
const RAISED := Color(0.16, 0.17, 0.20, 0.95)
const LINE := Color(1, 1, 1, 0.10)

static var _regular: Font
static var _bold: Font
static var _theme: Theme


static func font() -> Font:
	if _regular == null:
		_regular = _system_font(400)
	return _regular


static func bold() -> Font:
	if _bold == null:
		_bold = _system_font(700)
	return _bold


static func _system_font(weight: int) -> Font:
	var f := SystemFont.new()
	f.font_names = PackedStringArray(["Arial", "Helvetica", "Roboto", "Noto Sans", "DejaVu Sans"])
	f.font_weight = weight
	f.antialiasing = TextServer.FONT_ANTIALIASING_GRAY
	f.hinting = TextServer.HINTING_LIGHT
	f.subpixel_positioning = TextServer.SUBPIXEL_POSITIONING_AUTO
	f.fallbacks = [ThemeDB.fallback_font]
	return f


static func box(bg: Color, radius := 12, margin := 12, border := Color(0, 0, 0, 0), border_w := 0) -> StyleBoxFlat:
	var s := StyleBoxFlat.new()
	s.bg_color = bg
	s.set_corner_radius_all(radius)
	s.set_content_margin_all(margin)
	if border_w > 0:
		s.border_color = border
		s.set_border_width_all(border_w)
	s.anti_aliasing = true
	return s


static func label(text: String, size := BODY, color := TEXT, is_bold := false) -> Label:
	var l := Label.new()
	l.text = text
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", color)
	if is_bold:
		l.add_theme_font_override("font", bold())
	return l


static func chip(text: String, color := MUTED) -> PanelContainer:
	var p := PanelContainer.new()
	var bg := Color(color.r, color.g, color.b, 0.18)
	var sb := box(bg, 8, 0, Color(color.r, color.g, color.b, 0.45), 1)
	sb.content_margin_left = 9
	sb.content_margin_right = 9
	sb.content_margin_top = 3
	sb.content_margin_bottom = 3
	p.add_theme_stylebox_override("panel", sb)
	p.add_child(label(text, SMALL, color.lightened(0.25), true))
	return p


static func keycap(text: String) -> PanelContainer:
	var p := PanelContainer.new()
	var sb := box(Color(1, 1, 1, 0.10), 6, 0, Color(1, 1, 1, 0.28), 1)
	sb.content_margin_left = 8
	sb.content_margin_right = 8
	sb.content_margin_top = 2
	sb.content_margin_bottom = 3
	p.add_theme_stylebox_override("panel", sb)
	var l := label(text, SMALL, TEXT, true)
	l.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	p.add_child(l)
	return p


static func theme() -> Theme:
	if _theme:
		return _theme
	var t := Theme.new()
	t.default_font = font()
	t.default_font_size = BODY

	t.set_color("font_color", "Label", TEXT)

	t.set_stylebox("panel", "PanelContainer", box(PANEL, 14, 14))
	t.set_stylebox("panel", "Panel", box(PANEL, 14, 14))
	t.set_stylebox("panel", "PopupMenu", box(PANEL_SOLID, 10, 8, LINE, 1))
	t.set_stylebox("panel", "TooltipPanel", box(PANEL_SOLID, 8, 8))
	t.set_font_size("font_size", "PopupMenu", BODY)
	t.set_color("font_color", "PopupMenu", TEXT)
	t.set_color("font_hover_color", "PopupMenu", Color(0.1, 0.1, 0.1))
	t.set_stylebox("hover", "PopupMenu", box(ACCENT, 6, 6))

	for cls in ["Button", "OptionButton"]:
		t.set_stylebox("normal", cls, box(RAISED, 10, 10, LINE, 1))
		t.set_stylebox("hover", cls, box(Color(0.22, 0.23, 0.27, 0.98), 10, 10, Color(ACCENT, 0.6), 1))
		t.set_stylebox("pressed", cls, box(Color(ACCENT, 0.92), 10, 10))
		t.set_stylebox("focus", cls, box(Color(0, 0, 0, 0), 10, 10, ACCENT, 2))
		t.set_stylebox("disabled", cls, box(Color(0.12, 0.12, 0.14, 0.8), 10, 10))
		t.set_color("font_color", cls, TEXT)
		t.set_color("font_hover_color", cls, Color.WHITE)
		t.set_color("font_pressed_color", cls, Color(0.08, 0.08, 0.1))
		t.set_color("font_focus_color", cls, Color.WHITE)
		t.set_color("font_disabled_color", cls, DIM)
		t.set_font_size("font_size", cls, BODY)

	t.set_color("font_color", "CheckButton", TEXT)
	t.set_color("font_hover_color", "CheckButton", Color.WHITE)
	t.set_color("font_pressed_color", "CheckButton", TEXT)
	t.set_color("font_hover_pressed_color", "CheckButton", Color.WHITE)
	t.set_color("font_focus_color", "CheckButton", TEXT)
	t.set_stylebox("normal", "CheckButton", StyleBoxEmpty.new())
	t.set_stylebox("hover", "CheckButton", StyleBoxEmpty.new())
	t.set_stylebox("pressed", "CheckButton", StyleBoxEmpty.new())
	t.set_stylebox("hover_pressed", "CheckButton", StyleBoxEmpty.new())
	t.set_stylebox("focus", "CheckButton", StyleBoxEmpty.new())

	var track := box(Color(1, 1, 1, 0.16), 3, 0)
	track.content_margin_top = 3
	track.content_margin_bottom = 3
	t.set_stylebox("slider", "HSlider", track)
	var fill := box(Color(ACCENT, 0.85), 3, 0)
	fill.content_margin_top = 3
	fill.content_margin_bottom = 3
	t.set_stylebox("grabber_area", "HSlider", fill)
	t.set_stylebox("grabber_area_highlight", "HSlider", fill)
	t.set_icon("grabber", "HSlider", _dot(18, Color.WHITE))
	t.set_icon("grabber_highlight", "HSlider", _dot(20, ACCENT.lightened(0.3)))
	t.set_icon("grabber_disabled", "HSlider", _dot(18, DIM))

	t.set_stylebox("panel", "TabContainer", box(Color(0, 0, 0, 0), 0, 6))
	var tab_sel := box(Color(1, 1, 1, 0.08), 8, 8, ACCENT, 0)
	tab_sel.border_width_bottom = 3
	tab_sel.border_color = ACCENT
	t.set_stylebox("tab_selected", "TabContainer", tab_sel)
	t.set_stylebox("tab_unselected", "TabContainer", box(Color(0, 0, 0, 0), 8, 8))
	t.set_stylebox("tab_hovered", "TabContainer", box(Color(1, 1, 1, 0.06), 8, 8))
	t.set_stylebox("tabbar_background", "TabContainer", StyleBoxEmpty.new())
	t.set_color("font_selected_color", "TabContainer", Color.WHITE)
	t.set_color("font_unselected_color", "TabContainer", MUTED)
	t.set_color("font_hovered_color", "TabContainer", TEXT)
	t.set_font_size("font_size", "TabContainer", BODY)

	var sep := StyleBoxLine.new()
	sep.color = LINE
	sep.thickness = 1
	t.set_stylebox("separator", "HSeparator", sep)
	t.set_constant("separation", "HSeparator", 14)

	_theme = t
	return t


static func _dot(px: int, color: Color) -> ImageTexture:
	var img := Image.create(px, px, false, Image.FORMAT_RGBA8)
	var c := (px - 1) * 0.5
	for y in px:
		for x in px:
			var d := Vector2(x - c, y - c).length()
			var a := clampf(c - d + 0.5, 0.0, 1.0)
			img.set_pixel(x, y, Color(color, a))
	return ImageTexture.create_from_image(img)
