## Status display, keys overlay and messages
class_name Hud
extends Node3D

const KEYS := [
	["Flying", [
		["Enter", "Reset on the runway"], ["T", "Reset in the air"],
		["1  2  3", "Normal / Spin / Landing"], ["I", "Idle up"],
		["Shift + arrows, A, D", "Trim (Shift + X clears)"], ["F3", "Expo"],
		["4", "Stick conditions on / off"], ["K", "Radio diagram"],
		["P", "Autopilot flies P-27"], ["C", "Calibrate transmitter"],
		["O", "Perfect-flight overlay"], ["[  ]", "Overlay: previous / next figure"],
	]],
	["Setup and view", [
		["Tab", "Setup panel"], ["Esc", "Menu"],
		["V", "Airplane size"], ["G", "Distance gauge"],
		["B", "Air box"],
		["Z,  + / −, wheel", "Auto-zoom, zoom"], ["F", "Foveal lens"],
		["F2", "Wind speed"], ["F5", "Record telemetry"],
		["R,  L", "VR: re-centre, head lock"], ["H", "This list"],
	]],
	["Keyboard flying (no transmitter)", [
		["Arrows", "Aileron and elevator"], ["A  D", "Rudder"],
		["W  S", "Throttle"], ["Arrows + A D", "Full sticks (snap, spin)"],
	]],
]

var show_help := false:
	set(v):
		show_help = v
		if _help:
			_help.visible = v
var hidden := false:       # everything off (menu open, screenshots)
	set(v):
		hidden = v
		if _root:
			_root.visible = not v

var _canvas: CanvasLayer
var _root: Control
var _card: PanelContainer
var _box_chip: PanelContainer
var _stall_chip: PanelContainer
var _stats := {}
var _chips: HFlowContainer
var _chip_key := ""
var _figure_card: PanelContainer
var _figure_title: Label
var _figure_line: Label
var _figure_name: Label
var _figure_hint: Label
var _toast: PanelContainer
var _toast_label: Label
var _toast_time := 0.0
var _prompt: PanelContainer
var _prompt_title: Label
var _prompt_body: Label
var _help: PanelContainer
var _board: Label3D


func setup(vr: bool) -> void:
	if vr:
		_board = Label3D.new()
		_board.font_size = 48
		_board.pixel_size = 0.0012
		_board.modulate = Color(1, 1, 1)
		_board.outline_size = 8
		_board.position = Vector3(0, 0.9, -2.5)
		_board.rotation_degrees = Vector3(-35, 0, 0)
		_board.horizontal_alignment = HORIZONTAL_ALIGNMENT_LEFT
		_board.no_depth_test = true
		add_child(_board)
		return
	_canvas = CanvasLayer.new()
	_canvas.layer = 1
	add_child(_canvas)
	_root = Control.new()
	_root.set_anchors_preset(Control.PRESET_FULL_RECT)
	_root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.theme = UI.theme()
	_canvas.add_child(_root)
	_build_card()
	_build_figure_card()
	_build_toast()
	_build_prompt()
	_build_help()
	_build_hint()


func _build_card() -> void:
	_card = PanelContainer.new()
	_card.position = Vector2(14, 14)
	_card.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.add_child(_card)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 8)
	_card.add_child(v)
	var top := HBoxContainer.new()
	top.add_theme_constant_override("separation", 6)
	v.add_child(top)
	_box_chip = UI.chip("IN BOX", UI.GOOD)
	top.add_child(_box_chip)
	_stall_chip = UI.chip("STALL", UI.BAD)
	_stall_chip.visible = false
	top.add_child(_stall_chip)
	var stats := HBoxContainer.new()
	stats.add_theme_constant_override("separation", 22)
	v.add_child(stats)
	for k in [["speed", "AIRSPEED", "m/s"], ["alt", "ALTITUDE", "m"], ["range", "DISTANCE", "m"]]:
		var col := VBoxContainer.new()
		col.add_theme_constant_override("separation", -2)
		var row := HBoxContainer.new()
		row.add_theme_constant_override("separation", 4)
		var num := UI.label("0", UI.NUMBER, UI.TEXT, true)
		num.custom_minimum_size.x = 64
		num.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
		row.add_child(num)
		var unit := UI.label(k[2], UI.SMALL, UI.MUTED)
		unit.size_flags_vertical = Control.SIZE_SHRINK_END
		row.add_child(unit)
		col.add_child(row)
		col.add_child(UI.label(k[1], UI.SMALL, UI.DIM, true))
		stats.add_child(col)
		_stats[k[0]] = num
	_chips = HFlowContainer.new()
	_chips.custom_minimum_size.x = 330
	_chips.add_theme_constant_override("h_separation", 6)
	_chips.add_theme_constant_override("v_separation", 6)
	v.add_child(_chips)


func _build_figure_card() -> void:
	_figure_card = PanelContainer.new()
	_figure_card.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_figure_card.visible = false
	_root.add_child(_figure_card)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 2)
	_figure_card.add_child(v)
	_figure_title = UI.label("", UI.SMALL, UI.ACCENT, true)
	_figure_line = UI.label("", UI.BODY, UI.TEXT, true)
	_figure_name = UI.label("", UI.SMALL, UI.MUTED)
	_figure_name.custom_minimum_size.x = 236
	_figure_name.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_figure_hint = UI.label("", UI.SMALL, UI.DIM)
	for l in [_figure_title, _figure_line, _figure_name, _figure_hint]:
		v.add_child(l)


func _build_toast() -> void:
	_toast = PanelContainer.new()
	_toast.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_toast.add_theme_stylebox_override("panel", UI.box(UI.PANEL_SOLID, 14, 16, UI.LINE, 1))
	_toast.visible = false
	_root.add_child(_toast)
	_toast_label = UI.label("", UI.LARGE, UI.TEXT, true)
	_toast_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_toast.add_child(_toast_label)


func _build_prompt() -> void:
	_prompt = PanelContainer.new()
	_prompt.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_prompt.add_theme_stylebox_override("panel", UI.box(UI.PANEL_SOLID, 16, 24, Color(UI.ACCENT, 0.6), 2))
	_prompt.visible = false
	_root.add_child(_prompt)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 12)
	v.custom_minimum_size.x = 640
	_prompt.add_child(v)
	_prompt_title = UI.label("", UI.SMALL, UI.ACCENT, true)
	v.add_child(_prompt_title)
	_prompt_body = UI.label("", UI.LARGE, UI.TEXT, true)
	_prompt_body.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	v.add_child(_prompt_body)
	var keys := HBoxContainer.new()
	keys.add_theme_constant_override("separation", 8)
	keys.add_child(UI.keycap("Space"))
	keys.add_child(UI.label("next", UI.SMALL, UI.MUTED))
	keys.add_child(UI.keycap("Esc"))
	keys.add_child(UI.label("cancel", UI.SMALL, UI.MUTED))
	v.add_child(keys)


func _build_help() -> void:
	_help = PanelContainer.new()
	_help.add_theme_stylebox_override("panel", UI.box(UI.PANEL_SOLID, 18, 26, UI.LINE, 1))
	_help.visible = false
	_help.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.add_child(_help)
	var v := VBoxContainer.new()
	v.add_theme_constant_override("separation", 10)
	_help.add_child(v)
	var head := HBoxContainer.new()
	head.add_child(UI.label("Keys", UI.TITLE, UI.TEXT, true))
	var sp := Control.new()
	sp.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	head.add_child(sp)
	head.add_child(UI.keycap("H"))
	head.add_child(UI.label("  close", UI.SMALL, UI.MUTED))
	v.add_child(head)
	v.add_child(UI.label("Transmitter in USB joystick mode. Its sticks and switches work alongside these keys.",
		UI.SMALL, UI.MUTED))
	for group in KEYS:
		v.add_child(HSeparator.new())
		v.add_child(UI.label(String(group[0]).to_upper(), UI.SMALL, UI.ACCENT, true))
		var g := GridContainer.new()
		g.columns = 4
		g.add_theme_constant_override("h_separation", 14)
		g.add_theme_constant_override("v_separation", 8)
		for item in group[1]:
			var cap := HBoxContainer.new()
			cap.custom_minimum_size.x = 150
			cap.alignment = BoxContainer.ALIGNMENT_END
			if item[0] != "":
				cap.add_child(UI.keycap(item[0]))
			g.add_child(cap)
			var d := UI.label(item[1], UI.BODY, UI.TEXT)
			d.custom_minimum_size.x = 230
			g.add_child(d)
		v.add_child(g)


func _build_hint() -> void:
	var pill := PanelContainer.new()
	pill.add_theme_stylebox_override("panel", UI.box(UI.PANEL, 10, 8))
	pill.mouse_filter = Control.MOUSE_FILTER_IGNORE
	pill.anchor_top = 1.0
	pill.anchor_bottom = 1.0
	pill.offset_left = 14
	pill.offset_top = -50
	pill.offset_bottom = -14
	pill.grow_vertical = Control.GROW_DIRECTION_BEGIN
	var h := HBoxContainer.new()
	h.add_theme_constant_override("separation", 6)
	pill.add_child(h)
	for item in [["H", "keys"], ["Tab", "setup"], ["Esc", "menu"]]:
		h.add_child(UI.keycap(item[0]))
		h.add_child(UI.label(item[1] + "   ", UI.SMALL, UI.TEXT))
	_root.add_child(pill)


func flash(text: String, seconds := 3.0) -> void:
	_toast_time = seconds
	if _toast_label:
		_toast_label.text = text
		_toast.visible = text != "" and seconds > 0.0
		_toast.reset_size()
	elif _board:
		_board.text = text


func prompt(title: String, text: String) -> void:
	if _prompt == null:
		flash(text, 30.0)
		return
	_prompt_title.text = title.to_upper()
	_prompt_body.text = text
	_prompt.visible = true
	_prompt.reset_size()


func clear_prompt() -> void:
	if _prompt:
		_prompt.visible = false


func update_status(t: Dictionary, info: Dictionary, delta: float) -> void:
	var box := ["IN BOX", UI.GOOD]
	if bool(t.crashed): box = ["CRASHED · press Enter", UI.BAD]
	elif bool(t.on_ground): box = ["ON THE GROUND", UI.INFO]
	elif bool(t.behind): box = ["BEHIND THE PILOT", UI.BAD]
	elif bool(t.out_left): box = ["OUT LEFT", UI.ACCENT]
	elif bool(t.out_right): box = ["OUT RIGHT", UI.ACCENT]
	elif bool(t.out_top): box = ["OUT TOP", UI.ACCENT]
	var stall := maxf(float(t.stall_left), float(t.stall_right)) > 0.5 and not bool(t.on_ground)
	if _board:
		_toast_time -= delta
		if _toast_time <= 0.0:
			_board.text = "%s   %4.1f m/s   alt %5.1f m   range %4.0f m%s" % [box[0], float(t.airspeed),
				float(t.altitude), float(t.range), "   STALL" if stall else ""]
		return
	if _root == null:
		return
	_set_chip(_box_chip, box[0], box[1])
	_stall_chip.visible = stall
	_stats.speed.text = "%.1f" % float(t.airspeed)
	_stats.alt.text = "%.0f" % float(t.altitude)
	_stats.range.text = "%.0f" % float(t.range)
	_set_chips(info.get("chips", []))
	_update_figure_card(info.get("figure", {}))
	_place()
	if _toast.visible:
		_toast_time -= delta
		_toast.modulate.a = clampf(_toast_time / 0.4, 0.0, 1.0)
		if _toast_time <= 0.0:
			_toast.visible = false


func _set_chip(c: PanelContainer, text: String, color: Color) -> void:
	var l := c.get_child(0) as Label
	if l.text == text:
		return
	l.text = text
	l.add_theme_color_override("font_color", color.lightened(0.25))
	var sb := c.get_theme_stylebox("panel").duplicate() as StyleBoxFlat
	sb.bg_color = Color(color.r, color.g, color.b, 0.18)
	sb.border_color = Color(color.r, color.g, color.b, 0.45)
	c.add_theme_stylebox_override("panel", sb)


func _set_chips(items: Array) -> void:
	var key := str(items)
	if key == _chip_key:
		return
	_chip_key = key
	for ch in _chips.get_children():
		ch.queue_free()
	for it in items:
		_chips.add_child(UI.chip(it[0], it[1]))


func _update_figure_card(f: Dictionary) -> void:
	_figure_card.visible = not f.is_empty()
	if f.is_empty():
		return
	_figure_title.text = String(f.get("title", ""))
	_figure_line.text = String(f.get("line", ""))
	_figure_name.text = String(f.get("name", ""))
	_figure_name.visible = _figure_name.text != ""
	_figure_hint.text = String(f.get("hint", ""))
	_figure_hint.visible = _figure_hint.text != ""


func _place() -> void:
	var vp := _root.get_viewport_rect().size
	_figure_card.reset_size()
	_figure_card.position = Vector2(vp.x - _figure_card.size.x - 14.0, 14.0)
	_toast.reset_size()
	_toast.position = Vector2((vp.x - _toast.size.x) * 0.5, vp.y - _toast.size.y - 110.0)
	_prompt.position = (vp - _prompt.size) * 0.5
	_help.reset_size()
	_help.position = (vp - _help.size) * 0.5
