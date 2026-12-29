## Splash and main menu, drawn over the live sim
extends CanvasLayer

var main: Node
var in_flight := false

var _root: Control
var _list: VBoxContainer
var _desc: Label
var _status: Label
var _resume: Button
var _title_box: VBoxContainer
var _airplane: Button
var _show: TextureRect
var _show_view: SubViewport
var _show_model: AirplaneModel


func setup(main_node: Node) -> void:
	main = main_node
	layer = 10
	_root = Control.new()
	_root.set_anchors_preset(Control.PRESET_FULL_RECT)
	_root.theme = UI.theme()
	add_child(_root)

	var shade := TextureRect.new()
	var g := Gradient.new()
	g.set_color(0, Color(0.03, 0.04, 0.06, 0.94))
	g.set_color(1, Color(0.03, 0.04, 0.06, 0.0))
	g.add_point(0.55, Color(0.03, 0.04, 0.06, 0.80))
	var gt := GradientTexture2D.new()
	gt.gradient = g
	gt.fill_from = Vector2(0, 0)
	gt.fill_to = Vector2(1, 0)
	gt.width = 256
	gt.height = 4
	shade.texture = gt
	shade.stretch_mode = TextureRect.STRETCH_SCALE
	shade.anchor_bottom = 1.0
	shade.anchor_right = 0.62
	shade.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.add_child(shade)

	var col := VBoxContainer.new()
	col.anchor_top = 0.0
	col.anchor_bottom = 1.0
	col.offset_left = 96
	col.offset_top = 40
	col.offset_bottom = -24
	col.custom_minimum_size.x = 460
	col.add_theme_constant_override("separation", 0)
	_root.add_child(col)

	_title_box = VBoxContainer.new()
	_title_box.add_theme_constant_override("separation", 0)
	col.add_child(_title_box)
	var title := UI.label("F3A Sim", UI.HERO, UI.TEXT, true)
	title.add_theme_constant_override("line_spacing", -8)
	_title_box.add_child(title)

	var gap := Control.new()
	gap.custom_minimum_size.y = 12
	col.add_child(gap)

	_list = VBoxContainer.new()
	_list.add_theme_constant_override("separation", 5)
	col.add_child(_list)
	_resume = _item("Resume", "Back to the flight", func(): close())
	_item("Fly", "Take off from the runway with your transmitter (or the keyboard)",
		func(): _go(func(): main.menu_fly(false)))
	_airplane = _item("Airplane", "", func(): _choose(1))
	_airplane.gui_input.connect(func(e: InputEvent):
		for way in [["ui_left", -1], ["ui_right", 1]]:
			if e.is_action_pressed(way[0], true):
				_choose(way[1])
				_airplane.accept_event())
	_item("Start in the air", "Straight and level at the left of the box, 60 m up",
		func(): _go(func(): main.menu_fly(true)))
	_item("Watch P-27", "The autopilot flies the whole schedule through the same physics",
		func(): _go(func(): main.menu_watch()))
	_item("Learn P-27", "Fly with the perfect figure drawn in the sky and a ghost airplane flying it",
		func(): _go(func(): main.menu_learn()))
	_item("Setup", "Flight conditions, rates, expo, curves, mixes, motor, CG, wind and view",
		func(): _go(func(): main.menu_setup()))
	_item("Calibrate transmitter", "Teach the sim your sticks and switches (USB joystick mode)",
		func(): _go(func(): main.menu_calibrate()))
	_item("Keys", "Every key at a glance", func(): _go(func(): main.menu_keys()))
	_item("Quit", "Close the simulator", func(): main.get_tree().quit())
	_build_show()

	var gap2 := Control.new()
	gap2.custom_minimum_size.y = 10
	col.add_child(gap2)
	_desc = UI.label("", UI.BODY, UI.MUTED)
	_desc.custom_minimum_size = Vector2(460, 48)
	_desc.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	col.add_child(_desc)

	var spacer := Control.new()
	spacer.size_flags_vertical = Control.SIZE_EXPAND_FILL
	col.add_child(spacer)
	_status = UI.label("", UI.SMALL, UI.MUTED)
	col.add_child(_status)


func _item(text: String, desc: String, action: Callable) -> Button:
	var b := Button.new()
	b.text = text
	b.alignment = HORIZONTAL_ALIGNMENT_LEFT
	b.custom_minimum_size = Vector2(400, 43)
	b.add_theme_font_size_override("font_size", UI.LARGE + 2)
	b.add_theme_font_override("font", UI.bold())
	b.focus_mode = Control.FOCUS_ALL
	b.pressed.connect(action)
	b.set_meta("desc", desc)
	var show := func(): _desc.text = b.get_meta("desc")
	b.mouse_entered.connect(show)
	b.focus_entered.connect(show)
	_list.add_child(b)
	return b


func _build_show() -> void:
	_show_view = SubViewport.new()
	_show_view.own_world_3d = true
	_show_view.transparent_bg = true
	_show_view.size = Vector2i(1200, 800)
	_show_view.msaa_3d = Viewport.MSAA_4X
	_show_view.render_target_update_mode = SubViewport.UPDATE_DISABLED
	_root.add_child(_show_view)
	var cam := Camera3D.new()
	_show_view.add_child(cam)
	cam.fov = 28.0
	cam.look_at_from_position(Vector3(0, 1.7, 4.6), Vector3(0, 0.03, 0))
	var env := Environment.new()
	env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.ambient_light_color = Color(0.86, 0.92, 1.0)
	env.ambient_light_energy = 0.55
	env.tonemap_mode = Environment.TONE_MAPPER_ACES
	env.tonemap_white = 5.0
	cam.environment = env
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50, 35, 0)
	sun.light_energy = 1.3
	sun.shadow_enabled = true
	_show_view.add_child(sun)

	_show = TextureRect.new()
	_show.texture = _show_view.get_texture()
	_show.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	_show.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	_show.anchor_left = 0.38
	_show.anchor_top = 0.12
	_show.anchor_right = 1.0
	_show.anchor_bottom = 0.9
	_show.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_show.visible = false
	_root.add_child(_show)


func _process(delta: float) -> void:
	if _show == null:
		return
	var on := visible and (_airplane.has_focus() or _airplane.is_hovered())
	if on and _show_model == null:
		_show_airplane()
	_show.visible = on
	_show_view.render_target_update_mode = SubViewport.UPDATE_ALWAYS if on else SubViewport.UPDATE_DISABLED
	if on:
		_show_model.rotation.y += delta * 0.5


func _show_airplane() -> void:
	var turned := deg_to_rad(215.0)
	if _show_model:
		turned = _show_model.rotation.y
		_show_model.queue_free()
	_show_model = AirplaneModel.new()
	_show_view.add_child(_show_model)
	_show_model.build(main.airplane)
	_show_model.position = Vector3.ZERO
	for c in _show_model.get_children():
		(c as Node3D).position.z -= float(main.airplane.length) * 0.5
	_show_model.rotation.y = turned


func _choose(step: int) -> void:
	var all := AirplaneModel.keys()
	main.set_airplane(all[posmod(all.find(main.airplane_key) + step, all.size())])
	_show_airplane()
	_refresh_airplane()


func _refresh_airplane() -> void:
	var a: Dictionary = main.airplane
	_airplane.text = "Airplane:  %s  ›" % a.name
	_airplane.set_meta("desc", "%s %s: %s, %.2f m span, %.1f kg%s. Enter, or left and right, for the next one" % [
		a.maker, a.name, "two propellers" if a.contra else "one propeller", float(a.span), float(a.weight_g) / 1000.0,
		" (estimate)" if String(a.note).begins_with("Weight: estimate") else ""])
	if _airplane.has_focus() or _airplane.is_hovered():
		_desc.text = _airplane.get_meta("desc")


func _go(action: Callable) -> void:
	close()
	action.call()


func open(from_flight: bool) -> void:
	in_flight = from_flight
	_resume.visible = from_flight
	visible = true
	_refresh_status()
	_refresh_airplane()
	var first: Button = _resume if from_flight else _list.get_child(1)
	first.grab_focus()
	if not from_flight:
		_title_box.modulate.a = 0.0
		var tw := create_tween()
		tw.tween_property(_title_box, "modulate:a", 1.0, 0.8).set_trans(Tween.TRANS_SINE)
	main.on_menu(true, from_flight)


func close() -> void:
	if not visible:
		return
	visible = false
	main.on_menu(false, in_flight)


func _refresh_status() -> void:
	var rc: RcInput = main.rc
	var tx := "No transmitter: keyboard flying (arrows, A/D, W/S)"
	if rc.device >= 0:
		tx = "Transmitter: %s%s" % [rc.device_name(), "" if not rc.using_keyboard else " (not calibrated: choose Calibrate)"]
	_status.text = tx + "\nEsc: back   ·   arrows + Enter or the mouse to choose"
