## Setup panel (Tab)
extends CanvasLayer

var main: Node
var _panel: PanelContainer
var _tabs: TabContainer
var _live: Label
var _pause: Button
var _edit_condition := -1
var _group := {"Sticks": false, "Mixes": true}  # edits there go to every condition
var _mode := 0              # condition being set up on the Modes tab
var _lamps: Array = []
var _pages := {}


func setup(main_node: Node) -> void:
	main = main_node
	layer = 2
	_panel = PanelContainer.new()
	_panel.theme = UI.theme()
	_panel.add_theme_stylebox_override("panel", UI.box(UI.PANEL_SOLID, 16, 16, UI.LINE, 1))
	_panel.anchor_left = 1.0
	_panel.anchor_right = 1.0
	_panel.anchor_bottom = 1.0
	_panel.offset_left = -500
	_panel.offset_top = 8
	_panel.offset_right = -8
	_panel.offset_bottom = -8
	add_child(_panel)
	_panel.clip_contents = true
	var v := VBoxContainer.new()
	_panel.add_child(v)

	var head := HBoxContainer.new()
	v.add_child(head)
	var title := UI.label("Setup", UI.TITLE, UI.TEXT, true)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	head.add_child(title)
	_pause = Button.new()
	_pause.text = "Pause"
	_pause.toggle_mode = true
	_pause.focus_mode = Control.FOCUS_NONE
	_pause.toggled.connect(func(on): main.paused = on; _pause.text = "Paused" if on else "Pause")
	head.add_child(_pause)
	var close := Button.new()
	close.text = "Close (Tab)"
	close.focus_mode = Control.FOCUS_NONE
	close.pressed.connect(func(): visible = false)
	head.add_child(close)

	_live = UI.label("", UI.SMALL, UI.INFO)
	v.add_child(_live)

	_tabs = TabContainer.new()
	_tabs.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_tabs.focus_mode = Control.FOCUS_NONE
	_tabs.get_tab_bar().focus_mode = Control.FOCUS_NONE
	v.add_child(_tabs)
	for name in ["Modes", "Sticks", "Mixes", "Motor", "Airframe", "Wind", "View"]:
		var sc := ScrollContainer.new()
		sc.name = name
		sc.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
		_tabs.add_child(sc)
		_pages[name] = sc
	rebuild()
	visible = false


func rebuild() -> void:
	_build_modes()
	_build_sticks()
	_build_mixes()
	_build_motor()
	_build_airframe()
	_build_wind()
	_build_view()


func _process(_delta: float) -> void:
	if not visible or main == null or main.sim == null:
		return
	var t: Dictionary = main.sim.get_telemetry()
	var r: Radio = main.radio
	var rpm := "%4.0f rpm" % float(t.rpm)
	if bool(main.motor.governor):
		rpm += " (target %4.0f)" % float(t.rpm_target)
	_live.text = "%s   idle up %s   %s\nwind %.1f m/s from %+.0f°   CG %+.0f mm%s" % [
		(r.flight.title(r.condition) + (" (sticks)" if r.flight.by_sticks else "")) if r.enabled else "Sim radio OFF",
		"ON" if r.idle_up else "off", rpm, float(t.wind_speed), float(t.wind_from_deg),
		float(main.cg_mm), "   PAUSED" if main.paused else ""]
	for l in _lamps:
		(l[0] as Label).add_theme_color_override("font_color", UI.GOOD if l[1].call() else UI.LINE)
	if _last_stick:
		_last_stick.text = "The sticks last switched on: nothing yet" if r.flight.last_stick == "" else \
			"The sticks last switched on: %s, for %.1f s" % [r.flight.last_stick, r.flight.last_time]
	if _edit_condition < 0 and _shown_condition != r.condition and not r.flight.by_sticks:
		_build_sticks()
		_build_mixes()


var _shown_condition := 0
var _last_stick: Label


func _page(name: String) -> VBoxContainer:
	var sc: ScrollContainer = _pages[name]
	for c in sc.get_children():
		sc.remove_child(c)
		c.queue_free()
	var v := VBoxContainer.new()
	v.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	v.add_theme_constant_override("separation", 4)
	var room := MarginContainer.new()
	room.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	room.add_theme_constant_override("margin_right", 14)
	sc.add_child(room)
	room.add_child(v)
	return v


func _build_modes() -> void:
	var r: Radio = main.radio
	var f := r.flight
	var v := _page("Modes")
	_lamps.clear()
	_mode = clampi(_mode, 0, f.list.size() - 1)
	_note(v, "A condition is a set of rates, expo, curve and mixes. When more than one is switched on, the lowest in this list wins.")
	for i in f.list.size():
		_mode_row(v, i)
	var row := HBoxContainer.new()
	v.add_child(row)
	var act := func(text: String, usable: bool, what: Callable):
		var b := Button.new()
		b.text = text
		b.focus_mode = Control.FOCUS_NONE
		b.disabled = not usable
		b.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		b.pressed.connect(func(): what.call(); _modes_changed())
		row.add_child(b)
	act.call("Copy", f.list.size() < FlightConditions.MAX, func(): _mode = f.add(_mode))
	act.call("Remove", _mode > 0, func(): f.remove(_mode); _mode -= 1)
	act.call("Up", _mode > 1, func(): _mode = f.move(_mode, -1))
	act.call("Down", _mode > 0 and _mode < f.list.size() - 1, func(): _mode = f.move(_mode, 1))
	_toggle(v, "Stick conditions armed (key 4)", r.armed, func(on): r.armed = on; _save_radio())
	_last_stick = UI.label("", UI.SMALL, UI.MUTED)
	v.add_child(_last_stick)

	var c: Dictionary = f.list[_mode]
	_header(v, "Set up: %s" % c.name)
	if _mode == 0:
		_note(v, "Always on, whenever no other condition is.")
	else:
		_toggle(v, "In use", c.use, func(on): c.use = on; _modes_changed())
		var names := FlightConditions.NAMES.filter(func(n): return n == c.name or f.find(n) < 0)
		_choice(v, "Name", names, names.find(c.name), func(i): c.name = names[i]; _modes_changed())
		_switch_choice(v, "Switch", FlightConditions.SWITCHES, c, "switch")
		_header(v, "Switched on by the sticks")
		for s in FlightConditions.STICKS:
			_stick_rows(v, f, c, s)
		if c.sticks.size() > 1:
			_switch_choice(v, "It takes", FlightConditions.LOGIC, c, "logic")
		if f.has_switch(_mode) and f.has_sticks(_mode):
			_switch_choice(v, "Switch, sticks", FlightConditions.JOIN, c, "join")
	_header(v, "Time to move to these settings")
	for s in FlightConditions.STICKS:
		_slider(v, s.capitalize(), 0, 2, 0.05, c.delay[s], "%.2f s", func(x): c.delay[s] = x; _save_radio())
	_header(v, "Settings")
	var others := range(f.list.size()).filter(func(k): return k != _mode)
	if not others.is_empty():
		_choice(v, "Copy from", ["Choose…"] + others.map(func(k): return f.title(k)), 0, func(i):
			if i > 0:
				f.copy_into(others[i - 1], _mode)
				_modes_changed())
	_button(v, "Edit its rates, expo and curve", func():
		_edit_condition = _mode
		_build_sticks()
		_build_mixes()
		_tabs.current_tab = 1)
	_button(v, "Reset every condition", func(): r.reset_section("conditions"); _mode = 0; _edit_condition = -1; _modes_changed())


func _mode_row(parent: Control, i: int) -> void:
	var f: FlightConditions = main.radio.flight
	var b := Button.new()
	b.toggle_mode = true
	b.button_pressed = i == _mode
	b.focus_mode = Control.FOCUS_NONE
	b.custom_minimum_size.y = 50
	b.add_theme_stylebox_override("pressed", UI.box(UI.RAISED, 8, 8, UI.ACCENT, 2))
	b.add_theme_stylebox_override("hover_pressed", UI.box(UI.RAISED, 8, 8, UI.ACCENT, 2))
	b.pressed.connect(func(): _mode = i; _build_modes())
	parent.add_child(b)
	var h := HBoxContainer.new()
	h.set_anchors_preset(Control.PRESET_FULL_RECT)
	h.offset_left = 12
	h.offset_right = -10
	h.mouse_filter = Control.MOUSE_FILTER_IGNORE
	b.add_child(h)
	var lamp := UI.label("●", UI.LARGE, UI.LINE)
	h.add_child(lamp)
	_lamps.append([lamp, func(): return main.radio.enabled and f.active == i])
	var words := VBoxContainer.new()
	words.add_theme_constant_override("separation", -2)
	words.alignment = BoxContainer.ALIGNMENT_CENTER
	words.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	h.add_child(words)
	var used: bool = f.list[i].use
	words.add_child(UI.label(f.title(i) + ("" if used else " (not in use)"), UI.BODY, UI.TEXT if used else UI.DIM, true))
	var how := UI.label(f.trigger_text(i), UI.SMALL, UI.MUTED if used else UI.DIM)
	how.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	how.custom_minimum_size.x = 370
	words.add_child(how)


func _stick_rows(parent: Control, f: FlightConditions, c: Dictionary, stick: String) -> void:
	var s: Array = c.sticks.get(stick, ["off", 90.0])
	var sides := {"high": ["Right", "Up", "Right", "Above"], "low": ["Left", "Down", "Left", "Below"]}
	var k := FlightConditions.STICKS.find(stick)
	var keys: Array = FlightConditions.MODES.keys()
	if k == 3:
		keys.erase("either")
	var words := keys.map(func(m): return sides[m][k] if sides.has(m) else FlightConditions.MODES[m])
	_choice(parent, stick.capitalize(), words, keys.find(s[0]), func(i):
		if keys[i] == "off":
			c.sticks.erase(stick)
		else:
			c.sticks[stick] = [keys[i], float(s[1])]
		_modes_changed())
	if s[0] == "off":
		return
	var row := _slider(parent, "    past" if s[0] != "centre" and not (k == 3 and s[0] == "low") else "    within" if s[0] == "centre" else "    below",
		0, 100, 1, s[1], "%d %%", func(x): c.sticks[stick] = [s[0], x]; _save_radio())
	var lamp := UI.label("●", UI.BODY, UI.LINE)
	row.add_child(lamp)
	var i := _mode
	_lamps.append([lamp, func(): return i < f.list.size() and f.held(i, stick)])
	var b := Button.new()
	b.text = "Set"
	b.tooltip_text = "Hold the stick where it should switch, then press"
	b.focus_mode = Control.FOCUS_NONE
	b.pressed.connect(func():
		var v: float = [main.rc.aileron, main.rc.elevator, main.rc.rudder, main.rc.throttle][k] * 100.0
		if s[0] == "centre" and k == 3:
			v = (v - 50.0) * 2.0
		c.sticks[stick] = [s[0], roundf(absf(v))]
		_modes_changed())
	row.add_child(b)


func _switch_choice(parent: Control, label: String, options: Dictionary, c: Dictionary, key: String) -> void:
	_choice(parent, label, options.values(), options.keys().find(c[key]), func(i):
		c[key] = options.keys()[i]
		_modes_changed())


func _modes_changed() -> void:
	_save_radio()
	if _edit_condition >= main.radio.flight.list.size():
		_edit_condition = -1
	rebuild.call_deferred()


func _edited(v: Control, tab: String) -> int:
	var r: Radio = main.radio
	if not r.flight.by_sticks:
		_shown_condition = r.condition
	_shown_condition = mini(_shown_condition, r.flight.list.size() - 1)
	var items: Array = ["The active one (%s)" % r.flight.title(_shown_condition)]
	items.append_array(range(r.flight.list.size()).map(func(i): return r.flight.title(i)))
	_choice(v, "Condition", items, _edit_condition + 1, func(i): _edit_condition = i - 1; _build_sticks(); _build_mixes())
	_choice(v, "Changes go to", ["This condition", "Every condition"], int(_group[tab]), func(i): _group[tab] = i == 1)
	return _shown_condition if _edit_condition < 0 else _edit_condition


func _build_sticks() -> void:
	var r: Radio = main.radio
	var v := _page("Sticks")
	_toggle(v, "Sim radio functions", r.enabled, func(on): r.enabled = on; _save_radio())
	_note(v, "Off: sticks go straight through; use your own radio's conditions, rates, expo,\ncurves and mixes.")
	var ci := _edited(v, "Sticks")
	var c: Dictionary = r.conditions[ci]
	var put := func(section: String, key, x: float): r.edit(ci, section, key, x, _group.Sticks)
	_header(v, "Rates (travel, %% of full throw) — %s" % r.flight.title(ci))
	for ch in Radio.CHANNELS:
		_slider(v, ch.capitalize(), 20, 125, 1, c.rate[ch], "%d %%", func(x): put.call("rate", ch, x))
	_header(v, "Expo (softer around centre)")
	for ch in Radio.CHANNELS:
		_slider(v, ch.capitalize(), 0, 100, 1, c.expo[ch], "%d %%", func(x): put.call("expo", ch, x))
	_header(v, "Elevator → flap (flaperons; snaps and spins)")
	_slider(v, "Flaps follow elevator", 0, 150, 5, c.ele_flap, "%d %%", func(x): put.call("ele_flap", null, x))
	var gov: bool = main.motor.governor
	_header(v, "Throttle curve — %s" % ("prop rpm (governor)" if gov else "% power (throttle mode)"))
	var key := "curve_rpm" if gov else "curve_pct"
	var k := float(main.airplane.rpm_ratio) if gov else 1.0
	var hi := float(main.motor.max_rpm) if gov else 100.0
	var fmt := "%d rpm" if gov else "%d %%"
	var step := 50.0 if gov else 1.0
	for i in 3:
		var lbl: String = ["Stick low (idle)", "Mid stick", "Full stick"][i]
		_slider(v, lbl, 0, hi * k, step, minf(float(c[key][i]), hi) * k, fmt, func(x): put.call(key, i, x / k))
	_header(v, "Idle up (switch, or key I)")
	if gov:
		_slider(v, "Idle up rpm", 0, 2500 * k, 50, r.idle_up_rpm * k, "%d rpm", func(x): r.idle_up_rpm = x / k; _save_radio())
	else:
		_slider(v, "Idle up power", 0, 50, 1, r.idle_up_pct, "%d %%", func(x): r.idle_up_pct = x; _save_radio())
	_header(v, "Trims (also Shift + arrows / A / D)")
	for ch in Radio.CHANNELS:
		_slider(v, ch.capitalize(), -25, 25, 1, r.trim[ch] * 100.0, "%+d %%",
			func(x): r.trim[ch] = x / 100.0; _save_radio())
	_button(v, "Reset rates, expo, curves and trims", func(): r.reset_section("sticks"); _build_sticks())


func _build_mixes() -> void:
	var r: Radio = main.radio
	var v := _page("Mixes")
	_note(v, "Percent of the source stick, applied after rates and expo.\n" +
		"Knife edge: cancel roll and pitch coupling for each rudder direction.")
	var ci := _edited(v, "Mixes")
	var mix: Dictionary = r.conditions[ci].mix
	var row := func(label: String, key: String, most := 50, step := 1.0, fmt := "%+d %%"):
		_slider(v, label, -most, most, step, mix[key], fmt, func(x): r.edit(ci, "mix", key, x, _group.Mixes))
	_header(v, "Rudder → aileron (knife-edge roll)")
	row.call("Left rudder", "rud_ail_left")
	row.call("Right rudder", "rud_ail_right")
	_header(v, "Rudder → elevator (knife-edge pitch, + = up)")
	row.call("Left rudder", "rud_ele_left")
	row.call("Right rudder", "rud_ele_right")
	_header(v, "Aileron → rudder")
	row.call("Aileron", "ail_rud")
	_header(v, "Down-line: throttle → elevator (+ = up)")
	_note(v, "Elevator added at idle, fading out by mid stick.")
	row.call("At idle", "thr_ele", 20, 0.5, "%+.1f %%")
	_button(v, "Reset mixes (every condition)", func(): r.reset_section("mixes"); _build_mixes())


func _build_motor() -> void:
	var m: Dictionary = main.motor
	var k := float(main.airplane.rpm_ratio)
	var v := _page("Motor")
	_choice(v, "ESC", ["Throttle (power)", "Governor (D3-style rpm)"], 1 if m.governor else 0,
		func(i): m.governor = i == 1; _apply("motor"); _build_motor(); _build_sticks())
	if m.governor:
		_note(v, "The throttle curve asks for prop rpm. The ESC adds power on up-lines\n" +
			"and brakes with the motor on down-lines to hold it.")
		_slider(v, "Max prop rpm", 3000 * k, 5100 * k, 50, m.max_rpm * k, "%d rpm", func(x): m.max_rpm = x / k; _apply("motor"))
		_slider(v, "Spool-up", 500 * k, 12000 * k, 100, m.spoolup * k, "%d rpm/s", func(x): m.spoolup = x / k; _apply("motor"))
		_slider(v, "Governor P gain", 0.05, 1.5, 0.01, m.p_gain, "×%.2f", func(x): m.p_gain = x; _apply("motor"))
		_slider(v, "Governor I gain", 0.05, 2.5, 0.01, m.i_gain, "×%.2f", func(x): m.i_gain = x; _apply("motor"))
	else:
		_note(v, "The throttle curve sets power. Rpm, and so speed, changes with the load.")
		_slider(v, "Brake when throttled back", 0, 100, 1, m.brake * 100.0, "%d %%",
			func(x): m.brake = x / 100.0; _apply("motor"))
	_toggle(v, "Brake on stop (zero throttle)", m.brake_on_stop,
		func(on): m.brake_on_stop = on; _apply("motor"))
	_button(v, "Reset motor", func(): main.reset_setting("motor"); _build_motor(); _build_sticks())


func _build_airframe() -> void:
	var a: Dictionary = main.airplane
	var v := _page("Airframe")
	var keys := AirplaneModel.keys()
	_choice(v, "Airplane", keys.map(func(k): return AirplaneModel.title(k)), keys.find(main.airplane_key),
		func(i): main.set_airplane(keys[i]); rebuild())
	_note(v, "%.2f m span, %.0f dm² of wing, %.0f g, %s." % [float(a.span), float(a.wing_area) * 100.0,
		float(a.weight_g), "two propellers turning opposite ways" if a.contra else "one propeller"])
	_note(v, "Where its figures come from. " + String(a.note))
	_header(v, "Balance point (CG)")
	_note(v, "mm from this airplane's own balance point. Forward = nose heavy (stable, pulls\n" +
		"to the canopy in knife edge and on down-lines); aft = livelier, less margin.")
	var figures := UI.label("", UI.SMALL, UI.INFO)
	var say := func():
		var moved := float(main.cg_mm) / 1000.0 / float(a.mac)
		figures.text = "CG at %.0f%% of the mean chord, static margin %.0f%%" % [
			100.0 * (float(a.cg_mac) + moved), 100.0 * (float(a.static_margin) - moved)]
	_slider(v, "CG", -40, 80, 1, main.cg_mm, "%+d mm", func(x): main.cg_mm = x; _apply("airplane"); say.call())
	v.add_child(figures)
	say.call()
	_button(v, "Reset CG", func(): main.reset_setting("airplane"); _build_airframe())


func _build_wind() -> void:
	var w: Dictionary = main.wind
	var v := _page("Wind")
	_slider(v, "Wind at 10 m", 0, 12, 0.5, w.speed, "%.1f m/s", func(x): w.speed = x; _apply("wind"))
	_slider(v, "From", -180, 180, 5, w.from_deg, "%+d°", func(x): w.from_deg = x; _apply("wind"))
	_note(v, "0° = blowing in your face from the box,\n+90° = from your right, -90° = from your left.")
	_slider(v, "Turbulence", 0, 2, 0.05, w.turbulence, "×%.2f", func(x): w.turbulence = x; _apply("wind"))
	_note(v, "×1 = standard low-altitude turbulence for this wind (MIL-HDBK-1797).")
	_slider(v, "Gustiness", 0, 1, 0.05, w.gustiness, "%.2f", func(x): w.gustiness = x; _apply("wind"))
	_note(v, "Slow surges and direction wander.")
	_toggle(v, "Tree-line wake (sheltered, rough air)", w.tree_wake,
		func(on): w.tree_wake = on; _apply("wind"))
	_slider(v, "Air seed", 1, 999, 1, w.seed, "%d", func(x): w.seed = int(x); _apply("wind"))
	_note(v, "Same seed, same air: fly a sequence again in identical turbulence.")
	_button(v, "Calm", func(): main.reset_setting("wind"); _build_wind())


func _build_view() -> void:
	var s: Dictionary = main.view_cfg
	var v := _page("View")
	_header(v, "Airplane size with distance (V cycles fixed sizes)")
	_toggle(v, "Automatic size", s.auto, func(on): s.auto = on; _apply("view"))
	_slider(v, "True size up to", 10, 150, 1, s.start, "%d m", func(x): s.start = x; _apply("view"))
	_slider(v, "Growth", 0.0, 1.0, 0.05, s.growth, "%.2f", func(x): s.growth = x; _apply("view"))
	_note(v, "0 = true size, 1 = constant size on screen. Lower growth = smaller far out.")
	_slider(v, "Largest", 1.0, 6.0, 0.1, s.max, "×%.1f", func(x): s.max = x; _apply("view"))
	_toggle(v, "Foveal lens (experimental, also F)", s.lens, func(on): s.lens = on; _apply("view"))
	_header(v, "Training aids")
	_toggle(v, "Perfect-flight overlay (also O; [ ] change figure)", s.overlay,
		func(on): s.overlay = on; _apply("view"))
	_toggle(v, "Distance gauge at the top (also G)", s.distance_gauge,
		func(on): s.distance_gauge = on; _apply("view"))
	_button(v, "Reset view", func(): main.reset_setting("view"); _build_view())


func _save_radio() -> void:
	main.radio.save()


func _apply(section: String) -> void:
	main.apply_setting(section)


func _header(parent: Control, text: String) -> void:
	parent.add_child(HSeparator.new())
	parent.add_child(UI.label(text, UI.BODY, UI.ACCENT, true))


func _note(parent: Control, text: String) -> void:
	var l := UI.label(text.replace("\n", " "), UI.SMALL, UI.MUTED)
	l.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	l.custom_minimum_size.x = 420
	parent.add_child(l)


func _slider(parent: Control, label: String, lo: float, hi: float, step: float, value: float,
		fmt: String, on_change: Callable) -> HBoxContainer:
	var row := HBoxContainer.new()
	parent.add_child(row)
	var l := UI.label(label, UI.BODY, UI.TEXT)
	l.custom_minimum_size.x = 170
	row.add_child(l)
	var s := HSlider.new()
	s.min_value = lo
	s.max_value = hi
	s.step = step
	s.value = value
	s.focus_mode = Control.FOCUS_NONE
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	s.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	row.add_child(s)
	var val := UI.label("", UI.BODY, UI.TEXT, true)
	val.custom_minimum_size.x = 96
	val.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	val.text = fmt % value
	row.add_child(val)
	s.value_changed.connect(func(x): val.text = fmt % x; on_change.call(x))
	return row


func _toggle(parent: Control, label: String, value: bool, on_change: Callable) -> void:
	var c := CheckButton.new()
	c.text = label
	c.button_pressed = value
	c.focus_mode = Control.FOCUS_NONE
	c.toggled.connect(on_change)
	parent.add_child(c)


func _choice(parent: Control, label: String, items: Array, index: int, on_change: Callable) -> void:
	var row := HBoxContainer.new()
	parent.add_child(row)
	var l := UI.label(label, UI.BODY, UI.TEXT)
	l.custom_minimum_size.x = 170
	row.add_child(l)
	var o := OptionButton.new()
	o.fit_to_longest_item = false
	o.clip_text = true
	for it in items:
		o.add_item(str(it))
	o.select(index)
	o.focus_mode = Control.FOCUS_NONE
	o.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	o.item_selected.connect(on_change)
	row.add_child(o)


func _button(parent: Control, label: String, on_press: Callable) -> void:
	parent.add_child(HSeparator.new())
	var b := Button.new()
	b.text = label
	b.focus_mode = Control.FOCUS_NONE
	b.pressed.connect(on_press)
	parent.add_child(b)
