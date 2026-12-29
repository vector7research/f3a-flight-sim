## Main scene: input, flight model, view and settings
extends Node3D

const WIND_PRESETS := [0.0, 3.0, 6.0, 9.0]
const SETUP_PATH := "user://setup.cfg"
const DEFAULTS := {
	"motor": {"governor": true, "max_rpm": 4300.0, "spoolup": 3500.0, "p_gain": 0.38, "i_gain": 0.75,
		"brake_on_stop": true, "brake": 0.15},
	"airplane": {"key": "bj-craft-epilogue", "cg_mm": {}},
	"wind": {"speed": 0.0, "from_deg": -80.0, "turbulence": 1.0, "gustiness": 0.5, "tree_wake": true, "seed": 1},
	"view": {"auto": true, "start": 24.0, "growth": 0.5, "max": 4.0, "lens": false, "distance_gauge": false,
		"overlay": false},
}

var sim: Object
var rc: RcInput
var view: PilotView
var hud: Hud
var field: Field
var air_box: AirBox
var aircraft_root: Node3D
var aircraft: AirplaneModel
var airplane := {}
var audio: MotorAudio
var lens: Node  # FovealLens (desktop only)
var radio: Radio
var panel: CanvasLayer   # settings_panel.gd
var menu: CanvasLayer    # menu.gd (splash / main menu)
var _attract := false
var windsock: Windsock
var radio_display: RadioDisplay
var distance_gauge: DistanceGauge
var overlay: FigureOverlay
var _ap_status := {}

var motor: Dictionary
var airplane_key := ""
var cg_offsets := {}     # key -> mm
var cg_mm: float:        # of the airplane that is flying
	get: return float(cg_offsets.get(airplane_key, 0.0))
	set(v): cg_offsets[airplane_key] = v
var wind: Dictionary
var view_cfg: Dictionary
var paused := false

var box_visible := true
const AUTO_SIZE := 0.0
var size_boost := AUTO_SIZE
var _size_now := 1.0
var _wheels_below := 0.0  # m, wheels under the CG at true size
var _aux_prev := false
var _record_path := ""
var _shot_path := ""
var _shot_scene := "ground"
var _frames := 0
var _orbit := Vector3.ZERO
var _orbit_cam: Camera3D


func _ready() -> void:
	if not ClassDB.class_exists("F3ASim"):
		_fatal("Native flight model not found (F3ASim).\nBuild it first: see README.md (cmake -DF3A_BUILD_GDEXTENSION=ON).")
		return
	sim = ClassDB.instantiate("F3ASim")
	var box_cfg: Dictionary = sim.get_box_config()
	get_window().theme = UI.theme()
	radio = Radio.new()
	radio.load_setup()
	_load_setup()

	_environment()

	field = Field.new()
	add_child(field)
	field.studio = "--studio" in OS.get_cmdline_user_args()
	if field.studio:
		RenderingServer.directional_shadow_atlas_set_size(2048, true)
	field.build(box_cfg)

	air_box = AirBox.new()
	add_child(air_box)
	air_box.build(sim.get_box_segments())
	air_box.build_grid(box_cfg)
	air_box.set_shown(box_visible)

	aircraft_root = Node3D.new()
	add_child(aircraft_root)
	audio = MotorAudio.new()
	aircraft_root.add_child(audio)
	overlay = FigureOverlay.new()
	add_child(overlay)
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--airplane="):
			airplane_key = a.substr(11)
	_load_airplane()
	for section in DEFAULTS:
		apply_setting(section, false)

	windsock = Windsock.new()
	add_child(windsock)
	windsock.build()
	windsock.position = Vector3(-28.0, 0.0, -22.0)

	view = PilotView.new()
	add_child(view)
	view.setup(float(box_cfg.pilot_eye_height))
	if not view.xr_active:
		lens = preload("res://scripts/foveal_lens.gd").new()
		add_child(lens)
		lens.setup(view.camera())
		lens.enabled = bool(view_cfg.lens) or "--lens" in OS.get_cmdline_user_args()

	rc = RcInput.new()
	add_child(rc)
	rc.calibration_message.connect(_on_calibration_message)
	rc.calibration_finished.connect(func():
		hud.clear_prompt()
		hud.flash("Calibration saved. Have a good flight!", 4.0))

	hud = Hud.new()
	add_child(hud)
	hud.setup(view.xr_active)
	if not view.xr_active:
		var rl := CanvasLayer.new()
		add_child(rl)
		radio_display = RadioDisplay.new()
		rl.add_child(radio_display)
		distance_gauge = DistanceGauge.new()
		rl.add_child(distance_gauge)
		distance_gauge.visible = bool(view_cfg.distance_gauge) or "--gauge" in OS.get_cmdline_user_args()
		distance_gauge.line = float(box_cfg.distance)
	if not sim.autopilot_load(ProjectSettings.globalize_path("res://sequences/p27.ref")):
		push_warning("P-27 reference not found (sequences/p27.ref)")
	overlay.setup(sim)
	overlay.visible = bool(view_cfg.overlay) or "--overlay" in OS.get_cmdline_user_args()
	panel = preload("res://scripts/settings_panel.gd").new()
	add_child(panel)
	panel.setup(self)
	panel.visible = "--panel" in OS.get_cmdline_user_args()
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--tab="):
			panel._tabs.current_tab = int(a.substr(6))
	menu = preload("res://scripts/menu.gd").new()
	add_child(menu)
	menu.setup(self)
	menu.visible = false

	sim.reset_ground()
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--shot="): _shot_path = a.substr(7)
		elif a.begins_with("--scene="): _shot_scene = a.substr(8)
		elif a.begins_with("--fov="): view.base_fov = float(a.substr(6))
		elif a.begins_with("--autopilot="):
			sim.autopilot_start(float(a.substr(12)))
		elif a.begins_with("--wind="):
			wind.speed = float(a.substr(7))
			apply_setting("wind", false)
		elif a.begins_with("--orbit="):
			var p := a.substr(8).split(",")
			_orbit = Vector3(float(p[0]), float(p[1]), float(p[2]))
	var args := OS.get_cmdline_user_args()
	if _shot_path != "":
		hud.show_help = false
		hud.flash("", 0.0)
		if _shot_scene == "air":
			sim.reset_air(22.0)
	var direct: bool = (_shot_path != "" and not "--menu" in args) or "--nomenu" in args or \
		Array(args).any(func(a): return String(a).begins_with("--autopilot="))
	if not direct:
		_attract = true
		sim.autopilot_start(41.3)
		menu.open(false)
	if "--help" in args:
		hud.show_help = true


func _load_airplane() -> void:
	if not airplane_key in AirplaneModel.keys():
		airplane_key = DEFAULTS.airplane.key
	var problem: String = sim.load_airplane(AirplaneModel.definition(airplane_key))
	if problem != "":
		_fatal(problem)
		return
	sim.set_cg_offset(0.0)
	airplane = sim.get_airplane()
	airplane.merge(sim.get_balance())
	sim.set_cg_offset(cg_mm)
	if aircraft:
		aircraft.queue_free()
	aircraft = AirplaneModel.new()
	aircraft_root.add_child(aircraft)
	aircraft.build(airplane)
	aircraft.place(sim.get_airplane())
	_wheels_below = aircraft.wheels_below()
	audio.contra = airplane.contra
	audio.top_rpm = 4500.0 * float(airplane.rpm_ratio)
	var ghost := AirplaneModel.new()
	ghost.build(airplane)
	overlay.set_ghost(ghost)


func set_airplane(key: String) -> void:
	if key == airplane_key:
		return
	airplane_key = key
	_load_airplane()
	apply_setting("airplane")
	hud.flash(AirplaneModel.title(key), 2.0)


func _fatal(msg: String) -> void:
	var l := Label.new()
	l.text = msg
	l.position = Vector2(40, 40)
	l.add_theme_font_size_override("font_size", 22)
	var c := CanvasLayer.new()
	add_child(c)
	c.add_child(l)
	push_error(msg)


func _environment() -> void:
	var env := Environment.new()
	env.background_mode = Environment.BG_SKY
	var sky := Sky.new()
	var sky_mat := ShaderMaterial.new()
	sky_mat.shader = load("res://shaders/sky.gdshader")
	sky_mat.set_shader_parameter("band", load("res://scenery/clouds.webp"))
	sky_mat.set_shader_parameter("top", load("res://scenery/clouds_top.webp"))
	sky.sky_material = sky_mat
	sky.radiance_size = Sky.RADIANCE_SIZE_256
	sky.process_mode = Sky.PROCESS_MODE_QUALITY
	env.sky = sky
	env.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	env.ambient_light_sky_contribution = 0.45
	env.ambient_light_color = Color(0.80, 0.78, 0.74)
	env.ambient_light_energy = 1.0
	env.reflected_light_source = Environment.REFLECTION_SOURCE_SKY
	env.tonemap_mode = Environment.TONE_MAPPER_ACES
	env.tonemap_exposure = 1.0
	env.tonemap_white = 5.0
	env.tonemap_exposure = 0.95
	env.ssao_enabled = true
	env.ssao_radius = 0.6
	env.ssao_intensity = 1.6
	env.ssil_enabled = true
	env.glow_enabled = true
	env.glow_intensity = 0.25
	env.glow_bloom = 0.02
	env.glow_hdr_threshold = 1.1
	env.fog_enabled = true
	env.fog_density = 0.00004
	env.fog_light_color = Color(0.62, 0.72, 0.84)
	env.fog_sun_scatter = 0.15
	env.fog_aerial_perspective = 0.6
	env.fog_sky_affect = 0.0
	env.adjustment_enabled = true
	env.adjustment_saturation = 1.06
	env.adjustment_contrast = 1.04
	var we := WorldEnvironment.new()
	we.environment = env
	add_child(we)

	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-48, -30, 0)
	sun.light_color = Color(1.0, 0.96, 0.88)
	sun.light_energy = 1.35
	sun.light_angular_distance = 0.5
	sun.shadow_enabled = true
	sun.directional_shadow_mode = DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS
	sun.directional_shadow_max_distance = 320.0
	sun.directional_shadow_split_1 = 0.04
	sun.directional_shadow_split_2 = 0.12
	sun.directional_shadow_split_3 = 0.35
	sun.directional_shadow_blend_splits = true
	sun.shadow_bias = 0.03
	sun.shadow_normal_bias = 1.0
	sun.shadow_blur = 1.2
	add_child(sun)


func _process(delta: float) -> void:
	if sim == null:
		return
	delta = minf(delta, 0.1)
	if _shot_path != "" and _shot_scene == "air":
		delta = 0.0
	var cs := rc.condition_switch()
	if cs >= 0:
		radio.switch_c = cs
	var iu := rc.idle_up_switch()
	if iu >= 0:
		radio.idle_up = iu == 1
	var arm := rc.arm_switch()
	if arm >= 0:
		radio.armed = arm == 1
	radio.process(rc.aileron, rc.elevator, rc.rudder, rc.throttle, 0.0 if paused else delta)
	var ap_on: bool = sim.autopilot_active()
	if ap_on and not menu.visible and not rc.using_keyboard and maxf(absf(rc.aileron), maxf(absf(rc.elevator), absf(rc.rudder))) > 0.5:
		sim.autopilot_stop()
		ap_on = false
		hud.flash("You have control", 2.0)
	_watch_condition(0.0 if paused or ap_on else delta)
	if not ap_on:
		sim.set_controls(radio.out_throttle, radio.out_aileron, radio.out_elevator, radio.out_rudder, radio.out_flap)
	sim.advance(0.0 if paused else delta)
	_ap_status = sim.get_autopilot_status()
	if bool(_ap_status.finished) and ap_on and not sim.autopilot_active() and not _attract:
		hud.flash("P-27 complete. You have control.", 4.0)

	var t: Transform3D = sim.get_transform()
	_size_now = size_boost
	if size_boost == AUTO_SIZE:
		_size_now = 1.0 if view.zooming() or not view_cfg.auto else _auto_size(t.origin.distance_to(view.camera().global_position))
	var lift := clampf(_size_now * _wheels_below - t.origin.y, 0.0, maxf(_size_now - 1.0, 0.0) * _wheels_below)
	aircraft_root.transform = Transform3D(t.basis.scaled(Vector3.ONE * _size_now), t.origin + Vector3(0, lift, 0))
	var tel: Dictionary = sim.get_telemetry()
	if aircraft:
		aircraft.update_controls(sim.get_control_deflections(), sim.get_prop_angle(), float(tel.rpm))
	audio.rpm = float(tel.rpm)
	var apc: Vector4 = sim.get_autopilot_controls()
	audio.load = apc.w if ap_on else radio.out_throttle
	_update_radio_display(ap_on, apc)
	if distance_gauge and distance_gauge.visible:
		distance_gauge.depth = float((tel.position_box as Vector3).x)
		distance_gauge.range_m = float(tel.range)
	windsock.update_wind(sim.get_wind_at(windsock.global_position + Vector3(0, Windsock.POLE_HEIGHT, 0)), delta)

	view.update_view(t.origin, delta)
	if lens:
		lens.update(t.origin, float(airplane.span) * _size_now)

	var aux := rc.aux_active()
	if aux != _aux_prev:
		_aux_prev = aux
		_set_box(aux)

	var chips := []
	if sim.is_recording(): chips.append(["● REC", UI.BAD])
	if paused: chips.append(["PAUSED", UI.ACCENT])
	if rc.using_keyboard: chips.append(["KEYBOARD", UI.INFO])
	if radio.enabled:
		chips.append([radio.flight.title(radio.condition).to_upper() + (" · STICKS" if radio.flight.by_sticks else ""),
			UI.BAD if _left_on > LEFT_ON else UI.ACCENT if radio.flight.by_sticks else UI.INFO])
		if radio.idle_up: chips.append(["IDLE UP", UI.ACCENT])
	else:
		chips.append(["OWN RADIO", UI.MUTED])
	if bool(motor.governor): chips.append(["%d RPM" % roundi(float(tel.rpm)), UI.MUTED])
	if float(wind.speed) > 0.0: chips.append(["WIND %.1f m/s" % float(tel.wind_speed), UI.MUTED])
	if _size_now > 1.05: chips.append(["SIZE ×%.1f" % _size_now, UI.MUTED])
	overlay.size_scale = _size_now
	overlay.update(delta, {"active": ap_on, "figure": int(_ap_status.figure), "next": int(_ap_status.next),
		"ref_time": float(_ap_status.ref_time)}, view.camera().global_position)
	var card := {}
	if ap_on and not _attract:
		card = _calling()
	elif overlay.visible:
		var fi := overlay.info(overlay.figure)
		card = {"title": "PERFECT FLIGHT · P-27", "line": "Figure %d of %d" % [overlay.figure, overlay.figures.size()],
			"name": fi.get("name", ""), "hint": "[ ]  change figure     O  hide"}
	hud.update_status(tel, {"chips": chips, "figure": card}, delta)
	if _attract and not ap_on:
		sim.autopilot_start(41.3)

	if _orbit.z > 0.0:
		if _orbit_cam == null:
			_orbit_cam = Camera3D.new()
			_orbit_cam.fov = 35.0
			_orbit_cam.near = 0.05
			_orbit_cam.far = 6000.0
			add_child(_orbit_cam)
			_orbit_cam.current = true
		var az := deg_to_rad(_orbit.x)
		var el := deg_to_rad(_orbit.y)
		var off := Vector3(sin(az) * cos(el), sin(el), cos(az) * cos(el)) * _orbit.z
		_orbit_cam.look_at_from_position(t.origin + off, t.origin + Vector3(0, 0.05, 0), Vector3.UP)
	if _shot_path != "":
		_frames += 1
		if _frames == 120:
			get_viewport().get_texture().get_image().save_png(_shot_path)
			get_tree().quit()


func _auto_size(dist: float) -> float:
	var d0 := float(view_cfg.start)
	return clampf(pow(maxf(dist, d0) / d0, float(view_cfg.growth)), 1.0, float(view_cfg.max))


func _trim_key(key: Key) -> bool:
	var fn := ""
	var clicks := 0
	match key:
		KEY_LEFT: fn = "aileron"; clicks = -1
		KEY_RIGHT: fn = "aileron"; clicks = 1
		KEY_DOWN: fn = "elevator"; clicks = 1
		KEY_UP: fn = "elevator"; clicks = -1
		KEY_A: fn = "rudder"; clicks = -1
		KEY_D: fn = "rudder"; clicks = 1
		KEY_X:
			radio.clear_trims()
			hud.flash("Trims cleared", 1.5)
			return true
		_:
			return false
	radio.nudge_trim(fn, clicks)
	hud.flash("Trim  aileron %+d%%   elevator %+d%%   rudder %+d%%" % [
		roundi(radio.trim.aileron * 100), roundi(radio.trim.elevator * 100), roundi(radio.trim.rudder * 100)], 1.5)
	if panel.visible:
		panel.rebuild()
	return true


func _set_box(v: bool) -> void:
	box_visible = v
	air_box.set_shown(v)


func _unhandled_input(event: InputEvent) -> void:
	if sim == null:
		return
	if event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP: view.zoom(-2.0)
		elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN: view.zoom(2.0)
	if event is InputEventKey and event.pressed and event.shift_pressed and _trim_key(event.keycode):
		return
	if not (event is InputEventKey and event.pressed and not event.echo):
		return
	if event.keycode == KEY_ESCAPE:
		_escape()
		return
	if menu.visible:
		return
	match event.keycode:
		KEY_C:
			rc.start_calibration()
		KEY_SPACE:
			rc.calibration_next()
		KEY_ENTER, KEY_KP_ENTER, KEY_BACKSPACE:
			sim.autopilot_stop()
			sim.reset_ground()
			hud.flash("Reset on the runway", 2.0)
		KEY_T:
			sim.autopilot_stop()
			sim.reset_air(22.0)
			hud.flash("Reset in the air", 2.0)
		KEY_B:
			_set_box(not box_visible)
			hud.flash("Air box %s" % ("on" if box_visible else "off"), 1.5)
		KEY_R:
			view.recenter()
		KEY_L:
			view.lock_position = not view.lock_position
			hud.flash("Head position %s" % ("locked to the pilot station" if view.lock_position else "free"), 2.0)
		KEY_V:
			const BOOSTS := [AUTO_SIZE, 1.0, 1.5, 2.0, 4.0, 8.0]
			size_boost = BOOSTS[(BOOSTS.find(size_boost) + 1) % BOOSTS.size()]
			view_cfg.auto = size_boost == AUTO_SIZE
			apply_setting("view")
			if size_boost == AUTO_SIZE:
				hud.flash("Size: automatic (true size up to %d m, then grows with distance)" % roundi(float(view_cfg.start)), 2.5)
			else:
				hud.flash("Size x%.1f (1.0 = true scale)" % size_boost, 2.0)
		KEY_F:
			if lens:
				view_cfg.lens = not bool(view_cfg.lens)
				apply_setting("view")
				hud.flash("Foveal lens %s" % ("on" if lens.enabled else "off"), 1.5)
		KEY_Z:
			view.auto_zoom = not view.auto_zoom
			hud.flash("Auto-zoom %s" % ("on" if view.auto_zoom else "off"), 1.5)
		KEY_EQUAL, KEY_KP_ADD:
			view.zoom(-3.0)
		KEY_MINUS, KEY_KP_SUBTRACT:
			view.zoom(3.0)
		KEY_F3:
			hud.flash("Expo %d%% (aileron, elevator, rudder; %s)" % [roundi(radio.cycle_expo()),
				radio.flight.title(radio.condition)], 2.0)
			panel.rebuild()
		KEY_F2:
			var k := WIND_PRESETS.find(float(wind.speed))
			wind.speed = WIND_PRESETS[(k + 1) % WIND_PRESETS.size()]
			apply_setting("wind")
			hud.flash("Wind %.0f m/s from %+.0f°, turbulence ×%.2f, gusts %.2f (Tab: Wind)" % [
				float(wind.speed), float(wind.from_deg), float(wind.turbulence), float(wind.gustiness)], 2.5)
			panel.rebuild()
		KEY_TAB:
			panel.visible = not panel.visible
		KEY_P:
			if sim.autopilot_active():
				sim.autopilot_stop()
				hud.flash("You have control", 2.0)
			else:
				sim.autopilot_start(0.0)
				hud.flash("Autopilot: flying P-27 from the take-off (P or a firm stick input to take over)", 4.0)
		KEY_G:
			view_cfg.distance_gauge = not bool(view_cfg.distance_gauge)
			apply_setting("view")
			hud.flash("Distance gauge %s" % ("on" if view_cfg.distance_gauge else "off"), 1.5)
			panel.rebuild()
		KEY_O:
			view_cfg.overlay = not bool(view_cfg.overlay)
			apply_setting("view")
			hud.flash("Perfect-flight overlay %s" % ("on: [ ] change figure" if view_cfg.overlay else "off"), 2.0)
			panel.rebuild()
		KEY_BRACKETLEFT:
			overlay.step_figure(-1)
		KEY_BRACKETRIGHT:
			overlay.step_figure(1)
		KEY_K:
			if radio_display:
				radio_display.visible = not radio_display.visible
		KEY_1, KEY_2, KEY_3:
			radio.switch_c = event.keycode - KEY_1
			hud.flash("Switch C, position %d: %s" % [radio.switch_c + 1, radio.flight.title(radio.flight.on_switch(radio.switch_c))], 1.5)
		KEY_4:
			radio.armed = not radio.armed
			radio.save()
			panel.rebuild()
			hud.flash("Stick conditions %s" % ("armed: the sticks can switch them on" if radio.armed else "off"), 2.0)
		KEY_I:
			radio.idle_up = not radio.idle_up
			hud.flash("Idle up %s" % ("ON" if radio.idle_up else "off"), 1.5)
		KEY_F5:
			_toggle_recording()
		KEY_H, KEY_F1:
			hud.show_help = not hud.show_help


func _toggle_recording() -> void:
	if sim.is_recording():
		sim.stop_recording()
		hud.flash("Telemetry saved:\n%s" % _record_path, 5.0)
		return
	var dir := "user://flights"
	DirAccess.make_dir_recursive_absolute(dir)
	var stamp := Time.get_datetime_string_from_system().replace(":", "-")
	_record_path = ProjectSettings.globalize_path("%s/flight_%s.csv" % [dir, stamp])
	if sim.start_recording(_record_path):
		hud.flash("Recording telemetry (100 Hz)", 2.0)
	else:
		hud.flash("Could not open %s" % _record_path, 4.0)


func _load_setup() -> void:
	var cfg := ConfigFile.new()
	cfg.load(SETUP_PATH)
	motor = _merged("motor", cfg)
	wind = _merged("wind", cfg)
	view_cfg = _merged("view", cfg)
	for old in [[50.0, 0.6, 3.0], [50.0, 0.84, 4.0]]:
		if is_equal_approx(float(view_cfg.start), old[0]) and is_equal_approx(float(view_cfg.growth), old[1]) \
				and is_equal_approx(float(view_cfg.max), old[2]):
			for k in ["start", "growth", "max"]:
				view_cfg[k] = DEFAULTS.view[k]
			break
	var saved := _merged("airplane", cfg)
	airplane_key = String(saved.key)
	cg_offsets = saved.cg_mm
	size_boost = AUTO_SIZE if bool(view_cfg.auto) else 1.0


func _merged(section: String, cfg: ConfigFile) -> Dictionary:
	var d: Dictionary = DEFAULTS[section].duplicate(true)
	var saved = cfg.get_value(section, "values", {})
	if saved is Dictionary:
		for k in d:
			if saved.has(k):
				d[k] = saved[k]
	return d


func apply_setting(section: String, save := true) -> void:
	match section:
		"motor":
			sim.set_motor(motor)
			radio.governor = bool(motor.governor)
			radio.max_rpm = float(motor.max_rpm)
		"airplane":
			sim.set_cg_offset(cg_mm)
			aircraft.place(sim.get_airplane())
		"wind":
			sim.set_wind_config(wind)
		"view":
			if overlay:
				overlay.visible = bool(view_cfg.overlay)
			if distance_gauge:
				distance_gauge.visible = bool(view_cfg.distance_gauge)
			if lens:
				lens.enabled = bool(view_cfg.lens)
			if bool(view_cfg.auto):
				size_boost = AUTO_SIZE
			elif size_boost == AUTO_SIZE:
				size_boost = 1.0
	if not save:
		return
	var cfg := ConfigFile.new()
	cfg.load(SETUP_PATH)
	var values: Dictionary = {"key": airplane_key, "cg_mm": cg_offsets} if section == "airplane" else \
		{"motor": motor, "wind": wind, "view": view_cfg}[section]
	cfg.set_value(section, "values", values)
	cfg.save(SETUP_PATH)


func reset_setting(section: String) -> void:
	var d: Dictionary = DEFAULTS[section].duplicate(true)
	match section:
		"motor": motor = d
		"wind": wind = d; wind.speed = 0.0
		"view": view_cfg = d
		"airplane": cg_mm = 0.0
	apply_setting(section)


const LEFT_ON := 6.0
var _left_on := 0.0

func _watch_condition(delta: float) -> void:
	var title := radio.flight.title(radio.condition)
	if not radio.enabled or radio.condition == 0 or radio.flight.by_sticks or title in ["Landing", "Take-off", "Wind"]:
		_left_on = 0.0
	elif radio.out_throttle > 0.5 and delta > 0.0:
		if _left_on <= LEFT_ON and _left_on + delta > LEFT_ON:
			hud.flash("%s is still switched on" % title, 3.0)
		_left_on += delta


func _update_radio_display(ap_on: bool, apc: Vector4) -> void:
	if radio_display == null:
		return
	radio_display.trims = Vector3(radio.trim.aileron, radio.trim.elevator, radio.trim.rudder)
	radio_display.condition = radio.flight.title(radio.condition) if radio.enabled else "own radio"
	radio_display.by_sticks = radio.flight.by_sticks and radio.enabled
	radio_display.marks = radio.flight.marks() if radio.enabled and radio.armed and not ap_on else []
	radio_display.idle_up = radio.idle_up and radio.enabled
	if ap_on:
		radio_display.pilot = "Autopilot"
		radio_display.aileron = apc.x
		radio_display.elevator = apc.y
		radio_display.rudder = apc.z
		radio_display.throttle = apc.w
		var f := int(_ap_status.figure)
		var nf := int(_ap_status.next)
		var ph := String(_ap_status.phase)
		radio_display.note = ("Figure %d%s" % [f, "" if ph == "figure" else " · " + ph]) if f > 0 else \
			("Next: figure %d" % nf if nf > 0 else String(_ap_status.phase))
	else:
		radio_display.pilot = "You" if radio.enabled else "Your radio"
		radio_display.aileron = rc.aileron
		radio_display.elevator = rc.elevator
		radio_display.rudder = rc.rudder
		radio_display.throttle = rc.throttle
		radio_display.note = ""


func _escape() -> void:
	if rc.calibrating:
		rc.cancel_calibration()
	elif hud.show_help:
		hud.show_help = false
	elif panel.visible:
		panel.visible = false
	elif menu.visible:
		if menu.in_flight:
			menu.close()
	else:
		menu.open(true)


func on_menu(opened: bool, from_flight: bool) -> void:
	hud.hidden = opened
	if distance_gauge:
		distance_gauge.modulate.a = 0.0 if opened else 1.0
	if from_flight and not sim.autopilot_active():
		paused = opened


func _end_attract() -> void:
	if _attract:
		_attract = false
		sim.autopilot_stop()
	paused = false


func menu_fly(in_air: bool) -> void:
	_end_attract()
	sim.autopilot_stop()
	if in_air:
		sim.reset_air(22.0)
		hud.flash("In the air: left of the box, 60 m, 22 m/s", 3.0)
	else:
		sim.reset_ground()
		hud.flash("On the runway. Throttle up to take off." if not rc.using_keyboard else
			"On the runway. Keyboard: W/S throttle, arrows and A/D to fly.", 4.0)


func menu_watch() -> void:
	_end_attract()
	sim.autopilot_start(0.0)
	hud.flash("The autopilot flies P-27 from the take-off. P or a firm stick input takes over.", 4.0)


func menu_setup() -> void:
	panel.visible = true


func menu_calibrate() -> void:
	_end_attract()
	sim.autopilot_stop()
	sim.reset_ground()
	rc.start_calibration()


func menu_keys() -> void:
	hud.show_help = true


func _on_calibration_message(m: String) -> void:
	if rc.calibrating:
		var step: int = rc._cal_step + 2
		hud.prompt("Calibrate transmitter · step %d of %d" % [step, 1 + RcInput.FUNCTIONS.size() + RcInput.SWITCHES.size()], m)
	else:
		hud.clear_prompt()
		hud.flash(m, 4.0)


func _calling() -> Dictionary:
	var f := int(_ap_status.figure)
	var n := int(_ap_status.next)
	var ph := String(_ap_status.phase)
	var card := {"title": "AUTOPILOT · P-27", "line": "Landing"}
	if f > 0:
		card.line = "Figure %d of %d" % [f, int(_ap_status.figures)]
		card.name = String(_ap_status.name)
	elif ph != "landing" and ph != "landed" and n > 0:
		card.line = ("Take-off, next: figure %d" if ph == "take-off" else "Next: figure %d") % n
		card.name = String(_ap_status.next_name)
	return card


func menu_learn() -> void:
	_end_attract()
	sim.autopilot_stop()
	sim.reset_air(22.0)
	view_cfg.overlay = true
	apply_setting("view")
	overlay.figure = 1
	hud.flash("Perfect-flight overlay: follow the ghost through each figure. [ ] change figure.", 5.0)
