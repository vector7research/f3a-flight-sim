## The built-in transmitter: conditions, idle up, mixes and trims between the sticks and the flight model
class_name Radio
extends RefCounted

const PATH := "user://setup.cfg"
const VERSION := 3
const CHANNELS := ["aileron", "elevator", "rudder"]

var enabled := true
var flight := FlightConditions.new()
var switch_c := 0
var armed := true          # stick conditions may come on
var idle_up := false
var governor := true       # ESC mode (also stored on the sim side)
var max_rpm := 4300.0      # governor: rpm at full stick

var conditions: Array:
	get: return flight.list
var condition: int:        # the active one
	get: return flight.active
var idle_up_rpm := 1400.0
var idle_up_pct := 25.0
var trim := {"aileron": 0.0, "elevator": 0.0, "rudder": 0.0}   # fraction of full throw
const TRIM_STEP := 0.01
const TRIM_MAX := 0.25

var out_aileron := 0.0
var out_elevator := 0.0
var out_rudder := 0.0
var out_throttle := 0.0
var out_flap := 0.0


func cond() -> Dictionary:
	return flight.list[flight.active]


func process(ail: float, ele: float, rud: float, thr: float, dt: float) -> void:
	if not enabled:
		out_aileron = ail
		out_elevator = ele
		out_rudder = rud
		out_throttle = thr
		out_flap = 0.0
		return
	flight.update(Vector4(ail, ele, rud, thr), switch_c, idle_up, armed, dt)
	var a := 0.0
	var e := 0.0
	var r := 0.0
	var t := 0.0
	var f := 0.0
	var w := flight.weights
	for i in flight.list.size():
		if w.aileron[i] + w.elevator[i] + w.rudder[i] + w.throttle[i] <= 0.0:
			continue
		var o := _through(flight.list[i], ail, ele, rud, thr)
		a += w.aileron[i] * o[0]
		e += w.elevator[i] * o[1]
		r += w.rudder[i] * o[2]
		t += w.throttle[i] * o[3]
		f += w.aileron[i] * o[4]
	out_aileron = clampf(a + trim.aileron, -1.0, 1.0)
	out_elevator = clampf(e + trim.elevator, -1.0, 1.0)
	out_rudder = clampf(r + trim.rudder, -1.0, 1.0)
	out_throttle = t
	out_flap = clampf(f, -1.0, 1.0)


func _through(c: Dictionary, ail: float, ele: float, rud: float, thr: float) -> Array:
	var a: float = _expo(ail, c.expo.aileron) * c.rate.aileron / 100.0
	var e: float = _expo(ele, c.expo.elevator) * c.rate.elevator / 100.0
	var r: float = _expo(rud, c.expo.rudder) * c.rate.rudder / 100.0
	var mix: Dictionary = c.mix
	var ma: float = a + r * (mix.rud_ail_right if r > 0.0 else mix.rud_ail_left) / 100.0
	var me: float = e + absf(r) * (mix.rud_ele_right if r > 0.0 else mix.rud_ele_left) / 100.0
	me += mix.thr_ele / 100.0 * clampf(1.0 - thr / 0.5, 0.0, 1.0)
	var mr: float = r + a * mix.ail_rud / 100.0
	return [ma, me, mr, throttle_curve(thr, c), e * float(c.ele_flap) / 100.0]


func throttle_curve(thr: float, c := cond()) -> float:
	var pts: Array = c.curve_rpm if governor else c.curve_pct
	var low := float(pts[0])
	if idle_up:
		low = maxf(low, idle_up_rpm if governor else idle_up_pct)
	var v := lerpf(low, float(pts[1]), thr / 0.5) if thr < 0.5 else lerpf(float(pts[1]), float(pts[2]), (thr - 0.5) / 0.5)
	return clampf(v / max_rpm if governor else v / 100.0, 0.0, 1.0)


func edit(i: int, section: String, key, value: float, group := false) -> void:
	for k in (range(flight.list.size()) if group else [i]):
		if key == null:
			flight.list[k][section] = value
		else:
			flight.list[k][section][key] = value
	save()


func _expo(x: float, pct: float) -> float:
	var e: float = pct / 100.0
	return e * x * x * x + (1.0 - e) * x


func cycle_expo() -> float:
	const STEPS := [0.0, 30.0, 60.0, 80.0]
	var c := cond()
	var i := STEPS.find(float(c.expo.aileron))
	var v: float = STEPS[(i + 1) % STEPS.size()]
	for ch in CHANNELS:
		c.expo[ch] = v
	save()
	return v


func nudge_trim(fn: String, clicks: int) -> float:
	trim[fn] = clampf(snappedf(trim[fn] + clicks * TRIM_STEP, TRIM_STEP), -TRIM_MAX, TRIM_MAX)
	save()
	return trim[fn]


func clear_trims() -> void:
	for fn in trim:
		trim[fn] = 0.0
	save()


func reset_section(section: String) -> void:
	match section:
		"sticks":
			var d := FlightConditions.defaults()
			for c in flight.list:
				var from: Dictionary = d[0]
				for x in d:
					if x.name == c.name:
						from = x
				for k in ["rate", "expo", "ele_flap", "curve_rpm", "curve_pct"]:
					c[k] = from[k].duplicate(true) if from[k] is Array or from[k] is Dictionary else from[k]
			idle_up_rpm = 1400.0
			idle_up_pct = 25.0
			for fn in trim:
				trim[fn] = 0.0
		"conditions":
			flight.set_list(FlightConditions.defaults())
			armed = true
		"mixes":
			for c in flight.list:
				for k in c.mix:
					c.mix[k] = 0.0
	save()


func save() -> void:
	var cfg := ConfigFile.new()
	cfg.load(PATH)
	cfg.set_value("radio", "version", VERSION)
	cfg.set_value("radio", "enabled", enabled)
	cfg.set_value("radio", "conditions", flight.list)
	cfg.set_value("radio", "sticks_armed", armed)
	cfg.set_value("radio", "idle_up_rpm", idle_up_rpm)
	cfg.set_value("radio", "idle_up_pct", idle_up_pct)
	if cfg.has_section_key("radio", "mix"):
		cfg.erase_section_key("radio", "mix")
	cfg.set_value("radio", "trim", trim)
	cfg.save(PATH)


func load_setup() -> void:
	var cfg := ConfigFile.new()
	if cfg.load(PATH) != OK:
		_migrate_old_controls()
		return
	enabled = bool(cfg.get_value("radio", "enabled", true))
	armed = bool(cfg.get_value("radio", "sticks_armed", true))
	var cs = cfg.get_value("radio", "conditions", [])
	var version := int(cfg.get_value("radio", "version", 1))
	if cs is Array and not cs.is_empty():
		flight.set_list(cs if version >= 3 else _from_three(cs, version, cfg.get_value("radio", "mix", {})))
	idle_up_rpm = float(cfg.get_value("radio", "idle_up_rpm", idle_up_rpm))
	idle_up_pct = float(cfg.get_value("radio", "idle_up_pct", idle_up_pct))
	var t = cfg.get_value("radio", "trim", {})
	if t is Dictionary:
		for k in trim:
			trim[k] = float(t.get(k, 0.0))


func _from_three(old: Array, version: int, mix) -> Array:
	var d := FlightConditions.defaults()
	var names := ["Normal", "Spin", "Landing"]
	for c in d:
		var i := names.find(c.name)
		var from = old[i] if i >= 0 and i < old.size() else old[0]
		var keys: Array = ["curve_rpm", "curve_pct"]
		if i >= 0:
			keys.append("expo")
			if version >= 2:
				keys.append_array(["rate", "ele_flap"])
		for k in keys:
			if from is Dictionary and from.has(k):
				c[k] = from[k].duplicate(true) if from[k] is Array or from[k] is Dictionary else from[k]
		if mix is Dictionary:
			for k in c.mix:
				c.mix[k] = float(mix.get(k, 0.0))
	return d


func _migrate_old_controls() -> void:
	var old := ConfigFile.new()
	if old.load("user://controls.cfg") != OK:
		return
	for fn in trim:
		trim[fn] = float(old.get_value("trim", fn, 0.0))
	var e: float = float(old.get_value("rates", "expo", 0.6)) * 100.0
	for c in conditions:
		for ch in CHANNELS:
			c.expo[ch] = e
