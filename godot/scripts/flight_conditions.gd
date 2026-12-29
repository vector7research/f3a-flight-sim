## Flight conditions: switched on by a switch, by the sticks, or by both; the last one that is on wins
class_name FlightConditions
extends RefCounted

const MAX := 8
const STICKS := ["aileron", "elevator", "rudder", "throttle"]
const NAMES := ["Normal", "Snap", "Snap up", "Snap down", "Spin", "Landing", "Take-off", "Stall turn",
	"Knife edge", "Slow roll", "Rolling", "Wind", "Extra 1", "Extra 2"]
const SWITCHES := {"none": "None", "c1": "Switch C, position 1", "c2": "Switch C, position 2",
	"c3": "Switch C, position 3", "idle_up": "Idle-up switch"}
const MODES := {"off": "Not used", "high": "High side", "low": "Low side", "either": "Either side", "centre": "Near centre"}
const LOGIC := {"and": "All of them (AND)", "or": "Any of them (OR)", "xor": "Only one (EX-OR)"}
const JOIN := {"or": "Either one", "and": "Both (the switch arms the sticks)"}
const RELEASE := 8.0

var list: Array = []       # lowest priority first
var active := 0
var by_sticks := false
var weights := {}
var last_stick := ""
var last_time := 0.0
var last_age := 1e9

var _held: Array = []      # per condition: stick -> it is past its point


func _init(conditions := []) -> void:
	set_list(conditions if not conditions.is_empty() else defaults())


static func defaults() -> Array:
	var normal := blank("Normal")
	var stall := copy_of(normal, "Stall turn")
	stall.use = false
	stall.expo.rudder = 30.0
	stall.sticks = {"rudder": ["either", 90.0], "throttle": ["low", 50.0]}
	var snap := copy_of(normal, "Snap")
	snap.rate = {"aileron": 90.0, "elevator": 30.0, "rudder": 100.0}
	snap.expo = {"aileron": 40.0, "elevator": 40.0, "rudder": 30.0}
	snap.ele_flap = 100.0
	snap.sticks = {"aileron": ["either", 90.0], "elevator": ["either", 90.0]}
	snap.delay = _delays(0.0, 0.0, 0.0, 0.0)
	var spin := copy_of(normal, "Spin")
	spin.rate = {"aileron": 100.0, "elevator": 100.0, "rudder": 100.0}
	spin.expo = {"aileron": 40.0, "elevator": 40.0, "rudder": 30.0}
	spin.ele_flap = 100.0
	spin.curve_rpm = [300.0, 3200.0, 4300.0]
	spin.switch = "c2"
	spin.sticks = {"aileron": ["centre", 50.0], "elevator": ["high", 90.0], "rudder": ["either", 90.0], "throttle": ["low", 10.0]}
	var landing := copy_of(normal, "Landing")
	landing.rate.elevator = 50.0
	landing.expo.rudder = 50.0
	landing.switch = "c3"
	landing.delay = _delays(0.5, 0.5, 0.5, 0.5)
	return [normal, stall, snap, spin, landing]


static func blank(title: String) -> Dictionary:
	return {"name": title, "use": true, "switch": "none", "sticks": {}, "logic": "and", "join": "or",
		"delay": _delays(0.1, 0.2, 0.1, 0.2),
		"rate": {"aileron": 75.0, "elevator": 40.0, "rudder": 100.0},
		"expo": {"aileron": 60.0, "elevator": 60.0, "rudder": 60.0}, "ele_flap": 0.0,
		"curve_rpm": [150.0, 3200.0, 4300.0], "curve_pct": [0.0, 55.0, 100.0],
		"mix": {"rud_ail_left": 0.0, "rud_ail_right": 0.0,
			"rud_ele_left": 0.0, "rud_ele_right": 0.0,
			"ail_rud": 0.0,
			"thr_ele": 0.0}}


static func _delays(a: float, e: float, r: float, t: float) -> Dictionary:
	return {"aileron": a, "elevator": e, "rudder": r, "throttle": t}


static func copy_of(c: Dictionary, title: String) -> Dictionary:
	var n := c.duplicate(true)
	n.merge({"name": title, "use": true, "switch": "none", "sticks": {}, "logic": "and", "join": "or"}, true)
	return n


func set_list(conditions: Array) -> void:
	list = []
	for saved in conditions.slice(0, MAX):
		var c := blank("Normal")
		if saved is Dictionary:
			for k in c:
				if saved.has(k) and typeof(saved[k]) == typeof(c[k]):
					if c[k] is Dictionary and k != "sticks":
						for kk in c[k]:
							c[k][kk] = float(saved[k].get(kk, c[k][kk]))
					else:
						c[k] = saved[k].duplicate(true) if saved[k] is Array or saved[k] is Dictionary else saved[k]
		for s in c.sticks.keys():
			if not (s in STICKS and c.sticks[s] is Array and c.sticks[s].size() == 2 and c.sticks[s][0] in MODES):
				c.sticks.erase(s)
		if not c.switch in SWITCHES: c.switch = "none"
		if not c.logic in LOGIC: c.logic = "and"
		if not c.join in JOIN: c.join = "or"
		list.append(c)
	if list.is_empty():
		list = defaults()
	_restart()


func _restart() -> void:
	_held = list.map(func(_c): return {})
	active = 0
	by_sticks = false
	for ch in STICKS:
		weights[ch] = list.map(func(_c): return 0.0)
		weights[ch][0] = 1.0


func title(i: int) -> String:
	return String(list[clampi(i, 0, list.size() - 1)].name)


func find(name: String) -> int:
	for i in list.size():
		if list[i].name == name:
			return i
	return -1


func update(sticks: Vector4, switch_c: int, idle_up: bool, armed: bool, dt: float) -> void:
	var was := active
	var was_by := by_sticks
	active = 0
	by_sticks = false
	for i in range(1, list.size()):
		var on := switched(i, switch_c, idle_up)
		var st := _sticks_on(i, sticks) and armed
		if not list[i].use:
			continue
		if has_switch(i) and has_sticks(i) and list[i].join == "and":
			on = on and st
			st = on
		if on or st:
			active = i
			by_sticks = st and (not on or list[i].join == "and")
	last_age += dt
	if by_sticks:
		last_time = last_time + dt if was == active and was_by else 0.0
		last_stick = title(active)
		last_age = 0.0
	for ch in STICKS:
		_blend(weights[ch], float(list[active].delay[ch]), dt)


func has_switch(i: int) -> bool:
	return list[i].switch != "none"


func has_sticks(i: int) -> bool:
	return list[i].sticks.values().any(func(s): return s[0] != "off")


func on_switch(position: int) -> int:
	for i in range(list.size() - 1, 0, -1):
		if list[i].use and switched(i, position, false) and not (list[i].join == "and" and has_sticks(i)):
			return i
	return 0


func switched(i: int, switch_c: int, idle_up: bool) -> bool:
	match String(list[i].switch):
		"c1": return switch_c == 0
		"c2": return switch_c == 1
		"c3": return switch_c == 2
		"idle_up": return idle_up
	return false


func held(i: int, stick: String) -> bool:
	return bool(_held[i].get(stick, false))


func marks() -> Array:
	var out := []
	for i in range(1, list.size()):
		if not list[i].use:
			continue
		for s in STICKS:
			var v: Array = list[i].sticks.get(s, ["off", 0.0])
			var at := float(v[1]) / 100.0
			var on := held(i, s)
			match String(v[0]):
				"high": out.append([s, at, on])
				"low": out.append([s, at if s == "throttle" else -at, on])
				"either": out.append_array([[s, at, on], [s, -at, on]])
				"centre": out.append_array([[s, 0.5 + at / 2, on], [s, 0.5 - at / 2, on]] if s == "throttle" else [[s, at, on], [s, -at, on]])
	return out


func _sticks_on(i: int, sticks: Vector4) -> bool:
	var used := 0
	var on := 0
	for k in STICKS.size():
		var s: Array = list[i].sticks.get(STICKS[k], ["off", 0.0])
		if s[0] == "off":
			_held[i].erase(STICKS[k])
			continue
		used += 1
		var past := _past(s[0], float(s[1]), sticks[k] * 100.0, held(i, STICKS[k]), k == 3)
		_held[i][STICKS[k]] = past
		on += int(past)
	if used == 0:
		return false
	match String(list[i].logic):
		"or": return on > 0
		"xor": return on == 1
	return on == used


static func _past(mode: String, at: float, v: float, was_on: bool, is_throttle: bool) -> bool:
	var slack := RELEASE if was_on else 0.0
	match mode:
		"high": return v >= at - slack
		"low": return v <= at + slack if is_throttle else v <= -(at - slack)
		"either": return absf(v) >= at - slack
		"centre": return absf(v - 50.0) * 2.0 <= at + slack if is_throttle else absf(v) <= at + slack
	return false


func _blend(w: Array, delay: float, dt: float) -> void:
	var now: float = w[active]
	var next := 1.0 if delay <= 0.0 else minf(now + dt / delay, 1.0)
	var rest := (1.0 - next) / (1.0 - now) if now < 1.0 else 0.0
	for i in w.size():
		w[i] = next if i == active else w[i] * rest


func add(from := 0) -> int:
	if list.size() >= MAX:
		return -1
	var used := list.map(func(c): return c.name)
	var free := NAMES.filter(func(n): return not n in used)
	list.append(copy_of(list[from], free[0]))
	_restart()
	return list.size() - 1


func copy_into(from: int, to: int) -> void:
	for k in ["rate", "expo", "ele_flap", "curve_rpm", "curve_pct", "mix", "delay"]:
		var v = list[from][k]
		list[to][k] = v.duplicate(true) if v is Array or v is Dictionary else v


func remove(i: int) -> void:
	if i > 0:
		list.remove_at(i)
		_restart()


func move(i: int, by: int) -> int:
	var j := i + by
	if i < 1 or j < 1 or j >= list.size():
		return i
	var c = list[i]
	list[i] = list[j]
	list[j] = c
	_restart()
	return j


func trigger_text(i: int) -> String:
	if i == 0:
		return "Always on"
	var parts := []
	for s in STICKS:
		var v: Array = list[i].sticks.get(s, ["off", 0.0])
		if v[0] == "off":
			continue
		var at := roundi(float(v[1]))
		var side: String = {"aileron": ["right", "left"], "elevator": ["up", "down"], "rudder": ["right", "left"],
			"throttle": ["above", "below"]}[s][0 if v[0] == "high" else 1]
		match String(v[0]):
			"either": parts.append("%s %d%%" % [s, at])
			"centre": parts.append("%s within %d%%" % [s, at])
			_: parts.append("%s %s %d%%" % [s, side, at])
	var glue: String = {"and": " + ", "or": " or ", "xor": " or only "}[list[i].logic]
	var text := glue.join(parts)
	if has_switch(i):
		var sw := {"c1": "Switch C-1", "c2": "Switch C-2", "c3": "Switch C-3", "idle_up": "Idle-up switch"}[list[i].switch] as String
		text = sw if text == "" else "%s %s %s" % [sw, "with" if list[i].join == "and" else "or", text]
	return text.substr(0, 1).to_upper() + text.substr(1) if text != "" else "Nothing switches it on"
