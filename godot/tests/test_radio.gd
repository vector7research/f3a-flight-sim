## Checks the radio, and flies snaps and spins through it on every airplane
extends SceneTree

var checks := 0
var failed := 0


func ok(cond: bool, what: String) -> void:
	checks += 1
	if not cond:
		failed += 1
		print("FAILED: ", what)


func near(a: float, b: float, tol: float, what: String) -> void:
	ok(absf(a - b) <= tol, "%s: %.4f, expected %.4f" % [what, a, b])


func _init() -> void:
	DirAccess.remove_absolute(ProjectSettings.globalize_path(Radio.PATH))
	_logic()
	_blending()
	_editing()
	_saving()
	_old_setups()
	ok(ClassDB.class_exists("F3ASim"), "the flight model is built (see README)")
	if ClassDB.class_exists("F3ASim"):
		_flying()
	DirAccess.remove_absolute(ProjectSettings.globalize_path(Radio.PATH))
	print("%d radio checks, %d failed" % [checks, failed])
	quit(1 if failed else 0)


func on(f: FlightConditions, s: Vector4, sw := 0, armed := true, idle_up := false) -> String:
	f.update(s, sw, idle_up, armed, 0.02)
	return f.title(f.active)


func _logic() -> void:
	var f := FlightConditions.new()
	ok(on(f, Vector4(0, 0, 0, 0.6)) == "Normal", "centred sticks are Normal")
	ok(on(f, Vector4(0.89, 1, 0, 0.6)) == "Normal", "aileron short of its point: no snap")
	ok(on(f, Vector4(0.91, 0.91, 0, 0.6)) == "Snap" and f.by_sticks, "aileron and elevator past 90%: snap")
	ok(on(f, Vector4(0.83, 0.83, 0, 0.6)) == "Snap", "it holds until 8% below the point")
	ok(on(f, Vector4(0.81, 0.91, 0, 0.6)) == "Normal", "and ends past that")
	ok(on(f, Vector4(0.85, 1, 0, 0.6)) == "Normal", "and needs the full point to come on again")
	for s in [Vector4(-1, 1, 1, 0.5), Vector4(1, -1, -1, 0.5), Vector4(-1, -1, 1, 0.5)]:
		ok(on(f, s) == "Snap", "snap on every side, pulled and pushed")
		on(f, Vector4.ZERO)
	ok(on(f, Vector4(1, 1, 1, 0.6), 0, false) == "Normal", "not armed: the sticks switch nothing")
	ok(on(f, Vector4(0, 0, 0, 0.6), 1) == "Spin" and not f.by_sticks, "switch C middle: spin")
	ok(on(f, Vector4(0, 0, 0, 0.6), 1, false) == "Spin", "a switch works with the sticks not armed")
	ok(on(f, Vector4(1, 1, 1, 0.6), 1) == "Spin", "spin has priority over snap")
	ok(on(f, Vector4(0, 1, 1, 0.0)) == "Spin" and f.by_sticks, "idle, full up and full rudder: spin")
	on(f, Vector4.ZERO)
	ok(on(f, Vector4(0, 1, 1, 0.3)) == "Normal", "not with power on")
	ok(on(f, Vector4(0, -1, 1, 0.0)) == "Normal", "not with full down (one side only)")
	ok(on(f, Vector4(1, 1, 1, 0.6), 2) == "Landing", "landing has priority over all")
	var st := f.find("Stall turn")
	ok(on(f, Vector4(0, 0, 1, 0.3)) == "Normal", "stall turn is not in use")
	f.list[st].use = true
	ok(on(f, Vector4(0, 0, 1, 0.3)) == "Stall turn", "in use, full rudder with low power: stall turn")
	ok(on(f, Vector4(0, 0, 1, 0.8)) == "Normal", "not with power on")
	var c: Dictionary = f.list[f.find("Snap")]
	c.logic = "or"
	ok(on(f, Vector4(1, 0, 0, 0.8)) == "Snap", "OR: one stick is enough")
	c.logic = "xor"
	ok(on(f, Vector4(1, 0, 0, 0.8)) == "Snap", "EX-OR: one stick")
	ok(on(f, Vector4(1, 1, 0, 0.8)) == "Normal", "EX-OR: not both")
	c.logic = "and"
	c.switch = "idle_up"
	c.join = "and"
	ok(on(f, Vector4(1, 1, 0, 0.8)) == "Normal", "armed by a switch: not without it")
	ok(on(f, Vector4(1, 1, 0, 0.8), 0, true, true) == "Snap" and f.by_sticks, "with it: snap")
	ok(on(f, Vector4(0, 0, 0, 0.8), 0, true, true) == "Normal", "the switch alone does nothing")
	c.sticks = {"throttle": ["centre", 20.0]}
	c.switch = "none"
	ok(on(f, Vector4(0, 0, 0, 0.55)) == "Snap" and on(f, Vector4(0, 0, 0, 0.8)) == "Normal", "throttle near the middle")
	ok(on(f, Vector4(0, 0, 0, 0.8), 0) == "Normal", "a condition with no switch and no sticks held stays off")
	c.sticks = {}
	ok(on(f, Vector4(1, 1, 1, 1)) == "Normal", "nothing switches it on: never on")


func _blending() -> void:
	var r := Radio.new()
	r.process(0, 1, 0, 0.6, 0.02)
	near(r.out_elevator, 0.40, 1e-6, "Normal elevator 40%")
	r.switch_c = 1
	var last := r.out_elevator
	var most := 0.0
	for i in 20:
		r.process(0, 1, 0, 0.6, 0.02)
		most = maxf(most, absf(r.out_elevator - last))
		last = r.out_elevator
	near(r.out_elevator, 1.0, 1e-6, "Spin elevator 100%")
	near(r.out_flap, 1.0, 1e-6, "Spin flaps follow the elevator")
	near(most, 0.06, 0.001, "over its 0.2 s: 6% of the throw in each 20 ms")
	r.flight.list[r.flight.find("Spin")].delay.elevator = 0.0
	r.switch_c = 0
	for i in 20: r.process(0, 1, 0, 0.6, 0.02)
	r.switch_c = 1
	r.process(0, 1, 0, 0.6, 0.02)
	near(r.out_elevator, 1.0, 1e-6, "no delay: at once")
	seed(1)
	for i in 400:
		r.switch_c = randi() % 3
		for k in randi() % 6:
			r.process(0.3, 1, 0.5, 0.6, 0.02)
			for ch in FlightConditions.STICKS:
				var sum := 0.0
				for x in r.flight.weights[ch]: sum += x
				near(sum, 1.0, 1e-6, "weights add up")
			ok(r.out_elevator >= 0.40 - 1e-6 and r.out_elevator <= 1.0 + 1e-6, "elevator between Normal and Spin")
	r = Radio.new()
	r.edit(0, "mix", "rud_ele_right", 10.0)
	r.process(0, 0, 1, 0.6, 0.02)
	near(r.out_elevator, 0.10, 1e-6, "Normal's mix")
	r.switch_c = 2
	for i in 60: r.process(0, 0, 1, 0.6, 0.02)
	near(r.out_elevator, 0.0, 1e-6, "not in Landing")
	r.edit(0, "mix", "rud_ele_right", 10.0, true)
	r.process(0, 0, 1, 0.6, 0.02)
	near(r.out_elevator, 0.10, 1e-6, "Group: every condition")
	r.enabled = false
	r.process(1, -1, 0.5, 0.3, 0.02)
	ok(r.out_aileron == 1 and r.out_elevator == -1 and r.out_rudder == 0.5 and is_equal_approx(r.out_throttle, 0.3) and r.out_flap == 0,
		"radio off: straight through")
	r = Radio.new()
	for i in 200:
		var s := Vector4(randf_range(-0.89, 0.89), randf_range(-0.89, 0.89), randf_range(-0.89, 0.89), randf_range(0.2, 1))
		r.process(s.x, s.y, s.z, s.w, 0.02)
		near(r.out_aileron, 0.75 * (0.4 * s.x + 0.6 * s.x ** 3), 1e-5, "aileron as before")
		near(r.out_elevator, 0.40 * (0.4 * s.y + 0.6 * s.y ** 3), 1e-5, "elevator as before")
		near(r.out_rudder, 0.4 * s.z + 0.6 * s.z ** 3, 1e-5, "rudder as before")


func _editing() -> void:
	var f := FlightConditions.new()
	var n := f.list.size()
	var i := f.add(f.find("Spin"))
	ok(i == n and f.list[i].rate.elevator == 100.0 and not f.has_switch(i) and not f.has_sticks(i), "a copy takes the settings, not the switch")
	ok(f.title(i) != "Spin", "under another name")
	ok(f.move(i, -1) == n - 1 and f.title(n) == "Landing", "it moves down in priority")
	ok(f.move(0, 1) == 0 and f.move(1, -1) == 1 and f.title(0) == "Normal", "Normal stays first")
	while f.list.size() < FlightConditions.MAX: f.add()
	ok(f.add() == -1, "eight at most")
	f.remove(0)
	ok(f.list.size() == FlightConditions.MAX and f.title(0) == "Normal", "Normal can't be removed")
	while f.list.size() > 1: f.remove(1)
	ok(on(f, Vector4(1, 1, 1, 0), 2) == "Normal", "with Normal alone, every switch is Normal")
	var titles := FlightConditions.new()
	print("  ", titles.list.map(func(c): return "%s: %s" % [c.name, titles.trigger_text(titles.list.find(c))]))


func _saving() -> void:
	var r := Radio.new()
	r.flight.list[2].sticks.aileron = ["high", 77.0]
	r.flight.add(4)
	r.armed = false
	r.edit(1, "rate", "rudder", 55.0)
	var b := Radio.new()
	b.load_setup()
	ok(b.flight.list == r.flight.list and not b.armed, "a saved setup comes back the same")
	b.flight.set_list([{"name": "Normal", "rate": {"aileron": 10}}, {"name": "X", "sticks": {"nose": ["high", 1], "aileron": 3}, "switch": "zz"}, 7])
	ok(b.flight.list.size() == 3 and b.flight.list[0].rate.aileron == 10.0 and b.flight.list[0].rate.rudder == 100.0
		and b.flight.list[1].sticks.is_empty() and b.flight.list[1].switch == "none", "a damaged setup falls back")
	b.process(1, 1, 1, 1, 0.02)


func _old_setups() -> void:
	var three := []
	for k in 3:
		three.append({"rate": {"aileron": 70.0 + k, "elevator": 41.0 + k, "rudder": 90.0 + k}, "expo": {"aileron": 21.0 + k, "elevator": 22.0, "rudder": 23.0},
			"ele_flap": 10.0 * k, "curve_rpm": [100.0 + k, 3000.0, 4200.0], "curve_pct": [1.0, 50.0, 99.0]})
	for version in [1, 2]:
		var cfg := ConfigFile.new()
		cfg.set_value("radio", "version", version)
		cfg.set_value("radio", "conditions", three)
		cfg.set_value("radio", "mix", {"rud_ele_left": 3.0, "rud_ele_right": 4.0, "thr_ele": -2.0})
		cfg.save(Radio.PATH)
		var r := Radio.new()
		r.load_setup()
		var f := r.flight
		ok(f.list.size() == 5, "old setup: the stick conditions are added")
		for k in 3:
			var c: Dictionary = f.list[f.find(["Normal", "Spin", "Landing"][k])]
			ok(c.expo.aileron == 21.0 + k and c.curve_rpm[0] == 100.0 + k, "old setup: expo and curve kept")
			ok((c.rate.aileron == 70.0 + k and c.ele_flap == 10.0 * k) == (version == 2), "old setup: rates kept from version 2 on")
			ok(c.mix.rud_ele_right == 4.0 and c.mix.thr_ele == -2.0, "old setup: mixes in every condition")
		ok(f.list[f.find("Snap")].rate.elevator == 30.0 and f.list[f.find("Snap")].curve_rpm[0] == 100.0, "old setup: snap has its own rates, Normal's curve")
		for sw in 3:
			r.switch_c = sw
			r.process(0, 0, 0, 0.5, 0.02)
			ok(f.title(f.active) == ["Normal", "Spin", "Landing"][sw], "old setup: the switch picks the same three")
		r.save()
		var again := Radio.new()
		again.load_setup()
		ok(again.flight.list == f.list, "old setup: moved over once")


const DT := 1.0 / 60.0


func _hold(sim: Object, r: Radio, st: Array, to: Vector4, rate: float, time: float, each := Callable()) -> void:
	var t := 0.0
	while t < time:
		for k in 4:
			st[k] = move_toward(st[k], to[k], rate * DT)
		r.process(st[0], st[1], st[2], st[3], DT)
		sim.set_controls(r.out_throttle, r.out_aileron, r.out_elevator, r.out_rudder, r.out_flap)
		sim.advance(DT)
		t += DT
		if each.is_valid() and each.call(sim.get_telemetry()):
			return


func _start(key: String, at_spin := false) -> Object:
	var sim: Object = ClassDB.instantiate("F3ASim")
	ok(sim.load_airplane(ProjectSettings.globalize_path("res://airplanes/%s.airplane" % key)) == "", "%s loads" % key)
	sim.reset_air(24.0)
	if at_spin:
		ok(sim.autopilot_load(ProjectSettings.globalize_path("res://sequences/p27.ref")), "P-27 loads")
		sim.autopilot_start(199.9)
		sim.autopilot_stop()
	return sim


func _flying() -> void:
	var files := Array(DirAccess.get_files_at("res://airplanes")).filter(func(x): return x.ends_with(".airplane"))
	ok(files.size() >= 4, "every airplane is flown")
	for file in files:
		var key := String(file).get_basename()
		for armed in [true, false]:
			var sim := _start(key)
			var r := Radio.new()
			r.armed = armed
			var st := [0.0, 0.0, 0.0, 0.6]
			_hold(sim, r, st, Vector4(0, 0, 0, 0.6), 6.0, 0.3)
			var rolled := [0.0, 0.0]
			_hold(sim, r, st, Vector4(1, 1, 1, 0.6), 8.0, 2.5, func(t):
				rolled[0] += t.rates.x * DT
				rolled[1] += DT
				return rolled[0] > 300.0)
			var peak: float = rolled[0] / rolled[1]
			_hold(sim, r, st, Vector4(0, 0, 0, 0.6), 8.0, 0.6, func(t):
				rolled[0] += t.rates.x * DT
				return false)
			print("  %s, sticks %s: a turn at %.0f deg/s, %.0f deg in all, then %s" % [key, "armed" if armed else "off", peak, rolled[0], r.flight.title(r.flight.active)])
			ok(rolled[1] < 2.5, "%s: it rolls" % key)
			ok(r.flight.title(r.flight.active) == "Normal", "%s: Normal again with the sticks let go" % key)
			ok((r.flight.last_stick == "Snap") == armed, "%s: the sticks switched the snap on" % key)
		for by_switch in [true, false]:
			var sim := _start(key, true)
			var r := Radio.new()
			r.switch_c = 1 if by_switch else 0
			var st := [0.0, 0.0, 0.0, 0.0]
			var lost := [0.0]
			var yaw := [0.0, 0.0]
			var count := func(t):
				yaw[0] = lerpf(yaw[0], t.rates.z, DT)
				if r.flight.title(r.flight.active) != "Spin": lost[0] += DT
				return false
			_hold(sim, r, st, Vector4(0, 0.5, 0, 0), 0.4, 3.0)
			_hold(sim, r, st, Vector4(0, 1, 1, 0), 3.0, 0.5)
			_hold(sim, r, st, Vector4(0, 1, 1, 0), 3.0, 3.0, count)
			yaw[1] = yaw[0]
			var gap: float = lost[0]
			ok(gap == 0.0, "%s: Spin stays on through the first turns" % key)
			lost[0] = 0.0
			_hold(sim, r, st, Vector4(0, 1, -1, 0), 4.0, 3.0, count)
			var t: Dictionary = sim.get_telemetry()
			print("  %s, spin by %s: yaw %+.0f deg/s, then %+.0f; out of Spin for %.2f s while the rudder crosses; airspeed %.1f" % [
				key, "switch" if by_switch else "sticks", yaw[1], yaw[0], lost[0], t.airspeed])
			ok(yaw[1] > 30.0 and yaw[0] < -30.0, "%s: it spins, and then the other way" % key)
			ok(t.airspeed < 20.0 and not t.crashed, "%s: a spin, not a dive" % key)
			ok((lost[0] == 0.0) == by_switch, "%s: only the switch keeps Spin on while the rudder crosses" % key)
