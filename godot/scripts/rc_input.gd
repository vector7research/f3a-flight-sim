## RC transmitter input (USB joystick mode) with calibration, plus a keyboard fallback
class_name RcInput
extends Node

signal calibration_message(text: String)
signal calibration_finished

const CONFIG_PATH := "user://controls.cfg"
const FUNCTIONS := ["aileron", "elevator", "rudder", "throttle"]
const MAX_AXES := 10

var device := -1
var mapping := {}        # function -> {axis, center, min, max, invert}
var aux_axis := -1
var cond_axis := -1
var idleup_axis := -1    # optional idle-up switch (-1 = unused)
var arm_axis := -1
const SWITCHES := ["condition", "idle_up", "stick_arm"]

var throttle := 0.0
var aileron := 0.0
var elevator := 0.0
var rudder := 0.0
var using_keyboard := true
var _kb_throttle := 0.0
var _kb_stick := Vector3.ZERO

var calibrating := false
var _cal_step := 0
var _cal_rest: Array[float] = []
var _cal_min: Array[float] = []
var _cal_max: Array[float] = []
var _cal_used: Array[int] = []
const _CAL_PROMPTS := {
	"aileron": "Move the AILERON stick fully RIGHT and back, then press SPACE",
	"elevator": "Pull the ELEVATOR stick fully BACK (up elevator) and release, then press SPACE",
	"rudder": "Move the RUDDER stick fully RIGHT and back, then press SPACE",
	"throttle": "Move the THROTTLE to LOW, then fully HIGH, and HOLD it at HIGH while you press SPACE",
	"condition": "Optional: flip your FLIGHT CONDITION switch through all 3 positions and back to the first,\nthen press SPACE (or just press SPACE to skip)",
	"idle_up": "Optional: flip your IDLE-UP switch on and off,\nthen press SPACE (or just press SPACE to skip)",
	"stick_arm": "Optional: flip the switch that ARMS THE STICK CONDITIONS on and off,\nthen press SPACE (or just press SPACE to skip)",
}


func _ready() -> void:
	_load()
	Input.joy_connection_changed.connect(_on_joy_connection_changed)
	_pick_device()


func _on_joy_connection_changed(_dev: int, _connected: bool) -> void:
	_pick_device()


func _pick_device() -> void:
	var pads := Input.get_connected_joypads()
	if pads.is_empty():
		device = -1
	elif device not in pads:
		device = pads[0]
	using_keyboard = device < 0 or mapping.is_empty()


func device_name() -> String:
	return Input.get_joy_name(device) if device >= 0 else "none"


func raw_axes() -> Array[float]:
	var out: Array[float] = []
	for i in MAX_AXES:
		out.append(Input.get_joy_axis(device, i) if device >= 0 else 0.0)
	return out


func _process(delta: float) -> void:
	if calibrating:
		_calibration_track()
		return
	if device >= 0 and not mapping.is_empty():
		using_keyboard = false
		aileron = _bipolar("aileron")
		elevator = _bipolar("elevator")
		rudder = _bipolar("rudder")
		throttle = _unipolar("throttle")
	else:
		using_keyboard = true
		_keyboard(delta)


func condition_switch() -> int:
	if cond_axis < 0 or device < 0:
		return -1
	var v := Input.get_joy_axis(device, cond_axis)
	return 0 if v < -0.33 else (2 if v > 0.33 else 1)


func idle_up_switch() -> int:
	if idleup_axis < 0 or device < 0:
		return -1
	return 1 if Input.get_joy_axis(device, idleup_axis) > 0.0 else 0


func arm_switch() -> int:
	if arm_axis < 0 or device < 0:
		return -1
	return 1 if Input.get_joy_axis(device, arm_axis) > 0.0 else 0


func aux_active() -> bool:
	return aux_axis >= 0 and device >= 0 and Input.get_joy_axis(device, aux_axis) > 0.3


func _bipolar(fn: String) -> float:
	var m: Dictionary = mapping.get(fn, {})
	if m.is_empty():
		return 0.0
	var v := Input.get_joy_axis(device, int(m.axis))
	var c := float(m.center)
	var out := 0.0
	if v >= c:
		out = (v - c) / max(float(m.max) - c, 0.05)
	else:
		out = (v - c) / max(c - float(m.min), 0.05)
	if bool(m.invert):
		out = -out
	if absf(out) < 0.01:
		out = 0.0
	return clampf(out, -1.0, 1.0)


func _unipolar(fn: String) -> float:
	var m: Dictionary = mapping.get(fn, {})
	if m.is_empty():
		return 0.0
	var v := Input.get_joy_axis(device, int(m.axis))
	var lo := float(m.min)
	var hi := float(m.max)
	var out := (v - lo) / (hi - lo) if absf(hi - lo) > 0.05 else 0.0
	return clampf(out, 0.0, 1.0)


func _keyboard(delta: float) -> void:
	var target_ail := 0.0
	var target_ele := 0.0
	var target_rud := 0.0
	if not Input.is_key_pressed(KEY_SHIFT):
		if Input.is_key_pressed(KEY_LEFT): target_ail -= 1.0
		if Input.is_key_pressed(KEY_RIGHT): target_ail += 1.0
		if Input.is_key_pressed(KEY_DOWN): target_ele += 1.0
		if Input.is_key_pressed(KEY_UP): target_ele -= 1.0
		if Input.is_key_pressed(KEY_A): target_rud -= 1.0
		if Input.is_key_pressed(KEY_D): target_rud += 1.0
	if Input.is_key_pressed(KEY_W): _kb_throttle += 0.6 * delta
	if Input.is_key_pressed(KEY_S): _kb_throttle -= 0.6 * delta
	_kb_throttle = clampf(_kb_throttle, 0.0, 1.0)
	var full := target_rud != 0.0 and target_ele != 0.0 and (target_ail != 0.0 or _kb_throttle < 0.05)
	var reach := 1.0 if full else 0.6
	var k := clampf(delta * 8.0, 0.0, 1.0)
	_kb_stick.x = lerpf(_kb_stick.x, target_ail * reach, k)
	_kb_stick.y = lerpf(_kb_stick.y, target_ele * reach, k)
	_kb_stick.z = lerpf(_kb_stick.z, target_rud, k)
	aileron = _kb_stick.x
	elevator = _kb_stick.y
	rudder = _kb_stick.z
	throttle = _kb_throttle


func start_calibration() -> void:
	if device < 0:
		calibration_message.emit("No joystick found. Connect the transmitter in USB joystick mode.")
		return
	calibrating = true
	_cal_step = -1
	_cal_used.clear()
	mapping.clear()
	calibration_message.emit("Calibrating %s\nCenter all sticks, throttle LOW, switches off, then press SPACE" % device_name())


func calibration_next() -> void:
	if not calibrating:
		return
	var axes := raw_axes()
	var steps: Array = FUNCTIONS + SWITCHES
	if _cal_step == -1:
		_cal_rest = axes.duplicate()
		cond_axis = -1
		idleup_axis = -1
		arm_axis = -1
	elif _cal_step < FUNCTIONS.size():
		_finish_step(FUNCTIONS[_cal_step])
	else:
		_finish_switch(SWITCHES[_cal_step - FUNCTIONS.size()])
	_cal_step += 1
	if _cal_step >= steps.size():
		calibrating = false
		_save()
		using_keyboard = false
		calibration_message.emit("Calibration saved.")
		calibration_finished.emit()
		return
	_cal_min = axes.duplicate()
	_cal_max = axes.duplicate()
	calibration_message.emit(_CAL_PROMPTS[steps[_cal_step]])


func cancel_calibration() -> void:
	calibrating = false
	_load()
	calibration_message.emit("Calibration cancelled.")


func _calibration_track() -> void:
	if _cal_step < 0 or _cal_min.is_empty():
		return
	var axes := raw_axes()
	for i in MAX_AXES:
		_cal_min[i] = minf(_cal_min[i], axes[i])
		_cal_max[i] = maxf(_cal_max[i], axes[i])


func _finish_switch(sw: String) -> void:
	var best := -1
	var best_range := 0.3
	for i in MAX_AXES:
		if i in _cal_used or i == aux_axis:
			continue
		var r := _cal_max[i] - _cal_min[i]
		if r > best_range:
			best_range = r
			best = i
	if best >= 0:
		_cal_used.append(best)
	match sw:
		"condition": cond_axis = best
		"idle_up": idleup_axis = best
		"stick_arm": arm_axis = best


func _finish_step(fn: String) -> void:
	var best := -1
	var best_range := 0.0
	for i in MAX_AXES:
		if i in _cal_used:
			continue
		var r := _cal_max[i] - _cal_min[i]
		if r > best_range:
			best_range = r
			best = i
	if best < 0 or best_range < 0.3:
		calibration_message.emit("Didn't detect movement for %s - using defaults." % fn)
		best = FUNCTIONS.find(fn)
	_cal_used.append(best)
	var rest := _cal_rest[best]
	var up := _cal_max[best] - rest
	var down := rest - _cal_min[best]
	if fn == "throttle":
		var hi := Input.get_joy_axis(device, best)
		var lo := _cal_min[best] if absf(hi - _cal_min[best]) >= absf(hi - _cal_max[best]) else _cal_max[best]
		mapping[fn] = {"axis": best, "center": lo, "min": lo, "max": hi, "invert": false}
	else:
		var positive_is_up := up >= down
		var lo := rest - maxf(down, up)
		var hi2 := rest + maxf(down, up)
		mapping[fn] = {"axis": best, "center": rest, "min": lo, "max": hi2, "invert": not positive_is_up}


func _save() -> void:
	var cfg := ConfigFile.new()
	cfg.set_value("device", "name", device_name())
	cfg.set_value("device", "aux_axis", aux_axis)
	cfg.set_value("device", "cond_axis", cond_axis)
	cfg.set_value("device", "idleup_axis", idleup_axis)
	cfg.set_value("device", "arm_axis", arm_axis)
	for fn in mapping:
		cfg.set_value("map", fn, mapping[fn])
	cfg.save(CONFIG_PATH)


func _load() -> void:
	mapping.clear()
	var cfg := ConfigFile.new()
	if cfg.load(CONFIG_PATH) != OK:
		return
	aux_axis = int(cfg.get_value("device", "aux_axis", -1))
	cond_axis = int(cfg.get_value("device", "cond_axis", -1))
	idleup_axis = int(cfg.get_value("device", "idleup_axis", -1))
	arm_axis = int(cfg.get_value("device", "arm_axis", -1))
	for fn in FUNCTIONS:
		var m = cfg.get_value("map", fn, {})
		if m is Dictionary and not m.is_empty():
			mapping[fn] = m
