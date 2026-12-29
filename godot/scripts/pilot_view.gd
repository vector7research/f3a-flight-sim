## The pilot's view: headset or desktop camera, from a fixed spot
class_name PilotView
extends Node3D

var xr_active := false
var eye_height := 1.7
var lock_position := true
var auto_zoom := false
var base_fov := 45.0

var _xr_interface: XRInterface
var _origin: XROrigin3D
var _xr_camera: XRCamera3D
var _desk_camera: Camera3D
var _look_dir := Vector3(0, 0, -1)


func setup(eye_h: float) -> void:
	eye_height = eye_h
	_xr_interface = XRServer.find_interface("OpenXR")
	if _xr_interface and _xr_interface.is_initialized():
		xr_active = true
		get_viewport().use_xr = true
		DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
		_origin = XROrigin3D.new()
		add_child(_origin)
		_xr_camera = XRCamera3D.new()
		_xr_camera.far = 6000.0
		_xr_camera.near = 0.05
		_origin.add_child(_xr_camera)
		_xr_camera.current = true
		if _xr_interface.has_signal("pose_recentered"):
			_xr_interface.connect("pose_recentered", recenter)
	else:
		_desk_camera = Camera3D.new()
		_desk_camera.position = Vector3(0, eye_height, 0)
		_desk_camera.fov = base_fov
		_desk_camera.far = 6000.0
		_desk_camera.near = 0.05
		add_child(_desk_camera)
		_desk_camera.current = true


func recenter() -> void:
	if xr_active:
		XRServer.center_on_hmd(XRServer.RESET_BUT_KEEP_TILT, true)


func camera() -> Camera3D:
	return _xr_camera if xr_active else _desk_camera


func update_view(target: Vector3, delta: float) -> void:
	if xr_active:
		if lock_position:
			var head := _xr_camera.position
			_origin.position = Vector3(-head.x, eye_height - head.y, -head.z)
		return
	var eye := _desk_camera.global_position
	var to := target - eye
	var dist := to.length()
	if dist > 0.5:
		var want := to / dist
		var k := 1.0 if delta <= 0.0 else clampf(delta * 12.0, 0.0, 1.0)
		_look_dir = _look_dir.slerp(want, k).normalized()
		_desk_camera.look_at(eye + _look_dir, Vector3.UP)
	if auto_zoom:
		var fov := rad_to_deg(2.0 * atan(tan(deg_to_rad(base_fov) * 0.5) * 40.0 / maxf(dist, 40.0)))
		_desk_camera.fov = clampf(fov, 8.0, base_fov)
	else:
		_desk_camera.fov = base_fov


func zooming() -> bool:
	return auto_zoom and not xr_active


func zoom(step: float) -> void:
	base_fov = clampf(base_fov + step, 10.0, 90.0)
