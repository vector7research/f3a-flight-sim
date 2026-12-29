## Foveal lens (desktop): magnifies the airplane in place
class_name FovealLens
extends Node

const DETAIL_PX := 384
var target_span := 0.16
var max_mag := 8.0
var enabled := false

var _cam: Camera3D           # the pilot's camera
var _detail_cam: Camera3D
var _vp: SubViewport
var _layer: CanvasLayer
var _rect: ColorRect
var _mat: ShaderMaterial


func setup(main_camera: Camera3D) -> void:
	_cam = main_camera
	_vp = SubViewport.new()
	_vp.size = Vector2i(DETAIL_PX, DETAIL_PX)
	_vp.msaa_3d = Viewport.MSAA_4X
	_vp.render_target_update_mode = SubViewport.UPDATE_DISABLED
	add_child(_vp)
	_detail_cam = Camera3D.new()
	_detail_cam.near = 0.5
	_detail_cam.far = 6000.0
	_vp.add_child(_detail_cam)
	_detail_cam.current = true

	_mat = ShaderMaterial.new()
	_mat.shader = load("res://shaders/foveal_lens.gdshader")
	_mat.set_shader_parameter("detail_tex", _vp.get_texture())
	_layer = CanvasLayer.new()
	_layer.layer = 0
	add_child(_layer)
	_rect = ColorRect.new()
	_rect.set_anchors_preset(Control.PRESET_FULL_RECT)
	_rect.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_rect.material = _mat
	_layer.add_child(_rect)
	_set_active(false)


func update(target: Vector3, span: float) -> void:
	if _cam == null:
		return
	if not enabled or _cam.is_position_behind(target):
		_set_active(false)
		return
	var eye := _cam.global_position
	var to := target - eye
	var dist := to.length()
	if dist < 1.0:
		_set_active(false)
		return
	var dir := to / dist
	var screen := _cam.get_viewport().get_visible_rect().size
	var c := _cam.unproject_position(target)
	var side := _cam.global_basis.y.cross(dir).normalized()
	var ppr := (_cam.unproject_position(target + side * dist * 0.001) - c).length() / 0.001
	var span_px := span / dist * ppr
	var want := target_span * screen.y
	var mag := clampf(want / maxf(span_px, 0.5), 1.0, max_mag)
	if mag < 1.05:
		_set_active(false)
		return

	var r0 := 0.62 * span_px * mag
	var r1 := 2.6 * r0
	var fwd := -_cam.global_basis.z
	var turn := Basis(Quaternion(fwd, dir)) if fwd.dot(dir) < 0.999999 else Basis.IDENTITY
	_detail_cam.global_transform = Transform3D(turn * _cam.global_basis, eye)
	var half := 1.25 * r0 / mag / ppr
	var fov_wanted := rad_to_deg(2.0 * atan(half))
	_detail_cam.fov = clampf(fov_wanted, 1.0, 60.0)
	var px := clampi(roundi(DETAIL_PX * _detail_cam.fov / maxf(fov_wanted, 0.01)), DETAIL_PX, 1536)
	if _vp.size.x != px:
		_vp.size = Vector2i(px, px)
	var detail_half := tan(deg_to_rad(_detail_cam.fov) * 0.5) * ppr

	_mat.set_shader_parameter("screen_px", screen)
	_mat.set_shader_parameter("center_px", c)
	_mat.set_shader_parameter("mag", mag)
	_mat.set_shader_parameter("r0", r0)
	_mat.set_shader_parameter("r1", r1)
	_mat.set_shader_parameter("detail_half", detail_half)
	_set_active(true)


func _set_active(on: bool) -> void:
	if _rect == null:
		return
	_rect.visible = on
	_vp.render_target_update_mode = SubViewport.UPDATE_ALWAYS if on else SubViewport.UPDATE_DISABLED
