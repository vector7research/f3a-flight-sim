## The aerobatic box drawn in the air
class_name AirBox
extends Node3D

const RIBBON_WIDTH := 0.6
const COLOR := Color(1.0, 0.82, 0.15, 0.75)


func build(segments: PackedVector3Array) -> void:
	var ribbon_mat := StandardMaterial3D.new()
	ribbon_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	ribbon_mat.albedo_color = COLOR
	ribbon_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	ribbon_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	var line_mat := ribbon_mat.duplicate() as StandardMaterial3D
	line_mat.albedo_color = Color(COLOR.r, COLOR.g, COLOR.b, 0.3)

	var rays_from := segments.size() - 8
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var i := 0
	while i < rays_from:
		var a := segments[i]
		var b := segments[i + 1]
		var mid := (a + b) * 0.5
		var to_pilot := (-mid).normalized()
		var side := (b - a).cross(to_pilot).normalized() * (RIBBON_WIDTH * 0.5)
		var ext := (b - a).normalized() * (RIBBON_WIDTH * 0.5)
		var a2 := a - ext
		var b2 := b + ext
		for v in [a2 - side, a2 + side, b2 + side, a2 - side, b2 + side, b2 - side]:
			st.add_vertex(v)
		i += 2
	var ribbons := MeshInstance3D.new()
	ribbons.mesh = st.commit()
	ribbons.material_override = ribbon_mat
	ribbons.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(ribbons)

	var im := ImmediateMesh.new()
	im.surface_begin(Mesh.PRIMITIVE_LINES, line_mat)
	for j in range(rays_from, segments.size()):
		im.surface_add_vertex(segments[j])
	im.surface_end()
	var rays := MeshInstance3D.new()
	rays.mesh = im
	rays.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(rays)


func set_shown(v: bool) -> void:
	visible = v


const GRID_STEP := 25.0
const GRID_MAJOR := 50.0
const GRID_MINOR_W := 0.18
const GRID_MAJOR_W := 0.35


func build_grid(cfg: Dictionary) -> void:
	var d := float(cfg.distance)
	var eye := float(cfg.pilot_eye_height)
	var half_w := d * tan(deg_to_rad(float(cfg.lateral_limit)))
	var tan_up := tan(deg_to_rad(float(cfg.upper_limit)))
	var top := func(x: float) -> float: return eye + tan_up * sqrt(d * d + x * x)
	var z := -d + 0.05

	var minor := SurfaceTool.new()
	var major := SurfaceTool.new()
	minor.begin(Mesh.PRIMITIVE_TRIANGLES)
	major.begin(Mesh.PRIMITIVE_TRIANGLES)

	var n := int(floor(half_w / GRID_STEP))
	for i in range(-n, n + 1):
		var x := i * GRID_STEP
		if is_equal_approx(absf(x), half_w):
			continue
		var is_major := is_zero_approx(fmod(absf(x), GRID_MAJOR))
		_quad(major if is_major else minor, Vector3(x, 0, z), Vector3(x, top.call(x), z),
				GRID_MAJOR_W if is_major else GRID_MINOR_W, true)
		if is_major and i != 0:
			_label("%d m" % roundi(absf(x)), Vector3(x, 4.0, z))
	var h := GRID_STEP
	while h < top.call(0.0):
		var is_major := is_zero_approx(fmod(h, GRID_MAJOR))
		_quad(major if is_major else minor, Vector3(-half_w, h, z), Vector3(half_w, h, z),
				GRID_MAJOR_W if is_major else GRID_MINOR_W, false)
		if is_major:
			for sx in [-1.0, 1.0]:
				_label("%d m" % roundi(h), Vector3(sx * (half_w + 9.0), h, z))
		h += GRID_STEP

	for pair in [[minor, 0.28], [major, 0.45]]:
		var mi := MeshInstance3D.new()
		mi.mesh = (pair[0] as SurfaceTool).commit()
		var mat := StandardMaterial3D.new()
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mat.cull_mode = BaseMaterial3D.CULL_DISABLED
		mat.albedo_color = Color(COLOR.r, COLOR.g, COLOR.b, pair[1])
		mi.material_override = mat
		mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		add_child(mi)


func _quad(st: SurfaceTool, a: Vector3, b: Vector3, w: float, vertical: bool) -> void:
	var s := Vector3(w * 0.5, 0, 0) if vertical else Vector3(0, w * 0.5, 0)
	for v in [a - s, a + s, b + s, a - s, b + s, b - s]:
		st.add_vertex(v)


func _label(text: String, pos: Vector3) -> void:
	var l := Label3D.new()
	l.text = text
	l.position = pos
	l.pixel_size = 0.06
	l.font_size = 64
	l.outline_size = 12
	l.modulate = Color(COLOR.r, COLOR.g, COLOR.b, 0.9)
	l.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	l.no_depth_test = false
	l.shaded = false
	l.double_sided = true
	add_child(l)
