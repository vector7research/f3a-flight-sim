## The flying field: ground, runway, F3A markers, trees and hills
class_name Field
extends Node3D

var box: Dictionary
var studio := false


static func bp(x: float, y: float, h: float = 0.0) -> Vector3:
	return Vector3(y, h, -x)


func build(box_config: Dictionary) -> void:
	box = box_config
	_ground()
	_runway()
	_pilot_station()
	_markers()
	if not studio:
		_trees()
		_hills()


func _mat(color: Color, unshaded := false) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = color
	m.roughness = 1.0
	m.specular_mode = BaseMaterial3D.SPECULAR_DISABLED
	if unshaded:
		m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	return m


func _shader_mat(path: String, pictures := {}) -> ShaderMaterial:
	var m := ShaderMaterial.new()
	m.shader = load(path)
	for name_ in pictures:
		m.set_shader_parameter(name_, load("res://scenery/%s.webp" % pictures[name_]))
	return m


func _ground() -> void:
	var mesh := PlaneMesh.new()
	mesh.size = Vector2(9000, 9000)
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	mi.material_override = _shader_mat("res://shaders/ground.gdshader",
		{"mown": "grass_mown", "meadow": "grass_meadow", "land": "land"})
	mi.name = "Ground"
	add_child(mi)


func _box_mesh(size: Vector3, pos: Vector3, mat: Material, name_: String = "") -> MeshInstance3D:
	var bm := BoxMesh.new()
	bm.size = size
	var mi := MeshInstance3D.new()
	mi.mesh = bm
	mi.position = pos
	mi.material_override = mat
	if name_ != "":
		mi.name = name_
	add_child(mi)
	return mi


func _runway() -> void:
	var off := float(box.runway_offset)
	var length := float(box.runway_length)
	var width := float(box.runway_width)
	var mesh := PlaneMesh.new()
	mesh.size = Vector2(length, width)
	var mat := _shader_mat("res://shaders/runway.gdshader", {"asphalt": "asphalt", "mown": "grass_mown"})
	mat.set_shader_parameter("half_length", length * 0.5)
	mat.set_shader_parameter("half_width", width * 0.5)
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	mi.material_override = mat
	mi.position = bp(off, 0, 0.012)
	mi.name = "Runway"
	add_child(mi)


func _pilot_station() -> void:
	_box_mesh(Vector3(2.4, 0.02, 2.4), bp(0, 0, 0.01), _mat(Color(0.22, 0.2, 0.17)), "PilotMat")
	var fabric := _mat(Color(0.08, 0.13, 0.33))
	var metal := _mat(Color(0.5, 0.5, 0.52))
	for i in 5:
		var y := (i - 2) * 2.6
		_box_mesh(Vector3(0.5, 0.04, 0.5), bp(-9.0, y, 0.45), fabric)
		_box_mesh(Vector3(0.5, 0.5, 0.04), bp(-9.27, y, 0.72), fabric)
		for lx in [-0.22, 0.22]:
			for ly in [-0.22, 0.22]:
				_box_mesh(Vector3(0.025, 0.45, 0.025), bp(-9.0 + lx, y + ly, 0.225), metal)
	var canvas := _mat(Color(0.86, 0.86, 0.84))
	_box_mesh(Vector3(6.0, 0.06, 3.0), bp(-22.0, -9.0, 2.5), canvas)
	for cx in [-1.45, 1.45]:
		for cy in [-2.95, 2.95]:
			_box_mesh(Vector3(0.05, 2.5, 0.05), bp(-22.0 + cx, -9.0 + cy, 1.25), metal)


func _markers() -> void:
	var d := float(box.distance)
	var lat := deg_to_rad(float(box.lateral_limit))
	var half_w := d * tan(lat)
	var line := _mat(Color(0.88, 0.88, 0.84))
	var w := 0.45

	var start := 22.0
	var len_c := d * 1.3 - start
	_box_mesh(Vector3(w, 0.02, len_c), bp(start + len_c / 2, 0, 0.011), line, "CentreLine")
	for side in [-1.0, 1.0]:
		var reach := d * 1.15 / cos(lat) - start
		var mid := Vector3(sin(lat) * side, 0, -cos(lat)) * (start + reach / 2)
		var mi := _box_mesh(Vector3(w, 0.02, reach), Vector3(mid.x, 0.011, mid.z), line, "Line60")
		mi.rotation.y = -side * lat
	var y := -half_w
	while y < half_w:
		_box_mesh(Vector3(6.0, 0.02, w), bp(d, y + 3.0, 0.011), line)
		y += 12.0

	_pole(bp(d, 0), Color(1.0, 0.8, 0.05), "CentrePole")
	_pole(bp(d, -half_w), Color(0.9, 0.1, 0.06), "LeftPole")
	_pole(bp(d, half_w), Color(0.9, 0.1, 0.06), "RightPole")


func _pole(base: Vector3, flag_color: Color, name_: String) -> void:
	var h := 8.0
	var pole := CylinderMesh.new()
	pole.top_radius = 0.07
	pole.bottom_radius = 0.09
	pole.height = h
	var mi := MeshInstance3D.new()
	mi.mesh = pole
	mi.position = base + Vector3(0, h / 2, 0)
	mi.material_override = _mat(Color(0.85, 0.85, 0.83))
	mi.name = name_
	add_child(mi)
	_box_mesh(Vector3(2.4, 1.6, 0.03), base + Vector3(1.25, h - 0.9, 0), _mat(flag_color))


const TREE_FILL := [0.88, 0.98, 0.95, 0.98, 0.98, 0.92, 0.98, 0.88]
const TREE_SHARE := [0.20, 0.17, 0.20, 0.19, 0.07, 0.12, 0.05, 0.0]
const BUSH := 7


func _trees() -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = 11
	var xf: Array[Transform3D] = []
	var tints: Array[Color] = []
	var which: Array[Color] = []

	var add := func(kind: int, pos: Vector3, height: float, spread := 1.0) -> void:
		var h: float = height / TREE_FILL[kind]
		xf.append(Transform3D(Basis().scaled(Vector3(h * spread * rng.randf_range(0.92, 1.12), h, h)), pos))
		var val := rng.randf_range(0.45, 0.70)
		tints.append(Color(val * rng.randf_range(0.70, 0.86), val, val * rng.randf_range(0.80, 1.0)))
		which.append(Color(kind % 4, kind / 4, float(rng.randf() < 0.5), 0.0))

	var add_tree := func(pos: Vector3, scale_: float) -> void:
		var pick := rng.randf()
		var kind := 0
		while kind < BUSH - 1 and pick > TREE_SHARE[kind]:
			pick -= TREE_SHARE[kind]
			kind += 1
		add.call(kind, pos, rng.randf_range(11.0, 20.0) * scale_)

	var a := 0.0
	while a < TAU:
		var gap := sin(a * 3.0 + 0.7) + sin(a * 7.0) * 0.5
		if gap < 1.1:
			var base_r := 620.0 + 140.0 * sin(a * 2.0 + 1.0) + 60.0 * sin(a * 5.0)
			for row in 4:
				var r := base_r + row * rng.randf_range(16.0, 30.0) + rng.randf_range(-12.0, 12.0)
				var aa := a + rng.randf_range(-0.010, 0.010)
				add_tree.call(Vector3(sin(aa) * r, 0, -cos(aa) * r), 1.0 + row * 0.08)
			for k in 5:
				var rb := base_r + rng.randf_range(-16.0, 30.0)
				var ab := a + rng.randf_range(-0.012, 0.012)
				add.call(BUSH, Vector3(sin(ab) * rb, -0.5, -cos(ab) * rb), rng.randf_range(1.8, 5.5), rng.randf_range(1.2, 2.2))
		a += rng.randf_range(0.009, 0.020)
	for i in 14:
		var ang := rng.randf_range(deg_to_rad(100.0), deg_to_rad(260.0))
		var r2 := rng.randf_range(160.0, 420.0)
		add_tree.call(Vector3(sin(ang) * r2, 0, -cos(ang) * r2), rng.randf_range(0.7, 1.0))

	var card := QuadMesh.new()
	card.size = Vector2(1, 1)
	card.center_offset = Vector3(0, 0.5, 0)
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	mm.use_custom_data = true
	mm.mesh = card
	mm.instance_count = xf.size()
	for i in xf.size():
		mm.set_instance_transform(i, xf[i])
		mm.set_instance_color(i, tints[i])
		mm.set_instance_custom_data(i, which[i])
	var mmi := MultiMeshInstance3D.new()
	mmi.multimesh = mm
	mmi.material_override = _shader_mat("res://shaders/tree.gdshader", {"trees": "trees"})
	mmi.extra_cull_margin = 30.0
	mmi.name = "Trees"
	add_child(mmi)


func _hills() -> void:
	_ridges("mountains", 4350.0, 690.0, 50.0, 2, 0.10, 0.92)
	_ridges("hills", 3300.0, 150.0, 18.0, 3, 0.55, 0.48)


func _ridges(picture: String, radius: float, height: float, sunk: float, times: int, turn: float, light: float) -> void:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var segs := 96
	for i in segs:
		for c in [[0, 0], [1, 0], [1, 1], [0, 0], [1, 1], [0, 1]]:
			var ang: float = TAU * (i + c[0]) / segs
			st.set_uv(Vector2(float(times) * (i + c[0]) / segs + turn, 0.998 - c[1] * 0.996))
			st.add_vertex(Vector3(sin(ang) * radius, c[1] * height - sunk, -cos(ang) * radius))
	var mi := MeshInstance3D.new()
	mi.mesh = st.commit()
	var mat := _shader_mat("res://shaders/hills.gdshader", {"hills": picture})
	mat.set_shader_parameter("light", light)
	mat.render_priority = -2 if radius > 4000.0 else -1
	mi.material_override = mat
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	mi.name = picture.capitalize()
	add_child(mi)
