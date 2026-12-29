## An airplane's 3D model, with moving surfaces and propellers
class_name AirplaneModel
extends Node3D

const FOLDER := "res://airplanes"
const BLADE := [[0.10, 0.055, 52.0], [0.22, 0.10, 42.0], [0.42, 0.125, 29.0], [0.65, 0.115, 20.0],
	[0.85, 0.085, 15.5], [0.96, 0.05, 14.0], [1.0, 0.012, 13.5]]

var _hinges := {}
var _props: Array[Node3D] = []
var _discs: Array[Node3D] = []
var _disc_mat: StandardMaterial3D
var _blades_to := 1800.0   # rpm above which the blades are a blur


static func keys() -> Array[String]:
	var out: Array[String] = []
	for f in DirAccess.get_files_at(FOLDER):
		if f.ends_with(".airplane"):
			out.append(f.get_basename())
	return out


static func definition(key: String) -> String:
	return "%s/%s.airplane" % [FOLDER, key]


static func title(key: String) -> String:
	var words := {}
	for line in FileAccess.get_file_as_string(definition(key)).split("\n"):
		var at := line.find(" ")
		if at > 0 and line.substr(0, at) in ["name", "maker"]:
			words[line.substr(0, at)] = line.substr(at + 1).strip_edges()
	return "%s %s" % [words.get("maker", ""), words.get("name", key)]


func build(info: Dictionary) -> bool:
	var path := "%s/%s.glb" % [FOLDER, info.key]
	var scene := load(path) as PackedScene if ResourceLoader.exists(path) else null
	if scene == null:
		push_warning("No 3D model for %s" % info.key)
		return false
	add_child(scene.instantiate())
	_finish_materials()
	for part in ["aileron_right", "aileron_left", "aileron_lower_right", "aileron_lower_left",
			"elevator_right", "elevator_left", "rudder"]:
		var node := find_child(part + "_hinge", true, false) as Node3D
		if node:
			_hinges[part] = [node, node.transform]
	_disc_mat = StandardMaterial3D.new()
	_disc_mat.albedo_color = Color(0.1, 0.1, 0.1, 0.0)
	_disc_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_disc_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_disc_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_blades_to = 1800.0 * float(info.rpm_ratio)
	for i in 2:
		var hub := find_child("prop_%d" % (i + 1), true, false) as Node3D
		if hub:
			_add_prop(_in_model(hub).origin, float(info.prop_diameter) * 0.5, 1.0 if i == 0 else -1.0)
	place(info)
	return true


func place(info: Dictionary) -> void:
	position = info.origin


func update_controls(deflections: Vector4, prop_angle: float, rpm: float) -> void:
	var turn := {
		"aileron_right": deflections.x - deflections.w, "aileron_left": -deflections.x - deflections.w,
		"elevator_right": deflections.y, "elevator_left": deflections.y, "rudder": deflections.z}
	turn["aileron_lower_right"] = turn.aileron_right
	turn["aileron_lower_left"] = turn.aileron_left
	for part in _hinges:
		(_hinges[part][0] as Node3D).transform = (_hinges[part][1] as Transform3D) * Transform3D(Basis(Vector3.RIGHT, turn[part]), Vector3.ZERO)
	for i in _props.size():
		_props[i].rotation.z = -prop_angle if i == 0 else prop_angle
		_props[i].visible = rpm < _blades_to
	var blur := clampf((rpm - 500.0) / 2500.0, 0.0, 1.0)
	_disc_mat.albedo_color.a = 0.22 * blur
	for d in _discs:
		d.visible = blur > 0.02


func _finish_materials() -> void:
	var done := {}
	for n in find_children("*", "MeshInstance3D", true, false):
		var mesh := (n as MeshInstance3D).mesh
		for s in mesh.get_surface_count():
			var m := mesh.surface_get_material(s) as BaseMaterial3D
			if m == null or done.has(m):
				continue
			done[m] = true
			if m.resource_name.begins_with("paint") or m.resource_name.begins_with("gloss"):
				m.clearcoat_enabled = true
				m.clearcoat = 0.6
				m.clearcoat_roughness = 0.1
			if m.albedo_texture:
				var paint := m.albedo_texture.get_image()
				if not paint.has_mipmaps():
					paint.generate_mipmaps()
					m.albedo_texture = ImageTexture.create_from_image(paint)
			m.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS_ANISOTROPIC


func wheels_below() -> float:
	return -_lowest(self, transform)


func _lowest(node: Node3D, at: Transform3D) -> float:
	var y := 0.0
	for c in node.get_children():
		if c is Node3D:
			var here: Transform3D = at * c.transform
			if c is MeshInstance3D and c.mesh:
				y = minf(y, (here * c.mesh.get_aabb()).position.y)
			y = minf(y, _lowest(c, here))
	return y


func _in_model(node: Node3D) -> Transform3D:
	var t := node.transform
	var up := node.get_parent()
	while up != self:
		t = (up as Node3D).transform * t
		up = up.get_parent()
	return t


func _add_prop(at: Vector3, radius: float, way: float) -> void:
	var spin := Node3D.new()
	spin.position = at
	add_child(spin)
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.03, 0.03, 0.035)
	mat.roughness = 0.35
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	var blade := MeshInstance3D.new()
	blade.mesh = _blade(radius, way)
	blade.material_override = mat
	spin.add_child(blade)
	var other := blade.duplicate() as MeshInstance3D
	other.rotation.z = PI
	spin.add_child(other)
	_props.append(spin)
	var disc := CylinderMesh.new()
	disc.top_radius = radius
	disc.bottom_radius = radius
	disc.height = 0.002
	disc.cap_bottom = false
	var di := MeshInstance3D.new()
	di.mesh = disc
	di.material_override = _disc_mat
	di.rotation.x = PI / 2
	di.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	di.position = at
	add_child(di)
	_discs.append(di)


func _blade(radius: float, way: float) -> ArrayMesh:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	const AROUND := 10
	for s in BLADE:
		var chord: float = s[1] * radius * 2.0
		var beta := deg_to_rad(s[2])
		var along := Vector3(0, -way * cos(beta), -sin(beta))
		var across := Vector3(0, way * sin(beta), -cos(beta))
		for j in AROUND:
			var a := TAU * j / AROUND
			st.add_vertex(Vector3(float(s[0]) * radius, 0, 0) + along * (0.5 * chord * cos(a)) + across * (0.07 * chord * sin(a)))
	for i in BLADE.size() - 1:
		for j in AROUND:
			var a := i * AROUND + j
			var b := i * AROUND + (j + 1) % AROUND
			for k in [a, b, a + AROUND, b, b + AROUND, a + AROUND]:
				st.add_index(k)
	st.generate_normals()
	return st.commit()
