## Perfect-flight overlay: one figure drawn in the sky, with a ghost airplane
class_name FigureOverlay
extends Node3D

const WIDTH := 0.8          # m, ribbon width (about 5 px at 150 m)
const LEAD_IN := 1.5
const LEAD_OUT := 0.8

var sim: Object
var figures: Array = []
var figure := 1             # figure shown (number)
var size_scale := 1.0

var _ribbon: MeshInstance3D
var _entry: MeshInstance3D
var _label: Label3D
var _ghost: Node3D
var _t := 0.0
var _shown := -1


func setup(sim_obj: Object) -> void:
	sim = sim_obj
	figures = sim.get_reference_figures()
	_ribbon = MeshInstance3D.new()
	_ribbon.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_ribbon.material_override = mat
	add_child(_ribbon)

	_entry = MeshInstance3D.new()
	var sph := SphereMesh.new()
	sph.radius = 1.2
	sph.height = 2.4
	_entry.mesh = sph
	var em := StandardMaterial3D.new()
	em.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	em.albedo_color = Color(0.42, 0.88, 0.56, 0.9)
	em.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_entry.material_override = em
	add_child(_entry)

	_label = Label3D.new()
	_label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	_label.no_depth_test = true
	_label.font = UI.bold()
	_label.font_size = 64
	_label.outline_size = 14
	_label.pixel_size = 0.06
	_label.modulate = Color(0.85, 0.95, 1.0)
	_label.outline_modulate = Color(0, 0, 0, 0.8)
	add_child(_label)

	visible = false


func set_ghost(model: Node3D) -> void:
	if _ghost:
		_ghost.queue_free()
	_ghost = model
	if _ghost:
		var gm := StandardMaterial3D.new()
		gm.albedo_color = Color(0.55, 0.9, 1.0, 0.42)
		gm.emission_enabled = true
		gm.emission = Color(0.3, 0.7, 1.0)
		gm.emission_energy_multiplier = 0.6
		gm.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		gm.cull_mode = BaseMaterial3D.CULL_DISABLED
		for n in _ghost.find_children("*", "GeometryInstance3D", true, false):
			(n as GeometryInstance3D).material_override = gm
			(n as GeometryInstance3D).cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		add_child(_ghost)


func info(n: int) -> Dictionary:
	for f in figures:
		if int(f.number) == n:
			return f
	return {}


func step_figure(d: int) -> void:
	figure = clampi(figure + d, 1, figures.size())
	_t = 0.0


func update(delta: float, ap: Dictionary, eye: Vector3) -> void:
	if not visible or figures.is_empty():
		return
	var ap_on := bool(ap.get("active", false))
	if ap_on:
		var f := int(ap.get("figure", 0))
		figure = f if f > 0 else maxi(int(ap.get("next", figure)), 1)
	var fi := info(figure)
	if fi.is_empty():
		return
	if _shown != figure:
		_build(fi, eye)
	var t0 := float(fi.t0) - LEAD_IN
	var t1 := float(fi.t1) + LEAD_OUT
	var t: float
	if ap_on:
		t = clampf(float(ap.get("ref_time", t0)), t0, t1)
	else:
		_t = fmod(_t + delta, (t1 - t0) + 1.0)
		t = minf(t0 + _t, t1)
	if _ghost:
		var pose: Transform3D = sim.get_reference_pose(t)
		_ghost.transform = Transform3D(pose.basis.scaled(Vector3.ONE * size_scale), pose.origin)


func _build(fi: Dictionary, eye: Vector3) -> void:
	_shown = int(fi.number)
	var path: Dictionary = sim.get_reference_path(float(fi.t0) - LEAD_IN, float(fi.t1) + LEAD_OUT, 0.04)
	var pts: PackedVector3Array = path.points
	var roll: PackedFloat32Array = path.roll
	var kind: PackedInt32Array = path.kind
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLE_STRIP)
	for i in pts.size():
		var a := pts[maxi(i - 1, 0)]
		var b := pts[mini(i + 1, pts.size() - 1)]
		var tan := (b - a).normalized()
		var to_eye := (eye - pts[i]).normalized()
		var w := WIDTH
		var col := Color(0.35, 0.85, 1.0, 0.85)
		if kind[i] == 1 or kind[i] == 2 or kind[i] == 3:
			col = Color(1.0, 0.36, 0.32, 1.0)
			w *= 1.8
		elif roll[i] > 1.0:
			col = Color(1.0, 0.70, 0.15, 1.0)
			w *= 1.8
		var side := tan.cross(to_eye).normalized() * (w * 0.5)
		if i < int(LEAD_IN / 0.04):
			col.a *= 0.35
		st.set_color(col)
		st.add_vertex(pts[i] - side)
		st.set_color(col)
		st.add_vertex(pts[i] + side)
	_ribbon.mesh = st.commit()
	var entry_i := mini(int(LEAD_IN / 0.04), pts.size() - 1)
	_entry.position = pts[entry_i]
	_label.text = "%d · %s" % [int(fi.number), String(fi.name)]
	var top := pts[0]
	for p in pts:
		if p.y > top.y:
			top = p
	_label.position = top + Vector3(0, 14, 0)
