## Windsock, driven by the flight model's local wind
class_name Windsock
extends Node3D

const POLE_HEIGHT := 5.0
const SOCK_LENGTH := 2.4
const FULL_WIND := 7.5

var _sock: Node3D
var _dir := Vector3.DOWN


func build() -> void:
	var pole := MeshInstance3D.new()
	var pm := CylinderMesh.new()
	pm.top_radius = 0.04
	pm.bottom_radius = 0.05
	pm.height = POLE_HEIGHT
	pole.mesh = pm
	var grey := StandardMaterial3D.new()
	grey.albedo_color = Color(0.75, 0.75, 0.78)
	grey.metallic = 0.6
	grey.roughness = 0.4
	pole.material_override = grey
	pole.position.y = POLE_HEIGHT * 0.5
	add_child(pole)

	_sock = Node3D.new()
	_sock.position.y = POLE_HEIGHT
	add_child(_sock)
	var orange := StandardMaterial3D.new()
	orange.albedo_color = Color(1.0, 0.38, 0.05)
	orange.cull_mode = BaseMaterial3D.CULL_DISABLED
	var white := StandardMaterial3D.new()
	white.albedo_color = Color(0.95, 0.95, 0.95)
	white.cull_mode = BaseMaterial3D.CULL_DISABLED
	var r0 := 0.32
	var r1 := 0.16
	for i in 5:
		var band := MeshInstance3D.new()
		var cm := CylinderMesh.new()
		cm.cap_top = false
		cm.cap_bottom = false
		cm.height = SOCK_LENGTH / 5.0
		cm.top_radius = lerpf(r0, r1, i / 5.0)
		cm.bottom_radius = lerpf(r0, r1, (i + 1) / 5.0)
		band.mesh = cm
		band.material_override = orange if i % 2 == 0 else white
		band.rotation_degrees.x = -90
		band.position.z = -(i + 0.5) * SOCK_LENGTH / 5.0
		_sock.add_child(band)


func update_wind(wind: Vector3, delta: float) -> void:
	var horiz := Vector3(wind.x, 0, wind.z)
	var speed := horiz.length()
	var lift := clampf(speed / FULL_WIND, 0.0, 1.0)
	var down_angle := (1.0 - lift) * deg_to_rad(80.0)
	var flat := horiz / speed if speed > 0.05 else Vector3(_dir.x, 0, _dir.z).normalized()
	if flat.length() < 0.5:
		flat = Vector3.FORWARD
	var want := (flat * cos(down_angle) + Vector3.DOWN * sin(down_angle)).normalized()
	_dir = _dir.slerp(want, clampf(delta * 3.0, 0.0, 1.0)).normalized()
	var up := Vector3.UP if absf(_dir.dot(Vector3.UP)) < 0.98 else Vector3.RIGHT
	_sock.basis = Basis.looking_at(_dir, up)
