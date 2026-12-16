extends RefCounted

const SIGNAL_PIVOT := Vector3(-2.589, 0.0, 2.061)  # the pole's foot, in the light's own space
const SIGNAL_ARM := Vector3(1.0, 0.0, -1.0)        # the way its arm reaches out
const SIGNAL_REACH := 20.0      # a pole stands at most this far from its junction's centre
const SIGNAL_HEADS := [Vector3(2.67717,5.33615,-2.224478),Vector3(2.71165,5.33615,-1.239932),Vector3(2.133039,5.33615,-1.70805)]
const SIGNAL_HEAD_CLEAR := 1.05 # horizontal clearance between separate poles' head centres

# The town's traffic lights: every road the game builds with traffic lights puts a pole on
# corners of its junctions (CBRoad, "TrafficLights"), its arm reaching diagonally in over the
# junction. A pole's arm points at the junction's centre, so poles whose arms meet (or face
# each other across it) share a junction, and the centre is where they meet. Each junction
# gets its own copy of the lights' material with the signal shader as a second pass on top.
static func find(world: Node, shader: Shader, mask: Texture2D) -> Array[Dictionary]:
	var junctions: Array[Dictionary] = []
	var poles: Array[Dictionary] = []
	for node: Node in world.get_tree().get_nodes_in_group(CBRoad.GROUP):
		if not world.is_ancestor_of(node): continue
		var road := node as CBRoad
		if road == null:
			continue
		for root: Node in road.get_children(true):
			if root.name != &"TrafficLights":
				continue
			for light: Node in root.get_children():
				var mesh := light.get_node_or_null(^"Mesh") as MeshInstance3D
				if mesh != null:
					var xf := (light as Node3D).global_transform
					var arm := (xf.basis * SIGNAL_ARM).slide(Vector3.UP).normalized()
					poles.append({"mesh": mesh, "at": xf * SIGNAL_PIVOT, "arm": arm})
	var found: Array[Dictionary] = []
	for i in poles.size():
		for k in range(i + 1, poles.size()):
			var centre := _meeting(poles[i], poles[k])
			if centre == Vector3.INF:
				continue
			var j := _junction_near(found, centre)
			if j.is_empty():
				j = {"at": centre, "poles": []}
				found.append(j)
			for p: Dictionary in [poles[i], poles[k]]:
				if not (j["poles"] as Array).has(p):
					j["poles"].append(p)
	# A pole with no partner (the other corner fell in a hole): its junction is where poles
	# usually stand from theirs, along its arm.
	var reach := 0.0
	var paired := 0
	for j: Dictionary in found:
		for p: Dictionary in j["poles"]:
			reach += Vector2((p["at"] as Vector3).x - (j["at"] as Vector3).x, (p["at"] as Vector3).z - (j["at"] as Vector3).z).length()
			paired += 1
	reach = reach / paired if paired > 0 else 11.0
	for p: Dictionary in poles:
		var alone := true
		for j: Dictionary in found:
			alone = alone and not (j["poles"] as Array).has(p)
		if not alone:
			continue
		var centre: Vector3 = (p["at"] as Vector3) + (p["arm"] as Vector3) * reach
		var j := _junction_near(found, centre)
		if j.is_empty():
			j = {"at": centre, "poles": []}
			found.append(j)
		j["poles"].append(p)
	# Same order and the same timing on every player's machine.
	found.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return Vector2((a["at"] as Vector3).x, (a["at"] as Vector3).z) < Vector2((b["at"] as Vector3).x, (b["at"] as Vector3).z))
	for j: Dictionary in found:
		var pass_mat := ShaderMaterial.new()
		pass_mat.shader = shader
		pass_mat.set_shader_parameter(&"mask", mask)
		var dressed := {}   # the lights' own material -> this junction's copy with the lamps on top
		for p: Dictionary in j["poles"]:
			var mesh := p["mesh"] as MeshInstance3D
			if not is_instance_valid(mesh) or mesh.mesh == null:
				continue
			for i in mesh.mesh.get_surface_count():
				var own := mesh.mesh.surface_get_material(i) as BaseMaterial3D
				if own == null or own.resource_name != "traffic_light":
					continue
				if not dressed.has(own):
					var copy := own.duplicate() as BaseMaterial3D
					copy.next_pass = pass_mat
					dressed[own] = copy
					pass_mat.set_shader_parameter(&"lens", own.albedo_texture)
				mesh.set_surface_override_material(i, dressed[own])
		junctions.append({"at": j["at"], "offset": float(junctions.size()) * 5.0, "mat": pass_mat, "shown": Vector2i(-1, -1)})
	# A widened, staggered junction can aim two neighbouring arms into the
	# same space. Shift crowded poles along their shared kerb, only where the
	# original pavement elevation continues. Keep the junction clocks/centres.
	_space_signals(poles)
	return junctions


static func _signal_gap(a: MeshInstance3D,b: MeshInstance3D,move_a: Vector3,move_b: Vector3) -> float:
	var gap := INF
	for head_a: Vector3 in SIGNAL_HEADS:
		for head_b: Vector3 in SIGNAL_HEADS:
			var offset := a.to_global(head_a)+move_a-b.to_global(head_b)-move_b
			gap=minf(gap,offset.length())
	return gap


static func _signal_pavement(at: Vector3,space: PhysicsDirectSpaceState3D,exclude: Array[RID]) -> bool:
	var ray := PhysicsRayQueryParameters3D.create(at+Vector3.UP*.35,at-Vector3.UP*.35,1)
	ray.exclude=exclude
	var floor_hit := space.intersect_ray(ray)
	if floor_hit.is_empty() or floor_hit.normal.y<.9 or absf(floor_hit.position.y-at.y)>.035:return false
	var shape := CylinderShape3D.new()
	shape.radius=.18;shape.height=1.8
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape=shape;query.collision_mask=1;query.exclude=exclude
	query.transform=Transform3D(Basis.IDENTITY,at+Vector3.UP*.95)
	return space.intersect_shape(query,1).is_empty()


static func _space_signals(poles: Array[Dictionary]) -> void:
	if poles.is_empty():return
	var space: PhysicsDirectSpaceState3D = poles[0].mesh.get_world_3d().direct_space_state
	for i in poles.size():
		for k in range(i+1,poles.size()):
			var a: Dictionary = poles[i]
			var b: Dictionary = poles[k]
			if a.at.distance_to(b.at)>6 or _signal_gap(a.mesh,b.mesh,Vector3.ZERO,Vector3.ZERO)>=SIGNAL_HEAD_CLEAR:continue
			var along: Vector3 = (a.at-b.at).slide(Vector3.UP).normalized()
			if along.length_squared()<.5:continue
			var exclude: Array[RID] = []
			for mesh: MeshInstance3D in [a.mesh,b.mesh]:
				var pole := mesh.get_parent() as Node3D
				if pole is CollisionObject3D:exclude.append(pole.get_rid())
				for body: CollisionObject3D in pole.find_children("*","CollisionObject3D",true,false):exclude.append(body.get_rid())
			for step in range(1,9):
				var move := along*float(step)*.1
				if _signal_gap(a.mesh,b.mesh,move,-move)<SIGNAL_HEAD_CLEAR:continue
				if not _signal_pavement(a.at+move,space,exclude) or not _signal_pavement(b.at-move,space,exclude):continue
				(a.mesh.get_parent() as Node3D).global_position+=move
				(b.mesh.get_parent() as Node3D).global_position-=move
				a.at+=move;b.at-=move
				break


# Where two poles' arms meet: the junction they both stand at, or INF if they don't share one.
static func _meeting(a: Dictionary, b: Dictionary) -> Vector3:
	var p: Vector3 = a["at"]
	var q: Vector3 = b["at"]
	var u: Vector3 = a["arm"]
	var v: Vector3 = b["arm"]
	var gap := q - p
	gap.y = 0.0
	if gap.length() > SIGNAL_REACH * 2.0:
		return Vector3.INF
	var cross := u.x * v.z - u.z * v.x
	if absf(cross) < 0.2:
		# Facing each other from opposite corners: the centre is half way.
		if u.dot(v) > -0.9 or absf(u.x * gap.z - u.z * gap.x) > 1.5 or gap.dot(u) <= 0.0:
			return Vector3.INF
		return p + gap * 0.5
	var t := (gap.x * v.z - gap.z * v.x) / cross
	var s := (gap.x * u.z - gap.z * u.x) / cross
	if t <= 0.0 or s <= 0.0 or t > SIGNAL_REACH or s > SIGNAL_REACH:
		return Vector3.INF
	return p + u * t


static func _junction_near(found: Array[Dictionary], at: Vector3) -> Dictionary:
	for j: Dictionary in found:
		if Vector2((j["at"] as Vector3).x - at.x, (j["at"] as Vector3).z - at.z).length() < 6.0:
			return j
	return {}
