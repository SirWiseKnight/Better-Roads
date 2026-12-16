extends RefCounted

const POLE_FOOT := Vector3(-2.589,0,2.061)
const POLE_CLEAR := 0.7
const POLE_GRID_SIZE := 12.0

var _pole_grid: Dictionary = {}
var _pole_signature := 0
var _detour_queue: Array = []
var _detour_index := 0

func reset() -> void:
	_pole_signature = 0
	_detour_queue.clear()

func clear_queue() -> void:
	_detour_queue.clear()

func run_pending(world: Node, deadline: int) -> bool:
	while _detour_index < _detour_queue.size():
		var path = _detour_queue[_detour_index]
		_detour_index += 1
		if is_instance_valid(path): _detour_path(path,world)
		if Time.get_ticks_usec() >= deadline: return false
	return true

func find_poles(world: Node, tree: SceneTree) -> void:
	var poles := PackedVector3Array()
	for node in tree.get_nodes_in_group(CBRoad.GROUP):
		if not is_instance_valid(world) or not world.is_ancestor_of(node): continue
		for root: Node in node.get_children(true):
			if root.name == &"TrafficLights":
				for light: Node3D in root.get_children(): poles.append(light.global_transform * POLE_FOOT)
			elif root.name == &"Lamps":
				for lamp: Node3D in root.get_children(): poles.append(lamp.global_position)
	var signature := hash(poles)
	if signature == _pole_signature: return
	_pole_signature = signature
	_pole_grid.clear()
	for pole in poles:
		var cell := Vector2i(floori(pole.x / POLE_GRID_SIZE), floori(pole.z / POLE_GRID_SIZE))
		if not _pole_grid.has(cell): _pole_grid[cell] = PackedVector3Array()
		_pole_grid[cell].append(pole)
	_detour_queue = tree.get_nodes_in_group(PedestrianPath.GROUP)
	_detour_index = 0

func _detour_path(path: PedestrianPath, world: Node) -> void:
	if not is_instance_valid(path) or path.curve == null or not world.is_ancestor_of(path): return
	if not path.has_meta(&"better_cars_unpoled"):
		path.set_meta(&"better_cars_unpoled", path.curve.duplicate(true))
	var base: Curve3D = path.get_meta(&"better_cars_unpoled")
	var points := PackedVector3Array()
	for i in base.point_count: points.append(path.to_global(base.get_point_position(i)))
	if points.is_empty(): return
	var box := Rect2(Vector2(points[0].x, points[0].z), Vector2.ZERO)
	for point in points: box = box.expand(Vector2(point.x, point.z))
	box = box.grow(POLE_CLEAR)
	var nearby := PackedVector3Array()
	for x in range(floori(box.position.x / POLE_GRID_SIZE), floori(box.end.x / POLE_GRID_SIZE) + 1):
		for z in range(floori(box.position.y / POLE_GRID_SIZE), floori(box.end.y / POLE_GRID_SIZE) + 1):
			nearby.append_array(_pole_grid.get(Vector2i(x, z), PackedVector3Array()))
	var adjusted := _around_poles(points, nearby)
	if adjusted == points:
		if path.has_meta(&"better_roads_detoured"):
			path.curve = base.duplicate(true)
			path.remove_meta(&"better_roads_detoured")
		return
	var curve := Curve3D.new()
	curve.bake_interval = base.bake_interval
	curve.up_vector_enabled = false
	for at in adjusted:
		if curve.point_count > 0 and path.to_global(curve.get_point_position(curve.point_count - 1)).distance_to(at) < 0.01: continue
		curve.add_point(path.to_local(at))
	path.curve = curve
	path.set_meta(&"better_roads_detoured", true)

static func _around_poles(points: PackedVector3Array, poles: PackedVector3Array) -> PackedVector3Array:
	var out := PackedVector3Array()
	for i in points.size():
		var p := _off_pole(points[i], poles)
		if not out.is_empty():
			var a := out[-1]
			var a2 := Vector2(a.x, a.z)
			var ab := Vector2(p.x, p.z) - a2
			var length := ab.length()
			var detours: Array = []   # [share of the way along, point]
			if length > 0.01:
				for pole in poles:
					if absf(pole.y - lerpf(a.y, p.y, 0.5)) > 2.5:
						continue
					var f := Vector2(pole.x, pole.z)
					var t := clampf((f - a2).dot(ab) / (length * length), 0.0, 1.0)
					if t <= 0.0 or t >= 1.0:
						continue
					var near := a2 + ab * t
					if near.distance_to(f) >= POLE_CLEAR:
						continue
					var away := near - f
					away = away.normalized() if away.length() > 0.05 else Vector2(-ab.y, ab.x) / length
					var side := f + away * POLE_CLEAR
					detours.append([t, Vector3(side.x, lerpf(a.y, p.y, t), side.y)])
			detours.sort_custom(func(x: Array, y: Array) -> bool: return float(x[0]) < float(y[0]))
			for d: Array in detours:
				out.append(d[1])
		out.append(p)
	return out

static func _off_pole(at: Vector3, poles: PackedVector3Array) -> Vector3:
	for pole in poles:
		var off := Vector2(at.x - pole.x, at.z - pole.z)
		if absf(pole.y - at.y) > 2.5 or off.length() >= POLE_CLEAR:
			continue
		off = off.normalized() if off.length() > 0.05 else Vector2(1.0, 0.0)
		return Vector3(pole.x + off.x * POLE_CLEAR, at.y, pole.z + off.y * POLE_CLEAR)
	return at
