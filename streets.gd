extends Node

# Expand the city from the native map to make space for wider carriageways.
# Keep authored sidewalk widths and translate connected buildings intact.
const TYRE_HALF := 0.16
const KERB_GAP := 0.1
const KERB_FIX := 0.2
const KERB_LIFT := 0.35
const ZEBRA_SLACK := 0.75
const POLE_FOOT := Vector3(-2.589,0,2.061)
const POLE_CLEAR := 0.7
const TIDY_EVERY := 5.0
const WALK_TOP := 0.15
var last_report: Dictionary = {}
var expansion: RefCounted
var _world: Node
var _carriageways: Array[Dictionary] = []
var _no_walk: Array = []
var _standing := {}
var _pole_count := -1
var _tidy_left := TIDY_EVERY
const MAINTENANCE_BUDGET_US := 500
const POLE_GRID_SIZE := 12.0
var _pole_grid: Dictionary = {}
var _pole_signature := 0
var _detour_queue: Array = []
var _parking_queue: Array = []
var _detour_index := 0
var _parking_index := 0

func _mod_init(hood, _mod: Dictionary) -> void:
	Engine.set_meta(&"better_roads", self)
	# The traffic part: a child with a fixed name, so its network calls reach the same node on
	# every player's machine.
	var traffic: Node = (load(get_script().resource_path.get_base_dir().path_join("traffic.gd")) as GDScript).new()
	traffic.name = "Traffic"
	add_child(traffic)
	traffic.call(&"_mod_init", hood, _mod)
	# Let the original city and other mods finish their normal world setup.
	hood.world.on_ready(func(world: Node) -> void: apply.call_deferred(world))

func apply(world: Node) -> void:
	_world = world
	preload("layout.gd").apply(world,self)

static func _translate(node: Node3D, move: Vector3) -> void:
	var bodies := node.find_children("*","PhysicsBody3D",true,false)
	if node is PhysicsBody3D: bodies.append(node)
	var poses: Array[Transform3D] = []
	for body in bodies: poses.append(body.global_transform)
	var npc_yaws: Dictionary = {}
	for body in bodies:
		if body is Npc: npc_yaws[body] = body.world_yaw()
	node.global_position += move
	for i in bodies.size():
		var body: Node3D = bodies[i]
		var pose := poses[i]
		pose.origin += move
		body.global_transform = pose
		for property in body.get_property_list():
			var key := String(property.name)
			if key == "net_position":
				body.set(key,body.get(key)+move)
			elif key in ["_spawn_xform","_home_xform","_pose_guard"]:
				var cached: Transform3D = body.get(key)
				cached.origin += move
				body.set(key,cached)
		if body is Npc:
			# AI and vendor recovery retain world-space posts independently of
			# their parent. Otherwise they walk/respawn back into the old room.
			body.home_position += move
			body.set_world_yaw(npc_yaws[body])
			body.net_yaw = npc_yaws[body]
			for key in [&"_ground_home_at",&"_ground_ref",&"_ground_last"]:
				var at: Vector3 = body.get(key)
				if at.is_finite(): body.set(key,at+move)
			if VendorGuard.keeps(body):
				var post: RefCounted = VendorGuard.current.get("_posts")[body]
				post.set("at",post.get("at")+move)
		body.reset_physics_interpolation()
		if body is Knockable and body._listed:body._place()

static func _rect(box: AABB) -> Rect2:
	return Rect2(Vector2(box.position.x,box.position.z),Vector2(box.size.x,box.size.z))

static func bounds(node: Node3D) -> AABB:
	var box := AABB()
	var first := true
	var meshes := node.find_children("*", "MeshInstance3D", true, false)
	if node is MeshInstance3D: meshes.append(node)
	for mesh in meshes:
		var part: AABB = mesh.global_transform * mesh.get_aabb()
		box = part if first else box.merge(part)
		first = false
	return box

func _clear_of_roads(at: Vector3) -> bool:
	for band in _carriageways:
		var line: PackedVector3Array = band.line
		for i in line.size()-1:
			var a := Vector2(line[i].x,line[i].z)
			var ab := Vector2(line[i+1].x,line[i+1].z)-a
			var off := Vector2(at.x,at.z)-a
			var t := off.dot(ab)/maxf(ab.length_squared(),0.001)
			if t<0.0 or t>1.0 or absf(at.y-lerpf(line[i].y,line[i+1].y,t))>1.2: continue
			if (off-ab*t).length()<float(band.half)+0.6: return false
	return true

static func _on_new_sidewalk(at: Vector3, bands: Array[Dictionary]) -> bool:
	for band in bands:
		var line: PackedVector3Array = band.line
		for i in line.size()-1:
			var shift: Vector3 = band.center_shift
			var a := Vector2(line[i].x+shift.x,line[i].z+shift.z)
			var ab := Vector2(line[i+1].x+shift.x,line[i+1].z+shift.z)-a
			var off := Vector2(at.x,at.z)-a
			var t := off.dot(ab)/maxf(ab.length_squared(),0.001)
			if t<0.0 or t>1.0 or absf(at.y-lerpf(line[i].y,line[i+1].y,t))>1.2: continue
			var d := (off-ab*t).length()-float(band.half)-float(band.give)
			if d>=0.6 and d<=float(band.walk)-0.6: return true
	return false

func _safe_sidewalk(at: Vector3,bands: Array[Dictionary]) -> Vector3:
	if _clear_of_roads(at): return at
	# At a junction/driveway, slide along the pavement to the closest safe spot.
	for radius: float in [0.75,1.5,2.5,4.0,6.0]:
		for direction in [Vector3.RIGHT,Vector3.LEFT,Vector3.FORWARD,Vector3.BACK,Vector3(1,0,1).normalized(),Vector3(-1,0,1).normalized(),Vector3(1,0,-1).normalized(),Vector3(-1,0,-1).normalized()]:
			var candidate: Vector3 = at+direction*radius
			if _on_new_sidewalk(candidate,bands) and _clear_of_roads(candidate): return candidate
	return at

func kerb_spot(car: Vehicle) -> Dictionary:
	var at := car.global_position
	var track := 0.0   # half the distance between its left and right wheels' middles
	var base := 0.0    # the distance between its front and back wheels
	for node in car.find_children("*","VehicleWheel3D",true,false):
		var hub := car.to_local((node as Node3D).global_position)
		track = maxf(track,absf(hub.x))
		base = maxf(base,absf(hub.z)*2.0)
	if track <= 0.0: return {}
	var flat := Vector2(at.x,at.z)
	for street in _carriageways:
		if not street.kerb: continue   # alleys run up against walls, not kerbs
		var line: PackedVector3Array = street.line
		for i in line.size()-1:
			var a := Vector2(line[i].x,line[i].z)
			var ab := Vector2(line[i+1].x,line[i+1].z)-a
			var t := (flat-a).dot(ab)/maxf(ab.length_squared(),0.0001)
			if t < 0.0 or t > 1.0 or absf(at.y-lerpf(line[i].y,line[i+1].y,t)) > 1.2: continue
			var off := flat-(a+ab*t)
			var d := off.length()
			var half := float(street.half)
			if d <= half*0.3 or d > half: continue
			var n := Vector3(off.x/d,0.0,off.y/d)
			return {"band":street.band, "move":n*(half-track-TYRE_HALF-KERB_GAP-d), "along":Vector3(ab.x,0.0,ab.y).normalized(),
					"size":Vector3((track+TYRE_HALF)*2.0,1.2,base+2.0), "road":lerpf(line[i].y,line[i+1].y,t)}
	return {}

func _build_no_walk(world: Node) -> int:
	var rects: Array = []
	for node in world.find_children("*","Node3D",true,false):
		var road := node as CBRoad
		if road == null or road.kind != CBRoad.Kind.ROAD or road.preview or not road.crosswalks or road.points.size() < 2: continue
		road.set(&"_geo_dirty",true)
		var zebras: Array[Vector2] = []
		for j: Dictionary in road._find_junctions():
			var sn := float(j.sin)
			var w := float(j.hb)/sn
			var sw := float(j.other_sw)
			var gap := 0.3 if sw > 0.0 else 0.6
			var depth := maxf(2.0,sw/sn-0.6) if sw > 0.0 else 3.0
			for side in 2:
				if not bool((j.a_arms as Array)[side]): continue
				var near := float(j.s)+(1.0 if side == 1 else -1.0)*(w+gap)
				var far := near+(1.0 if side == 1 else -1.0)*depth
				zebras.append(Vector2(minf(near,far)-ZEBRA_SLACK,maxf(near,far)+ZEBRA_SLACK))
		var half := road.width*0.5
		var along := 0.0
		for i in road.points.size()-1:
			var p0 := road.to_global(road.points[i])
			var p1 := road.to_global(road.points[i+1])
			var seg := Vector2(p1.x-p0.x,p1.z-p0.z).length()
			if seg < 0.01: continue
			for piece: Vector2 in CBRoad._minus(Vector2(along,along+seg),zebras):
				var a := p0.lerp(p1,(piece.x-along)/seg)
				var b := p0.lerp(p1,(piece.y-along)/seg)
				var a2 := Vector2(a.x,a.z)
				var b2 := Vector2(b.x,b.z)
				rects.append([a2,(b2-a2).normalized(),piece.y-piece.x,half,(a.y+b.y)*0.5,Rect2(a2,Vector2.ZERO).expand(b2).grow(half)])
			along += seg
	_no_walk = rects
	return rects.size()

func jaywalks(path: PackedVector3Array) -> bool:
	if _no_walk.is_empty() or path.size() < 2:
		return false
	# Every wandering NPC asks this for each walk it considers, so only the no-walk strips the
	# walk's own box touches are tested, not all of them at every step.
	var box := Rect2(Vector2(path[0].x, path[0].z), Vector2.ZERO)
	for p: Vector3 in path:
		box = box.expand(Vector2(p.x, p.z))
	var rects: Array = []
	for r: Array in _no_walk:
		if (r[5] as Rect2).intersects(box, true):
			rects.append(r)
	if rects.is_empty():
		return false
	var start := path[0]
	for i in path.size()-1:
		var steps := maxi(int(ceil(path[i].distance_to(path[i+1])/0.75)),1)
		for k in steps+1:
			var at := path[i].lerp(path[i+1],float(k)/float(steps))
			if at.distance_to(start) < 1.5: continue
			var flat := Vector2(at.x,at.z)
			for r: Array in rects:
				if not (r[5] as Rect2).has_point(flat) or absf(at.y-float(r[4])) > 1.5: continue
				var rel: Vector2 = flat-(r[0] as Vector2)
				var t := rel.dot(r[1] as Vector2)
				if t >= 0.0 and t <= float(r[2]) and absf(rel.cross(r[1] as Vector2)) <= float(r[3]):
					return true
	return false

func _detour_poles() -> void:
	var poles := PackedVector3Array()
	for node in get_tree().get_nodes_in_group(CBRoad.GROUP):
		if not is_instance_valid(_world) or not _world.is_ancestor_of(node): continue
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
	_detour_queue = get_tree().get_nodes_in_group(PedestrianPath.GROUP)
	_detour_index = 0

func _detour_path(path: PedestrianPath) -> void:
	if not is_instance_valid(path) or path.curve == null or not _world.is_ancestor_of(path): return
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

func _maintenance_slice() -> void:
	if not is_instance_valid(_world):
		_detour_queue.clear()
		_parking_queue.clear()
		return
	var deadline := Time.get_ticks_usec() + MAINTENANCE_BUDGET_US
	while _detour_index < _detour_queue.size():
		var path = _detour_queue[_detour_index]
		_detour_index += 1
		if is_instance_valid(path): _detour_path(path)
		if Time.get_ticks_usec() >= deadline: return
	while _parking_index < _parking_queue.size():
		var car = _parking_queue[_parking_index]
		_parking_index += 1
		if is_instance_valid(car) and car.is_inside_tree() and car.linear_velocity.length() <= 0.3 and absf(car.net_speed) <= 0.3:
			_kerb_park(car)
		if Time.get_ticks_usec() >= deadline: return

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

func _kerb_park(car: Vehicle) -> void:
	if car.is_occupied() or car._is_traffic() or car.is_wrecked() or car.is_owned() or car.has_siren():
		return
	if car.last_driver_peer != 0 or car.has_meta(&"gang_cruiser") or car.has_meta(&"quest_no_save") or car.has_meta(&"hood_hold"):
		return
	if car.get_node_or_null(^"CargoBay") != null or int(car.get(&"_lockpick_peer")) != 0:
		return
	var spot := kerb_spot(car)
	if spot.is_empty():
		return
	var along: Vector3 = spot["along"]
	var fwd: Vector3 = car._world_forward()
	fwd.y = 0.0
	if fwd.dot(along) < 0.0:
		along = -along
	var turn := atan2(fwd.cross(along).y, fwd.dot(along))
	if (spot["move"] as Vector3).length() < KERB_FIX and absf(turn) < 0.08:
		return
	var at := car.global_position + (spot["move"] as Vector3)
	if not _room_for(car, Vector3(at.x, float(spot["road"]), at.z), along, spot["size"]):
		return   # another car, a post or someone is there: leave it where it is
	car.park_on_ground(at, car.rotation.y + turn)

func _room_for(car: Vehicle, at: Vector3, along: Vector3, size: Vector3) -> bool:
	var box := BoxShape3D.new()
	box.size = size
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = box
	query.transform = Transform3D(Basis(along.cross(Vector3.UP).normalized(), Vector3.UP, -along).orthonormalized(),
			at + Vector3.UP * (KERB_LIFT + size.y * 0.5))
	query.collision_mask = CribParking.MASK
	query.exclude = [car.get_rid()]
	return car.get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty()

func _street_level(at: Vector2, widened_only: bool = false) -> float:
	var best := 30.0
	var level := NAN
	for street in _carriageways:
		if not street.kerb: continue
		if widened_only and street.band == null: continue
		var line: PackedVector3Array = street.line
		for i in line.size()-1:
			var a := Vector2(line[i].x,line[i].z)
			var b := Vector2(line[i+1].x,line[i+1].z)
			var near := Geometry2D.get_closest_point_to_segment(at,a,b)
			var d := near.distance_to(at)
			if d < best:
				best = d
				var t := near.distance_to(a) / maxf(a.distance_to(b), 0.0001)
				level = lerpf(line[i].y,line[i+1].y,t) + WALK_TOP
	return level

func _process(delta: float) -> void:
	_maintenance_slice()
	_tidy_left -= delta
	if _tidy_left > 0 or _carriageways.is_empty(): return
	_tidy_left = TIDY_EVERY
	_detour_poles()
	# Authored parking is preserved; never relocate stationary cars during play.
