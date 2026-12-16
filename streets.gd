extends Node

# Expand the city from the native map to make space for wider carriageways.
# Keep authored sidewalk widths and translate connected buildings intact.
const KerbParking := preload("traffic/kerb_parking.gd")
const TIDY_EVERY := 5.0
const WALK_TOP := 0.15
var last_report: Dictionary = {}
var expansion: RefCounted
var _world: Node
var _carriageways: Array[Dictionary] = []
var _standing := {}
var _pole_count := -1
var _tidy_left := TIDY_EVERY
const MAINTENANCE_BUDGET_US := 500
var _parking_queue: Array = []
var _parking_index := 0

var _crosswalks := preload("pedestrians/crosswalks.gd").new()
var _pole_detours := preload("pedestrians/pole_detours.gd").new()

func _mod_init(hood, _mod: Dictionary) -> void:
	Engine.set_meta(&"better_roads", self)
	# The traffic part: a child with a fixed name, so its network calls reach the same node on
	# every player's machine.
	var traffic: Node = (load(get_script().resource_path.get_base_dir().path_join("traffic/traffic.gd")) as GDScript).new()
	traffic.name = "Traffic"
	add_child(traffic)
	traffic.call(&"_mod_init", hood, _mod)
	# Let the original city and other mods finish their normal world setup.
	hood.world.on_ready(func(world: Node) -> void: apply.call_deferred(world))

func apply(world: Node) -> void:
	_world = world
	preload("city/layout.gd").apply(world,self)

static func _rect(box: AABB) -> Rect2:
	return Rect2(Vector2(box.position.x,box.position.z),Vector2(box.size.x,box.size.z))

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
	return KerbParking.kerb_spot(car,_carriageways)

func jaywalks(path: PackedVector3Array) -> bool:
	return _crosswalks.jaywalks(path)

func _maintenance_slice() -> void:
	if not is_instance_valid(_world):
		_pole_detours.clear_queue()
		_parking_queue.clear()
		return
	var deadline := Time.get_ticks_usec() + MAINTENANCE_BUDGET_US
	if not _pole_detours.run_pending(_world,deadline): return
	while _parking_index < _parking_queue.size():
		var car = _parking_queue[_parking_index]
		_parking_index += 1
		if is_instance_valid(car) and car.is_inside_tree() and car.linear_velocity.length() <= 0.3 and absf(car.net_speed) <= 0.3:
			KerbParking.apply(car,_carriageways)
		if Time.get_ticks_usec() >= deadline: return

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
	_pole_detours.find_poles(_world,get_tree())
	# Authored parking is preserved; never relocate stationary cars during play.
