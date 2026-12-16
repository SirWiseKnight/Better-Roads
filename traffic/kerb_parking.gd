extends RefCounted

const TYRE_HALF := 0.16
const KERB_GAP := 0.1
const KERB_FIX := 0.2
const KERB_LIFT := 0.35

static func kerb_spot(car: Vehicle, carriageways: Array[Dictionary]) -> Dictionary:
	var at := car.global_position
	var track := 0.0   # half the distance between its left and right wheels' middles
	var base := 0.0    # the distance between its front and back wheels
	for node in car.find_children("*","VehicleWheel3D",true,false):
		var hub := car.to_local((node as Node3D).global_position)
		track = maxf(track,absf(hub.x))
		base = maxf(base,absf(hub.z)*2.0)
	if track <= 0.0: return {}
	var flat := Vector2(at.x,at.z)
	for street in carriageways:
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

static func apply(car: Vehicle, carriageways: Array[Dictionary]) -> void:
	if car.is_occupied() or car._is_traffic() or car.is_wrecked() or car.is_owned() or car.has_siren():
		return
	if car.last_driver_peer != 0 or car.has_meta(&"gang_cruiser") or car.has_meta(&"quest_no_save") or car.has_meta(&"hood_hold"):
		return
	if car.get_node_or_null(^"CargoBay") != null or int(car.get(&"_lockpick_peer")) != 0:
		return
	var spot := kerb_spot(car,carriageways)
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

static func _room_for(car: Vehicle, at: Vector3, along: Vector3, size: Vector3) -> bool:
	var box := BoxShape3D.new()
	box.size = size
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = box
	query.transform = Transform3D(Basis(along.cross(Vector3.UP).normalized(), Vector3.UP, -along).orthonormalized(),
			at + Vector3.UP * (KERB_LIFT + size.y * 0.5))
	query.collision_mask = CribParking.MASK
	query.exclude = [car.get_rid()]
	return car.get_world_3d().direct_space_state.intersect_shape(query, 1).is_empty()
