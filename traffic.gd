extends Node

# Intersection signals and corner braking only. HOOD owns vehicle lifecycle.

# ---- traffic lights
const GREEN_SECONDS := 14.0
const YELLOW_SECONDS := 3.0
const ALL_RED_SECONDS := 1.5
const CYCLE := 2.0 * (GREEN_SECONDS + YELLOW_SECONDS + ALL_RED_SECONDS)
const STOP_BACK := 10.0         # metres from a junction's centre to its stop line
const APPROACH_WIDTH := 7.0     # how far off a junction's line a car can be and still be entering it
const LOOK_AHEAD := 45.0        # metres ahead a car starts caring about a light
const BRAKE_DECEL := 3.0        # m/s² traffic plans its stops with

# ---- the town's traffic light poles (scenes/world/city/pieces/ShopProps/TrafficLight.tscn)
const SIGNAL_PIVOT := Vector3(-2.589, 0.0, 2.061)  # the pole's foot, in the light's own space
const SIGNAL_ARM := Vector3(1.0, 0.0, -1.0)        # the way its arm reaches out
const SIGNAL_REACH := 20.0      # a pole stands at most this far from its junction's centre
const SIGNAL_HEADS := [Vector3(2.67717,5.33615,-2.224478),Vector3(2.71165,5.33615,-1.239932),Vector3(2.133039,5.33615,-1.70805)]
const SIGNAL_HEAD_CLEAR := 1.05 # horizontal clearance between separate poles' head centres

# Second pass over the lights' own material: the lens of the current colour glows, the other
# two go dark. Each head faces along a street; heads facing along Z show the north-south light.
const SIGNAL_SHADER := """
shader_type spatial;
render_mode unshaded, depth_draw_never, shadows_disabled, fog_disabled;
uniform sampler2D mask : filter_nearest, hint_default_black;
uniform sampler2D lens : filter_nearest, source_color;
uniform int ns = 0;
uniform int ew = 0;
void fragment() {
	vec4 m = texture(mask, UV);
	float lamp = max(m.r, max(m.g, m.b));
	if (lamp < 0.05) {
		discard;
	}
	// The imported box has smoothed corner normals. NORMAL changes direction
	// across one flat lens face and would select both NS and EW phases there.
	// Position derivatives give the actual planar face direction instead.
	vec3 face_normal = normalize(cross(dFdx(VERTEX), dFdy(VERTEX)));
	vec3 n = (INV_VIEW_MATRIX * vec4(face_normal, 0.0)).xyz;
	int state = abs(n.z) >= abs(n.x) ? ns : ew;
	float on = state == 2 ? m.r : (state == 1 ? m.g : m.b);
	vec3 glass = texture(lens, UV).rgb;
	vec3 glow = vec3(1.0, 0.12, 0.06) * m.r + vec3(1.0, 0.7, 0.12) * m.g + vec3(0.15, 1.0, 0.4) * m.b;
	ALBEDO = on > 0.05 ? glass * 1.4 + glow * 1.6 : glass * 0.15;
}
"""

# ---- corners
const CORNER_TIGHT := 0.7       # rad of heading change ahead that counts as a sharp turn
const CORNER_EASY := 0.3
const CORNER_TIGHT_SPEED := 4.5 # m/s
const CORNER_EASY_SPEED := 6.5

enum { GREEN, YELLOW, RED }

var _junctions: Array[Dictionary] = []   # {at: Vector3, offset: float, mat: ShaderMaterial, shown: Vector2i}
var _signal_mask: Texture2D
var _signal_shader: Shader
var _signal_tick := 0.0
var _signal_owner: Node
var _compat_left := 0.0
var _scan_left := 0.0                    # seconds to the next look for the town's traffic lights
var _world: Node

func _mod_init(hood, _mod: Dictionary) -> void:
	var dir: String = get_script().resource_path.get_base_dir()
	_signal_mask = hood.assets.texture("lamps/lamp_traffic_light.png", dir)
	_signal_shader = Shader.new()
	_signal_shader.code = SIGNAL_SHADER
	Engine.set_meta(&"city_traffic", self)


func _process(delta: float) -> void:
	# The roads put their traffic lights up as they build, so keep looking until they're found
	# (and again after a reload).
	var world := WorldRuntime.current
	if world != _world:
		_world = world
		_junctions.clear()
		_scan_left = 2.0   # the roads rebuild wider first
	if world != null and _junctions.is_empty():
		_scan_left -= delta
		if _scan_left <= 0.0:
			_scan_left = 3.0
			_find_signals(world)
	_compat_left -= delta
	if _compat_left <= 0.0:
		_compat_left = 1.0
		_signal_owner = Engine.get_meta(&"better_cars_signals") if Engine.has_meta(&"better_cars_signals") else null
	if not is_instance_valid(_signal_owner):
		_signal_tick -= delta
		if _signal_tick <= 0.0:
			_signal_tick = 0.1
			_show_signals()


# ---------------------------------------------------------------- traffic lights

# The light a car facing `forward` sees at junction j: north-south traffic goes first.
func phase(j: Dictionary, forward: Vector3) -> int:
	var t := fposmod(Time.get_unix_time_from_system() + float(j["offset"]), CYCLE)
	var half := GREEN_SECONDS + YELLOW_SECONDS + ALL_RED_SECONDS
	if absf(forward.x) > absf(forward.z):
		t = fposmod(t - half, CYCLE)
	if t < GREEN_SECONDS:
		return GREEN
	if t < GREEN_SECONDS + YELLOW_SECONDS:
		return YELLOW
	return RED


# The next junction a car is driving into, with how far its stop line is: {} if none close.
func _junction_ahead(car: Vehicle) -> Dictionary:
	var forward: Vector3 = car._world_forward()
	forward.y = 0.0
	if forward.length_squared() < 0.0001:
		return {}
	forward = forward.normalized()
	var pos := car.global_position
	var best := {}
	for j: Dictionary in _junctions:
		var rel: Vector3 = j["at"] - pos
		if absf(rel.y) > 3.0:
			continue
		rel.y = 0.0
		var ahead := rel.dot(forward)
		if ahead < STOP_BACK - 1.5 or ahead > LOOK_AHEAD:
			continue
		if (rel - forward * ahead).length() > APPROACH_WIDTH:
			continue
		if best.is_empty() or ahead < float(best["ahead"]):
			best = {"j": j, "ahead": ahead, "forward": forward}
	return best


# Distance from the car to the stop line it has to stop at, INF when the way is clear. Read by
# the patched traffic look-ahead, so a red light holds the car like a car in front would.
func light_gap(car: Vehicle) -> float:
	var hit := _junction_ahead(car)
	if hit.is_empty():
		return INF
	var to_line := float(hit["ahead"]) - STOP_BACK
	var light := phase(hit["j"], hit["forward"])
	if light == GREEN:
		return INF
	if light == YELLOW:
		# Too close to stop comfortably: carry on through.
		var speed: float = car._planar_speed()
		if to_line < speed * speed / (2.0 * BRAKE_DECEL):
			return INF
	return maxf(to_line, 0.0)


# The fastest a traffic car should go right now: slow for the turn ahead and for a red light.
func speed_cap(car: Vehicle) -> float:
	var cap := INF
	var gap := light_gap(car)
	if gap < INF:
		cap = sqrt(2.0 * BRAKE_DECEL * maxf(gap - 3.5, 0.0))
	var target: Node3D = car.get(&"_mavs_target")
	var road := target.get_parent() as MavsTrafficPath if target != null else null
	if road != null:
		var at := float(target.get(&"progress"))
		var span := road.length()
		if span <= 0.01:
			return cap
		var now := road.tangent_at(at)
		var turn := 0.0
		for ahead: float in [8.0, 16.0]:
			var next := road.tangent_at(fposmod(at + ahead, span) if road.is_closed_loop() else minf(at + ahead, span))
			if now != Vector3.ZERO and next != Vector3.ZERO:
				turn = maxf(turn, now.angle_to(next))
		if turn > CORNER_TIGHT:
			cap = minf(cap, CORNER_TIGHT_SPEED)
		elif turn > CORNER_EASY:
			cap = minf(cap, CORNER_EASY_SPEED)
	return cap


# The town's traffic lights: every road the game builds with traffic lights puts a pole on
# corners of its junctions (CBRoad, "TrafficLights"), its arm reaching diagonally in over the
# junction. A pole's arm points at the junction's centre, so poles whose arms meet (or face
# each other across it) share a junction, and the centre is where they meet. Each junction
# gets its own copy of the lights' material with SIGNAL_SHADER as a second pass on top.
func _find_signals(world: Node) -> void:
	var poles: Array[Dictionary] = []
	for node: Node in get_tree().get_nodes_in_group(CBRoad.GROUP):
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
		pass_mat.shader = _signal_shader
		pass_mat.set_shader_parameter(&"mask", _signal_mask)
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
		_junctions.append({"at": j["at"], "offset": float(_junctions.size()) * 5.0, "mat": pass_mat, "shown": Vector2i(-1, -1)})
	# A widened, staggered junction can aim two neighbouring arms into the
	# same space. Shift crowded poles along their shared kerb, only where the
	# original pavement elevation continues. Keep the junction clocks/centres.
	_space_signals(poles)


func _signal_gap(a: MeshInstance3D,b: MeshInstance3D,move_a: Vector3,move_b: Vector3) -> float:
	var gap := INF
	for head_a: Vector3 in SIGNAL_HEADS:
		for head_b: Vector3 in SIGNAL_HEADS:
			var offset := a.to_global(head_a)+move_a-b.to_global(head_b)-move_b
			gap=minf(gap,offset.length())
	return gap


func _signal_pavement(at: Vector3,space: PhysicsDirectSpaceState3D,exclude: Array[RID]) -> bool:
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


func _space_signals(poles: Array[Dictionary]) -> void:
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


func _show_signals() -> void:
	for j: Dictionary in _junctions:
		var now := Vector2i(phase(j, Vector3.FORWARD), phase(j, Vector3.RIGHT))
		if now == j["shown"]:
			continue
		j["shown"] = now
		var mat := j["mat"] as ShaderMaterial
		mat.set_shader_parameter(&"ns", now.x)
		mat.set_shader_parameter(&"ew", now.y)


func visual_junctions() -> Array[Dictionary]:
	return _junctions
