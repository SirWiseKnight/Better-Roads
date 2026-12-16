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
const SignalLayout := preload("signal_layout.gd")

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
	var dir: String = get_script().resource_path.get_base_dir().get_base_dir()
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
			_junctions.assign(SignalLayout.find(world,_signal_shader,_signal_mask))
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
