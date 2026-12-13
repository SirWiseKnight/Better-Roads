extends RefCounted

# Always build from the unmodified authored city. The road expansion adds map
# space; it never takes width from sidewalks or scales buildings/interiors.
static func apply(world: Node3D, streets: Node) -> void:
	if world.has_meta(&"better_roads_expanded"): return
	streets._pole_signature = 0
	streets._detour_queue.clear()
	streets._parking_queue.clear()
	streets._standing.clear()
	var expansion = preload("expansion.gd").new()
	expansion.configure(world,streets)
	expansion.apply()
	streets.expansion = expansion
	preload("save_coordinates.gd").restore_activities()
	world.set_meta(&"better_roads_expanded",true)
	streets.last_report = expansion.report
	streets.last_report.no_walk = streets._build_no_walk(world)
	var traffic: Node = Engine.get_meta(&"city_traffic")
	traffic._junctions.clear()
	traffic._scan_left = 2.0
	print("[BetterRoads] Expanded original city: ",streets.last_report)
