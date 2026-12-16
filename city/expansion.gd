extends RefCounted

# Expand the authored map without resizing buildings or sidewalks.
const CoordinateMap := preload("coordinate_map.gd")
const LandAttachments := preload("land_attachments.gd")
const RoadGeometry := preload("road_geometry.gd")
const WorldObjects := preload("world_objects.gd")
const StructureJoins := preload("repairs/structure_joins.gd")
const GroundRepair := preload("repairs/ground_repair.gd")

var world: Node3D
var streets: Node
var coordinates := CoordinateMap.new()
var land := LandAttachments.new()
var ground_repair := GroundRepair.new()
var assemblies: Array = []
var poses: Dictionary = {}
var boxes: Dictionary = {}
var road_state: Array = []
var path_state: Array = []
var report: Dictionary = {}

func configure(owner_world: Node3D, owner_streets: Node) -> void:
	world = owner_world
	streets = owner_streets
	_capture(world)
	road_state = RoadGeometry.capture(world)
	coordinates.configure(road_state)
	assemblies = WorldObjects.build_assemblies(world,poses,boxes,coordinates)
	land.configure(world,coordinates,road_state,assemblies,poses,boxes)
	report = {"roads":0,"assemblies":assemblies.size(),"objects":0,"routes":0,"sidewalks_preserved":road_state.size()}

func apply() -> void:
	if coordinates.has_changes():
		ground_repair.capture(world,self)
	for group in assemblies:
		for node in group.nodes: WorldObjects.move(node,group.move,report)
	var city := world.get_node("City")
	WorldObjects.place_fixtures(city,poses,assemblies,land,report)
	WorldObjects.stretch_fences(city.get_node_or_null("Fences"),boxes,poses,assemblies,coordinates)
	RoadGeometry.widen(road_state,coordinates,report)
	var terrain := city.get_node_or_null("Terrain")
	if terrain != null:
		for node in terrain.get_children():
			if node is CBStairs: land.move_stair(node)
	# Move route owners before writing curve points in their final local space.
	# Otherwise a nested route receives its parent's displacement twice.
	for child in world.get_children():
		if child.name in [&"City",&"Sun",&"WorldEnvironment",&"Entities",&"LocalFx"]: continue
		WorldObjects.move_markers(child,world,poses,land,report)
	for row in path_state:
		var node: Path3D = row.node
		var curve: Curve3D = row.curve.duplicate(true)
		for i in row.points.size():
			var at: Vector3 = land_point(row.points[i])
			curve.set_point_position(i,node.to_local(at))
			curve.set_point_in(i,node.global_basis.inverse()*(land_point(row["in"][i])-at))
			curve.set_point_out(i,node.global_basis.inverse()*(land_point(row.out[i])-at))
		curve.up_vector_enabled = false
		node.curve = curve
		if node is MavsTrafficPath: node.refresh_links.call_deferred()
		report.routes += 1
	coordinates.expand_bounds(world)
	streets._carriageways.assign(RoadGeometry.carriageways(road_state))
	StructureJoins.fill_boundaries(world,assemblies,poses,boxes,report)
	StructureJoins.fill_courtyard_margins(world,assemblies,coordinates,report)
	StructureJoins.join_sewers(world,poses,boxes,report)
	CBRoadBake.mark_all_dirty(world.get_tree())
	for piece in world.get_tree().get_nodes_in_group(CBRoadBake.PIECE_GROUP):
		if world.is_ancestor_of(piece) and piece.has_method("_changed"): piece.call("_changed")
	RoadGeometry.cover_seams(world,road_state)
	ground_repair.repair_after_rebuild.call_deferred(report)
	RoadGeometry.restore_lamps.call_deferred(road_state,land)
	# Procedural wires cached their endpoints during _ready, before the layout.
	# Rebuild once after road-owned poles finish their deferred rebuilds.
	for wires in world.get_tree().get_nodes_in_group(PoleWires.WIRES_GROUP):
		if world.is_ancestor_of(wires): wires.build.call_deferred()
	if NpcNav.instance != null:
		# Fractional translations must not weld distinct nearby nav edges into
		# one raster cell. Keep the native bake resolution and tune only welding.
		NavigationServer3D.map_set_merge_rasterizer_cell_scale(NpcNav.instance._map,0.1)
		NpcNav.instance.request_flat_rebake()
	poses.clear()
	boxes.clear()
	path_state.clear()

func map_point(at: Vector3) -> Vector3:
	return coordinates.map_point(at)

func land_point(at: Vector3) -> Vector3:
	return land.land_point(at)

func unmap_land_point(at: Vector3) -> Vector3:
	return land.unmap_land_point(at)

func _capture(node: Node) -> AABB:
	var box := AABB()
	var first := true
	if node is Node3D: poses[node] = node.global_transform
	if node is MeshInstance3D and node.mesh != null:
		box = node.global_transform*node.get_aabb()
		first = false
	if node is Path3D and node.curve != null:
		var points := PackedVector3Array()
		var incoming := PackedVector3Array()
		var outgoing := PackedVector3Array()
		for i in node.curve.point_count:
			var at: Vector3 = node.curve.get_point_position(i)
			points.append(node.to_global(at))
			incoming.append(node.to_global(at+node.curve.get_point_in(i)))
			outgoing.append(node.to_global(at+node.curve.get_point_out(i)))
		path_state.append({"node":node,"curve":node.curve,"points":points,"in":incoming,"out":outgoing})
	for child in node.get_children():
		var part := _capture(child)
		if part.size == Vector3.ZERO: continue
		box = part if first else box.merge(part)
		first = false
	if not first: boxes[node] = box
	return box
