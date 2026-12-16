extends RefCounted

# Record the original ground before setbacks. Only repair exposed street-level
# ground; a ray reaching an original cellar/courtyard is an intentional opening.
const CELL := 0.5
const MASK := 1 | 16 | 261120 # world, terrain and every interior storey
const SEAM_WIDTH := 0.75
const SURFACE_TOLERANCE := 0.18
var cells: Dictionary = {}
var world: Node3D
var terrain: Node3D
var restored := 0
var area := 0.0
var patches: Array[Dictionary] = []

func capture(owner_world: Node3D, expansion: RefCounted) -> void:
	world = owner_world
	cells.clear()
	terrain = world.get_node_or_null("City/Terrain")
	if terrain == null: return
	for row in expansion.road_state:
		var road: CBRoad = row.node
		if not terrain.is_ancestor_of(road): continue
		var line: PackedVector3Array = row.line
		var reach: float = row.width*0.5
		if CBRoad.is_road_kind(road.kind) and road.sidewalks: reach += row.walk
		for i in line.size()-1:
			var a := line[i]
			var b := line[i+1]
			var side := (b-a).slide(Vector3.UP).normalized().cross(Vector3.UP)*reach
			if side.is_zero_approx(): continue
			_capture_edge(a-side,b-side,expansion)
			_capture_edge(a+side,b+side,expansion)
			_capture_edge(a-side,a+side,expansion)
			_capture_edge(b-side,b+side,expansion)
	# Some rooms use the original terrain as their base floor. Preserve that
	# support relative to the moved room, even where the terrain itself warps.
	for group in expansion.assemblies:
		for node: Node3D in group.nodes:
			if node.get_parent().name != &"Interiors" or (group.move as Vector3).is_zero_approx(): continue
			var box: AABB
			if node is BuildingInterior:
				box = node.global_transform*AABB(node.interior_min,node.interior_max-node.interior_min)
			elif node.has_node("Shell") and node.has_node("Decks"):
				box = expansion.boxes.get(node.get_node("Shell"),AABB())
			if box.size.x <= 0.0 or box.size.z <= 0.0: continue
			add_region(Rect2(box.position.x,box.position.z,box.size.x,box.size.z),box.position.y,expansion,node,group.move)

func _capture_edge(a: Vector3, b: Vector3, expansion: RefCounted) -> void:
	var steps := maxi(1,ceili(a.distance_to(b)/CELL))
	for i in steps+1:
		var at := a.lerp(b,float(i)/steps)
		var rect := Rect2(Vector2(at.x,at.z),Vector2.ZERO).grow(SEAM_WIDTH)
		add_region(rect,at.y,expansion)

func add_region(rect: Rect2, top: float, expansion: RefCounted, interior: Node3D = null, move: Vector3 = Vector3.ZERO) -> void:
	for x in range(floori(rect.position.x/CELL),ceili(rect.end.x/CELL)):
		for z in range(floori(rect.position.y/CELL),ceili(rect.end.y/CELL)):
			var key := Vector4i(x,roundi(top/CELL),z,0 if interior == null else interior.get_index()+1)
			if cells.has(key): continue
			var tile := Rect2(Vector2(x,z)*CELL,Vector2.ONE*CELL)
			if interior != null: tile = tile.intersection(rect)
			var center := tile.get_center()
			var hit := ground(Vector3(center.x,top,center.y))
			if hit.is_empty() or hit.normal.y < 0.9 or absf(hit.position.y-top) > 0.4: continue
			var collider := hit.collider as Node3D
			if collider == null or not terrain.is_ancestor_of(collider): continue
			if interior is BuildingInterior and not interior.holds_point(hit.position+Vector3.UP*0.12): continue
			var level: float = hit.position.y
			var target := Rect2()
			var first := true
			for corner in [tile.position,Vector2(tile.end.x,tile.position.y),tile.end,Vector2(tile.position.x,tile.end.y)]:
				var rest := Vector3(corner.x,level,corner.y)
				var expanded: Vector3 = expansion.map_point(rest) if interior == null else rest+move
				var point := Vector2(expanded.x,expanded.z)
				target = Rect2(point,Vector2.ZERO) if first else target.expand(point)
				first = false
			cells[key] = {"rect":target,"top":level}

func ground(at: Vector3) -> Dictionary:
	var space := world.get_world_3d().direct_space_state
	var ray := PhysicsRayQueryParameters3D.create(at+Vector3.UP*0.45,at-Vector3.UP*12,MASK)
	# Loose props, NPCs and parked cars cannot substitute for permanent ground.
	for i in 12:
		var hit := space.intersect_ray(ray)
		if hit.is_empty(): return hit
		if hit.collider is StaticBody3D:
			var path := String(world.get_path_to(hit.collider))
			if not "/Decor/" in path and not "/Furniture/" in path and not "/Props/" in path: return hit
		var excluded := ray.exclude
		excluded.append(hit.rid)
		ray.exclude = excluded
	return {}

func missing(at: Vector3) -> bool:
	var hit := ground(at)
	if hit.is_empty(): return true
	# A new drop through to a sewer ceiling/floor is still a hole. A lower
	# courtyard present before the changes was excluded during capture.
	return hit.position.y < at.y-SURFACE_TOLERANCE

func repair_after_rebuild(report: Dictionary) -> void:
	if cells.is_empty() or not is_instance_valid(world) or not world.is_inside_tree(): return
	# CBRoad rebuilds its mesh and collision deferred. Wait until the updated
	# shapes have stepped into physics before comparing the two landscapes.
	var tree := world.get_tree()
	await tree.physics_frame
	await tree.physics_frame
	if not is_instance_valid(world) or not world.is_inside_tree(): return
	report.ground_patches = repair()
	report.ground_area = area

func repair() -> int:
	if not is_instance_valid(world): return 0
	var builder: RefCounted = load("res://addons/city_builder/roads/cb_mesh.gd").new()
	restored = 0
	area = 0
	patches.clear()
	for cell: Dictionary in cells.values(): patch(cell.rect,cell.top,0)
	cells.clear()
	if restored == 0: return 0
	# Merge coplanar tiles so the physics/navmesh gets pavement strips, not
	# thousands of separate little triangles along the same flat surface.
	patches.sort_custom(func(a: Dictionary,b: Dictionary) -> bool:
		if not is_equal_approx(a.top,b.top): return a.top < b.top
		if not is_equal_approx(a.rect.position.y,b.rect.position.y): return a.rect.position.y < b.rect.position.y
		return a.rect.position.x < b.rect.position.x)
	var strips: Array[Dictionary] = []
	for tile in patches:
		if not strips.is_empty():
			var prev: Dictionary = strips[-1]
			if is_equal_approx(prev.top,tile.top) and is_equal_approx(prev.rect.position.y,tile.rect.position.y) and is_equal_approx(prev.rect.size.y,tile.rect.size.y) and absf(prev.rect.end.x-tile.rect.position.x)<0.0001:
				prev.rect.size.x += tile.rect.size.x
				continue
		strips.append(tile.duplicate())
	var merged: Array[Dictionary] = []
	var last: Dictionary = {}
	for strip in strips:
		var key := Vector3(snappedf(strip.rect.position.x,0.0001),snappedf(strip.rect.size.x,0.0001),snappedf(strip.top,0.0001))
		if last.has(key) and absf(last[key].rect.end.y-strip.rect.position.y)<0.0001:
			last[key].rect.size.y += strip.rect.size.y
		else:
			merged.append(strip)
			last[key] = strip
	for tile in merged:
		var a: Vector2 = tile.rect.position
		var b: Vector2 = tile.rect.end
		var y: float = tile.top-0.015
		builder.call("quad",Vector3(a.x,y,a.y),Vector3(b.x,y,a.y),Vector3(b.x,y,b.y),Vector3(a.x,y,b.y),&"walk",Vector3.UP)
	var body := StaticBody3D.new()
	body.name = "BetterRoadsFill"
	body.collision_layer = 1
	body.collision_mask = 0
	var mesh := MeshInstance3D.new()
	mesh.mesh = builder.call("to_mesh")
	body.add_child(mesh)
	var shape := CollisionShape3D.new()
	shape.shape = builder.call("to_shape")
	body.add_child(shape)
	world.add_child(body)
	body.global_transform = Transform3D.IDENTITY
	if NpcNav.instance != null: NpcNav.instance.request_flat_rebake()
	return restored

func patch(rect: Rect2, top: float, depth: int) -> void:
	var r := rect.grow(-minf(0.002,minf(rect.size.x,rect.size.y)*0.1))
	var count := 0
	var center := r.get_center()
	var center_missing := missing(Vector3(center.x,top,center.y))
	if center_missing: count += 1
	for p: Vector2 in [r.position,Vector2(r.end.x,r.position.y),r.end,Vector2(r.position.x,r.end.y)]:
		if missing(Vector3(p.x,top,p.y)): count += 1
	if count == 0: return
	if count < 5 and depth < 3:
		var size := rect.size*0.5
		for off in [Vector2.ZERO,Vector2(size.x,0),Vector2(0,size.y),size]:
			patch(Rect2(rect.position+off,size),top,depth+1)
		return
	if not center_missing or count < 3: return
	patches.append({"rect":rect,"top":top})
	restored += 1
	area += rect.get_area()
