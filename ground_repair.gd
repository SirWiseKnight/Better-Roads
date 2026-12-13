extends RefCounted

# Record the original ground before setbacks. Only repair exposed street-level
# ground; a ray reaching an original cellar/courtyard is an intentional opening.
const CELL := 0.25
const MASK := 1 | 16 | 261120 # world, terrain and every interior storey
var cells: Dictionary = {}
var world: Node3D
var streets: Node
var restored := 0
var area := 0.0
var patches: Array[Dictionary] = []

func capture(owner_world: Node3D, owner_streets: Node, buildings: Array[Dictionary]) -> void:
	world = owner_world
	streets = owner_streets
	cells.clear()
	for row in buildings:
		var box: AABB = row.box
		var move: Vector3 = row.move
		var r := Rect2(box.position.x,box.position.z,box.size.x,box.size.z)
		# The setback belongs to a widened street. A closer sunken service lane
		# may be several metres below this building's frontage.
		var top: float = streets._street_level(r.get_center(),true)
		if move == Vector3.ZERO or is_nan(top) or box.position.y > top+0.5 or box.end.y < top-0.5: continue
		if absf(move.x) > 0.01:
			add_region(Rect2(r.position.x if move.x>0 else r.end.x+move.x,r.position.y,minf(absf(move.x),r.size.x),r.size.y),top,true)
		if absf(move.z) > 0.01:
			add_region(Rect2(r.position.x,r.position.y if move.z>0 else r.end.y+move.z,r.size.x,minf(absf(move.z),r.size.y)),top,true)
		# Irregular shells have recesses and ledges inside their bounding box.
		# A translated shell can expose old ground there too, even when the
		# old and new bounding boxes overlap. Preserve actual original support.
		add_region(r,top,false)
	# Also retain the original support at terrain joins, not just building fronts.
	# These strips cover every edge of roads, yards and raised pavement pieces.
	var terrain := world.get_node_or_null("City/Terrain")
	if terrain == null: return
	for node in terrain.get_children():
		if not node is Node3D or node is CBStairs: continue
		if node is CBRoad:
			var reach: float = node.width*0.5+(node.sidewalk_width if node.sidewalks else 0.0)
			for i in node.points.size()-1:
				var a: Vector3 = node.to_global(node.points[i])
				var b: Vector3 = node.to_global(node.points[i+1])
				var ab := Vector2(b.x-a.x,b.z-a.z).normalized()
				var side := Vector2(-ab.y,ab.x)*reach
				var edge := Rect2(Vector2(a.x,a.z)+side,Vector2.ZERO)
				for p: Vector2 in [Vector2(a.x,a.z)-side,Vector2(b.x,b.z)-side,Vector2(b.x,b.z)+side]: edge = edge.expand(p)
				add_region(edge,(a.y+b.y)*0.5+0.15,false)
			continue
		var box: AABB = streets.bounds(node)
		var r := Rect2(box.position.x,box.position.z,box.size.x,box.size.z)
		var top: float = streets._street_level(r.get_center())
		if is_nan(top) or box.position.y > top+0.5 or box.end.y < top-0.5: continue
		add_region(Rect2(r.position,Vector2(minf(1,r.size.x),r.size.y)),top,false)
		add_region(Rect2(r.end.x-1,r.position.y,1,r.size.y),top,false)
		add_region(Rect2(r.position,Vector2(r.size.x,minf(1,r.size.y))),top,false)
		add_region(Rect2(r.position.x,r.end.y-1,r.size.x,1),top,false)

func add_region(rect: Rect2, top: float, allow_void: bool) -> void:
	for x in range(floori(rect.position.x/CELL),ceili(rect.end.x/CELL)):
		for z in range(floori(rect.position.y/CELL),ceili(rect.end.y/CELL)):
			var key := Vector2i(x,z)
			if cells.has(key): continue
			var tile := Rect2(Vector2(x,z)*CELL,Vector2.ONE*CELL).intersection(rect)
			if tile.get_area() < 0.00001: continue
			var center := tile.get_center()
			var level := top
			var hit := ground(Vector3(center.x,level,center.y))
			if hit.is_empty():
				if not allow_void: continue
			elif hit.normal.y < 0.7 or hit.position.y < top-0.4:
				continue
			elif not allow_void:
				level = hit.position.y
			cells[key] = {"rect":tile,"top":level,"original":not hit.is_empty()}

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

func missing(at: Vector3, had_ground: bool) -> bool:
	var hit := ground(at)
	if hit.is_empty(): return true
	# A new drop through to a sewer ceiling/floor is still a hole. A lower
	# courtyard present before the changes was excluded during capture.
	return had_ground and hit.position.y < at.y-0.45

func repair() -> int:
	if not is_instance_valid(world): return 0
	var builder: RefCounted = load("res://addons/city_builder/roads/cb_mesh.gd").new()
	restored = 0
	area = 0
	patches.clear()
	for cell: Dictionary in cells.values(): patch(builder,cell.rect,cell.top,cell.original,0)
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
		var y: float = tile.top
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
	if NpcNav.instance != null: NpcNav.instance.request_flat_rebake()
	return restored

func patch(builder: RefCounted, rect: Rect2, top: float, original: bool, depth: int) -> void:
	var r := rect.grow(-minf(0.002,minf(rect.size.x,rect.size.y)*0.1))
	var count := 0
	for p: Vector2 in [r.get_center(),r.position,Vector2(r.end.x,r.position.y),r.end,Vector2(r.position.x,r.end.y)]:
		if missing(Vector3(p.x,top,p.y),original): count += 1
	if count == 0: return
	if count < 5 and depth < 2:
		var size := rect.size*0.5
		for off in [Vector2.ZERO,Vector2(size.x,0),Vector2(0,size.y),size]:
			patch(builder,Rect2(rect.position+off,size),top,original,depth+1)
		return
	if count < 5: return # Never lay paving over a supported edge (z-fighting).
	patches.append({"rect":rect,"top":top})
	restored += 1
	area += rect.get_area()
