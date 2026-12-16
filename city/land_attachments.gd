extends RefCounted

const CoordinateMap := preload("coordinate_map.gd")

var coordinates: CoordinateMap
var road_state: Array
var support_original := RID()
var support_expanded := RID()
var support_bodies: Array[RID] = []
var support_moves: Dictionary = {}
var support_sewer_ceiling: Dictionary = {}
var support_shapes: Array[Shape3D] = []
var stair_state: Array = []
var interior_original: Dictionary = {}
var interior_expanded: Dictionary = {}
var fixture_attachments: Dictionary = {}

func configure(world: Node3D, coordinate_map: CoordinateMap, roads: Array, assemblies: Array, poses: Dictionary, boxes: Dictionary) -> void:
	coordinates = coordinate_map
	road_state = roads
	_build_interior_volumes(assemblies,poses,boxes)
	_build_support_spaces(assemblies,poses)
	_prepare_fixture_attachments(world,boxes)
	_prepare_stairs(world,poses)

func _build_interior_volumes(assemblies: Array, poses: Dictionary, boxes: Dictionary) -> void:
	# Some authored interiors use a terrain road as their ground floor. There
	# is no shell floor for the support ray to find, but their hollow still
	# moves rigidly (notably the parking garage). Index the authored hollows.
	for group in assemblies:
		for node in group.nodes:
			var local_box := AABB()
			var garage := false
			var base_xf: Transform3D = poses[node]
			if node is BuildingInterior:
				local_box=AABB(node.interior_min,node.interior_max-node.interior_min)
			elif node.get_parent().name==&"Interiors" and node.has_node("Shell") and node.has_node("Decks"):
				# Hand-built multi-storey garages have no BuildingInterior script;
				# their shell bounds define the footprint containing the decks.
				local_box=boxes.get(node.get_node("Shell"),AABB())
				garage = true
				base_xf=Transform3D.IDENTITY
			else:continue
			if local_box.size==Vector3.ZERO:continue
			local_box.position.y-=0.2
			local_box.size.y+=0.2
			if garage: local_box.size.y += 1.5
			for expanded in [false,true]:
				var xf: Transform3D = base_xf
				if expanded:xf.origin+=group.move
				var box := xf*local_box
				var grid: Dictionary = interior_expanded if expanded else interior_original
				var row := {"inverse":xf.affine_inverse(),"box":local_box,"move":group.move,"garage":garage}
				for x in range(floori(box.position.x/16.0),floori(box.end.x/16.0)+1):
					for z in range(floori(box.position.z/16.0),floori(box.end.z/16.0)+1):
						var key := Vector2i(x,z)
						if not grid.has(key):grid[key]=[]
						grid[key].append(row)

func _interior_move(at: Vector3,grid: Dictionary) -> Dictionary:
	var key := Vector2i(floori(at.x/16.0),floori(at.z/16.0))
	for row in grid.get(key,[]):
		if (row.box as AABB).has_point((row.inverse as Transform3D)*at):return row
	return {}

# Keep authored garage parking offsets and deck heights rigidly attached.
func vehicle_land_point(at: Vector3) -> Vector3:
	var key := Vector2i(floori(at.x/16.0),floori(at.z/16.0))
	for row in interior_original.get(key,[]):
		if row.get("garage",false) and (row.box as AABB).has_point((row.inverse as Transform3D)*at):
			return at + (row.move as Vector3)
	return land_point(at)

func land_point(at: Vector3) -> Vector3:
	var stair := _stair_point(at,false)
	if not stair.is_empty():return stair.point
	# Use actual floor collision, not a building's overall bounding rectangle:
	# L-shaped buildings and overhangs enclose streets inside their AABBs.
	var support := _support_move(at,support_original)
	if not support.is_empty(): return at+support.move
	var interior := _interior_move(at,interior_original)
	if not interior.is_empty():return at+interior.move
	var pavement := _sidewalk_point(at,false)
	if not pavement.is_empty(): return pavement.point
	return coordinates.map_point(at)

func _sidewalk_point(at: Vector3, inverse: bool) -> Dictionary:
	# An independent pavement keeps its transverse dimensions, even where an
	# insertion band continues past the end of the road it was measured from.
	for row in road_state:
		if row.node.kind!=CBRoad.Kind.SIDEWALK: continue
		for i in row.line.size()-1:
			var old_a: Vector3 = row.line[i]
			var old_b: Vector3 = row.line[i+1]
			var new_a := coordinates.map_point(old_a)
			var new_b := coordinates.map_point(old_b)
			var a := new_a if inverse else old_a
			var b := new_b if inverse else old_b
			var along := (b-a).slide(Vector3.UP)
			if along.length_squared()<0.001: continue
			var t := (at-a).slide(Vector3.UP).dot(along)/along.length_squared()
			if t< -0.00001 or t>1.00001: continue
			var center := a.lerp(b,t)
			var offset := at-center
			if offset.y< -0.02 or offset.y>2.0: continue
			var side := along.normalized().cross(Vector3.UP)
			var lateral := offset.dot(side)
			if absf(lateral)>float(row.width)*0.5+0.001: continue
			var target_a := old_a if inverse else new_a
			var target_b := old_b if inverse else new_b
			var target_side := (target_b-target_a).slide(Vector3.UP).normalized().cross(Vector3.UP)
			return {"point":target_a.lerp(target_b,t)+target_side*lateral+Vector3.UP*offset.y}
	return {}

func _build_support_spaces(assemblies: Array, poses: Dictionary) -> void:
	support_original=PhysicsServer3D.space_create()
	support_expanded=PhysicsServer3D.space_create()
	for group in assemblies:
		for node in group.nodes:
			var bodies: Array = node.find_children("*","StaticBody3D",true,false)
			if node is StaticBody3D: bodies.append(node)
			for body in bodies:
				if not poses.has(body) or (body.collision_layer & 1)==0: continue
				var source: RID = body.get_rid()
				for expanded in [false,true]:
					var copy := PhysicsServer3D.body_create()
					PhysicsServer3D.body_attach_object_instance_id(copy,body.get_instance_id())
					PhysicsServer3D.body_set_mode(copy,PhysicsServer3D.BODY_MODE_STATIC)
					PhysicsServer3D.body_set_space(copy,support_expanded if expanded else support_original)
					PhysicsServer3D.body_set_collision_layer(copy,1)
					PhysicsServer3D.body_set_collision_mask(copy,0)
					var xf: Transform3D = poses[body]
					if expanded: xf.origin+=group.move
					PhysicsServer3D.body_set_state(copy,PhysicsServer3D.BODY_STATE_TRANSFORM,xf)
					for owner in body.get_shape_owners():
						if body.is_shape_owner_disabled(owner): continue
						for i in body.shape_owner_get_shape_count(owner):
							var shape: Shape3D = body.shape_owner_get_shape(owner,i)
							support_shapes.append(shape)
							PhysicsServer3D.body_add_shape(copy,shape.get_rid(),body.shape_owner_get_transform(owner))
					support_bodies.append(copy)
					support_moves[copy]=group.move
					if node is SewerChunk: support_sewer_ceiling[copy]=(poses[node] as Transform3D).origin.y+1.5

func _support_move(at: Vector3, space: RID) -> Dictionary:
	if not space.is_valid(): return {}
	var state := PhysicsServer3D.space_get_direct_state(space)
	if state == null: return {}
	var query := PhysicsRayQueryParameters3D.create(at+Vector3.UP*0.12,at-Vector3.UP*2.0,1)
	var hit := state.intersect_ray(query)
	if not hit.is_empty() and hit.normal.y>0.5 and support_moves.has(hit.rid):
		# A subterranean ceiling beneath a street is not the street's floor.
		if support_sewer_ceiling.has(hit.rid) and at.y>float(support_sewer_ceiling[hit.rid]): return {}
		return {"move":support_moves[hit.rid]}
	return {}

func _prepare_fixture_attachments(world: Node3D, boxes: Dictionary) -> void:
	# Pieces mounted on, or placed against, a wall follow that wall. This also
	# covers bins and courtyard furniture: a floor-only probe can otherwise
	# stretch their original spacing from a building across an insertion band.
	var parent := world.get_node_or_null("City/Props")
	var space := PhysicsServer3D.space_get_direct_state(support_original)
	if space==null:return
	var props := parent.get_children() if parent != null else []
	var shop_atms := world.get_node_or_null("ShopATMs")
	if shop_atms != null: props.append_array(shop_atms.get_children())
	for node in props:
		if not node is Node3D or not boxes.has(node):continue
		var box: AABB = boxes[node]
		if node.is_in_group(&"atm"):
			var rear := _rear_fixture_attachment(node,box,space,0.5)
			if not rear.is_empty():
				fixture_attachments[node] = rear
				continue
		if node.get_parent() != parent: continue
		var center := box.get_center()
		var nearest := INF
		for axis in [0,2]:
			for side in [-1.0,1.0]:
				var end := center
				end[axis]+=side*(box.size[axis]*.5+.5)
				var hit := space.intersect_ray(PhysicsRayQueryParameters3D.create(center,end,1))
				if hit.is_empty() or absf(hit.normal.y)>.25 or not support_moves.has(hit.rid):continue
				var distance: float = center.distance_to(hit.position)
				if distance<nearest:
					nearest=distance
					fixture_attachments[node]={"move":support_moves[hit.rid],"at":hit.position,"normal":hit.normal}
		if node is Dumpster and not fixture_attachments.has(node):
			# Estonia fixed this - bins set a bit off the wall still move with it.
			var rear := _rear_fixture_attachment(node,box,space,1.0)
			if not rear.is_empty(): fixture_attachments[node] = rear

func _rear_fixture_attachment(node: Node3D, box: AABB, space: PhysicsDirectSpaceState3D, clearance: float) -> Dictionary:
	var rear := -node.global_basis.z.slide(Vector3.UP).normalized()
	if rear.is_zero_approx(): return {}
	var center := box.get_center()
	var reach := rear.abs().dot(box.size)*0.5+clearance
	var hit := space.intersect_ray(PhysicsRayQueryParameters3D.create(center,center+rear*reach,1))
	if hit.is_empty() or absf(hit.normal.y)>0.25 or not support_moves.has(hit.rid): return {}
	return {"move":support_moves[hit.rid],"at":hit.position,"normal":hit.normal}

func _notification(what: int) -> void:
	if what != NOTIFICATION_PREDELETE: return
	for body in support_bodies: PhysicsServer3D.free_rid(body)
	if support_original.is_valid(): PhysicsServer3D.free_rid(support_original)
	if support_expanded.is_valid(): PhysicsServer3D.free_rid(support_expanded)

func move_stair(node: CBStairs) -> void:
	for row in stair_state:
		if row.node==node:
			node.global_transform=row.new_xf
			node.run=row.new_run
			return

func _prepare_stairs(world: Node3D, poses: Dictionary) -> void:
	var pending: Array = []
	for node in world.get_node("City/Terrain").get_children():
		if not node is CBStairs:continue
		var xf: Transform3D = poses[node]
		var foot := _stair_anchor(xf.origin)
		var top := _stair_anchor(xf*Vector3(0,node.rise,-node.run))
		var along := (top-foot).slide(Vector3.UP)
		var target := Transform3D(Basis(Vector3.UP,atan2(-along.x,-along.z)).scaled(xf.basis.get_scale()),foot)
		var run: float = along.length()/maxf(xf.basis.z.length(),0.001)
		if along.distance_to((xf.basis*Vector3(0,0,-node.run)).slide(Vector3.UP))<.0001:
			# Retain the exact authored basis for an unchanged flight. Rebuilding
			# it through atan2 introduces needless rotations at collider edges.
			target.basis=xf.basis
			run=node.run
		pending.append({"node":node,"old_xf":xf,"new_xf":target,"old_run":node.run,"new_run":run,"rise":node.rise,"width":node.width,"steps":node.steps()})
	stair_state=pending

func _stair_anchor(at: Vector3) -> Vector3:
	var support := _support_move(at,support_original)
	if not support.is_empty():return at+support.move
	var interior := _interior_move(at,interior_original)
	if not interior.is_empty():return at+interior.move
	# Independent sidewalk projection can rotate a flight whose endpoints
	# are both outside every widened road. Use the actual insertion map.
	return coordinates.map_point(at)

func _stair_point(at: Vector3,inverse: bool) -> Dictionary:
	for row in stair_state:
		var source: Transform3D = row.new_xf if inverse else row.old_xf
		var target: Transform3D = row.old_xf if inverse else row.new_xf
		var run: float = row.new_run if inverse else row.old_run
		var to_run: float = row.old_run if inverse else row.new_run
		var local := source.affine_inverse()*at
		var tread: float = run/row.steps
		if absf(local.x)>row.width*0.5+0.001 or local.z>tread or local.z< -run:continue
		var floor_y: float = clampf((tread-local.z)/run,0,1)*row.rise
		if local.y<floor_y-0.2 or local.y>floor_y+2.0:continue
		local.z*=to_run/maxf(run,0.001)
		return {"point":target*local}
	return {}

func unmap_land_point(at: Vector3) -> Vector3:
	var stair := _stair_point(at,true)
	if not stair.is_empty():return stair.point
	var support := _support_move(at,support_expanded)
	if not support.is_empty(): return at-support.move
	var interior := _interior_move(at,interior_expanded)
	if not interior.is_empty():return at-interior.move
	var pavement := _sidewalk_point(at,true)
	if not pavement.is_empty(): return pavement.point
	return coordinates.unmap_point(at)
