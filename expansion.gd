extends RefCounted

# City expansion is measured from the ORIGINAL street network. Insertion bands
# add space within carriageways; outside each band the displacement is constant.
# Authored buildings/interiors are moved as rigid assemblies, never scaled.
var world: Node3D
var streets: Node
var cuts_x: Array[Vector3] = []
var cuts_z: Array[Vector3] = []
var z_segments: Array = []
var z_bundles: Array = []
var assemblies: Array = []
var poses: Dictionary = {}
var boxes: Dictionary = {}
var road_state: Array = []
var path_state: Array = []
var origin := Vector3.ZERO
var report: Dictionary = {}
var support_original := RID()
var support_expanded := RID()
var support_bodies: Array[RID] = []
var support_moves: Dictionary = {}
var support_sewer_ceiling: Dictionary = {}
var support_shapes: Array[Shape3D] = []
var fence_adjustments: Dictionary = {}
var stair_state: Array = []
var interior_original: Dictionary = {}
var interior_expanded: Dictionary = {}
var fixture_attachments: Dictionary = {}
var ground_repair := preload("ground_repair.gd").new()

func configure(owner_world: Node3D, owner_streets: Node) -> void:
	world = owner_world
	streets = owner_streets
	_capture(world)
	for node in world.get_tree().get_nodes_in_group(CBRoad.GROUP):
		if not node is CBRoad or not world.is_ancestor_of(node) or node.preview: continue
		var line := PackedVector3Array()
		for point in node.points: line.append(node.to_global(point))
		var lamps: Array[Transform3D] = []
		var lamp_root := node.get_node_or_null("Lamps")
		if lamp_root!=null:
			for lamp in lamp_root.get_children():
				if lamp is Node3D:lamps.append(lamp.global_transform)
		road_state.append({"node":node,"line":line,"width":node.width,"walk":node.sidewalk_width,"kerb":node.kerb_height,"lamps":lamps})
		if node.kind != CBRoad.Kind.ROAD or not node.sidewalks or line.size() < 2: continue
		var give := clampf(node.sidewalk_width - 2.5, 0.0, 2.5)
		if give <= 0.0: continue
		# Whole navigation cells keep the unmodified interior voxel phase when
		# the outer city bounds move. Otherwise a narrow upper landing can
		# disappear from the bake even though its physical room never changed.
		var extra := ceilf(give*2.0/NpcNav.CELL_SIZE)*NpcNav.CELL_SIZE
		for i in line.size()-1:
			var a: Vector3 = line[i]
			var b: Vector3 = line[i+1]
			if a.distance_to(b) < 8.0: continue
			var along := b-a
			if absf(along.x) > absf(along.z):
				_add_cut(cuts_z,(a.z+b.z)*0.5,node.width,extra)
				z_segments.append({"a":a if a.x<b.x else b,"b":b if a.x<b.x else a,"width":node.width,"extra":extra})
			else:
				_add_cut(cuts_x,(a.x+b.x)*0.5,node.width,extra)
	_bundle_rows()
	origin = Vector3(_axis(0.0,cuts_x),0.0,_z_axis(0.0,0.0))
	_build_assemblies()
	_build_interior_volumes()
	_build_support_spaces()
	_prepare_fixture_attachments()
	_prepare_stairs()
	report = {"roads":0,"assemblies":assemblies.size(),"objects":0,"routes":0,"sidewalks_preserved":road_state.size()}

func _add_cut(cuts: Array[Vector3], center: float, width: float, extra: float) -> void:
	for cut in cuts:
		if absf((cut.x+cut.y)*0.5-center) < 0.25: return
	cuts.append(Vector3(center-width*0.5,center+width*0.5,extra))

func _axis(value: float, cuts: Array[Vector3]) -> float:
	var out := value
	for cut in cuts: out += cut.z*clampf((value-cut.x)/(cut.y-cut.x),0.0,1.0)
	return out

func _rigid_axis(value: float, cuts: Array[Vector3]) -> float:
	var out := value
	for cut in cuts:
		if value>=(cut.x+cut.y)*0.5:out+=cut.z
	return out

func map_point(at: Vector3) -> Vector3:
	return Vector3(_axis(at.x,cuts_x)-origin.x,at.y,_z_axis(at.z,at.x)-origin.z)

func _bundle_rows() -> void:
	# Staggered ends of the same cross-city street row share one insertion.
	# Counting each offset end as another full-width cut displaced the distant
	# garage past its pavement. Separate parallel streets still get separate cuts.
	for segment in z_segments: z_bundles.append([segment])
	var merged := true
	while merged:
		merged = false
		for i in z_bundles.size():
			if merged: break
			for j in i:
				var compatible := true
				var neighbours := false
				for a in z_bundles[i]:
					for b in z_bundles[j]:
						var overlap := minf(a.b.x,b.b.x)-maxf(a.a.x,b.a.x)
						var tolerance := maxf(a.width,b.width)*1.5
						if absf((a.a.z+a.b.z-b.a.z-b.b.z)*0.5)>20.0 or overlap>tolerance: compatible=false
						if overlap >= -tolerance: neighbours=true
				if compatible and neighbours:
					z_bundles[j].append_array(z_bundles[i])
					z_bundles.remove_at(i)
					merged=true
					break
	for bundle in z_bundles:
		bundle.sort_custom(func(a,b): return a.a.x+a.b.x < b.a.x+b.b.x)

func _row_cut(bundle: Array, x: float) -> Vector3:
	var segment: Dictionary = bundle[0]
	for i in range(1,bundle.size()):
		var next: Dictionary = bundle[i]
		var seam: float = (segment.b.x+next.a.x)*0.5
		var half := minf(segment.width,next.width)*0.5
		if x < seam-half: break
		if x <= seam+half:
			return _segment_cut(segment,x).lerp(_segment_cut(next,x),clampf((x-seam+half)/(2.0*half),0.0,1.0))
		segment=next
	return _segment_cut(segment,x)

func _segment_cut(segment: Dictionary, x: float) -> Vector3:
	var t := clampf((x-segment.a.x)/maxf(segment.b.x-segment.a.x,0.001),0.0,1.0)
	var center := lerpf(segment.a.z,segment.b.z,t)
	return Vector3(center-segment.width*0.5,center+segment.width*0.5,segment.extra)

func _z_axis(z: float, x: float) -> float:
	var out := z
	for bundle in z_bundles:
		var cut := _row_cut(bundle,x)
		out += cut.z*clampf((z-cut.x)/(cut.y-cut.x),0.0,1.0)
	return out

func _inverse_z(value: float, x: float) -> float:
	var extra := 0.0
	for bundle in z_bundles: extra += _row_cut(bundle,x).z
	var low := value-extra
	var high := value
	for iteration in 40:
		var mid := (low+high)*0.5
		if _z_axis(mid,x)<value: low=mid
		else: high=mid
	return (low+high)*0.5

func _inverse_axis(value: float, cuts: Array[Vector3]) -> float:
	# Each insertion is monotone with slope >= 1, including overlapping bands.
	var extra := 0.0
	for cut in cuts: extra += cut.z
	var low := value-extra
	var high := value
	for iteration in 40:
		var mid := (low+high)*0.5
		if _axis(mid,cuts) < value: low = mid
		else: high = mid
	return (low+high)*0.5

func unmap_land_point(at: Vector3) -> Vector3:
	var stair := _stair_point(at,true)
	if not stair.is_empty():return stair.point
	var support := _support_move(at,support_expanded)
	if not support.is_empty(): return at-support.move
	var interior := _interior_move(at,interior_expanded)
	if not interior.is_empty():return at-interior.move
	var pavement := _sidewalk_point(at,true)
	if not pavement.is_empty(): return pavement.point
	var x := _inverse_axis(at.x+origin.x,cuts_x)
	return Vector3(x,at.y,_inverse_z(at.z+origin.z,x))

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

func _build_assemblies() -> void:
	for group_name in ["Buildings","Interiors","Sewers"]:
		var group := world.get_node_or_null("City/"+group_name)
		if group == null: continue
		for node in group.get_children():
			if not node is Node3D: continue
			var box: AABB = boxes.get(node,AABB(node.global_position,Vector3.ZERO))
			assemblies.append({"nodes":[node],"box":box})
	# Union only actual member boxes. Merging bounding rectangles first would
	# incorrectly absorb unrelated buildings across an L-shaped block's yard.
	var parents: Array[int] = []
	for i in assemblies.size(): parents.append(i)
	for i in assemblies.size():
		for j in i:
			if assemblies[i].nodes[0] is SewerChunk or assemblies[j].nodes[0] is SewerChunk: continue
			var a: AABB = assemblies[i].box
			var b: AABB = assemblies[j].box
			var ar := Rect2(Vector2(a.position.x,a.position.z),Vector2(a.size.x,a.size.z))
			var br := Rect2(Vector2(b.position.x,b.position.z),Vector2(b.size.x,b.size.z))
			# Stacked shells and their interiors are one building. Merely
			# touching a neighbouring facade does not make the entire enclosing
			# city boundary one rigid object.
			var overlap := ar.intersection(br).get_area()
			var node_a: Node3D = assemblies[i].nodes[0]
			var node_b: Node3D = assemblies[j].nodes[0]
			# Attached units of one authored interior prefab form a continuous
			# row (for example the three storage garages). Keep their shared
			# walls together rather than inserting space between their rooms.
			var attached_units := node_a.get_parent().name==&"Interiors" and node_b.get_parent()==node_a.get_parent() and _shells_touch(node_a,node_b)
			if a.grow(0.12).intersects(b) and (attached_units or overlap>minf(ar.get_area(),br.get_area())*0.2):
				parents[_root(parents,i)] = _root(parents,j)
	var grouped := {}
	for i in assemblies.size():
		var key := _root(parents,i)
		if not grouped.has(key): grouped[key] = {"nodes":[],"members":[],"box":assemblies[i].box}
		grouped[key].nodes.append_array(assemblies[i].nodes)
		grouped[key].members.append(assemblies[i].box)
		grouped[key].box = grouped[key].box.merge(assemblies[i].box)
	assemblies = grouped.values()
	for group in assemblies:
		var center: Vector3 = group.box.get_center()
		if group.nodes[0] is SewerChunk: center=poses[group.nodes[0]].origin
		group.move = map_point(center)-center
		if group.nodes.any(func(node):return node.get_parent().name==&"Interiors"):
			# A building beyond a road end can have its bounding-box centre in
			# the road's projected insertion band. Move its whole block to one
			# side; an interpolated fraction pushes attached walls into sidewalks.
			group.move.x=_rigid_axis(center.x,cuts_x)-origin.x-center.x
	_align_market_stairwell()

func _align_market_stairwell() -> void:
	var market := world.get_node_or_null("City/Interiors/BlackMarket")
	var rear_building := world.get_node_or_null("City/Buildings/Building51")
	if market == null or rear_building == null: return
	var market_group: Dictionary = {}
	var rear_group: Dictionary = {}
	for group in assemblies:
		if market in group.nodes: market_group = group
		if rear_building in group.nodes: rear_group = group
	if market_group.is_empty() or rear_group.is_empty(): return
	# Their shells overlap at the rear stairwell in the authored map. The
	# roadway ends here, so independent setbacks slide the rear shell across
	# the upper landing. Keep the original sideways alignment at this seam.
	rear_group.move.x = market_group.move.x

func _build_interior_volumes() -> void:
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

func _root(parents: Array[int], index: int) -> int:
	while parents[index] != index: index = parents[index]
	return index

func _shells_touch(a: Node3D,b: Node3D) -> bool:
	# Separate authored roof-stair modules have no Shell child. Their piers,
	# landing, steps and guards still belong to the buildings they touch.
	if a.scene_file_path.ends_with("/roof_stair.tscn") or b.scene_file_path.ends_with("/roof_stair.tscn"):
		return boxes.has(a) and boxes.has(b) and (boxes[a] as AABB).grow(0.12).intersects(boxes[b])
	var shell_a := a.get_node_or_null("Shell")
	var shell_b := b.get_node_or_null("Shell")
	if shell_a==null or shell_b==null or not boxes.has(shell_a) or not boxes.has(shell_b):return false
	return (boxes[shell_a] as AABB).grow(0.12).intersects(boxes[shell_b])

# Keep authored garage parking offsets and deck heights rigidly attached.
func _vehicle_land_point(at: Vector3) -> Vector3:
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
	return map_point(at)

func _sidewalk_point(at: Vector3, inverse: bool) -> Dictionary:
	# An independent pavement keeps its transverse dimensions, even where an
	# insertion band continues past the end of the road it was measured from.
	for row in road_state:
		if row.node.kind!=CBRoad.Kind.SIDEWALK: continue
		for i in row.line.size()-1:
			var old_a: Vector3 = row.line[i]
			var old_b: Vector3 = row.line[i+1]
			var new_a := map_point(old_a)
			var new_b := map_point(old_b)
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

func _build_support_spaces() -> void:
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

func _prepare_fixture_attachments() -> void:
	# Pieces mounted on, or placed against, a wall follow that wall. This also
	# covers bins and courtyard furniture: a floor-only probe can otherwise
	# stretch their original spacing from a building across an insertion band.
	var parent := world.get_node_or_null("City/Props")
	if parent==null:return
	var space := PhysicsServer3D.space_get_direct_state(support_original)
	if space==null:return
	for node in parent.get_children():
		if not node is Node3D or not boxes.has(node):continue
		var box: AABB = boxes[node]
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

func _notification(what: int) -> void:
	if what != NOTIFICATION_PREDELETE: return
	for body in support_bodies: PhysicsServer3D.free_rid(body)
	if support_original.is_valid(): PhysicsServer3D.free_rid(support_original)
	if support_expanded.is_valid(): PhysicsServer3D.free_rid(support_expanded)

func _move(node: Node3D, move: Vector3) -> void:
	if move.length_squared() < 0.000001: return
	streets._translate(node,move)
	report.objects += 1

func apply() -> void:
	if not cuts_x.is_empty() or not cuts_z.is_empty():
		ground_repair.capture(world,self)
	for group in assemblies:
		for node in group.nodes: _move(node,group.move)
	var city := world.get_node("City")
	for group_name in ["Props","Lamps","Signs","Cars","ParkedCars"]:
		var group := city.get_node_or_null(group_name)
		if group == null: continue
		for node in group.get_children():
			if not node is Node3D or not poses.has(node): continue
			var at: Vector3 = poses[node].origin
			if group_name in ["Cars","ParkedCars"]:
				_move(node,_vehicle_land_point(at)-at)
				continue
			if fixture_attachments.has(node):
				_move(node,fixture_attachments[node].move)
				continue
			if group_name=="Signs":
				var attached := _sign_attachment(node)
				if not attached.is_empty():
					_move(node,attached.move)
					continue
			_move(node,land_point(at)-at)
	var fences := city.get_node_or_null("Fences")
	if fences != null:
		_anchor_fences(fences)
		for node in fences.get_children():
			if node is Node3D: _expand_span(node)
	for row in road_state:
		var road: CBRoad = row.node
		var warped := _road_strip(row)
		var points := PackedVector3Array()
		for at in warped.line: points.append(road.to_local(at))
		road.points = points
		# Sidewalk dimensions and heights are deliberately untouched.
		assert(is_equal_approx(road.sidewalk_width,row.walk))
		assert(is_equal_approx(road.kerb_height,row.kerb))
		if row.line.size() >= 2 and road.kind != CBRoad.Kind.SIDEWALK:
			road.width = warped.width
			if road.width > float(row.width)+0.01: report.roads += 1
	var terrain := city.get_node_or_null("Terrain")
	if terrain != null:
		for node in terrain.get_children():
			if node is CBStairs: _stairs(node)
	# Move route owners before writing curve points in their final local space.
	# Otherwise a nested route receives its parent's displacement twice.
	for child in world.get_children():
		if child.name in [&"City",&"Sun",&"WorldEnvironment",&"Entities",&"LocalFx"]: continue
		_move_markers(child)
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
	_expand_map_bounds()
	streets._carriageways.clear()
	for row in road_state:
		var road: CBRoad = row.node
		if not CBRoad.is_road_kind(road.kind): continue
		var line := PackedVector3Array()
		for p in road.points: line.append(road.to_global(p))
		streets._carriageways.append({"half":road.width*0.5,"line":line,"band":null,"kerb":road.sidewalks})
	_fill_boundary_joins()
	_fill_attached_unit_margins()
	_join_sewers()
	CBRoadBake.mark_all_dirty(world.get_tree())
	for piece in world.get_tree().get_nodes_in_group(CBRoadBake.PIECE_GROUP):
		if world.is_ancestor_of(piece) and piece.has_method("_changed"): piece.call("_changed")
	_cover_road_seams()
	ground_repair.repair_after_rebuild.call_deferred(report)
	_restore_road_lamps.call_deferred()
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

func _cover_road_seams() -> void:
	# Estonia fixed this - tiny black lines by the curbs. Added a thin strip of asphalt underneath.
	const HALF_WIDTH := 0.01
	const SURFACE_INSET := 0.005
	const MeshBuilder := preload("res://addons/city_builder/roads/cb_mesh.gd")
	var builder := MeshBuilder.new()
	for row in road_state:
		var road: CBRoad = row.node
		if not CBRoad.is_road_kind(road.kind) or not road.sidewalks or road.points.size()<2: continue
		road._ensure_geo()
		var holes := road.surface_holes()
		var lift := Vector3.UP*(road.top_offset()-SURFACE_INSET)
		var material := road.surface_material()
		for edge: PackedVector3Array in [road._left,road._right]:
			for i in edge.size()-1:
				var a := edge[i]+lift
				var b := edge[i+1]+lift
				var a_side := (edge[i]-road.points[i]).slide(Vector3.UP).normalized()*HALF_WIDTH
				var b_side := (edge[i+1]-road.points[i+1]).slide(Vector3.UP).normalized()*HALF_WIDTH
				for quad_half: Array in [[a-a_side,b-b_side,b+b_side],[a-a_side,b+b_side,a+a_side]]:
					for tri: Array in MeshBuilder.cut_triangle(quad_half,holes):
						builder.tri(road.to_global(tri[0]),road.to_global(tri[1]),road.to_global(tri[2]),material,Vector3.UP,false)
	if builder.vertex_count()==0: return
	var mesh := MeshInstance3D.new()
	mesh.name = "BetterRoadsSeamCover"
	mesh.mesh = builder.to_mesh()
	mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	world.add_child(mesh)
	mesh.global_transform = Transform3D.IDENTITY

func _restore_road_lamps() -> void:
	# Native regeneration re-spaces lamps and drops some near wider junctions.
	# Retain every authored lamp, translating its foot with the original land.
	for row in road_state:
		var road: CBRoad = row.node
		var transforms: Array[Transform3D] = []
		for original: Transform3D in row.lamps:
			var target := original
			target.origin=land_point(original.origin)
			transforms.append(road.global_transform.affine_inverse()*target)
		road._build_lamps(transforms)
		var lamps := road.get_node_or_null("Lamps")
		if lamps!=null:
			for body in lamps.find_children("*","PhysicsBody3D",true,false):
				if body is Knockable and body._listed:body._place()

func _sign_attachment(sign: Node3D) -> Dictionary:
	# Native shop-sign names retain the building they were authored against.
	# Follow that complete building even when a tall sign has no nearby floor.
	var longest := 0
	var found := {}
	for group in assemblies:
		for node in group.nodes:
			var suffix := "_"+str(node.name)
			var index := str(sign.name).rfind(suffix)
			var serial := str(sign.name).substr(index+suffix.length()) if index>=0 else "invalid"
			if index>=0 and (serial.is_empty() or serial.is_valid_int()) and suffix.length()>longest:
				longest=suffix.length()
				found={"move":group.move}
	return found

func _join_sewers() -> void:
	var parent := world.get_node_or_null("City/Sewers")
	if parent==null: return
	var connectors: Array[Node3D] = []
	var straights: Array[Node3D] = []
	for chunk in parent.get_children():
		if not chunk is SewerChunk: continue
		chunk._bounds_ready=false
		if chunk.scene_file_path.ends_with("/corridor_straight.tscn"): straights.append(chunk)
		for marker in chunk.get_children():
			if marker is Node3D and marker.is_in_group(&"cb_connector") and chunk.joined.has(str(marker.name)):
				connectors.append(marker)
	var joined := 0
	for i in connectors.size():
		var a := connectors[i]
		for j in i:
			var b := connectors[j]
			if (poses[a] as Transform3D).origin.distance_to((poses[b] as Transform3D).origin)>0.05: continue
			var delta := b.global_position-a.global_position
			if delta.length()<0.02: continue
			var facing := (poses[a] as Transform3D).basis.z
			var axis := 0 if absf(facing.x)>absf(facing.z) else 2
			if absf(delta[axis])<0.02:
				axis = 0 if absf(delta.x)>absf(delta.z) else 2
			if absf(delta[axis])<0.02: continue
			var source: Node3D = null
			var source_port_center := Vector3.ZERO
			for candidate in straights:
				var ports: Array[Node3D] = []
				for port in candidate.get_children():
					if port is Node3D and port.is_in_group(&"cb_connector"): ports.append(port)
				if ports.size()!=2: continue
				var along := (ports[1].global_position-ports[0].global_position).normalized()
				if absf(along[axis])>0.99:
					source=candidate
					source_port_center = (ports[0].global_position+ports[1].global_position)*0.5
					break
			if source==null: continue
			var old_box: AABB = boxes[source]
			var box := AABB(old_box.position+source.global_position-(poses[source] as Transform3D).origin,old_box.size)
			var shift := (a.global_position+b.global_position)*0.5-source_port_center
			shift[axis]=0.0
			var low := minf(a.global_position[axis],b.global_position[axis])
			var high := maxf(a.global_position[axis],b.global_position[axis])
			var drift := delta if a.global_position[axis]<b.global_position[axis] else -delta
			drift[axis]=0.0
			var chunk := SewerChunk.new()
			chunk.name="BetterRoadsConnector%d"%joined
			parent.add_child(chunk)
			var count := preload("facade_join.gd").add(chunk,source,box,axis,low,high,0,shift,-1,0.0,0.0,INF,drift)
			if count>0: joined+=1
			else: chunk.queue_free()
	report.sewer_joins=joined

func _fill_boundary_joins() -> void:
	# New space can open between previously touching scenery buildings. Fill
	# only those original joins with a clipped slice of an original facade.
	# Existing models, interior dimensions and texture UVs are never stretched.
	var nodes: Array = []
	for group in assemblies: nodes.append_array(group.nodes)
	var filled := 0
	var requests: Array = []
	for i in nodes.size():
		var a: Node3D = nodes[i]
		var old_a: AABB = boxes.get(a,AABB())
		if old_a.size==Vector3.ZERO: continue
		var new_a := AABB(old_a.position+a.global_position-(poses[a] as Transform3D).origin,old_a.size)
		for j in i:
			var b: Node3D = nodes[j]
			var old_b: AABB = boxes.get(b,AABB())
			var originally_touching := old_a.grow(0.12).intersects(old_b)
			var scenery_gap := a.get_parent().name==&"Buildings" and b.get_parent().name==&"Buildings" and old_a.grow(4.0).intersects(old_b)
			if not originally_touching and not scenery_gap: continue
			if a.get_parent().name!=&"Buildings" and b.get_parent().name!=&"Buildings": continue
			var new_b := AABB(old_b.position+b.global_position-(poses[b] as Transform3D).origin,old_b.size)
			if new_a.intersects(new_b): continue
			for axis in [0,2]:
				var other: int = 2-axis
				if minf(new_a.end[other],new_b.end[other])-maxf(new_a.position[other],new_b.position[other])<0.05: continue
				var low := minf(new_a.end[axis],new_b.end[axis])
				var high := maxf(new_a.position[axis],new_b.position[axis])
				if high-low<0.03 or high-low>15.0: continue
				var original_gap := maxf(old_a.position[axis],old_b.position[axis])-minf(old_a.end[axis],old_b.end[axis])
				# Nearby, non-touching scenery shares only this narrow corridor.
				# Copying its whole depth can grow a perpendicular facade across
				# the sidewalk (Building46/44). Touching corner profiles instead
				# retain their fronts; trimming those can expose a hollow shell.
				var cross_low := maxf(new_a.position[other],new_b.position[other])-0.12
				var cross_high := minf(new_a.end[other],new_b.end[other])+0.12
				if not originally_touching:
					# Preserve narrow authored scenery gaps beyond street ends.
					# Fill only the newly inserted length, retaining the old gap.
					if original_gap<=0.12 or original_gap>=4.0 or high-low-original_gap<0.15:continue
					var original_across := minf(old_a.end[other],old_b.end[other])-maxf(old_a.position[other],old_b.position[other])
					if original_across<0.5:continue
					var left := a if new_a.end[axis]<new_b.end[axis] else b
					var left_box := new_a if left==a else new_b
					var right := b if left==a else a
					var right_box := new_b if left==a else new_a
					# Require the actual clipped mesh to reach the original base.
					# A stepped tower can have only upper-storey geometry within
					# this corridor; in that case use its neighbour's profile.
					var max_bottom := minf(new_a.position.y,new_b.position.y)+0.3
					requests.append({"source":left,"box":left_box,"axis":axis,"low":low-0.12,"high":high-original_gap,"cross":other,"cross_low":cross_low,"cross_high":cross_high,"bottom":max_bottom,"fallback":right,"fallback_box":right_box})
					continue
				# Original bevels/roof edges rely on overlapping neighbouring
				# bounds. Preserve that overlap at both ends of the new section;
				# filling only the AABB gap leaves a slit above the facade.
				var overlap := maxf(0.0,minf(old_a.end[axis],old_b.end[axis])-maxf(old_a.position[axis],old_b.position[axis]))
				low-=overlap
				high+=overlap
				var source := a if a.get_parent().name==&"Buildings" else b
				var source_box := new_a if source==a else new_b
				requests.append({"source":source,"box":source_box,"axis":axis,"low":low,"high":high,"cross":-1,"cross_low":0.0,"cross_high":0.0,"bottom":INF})
				# At a staggered corner the two original facade profiles overlap
				# only near their ends. Extend both profiles through the insertion:
				# a centre slice from just one can miss the other's recessed wall.
				var across := minf(new_a.end[other],new_b.end[other])-maxf(new_a.position[other],new_b.position[other])
				if a.get_parent().name==&"Buildings" and b.get_parent().name==&"Buildings" and across<minf(new_a.size[other],new_b.size[other])*0.25:
					var second := b if source==a else a
					var second_box := new_b if source==a else new_a
					# Only continue the shared corner of the second facade. Its
					# entire depth would fill the original recessed sidewalk pocket.
					requests.append({"source":second,"box":second_box,"axis":axis,"low":low,"high":high,"cross":other,"cross_low":cross_low,"cross_high":cross_high,"bottom":INF})
	# Multiple attached units can request the same extension. Union their
	# intervals before building it, so coincident end walls cannot flicker.
	var merged: Array = []
	for request in requests:
		var index := 0
		while index<merged.size():
			var previous: Dictionary = merged[index]
			var same: bool = request.source==previous.source and request.axis==previous.axis and request.cross==previous.cross and absf(request.cross_low-previous.cross_low)<0.001 and absf(request.cross_high-previous.cross_high)<0.001 and request.bottom==previous.bottom and request.get("fallback")==previous.get("fallback")
			if same and request.low<=previous.high+0.001 and request.high>=previous.low-0.001:
				request.low=minf(request.low,previous.low)
				request.high=maxf(request.high,previous.high)
				merged.remove_at(index)
				index=0
			else:index+=1
		merged.append(request)
	for request in merged:
		var count := preload("facade_join.gd").add(world.get_node("City/Buildings"),request.source,request.box,request.axis,request.low,request.high,filled,Vector3.ZERO,request.cross,request.cross_low,request.cross_high,request.bottom)
		if count==0 and request.has("fallback"):
			count=preload("facade_join.gd").add(world.get_node("City/Buildings"),request.fallback,request.fallback_box,request.axis,request.low,request.high,filled,Vector3.ZERO,request.cross,request.cross_low,request.cross_high,request.bottom)
		filled+=count
	report.facade_joins=filled

func _fill_attached_unit_margins() -> void:
	# A row of attached rooms stays rigid while its surrounding block grows.
	# Lay native courtyard paving in the inserted margins, where the original
	# map relied on the rooms themselves for its ground. Never resize a room
	# or an existing sidewalk, and never pave a basement or an elevated deck.
	var added := 0
	for group in assemblies:
		var shells: Array[Node3D] = []
		for node in group.nodes:
			if node.get_parent().name==&"Interiors" and node.has_node("Shell"):
				shells.append(node.get_node("Shell"))
		if shells.size()<2: continue
		var actual: AABB = streets.bounds(shells[0])
		for shell in shells.slice(1): actual=actual.merge(streets.bounds(shell))
		if absf(actual.position.y)>0.2: continue
		var original := AABB(actual.position-group.move,actual.size)
		var lo := map_point(original.position)
		var hi := map_point(original.end)
		var target := Rect2(Vector2(lo.x,lo.z),Vector2(hi.x-lo.x,hi.z-lo.z))
		var occupied := Rect2(Vector2(actual.position.x,actual.position.z),Vector2(actual.size.x,actual.size.z))
		var margins := [
			Rect2(target.position,Vector2(occupied.position.x-target.position.x,target.size.y)),
			Rect2(Vector2(occupied.end.x,target.position.y),Vector2(target.end.x-occupied.end.x,target.size.y)),
			Rect2(Vector2(occupied.position.x,target.position.y),Vector2(occupied.size.x,occupied.position.y-target.position.y)),
			Rect2(Vector2(occupied.position.x,occupied.end.y),Vector2(occupied.size.x,target.end.y-occupied.end.y))]
		for rect: Rect2 in margins:
			if rect.size.x<0.05 or rect.size.y<0.05: continue
			var pave := CBRoad.new()
			pave.name="BetterRoadsCourtyard%d"%added
			pave.kind=CBRoad.Kind.WALK_AREA
			pave.corner_radius=0.0
			pave.width=rect.size.x
			pave.points=PackedVector3Array([Vector3(rect.get_center().x,0.0,rect.position.y),Vector3(rect.get_center().x,0.0,rect.end.y)])
			world.get_node("City/Terrain").add_child(pave)
			added+=1
	report.courtyard_margins=added

func _road_strip(row: Dictionary) -> Dictionary:
	var road: CBRoad = row.node
	var walk: float = row.walk if CBRoad.is_road_kind(road.kind) and road.sidewalks else 0.0
	var half: float = row.width*0.5+walk
	var mapped := PackedVector3Array()
	var widths: Array[float] = []
	for i in row.line.size()-1:
		var a: Vector3 = row.line[i]
		var b: Vector3 = row.line[i+1]
		var side := (b-a).slide(Vector3.UP).normalized().cross(Vector3.UP)
		var count := maxi(1,ceili(a.distance_to(b)))
		var segment_centres := PackedVector3Array()
		for step in count+1:
			if i>0 and step==0: continue
			var at := a.lerp(b,float(step)/count)
			var left := map_point(at-side*half)
			var right := map_point(at+side*half)
			var center := (left+right)*0.5
			if road.kind==CBRoad.Kind.SIDEWALK: center=map_point(at)
			widths.append(maxf(0.1,left.distance_to(right)-2.0*walk))
			if CBRoad.is_road_kind(road.kind):
				segment_centres.append(center)
				continue
			# Keep warp bends at intersections; discard collinear samples so
			# normal traffic queries do not scan a one-metre tessellation.
			while mapped.size()>=2:
				var near := Geometry3D.get_closest_point_to_segment(mapped[-1],mapped[-2],center)
				if near.distance_to(mapped[-1])>0.005: break
				mapped.remove_at(mapped.size()-1)
			mapped.append(center)
		if CBRoad.is_road_kind(road.kind) and not segment_centres.is_empty():
			# The displacement field interpolates between staggered rows inside
			# junctions. That interpolation must not invent bends in an authored
			# straight carriageway: the native crossing/kerb builder assumes its
			# segment directions describe real road arms.
			var offsets: Array[float] = []
			for center in segment_centres: offsets.append(center.dot(side))
			offsets.sort()
			var offset: float = offsets[offsets.size()/2]
			var first: Vector3 = (map_point(a-side*half)+map_point(a+side*half))*0.5
			var last: Vector3 = (map_point(b-side*half)+map_point(b+side*half))*0.5
			first+=side*(offset-first.dot(side))
			last+=side*(offset-last.dot(side))
			if mapped.is_empty(): mapped.append(first)
			mapped.append(last)
	widths.sort()
	if CBRoad.is_road_kind(road.kind) and mapped.size()>=2:
		# A staggered intersection shears the two outer corners by different
		# distances. Keep both corners covered by the native rectangular cap.
		for end in [0,1]:
			var source_index: int = 0 if end==0 else row.line.size()-1
			var neighbour: int = 1 if end==0 else row.line.size()-2
			var target_index := 0 if end==0 else mapped.size()-1
			var target_neighbour := 1 if end==0 else mapped.size()-2
			var at: Vector3 = row.line[source_index]
			var side: Vector3 = (at-row.line[neighbour]).slide(Vector3.UP).normalized().cross(Vector3.UP)
			var outward := (mapped[target_index]-mapped[target_neighbour]).slide(Vector3.UP).normalized()
			var extra := maxf(0.0,maxf((map_point(at-side*half)-mapped[target_index]).dot(outward),(map_point(at+side*half)-mapped[target_index]).dot(outward)))
			mapped[target_index]+=outward*extra
	return {"line":mapped,"width":widths[widths.size()/2] if not widths.is_empty() else row.width}

func _expand_map_bounds() -> void:
	for rig in world.get_tree().get_nodes_in_group(WorldMapRig.GROUP):
		if not world.is_ancestor_of(rig): continue
		var low := map_point(Vector3(rig.bounds_min.x,0,rig.bounds_min.y))
		var high := map_point(Vector3(rig.bounds_max.x,0,rig.bounds_max.y))
		rig.bounds_min = Vector2(low.x,low.z)
		rig.bounds_max = Vector2(high.x,high.z)
	var grid := TurfDistricts.current
	var columns := TurfCatalog.columns().duplicate()
	var rows := TurfCatalog.rows().duplicate()
	if grid == null:
		grid = TurfDistricts.new()
		grid.name = "BetterRoadsDistricts"
		world.add_child(grid)
	for i in columns.size(): columns[i] = _axis(columns[i],cuts_x)-origin.x
	for i in rows.size(): rows[i] = _z_axis(rows[i],0.0)-origin.z
	grid.columns = PackedFloat32Array(columns)
	grid.rows = PackedFloat32Array(rows)

func _stairs(node: CBStairs) -> void:
	for row in stair_state:
		if row.node==node:
			node.global_transform=row.new_xf
			node.run=row.new_run
			return

func _prepare_stairs() -> void:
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
	return map_point(at)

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

func _anchor_fences(parent: Node) -> void:
	# Collinear wall panels share one transverse position. Keep attached runs
	# against their original building; perpendicular end panels absorb the
	# changed run length, so corners remain connected without tilting walls.
	var rows: Array = []
	var parents: Array[int] = []
	for node in parent.get_children():
		if not boxes.has(node):continue
		var box: AABB = boxes[node]
		var axis := 0 if box.size.x>box.size.z else 2
		rows.append({"node":node,"box":box,"axis":axis})
		parents.append(parents.size())
	for i in rows.size():
		for j in i:
			if rows[i].axis!=rows[j].axis:continue
			var other: int = 2-rows[i].axis
			if absf(rows[i].box.get_center()[other]-rows[j].box.get_center()[other])>0.2:continue
			if rows[i].box.grow(0.12).intersects(rows[j].box):parents[_root(parents,i)]=_root(parents,j)
	var anchors := {}
	for i in rows.size():
		var row: Dictionary = rows[i]
		var other: int = 2-row.axis
		for group in assemblies:
			if group.nodes[0] is SewerChunk:continue
			for member: AABB in group.members:
				if not row.box.grow(0.12).intersects(member):continue
				var separation: float = absf(row.box.get_center()[other]-member.get_center()[other])-member.size[other]*0.5
				var key := _root(parents,i)
				if not anchors.has(key) or separation>anchors[key].score:anchors[key]={"move":group.move,"score":separation}
	for i in rows.size():
		var key := _root(parents,i)
		if not anchors.has(key):continue
		var row: Dictionary = rows[i]
		var other: int = 2-row.axis
		var old_center: Vector3 = row.box.get_center()
		var default_center := (map_point(row.box.position)+map_point(row.box.end))*0.5
		var adjustment := Vector3.ZERO
		adjustment[other]=old_center[other]+anchors[key].move[other]-default_center[other]
		fence_adjustments[row.node]=adjustment

func _expand_span(node: Node3D) -> void:
	if not boxes.has(node) or not poses.has(node): return
	var box: AABB = boxes[node]
	var old_center := box.get_center()
	var lo := map_point(box.position)
	var hi := map_point(box.end)
	var adjustment: Vector3 = fence_adjustments.get(node,Vector3.ZERO)
	lo+=adjustment
	hi+=adjustment
	var axis := 0 if box.size.x>box.size.z else 2
	for neighbour in fence_adjustments:
		if neighbour==node:continue
		var other_box: AABB = boxes[neighbour]
		if not box.grow(0.12).intersects(other_box):continue
		var other_axis := 0 if other_box.size.x>other_box.size.z else 2
		if axis==other_axis:continue
		var delta: float = fence_adjustments[neighbour][axis]
		if absf(box.position[axis]-other_box.get_center()[axis])<other_box.size[axis]*0.5+0.2:lo[axis]+=delta
		if absf(box.end[axis]-other_box.get_center()[axis])<other_box.size[axis]*0.5+0.2:hi[axis]+=delta
	# The map is piecewise linear, so mapping a span's old midpoint does
	# not generally give the midpoint of its mapped endpoints. Anchor both
	# ends exactly or adjacent fence/wall panels separate at insertion bands.
	var center := (lo+hi)*0.5
	var stretch := Vector3((hi.x-lo.x)/box.size.x if box.size.x > 0.01 else 1.0,1.0,(hi.z-lo.z)/box.size.z if box.size.z > 0.01 else 1.0)
	var xf: Transform3D = poses[node]
	node.global_transform = Transform3D(Basis.from_scale(stretch)*xf.basis,center+(xf.origin-old_center)*stretch)
	if node is Knockable and node._listed:node._place()
	# Walls keep their material assets; increase horizontal tiling when a span
	# bridges inserted road space instead of stretching the painted texture.
	var tiling := maxf(stretch.x,stretch.z)
	if tiling > 1.001:
		for mesh in node.find_children("*","MeshInstance3D",true,false):
			if mesh.mesh == null: continue
			for i in mesh.mesh.get_surface_count():
				var mat = mesh.get_active_material(i)
				if mat is BaseMaterial3D:
					var copy = mat.duplicate()
					copy.uv1_scale.x *= tiling
					mesh.set_surface_override_material(i,copy)

func _move_markers(node: Node) -> void:
	if node is Path3D or node is WorldMapRig: return
	if node is GraffitiSpot and poses.has(node):
		var wall := world.get_node_or_null("City/Fences/"+str(node.name)) as Node3D
		if wall!=null and poses.has(wall):
			var at: Vector3 = poses[node].origin
			_move(node,wall.global_transform*((poses[wall] as Transform3D).affine_inverse()*at)-at)
			return
	if node is Node3D and poses.has(node) and (node is Marker3D or node is PhysicsBody3D or node is GraffitiSpot or node is AudioStreamPlayer3D or node is Light3D or node is Decal or node.scene_file_path != ""):
		var at: Vector3 = poses[node].origin
		_move(node,land_point(at)-at)
		return
	for child in node.get_children(): _move_markers(child)
