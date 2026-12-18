extends RefCounted

const CoordinateMap := preload("res://mods/better_roads/city/coordinate_map.gd")

const WorldObjects := preload("res://mods/better_roads/city/world_objects.gd")

static func fill_boundaries(world: Node3D, assemblies: Array, poses: Dictionary, boxes: Dictionary, report: Dictionary) -> void:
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
	# Estonia fixed this - new facade sections leave room for the original fire escapes.
	var clearances: Array[AABB] = []
	for prop: Node3D in world.get_node("City/Props").get_children():
		if not prop.scene_file_path.contains("/Props/FireEscape/") or not boxes.has(prop): continue
		var box: AABB = boxes[prop]
		box.position += prop.global_position-(poses[prop] as Transform3D).origin
		clearances.append(box.grow(0.02))
	for request in merged:
		var count := preload("facade_join.gd").add(world.get_node("City/Buildings"),request.source,request.box,request.axis,request.low,request.high,filled,Vector3.ZERO,request.cross,request.cross_low,request.cross_high,request.bottom,Vector3.ZERO,clearances)
		if count==0 and request.has("fallback"):
			count=preload("facade_join.gd").add(world.get_node("City/Buildings"),request.fallback,request.fallback_box,request.axis,request.low,request.high,filled,Vector3.ZERO,request.cross,request.cross_low,request.cross_high,request.bottom,Vector3.ZERO,clearances)
		filled+=count
	report.facade_joins=filled

static func fill_courtyard_margins(world: Node3D, assemblies: Array, coordinates: CoordinateMap, report: Dictionary) -> void:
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
		var actual: AABB = WorldObjects.bounds(shells[0])
		for shell in shells.slice(1): actual=actual.merge(WorldObjects.bounds(shell))
		if absf(actual.position.y)>0.2: continue
		var original := AABB(actual.position-group.move,actual.size)
		var lo := coordinates.map_point(original.position)
		var hi := coordinates.map_point(original.end)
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

static func join_sewers(world: Node3D, poses: Dictionary, boxes: Dictionary, report: Dictionary) -> void:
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
