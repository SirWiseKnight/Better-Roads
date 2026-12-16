extends RefCounted

const CoordinateMap := preload("coordinate_map.gd")
const LandAttachments := preload("land_attachments.gd")

static func build_assemblies(world: Node3D, poses: Dictionary, boxes: Dictionary, coordinates: CoordinateMap) -> Array:
	var assemblies: Array = []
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
			var attached_units := node_a.get_parent().name==&"Interiors" and node_b.get_parent()==node_a.get_parent() and _shells_touch(node_a,node_b,boxes)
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
		group.move = coordinates.map_point(center)-center
		if group.nodes.any(func(node):return node.get_parent().name==&"Interiors"):
			# A building beyond a road end can have its bounding-box centre in
			# the road's projected insertion band. Move its whole block to one
			# side; an interpolated fraction pushes attached walls into sidewalks.
			group.move.x=coordinates.map_rigid_x(center.x)-center.x
	_align_market_stairwell(world,assemblies)
	return assemblies

static func _align_market_stairwell(world: Node3D, assemblies: Array) -> void:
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

static func _root(parents: Array[int], index: int) -> int:
	while parents[index] != index: index = parents[index]
	return index

static func _shells_touch(a: Node3D,b: Node3D, boxes: Dictionary) -> bool:
	# Separate authored roof-stair modules have no Shell child. Their piers,
	# landing, steps and guards still belong to the buildings they touch.
	if a.scene_file_path.ends_with("/roof_stair.tscn") or b.scene_file_path.ends_with("/roof_stair.tscn"):
		return boxes.has(a) and boxes.has(b) and (boxes[a] as AABB).grow(0.12).intersects(boxes[b])
	var shell_a := a.get_node_or_null("Shell")
	var shell_b := b.get_node_or_null("Shell")
	if shell_a==null or shell_b==null or not boxes.has(shell_a) or not boxes.has(shell_b):return false
	return (boxes[shell_a] as AABB).grow(0.12).intersects(boxes[shell_b])

# Keep authored garage parking offsets and deck heights rigidly attached.

static func place_fixtures(city: Node, poses: Dictionary, assemblies: Array, land: LandAttachments, report: Dictionary) -> void:
	for group_name in ["Props","Lamps","Signs","Cars","ParkedCars"]:
		var group := city.get_node_or_null(group_name)
		if group == null: continue
		for node in group.get_children():
			if not node is Node3D or not poses.has(node): continue
			var at: Vector3 = poses[node].origin
			if group_name in ["Cars","ParkedCars"]:
				move(node,land.vehicle_land_point(at)-at,report)
				continue
			if land.fixture_attachments.has(node):
				move(node,land.fixture_attachments[node].move,report)
				continue
			if group_name=="Signs":
				var attached := _sign_attachment(node,assemblies)
				if not attached.is_empty():
					move(node,attached.move,report)
					continue
			move(node,land.land_point(at)-at,report)

static func _sign_attachment(sign: Node3D, assemblies: Array) -> Dictionary:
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

static func stretch_fences(parent: Node, boxes: Dictionary, poses: Dictionary, assemblies: Array, coordinates: CoordinateMap) -> void:
	if parent == null: return
	var roof_moves := _roof_fence_moves(parent,boxes,assemblies)
	var adjustments := _anchor_fences(parent,boxes,assemblies,coordinates,roof_moves)
	for node in parent.get_children():
		if not node is Node3D: continue
		if roof_moves.has(node):
			var xf: Transform3D = poses[node]
			xf.origin += roof_moves[node] as Vector3
			node.global_transform = xf
			if node is Knockable and node._listed: node._place()
		else:
			_expand_span(node,boxes,poses,adjustments,coordinates)

static func _roof_fence_moves(parent: Node, boxes: Dictionary, assemblies: Array) -> Dictionary:
	# Estonia fixed this - roof fences keep their full size and move with the building.
	var roofs: Array[Dictionary] = []
	for group: Dictionary in assemblies:
		if group.nodes[0] is SewerChunk: continue
		for member: AABB in group.members:
			if member.size.y < 1.0: continue
			var footprint := Rect2(Vector2(member.position.x,member.position.z),Vector2(member.size.x,member.size.z))
			roofs.append({"footprint":footprint.grow(0.12),"height":member.end.y,"move":group.move})
	var moves: Dictionary = {}
	for node in parent.get_children():
		if not boxes.has(node) or not node is Node3D: continue
		var box: AABB = boxes[node]
		var footprint := Rect2(Vector2(box.position.x,box.position.z),Vector2(box.size.x,box.size.z))
		var nearest := 0.4
		for roof in roofs:
			var distance := absf(box.position.y-float(roof.height))
			if distance >= nearest or not (roof.footprint as Rect2).encloses(footprint): continue
			moves[node] = roof.move
			nearest = distance
	return moves

static func _anchor_fences(parent: Node, boxes: Dictionary, assemblies: Array, coordinates: CoordinateMap, roof_moves: Dictionary) -> Dictionary:
	var fence_adjustments: Dictionary = {}
	# Collinear wall panels share one transverse position. Keep attached runs
	# against their original building; perpendicular end panels absorb the
	# changed run length, so corners remain connected without tilting walls.
	var rows: Array = []
	var parents: Array[int] = []
	for node in parent.get_children():
		if not boxes.has(node) or roof_moves.has(node):continue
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
		var default_center := (coordinates.map_point(row.box.position)+coordinates.map_point(row.box.end))*0.5
		var adjustment := Vector3.ZERO
		adjustment[other]=old_center[other]+anchors[key].move[other]-default_center[other]
		fence_adjustments[row.node]=adjustment

	return fence_adjustments

static func _expand_span(node: Node3D, boxes: Dictionary, poses: Dictionary, fence_adjustments: Dictionary, coordinates: CoordinateMap) -> void:
	if not boxes.has(node) or not poses.has(node): return
	var box: AABB = boxes[node]
	var old_center := box.get_center()
	var lo := coordinates.map_point(box.position)
	var hi := coordinates.map_point(box.end)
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

static func move_markers(node: Node, world: Node3D, poses: Dictionary, land: LandAttachments, report: Dictionary) -> void:
	if node is Path3D or node is WorldMapRig: return
	if node is GraffitiSpot and poses.has(node):
		var wall := world.get_node_or_null("City/Fences/"+str(node.name)) as Node3D
		if wall!=null and poses.has(wall):
			var at: Vector3 = poses[node].origin
			move(node,wall.global_transform*((poses[wall] as Transform3D).affine_inverse()*at)-at,report)
			return
	if node is Node3D and poses.has(node) and (node is Marker3D or node is PhysicsBody3D or node is GraffitiSpot or node is AudioStreamPlayer3D or node is Light3D or node is Decal or node.scene_file_path != ""):
		var at: Vector3 = poses[node].origin
		if land.fixture_attachments.has(node):
			move(node,land.fixture_attachments[node].move,report)
		else:
			move(node,land.land_point(at)-at,report)
		return
	for child in node.get_children(): move_markers(child,world,poses,land,report)

static func move(node: Node3D, move: Vector3, report: Dictionary) -> void:
	if move.length_squared() < 0.000001: return
	translate(node,move)
	report.objects += 1

static func translate(node: Node3D, move: Vector3) -> void:
	var bodies := node.find_children("*","PhysicsBody3D",true,false)
	if node is PhysicsBody3D: bodies.append(node)
	var poses: Array[Transform3D] = []
	for body in bodies: poses.append(body.global_transform)
	var npc_yaws: Dictionary = {}
	for body in bodies:
		if body is Npc: npc_yaws[body] = body.world_yaw()
	node.global_position += move
	for i in bodies.size():
		var body: Node3D = bodies[i]
		var pose := poses[i]
		pose.origin += move
		body.global_transform = pose
		for property in body.get_property_list():
			var key := String(property.name)
			if key == "net_position":
				body.set(key,body.get(key)+move)
			elif key in ["_spawn_xform","_home_xform","_pose_guard"]:
				var cached: Transform3D = body.get(key)
				cached.origin += move
				body.set(key,cached)
		if body is Npc:
			# AI and vendor recovery retain world-space posts independently of
			# their parent. Otherwise they walk/respawn back into the old room.
			body.home_position += move
			body.set_world_yaw(npc_yaws[body])
			body.net_yaw = npc_yaws[body]
			for key in [&"_ground_home_at",&"_ground_ref",&"_ground_last"]:
				var at: Vector3 = body.get(key)
				if at.is_finite(): body.set(key,at+move)
			if VendorGuard.keeps(body):
				var post: RefCounted = VendorGuard.current.get("_posts")[body]
				post.set("at",post.get("at")+move)
		body.reset_physics_interpolation()
		if body is Knockable and body._listed:body._place()

static func bounds(node: Node3D) -> AABB:
	var box := AABB()
	var first := true
	var meshes := node.find_children("*", "MeshInstance3D", true, false)
	if node is MeshInstance3D: meshes.append(node)
	for mesh in meshes:
		var part: AABB = mesh.global_transform * mesh.get_aabb()
		box = part if first else box.merge(part)
		first = false
	return box
