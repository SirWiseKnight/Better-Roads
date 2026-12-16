extends RefCounted

const CoordinateMap := preload("coordinate_map.gd")
const LandAttachments := preload("land_attachments.gd")

static func capture(world: Node3D) -> Array:
	var roads: Array = []
	for node in world.get_tree().get_nodes_in_group(CBRoad.GROUP):
		if not node is CBRoad or not world.is_ancestor_of(node) or node.preview: continue
		var line := PackedVector3Array()
		for point in node.points: line.append(node.to_global(point))
		var lamps: Array[Transform3D] = []
		var lamp_root := node.get_node_or_null("Lamps")
		if lamp_root!=null:
			for lamp in lamp_root.get_children():
				if lamp is Node3D:lamps.append(lamp.global_transform)
		roads.append({"node":node,"line":line,"width":node.width,"walk":node.sidewalk_width,"kerb":node.kerb_height,"lamps":lamps})
	return roads

static func widen(road_state: Array, coordinates: CoordinateMap, report: Dictionary) -> void:
	for row in road_state:
		var road: CBRoad = row.node
		var warped := _road_strip(row,coordinates)
		var points := PackedVector3Array()
		for at in warped.line: points.append(road.to_local(at))
		road.points = points
		# Sidewalk dimensions and heights are deliberately untouched.
		assert(is_equal_approx(road.sidewalk_width,row.walk))
		assert(is_equal_approx(road.kerb_height,row.kerb))
		if row.line.size() >= 2 and road.kind != CBRoad.Kind.SIDEWALK:
			road.width = warped.width
			if road.width > float(row.width)+0.01: report.roads += 1

static func carriageways(road_state: Array) -> Array[Dictionary]:
	var carriageways: Array[Dictionary] = []
	for row in road_state:
		var road: CBRoad = row.node
		if not CBRoad.is_road_kind(road.kind): continue
		var line := PackedVector3Array()
		for p in road.points: line.append(road.to_global(p))
		carriageways.append({"half":road.width*0.5,"line":line,"band":null,"kerb":road.sidewalks})
	return carriageways

static func _road_strip(row: Dictionary, coordinates: CoordinateMap) -> Dictionary:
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
			var left := coordinates.map_point(at-side*half)
			var right := coordinates.map_point(at+side*half)
			var center := (left+right)*0.5
			if road.kind==CBRoad.Kind.SIDEWALK: center=coordinates.map_point(at)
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
			var first: Vector3 = (coordinates.map_point(a-side*half)+coordinates.map_point(a+side*half))*0.5
			var last: Vector3 = (coordinates.map_point(b-side*half)+coordinates.map_point(b+side*half))*0.5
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
			var extra := maxf(0.0,maxf((coordinates.map_point(at-side*half)-mapped[target_index]).dot(outward),(coordinates.map_point(at+side*half)-mapped[target_index]).dot(outward)))
			mapped[target_index]+=outward*extra
	return {"line":mapped,"width":widths[widths.size()/2] if not widths.is_empty() else row.width}

static func cover_seams(world: Node3D, road_state: Array) -> void:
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

static func restore_lamps(road_state: Array, land: LandAttachments) -> void:
	# Native regeneration re-spaces lamps and drops some near wider junctions.
	# Retain every authored lamp, translating its foot with the original land.
	for row in road_state:
		var road: CBRoad = row.node
		var transforms: Array[Transform3D] = []
		for original: Transform3D in row.lamps:
			var target := original
			target.origin=land.land_point(original.origin)
			transforms.append(road.global_transform.affine_inverse()*target)
		road._build_lamps(transforms)
		var lamps := road.get_node_or_null("Lamps")
		if lamps!=null:
			for body in lamps.find_children("*","PhysicsBody3D",true,false):
				if body is Knockable and body._listed:body._place()
