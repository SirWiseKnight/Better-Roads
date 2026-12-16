extends RefCounted

var cuts_x: Array[Vector3] = []
var cuts_z: Array[Vector3] = []
var z_segments: Array[Dictionary] = []
var z_bundles: Array[Array] = []
var origin := Vector3.ZERO

func configure(road_state: Array) -> void:
	for row: Dictionary in road_state:
		var node: CBRoad = row.node
		var line: PackedVector3Array = row.line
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

func has_changes() -> bool:
	return not cuts_x.is_empty() or not cuts_z.is_empty()

func map_rigid_x(x: float) -> float:
	return _rigid_axis(x,cuts_x)-origin.x

func unmap_point(at: Vector3) -> Vector3:
	var x := _inverse_axis(at.x+origin.x,cuts_x)
	return Vector3(x,at.y,_inverse_z(at.z+origin.z,x))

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

func expand_bounds(world: Node3D) -> void:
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
