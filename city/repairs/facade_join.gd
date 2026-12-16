extends RefCounted

# Copy a slice of original, non-interactive scenery into newly inserted space.
# Clipping preserves source UVs/normals: it never scales a facade texture or
# changes an existing building, door, window, floor or collision shape.
static func add(parent: Node3D, source: Node3D, source_box: AABB, axis: int, low: float, high: float, serial: int, transverse: Vector3 = Vector3.ZERO, cross_axis: int = -1, cross_low: float = 0.0, cross_high: float = 0.0, max_bottom: float = INF, drift: Vector3 = Vector3.ZERO, clearances: Array[AABB] = []) -> int:
	var cursor := low
	var added := 0
	var profile: Array = []
	var profile_cache := {}
	var source_left: bool = source_box.get_center()[axis]<(low+high)*0.5
	var slope := drift/maxf(high-low,0.01)
	var midpoint := (low+high)*0.5
	if source.get_parent().name==&"Buildings":profile=_source_triangles(source)
	while cursor<high-0.01:
		var stop := minf(high,cursor+source_box.size[axis])
		if stop<=cursor: break
		var segment_box := AABB(source_box.position+transverse,source_box.size)
		segment_box.position[axis] = cursor
		segment_box.size[axis] = stop-cursor
		var segment_clearances: Array[AABB] = clearances.filter(func(box: AABB) -> bool: return box.intersects(segment_box))
		var shift := transverse
		# Retain the source's outward end wall. A middle slice has an open
		# cut face, which becomes visible above a shorter adjoining building.
		# The existing overlap at the attached end covers the inner cut.
		shift[axis]=stop-source_box.end[axis] if source_box.get_center()[axis]<(low+high)*0.5 else cursor-source_box.position[axis]
		var combined := ArrayMesh.new()
		var attach: float = cursor if source_left else stop
		var join_source: bool = (source_left and absf(cursor-low)<.001) or (not source_left and absf(stop-high)<.001)
		var meshes := source.find_children("*","MeshInstance3D",true,false)
		if source is MeshInstance3D: meshes.append(source)
		for node: MeshInstance3D in meshes:
			if node.mesh==null or node.skin!=null or not node.is_visible_in_tree(): continue
			var transform := node.global_transform
			transform.origin+=shift
			var normals := transform.basis.inverse().transposed()
			for surface in node.mesh.get_surface_count():
				if node.mesh is ArrayMesh and node.mesh.surface_get_primitive_type(surface)!=Mesh.PRIMITIVE_TRIANGLES: continue
				var arrays := node.mesh.surface_get_arrays(surface)
				var positions: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
				var normal_data: PackedVector3Array = arrays[Mesh.ARRAY_NORMAL] if arrays[Mesh.ARRAY_NORMAL]!=null else PackedVector3Array()
				var uv_data: PackedVector2Array = arrays[Mesh.ARRAY_TEX_UV] if arrays[Mesh.ARRAY_TEX_UV]!=null else PackedVector2Array()
				var indices: PackedInt32Array = arrays[Mesh.ARRAY_INDEX] if arrays[Mesh.ARRAY_INDEX]!=null else PackedInt32Array()
				if indices.is_empty():
					for index in positions.size(): indices.append(index)
				var builder := SurfaceTool.new()
				builder.begin(Mesh.PRIMITIVE_TRIANGLES)
				builder.set_material(node.get_active_material(surface))
				var count := 0
				for i in range(0,indices.size()-2,3):
					var polygon: Array = []
					for k in 3:
						var index := indices[i+k]
						polygon.append({"v":transform*positions[index],"n":(normals*normal_data[index]).normalized() if normal_data.size()>index else Vector3.UP,"uv":uv_data[index] if uv_data.size()>index else Vector2.ZERO})
					polygon=_clip(_clip(polygon,axis,cursor,true),axis,stop,false)
					if cross_axis>=0:polygon=_clip(_clip(polygon,cross_axis,cross_low,true),cross_axis,cross_high,false)
					var polygons := _stitch(polygon,profile,profile_cache,axis,attach,source_left,cursor,stop) if join_source else [polygon]
					var triangles: Array = []
					for piece: Array in polygons:triangles.append_array(_clearance_triangles(piece,segment_clearances))
					for triangle: Array in triangles:
						if transform.basis.determinant()<0: triangle.reverse()
						for vertex in triangle:
							var at: Vector3 = vertex.v
							var normal: Vector3 = vertex.n
							at += slope*(at[axis]-midpoint)
							normal[axis] -= normal.dot(slope)
							builder.set_normal(normal.normalized())
							builder.set_uv(vertex.uv)
							builder.add_vertex(at)
							count+=1
				if count>0:
					if not uv_data.is_empty(): builder.generate_tangents()
					builder.commit(combined)
		if cross_axis>=0 and combined.get_surface_count()>0:
			_close_cross_cut(combined,meshes,source_box,shift,axis,cursor,stop,cross_axis,cross_low,-1,profile if join_source else [],profile_cache,attach,source_left,segment_clearances)
			_close_cross_cut(combined,meshes,source_box,shift,axis,cursor,stop,cross_axis,cross_high,1,profile if join_source else [],profile_cache,attach,source_left,segment_clearances)
		# A clipped stepped building can leave only upper-storey geometry.
		# Let the caller use its neighbour instead of creating a floating fill.
		if combined.get_surface_count()>0 and combined.get_aabb().position.y<=max_bottom:
			var body := StaticBody3D.new()
			body.name="BetterRoadsJoin%d"%(serial+added)
			body.collision_layer=1
			body.collision_mask=0
			parent.add_child(body)
			body.global_transform=Transform3D.IDENTITY
			var visible := MeshInstance3D.new()
			visible.mesh=combined
			visible.visibility_range_end=220.0
			body.add_child(visible)
			var collision := CollisionShape3D.new()
			collision.shape=combined.create_trimesh_shape()
			(collision.shape as ConcavePolygonShape3D).backface_collision=true
			body.add_child(collision)
			added+=1
		cursor=stop
	return added

static func _source_triangles(source: Node3D) -> Array:
	var result: Array = []
	var meshes := source.find_children("*","MeshInstance3D",true,false)
	if source is MeshInstance3D:meshes.append(source)
	for node: MeshInstance3D in meshes:
		if node.mesh==null or node.skin!=null or not node.is_visible_in_tree():continue
		var faces := node.mesh.get_faces()
		for i in range(0,faces.size()-2,3):
			result.append([node.global_transform*faces[i],node.global_transform*faces[i+1],node.global_transform*faces[i+2]])
	return result

static func _stitch(polygon: Array, profile: Array, cache: Dictionary, axis: int, boundary: float, left: bool, low: float, high: float) -> Array:
	var result: Array = [polygon]
	if polygon.size()<3 or profile.is_empty():return result
	var ea: Vector3 = polygon[1].v-polygon[0].v
	var eb: Vector3 = polygon[2].v-polygon[0].v
	var aa := ea.dot(ea);var bb := eb.dot(eb);var ab := ea.dot(eb)
	var determinant := aa*bb-ab*ab
	if absf(determinant)<0.00000001 or absf(ea.cross(eb).normalized()[axis])>.2:return result
	var uv_a: Vector2 = polygon[1].uv-polygon[0].uv
	var uv_b: Vector2 = polygon[2].uv-polygon[0].uv
	var u: int = (axis+1)%3;var v: int = (axis+2)%3
	# Follow every authored profile break. Joining only the two endpoints
	# of a clipped edge cuts across recessed cornices and leaves triangular
	# holes between the new roof/wall and its original neighbour.
	var divided: Array = []
	for i in polygon.size():
		var a: Dictionary = polygon[i];var b: Dictionary = polygon[(i+1)%polygon.size()]
		divided.append(a)
		if absf(a.v[axis]-boundary)>.0002 or absf(b.v[axis]-boundary)>.0002:continue
		var start := Vector2(a.v[u],a.v[v]);var along := Vector2(b.v[u],b.v[v])-start
		var times := {}
		for triangle: Array in profile:
			for k in 3:
				var c: Vector3 = triangle[k];var d: Vector3 = triangle[(k+1)%3]
				var edge := Vector2(d[u]-c[u],d[v]-c[v]);var det := along.cross(edge)
				if absf(det)<.0000001:continue
				var offset := Vector2(c[u],c[v])-start
				var t := offset.cross(edge)/det;var s := offset.cross(along)/det
				if t>.00001 and t<.99999 and s>=-.00001 and s<=1.00001:times[snappedf(t,.000001)]=true
		var ordered := times.keys();ordered.sort()
		for t: float in ordered:
			divided.append({"v":a.v.lerp(b.v,t),"n":a.n.lerp(b.n,t).normalized(),"uv":a.uv.lerp(b.uv,t)})
	# Select the source face inside each interval, then extrapolate its plane
	# to both ends. At a stepped silhouette the two adjacent intervals need
	# different endpoint depths; a shared point sample cuts off the corner.
	for i in divided.size():
		var j: int = (i+1)%divided.size()
		var a: Dictionary = divided[i];var b: Dictionary = divided[j]
		if absf(a.v[axis]-boundary)>.0002 or absf(b.v[axis]-boundary)>.0002:continue
		var middle: Vector3 = (a.v+b.v)*.5
		var key := Vector2(snappedf(middle[u],.000001),snappedf(middle[v],.000001))
		if not cache.has(key):
			var at: float = -INF if left else INF
			var face: Array = []
			for triangle: Array in profile:
				var pa: Vector3 = triangle[0];var pb: Vector3 = triangle[1];var pc: Vector3 = triangle[2]
				var dx := pb[u]-pa[u];var dy := pb[v]-pa[v];var ex := pc[u]-pa[u];var ey := pc[v]-pa[v]
				var det := dx*ey-dy*ex
				if absf(det)<.0000001:continue
				var px: float = middle[u]-pa[u];var py: float = middle[v]-pa[v]
				var ss: float = (px*ey-py*ex)/det;var tt: float = (dx*py-dy*px)/det
				if ss<-.000001 or tt<-.000001 or ss+tt>1.000001:continue
				var hit: float = pa[axis]+ss*(pb[axis]-pa[axis])+tt*(pc[axis]-pa[axis])
				if (left and hit>at) or (not left and hit<at):at=hit;face=triangle
			cache[key]=face
		var face: Array = cache[key]
		if face.is_empty():continue
		var normal: Vector3 = (face[1]-face[0]).cross(face[2]-face[0])
		var ends: Array = []
		for vertex: Dictionary in [a,b]:
			var target: float = vertex.v[axis]+normal.dot(face[0]-vertex.v)/normal[axis]
			if absf(target-boundary)>2.0:target=boundary
			target=minf(target,boundary) if left else maxf(target,boundary)
			var out: Dictionary = vertex.duplicate()
			var delta := Vector3.ZERO;delta[axis]=target-vertex.v[axis]
			out.uv+=uv_a*((delta.dot(ea)*bb-delta.dot(eb)*ab)/determinant)+uv_b*((delta.dot(eb)*aa-delta.dot(ea)*ab)/determinant)
			out.v[axis]=target
			ends.append(out)
		if a.v.distance_squared_to(ends[0].v)>.0000000001 or b.v.distance_squared_to(ends[1].v)>.0000000001:
			result.append([b,a,ends[0],ends[1]])
	return result

static func _close_cross_cut(combined: ArrayMesh, meshes: Array, source_box: AABB, shift: Vector3, axis: int, low: float, high: float, cross_axis: int, boundary: float, side: int, profile: Array, cache: Dictionary, attach: float, left: bool, clearances: Array[AABB]) -> void:
	var edge: float = (source_box.position[cross_axis] if side<0 else source_box.end[cross_axis])+shift[cross_axis]
	if (boundary-edge)*side>=-0.02:return
	var bounds := combined.get_aabb()
	# A transverse trim is a new exterior wall, not an open mesh cut. Copy
	# the original outward-facing facade into that plane, retaining its native
	# materials/UVs. Only new scenery is capped; authored objects stay intact.
	for node: MeshInstance3D in meshes:
		if node.mesh==null or node.skin!=null or not node.is_visible_in_tree():continue
		var xf := node.global_transform;xf.origin+=shift
		var normal_xf := xf.basis.inverse().transposed()
		for surface in node.mesh.get_surface_count():
			if node.mesh is ArrayMesh and node.mesh.surface_get_primitive_type(surface)!=Mesh.PRIMITIVE_TRIANGLES:continue
			var arrays: Array = node.mesh.surface_get_arrays(surface)
			var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
			var normals: PackedVector3Array = arrays[Mesh.ARRAY_NORMAL] if arrays[Mesh.ARRAY_NORMAL]!=null else PackedVector3Array()
			var uvs: PackedVector2Array = arrays[Mesh.ARRAY_TEX_UV] if arrays[Mesh.ARRAY_TEX_UV]!=null else PackedVector2Array()
			var indices: PackedInt32Array = arrays[Mesh.ARRAY_INDEX] if arrays[Mesh.ARRAY_INDEX]!=null else PackedInt32Array()
			if indices.is_empty():
				for i in vertices.size():indices.append(i)
			var builder := SurfaceTool.new();builder.begin(Mesh.PRIMITIVE_TRIANGLES)
			builder.set_material(node.get_active_material(surface))
			var count := 0
			for i in range(0,indices.size()-2,3):
				var normal := Vector3.ZERO;var center := Vector3.ZERO
				for k in 3:
					var index: int = indices[i+k]
					center+=xf*vertices[index]
					if normals.size()>index:normal+=normal_xf*normals[index]
				center/=3.0
				if normal.normalized()[cross_axis]*side<.05 or absf(center[cross_axis]-edge)>1.5:continue
				var polygon: Array = []
				var outward := Vector3.ZERO;outward[cross_axis]=side
				for k in 3:
					var index: int = indices[i+k];var at: Vector3 = xf*vertices[index]
					at[cross_axis]=boundary
					polygon.append({"v":at,"n":outward,"uv":uvs[index] if uvs.size()>index else Vector2.ZERO})
				polygon=_clip(_clip(polygon,axis,low,true),axis,high,false)
				polygon=_clip(_clip(polygon,1,bounds.position.y,true),1,bounds.end.y,false)
				var triangles: Array = []
				for piece: Array in _stitch(polygon,profile,cache,axis,attach,left,low,high):triangles.append_array(_clearance_triangles(piece,clearances))
				for triangle: Array in triangles:
					if xf.basis.determinant()<0:triangle.reverse()
					for vertex in triangle:
						builder.set_normal(vertex.n);builder.set_uv(vertex.uv);builder.add_vertex(vertex.v);count+=1
			if count>0:
				if not uvs.is_empty():builder.generate_tangents()
				builder.commit(combined)

static func _clearance_triangles(polygon: Array, clearances: Array[AABB]) -> Array:
	var triangles := _triangulate(polygon)
	for box in clearances:
		var outside: Array = []
		for triangle: Array in triangles:
			var a: Vector3 = triangle[0].v
			var b: Vector3 = triangle[1].v
			var c: Vector3 = triangle[2].v
			var low := a.min(b).min(c)
			var high := a.max(b).max(c)
			if not AABB(low,high-low).intersects(box):
				outside.append(triangle)
				continue
			var remaining := triangle
			for axis in 3:
				outside.append_array(_triangulate(_clip(remaining,axis,box.position[axis],false)))
				remaining = _clip(remaining,axis,box.position[axis],true)
				outside.append_array(_triangulate(_clip(remaining,axis,box.end[axis],true)))
				remaining = _clip(remaining,axis,box.end[axis],false)
				if remaining.is_empty(): break
		triangles = outside
	return triangles

static func _triangulate(polygon: Array) -> Array:
	polygon=polygon.duplicate()
	for i in range(polygon.size()-1,-1,-1):
		if polygon.size()>2 and polygon[i].v.distance_squared_to(polygon[(i+1)%polygon.size()].v)<.0000000001:polygon.remove_at(i)
	if polygon.size()<3:return []
	if polygon.size()==3:
		var a: Vector3 = polygon[1].v-polygon[0].v
		var b: Vector3 = polygon[2].v-polygon[0].v
		return [polygon] if a.cross(b).length_squared()>0.0000000001 else []
	var normal := Vector3.ZERO
	var origin: Vector3 = polygon[0].v
	for i in polygon.size():normal+=(polygon[i].v-origin).cross(polygon[(i+1)%polygon.size()].v-origin)
	if normal.length_squared()<.0000000001:return []
	var axis := normal.abs().max_axis_index()
	var u: int = (axis+1)%3;var v: int = (axis+2)%3
	var points := PackedVector2Array();var area := 0.0
	for vertex: Dictionary in polygon:points.append(Vector2(vertex.v[u]-origin[u],vertex.v[v]-origin[v]))
	for i in points.size():area+=points[i].cross(points[(i+1)%points.size()])
	var indices := Geometry2D.triangulate_polygon(points)
	var result: Array = []
	for i in range(0,indices.size()-2,3):
		var triangle: Array = [polygon[indices[i]],polygon[indices[i+1]],polygon[indices[i+2]]]
		if area<0:triangle.reverse()
		result.append(triangle)
	return result

static func _clip(polygon: Array, axis: int, boundary: float, greater: bool) -> Array:
	var out: Array = []
	if polygon.is_empty(): return out
	var a: Dictionary = polygon[-1]
	var a_inside: bool = a.v[axis]>=boundary if greater else a.v[axis]<=boundary
	for b: Dictionary in polygon:
		var b_inside: bool = b.v[axis]>=boundary if greater else b.v[axis]<=boundary
		if a_inside!=b_inside:
			var t: float = (boundary-a.v[axis])/(b.v[axis]-a.v[axis])
			var at: Vector3 = a.v.lerp(b.v,t)
			at[axis] = boundary
			out.append({"v":at,"n":a.n.lerp(b.n,t).normalized(),"uv":a.uv.lerp(b.uv,t)})
		if b_inside: out.append(b)
		a=b
		a_inside=b_inside
	return out
