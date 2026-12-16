extends RefCounted

const ZEBRA_SLACK := 0.75

var _no_walk: Array = []

func rebuild(world: Node) -> int:
	var rects: Array = []
	for node in world.find_children("*","Node3D",true,false):
		var road := node as CBRoad
		if road == null or road.kind != CBRoad.Kind.ROAD or road.preview or not road.crosswalks or road.points.size() < 2: continue
		road.set(&"_geo_dirty",true)
		var zebras: Array[Vector2] = []
		for j: Dictionary in road._find_junctions():
			var sn := float(j.sin)
			var w := float(j.hb)/sn
			var sw := float(j.other_sw)
			var gap := 0.3 if sw > 0.0 else 0.6
			var depth := maxf(2.0,sw/sn-0.6) if sw > 0.0 else 3.0
			for side in 2:
				if not bool((j.a_arms as Array)[side]): continue
				var near := float(j.s)+(1.0 if side == 1 else -1.0)*(w+gap)
				var far := near+(1.0 if side == 1 else -1.0)*depth
				zebras.append(Vector2(minf(near,far)-ZEBRA_SLACK,maxf(near,far)+ZEBRA_SLACK))
		var half := road.width*0.5
		var along := 0.0
		for i in road.points.size()-1:
			var p0 := road.to_global(road.points[i])
			var p1 := road.to_global(road.points[i+1])
			var seg := Vector2(p1.x-p0.x,p1.z-p0.z).length()
			if seg < 0.01: continue
			for piece: Vector2 in CBRoad._minus(Vector2(along,along+seg),zebras):
				var a := p0.lerp(p1,(piece.x-along)/seg)
				var b := p0.lerp(p1,(piece.y-along)/seg)
				var a2 := Vector2(a.x,a.z)
				var b2 := Vector2(b.x,b.z)
				rects.append([a2,(b2-a2).normalized(),piece.y-piece.x,half,(a.y+b.y)*0.5,Rect2(a2,Vector2.ZERO).expand(b2).grow(half)])
			along += seg
	_no_walk = rects
	return rects.size()

func jaywalks(path: PackedVector3Array) -> bool:
	if _no_walk.is_empty() or path.size() < 2:
		return false
	# Every wandering NPC asks this for each walk it considers, so only the no-walk strips the
	# walk's own box touches are tested, not all of them at every step.
	var box := Rect2(Vector2(path[0].x, path[0].z), Vector2.ZERO)
	for p: Vector3 in path:
		box = box.expand(Vector2(p.x, p.z))
	var rects: Array = []
	for r: Array in _no_walk:
		if (r[5] as Rect2).intersects(box, true):
			rects.append(r)
	if rects.is_empty():
		return false
	var start := path[0]
	for i in path.size()-1:
		var steps := maxi(int(ceil(path[i].distance_to(path[i+1])/0.75)),1)
		for k in steps+1:
			var at := path[i].lerp(path[i+1],float(k)/float(steps))
			if at.distance_to(start) < 1.5: continue
			var flat := Vector2(at.x,at.z)
			for r: Array in rects:
				if not (r[5] as Rect2).has_point(flat) or absf(at.y-float(r[4])) > 1.5: continue
				var rel: Vector2 = flat-(r[0] as Vector2)
				var t := rel.dot(r[1] as Vector2)
				if t >= 0.0 and t <= float(r[2]) and absf(rel.cross(r[1] as Vector2)) <= float(r[3]):
					return true
	return false
