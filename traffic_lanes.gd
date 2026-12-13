extends RefCounted

# Authored traffic loops predate the road edits. Offset the complete curve toward
# its driving side, including bends, then carry it with moved road centerlines.
# The loops were generated ORIGINAL_LANE metres right of each road's centre line. A widened
# street of WIDE_WIDTH or more is marked as two lanes each way (CBRoad._build_markings), so
# traffic moves to the middle of the kerb-side lane instead of straddling the lane line (unless
# the town parks cars along it: then the kerb lane is theirs and traffic keeps its inner lane);
# a narrower one keeps one lane each way, centred in its half. Where a loop turns right the
# move is cut back so the corner never folds over itself (MIN_RADIUS), easing in and out.
const ORIGINAL_LANE := 1.88
const WIDE_WIDTH := 11.0
const MIN_RADIUS := 2.5
const EASE_POINTS := 4
static func apply(world: Node, bands: Array[Dictionary]) -> int:
	var changed := 0
	var paths := world.get_tree().get_nodes_in_group(MavsTrafficPath.GROUP)
	for path in paths:
		if not path is MavsTrafficPath or not world.is_ancestor_of(path): continue
		if path.curve == null or path.curve.point_count < 2: continue
		if path.has_meta(&"better_cars_lane_original"): continue
		var original: Curve3D = path.curve.duplicate(true)
		var updated: Curve3D = original.duplicate(true)
		var points := PackedVector3Array()
		for i in original.point_count: points.append(path.to_global(original.get_point_position(i)))
		var graph := String(path.name).begins_with("Graph")
		var closed := points[0].distance_to(points[-1]) < 0.1
		var moved := false
		var room := right_turn_room(points,closed,bands)
		for i in points.size():
			var at := points[i]
			var shift := Vector3.ZERO
			if graph:
				for band in bands:
					if String(path.name) == "Graph"+String(band.road.name):
						shift = band.center_shift
			else:
				var previous: int = (points.size()-2 if closed else 0) if i == 0 else i-1
				var following: int = (1 if closed else i) if i == points.size()-1 else i+1
				var tangent := points[following]-points[previous]
				tangent.y = 0.0
				var right := tangent.normalized().cross(Vector3.UP)
				var best := INF
				var give := 0.0
				for band in bands:
					var distance := distance_to_line(at,band.line)
					if distance < best and distance < float(band.half)+8.0:
						best = distance
						give = lane_shift(band)
					# The falloff is along intersecting streets, preserving their
					# straight lane while easing shifted junctions into the network.
					var weight := clampf((float(band.half)+8.0-distance)/4.0,0.0,1.0)
					if band.center_shift != Vector3.ZERO:
						var direction: Vector3 = (band.line[-1]-band.line[0]).normalized()
						for other in bands:
							if other == band or other.center_shift == band.center_shift: continue
							var other_direction: Vector3 = (other.line[-1]-other.line[0]).normalized()
							if absf(direction.dot(other_direction))<0.95: continue
							# A nearby parallel road keeps its own center. Blend the
							# junction between the two instead of shifting both lanes.
							var other_distance := distance_to_line(at,other.line)
							weight *= clampf(0.5+(other_distance-distance)/4.0,0.0,1.0)
					shift += (band.center_shift as Vector3)*weight
				shift += right*give*float(room[i])
			updated.set_point_position(i,path.to_local(at+shift))
			moved = moved or shift.length_squared()>0.0001
		if not moved: continue
		var followers: Dictionary = {}
		for child in path.get_children():
			if child is PathFollow3D: followers[child] = child.global_position
		path.set_meta(&"better_cars_lane_original",original)
		path.curve = updated
		for follower in followers:
			follower.progress = updated.get_closest_offset(path.to_local(followers[follower]))
		changed += 1
	for path in paths:
		if path is MavsTrafficPath and world.is_ancestor_of(path): path.refresh_links()
	return changed

static func distance_to_line(at: Vector3, line: PackedVector3Array) -> float:
	var best := INF
	for i in line.size()-1:
		var near := Geometry3D.get_closest_point_to_segment(at,line[i],line[i+1])
		if absf(near.y-at.y)>1.5: continue
		best = minf(best,Vector2(near.x-at.x,near.z-at.z).length())
	return best

# How far right of the authored loop traffic should run on this street: the middle of the
# kerb-side lane, measured from where the loops were generated.
static func lane_shift(band: Dictionary) -> float:
	if bool(band.get("parking", false)):
		return 0.0   # the kerb lane is for the parked cars: traffic keeps its own inner lane
	var width := (float(band.half)+float(band.give))*2.0
	var target := width*(0.375 if width >= WIDE_WIDTH else 0.25)
	return maxf(target-ORIGINAL_LANE,0.0)

# Per point, the share of the lane shift a loop can take there: 1 on straights and left
# turns, less in tight right turns (shifting right tightens them), eased over EASE_POINTS.
static func right_turn_room(points: PackedVector3Array, closed: bool, bands: Array[Dictionary]) -> PackedFloat32Array:
	var count := points.size()
	var raw := PackedFloat32Array()
	raw.resize(count)
	var most := 0.0
	for band in bands: most = maxf(most,lane_shift(band))
	for i in count:
		raw[i] = 1.0
		if most <= 0.0 or (not closed and (i == 0 or i == count-1)): continue
		var previous: int = (count-2 if i == 0 else i-1) if closed else i-1
		var following: int = (1 if i == count-1 else i+1) if closed else i+1
		var into := points[i]-points[previous]
		var out := points[following]-points[i]
		into.y = 0.0
		out.y = 0.0
		if into.length() < 0.01 or out.length() < 0.01: continue
		var angle := into.angle_to(out)
		if angle < 0.02 or out.dot(into.normalized().cross(Vector3.UP)) <= 0.0: continue # straight or a left turn
		var radius := (into.length()+out.length())*0.5/angle
		raw[i] = clampf((radius-MIN_RADIUS)/most,0.0,1.0)
	var room := PackedFloat32Array()
	room.resize(count)
	for i in count:
		var least := 1.0
		for k in range(-EASE_POINTS,EASE_POINTS+1):
			var j := i+k
			if closed: j = posmod(j,count)
			elif j < 0 or j >= count: continue
			least = minf(least,lerpf(1.0,raw[j],1.0-absf(float(k))/float(EASE_POINTS+1)))
		room[i] = least
	return room
