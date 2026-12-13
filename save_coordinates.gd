extends RefCounted

const META := "_better_roads_coordinates"
const REVISION := 3

# Disk snapshots stay in the original map's coordinates. Live network poses
# remain in the expanded world. Transform only documented world-coordinate
# fields; inventory contents, rotations and local furniture state are not poses.
static func active():
	if not Engine.has_meta(&"better_roads"): return null
	var roads = Engine.get_meta(&"better_roads")
	if not is_instance_valid(roads._world) or roads._world != WorldRuntime.current: return null
	return roads.expansion

static func point_array(value: Variant, expansion, forward: bool, offset: int = 0) -> Variant:
	if not value is Array or value.size() < offset+3: return value
	var out: Array = value.duplicate()
	var at := Vector3(float(out[offset]),float(out[offset+1]),float(out[offset+2]))
	if not at.is_finite(): return value
	at = expansion.land_point(at) if forward else expansion.unmap_land_point(at)
	out[offset] = at.x
	out[offset+1] = at.y
	out[offset+2] = at.z
	return out

static func player(data: Dictionary, forward: bool) -> Dictionary:
	var expansion = active()
	if expansion == null or not data.has("position"): return data
	var out := data.duplicate(true)
	_convert(out,[{"owner":out,"key":"position","id":"position","offset":0}],expansion,forward)
	return out

static func world(data: Dictionary, forward: bool) -> Dictionary:
	var expansion = active()
	if expansion == null or data.is_empty(): return data
	var out := data.duplicate(true)
	var fields: Array = []
	var index := 0
	for row in out.get("pickups",[]):
		if row is Dictionary and row.has("pos"): fields.append({"owner":row,"key":"pos","id":"pickup/%d"%index,"offset":0})
		index+=1
	index=0
	for row in out.get("props",[]):
		if row is Dictionary and row.has("xform"): fields.append({"owner":row,"key":"xform","id":"prop/%d"%index,"offset":0})
		index+=1
	var moved = out.get("moved_scene_props",{})
	if moved is Dictionary:
		# This native format stores basis first, unlike placed props' xform.
		for path in moved: fields.append({"owner":moved,"key":path,"id":"moved/"+str(path),"offset":9})
	index=0
	for row in out.get("vehicles",[]):
		if not row is Dictionary: continue
		var state = row.get("state",{})
		if state is Dictionary and state.has("pos"): fields.append({"owner":state,"key":"pos","id":"vehicle/%d"%index,"offset":0})
		index+=1
	var circuits = out.get("circuits",{})
	if circuits is Dictionary:
		index=0
		for pin in circuits.get("pins",[]):
			if pin is Array and pin.size() >= 2: fields.append({"owner":pin,"key":1,"id":"pin/%d"%index,"offset":0})
			index+=1
	_convert(out,fields,expansion,forward)
	return out

static func _convert(out: Dictionary, fields: Array, expansion, forward: bool) -> void:
	# Canonical coordinates let the base game read the save. An accompanying
	# exact pose avoids roundoff/ambiguity when reloading newly inserted space.
	# Reuse it only when the canonical value has not changed since capture.
	var metadata: Dictionary = out.get(META,{}) if out.get(META,{}) is Dictionary else {}
	var exact: Dictionary = metadata.get("poses",{}) if int(metadata.get("revision",0))==REVISION else {}
	var saved := {}
	for field in fields:
		var value: Variant = field.owner[field.key]
		if not value is Array or value.size()<int(field.offset)+3: continue
		var before: Array = value.slice(field.offset,int(field.offset)+3)
		var converted: Array = point_array(value,expansion,forward,field.offset)
		if forward and exact.has(field.id):
			var pose: Dictionary = exact[field.id]
			if _same_position(before,pose.get("canonical",[])):
				var expanded: Array = pose.get("expanded",[])
				if expanded.size()==3:
					for i in 3: converted[int(field.offset)+i]=expanded[i]
		if not forward:
			saved[field.id]={"canonical":converted.slice(field.offset,int(field.offset)+3),"expanded":before}
		field.owner[field.key]=converted
	if forward: out.erase(META)
	else: out[META]={"revision":REVISION,"poses":saved}

static func _same_position(a: Array, b: Array) -> bool:
	if a.size()!=3 or b.size()!=3: return false
	for i in 3:
		if absf(float(a[i])-float(b[i]))>0.00001: return false
	return true

static func activity(data: Dictionary, kind: String, forward: bool) -> Dictionary:
	var expansion = active()
	if expansion==null or data.is_empty(): return data
	var out := data.duplicate(true)
	var fields: Array = []
	if kind=="weed_deals":
		var deal: Dictionary = out.get("deal",{})
		if deal.has("world"): fields.append({"owner":deal,"key":"world","id":"deal","offset":0})
	elif kind=="jobs":
		var jobs: Dictionary = out.get("jobs",{})
		for key in jobs: _job_fields(jobs[key],str(key),fields)
		if out.has("active"): _job_fields(out.active,"legacy",fields)
	_convert(out,fields,expansion,forward)
	return out

static func _job_fields(job: Dictionary, key: String, fields: Array) -> void:
	if job.has("van"): fields.append({"owner":job,"key":"van","id":key+"/van","offset":0})
	var index := 0
	for step in job.get("steps",[]):
		var prefix := key+"/step/%d"%index
		if step.has("at"): fields.append({"owner":step,"key":"at","id":prefix,"offset":0})
		var doors: Array = step.get("spec",{}).get("doors",[])
		for i in doors.size(): fields.append({"owner":doors,"key":i,"id":prefix+"/door/%d"%i,"offset":0})
		index+=1

static func restore_activities() -> void:
	if not Net.is_server() or not SaveGame.enabled: return
	var house: Dictionary = SaveGame._snapshot.get("household",{})
	# Household systems load before the scene exists. Restore their saved
	# positions once, after expansion and before the session spawns its NPCs.
	if house.has("jobs"): Jobs.from_save_dict(activity(house.jobs,"jobs",true))
	if house.has("weed_deals"): WeedDeals.from_save_dict(activity(house.weed_deals,"weed_deals",true))
