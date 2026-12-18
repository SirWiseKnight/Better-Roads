extends RefCounted

const WorldObjects := preload("res://mods/better_roads/city/world_objects.gd")

# Concrete boundary/retaining panels are connected structures, not individual
# sidewalk props. Keep their authored joins, including the cap across a road end.
static func apply(world: Node, streets: Node, buildings: Array[Dictionary]) -> void:
	var fences := world.get_node_or_null("City/Fences")
	if fences == null: return
	var panels: Array[Dictionary] = []
	for node in fences.get_children():
		if not node is Node3D or not String(node.name).begins_with("ConcreteGrafitty_wall"): continue
		panels.append({"node":node,"box":WorldObjects.bounds(node)})
		node.set_meta(&"better_roads_boundary_rest",node.global_transform)
	var movement := Vector3.ZERO
	for row in buildings:
		if String(row.node.name) == "BlackMarket": movement = row.move
	# The market was pushed through the old rear boundary. Move the entire
	# connected rear wall, its returns included, with the market's block.
	var connected: Array[Dictionary] = []
	for panel in panels:
		if String(panel.node.name) == "ConcreteGrafitty_wall_45": connected.append(panel)
	var index := 0
	while index < connected.size():
		var box: AABB = connected[index].box
		index += 1
		for panel in panels:
			if panel in connected: continue
			if box.grow(0.12).intersects(panel.box): connected.append(panel)
	for panel in connected:
		WorldObjects.translate(panel.node,movement)
		panel.node.set_meta(&"better_roads_boundary_move",movement)
	streets.last_report.boundary_panels = panels.size()
	streets.last_report.market_boundary_panels = connected.size()
