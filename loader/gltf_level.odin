package loader

import "core:encoding/endian"
import "core:fmt"
import "core:math"
import "core:math/linalg"
import "core:slice"
import "core:strings"
import "../dataset"
import "../import/gltf"
import sim "../sim"

// (hole gltf-level :tags (physics level) :sev unchecked :needs (level-load)) a level as one standard glb (docs/scene.md): every triangle in the scene is ground, each primitive's material named for a surface's base name, the wetness the host asks taken on load; a node with extras.rbr.prop is a prop of that body, its mesh's corners the shape's convex hull, its node transform the placement; the node with extras.rbr.route is the road, its translation animation the spline (CUBICSPLINE as written, keyed by metres along the road; LINEAR keys get tangents through their neighbours) and its extras the timing lines. No brake walls or soft volumes yet; a .gltf with its own files is not read, only .glb
GLTF_MOST_DEPTH :: 64 // nodes nested
TRIANGLES :: 4 // a primitive's mode
TANGENT_SLACK :: 1e-3 // of the larger tangent: a key's in and out tangent as one
SHEAR_SLACK :: 1e-4 // a node's axes this far from square are sheared

load_gltf_level :: proc(glb_path, materials_path, prop_bodies_path: string, wetness: dataset.Wetness, allocator := context.allocator) -> (level: sim.Level, error: Load_Error) {
	table: dataset.Material_Table
	bodies: dataset.Prop_Body_Table
	if problem := load_form(materials_path, table, allocator); problem != "" do return level, {problem}
	if problem := load_form(prop_bodies_path, bodies, allocator); problem != "" do return level, {problem}
	data, read_problem := read_capped(glb_path, gltf.GLB_MOST_BYTES)
	if read_problem != "" do return level, {strings.clone(read_problem, allocator)}
	return read_gltf_level(data, table, bodies, wetness, glb_path, allocator)
}

// A glb's bytes as a level; name: the level's, for its problems.
read_gltf_level :: proc(data: []u8, table: dataset.Material_Table, bodies: dataset.Prop_Body_Table, wetness: dataset.Wetness, name: string, allocator := context.allocator) -> (level: sim.Level, error: Load_Error) {
	parts, parts_problem := gltf_level_parts(data, table, wetness, allocator)
	if parts_problem != "" do return level, problem("%s: %s", name, parts_problem, allocator = allocator)
	return assemble_level(parts, bodies, table, name, allocator)
}

// The surface a level names by its base name, at the wetness asked: <base>_<wetness>, or the base itself for one with
// no wetness (snow, trees, bushes). A name that carries a wetness is refused: the level's conditions are the host's.
surface_name :: proc(table: dataset.Material_Table, base: string, wetness: dataset.Wetness) -> (name: string, problem: string) {
	for each in dataset.Wetness do if strings.has_suffix(base, fmt.tprintf("_%v", each)) do return "", fmt.tprintf("surface %s names a wetness: name the base", base)
	conditioned := fmt.tprintf("%s_%v", base, wetness)
	if _, named := material_by_name(table, conditioned); named do return conditioned, ""
	if _, named := material_by_name(table, base); named do return base, ""
	return "", fmt.tprintf("surface %s is not in the materials, %v or without a wetness", base, wetness)
}

@(private = "file")
Gltf_Reading :: struct {
	document:       gltf.Read_Gltf,
	binary:         []u8,
	table:          dataset.Material_Table,
	wetness:        dataset.Wetness,
	ground:         ^Fixed_Props,
	map_of_surface: map[string]u16,
	reached:        []bool, // per node
	props:          [dynamic]Gltf_Prop,
	route:          Maybe(Route_Node),
}

// One prop node: its shape and where the node puts it.
@(private = "file")
Gltf_Prop :: struct {
	mesh:      int,
	body:      string,
	surface:   string,
	corners:   [][3]f32, // the sim's axes, unscaled
	placement: dataset.Prop_Body_Placement,
}

@(private = "file")
Route_Node :: struct {
	node:   int,
	parent: matrix[4, 4]f32, // the frame its animated translation is in
	lines:  gltf.Read_Route,
}

@(private = "file")
gltf_level_parts :: proc(data: []u8, table: dataset.Material_Table, wetness: dataset.Wetness, allocator := context.allocator) -> (parts: Level_Parts, problem: string) {
	text, binary, split_error := gltf.split_glb(data)
	if split_error != .None do return parts, fmt.tprint(split_error)
	document, json_error := gltf.read_gltf(text, context.temp_allocator)
	if json_error != .None do return parts, fmt.tprint(json_error)
	parts.ground = {make([dynamic]sim.Ground_Triangle, allocator), make([dynamic]sim.Material, allocator), make([dynamic]sim.Surface_Map, allocator)}
	reading := Gltf_Reading {
		document       = document,
		binary         = binary,
		table          = table,
		wetness        = wetness,
		ground         = &parts.ground,
		map_of_surface = make(map[string]u16, context.temp_allocator),
		reached        = make([]bool, len(document.nodes), context.temp_allocator),
		props          = make([dynamic]Gltf_Prop, context.temp_allocator),
	}
	scene := document.scene.? or_else 0
	if scene < 0 || scene >= len(document.scenes) do return parts, "no scene"
	for root in document.scenes[scene].nodes do if node_problem := read_node(&reading, root, 1, 0); node_problem != "" do return parts, node_problem
	route_node, has_route := reading.route.?
	if !has_route do return parts, "no node with extras.rbr.route"
	parts.route, problem = read_route(document, binary, route_node, allocator)
	if problem != "" do return
	parts.prop_collision = group_props(reading.props[:])
	return
}

@(private = "file")
read_node :: proc(reading: ^Gltf_Reading, index: int, parent: matrix[4, 4]f32, depth: int) -> string {
	if index < 0 || index >= len(reading.document.nodes) do return fmt.tprintf("node %d past the %d nodes", index, len(reading.document.nodes))
	if reading.reached[index] do return fmt.tprintf("node %d reached twice", index)
	if depth >= GLTF_MOST_DEPTH do return fmt.tprintf("nodes nested past %d", GLTF_MOST_DEPTH)
	reading.reached[index] = true
	node := reading.document.nodes[index]
	local, local_problem := node_matrix(node)
	if local_problem != "" do return fmt.tprintf("node %d: %s", index, local_problem)
	world := parent * local
	if lines, is_route := node.extras.rbr.route.?; is_route {
		if _, twice := reading.route.?; twice do return "two nodes with extras.rbr.route"
		reading.route = Route_Node{index, parent, lines}
	}
	if mesh, has_mesh := node.mesh.?; has_mesh {
		if mesh < 0 || mesh >= len(reading.document.meshes) do return fmt.tprintf("node %d: mesh %d past the meshes", index, mesh)
		mesh_problem: string
		if body, is_prop := node.extras.rbr.prop.?; is_prop {
			mesh_problem = read_prop(reading, mesh, body, index, world)
		} else {
			mesh_problem = read_ground_mesh(reading, mesh, world)
		}
		if mesh_problem != "" do return fmt.tprintf("node %d: %s", index, mesh_problem)
	}
	for child in node.children do if child_problem := read_node(reading, child, world, depth + 1); child_problem != "" do return child_problem
	return ""
}

// A node's own transform: its matrix, or its translation, rotation and scale.
@(private = "file")
node_matrix :: proc(node: gltf.Read_Node) -> (local: matrix[4, 4]f32, problem: string) {
	if given, has_matrix := node.transform.?; has_matrix {
		for value in given do if !finite(value) do return 1, "a matrix not finite"
		return transmute(matrix[4, 4]f32)given, ""
	}
	translation := node.translation.? or_else {}
	rotation := node.rotation.? or_else {0, 0, 0, 1}
	scale := node.scale.? or_else 1
	for value in translation do if !finite(value) do return 1, "a translation not finite"
	for value in scale do if !finite(value) do return 1, "a scale not finite"
	length := linalg.length(rotation)
	if !(length > 0.5 && length < 2) do return 1, "a rotation not a unit quaternion"
	rotation /= length
	turn := quaternion(x = rotation[0], y = rotation[1], z = rotation[2], w = rotation[3])
	return linalg.matrix4_from_trs(translation, turn, scale), ""
}

// Each primitive's triangles on its surface, in the sim's frame; a mirroring transform's wound back to face out.
@(private = "file")
read_ground_mesh :: proc(reading: ^Gltf_Reading, mesh: int, world: matrix[4, 4]f32) -> string {
	mirrored := linalg.determinant(matrix3_of(world)) < 0
	for primitive, primitive_index in reading.document.meshes[mesh].primitives {
		if mode := primitive.mode.? or_else TRIANGLES; mode != TRIANGLES do return fmt.tprintf("primitive %d: mode %d, not triangles", primitive_index, mode)
		surface, surface_problem := primitive_surface(reading, primitive)
		if surface_problem != "" do return fmt.tprintf("primitive %d: %s", primitive_index, surface_problem)
		surface_map, map_problem := ground_map(reading, surface)
		if map_problem != "" do return map_problem
		positions, position_problem := primitive_positions(reading^, primitive)
		if position_problem != "" do return fmt.tprintf("primitive %d: %s", primitive_index, position_problem)
		corners, index_problem := primitive_corners(reading^, primitive, len(positions))
		if index_problem != "" do return fmt.tprintf("primitive %d: %s", primitive_index, index_problem)
		for first := 0; first < len(corners); first += 3 {
			triangle := sim.Ground_Triangle{maps = {surface_map, surface_map}}
			for slot in 0 ..< 3 {
				at := mirrored ? 2 - slot : slot
				triangle.corners[at] = dataset.gltf_to_sim(place_point(world, positions[corners[first + slot]]))
			}
			append(&reading.ground.triangles, triangle)
		}
	}
	return ""
}

// The ground's surface map of one surface, every cell it, made once.
@(private = "file")
ground_map :: proc(reading: ^Gltf_Reading, surface: string) -> (u16, string) {
	if surface_map, mapped := reading.map_of_surface[surface]; mapped do return surface_map, ""
	material, _ := material_by_name(reading.table, surface)
	if len(reading.ground.materials) > int(max(u8)) do return 0, "more surfaces than a map cell names"
	append(&reading.ground.materials, material)
	whole: sim.Surface_Map
	slice.fill(whole[:], u8(len(reading.ground.materials) - 1))
	append(&reading.ground.surface_maps, whole)
	surface_map := u16(len(reading.ground.surface_maps) - 1)
	reading.map_of_surface[surface] = surface_map
	return surface_map, ""
}

@(private = "file")
primitive_surface :: proc(reading: ^Gltf_Reading, primitive: gltf.Read_Primitive) -> (string, string) {
	material, has_material := primitive.material.?
	if !has_material do return "", "no material, so no surface"
	if material < 0 || material >= len(reading.document.materials) do return "", fmt.tprintf("material %d past the materials", material)
	return surface_name(reading.table, reading.document.materials[material].name, reading.wetness)
}

@(private = "file")
primitive_positions :: proc(reading: Gltf_Reading, primitive: gltf.Read_Primitive) -> (positions: [][3]f32, problem: string) {
	accessor, has := primitive.attributes["POSITION"]
	if !has do return nil, "no POSITION"
	bytes, count, error := gltf.accessor_bytes(reading.document, reading.binary, accessor, gltf.FLOAT, "VEC3")
	if error != .None do return nil, fmt.tprintf("POSITION: %v", error)
	positions = make([][3]f32, count, context.temp_allocator)
	for &position, vertex in positions {
		for &axis, slot in position {
			axis = transmute(f32)endian.unchecked_get_u32le(bytes[12 * vertex + 4 * slot:])
			if !finite(axis) do return nil, fmt.tprintf("vertex %d not finite", vertex)
		}
	}
	return positions, ""
}

// The primitive's corners as vertex indexes, three a triangle: its indices, or its vertices in order.
@(private = "file")
primitive_corners :: proc(reading: Gltf_Reading, primitive: gltf.Read_Primitive, vertex_count: int) -> (corners: []int, problem: string) {
	accessor, indexed := primitive.indices.?
	if !indexed {
		if vertex_count % 3 != 0 do return nil, "a vertex count that is not whole triangles"
		corners = make([]int, vertex_count, context.temp_allocator)
		for &corner, index in corners do corner = index
		return corners, ""
	}
	if accessor < 0 || accessor >= len(reading.document.accessors) do return nil, "indices past the accessors"
	component := reading.document.accessors[accessor].componentType
	size: int
	switch component {
	case gltf.UNSIGNED_BYTE:
		size = 1
	case gltf.UNSIGNED_SHORT:
		size = 2
	case gltf.UNSIGNED_INT:
		size = 4
	case:
		return nil, fmt.tprintf("indices of component type %d", component)
	}
	bytes, count, error := gltf.accessor_bytes(reading.document, reading.binary, accessor, component, "SCALAR")
	if error != .None do return nil, fmt.tprintf("indices: %v", error)
	if count % 3 != 0 do return nil, "an index count that is not whole triangles"
	corners = make([]int, count, context.temp_allocator)
	for &corner, index in corners {
		switch size {
		case 1:
			corner = int(bytes[index])
		case 2:
			corner = int(endian.unchecked_get_u16le(bytes[2 * index:]))
		case 4:
			corner = int(endian.unchecked_get_u32le(bytes[4 * index:]))
		}
		if corner >= vertex_count do return nil, fmt.tprintf("index %d past the %d vertices", corner, vertex_count)
	}
	return corners, ""
}

// A prop node: its mesh's corners in the sim's axes, unscaled, each once, one surface for all its primitives; where its
// world transform puts it.
@(private = "file")
read_prop :: proc(reading: ^Gltf_Reading, mesh: int, body: string, node: int, world: matrix[4, 4]f32) -> string {
	corners := make([dynamic][3]f32, context.temp_allocator)
	surface: string
	for primitive, primitive_index in reading.document.meshes[mesh].primitives {
		named, surface_problem := primitive_surface(reading, primitive)
		if surface_problem != "" do return fmt.tprintf("primitive %d: %s", primitive_index, surface_problem)
		if surface != "" && named != surface do return "a prop of more than one surface"
		surface = named
		positions, position_problem := primitive_positions(reading^, primitive)
		if position_problem != "" do return fmt.tprintf("primitive %d: %s", primitive_index, position_problem)
		// a mesh without indices repeats its corners, a triangle each: the hull takes each once
		for position in positions {
			corner := dataset.gltf_to_sim(position)
			if slice.contains(corners[:], corner) do continue
			if len(corners) == sim.MOST_HULL_POINTS do return "more corners than a hull holds"
			append(&corners, corner)
		}
	}
	if surface == "" do return "a prop with no primitives"
	placement, placement_problem := sim_placement(world)
	if placement_problem != "" do return placement_problem
	placement.handle = u32(node)
	append(&reading.props, Gltf_Prop{mesh, body, surface, corners[:], placement})
	return ""
}

// A world transform as a placement in the sim's frame: its turn and per axis scale, a mirror kept as a negative x
// scale. Refused when sheared or flat.
@(private = "file")
sim_placement :: proc(world: matrix[4, 4]f32) -> (placement: dataset.Prop_Body_Placement, problem: string) {
	axes := [3][3]f32{column(world, 0), column(world, 1), column(world, 2)}
	scale := [3]f32{linalg.length(axes[0]), linalg.length(axes[1]), linalg.length(axes[2])}
	if !(scale.x > 0 && scale.y > 0 && scale.z > 0) do return placement, "a flat placement"
	for &axis, index in axes do axis /= scale[index]
	if linalg.dot(linalg.cross(axes[0], axes[1]), axes[2]) < 0 {
		scale.x, axes[0] = -scale.x, -axes[0]
	}
	for first in 0 ..< 3 do for second in first + 1 ..< 3 do if abs(linalg.dot(axes[first], axes[second])) > SHEAR_SLACK do return placement, "a sheared placement"
	// the sim's x, y, z run along glTF's x, -z, y: where the turn takes each
	in_sim := [3][3]f32{dataset.gltf_to_sim(axes[0]), -dataset.gltf_to_sim(axes[2]), dataset.gltf_to_sim(axes[1])}
	turn := matrix[3, 3]f32{
		in_sim[0].x, in_sim[1].x, in_sim[2].x,
		in_sim[0].y, in_sim[1].y, in_sim[2].y,
		in_sim[0].z, in_sim[1].z, in_sim[2].z,
	}
	placement.position = dataset.gltf_to_sim(column(world, 3))
	placement.rotation = linalg.normalize(linalg.quaternion_from_matrix3(turn))
	placement.scale = {scale.x, scale.z, scale.y}
	return placement, ""
}

// One shape per mesh and body, its placements every node that puts it.
@(private = "file")
group_props :: proc(props: []Gltf_Prop) -> dataset.Stage_Prop_Collision {
	Key :: struct {
		mesh: int,
		body: string,
	}
	shape_of := make(map[Key]int, context.temp_allocator)
	placements := make([dynamic][dynamic]dataset.Prop_Body_Placement, context.temp_allocator)
	shapes := make([dynamic]dataset.Prop_Shape, context.temp_allocator)
	for prop in props {
		key := Key{prop.mesh, prop.body}
		shape, known := shape_of[key]
		if !known {
			append(&shapes, dataset.Prop_Shape{name = fmt.tprintf("mesh %d", prop.mesh), body = prop.body, solid = dataset.Solid_Part{prop.surface, prop.corners}})
			append(&placements, make([dynamic]dataset.Prop_Body_Placement, context.temp_allocator))
			shape = len(shapes) - 1
			shape_of[key] = shape
		}
		append(&placements[shape], prop.placement)
	}
	for &shape, index in shapes do shape.placements = placements[index][:]
	return {shapes[:]}
}

// The road: the route node's translation animation, keys at metres along it, in the frame of the node's parent.
@(private = "file")
read_route :: proc(document: gltf.Read_Gltf, binary: []u8, route: Route_Node, allocator := context.allocator) -> (out: dataset.Stage_Route, problem: string) {
	sampler_of: Maybe([2]int) // animation, sampler
	for animation, animation_index in document.animations {
		for channel in animation.channels {
			node, targeted := channel.target.node.?
			if !targeted || node != route.node || channel.target.path != "translation" do continue
			if _, twice := sampler_of.?; twice do return out, "the route's translation animated twice"
			sampler_of = [2]int{animation_index, channel.sampler}
		}
	}
	found, animated := sampler_of.?
	if !animated do return out, "the route node has no translation animation"
	samplers := document.animations[found[0]].samplers
	if found[1] < 0 || found[1] >= len(samplers) do return out, "the route's sampler past the samplers"
	sampler := samplers[found[1]]
	times, time_problem := read_floats(document, binary, sampler.input, "SCALAR", 1)
	if time_problem != "" do return out, fmt.tprintf("route times: %s", time_problem)
	key_count := len(times)
	if key_count < 2 do return out, "a route of fewer than 2 keys"
	for key in 1 ..< key_count do if !(times[key] > times[key - 1]) do return out, fmt.tprintf("route key %d not past the one before", key)
	values, value_problem := read_floats(document, binary, sampler.output, "VEC3", 3)
	if value_problem != "" do return out, fmt.tprintf("route values: %s", value_problem)
	interpolation := sampler.interpolation.? or_else "LINEAR"
	spline := make([]sim.Route_Point, key_count, allocator)
	turn := matrix3_of(route.parent)
	at :: proc(values: []f32, element: int) -> [3]f32 {return {values[3 * element], values[3 * element + 1], values[3 * element + 2]}}
	switch interpolation {
	case "CUBICSPLINE":
		if len(values) != 9 * key_count do return out, "a CUBICSPLINE route without an in tangent, value and out tangent a key"
		for &point, key in spline {
			point.position = dataset.gltf_to_sim(place_point(route.parent, at(values, 3 * key + 1)))
			point.distance = times[key]
		}
		// a key's tangent per progress unit: glTF's are per unit of time, scaled by the segment's length
		for &point, key in spline {
			incoming := key > 0 ? (times[key] - times[key - 1]) * dataset.gltf_to_sim(turn * at(values, 3 * key)) : {}
			outgoing := key + 1 < key_count ? (times[key + 1] - times[key]) * dataset.gltf_to_sim(turn * at(values, 3 * key + 2)) : {}
			point.direction = key + 1 < key_count ? outgoing : incoming
			if key == 0 || key + 1 == key_count do continue
			slack := TANGENT_SLACK * max(1, linalg.length(incoming), linalg.length(outgoing))
			if linalg.length(incoming - outgoing) > slack do return out, fmt.tprintf("route key %d: its in and out tangents differ, a corner the road's spline cannot take", key)
		}
	case "LINEAR":
		if len(values) != 3 * key_count do return out, "a LINEAR route of other than one value a key"
		for &point, key in spline {
			point.position = dataset.gltf_to_sim(place_point(route.parent, at(values, key)))
			point.distance = times[key]
		}
		// through the neighbours, as a Catmull-Rom spline; the ends along their one segment
		for &point, key in spline {
			before, after := max(key - 1, 0), min(key + 1, key_count - 1)
			point.direction = (spline[after].position - spline[before].position) / f32(after - before)
		}
	case:
		return out, fmt.tprintf("a route of %s keys", interpolation)
	}
	out.spline = spline
	out.start, out.finish = route.lines.start, route.lines.finish
	for line in ([2]Maybe(f32){out.start, out.finish}) do if distance, given := line.?; given && !finite(distance) do return out, "a timing line not finite"
	for split in route.lines.splits do if !finite(split) do return out, "a split not finite"
	out.splits = slice.clone(route.lines.splits, allocator)
	return out, ""
}

// An accessor of FLOAT elements of the type, components each, as one run of floats; each finite.
@(private = "file")
read_floats :: proc(document: gltf.Read_Gltf, binary: []u8, accessor: int, type: string, components: int) -> (values: []f32, problem: string) {
	bytes, count, error := gltf.accessor_bytes(document, binary, accessor, gltf.FLOAT, type)
	if error != .None do return nil, fmt.tprint(error)
	values = make([]f32, count * components, context.temp_allocator)
	for &value, index in values {
		value = transmute(f32)endian.unchecked_get_u32le(bytes[4 * index:])
		if !finite(value) do return nil, fmt.tprintf("value %d not finite", index)
	}
	return values, ""
}

@(private = "file")
finite :: proc(value: f32) -> bool {
	return !math.is_nan(value) && !math.is_inf(value)
}

@(private = "file")
place_point :: proc(transform: matrix[4, 4]f32, point: [3]f32) -> [3]f32 {
	return (transform * [4]f32{point.x, point.y, point.z, 1}).xyz
}

@(private = "file")
matrix3_of :: proc(transform: matrix[4, 4]f32) -> matrix[3, 3]f32 {
	return (matrix[3, 3]f32)(transform)
}

@(private = "file")
column :: proc(transform: matrix[4, 4]f32, index: int) -> [3]f32 {
	return {transform[0, index], transform[1, index], transform[2, index]}
}
