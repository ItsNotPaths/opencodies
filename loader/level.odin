package loader

import "core:encoding/endian"
import "core:fmt"
import "core:os"
import "core:strings"
import "../dataset"
import "../import/gltf"
import sim "../sim"

// (hole level-load :tags (physics level) :sev unchecked :needs (level-export ground)) one stage as the sim drives it: stages/<stage>/collision.glb, surfaces.forms (the wetness and wear asked), route.forms, prop_collision.forms with prop_bodies.forms, and each surface's material from materials.forms; fixed props join the ground; props that move get their hulls, bodies and a grid of their rest places. Soft volumes (snow walls, bushes, the spectator areas) are placed in the stage's frame and filed by what they cover seen from above.
load_level :: proc(stage_folder, materials_path, prop_bodies_path: string, wetness: dataset.Wetness, wear: dataset.Wear, allocator := context.allocator) -> (level: sim.Level, error: Load_Error) {
	table: dataset.Material_Table
	bodies: dataset.Prop_Body_Table
	surfaces: dataset.Stage_Surfaces
	route: dataset.Stage_Route
	prop_collision: dataset.Stage_Prop_Collision
	files := []struct {
		path:   string,
		target: any,
	} {
		{materials_path, table},
		{prop_bodies_path, bodies},
		{path_join(stage_folder, "surfaces.forms"), surfaces},
		{path_join(stage_folder, "route.forms"), route},
		{path_join(stage_folder, "prop_collision.forms"), prop_collision},
	}
	for file in files {
		if problem := load_form(file.path, file.target, allocator); problem != "" do return level, {problem}
	}

	set: Maybe(dataset.Stage_Surface_Set)
	for candidate in surfaces.sets do if candidate.wetness == wetness && candidate.wear == wear do set = candidate
	picked, has_set := set.?
	if !has_set do return level, problem("%s: no %v %v surface set", stage_folder, wetness, wear, allocator = allocator)
	props := Fixed_Props {
		make([dynamic]sim.Ground_Triangle, allocator),
		make([dynamic]sim.Material, len(surfaces.names), allocator),
		make([dynamic]sim.Surface_Map, len(picked.maps), allocator),
	}
	for name, index in surfaces.names {
		material, named := material_by_name(table, name)
		if !named do return level, problem("%s: surface %s is not in %s", stage_folder, name, materials_path, allocator = allocator)
		props.materials[index] = material
	}
	for surface_map, index in picked.maps {
		square := surface_map.width == sim.SURFACE_MAP_SIDE && surface_map.height == sim.SURFACE_MAP_SIDE
		if !square || len(surface_map.surfaces) != len(sim.Surface_Map{}) do return level, problem("%s: surface map %d is not 16 by 16", stage_folder, index, allocator = allocator)
		for cell, at in surface_map.surfaces {
			if int(cell) >= len(surfaces.names) do return level, problem("%s: surface map %d names surface %d of %d", stage_folder, index, cell, len(surfaces.names), allocator = allocator)
			props.surface_maps[index][at] = cell
		}
	}

	glb_path := path_join(stage_folder, "collision.glb")
	data, read_problem := read_capped(glb_path, gltf.GLB_MOST_BYTES)
	if read_problem != "" do return level, {strings.clone(read_problem, allocator)}
	ground, ground_problem := read_ground(data, len(picked.maps), allocator)
	if ground_problem != "" do return level, problem("%s: %s", glb_path, ground_problem, allocator = allocator)
	append(&props.triangles, ..ground)
	return assemble_level({props, prop_collision, route}, bodies, table, stage_folder, allocator)
}

// What a level is read from, whichever files gave it: the ground with its surfaces, the props and the road.
Level_Parts :: struct {
	ground:         Fixed_Props, // the fixed props join it
	prop_collision: dataset.Stage_Prop_Collision,
	route:          dataset.Stage_Route,
}

// The parts as the sim drives them: fixed props join the ground; props that move get their hulls, bodies and a grid
// of their rest places; soft volumes are filed by what they cover seen from above. name: the level's, for its problems.
assemble_level :: proc(parts: Level_Parts, bodies: dataset.Prop_Body_Table, table: dataset.Material_Table, name: string, allocator := context.allocator) -> (level: sim.Level, error: Load_Error) {
	props, prop_collision, route := parts.ground, parts.prop_collision, parts.route
	if prop_problem := add_fixed_props(&props, prop_collision, bodies, table); prop_problem != "" do return level, problem("%s: %s", name, prop_problem, allocator = allocator)
	moving := Moving_Props{make([dynamic]sim.Prop_Shape, allocator), make([dynamic]sim.Prop_Body, allocator), make([dynamic]sim.Level_Prop, allocator)}
	if prop_problem := add_moving_props(&moving, &props.materials, prop_collision, bodies, table, allocator); prop_problem != "" do return level, problem("%s: %s", name, prop_problem, allocator = allocator)
	level.ground = props.triangles[:]
	level.materials = props.materials[:]
	level.surface_maps = props.surface_maps[:]
	level.ground_grid = sim.build_ground_grid(level.ground, allocator)
	level.prop_shapes = moving.shapes[:]
	level.prop_bodies = moving.bodies[:]
	level.props = moving.props[:]
	boxes := make([][2][2]f32, len(level.props), context.temp_allocator)
	for prop, index in level.props do boxes[index] = sim.prop_box(prop)
	level.prop_grid = sim.build_box_grid(boxes, allocator)
	soft := make([dynamic]sim.Soft_Volume, allocator)
	if soft_problem := add_soft_volumes(&soft, prop_collision, bodies); soft_problem != "" do return level, problem("%s: %s", name, soft_problem, allocator = allocator)
	level.soft_volumes = soft[:]
	soft_boxes := make([][2][2]f32, len(level.soft_volumes), context.temp_allocator)
	for volume, index in level.soft_volumes do soft_boxes[index] = sim.soft_volume_box(volume)
	level.soft_grid = sim.build_box_grid(soft_boxes, allocator)

	if len(route.spline) < 2 do return level, problem("%s: a route of %d points", name, len(route.spline), allocator = allocator)
	level.route_spline = route.spline
	level.brake_walls = route.brake_walls
	// a stage without a start or finish line kept the clock's 0 m for it
	level.lines.start = route.start.? or_else 0
	level.lines.finish = route.finish.? or_else 0
	// the original dropped the splits past its table
	level.lines.split_count = min(len(route.splits), sim.MAX_SPLITS)
	copy(level.lines.splits[:], route.splits[:level.lines.split_count])
	return level, {}
}

// The ground's one primitive, three corners a triangle, back in the stage's frame. Its _SURFACE and _SURFACE_UV
// are as docs/scene.md gives them.
read_ground :: proc(data: []u8, map_count: int, allocator := context.allocator) -> (triangles: []sim.Ground_Triangle, problem: string) {
	text, binary, split_error := gltf.split_glb(data)
	if split_error != .None do return nil, fmt.tprint(split_error)
	document, json_error := gltf.read_gltf(text, context.temp_allocator)
	if json_error != .None do return nil, fmt.tprint(json_error)
	if len(document.meshes) != 1 || len(document.meshes[0].primitives) != 1 do return nil, "not one mesh of one primitive"
	attributes := document.meshes[0].primitives[0].attributes
	columns := [3]struct {
		name:      string,
		component: int,
		type:      string,
	}{{"POSITION", gltf.FLOAT, "VEC3"}, {"_SURFACE", gltf.UNSIGNED_BYTE, "VEC4"}, {"_SURFACE_UV", gltf.UNSIGNED_BYTE, "VEC4"}}
	bytes: [3][]u8
	count := -1
	for column, index in columns {
		accessor, has := attributes[column.name]
		if !has do return nil, fmt.tprintf("no %s", column.name)
		column_count: int
		error: gltf.Read_Error
		bytes[index], column_count, error = gltf.accessor_bytes(document, binary, accessor, column.component, column.type)
		if error != .None do return nil, fmt.tprintf("%s: %v", column.name, error)
		if count >= 0 && column_count != count do return nil, "attributes of different counts"
		count = column_count
	}
	if count % 3 != 0 do return nil, "a corner count that is not whole triangles"
	positions, surfaces, uvs := bytes[0], bytes[1], bytes[2]
	triangles = make([]sim.Ground_Triangle, count / 3, allocator)
	for vertex in 0 ..< count {
		triangle, corner := &triangles[vertex / 3], vertex % 3
		position: [3]f32
		for &axis, slot in position do axis = transmute(f32)endian.unchecked_get_u32le(positions[12 * vertex + 4 * slot:])
		triangle.corners[corner] = dataset.gltf_to_sim(position)
		surface, uv := surfaces[4 * vertex:][:4], uvs[4 * vertex:][:4]
		if int(surface[0]) >= map_count || int(surface[1]) >= map_count do return nil, fmt.tprintf("corner %d names a surface map past the %d", vertex, map_count)
		triangle.maps = {u16(surface[0]), u16(surface[1])}
		triangle.blends[corner] = f32(surface[2] & 31) / 31
		triangle.uvs[corner] = {{f32(uv[0]) / 15, f32(uv[1]) / 15}, {f32(uv[2]) / 15, f32(uv[3]) / 15}}
	}
	return triangles, ""
}

// A regular file of at most `most` bytes.
read_capped :: proc(path: string, most: int) -> ([]u8, string) {
	information, stat_error := os.stat(path, context.temp_allocator)
	if stat_error != nil || information.type != .Regular do return nil, fmt.tprintf("%s: no such file", path)
	if information.size > i64(most) do return nil, fmt.tprintf("%s: larger than %d bytes", path, most)
	data, read_error := os.read_entire_file_from_path(path, context.temp_allocator)
	if read_error != nil || len(data) > most do return nil, fmt.tprintf("%s: unreadable", path)
	return data, ""
}

problem :: proc(format: string, arguments: ..any, allocator := context.allocator) -> Load_Error {
	return {fmt.aprintf(format, ..arguments, allocator = allocator)}
}

@(private = "file")
path_join :: proc(folder, name: string) -> string {
	return strings.concatenate({folder, "/", name}, context.temp_allocator)
}
