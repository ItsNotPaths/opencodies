package main

import "base:runtime"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:strings"
import sim "../sim"
import "gltf"

// stages/<stage>/surfaces.forms: the surface maps of each wetness and wear, as indexes into the stage's names.
// The last map of each set is all Undefined.
Stage_Surfaces :: struct {
	names: []string, // the game's surface names
	sets:  []Stage_Surface_Set,
}
Stage_Surface_Set :: struct {
	name:    string,
	wetness: Wetness,
	wear:    Wear,
	maps:    []Surface_Map,
}
Surface_Map :: struct {
	width, height: int,
	surfaces:      []u8, // into names, row by row
}
UNDEFINED_SURFACE :: 0 // the surface id the game fell back to

Wetness :: enum {
	Dry,
	Damp,
	Wet,
}
Wear :: enum {
	New,
	Normal,
	Worn,
}

// stages/<stage>/route.forms, in the stage's frame (metres, Z up) as the sim takes it.
Stage_Route :: struct {
	spline:      []sim.Route_Point,
	start:       Maybe(f32), // m along the spline
	finish:      Maybe(f32),
	splits:      []f32,
	brake_walls: []sim.Brake_Wall_Quad,
}

// (hole level-export :tags level :sev unchecked :needs (glb-writer)) each Maps/<stage>.col, .mat, .trk and .dls to stages/<stage>/: collision.glb (the ground, every triangle with its surface maps, uvs and weights), surfaces.forms (the maps of each wetness and wear, by surface name), route.forms (spline, timing lines, brake wall quads). The .trk's prop meshes and the root chunk's two record arrays are not exported yet.
export_levels :: proc(game_directory, output_directory: string) -> Export_Error {
	exe, exe_error := read_file_capped(path_join(game_directory, "RichardBurnsRally_SSE.exe"), EXE_MOST_BYTES, context.temp_allocator)
	if exe_error != .None do return .Bad_Input
	run, load_error := load_exe(exe, context.temp_allocator)
	if load_error != .None do return .Bad_Input
	defer close_exe(run)
	reader := Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	names := extract_surface_names(run, &reader)
	// a surface physics.lsp does not define read as Undefined in the game
	defined := make(map[string]bool, context.temp_allocator)
	for material in physics_materials(game_directory, &reader) do defined[material.name] = true
	for &entry in names do if name, named := entry.?; named && !defined[name] do entry = names[UNDEFINED_SURFACE]
	for problem in reader.problems do fmt.eprintln(problem)
	if len(reader.problems) > 0 do return .Bad_Input

	maps := path_join(game_directory, "Maps")
	entries, error := os.read_all_directory_by_path(maps, context.temp_allocator)
	if error != nil do return .Bad_Input
	slice.sort_by(entries, proc(left, right: os.File_Info) -> bool {return left.name < right.name})
	for entry in entries {
		if entry.type != .Regular || !strings.has_suffix(strings.to_lower(entry.name, context.temp_allocator), ".col") do continue
		runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
		stem := entry.name[:len(entry.name) - len(".col")]
		folder := path_join(output_directory, "stages", strings.to_lower(stem, context.temp_allocator))
		export_level(path_join(maps, stem), folder, &names) or_return
	}
	return .None
}

@(private = "file")
export_level :: proc(stem, folder: string, names: ^Surface_Names) -> Export_Error {
	files: [4][]u8
	for extension, index in ([]string{"col", "mat", "trk", "dls"}) {
		error: Read_Error
		files[index], error = read_file_capped(fmt.tprintf("%s.%s", stem, extension), STAGE_MOST_BYTES, context.temp_allocator)
		if error != .None do return stage_problem(stem, extension, error)
	}
	ground, ground_error := read_ground(files[0], context.temp_allocator)
	if ground_error != .None do return stage_problem(stem, "col ground", ground_error)
	if len(ground) == 0 do return stage_problem(stem, "col ground", .Missing)
	walls, walls_error := read_brake_walls(files[0], context.temp_allocator)
	if walls_error != .None do return stage_problem(stem, "col brake walls", walls_error)
	sets, sets_error := read_surface_sets(files[1], context.temp_allocator)
	if sets_error != .None do return stage_problem(stem, "mat", sets_error)
	spline, spline_error := read_route(files[2], context.temp_allocator)
	if spline_error != .None do return stage_problem(stem, "trk", spline_error)
	lines, lines_error := read_timing_lines(files[3], context.temp_allocator)
	if lines_error != .None do return stage_problem(stem, "dls", lines_error)
	surfaces := stage_surfaces(stem, sets, names) or_return
	// a map index past the maps read as Undefined in the game; it now names the Undefined map stage_surfaces adds
	undefined_map := u8(len(sets[0].maps))
	for &triangle in ground do for &index in triangle.maps do index = min(index, undefined_map)

	if !make_folder(folder) do return .Write_Failed
	write_glb(path_join(folder, "collision.glb"), ground_gltf(ground)) or_return
	builder := strings.builder_make(context.temp_allocator)
	write_forms(&builder, surfaces)
	if !write_file_whole(path_join(folder, "surfaces.forms"), builder.buf[:]) do return .Write_Failed
	strings.builder_reset(&builder)
	write_forms(&builder, Stage_Route{spline, lines.start, lines.finish, lines.splits, walls})
	if !write_file_whole(path_join(folder, "route.forms"), builder.buf[:]) do return .Write_Failed
	return .None
}

@(private = "file")
stage_problem :: proc(stem, file: string, error: Read_Error) -> Export_Error {
	fmt.eprintfln("%s: %s: %v", stem, file, error)
	return .Bad_Input
}

// Surface ids to indexes into the names the stage uses, each name once, lowest id first; the maps as the game read them. A set's
// name ends in its wetness and wear, which the game matched to pick the set.
stage_surfaces :: proc(stem: string, sets: []Surface_Set, names: ^Surface_Names) -> (surfaces: Stage_Surfaces, error: Export_Error) {
	if len(sets) == 0 || len(sets[0].maps) >= 256 {
		fmt.eprintfln("%s: %d surface sets, %d maps in the first", stem, len(sets), len(sets) > 0 ? len(sets[0].maps) : 0)
		return {}, .Bad_Input
	}
	used: [256]bool
	used[UNDEFINED_SURFACE] = true
	for set in sets do for surface_map in set.maps do for id in surface_map do used[id] = true
	indexes: [256]u8
	stage_names := make([dynamic]string, context.temp_allocator)
	for is_used, id in used {
		if !is_used do continue
		name, named := names[id].?
		if !named {
			fmt.eprintfln("%s: surface id %d has no name in the exe", stem, id)
			return {}, .Bad_Input
		}
		index, listed := slice.linear_search(stage_names[:], name)
		if !listed {
			index = len(stage_names)
			append(&stage_names, name)
		}
		indexes[id] = u8(index)
	}
	surfaces.names = stage_names[:]
	surfaces.sets = make([]Stage_Surface_Set, len(sets), context.temp_allocator)
	for set, index in sets {
		words := strings.fields(set.name, context.temp_allocator)
		wetness, has_wetness := enum_by_name(Wetness, len(words) >= 2 ? words[len(words) - 2] : "")
		wear, has_wear := enum_by_name(Wear, len(words) >= 1 ? words[len(words) - 1] : "")
		if !has_wetness || !has_wear {
			fmt.eprintfln("%s: surface set %q names no wetness and wear", stem, set.name)
			return {}, .Bad_Input
		}
		if len(set.maps) != len(sets[0].maps) {
			fmt.eprintfln("%s: surface set %q has %d maps, the first %d", stem, set.name, len(set.maps), len(sets[0].maps))
			return {}, .Bad_Input
		}
		maps := make([]Surface_Map, len(set.maps) + 1, context.temp_allocator)
		for &surface_map, slot in maps {
			surface_map = {SURFACE_MAP_SIDE, SURFACE_MAP_SIDE, make([]u8, SURFACE_MAP_BYTES, context.temp_allocator)}
			if slot == len(set.maps) {
				slice.fill(surface_map.surfaces, indexes[UNDEFINED_SURFACE])
				continue
			}
			// the game read cell (u, u), never v: every row is the diagonal, so a (u, v) read finds what it found
			for row in 0 ..< SURFACE_MAP_SIDE {
				for column in 0 ..< SURFACE_MAP_SIDE {
					surface_map.surfaces[row * SURFACE_MAP_SIDE + column] = indexes[set.maps[slot][column * SURFACE_MAP_SIDE + column]]
				}
			}
		}
		surfaces.sets[index] = {set.name, wetness, wear, maps}
	}
	return surfaces, .None
}

@(private = "file")
enum_by_name :: proc($Kind: typeid, word: string) -> (Kind, bool) {
	for value in Kind do if strings.equal_fold(fmt.tprint(value), word) do return value, true
	return {}, false
}

// One primitive, three corners of its own per triangle so each triangle keeps its surface data:
// _SURFACE (map A, map B, the blend toward B, the ray weight; bit 7 of the last two is the triangle's flag beside it) and
// _SURFACE_UV (u, v on map A, then on map B).
ground_gltf :: proc(triangles: []Stage_Triangle) -> ^gltf.Gltf {
	context.allocator = context.temp_allocator
	count := 3 * len(triangles)
	positions, surfaces, uvs := make([][3]f32, count), make([][4]u8, count), make([][4]u8, count)
	for triangle, index in triangles {
		// the game's triangles turn clockwise seen from above; glTF's front face turns the other way
		for corner, slot in ([3]int{0, 2, 1}) {
			vertex := 3 * index + slot
			positions[vertex] = to_gltf(triangle.corners[corner])
			weights := triangle.weights[corner]
			surfaces[vertex] = {triangle.maps[0], triangle.maps[1], weights[0] | u8(triangle.flags[0]) << 7, weights[1] | u8(triangle.flags[1]) << 7}
			uvs[vertex] = triangle.uvs[corner]
		}
	}
	scene := new(gltf.Gltf)
	primitive := gltf.Primitive{attributes = make(map[string]int)}
	primitive.attributes["POSITION"] = gltf.add_positions(scene, positions)
	primitive.attributes["_SURFACE"] = gltf.add_accessor(scene, surfaces, "VEC4", gltf.ARRAY_BUFFER)
	primitive.attributes["_SURFACE_UV"] = gltf.add_accessor(scene, uvs, "VEC4", gltf.ARRAY_BUFFER)
	mesh := gltf.Mesh{name = "ground"}
	append(&mesh.primitives, primitive)
	append(&scene.meshes, mesh)
	append(&scene.nodes, gltf.Node{name = "ground", mesh = 0})
	append(&scene.scenes, gltf.Scene{})
	append(&scene.scenes[0].nodes, 0)
	return scene
}

// The stage's frame (Z up, Y forward) to glTF's (Y up, Z forward), turned, not mirrored.
to_gltf :: proc(position: [3]f32) -> [3]f32 {
	return {-position.x, position.z, position.y}
}
