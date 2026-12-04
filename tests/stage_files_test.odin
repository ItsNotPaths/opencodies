package tests

import "core:encoding/endian"
import "core:slice"
import "core:testing"
import "../dataset"
import importer "../import"
import sim "../sim"

@(test)
ground_triangle_keeps_its_surface_data :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := ground_file(TRIANGLE_SAMPLE, {})
	triangles, error := importer.read_ground(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(triangles), 1)
	if len(triangles) != 1 do return
	triangle := triangles[0]
	testing.expect_value(test, triangle.corners[0], [3]f32{4, 5, 6}) // vertex 1
	testing.expect_value(test, triangle.corners[2], [3]f32{1, 2, 3})
	testing.expect_value(test, triangle.maps, [2]u8{7, 63})
	testing.expect_value(test, triangle.weights[0], [2]u8{1, 31})
	testing.expect_value(test, triangle.weights[2], [2]u8{3, 31})
	testing.expect_value(test, triangle.flags, [2]bool{true, false})
	testing.expect_value(test, triangle.uvs[0], [4]u8{0x1, 0xa, 0x4, 0xd})
	testing.expect_value(test, triangle.uvs[2], [4]u8{0x3, 0xc, 0x6, 0xf})
}

@(test)
ground_refuses_broken_files :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	good := ground_file(TRIANGLE_SAMPLE, {})
	cases := [?]struct {
		name:  string,
		patch: proc(data: []u8),
	} {
		{"magic", proc(data: []u8) {data[0] = 'X'}},
		{"vertex index past the chunk's", proc(data: []u8) {endian.unchecked_put_u16le(data[TRIANGLE_AT:], 3)}},
		{"chunk past the end", proc(data: []u8) {endian.unchecked_put_u32le(data[TABLE_AT:], 0xffff_fff0)}},
		{"triangles past the end", proc(data: []u8) {endian.unchecked_put_u32le(data[LEAF_AT + 0x18:], 0x1f_ffff)}},
		// the leaf turned into an inner node whose first child is itself: the walk must stop, not loop
		{"a loop", proc(data: []u8) {
				endian.unchecked_put_u32le(data[LEAF_AT + 0x18:], 0)
				endian.unchecked_put_u32le(data[LEAF_AT + 0x1c:], 0x20)
			}},
	}
	for item in cases {
		broken := slice.clone(good[:], context.temp_allocator)
		item.patch(broken)
		_, error := importer.read_ground(broken, context.temp_allocator)
		testing.expectf(test, error == .Bad_Layout, "%s: %v", item.name, error)
	}
	_, short_error := importer.read_ground(good[:20], context.temp_allocator)
	testing.expect_value(test, short_error, importer.Read_Error.Bad_Layout)
}

@(test)
brake_walls_are_quads_of_the_strip_by_first_point :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// the flags sort the raw entries the other way: penetration on the quad from point 1, water on the one from 0
	data := ground_file(TRIANGLE_SAMPLE, {1 | 0x4000, 0 | 0x8000})
	quads, error := importer.read_brake_walls(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(quads), 2)
	if len(quads) != 2 do return
	testing.expect_value(test, quads[0].corners, [4][2]f32{{0, 10}, {1, 11}, {2, 12}, {3, 13}})
	testing.expect_value(test, quads[0].kind, sim.Brake_Wall_Kind.Water)
	testing.expect_value(test, quads[1].corners[0], [2]f32{1, 11})
	testing.expect_value(test, quads[1].kind, sim.Brake_Wall_Kind.Penetration)

	past := ground_file(TRIANGLE_SAMPLE, {2})
	_, past_error := importer.read_brake_walls(past[:], context.temp_allocator)
	testing.expect_value(test, past_error, importer.Read_Error.Bad_Layout)

	none := ground_file(TRIANGLE_SAMPLE, nil)
	no_quads, none_error := importer.read_brake_walls(none[:], context.temp_allocator)
	testing.expect(test, none_error == .None && len(no_quads) == 0)
}

@(test)
surface_sets_read_and_refuse :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := make([dynamic]u8, context.temp_allocator)
	put_u32(&data, 1)
	append(&data, "arctic standard wet worn\x00")
	put_u32(&data, 2)
	for value in ([]u8{5, 9}) {
		put_u32(&data, 16, 16)
		for _ in 0 ..< 256 do append(&data, value)
	}
	sets, error := importer.read_surface_sets(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect(test, len(sets) == 1 && sets[0].name == "arctic standard wet worn" && len(sets[0].maps) == 2)
	if len(sets) == 1 && len(sets[0].maps) == 2 do testing.expect_value(test, sets[0].maps[1][255], 9)

	append(&data, 0)
	_, trailing_error := importer.read_surface_sets(data[:], context.temp_allocator)
	testing.expect_value(test, trailing_error, importer.Read_Error.Bad_Layout)
	pop(&data)
	_, short_error := importer.read_surface_sets(data[:100], context.temp_allocator)
	testing.expect_value(test, short_error, importer.Read_Error.Bad_Layout)
	endian.unchecked_put_u32le(data[4 + 25 + 4:], 8) // the first map 8 wide
	_, size_error := importer.read_surface_sets(data[:], context.temp_allocator)
	testing.expect_value(test, size_error, importer.Read_Error.Unsupported)
}

@(test)
route_is_the_spline_record :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := make([dynamic]u8, context.temp_allocator)
	put_u32(&data, 8, 3, 0x16, 4, 0xdead) // another record first
	put_u32(&data, 8, 3, 0x14, 4 + 2 * 32, 2)
	for point in 0 ..< 2 {
		for value in 0 ..< 7 do put_f32(&data, f32(10 * point + value))
		put_u32(&data, 0)
	}
	points, error := importer.read_route(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(points), 2)
	if len(points) == 2 {
		testing.expect_value(test, points[1].position, [3]f32{10, 11, 12})
		testing.expect_value(test, points[1].direction, [3]f32{13, 14, 15})
		testing.expect_value(test, points[1].distance, 16)
	}
	endian.unchecked_put_u32le(data[20 + 16:], 3) // three points in a record that holds two
	_, count_error := importer.read_route(data[:], context.temp_allocator)
	testing.expect_value(test, count_error, importer.Read_Error.Bad_Layout)
	_, missing_error := importer.read_route(data[:20], context.temp_allocator)
	testing.expect_value(test, missing_error, importer.Read_Error.Missing)
	endian.unchecked_put_u32le(data[12:], 0xffff_ffff) // the first record runs past the end
	_, length_error := importer.read_route(data[:], context.temp_allocator)
	testing.expect_value(test, length_error, importer.Read_Error.Bad_Layout)
}

// after another record (20 bytes), the props record's header (16): its data starts here
PROPS_AT :: 36
PROPS_BYTES :: 144

// One cone: a sphere, three points, one triangle, one placement.
@(private = "file")
props_file :: proc() -> [dynamic]u8 {
	data := make([dynamic]u8, context.temp_allocator)
	put_u32(&data, 8, 3, 0x14, 4, 0)
	put_u32(&data, 8, 3, 0x16, PROPS_BYTES, 1)
	append(&data, "CONE_COL")
	append(&data, 0)
	put_u32(&data, 1)
	append(&data, 7, 0)
	put_u32(&data, 2)
	put_f32(&data, 0, 0, 0.5, 0.4)
	put_u32(&data, 3)
	put_f32(&data, 0, 0, 0, 1, 0, 0, 0, 1, 0)
	put_u32(&data, 1)
	append(&data, 9)
	put_u32(&data, 0, 1, 2)
	put_u32(&data, 1, 40001)
	put_f32(&data, 10, 20, 30, 1, 1, 2, 0, 0, 0.6, 0.8)
	return data
}

@(test)
prop_shapes_keep_their_placements :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := props_file()
	shapes, error := importer.read_prop_shapes(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(shapes), 1)
	if len(shapes) != 1 do return
	cone := shapes[0]
	testing.expect_value(test, cone.name, "CONE_COL")
	testing.expect_value(test, cone.kind, 1)
	testing.expect_value(test, cone.surface, 7)
	testing.expect_value(test, cone.volume, importer.Prop_Volume(importer.Prop_Sphere{{0, 0, 0.5}, 0.4}))
	testing.expect_value(test, len(cone.points), 3)
	testing.expect_value(test, cone.triangles[0], importer.Prop_Triangle{9, {0, 1, 2}})
	placed := cone.placements[0]
	testing.expect_value(test, placed.handle, 40001)
	testing.expect_value(test, placed.position, [3]f32{10, 20, 30})
	testing.expect_value(test, placed.scale, [3]f32{1, 1, 2})
	// the file's quaternion is x, y, z, w
	testing.expect_value(test, placed.rotation, quaternion(real = f32(0.8), imag = 0, jmag = 0, kmag = 0.6))

	none, none_error := importer.read_prop_shapes(data[:20], context.temp_allocator)
	testing.expect_value(test, none_error, importer.Read_Error.None)
	testing.expect_value(test, len(none), 0)
}

@(test)
prop_shapes_refuse_broken_records :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	good := props_file()
	cases := [?]struct {
		name:  string,
		patch: proc(data: []u8),
		error: importer.Read_Error,
	} {
		{"a corner past the points", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT + 92:], 3)}, .Bad_Layout},
		{"more points than a shape holds", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT + 39:], 31)}, .Too_Large},
		{"points past the record", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT + 39:], 30)}, .Bad_Layout},
		{"an unknown volume", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT + 19:], 3)}, .Unsupported},
		{"placements past the record", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT + 96:], 0x0fff_ffff)}, .Bad_Layout},
		{"more shapes than the table", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT:], 0x2001)}, .Too_Large},
		{"bytes left over", proc(data: []u8) {endian.unchecked_put_u32le(data[PROPS_AT - 4:], PROPS_BYTES + 1)}, .Bad_Layout},
	}
	for item in cases {
		broken := make([dynamic]u8, context.temp_allocator)
		append(&broken, ..good[:])
		append(&broken, 0) // room for the left over byte; the other cases keep the record's own length
		item.patch(broken[:])
		_, error := importer.read_prop_shapes(broken[:], context.temp_allocator)
		testing.expectf(test, error == item.error, "%s: %v", item.name, error)
	}
}

@(test)
timing_lines_come_from_the_driveline_set :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data := timing_file("DriveLine")
	lines, error := importer.read_timing_lines(data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	_, has_start := lines.start.?
	testing.expect(test, !has_start)
	testing.expect_value(test, lines.finish.? or_else -1, 900)
	testing.expect(test, slice.equal(lines.splits, []f32{300, 600}))

	other := timing_file("Chimney")
	_, missing_error := importer.read_timing_lines(other[:], context.temp_allocator)
	testing.expect_value(test, missing_error, importer.Read_Error.Missing)
	endian.unchecked_put_u32le(data[TIMING_RECORD_AT:], 500) // the name past the names
	_, name_error := importer.read_timing_lines(data[:], context.temp_allocator)
	testing.expect_value(test, name_error, importer.Read_Error.Bad_Layout)
}

@(test)
collision_faces_up_with_each_corner_s_data :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	triangle: importer.Stage_Triangle
	// clockwise seen from above, as the game's are
	triangle.corners = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}}
	triangle.uvs = {{1, 1, 1, 1}, {2, 2, 2, 2}, {3, 3, 3, 3}}
	triangle.weights = {{1, 0}, {2, 0}, {3, 0}}
	triangle.flags = {false, true}
	scene := importer.ground_gltf({triangle})
	positions := slice.reinterpret([][3]f32, scene.binary[:36])
	normal_up := (positions[1] - positions[0]).z * (positions[2] - positions[0]).x - (positions[1] - positions[0]).x * (positions[2] - positions[0]).z
	testing.expect(test, normal_up > 0)
	for corner, slot in ([3]int{0, 2, 1}) {
		testing.expect_value(test, positions[slot], dataset.sim_to_gltf(triangle.corners[corner]))
		surface := scene.binary[36 + 4 * slot:][:4]
		testing.expect_value(test, surface[2], u8(corner + 1))
		testing.expect_value(test, surface[3], u8(0x80))
		testing.expect_value(test, scene.binary[48 + 4 * slot], u8(corner + 1))
	}
}

// One chunk: vertices (1 2 3) (4 5 6) (7 8 9), an inner node over a leaf of one triangle and an empty node.
TRIANGLE_SAMPLE :: [0x12]u8{1, 0, 2, 0, 0, 0, 0x41, 0x8c, 0xff, 0x7f, 7, 63, 0xa1, 0xb2, 0xc3, 0xd4, 0xe5, 0xf6}
ROOT_AT :: 0x10
TABLE_AT :: 0x38
CHUNK_AT :: 0x3c
NODES_AT :: CHUNK_AT + 0x14 + 36
LEAF_AT :: NODES_AT + 0x20
TRIANGLE_AT :: NODES_AT + 3 * 0x20
WALLS_AT :: TRIANGLE_AT + 0x12

// Brake walls: 5 points in a strip, a tree of an inner node over a leaf of the entries and an empty node; nil
// entries: no walls.
@(private = "file")
ground_file :: proc(triangle: [0x12]u8, walls: []u16) -> [dynamic]u8 {
	triangle := triangle
	data := make([dynamic]u8, context.temp_allocator)
	append(&data, "OC7R")
	put_u32(&data, ROOT_AT, 1, TABLE_AT)
	append(&data, 4, 3, 0, 0)
	put_u32(&data, 0, 0, 0, 0, walls == nil ? 0 : WALLS_AT - ROOT_AT, 0, 0, 0, 0)
	put_u32(&data, CHUNK_AT)
	append(&data, 4, 1, 0, 0)
	put_u32(&data, 0, 3, 0x14, 0x14 + 36)
	for value in 1 ..= 9 do put_f32(&data, f32(value))
	put_node(&data, 0, 0x20)
	put_node(&data, 1, 0x60)
	put_node(&data, 0, 0)
	append(&data, ..triangle[:])
	if walls == nil do return data

	tree := 0x10 + 5 * 8
	put_u32(&data, 0, 5, 0x10, u32(tree))
	for point in 0 ..< 5 do put_f32(&data, f32(point), f32(10 + point))
	put_f32(&data, 0, 0, 1, 1)
	put_u32(&data, 0, 0x18)
	put_f32(&data, 0, 0, 1, 1)
	put_u32(&data, u32(len(walls)), 3 * 0x18)
	put_f32(&data, 0, 0, 1, 1)
	put_u32(&data, 0, 0)
	for entry in walls do append(&data, u8(entry), u8(entry >> 8))
	return data
}

@(private = "file")
put_node :: proc(data: ^[dynamic]u8, count, link: u32) {
	put_f32(data, 0, 0, 0, 1, 1, 1)
	put_u32(data, count, link)
}

TIMING_RECORD_AT :: 0x38 + 12

// One set with a finish, two splits and a pacenote; no start.
@(private = "file")
timing_file :: proc(name: string) -> [dynamic]u8 {
	data := make([dynamic]u8, context.temp_allocator)
	append(&data, "MINAATAD")
	put_u32(&data, 0x12, 0)
	names := TIMING_RECORD_AT + 17 * 4
	events := names + 4 + len(name) + 1
	put_u32(&data, 0x38, 0, 0, 0, 0, 0, 0, u32(names), 0, 0)
	put_u32(&data, 1, TIMING_RECORD_AT, 17 * 4)
	put_u32(&data, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 0, 0, u32(events), 0, 0)
	put_u32(&data, u32(len(name) + 1))
	append(&data, name)
	append(&data, 0)
	put_event(&data, 0x17, 300)
	put_event(&data, 0x03, 450)
	put_event(&data, 0x17, 600)
	put_event(&data, 0x16, 900)
	return data
}

@(private = "file")
put_event :: proc(data: ^[dynamic]u8, type: u32, distance: f32) {
	put_u32(data, type, 0)
	put_f32(data, distance)
}

@(private = "file")
put_u32 :: proc(data: ^[dynamic]u8, values: ..u32) {
	for value in values {
		bytes: [4]u8
		endian.unchecked_put_u32le(bytes[:], value)
		append(data, ..bytes[:])
	}
}

@(private = "file")
put_f32 :: proc(data: ^[dynamic]u8, values: ..f32) {
	for value in values do put_u32(data, transmute(u32)value)
}

@(test)
surface_names_come_from_the_exe :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	reader := importer.Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	names := importer.extract_surface_names(run, &reader)
	testing.expect_value(test, len(reader.problems), 0)
	testing.expect_value(test, names[0].? or_else "none", "Undefined")
	testing.expect_value(test, names[17].? or_else "none", "Gravel_Fine_Shallow_Dry") // as physics.lsp's ;id comment
}

@(test)
surface_maps_read_by_u_and_v_give_the_game_s_cells :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	names: importer.Surface_Names
	names[0], names[5], names[9] = "Undefined", "Gravel", "Grass"
	// gravel on the diagonal but at column 3, grass everywhere else: the game only ever read the diagonal
	painted: [256]u8
	for row in 0 ..< 16 do for column in 0 ..< 16 do painted[16 * row + column] = row == column && column != 3 ? 5 : 9
	maps := [][256]u8{painted}
	sets := []importer.Surface_Set{{"school standard damp worn", maps}}
	surfaces, error := importer.stage_surfaces("test", sets, &names)
	testing.expect_value(test, error, importer.Export_Error.None)
	testing.expect(test, slice.equal(surfaces.names, []string{"Undefined", "Gravel", "Grass"}))
	read := surfaces.sets[0].maps[0].surfaces
	for row in 0 ..< 16 do for column in 0 ..< 16 do testing.expect_value(test, read[16 * row + column], column == 3 ? 2 : 1)
	testing.expect_value(test, surfaces.sets[0].wetness, dataset.Wetness.Damp)
	testing.expect_value(test, len(surfaces.sets[0].maps), 2)
	testing.expect(test, slice.all_of(surfaces.sets[0].maps[1].surfaces, 0))
}

@(test)
prop_shapes_become_bodies_as_the_game_took_them :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	names: importer.Surface_Names
	names[32] = "Tree"
	shapes := []importer.Prop_Shape {
		{name = "MAPS/GENERIC OBJECTS/PINE_COL.KSH", kind = 0, surface = 32, points = {{0, 0, 0}, {0, 0, 4}}},
		// the file's half sizes run across, up, along
		{name = "SPECTATORCOLLISION.KSH", surface = 200, volume = importer.Prop_Box{{0, 0, 0.7}, {4.9, 1.55, 3}}},
		{name = "CONE_COL.KSH", kind = 0, volume = importer.Prop_Sphere{{0, 0, 0.5}, 0.4}},
		{name = "FENCE_PIG01_COL.KSH", kind = 2, volume = importer.Prop_Sphere{{0, 0, 0}, 1}},
		{name = "NOTHING.KSH", kind = 1},
	}
	collision, error := importer.stage_prop_collision("stage", shapes, &names)
	testing.expect_value(test, error, importer.Export_Error.None)
	testing.expect_value(test, len(collision.shapes), 4)
	if len(collision.shapes) != 4 do return
	tree, spectators, cone, pig := collision.shapes[0], collision.shapes[1], collision.shapes[2], collision.shapes[3]
	testing.expect_value(test, tree.body, "GENERIC")
	solid, has_solid := tree.solid.?
	testing.expect(test, has_solid && solid.surface == "Tree")
	soft, has_soft := spectators.soft.?
	testing.expect(test, has_soft && soft.asks_reset)
	testing.expect_value(test, soft.shape, dataset.Soft_Shape(dataset.Soft_Box{{0, 0, 0.7}, {4.9, 3, 1.55}}))
	testing.expect_value(test, cone.body, "TRAFFIC_CONE") // by its name, whatever its kind
	testing.expect_value(test, pig.body, "PIG")

	// a solid part whose surface the exe does not name
	unnamed := []importer.Prop_Shape{{name = "ROCK_COL.KSH", surface = 77, points = {{0, 0, 0}}}}
	_, unnamed_error := importer.stage_prop_collision("stage", unnamed, &names)
	testing.expect_value(test, unnamed_error, importer.Export_Error.Bad_Input)
}
