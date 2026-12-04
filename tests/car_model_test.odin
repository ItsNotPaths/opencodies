package tests

import "core:encoding/endian"
import "core:encoding/json"
import "core:fmt"
import "core:math"
import "core:os"
import "core:slice"
import "core:testing"
import importer "../import"
import "../import/gltf"

@(test)
car_model_reads_the_tree_and_meshes :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := car_model_file()
	nodes, error := importer.read_car_model(file.data[:], context.temp_allocator)
	if !testing.expect_value(test, error, importer.Read_Error.None) do return
	names := make([dynamic]string, context.temp_allocator)
	for node in nodes do append(&names, node.name)
	testing.expect(test, slice.equal(names[:], []string{"parent", "e_body", "e_wheel_gravel_lf", "e_light_lf_lit", "i_door_b", "e_window_f", "e_door_l", "c_e_body", "ghost_parent", "ghost_external"}), fmt.tprint(names))
	_, has_parent := nodes[0].parent.?
	testing.expect(test, !has_parent)
	testing.expect_value(test, nodes[1].parent.?, 1)
	mesh, has_mesh := nodes[1].mesh.?
	if !testing.expect(test, has_mesh) do return
	testing.expect_value(test, len(mesh.positions), 3)
	testing.expect_value(test, mesh.triangles[0], [3]u16{0, 1, 2})
	testing.expect_value(test, mesh.blocks[0], importer.Face_Block{"external::carpaint", 0, 1})
	_, dummy_mesh := nodes[0].mesh.?
	testing.expect(test, !dummy_mesh)
	_, plain_dent := mesh.dent.? // a plain mesh's sets were never read
	testing.expect(test, !plain_dent)

	door, door_has_mesh := nodes[6].mesh.?
	if !testing.expect(test, door_has_mesh) do return
	dent, has_dent := door.dent.?
	if !testing.expect(test, has_dent) do return
	testing.expectf(test, close_vector(dent.moves[0], {0.1, 0, 0}) && close_vector(dent.moves[2], {0, 0, 0.3}), "moves %v", dent.moves)
	testing.expect_value(test, dent.zones[0], [4]u8{1, 0, 0, 0})
	testing.expect_value(test, dent.weights[0], [4]f32{1, 0, 0, 0})
	testing.expect_value(test, dent.zones[1], [4]u8{1, 2, 3, 4})
	testing.expect_value(test, dent.weights[1], [4]f32{0.5, 0.25, 0.25, 0.25})
	testing.expect_value(test, dent.zones[2], [4]u8{5, 0, 0, 0})

	hull, has_hull := nodes[7].hull.?
	if !testing.expect(test, has_hull) do return
	testing.expect_value(test, len(hull.points), 3)
	testing.expect_value(test, hull.points[1], [3]f32{1, 0, 0})
	testing.expect_value(test, hull.triangles[0], [3]u32{0, 1, 2})
	surface, has_surface := hull.surface.?
	if !testing.expect(test, has_surface) do return
	testing.expect_value(test, surface.uvs[1], [2]f32{0.5, 1})
	testing.expect_value(test, surface.corners[0], [3]u32{1, 0, 1})
	maps, has_maps := hull.zone_maps.?
	if !testing.expect(test, has_maps) do return
	testing.expect_value(test, maps[0].name, "coll.tga")
	testing.expect(test, slice.equal(maps[0].cells.? or_else nil, []u8{7}))
	testing.expect_value(test, maps[1].width, 2)
	testing.expect(test, slice.equal(maps[1].cells.? or_else nil, []u8{1, 2, 3, 4}))
}

@(test)
car_model_refuses_broken_files :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := car_model_file()
	cases := [?]struct {
		name:   string,
		patch:  proc(data: []u8, file: Car_Model_File),
		expect: importer.Read_Error,
	} {
		{"no sign", proc(data: []u8, file: Car_Model_File) {data[0] = 'X'}, .Bad_Layout},
		{"header length not 12", proc(data: []u8, file: Car_Model_File) {put_word(data, file.mesh_record_at, 8)}, .Bad_Layout},
		{"record past the file", proc(data: []u8, file: Car_Model_File) {put_word(data, file.mesh_record_at + 16, 0xffff_ff00)}, .Bad_Layout},
		{"parent not seen before", proc(data: []u8, file: Car_Model_File) {put_word(data, file.parent_at, 77)}, .Bad_Layout},
		{"identifier used twice", proc(data: []u8, file: Car_Model_File) {put_word(data, file.parent_at - 4, 1)}, .Bad_Layout},
		{"name without an end", proc(data: []u8, file: Car_Model_File) {slice.fill(data[file.name_at:][:importer.MOST_NAME_BYTES + 1], 'A')}, .Bad_Layout},
		{"vertex count past the record", proc(data: []u8, file: Car_Model_File) {put_word(data, file.vertex_count_at, 0xffff_ffff)}, .Bad_Layout},
		{"no positions", proc(data: []u8, file: Car_Model_File) {put_word(data, file.vertex_count_at + 4, 0x14)}, .Unsupported},
		{"index past the vertices", proc(data: []u8, file: Car_Model_File) {data[file.index_at] = 3}, .Bad_Layout},
		{"face block past the triangles", proc(data: []u8, file: Car_Model_File) {put_word(data, file.first_index_at, 3)}, .Bad_Layout},
		{"face block inside a triangle", proc(data: []u8, file: Car_Model_File) {put_word(data, file.first_index_at, 1)}, .Bad_Layout},
		{"set entries past the record", proc(data: []u8, file: Car_Model_File) {put_word(data, file.set_entries_at, 0x1000_0000)}, .Bad_Layout},
		{"hull point past the points", proc(data: []u8, file: Car_Model_File) {put_word(data, file.hull_corner_at, 3)}, .Bad_Layout},
		{"hull uv past the uvs", proc(data: []u8, file: Car_Model_File) {put_word(data, file.hull_corner_at + 12, 2)}, .Bad_Layout},
		{"zone map flag neither 0 nor 1", proc(data: []u8, file: Car_Model_File) {data[file.hull_flag_at] = 2}, .Bad_Layout},
		{"zone map past the record", proc(data: []u8, file: Car_Model_File) {put_word(data, file.map_width_at, 3)}, .Bad_Layout},
		{"zone map wider than the file", proc(data: []u8, file: Car_Model_File) {put_word(data, file.map_width_at, 0x1_0000)}, .Bad_Layout},
		{"morph not a vector per vertex", proc(data: []u8, file: Car_Model_File) {put_word(data, file.morph_vectors_at, 2)}, .Bad_Layout},
		{"morph past the record", proc(data: []u8, file: Car_Model_File) {put_word(data, file.morph_vectors_at - 4, 0x1000_0000)}, .Bad_Layout},
		{"dent entry past the vertices", proc(data: []u8, file: Car_Model_File) {put_word(data, file.dent_entry_at, 3)}, .Bad_Layout},
		{"fifth zone on a vertex", proc(data: []u8, file: Car_Model_File) {put_word(data, file.dent_entry_at, 1)}, .Unsupported},
		{"dent share past 1", proc(data: []u8, file: Car_Model_File) {put_word(data, file.dent_entry_at + 4, transmute(u32)f32(1.5))}, .Bad_Layout},
		{"dent share not a number", proc(data: []u8, file: Car_Model_File) {put_word(data, file.dent_entry_at + 4, 0x7fc0_0000)}, .Bad_Layout},
	}
	for item in cases {
		broken := slice.clone(file.data[:], context.temp_allocator)
		item.patch(broken, file)
		_, error := importer.read_car_model(broken, context.temp_allocator)
		testing.expectf(test, error == item.expect, "%s: %v", item.name, error)
	}
	for length in ([?]int{0, 10, file.mesh_record_at + 7, file.index_at}) {
		_, error := importer.read_car_model(file.data[:length], context.temp_allocator)
		testing.expectf(test, error == .Bad_Layout, "cut at %d: %v", length, error)
	}
}

// Where the game drew it, in glTF's frame (front +Z), front faces out; the stage's wheel set, the unlit lights and the
// chase view's meshes show.
@(test)
car_model_export_places_as_the_game_did :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	root := fmt.tprintf("/dev/shm/rbr-car-model-test-%d", os.get_pid())
	defer os.remove_all(root)
	game, out := fmt.tprintf("%s/game", root), fmt.tprintf("%s/out", root)
	file := car_model_file()
	cars, folders := importer.CARS, importer.CAR_FOLDERS
	for folder, index in folders {
		files := fmt.tprintf("%s/Cars/%s", game, folder)
		testing.expect(test, importer.make_folder(files))
		write_test_file(test, fmt.tprintf("%s/model.sgc", files), file.data[:])
		write_test_file(test, fmt.tprintf("%s/model.ini", files), transmute([]u8)string(CAR_MODEL_INI))
		write_test_file(test, fmt.tprintf("%s/model_shaders.ini", files), transmute([]u8)string(CAR_SHADERS_INI))
		textures := fmt.tprintf("%s/textures/%s", out, cars[index])
		testing.expect(test, importer.make_folder(textures))
		for name in ([]string{"accent_external", "accent_external_scrape", "accent_external_mud"}) do write_test_file(test, fmt.tprintf("%s/%s.dds", textures, name), transmute([]u8)string("DDS "))
		testing.expect(test, importer.make_folder(fmt.tprintf("%s/textures/common", out)))
		write_test_file(test, fmt.tprintf("%s/textures/common/ws_broken.dds", out), transmute([]u8)string("DDS "))
	}
	testing.expect_value(test, importer.export_car_models(game, out), importer.Export_Error.None)

	document, binary, parsed := read_output_glb(test, fmt.tprintf("%s/cars/%s/model.glb", out, cars[0]))
	if document == nil do return
	nodes := document["nodes"].(json.Array)
	by_name := make(map[string]json.Object, context.temp_allocator)
	parents := make(map[int]int, context.temp_allocator)
	for node, index in nodes {
		object := node.(json.Object)
		by_name[object["name"].(json.String)] = object
		if children, has := object["children"]; has do for child in children.(json.Array) do parents[int(child.(json.Float))] = index
	}
	testing.expect(test, "ghost_external" not_in by_name)
	testing.expect(test, "car" in by_name)
	testing.expect(test, "parent" not_in by_name) // the root is the vehicle frame
	_, root_moved := by_name["car"]["matrix"]
	testing.expect(test, !root_moved)

	body := by_name["e_body"]
	world: matrix[4, 4]f32 = 1
	at := index_of(nodes, "e_body")
	for {
		world = matrix_of(nodes[at].(json.Object)) * world
		parent, has := parents[at]
		if !has do break
		at = parent
	}
	primitive := body["mesh"].(json.Float)
	attributes := document["meshes"].(json.Array)[int(primitive)].(json.Object)["primitives"].(json.Array)[0].(json.Object)
	positions := accessor_values([3]f32, test, parsed, binary, attributes["attributes"].(json.Object)["POSITION"], gltf.FLOAT, "VEC3")
	indices := accessor_values(u16, test, parsed, binary, attributes["indices"], gltf.UNSIGNED_SHORT, "SCALAR")
	if len(positions) != 3 || len(indices) != 3 do return
	corners: [3][3]f32
	for &corner, slot in corners {
		placed := world * [4]f32{positions[indices[slot]].x, positions[indices[slot]].y, positions[indices[slot]].z, 1}
		corner = placed.xyz
	}
	// the game's (0, 0, 0), (0, 0, 1), (1, 0, 0): turned a quarter about y, moved up 1 and by the node, not by the root
	expected := [3][3]f32{{0, 1, 1}, {0, 1, 2}, {1, 1, 1}}
	for corner, slot in corners do testing.expectf(test, close_vector(corner, expected[slot]), "corner %d: %v", slot, corner)
	first, second := corners[1] - corners[0], corners[2] - corners[0]
	testing.expectf(test, first.z * second.x - first.x * second.z > 0, "facing down: %v", corners)

	wheel := by_name["e_wheel_gravel_lf"]
	testing.expect(test, hidden(wheel))
	testing.expect_value(test, wheel["extras"].(json.Object)["rbr"].(json.Object)["surface"].(json.String), "gravel")
	lit := by_name["e_light_lf_lit"]
	testing.expect(test, hidden(lit))
	// mirrored by its node, which glTF turns round itself: its stored triangle faces up in its own frame
	lit_primitive := document["meshes"].(json.Array)[int(lit["mesh"].(json.Float))].(json.Object)["primitives"].(json.Array)[0].(json.Object)
	lit_positions := accessor_values([3]f32, test, parsed, binary, lit_primitive["attributes"].(json.Object)["POSITION"], gltf.FLOAT, "VEC3")
	lit_indices := accessor_values(u16, test, parsed, binary, lit_primitive["indices"], gltf.UNSIGNED_SHORT, "SCALAR")
	if len(lit_positions) == 3 && len(lit_indices) == 3 {
		lit_first, lit_second := lit_positions[lit_indices[1]] - lit_positions[lit_indices[0]], lit_positions[lit_indices[2]] - lit_positions[lit_indices[0]]
		testing.expectf(test, lit_first.z * lit_second.x - lit_first.x * lit_second.z > 0, "mirrored part facing down: %v", lit_positions)
	}
	testing.expect_value(test, lit["extras"].(json.Object)["rbr"].(json.Object)["switch_box"].(json.String), "light_lf")
	testing.expect(test, !hidden(body))
	testing.expect_value(test, body["extras"].(json.Object)["rbr"].(json.Object)["view"].(json.String), "exterior")
	// the game drew the interior copies only in the cockpit views
	interior := by_name["i_door_b"]
	testing.expect(test, hidden(interior))
	testing.expect_value(test, interior["extras"].(json.Object)["rbr"].(json.Object)["view"].(json.String), "interior")
	// a dented mesh: its full move as a morph target in glTF's frame, its zones and shares per vertex
	door := by_name["e_door_l"]
	door_primitive := document["meshes"].(json.Array)[int(door["mesh"].(json.Float))].(json.Object)["primitives"].(json.Array)[0].(json.Object)
	targets, has_targets := door_primitive["targets"].(json.Array)
	if testing.expect(test, has_targets && len(targets) == 1) {
		moves := accessor_values([3]f32, test, parsed, binary, targets[0].(json.Object)["POSITION"], gltf.FLOAT, "VEC3")
		testing.expectf(test, len(moves) == 3 && close_vector(moves[0], {0.1, 0, 0}) && close_vector(moves[2], {0, 0, -0.3}), "moves %v", moves)
	}
	door_attributes := door_primitive["attributes"].(json.Object)
	zones := accessor_values([4]u8, test, parsed, binary, door_attributes["_DENT_ZONES"], gltf.UNSIGNED_BYTE, "VEC4")
	shares := accessor_values([4]f32, test, parsed, binary, door_attributes["_DENT_WEIGHTS"], gltf.FLOAT, "VEC4")
	testing.expectf(test, len(zones) == 3 && zones[1] == {1, 2, 3, 4}, "zones %v", zones)
	testing.expectf(test, len(shares) == 3 && shares[1] == {0.5, 0.25, 0.25, 0.25}, "shares %v", shares)
	_, body_targets := document["meshes"].(json.Array)[int(primitive)].(json.Object)["primitives"].(json.Array)[0].(json.Object)["targets"]
	testing.expect(test, !body_targets)
	// CarPaint blends in the textures <car>_shaders.ini names Scrape, where the body is damaged, and Dirt
	material := document["materials"].(json.Array)[int(attributes["material"].(json.Float))].(json.Object)
	paint := material["extras"].(json.Object)["rbr"].(json.Object)
	texture_uri :: proc(document: json.Object, texture: json.Value) -> string {
		source := document["textures"].(json.Array)[int(texture.(json.Float))].(json.Object)["extensions"].(json.Object)["MSFT_texture_dds"].(json.Object)["source"]
		return string(document["images"].(json.Array)[int(source.(json.Float))].(json.Object)["uri"].(json.String))
	}
	testing.expect_value(test, texture_uri(document, paint["scrape_texture"]), fmt.tprintf("../../textures/%s/accent_external_scrape.dds", cars[0]))
	testing.expect_value(test, texture_uri(document, paint["dirt_texture"]), fmt.tprintf("../../textures/%s/accent_external_mud.dds", cars[0]))
	// the windscreen's crack uvs about its vertices' mean (1/3, 0, 1/3): each half of the texture held to its side
	windscreen := by_name["e_window_f"]
	testing.expect_value(test, windscreen["extras"].(json.Object)["rbr"].(json.Object)["window"].(json.String), "windscreen")
	glass := document["meshes"].(json.Array)[int(windscreen["mesh"].(json.Float))].(json.Object)["primitives"].(json.Array)[0].(json.Object)["attributes"].(json.Object)
	left := accessor_values([2]f32, test, parsed, binary, glass["_CRACK_UV_LEFT"], gltf.FLOAT, "VEC2")
	right := accessor_values([2]f32, test, parsed, binary, glass["_CRACK_UV_RIGHT"], gltf.FLOAT, "VEC2")
	if len(left) == 3 && len(right) == 3 {
		testing.expectf(test, abs(left[0].x - 0.175) < 1e-5 && left[2].x == 0.5 && left[0].y == 0.5, "left %v", left)
		testing.expectf(test, right[0].x == 0.5 && abs(right[2].x - 1.025) < 1e-5, "right %v", right)
	} else do testing.expectf(test, false, "crack uvs %v %v", left, right)
	testing.expect_value(test, texture_uri(document, by_name["car"]["extras"].(json.Object)["rbr"].(json.Object)["crack_texture"]), "../../textures/common/ws_broken.dds")
	base := material["pbrMetallicRoughness"].(json.Object)["baseColorTexture"].(json.Object)["index"]
	testing.expect_value(test, texture_uri(document, base), fmt.tprintf("../../textures/%s/accent_external.dds", cars[0]))
}

Car_Model_File :: struct {
	data:            [dynamic]u8,
	mesh_record_at:  int, // e_body's record header
	name_at:         int,
	parent_at:       int,
	vertex_count_at: int,
	index_at:        int,
	first_index_at:  int,
	set_entries_at:  int,
	hull_corner_at:  int, // c_e_body's first point index
	hull_flag_at:    int, // the byte saying the zone maps follow
	map_width_at:    int, // the second zone map's width
	morph_vectors_at: int, // e_door_l's count of vectors per morph target
	dent_entry_at:    int, // e_door_l's zone 5 entry: vertex, then share
}

@(private = "file")
CAR_MODEL_INI :: `[e_body]
FaceBlock0_Material = external::carpaint
FaceBlock0_Shader = CarPaint

[e_light_lf_lit]
Predicate = on
Switch = true
SwitchBox = light_lf
`

@(private = "file")
CAR_SHADERS_INI :: `[external::carpaint_diffuse_bitmap]
Filename = Accent_External.dds

[Accent_External_Scrape.dds]
FriendlyName = Scrape

[accent_external_mud.dds]
FriendlyName = Dirt

[accent_external.dds]
FriendlyName =
`

// parent (moved 0.1 up, 1.2 back), e_body under it (offset a quarter turn about y and 1 up, moved 1 forward), a
// gravel wheel and a lit light mirrored in x, its corners stored turned round; a controller record; the ghost car's own root.
@(private = "file")
car_model_file :: proc() -> (file: Car_Model_File) {
	file.data = make([dynamic]u8, context.temp_allocator)
	data := &file.data
	append(data, ..transmute([]u8)string(importer.CAR_MODEL_SIGN))
	record :: proc(data: ^[dynamic]u8, type, kind: u32) -> (start: int) {
		start = len(data)
		append_words(data, 12, type, kind, 1, 0)
		return
	}
	close :: proc(data: ^[dynamic]u8, start: int) {
		endian.unchecked_put_u32le(data[start + 16:], u32(len(data) - start - 20))
	}
	// the object offset turns about y only
	// side -1 mirrors the node's x axis
	head :: proc(data: ^[dynamic]u8, name: string, identifier, parent: u32, position: [3]f32, angle: f32, translation: [3]f32, side: f32 = 1) {
		append(data, ..transmute([]u8)name)
		append(data, 0)
		append_words(data, identifier, parent)
		append_floats(data, position.x, position.y, position.z, angle, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1)
		for component in 0 ..< 3 do append_floats(data, component == 0 ? side : 0, component == 1 ? 1 : 0, component == 2 ? 1 : 0, translation[component])
	}
	// turned: the corners in the order the game stores under a mirrored node
	mesh :: proc(data: ^[dynamic]u8, file: ^Car_Model_File, track: bool, turned := false) {
		surface(data, file, track, turned)
		append_words(data, 1)
		if track do file.set_entries_at = len(data)
		append_words(data, 3)
		for _ in 0 ..< 3 do append_words(data, 0, 0)
		append_words(data, 0xdead_beef) // the damage data after the sets
	}
	// moves of 0.1 m along x, 0.2 along y and 0.3 along z at full damage; vertex 0 in zone 1, vertex 1 in zones
	// 1 to 4, vertex 2 in zone 5
	dented_mesh :: proc(data: ^[dynamic]u8, file: ^Car_Model_File) {
		surface(data, file, false, false)
		append_words(data, 1)
		file.morph_vectors_at = len(data)
		append_words(data, 3)
		append(data, 1)
		append_floats(data, 0.001, 0, 0, 0, 0.002, 0, 0, 0, 0.003)
		append_words(data, 6, 0, 2)
		append_words(data, 0, transmute(u32)f32(1), 1, transmute(u32)f32(0.5))
		for _ in 2 ..= 4 do append_words(data, 1, 1, transmute(u32)f32(0.25))
		append_words(data, 1)
		file.dent_entry_at = len(data)
		append_words(data, 2, transmute(u32)f32(0.5))
	}
	surface :: proc(data: ^[dynamic]u8, file: ^Car_Model_File, track, turned: bool) {
		append_floats(data, 0, 0, 0, 1, 1, 1)
		if track do file.vertex_count_at = len(data)
		append_words(data, 3, 0x17)
		corners := [3][3]f32{{0, 0, 0}, {0, 0, 1}, {1, 0, 0}}
		for corner in corners do append_floats(data, corner.x, corner.y, corner.z, 0, 1, 0)
		for _ in corners do append_floats(data, 0, 0)
		for _ in corners do append_words(data, 0xffff_ffff)
		append_words(data, 1)
		if track do file.index_at = len(data)
		for corner in (turned ? [3]u16{0, 2, 1} : [3]u16{0, 1, 2}) do append_half(data, corner)
		append_words(data, 1)
		append(data, ..transmute([]u8)string("external::carpaint\x00"))
		append_words(data, 1, 0, 3)
		if track do file.first_index_at = len(data)
		append_words(data, 0)
	}
	at := record(data, 3, 0x0d)
	head(data, "parent", 1, max(u32), {}, 0, {0, 0.1, 1.2})
	close(data, at)

	file.mesh_record_at = record(data, 0, 1)
	file.name_at = len(data)
	file.parent_at = file.name_at + len("e_body") + 1 + 4
	head(data, "e_body", 2, 1, {0, 1, 0}, math.PI / 2, {0, 0, -1})
	mesh(data, &file, true)
	close(data, file.mesh_record_at)

	at = record(data, 0, 1)
	head(data, "e_wheel_gravel_lf", 3, 1, {}, 0, {})
	mesh(data, &file, false)
	close(data, at)
	at = record(data, 0, 1)
	head(data, "e_light_lf_lit", 4, 1, {}, 0, {}, side = -1)
	mesh(data, &file, false, turned = true)
	close(data, at)
	at = record(data, 0, 1)
	head(data, "i_door_b", 7, 1, {}, 0, {})
	mesh(data, &file, false)
	close(data, at)
	at = record(data, 0, 1)
	head(data, "e_window_f", 10, 1, {}, 0, {})
	mesh(data, &file, false)
	close(data, at)
	at = record(data, 0, 3)
	head(data, "e_door_l", 9, 1, {}, 0, {})
	dented_mesh(data, &file)
	close(data, at)
	// a hull of one triangle with uvs, a 1 by 1 zone map and a 2 by 2 one
	at = record(data, 0x10, 0)
	head(data, "c_e_body", 8, 1, {}, 0, {})
	append_words(data, 3)
	append_floats(data, 0, 0, 0, 1, 0, 0, 0, 1, 0)
	append_words(data, 2)
	append_floats(data, 0, 0, 0.5, 1)
	append_words(data, 1)
	file.hull_corner_at = len(data)
	append_words(data, 0, 1, 2, 1, 0, 1)
	file.hull_flag_at = len(data)
	append(data, 1)
	append(data, ..transmute([]u8)string("coll.tga\x00"))
	append_words(data, 1)
	append(data, 1, 7)
	append(data, ..transmute([]u8)string("coll2.tga\x00"))
	file.map_width_at = len(data)
	append_words(data, 2)
	append(data, 1, 1, 2, 3, 4)
	close(data, at)
	at = record(data, 6, 21)
	append(data, ..transmute([]u8)string("e_body::PRS\x00"))
	close(data, at)
	at = record(data, 3, 0x0d)
	head(data, "ghost_parent", 5, max(u32), {}, 0, {})
	close(data, at)
	at = record(data, 0, 1)
	head(data, "ghost_external", 6, 5, {}, 0, {})
	mesh(data, &file, false)
	close(data, at)
	return
}

@(private = "file")
append_words :: proc(data: ^[dynamic]u8, values: ..u32) {
	for value in values {
		bytes: [4]u8
		endian.unchecked_put_u32le(bytes[:], value)
		append(data, ..bytes[:])
	}
}

@(private = "file")
append_half :: proc(data: ^[dynamic]u8, value: u16) {
	bytes: [2]u8
	endian.unchecked_put_u16le(bytes[:], value)
	append(data, ..bytes[:])
}

@(private = "file")
append_floats :: proc(data: ^[dynamic]u8, values: ..f32) {
	for value in values do append_words(data, transmute(u32)value)
}

@(private = "file")
matrix_of :: proc(node: json.Object) -> (placed: matrix[4, 4]f32) {
	placed = 1
	values, has := node["matrix"].(json.Array)
	if !has do return
	for value, index in values do placed[index % 4, index / 4] = f32(value.(json.Float))
	return
}

@(private = "file")
index_of :: proc(nodes: json.Array, name: string) -> int {
	for node, index in nodes do if node.(json.Object)["name"].(json.String) == name do return index
	return -1
}

@(private = "file")
hidden :: proc(node: json.Object) -> bool {
	extensions, has := node["extensions"].(json.Object)
	if !has do return false
	visibility, has_visibility := extensions["KHR_node_visibility"].(json.Object)
	visible, has_visible := visibility["visible"].(json.Boolean)
	return has_visibility && has_visible && !visible
}

@(private = "file")
close_vector :: proc(left, right: [3]f32) -> bool {
	for axis in 0 ..< 3 do if abs(left[axis] - right[axis]) > 1e-5 do return false
	return true
}
