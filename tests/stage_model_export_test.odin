package tests

import "core:encoding/endian"
import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:testing"
import importer "../import"
import "../import/gltf"

@(test)
stage_model_faces_up_sways_and_places_as_the_game_did :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	root := fmt.tprintf("/dev/shm/rbr-stage-model-test-%d", os.get_pid())
	defer os.remove_all(root)
	game, out := stage_model_game(test, root)
	testing.expect_value(test, importer.export_stage_models(game, out), importer.Export_Error.None)

	block, block_binary, accessors := read_output_glb(test, fmt.tprintf("%s/stages/track-1_o/block_000.glb", out))
	if block == nil do return
	// only the sets every texture is there for, the default first
	variants := block["extensions"].(json.Object)["KHR_materials_variants"].(json.Object)["variants"].(json.Array)
	testing.expect_value(test, len(variants), 2)
	if len(variants) == 2 {
		testing.expect_value(test, variants[0].(json.Object)["name"].(json.String), "dry_normal")
		testing.expect_value(test, variants[1].(json.Object)["name"].(json.String), "dry_new")
	}

	// the game's up facing triangle faces up in glTF: counter-clockwise seen from +Y
	primitive, has_near := first_primitive(block, "ground_near")
	if !testing.expect(test, has_near) do return
	positions := accessor_values([3]f32, test, accessors, block_binary, primitive["attributes"].(json.Object)["POSITION"], gltf.FLOAT, "VEC3")
	indices := accessor_values(u16, test, accessors, block_binary, primitive["indices"], gltf.UNSIGNED_SHORT, "SCALAR")
	if len(positions) == 3 && len(indices) == 3 {
		corners := [3][3]f32{positions[indices[0]], positions[indices[1]], positions[indices[2]]}
		first, second := corners[1] - corners[0], corners[2] - corners[0]
		testing.expectf(test, first.z * second.x - first.x * second.z > 0, "facing down: %v", corners)
		testing.expect_value(test, positions[1], [3]f32{-1, 0, 1}) // mirrored in x
	}

	// a swaying vertex keeps its sway; a still one's junk beside it is zeroed
	foliage, has_foliage := first_primitive(block, "foliage")
	if !testing.expect(test, has_foliage) do return
	sways := accessor_values([3]f32, test, accessors, block_binary, foliage["attributes"].(json.Object)["_SWAY"], gltf.FLOAT, "VEC3")
	testing.expect(test, len(sways) == 3 && sways[0] == {0.5, 1.1, 2} && sways[1] == {})

	// the car's start turned a quarter: the game put local (1, 0, 0) at (7, 8, 8)
	world, _, _ := read_output_glb(test, fmt.tprintf("%s/stages/track-1_o/world.glb", out))
	if world == nil do return
	for node in world["nodes"].(json.Array) {
		object := node.(json.Object)
		if object["name"].(json.String) != "car_start" do continue
		columns: [16]f32
		for value, index in object["matrix"].(json.Array) do columns[index] = f32(value.(json.Float))
		local := [4]f32{-1, 0, 0, 1}
		placed: [3]f32
		for row in 0 ..< 3 do for column in 0 ..< 4 do placed[row] += columns[4 * column + row] * local[column]
		testing.expect_value(test, placed, [3]f32{-7, 8, 8})
	}
	testing.expect(test, os.exists(fmt.tprintf("%s/stages/track-1_o/props/rs_stop.glb", out)))
	testing.expect(test, os.exists(fmt.tprintf("%s/stages/track-1_o/index.json", out)))
	testing.expect(test, os.exists(fmt.tprintf("%s/sky/clouds.glb", out)))
}

@(test)
stage_model_refuses_a_stage_missing_its_default_textures :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	root := fmt.tprintf("/dev/shm/rbr-stage-model-missing-%d", os.get_pid())
	defer os.remove_all(root)
	game, out := stage_model_game(test, root)
	testing.expect(test, os.remove(fmt.tprintf("%s/textures/track-1_o/dry/normal/t4.dds", out)) == nil)
	testing.expect_value(test, importer.export_stage_models(game, out), importer.Export_Error.Bad_Input)
}

// The synthetic stage of render_file with its .ini, an empty filename map, one cloud layer, and textures for
// dry normal and dry new only.
@(private = "file")
stage_model_game :: proc(test: ^testing.T, root: string) -> (game, out: string) {
	game, out = fmt.tprintf("%s/game", root), fmt.tprintf("%s/out", root)
	testing.expect(test, os.make_directory_all(fmt.tprintf("%s/Maps", game)) == nil)
	file := render_file()
	write_test_file(test, fmt.tprintf("%s/Maps/track-1_O.lbs", game), file.data[:])
	write_test_file(test, fmt.tprintf("%s/Maps/track-1_O.ini", game), transmute([]u8)string(STAGE_MODEL_INI))
	write_test_file(test, fmt.tprintf("%s/Maps/TextureFilenameMap.dat", game), {0, 0, 0, 0})
	write_test_file(test, fmt.tprintf("%s/Maps/Clouds.lbs", game), cloud_file())
	write_test_file(test, fmt.tprintf("%s/Maps/Clouds.ini", game), transmute([]u8)string("[TextureInfo]\nNumTextures=1\nTexture0=US_CLEAR.tga\n"))
	textures := []string {
		"track-1_o/dry/normal/t4.dds",
		"track-1_o/dry/normal/t9.dds",
		"track-1_o/dry/new/t4.dds",
		"track-1_o/dry/new/t9.dds",
		"track-1_o/dry/t5.dds",
		"track-1_o/dry/t7.dds",
		"track-1_o/dry/s1.dds",
		"track-1_o/shadow_3.dds",
		"clouds/dry/us_clear.dds",
	}
	for texture in textures {
		path := fmt.tprintf("%s/textures/%s", out, texture)
		testing.expect(test, importer.make_folder(path[:len(path) - len(os.base(path)) - 1]))
		write_test_file(test, path, transmute([]u8)string("DDS "))
	}
	return
}

@(private = "file")
STAGE_MODEL_INI :: `[TextureInfo]
NumTextures=10
Texture0=t0.dds
Texture1=t1.dds
Texture2=t2.dds
Texture3=t3.dds
Texture4=t4.dds
Texture5=t5.dds
Texture6=t6.dds
Texture7=t7.dds
Texture8=t8.dds
Texture9=t9.dds
NumSpecularTextures=2
SpecularTexture0=s0.tga
SpecularTexture1=s1.tga
NumShadowTextures=4
ShadowTexture0=shadow_0.dat
ShadowTexture1=shadow_1.dat
ShadowTexture2=shadow_2.dat
ShadowTexture3=shadow_3.dat
[t4.dds]
IsGroundTexture=true
[t9.dds]
IsGroundTexture=true
[t5.dds]
OneBitOpacity=true
`

@(private = "file")
cloud_file :: proc() -> []u8 {
	data := make([dynamic]u8, context.temp_allocator)
	words :: proc(data: ^[dynamic]u8, values: ..u32) {
		for value in values {
			bytes: [4]u8
			endian.unchecked_put_u32le(bytes[:], value)
			append(data, ..bytes[:])
		}
	}
	body := make([dynamic]u8, context.temp_allocator)
	append(&body, ..transmute([]u8)string("MAPS/GLOBAL/US_CLEAR.KSH\x00"))
	words(&body, 1, 0x15, 0, 0, 24, 0x142, 3)
	append(&body, 0, 0, 1, 0, 2, 0)
	words(&body, 3)
	for vertex in 0 ..< 3 do words(&body, transmute(u32)f32(vertex), 0, transmute(u32)f32(vertex % 2), 0xffffffff, 0, 0)
	words(&data, 8, 1, 2, u32(len(body)))
	append(&data, ..body[:])
	return data[:]
}

@(private = "file")
write_test_file :: proc(test: ^testing.T, path: string, data: []u8) {
	testing.expectf(test, os.write_entire_file(path, data) == nil, "could not write %s", path)
}

@(private = "file")
read_output_glb :: proc(test: ^testing.T, path: string) -> (document: json.Object, binary: []u8, parsed: gltf.Read_Gltf) {
	data, read_error := os.read_entire_file_from_path(path, context.temp_allocator)
	if !testing.expectf(test, read_error == nil, "no %s", path) do return
	text, chunk, split_error := gltf.split_glb(data)
	if !testing.expect_value(test, split_error, gltf.Read_Error.None) do return
	value, parse_error := json.parse(text, allocator = context.temp_allocator)
	if !testing.expect_value(test, parse_error, json.Error.None) do return
	parsed, _ = gltf.read_gltf(text, context.temp_allocator)
	return value.(json.Object), chunk, parsed
}

@(private = "file")
first_primitive :: proc(document: json.Object, name: string) -> (json.Object, bool) {
	for mesh in document["meshes"].(json.Array) {
		if mesh.(json.Object)["name"].(json.String) == name do return mesh.(json.Object)["primitives"].(json.Array)[0].(json.Object), true
	}
	return nil, false
}

@(private = "file")
accessor_values :: proc($T: typeid, test: ^testing.T, parsed: gltf.Read_Gltf, binary: []u8, index: json.Value, component_type: int, type: string) -> []T {
	number, is_number := index.(json.Float)
	if !testing.expectf(test, is_number, "no accessor: %v", index) do return nil
	bytes, _, error := gltf.accessor_bytes(parsed, binary, int(number), component_type, type)
	if !testing.expect_value(test, error, gltf.Read_Error.None) do return nil
	return slice.clone(slice.reinterpret([]T, bytes), context.temp_allocator)
}
