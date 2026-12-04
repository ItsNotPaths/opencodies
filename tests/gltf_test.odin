package tests

import "core:encoding/endian"
import "core:encoding/json"
import "core:testing"
import "../import/gltf"

@(test)
glb_frames_its_chunks :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	data, error := gltf.encode_glb(sample_scene())
	testing.expect(test, error == nil)
	testing.expect_value(test, string(data[:4]), "glTF")
	testing.expect_value(test, endian.unchecked_get_u32le(data[4:]), 2)
	testing.expect_value(test, int(endian.unchecked_get_u32le(data[8:])), len(data))
	json_bytes := int(endian.unchecked_get_u32le(data[12:]))
	testing.expect_value(test, string(data[16:20]), "JSON")
	testing.expect_value(test, json_bytes % 4, 0)
	binary := data[20 + json_bytes:]
	binary_bytes := int(endian.unchecked_get_u32le(binary))
	testing.expect_value(test, string(binary[4:8]), "BIN\x00")
	testing.expect_value(test, binary_bytes % 4, 0)
	testing.expect_value(test, 8 + binary_bytes, len(binary))

	root := parse_json(test, data)
	testing.expect_value(test, int(root["buffers"].(json.Array)[0].(json.Object)["byteLength"].(json.Float)), binary_bytes)

	again, _ := gltf.encode_glb(sample_scene())
	testing.expect_value(test, string(again), string(data))

	empty: gltf.Gltf
	append(&empty.nodes, gltf.Node{name = "car"})
	bare, _ := gltf.encode_glb(&empty)
	testing.expect_value(test, len(bare), 20 + int(endian.unchecked_get_u32le(bare[12:]))) // no BIN chunk
	_, has_buffers := parse_json(test, bare)["buffers"]
	testing.expect(test, !has_buffers)
}

@(test)
glb_puts_extensions_where_the_specs_read_them :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	data, _ := gltf.encode_glb(sample_scene())
	root := parse_json(test, data)

	used := root["extensionsUsed"].(json.Array)
	testing.expect_value(test, len(used), 4)
	testing.expect_value(test, root["extensionsRequired"].(json.Array)[0].(json.String), "MSFT_texture_dds")
	texture := root["textures"].(json.Array)[1].(json.Object)
	testing.expect_value(test, texture["extensions"].(json.Object)["MSFT_texture_dds"].(json.Object)["source"].(json.Float), 1)
	_, has_plain_source := texture["source"]
	testing.expect(test, !has_plain_source)

	variants := root["extensions"].(json.Object)["KHR_materials_variants"].(json.Object)["variants"].(json.Array)
	testing.expect_value(test, variants[1].(json.Object)["name"].(json.String), "wet")
	primitive := root["meshes"].(json.Array)[0].(json.Object)["primitives"].(json.Array)[0].(json.Object)
	mappings := primitive["extensions"].(json.Object)["KHR_materials_variants"].(json.Object)["mappings"].(json.Array)
	testing.expect_value(test, len(mappings), 2)
	testing.expect_value(test, mappings[1].(json.Object)["material"].(json.Float), 1)
	testing.expect_value(test, len(mappings[0].(json.Object)["variants"].(json.Array)), 1)

	nodes := root["nodes"].(json.Array)
	attributes := nodes[1].(json.Object)["extensions"].(json.Object)["EXT_mesh_gpu_instancing"].(json.Object)["attributes"].(json.Object)
	testing.expect_value(test, len(attributes), 3)
	_, has_rotation := attributes["ROTATION"]
	testing.expect(test, has_rotation)
	visibility := nodes[2].(json.Object)["extensions"].(json.Object)["KHR_node_visibility"].(json.Object)
	testing.expect_value(test, visibility["visible"].(json.Boolean), false)
	_, first_has_extensions := nodes[0].(json.Object)["extensions"]
	testing.expect(test, !first_has_extensions)
}

@(test)
glb_floats_read_back_exactly :: proc(test: ^testing.T) {
	context.allocator = context.temp_allocator
	defer free_all(context.temp_allocator)
	data, _ := gltf.encode_glb(sample_scene())
	position := parse_json(test, data)["accessors"].(json.Array)[0].(json.Object)
	lowest := position["min"].(json.Array)
	testing.expect_value(test, f32(lowest[0].(json.Float)), f32(0.1))
	testing.expect_value(test, f32(position["max"].(json.Array)[2].(json.Float)), f32(-1e-7))
}

// A triangle with a dry and a wet material, drawn as two instances, and a hidden broken copy.
@(private = "file")
sample_scene :: proc() -> ^gltf.Gltf {
	scene := new(gltf.Gltf)
	dry := gltf.add_dds_texture(scene, "../textures/track-10_o/dry/road.dds")
	wet := gltf.add_dds_texture(scene, "../textures/track-10_o/wet/road.dds")
	for texture, index in ([]int{dry, wet}) {
		material: gltf.Material
		material.name = index == 0 ? "road" : "road wet"
		material.pbrMetallicRoughness.baseColorTexture = gltf.Texture_Info{index = texture}
		append(&scene.materials, material)
	}
	positions := [][3]f32{{0.1, 0, -1e-7}, {1, 0, -2}, {0.5, 1, -1}}
	primitive := gltf.Primitive{material = 0}
	primitive.attributes = make(map[string]int)
	primitive.attributes["POSITION"] = gltf.add_positions(scene, positions)
	primitive.attributes["TEXCOORD_0"] = gltf.add_accessor(scene, [][2]f32{{0, 0}, {1, 0}, {0.5, 1}}, "VEC2", gltf.ARRAY_BUFFER)
	primitive.indices = gltf.add_accessor(scene, []u16{0, 1, 2}, "SCALAR", gltf.ELEMENT_ARRAY_BUFFER)
	dry_variant, wet_variant := gltf.add_variant(scene, "dry"), gltf.add_variant(scene, "wet")
	gltf.map_variant(scene, &primitive, dry_variant, 0)
	gltf.map_variant(scene, &primitive, wet_variant, 1)
	mesh: gltf.Mesh
	append(&mesh.primitives, primitive)
	append(&scene.meshes, mesh)

	append(&scene.nodes, gltf.Node{name = "stage", children = make([dynamic]int)}, gltf.Node{name = "road", mesh = 0}, gltf.Node{name = "road_broken", mesh = 0})
	append(&scene.nodes[0].children, 1, 2)
	gltf.add_instances(scene, 1, {{0, 0, 0}, {5, 0, 0}}, {{0, 0, 0, 1}, {0, 0, 0, 1}}, {{1, 1, 1}, {1, 1, 1}})
	gltf.hide_node(scene, 2)
	append(&scene.scenes, gltf.Scene{})
	append(&scene.scenes[0].nodes, 0)
	return scene
}

@(private = "file")
parse_json :: proc(test: ^testing.T, data: []u8) -> json.Object {
	json_bytes := int(endian.unchecked_get_u32le(data[12:]))
	value, error := json.parse(data[20:][:json_bytes])
	testing.expect(test, error == nil)
	return value.(json.Object)
}
