package main

import "core:encoding/json"
import "core:fmt"
import "core:strings"
import "gltf"

// What the stage and car exports share while they build one glb.
Glb_Builder :: struct {
	scene:      gltf.Gltf,
	to_output:  string, // from the glb's folder up to the output folder: "../../"
	textures:   map[string]int, // texture path -> glTF texture
	materials:  map[string]int, // material key, printed -> glTF material
	conditions: []Condition, // one variant each, in this order
	names:      map[string]int, // node names used, for unique ones
}

glb_builder :: proc(to_output: string, conditions: []Condition) -> (builder: Glb_Builder) {
	builder.to_output = to_output
	builder.textures = make(map[string]int, context.temp_allocator)
	builder.materials = make(map[string]int, context.temp_allocator)
	builder.names = make(map[string]int, context.temp_allocator)
	builder.conditions = conditions
	for condition in conditions do gltf.add_variant(&builder.scene, variant_name(condition))
	return
}

add_node :: proc(builder: ^Glb_Builder, name: string) -> int {
	append(&builder.scene.nodes, gltf.Node{name = unique_name(&builder.names, name)})
	return len(builder.scene.nodes) - 1
}

texture_index :: proc(builder: ^Glb_Builder, path: string) -> int {
	if texture, made := builder.textures[path]; made do return texture
	texture := gltf.add_dds_texture(&builder.scene, fmt.tprintf("%stextures/%s", builder.to_output, path))
	builder.textures[path] = texture
	return texture
}

// Corners reversed: the game's front faces turn round in glTF's mirrored frame.
add_triangles :: proc(builder: ^Glb_Builder, triangles: [][3]u16) -> int {
	indices := make([]u16, 3 * len(triangles), context.temp_allocator)
	for triangle, index in triangles do indices[3 * index], indices[3 * index + 1], indices[3 * index + 2] = triangle[0], triangle[2], triangle[1]
	return gltf.add_accessor(&builder.scene, indices, "SCALAR", gltf.ELEMENT_ARRAY_BUFFER)
}

// The game's render space (Y up, left handed, a car's front at -z) to glTF's: z turns round.
render_to_gltf :: proc(vector: [3]f32) -> [3]f32 {
	return {vector.x, vector.y, -vector.z}
}

// A row vector transform (translation in the last row) as glTF's column major matrix, mirrored in z on both
// sides so the mirrored mesh lands where the game drew it.
gltf_transform :: proc(rows: [4][4]f32) -> (columns: [16]f32) {
	signs := [4]f32{1, 1, -1, 1}
	for row in 0 ..< 4 do for column in 0 ..< 4 do columns[4 * row + column] = rows[row][column] * signs[row] * signs[column] + 0 // + 0: no -0 from the mirror
	return
}

variant_name :: proc(condition: Condition) -> string {
	return strings.to_lower(fmt.tprintf("%v_%v", condition.wetness, condition.wear), context.temp_allocator)
}

rbr_extras :: proc(key: string, value: json.Value) -> json.Object {
	inner := make(json.Object, context.temp_allocator)
	inner[key] = value
	outer := make(json.Object, context.temp_allocator)
	outer["rbr"] = inner
	return outer
}

vector_value :: proc(vector: [$N]f32) -> json.Value {
	array := make(json.Array, N, context.temp_allocator)
	for value, index in vector do array[index] = json.Float(value)
	return array
}

// A name not used before in this file: the second "RIVER" is "RIVER_2".
unique_name :: proc(used: ^map[string]int, name: string) -> string {
	used[name] += 1
	count := used[name]
	return count == 1 ? name : fmt.tprintf("%s_%d", name, count)
}
