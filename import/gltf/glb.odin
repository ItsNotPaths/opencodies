// glTF 2.0 binary writer: build a Gltf with the add_* procs, then encode_glb. Metres, Y up, right handed.
// The same Gltf gives the same bytes.
// (hole glb-writer :tags asset :sev unchecked) lifted from openwavu src/gltf/glb.odin, its own extensions left there; adds MSFT_texture_dds, KHR_materials_variants, EXT_mesh_gpu_instancing, KHR_node_visibility.
package gltf

import "base:intrinsics"
import "base:runtime"
import "core:encoding/endian"
import "core:encoding/json"
import "core:io"
import "core:slice"
import "core:strconv"

FLOAT :: 5126
UNSIGNED_BYTE :: 5121
UNSIGNED_SHORT :: 5123
UNSIGNED_INT :: 5125
ARRAY_BUFFER :: 34962
ELEMENT_ARRAY_BUFFER :: 34963

DDS_EXTENSION :: "MSFT_texture_dds"
VARIANTS_EXTENSION :: "KHR_materials_variants"
INSTANCING_EXTENSION :: "EXT_mesh_gpu_instancing"
VISIBILITY_EXTENSION :: "KHR_node_visibility"
SPECULAR_EXTENSION :: "KHR_materials_specular"

Gltf :: struct {
	asset:              struct {
		version, generator: string,
	},
	scene:              Maybe(int) `json:",omitempty"`, // encode_glb sets it when there are scenes
	scenes:             [dynamic]Scene `json:",omitempty"`,
	nodes:              [dynamic]Node `json:",omitempty"`,
	meshes:             [dynamic]Mesh `json:",omitempty"`,
	materials:          [dynamic]Material `json:",omitempty"`,
	textures:           [dynamic]Texture `json:",omitempty"`,
	images:             [dynamic]Image `json:",omitempty"`,
	accessors:          [dynamic]Accessor `json:",omitempty"`,
	bufferViews:        [dynamic]Buffer_View `json:",omitempty"`,
	buffers:            [dynamic]Buffer `json:",omitempty"`,
	animations:         [dynamic]Animation `json:",omitempty"`,
	extensionsUsed:     [dynamic]string `json:",omitempty"`,
	extensionsRequired: [dynamic]string `json:",omitempty"`,
	extensions:         Maybe(Gltf_Extensions) `json:",omitempty"`,
	binary:             [dynamic]u8 `json:"-"`,
}

Gltf_Extensions :: struct {
	variants: Maybe(Variants) `json:"KHR_materials_variants,omitempty"`,
}
// Texture sets (RBR's dry, damp, wet): a variant swaps the material of the primitives that map it.
Variants :: struct {
	variants: [dynamic]Variant,
}
Variant :: struct {
	name: string,
}

Scene :: struct {
	nodes: [dynamic]int,
}
Node :: struct {
	name:        string `json:",omitempty"`,
	children:    [dynamic]int `json:",omitempty"`,
	mesh:        Maybe(int) `json:",omitempty"`,
	transform:   Maybe([16]f32) `json:"matrix,omitempty"`, // column major; instead of translation, rotation and scale
	translation: Maybe([3]f32) `json:",omitempty"`,
	rotation:    Maybe([4]f32) `json:",omitempty"`, // quaternion x y z w
	scale:       Maybe([3]f32) `json:",omitempty"`,
	extensions:  Maybe(Node_Extensions) `json:",omitempty"`,
	extras:      json.Object `json:",omitempty"`, // game data the standard has no field for, under the game's name
}
Node_Extensions :: struct {
	instancing: Maybe(Instancing) `json:"EXT_mesh_gpu_instancing,omitempty"`,
	visibility: Maybe(Visibility) `json:"KHR_node_visibility,omitempty"`,
}
// Accessors of TRANSLATION, ROTATION and SCALE, one element per copy of the node's mesh.
Instancing :: struct {
	attributes: map[string]int,
}
Visibility :: struct {
	visible: bool,
}

Mesh :: struct {
	name:       string `json:",omitempty"`,
	primitives: [dynamic]Primitive,
}
// Triangles, unless mode says otherwise.
Primitive :: struct {
	mode:       Maybe(int) `json:",omitempty"`, // TRIANGLES (4) when none: POINTS 0, LINES 1, LINE_LOOP 2, LINE_STRIP 3
	attributes: map[string]int,
	indices:    Maybe(int) `json:",omitempty"`,
	material:   Maybe(int) `json:",omitempty"`,
	targets:    [dynamic]map[string]int `json:",omitempty"`, // morph targets: attribute name -> accessor of deltas
	extensions: Maybe(Primitive_Extensions) `json:",omitempty"`,
	extras:     json.Object `json:",omitempty"`,
}
Primitive_Extensions :: struct {
	variants: Maybe(Variant_Mappings) `json:"KHR_materials_variants,omitempty"`,
}
Variant_Mappings :: struct {
	mappings: [dynamic]Variant_Mapping,
}
Variant_Mapping :: struct {
	material: int,
	variants: [dynamic]int,
}

Material :: struct {
	name:                 string `json:",omitempty"`,
	pbrMetallicRoughness: struct {
		baseColorFactor:  Maybe([4]f32) `json:",omitempty"`, // linear rgba; white when none
		baseColorTexture: Maybe(Texture_Info) `json:",omitempty"`,
		metallicFactor:   f32,
	},
	occlusionTexture:     Maybe(Texture_Info) `json:",omitempty"`,
	alphaMode:            Maybe(string) `json:",omitempty"`, // OPAQUE when none, else MASK or BLEND
	alphaCutoff:          Maybe(f32) `json:",omitempty"`, // 0.5 when none
	doubleSided:          bool,
	extensions:           Maybe(Material_Extensions) `json:",omitempty"`,
	extras:               json.Object `json:",omitempty"`,
}
Material_Extensions :: struct {
	specular: Maybe(Specular) `json:"KHR_materials_specular,omitempty"`,
}
Specular :: struct {
	specularColorTexture: Maybe(Texture_Info) `json:",omitempty"`,
}
Texture_Info :: struct {
	index:    int,
	texCoord: int `json:",omitempty"`, // the TEXCOORD_n set; 0 is the default
}
// A DDS image comes through MSFT_texture_dds, never as the plain source.
Texture :: struct {
	extensions: Texture_Extensions,
}
Texture_Extensions :: struct {
	dds: Texture_Source `json:"MSFT_texture_dds"`,
}
Texture_Source :: struct {
	source: int,
}
Image :: struct {
	uri: string, // relative to the glb
}

// A node's property over time; a CUBICSPLINE sampler's output holds each key's in tangent, value and out tangent.
Animation :: struct {
	name:     string `json:",omitempty"`,
	channels: [dynamic]Channel,
	samplers: [dynamic]Sampler,
}
Channel :: struct {
	sampler: int,
	target:  struct {
		node: int,
		path: string, // translation, rotation, scale or weights
	},
}
Sampler :: struct {
	input:         int, // the keys' times, rising
	output:        int,
	interpolation: string, // LINEAR, STEP or CUBICSPLINE
}

Accessor :: struct {
	bufferView:    int,
	componentType: int,
	normalized:    bool `json:",omitempty"`,
	count:         int,
	type:          string,
	min:           []f64 `json:",omitempty"`, // f64: the JSON then reads back to the exact f32
	max:           []f64 `json:",omitempty"`,
}
Buffer_View :: struct {
	buffer:     int,
	byteOffset: int,
	byteLength: int,
	target:     Maybe(int) `json:",omitempty"`,
}
Buffer :: struct {
	byteLength: int,
}

// JSON floats in the shortest form that reads back exactly; json.marshal prints fixed point.
@(init, private = "file")
register_float_marshalers :: proc "contextless" () {
	context = runtime.default_context()
	json.set_user_marshalers(new(map[typeid]json.User_Marshaler))
	json.register_user_marshaler(f32, write_float)
	json.register_user_marshaler(f64, write_float)
}

@(private = "file")
write_float :: proc(writer: io.Writer, value: any, _: ^json.Marshal_Options) -> json.Marshal_Error {
	buffer: [32]u8
	text: string
	switch number in value {
	case f32:
		text = strconv.write_float(buffer[:], f64(number), 'g', -1, 32)
	case f64:
		text = strconv.write_float(buffer[:], number, 'g', -1, 64)
	}
	if text[0] == '+' do text = text[1:]
	_, error := io.write_string(writer, text)
	return error
}

use_extension :: proc(gltf: ^Gltf, name: string) {
	if !slice.contains(gltf.extensionsUsed[:], name) do append(&gltf.extensionsUsed, name)
}

// Appends data to the binary chunk, 4 byte aligned. Returns the buffer view index.
add_view :: proc(gltf: ^Gltf, data: []u8, target: Maybe(int) = nil) -> int {
	for len(gltf.binary) % 4 != 0 do append(&gltf.binary, 0)
	append(&gltf.bufferViews, Buffer_View{byteOffset = len(gltf.binary), byteLength = len(data), target = target})
	append(&gltf.binary, ..data)
	return len(gltf.bufferViews) - 1
}

// One accessor over a new buffer view. T is f32, u8, u16, u32 or a fixed array of them; type is SCALAR, VEC2..4.
add_accessor :: proc(gltf: ^Gltf, data: []$T, type: string, target: Maybe(int) = nil, normalized := false) -> int {
	view := add_view(gltf, slice.to_bytes(data), target)
	append(&gltf.accessors, Accessor{bufferView = view, componentType = component_type(T), normalized = normalized, count = len(data), type = type})
	return len(gltf.accessors) - 1
}

// A POSITION accessor, which glTF requires to carry its bounds.
add_positions :: proc(gltf: ^Gltf, positions: [][3]f32) -> int {
	index := add_accessor(gltf, positions, "VEC3", ARRAY_BUFFER)
	if len(positions) == 0 do return index
	lowest, highest := make([]f64, 3), make([]f64, 3)
	for axis in 0 ..< 3 do lowest[axis], highest[axis] = f64(positions[0][axis]), f64(positions[0][axis])
	for position in positions {
		for axis in 0 ..< 3 {
			lowest[axis] = min(lowest[axis], f64(position[axis]))
			highest[axis] = max(highest[axis], f64(position[axis]))
		}
	}
	gltf.accessors[index].min, gltf.accessors[index].max = lowest, highest
	return index
}

// One animation of the node's translation: keys at times, values per key (for CUBICSPLINE three per key: in
// tangent, value, out tangent). glTF requires an input accessor to carry its bounds.
add_translation_animation :: proc(gltf: ^Gltf, name: string, node: int, times: []f32, values: [][3]f32, interpolation: string) -> int {
	input := add_accessor(gltf, times, "SCALAR")
	if len(times) > 0 {
		lowest, highest := make([]f64, 1), make([]f64, 1)
		lowest[0], highest[0] = f64(slice.min(times)), f64(slice.max(times))
		gltf.accessors[input].min, gltf.accessors[input].max = lowest, highest
	}
	animation := Animation{name = name}
	append(&animation.samplers, Sampler{input, add_accessor(gltf, values, "VEC3"), interpolation})
	channel := Channel{sampler = 0}
	channel.target.node, channel.target.path = node, "translation"
	append(&animation.channels, channel)
	append(&gltf.animations, animation)
	return len(gltf.animations) - 1
}

// A texture over a DDS file, which no viewer can draw without the extension. uri: relative to the glb.
add_dds_texture :: proc(gltf: ^Gltf, uri: string) -> int {
	use_extension(gltf, DDS_EXTENSION)
	if !slice.contains(gltf.extensionsRequired[:], DDS_EXTENSION) do append(&gltf.extensionsRequired, DDS_EXTENSION)
	append(&gltf.images, Image{uri = uri})
	append(&gltf.textures, Texture{Texture_Extensions{Texture_Source{len(gltf.images) - 1}}})
	return len(gltf.textures) - 1
}

add_variant :: proc(gltf: ^Gltf, name: string) -> int {
	use_extension(gltf, VARIANTS_EXTENSION)
	extensions := gltf.extensions.? or_else {}
	variants := extensions.variants.? or_else {}
	append(&variants.variants, Variant{name})
	extensions.variants = variants
	gltf.extensions = extensions
	return len(variants.variants) - 1
}

// Under the variant, the primitive draws with the material.
map_variant :: proc(gltf: ^Gltf, primitive: ^Primitive, variant, material: int) {
	extensions := primitive.extensions.? or_else {}
	mappings := extensions.variants.? or_else {}
	defer {
		extensions.variants = mappings
		primitive.extensions = extensions
	}
	for &mapping in mappings.mappings {
		if mapping.material != material do continue
		append(&mapping.variants, variant)
		return
	}
	mapping := Variant_Mapping{material = material}
	append(&mapping.variants, variant)
	append(&mappings.mappings, mapping)
}

// The node's mesh drawn once per element, at each translation, rotation (x y z w) and scale.
add_instances :: proc(gltf: ^Gltf, node: int, translations: [][3]f32, rotations: [][4]f32, scales: [][3]f32) {
	use_extension(gltf, INSTANCING_EXTENSION)
	attributes := make(map[string]int)
	attributes["TRANSLATION"] = add_accessor(gltf, translations, "VEC3")
	attributes["ROTATION"] = add_accessor(gltf, rotations, "VEC4")
	attributes["SCALE"] = add_accessor(gltf, scales, "VEC3")
	extensions := gltf.nodes[node].extensions.? or_else {}
	extensions.instancing = Instancing{attributes}
	gltf.nodes[node].extensions = extensions
}

// The node and its children start hidden.
hide_node :: proc(gltf: ^Gltf, node: int) {
	use_extension(gltf, VISIBILITY_EXTENSION)
	extensions := gltf.nodes[node].extensions.? or_else {}
	extensions.visibility = Visibility{visible = false}
	gltf.nodes[node].extensions = extensions
}

// The .glb file: header, JSON chunk padded with spaces, then the binary chunk padded with zeros when there is one.
encode_glb :: proc(gltf: ^Gltf, allocator := context.allocator) -> ([]u8, json.Marshal_Error) {
	gltf.asset = {version = "2.0", generator = "rb-rowser"}
	if len(gltf.scenes) > 0 && gltf.scene == nil do gltf.scene = 0
	for len(gltf.binary) % 4 != 0 do append(&gltf.binary, 0)
	clear(&gltf.buffers)
	if len(gltf.binary) > 0 do append(&gltf.buffers, Buffer{byteLength = len(gltf.binary)})
	text, error := json.marshal(gltf^, {sort_maps_by_key = true}, context.temp_allocator)
	if error != nil do return nil, error
	padding := (4 - len(text) % 4) % 4
	json_bytes := len(text) + padding
	binary_bytes := len(gltf.binary) > 0 ? 8 + len(gltf.binary) : 0

	output := make([]u8, 12 + 8 + json_bytes + binary_bytes, allocator)
	copy(output, "glTF")
	endian.unchecked_put_u32le(output[4:], 2)
	endian.unchecked_put_u32le(output[8:], u32(len(output)))
	endian.unchecked_put_u32le(output[12:], u32(json_bytes))
	copy(output[16:], "JSON")
	copy(output[20:], text)
	slice.fill(output[20 + len(text):][:padding], ' ')
	if binary_bytes > 0 {
		binary := output[20 + json_bytes:]
		endian.unchecked_put_u32le(binary, u32(len(gltf.binary)))
		copy(binary[4:], "BIN\x00")
		copy(binary[8:], gltf.binary[:])
	}
	return output, nil
}

@(private = "file")
component_type :: proc($T: typeid) -> int {
	Element :: type_of(([^]T)(nil)[0][0]) when intrinsics.type_is_array(T) else T
	when Element == f32 do return FLOAT
	else when Element == u8 do return UNSIGNED_BYTE
	else when Element == u16 do return UNSIGNED_SHORT
	else when Element == u32 do return UNSIGNED_INT
	else do #panic("unsupported accessor element")
}
