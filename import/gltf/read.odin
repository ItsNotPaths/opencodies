package gltf

import "core:encoding/endian"
import "core:encoding/json"

GLB_MOST_BYTES :: 256 << 20

// What a reader needs of a glb's JSON to find its meshes' data, their textures and where they hang.
Read_Gltf :: struct {
	scene:       Maybe(int), // the one to show; none: the first
	scenes:      []struct {
		nodes: []int,
	},
	nodes:       []Read_Node,
	meshes:      []struct {
		name:       string,
		primitives: []Read_Primitive,
	},
	materials:   []Read_Material,
	textures:    []struct {
		extensions: struct {
			dds: Maybe(struct {
					source: int,
				}) `json:"MSFT_texture_dds"`,
		},
	},
	images:      []struct {
		uri: string,
	},
	accessors:   []struct {
		bufferView:    int,
		byteOffset:    int,
		componentType: int,
		count:         int,
		type:          string,
	},
	bufferViews: []struct {
		buffer:     int,
		byteOffset: int,
		byteLength: int,
		byteStride: int, // 0 when not given: elements packed
	},
	animations:  []struct {
		channels: []struct {
			sampler: int,
			target:  struct {
				node: Maybe(int),
				path: string,
			},
		},
		samplers: []struct {
			input:         int,
			output:        int,
			interpolation: Maybe(string), // LINEAR when none
		},
	},
}

Read_Node :: struct {
	name:        string,
	children:    []int,
	mesh:        Maybe(int),
	transform:   Maybe([16]f32) `json:"matrix"`, // column major; instead of translation, rotation and scale
	translation: Maybe([3]f32),
	rotation:    Maybe([4]f32), // quaternion x y z w
	scale:       Maybe([3]f32),
	extensions:  struct {
		visibility: Maybe(struct {
				visible: bool,
			}) `json:"KHR_node_visibility"`,
	},
	extras:      struct {
		rbr: struct {
			surface:   Maybe(string), // the one wheel set a stage's surface shows
			predicate: Maybe(string), // a switched part's state: "on" shows it when its switch is on
			prop:      Maybe(string), // a level's prop: its body in prop_bodies.forms, its mesh the shape
			route:     Maybe(Read_Route), // a level's road: its translation animation the spline
		},
	},
}

// The timing lines, metres along the route.
Read_Route :: struct {
	start:  Maybe(f32),
	finish: Maybe(f32),
	splits: []f32,
}

Read_Primitive :: struct {
	mode:       Maybe(int), // TRIANGLES (4) when none
	attributes: map[string]int,
	indices:    Maybe(int),
	material:   Maybe(int),
	targets:    []map[string]int, // morph targets: attribute name -> accessor of deltas
}

Read_Material :: struct {
	name:                 string,
	pbrMetallicRoughness: struct {
		baseColorFactor:  Maybe([4]f32), // linear rgba; white when none
		baseColorTexture: Maybe(Read_Texture_Info),
	},
	alphaMode:            Maybe(string), // OPAQUE when none
	alphaCutoff:          Maybe(f32), // 0.5 when none
	doubleSided:          bool,
	extras:               struct {
		rbr: struct {
			blend_texture: Maybe(Read_Texture_Info), // drawn over the base by its alpha times the vertex alpha
		},
	},
}

Read_Texture_Info :: struct {
	index:    int,
	texCoord: int,
}

Read_Error :: enum {
	None,
	Not_Glb,
	Too_Large,
	Bad_Layout, // a chunk, view or accessor past what holds it
	Bad_Json,
	Wrong_Type, // an accessor not of the component type and type asked
}

// The JSON and the binary chunk of a .glb; a glb without a binary chunk gives none.
split_glb :: proc(data: []u8) -> (text: []u8, binary: []u8, error: Read_Error) {
	if len(data) > GLB_MOST_BYTES do return nil, nil, .Too_Large
	if len(data) < 20 || string(data[:4]) != "glTF" || endian.unchecked_get_u32le(data[4:]) != 2 do return nil, nil, .Not_Glb
	if int(endian.unchecked_get_u32le(data[8:])) != len(data) || string(data[16:20]) != "JSON" do return nil, nil, .Bad_Layout
	text_bytes := int(endian.unchecked_get_u32le(data[12:]))
	if text_bytes > len(data) - 20 do return nil, nil, .Bad_Layout
	text = data[20:][:text_bytes]
	rest := data[20 + text_bytes:]
	if len(rest) == 0 do return text, nil, .None
	if len(rest) < 8 || string(rest[4:8]) != "BIN\x00" do return nil, nil, .Bad_Layout
	binary_bytes := int(endian.unchecked_get_u32le(rest))
	if binary_bytes > len(rest) - 8 do return nil, nil, .Bad_Layout
	return text, rest[8:][:binary_bytes], .None
}

read_gltf :: proc(text: []u8, allocator := context.allocator) -> (gltf: Read_Gltf, error: Read_Error) {
	if json.unmarshal(text, &gltf, allocator = allocator) != nil do return {}, .Bad_Json
	return gltf, .None
}

// An accessor's elements, packed, as bytes; it must be of the component type and type asked and lie inside its
// view, the view inside the binary chunk.
accessor_bytes :: proc(gltf: Read_Gltf, binary: []u8, accessor, component_type: int, type: string) -> (data: []u8, count: int, error: Read_Error) {
	if accessor < 0 || accessor >= len(gltf.accessors) do return nil, 0, .Bad_Layout
	source := gltf.accessors[accessor]
	if source.componentType != component_type || source.type != type do return nil, 0, .Wrong_Type
	if source.bufferView < 0 || source.bufferView >= len(gltf.bufferViews) do return nil, 0, .Bad_Layout
	view := gltf.bufferViews[source.bufferView]
	element := component_bytes(component_type) * type_components(type)
	if element == 0 do return nil, 0, .Wrong_Type
	if view.buffer != 0 || view.byteStride != 0 && view.byteStride != element do return nil, 0, .Bad_Layout
	if view.byteOffset < 0 || view.byteLength < 0 || view.byteLength > len(binary) - view.byteOffset do return nil, 0, .Bad_Layout
	if source.byteOffset < 0 || source.count < 0 || source.count > (view.byteLength - source.byteOffset) / element do return nil, 0, .Bad_Layout
	return binary[view.byteOffset + source.byteOffset:][:source.count * element], source.count, .None
}

@(private = "file")
component_bytes :: proc(component_type: int) -> int {
	switch component_type {
	case UNSIGNED_BYTE:
		return 1
	case UNSIGNED_SHORT:
		return 2
	case FLOAT, UNSIGNED_INT:
		return 4
	}
	return 0
}

@(private = "file")
type_components :: proc(type: string) -> int {
	switch type {
	case "SCALAR":
		return 1
	case "VEC2":
		return 2
	case "VEC3":
		return 3
	case "VEC4":
		return 4
	}
	return 0
}
