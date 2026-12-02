package main

Glb :: struct {
	json:   []u8,
	binary: []u8,
}

// (hole glb-writer :tags asset :sev missing-system) lift openwavu src/gltf/glb.odin; add MSFT_texture_dds, KHR_materials_variants, EXT_mesh_gpu_instancing, KHR_node_visibility.
write_glb :: proc(path: string, glb: Glb) -> Export_Error {
	return .Not_Built
}
