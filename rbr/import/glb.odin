package main

import "gltf"

write_glb :: proc(path: string, scene: ^gltf.Gltf) -> Export_Error {
	data, error := gltf.encode_glb(scene, context.temp_allocator)
	if error != nil do return .Write_Failed
	return write_file_whole(path, data) ? .None : .Write_Failed
}
