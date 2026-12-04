package main

import "base:runtime"
import "core:encoding/ini"
import "core:encoding/json"
import "core:fmt"
import "core:math/linalg"
import "core:os"
import "core:strings"
import "gltf"

// What the game builds of a node's mesh, by the node's name.
@(private = "file")
Mesh_Use :: enum {
	Exterior, // drawn in the chase view
	Interior, // drawn in the cockpit views
	Surface_Set, // one set of wheels per surface, exterior; the game builds the stage's
	Not_Built,
}

@(private = "file")
Car_Sources :: struct {
	car:      string, // the exported textures/<car>/ folder's name
	textures: string, // the exported textures/ folder
	nodes:    ini.Map, // <car>.ini, one section per node
	shaders:  ini.Map, // <car>_shaders.ini, one section per material
}

// (hole car-model-export :tags asset :sev unchecked :needs (glb-writer)) Cars/<car>/<car>.sgc to cars/<car>/model.glb: the car's node tree in its bind pose under a root `car`, game node names, meshes as the game builds them, extras.rbr.view exterior or interior with the interior hidden, every surface's wheel set hidden with extras.rbr.surface, switched lights with extras.rbr.switch_box and predicate (the lit ones hidden). The ghost car is not exported.
export_car_models :: proc(game_directory, output_directory: string) -> Export_Error {
	cars := CARS
	for folder, index in CAR_FOLDERS {
		car := cars[index]
		stem, found := car_model_stem(game_directory, folder)
		if !found do return car_model_problem(car, "sgc", .Missing)
		runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
		context.allocator = context.temp_allocator // the glTF builder's arrays go with the car
		export_car_model(stem, car, output_directory) or_return
	}
	return .None
}

// Cars/<folder>/<name> of the folder's .sgc, without the extension.
car_model_stem :: proc(game_directory, folder: string) -> (stem: string, found: bool) {
	files := path_join(game_directory, "Cars", folder)
	entries, error := os.read_all_directory_by_path(files, context.temp_allocator)
	if error != nil do return "", false
	for entry in entries {
		if !strings.has_suffix(strings.to_lower(entry.name, context.temp_allocator), ".sgc") do continue
		return path_join(files, entry.name[:len(entry.name) - len(".sgc")]), true
	}
	return "", false
}

// The nodes of Cars/<folder>/*.sgc.
read_car_model_nodes :: proc(game_directory, folder: string) -> (nodes: []Car_Node, problem: string) {
	stem, found := car_model_stem(game_directory, folder)
	if !found do return nil, "no .sgc"
	data, read_error := read_file_capped(fmt.tprintf("%s.sgc", stem), CAR_MODEL_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return nil, fmt.tprintf("sgc: %v", read_error)
	nodes_read, error := read_car_model(data, context.temp_allocator)
	if error != .None do return nil, fmt.tprintf("sgc: %v", error)
	return nodes_read, ""
}

@(private = "file")
export_car_model :: proc(stem_path, car, output_directory: string) -> Export_Error {
	data, read_error := read_file_capped(fmt.tprintf("%s.sgc", stem_path), CAR_MODEL_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return car_model_problem(car, "sgc", read_error)
	nodes, error := read_car_model(data, context.temp_allocator)
	if error != .None do return car_model_problem(car, "sgc", error)
	sources := Car_Sources{car = car, textures = path_join(output_directory, "textures")}
	sources.nodes = read_ini_capped(fmt.tprintf("%s.ini", stem_path)) or_return
	sources.shaders = read_ini_capped(fmt.tprintf("%s_shaders.ini", stem_path)) or_return

	builder := glb_builder("../../", nil)
	// (hole car-model-pose :tags asset :sev missing-system :needs (car-model-export)) `car` is the vehicle frame; a host places it at the sim's pose times a move by minus the surface's centre-of-gravity, as the game did. The local demo drives the wheels (hub, carrier, spin) and the hub carriers (a half turn more on the right); the link parts that aim at their Point_ dummies, the steering wheel, wipers, and the hinged and mounted parts still sit in their bind pose, and no node carries docs/scene.md's driven names.
	root := add_node(&builder, "car")
	made := make(map[u32]int, context.temp_allocator) // node identifier -> glTF node
	mirrored := make(map[u32]bool, context.temp_allocator) // node identifier -> its transforms down from the root mirror it
	for node in nodes {
		parent, has_parent := node.parent.?
		if !has_parent {
			// the car's root is the vehicle frame: its own move in the file never reached the screen
			if node.name == "parent" do made[node.identifier] = root
			continue // the ghost car, render target planes
		}
		attach_to, attached := made[parent]
		if !attached do continue // under a skipped root
		item := add_node(&builder, node.name)
		made[node.identifier] = item
		mirrored[node.identifier] = mirrored[parent] != (linalg.determinant(linalg.matrix3_from_matrix4(transmute(matrix[4, 4]f32)node.transform)) < 0)
		append(&builder.scene.nodes[attach_to].children, item)
		builder.scene.nodes[item].transform = gltf_transform(node.transform)
		mesh := node.mesh.? or_continue
		use, surface := mesh_use(node.name)
		if use == .Not_Built do continue
		builder.scene.nodes[item].mesh = add_car_mesh(&builder, &sources, node, mesh, mirrored[node.identifier]) or_return
		extras := make(json.Object, context.temp_allocator)
		extras["view"] = json.String(use == .Interior ? "interior" : "exterior")
		if use == .Interior do gltf.hide_node(&builder.scene, item)
		if use == .Surface_Set {
			extras["surface"] = json.String(surface)
			gltf.hide_node(&builder.scene, item)
		}
		switched, _ := ini_value(sources.nodes, node.name, "Switch")
		box, has_box := ini_value(sources.nodes, node.name, "SwitchBox")
		predicate, has_predicate := ini_value(sources.nodes, node.name, "Predicate")
		if switched == "true" && has_box && has_predicate {
			extras["switch_box"] = json.String(box)
			extras["predicate"] = json.String(predicate)
			if predicate == "on" do gltf.hide_node(&builder.scene, item)
		}
		builder.scene.nodes[item].extras = make(json.Object, context.temp_allocator)
		builder.scene.nodes[item].extras["rbr"] = extras
	}
	append(&builder.scene.scenes, gltf.Scene{})
	append(&builder.scene.scenes[0].nodes, root)
	folder := path_join(output_directory, "cars", car)
	if !make_folder(folder) do return .Write_Failed
	return write_glb(path_join(folder, "model.glb"), &builder.scene)
}

// The game's rule, first match wins, case ignored: wheel sets per surface word; mudflaps; e_ and pc meshes; i_
// meshes but the interior wing, bumpers and front side windows; nothing else (d_, ghost_, k_, planes, pc_e_premove).
// The game draws i_ meshes only in the cockpit views and the rest only in the chase view.
@(private = "file")
mesh_use :: proc(name: string) -> (use: Mesh_Use, surface: string) {
	lower := strings.to_lower(name, context.temp_allocator)
	if lower == "pc_e_premove" do return .Not_Built, ""
	if strings.contains(lower, "sparewheel") || strings.contains(lower, "_wheel_") {
		for word in SURFACES do if strings.contains(lower, word) do return .Surface_Set, word
		return .Not_Built, ""
	}
	if strings.contains(lower, "mudflap") do return .Exterior, ""
	if strings.has_prefix(lower, "e_") || strings.has_prefix(lower, "pc") do return .Exterior, ""
	if strings.has_prefix(lower, "i_") {
		for skipped in ([?]string{"i_wing", "i_bumper", "i_window_lf", "i_window_rf"}) do if strings.contains(lower, skipped) do return .Not_Built, ""
		return .Interior, ""
	}
	return .Not_Built, ""
}

// The node's object offset baked into its vertices, then mirrored into glTF's frame; a primitive per face block.
// The game's files store a mirrored node's triangles turned round, as Direct3D does not turn them for a mirroring
// transform; glTF does, so they are turned back.
@(private = "file")
add_car_mesh :: proc(builder: ^Glb_Builder, sources: ^Car_Sources, node: Car_Node, mesh: Car_Mesh, mirrored: bool) -> (index: int, error: Export_Error) {
	columns := transmute(matrix[4, 4]f32)node.object_offset // the rows read as a column major matrix: the column vector form
	turn := linalg.matrix3_from_matrix4(columns)
	normal_turn := linalg.inverse_transpose(turn)
	positions := make([][3]f32, len(mesh.positions), context.temp_allocator)
	normals := make([][3]f32, len(mesh.normals), context.temp_allocator)
	for position, slot in mesh.positions do positions[slot] = render_to_gltf((columns * [4]f32{position.x, position.y, position.z, 1}).xyz)
	for normal, slot in mesh.normals do normals[slot] = render_to_gltf(linalg.normalize(normal_turn * normal))
	attributes := make(map[string]int, context.temp_allocator)
	attributes["POSITION"] = gltf.add_positions(&builder.scene, positions)
	attributes["NORMAL"] = gltf.add_accessor(&builder.scene, normals, "VEC3", gltf.ARRAY_BUFFER)
	if uvs, has := mesh.uvs.?; has do attributes["TEXCOORD_0"] = gltf.add_accessor(&builder.scene, uvs, "VEC2", gltf.ARRAY_BUFFER)
	targets: [dynamic]map[string]int
	// (hole car-model-damage :tags asset :sev missing-system :needs (car-model-export)) dents export as docs/scene.md says; not yet: what the game shows when parts come loose or off (doors, bonnet, bumpers, lights, wheels; RE running), the material side of the per vertex damage amount the game handed its shaders (the same min(1, ...) as the move; guess: a paint scrape mask, reader unknown), and the ACCENT i_door_b, i_bumper_b and XSARA i_window_lb, i_window_rb vectors that throw vertices kilometres at full damage (kept as data until a game run shows what the game drew)
	if dent, has := mesh.dent.?; has {
		moves := make([][3]f32, len(dent.moves), context.temp_allocator)
		for move, slot in dent.moves do moves[slot] = render_to_gltf(turn * move)
		target := make(map[string]int, context.temp_allocator)
		target["POSITION"] = gltf.add_positions(&builder.scene, moves)
		append(&targets, target)
		attributes["_DENT_ZONES"] = gltf.add_accessor(&builder.scene, dent.zones, "VEC4", gltf.ARRAY_BUFFER)
		attributes["_DENT_WEIGHTS"] = gltf.add_accessor(&builder.scene, dent.weights, "VEC4", gltf.ARRAY_BUFFER)
	}

	result := gltf.Mesh{name = node.name}
	for block, number in mesh.blocks {
		if block.triangle_count == 0 do continue
		triangles := mesh.triangles[block.first_triangle:][:block.triangle_count]
		if mirrored {
			swapped := make([][3]u16, len(triangles), context.temp_allocator)
			for triangle, slot in triangles do swapped[slot] = {triangle[0], triangle[2], triangle[1]}
			triangles = swapped
		}
		primitive := gltf.Primitive {
			attributes = attributes,
			indices    = add_triangles(builder, triangles),
			targets    = targets,
		}
		primitive.material = car_material(builder, sources, node.name, number, block.material) or_return
		append(&result.primitives, primitive)
	}
	append(&builder.scene.meshes, result)
	return len(builder.scene.meshes) - 1, .None
}

// <car>.ini names each face block's shader; <car>_shaders.ini names the material's texture and whether it has an
// opacity map. A block named for no material, or a material with no texture, draws untextured.
@(private = "file")
car_material :: proc(builder: ^Glb_Builder, sources: ^Car_Sources, node_name: string, number: int, material_name: string) -> (index: Maybe(int), error: Export_Error) {
	shader, has_shader := ini_value(sources.nodes, node_name, fmt.tprintf("FaceBlock%d_Shader", number))
	key := fmt.tprintf("%s|%v|%s", material_name, has_shader, shader)
	if made, has := builder.materials[key]; has do return made, .None

	material := gltf.Material {
		name = material_name,
	}
	material.pbrMetallicRoughness.metallicFactor = 0
	if file, has := ini_value(sources.shaders, fmt.tprintf("%s_diffuse_bitmap", material_name), "Filename"); has {
		path := fmt.tprintf("%s/%s", sources.car, strings.to_lower(file, context.temp_allocator))
		if !os.exists(path_join(sources.textures, path)) do return nil, car_model_problem(sources.car, path, .Missing)
		material.pbrMetallicRoughness.baseColorTexture = gltf.Texture_Info{texture_index(builder, path), 0}
	}
	if fmt.tprintf("%s_opacity_bitmap", material_name) in sources.shaders do material.alphaMode = "BLEND"
	if has_shader do material.extras = rbr_extras("shader", json.String(shader))
	append(&builder.scene.materials, material)
	builder.materials[key] = len(builder.scene.materials) - 1
	return len(builder.scene.materials) - 1, .None
}

// A key of a section; a missing section has no keys.
@(private = "file")
ini_value :: proc(sections: ini.Map, section, key: string) -> (string, bool) {
	values, has_section := sections[section]
	if !has_section do return "", false
	value, has := values[key]
	return value, has && value != ""
}

@(private = "file")
read_ini_capped :: proc(path: string) -> (ini.Map, Export_Error) {
	text, read_error := read_file_capped(path, CAR_MODEL_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return nil, car_model_problem(path, "ini", read_error)
	sections, error := ini.load_map_from_string(string(text), context.temp_allocator)
	if error != nil do return nil, car_model_problem(path, "ini", .Too_Large)
	return sections, .None
}

@(private = "file")
car_model_problem :: proc(car, file: string, error: Read_Error) -> Export_Error {
	fmt.eprintfln("%s: %s: %v", car, file, error)
	return .Bad_Input
}
