package main

import "base:runtime"
import "core:encoding/ini"
import "core:encoding/json"
import "core:fmt"
import "core:math/linalg"
import "core:os"
import "core:strings"
import "../sim"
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
	// (hole car-model-pose :tags asset :sev missing-system :needs (car-model-export)) `car` is the vehicle frame; a host places it at the sim's pose times a move by minus the surface's centre-of-gravity, as the game did. The local demo drives the wheels (hub, carrier, spin), the hub carriers (a half turn more on the right), the link parts (turned from their bind pose to point at their Point_ dummies, the roll held by a body axis; the game's own cross product order is unread) and the hinged and mounted parts; the steering wheel and wipers still sit in their bind pose, and no node carries docs/scene.md's driven names.
	root := add_node(&builder, "car")
	if !os.exists(path_join(sources.textures, CRACK_TEXTURE)) do return car_model_problem(car, CRACK_TEXTURE, .Missing)
	car_extras := make(json.Object, context.temp_allocator)
	car_extras["dirt_colour"] = vector_value(DIRT_COLOUR)
	car_extras["crack_texture"] = json.Float(texture_index(&builder, CRACK_TEXTURE))
	builder.scene.nodes[root].extras = make(json.Object, context.temp_allocator)
	builder.scene.nodes[root].extras["rbr"] = car_extras
	centres := window_centres(nodes)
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
		crack: Maybe(Crack_Frame)
		if window, is_window := window_of(node.name).?; is_window do crack = Crack_Frame{window, centres[window].? or_else {}}
		builder.scene.nodes[item].mesh = add_car_mesh(&builder, &sources, node, mesh, mirrored[node.identifier], crack) or_return
		extras := make(json.Object, context.temp_allocator)
		if frame, has := crack.?; has do extras["window"] = json.String(strings.to_lower(fmt.tprint(frame.window), context.temp_allocator))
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
add_car_mesh :: proc(builder: ^Glb_Builder, sources: ^Car_Sources, node: Car_Node, mesh: Car_Mesh, mirrored: bool, crack: Maybe(Crack_Frame)) -> (index: int, error: Export_Error) {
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
	if frame, has := crack.?; has {
		left, right := crack_uvs(mesh.positions, frame)
		attributes["_CRACK_UV_LEFT"] = gltf.add_accessor(&builder.scene, left, "VEC2", gltf.ARRAY_BUFFER)
		attributes["_CRACK_UV_RIGHT"] = gltf.add_accessor(&builder.scene, right, "VEC2", gltf.ARRAY_BUFFER)
	}
	targets: [dynamic]map[string]int
	// (hole car-model-damage :tags asset :sev missing-system :needs (car-model-export)) dents, scrape and dirt masks, cracks and the part nodes export as docs/scene.md says; not yet: the dirt colour (the game never set the one it drew with), and the ACCENT i_door_b, i_bumper_b and XSARA i_window_lb, i_window_rb vectors that throw vertices kilometres at full damage (kept as data until a game run shows what the game drew)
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
	if has_shader {
		material.extras = rbr_extras("shader", json.String(shader))
		extras := material.extras["rbr"].(json.Object)
		scrape, dirt := shader_masks(shader)
		if name, has := scrape.?; has do extras["scrape_texture"] = json.Float(named_texture(builder, sources, name) or_return)
		if name, has := dirt.?; has do extras["dirt_texture"] = json.Float(named_texture(builder, sources, name) or_return)
		material.extras["rbr"] = extras
	}
	append(&builder.scene.materials, material)
	builder.materials[key] = len(builder.scene.materials) - 1
	return len(builder.scene.materials) - 1, .None
}

// The game's cracked glass, drawn over a cracked window as a second layer.
@(private = "file")
CRACK_TEXTURE :: "common/ws_broken.dds"

// The game's window slots for cracks: each window's exterior and interior glass.
@(private = "file")
WINDOW_MESHES := [sim.Window][2]string {
	.Windscreen  = {"e_window_f", "i_window_f"},
	.Right_Front = {"e_window_rf", "i_window_rf"},
	.Right_Back  = {"e_window_rb", "i_window_rb"},
	.Left_Front  = {"e_window_lf", "i_window_lf"},
	.Left_Back   = {"e_window_lb", "i_window_lb"},
	.Rear        = {"e_window_b", "i_window_b"},
}

@(private = "file")
window_of :: proc(name: string) -> Maybe(sim.Window) {
	lower := strings.to_lower(name, context.temp_allocator)
	for meshes, window in WINDOW_MESHES do if lower == meshes[0] || lower == meshes[1] do return window
	return nil
}

@(private = "file")
Crack_Frame :: struct {
	window: sim.Window,
	centre: [3]f32, // render space, the file's vertices
}

// Each window's centre, the mean of the file vertices of the first of its meshes the file holds, as the game took it.
@(private = "file")
window_centres :: proc(nodes: []Car_Node) -> (centres: [sim.Window]Maybe([3]f32)) {
	for node in nodes {
		mesh := node.mesh.? or_continue
		window := window_of(node.name).? or_continue
		if _, has := centres[window].?; has || len(mesh.positions) == 0 do continue
		sum: [3]f32
		for position in mesh.positions do sum += position
		centres[window] = sum / f32(len(mesh.positions))
	}
	return
}

@(private = "file")
CRACK_ACROSS :: 0.6 // of the crack texture's width per metre across the car (windscreen, rear window)
@(private = "file")
CRACK_ALONG :: 0.8 // per metre along the car (side windows)
@(private = "file")
CRACK_HEIGHT :: 2.0 // of its height per metre up
@(private = "file")
CRACK_HALF_CENTRES :: [sim.Crack_Half]f32 {
	.Left  = 0.375,
	.Right = 0.625,
}

// The game's crack uvs for each half of the texture, from a window's file vertices about its centre. The windscreen
// and the rear window spread across the car, each half held to its side of the middle; the side windows spread along
// it. The game mirrored the windscreen's and rear window's u at random per car; a host may do the same.
@(private = "file")
crack_uvs :: proc(positions: [][3]f32, frame: Crack_Frame) -> (left, right: [][2]f32) {
	left = make([][2]f32, len(positions), context.temp_allocator)
	right = make([][2]f32, len(positions), context.temp_allocator)
	across := frame.window == .Windscreen || frame.window == .Rear
	for position, slot in positions {
		offset := position - frame.centre
		v := 0.5 - offset.y * CRACK_HEIGHT
		spread := across ? offset.x * CRACK_ACROSS : offset.z * CRACK_ALONG
		centres := CRACK_HALF_CENTRES
		left[slot] = {spread + centres[.Left], v}
		right[slot] = {spread + centres[.Right], v}
		if across {
			left[slot].x = min(left[slot].x, 0.5)
			right[slot].x = max(right[slot].x, 0.5)
		}
	}
	return
}

// The game's default dirt brown. The colour the original drew dirt with was never set (it read whatever memory held),
// so this stands in until its source is found; a stage's surfaces could pick one later (no mud on snow).
@(private = "file")
DIRT_COLOUR :: [3]f32{69.0 / 255, 57.0 / 255, 35.0 / 255}

// The game's car shaders that blend in a scrape mask where the body is damaged, or a dirt mask, by the friendly
// names <car>_shaders.ini gives their textures. The original scaled only CarPaint's dirt mask by the dirt amount;
// CarTexture and CarTire drew theirs whole from the start, so trim and tyres were muddy on a clean car. Ours scales
// every dirt mask by the amount (docs/scene.md).
@(private = "file")
shader_masks :: proc(shader: string) -> (scrape, dirt: Maybe(string)) {
	switch shader {
	case "CarPaint":
		return "Scrape", "Dirt"
	case "CarPaintInt":
		return "InternalScrape", nil
	case "CarTexture":
		return nil, "Dirt"
	case "CarTire":
		return nil, "TireDirt"
	}
	return nil, nil
}

// The one texture whose section in <car>_shaders.ini carries this friendly name.
@(private = "file")
named_texture :: proc(builder: ^Glb_Builder, sources: ^Car_Sources, friendly_name: string) -> (index: int, error: Export_Error) {
	found: Maybe(string)
	for file, keys in sources.shaders {
		if keys["FriendlyName"] != friendly_name || !strings.has_suffix(strings.to_lower(file, context.temp_allocator), ".dds") do continue
		if _, twice := found.?; twice do return 0, car_model_problem(sources.car, friendly_name, .Bad_Layout)
		found = strings.to_lower(file, context.temp_allocator)
	}
	file, has := found.?
	if !has do return 0, car_model_problem(sources.car, friendly_name, .Missing)
	path := fmt.tprintf("%s/%s", sources.car, file)
	if !os.exists(path_join(sources.textures, path)) do return 0, car_model_problem(sources.car, path, .Missing)
	return texture_index(builder, path), .None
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
