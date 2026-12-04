package main

import "base:runtime"
import "core:encoding/json"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:strings"
import "../dataset"
import "gltf"

// The wetness and wear a stage starts in; every shipped stage has all its textures in it.
DEFAULT_CONDITION :: Condition{.Dry, .Normal}

Condition :: struct {
	wetness: dataset.Wetness,
	wear:    dataset.Wear,
}

// (hole stage-model-export :tags asset :sev unchecked :needs (glb-writer)) each Maps/<stage>.lbs to stages/<stage>/: block_NNN.glb (ground in three details, foliage), world.glb (far
// landscape, reflections, water, the car's start; puddles and occluders hidden), props/<kind>.glb with
// props.forms, and index.json. Clouds.lbs to sky/clouds.glb. Textures are the exported ones, one material
// variant per wetness and wear the stage has every texture of.
export_stage_models :: proc(game_directory, output_directory: string) -> Export_Error {
	maps := path_join(game_directory, "Maps")
	rename_data, rename_read := read_file_capped(path_join(maps, "TextureFilenameMap.dat"), STAGE_MOST_BYTES, context.temp_allocator)
	if rename_read != .None do return stage_model_problem("TextureFilenameMap.dat", "", rename_read)
	renames, rename_error := read_texture_renames(rename_data, context.temp_allocator)
	if rename_error != .None do return stage_model_problem("TextureFilenameMap.dat", "", rename_error)
	textures := path_join(output_directory, "textures")

	entries, error := os.read_all_directory_by_path(maps, context.temp_allocator)
	if error != nil do return .Bad_Input
	slice.sort_by(entries, proc(left, right: os.File_Info) -> bool {return left.name < right.name})
	for entry in entries {
		name := strings.to_lower(entry.name, context.temp_allocator)
		if entry.type != .Regular || !strings.has_prefix(name, "track-") || !strings.has_suffix(name, ".lbs") do continue
		runtime.DEFAULT_TEMP_ALLOCATOR_TEMP_GUARD()
		context.allocator = context.temp_allocator // the glTF builders' arrays go with the stage
		stem := entry.name[:len(entry.name) - len(".lbs")]
		sources := texture_sources(path_join(maps, stem), stem, renames, textures) or_return
		folder := path_join(output_directory, "stages", sources.lists.stage)
		export_stage_model(entry.fullpath, folder, &sources) or_return
	}
	context.allocator = context.temp_allocator
	sky_sources := texture_sources(path_join(maps, "Clouds"), "Clouds", renames, textures) or_return
	return export_clouds(path_join(maps, "Clouds.lbs"), path_join(output_directory, "sky"), &sky_sources)
}

@(private = "file")
Texture_Sources :: struct {
	lists:    Stage_Texture_Lists,
	renames:  map[string]string,
	textures: string, // the exported textures/ folder
	exists:   map[string]bool, // paths under textures/ already looked for
}

@(private = "file")
Alpha :: enum {
	Opaque,
	Mask,
	Blend,
}

// How a mesh draws: ground never cuts its alpha (it weights texture B), foliage always does, water blends, and
// the rest cut where their texture A is flagged for opacity.
@(private = "file")
Surface :: enum {
	Ground,
	Foliage,
	Water,
	Plain,
}

@(private = "file")
Texture_Use :: struct {
	path: string, // under textures/
	set:  int, // TEXCOORD_n
}

@(private = "file")
Material_Key :: struct {
	diffuse:  [2]Maybe(Texture_Use),
	specular: Maybe(Texture_Use),
	shadow:   Maybe(Texture_Use),
	alpha:    Alpha,
	sided:    bool, // drawn from both sides
}

// Which TEXCOORD_n each uv of a vertex went to.
@(private = "file")
Uv_Sets :: struct {
	diffuse:  [2]Maybe(int),
	specular: Maybe(int),
	shadow:   Maybe(int),
}

@(private = "file")
Glb_Builder :: struct {
	scene:      gltf.Gltf,
	to_output:  string, // from the glb's folder up to the output folder: "../../"
	textures:   map[string]int, // texture path -> glTF texture
	materials:  map[string]int, // material key, printed -> glTF material
	conditions: []Condition, // one variant each, in this order
	names:      map[string]int, // node names used, for unique ones
}

@(private = "file")
Stage_Index :: struct {
	variants:        []string,
	default_variant: string,
	blocks:          []Index_Block,
	world:           string,
	props:           string,
}

@(private = "file")
Index_Block :: struct {
	name, file:  string,
	lod_centre:  [3]f32, // the detail distance is measured from here
	box_centre:  [3]f32,
	box_half:    [3]f32,
}

@(private = "file")
export_stage_model :: proc(path, folder: string, sources: ^Texture_Sources) -> Export_Error {
	stage := sources.lists.stage
	data, read_error := read_file_capped(path, STAGE_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return stage_model_problem(stage, "lbs", read_error)
	render, error := read_stage_render(data, context.temp_allocator)
	if error != .None do return stage_model_problem(stage, "lbs", error)
	conditions := stage_conditions(sources, render)
	if len(conditions) == 0 || conditions[0] != DEFAULT_CONDITION do return stage_model_problem(stage, "textures", .Missing)

	if !make_folder(path_join(folder, "props")) do return .Write_Failed
	index := Stage_Index {
		default_variant = variant_name(DEFAULT_CONDITION),
		world           = "world.glb",
		props           = "props.forms",
	}
	index.variants = make([]string, len(conditions), context.temp_allocator)
	for condition, slot in conditions do index.variants[slot] = variant_name(condition)
	index.blocks = make([]Index_Block, len(render.blocks), context.temp_allocator)
	for block, number in render.blocks {
		name := fmt.tprintf("block_%03d", number)
		builder := glb_builder("../../", conditions)
		write_block(&builder, sources, block, name)
		write_glb(path_join(folder, fmt.tprintf("%s.glb", name)), &builder.scene) or_return
		index.blocks[number] = {name, fmt.tprintf("%s.glb", name), mirror(block.lod_centre), mirror(block.box_centre), block.box_half}
	}

	world := glb_builder("../../", conditions)
	write_world(&world, sources, render)
	write_glb(path_join(folder, "world.glb"), &world.scene) or_return

	placements := make([dynamic]dataset.Prop_Placement, context.temp_allocator)
	kind_files := make(map[string]int, context.temp_allocator)
	for kind in render.props {
		file := unique_name(&kind_files, file_name(kind.name))
		builder := glb_builder("../../../", conditions)
		root := add_node(&builder, kind.name)
		builder.scene.nodes[root].mesh = add_render_mesh(&builder, sources, kind.name, kind.meshes, .Plain)
		append(&builder.scene.scenes, gltf.Scene{})
		append(&builder.scene.scenes[0].nodes, root)
		write_glb(path_join(folder, "props", fmt.tprintf("%s.glb", file)), &builder.scene) or_return
		for placement in kind.placements do append(&placements, dataset.Prop_Placement{placement.id, file, gltf_transform(placement.transform)})
	}
	builder := strings.builder_make(context.temp_allocator)
	write_forms(&builder, dataset.Stage_Props{placements[:]})
	if !write_file_whole(path_join(folder, "props.forms"), builder.buf[:]) do return .Write_Failed

	text, marshal_error := json.marshal(index, {pretty = true}, context.temp_allocator)
	if marshal_error != nil do return .Write_Failed
	return write_file_whole(path_join(folder, "index.json"), text) ? .None : .Write_Failed
}

@(private = "file")
write_block :: proc(builder: ^Glb_Builder, sources: ^Texture_Sources, block: World_Block, name: string) {
	DETAIL_NAMES := [Detail]string {
		.Near = "ground_near",
		.Any  = "ground_any",
		.Far  = "ground_far",
	}
	root := add_node(builder, name)
	for meshes, detail in block.ground {
		if len(meshes) == 0 do continue
		child := add_node(builder, DETAIL_NAMES[detail])
		builder.scene.nodes[child].mesh = add_render_mesh(builder, sources, DETAIL_NAMES[detail], meshes, .Ground)
		append(&builder.scene.nodes[root].children, child)
	}
	if len(block.foliage) > 0 {
		near := gltf.Mesh{name = "foliage"}
		far := gltf.Mesh{name = "foliage_far"}
		for item in block.foliage {
			attributes, sets := add_vertices(builder, item.mesh)
			append(&near.primitives, textured_primitive(builder, sources, item.mesh, attributes, sets, item.mesh.triangles, .Foliage))
			triangles := item.far.? or_continue
			append(&far.primitives, textured_primitive(builder, sources, item.mesh, attributes, sets, triangles, .Foliage))
		}
		for mesh in ([2]gltf.Mesh{near, far}) {
			if len(mesh.primitives) == 0 do continue
			append(&builder.scene.meshes, mesh)
			child := add_node(builder, mesh.name)
			builder.scene.nodes[child].mesh = len(builder.scene.meshes) - 1
			append(&builder.scene.nodes[root].children, child)
		}
	}
	builder.scene.nodes[root].extras = rbr_extras("lod_centre", vector_value(mirror(block.lod_centre)))
	append(&builder.scene.scenes, gltf.Scene{})
	append(&builder.scene.scenes[0].nodes, root)
}

@(private = "file")
write_world :: proc(builder: ^Glb_Builder, sources: ^Texture_Sources, render: Stage_Render) {
	root := add_node(builder, "world")
	if len(render.super_bowl) > 0 {
		child := add_node(builder, "super_bowl")
		builder.scene.nodes[child].mesh = add_render_mesh(builder, sources, "super_bowl", render.super_bowl, .Plain)
		append(&builder.scene.nodes[root].children, child)
	}
	groups := [?]struct {
		name:    string,
		objects: []Named_Object,
		surface: Surface,
		hidden:  bool,
	}{{"reflections", render.reflections, .Plain, false}, {"water", render.water, .Water, false}, {"puddles", render.puddles, .Water, true}}
	for group in groups {
		if len(group.objects) == 0 do continue
		parent := add_node(builder, group.name)
		append(&builder.scene.nodes[root].children, parent)
		if group.hidden do gltf.hide_node(&builder.scene, parent)
		for object in group.objects {
			child := add_node(builder, fmt.tprintf("%s_%s", group.name, object.name))
			builder.scene.nodes[child].mesh = add_render_mesh(builder, sources, object.name, object.meshes, group.surface)
			append(&builder.scene.nodes[parent].children, child)
		}
	}
	if occluders := render.occluders; len(occluders.positions) > 0 {
		parent := add_node(builder, "occluders")
		append(&builder.scene.nodes[root].children, parent)
		gltf.hide_node(&builder.scene, parent)
		positions := make([][3]f32, len(occluders.positions), context.temp_allocator)
		for position, index in occluders.positions do positions[index] = mirror(position)
		attributes := make(map[string]int, context.temp_allocator)
		attributes["POSITION"] = gltf.add_positions(&builder.scene, positions)
		for triangles, side in ([2][][3]u16{occluders.one_sided, occluders.two_sided}) {
			if len(triangles) == 0 do continue
			name := side == 0 ? "occluders_one_sided" : "occluders_two_sided"
			mesh := gltf.Mesh{name = name}
			append(&mesh.primitives, gltf.Primitive{attributes = attributes, indices = add_triangles(builder, triangles)})
			append(&builder.scene.meshes, mesh)
			child := add_node(builder, name)
			builder.scene.nodes[child].mesh = len(builder.scene.meshes) - 1
			append(&builder.scene.nodes[parent].children, child)
		}
	}
	start := add_node(builder, "car_start")
	builder.scene.nodes[start].transform = gltf_transform(render.car_start)
	append(&builder.scene.nodes[root].children, start)
	append(&builder.scene.scenes, gltf.Scene{})
	append(&builder.scene.scenes[0].nodes, root)
}

// Clouds.lbs: one node per cloud layer, named as a weather's CloudName, lowercased.
@(private = "file")
export_clouds :: proc(path, folder: string, sources: ^Texture_Sources) -> Export_Error {
	data, read_error := read_file_capped(path, STAGE_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return stage_model_problem("clouds", "lbs", read_error)
	clouds, error := read_clouds(data, context.temp_allocator)
	if error != .None do return stage_model_problem("clouds", "lbs", error)
	render := Stage_Render {
		reflections = clouds,
	}
	conditions := stage_conditions(sources, render)
	if len(conditions) == 0 || conditions[0] != DEFAULT_CONDITION do return stage_model_problem("clouds", "textures", .Missing)
	builder := glb_builder("../", conditions)
	root := add_node(&builder, "clouds")
	for cloud in clouds {
		name := cloud.name[strings.last_index_any(cloud.name, "\\/") + 1:]
		if dot := strings.last_index_byte(name, '.'); dot >= 0 do name = name[:dot]
		child := add_node(&builder, strings.to_lower(name, context.temp_allocator))
		builder.scene.nodes[child].mesh = add_render_mesh(&builder, sources, name, cloud.meshes, .Plain)
		append(&builder.scene.nodes[root].children, child)
	}
	append(&builder.scene.scenes, gltf.Scene{})
	append(&builder.scene.scenes[0].nodes, root)
	if !make_folder(folder) do return .Write_Failed
	return write_glb(path_join(folder, "clouds.glb"), &builder.scene)
}

@(private = "file")
texture_sources :: proc(stem_path, stem: string, renames: map[string]string, textures: string) -> (sources: Texture_Sources, error: Export_Error) {
	text, read_error := read_file_capped(fmt.tprintf("%s.ini", stem_path), STAGE_MOST_BYTES, context.temp_allocator)
	if read_error != .None do return {}, stage_model_problem(stem, "ini", read_error)
	lists, list_error := read_stage_texture_lists(string(text), stem, context.temp_allocator)
	if list_error != .None do return {}, stage_model_problem(stem, "ini", list_error)
	return {lists, renames, textures, make(map[string]bool, context.temp_allocator)}, .None
}

// The conditions in which every texture of the stage is there, the default first.
@(private = "file")
stage_conditions :: proc(sources: ^Texture_Sources, render: Stage_Render) -> []Condition {
	conditions := make([dynamic]Condition, context.temp_allocator)
	candidates := make([dynamic]Condition, context.temp_allocator)
	append(&candidates, DEFAULT_CONDITION)
	for wetness in dataset.Wetness do for wear in dataset.Wear do if (Condition{wetness, wear}) != DEFAULT_CONDITION do append(&candidates, Condition{wetness, wear})
	for condition in candidates {
		complete := true
		check :: proc(sources: ^Texture_Sources, mesh: Render_Mesh, condition: Condition, complete: ^bool) {
			for texture in mesh.diffuse {
				number := texture.? or_continue
				_, found := diffuse_file(sources, number, condition)
				complete^ &&= found
			}
			if number, has := mesh.specular.?; has {
				_, found := specular_file(sources, number, condition)
				complete^ &&= found
			}
		}
		for block in render.blocks {
			for meshes in block.ground do for mesh in meshes do check(sources, mesh, condition, &complete)
			for item in block.foliage do check(sources, item.mesh, condition, &complete)
		}
		for mesh in render.super_bowl do check(sources, mesh, condition, &complete)
		for kind in render.props do for mesh in kind.meshes do check(sources, mesh, condition, &complete)
		for objects in ([3][]Named_Object{render.reflections, render.water, render.puddles}) {
			for object in objects do for mesh in object.meshes do check(sources, mesh, condition, &complete)
		}
		if complete do append(&conditions, condition)
	}
	return conditions[:]
}

@(private = "file")
diffuse_file :: proc(sources: ^Texture_Sources, number: int, condition: Condition) -> (string, bool) {
	return first_existing(sources, diffuse_candidates(sources.lists, sources.renames, number, condition.wetness, condition.wear, context.temp_allocator))
}

@(private = "file")
specular_file :: proc(sources: ^Texture_Sources, number: int, condition: Condition) -> (string, bool) {
	return first_existing(sources, specular_candidates(sources.lists, sources.renames, number, condition.wetness, condition.wear, context.temp_allocator))
}

@(private = "file")
first_existing :: proc(sources: ^Texture_Sources, candidates: []string) -> (string, bool) {
	for candidate in candidates {
		found, looked := sources.exists[candidate]
		if !looked {
			found = os.exists(path_join(sources.textures, candidate))
			sources.exists[candidate] = found
		}
		if found do return candidate, true
	}
	return "", false
}

@(private = "file")
glb_builder :: proc(to_output: string, conditions: []Condition) -> (builder: Glb_Builder) {
	builder.to_output = to_output
	builder.textures = make(map[string]int, context.temp_allocator)
	builder.materials = make(map[string]int, context.temp_allocator)
	builder.names = make(map[string]int, context.temp_allocator)
	builder.conditions = conditions
	for condition in conditions do gltf.add_variant(&builder.scene, variant_name(condition))
	return
}

@(private = "file")
add_node :: proc(builder: ^Glb_Builder, name: string) -> int {
	append(&builder.scene.nodes, gltf.Node{name = unique_name(&builder.names, name)})
	return len(builder.scene.nodes) - 1
}

// One glTF mesh, a primitive per render mesh.
@(private = "file")
add_render_mesh :: proc(builder: ^Glb_Builder, sources: ^Texture_Sources, name: string, meshes: []Render_Mesh, surface: Surface) -> int {
	mesh := gltf.Mesh{name = name}
	for item in meshes {
		attributes, sets := add_vertices(builder, item)
		append(&mesh.primitives, textured_primitive(builder, sources, item, attributes, sets, item.triangles, surface))
	}
	append(&builder.scene.meshes, mesh)
	return len(builder.scene.meshes) - 1
}

// Positions and normals mirrored into glTF's frame; COLOR_0 from the ARGB colour; uvs to TEXCOORD_0.. in the
// order diffuse A, diffuse B, specular, shadow; _SPECULAR the specular strength; _SWAY amplitude, frequency,
// phase, with the junk frequency and phase of still vertices zeroed.
@(private = "file")
add_vertices :: proc(builder: ^Glb_Builder, mesh: Render_Mesh) -> (attributes: map[string]int, sets: Uv_Sets) {
	layout := mesh.layout
	count := len(mesh.vertices) / layout.stride
	attributes = make(map[string]int, context.temp_allocator)
	scene := &builder.scene
	positions := make([][3]f32, count, context.temp_allocator)
	for &position, index in positions do position = mirror(vertex_floats(mesh, index, 0, 3))
	attributes["POSITION"] = gltf.add_positions(scene, positions)
	if offset, has := layout.normal.?; has {
		normals := make([][3]f32, count, context.temp_allocator)
		for &normal, index in normals do normal = mirror(vertex_floats(mesh, index, offset, 3))
		attributes["NORMAL"] = gltf.add_accessor(scene, normals, "VEC3", gltf.ARRAY_BUFFER)
	}
	if offset, has := layout.colour.?; has {
		colours := make([][4]u8, count, context.temp_allocator)
		for &colour, index in colours {
			bytes := mesh.vertices[index * layout.stride + offset:]
			colour = {bytes[2], bytes[1], bytes[0], bytes[3]}
		}
		attributes["COLOR_0"] = gltf.add_accessor(scene, colours, "VEC4", gltf.ARRAY_BUFFER, normalized = true)
	}
	next := 0
	add_uv :: proc(scene: ^gltf.Gltf, mesh: Render_Mesh, count, offset: int, attributes: ^map[string]int, next: ^int) -> int {
		uvs := make([][2]f32, count, context.temp_allocator)
		for &uv, index in uvs do uv = vertex_floats(mesh, index, offset, 2).xy
		attributes[fmt.tprintf("TEXCOORD_%d", next^)] = gltf.add_accessor(scene, uvs, "VEC2", gltf.ARRAY_BUFFER)
		next^ += 1
		return next^ - 1
	}
	for slot in 0 ..< 2 {
		offset := layout.diffuse_uvs[slot].? or_continue
		sets.diffuse[slot] = add_uv(scene, mesh, count, offset, &attributes, &next)
	}
	if offset, has := layout.specular_uv.?; has do sets.specular = add_uv(scene, mesh, count, offset, &attributes, &next)
	if offset, has := layout.shadow_uv.?; has do sets.shadow = add_uv(scene, mesh, count, offset, &attributes, &next)
	if offset, has := layout.specular_strength.?; has {
		strengths := make([]f32, count, context.temp_allocator)
		for &strength, index in strengths do strength = vertex_floats(mesh, index, offset, 1).x
		attributes["_SPECULAR"] = gltf.add_accessor(scene, strengths, "SCALAR", gltf.ARRAY_BUFFER)
	}
	if offset, has := layout.sway.?; has {
		sways := make([][3]f32, count, context.temp_allocator)
		for &sway, index in sways {
			sway = vertex_floats(mesh, index, offset, 3)
			if sway.x == 0 do sway = {}
		}
		attributes["_SWAY"] = gltf.add_accessor(scene, sways, "VEC3", gltf.ARRAY_BUFFER)
	}
	return
}

@(private = "file")
vertex_floats :: proc(mesh: Render_Mesh, index, offset, count: int) -> (values: [3]f32) {
	at := index * mesh.layout.stride + offset
	for slot in 0 ..< count do values[slot] = transmute(f32)word32(mesh.vertices, at + 4 * slot)
	return
}

// The default condition's material, and a variant mapping for each condition.
@(private = "file")
textured_primitive :: proc(builder: ^Glb_Builder, sources: ^Texture_Sources, mesh: Render_Mesh, attributes: map[string]int, sets: Uv_Sets, triangles: [][3]u16, surface: Surface) -> gltf.Primitive {
	primitive := gltf.Primitive {
		attributes = attributes,
		indices    = add_triangles(builder, triangles),
	}
	for condition, variant in builder.conditions {
		material := condition_material(builder, sources, mesh, sets, surface, condition)
		if condition == DEFAULT_CONDITION do primitive.material = material
		gltf.map_variant(&builder.scene, &primitive, variant, material)
	}
	scrolls := make(json.Array, context.temp_allocator)
	for scroll, slot in mesh.scrolls {
		speed := scroll.? or_continue
		set := sets.diffuse[slot].? or_continue
		entry := make(json.Object, context.temp_allocator)
		entry["texCoord"] = json.Integer(set)
		entry["speed"] = vector_value(speed)
		append(&scrolls, entry)
	}
	if len(scrolls) > 0 do primitive.extras = rbr_extras("uv_scrolls", scrolls)
	return primitive
}

// Corners reversed: the game's front faces turn round in glTF's mirrored frame.
@(private = "file")
add_triangles :: proc(builder: ^Glb_Builder, triangles: [][3]u16) -> int {
	indices := make([]u16, 3 * len(triangles), context.temp_allocator)
	for triangle, index in triangles do indices[3 * index], indices[3 * index + 1], indices[3 * index + 2] = triangle[0], triangle[2], triangle[1]
	return gltf.add_accessor(&builder.scene, indices, "SCALAR", gltf.ELEMENT_ARRAY_BUFFER)
}

@(private = "file")
condition_material :: proc(builder: ^Glb_Builder, sources: ^Texture_Sources, mesh: Render_Mesh, sets: Uv_Sets, surface: Surface, condition: Condition) -> int {
	key := Material_Key {
		sided = surface == .Foliage,
	}
	for texture, slot in mesh.diffuse {
		number := texture.? or_continue
		path, found := diffuse_file(sources, number, condition)
		set, has_set := sets.diffuse[slot].?
		if found && has_set do key.diffuse[slot] = Texture_Use{path, set}
	}
	if number, has := mesh.specular.?; has {
		path, found := specular_file(sources, number, condition)
		if set, has_set := sets.specular.?; found && has_set do key.specular = Texture_Use{path, set}
	}
	if number, has := mesh.shadow.?; has {
		path, found := shadow_path(sources.lists, number, context.temp_allocator)
		if set, has_set := sets.shadow.?; found && has_set do key.shadow = Texture_Use{path, set}
	}
	switch surface {
	case .Ground:
		key.alpha = .Opaque
	case .Foliage:
		key.alpha = .Mask
	case .Water:
		key.alpha = .Blend
	case .Plain:
		number, has := mesh.diffuse[0].?
		key.alpha = has && number < len(sources.lists.diffuse) && sources.lists.diffuse[number].opacity ? .Mask : .Opaque
	}

	printed := fmt.tprint(key)
	if material, made := builder.materials[printed]; made do return material
	material := gltf.Material{}
	material.pbrMetallicRoughness.metallicFactor = 0
	if use, has := key.diffuse[0].?; has do material.pbrMetallicRoughness.baseColorTexture = gltf.Texture_Info{texture_index(builder, use.path), use.set}
	if use, has := key.diffuse[1].?; has {
		blend := make(json.Object, context.temp_allocator)
		blend["index"] = json.Integer(texture_index(builder, use.path))
		blend["texCoord"] = json.Integer(use.set)
		material.extras = rbr_extras("blend_texture", blend)
	}
	if use, has := key.shadow.?; has do material.occlusionTexture = gltf.Texture_Info{texture_index(builder, use.path), use.set}
	if use, has := key.specular.?; has {
		gltf.use_extension(&builder.scene, gltf.SPECULAR_EXTENSION)
		material.extensions = gltf.Material_Extensions {
			specular = gltf.Specular{specularColorTexture = gltf.Texture_Info{texture_index(builder, use.path), use.set}},
		}
	}
	switch key.alpha {
	case .Opaque:
	case .Mask:
		material.alphaMode = "MASK"
		if surface == .Foliage do material.alphaCutoff = 200.0 / 255 // guess: the reference the game set for foliage
	case .Blend:
		material.alphaMode = "BLEND"
	}
	material.doubleSided = key.sided
	append(&builder.scene.materials, material)
	builder.materials[printed] = len(builder.scene.materials) - 1
	return len(builder.scene.materials) - 1
}

@(private = "file")
texture_index :: proc(builder: ^Glb_Builder, path: string) -> int {
	if texture, made := builder.textures[path]; made do return texture
	texture := gltf.add_dds_texture(&builder.scene, fmt.tprintf("%stextures/%s", builder.to_output, path))
	builder.textures[path] = texture
	return texture
}

// Render space (x, height, z) to glTF's: a mirror in x, as the stage frame's turn is.
@(private = "file")
mirror :: proc(vector: [3]f32) -> [3]f32 {
	return {-vector.x, vector.y, vector.z}
}

// A row vector transform (translation in the last row) as glTF's column major matrix, mirrored in x on both
// sides so the mirrored mesh lands where the game drew it.
@(private = "file")
gltf_transform :: proc(rows: [4][4]f32) -> (columns: [16]f32) {
	signs := [4]f32{-1, 1, 1, 1}
	for row in 0 ..< 4 do for column in 0 ..< 4 do columns[4 * row + column] = rows[row][column] * signs[row] * signs[column] + 0 // + 0: no -0 from the mirror
	return
}

@(private = "file")
variant_name :: proc(condition: Condition) -> string {
	return strings.to_lower(fmt.tprintf("%v_%v", condition.wetness, condition.wear), context.temp_allocator)
}

@(private = "file")
rbr_extras :: proc(key: string, value: json.Value) -> json.Object {
	inner := make(json.Object, context.temp_allocator)
	inner[key] = value
	outer := make(json.Object, context.temp_allocator)
	outer["rbr"] = inner
	return outer
}

@(private = "file")
vector_value :: proc(vector: [$N]f32) -> json.Value {
	array := make(json.Array, N, context.temp_allocator)
	for value, index in vector do array[index] = json.Float(value)
	return array
}

// A name not used before in this file: the second "RIVER" is "RIVER_2".
@(private = "file")
unique_name :: proc(used: ^map[string]int, name: string) -> string {
	used[name] += 1
	count := used[name]
	return count == 1 ? name : fmt.tprintf("%s_%d", name, count)
}

// A prop kind's name as a file name: lowercased, anything but letters, digits, - and _ as _.
@(private = "file")
file_name :: proc(name: string) -> string {
	bytes := transmute([]u8)strings.to_lower(name, context.temp_allocator)
	for &byte in bytes {
		switch byte {
		case 'a' ..= 'z', '0' ..= '9', '-', '_':
		case:
			byte = '_'
		}
	}
	return len(bytes) == 0 ? "prop" : string(bytes)
}

@(private = "file")
stage_model_problem :: proc(stage, file: string, error: Read_Error) -> Export_Error {
	fmt.eprintfln("%s: %s: %v", stage, file, error)
	return .Bad_Input
}
