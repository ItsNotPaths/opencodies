package main

import "core:strings"

// A stage's render file (.lbs) and the sky's (Clouds.lbs). Records as the .trk's: a header length (8), type, kind,
// data length, then the data. All little endian, plain copies. Render space: metres, x, height, z (the stage
// frame with its y and z swapped). Texture numbers are the stage .ini's TextureN, SpecularTextureN and
// ShadowTextureN.
RENDER_MOST_NAME_BYTES :: 256

// Which distance a ground mesh draws at: near inside the near distance, far beyond it less 50 m, any always.
Detail :: enum {
	Near,
	Any,
	Far,
}

// Where each field sits in a vertex; a field the vertex lacks is none.
Vertex_Layout :: struct {
	stride:            int,
	normal:            Maybe(int), // f32 x 3
	colour:            Maybe(int), // u32 ARGB: baked light, alpha the weight of diffuse B over A
	diffuse_uvs:       [2]Maybe(int), // f32 x 2 each, for diffuse A and B
	specular_uv:       Maybe(int), // f32 x 2
	specular_strength: Maybe(int), // f32, 0..1
	shadow_uv:         Maybe(int), // f32 x 2
	sway:              Maybe(int), // f32 x 3: amplitude, frequency, phase; frequency and phase are junk where amplitude is 0
}

Render_Mesh :: struct {
	layout:    Vertex_Layout,
	vertices:  []u8, // vertex count * layout.stride, a view of the file
	triangles: [][3]u16, // corners into vertices
	diffuse:   [2]Maybe(int), // A, then B blended over it
	scrolls:   [2]Maybe([2]f32), // uv per time unit of each diffuse texture
	specular:  Maybe(int),
	shadow:    Maybe(int),
}

// Swaying alpha geometry. Beyond the near distance it draws its far triangles, or nothing when it has none.
Foliage :: struct {
	mesh: Render_Mesh,
	far:  Maybe([][3]u16), // corners into mesh.vertices
}

// The game's unit of the world: ground in three details and the foliage over it.
World_Block :: struct {
	ground:      [Detail][]Render_Mesh,
	foliage:     []Foliage,
	lod_centre:  [3]f32, // the detail distance is measured from here
	box_centre:  [3]f32, // a box around every vertex of the block
	box_half:    [3]f32,
}

Named_Object :: struct {
	name:   string,
	meshes: []Render_Mesh,
}

// A kind of interactive object (sign, flag, fence) and where it stands. Its collision shape is in the .trk.
Prop_Kind :: struct {
	using object: Named_Object,
	shape_kind:   u8,
	placements:   []Prop_Placement,
}

Prop_Placement :: struct {
	id:        u32, // the .trk instance it moves with
	transform: [4][4]f32, // row vectors: translation in the last row, scale included
}

// Invisible triangles that hid what was behind them from the 2004 renderer.
Occluders :: struct {
	positions: [][3]f32,
	one_sided: [][3]u16, // drawn with back faces culled
	two_sided: [][3]u16, // drawn with the cull state left as it was (guess: none)
}

Stage_Render :: struct {
	blocks:      []World_Block,
	super_bowl:  []Render_Mesh, // the far landscape, always drawn
	occluders:   Occluders,
	props:       []Prop_Kind,
	reflections: []Named_Object, // mirrored geometry under water
	water:       []Named_Object,
	puddles:     []Named_Object, // stored but never loaded by the game
	car_start:   [4][4]f32, // row vectors, as a prop's transform
}

@(private = "file")
Cursor :: struct {
	data:   []u8,
	at:     int,
	end:    int,
	failed: bool,
}

@(private = "file")
Record_Key :: struct {
	type, kind: u32,
}

@(private = "file")
Vertex_Pool :: struct {
	indices:  []u8,
	vertices: []u8,
}

// The fewest bytes each item of a counted list can take, so a count is checked against what is left before
// anything is made for it.
@(private = "file")
LEAST_BLOCK_BYTES :: 9 * 8 + 4 + 24
@(private = "file")
LEAST_MESH_BYTES :: 24
@(private = "file")
LEAST_FOLIAGE_BYTES :: 24 + 1 + 4 + 24
@(private = "file")
LEAST_OBJECT_BYTES :: 1 + 1 + 4
@(private = "file")
LEAST_PROP_KIND_BYTES :: LEAST_OBJECT_BYTES + 4
@(private = "file")
PLACEMENT_BYTES :: 4 + 64

// Pool n holds the vertices of ground chunks of type n. Types 1..4 occur in no shipped stage; only their
// size is known.
@(private = "file")
POOL_STRIDES := [9]int{0x10, 0x18, 0x30, 0x24, 0x3c, 0x20, 0x38, 0x2c, 0x44}

@(private = "file")
GROUND_LAYOUTS := [9]Maybe(Vertex_Layout) {
	0 = Vertex_Layout{stride = 0x10, colour = 0x0c},
	5 = Vertex_Layout{stride = 0x20, colour = 0x0c, diffuse_uvs = {0x10, 0x18}},
	6 = Vertex_Layout{stride = 0x38, normal = 0x0c, colour = 0x18, diffuse_uvs = {0x1c, 0x24}, specular_uv = 0x2c, specular_strength = 0x34},
	7 = Vertex_Layout{stride = 0x2c, colour = 0x0c, diffuse_uvs = {0x10, 0x18}, shadow_uv = 0x20},
	8 = Vertex_Layout{stride = 0x44, normal = 0x0c, colour = 0x18, diffuse_uvs = {0x1c, 0x24}, specular_uv = 0x2c, specular_strength = 0x34, shadow_uv = 0x38},
}

@(private = "file")
TEXTURE_A :: 0x10
@(private = "file")
TEXTURE_B :: 0x20
@(private = "file")
TEXTURE_SPECULAR :: 0x40
@(private = "file")
TEXTURE_SCROLLS :: 0x80

read_stage_render :: proc(data: []u8, allocator := context.allocator) -> (render: Stage_Render, error: Read_Error) {
	records := split_render_records(data) or_return
	geometry, has_geometry := records[{1, 0}]
	boxes, has_boxes := records[{2, 0x0a}]
	start, has_start := records[{2, 0x0b}]
	if !has_geometry || !has_boxes || !has_start do return {}, .Missing

	render.blocks = read_world_blocks(geometry, boxes, allocator) or_return
	if foliage, found := records[{1, 1}]; found do read_foliage(foliage, render.blocks, allocator) or_return
	if bowl, found := records[{1, 3}]; found do render.super_bowl = read_super_bowl(bowl, allocator) or_return
	if occluders, found := records[{1, 4}]; found do render.occluders = read_occluders(occluders, allocator) or_return
	if props, found := records[{1, 6}]; found do render.props = read_props(props, allocator) or_return
	if reflections, found := records[{1, 7}]; found do render.reflections = read_named_objects(reflections, allocator) or_return
	if water, found := records[{1, 8}]; found do render.water = read_named_objects(water, allocator) or_return
	if puddles, found := records[{1, 9}]; found do render.puddles = read_named_objects(puddles, allocator) or_return

	if len(start) < 64 do return {}, .Bad_Layout
	cursor := Cursor{start, 0, len(start), false}
	render.car_start = take_transform(&cursor)
	return render, .None
}

// Clouds.lbs: one record per cloud layer, picked by name (a weather's CloudName).
read_clouds :: proc(data: []u8, allocator := context.allocator) -> (clouds: []Named_Object, error: Read_Error) {
	list := make([dynamic]Named_Object, allocator)
	for at := 0; at < len(data); {
		body, length, key := next_render_record(data, at) or_return
		at = body + length
		if key != {1, 2} do continue
		cursor := Cursor{data, body, body + length, false}
		cloud := take_named_object(&cursor, false, allocator) or_return
		if cursor.at != cursor.end do return nil, .Bad_Layout
		append(&list, cloud)
	}
	return list[:], .None
}

@(private = "file")
split_render_records :: proc(data: []u8) -> (records: map[Record_Key][]u8, error: Read_Error) {
	if len(data) > STAGE_MOST_BYTES do return nil, .Too_Large
	records = make(map[Record_Key][]u8, context.temp_allocator)
	for at := 0; at < len(data); {
		body, length, key := next_render_record(data, at) or_return
		if key in records do return nil, .Bad_Layout
		records[key] = data[body:][:length]
		at = body + length
	}
	return records, .None
}

@(private = "file")
next_render_record :: proc(data: []u8, at: int) -> (body, length: int, key: Record_Key, error: Read_Error) {
	if !inside(data, at, 16) || word32(data, at) != 8 do return 0, 0, {}, .Bad_Layout
	body, length = at + 16, int(word32(data, at + 12))
	if !inside(data, body, length) do return 0, 0, {}, .Bad_Layout
	return body, length, {word32(data, at + 4), word32(data, at + 8)}, .None
}

// Per block: nine vertex pools, the chunks drawn from them, then the block's detail centre and its half size.
// Chunk indices count from the start of their pool.
@(private = "file")
read_world_blocks :: proc(geometry, boxes: []u8, allocator := context.allocator) -> (blocks: []World_Block, error: Read_Error) {
	cursor := Cursor{geometry, 0, len(geometry), false}
	block_count := int(take_u32(&cursor))
	take_u32(&cursor) // a float whose use is not known
	if !fits(&cursor, block_count, LEAST_BLOCK_BYTES) || len(boxes) != 4 + 24 * block_count || int(word32(boxes, 0)) != block_count do return nil, .Bad_Layout
	box_cursor := Cursor{boxes, 4, len(boxes), false}
	blocks = make([]World_Block, block_count, allocator)
	for &block in blocks {
		pools: [9]Vertex_Pool
		for &pool, type in pools {
			index_count := int(take_u32(&cursor))
			if index_count == 0 {
				take_u32(&cursor)
				continue
			}
			pool.indices = take_bytes(&cursor, 2 * index_count)
			pool.vertices = take_bytes(&cursor, POOL_STRIDES[type] * int(take_u32(&cursor)))
		}
		chunk_count := int(take_u32(&cursor))
		chunks := take_bytes(&cursor, 0x70 * chunk_count)
		block.lod_centre = take_vector(&cursor)
		take_vector(&cursor) // half size
		block.box_centre, block.box_half = take_vector(&box_cursor), take_vector(&box_cursor)
		if cursor.failed do return nil, .Bad_Layout

		lists: [Detail][dynamic]Render_Mesh
		for &list in lists do list = make([dynamic]Render_Mesh, allocator)
		for chunk in 0 ..< chunk_count {
			words: [28]int
			for &word, slot in words do word = int(word32(chunks, 0x70 * chunk + 4 * slot))
			mesh, detail := read_ground_chunk(words, pools[:], allocator) or_return
			append(&lists[detail], mesh)
		}
		for list, detail in lists do block.ground[detail] = list[:]
	}
	if cursor.at != cursor.end do return nil, .Bad_Layout
	return blocks, .None
}

@(private = "file")
read_ground_chunk :: proc(words: [28]int, pools: []Vertex_Pool, allocator := context.allocator) -> (mesh: Render_Mesh, detail: Detail, error: Read_Error) {
	type := words[0]
	if type >= len(GROUND_LAYOUTS) do return {}, {}, .Bad_Layout
	layout, supported := GROUND_LAYOUTS[type].?
	if !supported do return {}, {}, .Unsupported
	first_index, triangle_count, vertex_count, first_vertex := words[3], words[4], words[5], words[6]
	pool := pools[type]
	if !inside(pool.indices, 2 * first_index, 6 * triangle_count) do return {}, {}, .Bad_Layout
	if !inside(pool.vertices, layout.stride * first_vertex, layout.stride * vertex_count) do return {}, {}, .Bad_Layout
	mesh.layout = layout
	mesh.vertices = pool.vertices[layout.stride * first_vertex:][:layout.stride * vertex_count]
	mesh.triangles = take_triangles(pool.indices[2 * first_index:][:6 * triangle_count], first_vertex, vertex_count, allocator) or_return

	texture_count := words[17]
	for slot in 0 ..< 2 {
		if slot >= texture_count do break
		if layout.diffuse_uvs[slot] == nil do return {}, {}, .Bad_Layout
		mesh.diffuse[slot] = words[18 + slot]
	}
	has_shadow, has_specular := words[13] >> 8 & 0xff != 0, words[15] & 0xff != 0
	if has_shadow != (layout.shadow_uv != nil) || has_specular != (layout.specular_uv != nil) do return {}, {}, .Bad_Layout
	if has_shadow do mesh.shadow = words[14]
	if has_specular do mesh.specular = words[16]

	switch words[27] & 0xff {
	case 1:
		detail = .Near
	case 2:
		detail = .Any
	case 3:
		detail = .Far
	case:
		return {}, {}, .Bad_Layout
	}
	return mesh, detail, .None
}

// Per block a flag, then two groups of objects that draw alike. An object's far triangles are none, its near
// ones again, or its own list.
@(private = "file")
read_foliage :: proc(data: []u8, blocks: []World_Block, allocator := context.allocator) -> Read_Error {
	cursor := Cursor{data, 0, len(data), false}
	if int(take_u32(&cursor)) != len(blocks) do return .Bad_Layout
	for &block in blocks {
		if take_u32(&cursor) == 0 do continue
		foliage := make([dynamic]Foliage, allocator)
		for _ in 0 ..< 2 {
			object_count := int(take_u32(&cursor))
			if !fits(&cursor, object_count, LEAST_FOLIAGE_BYTES) do return .Bad_Layout
			for _ in 0 ..< object_count {
				kind := take_u32(&cursor)
				take_u32(&cursor) // flags
				item: Foliage
				if kind & TEXTURE_A != 0 do item.mesh.diffuse[0] = int(take_u32(&cursor))
				if kind & TEXTURE_B != 0 do return .Unsupported
				if take_u32(&cursor) != 0 do return .Unsupported // an extent block, in no shipped stage
				stride := int(take_u32(&cursor))
				take_u32(&cursor)
				near := take_bytes(&cursor, 2 * int(take_u32(&cursor)))
				far: []u8
				far_kind := take_u8(&cursor)
				switch far_kind {
				case 0:
				case 1:
					far = near
				case 2:
					far = take_bytes(&cursor, 2 * int(take_u32(&cursor)))
				case:
					return .Bad_Layout
				}
				vertex_count := int(take_u32(&cursor))
				vertices := take_bytes(&cursor, stride * vertex_count)
				take_vector(&cursor)
				take_vector(&cursor)
				if cursor.failed do return .Bad_Layout
				layout, known := foliage_layout(kind, stride)
				if !known do return .Unsupported
				item.mesh.layout = layout
				item.mesh.vertices = vertices
				item.mesh.triangles = take_triangles(near, 0, vertex_count, allocator) or_return
				if far_kind != 0 do item.far = take_triangles(far, 0, vertex_count, allocator) or_return
				append(&foliage, item)
			}
		}
		block.foliage = foliage[:]
	}
	if cursor.failed || cursor.at != cursor.end do return .Bad_Layout
	return .None
}

// Textured swaying foliage, and a few untextured objects drawn without a shader (a third float after their uv,
// always 0).
@(private = "file")
foliage_layout :: proc(kind: u32, stride: int) -> (Vertex_Layout, bool) {
	switch {
	case kind == 0x15 && stride == 0x24:
		return {stride = 0x24, colour = 0x0c, diffuse_uvs = {0x10, nil}, sway = 0x18}, true
	case kind == 0x05 && stride == 0x1c:
		return {stride = 0x1c, colour = 0x0c}, true
	}
	return {}, false
}

@(private = "file")
read_super_bowl :: proc(data: []u8, allocator := context.allocator) -> (meshes: []Render_Mesh, error: Read_Error) {
	cursor := Cursor{data, 0, len(data), false}
	take_name(&cursor, allocator)
	mesh_count := int(take_u32(&cursor))
	if !fits(&cursor, mesh_count, 12 + LEAST_MESH_BYTES) do return nil, .Bad_Layout
	meshes = make([]Render_Mesh, mesh_count, allocator)
	for &mesh in meshes {
		take_vector(&cursor) // centre
		mesh = take_mesh(&cursor, false, allocator) or_return
	}
	if cursor.failed || cursor.at != cursor.end do return nil, .Bad_Layout
	return meshes, .None
}

@(private = "file")
read_occluders :: proc(data: []u8, allocator := context.allocator) -> (occluders: Occluders, error: Read_Error) {
	cursor := Cursor{data, 0, len(data), false}
	one_sided := take_bytes(&cursor, 6 * int(take_u32(&cursor)))
	two_sided := take_bytes(&cursor, 6 * int(take_u32(&cursor)))
	vertex_count := int(take_u32(&cursor))
	positions := take_bytes(&cursor, 12 * vertex_count)
	if cursor.failed || cursor.at != cursor.end do return {}, .Bad_Layout
	occluders.positions = make([][3]f32, vertex_count, allocator)
	for &position, index in occluders.positions {
		for &axis, slot in position do axis = transmute(f32)word32(positions, 12 * index + 4 * slot)
	}
	occluders.one_sided = take_triangles(one_sided, 0, vertex_count, allocator) or_return
	occluders.two_sided = take_triangles(two_sided, 0, vertex_count, allocator) or_return
	return occluders, .None
}

@(private = "file")
read_props :: proc(data: []u8, allocator := context.allocator) -> (kinds: []Prop_Kind, error: Read_Error) {
	cursor := Cursor{data, 0, len(data), false}
	kind_count := int(take_u32(&cursor))
	if !fits(&cursor, kind_count, LEAST_PROP_KIND_BYTES) do return nil, .Bad_Layout
	kinds = make([]Prop_Kind, kind_count, allocator)
	for &kind in kinds {
		kind.name = take_name(&cursor, allocator)
		kind.shape_kind = take_u8(&cursor)
		kind.meshes = take_meshes(&cursor, false, allocator) or_return
		placement_count := int(take_u32(&cursor))
		if !fits(&cursor, placement_count, PLACEMENT_BYTES) do return nil, .Bad_Layout
		kind.placements = make([]Prop_Placement, placement_count, allocator)
		for &placement in kind.placements {
			placement.id = take_u32(&cursor)
			placement.transform = take_transform(&cursor)
		}
	}
	if cursor.failed || cursor.at != cursor.end do return nil, .Bad_Layout
	return kinds, .None
}

// Reflections, water and puddles: named objects whose meshes may carry a specular texture and scroll speeds.
@(private = "file")
read_named_objects :: proc(data: []u8, allocator := context.allocator) -> (objects: []Named_Object, error: Read_Error) {
	cursor := Cursor{data, 0, len(data), false}
	object_count := int(take_u32(&cursor))
	if !fits(&cursor, object_count, LEAST_OBJECT_BYTES) do return nil, .Bad_Layout
	objects = make([]Named_Object, object_count, allocator)
	for &object in objects {
		object.name = take_name(&cursor, allocator)
		take_u8(&cursor)
		object.meshes = take_meshes(&cursor, true, allocator) or_return
	}
	if cursor.failed || cursor.at != cursor.end do return nil, .Bad_Layout
	return objects, .None
}

@(private = "file")
take_named_object :: proc(cursor: ^Cursor, with_water: bool, allocator := context.allocator) -> (object: Named_Object, error: Read_Error) {
	object.name = take_name(cursor, allocator)
	object.meshes = take_meshes(cursor, with_water, allocator) or_return
	return object, cursor.failed ? .Bad_Layout : .None
}

@(private = "file")
take_meshes :: proc(cursor: ^Cursor, with_water: bool, allocator := context.allocator) -> (meshes: []Render_Mesh, error: Read_Error) {
	mesh_count := int(take_u32(cursor))
	if !fits(cursor, mesh_count, LEAST_MESH_BYTES) do return nil, .Bad_Layout
	meshes = make([]Render_Mesh, mesh_count, allocator)
	for &mesh in meshes do mesh = take_mesh(cursor, with_water, allocator) or_return
	return meshes, .None
}

// A mesh: kind bits name its textures (water adds a specular one and scroll speeds after each), then flags,
// the vertex size, a D3D vertex format code, triangles and vertices.
@(private = "file")
take_mesh :: proc(cursor: ^Cursor, with_water: bool, allocator := context.allocator) -> (mesh: Render_Mesh, error: Read_Error) {
	kind := take_u32(cursor)
	take_u32(cursor) // flags
	scrolls := with_water && kind & TEXTURE_SCROLLS != 0
	for bit, slot in ([2]u32{TEXTURE_A, TEXTURE_B}) {
		if kind & bit == 0 do continue
		mesh.diffuse[slot] = int(take_u32(cursor))
		if scrolls {
			u := transmute(f32)take_u32(cursor)
			mesh.scrolls[slot] = [2]f32{u, transmute(f32)take_u32(cursor)}
		}
	}
	if with_water && kind & TEXTURE_SPECULAR != 0 {
		mesh.specular = int(take_u32(cursor))
		if scrolls do take_bytes(cursor, 8) // read by no shader
	}
	stride := int(take_u32(cursor))
	take_u32(cursor) // vertex format code
	indices := take_bytes(cursor, 2 * int(take_u32(cursor)))
	vertex_count := int(take_u32(cursor))
	mesh.vertices = take_bytes(cursor, stride * vertex_count)
	if cursor.failed do return {}, .Bad_Layout

	diffuse_count := (kind & TEXTURE_A != 0 ? 1 : 0) + (kind & TEXTURE_B != 0 ? 1 : 0)
	layout, known := mesh_layout(diffuse_count, mesh.specular != nil, stride)
	if !known do return {}, .Unsupported
	mesh.layout = layout
	mesh.triangles = take_triangles(indices, 0, vertex_count, allocator) or_return
	return mesh, .None
}

// The plain and the water vertices, as their shaders declare them. Water's specular uv follows its diffuse ones.
// Two puddle meshes have a specular texture and no diffuse one; their layout is not declared anywhere (guess:
// water's without the diffuse uv).
@(private = "file")
mesh_layout :: proc(diffuse_count: int, has_specular: bool, stride: int) -> (Vertex_Layout, bool) {
	switch {
	case has_specular && diffuse_count == 0 && stride == 0x28:
		return {stride = 0x28, normal = 0x0c, colour = 0x18, specular_uv = 0x1c, specular_strength = 0x24}, true
	case !has_specular && diffuse_count == 1 && stride == 0x18:
		return {stride = 0x18, colour = 0x0c, diffuse_uvs = {0x10, nil}}, true
	case !has_specular && diffuse_count == 2 && stride == 0x20:
		return {stride = 0x20, colour = 0x0c, diffuse_uvs = {0x10, 0x18}}, true
	case has_specular && diffuse_count == 1 && stride == 0x30:
		return {stride = 0x30, normal = 0x0c, colour = 0x18, diffuse_uvs = {0x1c, nil}, specular_uv = 0x24, specular_strength = 0x2c}, true
	case has_specular && diffuse_count == 2 && stride == 0x38:
		return {stride = 0x38, normal = 0x0c, colour = 0x18, diffuse_uvs = {0x1c, 0x24}, specular_uv = 0x2c, specular_strength = 0x34}, true
	}
	return {}, false
}

// Triangle corners from u16 indices that count from first; every one must name one of the count vertices.
@(private = "file")
take_triangles :: proc(indices: []u8, first, count: int, allocator := context.allocator) -> ([][3]u16, Read_Error) {
	if len(indices) % 6 != 0 do return nil, .Bad_Layout
	triangles := make([][3]u16, len(indices) / 6, allocator)
	for &triangle, index in triangles {
		for &corner, slot in triangle {
			value := int(word16(indices, 6 * index + 2 * slot)) - first
			if value < 0 || value >= count do return nil, .Bad_Layout
			corner = u16(value)
		}
	}
	return triangles, .None
}

@(private = "file")
fits :: proc(cursor: ^Cursor, count, least_bytes: int) -> bool {
	return !cursor.failed && count >= 0 && count <= (cursor.end - cursor.at) / least_bytes
}

@(private = "file")
take_bytes :: proc(cursor: ^Cursor, count: int) -> []u8 {
	if cursor.failed || count < 0 || !inside(cursor.data[:cursor.end], cursor.at, count) {
		cursor.failed = true
		return nil
	}
	bytes := cursor.data[cursor.at:][:count]
	cursor.at += count
	return bytes
}

@(private = "file")
take_u32 :: proc(cursor: ^Cursor) -> u32 {
	bytes := take_bytes(cursor, 4)
	return cursor.failed ? 0 : word32(bytes, 0)
}

@(private = "file")
take_u8 :: proc(cursor: ^Cursor) -> u8 {
	bytes := take_bytes(cursor, 1)
	return cursor.failed ? 0 : bytes[0]
}

@(private = "file")
take_vector :: proc(cursor: ^Cursor) -> (vector: [3]f32) {
	for &axis in vector do axis = transmute(f32)take_u32(cursor)
	return
}

@(private = "file")
take_transform :: proc(cursor: ^Cursor) -> (transform: [4][4]f32) {
	for &row in transform do for &cell in row do cell = transmute(f32)take_u32(cursor)
	return
}

@(private = "file")
take_name :: proc(cursor: ^Cursor, allocator := context.allocator) -> string {
	end := cursor.at
	for end < cursor.end && end - cursor.at < RENDER_MOST_NAME_BYTES && cursor.data[end] != 0 do end += 1
	if end >= cursor.end || cursor.data[end] != 0 {
		cursor.failed = true
		return ""
	}
	name := strings.clone(string(cursor.data[cursor.at:end]), allocator)
	cursor.at = end + 1
	return name
}
