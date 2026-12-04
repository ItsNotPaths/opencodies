package main

import "core:math"
import "core:math/linalg"
import "core:slice"

// A car's model file (.sgc): a 23 byte sign, then records of a header length (12), type, kind, version and data
// length, then the data. All little endian, plain copies. Render space as the stages': Y up, left handed, the car's
// front at -z and its left at +x. Nodes name their parent by identifier, and a parent comes before its children.
CAR_MODEL_SIGN :: "|-|3<|&3|-|()& 5<3|\\|3\x00"
CAR_MODEL_MOST_BYTES :: 16 << 20
CAR_MODEL_HEADER_BYTES :: 12

Car_Node :: struct {
	name:          string,
	identifier:    u32,
	parent:        Maybe(u32), // none: a root
	object_offset: [4][4]f32, // row vectors; moves the node's own vertices into its frame, not its children
	transform:     [4][4]f32, // row vectors, in the parent's frame
	mesh:          Maybe(Car_Mesh),
	hull:          Maybe(Car_Hull),
}

// A collision hull (c_e_*), in the node's frame; only the body's carries the damage zone maps.
Car_Hull :: struct {
	points:    [][3]f32,
	triangles: [][3]u32, // point indexes
	surface:   Maybe(Hull_Surface),
	zone_maps: Maybe([2]Zone_Map), // coll.tga, then coll2.tga
}

// Where each triangle corner samples the zone maps.
Hull_Surface :: struct {
	uvs:     [][2]f32,
	corners: [][3]u32, // uv index of each triangle's corners
}

// A square of zone numbers, a byte each.
Zone_Map :: struct {
	name:  string,
	width: int,
	cells: Maybe([]u8), // width * width, row by row; none when the file leaves them out
}

Car_Mesh :: struct {
	positions:  [][3]f32,
	normals:    [][3]f32,
	uvs:        Maybe([][2]f32),
	triangles:  [][3]u16,
	blocks:     []Face_Block,
	dent:       Maybe(Mesh_Dent), // none: the mesh never moves with damage
}

// How the game dents a mesh: each vertex moves along its own vector by its zones' damage, min(1, the sum of each
// zone's share times its damage) of the full move.
Mesh_Dent :: struct {
	moves:   [][3]f32, // per vertex, render space, at full damage: the file's vector times 100
	zones:   [][4]u8, // per vertex, the four zones whose damage moves it
	weights: [][4]f32, // per vertex, each zone's share
}

// A run of a mesh's triangles drawn with one material.
Face_Block :: struct {
	material:       string,
	first_triangle: int,
	triangle_count: int,
}

@(private = "file")
Car_Record :: enum {
	Mesh,
	Deformable_Mesh,
	Camera,
	Dummy,
	Point,
	Collision,
	Other,
}

@(private = "file")
VERTEX_POSITION_NORMAL :: 0x1
@(private = "file")
VERTEX_UV :: 0x4
@(private = "file")
VERTEX_COLOUR :: 0x10
@(private = "file")
LEAST_FACE_BLOCK_BYTES :: 1 + 4 * 4
@(private = "file")
LEAST_SET_BYTES :: 4
@(private = "file")
SET_ENTRY_BYTES :: 8
@(private = "file")
DENT_ZONES :: 64 // the game read no set past these
@(private = "file")
DENT_FULL :: 100 // the game's damage amount at full: a vertex moves by its vector times this

read_car_model :: proc(data: []u8, allocator := context.allocator) -> (nodes: []Car_Node, error: Read_Error) {
	if len(data) < len(CAR_MODEL_SIGN) || string(data[:len(CAR_MODEL_SIGN)]) != CAR_MODEL_SIGN do return nil, .Bad_Layout
	list := make([dynamic]Car_Node, allocator)
	known := make(map[u32]bool, context.temp_allocator)
	at := len(CAR_MODEL_SIGN)
	for at < len(data) {
		cursor := Cursor{data, at, len(data), false}
		header := take_u32(&cursor)
		type, kind := take_u32(&cursor), take_u32(&cursor)
		take_u32(&cursor) // version
		length := int(take_u32(&cursor))
		if cursor.failed || header != CAR_MODEL_HEADER_BYTES || !inside(data, cursor.at, length) do return nil, .Bad_Layout
		cursor.end = cursor.at + length
		at = cursor.end
		record := car_record(type, kind)
		if record == .Other do continue
		node := take_car_node(&cursor, record, allocator) or_return
		if parent, has := node.parent.?; has && !known[parent] do return nil, .Bad_Layout
		if known[node.identifier] do return nil, .Bad_Layout
		known[node.identifier] = true
		append(&list, node)
	}
	return list[:], .None
}

@(private = "file")
car_record :: proc(type, kind: u32) -> Car_Record {
	switch type {
	case 0:
		if kind == 1 do return .Mesh
		if kind == 3 do return .Deformable_Mesh
	case 2:
		if kind == 0x0b do return .Camera
	case 3:
		if kind == 0x0d do return .Dummy
	case 0x10:
		if kind == 0 do return .Collision
	case 0x16:
		if kind == 0 do return .Point
	}
	return .Other
}

@(private = "file")
take_car_node :: proc(cursor: ^Cursor, record: Car_Record, allocator := context.allocator) -> (node: Car_Node, error: Read_Error) {
	node.name = take_name(cursor, allocator)
	node.identifier = take_u32(cursor)
	if parent := take_u32(cursor); parent != max(u32) do node.parent = parent
	node.object_offset = take_object_offset(cursor)
	if record == .Camera do take_bytes(cursor, 3 * 4) // near, an unknown 1, field of view
	node.transform = take_file_transform(cursor)
	if cursor.failed do return {}, .Bad_Layout
	if record == .Mesh || record == .Deformable_Mesh do node.mesh = take_car_mesh(cursor, record == .Deformable_Mesh, allocator) or_return
	if record == .Collision do node.hull = take_car_hull(cursor, allocator) or_return
	if cursor.failed do return {}, .Bad_Layout
	return node, .None
}

// Position, rotation angle and axis, scale, the scale's frame angle and axis, as the game composed them:
// inverse(frame) * scale * frame * rotation * translation, row vectors.
@(private = "file")
take_object_offset :: proc(cursor: ^Cursor) -> [4][4]f32 {
	position := take_vector(cursor)
	angle := take_f32(cursor)
	axis := take_vector(cursor)
	scale := take_vector(cursor)
	frame_angle := take_f32(cursor)
	frame_axis := take_vector(cursor)

	frame := axis_rotation(frame_angle, frame_axis)
	columns := linalg.matrix4_translate_f32(position) * axis_rotation(angle, axis) * frame * linalg.matrix4_scale_f32(scale) * linalg.transpose(frame)
	return transmute([4][4]f32)columns // column major storage of the column vector form: the row vector form's rows
}

// From the quaternion (axis sin(angle / 2), cos(angle / 2)) the game built; the axis is taken as stored.
@(private = "file")
axis_rotation :: proc(angle: f32, axis: [3]f32) -> matrix[4, 4]f32 {
	half := 0.5 * angle
	sine := math.sin(half)
	return linalg.matrix4_from_quaternion_f32(quaternion(w = math.cos(half), x = axis.x * sine, y = axis.y * sine, z = axis.z * sine))
}

// Twelve floats in three groups of four: group g holds component g of the x, y and z axis rows and the translation.
@(private = "file")
take_file_transform :: proc(cursor: ^Cursor) -> (rows: [4][4]f32) {
	for component in 0 ..< 3 do for row in 0 ..< 4 do rows[row][component] = take_f32(cursor)
	rows[3][3] = 1
	return
}

@(private = "file")
take_car_mesh :: proc(cursor: ^Cursor, deformable: bool, allocator := context.allocator) -> (mesh: Car_Mesh, error: Read_Error) {
	take_bytes(cursor, 6 * 4) // bounds
	count := int(take_u32(cursor))
	flags := take_u32(cursor)
	if flags & VERTEX_POSITION_NORMAL == 0 do return {}, .Unsupported
	if !fits(cursor, count, 24) do return {}, .Bad_Layout
	mesh.positions = make([][3]f32, count, allocator)
	mesh.normals = make([][3]f32, count, allocator)
	for index in 0 ..< count {
		mesh.positions[index] = take_vector(cursor)
		mesh.normals[index] = take_vector(cursor)
	}
	if flags & VERTEX_UV != 0 {
		if !fits(cursor, count, 8) do return {}, .Bad_Layout
		uvs := make([][2]f32, count, allocator)
		for &uv in uvs do uv = {take_f32(cursor), take_f32(cursor)}
		mesh.uvs = uvs
	}
	if flags & VERTEX_COLOUR != 0 do take_bytes(cursor, 4 * count) // all white in every shipped car

	triangle_count := int(take_u32(cursor))
	if !fits(cursor, triangle_count, 6) do return {}, .Bad_Layout
	mesh.triangles = make([][3]u16, triangle_count, allocator)
	for &triangle in mesh.triangles {
		for &corner in triangle {
			bytes := take_bytes(cursor, 2)
			corner = word16(bytes, 0)
			if int(corner) >= count do return {}, .Bad_Layout
		}
	}

	block_count := int(take_u32(cursor))
	if !fits(cursor, block_count, LEAST_FACE_BLOCK_BYTES) do return {}, .Bad_Layout
	mesh.blocks = make([]Face_Block, block_count, allocator)
	for &block in mesh.blocks {
		block.material = take_name(cursor, allocator)
		block.triangle_count = int(take_u32(cursor))
		take_u32(cursor) // first vertex
		take_u32(cursor) // vertex count
		first_index := int(take_u32(cursor))
		block.first_triangle = first_index / 3
		if first_index % 3 != 0 || block.first_triangle > triangle_count || block.triangle_count > triangle_count - block.first_triangle do return {}, .Bad_Layout
	}

	moves: [][3]f32
	if deformable do moves = take_morph(cursor, count, allocator) or_return
	dent := take_zone_sets(cursor, moves, allocator) or_return
	if moves_anything(dent) do mesh.dent = dent
	if cursor.failed do return {}, .Bad_Layout
	return mesh, .None
}

// Morph targets of a vertex vector each; the game moved the vertices along the first one only. None when the mesh
// has no target.
@(private = "file")
take_morph :: proc(cursor: ^Cursor, vertex_count: int, allocator := context.allocator) -> (moves: [][3]f32, error: Read_Error) {
	target_count := int(take_u32(cursor))
	vector_count := int(take_u32(cursor))
	if target_count == 0 do return nil, .None
	if vector_count != vertex_count || !fits(cursor, target_count, 1 + 12 * vector_count) do return nil, .Bad_Layout
	moves = make([][3]f32, vertex_count, allocator)
	for target in 0 ..< target_count {
		take_u8(cursor) // 1 in every file; the game skipped it
		for index in 0 ..< vector_count {
			vector := take_vector(cursor)
			if target == 0 do moves[index] = DENT_FULL * vector
		}
	}
	return moves, .None
}

// Glass with zero vectors, or a mesh with no sets, never moves.
@(private = "file")
moves_anything :: proc(dent: Mesh_Dent) -> bool {
	for move, vertex in dent.moves do if move != {} && dent.weights[vertex] != {} do return true
	return false
}

// A set per zone of (vertex, share) entries. A dented mesh gives each vertex four; a plain mesh's sets were never
// read by the game.
@(private = "file")
take_zone_sets :: proc(cursor: ^Cursor, moves: [][3]f32, allocator := context.allocator) -> (dent: Mesh_Dent, error: Read_Error) {
	set_count := int(take_u32(cursor))
	if !fits(cursor, set_count, LEAST_SET_BYTES) do return {}, .Bad_Layout
	vertex_count := len(moves)
	dent = {moves, make([][4]u8, vertex_count, allocator), make([][4]f32, vertex_count, allocator)}
	filled := make([]u8, vertex_count, context.temp_allocator)
	for zone in 0 ..< set_count {
		entry_count := int(take_u32(cursor))
		if !fits(cursor, entry_count, SET_ENTRY_BYTES) do return {}, .Bad_Layout
		for _ in 0 ..< entry_count {
			vertex := int(take_u32(cursor))
			weight := take_f32(cursor)
			if vertex_count == 0 || zone >= DENT_ZONES do continue
			if vertex >= vertex_count || !(weight >= 0 && weight <= 1) do return {}, .Bad_Layout
			slot := filled[vertex]
			if slot == 4 do return {}, .Unsupported
			dent.zones[vertex][slot], dent.weights[vertex][slot] = u8(zone), weight
			filled[vertex] = slot + 1
		}
	}
	return dent, .None
}

// Points, uvs, then triangles of three point indexes and, when there are uvs, three uv indexes; a byte saying
// whether the two zone maps follow, each a name, a width, a byte saying whether its cells follow, and the cells.
@(private = "file")
take_car_hull :: proc(cursor: ^Cursor, allocator := context.allocator) -> (hull: Car_Hull, error: Read_Error) {
	point_count := int(take_u32(cursor))
	if !fits(cursor, point_count, 12) do return {}, .Bad_Layout
	hull.points = make([][3]f32, point_count, allocator)
	for &point in hull.points do point = take_vector(cursor)
	uv_count := int(take_u32(cursor))
	if !fits(cursor, uv_count, 8) do return {}, .Bad_Layout
	uvs := make([][2]f32, uv_count, allocator)
	for &uv in uvs do uv = {take_f32(cursor), take_f32(cursor)}

	triangle_count := int(take_u32(cursor))
	if !fits(cursor, triangle_count, uv_count > 0 ? 24 : 12) do return {}, .Bad_Layout
	hull.triangles = make([][3]u32, triangle_count, allocator)
	corners := make([][3]u32, uv_count > 0 ? triangle_count : 0, allocator)
	for &triangle, index in hull.triangles {
		triangle = take_indexes(cursor, point_count) or_return
		if uv_count > 0 do corners[index] = take_indexes(cursor, uv_count) or_return
	}
	if uv_count > 0 do hull.surface = Hull_Surface{uvs, corners}

	has_maps := take_flag(cursor) or_return
	if !has_maps do return hull, .None
	maps: [2]Zone_Map
	for &zone_map in maps {
		zone_map.name = take_name(cursor, allocator)
		zone_map.width = int(take_u32(cursor))
		has_cells := take_flag(cursor) or_return
		if !has_cells do continue
		if zone_map.width == 0 || zone_map.width > MOST_ZONE_MAP_WIDTH || !fits(cursor, zone_map.width, zone_map.width) do return {}, .Bad_Layout
		zone_map.cells = slice.clone(take_bytes(cursor, zone_map.width * zone_map.width), allocator)
	}
	if cursor.failed do return {}, .Bad_Layout
	hull.zone_maps = maps
	return hull, .None
}

@(private = "file")
MOST_ZONE_MAP_WIDTH :: 1 << 12

@(private = "file")
take_indexes :: proc(cursor: ^Cursor, count: int) -> (indexes: [3]u32, error: Read_Error) {
	for &index in indexes {
		index = take_u32(cursor)
		if int(index) >= count do return {}, .Bad_Layout
	}
	return indexes, .None
}

// A byte that is 0 or 1.
@(private = "file")
take_flag :: proc(cursor: ^Cursor) -> (flag: bool, error: Read_Error) {
	value := take_u8(cursor)
	if cursor.failed || value > 1 do return false, .Bad_Layout
	return value == 1, .None
}
