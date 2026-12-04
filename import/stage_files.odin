package main

import "core:slice"
import "core:strings"
import sim "../sim"

// The physics files of a stage: .col (ground and brake walls), .mat (surface maps), .trk (route) and .dls
// (timing lines). All little endian, in the stage's frame: metres, Z up.
STAGE_MOST_BYTES :: 64 << 20
ROUTE_MOST_POINTS :: 10000 // the original copied no more
SURFACE_MOST_SETS :: 64
SURFACE_MAP_SIDE :: 16
SURFACE_MAP_BYTES :: SURFACE_MAP_SIDE * SURFACE_MAP_SIDE

GROUND_NODE_BYTES :: 0x20
GROUND_TRIANGLE_BYTES :: 0x12
BRAKE_WALL_NODE_BYTES :: 0x18

// One ground triangle as the .col gives it.
Stage_Triangle :: struct {
	corners: [3][3]f32,
	maps:    [2]u8, // A and B, into the surface set's maps; an index past them reads as the game's Undefined
	uvs:     [3][4]u8, // per corner: u, v on map A, then on map B, 0..15
	// per corner, 0..31: the blend from map A's surface to map B's, then a weight only the rigid body's ray down
	// reads, for what is not known
	weights: [3][2]u8,
	flags:   [2]bool, // the bit beside each weight; what reads it is not known
}

// One set of surface maps: the surface ids each 16 x 16 map holds, row by row.
Surface_Set :: struct {
	name: string, // area, "standard", wetness, wear: "arctic standard dry new"
	maps: [][SURFACE_MAP_BYTES]u8,
}

Timing_Lines :: struct {
	start:  Maybe(f32), // m along the route
	finish: Maybe(f32),
	splits: []f32,
}

// Every chunk's triangles, chunk by chunk, each chunk's tree first child first. The root chunk only grafts the
// chunks together and holds none.
read_ground :: proc(data: []u8, allocator := context.allocator) -> ([]Stage_Triangle, Read_Error) {
	if !is_ground_file(data) do return nil, .Bad_Layout
	chunk_count, table := int(word32(data, 8)), int(word32(data, 12))
	if chunk_count > len(data) / 4 || !inside(data, table, 4 * chunk_count) do return nil, .Bad_Layout
	triangles := make([dynamic]Stage_Triangle, allocator)
	stack := make([dynamic]int, context.temp_allocator)
	for index in 0 ..< chunk_count {
		chunk := int(word32(data, table + 4 * index))
		if !inside(data, chunk, 0x14) do return nil, .Bad_Layout
		vertex_count := int(word32(data, chunk + 8))
		vertices, nodes := chunk + int(word32(data, chunk + 12)), chunk + int(word32(data, chunk + 16))
		if vertex_count > len(data) / 12 || !inside(data, vertices, 12 * vertex_count) do return nil, .Bad_Layout
		append(&stack, nodes)
		// links that loop cannot visit more nodes than the file has room for
		for visits := 0; len(stack) > 0; visits += 1 {
			node := pop(&stack)
			if visits > len(data) / GROUND_NODE_BYTES || !inside(data, node, GROUND_NODE_BYTES) do return nil, .Bad_Layout
			count, link := int(word32(data, node + 0x18) & 0x1fffff), int(word32(data, node + 0x1c))
			if count == 0 {
				if link != 0 do append(&stack, nodes + link + GROUND_NODE_BYTES, nodes + link)
				continue
			}
			if !inside(data, nodes + link, count * GROUND_TRIANGLE_BYTES) do return nil, .Bad_Layout
			for slot in 0 ..< count {
				triangle, error := read_triangle(data, nodes + link + slot * GROUND_TRIANGLE_BYTES, vertices, vertex_count)
				if error != .None do return nil, error
				append(&triangles, triangle)
			}
		}
	}
	return triangles[:], .None
}

@(private = "file")
read_triangle :: proc(data: []u8, at, vertices, vertex_count: int) -> (triangle: Stage_Triangle, error: Read_Error) {
	for corner in 0 ..< 3 {
		index := int(word16(data, at + 2 * corner))
		if index >= vertex_count do return {}, .Bad_Layout
		for axis in 0 ..< 3 do triangle.corners[corner][axis] = transmute(f32)word32(data, vertices + 12 * index + 4 * axis)
	}
	for set in 0 ..< 2 {
		word := word16(data, at + 6 + 2 * set)
		triangle.flags[set] = word & 0x8000 != 0
		triangle.maps[set] = data[at + 10 + set]
		for corner in 0 ..< 3 {
			triangle.weights[corner][set] = u8(word >> (5 * u16(corner)) & 31)
			nibbles := data[at + 12 + 3 * set + corner]
			triangle.uvs[corner][2 * set] = nibbles & 15
			triangle.uvs[corner][2 * set + 1] = nibbles >> 4
		}
	}
	return
}

// The quads the root chunk's 2D tree lists, by their first point. The points run in a strip, so a quad's corners
// are four points from its first, not every fourth point. A stage without walls gives none.
read_brake_walls :: proc(data: []u8, allocator := context.allocator) -> ([]sim.Brake_Wall_Quad, Read_Error) {
	if !is_ground_file(data) do return nil, .Bad_Layout
	root := int(word32(data, 4))
	if !inside(data, root, 0x18) do return nil, .Bad_Layout
	quads := make([dynamic]sim.Brake_Wall_Quad, allocator)
	if word32(data, root + 0x14) == 0 do return quads[:], .None
	walls := root + int(word32(data, root + 0x14))
	if !inside(data, walls, 16) do return nil, .Bad_Layout
	point_count := int(word32(data, walls + 4))
	points, tree := walls + int(word32(data, walls + 8)), walls + int(word32(data, walls + 12))
	if point_count > len(data) / 8 || !inside(data, points, 8 * point_count) do return nil, .Bad_Layout

	entries := make([dynamic]u16, context.temp_allocator)
	stack := make([dynamic]int, context.temp_allocator)
	append(&stack, tree)
	for visits := 0; len(stack) > 0; visits += 1 {
		node := pop(&stack)
		if visits > len(data) / BRAKE_WALL_NODE_BYTES || !inside(data, node, BRAKE_WALL_NODE_BYTES) do return nil, .Bad_Layout
		count, link := int(word32(data, node + 16)), int(word32(data, node + 20))
		if count == 0 {
			if link != 0 do append(&stack, tree + link + BRAKE_WALL_NODE_BYTES, tree + link)
			continue
		}
		if !inside(data, tree + link, 2 * count) do return nil, .Bad_Layout
		for slot in 0 ..< count do append(&entries, word16(data, tree + link + 2 * slot))
	}
	slice.sort_by(entries[:], proc(left, right: u16) -> bool {
		return left & 0x3fff < right & 0x3fff || left & 0x3fff == right & 0x3fff && left < right
	})
	for entry in entries {
		first := int(entry & 0x3fff)
		if first + 4 > point_count do return nil, .Bad_Layout
		quad: sim.Brake_Wall_Quad
		for &corner, index in quad.corners {
			corner = {transmute(f32)word32(data, points + 8 * (first + index)), transmute(f32)word32(data, points + 8 * (first + index) + 4)}
		}
		quad.kind = entry & 0x4000 != 0 ? .Penetration : entry & 0x8000 != 0 ? .Water : .Wall
		append(&quads, quad)
	}
	return quads[:], .None
}

@(private = "file")
is_ground_file :: proc(data: []u8) -> bool {
	return len(data) <= STAGE_MOST_BYTES && inside(data, 0, 16) && string(data[:4]) == "OC7R"
}

// Each set: its name, then its maps, each a width, a height and its bytes. Every map is 16 x 16.
read_surface_sets :: proc(data: []u8, allocator := context.allocator) -> ([]Surface_Set, Read_Error) {
	if len(data) > STAGE_MOST_BYTES || !inside(data, 0, 4) do return nil, .Bad_Layout
	set_count := int(word32(data, 0))
	if set_count > SURFACE_MOST_SETS do return nil, .Too_Large
	sets := make([]Surface_Set, set_count, allocator)
	at := 4
	for &set in sets {
		end := at
		for end < len(data) && data[end] != 0 do end += 1
		if end >= len(data) || !inside(data, end + 1, 4) do return nil, .Bad_Layout
		set.name = strings.clone(string(data[at:end]), allocator)
		map_count := int(word32(data, end + 1))
		at = end + 5
		if map_count > 256 do return nil, .Too_Large // a triangle names a map by a byte
		set.maps = make([][SURFACE_MAP_BYTES]u8, map_count, allocator)
		for &surface_map in set.maps {
			if !inside(data, at, 8 + SURFACE_MAP_BYTES) do return nil, .Bad_Layout
			if word32(data, at) != SURFACE_MAP_SIDE || word32(data, at + 4) != SURFACE_MAP_SIDE do return nil, .Unsupported
			copy(surface_map[:], data[at + 8:][:SURFACE_MAP_BYTES])
			at += 8 + SURFACE_MAP_BYTES
		}
	}
	if at != len(data) do return nil, .Bad_Layout
	return sets, .None
}

// The .trk's first record of type 3 and this kind. Records are a header length (8), type, kind, data length, then
// the data.
@(private = "file")
find_track_record :: proc(data: []u8, kind: u32) -> (record: []u8, error: Read_Error) {
	if len(data) > STAGE_MOST_BYTES do return nil, .Too_Large
	for at := 0; at < len(data); {
		if !inside(data, at, 16) || word32(data, at) != 8 do return nil, .Bad_Layout
		body, length := at + 16, int(word32(data, at + 12))
		if !inside(data, body, length) do return nil, .Bad_Layout
		if word32(data, at + 4) == 3 && word32(data, at + 8) == kind do return data[body:][:length], .None
		at = body + length
	}
	return nil, .Missing
}

// The route spline: the .trk's record 3, 0x14.
read_route :: proc(data: []u8, allocator := context.allocator) -> (points: []sim.Route_Point, error: Read_Error) {
	record := find_track_record(data, 0x14) or_return
	if len(record) < 4 do return nil, .Bad_Layout
	count := int(word32(record, 0))
	if count > (len(record) - 4) / 32 do return nil, .Bad_Layout
	points = make([]sim.Route_Point, min(count, ROUTE_MOST_POINTS), allocator)
	for &point, index in points {
		value: [7]f32
		for &number, slot in value do number = transmute(f32)word32(record, 4 + 32 * index + 4 * slot)
		point = {{value[0], value[1], value[2]}, {value[3], value[4], value[5]}, value[6]}
	}
	return points, .None
}

PROP_MOST_SHAPES :: 0x2000 // the original's table room
PROP_MOST_POINTS :: 30 // a shape's room in the original
PROP_MOST_TRIANGLES :: 56

// A collision shape the stage's props share, and the props that stand on it. In the stage's frame.
Prop_Shape :: struct {
	name:       string,
	kind:       u32, // the game's prop kind, which picks the prop's definition
	surface:    u8,
	one_off:    bool, // placed by hand, one prop; the original dropped its rotation
	volume:     Prop_Volume,
	points:     [][3]f32,
	triangles:  []Prop_Triangle,
	placements: []Prop_Instance,
}
// as the file holds them; which axis a half size runs along is the export's question
Prop_Box :: struct {
	centre:     [3]f32,
	half_sizes: [3]f32,
}
Prop_Sphere :: struct {
	centre: [3]f32,
	radius: f32,
}
Prop_Volume :: union {
	Prop_Box,
	Prop_Sphere,
}
Prop_Triangle :: struct {
	surface: u8,
	corners: [3]u32, // into points
}
Prop_Instance :: struct {
	handle:   u32, // the render object instance that moves with it
	position: [3]f32,
	scale:    [3]f32,
	rotation: quaternion128,
}

// The props' collision shapes: the .trk's record 3, 0x16. A stage without the record has none.
read_prop_shapes :: proc(data: []u8, allocator := context.allocator) -> ([]Prop_Shape, Read_Error) {
	record, error := find_track_record(data, 0x16)
	if error == .Missing do return nil, .None
	if error != .None do return nil, error
	cursor := Cursor{record, 0, len(record), false}
	count := int(take_u32(&cursor))
	if count > PROP_MOST_SHAPES do return nil, .Too_Large
	if !fits(&cursor, count, 1) do return nil, .Bad_Layout
	shapes := make([]Prop_Shape, count, allocator)
	for &shape in shapes {
		shape.name = take_name(&cursor, allocator)
		shape.kind = take_u32(&cursor)
		shape.surface = take_u8(&cursor)
		shape.one_off = take_u8(&cursor) != 0
		switch take_u32(&cursor) {
		case 0:
		case 1:
			shape.volume = Prop_Box{take_vector(&cursor), take_vector(&cursor)}
		case 2:
			shape.volume = Prop_Sphere{take_vector(&cursor), take_f32(&cursor)}
		case:
			return nil, .Unsupported
		}
		point_count := int(take_u32(&cursor))
		if point_count > PROP_MOST_POINTS do return nil, .Too_Large
		if !fits(&cursor, point_count, 12) do return nil, .Bad_Layout
		shape.points = make([][3]f32, point_count, allocator)
		for &point in shape.points do point = take_vector(&cursor)
		triangle_count := int(take_u32(&cursor))
		if triangle_count > PROP_MOST_TRIANGLES do return nil, .Too_Large
		if !fits(&cursor, triangle_count, 13) do return nil, .Bad_Layout
		shape.triangles = make([]Prop_Triangle, triangle_count, allocator)
		for &triangle in shape.triangles {
			triangle.surface = take_u8(&cursor)
			for &corner in triangle.corners {
				corner = take_u32(&cursor)
				if int(corner) >= point_count do return nil, .Bad_Layout
			}
		}
		instance_count := int(take_u32(&cursor))
		if !fits(&cursor, instance_count, 44) do return nil, .Bad_Layout
		shape.placements = make([]Prop_Instance, instance_count, allocator)
		for &instance in shape.placements {
			instance.handle = take_u32(&cursor)
			instance.position = take_vector(&cursor)
			instance.scale = take_vector(&cursor)
			parts: [4]f32
			for &part in parts do part = take_f32(&cursor)
			instance.rotation = quaternion(real = parts[3], imag = parts[0], jmag = parts[1], kmag = parts[2])
		}
		if cursor.failed do return nil, .Bad_Layout
	}
	if cursor.failed || cursor.at != cursor.end do return nil, .Bad_Layout
	return shapes, .None
}

// The start, finish and split events of the .dls's set named Driveline (any case). Other events (pacenotes and
// such) are left.
read_timing_lines :: proc(data: []u8, allocator := context.allocator) -> (Timing_Lines, Read_Error) {
	if len(data) > STAGE_MOST_BYTES do return {}, .Too_Large
	if !inside(data, 0, 0x38) || string(data[:8]) != "MINAATAD" || word32(data, 8) != 0x12 || word32(data, 12) != 0 do return {}, .Bad_Layout
	sets, names := int(word32(data, 0x10)), int(word32(data, 0x10 + 4 * 7))
	if !inside(data, sets, 4) || !inside(data, names, 4) do return {}, .Bad_Layout
	set_count, names_size := int(word32(data, sets)), int(word32(data, names))
	if set_count > len(data) / 8 || !inside(data, sets + 4, 8 * set_count) || !inside(data, names + 4, names_size) do return {}, .Bad_Layout
	text := data[names + 4:][:names_size]
	for index in 0 ..< set_count {
		record := int(word32(data, sets + 4 + 8 * index))
		if !inside(data, record, 17 * 4) do return {}, .Bad_Layout
		name_at := int(word32(data, record))
		end := name_at
		for end < len(text) && text[end] != 0 do end += 1
		if end >= len(text) do return {}, .Bad_Layout
		if !strings.equal_fold(string(text[name_at:end]), "Driveline") do continue

		event_count, events := int(word32(data, record + 6 * 4)), int(word32(data, record + 14 * 4))
		if event_count > len(data) / 12 || !inside(data, events, 12 * event_count) do return {}, .Bad_Layout
		lines: Timing_Lines
		splits := make([dynamic]f32, allocator)
		for event in 0 ..< event_count {
			distance := transmute(f32)word32(data, events + 12 * event + 8)
			switch word32(data, events + 12 * event) {
			case 0x15:
				lines.start = distance
			case 0x16:
				lines.finish = distance
			case 0x17:
				append(&splits, distance)
			}
		}
		lines.splits = splits[:]
		return lines, .None
	}
	return {}, .Missing
}
