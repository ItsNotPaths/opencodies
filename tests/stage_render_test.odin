package tests

import "core:encoding/endian"
import "core:os"
import "core:slice"
import "core:testing"
import importer "../import"

@(test)
render_ground_chunks_keep_their_slice_textures_and_detail :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := render_file()
	render, error := importer.read_stage_render(file.data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	if error != .None do return
	testing.expect_value(test, len(render.blocks), 1)
	block := render.blocks[0]
	testing.expect_value(test, len(block.ground[.Near]), 1)
	testing.expect_value(test, len(block.ground[.Any]), 1)
	testing.expect_value(test, len(block.ground[.Far]), 1)
	if len(block.ground[.Near]) != 1 || len(block.ground[.Any]) != 1 || len(block.ground[.Far]) != 1 do return
	testing.expect_value(test, block.lod_centre, [3]f32{10, 20, 30})
	testing.expect_value(test, block.box_centre, [3]f32{11, 21, 31})

	near := block.ground[.Near][0]
	testing.expect_value(test, near.layout.stride, 0x20)
	testing.expect_value(test, len(near.vertices), 3 * 0x20)
	testing.expect(test, slice.equal(near.triangles, [][3]u16{{0, 1, 2}}))
	testing.expect_value(test, near.diffuse, [2]Maybe(int){4, 9})
	testing.expect_value(test, near.specular, nil)
	testing.expect_value(test, near.shadow, nil)

	// indices 3, 2, 1 of the pool, from vertex 1: corners 2, 1, 0 of its own three
	far := block.ground[.Far][0]
	testing.expect(test, slice.equal(far.triangles, [][3]u16{{2, 1, 0}}))
	testing.expect_value(test, transmute(f32)endian.unchecked_get_u32le(far.vertices), 1) // x of pool vertex 1

	shadowed := block.ground[.Any][0]
	testing.expect_value(test, shadowed.layout.shadow_uv, 0x20)
	testing.expect_value(test, shadowed.shadow, 3)
}

@(test)
render_foliage_props_and_water_keep_their_data :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := render_file()
	render, error := importer.read_stage_render(file.data[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	if error != .None do return

	foliage := render.blocks[0].foliage
	testing.expect_value(test, len(foliage), 3)
	if len(foliage) == 3 {
		testing.expect_value(test, foliage[0].mesh.diffuse[0], 7)
		testing.expect_value(test, foliage[0].mesh.layout.sway, 0x18)
		far, has_far := foliage[0].far.?
		testing.expect(test, has_far && slice.equal(far, [][3]u16{{2, 1, 0}}))
		_, has_none := foliage[1].far.?
		testing.expect(test, !has_none) // none: nothing far
		same, has_same := foliage[2].far.?
		testing.expect(test, has_same && slice.equal(same, foliage[2].mesh.triangles)) // the near triangles again
	}

	testing.expect_value(test, len(render.props), 1)
	if len(render.props) == 1 {
		stop := render.props[0]
		testing.expect_value(test, stop.name, "RS_STOP")
		testing.expect_value(test, stop.shape_kind, 2)
		testing.expect_value(test, stop.meshes[0].diffuse, [2]Maybe(int){5, nil})
		testing.expect_value(test, len(stop.placements), 1)
		testing.expect_value(test, stop.placements[0].id, 40001)
		testing.expect_value(test, stop.placements[0].transform[3], [4]f32{1, 2, 3, 1})
	}

	testing.expect_value(test, len(render.water), 1)
	if len(render.water) == 1 {
		river := render.water[0].meshes[0]
		testing.expect_value(test, render.water[0].name, "RIVER")
		testing.expect_value(test, river.diffuse[0], 4)
		testing.expect_value(test, river.scrolls[0], [2]f32{0.25, 0.5})
		testing.expect_value(test, river.specular, 1)
		testing.expect_value(test, river.layout.specular_uv, 0x24)
	}
	testing.expect_value(test, render.car_start[3], [4]f32{7, 8, 9, 1})
	testing.expect_value(test, len(render.puddles), 0)
}

@(test)
render_refuses_every_cut_short_file :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := render_file()
	for cut in 0 ..< len(file.data) {
		_, error := importer.read_stage_render(file.data[:cut], context.temp_allocator)
		testing.expectf(test, error != .None, "cut at %d read as whole", cut)
	}
}

@(test)
render_refuses_broken_files :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file := render_file()
	cases := [?]struct {
		name:   string,
		patch:  proc(data: []u8, file: Render_File),
		expect: importer.Read_Error,
	} {
		{"block count past the file", proc(data: []u8, file: Render_File) {put_word(data, file.block_count_at, 0xffff_ffff)}, .Bad_Layout},
		{"chunk type past the pools", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at, 9)}, .Bad_Layout},
		{"chunk type with no known layout", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at, 1)}, .Unsupported},
		{"chunk triangles past its pool", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at + 4 * 4, 3)}, .Bad_Layout},
		{"chunk index past its vertices", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at + 5 * 4, 2)}, .Bad_Layout},
		{"chunk vertices past its pool", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at + 6 * 4, 3)}, .Bad_Layout},
		{"detail list 4", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at + 27 * 4, 4)}, .Bad_Layout},
		{"shadow flag without a shadow uv", proc(data: []u8, file: Render_File) {put_word(data, file.chunk_at + 13 * 4, 0x100)}, .Bad_Layout},
		{"foliage far kind 3", proc(data: []u8, file: Render_File) {data[file.far_kind_at] = 3}, .Bad_Layout},
		{"foliage for another block count", proc(data: []u8, file: Render_File) {put_word(data, file.foliage_count_at, 2)}, .Bad_Layout},
		{"prop placement count past the file", proc(data: []u8, file: Render_File) {put_word(data, file.placement_count_at, 0x0100_0000)}, .Bad_Layout},
		{"name longer than any", proc(data: []u8, file: Render_File) {slice.fill(data[file.name_at:][:importer.RENDER_MOST_NAME_BYTES + 1], 'A')}, .Bad_Layout},
		{"record past the file", proc(data: []u8, file: Render_File) {put_word(data, file.last_record_at + 12, 0xffff_ff00)}, .Bad_Layout},
	}
	for item in cases {
		broken := slice.clone(file.data[:], context.temp_allocator)
		item.patch(broken, file)
		_, error := importer.read_stage_render(broken, context.temp_allocator)
		testing.expectf(test, error == item.expect, "%s: %v", item.name, error)
	}

	twice := slice.concatenate([][]u8{file.data[:], file.data[file.last_record_at:]}, context.temp_allocator)
	_, twice_error := importer.read_stage_render(twice, context.temp_allocator)
	testing.expect_value(test, twice_error, importer.Read_Error.Bad_Layout)
}

// The shipped stage 10, where the game folder is present.
@(test)
render_reads_stage_10 :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	data, read_error := os.read_entire_file_from_path("game/Maps/track-10_O.lbs", context.temp_allocator)
	if read_error != nil do return
	render, error := importer.read_stage_render(data, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	counts: [importer.Detail]int
	foliage := 0
	for block in render.blocks {
		for list, detail in block.ground do counts[detail] += len(list)
		foliage += len(block.foliage)
	}
	testing.expect_value(test, len(render.blocks), 154)
	testing.expect_value(test, counts, [importer.Detail]int{.Near = 388, .Any = 120, .Far = 154})
	testing.expect_value(test, foliage, 344)
}

Render_File :: struct {
	data:               [dynamic]u8,
	block_count_at:     int,
	chunk_at:           int, // the near chunk's words
	foliage_count_at:   int,
	far_kind_at:        int, // the first foliage object's
	placement_count_at: int,
	name_at:            int, // the prop kind's name
	last_record_at:     int,
}

// One block: a type 5 pool of four vertices (x = the vertex's number, z alternating 0 and 1, so triangle 0, 1, 2
// faces up in the game) and two triangles, a type 7 pool for a shadowed chunk; foliage (the first object's first
// vertex sways, its second is still with junk beside), one prop kind, one river, the boxes and the car's start,
// turned a quarter about the height axis.
render_file :: proc() -> (file: Render_File) {
	file.data = make([dynamic]u8, context.temp_allocator)
	data := &file.data

	geometry := begin_record(data, 1, 0)
	file.block_count_at = len(data)
	put32(data, 1)
	put32(data, 0x41000000) // 8.0
	for type in 0 ..< 9 {
		switch type {
		case 5:
			put32(data, 6)
			for index in ([?]u16{0, 1, 2, 3, 2, 1}) do put16(data, index)
			put32(data, 4)
			for vertex in 0 ..< 4 {
				putf(data, f32(vertex), 0, f32(vertex % 2))
				put32(data, 0xff808080)
				putf(data, 0, 0, 0, 0)
			}
		case 7:
			put32(data, 3)
			for index in ([?]u16{0, 1, 2}) do put16(data, index)
			put32(data, 3)
			for _ in 0 ..< 3 * 0x2c do append(data, 0)
		case:
			put32(data, 0)
			put32(data, 0)
		}
	}
	// near: pool 5 indices 0..2 from vertex 0; far: indices 3, 2, 1 from vertex 1; any: the shadowed pool 7
	chunks := [3][28]u32 {
		{0 = 5, 1 = 12, 2 = 5, 3 = 0, 4 = 1, 5 = 3, 6 = 0, 14 = 0xffff_ffff, 16 = 0xffff_ffff, 17 = 2, 18 = 4, 19 = 9, 27 = 1},
		{0 = 5, 1 = 12, 2 = 5, 3 = 3, 4 = 1, 5 = 3, 6 = 1, 14 = 0xffff_ffff, 16 = 0xffff_ffff, 17 = 2, 18 = 4, 19 = 9, 27 = 3},
		{0 = 7, 1 = 13, 2 = 7, 3 = 0, 4 = 1, 5 = 3, 6 = 0, 13 = 0x100, 14 = 3, 16 = 0xffff_ffff, 17 = 2, 18 = 4, 19 = 9, 27 = 2},
	}
	put32(data, u32(len(chunks)))
	file.chunk_at = len(data)
	for chunk in chunks do for word in chunk do put32(data, word)
	putf(data, 10, 20, 30, 1, 1, 1)
	end_record(data, geometry)

	foliage := begin_record(data, 1, 1)
	file.foliage_count_at = len(data)
	put32(data, 1)
	put32(data, 1)
	put32(data, 3) // group one
	for far_kind, object in ([?]u8{2, 0, 1}) {
		put32(data, 0x15)
		put32(data, 0)
		put32(data, 7)
		put32(data, 0) // no extent
		put32(data, 0x24)
		put32(data, 322)
		put32(data, 3)
		for index in ([?]u16{0, 1, 2}) do put16(data, index)
		if object == 0 do file.far_kind_at = len(data)
		append(data, far_kind)
		if far_kind == 2 {
			put32(data, 3)
			for index in ([?]u16{2, 1, 0}) do put16(data, index)
		}
		put32(data, 3)
		for vertex in 0 ..< 3 {
			putf(data, 0, 0, 0)
			put32(data, 0xff808080)
			putf(data, 0, 0)
			sway := object == 0 && vertex == 0 ? [3]f32{0.5, 1.1, 2} : object == 0 && vertex == 1 ? [3]f32{0, 99, 99} : {}
			putf(data, sway.x, sway.y, sway.z)
		}
		putf(data, 0, 0, 0, 1, 1, 1)
	}
	put32(data, 0) // group two
	end_record(data, foliage)

	props := begin_record(data, 1, 6)
	put32(data, 1)
	file.name_at = len(data)
	append(data, ..transmute([]u8)string("RS_STOP\x00"))
	append(data, 2)
	put32(data, 1)
	put_mesh(data, 0x15, {5}, 0x18)
	file.placement_count_at = len(data)
	put32(data, 1)
	put32(data, 40001)
	putf(data, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 2, 3, 1)
	end_record(data, props)

	water := begin_record(data, 1, 8)
	put32(data, 1)
	append(data, ..transmute([]u8)string("RIVER\x00"))
	append(data, 0)
	put32(data, 1)
	put32(data, 0xd7)
	put32(data, 0)
	put32(data, 4)
	putf(data, 0.25, 0.5)
	put32(data, 1)
	putf(data, 0, 0)
	put32(data, 0x30)
	put32(data, 0x152)
	put32(data, 3)
	for index in ([?]u16{0, 1, 2}) do put16(data, index)
	put32(data, 3)
	for _ in 0 ..< 3 * 0x30 do append(data, 0)
	end_record(data, water)

	boxes := begin_record(data, 2, 0x0a)
	put32(data, 1)
	putf(data, 11, 21, 31, 2, 2, 2)
	end_record(data, boxes)

	file.last_record_at = len(data)
	start := begin_record(data, 2, 0x0b)
	putf(data, 0, 0, -1, 0, 0, 1, 0, 0, 1, 0, 0, 0, 7, 8, 9, 1)
	putf(data, 7, 8, 9, 0, 0, 0)
	end_record(data, start)
	return
}

@(private = "file")
put_mesh :: proc(data: ^[dynamic]u8, kind: u32, textures: []u32, stride: int) {
	put32(data, kind)
	put32(data, 0)
	for texture in textures do put32(data, texture)
	put32(data, u32(stride))
	put32(data, 0x142)
	put32(data, 3)
	for index in ([?]u16{0, 1, 2}) do put16(data, index)
	put32(data, 3)
	for _ in 0 ..< 3 * stride do append(data, 0)
}

@(private = "file")
begin_record :: proc(data: ^[dynamic]u8, type, kind: u32) -> int {
	at := len(data)
	put32(data, 8)
	put32(data, type)
	put32(data, kind)
	put32(data, 0)
	return at
}

@(private = "file")
end_record :: proc(data: ^[dynamic]u8, at: int) {
	endian.unchecked_put_u32le(data[at + 12:], u32(len(data) - at - 16))
}

@(private = "file")
put32 :: proc(data: ^[dynamic]u8, value: u32) {
	bytes: [4]u8
	endian.unchecked_put_u32le(bytes[:], value)
	append(data, ..bytes[:])
}

@(private = "file")
put_word :: proc(data: []u8, at: int, value: u32) {
	endian.unchecked_put_u32le(data[at:], value)
}

@(private = "file")
put16 :: proc(data: ^[dynamic]u8, value: u16) {
	bytes: [2]u8
	endian.unchecked_put_u16le(bytes[:], value)
	append(data, ..bytes[:])
}

@(private = "file")
putf :: proc(data: ^[dynamic]u8, values: ..f32) {
	for value in values do put32(data, transmute(u32)value)
}
