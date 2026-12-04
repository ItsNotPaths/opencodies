package tests

import "core:encoding/endian"
import "core:fmt"
import "core:os"
import "core:slice"
import "core:testing"
import importer "../import"

@(test)
textures_copy_every_dds_and_nothing_else :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	root := fmt.tprintf("/dev/shm/rbr-textures-test-%d", os.get_pid())
	defer os.remove_all(root)
	game, out := fmt.tprintf("%s/game", root), fmt.tprintf("%s/out", root)
	for folder in importer.CAR_FOLDERS do testing.expect(test, os.make_directory_all(fmt.tprintf("%s/Cars/%s/textures", game, folder)) == nil)
	for folder in importer.TEXTURE_FOLDERS do testing.expect(test, os.make_directory_all(fmt.tprintf("%s/%s", game, folder.source)) == nil)
	testing.expect(test, os.make_directory_all(fmt.tprintf("%s/Textures/flare", game)) == nil)
	testing.expect(test, os.make_directory_all(fmt.tprintf("%s/Maps", game)) == nil)

	put_file(test, fmt.tprintf("%s/Cars/XSARA/textures/Body.DDS", game), "body")
	put_file(test, fmt.tprintf("%s/Textures/flare/Sun.dds", game), "sun")
	seat := tga_header(2, 1, 1, 24)
	append(&seat, 1, 2, 3)
	put_file(test, fmt.tprintf("%s/Textures/Seat.tga", game), string(seat[:]))
	put_file(test, fmt.tprintf("%s/Textures/notes.txt", game), "notes")
	put_file(test, fmt.tprintf("%s/outside.dds", root), "outside")
	testing.expect(test, os.symlink(fmt.tprintf("%s/outside.dds", root), fmt.tprintf("%s/SGS/textures/link.dds", game)) == nil)
	archive := build_zip(
		{
			stored("track-1_O_textures/dry/new/Road.dds", transmute([]u8)string("road")),
			stored("track-1_O_textures/shadow_0.dat", []u8{2, 0, 0, 0, 1, 0, 0, 0, 178, 255}),
		},
	)
	put_file(test, fmt.tprintf("%s/Maps/track-1_O_textures.rbz", game), string(archive))

	testing.expect_value(test, importer.export_textures(game, out), importer.Export_Error.None)
	expect_file(test, fmt.tprintf("%s/textures/c_xsara/body.dds", out), "body")
	expect_file(test, fmt.tprintf("%s/textures/common/flare/sun.dds", out), "sun")
	expect_file(test, fmt.tprintf("%s/textures/track-1_o/dry/new/road.dds", out), "road")
	testing.expect(test, os.exists(fmt.tprintf("%s/textures/common/seat.dds", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/common/seat.tga", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/common/notes.txt", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/sgs/link.dds", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/track-1_o/shadow_0.dat", out)))
	shadow, shadow_error := os.read_entire_file_from_path(fmt.tprintf("%s/textures/track-1_o/shadow_0.dds", out), context.temp_allocator)
	testing.expect(test, shadow_error == nil && slice.equal(shadow[importer.DDS_HEADER_BYTES:], []u8{178, 255}))
}

@(test)
shadow_map_becomes_luminance_dds :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	dds, error := importer.shadow_to_dds([]u8{3, 0, 0, 0, 2, 0, 0, 0, 0, 178, 255, 200, 201, 202}, context.temp_allocator)
	testing.expect_value(test, error, importer.Convert_Error.None)
	testing.expect_value(test, endian.unchecked_get_u32le(dds[12:]), 2) // height
	testing.expect_value(test, endian.unchecked_get_u32le(dds[16:]), 3) // width
	testing.expect_value(test, endian.unchecked_get_u32le(dds[20:]), 3) // row pitch: one byte a pixel
	testing.expect_value(test, endian.unchecked_get_u32le(dds[80:]), 0x20000) // luminance
	testing.expect_value(test, endian.unchecked_get_u32le(dds[88:]), 8)
	testing.expect(test, slice.equal(dds[importer.DDS_HEADER_BYTES:], []u8{0, 178, 255, 200, 201, 202}))
}

@(test)
shadow_map_refuses_bad_sizes :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	cases := [?]struct {
		data:  []u8,
		error: importer.Convert_Error,
	} {
		{{}, .Bad_Image},
		{{2, 0, 0}, .Bad_Image}, // header cut short
		{{2, 0, 0, 0, 2, 0, 0, 0, 1, 2, 3}, .Bad_Image}, // one pixel missing
		{{2, 0, 0, 0, 1, 0, 0, 0, 1, 2, 3}, .Bad_Image}, // one byte past the pixels
		{{0, 0, 0, 0, 5, 0, 0, 0}, .Bad_Image}, // no width
		{{0, 0, 1, 0, 0, 0, 1, 0}, .Too_Large}, // 65536 x 65536 claimed
		{{255, 255, 255, 255, 255, 255, 255, 255}, .Bad_Image}, // past any size
	}
	for item in cases {
		_, error := importer.shadow_to_dds(item.data, context.temp_allocator)
		testing.expect_value(test, error, item.error)
	}
}

@(test)
tga_becomes_top_down_bgra_dds :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// 2 x 2, rows stored bottom first, BGR
	colour := tga_header(2, 2, 2, 24)
	append(&colour, 0, 0, 255, 0, 255, 0) // bottom: red, green
	append(&colour, 255, 0, 0, 9, 9, 9) // top: blue, grey
	dds, error := importer.tga_to_dds(colour[:], context.temp_allocator)
	testing.expect_value(test, error, importer.Convert_Error.None)
	testing.expect_value(test, len(dds), importer.DDS_HEADER_BYTES + 16)
	testing.expect_value(test, string(dds[:4]), "DDS ")
	testing.expect_value(test, endian.unchecked_get_u32le(dds[12:]), 2) // height
	testing.expect_value(test, endian.unchecked_get_u32le(dds[16:]), 2) // width
	testing.expect_value(test, endian.unchecked_get_u32le(dds[92:]), 0x00ff0000) // red mask: bytes B, G, R, A
	testing.expect(test, slice.equal(dds[importer.DDS_HEADER_BYTES:], []u8{255, 0, 0, 255, 9, 9, 9, 255, 0, 0, 255, 255, 0, 255, 0, 255}))

	grey := tga_header(3, 1, 1, 8)
	append(&grey, 77)
	grey_dds, grey_error := importer.tga_to_dds(grey[:], context.temp_allocator)
	testing.expect(test, grey_error == .None && slice.equal(grey_dds[importer.DDS_HEADER_BYTES:], []u8{77, 77, 77, 255}))
}

@(test)
tga_refuses_short_and_huge_images :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	short := tga_header(2, 4, 4, 32)
	append(&short, 1, 2, 3)
	_, short_error := importer.tga_to_dds(short[:], context.temp_allocator)
	testing.expect_value(test, short_error, importer.Convert_Error.Bad_Image)
	_, empty_error := importer.tga_to_dds({}, context.temp_allocator)
	testing.expect_value(test, empty_error, importer.Convert_Error.Bad_Image)
	huge := tga_header(2, 8192, 8192, 32)
	_, huge_error := importer.tga_to_dds(huge[:], context.temp_allocator)
	testing.expect_value(test, huge_error, importer.Convert_Error.Too_Large)
}

@(test)
capped_read_refuses_a_longer_file :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	path := fmt.tprintf("/dev/shm/rbr-capped-test-%d", os.get_pid())
	defer os.remove(path)
	put_file(test, path, "12345")

	_, error := importer.read_file_capped(path, 4, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.Too_Large)
	data, exact_error := importer.read_file_capped(path, 5, context.temp_allocator)
	testing.expect(test, exact_error == .None && string(data) == "12345")
}

// No id, no colour map, origin bottom left.
@(private = "file")
tga_header :: proc(kind, width, height, bits: int) -> [dynamic]u8 {
	header := make([dynamic]u8, 18, context.temp_allocator)
	header[2] = u8(kind)
	endian.unchecked_put_u16le(header[12:], u16(width))
	endian.unchecked_put_u16le(header[14:], u16(height))
	header[16] = u8(bits)
	return header
}

@(private = "file")
put_file :: proc(test: ^testing.T, path, text: string) {
	testing.expect(test, os.write_entire_file_from_bytes(path, transmute([]u8)text) == nil)
}

@(private = "file")
expect_file :: proc(test: ^testing.T, path, text: string) {
	data, error := os.read_entire_file_from_path(path, context.temp_allocator)
	testing.expect(test, error == nil && string(data) == text, path)
}
