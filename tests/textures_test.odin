package tests

import "core:fmt"
import "core:os"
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
	put_file(test, fmt.tprintf("%s/Textures/seat.tga", game), "seat")
	put_file(test, fmt.tprintf("%s/outside.dds", root), "outside")
	testing.expect(test, os.symlink(fmt.tprintf("%s/outside.dds", root), fmt.tprintf("%s/SGS/textures/link.dds", game)) == nil)
	archive := build_zip(
		{
			stored("track-1_O_textures/dry/new/Road.dds", transmute([]u8)string("road")),
			stored("track-1_O_textures/shadow_0.dat", transmute([]u8)string("shadow")),
		},
	)
	put_file(test, fmt.tprintf("%s/Maps/track-1_O_textures.rbz", game), string(archive))

	testing.expect_value(test, importer.export_textures(game, out), importer.Export_Error.None)
	expect_file(test, fmt.tprintf("%s/textures/c_xsara/body.dds", out), "body")
	expect_file(test, fmt.tprintf("%s/textures/common/flare/sun.dds", out), "sun")
	expect_file(test, fmt.tprintf("%s/textures/track-1_o/dry/new/road.dds", out), "road")
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/common/seat.tga", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/sgs/link.dds", out)))
	testing.expect(test, !os.exists(fmt.tprintf("%s/textures/track-1_o/shadow_0.dat", out)))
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

@(private = "file")
put_file :: proc(test: ^testing.T, path, text: string) {
	testing.expect(test, os.write_entire_file_from_bytes(path, transmute([]u8)text) == nil)
}

@(private = "file")
expect_file :: proc(test: ^testing.T, path, text: string) {
	data, error := os.read_entire_file_from_path(path, context.temp_allocator)
	testing.expect(test, error == nil && string(data) == text, path)
}
