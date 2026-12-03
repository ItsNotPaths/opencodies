package tests

import "core:fmt"
import "core:os"
import "core:testing"
import importer "../import"

@(test)
write_file_whole_replaces_and_cleans_up :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	folder := fmt.tprintf("/dev/shm/rbr-write-test-%d", os.get_pid())
	testing.expect(test, os.make_directory(folder) == nil)
	defer os.remove_all(folder)
	path := fmt.tprintf("%s/car.forms", folder)

	testing.expect(test, importer.write_file_whole(path, transmute([]u8)string("(car :old 1)\n")))
	testing.expect(test, importer.write_file_whole(path, transmute([]u8)string("(car :new 2)\n")))
	data, error := os.read_entire_file_from_path(path, context.temp_allocator)
	testing.expect(test, error == nil && string(data) == "(car :new 2)\n")
	entries, _ := os.read_all_directory_by_path(folder, context.temp_allocator)
	testing.expect_value(test, len(entries), 1) // no temp file left

	testing.expect(test, !importer.write_file_whole(fmt.tprintf("%s/missing/car.forms", folder), {}))
}
