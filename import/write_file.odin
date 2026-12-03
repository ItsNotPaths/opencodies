package main

import "core:fmt"
import "core:os"

// The whole file or none of it: a fresh temp file beside it, synced, then renamed over it.
write_file_whole :: proc(path: string, data: []u8) -> bool {
	@(static) count: int
	count += 1
	temp := fmt.tprintf("%s.%d.%d.tmp", path, os.get_pid(), count)
	file, open_error := os.open(temp, {.Write, .Create, .Excl}, os.Permissions_Default_File)
	if open_error != nil do return false
	written, write_error := os.write(file, data)
	synced := write_error == nil && written == len(data) && os.sync(file) == nil
	os.close(file)
	if !synced || os.rename(temp, path) != nil {
		os.remove(temp)
		return false
	}
	return true
}

// The folder and its parents; one already there is fine.
make_folder :: proc(path: string) -> bool {
	error := os.make_directory_all(path)
	return error == nil || error == os.General_Error.Exist
}
