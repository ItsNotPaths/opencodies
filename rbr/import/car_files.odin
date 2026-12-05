package main

import "core:fmt"

CARS :: [?]string{"c_xsara", "h_accent", "mg_zr", "m_lancer", "p_206", "s_i2003", "t_coroll", "s_i2000"}
// Each car's model folder under Cars/; Cars.ini lists the slots in the same order.
CAR_FOLDERS :: [len(CARS)]string{"XSARA", "ACCENT", "ZR", "LANCER_EVO_VII", "PEUGEOT_206", "IMPREZA03", "COROLLA", "IMPREZA00"}
SURFACES :: [?]string{"gravel", "snow", "tarmac"}

Car_Files_Error :: enum {
	None,
	Missing_File,
	Bad_File,
}

// A car's files for one surface out of physics.rbz, in the order the game read them; name is the one that failed.
read_car_files :: proc(archive: []Rbz_Entry, car, surface: string, allocator := context.allocator) -> (files: Car_Files, name: string, error: Car_Files_Error) {
	files.defs = make(Def_Table, allocator)
	for part in ([]string{"common", surface}) {
		name = fmt.aprintf("Physics/%s/%s.lsp", car, part, allocator = allocator)
		file := read_archive_lsp(archive, name, allocator) or_return
		if load_defs(&files.defs, file) != .None do return files, name, .Bad_File
	}
	name = fmt.aprintf("Physics/%s/setups/d_%s.lsp", car, surface, allocator = allocator)
	files.setup = read_archive_root(archive, name, allocator) or_return
	name = fmt.aprintf("Physics/%s/r_%s.lsp", car, surface, allocator = allocator)
	files.options = read_archive_root(archive, name, allocator) or_return
	return files, "", .None
}

@(private = "file")
read_archive_root :: proc(archive: []Rbz_Entry, name: string, allocator := context.allocator) -> (root: Lsp_List, error: Car_Files_Error) {
	file := read_archive_lsp(archive, name, allocator) or_return
	is_root: bool
	root, is_root = file_root(file)
	return root, is_root ? .None : .Bad_File
}

@(private = "file")
read_archive_lsp :: proc(archive: []Rbz_Entry, name: string, allocator := context.allocator) -> (Lsp_List, Car_Files_Error) {
	for entry in archive {
		if entry.name != name do continue
		file, error := read_lsp(string(entry.data), allocator)
		return file, error == .None ? .None : .Bad_File
	}
	return nil, .Missing_File
}
