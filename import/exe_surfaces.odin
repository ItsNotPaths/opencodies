package main

// push size; push table; mov ecx, section; call: how the game hands an .lsp section's field table to its reader
SCHEMA_TABLE_PATTERN :: "68 ?? ?? ?? ?? 68 ?? ?? ?? ?? b9 ?? ?? ?? ?? e8"
SCHEMA_ENTRY_BYTES :: 16 // name, nested section, offset (low 2 bits flags), 0
SCHEMA_MOST_ENTRIES :: 1024
SURFACE_RECORD_BYTES :: 0x58
SURFACE_TABLE_NAME :: "Gravel_Fine_Shallow_Dry" // a surface every RBR has; picks the surfaces' table from the others

// by the id a stage's surface maps hold
Surface_Names :: [256]Maybe(string)

// A surface's id is where its record sits among the material manager's, one per 0x58 bytes; the surfaces'
// field table gives each name with its record's offset.
extract_surface_names :: proc(run: ^Exe_Run, reader: ^Field_Reader) -> (names: Surface_Names) {
	tables := 0
	for site in find_pattern(run, SCHEMA_TABLE_PATTERN, context.temp_allocator) {
		operands, has_operands := image_bytes(run, site, 10)
		if !has_operands do continue
		size, table := word32(operands, 1), word32(operands, 6)
		if size % SCHEMA_ENTRY_BYTES != 0 || size / SCHEMA_ENTRY_BYTES > SCHEMA_MOST_ENTRIES do continue
		entries, has_entries := image_bytes(run, table, int(size))
		if !has_entries || !lists_surface(run, entries) do continue
		tables += 1
		for at := 0; at < len(entries); at += SCHEMA_ENTRY_BYTES {
			name, has_name := image_text(run, word32(entries, at))
			offset := word32(entries, at + 8) &~ 3
			if !has_name || offset % SURFACE_RECORD_BYTES != 0 || offset / SURFACE_RECORD_BYTES >= len(names) {
				report(reader, "the surface table: an entry that is no surface record")
				continue
			}
			names[offset / SURFACE_RECORD_BYTES] = name
		}
	}
	if tables != 1 do report(reader, "the surface table: %d tables list %s", tables, SURFACE_TABLE_NAME)
	return
}

@(private = "file")
lists_surface :: proc(run: ^Exe_Run, entries: []u8) -> bool {
	for at := 0; at < len(entries); at += SCHEMA_ENTRY_BYTES {
		if name, has_name := image_text(run, word32(entries, at)); has_name && name == SURFACE_TABLE_NAME do return true
	}
	return false
}

// Bytes of the image at an address, as mapped; false past its end.
@(private = "file")
image_bytes :: proc(run: ^Exe_Run, address: u32, size: int) -> ([]u8, bool) {
	offset := int(address) - int(run.base)
	if !inside(run.image, offset, size) do return nil, false
	return run.image[offset:][:size], true
}

// a NUL ended name in the image, at most 128 bytes
@(private = "file")
image_text :: proc(run: ^Exe_Run, address: u32) -> (string, bool) {
	offset := int(address) - int(run.base)
	if offset < 0 || offset >= len(run.image) do return "", false
	rest := run.image[offset:][:min(128, len(run.image) - offset)]
	for character, end in rest do if character == 0 do return string(rest[:end]), true
	return "", false
}
