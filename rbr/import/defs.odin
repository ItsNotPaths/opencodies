package main

import "core:strings"

// One def of the game's def table: its type, and the field list each file gave it, oldest first.
Def :: struct {
	type:   string,
	layers: [dynamic]Lsp_List,
}

// by instance name, as CAR_WHEEL_LF
Def_Table :: map[string]Def

Def_Error :: enum {
	None,
	Not_Def_File, // no ("Root" ... DefManager (...))
	Bad_Entry, // an entry not ("Type" ("NAME" fields...))
}

// A def file's entries into the table as the game's def manager took them: a def of the same type takes the new
// fields over its own, field by field; a def of another type is replaced whole.
load_defs :: proc(table: ^Def_Table, file: Lsp_List) -> Def_Error {
	root, is_root := file_root(file)
	if !is_root do return .Not_Def_File
	entries, found := section_field(root, "DefManager")
	if !found || len(entries) != 1 do return .Not_Def_File
	list, is_list := entries[0].(Lsp_List)
	if !is_list do return .Not_Def_File
	for item in list {
		entry, is_entry := item.(Lsp_List)
		if !is_entry || len(entry) != 2 do return .Bad_Entry
		type, is_type := entry[0].(Lsp_Text)
		section, is_section := entry[1].(Lsp_List)
		if !is_type || !is_section || len(section) == 0 do return .Bad_Entry
		name, is_name := section[0].(Lsp_Text)
		if !is_name do return .Bad_Entry
		def, known := &table[string(name)]
		if !known || def.type != string(type) {
			table[string(name)] = Def{string(type), make([dynamic]Lsp_List, table.allocator)}
			def = &table[string(name)]
		}
		append(&def.layers, section)
	}
	return .None
}

// The ("Root" fields...) list of a file, (( "Root" ...)); the game skipped the first '('.
file_root :: proc(file: Lsp_List) -> (Lsp_List, bool) {
	if len(file) != 1 do return nil, false
	outer, is_outer := file[0].(Lsp_List)
	if !is_outer || len(outer) != 1 do return nil, false
	root, is_list := outer[0].(Lsp_List)
	if !is_list || len(root) == 0 do return nil, false
	_, is_named := root[0].(Lsp_Text)
	return root, is_named
}

// The values of a field in the newest layer that names it. A path names nested sections on the way, as "Drive",
// "EngineInertia"; each layer is looked through on its own, so nested sections merge field by field too.
layered_field :: proc(layers: []Lsp_List, path: ..string) -> (Lsp_List, bool) {
	#reverse for layer in layers {
		section := layer
		found := true
		for name in path[:len(path) - 1] {
			values, named := section_field(section, name)
			inner, is_section := single_list(values)
			if !named || !is_section {
				found = false
				break
			}
			section = inner
		}
		if !found do continue
		if values, named := section_field(section, path[len(path) - 1]); named do return values, true
	}
	return nil, false
}

// The values after the last naming of a field in one section, up to the next name. A name is a word; a word
// starting with + or - is a flag and counts as a value, as does a number, a "text" or a list. A word the game
// did not know, such as ";dummy", is a name too, so it ends the run before it as the game's reader did.
section_field :: proc(section: Lsp_List, name: string) -> (Lsp_List, bool) {
	values: Lsp_List
	found := false
	for index := 1; index < len(section); index += 1 {
		word, is_word := section[index].(Lsp_Symbol)
		if !is_word || is_flag(word) || string(word) != name do continue
		end := index + 1
		for end < len(section) && !is_name(section[end]) do end += 1
		values, found = section[index + 1:end], true
		index = end - 1
	}
	return values, found
}

single_list :: proc(values: Lsp_List) -> (Lsp_List, bool) {
	if len(values) != 1 do return nil, false
	return values[0].(Lsp_List)
}

@(private = "file")
is_name :: proc(value: Lsp_Value) -> bool {
	word, is_word := value.(Lsp_Symbol)
	return is_word && !is_flag(word)
}

@(private = "file")
is_flag :: proc(word: Lsp_Symbol) -> bool {
	return strings.has_prefix(string(word), "+") || strings.has_prefix(string(word), "-")
}
