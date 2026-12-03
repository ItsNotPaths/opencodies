package main

Rbz_Entry :: struct {
	name: string,
	data: []u8,
}

Read_Error :: enum {
	None,
	Not_Built,
	Bad_Archive,
	Too_Large,
	Too_Deep,
	Unclosed_List,
	Unclosed_Text,
}

// .rbz is a plain zip (stored and deflate).
// (hole rbz-reader :tags asset :sev missing-system) no zip reader; Odin core has inflate but no zip directory. Entries capped and names confined.
read_rbz :: proc(path: string, allocator := context.allocator) -> ([]Rbz_Entry, Read_Error) {
	return nil, .Not_Built
}
