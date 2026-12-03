package main

Lsp_Kind :: enum {
	Symbol,
	String,
	Number,
	List,
}

Lsp_Value :: struct {
	kind:   Lsp_Kind,
	text:   string,
	number: f64,
	items:  []Lsp_Value,
}

// The car files in physics.rbz: s-expressions, ; comments.
// (hole lsp-reader :tags physics :sev missing-system) no reader for Warthog's loose .lsp (input only); depth and size capped.
read_lsp :: proc(text: string, allocator := context.allocator) -> (Lsp_Value, Read_Error) {
	return {}, .Not_Built
}
