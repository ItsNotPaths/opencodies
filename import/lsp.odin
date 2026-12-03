package main

import "core:mem"
import "core:strconv"
import "core:strings"

Lsp_Symbol :: distinct string
Lsp_Text :: distinct string // "quoted", no escapes
Lsp_List :: distinct []Lsp_Value
Lsp_Value :: union {
	Lsp_Symbol,
	Lsp_Text,
	f64,
	Lsp_List,
}

LSP_MOST_BYTES :: 4 << 20
LSP_MOST_DEPTH :: 64
LSP_MOST_ITEMS :: 4096 // in one list, as the game

// The car files in physics.rbz, read as the game read them: words, "quoted" names and lists. It had no comments, so
// ";dummy car" is two symbols the importer skips, as the game skipped unknown names. A number is a sign, digits
// and one point, no exponent.
// (hole lsp-reader :tags physics :sev unchecked) Warthog's loose .lsp (input only); depth and size capped; how the importer maps its fields waits on car-physics-import.
read_lsp :: proc(text: string, allocator := context.allocator) -> (Lsp_List, Read_Error) {
	if len(text) > LSP_MOST_BYTES do return nil, .Too_Large
	reader := Lsp_Reader {
		text      = text,
		allocator = allocator,
	}
	return read_items(&reader, 0)
}

Lsp_Reader :: struct {
	text:      string,
	position:  int,
	allocator: mem.Allocator,
}

// To the ')' that closes the list. At depth 0 a ')' ends the text, as the game read only its root list: both tyre
// files carry one ')' too many.
read_items :: proc(reader: ^Lsp_Reader, depth: int) -> (Lsp_List, Read_Error) {
	if depth > LSP_MOST_DEPTH do return nil, .Too_Deep
	items := make([dynamic]Lsp_Value, reader.allocator)
	for {
		for reader.position < len(reader.text) && is_space(reader.text[reader.position]) do reader.position += 1
		if reader.position == len(reader.text) {
			if depth > 0 do return nil, .Unclosed_List
			return Lsp_List(items[:]), .None
		}
		if len(items) == LSP_MOST_ITEMS do return nil, .Too_Large
		rest := reader.text[reader.position:]
		switch rest[0] {
		case ')':
			if depth == 0 do return Lsp_List(items[:]), .None
			reader.position += 1
			return Lsp_List(items[:]), .None
		case '(':
			reader.position += 1
			inner, error := read_items(reader, depth + 1)
			if error != .None do return nil, error
			append(&items, inner)
		case '"':
			end := strings.index_byte(rest[1:], '"')
			if end < 0 do return nil, .Unclosed_Text
			append(&items, Lsp_Text(rest[1:][:end]))
			reader.position += end + 2
		case:
			length := 0
			for length < len(rest) && !is_space(rest[length]) && !strings.contains_rune("()\"", rune(rest[length])) do length += 1
			append(&items, lsp_word(rest[:length]))
			reader.position += length
		}
	}
}

lsp_word :: proc(word: string) -> Lsp_Value {
	digits, points := 0, 0
	for character, index in word {
		switch {
		case character >= '0' && character <= '9':
			digits += 1
		case character == '.':
			points += 1
		case (character == '-' || character == '+') && index == 0:
		case:
			return Lsp_Symbol(word)
		}
	}
	if digits == 0 || points > 1 do return Lsp_Symbol(word)
	number, _ := strconv.parse_f64(word)
	return number
}

is_space :: proc(character: u8) -> bool {
	return character == ' ' || character == '\t' || character == '\n' || character == '\r'
}
