package tests

import "core:strings"
import "core:testing"
import importer "../import"

// a word or number; lists are compared by their items
same_word :: proc(value, expected: importer.Lsp_Value) -> bool {
	#partial switch word in value {
	case importer.Lsp_Symbol:
		other, is := expected.(importer.Lsp_Symbol)
		return is && word == other
	case importer.Lsp_Text:
		other, is := expected.(importer.Lsp_Text)
		return is && word == other
	case f64:
		other, is := expected.(f64)
		return is && abs(word - other) < 1e-9
	}
	return false
}

@(test)
lsp_reads_a_car_section :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	text := `(("Car" ;dummy car
  FrontArea 2.0 DragCoefficient .5
  vecCenterOfGravity 0 -1.40 0.21)
  ("Engine" Flags +TURBO -ABS))`
	values, error := importer.read_lsp(text, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	file := values[0].(importer.Lsp_List)
	car := file[0].(importer.Lsp_List)
	testing.expectf(test, same_word(car[0], importer.Lsp_Value(importer.Lsp_Text("Car"))), "%v", car[0])
	testing.expectf(test, same_word(car[1], importer.Lsp_Value(importer.Lsp_Symbol(";dummy"))), "%v", car[1])
	testing.expectf(test, same_word(car[3], importer.Lsp_Value(importer.Lsp_Symbol("FrontArea"))), "%v", car[3])
	testing.expectf(test, same_word(car[4], importer.Lsp_Value(f64(2))), "%v", car[4])
	testing.expectf(test, same_word(car[6], importer.Lsp_Value(f64(0.5))), "%v", car[6])
	testing.expectf(test, same_word(car[9], importer.Lsp_Value(f64(-1.4))), "%v", car[9])
	testing.expectf(test, same_word(car[10], importer.Lsp_Value(f64(0.21))), "%v", car[10]) // glued to ')'
	engine := file[1].(importer.Lsp_List)
	testing.expectf(test, same_word(engine[2], importer.Lsp_Value(importer.Lsp_Symbol("+TURBO"))), "%v", engine[2])
}

@(test)
lsp_numbers_are_sign_digits_and_one_point :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	values, _ := importer.read_lsp("-1.5 +3 1. - . 1.2.3 1e5 -x", context.temp_allocator)
	expected := []importer.Lsp_Value {
		f64(-1.5),
		f64(3),
		f64(1),
		importer.Lsp_Symbol("-"),
		importer.Lsp_Symbol("."),
		importer.Lsp_Symbol("1.2.3"),
		importer.Lsp_Symbol("1e5"),
		importer.Lsp_Symbol("-x"),
	}
	testing.expect_value(test, len(values), len(expected))
	for value, index in expected do testing.expectf(test, same_word(values[index], value), "%v", values[index])
}

@(test)
lsp_refuses_broken_text_and_stops_at_a_stray_close :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	refused := [?]struct {
		text:  string,
		error: importer.Read_Error,
	} {
		{"((a 1)", .Unclosed_List},
		{`("Car`, .Unclosed_Text},
	}
	for case_ in refused {
		_, error := importer.read_lsp(case_.text, context.temp_allocator)
		testing.expectf(test, error == case_.error, "%q: %v", case_.text, error)
	}
	ended, ended_error := importer.read_lsp("(a 1)) junk (", context.temp_allocator)
	testing.expect_value(test, ended_error, importer.Read_Error.None)
	testing.expect_value(test, len(ended), 1)
	empty, error := importer.read_lsp("", context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)
	testing.expect_value(test, len(empty), 0)
}

@(test)
lsp_caps_depth_items_and_size :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	deep := strings.concatenate({strings.repeat("(", importer.LSP_MOST_DEPTH + 2, context.temp_allocator), strings.repeat(")", importer.LSP_MOST_DEPTH + 2, context.temp_allocator)}, context.temp_allocator)
	_, error := importer.read_lsp(deep, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.Too_Deep)

	many := strings.repeat("a ", importer.LSP_MOST_ITEMS + 1, context.temp_allocator)
	_, error = importer.read_lsp(many, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.Too_Large)
	_, error = importer.read_lsp(many[:2 * importer.LSP_MOST_ITEMS], context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.None)

	huge := strings.repeat(" ", importer.LSP_MOST_BYTES + 1, context.temp_allocator)
	_, error = importer.read_lsp(huge, context.temp_allocator)
	testing.expect_value(test, error, importer.Read_Error.Too_Large)
}
