package main

import "base:runtime"
import "core:reflect"
import "core:slice"
import "core:strconv"
import "core:strings"

// A sim value as forms text: a struct is (kind :key value ...) with the type's name as kind, an array or slice
// a list, an enumerated array (field :name value ...), a union its variant's form, a nil Maybe `none`, a string
// quoted text. Keys are the fields' names in kebab case; a field tagged `forms:"-"` is built from the others and
// left out. A note, keyed by the path of keys from the top ("steering.rack-ratio"), is written as a ; comment
// above its key.
// Numbers are f32's shortest form, so the same value always gives the same text.
write_forms :: proc(builder: ^strings.Builder, value: any, notes: map[string]string = nil) {
	writer := Forms_Writer{builder, notes, make([dynamic]string, context.temp_allocator), nil}
	write_value(&writer, value, 0)
	strings.write_byte(builder, '\n')
}

// A struct's form with only the fields named, by their keys.
write_forms_fields :: proc(builder: ^strings.Builder, value: any, keys: []string, notes: map[string]string = nil) {
	writer := Forms_Writer{builder, notes, make([dynamic]string, context.temp_allocator), keys}
	write_value(&writer, value, 0)
	strings.write_byte(builder, '\n')
}

@(private = "file")
Forms_Writer :: struct {
	builder: ^strings.Builder,
	notes:   map[string]string,
	path:    [dynamic]string,
	keys:    []string, // the top form's fields to write; nil writes all
}

@(private = "file")
write_value :: proc(writer: ^Forms_Writer, value: any, depth: int) {
	information := reflect.type_info_base(type_info_of(value.id))
	#partial switch kind in information.variant {
	case runtime.Type_Info_Float:
		number := reflect.as_f64(value) or_else 0
		buffer: [32]u8
		strings.write_string(writer.builder, strings.trim_prefix(strconv.write_float(buffer[:], number, 'g', -1, 32), "+"))
	case runtime.Type_Info_Integer:
		strings.write_i64(writer.builder, reflect.as_i64(value) or_else 0)
	case runtime.Type_Info_Boolean:
		strings.write_string(writer.builder, (reflect.as_bool(value) or_else false) ? "true" : "false")
	case runtime.Type_Info_Enum:
		write_kebab(writer.builder, reflect.enum_string(value))
	case runtime.Type_Info_Struct:
		write_struct(writer, value, kind, depth)
	case runtime.Type_Info_Union:
		variant := reflect.union_variant_typeid(value)
		if variant == nil {
			strings.write_string(writer.builder, "none")
		} else if reflect.is_struct(type_info_of(variant)) || len(kind.variants) == 1 {
			write_value(writer, any{value.data, variant}, depth)
		} else {
			// a union of plain values names its variant, as (corner front-left)
			strings.write_byte(writer.builder, '(')
			write_kebab(writer.builder, type_name(variant))
			strings.write_byte(writer.builder, ' ')
			write_value(writer, any{value.data, variant}, depth)
			strings.write_byte(writer.builder, ')')
		}
	case runtime.Type_Info_String:
		write_text(writer.builder, reflect.as_string(value) or_else "")
	case runtime.Type_Info_Array:
		write_list(writer, value.data, kind.elem, kind.elem_size, kind.count, depth)
	case runtime.Type_Info_Slice:
		list := (^runtime.Raw_Slice)(value.data)
		write_list(writer, list.data, kind.elem, kind.elem.size, list.len, depth)
	case runtime.Type_Info_Enumerated_Array:
		write_enumerated(writer, value, kind, depth)
	case runtime.Type_Info_Matrix:
		strings.write_byte(writer.builder, '(')
		for row in 0 ..< kind.row_count {
			for column in 0 ..< kind.column_count {
				index := kind.layout == .Column_Major ? column * kind.elem_stride + row : row * kind.elem_stride + column
				if row + column > 0 do strings.write_byte(writer.builder, ' ')
				write_value(writer, any{rawptr(uintptr(value.data) + uintptr(index * kind.elem_size)), kind.elem.id}, depth)
			}
		}
		strings.write_byte(writer.builder, ')')
	case runtime.Type_Info_Quaternion:
		element := information.size / 4
		float := element == 4 ? typeid_of(f32) : typeid_of(f64)
		write_list(writer, value.data, type_info_of(float), element, 4, depth) // x y z w, as stored
	case:
		panic("write_forms: a type forms has no form for")
	}
}

@(private = "file")
write_struct :: proc(writer: ^Forms_Writer, value: any, kind: runtime.Type_Info_Struct, depth: int) {
	strings.write_byte(writer.builder, '(')
	write_kebab(writer.builder, type_name(value.id))
	for index in 0 ..< int(kind.field_count) {
		if tag, _ := reflect.struct_tag_lookup(reflect.Struct_Tag(kind.tags[index]), "forms"); tag == "-" do continue
		if depth == 0 && writer.keys != nil && !slice.contains(writer.keys, kebab(kind.names[index])) do continue
		field := any{rawptr(uintptr(value.data) + kind.offsets[index]), kind.types[index].id}
		write_key(writer, kind.names[index], depth + 1)
		write_value(writer, field, depth + 1)
		pop(&writer.path)
	}
	strings.write_byte(writer.builder, ')')
}

@(private = "file")
write_enumerated :: proc(writer: ^Forms_Writer, value: any, kind: runtime.Type_Info_Enumerated_Array, depth: int) {
	strings.write_byte(writer.builder, '(')
	write_kebab(writer.builder, len(writer.path) > 0 ? writer.path[len(writer.path) - 1] : type_name(value.id))
	index_kind := reflect.type_info_base(kind.index).variant.(runtime.Type_Info_Enum)
	for position in 0 ..< kind.count {
		name := ""
		for value_name, slot in index_kind.names {
			if i64(index_kind.values[slot]) == i64(kind.min_value) + i64(position) do name = value_name
		}
		write_key(writer, name, depth + 1)
		write_value(writer, any{rawptr(uintptr(value.data) + uintptr(position * kind.elem_size)), kind.elem.id}, depth + 1)
		pop(&writer.path)
	}
	strings.write_byte(writer.builder, ')')
}

// Numbers on one line; anything with forms in it one item a line.
@(private = "file")
write_list :: proc(writer: ^Forms_Writer, data: rawptr, element: ^runtime.Type_Info, size, count, depth: int) {
	flat := is_flat(element)
	strings.write_byte(writer.builder, '(')
	for position in 0 ..< count {
		if !flat {
			write_line(writer, depth + 1)
		} else if position > 0 {
			strings.write_byte(writer.builder, ' ')
		}
		write_value(writer, any{rawptr(uintptr(data) + uintptr(position * size)), element.id}, depth + 1)
	}
	strings.write_byte(writer.builder, ')')
}

@(private = "file")
write_key :: proc(writer: ^Forms_Writer, name: string, depth: int) {
	key := kebab(name)
	append(&writer.path, key)
	path := strings.join(writer.path[:], ".", context.temp_allocator)
	if note, has := writer.notes[path]; has {
		write_line(writer, depth)
		strings.write_string(writer.builder, "; ")
		strings.write_string(writer.builder, note)
	}
	write_line(writer, depth)
	strings.write_byte(writer.builder, ':')
	strings.write_string(writer.builder, key)
	strings.write_byte(writer.builder, ' ')
}

@(private = "file")
write_line :: proc(writer: ^Forms_Writer, depth: int) {
	strings.write_byte(writer.builder, '\n')
	for _ in 0 ..< depth do strings.write_string(writer.builder, "  ")
}

@(private = "file")
is_flat :: proc(information: ^runtime.Type_Info) -> bool {
	#partial switch kind in reflect.type_info_base(information).variant {
	case runtime.Type_Info_Float, runtime.Type_Info_Integer, runtime.Type_Info_Boolean, runtime.Type_Info_Enum:
		return true
	case runtime.Type_Info_Array:
		return is_flat(kind.elem)
	case runtime.Type_Info_Slice:
		return is_flat(kind.elem)
	}
	return false
}

// "text", with \ before a " or \ in it
@(private = "file")
write_text :: proc(builder: ^strings.Builder, text: string) {
	strings.write_byte(builder, '"')
	for character in transmute([]u8)text {
		if character == '"' || character == '\\' do strings.write_byte(builder, '\\')
		strings.write_byte(builder, character)
	}
	strings.write_byte(builder, '"')
}

@(private = "file")
type_name :: proc(id: typeid) -> string {
	named, is_named := type_info_of(id).variant.(runtime.Type_Info_Named)
	return is_named ? named.name : "value"
}

kebab :: proc(name: string) -> string {
	lower, _ := strings.to_lower(name, context.temp_allocator)
	result, _ := strings.replace_all(lower, "_", "-", context.temp_allocator)
	return result
}

@(private = "file")
write_kebab :: proc(builder: ^strings.Builder, name: string) {
	strings.write_string(builder, kebab(name))
}
