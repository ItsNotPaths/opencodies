// Reads the importer's forms files into sim values for the host: the mirror of the importer's write_forms.
package loader

import "base:runtime"
import "core:fmt"
import "core:os"
import "core:reflect"
import "core:strings"
import forms "../vendor/forms/libforms/src"
import sim "../sim"

// What stopped a load, and where: the file's own problem, or the path of keys to the value that would not read.
Load_Error :: struct {
	problem: string, // empty when the load went through
}

// One car on one surface: cars/<car>/<surface>.forms, which takes in car.forms and damage.forms.
load_car :: proc(path: string, allocator := context.allocator) -> (car: sim.Car, error: Load_Error) {
	if !os.exists(path) do return car, {no_such_file(path, allocator)}
	file := forms.read(strings.clone_to_cstring(path, context.temp_allocator))
	defer forms.close(file)
	if problem := forms.problem(file); problem != nil do return car, {strings.clone(string(problem), allocator)}
	// each field from the first (car ...) form that has it: the surface's own, then the shared, then the damage
	reader := Reader{file, make([dynamic]string, context.temp_allocator), allocator}
	for field in reflect.struct_fields_zipped(sim.Car) {
		key := kebab(field.name)
		value := forms.find(file, strings.clone_to_cstring(key, context.temp_allocator))
		if value == nil do return car, {fmt.aprintf("%s: no %s", path, key, allocator = allocator)}
		append(&reader.path, key)
		if problem := read_value(&reader, value, any{rawptr(uintptr(&car) + field.offset), field.type.id}); problem != "" {
			return car, {fmt.aprintf("%s: %s", path, problem, allocator = allocator)}
		}
		pop(&reader.path)
	}
	car.engine.work = sim.build_work_table(car.engine.geometry) // built from the cylinder, not kept in the file
	if problem := hull_problem(car.hull); problem != "" do return car, {fmt.aprintf("%s: hull: %s", path, problem, allocator = allocator)}
	return car, {}
}

// A hull fits the room the sim keeps for it, every index it holds lands inside it, and its zone data matches it.
@(private = "file")
hull_problem :: proc(hull: sim.Hull) -> string {
	if len(hull.points) > sim.MOST_HULL_POINTS || len(hull.triangles) > sim.MOST_HULL_TRIANGLES || len(hull.edges) > sim.MOST_HULL_EDGES do return "more points, faces or edges than a hull has room for"
	for triangle in hull.triangles do for point in triangle do if int(point) >= len(hull.points) do return "a face names a point past the points"
	for edge in hull.edges {
		for point in edge.points do if int(point) >= len(hull.points) do return "an edge names a point past the points"
		for triangle in edge.triangles do if int(triangle) >= len(hull.triangles) do return "an edge names a face past the faces"
	}
	zones, has_zones := hull.zones.?
	if !has_zones do return ""
	if len(zones.point_uvs) != len(hull.points) || len(zones.triangle_uvs) != len(hull.triangles) || len(zones.edge_uvs) != len(hull.edges) do return "zone uvs do not match the hull"
	for zone_map in ([2]sim.Zone_Map{zones.body_map, zones.part_map}) do if zone_map.width <= 0 || len(zone_map.cells) != zone_map.width * zone_map.width do return "a zone map is not width by width"
	return ""
}

// tyres.forms: the seven tyre types a stage picks from.
load_tyres :: proc(path: string, allocator := context.allocator) -> (tyres: sim.Tyre_Set, error: Load_Error) {
	return tyres, {load_form(path, tyres, allocator)}
}

// The one form a file holds, into target.
load_form :: proc(path: string, target: any, allocator := context.allocator) -> string {
	if !os.exists(path) do return no_such_file(path, allocator)
	file := forms.read(strings.clone_to_cstring(path, context.temp_allocator))
	defer forms.close(file)
	if problem := forms.problem(file); problem != nil do return strings.clone(string(problem), allocator)
	all := forms.items(forms.all(file))
	if len(all) != 1 do return fmt.aprintf("%s: %d forms, not one", path, len(all), allocator = allocator)
	reader := Reader{file, make([dynamic]string, context.temp_allocator), allocator}
	if problem := read_value(&reader, &all[0], target); problem != "" do return fmt.aprintf("%s: %s", path, problem, allocator = allocator)
	return ""
}

// forms reads a missing file as empty, which would show up later as a missing key.
@(private = "file")
no_such_file :: proc(path: string, allocator: runtime.Allocator) -> string {
	return fmt.aprintf("%s: no such file", path, allocator = allocator)
}

@(private = "file")
Reader :: struct {
	file:      ^forms.File,
	path:      [dynamic]string,
	allocator: runtime.Allocator,
}

// Into target from value, by target's type; a problem text naming the path, or "".
@(private = "file")
read_value :: proc(reader: ^Reader, value: ^forms.Value, target: any) -> string {
	information := reflect.type_info_base(type_info_of(target.id))
	#partial switch kind in information.variant {
	case runtime.Type_Info_Float:
		number: f64
		if !forms.decimal(value, &number) do return wrong(reader, "a number", value)
		switch information.size {
		case 4:
			(^f32)(target.data)^ = f32(number)
		case 8:
			(^f64)(target.data)^ = number
		}
	case runtime.Type_Info_Integer:
		whole: i64
		if !forms.integer(value, min(i64), max(i64), &whole) do return wrong(reader, "a whole number", value)
		if !write_integer(target, whole) do return wrong(reader, "a whole number", value)
	case runtime.Type_Info_Boolean:
		word := symbol(value)
		if word != "true" && word != "false" do return wrong(reader, "true or false", value)
		(^bool)(target.data)^ = word == "true"
	case runtime.Type_Info_Enum:
		word := symbol(value)
		for name, index in kind.names {
			if kebab(name) != word do continue
			write_integer(target, i64(kind.values[index]))
			return ""
		}
		return wrong(reader, "a name of its kind", value)
	case runtime.Type_Info_Struct:
		if string(forms.kind(value)) != kebab(type_name(target.id)) do return wrong(reader, kebab(type_name(target.id)), value)
		for index in 0 ..< int(kind.field_count) {
			if tag, _ := reflect.struct_tag_lookup(reflect.Struct_Tag(kind.tags[index]), "forms"); tag == "-" do continue
			key := kebab(kind.names[index])
			field := forms.field(reader.file, value, strings.clone_to_cstring(key, context.temp_allocator))
			if field == nil do return missing(reader, key)
			append(&reader.path, key)
			if problem := read_value(reader, field, any{rawptr(uintptr(target.data) + kind.offsets[index]), kind.types[index].id}); problem != "" do return problem
			pop(&reader.path)
		}
	case runtime.Type_Info_Union:
		return read_union(reader, value, target, kind)
	case runtime.Type_Info_String:
		if value.type != forms.TEXT do return wrong(reader, "a text", value)
		(^string)(target.data)^ = strings.clone(string(value.text)[:value.length], reader.allocator)
	case runtime.Type_Info_Slice:
		if value.type != forms.LIST do return wrong(reader, "a list", value)
		items := forms.items(value)
		data, _ := runtime.mem_alloc(len(items) * kind.elem.size, kind.elem.align, reader.allocator)
		(^runtime.Raw_Slice)(target.data)^ = {raw_data(data), len(items)}
		for &item, index in items {
			if problem := read_value(reader, &item, any{rawptr(uintptr(raw_data(data)) + uintptr(index * kind.elem.size)), kind.elem.id}); problem != "" do return problem
		}
	case runtime.Type_Info_Array:
		items := forms.items(value)
		if value.type != forms.LIST || len(items) != kind.count do return wrong(reader, fmt.tprintf("a list of %d", kind.count), value)
		for &item, index in items {
			if problem := read_value(reader, &item, any{rawptr(uintptr(target.data) + uintptr(index * kind.elem_size)), kind.elem.id}); problem != "" do return problem
		}
	case runtime.Type_Info_Enumerated_Array:
		index_kind := reflect.type_info_base(kind.index).variant.(runtime.Type_Info_Enum)
		for position in 0 ..< kind.count {
			name := ""
			for value_name, slot in index_kind.names {
				if i64(index_kind.values[slot]) == i64(kind.min_value) + i64(position) do name = value_name
			}
			key := kebab(name)
			item := forms.field(reader.file, value, strings.clone_to_cstring(key, context.temp_allocator))
			if item == nil do return missing(reader, key)
			append(&reader.path, key)
			if problem := read_value(reader, item, any{rawptr(uintptr(target.data) + uintptr(position * kind.elem_size)), kind.elem.id}); problem != "" do return problem
			pop(&reader.path)
		}
	case runtime.Type_Info_Matrix:
		items := forms.items(value)
		if value.type != forms.LIST || len(items) != kind.row_count * kind.column_count do return wrong(reader, "a matrix", value)
		for row in 0 ..< kind.row_count {
			for column in 0 ..< kind.column_count {
				index := kind.layout == .Column_Major ? column * kind.elem_stride + row : row * kind.elem_stride + column
				item := &items[row * kind.column_count + column]
				if problem := read_value(reader, item, any{rawptr(uintptr(target.data) + uintptr(index * kind.elem_size)), kind.elem.id}); problem != "" do return problem
			}
		}
	case runtime.Type_Info_Quaternion:
		items := forms.items(value)
		if value.type != forms.LIST || len(items) != 4 do return wrong(reader, "a quaternion", value)
		element := information.size / 4
		float := element == 4 ? typeid_of(f32) : typeid_of(f64)
		for &item, index in items {
			if problem := read_value(reader, &item, any{rawptr(uintptr(target.data) + uintptr(index * element)), float}); problem != "" do return problem
		}
	case:
		return fmt.tprintf("%s: a type forms has no form for", strings.join(reader.path[:], ".", context.temp_allocator))
	}
	return ""
}

// none; a struct variant's own form; or (variant value) for a variant that is a plain value. A Maybe takes its
// one variant's value as it is.
@(private = "file")
read_union :: proc(reader: ^Reader, value: ^forms.Value, target: any, kind: runtime.Type_Info_Union) -> string {
	if symbol(value) == "none" {
		if kind.no_nil do return wrong(reader, "a value", value)
		reflect.set_union_variant_typeid(target, nil)
		return ""
	}
	variant: typeid
	inner := value
	if len(kind.variants) == 1 {
		variant = kind.variants[0].id
	} else {
		wanted := forms.kind(value)
		for candidate in kind.variants {
			if kebab(type_name(candidate.id)) == string(wanted) do variant = candidate.id
		}
		if variant == nil do return wrong(reader, "one of its kinds", value)
		if !reflect.is_struct(type_info_of(variant)) {
			items := forms.items(value)
			if len(items) != 2 do return wrong(reader, "(kind value)", value)
			inner = &items[1]
		}
	}
	reflect.set_union_variant_typeid(target, variant)
	return read_value(reader, inner, any{target.data, variant})
}

@(private = "file")
write_integer :: proc(target: any, whole: i64) -> bool {
	switch reflect.size_of_typeid(target.id) {
	case 1:
		(^u8)(target.data)^ = u8(whole)
	case 2:
		(^u16)(target.data)^ = u16(whole)
	case 4:
		(^u32)(target.data)^ = u32(whole)
	case 8:
		(^i64)(target.data)^ = whole
	case:
		return false
	}
	return true
}

@(private = "file")
symbol :: proc(value: ^forms.Value) -> string {
	return value.type == forms.SYMBOL ? string(value.text) : ""
}

@(private = "file")
wrong :: proc(reader: ^Reader, wanted: string, value: ^forms.Value) -> string {
	return fmt.tprintf("%s: %s wanted, line %d", strings.join(reader.path[:], ".", context.temp_allocator), wanted, value.line)
}

@(private = "file")
missing :: proc(reader: ^Reader, key: string) -> string {
	return fmt.tprintf("%s: no %s", strings.join(reader.path[:], ".", context.temp_allocator), key)
}

@(private = "file")
type_name :: proc(id: typeid) -> string {
	named, is_named := type_info_of(id).variant.(runtime.Type_Info_Named)
	return is_named ? named.name : "value"
}

@(private = "file")
kebab :: proc(name: string) -> string {
	lower, _ := strings.to_lower(name, context.temp_allocator)
	result, _ := strings.replace_all(lower, "_", "-", context.temp_allocator)
	return result
}
