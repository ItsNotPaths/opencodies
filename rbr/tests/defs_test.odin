package tests

import "core:testing"
import importer "../import"

load :: proc(table: ^importer.Def_Table, text: string) -> importer.Def_Error {
	file, error := importer.read_lsp(text, context.temp_allocator)
	if error != .None do return .Not_Def_File
	return importer.load_defs(table, file)
}

number_of :: proc(values: importer.Lsp_List) -> f64 {
	if len(values) != 1 do return -1
	number, _ := values[0].(f64)
	return number
}

COMMON :: `(("PhysicsEngine" DefManager (
	("Car" ("CAR_ROOT" InverseMass 0.000714 FrontArea 2.0
		Drive ("Drive" EngineInertia 0.1 WheelInertia 2.0)))
	("Solid" ("CAR_WING" InverseMass 0.5))
)))`

SURFACE :: `(("PhysicsEngine" DefManager (
	("Car" ("CAR_ROOT" FrontArea 2.2 Drive ("Drive" WheelInertia 3.0)))
	("MountedBody" ("CAR_WING" BodyId 4))
)))`

@(test)
defs_merge_field_by_field :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	table := make(importer.Def_Table, context.temp_allocator)
	testing.expect_value(test, load(&table, COMMON), importer.Def_Error.None)
	testing.expect_value(test, load(&table, SURFACE), importer.Def_Error.None)
	car := table["CAR_ROOT"]
	area, _ := importer.layered_field(car.layers[:], "FrontArea")
	mass, _ := importer.layered_field(car.layers[:], "InverseMass")
	wheel, _ := importer.layered_field(car.layers[:], "Drive", "WheelInertia")
	engine, _ := importer.layered_field(car.layers[:], "Drive", "EngineInertia")
	testing.expect_value(test, number_of(area), 2.2)
	testing.expect_value(test, number_of(mass), 0.000714)
	testing.expect_value(test, number_of(wheel), 3.0)
	testing.expect_value(test, number_of(engine), 0.1) // the nested section merges too
}

@(test)
defs_another_type_replaces :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	table := make(importer.Def_Table, context.temp_allocator)
	load(&table, COMMON)
	load(&table, SURFACE)
	wing := table["CAR_WING"]
	testing.expect_value(test, wing.type, "MountedBody")
	_, found := importer.layered_field(wing.layers[:], "InverseMass")
	testing.expect(test, !found)
}

@(test)
defs_field_runs :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file, _ := importer.read_lsp(`("S" Flags +TURBO -ABS vecPoint 1 2 3 ;dummy car Area 1 Area 2 Last)`, context.temp_allocator)
	section := file[0].(importer.Lsp_List)
	flags, _ := importer.section_field(section, "Flags")
	point, _ := importer.section_field(section, "vecPoint")
	area, _ := importer.section_field(section, "Area")
	last, named := importer.section_field(section, "Last")
	testing.expect_value(test, len(flags), 2)
	testing.expect_value(test, len(point), 3) // ";dummy" is a name, so it ends the run
	testing.expect_value(test, number_of(area), 2) // a repeated name: the last wins
	testing.expect(test, named && len(last) == 0)
	_, missing := importer.section_field(section, "S") // the section's own name is no field
	testing.expect(test, !missing)
}

@(test)
defs_refuse_bad_shapes :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	cases := []struct {
		text:     string,
		expected: importer.Def_Error,
	} {
		{``, .Not_Def_File},
		{`(("PhysicsEngine"))`, .Not_Def_File},
		{`((PhysicsEngine DefManager ()))`, .Not_Def_File},
		{`(("PhysicsEngine" DefManager 1))`, .Not_Def_File},
		{`(("PhysicsEngine" DefManager ((Car ("CAR_ROOT")))))`, .Bad_Entry},
		{`(("PhysicsEngine" DefManager (("Car" CAR_ROOT))))`, .Bad_Entry},
		{`(("PhysicsEngine" DefManager (("Car" ()))))`, .Bad_Entry},
		{`(("PhysicsEngine" DefManager (("Car" (CAR_ROOT)))))`, .Bad_Entry},
		{`(("PhysicsEngine" DefManager (("Car" ("CAR_ROOT") ("X")))))`, .Bad_Entry},
		{`(("PhysicsEngine" DefManager ()))`, .None},
	}
	for item, index in cases {
		table := make(importer.Def_Table, context.temp_allocator)
		error := load(&table, item.text)
		testing.expectf(test, error == item.expected, "case %d: %v", index, error)
	}
}
