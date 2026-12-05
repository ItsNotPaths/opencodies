package tests

import "core:testing"
import importer "../import"
import sim "../sim"

MATERIALS_SAMPLE :: `(("PhysicsEngine"
  MaterialManager ("surface types"
    Undefined ("Undefined" myStatic 1.3 myKinetic 1.2 CollMyHigh 0.8 CollMyLow 0.3 eHigh 0.05 eLow 0.02 Type 0
               Flags +HARD +VALID)
    Gravel_Sample ("Gravel_Sample" ;id 17, rev 1203
                   myStatic 1.05 SinkFactor 0.0000002 BumpAmplitude 0.004 BumpFrequency 0.35 Type 1 Flags +HARD +VALID)
    Stump_Sample ("Stump_Sample" eLow 600000.0 eHigh 15000.0 Type 0 Flags +HARD +VALID +BENDABLE)
    Ghost_Sample ("Ghost_Sample" myStatic 9 Flags +HARD)
  )))`

@(test)
materials_come_from_the_manager_section :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file, read_error := importer.read_lsp(MATERIALS_SAMPLE, context.temp_allocator)
	root, is_root := importer.file_root(file)
	testing.expect(test, read_error == .None && is_root)
	reader := importer.Field_Reader{"sample", make([dynamic]string, context.temp_allocator)}
	materials := importer.import_materials(root, &reader, context.temp_allocator)
	testing.expect_value(test, len(reader.problems), 0)
	testing.expect_value(test, len(materials), 3) // the one without +VALID was never defined
	if len(materials) != 3 do return

	undefined := materials[0].material
	testing.expect_value(test, materials[0].name, "Undefined")
	testing.expect(test, undefined.bumps == nil)
	testing.expect_value(test, undefined.response.(sim.Bounce), sim.Bounce{0.02, 0.05})

	gravel := materials[1].material
	testing.expect_value(test, gravel.kind, sim.Surface_Kind.Gravel)
	testing.expect_value(test, gravel.static_friction, 1.05)
	testing.expect_value(test, gravel.kinetic_friction, 0) // left out: the game's default
	testing.expect_value(test, gravel.sink_factor, 0.0000002)
	testing.expect_value(test, gravel.bumps.? or_else {}, sim.Bumps{0.004, 0.35})

	stump := materials[2].material
	testing.expect_value(test, stump.response.(sim.Give), sim.Give{stiffness = 600000, force_limit = 15000})
}
