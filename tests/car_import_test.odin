package tests

import "core:fmt"
import "core:math"
import "core:math/linalg"
import "core:os"
import "core:strings"
import "core:testing"
import forms "../vendor/forms/libforms/src"
import importer "../import"
import sim "../sim"

close_to :: proc(value, expected: [3]f32) -> bool {
	difference := value - expected
	return abs(difference.x) < 1e-5 && abs(difference.y) < 1e-5 && abs(difference.z) < 1e-5
}

// The game's archive, or nil when this copy has none.
game_archive :: proc() -> []importer.Rbz_Entry {
	archive, error := importer.read_rbz("game/physics.rbz", context.temp_allocator)
	return error == .None ? archive : nil
}

import_car :: proc(test: ^testing.T, archive: []importer.Rbz_Entry, car, surface: string) -> sim.Car {
	files, name, error := importer.read_car_files(archive, car, surface, context.temp_allocator)
	testing.expectf(test, error == .None, "%s: %v", name, error)
	reader := importer.Field_Reader{car, make([dynamic]string, context.temp_allocator)}
	result: sim.Car
	importer.import_chassis(&result, files, &reader)
	importer.import_drivetrain(&result.drivetrain, files, &reader)
	importer.import_control_unit(&result.control_unit, result.drivetrain.forward_gears, files, &reader)
	for problem in reader.problems do testing.expectf(test, false, "%s %s", surface, problem)
	return result
}

@(test)
car_import_every_car_and_surface :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	for car in importer.CARS {
		for surface in importer.SURFACES do import_car(test, archive, car, surface)
	}
}

@(test)
car_import_merges_as_the_game :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return

	xsara := import_car(test, archive, "c_xsara", "gravel")
	testing.expect_value(test, xsara.steering.lock, 1.4) // the setup's, over the common file's 2.35
	testing.expect_value(test, xsara.wheels[.Rear_Right].tyre_pressure, 220000)
	joint := xsara.wheels[.Front_Left].suspension.joint_mount
	testing.expectf(test, close_to(joint, {0.38, -1.13, -0.165}), "joint %v", joint) // from the centre of gravity

	// the MG ZR's tarmac and snow files carry their own body over the common file's
	testing.expect_value(test, import_car(test, archive, "mg_zr", "gravel").body.inverse_mass, 0.000869)
	testing.expect_value(test, import_car(test, archive, "mg_zr", "tarmac").body.inverse_mass, 0.000714)

	// the Subarus' tarmac file flips the rack with its own wheels
	gravel := import_car(test, archive, "s_i2003", "gravel")
	tarmac := import_car(test, archive, "s_i2003", "tarmac")
	testing.expect_value(test, gravel.steering.rack_ratio, -0.04)
	testing.expect_value(test, tarmac.steering.rack_ratio, 0.04)

	// no top mount of its own: the setup's slot 2 of the setup menu's list
	top := gravel.wheels[.Front_Left].suspension.top_mount
	testing.expectf(test, close_to(top, {0.54, -1.085, 0.49}), "top mount %v", top)
}

@(test)
car_import_names_what_is_missing :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	file, _ := importer.read_lsp(`(("PhysicsEngine" DefManager (("Car" ("CAR_ROOT" InverseMass 1 2)))))`, context.temp_allocator)
	files := importer.Car_Files {
		defs = make(importer.Def_Table, context.temp_allocator),
	}
	importer.load_defs(&files.defs, file)
	reader := importer.Field_Reader{"test", make([dynamic]string, context.temp_allocator)}
	car: sim.Car
	importer.import_chassis(&car, files, &reader)
	testing.expect(test, len(reader.problems) > 50)
	testing.expect_value(test, car.body.inverse_mass, 0) // two numbers where one belongs is no value
}

@(test)
car_import_folds_the_hinge_frames :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	xsara := import_car(test, archive, "c_xsara", "gravel")
	door := xsara.hinges[.Door_Left]
	// the door hangs back from its hinge and its face looks out to the left (+x)
	testing.expectf(test, close_to(door.lever, {0, 0.5, 0}), "lever %v", door.lever)
	testing.expectf(test, close_to(door.face_normal, {1, 0, 0}), "face %v", door.face_normal)
	testing.expect_value(test, door.mass, 20)
	_, has_stop := door.stop.?
	testing.expect(test, has_stop && !door.starts_free)

	exhaust := xsara.hinges[.Exhaust]
	testing.expect(test, exhaust.starts_free)
	testing.expect_value(test, exhaust.face_area, 0)
	// at rest the part's own frame is turned as its face is: the door's face is -z in its own frame
	turned := linalg.quaternion_mul_vector3(door.rest, [3]f32{0, 0, -1})
	testing.expectf(test, close_to(turned, door.face_normal), "rest turns -z to %v", turned)
}

near_ratio :: proc(value, expected: f32) -> bool {
	return abs(value - expected) < 1e-4 * max(1, abs(expected))
}

@(test)
car_import_powertrain :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return

	xsara := import_car(test, archive, "c_xsara", "gravel")
	testing.expect_value(test, xsara.drivetrain.forward_gears, 6)
	testing.expectf(test, near_ratio(xsara.drivetrain.reverse, -32.0 / 14), "reverse %v", xsara.drivetrain.reverse)
	testing.expectf(test, near_ratio(xsara.drivetrain.forward[0], 38.0 / 13), "first %v", xsara.drivetrain.forward[0])
	testing.expectf(test, near_ratio(xsara.drivetrain.final_ratio, (35.0 / 9) / (22.0 / 28)), "final %v", xsara.drivetrain.final_ratio)
	testing.expect_value(test, xsara.drivetrain.brakes[.Front_Left].handbrake_pressure, 0)
	testing.expect_value(test, xsara.drivetrain.brakes[.Rear_Left].handbrake_pressure, 15e6)
	_, shifts := xsara.control_unit.shift_points[0].up.?
	testing.expect(test, !shifts)
	testing.expect_value(test, xsara.control_unit.locks[.Centre].brake[1], 0.1)

	// the Subarus' tarmac setup picks a shorter drop gear
	subaru := import_car(test, archive, "s_i2003", "tarmac")
	testing.expectf(test, near_ratio(subaru.drivetrain.final_ratio, (35.0 / 9) / (21.0 / 28)), "final %v", subaru.drivetrain.final_ratio)

	testing.expect_value(test, import_car(test, archive, "p_206", "gravel").drivetrain.forward_gears, 5)

	zr := import_car(test, archive, "mg_zr", "tarmac")
	testing.expect_value(test, zr.drivetrain.layout, sim.Drive_Layout.Front_Wheels)
	_, locked := zr.drivetrain.differentials[.Front].(sim.Locked_Differential)
	testing.expect(test, locked)
	testing.expect_value(test, zr.drivetrain.brakes[.Rear_Right].handbrake_pressure, 25e6) // its tarmac file's
	up, has_up := zr.control_unit.shift_points[0].up.?
	testing.expectf(test, has_up && near_ratio(up, 8300 * math.PI / 30), "up %v", up)
	_, has_down := zr.control_unit.shift_points[0].down.?
	testing.expect(test, !has_down) // 0 rpm is no shift
}

import_tyres_of :: proc(test: ^testing.T, archive: []importer.Rbz_Entry, brand: string) -> (tyres: [sim.Tyre_Type]sim.Tyre) {
	for entry in archive {
		if entry.name != fmt.tprintf("Physics/%s/tyres.lsp", brand) do continue
		file, _ := importer.read_lsp(string(entry.data), context.temp_allocator)
		root, is_root := importer.file_root(file)
		testing.expect(test, is_root)
		reader := importer.Field_Reader{brand, make([dynamic]string, context.temp_allocator)}
		importer.import_tyres(&tyres, root, &reader)
		for problem in reader.problems do testing.expectf(test, false, "%s", problem)
	}
	return
}

@(test)
car_import_tyres :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	michelin := import_tyres_of(test, archive, "michelin")
	testing.expect(test, michelin == import_tyres_of(test, archive, "pirelli"))
	testing.expect_value(test, michelin[.Tarmac_Dry].full_deflection, 0.045)
	testing.expect_value(test, michelin[.Snow].full_deflection, 0.09)
	grip := michelin[.Tarmac_Dry].surface_grip
	testing.expectf(test, grip == {.Rough = 0.8, .Gravel = 0.8, .Tarmac = 1.0, .Snow = 0.2, .Dirt = 0.8, .Grass = 0.7}, "grip %v", grip)
}

import_surfaces :: proc(test: ^testing.T, archive: []importer.Rbz_Entry, car: string) -> (cars: [len(importer.SURFACES)]sim.Car) {
	for surface, index in importer.SURFACES do cars[index] = import_car(test, archive, car, surface)
	return
}

@(test)
car_forms_share_what_every_surface_has :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	shared, surfaces := importer.car_forms(import_surfaces(test, archive, "c_xsara"), nil)
	testing.expect(test, strings.contains(shared, "\n  :body (body"))
	testing.expect(test, !strings.contains(shared, ":wheels"))
	for text in surfaces {
		testing.expect(test, strings.has_prefix(text, "(car") && strings.contains(text, "\n  :wheels (wheels"))
		testing.expect(test, strings.has_suffix(text, "(from \"car.forms\" :car)\n"))
	}
	_, zr := importer.car_forms(import_surfaces(test, archive, "mg_zr"), nil)
	testing.expect(test, strings.contains(zr[2], "\n  :body (body")) // its tarmac file's own body
}

// The files layer as a forms read sees them: the surface's own value first, then car.forms, then damage.forms.
@(test)
car_forms_read_back_through_libforms :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	folder := fmt.tprintf("/dev/shm/rbr-forms-test-%d", os.get_pid())
	defer os.remove_all(folder)
	testing.expect(test, os.make_directory_all(fmt.tprintf("%s/cars/mg_zr", folder)) == nil)
	cars := import_surfaces(test, archive, "mg_zr")
	cars[0].damage[9].fire_share = 0.25 // a mark to find in damage.forms
	shared, surfaces := importer.car_forms(cars, nil)
	write :: proc(path, text: string) -> bool {return importer.write_file_whole(path, transmute([]u8)text)}
	testing.expect(test, write(fmt.tprintf("%s/damage.forms", folder), importer.damage_forms(cars[0])))
	testing.expect(test, write(fmt.tprintf("%s/cars/mg_zr/car.forms", folder), shared))
	testing.expect(test, write(fmt.tprintf("%s/cars/mg_zr/tarmac.forms", folder), surfaces[2]))

	file := forms.read(strings.clone_to_cstring(fmt.tprintf("%s/cars/mg_zr/tarmac.forms", folder), context.temp_allocator))
	defer forms.close(file)
	testing.expectf(test, forms.problem(file) == nil, "%s", forms.problem(file))
	mass := forms.field(file, forms.find(file, "body"), "inverse-mass")
	number: f64
	testing.expect(test, forms.decimal(mass, &number) && abs(number - 0.000714) < 1e-9) // tarmac's own body
	testing.expect_value(test, forms.find_text(file, "drag-area"), "1") // shared, from car.forms
	damage := forms.find(file, "damage")
	testing.expect(test, damage != nil && damage.type == forms.LIST)
	if damage == nil do return
	zone := &forms.items(damage)[9]
	testing.expect_value(test, forms.field_text(file, zone, "fire-share"), "0.25") // from damage.forms, two froms away
}
