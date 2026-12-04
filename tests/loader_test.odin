package tests

import "core:fmt"
import "core:os"
import "core:reflect"
import "core:strings"
import "core:testing"
import importer "../import"
import loader "../loader"
import sim "../sim"

// A car's files as rbr-import writes them, in a fresh folder; the path of its surface file.
write_car_files :: proc(folder, car: string, cars: [len(importer.SURFACES)]sim.Car, surface: int) -> string {
	os.make_directory_all(fmt.tprintf("%s/cars/%s", folder, car))
	shared, surfaces := importer.car_forms(cars, nil)
	write :: proc(path, text: string) {importer.write_file_whole(path, transmute([]u8)text)}
	write(fmt.tprintf("%s/damage.forms", folder), importer.damage_forms(cars[0]))
	write(fmt.tprintf("%s/cars/%s/car.forms", folder, car), shared)
	names := importer.SURFACES
	path := fmt.tprintf("%s/cars/%s/%s.forms", folder, car, names[surface])
	write(path, surfaces[surface])
	return path
}

@(test)
loader_reads_back_what_the_importer_wrote :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	folder := fmt.tprintf("/dev/shm/rbr-loader-test-%d", os.get_pid())
	defer os.remove_all(folder)
	for car in ([]string{"c_xsara", "mg_zr"}) {
		cars := import_surfaces(test, archive, car)
		cars[2].engine.turbo = sim.Turbo{inertia = 0.001, compressor = {3 = {speed = 5000}}} // a maybe with something in it
		cars[2].damage[7] = {entries = {0 = {effect = .Mount, threshold = 2500, gain = 1, target = sim.Mounted_Part.Wing}}, entry_count = 1}
		cars[0].damage = cars[2].damage
		cars[1].damage = cars[2].damage
		// a zero cylinder would build a work table of NaN, which equals nothing
		for &surface in cars do surface.engine.geometry = importer.FITTED_CYLINDER
		hull, _ := importer.import_hull({cube_hull()}, {}, context.temp_allocator)
		for &surface in cars do surface.hull = hull
		path := write_car_files(folder, car, cars, 2)
		loaded, error := loader.load_car(path, context.temp_allocator)
		testing.expectf(test, error.problem == "", "%s", error.problem)
		expected := cars[2]
		expected.engine.work = sim.build_work_table(expected.engine.geometry)
		testing.expectf(test, hulls_equal(loaded.hull, expected.hull), "%s tarmac's hull does not read back as written", car)
		// field by field: reflect.equal follows neither a maybe's slices nor, on the whole car, every field
		for field in reflect.struct_fields_zipped(sim.Car) {
			if field.name == "hull" do continue
			left, right := any{rawptr(uintptr(&loaded) + field.offset), field.type.id}, any{rawptr(uintptr(&expected) + field.offset), field.type.id}
			testing.expectf(test, reflect.equal(left, right, including_indirect_array_recursion = true), "%s tarmac's %s does not read back as written", car, field.name)
		}
	}

	tyres_path := fmt.tprintf("%s/tyres.forms", folder)
	tyres := import_tyres_of(test, archive, "michelin")
	builder := strings.builder_make(context.temp_allocator)
	importer.write_forms(&builder, tyres)
	importer.write_file_whole(tyres_path, builder.buf[:])
	loaded_tyres, error := loader.load_tyres(tyres_path, context.temp_allocator)
	testing.expectf(test, error.problem == "", "%s", error.problem)
	testing.expect(test, loaded_tyres == tyres)
}

@(test)
loader_names_what_will_not_read :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	archive := game_archive()
	if archive == nil do return
	folder := fmt.tprintf("/dev/shm/rbr-loader-bad-%d", os.get_pid())
	defer os.remove_all(folder)
	cars := import_surfaces(test, archive, "c_xsara")
	hull, _ := importer.import_hull({cube_hull()}, {}, context.temp_allocator)
	for &surface in cars do surface.hull = hull
	path := write_car_files(folder, "c_xsara", cars, 0)
	good, _ := os.read_entire_file_from_path(path, context.temp_allocator)
	shared_path := fmt.tprintf("%s/cars/c_xsara/car.forms", folder)
	shared, _ := os.read_entire_file_from_path(shared_path, context.temp_allocator)
	// an edge naming a point the hull does not have
	edges := strings.index(string(shared), ":edges")
	first := edges + strings.index(string(shared[edges:]), ":points (") + len(":points (")
	importer.write_file_whole(shared_path, transmute([]u8)strings.concatenate({string(shared[:first]), "99 ", string(shared[first + 2:])}, context.temp_allocator))
	_, hull_error := loader.load_car(path, context.temp_allocator)
	testing.expectf(test, strings.contains(hull_error.problem, "hull: an edge names a point"), "%q", hull_error.problem)
	importer.write_file_whole(shared_path, shared)
	cases := []struct {
		from, to, expected: string,
	} {
		{":steered true", ":steered maybe", "wheels.front-left.suspension.steered"},
		{":wishbone-length 0.33", ":wishbone-length many", "wheels.front-left.suspension.wishbone-length"},
		{":wishbone-length 0.33", "", "wheels.front-left.suspension: no wishbone-length"},
		{"(suspension", "(springs", "wheels.front-left.suspension: suspension wanted"},
		{":layout all-wheels", ":layout six-wheels", "drivetrain.layout"},
	}
	for item in cases {
		text, _ := strings.replace(string(good), item.from, item.to, 1, context.temp_allocator)
		importer.write_file_whole(path, transmute([]u8)text)
		_, error := loader.load_car(path, context.temp_allocator)
		testing.expectf(test, strings.contains(error.problem, item.expected), "%q gave %q", item.to, error.problem)
	}
}
