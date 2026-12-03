// rbr-import <game directory> <output directory>: the game's files to the asset files and level of docs/scene.md.
package main

import "core:fmt"
import "core:os"
import "core:path/filepath"
import "core:strings"
import sim "../sim"

Export_Error :: enum {
	None,
	Not_Built,
	Bad_Input,
	Write_Failed,
}

Export :: struct {
	name:      string,
	procedure: proc(game_directory, output_directory: string) -> Export_Error,
}

EXPORTS :: [?]Export {
	{"textures", export_textures},
	{"car models", export_car_models},
	{"stage models", export_stage_models},
	{"levels", export_levels},
	{"car physics", export_car_physics},
}

main :: proc() {
	if len(os.args) != 3 {
		fmt.eprintln("usage: rbr-import <game directory> <output directory>")
		os.exit(2)
	}
	game_directory, output_directory := os.args[1], os.args[2]
	failed := false
	for export in EXPORTS {
		error := export.procedure(game_directory, output_directory)
		fmt.printfln("%s: %v", export.name, error)
		failed ||= error != .None
	}
	if failed do os.exit(1)
}

// (hole texture-export :tags asset :sev missing-system :needs (rbz-reader)) copy each car's and stage's DDS to textures/<owner>/, bytes as stored.
export_textures :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole car-model-export :tags asset :sev missing-system :needs (glb-writer)) Cars/<car>/<car>.sgc to cars/<car>.glb with the node names of docs/scene.md.
export_car_models :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole stage-model-export :tags asset :sev missing-system :needs (glb-writer)) Maps/<stage>.lbs and .trk to stages/<stage>/<piece>.glb and index.json; the split is not known yet.
export_stage_models :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole level-export :tags level :sev missing-system :needs (glb-writer)) Maps/<stage>.col, .mat and .dls to stages/<stage>/collision.glb with surface codes and markers.
export_levels :: proc(game_directory, output_directory: string) -> Export_Error {
	return .Not_Built
}

// (hole car-physics-import :tags physics :sev unchecked :needs (rbz-reader lsp-reader car-dataset)) physics.rbz and the exe to cars/<car>/car.forms, the values shared by every surface, and <surface>.forms, its own values then (from "car.forms" :car); tyres.forms, the seven tyre types. Keys are the sim's field names in kebab case, SI units; the exe's values first, the files over them, as the game took them.
export_car_physics :: proc(game_directory, output_directory: string) -> Export_Error {
	archive, archive_error := read_rbz(path_join(game_directory, "physics.rbz"), context.temp_allocator)
	exe, exe_error := os.read_entire_file_from_path(path_join(game_directory, "RichardBurnsRally_SSE.exe"), context.temp_allocator)
	if archive_error != .None || exe_error != nil do return .Bad_Input
	run, load_error := load_exe(exe, context.temp_allocator)
	if load_error != .None do return .Bad_Input
	defer close_exe(run)

	reader := Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	template := new(sim.Car, context.temp_allocator)
	extract_engine(run, &template.engine, &reader)
	extract_damage(run, &template.damage, &reader)
	extract_car_constants(run, template, &reader)
	tyres := new(sim.Tyre_Set, context.temp_allocator)
	if tyre_file, error := archive_lsp(archive, "Physics/michelin/tyres.lsp"); error == .None {
		import_tyres(tyres, tyre_file, &reader)
	} else {
		append(&reader.problems, "no Physics/michelin/tyres.lsp")
	}
	extract_tyre_constants(run, tyres, &reader)

	cars := new([len(CARS)][len(SURFACES)]sim.Car, context.temp_allocator)
	for car, car_index in CARS {
		for surface, surface_index in SURFACES {
			reader.car = fmt.tprintf("%s %s", car, surface)
			files, name, error := read_car_files(archive, car, surface, context.temp_allocator)
			if error != .None {
				append(&reader.problems, fmt.tprintf("%s: %v", name, error))
				continue
			}
			result := &cars[car_index][surface_index]
			result^ = template^
			import_chassis(result, files, &reader)
			import_drivetrain(&result.drivetrain, files, &reader)
			import_control_unit(&result.control_unit, result.drivetrain.forward_gears, files, &reader)
			import_engine(&result.engine, files, &reader)
		}
	}
	for problem in reader.problems do fmt.eprintln(problem)
	if len(reader.problems) > 0 do return .Bad_Input

	if os.make_directory_all(output_directory) != nil do return .Write_Failed
	builder := strings.builder_make(context.temp_allocator)
	write_forms(&builder, tyres^)
	if !write_file_whole(path_join(output_directory, "tyres.forms"), builder.buf[:]) do return .Write_Failed
	if !write_file_whole(path_join(output_directory, "damage.forms"), transmute([]u8)damage_forms(template^)) do return .Write_Failed
	for car, car_index in CARS {
		folder := path_join(output_directory, "cars", car)
		if os.make_directory_all(folder) != nil do return .Write_Failed
		shared, surfaces := car_forms(cars[car_index], car_notes(car))
		if !write_file_whole(path_join(folder, "car.forms"), transmute([]u8)shared) do return .Write_Failed
		for surface, surface_index in SURFACES {
			path := path_join(folder, fmt.tprintf("%s.forms", surface))
			if !write_file_whole(path, transmute([]u8)surfaces[surface_index]) do return .Write_Failed
		}
	}
	return .None
}

// Comments a car's files carry, by the path of keys to the value.
CAR_NOTES :: [?]struct {
	car, path, text: string,
}{
	{"mg_zr", "drivetrain.layout", "front-wheel drive, which the sim's drivetrain solve does not hold yet"},
	{"mg_zr", "drivetrain.differentials.front", "locked: the original's front-driven solve never let these plates slip by their torque"},
}

@(private = "file")
car_notes :: proc(car: string) -> map[string]string {
	notes := make(map[string]string, context.temp_allocator)
	for note in CAR_NOTES do if note.car == car do notes[note.path] = note.text
	return notes
}

@(private = "file")
archive_lsp :: proc(archive: []Rbz_Entry, name: string) -> (root: Lsp_List, error: Read_Error) {
	for entry in archive {
		if entry.name != name do continue
		file := read_lsp(string(entry.data), context.temp_allocator) or_return
		is_root: bool
		root, is_root = file_root(file)
		return root, is_root ? .None : .Bad_Archive
	}
	return nil, .Missing
}

@(private = "file")
path_join :: proc(parts: ..string) -> string {
	path, _ := filepath.join(parts, context.temp_allocator)
	return path
}
