package main

import "core:fmt"
import "core:strings"
import sim "../sim"

// materials.forms: every surface the game defined, by the name the stages' surfaces.forms use.
Material_Table :: struct {
	materials: []Named_Material,
}
Named_Material :: struct {
	name:     string,
	material: sim.Material,
}

export_materials :: proc(game_directory, output_directory: string) -> Export_Error {
	reader := Field_Reader{"physics.lsp", make([dynamic]string, context.temp_allocator)}
	materials := physics_materials(game_directory, &reader)
	for problem in reader.problems do fmt.eprintln(problem)
	if len(reader.problems) > 0 do return .Bad_Input
	if !make_folder(output_directory) do return .Write_Failed
	builder := strings.builder_make(context.temp_allocator)
	write_forms(&builder, Material_Table{materials})
	return write_file_whole(path_join(output_directory, "materials.forms"), builder.buf[:]) ? .None : .Write_Failed
}

// The surfaces physics.rbz's physics.lsp defines.
physics_materials :: proc(game_directory: string, reader: ^Field_Reader) -> []Named_Material {
	archive, archive_error := read_rbz(path_join(game_directory, "physics.rbz"), context.temp_allocator)
	if archive_error != .None {
		report(reader, "physics.rbz: %v", archive_error)
		return nil
	}
	root, error := archive_lsp(archive, "Physics/physics.lsp")
	if error != .None {
		report(reader, "Physics/physics.lsp: %v", error)
		return nil
	}
	return import_materials(root, reader, context.temp_allocator)
}

// (hole surface-import :tags (physics level) :sev unchecked :needs (lsp-reader)) physics.lsp's MaterialManager to sim.Material, field by field; a field a surface leaves out is 0, as the game's default. A surface without +VALID was not defined: the game read Undefined in its place, and the level export names Undefined for it. +BENDABLE surfaces (stumps, small rocks) keep a spring in eLow and eHigh, the others restitution. HARD and SOFT are read by nothing in the physics step.
import_materials :: proc(root: Lsp_List, reader: ^Field_Reader, allocator := context.allocator) -> []Named_Material {
	values, found := section_field(root, "MaterialManager")
	manager, is_section := single_list(values)
	if !found || !is_section {
		report(reader, "physics.lsp has no MaterialManager")
		return nil
	}
	materials := make([dynamic]Named_Material, allocator)
	for index := 1; index + 1 < len(manager); index += 1 {
		name, is_name := manager[index].(Lsp_Symbol)
		section, is_list := manager[index + 1].(Lsp_List)
		if !is_name || !is_list do continue
		flags, _ := section_field(section, "Flags")
		if string(name) != "Undefined" && !has_flag(flags, "+VALID") do continue
		append(&materials, Named_Material{string(name), import_material(reader, string(name), section, has_flag(flags, "+BENDABLE"))})
	}
	return materials[:]
}

@(private = "file")
import_material :: proc(reader: ^Field_Reader, name: string, section: Lsp_List, bendable: bool) -> (material: sim.Material) {
	number :: proc(reader: ^Field_Reader, name: string, section: Lsp_List, field: string) -> f32 {
		values, found := section_field(section, field)
		if !found do return 0
		if len(values) == 1 {
			if value, is_number := values[0].(f64); is_number do return f32(value)
		}
		report(reader, "surface %s %s is not one number", name, field)
		return 0
	}
	kind := int(number(reader, name, section, "Type"))
	if kind < 0 || kind > int(max(sim.Surface_Kind)) {
		report(reader, "surface %s Type %d is no surface kind", name, kind)
		kind = 0
	}
	material.kind = sim.Surface_Kind(kind)
	material.ground_offset = number(reader, name, section, "SolidGroundOffset")
	material.static_friction = number(reader, name, section, "myStatic")
	material.kinetic_friction = number(reader, name, section, "myKinetic")
	material.soil_static_friction = number(reader, name, section, "myStaticSoil")
	material.soil_kinetic_friction = number(reader, name, section, "myKineticSoil")
	material.sink_factor = number(reader, name, section, "SinkFactor")
	material.soil_density = number(reader, name, section, "SoilDensity")
	material.soil_thickness = number(reader, name, section, "SoilThickness")
	// the game took a wavelength of 0 for no bumps
	if wavelength := number(reader, name, section, "BumpFrequency"); wavelength != 0 {
		material.bumps = sim.Bumps{number(reader, name, section, "BumpAmplitude"), wavelength}
	}
	material.water = number(reader, name, section, "WaterFactor")
	material.rolling_resistance = number(reader, name, section, "RollingResistance")
	material.impact_friction_slow = number(reader, name, section, "CollMyLow")
	material.impact_friction_fast = number(reader, name, section, "CollMyHigh")
	low, high := number(reader, name, section, "eLow"), number(reader, name, section, "eHigh")
	material.response = bendable ? sim.Give{stiffness = low, force_limit = high} : sim.Bounce{restitution_slow = low, restitution_fast = high}
	return
}

@(private = "file")
has_flag :: proc(flags: Lsp_List, flag: string) -> bool {
	for value in flags do if word, is_word := value.(Lsp_Symbol); is_word && string(word) == flag do return true
	return false
}
