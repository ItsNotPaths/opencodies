package main

import "core:fmt"
import sim "../sim"

// The tyre file's TyreType00 to 06, in the order of sim.Tyre_Type. Both brands' files are the same.
import_tyres :: proc(tyres: ^[sim.Tyre_Type]sim.Tyre, root: Lsp_List, reader: ^Field_Reader) {
	for &tyre, type in tyres do tyre = import_tyre(reader, root, fmt.tprintf("TyreType%02d", int(type)))
}

@(private = "file")
import_tyre :: proc(reader: ^Field_Reader, root: Lsp_List, name: string) -> (tyre: sim.Tyre) {
	layers := []Lsp_List{root}
	number :: proc(reader: ^Field_Reader, layers: []Lsp_List, name, field: string) -> f32 {
		return field_number(reader, layers, "tyres", name, field)
	}
	table :: proc(reader: ^Field_Reader, layers: []Lsp_List, name, field: string, values: []f32) {
		for &value, index in values do value = field_number(reader, layers, "tyres", name, fmt.tprintf("%s%d", field, index))
	}
	table(reader, layers, name, "CrnStf_L", tyre.cornering_stiffness[:])
	table(reader, layers, name, "TrctStf_L", tyre.traction_stiffness[:])
	table(reader, layers, name, "CrnMyFct_L", tyre.cornering_grip[:])
	table(reader, layers, name, "TrctMyFct_L", tyre.traction_grip[:])
	table(reader, layers, name, "SlpPkCrn_L", tyre.cornering_peak_slip[:])
	table(reader, layers, name, "SlpPkTrct_L", tyre.traction_peak_slip[:])
	table(reader, layers, name, "StfFct_P", tyre.pressure_stiffness[:])
	table(reader, layers, name, "RubMyFct_T", tyre.rubber_grip[:])
	table(reader, layers, name, "RubWear_T", tyre.rubber_wear[:])
	// over the surface kinds, in sim.Surface_Kind's order
	for kind in sim.Surface_Kind {
		tyre.surface_grip[kind] = number(reader, layers, name, fmt.tprintf("SFric_T%d", int(kind)))
		tyre.wet_slope[kind] = number(reader, layers, name, fmt.tprintf("WetSlope_T%d", int(kind)))
		tyre.worn_grip[kind] = number(reader, layers, name, fmt.tprintf("WearFtr_T%d", int(kind)))
	}
	tyre.reference_friction = 1 // the car's wheel gave it in the original, 1 in every car
	tyre.lateral_stiffness = number(reader, layers, name, "CarcassStiffnessLateral")
	tyre.torsional_stiffness = number(reader, layers, name, "CarcassStiffnessTorsional")
	tyre.wetness_design = number(reader, layers, name, "WetnessDesign")
	// the snow tyre names none, so the game kept its built-in one, which only the exe holds
	if _, given := layered_field(layers, name, "WetnessWearFtr"); given do tyre.worn_wet_grip = number(reader, layers, name, "WetnessWearFtr")
	tyre.tread_width = number(reader, layers, name, "TreadWidth")
	tyre.carcass_radius = number(reader, layers, name, "CarcassRadius")
	tyre.carcass_width = number(reader, layers, name, "CarcassWidth")
	tyre.carcass_thickness = number(reader, layers, name, "CarcassThickness")
	tyre.tread_depth = number(reader, layers, name, "TreadDepth")
	tyre.tread_coverage = number(reader, layers, name, "TreadCoverage")
	tyre.tread_elasticity = number(reader, layers, name, "TreadElasticity")
	tyre.vertical_stiffness = number(reader, layers, name, "CarcassStiffnessVertical")
	tyre.pressure_ratio = number(reader, layers, name, "PressureRatio")
	tyre.full_deflection = number(reader, layers, name, "SideWallHeight")
	tyre.hub_offset = number(reader, layers, name, "HubOffset")
	// rolling_radius and the three heat masses: only in the exe
	return
}
