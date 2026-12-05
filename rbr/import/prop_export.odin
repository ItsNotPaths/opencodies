package main

import "core:fmt"
import "core:strings"
import "../dataset"

// The game's prop kinds to the physics.lsp bodies they take; any other kind is fixed.
PROP_KIND_BODIES := [?]string {
	1  = "TRAFFIC_CONE",
	2  = "PIG",
	3  = "STREET_SIGN",
	6  = "BANNER_FENCE",
	7  = "LOG",
	8  = "LOG_POLE",
	9  = "WOODEN_FENCE_BAR",
	10 = "WOODEN_FENCE_POLE",
}
FIXED_PROP_BODY :: "GENERIC"
RESET_SURFACE :: 200 // a soft volume of this surface asks for a respawn

export_prop_bodies :: proc(game_directory, output_directory: string) -> Export_Error {
	reader := Field_Reader{"physics.lsp", make([dynamic]string, context.temp_allocator)}
	archive, archive_error := read_rbz(path_join(game_directory, "physics.rbz"), context.temp_allocator)
	if archive_error != .None do return .Bad_Input
	root, error := archive_lsp(archive, "Physics/physics.lsp")
	if error != .None do return .Bad_Input
	defs := make(Def_Table, context.temp_allocator)
	if load_defs(&defs, {{root}}) != .None do return .Bad_Input

	bodies := make([dynamic]dataset.Named_Prop_Body, context.temp_allocator)
	append(&bodies, dataset.Named_Prop_Body{FIXED_PROP_BODY, {motion = dataset.Fixed_Prop{}}})
	for name in PROP_KIND_BODIES {
		if name == "" do continue
		def, known := defs[name]
		if !known || def.type != "Solid" {
			report(&reader, "no Solid %s", name)
			continue
		}
		append(&bodies, dataset.Named_Prop_Body{name, prop_body(&reader, name, def.layers[:])})
	}
	for problem in reader.problems do fmt.eprintln(problem)
	if len(reader.problems) > 0 do return .Bad_Input
	if !make_folder(output_directory) do return .Write_Failed
	builder := strings.builder_make(context.temp_allocator)
	write_forms(&builder, dataset.Prop_Body_Table{bodies[:]})
	return write_file_whole(path_join(output_directory, "prop_bodies.forms"), builder.buf[:]) ? .None : .Write_Failed
}

@(private = "file")
prop_body :: proc(reader: ^Field_Reader, name: string, layers: []Lsp_List) -> (body: dataset.Prop_Body) {
	free := dataset.Free_Prop {
		inverse_mass    = field_number(reader, layers, name, "InverseMass"),
		inverse_inertia = field_vector(reader, layers, name, "vecLocalInverseInertiaDiagonal"),
	}
	if flag_on(reader, layers, name, "Sleepable") {
		free.sleep = dataset.Prop_Sleep {
			delay         = field_number(reader, layers, name, "SleepDelay"),
			speed         = field_number(reader, layers, name, "LinearSleepVelocity"),
			angular_speed = field_number(reader, layers, name, "AngularSleepVelocity"),
		}
	}
	body.motion = free
	body.wheels_pass = flag_on(reader, layers, name, "VerySoft")
	return
}

// A 0 or 1 field; left out is 0.
@(private = "file")
flag_on :: proc(reader: ^Field_Reader, layers: []Lsp_List, name, field: string) -> bool {
	if _, given := layered_field(layers, field); !given do return false
	return field_number(reader, layers, name, field) != 0
}

// The .trk's prop shapes as the sim's bodies. Departures: every placement keeps its file rotation and its scale
// reaches the corners (the original dropped the rotation of the hand placed ones); a shape is the convex hull of
// its corners (the original's own build refused a few concave rocks and broken boxes, which then never collided).
stage_prop_collision :: proc(stem: string, shapes: []Prop_Shape, names: ^Surface_Names) -> (collision: dataset.Stage_Prop_Collision, error: Export_Error) {
	out := make([dynamic]dataset.Prop_Shape, context.temp_allocator)
	for shape in shapes {
		entry := dataset.Prop_Shape{name = shape.name, body = prop_body_name(shape)}
		if len(shape.points) > 0 {
			surface, named := names[shape.surface].?
			if !named {
				fmt.eprintfln("%s: prop %s: surface id %d has no name in the exe", stem, shape.name, shape.surface)
				return {}, .Bad_Input
			}
			entry.solid = dataset.Solid_Part{surface, shape.points}
		}
		switch volume in shape.volume {
		case Prop_Box:
			// the file gives the half sizes across, up, then along
			half := volume.half_sizes
			entry.soft = dataset.Soft_Volume{dataset.Soft_Box{volume.centre, {half.x, half.z, half.y}}, shape.surface == RESET_SURFACE}
		case Prop_Sphere:
			entry.soft = dataset.Soft_Volume{dataset.Soft_Sphere{volume.centre, volume.radius}, shape.surface == RESET_SURFACE}
		}
		if entry.solid == nil && entry.soft == nil do continue
		placements := make([]dataset.Prop_Body_Placement, len(shape.placements), context.temp_allocator)
		for &placement, index in placements {
			from := shape.placements[index]
			placement = {from.handle, from.position, from.scale, from.rotation}
		}
		entry.placements = placements
		append(&out, entry)
	}
	return {out[:]}, .None
}

// The game took any shape whose path names a cone or a banner stand for that body, whatever its kind.
prop_body_name :: proc(shape: Prop_Shape) -> string {
	if strings.contains(shape.name, "CONE") do return "TRAFFIC_CONE"
	if strings.contains(shape.name, "BANNER_STAND") do return "BANNER_FENCE"
	if int(shape.kind) < len(PROP_KIND_BODIES) && PROP_KIND_BODIES[shape.kind] != "" do return PROP_KIND_BODIES[shape.kind]
	return FIXED_PROP_BODY
}
