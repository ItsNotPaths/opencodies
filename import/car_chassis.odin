package main

import "core:fmt"
import "core:math/linalg"
import sim "../sim"

// One car on one surface as the game merged it: the car's common file, then its surface file, in the def table;
// the default setup for that surface, which the game copied over the def last; the setup menu's options.
Car_Files :: struct {
	defs:    Def_Table,
	setup:   Lsp_List,
	options: Lsp_List,
}

// What a mapping could not find, each with where it looked; the texts come from the list's allocator.
Field_Reader :: struct {
	car:      string, // "c_xsara gravel"
	problems: [dynamic]string,
}

report :: proc(reader: ^Field_Reader, format: string, arguments: ..any) {
	text := fmt.aprintf(format, ..arguments, allocator = reader.problems.allocator)
	append(&reader.problems, fmt.aprintf("%s: %s", reader.car, text, allocator = reader.problems.allocator))
}

CORNER_NAMES := [sim.Corner]string {
	.Front_Left  = "LF",
	.Front_Right = "RF",
	.Rear_Left   = "LB",
	.Rear_Right  = "RB",
}

HINGED_NAMES := [sim.Hinged_Part]string {
	.Door_Left  = "CAR_DOOR_L",
	.Door_Right = "CAR_DOOR_R",
	.Bonnet     = "CAR_BONNET",
	.Exhaust    = "CAR_EXHAUSTPIPE",
}

MOUNTED_NAMES := [sim.Mounted_Part]string {
	.Front_Bumper = "CAR_BUMPER_F",
	.Rear_Bumper  = "CAR_BUMPER_B",
	.Wing         = "CAR_WING",
}

// The car's frame starts at its centre of gravity, so every body point is moved by it once; directions are not.
import_chassis :: proc(car: ^sim.Car, files: Car_Files, reader: ^Field_Reader) {
	centre := def_vector(reader, files, "CAR_BODY", "vecCenterOfGravity")
	car.centre_of_gravity = centre

	car.body.inverse_mass = def_number(reader, files, "CAR_ROOT", "InverseMass")
	inertia := def_vector(reader, files, "CAR_ROOT", "vecLocalInverseInertiaDiagonal")
	car.body.inverse_inertia = {inertia.x, 0, 0, 0, inertia.y, 0, 0, 0, inertia.z}
	car.drag_area = def_number(reader, files, "CAR_ROOT", "FrontArea") * def_number(reader, files, "CAR_ROOT", "DragCoefficient")
	car.front_anti_roll = setup_number(reader, files, "Car", "FrontRollBarStiffness")
	car.rear_anti_roll = setup_number(reader, files, "Car", "RearRollBarStiffness")
	car.steering = {
		lock       = setup_number(reader, files, "Car", "MaxSteeringLock"),
		rack_ratio = def_number(reader, files, "CAR_ROOT", "SteeringRackRatio"),
	}
	// the exe's values, already in the car, that the files do not give
	for &wheel, corner in car.wheels {
		from_exe := wheel
		wheel = import_wheel(reader, files, corner, centre)
		wheel.suspension.bent_camber = from_exe.suspension.bent_camber
		wheel.spring_damper.droop_stiffness = from_exe.spring_damper.droop_stiffness
	}
	for &hinge, part in car.hinges {
		restitution := hinge.restitution
		hinge = import_hinge(reader, files, HINGED_NAMES[part], centre)
		hinge.restitution = restitution
	}
	for &mount, part in car.mounts do mount = def_vector(reader, files, MOUNTED_NAMES[part], "vecBasePoint_PRF") - centre
}

@(private = "file")
import_wheel :: proc(reader: ^Field_Reader, files: Car_Files, corner: sim.Corner, centre: [3]f32) -> sim.Wheel {
	name := fmt.tprintf("CAR_WHEEL_%s", CORNER_NAMES[corner])
	setup_wheel := fmt.tprintf("Wheel%s", CORNER_NAMES[corner])
	springs := fmt.tprintf("SpringDamper%s", CORNER_NAMES[corner])
	suspension := sim.Suspension {
		joint_mount         = def_vector(reader, files, name, "vecJointMount_VF") - centre,
		joint_axis          = def_vector(reader, files, name, "vecJointAxis_VF"),
		wishbone_length     = def_number(reader, files, name, "WishboneLength"),
		wishbone_side       = def_number(reader, files, name, "WishboneSign"),
		top_mount           = top_mount(reader, files, corner) - centre,
		top_mount_up        = def_vector(reader, files, name, "vecTopMountDeformUpAxis_RF"),
		top_mount_side      = def_vector(reader, files, name, "vecTopMountDeformSideAxis_RF"),
		top_mount_up_give   = def_number(reader, files, name, "TopMountMaxDeformUp"),
		top_mount_side_give = def_number(reader, files, name, "TopMountMaxDeformSide"),
		strut_offset        = def_number(reader, files, name, "StrutDimX"),
		strut_length        = def_number(reader, files, name, "StrutDimZ"),
		axle_inclination    = setup_number(reader, files, setup_wheel, "WheelAxisInclination"),
		hub_point           = def_vector(reader, files, name, "vecStrutHubPoint_SF"),
		rod_mount           = def_vector(reader, files, name, "vecStrutRodMount_SF"),
		rack_mount          = def_vector(reader, files, name, "vecSteeringMount_VF") - centre,
		rack_axis           = def_vector(reader, files, name, "vecSteeringAxis_VF"),
		rod_length          = setup_number(reader, files, setup_wheel, "SteeringRodLength"),
		rod_side            = def_number(reader, files, name, "SteeringSign"),
		steered             = def_number(reader, files, name, "IsSteered") != 0,
		inverse_mass        = def_number(reader, files, name, "InverseMass"),
		// bent_camber: only in the exe
	}
	spring_damper := sim.Spring_Damper {
		spring_length         = setup_number(reader, files, springs, "SpringLength"),
		spring_stiffness      = setup_number(reader, files, springs, "SpringStiffness"),
		helper_minimum_length = setup_number(reader, files, springs, "HelperSpringMinLength"),
		helper_length         = setup_number(reader, files, springs, "HelperSpringLength"),
		helper_stiffness      = setup_number(reader, files, springs, "HelperSpringStiffness"),
		platform_height       = setup_number(reader, files, setup_wheel, "StrutPlatformHeight"),
		inner_bump_rubber     = def_number(reader, files, name, "SpringDamper", "InnerBumpRubberPos"),
		outer_bump_rubber     = def_number(reader, files, name, "SpringDamper", "OuterBumpRubberPos"),
		bump_rubber_stiffness = def_number(reader, files, name, "SpringDamper", "BumpRubberStiffness"),
		rubber_damping        = def_number(reader, files, name, "SpringDamper", "DampingBumpRubber"),
		bump_damping          = setup_number(reader, files, springs, "DampingBump"),
		rebound_damping       = setup_number(reader, files, springs, "DampingRebound"),
		// droop_stiffness: only in the exe; no file gives a fast rebound, so it stays none
	}
	break_speed := setup_number(reader, files, springs, "BumpHighSpeedBreak")
	if break_speed != 0 {
		spring_damper.fast_bump = sim.Fast_Damping{break_speed, setup_number(reader, files, springs, "DampingBumpHighSpeed")}
	}
	return {suspension, spring_damper, setup_number(reader, files, fmt.tprintf("Tyre%s", CORNER_NAMES[corner]), "Pressure")}
}

// The files give the hinge in two frames, the car's and the part's own, each by an axis and a zero direction; at
// angle 0 the part's frame turns into the car's by the one basis times the other's inverse.
@(private = "file")
import_hinge :: proc(reader: ^Field_Reader, files: Car_Files, name: string, centre: [3]f32) -> sim.Hinge {
	axis := linalg.normalize(def_vector(reader, files, name, "vecHingeAxis_RF"))
	car_basis := hinge_basis(axis, def_vector(reader, files, name, "vecZeroAxis_RF"))
	part_basis := hinge_basis(def_vector(reader, files, name, "vecHingeAxis_BF"), def_vector(reader, files, name, "vecZeroAxis_BF"))
	part_to_car := car_basis * linalg.transpose(part_basis)
	hinge := sim.Hinge {
		axis    = axis,
		point   = def_vector(reader, files, name, "vecHingePoint_RF") - centre,
		lever   = part_to_car * -def_vector(reader, files, name, "vecHingePoint_BF"),
		rest    = linalg.quaternion_from_matrix3_f32(part_to_car),
		least   = def_number(reader, files, name, "HingeMinAngle"),
		most    = def_number(reader, files, name, "HingeMaxAngle"),
		start   = def_number(reader, files, name, "HingeDefaultAngle"),
		inertia = def_number(reader, files, name, "InertiaHingeAxis"),
		mass    = 1 / def_number(reader, files, name, "InverseMass"),
		// restitution: only in the exe
	}
	// a part with no face, the exhaust, takes no air
	if def_has(files, name, "FaceArea") {
		hinge.face_area = def_number(reader, files, name, "FaceArea")
		hinge.face_normal = part_to_car * def_vector(reader, files, name, "vecFaceNormal_BF")
	}
	if def_has(files, name, "Spring0Type") && def_number(reader, files, name, "Spring0Type") == 2 {
		hinge.stop = sim.Hinge_Stop {
			centre     = def_number(reader, files, name, "Spring0Pos"),
			half_width = def_number(reader, files, name, "Spring0Span"),
			stiffness  = def_number(reader, files, name, "Spring0Stiff"),
			damping    = def_number(reader, files, name, "Spring0Damp"),
			give       = def_number(reader, files, name, "Spring0MaxDisp"),
		}
	}
	hinge.starts_free = def_has(files, name, "Unlocked") && def_number(reader, files, name, "Unlocked") != 0
	return hinge
}

// Columns: the axis, the zero direction made square to it, and their cross.
@(private = "file")
hinge_basis :: proc(axis, zero: [3]f32) -> matrix[3, 3]f32 {
	first := linalg.normalize(axis)
	second := linalg.normalize(zero - first * linalg.dot(first, zero))
	third := linalg.cross(first, second)
	return {
		first.x, second.x, third.x,
		first.y, second.y, third.y,
		first.z, second.z, third.z,
	}
}

// The setup's own top mount; a setup without one names a slot of the setup menu's list.
@(private = "file")
top_mount :: proc(reader: ^Field_Reader, files: Car_Files, corner: sim.Corner) -> [3]f32 {
	setup_wheel := fmt.tprintf("Wheel%s", CORNER_NAMES[corner])
	if _, given := layered_field([]Lsp_List{files.setup}, setup_wheel, "vecTopMountPosition"); given {
		return setup_vector(reader, files, setup_wheel, "vecTopMountPosition")
	}
	slot := int(setup_number(reader, files, setup_wheel, "TopMountSlot"))
	options := []Lsp_List{files.options}
	return field_vector(reader, options, "options", fmt.tprintf("WheelOptions%s", CORNER_NAMES[corner]), fmt.tprintf("vecTopMount%02d", slot))
}

def_has :: proc(files: Car_Files, instance: string, path: ..string) -> bool {
	def, known := files.defs[instance]
	if !known do return false
	_, found := layered_field(def.layers[:], ..path)
	return found
}

def_number :: proc(reader: ^Field_Reader, files: Car_Files, instance: string, path: ..string) -> f32 {
	def, known := files.defs[instance]
	if !known {
		report(reader, "no %s", instance)
		return 0
	}
	return field_number(reader, def.layers[:], instance, ..path)
}

def_vector :: proc(reader: ^Field_Reader, files: Car_Files, instance: string, path: ..string) -> [3]f32 {
	def, known := files.defs[instance]
	if !known {
		report(reader, "no %s", instance)
		return 0
	}
	return field_vector(reader, def.layers[:], instance, ..path)
}

setup_number :: proc(reader: ^Field_Reader, files: Car_Files, path: ..string) -> f32 {
	setup := []Lsp_List{files.setup}
	return field_number(reader, setup, "setup", ..path)
}

options_number :: proc(reader: ^Field_Reader, files: Car_Files, path: ..string) -> f32 {
	options := []Lsp_List{files.options}
	return field_number(reader, options, "options", ..path)
}

setup_vector :: proc(reader: ^Field_Reader, files: Car_Files, path: ..string) -> [3]f32 {
	setup := []Lsp_List{files.setup}
	return field_vector(reader, setup, "setup", ..path)
}

// One number, or a problem.
field_number :: proc(reader: ^Field_Reader, layers: []Lsp_List, where_from: string, path: ..string) -> f32 {
	values, found := layered_field(layers, ..path)
	if found && len(values) == 1 {
		if number, is_number := values[0].(f64); is_number do return f32(number)
	}
	report(reader, "%s %v is not one number", where_from, path)
	return 0
}

// Three numbers, or a problem; the game kept an earlier value for a missing one, which no file here relies on.
@(private = "file")
field_vector :: proc(reader: ^Field_Reader, layers: []Lsp_List, where_from: string, path: ..string) -> (vector: [3]f32) {
	values, found := layered_field(layers, ..path)
	if found && len(values) == 3 {
		all_numbers := true
		for value, axis in values {
			number, is_number := value.(f64)
			vector[axis] = f32(number)
			all_numbers &&= is_number
		}
		if all_numbers do return vector
	}
	report(reader, "%s %v is not three numbers", where_from, path)
	return 0
}
