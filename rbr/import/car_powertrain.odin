package main

import "core:fmt"
import "core:math"
import sim "../sim"

DIFFERENTIAL_NAMES := [sim.Differential_Position]string {
	.Centre = "Center",
	.Front  = "Front",
	.Rear   = "Rear",
}

// The setup names each gear by its place in the setup menu's gear list; a ratio is gear teeth over pinion teeth.
import_drivetrain :: proc(drivetrain: ^sim.Drivetrain, files: Car_Files, reader: ^Field_Reader) {
	front_driven := def_has(files, "CAR_ROOT", "Drive", "DriveType") && def_number(reader, files, "CAR_ROOT", "Drive", "DriveType") == 3
	drivetrain.layout = front_driven ? .Front_Wheels : .All_Wheels
	drivetrain.reverse = picked_ratio(reader, files, "GearId0")
	drivetrain.forward_gears = int(def_number(reader, files, "CAR_ROOT", "Drive", "NumberOfGears")) - 2 // reverse and neutral count in it
	if drivetrain.forward_gears < 1 || drivetrain.forward_gears > sim.MAX_FORWARD_GEARS {
		report(reader, "%d forward gears", drivetrain.forward_gears)
		drivetrain.forward_gears = 0
	}
	for gear in 0 ..< drivetrain.forward_gears do drivetrain.forward[gear] = picked_ratio(reader, files, fmt.tprintf("GearId%d", gear + 2))
	drivetrain.final_ratio = picked_ratio(reader, files, "FinalDriveId") / picked_ratio(reader, files, "DropGearId")
	drivetrain.input_inertia = def_number(reader, files, "CAR_ROOT", "Drive", "GearBoxInertiaIn")
	drivetrain.output_inertia = def_number(reader, files, "CAR_ROOT", "Drive", "GearBoxInertiaOut")
	// every gear in the list holds the same; the first forward gear's stands for the box
	first := gear_list_name(reader, files, "GearId2")
	drivetrain.gear_torque_least = options_number(reader, files, "DriveOptions", fmt.tprintf("%sTorqueMin", first))
	drivetrain.gear_torque_most = options_number(reader, files, "DriveOptions", fmt.tprintf("%sTorqueMax", first))

	for &differential, position in drivetrain.differentials {
		torque := setup_number(reader, files, "Drive", fmt.tprintf("%sDiffMaxTorque", DIFFERENTIAL_NAMES[position]))
		differential = sim.Plate_Differential{torque}
	}
	// the original's front-driven solve never let the front plates slip by their torque, only by one wheel's brake
	if front_driven do drivetrain.differentials[.Front] = sim.Locked_Differential{}

	handbrake := def_number(reader, files, "CAR_ROOT", "Drive", "MaxHandbrakePressure")
	for &brake, corner in drivetrain.brakes {
		front := corner == .Front_Left || corner == .Front_Right
		axle := front ? "Front" : "Rear"
		brake.foot_pressure = setup_number(reader, files, "Drive", fmt.tprintf("MaxBrakePressure%s", axle))
		brake.handbrake_pressure = front ? 0 : handbrake // the handbrake works the rear wheels only
		brake.piston_area = options_number(reader, files, "DriveOptions", fmt.tprintf("%sBrake0PistonArea", axle))
		brake.radius = options_number(reader, files, "DriveOptions", fmt.tprintf("%sBrake0RadiusEff", axle))
		// friction: only in the exe
	}
	// wheel_inertia, clutch, shift_out, shift_in, starter: only in the exe
}

// Shift points come in rpm with 0 for none; the lock maps from the setup, the rest from the car's own section.
import_control_unit :: proc(control_unit: ^sim.Control_Unit, forward_gears: int, files: Car_Files, reader: ^Field_Reader) {
	for &points, gear in control_unit.shift_points[:forward_gears] {
		points.up = shift_point(reader, files, fmt.tprintf("Gear%dUpshift", gear + 2))
		points.down = shift_point(reader, files, fmt.tprintf("Gear%dDownshift", gear + 2))
	}
	control_unit.handbrake_release = def_number(reader, files, "CAR_ROOT", "ControlUnit", "CenterDiffHandbrakeRelease")
	threshold := def_number(reader, files, "CAR_ROOT", "ControlUnit", "LeftFootBrakeThreshold")
	if threshold != 0 do control_unit.left_foot_threshold = threshold
	for &lock, position in control_unit.locks do lock = lock_map(reader, files, DIFFERENTIAL_NAMES[position])
	control_unit.left_foot_centre = lock_map(reader, files, "LFCenter")
	// up_hold, down_hold, clutch_closing: only in the exe
}

@(private = "file")
shift_point :: proc(reader: ^Field_Reader, files: Car_Files, name: string) -> Maybe(f32) {
	if !def_has(files, "CAR_ROOT", "ControlUnit", name) do return nil
	rpm := def_number(reader, files, "CAR_ROOT", "ControlUnit", name)
	if rpm == 0 do return nil
	return rpm * math.PI / 30
}

@(private = "file")
lock_map :: proc(reader: ^Field_Reader, files: Car_Files, differential: string) -> (lock: sim.Lock_Map) {
	group := "VehicleControlUnit"
	for point in 0 ..< sim.PEDAL_POINTS {
		lock.throttle[point] = setup_number(reader, files, group, fmt.tprintf("%sDiffThrottle_%02d", differential, point))
		lock.brake[point] = setup_number(reader, files, group, fmt.tprintf("%sDiffBrake_%02d", differential, point))
		lock.speeds[point] = setup_number(reader, files, group, fmt.tprintf("%sSpeedMapVelocity_%02d", differential, point))
		lock.factors[point] = setup_number(reader, files, group, fmt.tprintf("%sSpeedMapFactor_%02d", differential, point))
	}
	return
}

@(private = "file")
gear_list_name :: proc(reader: ^Field_Reader, files: Car_Files, id_name: string) -> string {
	return fmt.tprintf("GearList%02d", int(setup_number(reader, files, "Drive", id_name)))
}

@(private = "file")
picked_ratio :: proc(reader: ^Field_Reader, files: Car_Files, id_name: string) -> f32 {
	entry := gear_list_name(reader, files, id_name)
	pinion := options_number(reader, files, "DriveOptions", fmt.tprintf("%sPinion", entry))
	if pinion == 0 {
		report(reader, "%s %s has no pinion", id_name, entry)
		return 0
	}
	return options_number(reader, files, "DriveOptions", fmt.tprintf("%sGear", entry)) / pinion
}

// The car's own engine values over the exe's: its volumetric efficiency, turbo or none, rev limit and inertia.
import_engine :: proc(engine: ^sim.Engine, files: Car_Files, reader: ^Field_Reader) {
	engine.inertia = def_number(reader, files, "CAR_ROOT", "Drive", "EngineInertia")
	for &efficiency, point in engine.volumetric_efficiency {
		name := fmt.tprintf("VE%02d", point)
		if def_has(files, "CAR_ROOT", "Engine", name) do efficiency = def_number(reader, files, "CAR_ROOT", "Engine", name)
	}
	if def_has(files, "CAR_ROOT", "Engine", "Turbo") && def_number(reader, files, "CAR_ROOT", "Engine", "Turbo") == 0 do engine.turbo = nil
	if def_has(files, "CAR_ROOT", "ControlUnit", "RPMLimit") {
		engine.rev_limit = def_number(reader, files, "CAR_ROOT", "ControlUnit", "RPMLimit") * math.PI / 30
	}
}
