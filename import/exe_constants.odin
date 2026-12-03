package main

import sim "../sim"

SPRING_DEF_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 51 56 57 8b f1 68 ?? ?? ?? ?? 89 74 24 0c e8 ?? ?? ?? ?? 8d 4e 0c c7 44 24 14 00 00 00 00 c7 06 ?? ?? ?? ?? e8 ?? ?? ?? ?? 8d 4e 1c c6 44 24 14 01 e8 ??"
HINGE_DEF_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 51 8b 44 24 14 53 55 56 57 8b f1 50 89 74 24 14 e8 ?? ?? ?? ?? 68 ?? ?? ?? ?? 68"
TYRE_DEF_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 51 53 55 56 57 8b f1 68 ?? ?? ?? ?? 89 74 24 14 e8 ?? ?? ?? ?? 8d 4e 10 c7 44 24 1c 00 00 00 00 c7 06 ?? ?? ?? ?? e8 ?? ?? ?? ?? 8d 7e 20 8b cf c6 44 24 1c 01 e8 ?? ?? ?? ?? 8d 4e 30 c6 44 24 1c 02 e8"
ROLLING_RADIUS_PATTERN :: "c0 4c 8b 40 0c 89 46 4c 8b 47 2c 8b 50 60 f3 0f 10 05 ?? ?? ?? ?? 89 56 54 8b 50 64 83 c0 5c 89 56 58 8b 40 0c 89 46 5c"
DRIVE_STATE_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 83 ec 08 53 55 56 57 8b f1 68 ?? ?? ?? ?? 89 74 24 18 e8 ?? ?? ?? ?? 68 ?? ?? ?? ?? 68 ?? ?? ?? ?? 6a 04"
DRIVE_DEF_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 83 ec 08 53 55 56 57 8b f1 68 ?? ?? ?? ?? 89 74 24 18 e8 ?? ?? ?? ?? 68 ?? ?? ?? ?? 68 ?? ?? ?? ?? 6a 03"
CLUTCH_PATTERN :: "46 60 f3 0f 59 80 84 00 00 00 d9 5c 24 28 8b 54 24 28 f3 0f 59 05 ?? ?? ?? ?? 52 8b 54 24 1c 51 f3 0f 11 04 24 8d 4c 24"
STARTER_PATTERN :: "8c 00 00 00 f3 0f 59 c8 f3 0f 59 4c 24 04 f3 0f 59 05 ?? ?? ?? ?? f3 0f 5c d1 f3 0f 11 44 24 04 d9 44 24 04 f3 0f 11 90"
DISC_RESET_PATTERN :: "02 00 8b ce 89 5f 0c e8 ?? ?? ?? ?? bb 00 65 cd 1d 8b cf 89 5e 0c e8 ?? ?? ?? ?? d9 44 24 20 89 5f 0c"

// The car's values that are the same for every car and live only in the exe.
extract_car_constants :: proc(run: ^Exe_Run, car: ^sim.Car, reader: ^Field_Reader) {
	if spring := run_found_constructor(run, reader, SPRING_DEF_PATTERN, 0x100); spring != nil {
		for &wheel in car.wheels do wheel.spring_damper.droop_stiffness = block_f32(spring, 0xa8)
	}
	// no constructor stores the bend's camber; the original read the def as allocated, taken here as none
	for &wheel in car.wheels do wheel.suspension.bent_camber = 0
	if hinge := run_found_constructor(run, reader, HINGE_DEF_PATTERN, 0x500); hinge != nil {
		for &part in car.hinges do part.restitution = block_f32(hinge, 0x4ac)
	}
	if state := run_found_constructor(run, reader, DRIVE_STATE_PATTERN, 0x400); state != nil {
		car.drivetrain.wheel_inertia = block_f32(state, 0x84)
	}
	car.drivetrain.clutch = found_f32(run, reader, CLUTCH_PATTERN, 22)
	car.drivetrain.starter = found_f32(run, reader, STARTER_PATTERN, 18)
	if drive := run_found_constructor(run, reader, DRIVE_DEF_PATTERN, 0xc00); drive != nil {
		car.drivetrain.shift_out = block_f32(drive, 0xa74)
		car.drivetrain.shift_in = block_f32(drive, 0xa74) + block_f32(drive, 0xa84) // the new gear arrives after both
		friction := brake_friction(run, reader, drive)
		for &brake, corner in car.drivetrain.brakes {
			// the setup menu's 0.18 never reached a brake; the constructor's radius did
			brake.radius = block_f32(drive, 0x198 + 0xf0 * int(corner))
			brake.friction = friction
		}
	}
	car.control_unit.up_hold = found_f32(run, reader, CONTROL_UNIT_PATTERN, 10)
	car.control_unit.down_hold = found_f32(run, reader, CONTROL_UNIT_PATTERN, 30)
	car.control_unit.clutch_closing = found_f32(run, reader, CONTROL_UNIT_PATTERN, 50)
}

// The pad's grip rose over the disc's temperature on a ten point table between two knees; the original reset the
// disc to one temperature every step, so one grip is all it ever used.
@(private = "file")
brake_friction :: proc(run: ^Exe_Run, reader: ^Field_Reader, drive: []u8) -> f32 {
	address, found := found_once(run, reader, DISC_RESET_PATTERN)
	if !found do return 0
	disc, error := code_u32(run, address + 13) // micro kelvin
	if error != .None {
		report(reader, "the disc temperature: %v", error)
		return 0
	}
	low, high := f32(block_u32(drive, 0x4f8)), f32(block_u32(drive, 0x518))
	least, most := block_f32(drive, 0x558), block_f32(drive, 0x568)
	along := clamp((f32(disc) - low) / (high - low), 0, 1) * 9
	index := min(int(along), 8)
	share := block_f32(drive, 0x59c + 4 * index)
	share += (block_f32(drive, 0x59c + 4 * (index + 1)) - share) * (along - f32(index))
	return least + (most - least) * share
}

// The tyres' values that no tyre file gives.
extract_tyre_constants :: proc(run: ^Exe_Run, tyres: ^sim.Tyre_Set, reader: ^Field_Reader) {
	radius := found_f32(run, reader, ROLLING_RADIUS_PATTERN, 18)
	tyre_def := run_found_constructor(run, reader, TYRE_DEF_PATTERN, 0x400)
	for &tyre in tyres {
		tyre.rolling_radius = radius
		if tyre_def == nil do continue
		tyre.tread_rubber = thermal_mass(tyre_def, 0x110)
		tyre.carcass = thermal_mass(tyre_def, 0x11c)
		tyre.rim = thermal_mass(tyre_def, 0x128)
	}
}

@(private = "file")
thermal_mass :: proc(def: []u8, at: int) -> sim.Thermal_Mass {
	return {block_f32(def, at), block_f32(def, at + 4), block_f32(def, at + 8)}
}
