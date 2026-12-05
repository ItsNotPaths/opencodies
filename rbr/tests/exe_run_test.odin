package tests

import "core:encoding/endian"
import "core:math"
import "core:os"
import "core:testing"
import importer "../import"
import sim "../sim"

game_exe :: proc() -> ^importer.Exe_Run {
	data, error := os.read_entire_file_from_path("game/RichardBurnsRally_SSE.exe", context.temp_allocator)
	if error != nil do return nil
	run, load_error := importer.load_exe(data, context.temp_allocator)
	if load_error != .None do return nil
	return run
}

f32_at :: proc(block: []u8, at: int) -> f32 {
	value, _ := endian.get_f32(block[at:], .Little)
	return value
}

@(test)
exe_runs_the_engine_constructor :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	found := importer.find_pattern(run, "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 83 ec 0c 53 55 56 57 8b f1 68 ??", context.temp_allocator)
	testing.expect_value(test, len(found), 1)
	if len(found) != 1 do return
	def, error := importer.run_constructor(run, found[0], 0x2870)
	testing.expectf(test, error == .None, "%v %s at %x reaching %x", error, run.failed_import, run.stopped_at, run.unreached)
	if error != .None do return
	testing.expect_value(test, f32_at(def, 0x2708), 0.19)
	testing.expect_value(test, f32_at(def, 0x2650), 0.0005)
}

@(test)
exe_load_refuses_broken_headers :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	original, error := os.read_entire_file_from_path("game/RichardBurnsRally_SSE.exe", context.temp_allocator)
	if error != nil do return
	header := int(endian.get_u32(original[0x3c:], .Little) or_else 0)
	optional := header + 24
	first_section := optional + int(endian.get_u16(original[header + 20:], .Little) or_else 0)
	Change :: struct {
		at:       int,
		value:    u32,
		expected: importer.Exe_Error,
	}
	changes := []Change {
		{0x3c, 0x7fff_fff0, .Bad_Layout}, // the PE header past the end
		{header + 4, 0x8664, .Not_Exe}, // not i386
		{header + 6, 1000, .Too_Large}, // sections
		{optional + 28, 0x6000_0000, .Bad_Layout}, // the image over the run's heap
		{optional + 56, 0x7fff_0000, .Bad_Layout}, // the image size
		{first_section + 20, 0x7fff_0000, .Bad_Layout}, // a section's bytes past the end
	}
	for change, index in changes {
		data := make([]u8, len(original), context.temp_allocator)
		copy(data, original)
		if change.at == header + 4 || change.at == header + 6 {
			endian.put_u16(data[change.at:], .Little, u16(change.value))
		} else {
			endian.put_u32(data[change.at:], .Little, change.value)
		}
		run, load_error := importer.load_exe(data, context.temp_allocator)
		if run != nil do importer.close_exe(run)
		testing.expectf(test, load_error == change.expected, "case %d: %v", index, load_error)
	}
	for size in ([]int{0, 2, 0x40, header + 8}) {
		run, load_error := importer.load_exe(original[:size], context.temp_allocator)
		if run != nil do importer.close_exe(run)
		testing.expectf(test, load_error != .None, "a %d byte file loaded", size)
	}
}

@(test)
exe_engine_is_the_shipped_engine :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	reader := importer.Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	engine: sim.Engine
	importer.extract_engine(run, &engine, &reader)
	for problem in reader.problems do testing.expectf(test, false, "%s", problem)

	expected := test_engine()
	close :: proc(value, wanted: f32) -> bool {return abs(value - wanted) <= 1e-4 * max(1, abs(wanted))}
	testing.expectf(test, close(engine.block.strength, expected.block.strength), "strength %v", engine.block.strength)
	testing.expectf(test, close(engine.block.hot_strength, expected.block.hot_strength), "hot %v", engine.block.hot_strength)
	testing.expectf(test, close(engine.block.strong_below, expected.block.strong_below), "strong below %v", engine.block.strong_below)
	cooling := engine.cooling
	testing.expectf(test, close(cooling.block_to_coolant, expected.cooling.block_to_coolant), "coolant %v", cooling.block_to_coolant)
	cooling.block_to_coolant = expected.cooling.block_to_coolant // 400 times the f32 0.3, as the original took it
	testing.expect_value(test, cooling, expected.cooling)
	testing.expect_value(test, engine.lubrication, expected.lubrication)
	testing.expect_value(test, engine.volumetric_efficiency, expected.volumetric_efficiency)
	testing.expect_value(test, engine.throttle_fill, expected.throttle_fill)
	testing.expect_value(test, engine.idle_opening, expected.idle_opening)
	testing.expect_value(test, engine.backward_friction, expected.backward_friction)
	for speed, point in engine.speed_axis do testing.expectf(test, close(speed, expected.speed_axis[point]), "speed %d %v", point, speed)
	testing.expectf(test, close(engine.rev_limit, 7800 * math.PI / 30), "rev limit %v", engine.rev_limit)

	turbo, has_turbo := engine.turbo.?
	testing.expect(test, has_turbo)
	testing.expectf(test, close(turbo.compressor[1].speed, 2617.9939), "compressor %v", turbo.compressor[1].speed)
	testing.expectf(test, close(turbo.turbine[2].speed, 15707.9639), "turbine %v", turbo.turbine[2].speed)
	testing.expect_value(test, turbo.manifold_volume, 0.03)
	testing.expect_value(test, turbo.boost_limit[0], 285000)
}

@(test)
exe_car_and_tyre_constants :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	reader := importer.Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	car: sim.Car
	tyres: sim.Tyre_Set
	importer.extract_car_constants(run, &car, &reader)
	importer.extract_tyre_constants(run, &tyres, &reader)
	for problem in reader.problems do testing.expectf(test, false, "%s", problem)

	testing.expect_value(test, car.wheels[.Rear_Right].spring_damper.droop_stiffness, 600000)
	testing.expect_value(test, car.hinges[.Bonnet].restitution, 0.05)
	testing.expect_value(test, car.drivetrain.wheel_inertia, 1)
	testing.expect_value(test, car.drivetrain.clutch, 900)
	testing.expect_value(test, car.drivetrain.starter, 80)
	testing.expect_value(test, car.drivetrain.shift_out, 0.01)
	testing.expectf(test, abs(car.drivetrain.shift_in - 0.03) < 1e-6, "shift in %v", car.drivetrain.shift_in)
	testing.expect_value(test, car.drivetrain.brakes[.Rear_Left].radius, 0.25)
	testing.expectf(test, abs(car.drivetrain.brakes[.Front_Left].friction - 0.398) < 1e-3, "friction %v", car.drivetrain.brakes[.Front_Left].friction)
	testing.expect_value(test, car.control_unit.up_hold, 0.7)
	testing.expect_value(test, car.control_unit.down_hold, 0.2)
	testing.expect_value(test, car.control_unit.clutch_closing, 4)
	testing.expect_value(test, tyres[.Snow].rolling_radius, 0.315)
	testing.expect_value(test, tyres[.Gravel_Wet].tread_rubber, sim.Thermal_Mass{0.02, 2000, 1})
	testing.expect_value(test, tyres[.Gravel_Wet].rim, sim.Thermal_Mass{9, 2000, 2})
}

@(test)
exe_damage_table :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	run := game_exe()
	if run == nil do return
	defer importer.close_exe(run)
	reader := importer.Field_Reader{"exe", make([dynamic]string, context.temp_allocator)}
	table := new(sim.Damage_Table, context.temp_allocator)
	importer.extract_damage(run, table, &reader)
	for problem in reader.problems do testing.expectf(test, false, "%s", problem)

	total := 0
	for zone in table do total += zone.entry_count
	testing.expect_value(test, total, 57) // 69 in the original, less the gearbox, wheel drive, unused lamp set and flags

	eight := table[8]
	testing.expect_value(test, eight.entry_count, 3)
	testing.expect_value(test, eight.entries[0], sim.Damage_Entry{effect = .Radiator_Hole, threshold = 1500, gain = 0.0002})
	testing.expect_value(test, eight.entries[1], sim.Damage_Entry{effect = .Gears, threshold = 2000, gain = 0.0001})
	testing.expect_value(test, eight.entries[2].effect, sim.Damage_Effect.Starter)
	testing.expect_value(test, table[5].entry_count, 2)
	testing.expect_value(test, table[5].entries[0], sim.Damage_Entry{effect = .Lamp_Break, threshold = 50, gain = 1, target = sim.Lamp.Light_Right_Front})
	testing.expect_value(test, table[5].entries[1], sim.Damage_Entry{effect = .Mount, threshold = 2500, gain = 1, target = sim.Mounted_Part.Front_Bumper})
	testing.expect_value(test, table[13].entries[2], sim.Damage_Entry{effect = .Lamp_Break, threshold = 50, gain = 1, target = sim.Lamp.Brake_Right_Back})
	testing.expect_value(test, table[37].entries[0], sim.Damage_Entry{effect = .Hard_Crack, threshold = 100, gain = 1, target = sim.Window_Crack{.Windscreen, {.Left = false, .Right = true}}})
	testing.expect_value(test, table[46].entries[0], sim.Damage_Entry{effect = .Crack, threshold = 10, gain = 1, target = sim.Window_Crack{.Left_Front, {.Left = true, .Right = false}}})
	testing.expect_value(test, table[48].entries[0].target, sim.Damage_Target(sim.Window_Crack{.Rear, {.Left = true, .Right = true}}))
	testing.expect_value(test, table[42].entries[0], sim.Damage_Entry{effect = .Hard_Latch, threshold = 10000, gain = 1, target = sim.Hinged_Part.Bonnet})
	testing.expect_value(test, table[17].entries[0], sim.Damage_Entry{effect = .Hinge, threshold = 8000, gain = 1, target = sim.Hinged_Part.Door_Right})
	testing.expect_value(test, table[16].entries[0].target, sim.Damage_Target(sim.Corner.Front_Right))

	one := table[1]
	testing.expect_value(test, one.fire_share, 1)
	testing.expect_value(test, one.spread_count, 4)
	testing.expect_value(test, one.spreads[0], sim.Damage_Link{13, 0.7})
	testing.expect_value(test, one.spreads[3], sim.Damage_Link{10, 0.5})
	testing.expect_value(test, one.reach_count, 3)
	testing.expect_value(test, one.reaches[2], sim.Damage_Link{54, 0.3})
	testing.expect_value(test, table[24].fire_share, 0.5)
	testing.expect_value(test, table[24].dent_scale, 0.0005)
	testing.expect_value(test, table[24].reaches[2], sim.Damage_Link{19, 0.4})
	// zone 0, the unpainted cells: no dent and no group of its own, but its fire check
	testing.expect_value(test, table[0].entry_count, 0)
	testing.expect_value(test, table[0].dent_scale, 0)
	testing.expect_value(test, table[0].fire_share, 0.5)
}
