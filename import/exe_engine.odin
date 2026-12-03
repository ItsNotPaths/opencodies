package main

import "core:encoding/endian"
import "core:math"
import sim "../sim"

// Our cylinder: the slider crank, gas and burns of sim's engine, fitted locally to the original's work table,
// which the exe builds and no file holds.
FITTED_CYLINDER :: sim.Cylinder_Geometry {
	displacement         = 0.0005,
	rod_ratio            = 0.3,
	compression          = 8.0,
	compression_exponent = 1.336,
	expansion_exponent   = 1.343,
	burns                = {
		.Fast = {heat = 25.3, ignition = -15.3 * math.RAD_PER_DEG, duration = 85 * math.RAD_PER_DEG, shape = 0.24},
		.Slow = {heat = 21.9, ignition = -5.0 * math.RAD_PER_DEG, duration = 81 * math.RAD_PER_DEG, shape = 1.7},
		.Late = {heat = 22.4, ignition = -0.3 * math.RAD_PER_DEG, duration = 120 * math.RAD_PER_DEG, shape = 3.3},
	},
}

// Where each value sits: the constructors by their opening bytes, single constants by the code around them.
ENGINE_DEF_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 83 ec 0c 53 55 56 57 8b f1 68 ??"
ENGINE_DEF_SIZE :: 0x2870
ENGINE_STATE_PATTERN :: "6a ff 68 ?? ?? ?? ?? 64 a1 00 00 00 00 50 64 89 25 00 00 00 00 51 53 55 56 57 8b f1 68 ?? ?? ?? ?? 89 74 24 14 e8 ?? ?? ?? ?? 8d 9e 8c 01 00 00"
ENGINE_STATE_SIZE :: 0x400
CONTROL_UNIT_PATTERN :: "13 e8 7b 7a ff ff f3 0f 10 05 ?? ?? ?? ?? 8b cb f3 0f 11 47 0c e8 ?? ?? ?? ?? f3 0f 10 05 ?? ?? ?? ?? 8b cd f3 0f 11 43 0c e8 ?? ?? ?? ?? f3 0f 10 05 ?? ?? ?? ?? 8d be 7c 01 00 00 8b cf f3 0f 11 45 0c e8 ?? ?? ?? ?? f3 0f 10 05 ?? ?? ?? ?? 8b 4c 24 14 f3 0f 11 47 0c 5f 8b c6"
BLOCK_STRENGTH_PATTERN :: "57 8b 79 48 8b 47 04 85 c0 0f 84 ?? ?? ?? ?? 8b 44 24 08 8b 51 08 0f 57 e4 f3 0f 10 9a 3c 02 00 00 f3 0f 10 15 ?? ?? ??"
BACKWARD_FRICTION_PATTERN :: "58 c2 0f 28 d0 0f 2f 8a 84 01 00 00 76 0a f3 0f 59 3d ?? ?? ?? ?? eb 04 f3 0f 59 f9 8b 51 08 0f 28 c7 f3 0f 58 c2 f3 0f"

// The engine every car shares, as the exe builds it. A car's own file then sets its volumetric efficiency,
// turbo or none, and rev limit; its inertia is the car's drive's.
extract_engine :: proc(run: ^Exe_Run, engine: ^sim.Engine, reader: ^Field_Reader) {
	def := run_found_constructor(run, reader, ENGINE_DEF_PATTERN, ENGINE_DEF_SIZE)
	state := run_found_constructor(run, reader, ENGINE_STATE_PATTERN, ENGINE_STATE_SIZE)
	if def == nil || state == nil do return

	engine.geometry = FITTED_CYLINDER
	for point in 0 ..< 16 {
		engine.speed_axis[point] = block_f32(def, 0x2250 + 0x20 * point)
		engine.volumetric_efficiency[point] = block_f32(def, 0x2260 + 0x20 * point)
	}
	engine.idle_opening = block_f32(def, 0x2708)
	engine.throttle_area = block_f32(def, 0x26d8)
	engine.throttle_flow = block_f32(def, 0x26b8)
	engine.throttle_fill[0] = block_f32(def, 0x2654)
	for point in 1 ..< 17 do engine.throttle_fill[point] = block_f32(def, 0x2658 + 4 * (point - 1))
	engine.rev_limit = found_f32(run, reader, CONTROL_UNIT_PATTERN, 76) * math.PI / 30 // rpm
	engine.backward_friction = found_f32(run, reader, BACKWARD_FRICTION_PATTERN, 18)

	// strength falls from cold to hot between two temperatures: (600 - T) * 0.005, clamped, scales 344420 over 60780
	weak_above := found_f32(run, reader, BLOCK_STRENGTH_PATTERN, 127)
	falloff := found_f32(run, reader, BLOCK_STRENGTH_PATTERN, 135)
	hot := found_f32(run, reader, BLOCK_STRENGTH_PATTERN, 172)
	engine.block = {
		mass              = block_f32(def, 0x271c),
		heat_capacity     = block_f32(def, 0x2720),
		strength          = hot + found_f32(run, reader, BLOCK_STRENGTH_PATTERN, 164),
		hot_strength      = hot,
		strong_below      = weak_above + 1 / falloff,
		weak_above        = weak_above,
		seize_temperature = block_f32(def, 0x286c),
		seize_friction    = block_f32(def, 0x285c),
	}
	scale := block_f32(def, 0x27cc)
	engine.cooling = {
		block_to_coolant   = block_f32(def, 0x2734) * block_f32(def, 0x2744),
		jacket             = block_f32(def, 0x2764),
		radiator           = block_f32(def, 0x279c),
		radiator_start     = block_f32(state, 0x1c),
		radiator_full      = block_f32(def, 0x27bc),
		radiator_dry       = block_f32(def, 0x27ac),
		radiator_standing  = block_f32(def, 0x27dc) * scale,
		radiator_per_speed = block_f32(def, 0x27ec) * scale,
		circulation        = block_f32(def, 0x2784),
		thermostat         = block_f32(def, 0x2774),
	}
	engine.lubrication = {
		pump             = block_f32(def, 0x282c),
		sound_branch     = block_f32(def, 0x118),
		leaking_branch   = block_f32(def, 0x128),
		capacity         = block_f32(def, 0x281c),
		starved_share    = block_f32(def, 0x138),
		starved_friction = block_f32(def, 0x284c),
	}
	turbo := sim.Turbo {
		inertia           = block_f32(def, 0x18),
		friction          = block_f32(def, 0xc8),
		manifold_volume   = block_f32(state, 0x6c),
		blow_off_start    = block_f32(def, 0x48),
		blow_off_full     = block_f32(def, 0x58),
		blow_off_opening  = block_f32(def, 0x68),
		wastegate_opening = block_f32(def, 0x98),
		leak_opening      = block_f32(def, 0x2718),
	}
	for point in 0 ..< 16 {
		turbo.boost_speed_axis[point] = block_f32(def, 0x2450 + 0x20 * point)
		turbo.boost_limit[point] = block_f32(def, 0x2460 + 0x20 * point)
	}
	turbo_lines(run, reader, def, 0x9c, turbo.compressor[:])
	turbo_lines(run, reader, def, 0xa4, turbo.turbine[:])
	engine.turbo = turbo // a car whose file says no turbo drops it
}

// A turbo map as the constructor built it on the heap: a count and a pointer, each line a speed, a point count
// and a pointer to its points (ratio, flow, efficiency).
@(private = "file")
turbo_lines :: proc(run: ^Exe_Run, reader: ^Field_Reader, def: []u8, at: int, lines: []sim.Turbo_Line) {
	if block_u32(def, at) != u32(len(lines)) {
		report(reader, "a turbo map of %d lines, not %d", block_u32(def, at), len(lines))
		return
	}
	table, error := read_memory(run, block_u32(def, at + 4), u32(12 * len(lines)), context.temp_allocator)
	if error != .None {
		report(reader, "the turbo map: %v", error)
		return
	}
	for &line, index in lines {
		line.speed = block_f32(table, 12 * index)
		if block_u32(table, 12 * index + 4) != sim.TURBO_POINTS {
			report(reader, "a turbo line of %d points", block_u32(table, 12 * index + 4))
			return
		}
		points, points_error := read_memory(run, block_u32(table, 12 * index + 8), 12 * sim.TURBO_POINTS, context.temp_allocator)
		if points_error != .None {
			report(reader, "a turbo line: %v", points_error)
			return
		}
		for &point, slot in line.points {
			point = {block_f32(points, 12 * slot), block_f32(points, 12 * slot + 4), block_f32(points, 12 * slot + 8)}
		}
	}
}

// The one place a pattern matches, or a problem.
found_once :: proc(run: ^Exe_Run, reader: ^Field_Reader, pattern: string) -> (u32, bool) {
	found := find_pattern(run, pattern, context.temp_allocator)
	if len(found) != 1 {
		report(reader, "a pattern matches %d times: %.40s", len(found), pattern)
		return 0, false
	}
	return found[0], true
}

// The f32 the code operand at that offset into the matched code points at.
found_f32 :: proc(run: ^Exe_Run, reader: ^Field_Reader, pattern: string, offset: u32) -> f32 {
	address, found := found_once(run, reader, pattern)
	if !found do return 0
	value, error := pool_f32(run, address + offset)
	if error != .None do report(reader, "an operand: %v", error)
	return value
}

run_found_constructor :: proc(run: ^Exe_Run, reader: ^Field_Reader, pattern: string, size: u32) -> []u8 {
	address, found := found_once(run, reader, pattern)
	if !found do return nil
	block, error := run_constructor(run, address, size)
	if error != .None {
		report(reader, "a constructor: %v %s at %x reaching %x", error, run.failed_import, run.stopped_at, run.unreached)
		return nil
	}
	return block
}

block_f32 :: proc(block: []u8, at: int) -> f32 {
	value, _ := endian.get_f32(block[at:], .Little)
	return value
}

block_u32 :: proc(block: []u8, at: int) -> u32 {
	value, _ := endian.get_u32(block[at:], .Little)
	return value
}
