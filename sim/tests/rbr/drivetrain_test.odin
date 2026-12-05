package tests

import "core:testing"
import sim "../../rbr"

// the Xsara on gravel
xsara_drivetrain :: proc() -> sim.Drivetrain {
	front := sim.Brake {
		foot_pressure = 6.5e6,
		piston_area   = 0.0023,
		radius        = 0.18,
		friction      = 0.398,
	}
	rear := front
	rear.foot_pressure = 5.4e6
	rear.handbrake_pressure = 15e6
	return {
		reverse = -2.286,
		forward = {2.923, 2.125, 1.667, 1.333, 1.087, 0.893},
		forward_gears = 6,
		final_ratio = (35.0 / 9) / (22.0 / 28),
		input_inertia = 0.1,
		output_inertia = 0.01,
		wheel_inertia = 1,
		clutch = 900,
		gear_torque_least = -8000,
		gear_torque_most = 10000,
		shift_out = 0.01,
		shift_in = 0.03,
		differentials = {
			.Centre = sim.Plate_Differential{700},
			.Front = sim.Plate_Differential{320},
			.Rear = sim.Plate_Differential{600},
		},
		brakes = {.Front_Left = front, .Front_Right = front, .Rear_Left = rear, .Rear_Right = rear},
		starter = 80,
	}
}

SOUND_DRIVETRAIN :: sim.Drivetrain_Health {
	clutch  = 1,
	brakes  = true,
	starter = true,
	battery = 1,
	gears   = 1,
}
ENGINE_INERTIA :: 0.1
FIRST :: sim.Forward_Gear{0}

rolling_drivetrain :: proc(spin: f32, gear: sim.Gear) -> sim.Drivetrain_State {
	return {spins = {.Front_Left = spin, .Front_Right = spin, .Rear_Left = spin, .Rear_Right = spin}, gear = gear}
}

@(test)
locked_drivetrain_turns_as_one :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	for &differential in drivetrain.differentials do differential = sim.Locked_Differential{}
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	state := rolling_drivetrain(10, FIRST)
	state.engine_speed = gearing * 10
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 300
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = -100
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, wheels, 300, STEP)

	for spin in state.spins do testing.expectf(test, abs(spin - state.spins[.Rear_Right]) < 1e-3, "wheels apart: %v", state.spins)
	testing.expectf(test, abs(state.engine_speed - gearing * state.spins[.Rear_Right]) < 1e-2, "engine %v against %v", state.engine_speed, gearing * state.spins[.Rear_Right])
	carried := 4 * drivetrain.wheel_inertia + sim.square(drivetrain.final_ratio) * drivetrain.output_inertia + sim.square(gearing) * (drivetrain.input_inertia + ENGINE_INERTIA)
	expected := 10 + (gearing * sim.ENGINE_TORQUE_GAIN * 300 - 100) / carried * STEP
	testing.expectf(test, abs(state.spins[.Rear_Right] - expected) < 1e-3, "spin %v against %v", state.spins[.Rear_Right], expected)
}

@(test)
plate_slips_at_its_torque :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(10, sim.Neutral{})
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = 1000
	wheels[.Front_Right].spin_torque = -1000
	controls := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		locks = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, controls, SOUND_DRIVETRAIN, wheels, 0, STEP)
	// the axle's slip feels the tyres' 2000 N m less the plates' 320 on each side, over half a wheel each
	slip := state.spins[.Front_Left] - state.spins[.Front_Right]
	expected := (1000 - 320) / (drivetrain.wheel_inertia / 2) * STEP
	testing.expectf(test, abs(slip - expected) < 1e-3, "slip %v against %v", slip, expected)

	held := rolling_drivetrain(10, sim.Neutral{})
	wheels[.Front_Left].spin_torque = 100
	wheels[.Front_Right].spin_torque = -100
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &held, controls, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expectf(test, abs(held.spins[.Front_Left] - held.spins[.Front_Right]) < 1e-4, "plates under their torque hold: %v", held.spins)
}

@(test)
plates_open_at_a_standstill_and_without_lock :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = 100
	unlocked := rolling_drivetrain(10, sim.Neutral{})
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &unlocked, {gear = sim.Neutral{}}, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expect(test, unlocked.spins[.Front_Left] - unlocked.spins[.Front_Right] > 0.1, "no lock, no hold")

	standing := rolling_drivetrain(0, sim.Neutral{})
	locked := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		locks = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &standing, locked, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expect(test, standing.spins[.Front_Left] - standing.spins[.Front_Right] > 0.1, "a standing plate is open")
}

@(test)
brakes_hold_and_stop_without_reversing :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	braking := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		brake = 1,
	}
	pushed: [sim.Corner]sim.Wheel_Drag
	for &wheel in pushed do wheel.spin_torque = 500
	standing := rolling_drivetrain(0, sim.Neutral{})
	for _ in 0 ..< 100 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &standing, braking, SOUND_DRIVETRAIN, pushed, 0, STEP)
	for spin in standing.spins do testing.expectf(test, abs(spin) < 1e-4, "a braked wheel crept: %v", standing.spins)

	rolling := rolling_drivetrain(20, sim.Neutral{})
	free: [sim.Corner]sim.Wheel_Drag
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &rolling, braking, SOUND_DRIVETRAIN, free, 0, STEP)
	testing.expect(test, rolling.spins[.Front_Left] < 20 && rolling.spins[.Front_Left] > 0, "a rolling wheel slows")
	for _ in 0 ..< 400 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &rolling, braking, SOUND_DRIVETRAIN, free, 0, STEP)
	for spin in rolling.spins do testing.expectf(test, abs(spin) < 1e-4, "a stopped wheel turned back: %v", rolling.spins)
}

@(test)
handbrake_holds_only_the_rear :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(20, sim.Neutral{})
	wheels: [sim.Corner]sim.Wheel_Drag
	for _ in 0 ..< 400 {
		sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = sim.Neutral{}, handbrake = 1}, SOUND_DRIVETRAIN, wheels, 0, STEP)
	}
	testing.expectf(test, abs(state.spins[.Rear_Left]) < 1e-4 && abs(state.spins[.Rear_Right]) < 1e-4, "rears turning: %v", state.spins)
	testing.expectf(test, state.spins[.Front_Left] > 10 && state.spins[.Front_Right] > 10, "fronts braked: %v", state.spins)
}

@(test)
clutch_slips_at_its_torque :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	state := rolling_drivetrain(10, FIRST)
	state.engine_speed = gearing * 10 + 100
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 600
	controls := sim.Drivetrain_Controls {
		gear   = FIRST,
		clutch = 0.5,
		locks  = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	wheels: [sim.Corner]sim.Wheel_Drag
	before := state.engine_speed
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, controls, SOUND_DRIVETRAIN, wheels, 600, STEP)
	held := f32(450)
	engine_expected := before + (sim.ENGINE_TORQUE_GAIN * 600 - held) / ENGINE_INERTIA * STEP
	testing.expectf(test, abs(state.engine_speed - engine_expected) < 1e-2, "engine %v against %v", state.engine_speed, engine_expected)
	carried := 4 * drivetrain.wheel_inertia + sim.square(drivetrain.final_ratio) * drivetrain.output_inertia + sim.square(gearing) * drivetrain.input_inertia
	wheels_expected := 10 + gearing * held / carried * STEP
	testing.expectf(test, abs(state.spins[.Rear_Left] - wheels_expected) < 1e-3, "wheels %v against %v", state.spins[.Rear_Left], wheels_expected)
}

@(test)
shift_cuts_drive_then_engages :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(10, FIRST)
	second := sim.Forward_Gear{1}
	run :: proc(drivetrain: sim.Drivetrain, state: ^sim.Drivetrain_State, wanted: sim.Gear, steps: int) {
		for _ in 0 ..< steps do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, state, {gear = wanted}, SOUND_DRIVETRAIN, {}, 0, STEP)
	}
	run(drivetrain, &state, second, 2)
	testing.expect(test, state.gear == FIRST, "still in first at 5 ms")
	run(drivetrain, &state, second, 4)
	testing.expect(test, state.gear == sim.Gear(sim.Neutral{}), "out of gear at 15 ms")
	run(drivetrain, &state, second, 7)
	testing.expect(test, state.gear == sim.Gear(second), "in second by 32.5 ms")
	_, shifting := state.shift.?
	testing.expect(test, !shifting)

	_, beyond := sim.gear_ratio(drivetrain, sim.Forward_Gear{6})
	testing.expect(test, !beyond, "a gear the box does not have is no gear")
}

// one step in first at a held engine torque, wheels free; the clutch passes about 0.55 of it to the gearbox
gear_after_a_step :: proc(health: sim.Drivetrain_Health, engine_torque: f32) -> sim.Gear {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(10, FIRST)
	state.engine_speed = drivetrain.forward[0] * drivetrain.final_ratio * 10
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * engine_torque
	wheels: [sim.Corner]sim.Wheel_Drag
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, health, wheels, engine_torque, STEP)
	return state.gear
}

@(test)
damaged_gears_jump_out_under_load :: proc(test: ^testing.T) {
	testing.expect_value(test, gear_after_a_step(SOUND_DRIVETRAIN, 500), sim.Gear(FIRST))
	worn := SOUND_DRIVETRAIN
	worn.gears = 0.02 // holds -160 to 200 N m
	testing.expect_value(test, gear_after_a_step(worn, 310), sim.Gear(FIRST))
	testing.expect_value(test, gear_after_a_step(worn, 500), sim.Gear(sim.Neutral{}))
}
