package tests

import "core:testing"
import sim "../sim"

@(test)
tick_keeps_step_time_with_frame_time :: proc(test: ^testing.T) {
	tick: sim.Tick
	steps := 0
	for frame in 1 ..= 600 {
		steps += sim.steps_for_frame(&tick, 1.0 / 60)
		stepped := f64(steps) * sim.STEP_TIME
		testing.expectf(test, abs(stepped - f64(frame) / 60) <= sim.STEP_TIME / 2 + 1e-9, "frame %v: stepped %v", frame, stepped)
	}
}

@(test)
tick_drops_time_past_the_most_steps :: proc(test: ^testing.T) {
	tick: sim.Tick
	testing.expect_value(test, sim.steps_for_frame(&tick, 2), sim.MOST_STEPS)
	testing.expect_value(test, sim.steps_for_frame(&tick, 3 * sim.STEP_TIME), 3)
	testing.expect_value(test, sim.steps_for_frame(&tick, -1), 0)
	testing.expect_value(test, sim.steps_for_frame(&tick, 3 * sim.STEP_TIME), 3)
}

// Uneven frames, as a host's frame rate wanders: the world clock still keeps with the wall clock.
@(test)
step_keeps_world_time_with_uneven_frames :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre = car^, tyre
	world.level = {
		ground       = FLAT_GRAVEL[:],
		ground_grid  = sim.build_ground_grid(FLAT_GRAVEL[:], context.temp_allocator),
		surface_maps = FLAT_SURFACE_MAPS[:],
		materials    = FLAT_MATERIALS[:],
	}
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	frames := [?]f32{0.0083, 0.0121, 0.0094, 0.0140, 0.0072, 0.0105}
	wall: f64
	for index in 0 ..< 600 {
		frame := frames[index % len(frames)]
		sim.step(world, {}, frame)
		wall += f64(frame)
		testing.expectf(test, abs(world.time - wall) <= sim.STEP_TIME, "frame %v: world %v, wall %v", index, world.time, wall)
		if abs(world.time - wall) > sim.STEP_TIME do return
	}
}

// A shift pressed in a frame of several steps shifts once; one pressed in a frame too short for a step waits for the
// next step.
@(test)
shift_press_shifts_once :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre = car^, tyre
	world.level = {
		ground       = FLAT_GRAVEL[:],
		ground_grid  = sim.build_ground_grid(FLAT_GRAVEL[:], context.temp_allocator),
		surface_maps = FLAT_SURFACE_MAPS[:],
		materials    = FLAT_MATERIALS[:],
	}
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	sim.step(world, {gear = sim.Shift_Up{}}, 4 * sim.STEP_TIME)
	testing.expect_value(test, world.car_state.control.wanted, sim.Gear(sim.Forward_Gear{0}))
	sim.step(world, {gear = sim.Shift_Up{}}, 0.1 * sim.STEP_TIME)
	testing.expect_value(test, world.car_state.control.wanted, sim.Gear(sim.Forward_Gear{0}))
	sim.step(world, {}, 2 * sim.STEP_TIME)
	testing.expect_value(test, world.car_state.control.wanted, sim.Gear(sim.Forward_Gear{1}))
}
