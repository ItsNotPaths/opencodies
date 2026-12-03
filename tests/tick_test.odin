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
