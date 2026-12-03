package tests

import "core:testing"
import sim "../sim"

STEERING :: sim.Steering{lock = 2.35, rack_ratio = 0.04}
STEERING_STEP :: f32(1.0 / 256)

@(test)
steering_follows_at_a_limited_rate :: proc(test: ^testing.T) {
	state := sim.Steering_State{turn = -1, rack = -2.35 * 0.04}
	steps := 0
	for state.turn < 1 && steps < 1000 {
		before := state.rack
		sim.update_steering(STEERING, &state, 1, STEERING_STEP)
		testing.expect(test, abs(state.rack_rate - (state.rack - before) / STEERING_STEP) < 1e-3)
		steps += 1
	}
	testing.expect_value(test, steps, 26) // lock to lock in 0.1 s: 2 / (20 * STEERING_STEP), rounded up
	testing.expect_value(test, state.turn, 1)
	testing.expect(test, abs(state.rack - 2.35 * 0.04) < 1e-6)

	sim.update_steering(STEERING, &state, 1, STEERING_STEP)
	testing.expect_value(test, state.rack_rate, 0)

	// a small correction lands at once, not at the full rate
	sim.update_steering(STEERING, &state, 0.99, STEERING_STEP)
	testing.expect_value(test, state.turn, 0.99)
	sim.update_steering(STEERING, &state, -1, STEERING_STEP)
	testing.expect(test, abs(state.turn - (0.99 - 20 * STEERING_STEP)) < 1e-6)
}
