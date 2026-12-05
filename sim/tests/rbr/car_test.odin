package tests

import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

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

DRAG_AREA :: f32(0.5 * 2.0) // the Xsara: drag coefficient 0.5, front area 2 m2

@(test)
air_drag_grows_with_the_square_of_speed :: proc(test: ^testing.T) {
	state := sim.Body_State{orientation = 1, velocity = {10, -20, 0}}
	slow, _ := sim.air_drag(DRAG_AREA, state)
	state.velocity *= 2
	fast, _ := sim.air_drag(DRAG_AREA, state)
	testing.expect(test, linalg.dot(slow, state.velocity) < 0, "drag does not oppose the motion")
	testing.expect(test, linalg.length(fast - 4 * slow) < 1e-3)
}

@(test)
air_slows_only_a_fast_spin :: proc(test: ^testing.T) {
	state := sim.Body_State{orientation = 1, angular_velocity = {0, 4.9, 0}}
	_, torque := sim.air_drag(DRAG_AREA, state)
	testing.expect_value(test, torque, [3]f32{})
	state.angular_velocity = {0, 0, 7}
	_, torque = sim.air_drag(DRAG_AREA, state)
	testing.expect(test, abs(torque.z + sim.SPIN_DRAG * 4) < 1e-4)
}

ZONE :: sim.Brake_Wall_Contact{normal = {1, 0, 0}, distance = 5, depth = 0.5}
CAR_LOAD :: f32(12000) // N

@(test)
zone_drag_needs_depth_load_and_motion :: proc(test: ^testing.T) {
	moving := sim.Body_State{orientation = 1, velocity = {-10, 0, 0}}
	outside := ZONE
	outside.depth = 0
	force, torque := sim.zone_drag(outside, moving, CAR_LOAD)
	testing.expect_value(test, force, [3]f32{})
	testing.expect_value(test, torque, [3]f32{})
	force, _ = sim.zone_drag(ZONE, moving, -1)
	testing.expect_value(test, force, [3]f32{})
	standing := sim.Body_State{orientation = 1, velocity = {0, 0, -3}}
	force, _ = sim.zone_drag(ZONE, standing, CAR_LOAD)
	testing.expect_value(test, force, [3]f32{})
}

@(test)
zone_drag_is_level_and_against_the_motion :: proc(test: ^testing.T) {
	falling := sim.Body_State{orientation = 1, velocity = {-10, 0, -6}}
	force, _ := sim.zone_drag(ZONE, falling, CAR_LOAD)
	testing.expect_value(test, force.z, 0)
	testing.expect(test, force.x > 0)
	// full drag from a third of the way in: 0.5 * 0.1 + 0.3 of the load at 10 m/s
	testing.expect(test, abs(force.x - 0.35 * CAR_LOAD) < 0.5)
	shallow := ZONE
	shallow.depth = 1.0 / 6
	half, _ := sim.zone_drag(shallow, falling, CAR_LOAD)
	testing.expect(test, abs(half.x - force.x / 2) < 0.5)
}

@(test)
zone_drag_damps_yaw :: proc(test: ^testing.T) {
	turning := sim.Body_State{orientation = 1, velocity = {-10, 0, 0}, angular_velocity = {0, 0, 2}}
	_, torque := sim.zone_drag(ZONE, turning, CAR_LOAD)
	testing.expect(test, abs(torque.z + 0.3 * CAR_LOAD) < 0.5)
}
