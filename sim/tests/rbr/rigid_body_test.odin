package tests

import "core:math"
import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

BOX :: sim.Body{inverse_mass = 1.0 / 1200, inverse_inertia = matrix[3, 3]f32{1.0 / 400, 0, 0, 0, 1.0 / 1600, 0, 0, 0, 1.0 / 1500}}
STEP :: f32(1.0 / 400)

near :: proc(value, wanted: [3]f32, tolerance: f32) -> bool {
	return linalg.length(value - wanted) <= tolerance
}

at_rest :: proc() -> sim.Body_State {
	return {orientation = 1}
}

step_body :: proc(state: ^sim.Body_State, linear, angular: [3]f32) {
	sim.accelerate(state, linear, angular, STEP)
	sim.move(state, STEP)
	sim.measure_accelerations(state, STEP)
}

// with no force a body keeps its velocity and moves along it
@(test)
coasting_body_keeps_velocity :: proc(test: ^testing.T) {
	state := at_rest()
	state.velocity = {3, 0, -4}
	for _ in 0 ..< 400 do step_body(&state, 0, 0)
	testing.expect(test, near(state.velocity, {3, 0, -4}, 1e-6))
	testing.expect(test, near(state.position, {3, 0, -4}, 1e-3))
}

// a spinning body turns at its spin rate and its orientation stays a unit quaternion
@(test)
spinning_body_turns_at_its_rate :: proc(test: ^testing.T) {
	state := at_rest()
	state.angular_velocity = {0, math.PI / 2, 0}
	for _ in 0 ..< 400 do step_body(&state, 0, 0)
	testing.expect(test, abs(linalg.length(state.orientation) - 1) < 1e-5)
	forward := linalg.quaternion_mul_vector3(state.orientation, [3]f32{0, 0, 1})
	testing.expect(test, near(forward, {1, 0, 0}, 1e-2), "a quarter turn about up did not land forward on right")
}

// force over mass, and torque through the world frame inertia of a turned body
@(test)
force_and_torque_to_accelerations :: proc(test: ^testing.T) {
	state := at_rest()
	state.orientation = linalg.quaternion_angle_axis_f32(math.PI / 2, {0, 1, 0})
	linear, angular := sim.accelerations(BOX, state, {1200, 0, 0}, {400, 0, 0})
	testing.expect(test, near(linear, {1, 0, 0}, 1e-6))
	// world x is the body's z axis after the quarter turn: 400 / 1500
	testing.expect(test, near(angular, {400.0 / 1500, 0, 0}, 1e-5))
}

// the rest rule stops a crawling car; spin only stops once the car has stopped moving too
@(test)
hold_still_is_nested :: proc(test: ^testing.T) {
	state := at_rest()
	state.velocity = {0.001, 0, 0}
	state.angular_velocity = {0, 0.001, 0}
	sim.hold_still(&state)
	testing.expect_value(test, state.velocity, [3]f32{})
	testing.expect_value(test, state.angular_velocity, [3]f32{})

	state.velocity = {0.001, 0, 0}
	state.angular_velocity = {0, 1, 0}
	sim.hold_still(&state)
	testing.expect_value(test, state.velocity, [3]f32{})
	testing.expect_value(test, state.angular_velocity, [3]f32{0, 1, 0})

	state.velocity = {1, 0, 0}
	state.angular_velocity = {0, 0.001, 0}
	sim.hold_still(&state)
	testing.expect_value(test, state.velocity, [3]f32{1, 0, 0})
	testing.expect_value(test, state.angular_velocity, [3]f32{0, 0.001, 0})
}

// a point on a body at steady spin is pulled toward the axis by w^2 r: the original lost this term
@(test)
point_on_spinning_body_feels_centripetal :: proc(test: ^testing.T) {
	state := at_rest()
	state.angular_velocity = {0, 2, 0}
	for _ in 0 ..< 10 do step_body(&state, 0, 0)
	acceleration := sim.point_acceleration(state, state.position + {1.5, 0, 0})
	testing.expect(test, near(acceleration, {-6, 0, 0}, 1e-3))
	testing.expect(test, near(sim.point_velocity(state, state.position + {1.5, 0, 0}), {0, 0, -3}, 1e-5))
}

// steady acceleration is felt in full once the smoothing settles
@(test)
smoothed_acceleration_settles :: proc(test: ^testing.T) {
	state := at_rest()
	for _ in 0 ..< 20 do step_body(&state, {0, 0, 9.81}, 0)
	testing.expect(test, near(state.smoothed_acceleration, {0, 0, 9.81}, 1e-3))
}

// an impulse moves the body in full but turns it by only the impulse share; the effective inverse mass agrees
@(test)
impulse_turns_by_its_share :: proc(test: ^testing.T) {
	state := at_rest()
	point := [3]f32{0, 0, 2}
	sim.apply_impulse(BOX, &state, {600, 0, 0}, point)
	testing.expect(test, near(state.velocity, {0.5, 0, 0}, 1e-6))
	// r x J = (0, 1200, 0), rigid response 1200 / 1600 about y
	testing.expect(test, near(state.angular_velocity, {0, sim.IMPULSE_TURN_SHARE * 0.75, 0}, 1e-6))

	normal := [3]f32{1, 0, 0}
	before := at_rest()
	gained := linalg.dot(sim.point_velocity(state, point) - sim.point_velocity(before, point), normal)
	testing.expect(test, abs(gained - 600 * sim.inverse_mass_at(BOX, before, point, normal)) < 1e-5)
}

world_momentum :: proc(body: sim.Body, state: sim.Body_State) -> [3]f32 {
	local := linalg.quaternion_mul_vector3(conj(state.orientation), state.angular_velocity)
	return linalg.quaternion_mul_vector3(state.orientation, linalg.inverse(body.inverse_inertia) * local)
}

// a free body tumbling off its axes keeps its angular momentum and its spin energy
@(test)
tumbling_body_keeps_angular_momentum :: proc(test: ^testing.T) {
	tumble :: proc(gyroscopic: bool) -> f32 {
		state := at_rest()
		state.angular_velocity = {2, 1, 0.5}
		start := world_momentum(BOX, state)
		for _ in 0 ..< 400 {
			torque := sim.gyroscopic_torque(BOX, state) if gyroscopic else 0
			_, angular := sim.accelerations(BOX, state, 0, torque)
			step_body(&state, 0, angular)
		}
		return linalg.length(world_momentum(BOX, state) - start) / linalg.length(start)
	}
	drift := tumble(true)
	testing.expectf(test, drift < 0.01, "momentum drifted by %v", drift)
	testing.expect(test, tumble(false) > 10 * drift, "the torque made no difference")

	state := at_rest()
	state.angular_velocity = {2, 1, 0.5}
	testing.expect(test, abs(linalg.dot(sim.gyroscopic_torque(BOX, state), state.angular_velocity)) < 1e-3)
}
