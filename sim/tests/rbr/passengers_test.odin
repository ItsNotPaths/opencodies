package tests

import "core:math"
import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

PASSENGER_STEP :: f32(1.0 / 256)

settle_passenger :: proc(state: sim.Body_State, acceleration: [3]f32) -> sim.Passenger {
	passenger: sim.Passenger
	for _ in 0 ..< 2000 {
		sim.step_passenger(&passenger, state, acceleration, PASSENGER_STEP)
	}
	return passenger
}

@(test)
passenger_sags_at_rest :: proc(test: ^testing.T) {
	passenger := settle_passenger(sim.Body_State{orientation = 1}, {})
	torso_weight := f32(sim.TORSO_MASS * sim.GRAVITY)
	head_weight := f32(sim.HEAD_MASS * sim.GRAVITY)
	testing.expect(test, abs(passenger.torso_position.z + torso_weight / 35000) < 1e-5)
	testing.expect(test, abs(passenger.head_position.z - passenger.torso_position.z + head_weight / 30000) < 1e-5)
	testing.expect(test, abs(passenger.torso_position.x) < 1e-6 && abs(passenger.torso_position.y) < 1e-6)
}

@(test)
passenger_meets_the_stop_past_the_slack :: proc(test: ^testing.T) {
	// 2 g forward pushes the torso back 600 N: seat 20000 N/m, plus the stop's 20000 N/m past 5 mm
	passenger := settle_passenger(sim.Body_State{orientation = 1}, {20, 0, -sim.GRAVITY})
	testing.expect(test, abs(passenger.torso_position.x + (600 + 20000 * 0.005) / 40000) < 1e-5)
}

@(test)
passenger_feels_gravity_in_the_car_frame :: proc(test: ^testing.T) {
	// rolled a quarter turn about x, the car's y axis points up and gravity pulls along its -y
	rolled := sim.Body_State{orientation = linalg.quaternion_angle_axis_f32(math.PI / 2, {1, 0, 0})}
	passenger := settle_passenger(rolled, {})
	torso_weight := f32(sim.TORSO_MASS * sim.GRAVITY)
	testing.expect(test, abs(passenger.torso_position.y + torso_weight / 35000) < 1e-5)
	testing.expect(test, abs(passenger.torso_position.z) < 1e-5)
}
