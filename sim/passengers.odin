package sim

import "core:math/linalg"

// (hole passengers :tags (physics vehicle) :sev unchecked :needs (rigid-body)) the driver's body for the in-car camera, ported; nothing acts back on the car; ledger: ledger/passengers.txt

// The driver: a torso on the seat, a head on the torso. Offsets from rest in the car frame. The original built a
// second passenger and never stepped it.
Passenger :: struct {
	torso_position: [3]f32,
	torso_velocity: [3]f32,
	head_position:  [3]f32,
	head_velocity:  [3]f32,
}

TORSO_MASS :: 30.0 // kg
SEAT_STIFFNESS :: [3]f32{20000, 35000, 35000} // N/m
SEAT_DAMPING :: [3]f32{300, 500, 400} // N s/m
// past the slack the torso also meets a stop
SEAT_SLACK_LOW :: [3]f32{-0.005, -0.02, -0.01} // m
SEAT_SLACK_HIGH :: [3]f32{0.005, 0.01, 0.01} // m
STOP_STIFFNESS :: [3]f32{20000, 60000, 50000} // N/m
STOP_DAMPING :: [3]f32{800, 900, 900} // N s/m

HEAD_MASS :: 10.0 // kg
NECK_STIFFNESS :: 30000.0 // N/m
NECK_DAMPING :: 900.0 // N s/m

// acceleration is the car's measured one, world frame. The torso does not feel the head.
step_passenger :: proc(passenger: ^Passenger, state: Body_State, acceleration: [3]f32, step: f32) {
	// what a free mass does relative to the car; the original added gravity instead, so the bodies rose at rest
	felt := linalg.quaternion_mul_vector3(linalg.quaternion_inverse(state.orientation), [3]f32{0, 0, -GRAVITY} - acceleration)

	neck := NECK_STIFFNESS * (passenger.head_position - passenger.torso_position) + NECK_DAMPING * (passenger.head_velocity - passenger.torso_velocity)
	passenger.head_velocity += (felt - neck / HEAD_MASS) * step
	passenger.head_position += passenger.head_velocity * step

	seat := SEAT_STIFFNESS * passenger.torso_position + SEAT_DAMPING * passenger.torso_velocity
	past := passenger.torso_position - linalg.clamp(passenger.torso_position, SEAT_SLACK_LOW, SEAT_SLACK_HIGH)
	stop := STOP_STIFFNESS * past + STOP_DAMPING * passenger.torso_velocity
	for axis in 0 ..< 3 {
		// the stop only pushes back out, never pulls
		if stop[axis] * past[axis] <= 0 do stop[axis] = 0
	}
	passenger.torso_velocity += (felt - (seat + stop) / TORSO_MASS) * step
	passenger.torso_position += passenger.torso_velocity * step
}
