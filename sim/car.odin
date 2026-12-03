package sim

// (hole car :tags (physics vehicle) :sev unread :needs (rigid-body wheel drivetrain control-unit passengers loose-parts car-dataset)) the car body: air drag, water, and its wheels and parts; steering ported; ledger: ledger/car.txt

// (hole force-feedback :tags (physics vehicle) :sev unchecked :needs (car wheel)) no steering wheel force feedback: the steered wheels' steering axis moments, summed and smoothed by speed for the device; output only, the physics never reads it; ledger: ledger/car.txt

Steering :: struct {
	lock:       f32, // rad the steering wheel turns at full input
	rack_ratio: f32, // m of rack travel per rad of steering wheel; signed, as the car's rack geometry needs
}

Steering_State :: struct {
	turn:      f32, // -1 .. 1, the steering wheel's share of full lock
	rack:      f32, // m from centre
	rack_rate: f32, // m/s
}

// share of full lock per s the steering wheel follows the driver at, so a full sweep takes 0.1 s
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
STEERING_RATE :: 20

update_steering :: proc(steering: Steering, state: ^Steering_State, wanted: f32, step: f32) {
	limit := STEERING_RATE * step
	state.turn += clamp(wanted - state.turn, -limit, limit)
	rack := state.turn * steering.lock * steering.rack_ratio
	state.rack_rate = (rack - state.rack) / step
	state.rack = rack
}

// rad, for the steering wheel on screen
steering_wheel_angle :: proc(steering: Steering, state: Steering_State) -> f32 {
	return state.turn * steering.lock
}
