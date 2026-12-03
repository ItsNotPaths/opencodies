package sim

import "core:math/linalg"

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

// The world's invisible brake walls along the stage edges.
Brake_Walls :: struct {
	buffer: f32, // m from a wall inside which all speed toward it goes at once
	factor: f32, // times the braking that would stop the car at the buffer
}

// The level's brake wall nearest the car this step.
Brake_Wall_Contact :: struct {
	normal:   [3]f32, // out of the wall
	distance: f32, // m from the wall
	depth:    f32, // 0 at the zone's edge to 1 at the wall
	water:    bool, // guess: the zone is water
}

// Takes away speed toward the wall so the car stops before it.
brake_wall_push :: proc(walls: Brake_Walls, wall: Brake_Wall_Contact, velocity: [3]f32, step: f32) -> [3]f32 {
	closing := -linalg.dot(velocity, wall.normal)
	if closing <= 0 do return velocity
	removed := closing
	room := wall.distance - walls.buffer
	if room > 0.01 {
		braking := closing * closing / (2 * room)
		if closing > braking * step do removed = braking * walls.factor * step
	}
	return velocity + wall.normal * removed
}
