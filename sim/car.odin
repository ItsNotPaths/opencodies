package sim

import "core:math/linalg"

// (hole car :tags (physics vehicle) :sev unchecked :needs (rigid-body wheel drivetrain control-unit passengers loose-parts car-dataset)) the car body, read; ported: steering, brake walls, recovery and placement, air and zone drag, gyroscopic torque; the order its units run in is car-step's; ledger: ledger/car.txt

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

// The original left out the air's density, so its drag is that of air at 1 kg/m3; the cars were tuned on it.
// (hole world-tunables :tags (physics world) :sev tune :needs (level-load)) move to the stage's weather
AIR_DENSITY :: 1.0 // kg/m3

// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
DRAG_CENTRE_HEIGHT :: 0.05 // m above the centre of mass, along the car's up axis
SPIN_DRAG_FROM :: 5.0 // rad/s
SPIN_DRAG :: 5.0 // N m per (rad/s)^2 of spin past SPIN_DRAG_FROM

// Air drag on the car and on its spin, world frame. No wind, lift or downforce.
air_drag :: proc(drag_area: f32, state: Body_State) -> (force, torque: [3]f32) {
	speed := linalg.length(state.velocity)
	force = -state.velocity * (0.5 * AIR_DENSITY * drag_area * speed)
	centre := linalg.quaternion_mul_vector3(state.orientation, [3]f32{0, 0, DRAG_CENTRE_HEIGHT})
	torque = linalg.cross(centre, force)
	spin := linalg.length(state.angular_velocity)
	if spin > SPIN_DRAG_FROM {
		over := spin - SPIN_DRAG_FROM
		torque -= state.angular_velocity * (SPIN_DRAG * over * over / spin)
	}
	return
}

// (hole world-tunables :tags (physics world) :sev tune :needs (level-load)) move to the level's brake wall zones
ZONE_FULL_DEPTH :: 1.0 / 3 // share of the zone from which the drag is full
ZONE_SLOW_DRAG :: 0.3 // share of the load, full from ZONE_SLOW_SPEED
ZONE_SLOW_SPEED :: 0.5 // m/s
ZONE_FAST_DRAG :: 0.5 // share of the load, full at ZONE_FAST_SPEED
ZONE_FAST_SPEED :: 100.0 // m/s
ZONE_DRAG_DEPTH :: 0.3 // m below the centre of mass the drag pulls at
ZONE_YAW_SPIN :: 0.4 // rad/s of yaw from which the yaw drag is full
ZONE_SPEED_LIMIT :: 0.001 // m/s, slower is standing

// A brake wall zone drags the car the deeper it goes in, as if wading, and damps its yaw; world frame. Every zone
// drags, water or not. guess: the zones are water. support is the upward force the wheels put on the car this
// step, so the drag works like ground friction on what the car stands on.
zone_drag :: proc(wall: Brake_Wall_Contact, state: Body_State, support: f32) -> (force, torque: [3]f32) {
	if wall.depth <= 0 || support < 0 do return
	ground_velocity := [3]f32{state.velocity.x, state.velocity.y, 0}
	speed := linalg.length(ground_velocity)
	if speed <= ZONE_SPEED_LIMIT do return
	immersion := min(wall.depth / ZONE_FULL_DEPTH, 1)
	slow := min(speed / ZONE_SLOW_SPEED, 1)
	fast := min(speed / ZONE_FAST_SPEED, 1)
	// the original took the direction from the full velocity over the level speed, so a falling car dragged up
	direction := ground_velocity / speed
	force = -direction * ((ZONE_FAST_DRAG * fast + ZONE_SLOW_DRAG * slow) * immersion * support)
	torque = linalg.cross([3]f32{0, 0, -ZONE_DRAG_DEPTH}, force)
	yaw := clamp(state.angular_velocity.z / ZONE_YAW_SPIN, -1, 1)
	torque.z -= ZONE_DRAG_DEPTH * yaw * slow * immersion * support
	return
}
