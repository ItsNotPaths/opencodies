package sim

import "core:math/linalg"

// A car that is reset, or stuck in water, respawns: it waits frozen, the stage places it back on the road at its
// progress in neutral, standing still, then it stays parked with the handbrake on before the driver has it back.

// (hole stuck-recovery :tags (physics vehicle) :sev unchecked :needs (stage)) the stage's stuck sampling feeds stuck_in_water; what the game does with a car stuck or in the air over 8 s is not traced; a reset box respawns after 0.5 s with an outside assistance penalty, or, in a mode not traced, after 30 s with none; ledger: ledger/car.txt

RESPAWN_DELAY :: 0.5 // s frozen before the placement
RESPAWN_HOLD :: 4.0 // s parked after it
TILT_AIRBORNE :: 1.0 // s in the air after which the placement puts the car down tilted
RESET_SPEED :: 1.5 // m/s, a driver can ask for a reset only slower than this
PLACEMENT_HEIGHT :: 0.4 // m above the road
// quaternion part about the road's direction, a roll of about 29 degrees; guess: why is not known
TILT :: 0.2617994
WATER_DEPTH :: 0.5 // share of a water zone past which the car counts as in it
WATER_TIME :: 1.0 // s in water before a stuck car respawns
RECOVERY_START :: 5.0 // s into the stage before a stuck car respawns

Driving :: struct {}
Respawning :: struct {
	delay:   f32, // s left frozen
	tilted:  bool,
}
Parked :: struct {
	hold: f32, // s left
}
Recovery_Phase :: union #no_nil {
	Driving,
	Respawning,
	Parked,
}

Recovery_State :: struct {
	phase:    Recovery_Phase,
	airborne: f32, // s with fewer than 3 wheels touching
	in_water: f32, // s deep in a water zone
}

// What the stage does when the wait ends: put the car back on the road at its progress (`place_car`), standing
// still in neutral.
Placement :: struct {
	tilted: bool,
}

// Counts the car's time in the air and in water, after the body has moved.
update_recovery_timers :: proc(state: ^Recovery_State, wheels_touching: int, wall: Maybe(Brake_Wall_Contact), step: f32) {
	state.airborne = state.airborne + step if wheels_touching < 3 else 0
	// the original kept the water time while the car was away from every wall, so a later short dip could respawn it
	wet := false
	if contact, near := wall.?; near do wet = contact.water && contact.depth > WATER_DEPTH
	state.in_water = state.in_water + step if wet else 0
}

stuck_in_water :: proc(state: Recovery_State, stuck: bool, stage_time: f32) -> bool {
	return stuck && stage_time >= RECOVERY_START && state.in_water >= WATER_TIME
}

// A new car starts parked, as after a respawn.
rest_recovery :: proc() -> Recovery_State {
	return {phase = Parked{hold = RESPAWN_HOLD}}
}

// The driver's reset: refused while the car moves.
ask_reset :: proc(state: ^Recovery_State, speed: f32) -> bool {
	if speed > RESET_SPEED do return false
	request_respawn(state)
	return true
}

// Facing along the driveline, level across it, above the road found at the driveline there, or above the driveline
// itself when no road was found. Cars face their -y axis.
place_car :: proc(line: []Driveline_Point, progress: f32, road: Maybe([3]f32), tilted: bool) -> (position: [3]f32, orientation: quaternion128) {
	back := -linalg.normalize0(driveline_direction(line, progress))
	side := linalg.normalize0(linalg.cross(back, [3]f32{0, 0, 1}))
	top := linalg.cross(side, back)
	axes: matrix[3, 3]f32
	axes[0], axes[1], axes[2] = side, back, top
	orientation = linalg.quaternion_from_matrix3(axes)
	position = road.? or_else driveline_position(line, progress)
	position += PLACEMENT_HEIGHT * top
	if tilted {
		tilt := quaternion(real = 1, imag = -TILT * back.x, jmag = -TILT * back.y, kmag = -TILT * back.z)
		orientation = linalg.normalize(tilt * orientation)
		position.z += PLACEMENT_HEIGHT
	}
	return
}

// A respawn asked while one is already waiting is ignored.
request_respawn :: proc(state: ^Recovery_State) {
	if _, waiting := state.phase.(Respawning); waiting do return
	state.phase = Respawning {
		delay   = RESPAWN_DELAY,
		tilted  = state.airborne > TILT_AIRBORNE,
	}
	state.in_water = 0
}

// Gives the placement in the step the wait ends.
update_respawn :: proc(state: ^Recovery_State, step: f32) -> Maybe(Placement) {
	switch &phase in state.phase {
	case Driving:
	case Respawning:
		phase.delay -= step
		if phase.delay > 0 do return nil
		placement := Placement {
			tilted = phase.tilted,
		}
		state.phase = Parked {
			hold = RESPAWN_HOLD,
		}
		state.in_water = 0
		return placement
	case Parked:
		phase.hold -= step
		if phase.hold <= 0 do state.phase = Driving{}
	}
	return nil
}

// Until the hold ends the driver's inputs are held: handbrake on, everything else off.
held_controls :: proc(state: Recovery_State, controls: Controls) -> Controls {
	if _, driving := state.phase.(Driving); driving do return controls
	return {handbrake = 1}
}
