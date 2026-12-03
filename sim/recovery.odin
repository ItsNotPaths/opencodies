package sim

// A car that is reset, or stuck in water, respawns: it waits frozen, the stage places it back on the road at its
// progress in first gear, then it stays parked with the handbrake on before the driver has it back.

// (hole stuck-recovery :tags (physics vehicle) :sev unchecked :needs (stage)) the stage's stuck sampling feeds stuck_in_water; what the game does with a car stuck or in the air over 8 s is not traced; a reset box respawns after 0.5 s with an outside assistance penalty, or, in a mode not traced, after 30 s with none; ledger: ledger/car.txt

RESPAWN_DELAY :: 0.5 // s frozen before the placement
RESPAWN_HOLD :: 4.0 // s parked after it
UPRIGHT_AIRBORNE :: 1.0 // s in the air after which the placement also turns the car upright
WATER_DEPTH :: 0.5 // share of a water zone past which the car counts as in it
WATER_TIME :: 1.0 // s in water before a stuck car respawns
RECOVERY_START :: 5.0 // s into the stage before a stuck car respawns

Driving :: struct {}
Respawning :: struct {
	delay:   f32, // s left frozen
	upright: bool,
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

// What the stage does when the wait ends: put the car back on the road at its progress, in first gear.
Placement :: struct {
	upright: bool, // turn the car upright as well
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

// A respawn asked while one is already waiting is ignored.
request_respawn :: proc(state: ^Recovery_State) {
	if _, waiting := state.phase.(Respawning); waiting do return
	state.phase = Respawning {
		delay   = RESPAWN_DELAY,
		upright = state.airborne > UPRIGHT_AIRBORNE,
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
			upright = phase.upright,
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
