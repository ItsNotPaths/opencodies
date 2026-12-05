package sim

import "core:math"

// (hole control-unit :tags (physics powertrain) :sev unchecked :needs (drivetrain)) ported: driver aids, automatic gearbox, auto clutch, rev limiter and shift cut, differential lock maps, handbrake release; ledger: ledger/control_unit.txt

// The car's electronics between the driver and the powertrain: the assists, the automatic gearbox, the rev limiter
// and the maps that set each differential's lock from the pedals and the speed.

// player options, not car data; the original's game options set them
Assist :: enum {
	Automatic_Gears,
	Clutch_Help,
	Gear_Guard, // refuse a downshift that would overrev
	Neutral_Lock, // refuse first to neutral while rolling
}
Assists :: bit_set[Assist]

PEDAL_POINTS :: 11
PEDAL_AXIS :: [PEDAL_POINTS]f32{0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1}

// A differential's lock is the most any of its maps asks for.
Lock_Map :: struct {
	throttle: [PEDAL_POINTS]f32, // over PEDAL_AXIS
	brake:    [PEDAL_POINTS]f32,
	speeds:   [PEDAL_POINTS]f32, // m/s
	factors:  [PEDAL_POINTS]f32, // the lock at each speed
}

Shift_Points :: struct {
	up:   Maybe(f32), // rad/s of engine speed; nil never shifts up from this gear
	down: Maybe(f32),
}

Control_Unit :: struct {
	shift_points:        [MAX_FORWARD_GEARS]Shift_Points, // automatic gearbox, per forward gear
	up_hold:             f32, // s the automatic box waits after shifting up or into gear
	down_hold:           f32, // s after shifting down
	clutch_closing:      f32, // share per s the auto clutch closes at
	handbrake_release:   f32, // lever share from which the centre differential opens
	left_foot_threshold: Maybe(f32), // both pedals past it switch the centre to its left foot map
	locks:               [Differential_Position]Lock_Map,
	left_foot_centre:    Lock_Map,
}

Control_Unit_State :: struct {
	wanted:    Gear, // the gear asked of the drivetrain
	hold:      f32, // s until the automatic box may shift again
	clutch:    f32, // the auto clutch, 0 engaged to 1 open
	reversing: bool, // automatic gears drive backwards on the brake pedal
	standing:  f32, // s stopped in first or reverse
	shift_cut: f32, // s left of the ignition cut a shift starts
}

Pedals :: struct {
	throttle:  f32,
	brake:     f32,
	handbrake: f32,
	clutch:    f32,
}

Keep_Gear :: struct {}
Shift_Up :: struct {}
Shift_Down :: struct {}
Select_Gear :: struct {
	gear: Gear,
}
Gear_Change :: union #no_nil {
	Keep_Gear,
	Shift_Up,
	Shift_Down,
	Select_Gear,
}

Control_Commands :: struct {
	throttle:   f32, // engine pedal
	fire:       [CYLINDERS]bool,
	drivetrain: Drivetrain_Controls,
}

SHIFT_CUT :: 0.05 // s
REV_LIMIT_BAND :: 300 * math.PI / 30 // rad/s over the limit where half the cylinders still fire
STARTER_KEY :: 0.5 // throttle in neutral that turns the starter

// The automatic box takes a gear from neutral only with the engine revved past this, which works as its launch.
LAUNCH_SPEED :: 5000 * math.PI / 30 // rad/s
LAUNCH_PEDAL :: 0.9
LAUNCH_OTHER_PEDAL :: 0.5
STANDING_SPEED :: 0.5 // m/s
STANDING_PEDAL :: 0.3
STANDING_TIME :: 0.4 // s stopped in first or reverse before dropping to neutral
UPSHIFT_SPEED :: 7.0 // m/s; slower than this the automatic box holds its gear
NEUTRAL_LOCK_SPEED :: 10.0 / 3.6 // m/s

// The auto clutch is open below the first engine speed and closed above the second.
CLUTCH_OPEN_SPEED :: 200.0 // rad/s
CLUTCH_CLOSED_SPEED :: 275.0

// The maps read the gearbox's output speed times this, close to the rolling radius, as the car's speed.
LOCK_MAP_RADIUS :: 0.3 // m

// Pedals come in raw from any controller; the original clamped nothing and its maps read past their ends.
clamp_pedals :: proc(pedals: Pedals) -> Pedals {
	return {
		throttle = clamp(pedals.throttle, 0, 1),
		brake = clamp(pedals.brake, 0, 1),
		handbrake = clamp(pedals.handbrake, 0, 1),
		clutch = clamp(pedals.clutch, 0, 1),
	}
}

update_control_unit :: proc(
	unit: Control_Unit,
	assists: Assists,
	engine: Engine,
	drivetrain: Drivetrain,
	drive: Drivetrain_State,
	state: ^Control_Unit_State,
	raw_pedals: Pedals,
	change: Gear_Change,
	road_speed: f32, // m/s, forward
	step: f32,
) -> (
	commands: Control_Commands,
) {
	pedals := clamp_pedals(raw_pedals)
	change_gear(unit, assists, engine, drivetrain, drive, state, change, road_speed)
	if .Automatic_Gears in assists do drive_automatic_gearbox(unit, assists, engine, drivetrain, drive, state, pedals, road_speed, step)

	if .Automatic_Gears in assists || .Clutch_Help in assists {
		commands.drivetrain.clutch = auto_clutch(unit, drive, state, step)
	} else {
		commands.drivetrain.clutch = pedals.clutch
	}
	commands.fire = cylinder_fire(engine, drive.engine_speed, state.shift_cut)

	// The original also took the throttle as the starter key and swapped the pedals when driving backwards on
	// automatic gears: both kept as conveniences.
	throttle, brake := pedals.throttle, pedals.brake
	if .Automatic_Gears in assists && state.reversing do throttle, brake = brake, throttle
	commands.throttle = throttle
	commands.drivetrain.brake = brake
	commands.drivetrain.handbrake = pedals.handbrake
	commands.drivetrain.gear = state.wanted
	_, in_neutral := drive.gear.(Neutral)
	commands.drivetrain.starter = in_neutral && throttle > STARTER_KEY
	commands.drivetrain.locks = differential_locks(unit, drive, pedals)

	state.shift_cut = max(state.shift_cut - step, 0)
	state.hold = max(state.hold - step, 0)
	return commands
}

// Gears in order from reverse to top; a step past either end stays put.
gear_above :: proc(drivetrain: Drivetrain, gear: Gear) -> Gear {
	switch selected in gear {
	case Reverse:
		return Neutral{}
	case Neutral:
		return Forward_Gear{0}
	case Forward_Gear:
		if selected.index + 1 < drivetrain.forward_gears do return Forward_Gear{selected.index + 1}
	}
	return gear
}

gear_below :: proc(gear: Gear) -> Gear {
	switch selected in gear {
	case Reverse:
		return gear
	case Neutral:
		return Reverse{}
	case Forward_Gear:
		if selected.index > 0 do return Forward_Gear{selected.index - 1}
	}
	return Neutral{}
}

gear_rank :: proc(gear: Gear) -> int {
	switch selected in gear {
	case Reverse:
		return -1
	case Neutral:
		return 0
	case Forward_Gear:
		return selected.index + 1
	}
	return 0
}

// The driver's own shifts, with or without the automatic box.
change_gear :: proc(
	unit: Control_Unit,
	assists: Assists,
	engine: Engine,
	drivetrain: Drivetrain,
	drive: Drivetrain_State,
	state: ^Control_Unit_State,
	change: Gear_Change,
	road_speed: f32,
) {
	wanted := state.wanted
	switch requested in change {
	case Keep_Gear:
		return
	case Shift_Up:
		wanted = gear_above(drivetrain, state.wanted)
	case Shift_Down:
		if refuses_downshift(assists, engine, drivetrain, drive, state.wanted, road_speed) do return
		wanted = gear_below(state.wanted)
	case Select_Gear:
		wanted = requested.gear
		if _, engaged := gear_ratio(drivetrain, wanted); !engaged do wanted = Neutral{}
	}
	if wanted == state.wanted do return
	_, reverse := wanted.(Reverse)
	if .Automatic_Gears in assists do state.reversing = reverse
	// The original held a selected gear for the downshift time even going up.
	set_gear(unit, state, wanted)
}

set_gear :: proc(unit: Control_Unit, state: ^Control_Unit_State, wanted: Gear) {
	state.hold = gear_rank(wanted) > gear_rank(state.wanted) ? unit.up_hold : unit.down_hold
	state.wanted = wanted
	state.shift_cut = SHIFT_CUT
}

// The gear guard refuses a downshift that would take the engine past its limit; the neutral lock refuses first to
// neutral while the car rolls.
refuses_downshift :: proc(
	assists: Assists,
	engine: Engine,
	drivetrain: Drivetrain,
	drive: Drivetrain_State,
	gear: Gear,
	road_speed: f32,
) -> bool {
	forward, is_forward := gear.(Forward_Gear)
	if !is_forward do return false
	if .Neutral_Lock in assists && forward.index == 0 do return abs(road_speed) > NEUTRAL_LOCK_SPEED
	if .Gear_Guard in assists && forward.index > 0 {
		lower, _ := gear_ratio(drivetrain, Forward_Gear{forward.index - 1})
		current, _ := gear_ratio(drivetrain, gear)
		return lower / current * drive.engine_speed > engine.rev_limit
	}
	return false
}

drive_automatic_gearbox :: proc(
	unit: Control_Unit,
	assists: Assists,
	engine: Engine,
	drivetrain: Drivetrain,
	drive: Drivetrain_State,
	state: ^Control_Unit_State,
	pedals: Pedals,
	road_speed: f32,
	step: f32,
) {
	_, shifting := drive.shift.?
	if shifting || drive.gear != state.wanted do return
	speed := abs(road_speed)
	ready := state.hold <= 0

	switch gear in drive.gear {
	case Reverse:
		if !standing_still(state, speed, pedals.brake, step) || !ready do return
		state.standing = 0
		set_gear(unit, state, Neutral{})
		return
	case Neutral:
		state.reversing = pedals.brake > pedals.throttle
		if !ready || drive.engine_speed <= LAUNCH_SPEED do return
		if pedals.throttle > LAUNCH_PEDAL && pedals.brake < LAUNCH_OTHER_PEDAL {
			set_gear(unit, state, Forward_Gear{0})
		} else if pedals.brake > LAUNCH_PEDAL && pedals.throttle < LAUNCH_OTHER_PEDAL {
			set_gear(unit, state, Reverse{})
		}
		return
	case Forward_Gear:
		state.reversing = false
		if gear.index == 0 && standing_still(state, speed, pedals.throttle, step) {
			if !ready do return
			state.standing = 0
			set_gear(unit, state, Neutral{})
			return
		}
		if gear.index > 0 do state.standing = 0
		if !ready do return
		points := unit.shift_points[gear.index]
		// The original let an upshift through at exactly standing still.
		if up, set := points.up.?; set && drive.engine_speed > up && speed >= UPSHIFT_SPEED {
			set_gear(unit, state, gear_above(drivetrain, drive.gear))
			return
		}
		// The original skipped the gear guard on its own downshifts.
		if down, set := points.down.?; set && drive.engine_speed < down {
			if refuses_downshift(assists, engine, drivetrain, drive, drive.gear, road_speed) do return
			set_gear(unit, state, gear_below(drive.gear))
		}
	}
}

// Counts the time stopped with the driving pedal up. The original kept its count through a moment of moving, so
// separate stops added up.
standing_still :: proc(state: ^Control_Unit_State, speed: f32, driving_pedal: f32, step: f32) -> bool {
	if speed >= STANDING_SPEED || driving_pedal >= STANDING_PEDAL {
		state.standing = 0
		return false
	}
	state.standing += step
	return state.standing > STANDING_TIME
}

// Open at idle so the engine never stalls; it opens at once and closes at its rate.
auto_clutch :: proc(unit: Control_Unit, drive: Drivetrain_State, state: ^Control_Unit_State, step: f32) -> f32 {
	target := clamp((CLUTCH_CLOSED_SPEED - drive.engine_speed) / (CLUTCH_CLOSED_SPEED - CLUTCH_OPEN_SPEED), 0, 1)
	_, in_neutral := drive.gear.(Neutral)
	if in_neutral && state.wanted != drive.gear do target = 1
	if state.clutch > target {
		state.clutch = max(state.clutch - unit.clutch_closing * step, target)
	} else {
		state.clutch = target
	}
	return state.clutch
}

// Under the limit every cylinder fires, or every other one during a shift; just over it the other half; well over
// it none.
cylinder_fire :: proc(engine: Engine, engine_speed: f32, shift_cut: f32) -> (fire: [CYLINDERS]bool) {
	over := engine_speed - engine.rev_limit
	for &cylinder, index in fire {
		switch {
		case over <= 0:
			cylinder = shift_cut <= 0 || index % 2 == 1
		case over <= REV_LIMIT_BAND:
			cylinder = index % 2 == 0
		case:
			cylinder = false
		}
	}
	return fire
}

differential_locks :: proc(
	unit: Control_Unit,
	drive: Drivetrain_State,
	pedals: Pedals,
) -> (
	locks: [Differential_Position]f32,
) {
	mean_spin: f32
	for spin in drive.spins do mean_spin += spin / len(Corner)
	// The original read the signed speed, so going backwards read the map's first row.
	speed := abs(mean_spin) * LOCK_MAP_RADIUS
	for position in Differential_Position {
		locks[position] = map_lock(unit.locks[position], pedals, speed)
	}
	if threshold, set := unit.left_foot_threshold.?; set && pedals.throttle > threshold && pedals.brake > threshold {
		locks[.Centre] = map_lock(unit.left_foot_centre, pedals, speed)
	}
	// pulling the handbrake frees the rear wheels from the front
	if pedals.handbrake >= unit.handbrake_release do locks[.Centre] = 0
	return locks
}

map_lock :: proc(lock_map: Lock_Map, pedals: Pedals, speed: f32) -> f32 {
	by_throttle := sample_curve(PEDAL_AXIS, lock_map.throttle, pedals.throttle)
	by_brake := sample_curve(PEDAL_AXIS, lock_map.brake, pedals.brake)
	by_speed := sample_curve(lock_map.speeds, lock_map.factors, speed)
	return max(by_throttle, by_brake, by_speed)
}
