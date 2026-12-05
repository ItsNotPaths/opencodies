package sim

import "core:math"

// (hole drivetrain :tags (physics powertrain) :sev unchecked :needs (engine)) ported: gears and shifting, clutch, differentials, brakes, starter, one coupled solve; gears jump out past their torque; gear wear has no lock event to measure in the one solve, the wheels' drive coming off needs its own coordinate in it, and what a broken gearbox stops is not read (the operable test); ledger: ledger/drivetrain.txt

// The engine turns the gearbox through the clutch; the gearbox drives the centre differential, which splits to the
// front and rear differentials, each splitting to its two wheels. The clutch, the differentials' plates and the
// brakes are friction couplings: each holds its two sides together up to its torque and slips at that torque
// beyond. They are solved together each step.
//
// The original solved the wheels and differentials as a 4 x 4 system and switched stuck wheels and locked
// differentials in and out by hand, with the engine a step behind; here every coupling, the clutch with it, goes
// through one projected Gauss-Seidel solve.

MAX_FORWARD_GEARS :: 6

Neutral :: struct {}
Reverse :: struct {}
Forward_Gear :: struct {
	index: int, // 0 first
}
Gear :: union #no_nil {
	Neutral,
	Reverse,
	Forward_Gear,
}

// plates that hold the two outputs together up to a torque, which the control unit scales
Plate_Differential :: struct {
	max_torque: f32, // N m at full lock
}
Locked_Differential :: struct {}
Open_Differential :: struct {}
Differential :: union #no_nil {
	Plate_Differential,
	Locked_Differential,
	Open_Differential,
}

Differential_Position :: enum {
	Centre,
	Front,
	Rear,
}

// (hole front-wheel-drive :tags (physics powertrain) :sev missing-system :needs (drivetrain)) the solve drives the mean of all four wheels; a front-driven car (the MG ZR) needs the gearbox on the front axle's mean and its centre and rear differentials left out, so the rear wheels roll free, but the shafts' inertia then sits off the solve's diagonal; give the gearbox output its own coordinate, held to the driven axle by a rigid coupling
Drive_Layout :: enum {
	All_Wheels,
	Front_Wheels,
}

Brake :: struct {
	foot_pressure:      f32, // Pa at full pedal
	handbrake_pressure: f32, // Pa at full lever
	piston_area:        f32, // m2
	radius:             f32, // m, effective
	// pad on disc; the original tracked disc heat for a fade curve, then reset the disc to 500 K every step,
	// so RBR's brakes always gripped at that temperature's 0.398
	friction:           f32,
}

Drivetrain :: struct {
	layout:         Drive_Layout,
	reverse:        f32, // gearbox ratio, negative
	forward:        [MAX_FORWARD_GEARS]f32,
	forward_gears:  int,
	final_ratio:    f32, // final drive over the drop gear
	input_inertia:  f32, // kg m2, the gearbox input shaft
	output_inertia: f32, // kg m2, the gearbox output shaft
	// kg m2 each; the original never read the car's WheelInertia (2.0) and spun every wheel at 1.0
	wheel_inertia:  f32,
	clutch:         f32, // N m the clutch holds with the pedal up
	// N m through the clutch a gear holds, against the engine braking and driving; past them it jumps out
	gear_torque_least: f32,
	gear_torque_most:  f32,
	shift_out:      f32, // s from the start of a shift until the old gear is out
	shift_in:       f32, // s until the new one is in
	differentials:  [Differential_Position]Differential,
	brakes:         [Corner]Brake,
	starter:        f32, // N m
}

Shift :: struct {
	to:   Gear,
	time: f32, // s since it began
}

Drivetrain_State :: struct {
	engine_speed:       f32, // rad/s
	spins:              [Corner]f32, // rad/s, rolling forward positive
	gear:               Gear, // engaged; neutral between gears
	shift:              Maybe(Shift),
	last_engine_torque: f32, // N m, for the two step mean
}

Drivetrain_Controls :: struct {
	clutch:    f32, // pedal, 0 up to 1 down
	brake:     f32, // 0 to 1
	handbrake: f32, // 0 to 1
	gear:      Gear, // wanted
	starter:   bool,
	locks:     [Differential_Position]f32, // 0 to 1, the control unit's plate pressure
}

Drivetrain_Health :: struct {
	clutch:  f32, // 1 sound, 0 burnt out
	brakes:  bool,
	starter: bool,
	battery: f32, // 0 to 1
	gears:   f32, // 1 sound; the share of their torque limits the gears still hold
}

// what each wheel's tyre does to its spin this step
Wheel_Drag :: struct {
	spin_torque: f32, // N m, speeding the spin up
	hold_torque: f32, // N m the standing patch resists turning with
}

// The original took 1.05 of the engine's torque, with no reason given, averaged over the last two steps.
ENGINE_TORQUE_GAIN :: 1.05
// a plate differential's lock fades in as its input shaft turns between these speeds, so it is open at a standstill
PLATE_LOCK_FROM :: 1.0 // rad/s
PLATE_LOCK_FULL :: 2.0 // rad/s
// the starter gives full torque up to its first speed, nothing from the second
STARTER_FULL_SPEED :: 300.0 // rad/s
STARTER_CUT_SPEED :: 400.0 // rad/s
SOLVE_PASSES :: 24

// Speed of each wheel from the solve's coordinates: the engine, the mean wheel spin the gearbox turns, the centre
// slip (front minus rear) and each axle's slip (left minus right). The four directions are orthogonal, so the
// wheels' inertia stays diagonal in them.
COORDINATES :: 5
@(rodata)
WHEEL_ROWS := [Corner][COORDINATES]f32 {
	.Front_Left  = {0, 1, 0.5, 0.5, 0},
	.Front_Right = {0, 1, 0.5, -0.5, 0},
	.Rear_Left   = {0, 1, -0.5, 0, 0.5},
	.Rear_Right  = {0, 1, -0.5, 0, -0.5},
}

// a velocity row the solve holds at zero, with at most this much torque
Coupling :: struct {
	row:     [COORDINATES]f32,
	limit:   f32, // N m
	applied: f32, // N s so far this step
}

gear_ratio :: proc(drivetrain: Drivetrain, gear: Gear) -> (ratio: f32, engaged: bool) {
	switch selected in gear {
	case Neutral:
		return 0, false
	case Reverse:
		return drivetrain.reverse, true
	case Forward_Gear:
		if selected.index < 0 || selected.index >= drivetrain.forward_gears do return 0, false
		return drivetrain.forward[selected.index], true
	}
	return 0, false
}

// The old gear comes out partway into a shift and the new one goes in at its end; between them no torque passes.
shift_gears :: proc(drivetrain: Drivetrain, state: ^Drivetrain_State, wanted: Gear, step: f32) {
	if _, shifting := state.shift.?; !shifting && wanted != state.gear do state.shift = Shift{}
	shift, shifting := &state.shift.?
	if !shifting do return
	shift.to = wanted
	shift.time += step
	if shift.time >= drivetrain.shift_out do state.gear = Neutral{}
	if shift.time >= drivetrain.shift_in {
		state.gear = shift.to
		state.shift = nil
	}
}

// One step of the drivetrain, given the engine's torque at the speed the drivetrain kept. Returns the torque that
// spun each wheel up, for the car's reaction.
step_drivetrain :: proc(
	drivetrain: Drivetrain,
	engine_inertia: f32,
	state: ^Drivetrain_State,
	controls: Drivetrain_Controls,
	health: Drivetrain_Health,
	wheels: [Corner]Wheel_Drag,
	engine_torque: f32,
	step: f32,
) -> (
	spin_up: [Corner]f32,
) {
	shift_gears(drivetrain, state, controls.gear, step)
	gearing, engaged := gear_ratio(drivetrain, state.gear)
	gearing *= drivetrain.final_ratio

	inertia: [COORDINATES]f32
	inertia[0] = engine_inertia
	inertia[1] = 4 * drivetrain.wheel_inertia + square(drivetrain.final_ratio) * drivetrain.output_inertia
	if engaged do inertia[1] += square(gearing) * drivetrain.input_inertia
	else do inertia[0] += drivetrain.input_inertia
	inertia[2] = drivetrain.wheel_inertia
	inertia[3] = drivetrain.wheel_inertia / 2
	inertia[4] = drivetrain.wheel_inertia / 2

	torque := ENGINE_TORQUE_GAIN * engine_torque
	forces: [COORDINATES]f32
	forces[0] = (torque + state.last_engine_torque) / 2 + starter_torque(drivetrain, state.engine_speed, controls.starter, health)
	state.last_engine_torque = torque
	for wheel, corner in wheels {
		for coordinate in 1 ..< COORDINATES do forces[coordinate] += WHEEL_ROWS[corner][coordinate] * wheel.spin_torque
	}

	speeds := coordinates_of(state.engine_speed, state.spins)
	couplings: [1 + len(Differential_Position) + len(Corner)]Coupling
	count := 0
	if engaged {
		couplings[count] = {row = {1, -gearing, 0, 0, 0}, limit = (1 - controls.clutch) * health.clutch * drivetrain.clutch}
		count += 1
	}
	for differential, position in drivetrain.differentials {
		limit, coupled := differential_limit(differential, position, controls.locks[position], speeds)
		if !coupled do continue
		couplings[count] = {limit = limit}
		couplings[count].row[2 + int(position)] = 1
		count += 1
	}
	for brake, corner in drivetrain.brakes {
		couplings[count] = {row = WHEEL_ROWS[corner], limit = wheels[corner].hold_torque}
		if health.brakes do couplings[count].limit += brake_torque(brake, controls.brake, controls.handbrake)
		count += 1
	}

	for coordinate in 0 ..< COORDINATES do speeds[coordinate] += forces[coordinate] / inertia[coordinate] * step
	solve_couplings(couplings[:count], inertia, &speeds, step)
	if engaged {
		through := -couplings[0].applied / step
		if through < health.gears * drivetrain.gear_torque_least || through > health.gears * drivetrain.gear_torque_most do state.gear = Neutral{}
	}

	old_spins := state.spins
	state.engine_speed = speeds[0]
	for corner in Corner {
		state.spins[corner] = row_speed(WHEEL_ROWS[corner], speeds)
		spin_up[corner] = drivetrain.wheel_inertia * (state.spins[corner] - old_spins[corner]) / step
	}
	return spin_up
}

// Passes over every coupling in turn, each time taking out its slip within its torque limit.
solve_couplings :: proc(couplings: []Coupling, inertia: [COORDINATES]f32, speeds: ^[COORDINATES]f32, step: f32) {
	for _ in 0 ..< SOLVE_PASSES {
		for &coupling in couplings {
			resistance: f32
			for value, coordinate in coupling.row do resistance += value * value / inertia[coordinate]
			if resistance == 0 do continue
			most := coupling.limit * step
			total := clamp(coupling.applied - row_speed(coupling.row, speeds^) / resistance, -most, most)
			impulse := total - coupling.applied
			coupling.applied = total
			for value, coordinate in coupling.row do speeds[coordinate] += impulse * value / inertia[coordinate]
		}
	}
}

row_speed :: proc(row: [COORDINATES]f32, speeds: [COORDINATES]f32) -> f32 {
	sum: f32
	for value, coordinate in row do sum += value * speeds[coordinate]
	return sum
}

coordinates_of :: proc(engine_speed: f32, spins: [Corner]f32) -> [COORDINATES]f32 {
	front := (spins[.Front_Left] + spins[.Front_Right]) / 2
	rear := (spins[.Rear_Left] + spins[.Rear_Right]) / 2
	return {
		engine_speed,
		(front + rear) / 2,
		front - rear,
		spins[.Front_Left] - spins[.Front_Right],
		spins[.Rear_Left] - spins[.Rear_Right],
	}
}

// N m a differential's plates hold; an open one couples nothing
differential_limit :: proc(
	differential: Differential,
	position: Differential_Position,
	lock: f32,
	speeds: [COORDINATES]f32,
) -> (
	limit: f32,
	coupled: bool,
) {
	switch kind in differential {
	case Open_Differential:
		return 0, false
	case Locked_Differential:
		return math.INF_F32, true
	case Plate_Differential:
		input := speeds[1]
		if position == .Front do input += speeds[2] / 2
		if position == .Rear do input -= speeds[2] / 2
		fade := clamp((abs(input) - PLATE_LOCK_FROM) / (PLATE_LOCK_FULL - PLATE_LOCK_FROM), 0, 1)
		return kind.max_torque * lock * fade, true
	}
	return 0, false
}

brake_torque :: proc(brake: Brake, pedal: f32, lever: f32) -> f32 {
	pressure := brake.foot_pressure * pedal + brake.handbrake_pressure * lever
	return brake.radius * brake.friction * brake.piston_area * pressure
}

// The original gave the whole battery's torque up to the first speed and dropped the battery above it.
starter_torque :: proc(drivetrain: Drivetrain, engine_speed: f32, turning: bool, health: Drivetrain_Health) -> f32 {
	if !turning || !health.starter || engine_speed >= STARTER_CUT_SPEED do return 0
	fade := clamp((STARTER_CUT_SPEED - engine_speed) / (STARTER_CUT_SPEED - STARTER_FULL_SPEED), 0, 1)
	return drivetrain.starter * health.battery * fade
}
