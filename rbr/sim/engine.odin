package sim

import "core:math"

// (hole engine :tags (physics powertrain) :sev unchecked :needs (math)) ported: work table from the cylinder geometry, crank, charge, firing, turbo, oil, friction, heat, cracking; not yet checked against the original; ledger: ledger/engine.txt

// A four stroke cycle per cylinder: the crank turns 4 pi per cycle and each cylinder's work along it comes from a
// table built once from its geometry. Torque is the work done over the angle swept.

CYLINDERS :: 4
CYCLE :: 4 * math.PI // rad of crank per cycle
CRANK_POSITIONS :: 256 // table rows over one cycle

MAX_ENGINE_SPEED :: 1151.917 // rad/s, 11000 rpm
FIRING_SPEED :: 80.0 // rad/s, smoothed; slower than this no cylinder fires

ATMOSPHERE :: 101300.0 // Pa
AMBIENT_AIR_TEMPERATURE :: 293.14 // K
// the original took the crankcase under the pistons at a round 1 bar, apart from the 101300 Pa atmosphere
CRANKCASE_PRESSURE :: 100000.0 // Pa
// back pressure on the exhaust stroke over the pressure in the exhaust
BACK_PRESSURE_SHARE :: 1.15
// a cylinder's gas blows into the exhaust at this many times its charge pressure
SPENT_CHARGE_PRESSURE :: 4.75

// a firing cylinder burns mostly fast; the original always asked for this quality
BURN_QUALITY :: 0.95

// A Wiebe burn: the share burned at angle a after ignition is 1 - exp(-5 ((a) / duration)^(shape + 1)).
Burn :: struct {
	heat:     f32, // heat released over the burn, per pascal of charge pressure and m3 of displacement
	ignition: f32, // rad from top dead centre, negative before it
	duration: f32, // rad
	shape:    f32,
}

Burn_Kind :: enum {
	Fast,
	Slow,
	Late,
}

Cylinder_Geometry :: struct {
	displacement:         f32, // m3 per cylinder
	rod_ratio:            f32, // crank radius over rod length
	compression:          f32, // largest volume over smallest
	compression_exponent: f32, // polytropic, per stroke
	expansion_exponent:   f32,
	burns:                [Burn_Kind]Burn,
}

// Cumulative work along the cycle per pascal of each pressure that acts on the piston.
Work_Row :: struct {
	burns:     [Burn_Kind]f32, // gas above the piston, by burn, per Pa of charge pressure
	motoring:  f32, // gas above the piston with no burn
	crankcase: f32, // per Pa under the piston
	exhaust:   f32, // per Pa of back pressure on the exhaust stroke
}

// rows 0 to CRANK_POSITIONS, the last one the end of the cycle
Work_Table :: [CRANK_POSITIONS + 1]Work_Row

Engine :: struct {
	geometry:              Cylinder_Geometry,
	work:                  Work_Table `forms:"-"`, // build_work_table(geometry), not in the data
	speed_axis:            [16]f32, // rad/s
	volumetric_efficiency: [16]f32,
	idle_opening:          f32, // the throttle never closes past this share of pedal
	throttle_area:         f32, // m2, fully open
	throttle_flow:         f32, // scales the throttle area against the air a cylinder asks for
	// how full a cylinder gets by how well the throttle keeps up, over 0 to 2
	throttle_fill:         [17]f32,
	rev_limit:             f32, // rad/s, where the control unit starts cutting cylinders
	inertia:               f32, // kg m2 of the crank, which the drivetrain turns
	backward_friction:     f32, // N m per rad/s turning backwards
	block:                 Engine_Block,
	cooling:               Cooling,
	lubrication:           Lubrication,
	turbo:                 Maybe(Turbo),
}

Cylinder :: struct {
	work:          f32, // J done this cycle up to the crank's angle
	charge:        f32, // Pa
	back_pressure: f32, // Pa
	air:           f32, // kg drawn this cycle
	burn:          Maybe([Burn_Kind]f32), // weights when it fired; nil when it only pumps
	damage:        f32, // 0 to 1, cracks from pressure the block could not hold
}

Engine_State :: struct {
	crank_angle:    f32, // 0 to CYCLE
	speed:          f32, // rad/s, as last given
	smoothed_speed: f32,
	cylinders:      [CYLINDERS]Cylinder,
	random:            u32,
	block_temperature: f32, // K
	jacket:            Coolant, // in the engine
	radiator:          Coolant,
	oil:               f32, // share of a full sump
	turbo:             Maybe(Turbo_State), // with the engine's turbo
}

Engine_Controls :: struct {
	pedal:    f32, // 0 to 1
	ignition: bool,
	fire:     [CYLINDERS]bool, // the control unit cuts cylinders to limit the revs
}

// the damage unit's view of the engine; leaks and holes run 0 to 1
Cylinder_Health :: struct {
	spark:    bool,
	oil_leak: f32,
}

Engine_Health :: struct {
	cylinders:       [CYLINDERS]Cylinder_Health,
	intake_leak:     f32, // boost lost through a damaged intake
	turbo_oil_leak:  f32,
	oil_line_leak:   f32,
	oil_pump:        f32, // 1 sound, 0 broken
	radiator_hole:   f32,
	coolant_flows:   bool, // the coolant circuit is whole
	cylinders_break: bool, // the game's damage setting lets cylinders crack
}

// An engine at rest at a crank angle: pumping only, the cylinders full of still air.
rest_engine :: proc(engine: Engine, crank_angle: f32, random_seed: u32) -> Engine_State {
	state := Engine_State {
		crank_angle = cycle_angle(crank_angle),
		random      = random_seed,
	}
	for &cylinder, index in state.cylinders {
		cylinder = {
			charge        = ATMOSPHERE,
			back_pressure = BACK_PRESSURE_SHARE * ATMOSPHERE,
		}
		cylinder.work = cylinder_work(engine, cylinder, cycle_angle(state.crank_angle + cylinder_phase(index)))
	}
	rest_engine_health(engine, &state)
	if turbo, turbocharged := engine.turbo.?; turbocharged do state.turbo = rest_turbo(turbo)
	return state
}

// Integrates one cylinder's gas over a cycle: intake at charge pressure, polytropic compression and expansion
// with the burn's heat, then the exhaust stroke, which the back pressure covers.
build_work_table :: proc(geometry: Cylinder_Geometry) -> Work_Table {
	table: Work_Table
	substeps :: 32
	step := f64(CYCLE) / f64(CRANK_POSITIONS * substeps)
	clearance := 1 / (f64(geometry.compression) - 1)
	displacement := f64(geometry.displacement)

	columns: [len(Burn_Kind) + 1]Maybe(Burn)
	for kind in Burn_Kind do columns[int(kind)] = geometry.burns[kind]
	for burn, column in columns {
		work, pressure: f64 = 0, 1
		for position in 1 ..= CRANK_POSITIONS {
			for substep in 0 ..< substeps {
				angle := f64((position - 1) * substeps + substep) * step
				next := angle + step
				volume := swept_share(angle, geometry.rod_ratio) + clearance
				next_volume := swept_share(next, geometry.rod_ratio) + clearance
				switch {
				case next <= math.PI:
					pressure = 1
				case angle >= 3 * math.PI:
					pressure = 0
				case:
					exponent := f64(next_volume < volume ? geometry.compression_exponent : geometry.expansion_exponent)
					heat: f64
					if burn, burning := burn.?; burning {
						heat = f64(burn.heat) * (burned_share(burn, next) - burned_share(burn, angle))
					}
					pressure = pressure * math.pow(volume / next_volume, exponent) + (exponent - 1) * heat / ((volume + next_volume) / 2)
				}
				work += pressure * (next_volume - volume)
			}
			row := &table[position]
			if column < len(Burn_Kind) do row.burns[Burn_Kind(column)] = f32(work * displacement)
			else do row.motoring = f32(work * displacement)
		}
	}
	for &row, position in table {
		angle := f64(position) * f64(CYCLE) / CRANK_POSITIONS
		swept := swept_share(angle, geometry.rod_ratio)
		row.crankcase = f32(-swept * displacement)
		row.exhaust = angle > 3 * math.PI ? f32(-(1 - swept) * displacement) : 0
	}
	return table
}

// share of the displacement swept at a crank angle, from top dead centre, for a slider crank
swept_share :: proc(angle: f64, rod_ratio: f32) -> f64 {
	lever := f64(rod_ratio) * math.sin(angle)
	return ((1 - math.cos(angle)) + (1 - math.sqrt(1 - lever * lever)) / f64(rod_ratio)) / 2
}

// share of a burn's heat released by a crank angle; top dead centre of the power stroke is 2 pi
burned_share :: proc(burn: Burn, angle: f64) -> f64 {
	since := angle - (2 * math.PI + f64(burn.ignition))
	if since <= 0 do return 0
	return 1 - math.exp(-5 * math.pow(since / f64(burn.duration), f64(burn.shape) + 1))
}

// J a cylinder has done by an angle of its cycle
cylinder_work :: proc(engine: Engine, cylinder: Cylinder, angle: f32) -> f32 {
	position := clamp(angle, 0, CYCLE) * (CRANK_POSITIONS / CYCLE)
	row := min(int(position), CRANK_POSITIONS - 1)
	fraction := position - f32(row)
	return (1 - fraction) * row_work(engine.work[row], cylinder) + fraction * row_work(engine.work[row + 1], cylinder)
}

// N m a cylinder gives at an angle of its cycle while the crank stands
cylinder_torque :: proc(engine: Engine, cylinder: Cylinder, angle: f32) -> f32 {
	row := min(int(clamp(angle, 0, CYCLE) * (CRANK_POSITIONS / CYCLE)), CRANK_POSITIONS - 1)
	return (row_work(engine.work[row + 1], cylinder) - row_work(engine.work[row], cylinder)) * (CRANK_POSITIONS / CYCLE)
}

row_work :: proc(row: Work_Row, cylinder: Cylinder) -> f32 {
	gas := row.motoring
	if weights, fired := cylinder.burn.?; fired {
		gas = 0
		for kind in Burn_Kind do gas += weights[kind] * row.burns[kind]
	}
	return gas * cylinder.charge + row.crankcase * CRANKCASE_PRESSURE + row.exhaust * cylinder.back_pressure
}

// the crank angle at which a cylinder's cycle starts; they fire evenly spaced
cylinder_phase :: proc(cylinder: int) -> f32 {
	return f32(cylinder) * CYCLE / CYLINDERS
}

// One step of the engine at the crank speed the drivetrain gives, with airflow in m/s through the radiator.
// Returns the torque on the crank in N m.
turn_engine :: proc(
	engine: Engine,
	state: ^Engine_State,
	controls: Engine_Controls,
	health: Engine_Health,
	speed: f32,
	airflow: f32,
	step: f32,
) -> f32 {
	state.speed = clamp(speed, -MAX_ENGINE_SPEED, MAX_ENGINE_SPEED)
	state.smoothed_speed = 0.3 * state.speed + 0.7 * state.smoothed_speed
	if turbo_state, turbocharged := &state.turbo.?; turbocharged {
		spin_turbo(engine.turbo.?, turbo_state, state.speed, health.intake_leak, step)
	}
	// The original pumped oil every 20th step and cooled every 10th, after the friction had read last time's
	// flows; here both run every step, the oil before the friction.
	flow := pump_oil(engine.lubrication, state, health, engine.turbo != nil, step)
	torque, heat := turn_crank(engine, state, controls, health, step)
	friction := engine_friction(engine, state^, flow)
	torque -= math.sign(state.speed) * friction
	// the original only counted friction heat above 100 rad/s
	heat += friction * abs(state.speed) * step
	cool_engine(engine.cooling, engine.block, state, health, heat, airflow, step)
	return torque
}

// Returns the gas torque on the crank in N m and the heat the burns gave the block in J.
turn_crank :: proc(
	engine: Engine,
	state: ^Engine_State,
	controls: Engine_Controls,
	health: Engine_Health,
	step: f32,
) -> (
	torque: f32,
	heat: f32,
) {
	swept := state.speed * step
	if swept == 0 {
		for cylinder, index in state.cylinders {
			torque += cylinder_torque(engine, cylinder, cycle_angle(state.crank_angle + cylinder_phase(index)))
		}
		return torque, 0
	}

	// Work is tracked the same way turning either way, so a crank rocking back and forth does no net work.
	// The original kept no work while the crank stood or turned back, and counted that stretch again on the way
	// forward.
	work: f32
	for &cylinder, index in state.cylinders {
		angle := cycle_angle(state.crank_angle + cylinder_phase(index)) + swept
		for angle >= CYCLE {
			work += cylinder_work(engine, cylinder, CYCLE) - cylinder.work
			may_fire := controls.ignition && controls.fire[index] && health.cylinders[index].spark
			heat += start_cycle(engine, state, &cylinder, controls.pedal, may_fire, health.cylinders_break)
			cylinder.work = 0
			angle -= CYCLE
		}
		for angle < 0 {
			work += cylinder_work(engine, cylinder, 0) - cylinder.work
			cylinder.work = cylinder_work(engine, cylinder, CYCLE)
			angle += CYCLE
		}
		reached := cylinder_work(engine, cylinder, angle)
		work += reached - cylinder.work
		cylinder.work = reached
	}
	state.crank_angle = cycle_angle(state.crank_angle + swept)
	return work / swept, heat
}

cycle_angle :: proc(angle: f32) -> f32 {
	wrapped := math.mod(angle, CYCLE)
	return wrapped < 0 ? wrapped + CYCLE : wrapped
}

// Fills a cylinder for its next cycle and decides whether it fires. Returns the heat the burn gives the block in J.
start_cycle :: proc(engine: Engine, state: ^Engine_State, cylinder: ^Cylinder, pedal: f32, may_fire: bool, breakable: bool) -> f32 {
	intake_pressure, intake_temperature: f32 = ATMOSPHERE, AMBIENT_AIR_TEMPERATURE
	cylinder.back_pressure = BACK_PRESSURE_SHARE * ATMOSPHERE
	turbo_state, turbocharged := &state.turbo.?
	if turbocharged {
		// Last cycle's gas goes to the exhaust whether or not it fired, so a cut cylinder keeps the turbo spinning
		// as if its fuel lit in the exhaust. None before the first fill: the original started each cylinder with
		// 0.01 kg at 0 Pa, which chilled the exhaust to about 150 K.
		if cylinder.air > 0 {
			spent := Gas {
				mass     = cylinder.air,
				pressure = SPENT_CHARGE_PRESSURE * cylinder.charge,
				volume   = engine.geometry.displacement,
			}
			spent.temperature = gas_temperature(spent, AIR_GAS_CONSTANT)
			merge_gas(&turbo_state.exhaust, spent, AIR_GAS_CONSTANT)
		}
		cylinder.back_pressure = BACK_PRESSURE_SHARE * turbo_state.exhaust.pressure
		intake_pressure, intake_temperature = turbo_state.intake.pressure, turbo_state.intake.temperature
	}

	opening := 1 - math.cos(clamp(pedal, engine.idle_opening, 1) * math.PI / 2)
	efficiency := sample_curve(engine.speed_axis, engine.volumetric_efficiency, state.speed)
	fill: f32 = 1
	// the original tested the speed but divided by the smoothed speed; both use the smoothed one here
	if abs(state.smoothed_speed) > 0.01 && efficiency > 0.001 {
		keeping_up :=
			engine.throttle_flow / abs(state.smoothed_speed) * engine.throttle_area * opening *
			math.sqrt(AIR_GAS_CONSTANT * intake_temperature) / (engine.geometry.displacement * efficiency)
		fill = sample_curve(FILL_AXIS, engine.throttle_fill, keeping_up)
	}
	cylinder.charge = intake_pressure * fill * efficiency
	density := intake_pressure / (AIR_GAS_CONSTANT * intake_temperature)
	cylinder.air = math.pow(fill * efficiency, 1 / ADIABATIC_INDEX) * engine.geometry.displacement * density
	if turbocharged {
		remove_gas(&turbo_state.intake, cylinder.air, AIR_GAS_CONSTANT)
		turbo_state.throttle_pressure = intake_pressure * fill
	}

	misfire := 1 - 0.995 * clamp((cylinder.charge - 500) / 4300, 0, 1) + square(cylinder.damage / CYLINDER_BROKEN)
	fires := may_fire && state.smoothed_speed > FIRING_SPEED && next_random(&state.random) > misfire
	cylinder.burn = nil
	heat: f32
	if fires {
		cylinder.burn = burn_weights(BURN_QUALITY)
		heat = FUEL_PER_AIR * cylinder.air * BLOCK_HEAT_PER_FUEL
	}
	if breakable do crack_cylinder(engine.block, cylinder, state.block_temperature, &state.random)
	return heat
}

@(rodata)
FILL_AXIS := [17]f32{0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1, 1.125, 1.25, 1.375, 1.5, 1.625, 1.75, 1.875, 2}

// quality 1 burns fast, 0.5 slow, 0 late, blending between
burn_weights :: proc(quality: f32) -> [Burn_Kind]f32 {
	doubled := 2 * quality
	if quality > 0.5 do return {.Fast = doubled - 1, .Slow = 2 - doubled, .Late = 0}
	return {.Fast = 0, .Slow = doubled, .Late = 1 - doubled}
}

square :: proc(value: f32) -> f32 {
	return value * value
}
