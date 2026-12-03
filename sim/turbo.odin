package sim

import "core:math"

// An exhaust driven compressor. The cylinders draw from the intake gas and blow into the exhaust gas; the turbine
// takes energy from the exhaust on its way out, the compressor puts it into the intake air. Lag is the shaft's
// inertia against that balance; there is no separate lag model.

TURBO_POINTS :: 7

// a point of a machine's map at one shaft speed
Turbo_Point :: struct {
	ratio:      f32, // pressure over the atmosphere
	flow:       f32, // kg/s
	efficiency: f32,
}

Turbo_Line :: struct {
	speed:  f32, // shaft rad/s
	points: [TURBO_POINTS]Turbo_Point, // compressor ratios fall along a line, turbine ratios rise
}

Turbo :: struct {
	compressor:        [10]Turbo_Line,
	turbine:           [3]Turbo_Line,
	inertia:           f32, // shaft, kg m2
	friction:          f32, // shaft power lost per (rad/s)^2
	manifold_volume:   f32, // m3, the intake and the exhaust each
	boost_speed_axis:  [16]f32, // engine rad/s
	boost_limit:       [16]f32, // Pa, the wastegate holds the intake near it
	blow_off_start:    f32, // Pa of drop across the throttle where the blow-off valve starts to open
	blow_off_full:     f32, // Pa of drop where it is fully open
	blow_off_opening:  f32, // fully open
	wastegate_opening: f32, // fully open
	leak_opening:      f32, // a fully damaged intake
}

Turbo_State :: struct {
	speed:             f32, // shaft rad/s
	intake:            Gas,
	exhaust:           Gas,
	throttle_pressure: f32, // Pa past the throttle at the last cylinder fill
	turbine_flow:      f32, // kg/s through the turbine last step
}

// valve flow in kg/s per Pa over the atmosphere and unit of opening
VALVE_FLOW :: 0.05
// the wastegate opens from this far below the boost limit and is fully open this far above it
WASTEGATE_OPENS_BELOW :: 10000.0 // Pa
WASTEGATE_FULL_ABOVE :: 20000.0 // Pa
MAX_TURBO_SPEED :: 20943.951 // rad/s, 200000 rpm
// The original's heat capacity for the air through both machines, about 100 times a real one (1005 J/(kg K)).
// The maps' flows were tuned against it, so it stays.
TURBO_HEAT_CAPACITY :: 1e5
// the turbine asks for this share of last step's flow and the rest from its map
TURBINE_FLOW_CARRY :: 0.01
// below its first map point the turbine passes no new flow and works at this efficiency
IDLE_TURBINE_EFFICIENCY :: 0.5
// Both manifolds start a little over the atmosphere, so the exhaust can start the turbine.
REST_MANIFOLD_PRESSURE :: 110300.0 // Pa

// Temperature over pressure exponent of an adiabatic compression. The original used 1/4 (two square roots)
// where air's is 0.286; the gas helpers already use air's index, so the machines do too.
ISENTROPIC_EXPONENT :: (ADIABATIC_INDEX - 1) / ADIABATIC_INDEX

rest_turbo :: proc(turbo: Turbo) -> Turbo_State {
	gas := Gas {
		temperature = AMBIENT_AIR_TEMPERATURE,
		pressure    = REST_MANIFOLD_PRESSURE,
		volume      = turbo.manifold_volume,
	}
	gas.mass = gas.pressure * gas.volume / (AIR_GAS_CONSTANT * gas.temperature)
	return {intake = gas, exhaust = gas, throttle_pressure = REST_MANIFOLD_PRESSURE}
}

// One step of the valves and the shaft, before the cylinders draw and blow.
spin_turbo :: proc(turbo: Turbo, state: ^Turbo_State, engine_speed: f32, intake_leak: f32, step: f32) {
	energy := 0.5 * turbo.inertia * square(state.speed)

	// The blow-off valve opens when the throttle shuts on boost, the leak with intake damage.
	boost := state.intake.pressure - ATMOSPHERE
	if boost > 0 {
		drop := state.intake.pressure - state.throttle_pressure
		blow_off := turbo.blow_off_opening * clamp((drop - turbo.blow_off_start) / (turbo.blow_off_full - turbo.blow_off_start), 0, 1)
		opening := blow_off + turbo.leak_opening * intake_leak
		vent_gas(&state.intake, opening * boost * VALVE_FLOW * step, ATMOSPHERE, AIR_GAS_CONSTANT)
	}

	// The wastegate lets exhaust past the turbine as the intake nears the boost limit.
	limit := sample_curve(turbo.boost_speed_axis, turbo.boost_limit, engine_speed)
	opens := limit - WASTEGATE_OPENS_BELOW
	share := clamp((state.intake.pressure - opens) / (limit + WASTEGATE_FULL_ABOVE - opens), 0, 1)
	if back := state.exhaust.pressure - ATMOSPHERE; back > 0 {
		vent_gas(&state.exhaust, turbo.wastegate_opening * share * back * VALVE_FLOW * step, ATMOSPHERE, AIR_GAS_CONSTANT)
	}

	energy += compress(blend_lines(turbo.compressor, state.speed), &state.intake, step)
	energy += expand(blend_lines(turbo.turbine, state.speed), state, step)
	energy -= turbo.friction * square(state.speed) * step
	state.speed = energy > 0 ? min(math.sqrt(2 * energy / turbo.inertia), MAX_TURBO_SPEED) : 0
}

// Pushes ambient air into the intake. Returns the shaft energy it took, negative.
// A stalled compressor delivers nothing but still takes work at its surge flow: the original's model of surge,
// which brakes the shaft when the throttle shuts on boost.
compress :: proc(points: [TURBO_POINTS]Turbo_Point, intake: ^Gas, step: f32) -> f32 {
	ratio := intake.pressure / ATMOSPHERE
	point, stalled := compressor_point(points, ratio)
	outlet := compressor_outlet(ratio, point.efficiency)
	work: f32
	if ratio > 1 do work = TURBO_HEAT_CAPACITY * (AMBIENT_AIR_TEMPERATURE - outlet) * point.flow * step
	if !stalled {
		parcel := Gas {
			mass        = point.flow * step,
			temperature = outlet,
			pressure    = intake.pressure,
		}
		parcel.volume = gas_volume(parcel, AIR_GAS_CONSTANT)
		merge_gas(intake, parcel, AIR_GAS_CONSTANT)
	}
	return work
}

// K of the air a compressor delivers; below the atmosphere it only expands
compressor_outlet :: proc(ratio: f32, efficiency: f32) -> f32 {
	rise := math.pow(ratio, ISENTROPIC_EXPONENT)
	if ratio <= 1 do return rise * AMBIENT_AIR_TEMPERATURE
	return ((rise - 1) / efficiency + 1) * AMBIENT_AIR_TEMPERATURE
}

// Lets exhaust out through the turbine. Returns the shaft energy it gave.
expand :: proc(points: [TURBO_POINTS]Turbo_Point, state: ^Turbo_State, step: f32) -> f32 {
	ratio := state.exhaust.pressure / ATMOSPHERE
	point := turbine_point(points, ratio)
	before := state.exhaust.temperature
	outlet := before
	if ratio > 1 do outlet = before * math.pow(1 / ratio, ISENTROPIC_EXPONENT)
	asked := (TURBINE_FLOW_CARRY * state.turbine_flow + (1 - TURBINE_FLOW_CARRY) * point.flow) * step
	moved := vent_gas(&state.exhaust, asked, ATMOSPHERE, AIR_GAS_CONSTANT)
	state.turbine_flow = moved / step
	mean := (before + state.exhaust.temperature) / 2
	return TURBO_HEAT_CAPACITY * (mean - outlet) * moved * point.efficiency
}

// the map at a shaft speed, blended from the two lines around it; flat past the first and last line
blend_lines :: proc(lines: [$Count]Turbo_Line, speed: f32) -> [TURBO_POINTS]Turbo_Point where Count >= 2 {
	upper := Count - 1
	for index in 1 ..< Count - 1 {
		if speed <= lines[index].speed {
			upper = index
			break
		}
	}
	lower := lines[upper - 1]
	share := clamp((speed - lower.speed) / (lines[upper].speed - lower.speed), 0, 1)
	blended: [TURBO_POINTS]Turbo_Point
	for &point, index in blended {
		point = between_points(lower.points[index], lines[upper].points[index], share)
	}
	return blended
}

// Along a compressor line the ratio falls as the flow rises. Above the first point's ratio it is stalled;
// below the last it gives the last point.
compressor_point :: proc(points: [TURBO_POINTS]Turbo_Point, ratio: f32) -> (point: Turbo_Point, stalled: bool) {
	if ratio >= points[0].ratio do return points[0], true
	for index in 1 ..< TURBO_POINTS - 1 {
		if points[index].ratio <= ratio do return along_points(points[index - 1], points[index], ratio), false
	}
	return along_points(points[TURBO_POINTS - 2], points[TURBO_POINTS - 1], ratio), false
}

// Along a turbine line the ratio rises with the flow. Up to the first point's ratio nothing new flows;
// above the last it gives the last point.
turbine_point :: proc(points: [TURBO_POINTS]Turbo_Point, ratio: f32) -> Turbo_Point {
	if ratio <= points[0].ratio do return {ratio = ratio, efficiency = IDLE_TURBINE_EFFICIENCY}
	for index in 1 ..< TURBO_POINTS - 1 {
		if ratio <= points[index].ratio do return along_points(points[index - 1], points[index], ratio)
	}
	return along_points(points[TURBO_POINTS - 2], points[TURBO_POINTS - 1], ratio)
}

along_points :: proc(from, to: Turbo_Point, ratio: f32) -> Turbo_Point {
	return between_points(from, to, clamp((ratio - from.ratio) / (to.ratio - from.ratio), 0, 1))
}

between_points :: proc(from, to: Turbo_Point, share: f32) -> Turbo_Point {
	return {
		ratio = from.ratio + (to.ratio - from.ratio) * share,
		flow = from.flow + (to.flow - from.flow) * share,
		efficiency = from.efficiency + (to.efficiency - from.efficiency) * share,
	}
}
