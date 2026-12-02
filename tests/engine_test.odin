package tests

import "core:math"
import "core:testing"
import sim "../sim"

RPM :: math.PI / 30

// the shipped engine: 2 litres in four cylinders, the default volumetric efficiency, no turbo
GEOMETRY :: sim.Cylinder_Geometry {
	displacement = 0.0005,
	rod_ratio = 0.3,
	compression = 8.0,
	compression_exponent = 1.336,
	expansion_exponent = 1.343,
	burns = {
		.Fast = {heat = 25.3, ignition = -15.3 * math.RAD_PER_DEG, duration = 85 * math.RAD_PER_DEG, shape = 0.24},
		.Slow = {heat = 21.9, ignition = -5.0 * math.RAD_PER_DEG, duration = 81 * math.RAD_PER_DEG, shape = 1.7},
		.Late = {heat = 22.4, ignition = -0.3 * math.RAD_PER_DEG, duration = 120 * math.RAD_PER_DEG, shape = 3.3},
	},
}

test_engine :: proc() -> sim.Engine {
	engine := sim.Engine {
		geometry = GEOMETRY,
		volumetric_efficiency = {0.1, 0.6, 0.7, 0.84, 0.91, 0.94, 0.995, 1, 0.993, 0.985, 0.98, 0.95, 0.9, 0.8, 0.5, 0},
		idle_opening = 0.19,
		throttle_area = 0.0017,
		throttle_flow = 3.5,
		throttle_fill = {0.0001, 0.001, 0.005, 0.02, 0.1, 0.2, 0.35, 0.5, 0.7, 0.9, 0.95, 0.98, 0.99, 0.993, 0.995, 0.999, 1},
	}
	rpm := [16]f32{0, 400, 1250, 1875, 2500, 3125, 3750, 4375, 5000, 5625, 6250, 6875, 7500, 8125, 8750, 9375}
	for value, index in rpm do engine.speed_axis[index] = value * RPM
	engine.work = sim.build_work_table(GEOMETRY)
	return engine
}

HEALTHY :: [sim.CYLINDERS]sim.Cylinder_Health{{spark = true}, {spark = true}, {spark = true}, {spark = true}}
RUNNING :: sim.Engine_Controls {
	pedal    = 1,
	ignition = true,
	fire     = {true, true, true, true},
}

// mean crank torque over whole cycles at a held speed, after the cylinders have filled at it
mean_torque :: proc(engine: sim.Engine, controls: sim.Engine_Controls, speed: f32) -> f32 {
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< 2000 do sim.turn_engine(engine, &state, controls, HEALTHY, speed, STEP)
	work, angle: f32
	for angle < 20 * sim.CYCLE {
		work += sim.turn_engine(engine, &state, controls, HEALTHY, speed, STEP) * speed * STEP
		angle += speed * STEP
	}
	return work / angle
}

@(test)
work_table_keeps_the_original_cycle :: proc(test: ^testing.T) {
	engine := test_engine()
	start, end := engine.work[0], engine.work[sim.CRANK_POSITIONS]
	testing.expect_value(test, start, sim.Work_Row{})
	// the intake stroke draws in one displacement at charge pressure
	testing.expect(test, abs(engine.work[64].burns[.Fast] - 0.0005) < 1e-6)
	testing.expect(test, abs(engine.work[64].crankcase + 0.0005) < 1e-6)
	testing.expect(test, abs(engine.work[128].crankcase) < 1e-6)
	testing.expect(test, abs(end.exhaust + 0.0005) < 1e-6)
	// the original's table gave 632.4 J per bar of charge over a fired cycle
	fired := 0.9 * end.burns[.Fast] + 0.1 * end.burns[.Slow]
	testing.expect(test, abs(fired * 1e5 - 632.4) < 6)
	// with nothing burnt the compression comes back on the way down, less a little loss
	testing.expect(test, end.motoring > 0.00047 && end.motoring < 0.0005)
}

@(test)
full_throttle_torque_curve :: proc(test: ^testing.T) {
	engine := test_engine()
	at_4500 := mean_torque(engine, RUNNING, 4500 * RPM)
	at_8500 := mean_torque(engine, RUNNING, 8500 * RPM)
	testing.expectf(test, at_4500 > 170 && at_4500 < 200, "4500 rpm: %v N m", at_4500)
	testing.expectf(test, at_8500 > 90 && at_8500 < at_4500, "8500 rpm: %v N m", at_8500)
}

@(test)
closed_throttle_brakes :: proc(test: ^testing.T) {
	engine := test_engine()
	lifted := RUNNING
	lifted.pedal = 0
	torque := mean_torque(engine, lifted, 4500 * RPM)
	testing.expectf(test, torque < 0, "closed at 4500 rpm: %v N m", torque)
	testing.expect(test, torque < mean_torque(engine, RUNNING, 4500 * RPM))
}

@(test)
cut_cylinders_only_pump :: proc(test: ^testing.T) {
	engine := test_engine()
	cut := RUNNING
	cut.fire = {false, false, false, false}
	torque := mean_torque(engine, cut, 4500 * RPM)
	testing.expectf(test, torque < 0, "all cut: %v N m", torque)
	no_ignition := RUNNING
	no_ignition.ignition = false
	testing.expect(test, abs(mean_torque(engine, no_ignition, 4500 * RPM) - torque) < 1e-3)
}

@(test)
nothing_fires_below_the_firing_speed :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	for _ in 0 ..< 4000 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 60, STEP)
	for cylinder in state.cylinders do testing.expect(test, cylinder.burn == nil)
}

@(test)
rocking_crank_does_no_work :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	for _ in 0 ..< 10 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 30, STEP)
	work: f32
	for swing in 0 ..< 40 {
		speed: f32 = swing % 2 == 0 ? -20 : 20
		for _ in 0 ..< 10 do work += sim.turn_engine(engine, &state, RUNNING, HEALTHY, speed, STEP) * speed * STEP
	}
	testing.expectf(test, abs(work) < 1e-3, "net work %v J", work)
}

@(test)
standing_torque_meets_turning_torque :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 1.5 * math.PI, 1)
	standing := state
	still := sim.turn_engine(engine, &standing, RUNNING, HEALTHY, 0, STEP)
	creeping := sim.turn_engine(engine, &state, RUNNING, HEALTHY, 1, STEP)
	testing.expectf(test, abs(still - creeping) < 0.01 * abs(still) + 0.01, "standing %v, creeping %v", still, creeping)
	testing.expect(test, still != 0)
}

@(test)
long_step_stays_in_the_cycle :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	torque := sim.turn_engine(engine, &state, RUNNING, HEALTHY, sim.MAX_ENGINE_SPEED, 0.05)
	testing.expect(test, !math.is_nan(torque) && !math.is_inf(torque))
	testing.expect(test, state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
	torque = sim.turn_engine(engine, &state, RUNNING, HEALTHY, -sim.MAX_ENGINE_SPEED, 0.05)
	testing.expect(test, !math.is_nan(torque) && state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
}
