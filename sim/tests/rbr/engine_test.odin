package tests

import "core:math"
import "core:testing"
import sim "../../rbr"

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
		backward_friction = 20,
		block = {
			mass = 20,
			heat_capacity = 450,
			strength = 405200,
			hot_strength = 60780,
			strong_below = 400,
			weak_above = 600,
			seize_temperature = 675,
			seize_friction = 2,
		},
		cooling = {
			block_to_coolant = 120,
			jacket = 1.5,
			radiator = 7,
			radiator_start = 5.2,
			radiator_full = 6,
			radiator_dry = 0.5,
			radiator_standing = 75,
			radiator_per_speed = 30,
			circulation = 2,
			thermostat = 353,
		},
		lubrication = {
			pump = 0.0002,
			sound_branch = 9e6,
			leaking_branch = 5e5,
			capacity = 3,
			starved_share = 0.15,
			starved_friction = 30,
		},
	}
	rpm := [16]f32{0, 400, 1250, 1875, 2500, 3125, 3750, 4375, 5000, 5625, 6250, 6875, 7500, 8125, 8750, 9375}
	for value, index in rpm do engine.speed_axis[index] = value * RPM
	engine.work = sim.build_work_table(GEOMETRY)
	return engine
}

HEALTHY :: sim.Engine_Health {
	cylinders     = {{spark = true}, {spark = true}, {spark = true}, {spark = true}},
	oil_pump      = 1,
	coolant_flows = true,
}
RUNNING :: sim.Engine_Controls {
	pedal    = 1,
	ignition = true,
	fire     = {true, true, true, true},
}

// mean crank torque over whole cycles at a held speed, after the cylinders have filled at it
mean_torque :: proc(engine: sim.Engine, controls: sim.Engine_Controls, speed: f32) -> f32 {
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< 2000 do sim.turn_engine(engine, &state, controls, HEALTHY, speed, 0, STEP)
	work, angle: f32
	for angle < 20 * sim.CYCLE {
		work += sim.turn_engine(engine, &state, controls, HEALTHY, speed, 0, STEP) * speed * STEP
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
	for _ in 0 ..< 4000 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 60, 0, STEP)
	for cylinder in state.cylinders do testing.expect(test, cylinder.burn == nil)
}

@(test)
rocking_crank_does_no_work :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	for _ in 0 ..< 10 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 30, 0, STEP)
	work: f32
	for swing in 0 ..< 40 {
		state.speed = swing % 2 == 0 ? -20 : 20
		for _ in 0 ..< 10 {
			torque, _ := sim.turn_crank(engine, &state, RUNNING, HEALTHY, STEP)
			work += torque * state.speed * STEP
		}
	}
	// the gas alone; friction takes its share either way
	testing.expectf(test, abs(work) < 1e-3, "net gas work %v J", work)
}

@(test)
standing_torque_meets_turning_torque :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 1.5 * math.PI, 1)
	standing := state
	still := sim.turn_engine(engine, &standing, RUNNING, HEALTHY, 0, 0, STEP)
	creeping := sim.turn_engine(engine, &state, RUNNING, HEALTHY, 1, 0, STEP)
	testing.expectf(test, abs(still - creeping) < 0.01 * abs(still) + 0.01, "standing %v, creeping %v", still, creeping)
	testing.expect(test, still != 0)
}

@(test)
long_step_stays_in_the_cycle :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	torque := sim.turn_engine(engine, &state, RUNNING, HEALTHY, sim.MAX_ENGINE_SPEED, 0, 0.05)
	testing.expect(test, !math.is_nan(torque) && !math.is_inf(torque))
	testing.expect(test, state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
	torque = sim.turn_engine(engine, &state, RUNNING, HEALTHY, -sim.MAX_ENGINE_SPEED, 0, 0.05)
	testing.expect(test, !math.is_nan(torque) && state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
}

// the shipped turbo; the maps are the original's
TEST_TURBO :: sim.Turbo {
	compressor = {
		{speed = 0.0, points = {{1, 0, 0.5}, {0.980000019, 0.0362039991, 0.5}, {0.959999979, 0.0565687492, 0.5}, {0.930000007, 0.0746707469, 0.5}, {0.899999976, 0.0905099958, 0.5}, {0.699999988, 0.167443499, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 2617.9939, points = {{1.15999997, 0.0181019995, 0.600000024}, {1.13999999, 0.052043248, 0.680000007}, {1.10000002, 0.0746707469, 0.74000001}, {1.04999995, 0.101823747, 0.680000007}, {1, 0.119925752, 0.5}, {0.75999999, 0.181019992, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 5235.98779, points = {{1.27999997, 0.0271530002, 0.649999976}, {1.25999999, 0.0678824931, 0.699999988}, {1.23000002, 0.0950354934, 0.75999999}, {1.14999998, 0.124451242, 0.699999988}, {1.09000003, 0.147078738, 0.5}, {0.829999983, 0.190070987, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 7853.98193, points = {{1.48000002, 0.0384667479, 0.680000007}, {1.45000005, 0.0814589933, 0.699999988}, {1.38999999, 0.119925752, 0.75999999}, {1.27999997, 0.158392489, 0.699999988}, {1.19000006, 0.17875725, 0.5}, {0.920000017, 0.205910251, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 10471.9756, points = {{1.64999998, 0.0452549979, 0.680000007}, {1.63999999, 0.0972982496, 0.699999988}, {1.57000005, 0.142553255, 0.75}, {1.40999997, 0.183282748, 0.699999988}, {1.29999995, 0.203647494, 0.5}, {1.10000002, 0.219486728, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 11519.1738, points = {{1.85000002, 0.052043248, 0.670000017}, {1.83000004, 0.11540024, 0.699999988}, {1.71000004, 0.160655245, 0.75}, {1.52999997, 0.196859241, 0.699999988}, {1.39999998, 0.210435748, 0.5}, {1.20000005, 0.224012226, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 12356.9316, points = {{2.02999997, 0.0610942468, 0.670000017}, {2.01999998, 0.133502245, 0.689999998}, {1.91999996, 0.181019992, 0.74000001}, {1.73000002, 0.210435748, 0.689999998}, {1.58000004, 0.221749499, 0.5}, {1.25, 0.225143611, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 13089.9697, points = {{2.23000002, 0.0791962445, 0.660000026}, {2.20000005, 0.151604235, 0.670000017}, {2.07999992, 0.187808245, 0.730000019}, {1.85000002, 0.219486728, 0.649999976}, {1.64999998, 0.224012226, 0.5}, {1.35000002, 0.225143611, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 13823.0078, points = {{2.41000009, 0.101823747, 0.620000005}, {2.38000011, 0.171968997, 0.639999986}, {2.28999996, 0.199121997, 0.720000029}, {2.07999992, 0.221749499, 0.620000005}, {1.70000005, 0.224917337, 0.5}, {1.45000005, 0.225596175, 0.5}, {0, 0.226274997, 0.5}}},
		{speed = 14660.7666, points = {{2.8499999, 0.194596499, 0.5}, {2.82999992, 0.199121997, 0.550000012}, {2.79999995, 0.208172992, 0.600000024}, {2.3900001, 0.224012226, 0.550000012}, {1.79999995, 0.225143611, 0.5}, {1.54999995, 0.225822434, 0.5}, {0, 0.226274997, 0.5}}},
	},
	turbine = {
		{speed = 0.0, points = {{1, 0, 0.699999988}, {1.04999995, 0.0360000022, 0.699999988}, {1.29999995, 0.0720000044, 0.699999988}, {1.85000002, 0.0899999961, 0.699999988}, {2.6500001, 0.107999995, 0.699999988}, {3.70000005, 0.117600001, 0.699999988}, {5, 0.119999997, 0.699999988}}},
		{speed = 4822.34473, points = {{1.29999995, 0, 0.699999988}, {1.35000002, 0.0360000022, 0.699999988}, {1.60000002, 0.0720000044, 0.699999988}, {2.1500001, 0.0899999961, 0.699999988}, {2.95000005, 0.107999995, 0.699999988}, {4.05000019, 0.117600001, 0.699999988}, {5, 0.119999997, 0.699999988}}},
		{speed = 15707.9639, points = {{1.5, 0, 0.699999988}, {1.54999995, 0.0360000022, 0.699999988}, {1.79999995, 0.0720000044, 0.699999988}, {2.3499999, 0.0899999961, 0.699999988}, {3.1500001, 0.107999995, 0.699999988}, {4.25, 0.117600001, 0.699999988}, {5, 0.119999997, 0.699999988}}},
	},
	boost_speed_axis = {52.3598785, 104.719757, 157.079636, 209.439514, 261.799408, 314.159271, 366.519165, 418.879028, 471.238922, 523.598816, 575.958679, 628.318542, 680.678406, 733.03833, 785.398193, 837.758057},
	boost_limit = {285000, 285000, 285000, 285000, 285000, 285000, 285000, 285000, 275000, 250000, 225000, 209999.984, 180000, 169000, 162500, 156500},
	inertia = 0.00104,
	friction = 0.0005,
	manifold_volume = 0.03,
	blow_off_start = 20000,
	blow_off_full = 40000,
	blow_off_opening = 0.0001,
	wastegate_opening = 0.00004,
	leak_opening = 0.005,
}

turbo_engine :: proc() -> sim.Engine {
	engine := test_engine()
	engine.turbo = TEST_TURBO
	return engine
}

// mean intake pressure over a second after spooling at full pedal for some seconds
spooled_boost :: proc(engine: sim.Engine, health: sim.Engine_Health, speed: f32, seconds: int) -> f32 {
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< seconds * 400 do sim.turn_engine(engine, &state, RUNNING, health, speed, 0, STEP)
	pressure: f32
	for _ in 0 ..< 400 {
		sim.turn_engine(engine, &state, RUNNING, health, speed, 0, STEP)
		pressure += state.turbo.?.intake.pressure / 400
	}
	return pressure
}

@(test)
turbo_holds_the_boost_limit :: proc(test: ^testing.T) {
	engine := turbo_engine()
	turbo := engine.turbo.?
	for rpm in ([]f32{3500, 6000, 7500}) {
		limit := sim.sample_curve(turbo.boost_speed_axis, turbo.boost_limit, rpm * RPM)
		boost := spooled_boost(engine, HEALTHY, rpm * RPM, 3)
		testing.expectf(test, abs(boost - limit) < 20000, "%v rpm: %v Pa against a %v Pa limit", rpm, boost, limit)
	}
	boosted := mean_torque(engine, RUNNING, 4500 * RPM)
	breathing := mean_torque(test_engine(), RUNNING, 4500 * RPM)
	testing.expectf(test, boosted > 2 * breathing, "boost %v N m against %v", boosted, breathing)
}

@(test)
turbo_lags_and_blows_off :: proc(test: ^testing.T) {
	engine := turbo_engine()
	speed := f32(3500) * RPM
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< 40 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, speed, 0, STEP)
	testing.expectf(test, state.turbo.?.intake.pressure < 120000, "boost after 0.1 s: %v Pa", state.turbo.?.intake.pressure)
	for _ in 0 ..< 360 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, speed, 0, STEP)
	testing.expectf(test, state.turbo.?.intake.pressure > 250000, "boost after 1 s: %v Pa", state.turbo.?.intake.pressure)
	spooled := state.turbo.?.speed

	lifted := RUNNING
	lifted.pedal = 0
	for _ in 0 ..< 200 do sim.turn_engine(engine, &state, lifted, HEALTHY, speed, 0, STEP)
	testing.expectf(test, state.turbo.?.intake.pressure < 130000, "boost 0.5 s after lifting: %v Pa", state.turbo.?.intake.pressure)
	testing.expectf(test, state.turbo.?.speed < spooled / 3, "shaft %v rad/s against %v spooled", state.turbo.?.speed, spooled)
}

@(test)
intake_leak_loses_boost :: proc(test: ^testing.T) {
	engine := turbo_engine()
	leaking := HEALTHY
	leaking.intake_leak = 1
	sound := spooled_boost(engine, HEALTHY, 4500 * RPM, 2)
	leaked := spooled_boost(engine, leaking, 4500 * RPM, 2)
	testing.expectf(test, leaked < sound - 30000, "leaking %v Pa against %v", leaked, sound)
}

@(test)
ideal_compressor_heats_air_adiabatically :: proc(test: ^testing.T) {
	expected := sim.AMBIENT_AIR_TEMPERATURE * math.pow(f32(2), f32(0.4 / 1.4))
	testing.expectf(test, abs(sim.compressor_outlet(2, 1) - expected) < 0.01, "%v K against %v", sim.compressor_outlet(2, 1), expected)
	// a real compressor wastes the rest as heat
	testing.expect(test, sim.compressor_outlet(2, 0.7) > expected)
}

@(test)
turbo_maps_hold_at_their_edges :: proc(test: ^testing.T) {
	line := TEST_TURBO.compressor[4].points
	_, stalled := sim.compressor_point(line, line[0].ratio)
	testing.expect(test, stalled, "a compressor at its first ratio is stalled")
	choked, choke_stalled := sim.compressor_point(line, -1)
	testing.expect(test, !choke_stalled && choked.flow == line[sim.TURBO_POINTS - 1].flow, "below the last ratio it gives the last point")
	middle, _ := sim.compressor_point(line, (line[1].ratio + line[2].ratio) / 2)
	testing.expect(test, abs(middle.flow - (line[1].flow + line[2].flow) / 2) < 1e-6)

	fastest := sim.blend_lines(TEST_TURBO.compressor, 1e9)
	testing.expect(test, fastest == TEST_TURBO.compressor[9].points, "past the last line it uses the last line")
	standing := sim.blend_lines(TEST_TURBO.compressor, -5)
	testing.expect(test, standing == TEST_TURBO.compressor[0].points, "below the first line it uses the first line")

	turbine := TEST_TURBO.turbine[1].points
	testing.expect(test, sim.turbine_point(turbine, 1).flow == 0, "no flow below the turbine's first ratio")
	testing.expect(test, sim.turbine_point(turbine, 50).flow == turbine[sim.TURBO_POINTS - 1].flow)
}

// runs an engine at a held speed and pedal for some seconds
run_engine :: proc(engine: sim.Engine, state: ^sim.Engine_State, controls: sim.Engine_Controls, health: sim.Engine_Health, rpm: f32, seconds: int) {
	state.smoothed_speed = rpm * RPM
	for _ in 0 ..< seconds * 400 do sim.turn_engine(engine, state, controls, health, rpm * RPM, 30, STEP)
}

@(test)
cooling_holds_a_hard_run_engine :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &state, RUNNING, HEALTHY, 4500, 200)
	settling := state.block_temperature
	run_engine(engine, &state, RUNNING, HEALTHY, 4500, 20)
	testing.expectf(test, abs(state.block_temperature - settling) < 2, "block still moving: %v K to %v K", settling, state.block_temperature)
	testing.expectf(test, abs(state.jacket.temperature - engine.cooling.thermostat) < 2, "jacket %v K", state.jacket.temperature)
	testing.expect(test, state.radiator.mass == engine.cooling.radiator_start && state.jacket.mass == engine.cooling.jacket, "no coolant lost")
}

@(test)
holed_radiator_boils_the_engine_dry :: proc(test: ^testing.T) {
	engine := test_engine()
	holed := HEALTHY
	holed.radiator_hole = 1
	state := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &state, RUNNING, holed, 4500, 200)
	testing.expectf(test, state.radiator.mass < engine.cooling.radiator_dry + 0.01, "radiator drained to %v kg", state.radiator.mass)
	testing.expectf(test, state.jacket.temperature >= sim.COOLANT_BOILING, "jacket %v K", state.jacket.temperature)
	testing.expectf(test, state.jacket.mass < engine.cooling.jacket, "jacket steamed to %v kg", state.jacket.mass)
}

@(test)
leaking_oil_branch_starves_and_drains :: proc(test: ^testing.T) {
	engine := test_engine()
	leaking := HEALTHY
	leaking.cylinders[2].oil_leak = 1
	sound := sim.rest_engine(engine, 0, 1)
	broken := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &sound, RUNNING, HEALTHY, 3000, 1)
	run_engine(engine, &broken, RUNNING, leaking, 3000, 10)
	sound_flow := sim.pump_oil(engine.lubrication, &sound, HEALTHY, false, STEP)
	broken_flow := sim.pump_oil(engine.lubrication, &broken, leaking, false, STEP)
	testing.expect(test, sim.engine_friction(engine, sound, sound_flow) == 0, "a sound engine has no starvation friction")
	testing.expectf(test, sim.engine_friction(engine, broken, broken_flow) > 2 * engine.lubrication.starved_friction, "starved friction %v N m", sim.engine_friction(engine, broken, broken_flow))
	testing.expect(test, sound.oil == 1, "a sound engine keeps its oil")
	testing.expectf(test, broken.oil < 0.9, "leaking sump at %v", broken.oil)
}

@(test)
hot_block_cracks_boosted_cylinders :: proc(test: ^testing.T) {
	engine := test_engine()
	boosted := sim.Cylinder {
		charge = 268000,
		burn   = sim.burn_weights(sim.BURN_QUALITY),
	}
	cool, hot := boosted, boosted
	random: u32 = 7
	for _ in 0 ..< 100000 {
		sim.crack_cylinder(engine.block, &cool, engine.block.strong_below, &random)
		sim.crack_cylinder(engine.block, &hot, engine.block.weak_above, &random)
	}
	testing.expect(test, cool.damage == 0, "a cool block holds full boost")
	testing.expectf(test, hot.damage > 0.5, "a hot block cracked to %v", hot.damage)
}

@(test)
broken_engine_cannot_idle :: proc(test: ^testing.T) {
	engine := test_engine()
	state := sim.rest_engine(engine, 0, 1)
	testing.expect(test, sim.engine_can_run(state, HEALTHY))
	dry := state
	dry.oil = 0.05
	testing.expect(test, !sim.engine_can_run(dry, HEALTHY), "no oil, no idle")
	wrecked := state
	for index in 0 ..< 3 do wrecked.cylinders[index].damage = 0.8
	testing.expect(test, !sim.engine_can_run(wrecked, HEALTHY), "three broken cylinders, no idle")
	wrecked.smoothed_speed = 100
	testing.expect(test, sim.engine_can_run(wrecked, HEALTHY), "a fast engine keeps turning")
}
