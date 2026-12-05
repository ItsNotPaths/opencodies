package tests

import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

// tarmac dry, in the range of the shipped tyres
TARMAC :: sim.Tyre {
	cornering_stiffness = {0, 55000, 62000, 68000, 73000, 77000, 84000, 86000},
	traction_stiffness  = {0, 70000, 80000, 88000, 95000, 100000, 110000, 115810},
	cornering_grip      = {1.1, 1.1, 1.05, 1.0, 0.95, 0.9, 0.8, 0.75},
	traction_grip       = {1.13, 1.13, 1.08, 1.03, 0.98, 0.93, 0.83, 0.8},
	cornering_peak_slip = {0.222, 0.222, 0.21, 0.2, 0.19, 0.18, 0.16, 0.134},
	traction_peak_slip  = {0.16, 0.16, 0.15, 0.14, 0.13, 0.12, 0.1, 0.09},
	reference_friction  = 1,
}

CURVE :: sim.Slip_Curve{stiffness = 70000, peak_grip = 1.1, slide_grip = 0.8, peak_slip = 0.2, end_slip = 0.6}

road :: proc(load: f32) -> sim.Tyre_Contact {
	return {load = load, static_friction = 1.54, kinetic_friction = 1.5, stiffness_factor = 1, patch_length = 0.15, radius = 0.3}
}

rolling :: proc(speed, lateral, slip_ratio: f32) -> sim.Tyre_Motion {
	// spin for the slip ratio: ratio = -radius spin / forward - 1
	return {lateral = lateral, forward = speed, speed = speed, spin = -(slip_ratio + 1) * speed / 0.3}
}

// the curve starts at zero, reaches peak grip at the peak slip with no jump, falls to slide grip at the end slip
// and stays there
@(test)
slip_curve_shape :: proc(test: ^testing.T) {
	load: f32 = 4000
	testing.expect_value(test, sim.sample_slip_curve(CURVE, 0, load, 0.33, 0.05).grip, 0)
	at_peak := sim.sample_slip_curve(CURVE, 0.2, load, 0.33, 0.05)
	before_peak := sim.sample_slip_curve(CURVE, 0.2 - 1e-4, load, 0.33, 0.05)
	testing.expect(test, abs(at_peak.grip - 1.1) < 1e-5 && abs(before_peak.grip - 1.1) < 1e-3)
	testing.expect_value(test, at_peak.slip_used, 1)
	testing.expect(test, abs(sim.sample_slip_curve(CURVE, 0.6 - 1e-4, load, 0.33, 0.05).grip - 0.8) < 1e-3)
	past := sim.sample_slip_curve(CURVE, 0.9, load, 0.33, 0.05)
	testing.expect(test, past.grip == 0.8 && past.slip_used == 2 && past.trail == 0)
	// small slips follow the stiffness: grip * load ~ stiffness * slip
	small := sim.sample_slip_curve(CURVE, 0.001, load, 0.33, 0.05)
	testing.expect(test, abs(small.grip * load - 70) < 2)
}

// a free rolling tyre makes no force; slip angle pushes it sideways against the slip, slip ratio along it
@(test)
slip_forces_follow_the_slip :: proc(test: ^testing.T) {
	contact := road(4000)
	free := rolling(20, 0, 0)
	slip := sim.slip_forces(sim.grip_at_load(TARMAC, contact, free), contact, free)
	testing.expect(test, abs(slip.force.x) < 1e-3 && abs(slip.force.y) < 1e-3)

	sliding_left := rolling(20, 1, 0)
	slip = sim.slip_forces(sim.grip_at_load(TARMAC, contact, sliding_left), contact, sliding_left)
	testing.expect(test, slip.force.x < -1000 && abs(slip.force.y) < 1e-3)

	driving := rolling(20, 0, 0.05)
	slip = sim.slip_forces(sim.grip_at_load(TARMAC, contact, driving), contact, driving)
	testing.expect(test, slip.force.y > 1000)
	braking := rolling(20, 0, -0.05)
	slip = sim.slip_forces(sim.grip_at_load(TARMAC, contact, braking), contact, braking)
	testing.expect(test, slip.force.y < -1000)
}

// slipping both ways at once shares one friction circle: each direction gives less than it would alone, and the
// total never passes peak grip times load
@(test)
combined_slip_shares_the_circle :: proc(test: ^testing.T) {
	contact := road(4000)
	sideways_only := rolling(20, 2, 0)
	forward_only := rolling(20, 0, 0.1)
	both := rolling(20, 2, 0.1)
	alone_side := sim.slip_forces(sim.grip_at_load(TARMAC, contact, sideways_only), contact, sideways_only).force.x
	alone_ahead := sim.slip_forces(sim.grip_at_load(TARMAC, contact, forward_only), contact, forward_only).force.y
	shared := sim.slip_forces(sim.grip_at_load(TARMAC, contact, both), contact, both).force
	testing.expect(test, abs(shared.x) < abs(alone_side) && abs(shared.y) < abs(alone_ahead))
	peak := 1.13 * 1.54 * 4000 * 1.01
	testing.expect(test, shared.x * shared.x + shared.y * shared.y < f32(peak * peak))
}

// a locked wheel slides at slide grip, braking falls off by a slip ratio of -1
@(test)
locked_wheel_slides :: proc(test: ^testing.T) {
	contact := road(4000)
	locked := sim.Tyre_Motion{forward = 20, speed = 20}
	grip := sim.grip_at_load(TARMAC, contact, locked)
	slip := sim.slip_forces(grip, contact, locked)
	testing.expect(test, abs(slip.force.y + grip.forward.slide_grip * 4000) < 1)
	testing.expect_value(test, slip.slip_used.y, 2)
}

TARMAC_CARCASS :: proc() -> sim.Tyre {
	tyre := TARMAC
	tyre.lateral_stiffness = 300000
	tyre.torsional_stiffness = 75000
	return tyre
}

upright :: proc() -> sim.Tyre_Frame {
	frame, _ := sim.contact_frame({0, 1, 0}, {1, 0, 0})
	return frame
}

parked :: proc() -> sim.Tyre_Contact {
	contact := road(4000)
	contact.hub_height = 0.29
	contact.rolling_resistance = 0.1
	return contact
}

// the contact frame follows the ground and the axle; a wheel on its side has none
@(test)
contact_frame_needs_an_upright_wheel :: proc(test: ^testing.T) {
	frame := upright()
	testing.expect_value(test, frame.forward, [3]f32{0, 0, -1})
	testing.expect_value(test, frame.lateral, [3]f32{1, 0, 0})
	_, standing := sim.contact_frame({0, 1, 0}, {0, 1, 0})
	testing.expect(test, !standing)
}

// a stopped patch sticks while its pull is within static grip, breaks away past it, keeps sliding while it
// pulls more than kinetic grip, and sticks again below that: Coulomb, where the original had it backwards
@(test)
stopped_patch_sticks_then_slips :: proc(test: ^testing.T) {
	tyre := TARMAC_CARCASS()
	frame := upright()
	contact := parked()
	still := sim.tyre_motion(frame, {}, {1, 0, 0}, 0)
	state := sim.Tyre_State{in_contact = true, held_forward = frame.forward}

	// 4000 N at 1.54 static grip holds 6160 N: 0.02 m at 300000 N/m is 6000 N
	state.deflection = {0.02, 0}
	output := sim.tyre_forces(tyre, &state, frame, still, contact, 1.0 / 400)
	testing.expect(test, !state.sliding && abs(output.force.x + 6000) < 1)

	state.deflection = {0.03, 0}
	output = sim.tyre_forces(tyre, &state, frame, still, contact, 1.0 / 400)
	testing.expect(test, state.sliding, "did not break away past static grip")
	testing.expect(test, abs(output.force.x + 4000 * 1.5) < 1, "slid at more than kinetic grip")

	// 6050 N: over kinetic (6000) but under static (6160): still sliding
	state.deflection = {6050.0 / 300000, 0}
	sim.tyre_forces(tyre, &state, frame, still, contact, 1.0 / 400)
	testing.expect(test, state.sliding, "stuck again above kinetic grip")
	state.deflection = {0.01, 0}
	sim.tyre_forces(tyre, &state, frame, still, contact, 1.0 / 400)
	testing.expect(test, !state.sliding, "did not stick below kinetic grip")
}

// a stopped tyre twisted off its held heading pushes back with a yaw torque, and moving lets the twist go
// whichever way it was twisted
@(test)
held_heading_lets_go_both_ways :: proc(test: ^testing.T) {
	tyre := TARMAC_CARCASS()
	frame := upright()
	contact := parked()
	for side in ([2]f32{1, -1}) {
		state := sim.Tyre_State{in_contact = true, held_forward = linalg.normalize(frame.forward + side * 0.01 * frame.lateral)}
		still := sim.tyre_motion(frame, {}, {1, 0, 0}, 0)
		held := sim.tyre_forces(tyre, &state, frame, still, contact, 1.0 / 400)
		testing.expect(test, held.torque.z * side < 0, "no yaw back toward the held heading")

		creeping := sim.tyre_motion(frame, {0, 0, -0.8}, {1, 0, 0}, 0.8 / 0.3)
		for _ in 0 ..< 40 do sim.tyre_forces(tyre, &state, frame, creeping, contact, 1.0 / 400)
		testing.expect(test, abs(linalg.dot(frame.lateral, state.held_forward)) < 1e-3, "twist not let go")
	}
}

// rolling resistance holds back the spin once the tyre rolls; a tyre off the ground drops its patch
@(test)
rolling_tyre_resists_and_lifts_clean :: proc(test: ^testing.T) {
	tyre := TARMAC_CARCASS()
	frame := upright()
	contact := parked()
	state := sim.Tyre_State{in_contact = true, held_forward = frame.forward}
	rolling_forward := sim.tyre_motion(frame, {0, 0, -20}, {1, 0, 0}, -20 / 0.3)
	output := sim.tyre_forces(tyre, &state, frame, rolling_forward, contact, 1.0 / 400)
	testing.expect(test, output.spin_torque > 0, "rolling resistance does not oppose the spin")
	testing.expect(test, abs(output.force.x) < 1 && abs(output.force.y) < 50)
	sim.lift_tyre(&state)
	testing.expect(test, state.deflection == {} && !state.in_contact)
}

warm_tyre :: proc() -> sim.Tyre {
	tyre := TARMAC_CARCASS()
	tyre.pressure_stiffness = {0.5, 0.9, 1.1, 1.5}
	tyre.rubber_grip = {0.65, 0.97, 0.993, 1.0, 0.9, 0.78, 0.7, 0.65}
	tyre.rubber_wear = {0.5, 1, 2, 3, 5, 7, 9, 10}
	tyre.surface_grip = {.Rough = 0.8, .Gravel = 0.7, .Tarmac = 1.0, .Snow = 0.3, .Dirt = 0.75, .Grass = 0.6}
	tyre.wet_slope = {.Rough = 0, .Gravel = 0, .Tarmac = -0.4, .Snow = 0, .Dirt = 0, .Grass = 0}
	tyre.worn_grip = {.Rough = 0.9, .Gravel = 0.9, .Tarmac = 0.9, .Snow = 0.9, .Dirt = 0.9, .Grass = 0.9}
	tyre.worn_wet_grip = 0.85
	tyre.tread_width = 0.2
	tyre.carcass_radius = 0.3
	tyre.tread_rubber = {0.02, 2000, 1}
	tyre.carcass = {1.5, 2000, 2}
	tyre.rim = {9, 2000, 2}
	return tyre
}

at_temperature :: proc(kelvin: f32) -> sim.Tyre_State {
	state := sim.Tyre_State{carcass_temperature = kelvin, rim_temperature = kelvin}
	state.tread_temperature = kelvin
	state.air = {mass = 0.03, temperature = kelvin, volume = 0.03}
	state.air.pressure = sim.gas_pressure(state.air, 287)
	return state
}

// a dry tyre on a dry road has its full grip; water away from its design and a worn tread take some away
@(test)
surface_grip_follows_wet_and_wear :: proc(test: ^testing.T) {
	tyre := warm_tyre()
	testing.expect_value(test, sim.surface_grip(tyre, .Tarmac, 0, 0), 1)
	testing.expect(test, abs(sim.surface_grip(tyre, .Tarmac, 0.5, 0) - 0.8) < 1e-6)
	testing.expect(test, abs(sim.surface_grip(tyre, .Tarmac, 0, 1) - 0.9) < 1e-6)
}

// rubber grips best at its working temperature; cold rubber and a worn tread in the wet give less
@(test)
rubber_grip_by_temperature :: proc(test: ^testing.T) {
	tyre := warm_tyre()
	warm := sim.rubber_grip(tyre, at_temperature(383), 0, 0)
	cold := sim.rubber_grip(tyre, at_temperature(283), 0, 0)
	testing.expect(test, abs(warm - 1) < 1e-6 && cold < 0.8)
	worn := at_temperature(383)
	worn.wear = 1
	testing.expect(test, abs(sim.rubber_grip(tyre, worn, 0, 1) - 0.85) < 1e-6)
}

// sliding past the peak heats the touching zone most and wears it; gripping does not wear
@(test)
sliding_heats_and_wears_the_touching_zone :: proc(test: ^testing.T) {
	tyre := warm_tyre()
	state := at_temperature(320)
	contact := parked()
	contact.zone = 3
	contact.pressure = 100000
	contact.tread_area = 0.02
	sliding := sim.Tyre_Motion{lateral = 6, forward = 20, speed = 21, spin = -20 / 0.3}
	output := sim.Tyre_Output{force = {-5000, 0, 4000}, slip_used = 1.8}
	for _ in 0 ..< 100 do sim.heat_and_wear(tyre, &state, sliding, contact, output, 1.0 / 400)
	testing.expect(test, state.tread_temperature[3] > state.carcass_temperature && state.carcass_temperature > 320)
	testing.expect(test, state.tread_temperature[2] == 320 && state.wear[2] == 0, "a zone off the road changed")
	testing.expect(test, state.wear[3] > 0, "sliding past the peak did not wear")

	gripping := at_temperature(320)
	output.slip_used = 0.8
	sim.heat_and_wear(tyre, &gripping, sliding, contact, output, 1.0 / 400)
	testing.expect_value(test, gripping.wear[3], 0)
}

// a hot tyre left alone cools toward the air, every zone gets its turn, and the air inside follows the rim
@(test)
hot_tyre_cools_and_air_follows :: proc(test: ^testing.T) {
	tyre := warm_tyre()
	state := at_temperature(380)
	state.air.temperature = 300
	state.air.pressure = sim.gas_pressure(state.air, 287)
	before := state.air.pressure
	for _ in 0 ..< 4000 do sim.cool_tyre(tyre, &state, 20, 1.0 / 400)
	for zone in 0 ..< 8 do testing.expect(test, state.tread_temperature[zone] < 380, "a zone never cooled")
	testing.expect(test, state.rim_temperature < 380 && state.rim_temperature > sim.AIR_TEMPERATURE)
	testing.expect(test, state.air.pressure > before, "air inside did not warm from the rim")
	testing.expect(test, abs(sim.pressure_stiffness(tyre, at_temperature(298)) - 0.9) < 0.3)
}

full_tyre :: proc() -> sim.Tyre {
	tyre := warm_tyre()
	tyre.carcass_width = 0.2
	tyre.carcass_thickness = 0.005
	tyre.tread_depth = 0.012
	tyre.tread_coverage = 0.7
	tyre.tread_elasticity = 3e6
	tyre.vertical_stiffness = 250000
	tyre.pressure_ratio = 0.75
	tyre.full_deflection = 0.01
	tyre.rolling_radius = 0.315
	return tyre
}

running :: proc(kelvin: f32) -> sim.Tyre_State {
	state := at_temperature(kelvin)
	state.air = {mass = 0.004, temperature = 333.15, volume = 0.0015708}
	state.air.pressure = 240000
	return state
}

TARMAC_GROUND :: sim.Ground{static_friction = 1.5, kinetic_friction = 1.45, soil_static_friction = 0.5, soil_kinetic_friction = 0.45, sink_factor = 1e-12, soil_thickness = 0.01, rolling_resistance = 0.05}
GRAVEL_GROUND :: sim.Ground{static_friction = 1.05, kinetic_friction = 1.01, soil_static_friction = 0.97, soil_kinetic_friction = 0.93, sink_factor = 2e-7, soil_thickness = 0.009, soil_density = 1300, rolling_resistance = 0.1}

touching :: proc(hub_height: f32, velocity: [3]f32 = {}, spin: f32 = 0) -> sim.Tyre_Touch {
	return {normal = {0, 1, 0}, axle = {1, 0, 0}, velocity = velocity, spin = spin, hub_height = hub_height}
}

// the patch carries more the more the tyre is pressed, kilonewtons at a centimetre or two, none off the ground
@(test)
patch_load_grows_with_compression :: proc(test: ^testing.T) {
	tyre := full_tyre()
	state := running(320)
	last: f32 = 0
	for hub in ([3]f32{0.302, 0.297, 0.292}) {
		patch, pressed := sim.contact_patch(tyre, &state, TARMAC_GROUND, hub, 0)
		testing.expect(test, pressed && patch.load > last && !patch.on_soil)
		last = patch.load
	}
	testing.expect(test, last > 2000 && last < 20000, "load out of range")
	_, pressed := sim.contact_patch(tyre, &state, TARMAC_GROUND, 0.32, 0)
	testing.expect(test, !pressed)
}

// soft soil takes some of the compression: never more than its thickness, more on softer soil, all of it on thin soil
@(test)
soil_sinks_within_its_thickness :: proc(test: ^testing.T) {
	tyre := full_tyre()
	state := running(320)
	patch, _ := sim.contact_patch(tyre, &state, GRAVEL_GROUND, 0.297, 0)
	testing.expect(test, patch.on_soil && patch.sink > 0 && patch.sink <= GRAVEL_GROUND.soil_thickness + 1e-5)
	softer := GRAVEL_GROUND
	softer.sink_factor = 6e-7
	softer.soil_thickness = 0.05
	deeper, _ := sim.contact_patch(tyre, &state, softer, 0.297, 0)
	testing.expect(test, deeper.sink > patch.sink)
	thin := softer
	thin.soil_thickness = 0.0005
	bottomed, _ := sim.contact_patch(tyre, &state, thin, 0.297, 0)
	testing.expect(test, abs(bottomed.sink - 0.0005) < 1e-6 && state.soil_bottomed)
}

slide_force :: proc(tyre: sim.Tyre, state: ^sim.Tyre_State, ground: sim.Ground) -> [3]f32 {
	state.in_contact = true
	state.held_forward = {0, 0, -1}
	state.deflection = {0.1, 0}
	output, _ := sim.update_tyre(tyre, state, ground, touching(0.297), 1.0 / 400)
	return output.force
}

// a stopped tyre pushed past its grip slides at kinetic grip of the hard ground on hard ground, and cold rubber
// scales that sliding grip too: the original only scaled static grip, twice
@(test)
sliding_grip_follows_ground_and_rubber :: proc(test: ^testing.T) {
	tyre := full_tyre()
	warm := running(383)
	cold := running(283)
	warm_force := slide_force(tyre, &warm, TARMAC_GROUND)
	cold_force := slide_force(tyre, &cold, TARMAC_GROUND)
	testing.expect(test, warm.sliding && cold.sliding)
	testing.expect(test, abs(-warm_force.x / warm_force.z - 1.45) < 1e-3, "hard ground slid at soil grip")
	grip_ratio := sim.rubber_grip(tyre, running(283), 0, 0) / sim.rubber_grip(tyre, running(383), 0, 0)
	testing.expect(test, abs(cold_force.x / warm_force.x - grip_ratio) < 1e-3, "cold rubber did not lower sliding grip")
}

// a wheel off the ground lets its patch go and gives no force
@(test)
lifted_tyre_lets_go :: proc(test: ^testing.T) {
	tyre := full_tyre()
	state := running(320)
	state.deflection = {0.01, 0.01}
	state.in_contact = true
	output, touched := sim.update_tyre(tyre, &state, TARMAC_GROUND, touching(0.4), 1.0 / 400)
	testing.expect(test, !touched && output.force == {} && state.deflection == {} && !state.in_contact)
}

// sliding sideways through soil, the plough adds to the sideways push against the slide
@(test)
plough_pushes_back_in_soil :: proc(test: ^testing.T) {
	tyre := full_tyre()
	sideways_force :: proc(tyre: sim.Tyre, ground: sim.Ground) -> f32 {
		state := running(330)
		force: f32
		for _ in 0 ..< 200 {
			output, _ := sim.update_tyre(tyre, &state, ground, touching(0.297, {4, 0, -10}, 10 / 0.315), 1.0 / 400)
			force = output.force.x
		}
		return force
	}
	no_soil := GRAVEL_GROUND
	no_soil.soil_density = 0
	with_plough := sideways_force(tyre, GRAVEL_GROUND)
	without := sideways_force(tyre, no_soil)
	testing.expect(test, with_plough < without && without < 0, "plough did not push back")
}

// a tyre spinning faster than it rolls throws soil out of soft ground, which dirties the car; a locked tyre, or one
// on hard ground, throws none
@(test)
spinning_tyre_throws_soil :: proc(test: ^testing.T) {
	tyre := full_tyre()
	thrown :: proc(tyre: sim.Tyre, ground: sim.Ground, spin: f32) -> f32 {
		state := running(320)
		output, _ := sim.update_tyre(tyre, &state, ground, touching(0.297, {0, 0, -5}, spin), 1.0 / 400)
		return output.thrown_soil
	}
	rolling := -5 / tyre.rolling_radius
	testing.expect(test, thrown(tyre, GRAVEL_GROUND, 2 * rolling) > 0)
	testing.expect_value(test, thrown(tyre, GRAVEL_GROUND, 0), 0)
	testing.expect_value(test, thrown(tyre, TARMAC_GROUND, 2 * rolling), 0)
}
