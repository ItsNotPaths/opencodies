package tests

import "core:testing"
import sim "../sim"

LOOSE_STEP :: f32(1.0 / 256)

// a bonnet hinged along the car's x axis, lying flat toward +y, free to fall to -1.5 rad
FLAP :: sim.Hinge {
	axis        = {1, 0, 0},
	point       = {0, 1, 0.5},
	lever       = {0, 0.5, 0},
	rest        = 1,
	least       = -1.5,
	most        = 0.1,
	restitution = 0.05,
	inertia     = 1.5,
	mass        = 5,
}

@(test)
free_part_falls_to_its_limit :: proc(test: ^testing.T) {
	state := sim.Hinge_State{phase = .Swinging}
	resting := sim.Body_State{orientation = 1}
	for _ in 0 ..< 2000 do sim.step_hinge(FLAP, &state, resting, LOOSE_STEP)
	testing.expectf(test, abs(state.angle - FLAP.least) < 1e-3, "angle %v", state.angle)

	latched := sim.Hinge_State{}
	for _ in 0 ..< 100 do sim.step_hinge(FLAP, &latched, resting, LOOSE_STEP)
	testing.expect_value(test, latched, sim.Hinge_State{})
}

@(test)
hinge_stop_drags_its_window_past_its_give :: proc(test: ^testing.T) {
	stop := sim.Hinge_Stop{centre = 0, half_width = 0.1, stiffness = 1000, give = 0.05}
	centre := f32(0)
	testing.expect(test, abs(sim.stop_torque(stop, &centre, 0.12, 0) + 0.02 * 1000) < 1e-3)
	testing.expect_value(test, centre, 0)
	testing.expect(test, abs(sim.stop_torque(stop, &centre, 0.3, 0) + 0.05 * 1000) < 1e-3)
	testing.expect(test, abs(centre - 0.15) < 1e-6)
	testing.expect_value(test, sim.stop_torque(stop, &centre, 0.2, 0), 0)
}

@(test)
loose_mount_sags_and_stops_dead_at_its_box :: proc(test: ^testing.T) {
	resting := sim.Body_State{orientation = 1}
	sagging := sim.Mount_State{phase = .Loose}
	for _ in 0 ..< 2000 do sim.step_mount({0, -2, 0}, &sagging, resting, LOOSE_STEP)
	testing.expect(test, abs(sagging.offset.z + sim.GRAVITY / sim.MOUNT_STIFFNESS) < 1e-4)

	braking := sim.Body_State{orientation = 1, smoothed_acceleration = {0, -50, 0}}
	pushed := sim.Mount_State{phase = .Loose}
	for _ in 0 ..< 2000 do sim.step_mount({0, -2, 0}, &pushed, braking, LOOSE_STEP)
	testing.expect_value(test, pushed.offset.y, sim.MOUNT_HIGH.y)
	testing.expect_value(test, pushed.velocity.y, 0)

	fixed := sim.Mount_State{}
	sim.step_mount({0, -2, 0}, &fixed, braking, LOOSE_STEP)
	testing.expect_value(test, fixed, sim.Mount_State{})
}

// zone 9: the left door's latch and hinge; zone 10: the bonnet's latch; zone 11: the front bumper
parts_table :: proc() -> ^sim.Damage_Table {
	table := new(sim.Damage_Table)
	table[9] = {
		entries = {0 = {effect = .Latch, threshold = 8000, target = sim.Hinged_Part.Door_Left}, 1 = {effect = .Hinge, threshold = 20000, target = sim.Hinged_Part.Door_Left}},
		entry_count = 2,
	}
	table[10] = {entries = {0 = {effect = .Hard_Latch, threshold = 8000, target = sim.Hinged_Part.Bonnet}}, entry_count = 1}
	table[11] = {entries = {0 = {effect = .Mount, threshold = 4000, target = sim.Mounted_Part.Front_Bumper}}, entry_count = 1}
	return table
}

@(test)
hits_free_tear_and_shake_loose_the_parts :: proc(test: ^testing.T) {
	table := parts_table()
	defer free(table)
	state: sim.Damage_State
	car := sound_car()
	sim.report_hit(table, .Full, &state, targets_of(&car), 9, nil, 10000)
	testing.expect_value(test, car.hinges[.Door_Left].phase, sim.Hinge_Phase.Swinging)
	sim.report_hit(table, .Full, &state, targets_of(&car), 9, nil, 30000)
	testing.expect_value(test, car.hinges[.Door_Left].phase, sim.Hinge_Phase.Torn_Off)

	// light damage scales the hit to 1000, but a mount feels all 5000
	sim.report_hit(table, .Light, &state, targets_of(&car), 11, nil, 5000)
	testing.expect_value(test, car.mounts[.Front_Bumper].phase, sim.Mount_Phase.Loose)
	sim.report_hit(table, .Light, &state, targets_of(&car), 11, nil, 5000)
	testing.expect_value(test, car.mounts[.Front_Bumper].phase, sim.Mount_Phase.Gone)

	sim.report_hit(table, .Light, &state, targets_of(&car), 10, nil, 50000)
	testing.expect_value(test, car.hinges[.Bonnet].phase, sim.Hinge_Phase.Latched)
	sim.report_hit(table, .Medium, &state, targets_of(&car), 10, nil, 50000)
	testing.expect_value(test, car.hinges[.Bonnet].phase, sim.Hinge_Phase.Swinging)

	knocked := sound_car()
	sim.report_hit(table, .Full, &state, targets_of(&knocked), 11, nil, 9000)
	testing.expect_value(test, knocked.mounts[.Front_Bumper].phase, sim.Mount_Phase.Gone)
}

@(test)
spinning_car_flings_a_free_door_out :: proc(test: ^testing.T) {
	// a door on the car's right side, hinged upright, pointing back
	door := sim.Hinge {
		axis    = {0, 0, 1},
		point   = {1, 0, 0},
		lever   = {0, -0.5, 0},
		rest    = 1,
		least   = -2,
		most    = 2,
		inertia = 5,
		mass    = 20,
	}
	state := sim.Hinge_State{phase = .Swinging}
	spinning := sim.Body_State{orientation = 1, angular_velocity = {0, 0, 2}}
	for _ in 0 ..< 100 do sim.step_hinge(door, &state, spinning, LOOSE_STEP)
	testing.expectf(test, state.angle > 0.1, "angle %v", state.angle)
}

@(test)
free_part_starts_swinging_at_its_start_angle :: proc(test: ^testing.T) {
	exhaust := FLAP
	exhaust.start = 0.05
	exhaust.starts_free = true
	exhaust.stop = sim.Hinge_Stop{centre = 0.02}
	testing.expect_value(test, sim.rest_hinge(exhaust), sim.Hinge_State{phase = .Swinging, angle = 0.05, stop_centre = 0.02})
	testing.expect_value(test, sim.rest_hinge(FLAP), sim.Hinge_State{phase = .Latched})
}
