package tests

import "core:testing"
import sim "../../rbr"


// the gravel and snow maps every car shares
gravel_control_unit :: proc() -> sim.Control_Unit {
	centre_speeds := [sim.PEDAL_POINTS]f32{0, 5.56, 11.1, 16.7, 22.2, 27.8, 33.3, 38.9, 44.4, 50, 55.6}
	front_speeds := [sim.PEDAL_POINTS]f32{0, 2.78, 5.56, 8.33, 11.1, 13.8, 16.7, 22.2, 27.7, 38.9, 55.6}
	centre := sim.Lock_Map {
		throttle = {0, .0625, .1, .25, .375, .5, .625, .75, 1, 1, 1},
		brake    = {0, .1, .2, .4, .7, 1, 1, 1, 1, 1, 1},
		speeds   = centre_speeds,
		factors  = {0, 0, .1, .2, .3, .4, .7, 1, 1, 1, 1},
	}
	left_foot := centre
	left_foot.brake = {0, 0, 0, .2, .3, .5, .8, 1, 1, 1, 1}
	front_pedal := [sim.PEDAL_POINTS]f32{0, 0, .167, .33, .5, .67, .833, 1, 1, 1, 1}
	unit := sim.Control_Unit {
		up_hold             = 0.7,
		down_hold           = 0.2,
		clutch_closing      = 4,
		handbrake_release   = 0.5,
		left_foot_threshold = 0.2,
		left_foot_centre    = left_foot,
	}
	unit.locks[.Centre] = centre
	unit.locks[.Front] = {front_pedal, front_pedal, front_speeds, {0, 0, 0, 0, 0, 0, .1, .2, .3, .67, 1}}
	unit.locks[.Rear] = {
		throttle = {0, 0, 0, .25, .5, .75, 1, 1, 1, 1, 1},
		brake    = {0, .3, .7, 1, 1, 1, 1, 1, 1, 1, 1},
		speeds   = centre_speeds,
		factors  = {1, 1, 1, 1, 1, .85, .7, .55, .4, .3, .2},
	}
	// the MG ZR's shift points
	for &points, index in unit.shift_points {
		points.up = 8300 * RPM
		if index > 0 do points.down = 5600 * RPM
	}
	return unit
}

limited_engine :: proc() -> sim.Engine {
	return {rev_limit = 7800 * RPM}
}

KEEP :: sim.Gear_Change(sim.Keep_Gear{})
IDLE_PEDALS :: sim.Pedals{}
FULL_THROTTLE :: sim.Pedals {
	throttle = 1,
}

Control_Test :: struct {
	unit:    sim.Control_Unit,
	assists: sim.Assists,
	engine:  sim.Engine,
	drive:   sim.Drivetrain_State,
	state:   sim.Control_Unit_State,
}

control_test :: proc(assists: sim.Assists, gear: sim.Gear, engine_speed: f32, spin: f32 = 0) -> Control_Test {
	drive := rolling_drivetrain(spin, gear)
	drive.engine_speed = engine_speed
	return {gravel_control_unit(), assists, limited_engine(), drive, {wanted = gear}}
}

control :: proc(fixture: ^Control_Test, pedals: sim.Pedals, change: sim.Gear_Change, road_speed: f32) -> sim.Control_Commands {
	return sim.update_control_unit(
		fixture.unit,
		fixture.assists,
		fixture.engine,
		xsara_drivetrain(),
		fixture.drive,
		&fixture.state,
		pedals,
		change,
		road_speed,
		STEP,
	)
}

@(test)
rev_limiter_cuts_alternate_then_all :: proc(test: ^testing.T) {
	limit := limited_engine().rev_limit
	testing.expect_value(test, sim.cylinder_fire(limited_engine(), limit - 1, 0), [sim.CYLINDERS]bool{true, true, true, true})
	testing.expect_value(test, sim.cylinder_fire(limited_engine(), limit + 1, 0), [sim.CYLINDERS]bool{true, false, true, false})
	testing.expect_value(test, sim.cylinder_fire(limited_engine(), limit + 400 * RPM, 0), [sim.CYLINDERS]bool{})

	// a shift cuts the other half for its short time
	fixture := control_test({}, FIRST, 4000 * RPM)
	commands := control(&fixture, IDLE_PEDALS, sim.Shift_Up{}, 10)
	testing.expect_value(test, commands.fire, [sim.CYLINDERS]bool{false, true, false, true})
	for _ in 0 ..< int(sim.SHIFT_CUT / STEP) + 1 do commands = control(&fixture, IDLE_PEDALS, KEEP, 10)
	testing.expect_value(test, commands.fire, [sim.CYLINDERS]bool{true, true, true, true})
}

@(test)
handbrake_opens_only_the_centre :: proc(test: ^testing.T) {
	fixture := control_test({}, FIRST, 4000 * RPM, 30)
	pulled := sim.Pedals {
		throttle  = 1,
		handbrake = 0.6,
	}
	free := control(&fixture, FULL_THROTTLE, KEEP, 10).drivetrain.locks
	locks := control(&fixture, pulled, KEEP, 10).drivetrain.locks
	testing.expect_value(test, free[.Centre], 1)
	testing.expect_value(test, locks[.Centre], 0)
	testing.expect_value(test, locks[.Front], free[.Front])
	testing.expect_value(test, locks[.Rear], free[.Rear])
}

@(test)
locks_follow_the_strongest_map :: proc(test: ^testing.T) {
	// the rear opens with speed when the pedals are off, whichever way the car goes
	unit := gravel_control_unit()
	fast := rolling_drivetrain(50 / sim.LOCK_MAP_RADIUS, FIRST)
	backwards := rolling_drivetrain(-50 / sim.LOCK_MAP_RADIUS, sim.Reverse{})
	forward_lock := sim.differential_locks(unit, fast, IDLE_PEDALS)[.Rear]
	testing.expect(test, abs(forward_lock - 0.3) < 1e-3, "rear lock at 50 m/s")
	testing.expect_value(test, sim.differential_locks(unit, backwards, IDLE_PEDALS)[.Rear], forward_lock)
	// a pedal map beats the speed map
	testing.expect_value(test, sim.differential_locks(unit, fast, FULL_THROTTLE)[.Rear], 1)

	// left foot braking switches the centre to its own brake map
	both := sim.Pedals {
		throttle = 0.3,
		brake    = 0.3,
	}
	stopped := rolling_drivetrain(0, FIRST)
	testing.expect(test, abs(sim.differential_locks(unit, stopped, both)[.Centre] - 0.25) < 1e-5, "left foot centre lock")
	only_brake := sim.Pedals {
		brake = 0.3,
	}
	testing.expect(test, abs(sim.differential_locks(unit, stopped, only_brake)[.Centre] - 0.4) < 1e-5, "braking centre lock")
}

@(test)
pedals_are_clamped :: proc(test: ^testing.T) {
	fixture := control_test({}, FIRST, 4000 * RPM)
	wild := sim.Pedals {
		throttle = 1.5,
		brake    = -0.2,
		clutch   = 2,
	}
	commands := control(&fixture, wild, KEEP, 10)
	testing.expect_value(test, commands.throttle, 1)
	testing.expect_value(test, commands.drivetrain.brake, 0)
	testing.expect_value(test, commands.drivetrain.clutch, 1)
}

@(test)
auto_clutch_opens_at_idle_and_closes_at_its_rate :: proc(test: ^testing.T) {
	fixture := control_test({.Clutch_Help}, FIRST, 150)
	testing.expect_value(test, control(&fixture, FULL_THROTTLE, KEEP, 0).drivetrain.clutch, 1)

	fixture.drive.engine_speed = 400
	closing := control(&fixture, FULL_THROTTLE, KEEP, 0).drivetrain.clutch
	testing.expect(test, abs(closing - (1 - 4 * STEP)) < 1e-5, "closes at its rate")
	for _ in 0 ..< int(0.25 / STEP) + 1 do closing = control(&fixture, FULL_THROTTLE, KEEP, 0).drivetrain.clutch
	testing.expect_value(test, closing, 0)

	fixture.drive.engine_speed = 150
	testing.expect_value(test, control(&fixture, FULL_THROTTLE, KEEP, 0).drivetrain.clutch, 1)
}

@(test)
automatic_shifts_up_only_when_moving :: proc(test: ^testing.T) {
	fixture := control_test({.Automatic_Gears}, FIRST, 8400 * RPM)
	control(&fixture, FULL_THROTTLE, KEEP, 0)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(FIRST))

	control(&fixture, FULL_THROTTLE, KEEP, 8)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Forward_Gear{1}))
	testing.expect_value(test, fixture.state.hold, fixture.unit.up_hold - STEP)
}

@(test)
automatic_drops_to_neutral_after_a_whole_stop :: proc(test: ^testing.T) {
	fixture := control_test({.Automatic_Gears}, FIRST, 900 * RPM)
	stop :: proc(fixture: ^Control_Test, seconds: f32) {
		for _ in 0 ..< int(seconds / STEP) do control(fixture, IDLE_PEDALS, KEEP, 0)
	}
	// two short stops with a roll between do not add up
	stop(&fixture, 0.3)
	control(&fixture, IDLE_PEDALS, KEEP, 2)
	stop(&fixture, 0.3)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(FIRST))

	stop(&fixture, 0.2)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Neutral{}))
}

@(test)
automatic_launches_from_neutral_on_revs :: proc(test: ^testing.T) {
	fixture := control_test({.Automatic_Gears}, sim.Neutral{}, 3000 * RPM)
	control(&fixture, FULL_THROTTLE, KEEP, 0)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Neutral{}))
	fixture.drive.engine_speed = 5100 * RPM
	control(&fixture, FULL_THROTTLE, KEEP, 0)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(FIRST))

	// backwards on the brake pedal, which then drives
	backwards := control_test({.Automatic_Gears}, sim.Neutral{}, 5100 * RPM)
	brake := sim.Pedals {
		brake = 1,
	}
	commands := control(&backwards, brake, KEEP, 0)
	testing.expect_value(test, backwards.state.wanted, sim.Gear(sim.Reverse{}))
	testing.expect_value(test, commands.throttle, 1)
	testing.expect_value(test, commands.drivetrain.brake, 0)
}

@(test)
assists_refuse_harmful_downshifts :: proc(test: ^testing.T) {
	third := sim.Gear(sim.Forward_Gear{2})
	// 7000 rpm in third is past the limit in second
	guarded := control_test({.Gear_Guard}, third, 7000 * RPM)
	control(&guarded, IDLE_PEDALS, sim.Shift_Down{}, 30)
	testing.expect_value(test, guarded.state.wanted, third)
	free := control_test({}, third, 7000 * RPM)
	control(&free, IDLE_PEDALS, sim.Shift_Down{}, 30)
	testing.expect_value(test, free.state.wanted, sim.Gear(sim.Forward_Gear{1}))

	locked := control_test({.Neutral_Lock}, FIRST, 2000 * RPM)
	control(&locked, IDLE_PEDALS, sim.Shift_Down{}, 5)
	testing.expect_value(test, locked.state.wanted, sim.Gear(FIRST))
	control(&locked, IDLE_PEDALS, sim.Shift_Down{}, 1)
	testing.expect_value(test, locked.state.wanted, sim.Gear(sim.Neutral{}))
}

@(test)
shifts_stay_within_the_box :: proc(test: ^testing.T) {
	top := sim.Gear(sim.Forward_Gear{5})
	fixture := control_test({}, top, 4000 * RPM)
	control(&fixture, IDLE_PEDALS, sim.Shift_Up{}, 40)
	testing.expect_value(test, fixture.state.wanted, top)
	control(&fixture, IDLE_PEDALS, sim.Select_Gear{sim.Forward_Gear{7}}, 40)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Neutral{}))
	control(&fixture, IDLE_PEDALS, sim.Shift_Down{}, 0)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Reverse{}))
	control(&fixture, IDLE_PEDALS, sim.Shift_Down{}, 0)
	testing.expect_value(test, fixture.state.wanted, sim.Gear(sim.Reverse{}))
}
