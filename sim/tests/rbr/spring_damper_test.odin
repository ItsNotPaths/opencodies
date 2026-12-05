package tests

import "core:testing"
import sim "../../rbr"

// a front corner in the range of the shipped cars
CORNER :: sim.Spring_Damper {
	spring_length         = 0.25,
	spring_stiffness      = 50000,
	helper_minimum_length = 0.025,
	helper_length         = 0.06,
	helper_stiffness      = 12000,
	platform_height       = 0.02,
	inner_bump_rubber     = 0.15,
	outer_bump_rubber     = 0.4,
	bump_rubber_stiffness = 300000,
	droop_stiffness       = 600000,
	rubber_damping        = 20000,
	bump_damping          = 5000,
	rebound_damping       = 7000,
	fast_bump             = sim.Fast_Damping{break_speed = 1, damping = 3500},
}

force_at :: proc(travel, speed: f32, wear: sim.Damper_Wear = 0) -> f32 {
	result := sim.suspension_force(CORNER, wear, travel, speed)
	return result.force - result.damping * speed
}

// the spring has no jump where the helper takes over: stiff k below it, the series rate above
@(test)
helper_spring_joins_smoothly :: proc(test: ^testing.T) {
	k, helper := CORNER.spring_stiffness, CORNER.helper_stiffness
	series := k * helper / (k + helper)
	join := CORNER.spring_length + CORNER.helper_minimum_length - helper * (CORNER.helper_length - CORNER.helper_minimum_length) / k
	testing.expect(test, abs(force_at(join - 1e-4, 0) - force_at(join + 1e-4, 0)) < 2 * 1e-4 * k)
	testing.expect(test, abs((force_at(0.2, 0) - force_at(0.21, 0)) / 0.01 - k) < 1)
	testing.expect(test, abs((force_at(0.3, 0) - force_at(0.31, 0)) / 0.01 - series) < 1)
}

// the damper bends to its fast slope at the break speed with no jump
@(test)
damper_knee_is_continuous :: proc(test: ^testing.T) {
	travel: f32 = 0.25
	below := force_at(travel, -0.999) - force_at(travel, 0)
	above := force_at(travel, -1.001) - force_at(travel, 0)
	testing.expect(test, abs(above - below) < 10)
	slope := (force_at(travel, -2) - force_at(travel, -1.5)) / -0.5
	testing.expect(test, abs(slope + 3500) < 1) // force falls by the fast damping per m/s
}

// the rubbers only act past their positions, measured from the strut platform; coming out of the bump rubber the
// damping never pulls harder than the rubber pushes
@(test)
rubbers_bound_the_travel :: proc(test: ^testing.T) {
	inside := sim.suspension_force(CORNER, 0, 0.25, 0)
	testing.expect_value(test, inside.bump_load, 0)
	testing.expect(test, abs(inside.force - 50000 * (0.25 - (0.25 - 0.025))) < 1e-2, "a rubber acted inside the band")

	deep := sim.suspension_force(CORNER, 0, 0.1, 0)
	testing.expect(test, deep.bump_load > 0, "bump rubber did not push")
	stretched := sim.suspension_force(CORNER, 0, 0.45, 0)
	testing.expect(test, stretched.force < force_at(0.37, 0) - 10000, "droop stop did not pull")

	leaving := sim.suspension_force(CORNER, 0, 0.125, 3)
	rubber := (CORNER.inner_bump_rubber - (0.125 + CORNER.platform_height)) * CORNER.bump_rubber_stiffness
	testing.expect(test, (leaving.damping - CORNER.rebound_damping) * 3 <= rubber + 1e-2)
}

// hard bottoming wears the damper by the scaled load, for good; worn bump damping keeps a floor
@(test)
damper_wear_follows_the_scaled_load :: proc(test: ^testing.T) {
	wear: sim.Damper_Wear
	sim.wear_damper(&wear, 50000, 0.5)
	testing.expect_value(test, wear, 0)
	sim.wear_damper(&wear, 60000, 0.5)
	testing.expect(test, wear > 0.02 && wear < 0.03, "half sensitivity wore the damper out at once")
	for _ in 0 ..< 100 do sim.wear_damper(&wear, 90000, 1)
	testing.expect_value(test, wear, 1)

	weak := CORNER
	weak.bump_damping = 1000
	bump, rebound, _ := sim.damped_rates(weak, 1)
	testing.expect_value(test, bump, 400)
	testing.expect(test, abs(rebound - 0.7 * CORNER.rebound_damping) < 1e-2)
}
