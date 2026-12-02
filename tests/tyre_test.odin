package tests

import "core:testing"
import sim "../sim"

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
