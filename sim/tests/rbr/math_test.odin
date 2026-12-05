package tests

import "core:math"
import "core:testing"
import sim "../../rbr"

AXIS :: [4]f32{0, 150000, 300000, 500000}
VALUES :: [4]f32{0.5, 1, 0.8, 0.2}
AIR :: f32(287) // J/(kg K)

close :: proc(value, wanted: f32) -> bool {
	return abs(value - wanted) <= 1e-5 * max(abs(wanted), 1)
}

// flat past both ends, exact at the axis points, a straight line between them
@(test)
curve_follows_its_points :: proc(test: ^testing.T) {
	testing.expect_value(test, sim.sample_curve(AXIS, VALUES, -1e9), 0.5)
	testing.expect_value(test, sim.sample_curve(AXIS, VALUES, 9e9), 0.2)
	axis, values := AXIS, VALUES
	for index in 0 ..< 4 do testing.expect_value(test, sim.sample_curve(axis, values, axis[index]), values[index])
	testing.expect(test, close(sim.sample_curve(AXIS, VALUES, 400000), 0.5))
}

// odd inputs still land on the curve, never past its ends
@(test)
curve_holds_odd_inputs :: proc(test: ^testing.T) {
	testing.expect_value(test, sim.sample_curve(AXIS, VALUES, math.inf_f32(-1)), 0.5)
	testing.expect_value(test, sim.sample_curve(AXIS, VALUES, math.inf_f32(1)), 0.2)
	value := sim.sample_curve(AXIS, VALUES, math.nan_f32())
	testing.expect(test, value >= 0.2 && value <= 1, "nan left the curve")
	testing.expect_value(test, sim.sample_curve([2]f32{0, 1}, [2]f32{3, 7}, 0.25), 4)
}

fresh :: proc() -> sim.Gas {
	gas := sim.Gas{mass = 0.01, temperature = 300, volume = 0.03}
	gas.pressure = sim.gas_pressure(gas, AIR)
	return gas
}

// asked for more than can leave, a vent stops where the inside meets the outside pressure
@(test)
vent_settles_at_outside_pressure :: proc(test: ^testing.T) {
	gas := fresh()
	outside := gas.pressure / 3
	moved := sim.vent_gas(&gas, 1, outside, AIR)
	testing.expect(test, moved > 0 && moved < 0.01)
	testing.expect(test, close(gas.pressure, outside))
	testing.expect_value(test, sim.vent_gas(&gas, 1, outside * 2, AIR), 0)
}

// taking mass out conserves it and keeps the gas law; taking all of it leaves a trace, not a hole
@(test)
remove_keeps_the_gas_law :: proc(test: ^testing.T) {
	gas := fresh()
	sim.remove_gas(&gas, 0.004, AIR)
	testing.expect(test, close(gas.mass, 0.006))
	testing.expect(test, close(gas.pressure, sim.gas_pressure(gas, AIR)))
	testing.expect(test, gas.temperature < 300, "expanding gas did not cool")

	sim.remove_gas(&gas, 1, AIR)
	testing.expect_value(test, gas.mass, sim.GAS_TRACE)
	testing.expect_value(test, gas.volume, 0.03)
	testing.expect(test, !math.is_nan(gas.temperature) && !math.is_nan(gas.pressure))
}

// merging conserves mass, keeps the gas law, and squeezing warms
@(test)
merge_keeps_the_gas_law :: proc(test: ^testing.T) {
	gas := fresh()
	other := fresh()
	sim.merge_gas(&gas, other, AIR)
	testing.expect(test, close(gas.mass, 0.02))
	testing.expect(test, close(gas.pressure, sim.gas_pressure(gas, AIR)))
	testing.expect(test, gas.temperature > 300, "squeezed gas did not warm")
}

// heat at a fixed volume raises temperature by heat over capacity, and pressure with it
@(test)
heat_raises_pressure :: proc(test: ^testing.T) {
	gas := fresh()
	before := gas.pressure
	sim.heat_gas(&gas, 718, 7.18, AIR)
	testing.expect(test, close(gas.temperature, 400))
	testing.expect(test, close(gas.pressure, before * 4 / 3))
}
