package sim

import "core:math"

// (hole deterministic-math :tags (physics base) :sev missing-system) sin, cos, atan2 and pow come from core:math, which is the browser's Math on the web; ours in plain Odin give the same bits everywhere

// (hole math :tags (physics base) :sev unchecked) curve lookup and gas, ported; not yet checked against the original; ledger: ledger/math.txt

// A piecewise linear curve over a fixed axis, flat past both ends. The axis rises strictly.
sample_curve :: proc(axis: [$Count]f32, values: [Count]f32, position: f32) -> f32 where Count >= 2 {
	if position <= axis[0] do return values[0]
	for index in 1 ..< Count {
		if position < axis[index] {
			fraction := (position - axis[index - 1]) / (axis[index] - axis[index - 1])
			return (1 - fraction) * values[index - 1] + fraction * values[index]
		}
	}
	return values[Count - 1]
}

AIR_GAS_CONSTANT :: 287 // J/(kg K)

// Air in a fixed volume, as an ideal gas: pressure * volume = mass * gas_constant * temperature.
Gas :: struct {
	mass:        f32, // kg
	temperature: f32, // K
	pressure:    f32, // Pa
	volume:      f32, // m3
}

// air; the original compressed and expanded with 1.5 and capped flow with 1.4, so a vent never settled at the
// outside pressure. Both use 1.4 here.
ADIABATIC_INDEX :: 1.4

// what an emptied gas keeps, so pressure and temperature stay defined
GAS_TRACE :: 1e-5

gas_pressure :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.mass / gas.volume * gas.temperature * gas_constant
}

gas_temperature :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.volume * gas.pressure / (gas.mass * gas_constant)
}

gas_volume :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.temperature / gas.pressure * gas.mass * gas_constant
}

// heat at a fixed volume: the temperature rises, then the pressure follows
heat_gas :: proc(gas: ^Gas, heat: f32, heat_capacity: f32, gas_constant: f32) {
	gas.temperature += heat / heat_capacity
	gas.pressure = gas_pressure(gas^, gas_constant)
}

// takes mass out with no heat exchanged; the rest expands to fill the volume
remove_gas :: proc(gas: ^Gas, mass: f32, gas_constant: f32) {
	if mass >= gas.mass {
		gas^ = {mass = GAS_TRACE, temperature = GAS_TRACE, pressure = GAS_TRACE, volume = gas.volume}
		return
	}
	left := gas.mass - mass
	gas.pressure *= math.pow(left / gas.mass, ADIABATIC_INDEX)
	gas.mass = left
	gas.temperature = gas_temperature(gas^, gas_constant)
}

// lets up to mass out toward a lower outside pressure, never so much that the gas left inside drops below it.
// Returns the mass that left.
vent_gas :: proc(gas: ^Gas, mass: f32, outside_pressure: f32, gas_constant: f32) -> f32 {
	if outside_pressure >= gas.pressure do return 0
	most := gas.mass * (1 - math.pow(outside_pressure / gas.pressure, 1 / ADIABATIC_INDEX))
	moved := min(mass, most)
	remove_gas(gas, moved, gas_constant)
	return moved
}

// pours another gas in: the two mix at their mass weighted temperature, then squeeze into this volume with no heat
// exchanged
merge_gas :: proc(gas: ^Gas, other: Gas, gas_constant: f32) {
	total := gas.mass + other.mass
	mixed := (other.temperature * other.mass + gas.temperature * gas.mass) / total
	both_volumes := gas.volume + other.volume
	squeeze := math.pow(both_volumes / gas.volume, ADIABATIC_INDEX)
	gas.pressure = squeeze * total * gas_constant * mixed / both_volumes
	gas.mass = total
	gas.temperature = gas_temperature(gas^, gas_constant)
}

// The next number in 0 to 1 from a seed kept in the sim's state, the same on every machine. The original used
// its own LCG with a modulus of 100001; this is the common Numerical Recipes one, read from its top 24 bits.
next_random :: proc(seed: ^u32) -> f32 {
	seed^ = seed^ * 1664525 + 1013904223
	return f32(seed^ >> 8) / (1 << 24)
}
