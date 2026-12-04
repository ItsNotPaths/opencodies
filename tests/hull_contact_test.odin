package tests

import "core:math"
import "core:testing"
import importer "../import"
import sim "../sim"

@(test)
ground_cast_meets_only_the_front_of_a_face :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// two layers of flat ground, at 0 and at -1
	ground := [?]sim.Ground_Triangle {
		{corners = {{-10, -10, 0}, {10, -10, 0}, {10, 10, 0}}},
		{corners = {{-10, -10, -1}, {10, -10, -1}, {10, 10, -1}}},
	}
	level := sim.Level {
		ground       = ground[:],
		ground_grid  = sim.build_ground_grid(ground[:], context.temp_allocator),
		surface_maps = FLAT_SURFACE_MAPS[:],
		materials    = FLAT_MATERIALS[:],
	}
	hit, found := sim.ground_cast(level, {5, -5, 2}, {5, -5, -2})
	testing.expect(test, found)
	testing.expect_value(test, hit.fraction, 0.5) // the upper layer, the nearer
	testing.expect_value(test, hit.normal, [3]f32{0, 0, 1})
	_, from_below := sim.ground_cast(level, {5, -5, -0.5}, {5, -5, 0.5})
	testing.expect(test, !from_below)
}

// The Xsara with a 2 m cube for its hull, dropped onto flat gravel.
@(private = "file")
drop :: proc(test: ^testing.T, height, speed: f32, orientation: quaternion128, seconds: f32, steps_before: u32 = 0) -> (state: sim.Car_State, built: bool) {
	car, tyre := built_xsara(test) or_return
	hull, problem := importer.import_hull({cube_hull()}, {0.5, 0, 2}, context.temp_allocator) // centred on the body
	testing.expect_value(test, problem, "")
	car.hull = hull
	state = sim.rest_car(car^, {0, 0, height}, orientation)
	state.recovery.phase = sim.Driving{}
	state.body.velocity = {0, 0, -speed}
	state.steps = steps_before
	drive(car, tyre, &state, {}, seconds)
	return state, true
}

@(test)
car_on_its_roof_rests_on_the_ground :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	roof_down := quaternion128(quaternion(w = 0, x = 0, y = 1, z = 0))
	state, built := drop(test, 1.5, 0, roof_down, 3)
	if !built do return
	z := state.body.position.z
	// the cube's face 1 m from its centre, a few cm sunk into the springs; the wheels point at the sky
	testing.expectf(test, !math.is_nan(z) && z > 0.95 && z < 1.05, "height %v", z)
	testing.expectf(test, abs(state.body.velocity.z) < 0.1, "still moving %v m/s", state.body.velocity.z)
}

@(test)
fast_car_does_not_pass_through_the_ground :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// the first step is a pass step, and in it the whole hull goes through: 2.8 m, more than it is tall
	state, built := drop(test, 1.2, 400, 1, 0.1, steps_before = sim.COLLISION_EVERY - 1)
	if !built do return
	testing.expectf(test, state.body.position.z > 0.5, "height %v", state.body.position.z)
}

