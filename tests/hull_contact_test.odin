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
	state = sim.rest_car(car^, .Full, {0, 0, height}, orientation)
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

// Rolling over drove a wheel's hub under the slope; the tyre then pressed in deeper than it is wide and went NaN.
@(test)
wheel_with_its_hub_under_the_ground_stays_a_number :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	state := sim.rest_car(car^, .Full, {0, 0, -0.43}, 1) // the hubs 0.6 m under flat gravel
	state.recovery.phase = sim.Driving{}
	drive(car, tyre, &state, {}, sim.STEP_TIME)
	body := state.body
	testing.expectf(test, !math.is_nan(body.position.z) && !math.is_nan(body.orientation.w) && !math.is_nan(body.angular_velocity.x), "%v", body)
	for wheel, corner in state.wheels do testing.expectf(test, !math.is_nan(wheel.tyre.carcass_temperature), "%v tyre %v", corner, wheel.tyre)
}

// Rolled almost onto its side, a tyre lies on its sidewall; it must not throw the car up as if pressed through its tread.
@(test)
car_on_its_side_is_not_thrown_up_by_its_tyres :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	roll := f32(82) * math.PI / 180 // left side down
	state := sim.rest_car(car^, .Full, {0, 0, 0.86}, quaternion(w = math.cos(roll / 2), x = 0, y = math.sin(roll / 2), z = 0)) // left hubs 0.1 m up
	state.recovery.phase = sim.Driving{}
	drive(car, tyre, &state, {}, 0.05)
	testing.expectf(test, state.body.velocity.z < 0.5, "thrown up at %v m/s", state.body.velocity.z)
}

// Roof down onto the gravel at 8 m/s: the cube's faces are body zone 9 and part zones 1 to 4, whose brakes give at
// any real hit.
@(test)
hard_landing_damages_the_car_unless_damage_is_off :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	hull, problem := importer.import_hull({cube_hull()}, {0.5, 0, 2}, context.temp_allocator)
	if !testing.expect_value(test, problem, "") do return
	car.hull = hull
	car.damage[9].dent_scale = 0.0005
	for zone in 1 ..= 4 do car.damage[zone] = {entries = {0 = {effect = .Brakes, threshold = 100}}, entry_count = 1}
	roof_down := quaternion128(quaternion(w = 0, x = 0, y = 1, z = 0))
	for mode in ([]sim.Damage_Mode{.Full, .Off}) {
		state := sim.rest_car(car^, mode, {0, 0, 1.5}, roof_down)
		state.recovery.phase = sim.Driving{}
		state.body.velocity = {0, 0, -8}
		drive(car, tyre, &state, {}, 0.5)
		testing.expectf(test, (state.damage.dents[9] > 0) == (mode != .Off), "%v: dent %v", mode, state.damage.dents[9])
		testing.expectf(test, state.drivetrain_health.brakes == (mode == .Off), "%v: brakes %v", mode, state.drivetrain_health.brakes)
	}
}
