package tests

import "core:math/linalg"
import "core:testing"
import importer "../import"
import loader "../loader"
import sim "../sim"

// A metre cube centred on its origin.
CUBE_CORNERS := [?][3]f32{{-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, {-0.5, 0.5, -0.5}, {0.5, 0.5, -0.5}, {-0.5, -0.5, 0.5}, {0.5, -0.5, 0.5}, {-0.5, 0.5, 0.5}, {0.5, 0.5, 0.5}}

// Flat gravel with cubes of 10 kg that sleep after 0.5 s still, one resting at each place.
@(private = "file")
cube_level :: proc(test: ^testing.T, places: ..[3]f32) -> sim.Level {
	hull, problem := loader.prop_hull(CUBE_CORNERS[:], context.temp_allocator)
	testing.expect_value(test, problem, "")
	level := sim.Level {
		ground       = FLAT_GRAVEL[:],
		ground_grid  = sim.build_ground_grid(FLAT_GRAVEL[:], context.temp_allocator),
		surface_maps = FLAT_SURFACE_MAPS[:],
		materials    = FLAT_MATERIALS[:],
		prop_shapes  = make([]sim.Prop_Shape, 1, context.temp_allocator),
		prop_bodies  = make([]sim.Prop_Body, 1, context.temp_allocator),
		props        = make([]sim.Level_Prop, len(places), context.temp_allocator),
	}
	level.prop_shapes[0] = {hull, 0}
	level.prop_bodies[0] = {body = cube_body(0.1), sleep = sim.Prop_Sleep{0.5, 0.1, 0.2}}
	for place, index in places do level.props[index] = {rest = {place, 1}, scale = 1}
	return level
}

// A solid metre cube: its inertia about each axis is m / 6.
@(private = "file")
cube_body :: proc(inverse_mass: f32) -> sim.Body {
	turn := 6 * inverse_mass
	return {inverse_mass = inverse_mass, inverse_inertia = matrix[3, 3]f32{turn, 0, 0, 0, turn, 0, 0, 0, turn}}
}

// The car at 10 m/s into a cube: a light one is knocked away and barely slows it, a heavy one takes most of its speed.
@(private = "file")
speed_after_hitting :: proc(test: ^testing.T, car: ^sim.Car, tyre: sim.Tyre, inverse_mass: f32) -> (car_speed, prop_moved: f32) {
	// a 2 m cube for its hull, its bottom clear of the ground with the car on its wheels
	hull, problem := importer.import_hull({cube_hull()}, {0.5, 0, 1.3}, context.temp_allocator)
	testing.expect_value(test, problem, "")
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre, world.assists = car^, tyre, {.Clutch_Help}
	world.car.hull = hull
	world.level = cube_level(test, {0, -6, 0.5})
	world.level.prop_bodies[0].body = cube_body(inverse_mass)
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	put_in_world(test, world)
	defer sim.end_world(world.world, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events) // settle on the wheels
	world.car_state.body.velocity = {0, -10, 0}
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events)
	moved := linalg.distance(sim.prop_pose(world.world, 0).position, [3]f32{0, -6, 0.5})
	return linalg.length(world.car_state.body.velocity), moved
}

@(test)
the_car_knocks_light_props_away_and_is_stopped_by_heavy_ones :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	light_speed, light_moved := speed_after_hitting(test, car, tyre, 0.3) // a cone's mass
	heavy_speed, heavy_moved := speed_after_hitting(test, car, tyre, 0.00025) // a concrete pig's
	testing.expectf(test, light_speed > 8 && light_moved > 2, "light: car %.2f m/s, prop moved %.2f m", light_speed, light_moved)
	testing.expectf(test, heavy_speed < 4, "heavy: car %.2f m/s, prop moved %.2f m", heavy_speed, heavy_moved)
}

// A 6 by 6 m slab 0.3 m high resting at the origin, for a car to stand on.
@(private = "file")
slab_level :: proc(test: ^testing.T, wheels_pass: bool) -> sim.Level {
	level := cube_level(test, {0, 0, 0.15})
	level.props[0].scale = {6, 6, 0.3}
	level.prop_bodies[0].wheels_pass = wheels_pass
	return level
}

@(private = "file")
standing_height :: proc(test: ^testing.T, car: ^sim.Car, tyre: sim.Tyre, level: sim.Level) -> f32 {
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre, world.assists = car^, tyre, {.Clutch_Help}
	world.level = level
	// a 2 m cube for its hull, all above the centre of gravity: clear of the slab on either side of it
	hull, problem := importer.import_hull({cube_hull()}, {}, context.temp_allocator)
	testing.expect_value(test, problem, "")
	for &point in hull.points do point.z += 1
	world.car.hull = hull
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.9}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	put_in_world(test, world)
	defer sim.end_world(world.world, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< 300 do sim.step_once(world, {}, &events)
	return world.car_state.body.position.z
}

@(test)
wheels_ride_on_props_but_not_on_ones_they_pass :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	riding := standing_height(test, car, tyre, slab_level(test, false))
	passing := standing_height(test, car, tyre, slab_level(test, true))
	testing.expectf(test, abs(riding - passing - 0.3) < 0.05, "on the slab at %.3f m, through it at %.3f m", riding, passing)
}
