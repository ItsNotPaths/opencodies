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
	boxes := make([][2][2]f32, len(places), context.temp_allocator)
	for place, index in places {
		level.props[index] = {rest = {place, 1}, scale = 1, reach = linalg.length(CUBE_CORNERS[0])}
		boxes[index] = sim.prop_box(level.props[index])
	}
	level.prop_grid = sim.build_box_grid(boxes, context.temp_allocator)
	return level
}

// A solid metre cube: its inertia about each axis is m / 6.
@(private = "file")
cube_body :: proc(inverse_mass: f32) -> sim.Body {
	turn := 6 * inverse_mass
	return {inverse_mass = inverse_mass, inverse_inertia = matrix[3, 3]f32{turn, 0, 0, 0, turn, 0, 0, 0, turn}}
}

@(test)
a_woken_prop_falls_rests_and_settles :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := cube_level(test, {0, 0, 2})
	world := sim.start_props(level, context.temp_allocator)
	_, woken := sim.wake_prop(level, &world, 0)
	testing.expect(test, woken)
	for _ in 0 ..< 600 do sim.step_props(level, &world, sim.STEP_TIME) // about 4 s
	settled, is_settled := world.states[0].(sim.Settled)
	testing.expect(test, is_settled)
	testing.expect_value(test, world.settled_count, 1)
	// on the ground, give or take the contact springs' sink
	testing.expectf(test, abs(settled.pose.position.z - 0.5) < 0.05, "settled at %v", settled.pose.position)
	for slot in world.slots do testing.expect(test, slot == nil)
}

@(test)
a_full_world_leaves_a_prop_resting :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	places := make([][3]f32, sim.MOST_AWAKE_PROPS + 1, context.temp_allocator)
	for &place, index in places do place = {f32(3 * index), 0, 0.5}
	level := cube_level(test, ..places)
	world := sim.start_props(level, context.temp_allocator)
	for prop in 0 ..< sim.MOST_AWAKE_PROPS {
		_, woken := sim.wake_prop(level, &world, prop)
		testing.expect(test, woken)
	}
	_, woken := sim.wake_prop(level, &world, sim.MOST_AWAKE_PROPS)
	testing.expect(test, !woken)
	_, resting := world.states[sim.MOST_AWAKE_PROPS].(sim.Resting)
	testing.expect(test, resting)
}

@(test)
props_near_finds_each_prop_once :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// the first cube sets the grid's corner near 0, so the second, on a cell corner, covers four cells; one far off
	level := cube_level(test, {0.9, 0.9, 0.5}, {8, 8, 0.5}, {100, 100, 0.5})
	world := sim.start_props(level, context.temp_allocator)
	found: [8]int
	testing.expect_value(test, sim.props_near(level, world, {{4, 4}, {16, 16}}, found[:]), 1)
	testing.expect_value(test, sim.props_near(level, world, {{50, 50}, {60, 60}}, found[:]), 0)
	// a settled prop is found where it settled, not where it rested
	world.states[2] = sim.Settled{{{10, 10, 0.5}, 1}}
	world.settled[0] = 2
	world.settled_count = 1
	testing.expect_value(test, sim.props_near(level, world, {{4, 4}, {16, 16}}, found[:]), 2)
}

@(test)
hull_overlap_finds_the_way_out :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	hull, _ := loader.prop_hull(CUBE_CORNERS[:], context.temp_allocator)
	moved :: proc(by: [3]f32, turn: quaternion128 = 1) -> (points: [8][3]f32) {
		for corner, index in CUBE_CORNERS do points[index] = by + linalg.quaternion_mul_vector3(turn, corner)
		return
	}
	// side by side and flush, 0.2 m into each other: no corner lies inside the other
	first, second := moved({0.8, 0, 0}), moved({0, 0, 0})
	contact, touches := sim.hull_overlap(hull, first[:], hull, second[:])
	testing.expect(test, touches)
	testing.expect(test, abs(contact.depth - 0.2) < 1e-5)
	testing.expect(test, linalg.distance(contact.normal, [3]f32{1, 0, 0}) < 1e-5)
	testing.expect(test, abs(contact.point.x - 0.4) < 1e-5)
	apart := moved({1.1, 0, 0})
	_, near_miss := sim.hull_overlap(hull, apart[:], hull, second[:])
	testing.expect(test, !near_miss)
	// turned an eighth about z, a corner 0.1 m into the other's face
	turned := moved({0.5 + 0.5 * linalg.SQRT_TWO - 0.1, 0, 0}, linalg.quaternion_angle_axis(f32(linalg.PI / 4), [3]f32{0, 0, 1}))
	corner, corner_touches := sim.hull_overlap(hull, turned[:], hull, second[:])
	testing.expect(test, corner_touches)
	testing.expect(test, abs(corner.depth - 0.1) < 1e-4)
	testing.expect(test, linalg.distance(corner.normal, [3]f32{1, 0, 0}) < 1e-4)
}

// The world's contacts for the sim's car and level as they are now; end_world after.
use_world :: proc(test: ^testing.T, world: ^sim.Sim) {
	link, started := sim.start_world(world.car, world.level, world.car_state.body, context.temp_allocator)
	testing.expect(test, started)
	world.world = link
	testing.expect(test, sim.set_contacts(world, .World))
}

// The car at 10 m/s into a cube: a light one is knocked away and barely slows it, a heavy one takes most of its speed.
@(private = "file")
speed_after_hitting :: proc(test: ^testing.T, car: ^sim.Car, tyre: sim.Tyre, inverse_mass: f32, contacts: sim.Contacts) -> (car_speed, prop_moved: f32) {
	// a 2 m cube for its hull, its bottom clear of the ground with the car on its wheels
	hull, problem := importer.import_hull({cube_hull()}, {0.5, 0, 1.3}, context.temp_allocator)
	testing.expect_value(test, problem, "")
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre, world.assists = car^, tyre, {.Clutch_Help}
	world.car.hull = hull
	world.level = cube_level(test, {0, -6, 0.5})
	world.level.prop_bodies[0].body = cube_body(inverse_mass)
	world.props = sim.start_props(world.level, context.temp_allocator)
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	if contacts == .World do use_world(test, world)
	defer if link, started := world.world.?; started do sim.end_world(link, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events) // settle on the wheels
	world.car_state.body.velocity = {0, -10, 0}
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events)
	moved := linalg.distance(sim.current_prop_pose(world, 0).position, [3]f32{0, -6, 0.5})
	return linalg.length(world.car_state.body.velocity), moved
}

@(test)
the_car_knocks_light_props_away_and_is_stopped_by_heavy_ones :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	for contacts in sim.Contacts {
		light_speed, light_moved := speed_after_hitting(test, car, tyre, 0.3, contacts) // a cone's mass
		heavy_speed, heavy_moved := speed_after_hitting(test, car, tyre, 0.00025, contacts) // a concrete pig's
		testing.expectf(test, light_speed > 8 && light_moved > 2, "%v light: car %.2f m/s, prop moved %.2f m", contacts, light_speed, light_moved)
		testing.expectf(test, heavy_speed < 4, "%v heavy: car %.2f m/s, prop moved %.2f m", contacts, heavy_speed, heavy_moved)
	}
}

@(test)
a_moving_prop_wakes_and_pushes_the_next :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// the first slides along the ground into the second, 3 m on
	level := cube_level(test, {0, 0, 0.5}, {3, 0, 0.5})
	world := sim.start_props(level, context.temp_allocator)
	slot, woken := sim.wake_prop(level, &world, 0)
	testing.expect(test, woken)
	first := &world.slots[slot].?
	first.state.velocity = {8, 0, 0}
	for _ in 0 ..< 100 do sim.step_props(level, &world, sim.STEP_TIME)
	_, resting := world.states[1].(sim.Resting)
	testing.expect(test, !resting)
	moved := sim.prop_pose(level, world, 1).position.x - 3
	testing.expectf(test, moved > 0.2, "the second moved %.2f m", moved)
	gap := sim.prop_pose(level, world, 1).position.x - sim.prop_pose(level, world, 0).position.x
	testing.expectf(test, gap > 0.9, "the two overlap: centres %.2f m apart", gap)
}

// A 6 by 6 m slab 0.3 m high resting at the origin, for a car to stand on.
@(private = "file")
slab_level :: proc(test: ^testing.T, wheels_pass: bool) -> sim.Level {
	level := cube_level(test, {0, 0, 0.15})
	level.props[0].scale = {6, 6, 0.3}
	level.props[0].reach = linalg.length([3]f32{3, 3, 0.15})
	level.prop_bodies[0].wheels_pass = wheels_pass
	boxes := [1][2][2]f32{sim.prop_box(level.props[0])}
	level.prop_grid = sim.build_box_grid(boxes[:], context.temp_allocator)
	return level
}

@(private = "file")
standing_height :: proc(test: ^testing.T, car: ^sim.Car, tyre: sim.Tyre, level: sim.Level, contacts: sim.Contacts) -> f32 {
	world := new(sim.Sim, context.temp_allocator)
	world.car, world.tyre, world.assists = car^, tyre, {.Clutch_Help}
	world.level = level
	world.props = sim.start_props(level, context.temp_allocator)
	// a 2 m cube for its hull, all above the centre of gravity: clear of the slab on either side of it
	hull, problem := importer.import_hull({cube_hull()}, {}, context.temp_allocator)
	testing.expect_value(test, problem, "")
	for &point in hull.points do point.z += 1
	world.car.hull = hull
	world.car_state = sim.rest_car(car^, .Full, {0, 0, 0.9}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	if contacts == .World do use_world(test, world)
	defer if link, started := world.world.?; started do sim.end_world(link, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< 300 do sim.step_once(world, {}, &events)
	return world.car_state.body.position.z
}

@(test)
wheels_ride_on_props_but_not_on_ones_they_pass :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car, tyre, built := built_xsara(test)
	if !built do return
	for contacts in sim.Contacts {
		riding := standing_height(test, car, tyre, slab_level(test, false), contacts)
		passing := standing_height(test, car, tyre, slab_level(test, true), contacts)
		testing.expectf(test, abs(riding - passing - 0.3) < 0.05, "%v: on the slab at %.3f m, through it at %.3f m", contacts, riding, passing)
	}
}

@(test)
a_prop_that_falls_off_the_level_is_lost_and_frees_its_slot :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := cube_level(test, {1000, 0, 2}) // past the ground's edge at 200 m
	world := sim.start_props(level, context.temp_allocator)
	_, woken := sim.wake_prop(level, &world, 0)
	testing.expect(test, woken)
	for _ in 0 ..< 1000 do sim.step_props(level, &world, sim.STEP_TIME) // 7 s, far past the floor
	_, lost := world.states[0].(sim.Lost)
	testing.expect(test, lost)
	for slot in world.slots do testing.expect(test, slot == nil)
	_, again := sim.wake_prop(level, &world, 0)
	testing.expect(test, !again)
	found: [4]int
	testing.expect_value(test, sim.props_near(level, world, {{-2000, -2000}, {2000, 2000}}, found[:]), 0)
}
