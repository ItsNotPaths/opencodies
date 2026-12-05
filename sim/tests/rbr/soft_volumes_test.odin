package tests

import "core:math/linalg"
import "core:slice"
import "core:testing"
import sim "../../rbr"

UNTURNED :: [3][3]f32{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}

// A car of a 2 m cube hull centred on its origin, and nothing more: the soft volumes read only its hull and pose.
@(private = "file")
cube_car :: proc(test: ^testing.T) -> sim.Car {
	return {hull = cube_hull(test, {})}
}

@(private = "file")
soft_level :: proc(volumes: ..sim.Soft_Volume) -> (level: sim.Level) {
	level.soft_volumes = slice.clone(volumes, context.temp_allocator) // the arguments live only for the call
	boxes := make([][2][2]f32, len(volumes), context.temp_allocator)
	for volume, index in volumes do boxes[index] = sim.soft_volume_box(volume)
	level.soft_grid = sim.build_box_grid(boxes, context.temp_allocator)
	return
}

@(private = "file")
car_at :: proc(position: [3]f32) -> (state: sim.Car_State) {
	state.body = {position = position, orientation = 1}
	return
}

@(test)
a_soft_box_pushes_the_car_out :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car := cube_car(test)
	// a snow wall 5 by 6 by 1 m, 0.5 m into the car's east side
	wall := sim.Soft_Volume{sim.Soft_Box{{3, 0, 0}, UNTURNED, {2.5, 3, 0.5}}, false}
	level := soft_level(wall)
	events: sim.Events
	state := car_at({0, 0, 0})
	push := sim.soft_push(car, level, &state, &events)
	testing.expectf(test, push.x < 0 && abs(push.y) < 1e-3 && abs(push.z) < 1e-3, "pushed %v", push)
	testing.expect(test, linalg.length(push) <= sim.SOFT_PUSH)
	// a bush the car's corner reaches into eases it away, far more gently than a wall
	bush := soft_level(sim.Soft_Volume{sim.Soft_Sphere{{2, 2, 0}, 1.5}, false})
	state = car_at({0, 0, 0})
	eased := sim.soft_push(car, bush, &state, &events)
	testing.expectf(test, linalg.dot(eased, [3]f32{2, 2, 0}) < 0, "eased %v", eased)
	testing.expectf(test, linalg.length(eased) < 0.2 * linalg.length(push), "eased %v against the wall's %v", eased, push)
	state = car_at({-10, 0, 0})
	testing.expect_value(test, sim.soft_push(car, level, &state, &events), [3]f32{})
	testing.expect_value(test, events.count, 0)
}

@(test)
entering_a_spectator_area_is_reported_once_each_time :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car := cube_car(test)
	// 40 m square: filed in many grid cells
	area := sim.Soft_Volume{sim.Soft_Box{{0, 30, 0}, UNTURNED, {20, 20, 2}}, true}
	level := soft_level(area)
	events: sim.Events
	state := car_at({0, 0, 0})
	// out, in, still in, in on a corner of four of its cells, out, in again
	for place in ([?][2]f32{{0, 0}, {4, 10}, {4, 12}, {4, 34}, {0, 0}, {4, 10}}) {
		state.body.position = {place.x, place.y, 0}
		push := sim.soft_push(car, level, &state, &events)
		testing.expectf(test, linalg.length(push) <= sim.SOFT_PUSH + 1e-3, "at %v pushed %v", place, push)
	}
	testing.expect_value(test, events.count, 2)
	for event in events.list[:events.count] do testing.expect_value(test, event, sim.Event(sim.Spectator_Area_Entered{0}))
}
