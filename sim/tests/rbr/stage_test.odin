package tests

import "core:testing"
import sim "../../rbr"

// a straight road along x, a control point every 2 m
straight_route :: proc() -> [11]sim.Route_Point {
	line: [11]sim.Route_Point
	for &point, index in line {
		point = {position = {2 * f32(index), 0, 0}, direction = {2, 0, 0}, distance = 2 * f32(index)}
	}
	return line
}

@(test)
route_stays_on_the_road_past_its_ends :: proc(test: ^testing.T) {
	line := straight_route()
	testing.expect_value(test, sim.route_distance(line[:], 3.5), 7)
	testing.expect_value(test, sim.route_distance(line[:], 12), 20)
	testing.expect_value(test, sim.route_distance(line[:], -0.5), 0)
	testing.expect_value(test, sim.route_position(line[:], 12), [3]f32{20, 0, 0})
	testing.expect_value(test, sim.route_position(line[:], -0.5), [3]f32{0, 0, 0})
}

@(test)
nearest_progress_finds_the_car_beside_the_road :: proc(test: ^testing.T) {
	line := straight_route()
	testing.expect(test, abs(sim.nearest_progress(line[:], {7.3, 1, 0}, 3) - 3.65) < 0.01)
	// just behind a control point the search steps back a segment
	testing.expect(test, abs(sim.nearest_progress(line[:], {5.9, -1, 0}, 3) - 2.95) < 0.01)
}

STAGE_LINES :: sim.Stage_Lines{start = 10, finish = 200, splits = {0 = 100}, split_count = 1}
STAGE_STEP :: f32(0.01)

@(test)
stage_clock_runs_from_the_go_through_the_splits :: proc(test: ^testing.T) {
	clock := sim.Stage_Clock{go = 5}
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0, 4, STAGE_STEP), nil)
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0, 5, STAGE_STEP), sim.Stage_Event(sim.Stage_Start{}))
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 99, 20, STAGE_STEP), nil)
	// past both the split and the finish in one step: one line per step
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 250, 30, STAGE_STEP), sim.Stage_Event(sim.Stage_Split{index = 0, time = 25}))
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 250, 31, STAGE_STEP), sim.Stage_Event(sim.Stage_Finish{time = 26}))
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 260, 32, STAGE_STEP), nil)
	testing.expect_value(test, sim.stage_time(clock, 100), 26)
}

@(test)
crossing_the_start_line_before_the_go_is_a_false_start :: proc(test: ^testing.T) {
	clock := sim.Stage_Clock{go = 5}
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 11, 1, STAGE_STEP), sim.Stage_Event(sim.Stage_Start{false_start = true, from_go = -4}))
	testing.expect_value(test, sim.stage_time(clock, 3), 2)
}

@(test)
rolling_just_before_the_go_is_a_false_start :: proc(test: ^testing.T) {
	clock := sim.Stage_Clock{go = 5}
	// 1 m/s, too early to count
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0.01, 3, STAGE_STEP), nil)
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0.02, 4, STAGE_STEP), sim.Stage_Event(sim.Stage_Start{false_start = true, from_go = -1}))
}

@(test)
stuck_sampling_counts_slow_samples_while_the_clock_runs :: proc(test: ^testing.T) {
	sampler: sim.Stuck_Sampler
	waiting := sim.Stage_Clock{}
	testing.expect_value(test, sim.sample_stuck(&sampler, waiting, 0), nil)
	running := sim.Stage_Clock{phase = .Running}
	for _ in 1 ..< sim.STUCK_SAMPLE_STEPS {
		testing.expect_value(test, sim.sample_stuck(&sampler, running, 0), nil)
	}
	testing.expect_value(test, sim.sample_stuck(&sampler, running, 1), Maybe(int)(1))
	for _ in 1 ..< sim.STUCK_SAMPLE_STEPS do sim.sample_stuck(&sampler, running, 1)
	testing.expect_value(test, sim.sample_stuck(&sampler, running, -9), Maybe(int)(0))
	finished := sim.Stage_Clock{phase = .Finished}
	for _ in 0 ..< 2 * sim.STUCK_SAMPLE_STEPS {
		testing.expect_value(test, sim.sample_stuck(&sampler, finished, -9), nil)
	}
}

// entry edge along y = 0, barrier along y = 10
BRAKE_WALL_CORNERS :: [4][2]f32{{0, 0}, {0, 10}, {10, 0}, {10, 10}}

@(test)
brake_wall_depth_ramps_up_to_the_barrier :: proc(test: ^testing.T) {
	quads := []sim.Brake_Wall_Quad{{corners = BRAKE_WALL_CORNERS, kind = .Water}}
	hit, inside := sim.find_brake_wall(quads, {5, 8, 3}).(sim.Brake_Wall_Contact)
	testing.expect(test, inside)
	testing.expect_value(test, hit.normal, [3]f32{0, -1, 0})
	testing.expect_value(test, hit.distance, 2)
	testing.expect(test, abs(hit.depth - 0.8) < 1e-6)
	testing.expect(test, hit.water)
	testing.expect_value(test, sim.find_brake_wall(quads, {5, 12, 0}), nil)
	testing.expect_value(test, sim.find_brake_wall(quads, {-1, 5, 0}), nil)
}

@(test)
penetration_wall_does_not_push :: proc(test: ^testing.T) {
	quads := []sim.Brake_Wall_Quad{{corners = BRAKE_WALL_CORNERS, kind = .Penetration}, {corners = BRAKE_WALL_CORNERS}}
	testing.expect_value(test, sim.find_brake_wall(quads, {5, 5, 0}), sim.Brake_Wall_Hit(sim.Brake_Wall_Penetration{}))
}

@(test)
only_going_out_past_a_wall_barrier_is_a_crossing :: proc(test: ^testing.T) {
	quads := []sim.Brake_Wall_Quad{{corners = BRAKE_WALL_CORNERS, kind = .Water}, {corners = BRAKE_WALL_CORNERS}}
	testing.expect_value(test, sim.crossed_barrier(quads, {5, 8, 0}, {5, 12, 0}), Maybe(int)(1))
	// from the road side of the slab straight through, in one fast step
	testing.expect_value(test, sim.crossed_barrier(quads, {5, -3, 0}, {6, 30, 0}), Maybe(int)(1))
	testing.expect_value(test, sim.crossed_barrier(quads, {5, 12, 0}, {5, 8, 0}), nil)
	testing.expect_value(test, sim.crossed_barrier(quads, {5, 2, 0}, {5, 9, 0}), nil)
	// past the barrier edge's end
	testing.expect_value(test, sim.crossed_barrier(quads, {12, 8, 0}, {12, 12, 0}), nil)
	testing.expect_value(test, sim.crossed_barrier(quads, {5, 10, 0}, {5, 10, 0}), nil)
}

@(test)
only_coming_into_a_penetration_quad_is_an_entry :: proc(test: ^testing.T) {
	beside := [4][2]f32{{10, 0}, {10, 10}, {20, 0}, {20, 10}}
	quads := []sim.Brake_Wall_Quad{{corners = BRAKE_WALL_CORNERS}, {corners = BRAKE_WALL_CORNERS, kind = .Penetration}, {corners = beside, kind = .Penetration}}
	testing.expect_value(test, sim.entered_penetration(quads, {5, -2, 0}, {5, 2, 0}), Maybe(int)(1))
	testing.expect_value(test, sim.entered_penetration(quads, {5, 2, 0}, {5, 4, 0}), nil)
	// from one quad into the one beside it is still inside the bounds
	testing.expect_value(test, sim.entered_penetration(quads, {9, 5, 0}, {11, 5, 0}), nil)
	testing.expect_value(test, sim.entered_penetration(quads, {5, 4, 0}, {5, -2, 0}), nil)
}

@(test)
stage_goes_after_the_countdown :: proc(test: ^testing.T) {
	clock := sim.rest_stage_clock()
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0, sim.COUNTDOWN - 2, STAGE_STEP), nil)
	testing.expect_value(test, sim.tick_stage(STAGE_LINES, &clock, 0, sim.COUNTDOWN, STAGE_STEP), sim.Stage_Event(sim.Stage_Start{}))
}

@(test)
progress_at_distance_undoes_route_distance :: proc(test: ^testing.T) {
	route := []sim.Route_Point{{distance = 0}, {distance = 18}, {distance = 44}, {distance = 63.5}}
	for distance in ([]f32{0, 9, 18, 30, 63.5}) {
		testing.expect_value(test, sim.route_distance(route, sim.progress_at_distance(route, distance)), distance)
	}
	testing.expect_value(test, sim.progress_at_distance(route, -5), 0)
	testing.expect_value(test, sim.progress_at_distance(route, 100), 3)
}
