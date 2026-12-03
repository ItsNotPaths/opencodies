package tests

import "core:math"
import "core:math/linalg"
import "core:testing"
import sim "../sim"

RECOVERY_STEP :: f32(1.0 / 256)
WALLS :: sim.Brake_Walls{buffer = 2, factor = 2}

@(test)
brake_wall_stops_the_car_before_it :: proc(test: ^testing.T) {
	wall := sim.Brake_Wall_Contact{normal = {1, 0, 0}, distance = 10}
	velocity := [3]f32{-20, 5, 0}
	for _ in 0 ..< 2000 {
		velocity = sim.brake_wall_push(WALLS, wall, velocity, RECOVERY_STEP)
		wall.distance += velocity.x * RECOVERY_STEP
		testing.expect(test, wall.distance > WALLS.buffer, "the car braked into the buffer")
		if wall.distance <= WALLS.buffer do return
	}
	testing.expect(test, velocity.x >= 0, "still closing on the wall")
	testing.expect_value(test, velocity.y, 5)

	// inside the buffer all closing speed goes at once; leaving is free
	wall.distance = 1
	testing.expect_value(test, sim.brake_wall_push(WALLS, wall, {-3, 5, 0}, RECOVERY_STEP), [3]f32{0, 5, 0})
	testing.expect_value(test, sim.brake_wall_push(WALLS, wall, {3, 5, 0}, RECOVERY_STEP), [3]f32{3, 5, 0})
}

@(test)
respawn_waits_then_parks :: proc(test: ^testing.T) {
	state: sim.Recovery_State
	driver := sim.Controls{steering = 0.5, throttle = 1}
	for _ in 0 ..< 384 do sim.update_recovery_timers(&state, 1, nil, RECOVERY_STEP)
	sim.request_respawn(&state)
	testing.expect_value(test, sim.held_controls(state, driver), sim.Controls{handbrake = 1})

	placements := 0
	steps := 0
	for _ in 0 ..< 64 {
		_, placed := sim.update_respawn(&state, RECOVERY_STEP).?
		if placed do placements += 1
		steps += 1
	}
	sim.request_respawn(&state) // ignored: one is already waiting
	tilted := false
	for placements == 0 && steps < 1000 {
		if placement, placed := sim.update_respawn(&state, RECOVERY_STEP).?; placed {
			placements += 1
			tilted = placement.tilted
		}
		steps += 1
	}
	testing.expect_value(test, steps, 128) // 0.5 s frozen
	testing.expect(test, tilted, "a car that was in the air is put down tilted")

	parked := 0
	for {
		testing.expect_value(test, sim.held_controls(state, driver), sim.Controls{handbrake = 1})
		_, placed := sim.update_respawn(&state, RECOVERY_STEP).?
		if placed do placements += 1
		parked += 1
		if _, driving := state.phase.(sim.Driving); driving || parked > 2000 do break
	}
	testing.expect_value(test, parked, 1024) // 4 s parked
	testing.expect_value(test, placements, 1)
	testing.expect_value(test, sim.held_controls(state, driver), driver)
}

@(test)
water_time_restarts_out_of_the_water :: proc(test: ^testing.T) {
	state: sim.Recovery_State
	water := sim.Brake_Wall_Contact{normal = {1, 0, 0}, distance = 1, depth = 0.8, water = true}
	for _ in 0 ..< 230 do sim.update_recovery_timers(&state, 4, water, RECOVERY_STEP)
	sim.update_recovery_timers(&state, 4, nil, RECOVERY_STEP)
	for _ in 0 ..< 230 do sim.update_recovery_timers(&state, 4, water, RECOVERY_STEP)
	testing.expect(test, !sim.stuck_in_water(state, true, 60), "a short second dip respawned the car")

	for _ in 0 ..< 30 do sim.update_recovery_timers(&state, 4, water, RECOVERY_STEP)
	testing.expect(test, sim.stuck_in_water(state, true, 60))
	testing.expect(test, !sim.stuck_in_water(state, false, 60))
	testing.expect(test, !sim.stuck_in_water(state, true, 4))

	shallow := water
	shallow.depth = 0.4
	sim.update_recovery_timers(&state, 4, shallow, RECOVERY_STEP)
	testing.expect_value(test, state.in_water, 0)
}

@(test)
new_car_starts_parked_for_the_hold :: proc(test: ^testing.T) {
	state := sim.rest_recovery()
	testing.expect_value(test, sim.held_controls(state, {throttle = 1}), sim.Controls{handbrake = 1})
	steps := 0
	for {
		if _, driving := state.phase.(sim.Driving); driving do break
		sim.update_respawn(&state, 0.25)
		steps += 1
	}
	testing.expect_value(test, steps, int(sim.RESPAWN_HOLD / 0.25))
}

@(test)
driver_reset_only_when_nearly_still :: proc(test: ^testing.T) {
	state: sim.Recovery_State
	testing.expect(test, !sim.ask_reset(&state, 2))
	testing.expect_value(test, state.phase, sim.Recovery_Phase(sim.Driving{}))
	testing.expect(test, sim.ask_reset(&state, 1))
	_, waiting := state.phase.(sim.Respawning)
	testing.expect(test, waiting)
}

@(test)
placed_car_faces_along_the_road_above_it :: proc(test: ^testing.T) {
	line := straight_driveline()
	position, orientation := sim.place_car(line[:], 3.5, [3]f32{7, 0, 1}, false)
	testing.expect_value(test, position, [3]f32{7, 0, 1.4})
	forward := linalg.quaternion_mul_vector3(orientation, [3]f32{0, -1, 0})
	up := linalg.quaternion_mul_vector3(orientation, [3]f32{0, 0, 1})
	testing.expect(test, linalg.length(forward - {1, 0, 0}) < 1e-5)
	testing.expect(test, linalg.length(up - {0, 0, 1}) < 1e-5)

	on_line, _ := sim.place_car(line[:], 3.5, nil, false)
	testing.expect_value(test, on_line, [3]f32{7, 0, 0.4})

	tilted_position, tilted := sim.place_car(line[:], 3.5, [3]f32{7, 0, 1}, true)
	testing.expect_value(test, tilted_position, [3]f32{7, 0, 1.8})
	roll := math.acos(linalg.dot(linalg.quaternion_mul_vector3(tilted, [3]f32{0, 0, 1}), [3]f32{0, 0, 1}))
	testing.expect(test, abs(roll - 2 * math.atan(f32(sim.TILT))) < 1e-4)
}
