package tests

import "core:math/linalg"
import "core:testing"
import sim "../sim"

ROCK :: sim.Material{impact_friction_slow = 0.6, impact_friction_fast = 1.0, response = sim.Bounce{restitution_slow = 0.2, restitution_fast = 0.6}}
BRUSH :: sim.Material{impact_friction_slow = 0.1, impact_friction_fast = 0.1, response = sim.Give{stiffness = 2000, force_limit = 5000}}
UP :: [3]f32{0, 1, 0}

falling :: proc(velocity: [3]f32) -> sim.Body_State {
	state := at_rest()
	state.velocity = velocity
	return state
}

// a hit bounces by the surface's restitution at that speed; slow hits, soft surfaces and parting contacts get none
@(test)
impact_bounces_by_speed :: proc(test: ^testing.T) {
	state := falling({0, -5, 0})
	push := sim.impact_with_world(BOX, &state, {0, -0.5, 0}, UP, ROCK)
	testing.expect(test, push > 0)
	// 5 m/s is a quarter of full speed: restitution 0.2 + 0.4 / 4 = 0.3
	testing.expect(test, near(state.velocity, {0, 1.5, 0}, 1e-4))

	for velocity in ([3][3]f32{{0, -0.5, 0}, {0, 2, 0}, {0, -5, 0}}) {
		state = falling(velocity)
		material := velocity.y == -5 ? BRUSH : ROCK
		testing.expect_value(test, sim.impact_with_world(BOX, &state, {0, -0.5, 0}, UP, material), 0)
		testing.expect_value(test, state.velocity, velocity)
	}
}

// friction acts along the way the contact slid before the hit: with friction to spare it stops the slide that
// way; with too little, the friction impulse is friction times the normal impulse
@(test)
impact_friction_stops_the_slide :: proc(test: ^testing.T) {
	point := [3]f32{0.3, -0.5, 0.8}
	state := falling({1, -10, 0.5})
	slide := sim.point_velocity(state, point)
	slide.y = 0
	slide = linalg.normalize(slide)
	sim.impact_with_world(BOX, &state, point, UP, ROCK)
	testing.expect(test, abs(linalg.dot(sim.point_velocity(state, point), slide)) < 1e-3, "contact point still slides")

	slippery := ROCK
	slippery.impact_friction_slow, slippery.impact_friction_fast = 0.01, 0.01
	state = falling({4, -10, 0})
	push := sim.impact_with_world(BOX, &state, {0, -0.5, 0}, UP, slippery)
	friction_impulse := (4 - state.velocity.x) / BOX.inverse_mass
	testing.expect(test, abs(friction_impulse - 0.01 * push) < 1e-2 * push * 0.01)
}

// two bodies trade equal and opposite impulses, so their momentum is kept
@(test)
impact_between_keeps_momentum :: proc(test: ^testing.T) {
	a := falling({0, 0, -3})
	b := falling({0, 0, 3})
	b.position = {0.2, 0, -2}
	heavy := BOX
	heavy.inverse_mass = 1.0 / 3000
	before := a.velocity / BOX.inverse_mass + b.velocity / heavy.inverse_mass
	testing.expect(test, sim.impact_between(BOX, &a, heavy, &b, {0.1, 0.2, -1}, {0, 0, 1}, ROCK) > 0)
	after := a.velocity / BOX.inverse_mass + b.velocity / heavy.inverse_mass
	testing.expect(test, near(after, before, 1e-2))
	testing.expect(test, linalg.dot(a.velocity - b.velocity, [3]f32{0, 0, 1}) > 0, "bodies still close")
}

ground_spring :: proc(material: sim.Material, sink: f32) -> sim.Contact_Spring {
	return {anchor = {0, sink, 0}, local_point = {0, 0, 0}, normal = UP, friction = 0.8, response = material.response}
}

// a firm spring carries a third of the body's weight at 1 cm and never more than two thirds; it lets go of a body
// leaving at 0.4 m/s
@(test)
firm_spring_scales_to_the_body :: proc(test: ^testing.T) {
	state := at_rest()
	weight := sim.GRAVITY / BOX.inverse_mass
	force, _ := sim.spring_force(BOX, state, ground_spring(ROCK, 0.01), 1.0 / 400)
	testing.expect(test, near(force, {0, weight / 3, 0}, 1e-2))
	force, _ = sim.spring_force(BOX, state, ground_spring(ROCK, 0.5), 1.0 / 400)
	testing.expect(test, near(force, {0, weight * 2 / 3, 0}, 1e-2))

	state.velocity = {0, 0.45, 0}
	force, _ = sim.spring_force(BOX, state, ground_spring(ROCK, 0.01), 1.0 / 400)
	testing.expect_value(test, force, [3]f32{})
	state.velocity = {}
	force, _ = sim.spring_force(BOX, state, ground_spring(ROCK, -0.01), 1.0 / 400)
	testing.expect_value(test, force, [3]f32{})
}

// brush drags a sliding body by at least a fifth of its push per m/s, whatever its friction says
@(test)
brush_holds_back :: proc(test: ^testing.T) {
	state := falling({2, 0, 0})
	spring := ground_spring(BRUSH, 0.1)
	spring.friction = 0.1
	force, _ := sim.spring_force(BOX, state, spring, 1.0 / 400)
	testing.expect(test, near(force, {-0.4 * force.y, force.y, 0}, 1e-2))
}

// push out moves along the summed push by the deepest one, at most 3 cm, and leaves velocity alone
@(test)
push_out_is_capped :: proc(test: ^testing.T) {
	state := falling({1, 0, 0})
	sim.push_out(&state, {{0, 0.01, 0}, {0, 0.02, 0}})
	testing.expect(test, near(state.position, {0, 0.02, 0}, 1e-6))
	sim.push_out(&state, {{0, 0.5, 0}})
	testing.expect(test, near(state.position, {0, 0.05, 0}, 1e-6))
	sim.push_out(&state, {{0, 0.001, 0}})
	testing.expect(test, near(state.position, {0, 0.05, 0}, 1e-6))
	testing.expect_value(test, state.velocity, [3]f32{1, 0, 0})
}
