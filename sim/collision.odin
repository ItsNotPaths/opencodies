package sim

import "core:math/linalg"

// (hole collision :tags (physics base) :sev unchecked :needs (math rigid-body surface level-load)) the response is ported (impacts, contact springs, push out); the car's hull against the ground is in car-hull; the searches against brake walls and other bodies wait; the pass runs every 4th step over 4 steps' time, rewinding each body to its contact's time and moving it on after the impulses; the original's broad phase found a body only by its centre in the 4 cells at a box's corners, and a fast hull point's swept segment against a wall's barrier edge is the walls' only solid response (moves under 0.316 m are not swept); ledger: ledger/collision.txt

// Against the world, only hits closing faster than this get an impulse; slower contact is left to the contact
// springs. Hard coded in the original, where the collision solver settings in the car files go unread.
IMPACT_SPEED :: 1.0 // m/s

// closing speed at which a surface's fast values apply in full
FULL_IMPACT_SPEED :: 20.0 // m/s

// below this the contact does not slide, so no friction
SLIP_SPEED :: 0.001 // m/s

// a firm spring lets the body sink this far before it carries the body's weight, and never pushes for more
// than this sink
FIRM_SINK :: 0.03 // m
FIRM_SINK_LIMIT :: 0.02 // m

// a give spring never pushes harder than this many times the body's weight
GIVE_WEIGHT_LIMIT :: 5.0

// how much of a contact's sink the push out removes: depth past this is pushed out at once, at most a few cm per
// step, the rest is left for the springs. Two bodies that can both move are pushed fully apart.
SINK_ALLOWANCE :: 0.02 // m
SINK_ALLOWANCE_BETWEEN_BODIES :: -0.001 // m
PUSH_LIMIT :: 0.03 // m per step

GRAVITY :: 9.81 // m/s2

// one body hitting the fixed world at point; normal points out of the world at the body. Returns the impulse
// along the normal.
impact_with_world :: proc(body: Body, state: ^Body_State, point, normal: [3]f32, material: Material) -> f32 {
	sides := [1]Impact_Side{{body, state, 1}}
	return impact(sides[:], point, normal, material)
}

// body a hitting body b at point; normal points out of b at a. Returns the impulse along the normal.
impact_between :: proc(a: Body, a_state: ^Body_State, b: Body, b_state: ^Body_State, point, normal: [3]f32, material: Material) -> f32 {
	sides := [2]Impact_Side{{a, a_state, 1}, {b, b_state, -1}}
	return impact(sides[:], point, normal, material)
}

@(private = "file")
Impact_Side :: struct {
	body:  Body,
	state: ^Body_State,
	sign:  f32, // 1 for the body the normal points at, -1 for the other
}

@(private = "file")
impact :: proc(sides: []Impact_Side, point, normal: [3]f32, material: Material) -> f32 {
	bounce, solid := material.response.(Bounce)
	if !solid do return 0
	velocity: [3]f32
	for side in sides do velocity += side.sign * point_velocity(side.state^, point)
	closing := linalg.dot(velocity, normal)
	if closing >= 0 do return 0
	if len(sides) == 1 && closing >= -IMPACT_SPEED do return 0

	share := clamp(-closing / FULL_IMPACT_SPEED, 0, 1)
	restitution := bounce.restitution_slow + (bounce.restitution_fast - bounce.restitution_slow) * share
	friction := material.impact_friction_slow + (material.impact_friction_fast - material.impact_friction_slow) * share

	normal_inverse_mass: f32
	for side in sides do normal_inverse_mass += inverse_mass_at(side.body, side.state^, point, normal)
	push := -(1 + restitution) * closing / normal_inverse_mass
	impulse := push * normal

	slip := velocity - normal * closing
	slip_speed := linalg.length(slip)
	if slip_speed > SLIP_SPEED {
		slide := slip / slip_speed
		slide_inverse_mass, coupling: f32
		for side in sides {
			slide_inverse_mass += inverse_mass_at(side.body, side.state^, point, slide)
			coupling += coupled_inverse_mass(side.body, side.state^, point, slide, normal)
		}
		// the friction impulse that would stop the slide, held to the friction cone
		stop := (coupling * push + slip_speed) / slide_inverse_mass
		limit := friction * push
		impulse -= clamp(stop, -limit, limit) * slide
	}
	for side in sides do apply_impulse(side.body, side.state, side.sign * impulse, point)
	return push
}

// A contact held by a spring from where it began until the body leaves it.
Contact_Spring :: struct {
	anchor:      [3]f32, // world point where the contact began
	local_point: [3]f32, // the touching point, body frame
	normal:      [3]f32, // the way the body is pushed
	friction:    f32, // mean of the surface's slow and fast impact friction
	response:    Material_Response, // Bounce: a firm spring scaled to the body; Give: the surface's own spring
}

// The spring's force and torque on the body, world frame; step is the fixed tick.
spring_force :: proc(body: Body, state: Body_State, spring: Contact_Spring, step: f32) -> (force, torque: [3]f32) {
	arm := linalg.quaternion_mul_vector3(state.orientation, spring.local_point)
	point := state.position + arm
	depth := linalg.dot(spring.normal, point - spring.anchor)
	if depth >= 0 do return

	stiffness, limit: f32
	switch response in spring.response {
	case Bounce:
		// the original also capped this at 1.5 times the body's weight, which the sink limit never lets it reach
		stiffness = GRAVITY / (body.inverse_mass * FIRM_SINK)
		depth = max(depth, -FIRM_SINK_LIMIT)
		limit = stiffness * FIRM_SINK_LIMIT
	case Give:
		stiffness = response.stiffness
		limit = min(response.force_limit, GIVE_WEIGHT_LIMIT * GRAVITY / body.inverse_mass)
	}

	velocity := point_velocity(state, point)
	along := linalg.dot(spring.normal, velocity)
	// a body leaving the surface is let go: fully at 0.4 m/s away from it
	weight: f32 = 1
	if along > 0.001 {
		leaving := along
		speed := linalg.length(velocity)
		if speed > 1 do leaving = along * along / speed
		weight = leaving <= 0.4 ? (0.4 - leaving) * 2.5 : 0
	}
	push := weight * min(-depth * stiffness, limit)
	if push == 0 do return

	force = push * spring.normal
	slip := velocity - along * spring.normal
	slip_speed := linalg.length(slip)
	if slip_speed > 1e-4 {
		drag := min(step * slip_speed * stiffness * 3, push * spring.friction)
		// brush holds the car back however low its friction: up to the full push from 5 m/s of slide
		if _, give := spring.response.(Give); give do drag = max(drag, push * clamp(0.2 * slip_speed, 0, 1))
		force -= drag * (slip / slip_speed)
	}
	return force, linalg.cross(arm, force)
}

// Moves a body out of what it sank into. pushes are the contacts' push vectors this step, in contact order; the
// deepest push along their summed direction wins, at most PUSH_LIMIT. The velocity is left alone.
push_out :: proc(state: ^Body_State, pushes: [][3]f32) {
	total: [3]f32
	for push in pushes do total += push
	if linalg.dot(total, total) <= 1e-5 do return
	direction := linalg.normalize(total)
	amount: f32
	for push in pushes do amount = max(amount, linalg.dot(push, direction))
	state.position += direction * min(amount, PUSH_LIMIT)
}
