package sim

import "core:math"
import "core:math/linalg"
import "opencodies"

// Who meets the car's hull and moves the props: RBR's own pass, kept for players who want its exact crashes, or
// opencodies' world (its ws.md, workstream W), where the ground, the props and the hull meet in one solve.
Contacts :: enum u8 {
	Original,
	World,
}

// What the car's wheels and hull meet besides the stage's own data: the original's props, or the world that holds the
// ground and the props too.
Contact_World :: union #no_nil {
	Prop_World,
	^World_Link,
}

// The stage in opencodies' world: the ground with the fixed props as triangles, the moving props asleep where placed,
// and the car in a slot of its own that this sim steps.
World_Link :: struct {
	world:     ^opencodies.World,
	ground_of: []int, // per triangle the world holds, into Level.ground; one with no area stays out
}

WORLD_SLOTS :: 64 // the car and the props awake at once
CAR_SLOT :: 0
MOST_WORLD_HITS :: 256 // read back a step; the rest do no damage
// (hole world-hull-values :tags (physics world) :sev tune :needs (car-hull)) the hulls' margin and softness in the world are opencodies' made-up hatch's, not RBR's. Every hull takes friction 1 and every surface its slow hit friction squared (the original rose to the fast one with closing speed: departure, see world_surface), so a hull meets the surface's slow friction (the world's is the geometric mean of the two sides'); the car against a prop meets 1, not the prop's material. A surface that gives (brush) is a soft surface of its stiffness over a step, with no force limit. Every hull's crush speed is one value, tuned on the Xsara
WORLD_HULL_MARGIN :: 0.03 // m
WORLD_HULL_SOFTNESS :: 50000.0 // N s/m
WORLD_HULL_FRICTION :: 1.0
// past this closing speed a hull's friction falls as a crumpling front's would: a hard glancing hit slides along the
// wall rather than pinning a corner (departure: the original's rose with closing speed). Tuned on the 45 degree crash
WORLD_HULL_CRUSH_SPEED :: 5.0 // m/s

// The level's ground, props and the car at its state, in a new world; false, and nothing kept, when the world refuses
// them.
start_world :: proc(car: Car, level: Level, state: Body_State, allocator := context.allocator) -> (link: World_Link, started: bool) {
	world := opencodies.world_create(WORLD_SLOTS)
	if world == nil do return
	link = {world, make([]int, len(level.ground), allocator)}
	if hand_over_ground(&link, level) && hand_over_props(world, level) && add_car(world, car, state) do return link, true
	opencodies.world_destroy(world)
	delete(link.ground_of, allocator)
	return {}, false
}

end_world :: proc(link: World_Link, allocator := context.allocator) {
	opencodies.world_destroy(link.world)
	delete(link.ground_of, allocator)
}

// Switches who meets the car. The original's pass starts over from where the car is, so it never sweeps the hull
// across the stage from where it last ran; false, and nothing changed, for the world when there is none.
set_contacts :: proc(sim: ^Sim, contacts: Contacts) -> bool {
	if _, started := sim.world.?; contacts == .World && !started do return false
	sim.contacts = contacts
	sim.car_state.latch = pose_of(sim.car_state.body)
	sim.car_state.spring_count = 0
	return true
}

// Where a prop is now, in the contacts the sim runs.
current_prop_pose :: proc(sim: ^Sim, prop: int) -> Body_Pose {
	switch sim.contacts {
	case .Original:
		return prop_pose(sim.level, sim.props, prop)
	case .World:
		state: opencodies.State
		read := opencodies.world_get_prop_state(sim.world.?.world, u32(prop), &state)
		assert(read)
		return {state.position, orientation_of(state.axes)}
	}
	return {}
}

// The car's step in the world, between its new velocity and its move: the world solves its contacts with the ground
// and the props, and steps the props; each hit damages the car where it struck.
solve_in_world :: proc(link: ^World_Link, car: Car, state: ^Car_State, step: f32) {
	step_world(link, state.body, step)
	solved: opencodies.State
	read := opencodies.world_get_state(link.world, CAR_SLOT, &solved)
	assert(read)
	state.body.position = solved.position
	state.body.orientation = orientation_of(solved.axes)
	state.body.velocity = solved.velocity
	state.body.angular_velocity = solved.angular_velocity
	damage_from_world(link.world, car, state)
}

// One world step with the car where it is: the props go on.
step_world :: proc(link: ^World_Link, body: Body_State, step: f32) {
	given := world_state(body)
	inputs: [WORLD_SLOTS]opencodies.Input // the world's own cars read them; this car is the sim's
	set := opencodies.world_set_hosted_state(link.world, CAR_SLOT, &given)
	stepped := opencodies.world_step(link.world, &inputs[0], WORLD_SLOTS, step)
	assert(set && stepped)
}

// The face under a wheel in the world, from start to end, front side only: the ground with its surfaces, or a prop
// with its material; and how fast the face moves.
world_cast :: proc(level: Level, link: World_Link, start, end: [3]f32) -> (nearest: Ground_Cast, velocity: [3]f32, found: bool) {
	from, to := start, end
	face: opencodies.Cast
	cast_ok := opencodies.world_cast_for_slot(link.world, CAR_SLOT, &from, &to, &face, &found)
	assert(cast_ok)
	if !found do return
	prop := face.index
	switch face.on {
	case .Level:
		triangle := level.ground[link.ground_of[face.index]]
		surfaces, blend := ground_surfaces_at(level, triangle, face.point)
		return {face.fraction, face.point, face.normal, surfaces, blend}, face.velocity, true
	case .Slot:
		// the car's own slot is never its ground: an awake prop's
		held := opencodies.world_slot_prop(link.world, face.index, &prop)
		assert(held)
	case .Prop:
	}
	material := level.prop_shapes[level.props[prop].shape].material
	return {face.fraction, face.point, face.normal, {material, material}, 0}, face.velocity, true
}

@(private = "file")
hand_over_ground :: proc(link: ^World_Link, level: Level) -> bool {
	surfaces := make([]opencodies.Level_Surface, len(level.materials), context.temp_allocator)
	for material, index in level.materials do surfaces[index] = world_surface(material)
	triangles := make([dynamic]opencodies.Level_Triangle, 0, len(level.ground), context.temp_allocator)
	for triangle, index in level.ground {
		area := linalg.cross(triangle.corners[1] - triangle.corners[0], triangle.corners[2] - triangle.corners[0])
		if !(linalg.dot(area, area) > 0) do continue
		centre := (triangle.corners[0] + triangle.corners[1] + triangle.corners[2]) / 3
		surfaces_here, blend := ground_surfaces_at(level, triangle, centre)
		link.ground_of[len(triangles)] = index
		append(&triangles, opencodies.Level_Triangle{triangle.corners, u32(surfaces_here[blend >= 0.5 ? 1 : 0])})
	}
	link.ground_of = link.ground_of[:len(triangles)]
	if len(triangles) == 0 do return false
	return opencodies.world_set_triangles(link.world, raw_data(triangles), u32(len(triangles)), raw_data(surfaces), u32(len(surfaces)))
}

// A material as the world's hulls meet it: its slow hit friction squared against their friction of 1; rigid, or soft
// by its stiffness over a step when it gives. The original's friction rose to its fast value with the closing speed,
// which held a car's nose to a wall and spun the car round it at any angle; a body sliding on a hard face meets
// about 0.3 to 0.4, so a glancing hit turns the car along the wall, as barrier crash tests do.
@(private = "file")
world_surface :: proc(material: Material) -> opencodies.Level_Surface {
	friction := material.impact_friction_slow
	softness := math.inf_f32(1) // rigid
	if give, gives := material.response.(Give); gives do softness = give.stiffness * STEP_TIME
	return {friction * friction, softness}
}

// Every moving prop as its own kind, its hull scaled to its placement.
@(private = "file")
hand_over_props :: proc(world: ^opencodies.World, level: Level) -> bool {
	if len(level.props) == 0 do return true
	models := make([]opencodies.Prop_Model, len(level.props), context.temp_allocator)
	placements := make([]opencodies.Prop_Placement, len(level.props), context.temp_allocator)
	for placed, index in level.props {
		points := level.prop_shapes[placed.shape].hull.points
		corners := make([][3]f32, len(points), context.temp_allocator)
		for point, corner in points do corners[corner] = placed.scale * point
		prop_body := level.prop_bodies[placed.body]
		model := opencodies.Prop_Model{body = free_body(prop_body.body, corners), settle = .Never, ground = !prop_body.wheels_pass}
		if sleep, sleeps := prop_body.sleep.?; sleeps {
			model.settle, model.delay, model.speed, model.spin = .After, sleep.delay, sleep.speed, sleep.angular_speed
		}
		models[index] = model
		placements[index] = {u32(index), placed.rest.position, axes_of(placed.rest.orientation)}
	}
	return opencodies.world_set_props(world, raw_data(models), u32(len(models)), raw_data(placements), u32(len(placements)))
}

@(private = "file")
add_car :: proc(world: ^opencodies.World, car: Car, state: Body_State) -> bool {
	corners := car.hull.points
	body := free_body(car.body, corners)
	pose := world_state(state)
	return opencodies.world_add_hosted_car(world, CAR_SLOT, &body, &pose)
}

// One convex piece of the corners; the world copies it.
@(private = "file")
free_body :: proc(body: Body, corners: [][3]f32) -> opencodies.Free_Body {
	piece := new(opencodies.Piece, context.temp_allocator)
	piece^ = {raw_data(corners), u32(len(corners))}
	inertia := [3]f32{1 / body.inverse_inertia[0, 0], 1 / body.inverse_inertia[1, 1], 1 / body.inverse_inertia[2, 2]}
	return {1 / body.inverse_mass, inertia, WORLD_HULL_MARGIN, WORLD_HULL_FRICTION, WORLD_HULL_SOFTNESS, WORLD_HULL_CRUSH_SPEED, piece, 1}
}

@(private = "file")
damage_from_world :: proc(world: ^opencodies.World, car: Car, state: ^Car_State) {
	level_hits: [MOST_WORLD_HITS]opencodies.Level_Hit
	count: u32
	read := opencodies.world_level_hits(world, &level_hits[0], MOST_WORLD_HITS, &count)
	for struck in level_hits[:count] do if struck.slot == CAR_SLOT do hit(car, state, struck.point, struck.impulse)
	pair_hits: [MOST_WORLD_HITS]opencodies.Hit
	read_pairs := opencodies.world_hits(world, &pair_hits[0], MOST_WORLD_HITS, &count)
	for struck in pair_hits[:count] do if struck.first == CAR_SLOT || struck.second == CAR_SLOT do hit(car, state, struck.point, struck.impulse)
	assert(read && read_pairs)
}

@(private = "file")
world_state :: proc(body: Body_State) -> opencodies.State {
	return {body.position, axes_of(body.orientation), body.velocity, body.angular_velocity}
}

// The body's axes in the world, as rows: left, back, up.
@(private = "file")
axes_of :: proc(orientation: quaternion128) -> [3][3]f32 {
	return {
		linalg.quaternion_mul_vector3(orientation, [3]f32{1, 0, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]f32{0, 1, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]f32{0, 0, 1}),
	}
}

@(private = "file")
orientation_of :: proc(axes: [3][3]f32) -> quaternion128 {
	turn := matrix[3, 3]f32{
		axes[0].x, axes[1].x, axes[2].x,
		axes[0].y, axes[1].y, axes[2].y,
		axes[0].z, axes[1].z, axes[2].z,
	}
	return linalg.normalize(linalg.quaternion_from_matrix3(turn))
}
