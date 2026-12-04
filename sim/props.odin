package sim

import "core:math/linalg"

// (hole prop-bodies :tags (physics world) :sev missing-system :needs (car-hull level-load)) props that move: cones, signs, fences, logs, concrete pigs. Each rests where the stage put it, static to the car, until a hit wakes it into a slot; awake it falls, meets the ground, the car and the other props (waking them), and sleeps again by its body's rule where it settled. The pairs are our own overlap test; this whole pass moves into opencodies' world (its ws.md, workstream W) and is deleted here, kept as the original-crashes path. The wheels ride on props as on the ground, all but cones and signs (the original's wheel dropped those hits); a prop under a wheel feels nothing of it (guess: not read whether the original pushed back). A prop that falls LOST_DEPTH under the lowest ground is lost and frees its slot (ours: the original kept it falling)

LOST_DEPTH :: 50 // m under the lowest ground, past which a falling prop is lost
MOST_SLOTS :: 64 // cars and awake props, the world's room for bodies that move; this world has one car
MOST_AWAKE_PROPS :: MOST_SLOTS - 1

// How a kind of prop moves.
Prop_Body :: struct {
	body:        Body,
	sleep:       Maybe(Prop_Sleep),
	wheels_pass: bool, // a wheel goes through it, as through a cone
}

// It sleeps once both speeds stay under these for the delay while it rests on the ground.
Prop_Sleep :: struct {
	delay:         f32, // s
	speed:         f32, // m/s
	angular_speed: f32, // rad/s
}

// A prop's shape in its own frame, unscaled: a convex hull of one surface.
Prop_Shape :: struct {
	hull:     Hull,
	material: u8, // into Level.materials
}

// A prop where the stage puts it.
Level_Prop :: struct {
	shape:  int, // into Level.prop_shapes
	body:   int, // into Level.prop_bodies
	rest:   Body_Pose,
	scale:  [3]f32, // never mirrored
	handle: u32, // the render object that moves with it
	reach:  f32, // m from its origin to its farthest scaled corner
}

// Where each prop is now: the part of the world a rollback restores.
Prop_World :: struct {
	states:        []Prop_State, // by Level.props
	settled:       []int, // props that moved and sleep again; the grid only knows rest places
	settled_count: int,
	slots:         [MOST_AWAKE_PROPS]Maybe(Awake_Prop),
	steps:         u32,
	floor:         f32, // m, LOST_DEPTH under the lowest ground
}

Resting :: struct {} // where the stage put it
Settled :: struct {
	pose: Body_Pose,
}
Awake :: struct {
	slot: int,
}
// fell past the floor, out of the level: nothing meets it again
Lost :: struct {
	pose: Body_Pose, // where it was lost
}
Prop_State :: union #no_nil {
	Resting,
	Settled,
	Awake,
	Lost,
}

Awake_Prop :: struct {
	prop:         int,
	state:        Body_State,
	latch:        Body_Pose,
	springs:      [MOST_CONTACT_SPRINGS]Contact_Spring,
	spring_count: int,
	still:        f32, // s under its sleep speeds while resting on the ground
	points:       [MOST_HULL_POINTS][3]f32, // the hull's, scaled
}

start_props :: proc(level: Level, allocator := context.allocator) -> Prop_World {
	lowest := max(f32)
	for triangle in level.ground do for corner in triangle.corners do lowest = min(lowest, corner.z)
	return {
		states = make([]Prop_State, len(level.props), allocator),
		settled = make([]int, len(level.props), allocator),
		floor = lowest - LOST_DEPTH,
	}
}

prop_pose :: proc(level: Level, world: Prop_World, prop: int) -> Body_Pose {
	switch state in world.states[prop] {
	case Resting:
		return level.props[prop].rest
	case Settled:
		return state.pose
	case Awake:
		return pose_of(world.slots[state.slot].?.state)
	case Lost:
		return state.pose
	}
	return {}
}

// The awake props fall, meet the ground every COLLISION_EVERY steps, and sleep by their bodies' rules; one that
// falls past the floor is lost and gives back its slot.
step_props :: proc(level: Level, world: ^Prop_World, step: f32) {
	world.steps += 1
	for &place in world.slots {
		awake := (&place.?) or_continue
		prop := level.props[awake.prop]
		kind := level.prop_bodies[prop.body]
		body := &awake.state
		force := [3]f32{0, 0, -GRAVITY / kind.body.inverse_mass}
		torque: [3]f32
		for spring in awake.springs[:awake.spring_count] {
			push, turn := spring_force(kind.body, body^, spring, step)
			force += push
			torque += turn
		}
		linear, angular := accelerations(kind.body, body^, force, torque)
		accelerate(body, linear, angular, step)
		move(body, step)
		if body.position.z < world.floor {
			world.states[awake.prop] = Lost{pose_of(body^)}
			place = nil
			continue
		}
		if world.steps % COLLISION_EVERY == 0 {
			hull := awake_hull(level, awake)
			hull_against_ground(level, {kind.body, hull, body, &awake.latch, &awake.springs, &awake.spring_count})
		}
		sleep, sleeps := kind.sleep.?
		if !sleeps do continue
		resting := awake.spring_count > 0
		slow := linalg.length2(body.velocity) < sleep.speed * sleep.speed && linalg.length2(body.angular_velocity) < sleep.angular_speed * sleep.angular_speed
		awake.still = resting && slow ? awake.still + step : 0
		if awake.still <= sleep.delay do continue
		world.states[awake.prop] = Settled{pose_of(body^)}
		world.settled[world.settled_count] = awake.prop
		world.settled_count += 1
		place = nil
	}
	if world.steps % COLLISION_EVERY == 0 do collide_props(level, world)
}

// The car's hull against the props near it, after its pass against the ground: each hull point inside a prop, and
// each prop corner inside the hull, the car's way out of it. A resting prop wakes on the hit; when no slot is free
// it stays where it is and the car meets it as the ground.
collide_car_with_props :: proc(car: Car, level: Level, world: ^Prop_World, state: ^Car_State) {
	if len(car.hull.points) == 0 || len(level.props) == 0 do return
	body := &state.body
	car_points: [MOST_HULL_POINTS][3]f32
	placed := place_points(pose_of(body^), 1, car.hull.points, &car_points)
	near: [MOST_SLOTS * 2]int
	count := props_near(level, world^, points_box(placed), near[:])
	for prop in near[:count] {
		other: [MOST_HULL_POINTS][3]f32
		contact := hull_overlap(car.hull, placed, level.prop_shapes[level.props[prop].shape].hull, prop_points(level, world^, prop, &other)) or_continue
		impulse := strike(level, world, car.body, body, prop, contact)
		if impulse > 0 do damage_car(car, state, unplace(pose_of(body^), contact.point), impulse)
	}
}

// Each awake prop against the props near it, every pair once: a prop it hits wakes in turn, so a row of fence
// falls one into the next.
collide_props :: proc(level: Level, world: ^Prop_World) {
	for slot in 0 ..< len(world.slots) {
		awake := (&world.slots[slot].?) or_continue
		kind := level.prop_bodies[level.props[awake.prop].body]
		shape := level.prop_shapes[level.props[awake.prop].shape].hull
		own: [MOST_HULL_POINTS][3]f32
		placed := prop_points(level, world^, awake.prop, &own)
		near: [MOST_SLOTS * 2]int
		count := props_near(level, world^, points_box(placed), near[:])
		for prop in near[:count] {
			if prop == awake.prop do continue
			// a pair of awake props is met from the lower slot
			if state, is_awake := world.states[prop].(Awake); is_awake && state.slot < slot do continue
			other: [MOST_HULL_POINTS][3]f32
			contact := hull_overlap(shape, placed, level.prop_shapes[level.props[prop].shape].hull, prop_points(level, world^, prop, &other)) or_continue
			strike(level, world, kind.body, &awake.state, prop, contact)
		}
	}
}

// A body meets a prop: the prop wakes and both take the impulse and are pushed apart by their shares of the depth;
// a prop that finds no free slot holds still like the ground. The impulse along the contact's normal.
@(private = "file")
strike :: proc(level: Level, world: ^Prop_World, body: Body, state: ^Body_State, prop: int, contact: Prop_Contact) -> f32 {
	material := level.materials[level.prop_shapes[level.props[prop].shape].material]
	slot, awake := wake_prop(level, world, prop)
	if !awake {
		state.position += min(contact.depth, PUSH_LIMIT) * contact.normal
		return impact_with_world(body, state, contact.point, contact.normal, material)
	}
	kind := level.prop_bodies[level.props[prop].body]
	other := &world.slots[slot].?
	impulse := impact_between(body, state, kind.body, &other.state, contact.point, contact.normal, material)
	share := body.inverse_mass / (body.inverse_mass + kind.body.inverse_mass)
	state.position += min(contact.depth * share, PUSH_LIMIT) * contact.normal
	other.state.position -= min(contact.depth * (1 - share), PUSH_LIMIT) * contact.normal
	return impulse
}

Prop_Contact :: struct {
	point:  [3]f32, // world
	normal: [3]f32, // out of the second hull at the first
	depth:  f32, // m the two overlap along the normal
}

// How deep two placed convex hulls overlap and the way the first gets out: the axis of least overlap among both
// hulls' face normals and the crossings of their edges. Flush faces overlap too, which a corner inside test misses.
// The contact is half way between the two hulls' points nearest each other along it.
hull_overlap :: proc(first: Hull, first_points: [][3]f32, second: Hull, second_points: [][3]f32) -> (contact: Prop_Contact, touches: bool) {
	least := max(f32)
	axis: [3]f32
	try :: proc(first_points, second_points: [][3]f32, direction: [3]f32, least: ^f32, axis: ^[3]f32) -> (apart: bool) {
		length := linalg.length(direction)
		if length < 1e-6 do return false
		normal := direction / length
		first_low, first_high := span(first_points, normal)
		second_low, second_high := span(second_points, normal)
		overlap := min(first_high - second_low, second_high - first_low)
		if overlap <= 0 do return true
		if overlap < least^ do least^, axis^ = overlap, normal
		return false
	}
	for hull_points, which in ([2][][3]f32{first_points, second_points}) {
		hull := which == 0 ? first : second
		for triangle in hull.triangles {
			a := hull_points[triangle[0]]
			if try(first_points, second_points, linalg.cross(hull_points[triangle[1]] - a, hull_points[triangle[2]] - a), &least, &axis) do return
		}
	}
	for one in first.edges {
		one_direction := first_points[one.points[1]] - first_points[one.points[0]]
		for other in second.edges {
			other_direction := second_points[other.points[1]] - second_points[other.points[0]]
			if try(first_points, second_points, linalg.cross(one_direction, other_direction), &least, &axis) do return
		}
	}
	if least == max(f32) do return
	// out of the second at the first
	if linalg.dot(centre_of(first_points) - centre_of(second_points), axis) < 0 do axis = -axis
	first_low, _ := span(first_points, axis)
	_, second_high := span(second_points, axis)
	point := 0.5 * (nearest_along(first_points, axis, first_low) + nearest_along(second_points, -axis, -second_high))
	return {point, axis, least}, true
}

@(private = "file")
span :: proc(points: [][3]f32, axis: [3]f32) -> (low, high: f32) {
	low, high = max(f32), -max(f32)
	for point in points {
		along := linalg.dot(point, axis)
		low, high = min(low, along), max(high, along)
	}
	return
}

@(private = "file")
centre_of :: proc(points: [][3]f32) -> (centre: [3]f32) {
	for point in points do centre += point
	return centre / f32(len(points))
}

// The mean of the points within a centimetre of the lowest along the axis.
@(private = "file")
nearest_along :: proc(points: [][3]f32, axis: [3]f32, lowest: f32) -> [3]f32 {
	sum: [3]f32
	count: f32
	for point in points {
		if linalg.dot(point, axis) > lowest + 0.01 do continue
		sum += point
		count += 1
	}
	return sum / count
}

// The nearest face of a prop the wheels ride on that a segment goes in through, and how that face moves there; a
// prop the wheels go through is passed, as the original's wheel dropped such a hit.
prop_cast :: proc(level: Level, world: Prop_World, start, end: [3]f32) -> (nearest: Ground_Cast, velocity: [3]f32, found: bool) {
	if len(level.props) == 0 do return
	near: [MOST_SLOTS * 2]int
	count := props_near(level, world, {linalg.min(start.xy, end.xy), linalg.max(start.xy, end.xy)}, near[:])
	direction := end - start
	nearest.fraction = 1
	for prop in near[:count] {
		placed := level.props[prop]
		if level.prop_bodies[placed.body].wheels_pass do continue
		shape := level.prop_shapes[placed.shape]
		points: [MOST_HULL_POINTS][3]f32
		corners := prop_points(level, world, prop, &points)
		for triangle in shape.hull.triangles {
			face := [3][3]f32{corners[triangle[0]], corners[triangle[1]], corners[triangle[2]]}
			fraction, _ := cast_through(face, start, direction) or_continue
			if fraction > nearest.fraction || (found && fraction == nearest.fraction) do continue
			point := start + direction * fraction
			nearest = {fraction, point, face_normal(face), {shape.material, shape.material}, 0}
			velocity = {}
			if state, awake := world.states[prop].(Awake); awake do velocity = point_velocity(world.slots[state.slot].?.state, point)
			found = true
		}
	}
	return
}

// The prop's hull corners where it is now, scaled.
prop_points :: proc(level: Level, world: Prop_World, prop: int, out: ^[MOST_HULL_POINTS][3]f32) -> [][3]f32 {
	placed := level.props[prop]
	return place_points(prop_pose(level, world, prop), placed.scale, level.prop_shapes[placed.shape].hull.points, out)
}

@(private = "file")
place_points :: proc(pose: Body_Pose, scale: [3]f32, points: [][3]f32, out: ^[MOST_HULL_POINTS][3]f32) -> [][3]f32 {
	for point, index in points do out[index] = place(pose, scale * point)
	return out[:len(points)]
}

@(private = "file")
points_box :: proc(points: [][3]f32) -> [2][2]f32 {
	low, high := points[0].xy, points[0].xy
	for point in points do low, high = linalg.min(low, point.xy), linalg.max(high, point.xy)
	return {low, high}
}


// The props whose reach meets the box seen from above: resting ones by the grid, then the settled and the awake;
// at most len(found).
props_near :: proc(level: Level, world: Prop_World, box: [2][2]f32, found: []int) -> (count: int) {
	add :: proc(found: []int, count: ^int, prop: int) {
		if count^ < len(found) do found[count^] = prop
		count^ = min(count^ + 1, len(found))
	}
	near :: proc(level: Level, world: Prop_World, box: [2][2]f32, prop: int) -> bool {
		at := prop_pose(level, world, prop).position.xy
		reach := level.props[prop].reach
		return at.x + reach >= box[0].x && at.x - reach <= box[1].x && at.y + reach >= box[0].y && at.y - reach <= box[1].y
	}
	grid := level.prop_grid
	if first, last, overlaps := grid_cells(grid, box); overlaps {
		for row in first.y ..= last.y {
			for column in first.x ..= last.x {
				cell := row * grid.columns + column
				for entry in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
					prop := int(entry)
					_, resting := world.states[prop].(Resting)
					// a prop in several cells is taken from the first of them the box covers
					if !resting || !near(level, world, box, prop) || !first_cell(grid, prop_box(level.props[prop]), first, row, column) do continue
					add(found, &count, prop)
				}
			}
		}
	}
	for prop in world.settled[:world.settled_count] do if near(level, world, box, prop) do add(found, &count, prop)
	for place in world.slots {
		awake := place.? or_continue
		if near(level, world, box, awake.prop) do add(found, &count, awake.prop)
	}
	return
}

// Whether this cell is the lowest one, within the search, of the cells a filed box covers.
first_cell :: proc(grid: Box_Grid, box: [2][2]f32, search_first: [2]int, row, column: int) -> bool {
	own_first, _, _ := grid_cells(grid, box)
	return row == max(own_first.y, search_first.y) && column == max(own_first.x, search_first.x)
}

// The prop's rest place seen from above, as far as it reaches.
prop_box :: proc(prop: Level_Prop) -> [2][2]f32 {
	return {prop.rest.position.xy - prop.reach, prop.rest.position.xy + prop.reach}
}

// Into a free slot, moving from where it is now, still; false when every slot is taken or the prop is lost.
wake_prop :: proc(level: Level, world: ^Prop_World, prop: int) -> (slot: int, awake: bool) {
	if state, already := world.states[prop].(Awake); already do return state.slot, true
	if _, lost := world.states[prop].(Lost); lost do return
	open: Maybe(int)
	for place, index in world.slots {
		if place != nil do continue
		open = index
		break
	}
	free := open.? or_return
	pose := prop_pose(level, world^, prop)
	if _, settled := world.states[prop].(Settled); settled {
		for index in 0 ..< world.settled_count {
			if world.settled[index] != prop do continue
			world.settled_count -= 1
			world.settled[index] = world.settled[world.settled_count]
			break
		}
	}
	placed := level.props[prop]
	awake_prop := Awake_Prop {
		prop = prop,
		state = {position = pose.position, orientation = pose.orientation},
		latch = pose,
	}
	for corner, index in level.prop_shapes[placed.shape].hull.points do awake_prop.points[index] = placed.scale * corner
	world.slots[free] = awake_prop
	world.states[prop] = Awake{free}
	return free, true
}

@(private = "file")
awake_hull :: proc(level: Level, awake: ^Awake_Prop) -> Hull {
	shape := level.prop_shapes[level.props[awake.prop].shape].hull
	return {points = awake.points[:len(shape.points)], triangles = shape.triangles, edges = shape.edges}
}
