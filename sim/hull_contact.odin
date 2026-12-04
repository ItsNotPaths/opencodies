package sim

import "core:math/linalg"

// The body's hull against the ground, every COLLISION_EVERY steps over their time: each hull point swept from the
// pose of the last pass to now, rewound to the first hit for the impulses; then what sank in gets a contact spring
// and is pushed out; then the pose is kept for the next pass.

COLLISION_EVERY :: 4 // steps
IMPULSE_WINDOW :: 0.1 // of the pass's time: a hit this soon after the first also gets its impulse
EDGE_NORMAL_LEAST :: 1.0 // |x| + |y| + |z| of an edge's two face normals summed, under which it pushes from the hull's centre
MOST_CONTACT_SPRINGS :: 8 // guess: the original's group of penalty entries per body; more contacts get none
MOST_HULL_CONTACTS :: MOST_HULL_POINTS + MOST_HULL_EDGES + 1

Body_Pose :: struct {
	position:    [3]f32,
	orientation: quaternion128, // body to world
}

Hull_Contact :: struct {
	point:    [3]f32, // on the ground, world
	normal:   [3]f32, // unit, out of the ground
	vertex:   [3]f32, // the body's point that went in, body frame
	fraction: f32, // of the pass's time; swept contacts only
	material: Material,
}

@(private = "file")
Hull_Contacts :: struct {
	items: [MOST_HULL_CONTACTS]Hull_Contact,
	count: int,
}

pose_of :: proc(state: Body_State) -> Body_Pose {
	return {state.position, state.orientation}
}

// (hole car-hull :tags (physics vehicle) :sev missing-system :needs (car-step level-load)) the body's hull against the ground every 4th step: swept points, sunk points, ridge edges, the centre fallback; springs and push out; each impulse damages the car at the hull's zones there. Retires into opencodies' world at the move, kept there as a frozen original-crashes path (its ws.md, workstream W). Not yet: the part hulls (doors, bonnet, exhaust, bumpers, wing) which do not import
collide_with_ground :: proc(car: Car, level: Level, state: ^Car_State) {
	pass := Ground_Pass{car.body, car.hull, &state.body, &state.latch, &state.springs, &state.spring_count}
	impacts := hull_against_ground(level, pass)
	for impact in impacts.items[:impacts.count] do hit(car, state, impact.point, impact.impulse)
}

// One body's hull and what its pass against the ground keeps.
Ground_Pass :: struct {
	body:         Body,
	hull:         Hull,
	state:        ^Body_State,
	latch:        ^Body_Pose, // at the last pass
	springs:      ^[MOST_CONTACT_SPRINGS]Contact_Spring,
	spring_count: ^int,
}

Ground_Impact :: struct {
	point:   [3]f32, // world
	impulse: f32, // along the contact's normal; 0 for a contact that only touched
}

Ground_Impacts :: struct {
	items: [2 * MOST_HULL_CONTACTS]Ground_Impact,
	count: int,
}

// The hull swept from the last pass's pose to now against the ground, then sunk in; the impulses it took, in order.
hull_against_ground :: proc(level: Level, pass: Ground_Pass) -> (impacts: Ground_Impacts) {
	body := pass.state
	if len(pass.hull.points) == 0 do return
	swept: Hull_Contacts
	for point in pass.hull.points {
		// every point, however little it moved; the original skipped moves under 0.316 m against brake walls
		hit := ground_cast(level, place(pass.latch^, point), place(pose_of(body^), point)) or_continue
		add_contact(&swept, {hit.point, hit.normal, point, hit.fraction, ground_material(level, hit)})
	}
	if swept.count > 0 {
		first := f32(1)
		for contact in swept.items[:swept.count] do first = min(first, contact.fraction)
		rewind(body, pass.latch^, first)
		for contact in swept.items[:swept.count] {
			if contact.fraction - IMPULSE_WINDOW > first do continue
			add_impact(&impacts, {contact.point, impact_with_world(pass.body, body, contact.point, contact.normal, contact.material)})
		}
		move_on(body, (1 - first) * COLLISION_EVERY * STEP_TIME)
	}

	sunk := sunk_contacts(level, pass.hull, body^)
	pass.spring_count^ = 0
	pushes: [MOST_CONTACT_SPRINGS][3]f32
	push_count := 0
	for contact in sunk.items[:sunk.count] {
		_, gives := contact.material.response.(Give)
		vertex := place(pose_of(body^), contact.vertex)
		sink := linalg.dot(contact.normal, vertex - contact.point) + SINK_ALLOWANCE
		if sink < 0 && !gives && push_count < len(pushes) {
			pushes[push_count] = -sink * contact.normal
			push_count += 1
		}
		if pass.spring_count^ == MOST_CONTACT_SPRINGS do continue
		friction := 0.5 * (contact.material.impact_friction_slow + contact.material.impact_friction_fast)
		pass.springs[pass.spring_count^] = {contact.point, contact.vertex, contact.normal, friction, contact.material.response}
		pass.spring_count^ += 1
	}
	push_out(body, pushes[:push_count])
	for contact in sunk.items[:sunk.count] do add_impact(&impacts, {contact.point, impact_with_world(pass.body, body, contact.point, contact.normal, contact.material)})
	pass.latch^ = pose_of(body^)
	return
}

@(private = "file")
add_impact :: proc(impacts: ^Ground_Impacts, impact: Ground_Impact) {
	if impacts.count == len(impacts.items) do return
	impacts.items[impacts.count] = impact
	impacts.count += 1
}

// An impulse on the body at a world point; contacts that only touched do nothing.
@(private = "file")
hit :: proc(car: Car, state: ^Car_State, point: [3]f32, impulse: f32) {
	if impulse <= 0 do return
	damage_car(car, state, unplace(pose_of(state.body), point), impulse)
}

// A hit on the car at a point in the car frame damages it at the zones of the hull there.
damage_car :: proc(car: Car, state: ^Car_State, point: [3]f32, impulse: f32) {
	part_zone, body_zone := hull_zones_at(car.hull, point)
	targets := Damage_Targets{&state.engine_health, &state.drivetrain_health, &state.corners, &state.hinges, &state.mounts}
	report_hit(car.damage, &state.damage, targets, part_zone, body_zone, impulse)
}

// Hull points past the ground seen from the hull's centre; for each edge that runs into the ground and out again
// over a ridge, a contact at the middle of the two crossings; with neither, the centre when it sits under the ground.
@(private = "file")
sunk_contacts :: proc(level: Level, hull: Hull, body: Body_State) -> (contacts: Hull_Contacts) {
	pose := pose_of(body)
	world: [MOST_HULL_POINTS][3]f32
	low, high := place(pose, hull.points[0]), place(pose, hull.points[0])
	for point, index in hull.points {
		world[index] = place(pose, point)
		low, high = linalg.min(low, world[index]), linalg.max(high, world[index])
	}
	centre := 0.5 * (low + high)
	for point, index in hull.points {
		hit := ground_cast(level, centre, world[index]) or_continue
		add_contact(&contacts, {hit.point, hit.normal, point, 0, ground_material(level, hit)})
	}
	for edge in hull.edges {
		one, other := world[edge.points[0]], world[edge.points[1]]
		going := ground_cast(level, one, other) or_continue
		coming := ground_cast(level, other, one) or_continue
		middle := 0.5 * (going.point + coming.point)
		normal := going.normal + coming.normal
		along_faces := abs(normal.x) + abs(normal.y) + abs(normal.z) >= EDGE_NORMAL_LEAST
		if !along_faces do normal = centre - middle
		normal = linalg.normalize(normal)
		hit := ground_cast(level, middle + normal, middle) or_continue
		if !along_faces do normal = hit.normal
		add_contact(&contacts, {hit.point, normal, unplace(pose, middle), 0, ground_material(level, hit)})
	}
	if contacts.count > 0 do return
	hit, under := point_under_ground(level, centre)
	if !under do return
	add_contact(&contacts, {hit.point, hit.normal, unplace(pose, centre), 0, ground_material(level, hit)})
	return
}

@(private = "file")
add_contact :: proc(contacts: ^Hull_Contacts, contact: Hull_Contact) {
	if contacts.count == len(contacts.items) do return
	contacts.items[contacts.count] = contact
	contacts.count += 1
}

// Back to the share of the pass's time at which the first hit came, between the last pass's pose and now; the
// turn blended as plain numbers and scaled back to a unit, as the original did.
@(private = "file")
rewind :: proc(body: ^Body_State, latch: Body_Pose, fraction: f32) {
	body.position = fraction * body.position + (1 - fraction) * latch.position
	body.orientation = linalg.normalize(quaternion128(fraction) * body.orientation + quaternion128(1 - fraction) * latch.orientation)
}

// On for the rest of the pass's time at the velocities the impulses left.
@(private = "file")
move_on :: proc(body: ^Body_State, time: f32) {
	spin := 0.5 * time * body.angular_velocity
	body.orientation = linalg.normalize(quaternion(w = 1, x = spin.x, y = spin.y, z = spin.z) * body.orientation)
	body.position += body.velocity * time
}

place :: proc(pose: Body_Pose, point: [3]f32) -> [3]f32 {
	return pose.position + linalg.quaternion_mul_vector3(pose.orientation, point)
}

unplace :: proc(pose: Body_Pose, point: [3]f32) -> [3]f32 {
	return linalg.quaternion_mul_vector3(conj(pose.orientation), point - pose.position)
}
