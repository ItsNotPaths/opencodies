package sim

import "core:math"
import "core:math/linalg"

// Everything about one car that changes as it drives.
Car_State :: struct {
	body:              Body_State,
	steering:          Steering_State,
	wheels:            [Corner]Wheel_State,
	corners:           [Corner]Corner_Damage,
	drags:             [Corner]Wheel_Drag, // each tyre's hold on its spin last step, which the drivetrain solves with
	drivetrain:        Drivetrain_State,
	drivetrain_health: Drivetrain_Health,
	control:           Control_Unit_State,
	engine:            Engine_State,
	engine_health:     Engine_Health,
	damage:            Damage_State,
	hinges:            [Hinged_Part]Hinge_State,
	mounts:            [Mounted_Part]Mount_State,
	dirt:              f32, // 0 to DIRT_MOST, how muddy the paint looks; it only grows
	recovery:          Recovery_State,
	progress:          f32, // along the route spline, as nearest_progress counts it
	steps:             u32, // since the start; the hull meets the ground on every COLLISION_EVERY-th
	latch:             Body_Pose, // at the last collision pass
	springs:           [MOST_CONTACT_SPRINGS]Contact_Spring, // from the last collision pass, acting every step
	spring_count:      int,
	in_spectator_area: bool, // at the last step
}

// the tyre's air as the original started it, before the setup's pressure
TYRE_AIR_TEMPERATURE :: 333.15 // K
TYRE_AIR_VOLUME :: 0.0015708 // m3
TYRE_START_TEMPERATURE :: 293.15 // K, tread, carcass and rim
IDLE_SPEED :: 900 * math.PI / 30 // rad/s, the engine at the start
// m the wheel's ground search reaches out from the hub along the strut, as the original's sweeps did
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) the original's search, read not ported: it swept from both tyre edges and the centre, and blended them
GROUND_SEARCH_REACH :: 1.0
// m the hub never sits nearer the soil than: the rim stops the tyre. The original's undamaged value; an out of round
// wheel lowers it
RIM_FLOOR :: 0.2

// The soil the tyres throw up dirties the car, by step as the original added it, to a most. The original kept one
// amount for every car in the world, replays and ghosts adding to it; ours is each car's own.
DIRT_PER_SOIL :: 0.01 // per m2/s of thrown soil from one tyre, each step
DIRT_MOST :: 0.9

// A sound car standing at a place, engine idling, in the start hold, under the game's damage setting.
rest_car :: proc(car: Car, damage_mode: Damage_Mode, position: [3]f32, orientation: quaternion128) -> (state: Car_State) {
	state.body = {position = position, orientation = orientation}
	state.latch = pose_of(state.body)
	for &wheel, corner in state.wheels {
		tyre := &wheel.tyre
		tyre.air = {temperature = TYRE_AIR_TEMPERATURE, volume = TYRE_AIR_VOLUME, pressure = car.wheels[corner].tyre_pressure}
		tyre.air.mass = tyre.air.pressure * tyre.air.volume / (AIR_GAS_CONSTANT * tyre.air.temperature)
		for &temperature in tyre.tread_temperature do temperature = TYRE_START_TEMPERATURE
		tyre.carcass_temperature, tyre.rim_temperature = TYRE_START_TEMPERATURE, TYRE_START_TEMPERATURE
	}
	state.drivetrain = {engine_speed = IDLE_SPEED, gear = Neutral{}}
	state.drivetrain_health = {clutch = 1, brakes = true, starter = true, battery = 1, gears = 1}
	state.engine = rest_engine(car.engine, 0, 1)
	state.engine_health = {
		cylinders       = {{spark = true}, {spark = true}, {spark = true}, {spark = true}},
		oil_pump        = 1,
		coolant_flows   = true,
		cylinders_break = DAMAGE_SETTINGS[damage_mode].cylinders_break,
	}
	state.damage = rest_damage(damage_mode)
	for &hinge, part in state.hinges do hinge = rest_hinge(car.hinges[part])
	rest_engine_health(car.engine, &state.engine)
	state.recovery = rest_recovery()
	return
}

// One step of the car in the order read from the original: the controls through the start hold, the steering
// and the control unit; the engine; the drivetrain against the tyres' hold of the last step; each wheel on the
// ground; then the air, the soft volumes, the contact springs and the body; the loose parts; on every 4th step the hull against the
// ground, whose hits damage the car; then the stage's bounds. The wheels' forces reach the body in the same step.
step_car :: proc(car: Car, tyre: Tyre, level: Level, contacts: Contact_World, assists: Assists, state: ^Car_State, controls: Controls, step: f32, events: ^Events) {
	state.steps += 1
	// the respawn's wait runs every step; a car waiting frozen does not move
	if placement, placed := update_respawn(&state.recovery, step).?; placed && len(level.route_spline) >= 2 {
		position, orientation := place_car(level.route_spline, state.progress, nil, placement.tilted)
		state.body = {position = position, orientation = orientation}
		// the original kept the pose from before the move, so the next pass swept the hull across the stage
		state.latch = pose_of(state.body)
		state.spring_count = 0
	}
	if _, frozen := state.recovery.phase.(Respawning); frozen {
		if link, in_world := contacts.(^World_Link); in_world do step_world(link, state.body, step)
		return
	}
	// after any placement, so the move back to the road crosses nothing
	before := state.body.position
	held := held_controls(state.recovery, controls)
	update_steering(car.steering, &state.steering, held.steering, step)
	body := &state.body
	to_world := body.orientation
	to_car := conj(to_world)
	forward := linalg.quaternion_mul_vector3(to_world, [3]f32{0, -1, 0})
	road_speed := linalg.dot(body.velocity, forward)

	pedals := Pedals{held.throttle, held.brake, held.handbrake, held.clutch}
	commands := update_control_unit(car.control_unit, assists, car.engine, car.drivetrain, state.drivetrain, &state.control, pedals, held.gear, road_speed, step)
	engine_controls := Engine_Controls{pedal = commands.throttle, ignition = true, fire = commands.fire}
	engine_torque := turn_engine(car.engine, &state.engine, engine_controls, state.engine_health, state.drivetrain.engine_speed, abs(road_speed), step)
	spin_up := step_drivetrain(car.drivetrain, car.engine.inertia, &state.drivetrain, commands.drivetrain, state.drivetrain_health, state.drags, engine_torque, step)

	bars: [Corner]f32
	front := anti_roll_forces(car.front_anti_roll, {bar_travel_of(car, state, .Front_Left), bar_travel_of(car, state, .Front_Right)})
	rear := anti_roll_forces(car.rear_anti_roll, {bar_travel_of(car, state, .Rear_Left), bar_travel_of(car, state, .Rear_Right)})
	bars = {.Front_Left = front[0], .Front_Right = front[1], .Rear_Left = rear[0], .Rear_Right = rear[1]}

	force := [3]f32{0, 0, -GRAVITY / car.body.inverse_mass}
	torque: [3]f32
	touching := 0
	for &wheel_state, corner in state.wheels {
		wheel := car.wheels[corner]
		pose := wheel_pose(wheel.suspension, state.corners[corner], wheel.spring_damper.platform_height, tyre.hub_offset, wheel_state.travel, state.steering.rack, wheel_state.angle)
		// the drivetrain counts every wheel's spin as rolling forward; a wheel spins about its own axle, which
		// points out of the car on either side, so the two sides turn opposite ways for the same roll
		sense := math.sign(pose.axle.x)
		input := Wheel_Input {
			spin               = sense * state.drivetrain.spins[corner],
			drive_torque       = sense * spin_up[corner],
			car_spin           = linalg.quaternion_mul_vector3(to_car, body.angular_velocity),
			anti_roll          = bars[corner],
			damage_sensitivity = DAMAGE_SETTINGS[state.damage.mode].damper_sensitivity,
		}
		output := update_wheel(wheel, tyre, &wheel_state, pose, wheel_contact(level, contacts, tyre, body^, pose, wheel_state), input, step)
		force += linalg.quaternion_mul_vector3(to_world, output.force)
		torque += linalg.quaternion_mul_vector3(to_world, output.moment)
		state.drags[corner] = {sense * output.spin_torque, output.hold_torque}
		state.dirt = min(state.dirt + DIRT_PER_SOIL * output.thrown_soil, DIRT_MOST)
		if output.touching do touching += 1
	}

	drag_force, drag_torque := air_drag(car.drag_area, body^)
	force += drag_force
	torque += drag_torque + gyroscopic_torque(car.body, body^)
	force += soft_push(car, level, state, events)
	for spring in state.springs[:state.spring_count] {
		spring_push, spring_turn := spring_force(car.body, body^, spring, step)
		force += spring_push
		torque += spring_turn
	}
	linear, angular := accelerations(car.body, body^, force, torque)
	accelerate(body, linear, angular, step)
	hold_still(body)
	if link, in_world := contacts.(^World_Link); in_world do solve_in_world(link, car, state, step)
	move(body, step)
	measure_accelerations(body, step)
	for &hinge, part in state.hinges do step_hinge(car.hinges[part], &hinge, body^, step)
	for &mount, part in state.mounts do step_mount(car.mounts[part], &mount, body^, step)
	// (hole loose-part-bodies :tags (physics vehicle) :sev missing-system :needs (loose-parts car-hull)) a part torn off or gone only stops moving with the car; the original made it a free body of its own (the car's centre velocity and spin, 20 kg a door, 5 kg the rest, unit inertia) with its part hull, hitting the ground and the car, put to sleep after its sleep delay
	update_recovery_timers(&state.recovery, touching, nil, step)
	if len(level.route_spline) >= 2 do state.progress = nearest_progress(level.route_spline, body.position, state.progress)
	if _, original := contacts.(Prop_World); original && state.steps % COLLISION_EVERY == 0 do collide_with_ground(car, level, state)
	if quad, crossed := crossed_barrier(level.brake_walls, before, body.position).?; crossed do report(events, Barrier_Crossed{quad})
	if quad, entered := entered_penetration(level.brake_walls, before, body.position).?; entered do report(events, Penetration_Entered{quad})
}

@(private = "file")
bar_travel_of :: proc(car: Car, state: ^Car_State, corner: Corner) -> f32 {
	return bar_travel(car.wheels[corner].suspension, state.wheels[corner], state.corners[corner])
}

// The ground or prop under a wheel, the nearer: from the hub out along the strut, against the front of the faces, so
// a hub already under the ground finds none; car frame.
@(private = "file")
wheel_contact :: proc(level: Level, contacts: Contact_World, tyre: Tyre, body: Body_State, pose: Wheel_Pose, wheel: Wheel_State) -> Maybe(Wheel_Contact) {
	hub := body.position + linalg.quaternion_mul_vector3(body.orientation, pose.hub)
	reach := hub + linalg.quaternion_mul_vector3(body.orientation, pose.strut_axis) * GROUND_SEARCH_REACH
	hit: Ground_Cast
	ground_velocity: [3]f32
	found: bool
	switch meets in contacts {
	case Prop_World:
		hit, found = ground_cast(level, hub, reach)
		if on_prop, prop_velocity, onto := prop_cast(level, meets, hub, reach); onto && (!found || on_prop.fraction < hit.fraction) {
			hit, ground_velocity, found = on_prop, prop_velocity, true
		}
	case ^World_Link:
		hit, ground_velocity, found = world_cast(level, meets^, hub, reach)
	}
	if !found do return nil
	surface_a, surface_b := level.materials[hit.surfaces[0]], level.materials[hit.surfaces[1]]
	point := hit.point
	_, soil := soil_height(surface_a, surface_b, hit.blend, point.xy)
	to_car := conj(body.orientation)
	wear := wheel.tyre.wear[tread_zone(wheel.angle)]
	return Wheel_Contact {
		normal = linalg.quaternion_mul_vector3(to_car, hit.normal),
		velocity = linalg.quaternion_mul_vector3(to_car, point_velocity(body, point) - ground_velocity),
		hub_height = max(hit.fraction * GROUND_SEARCH_REACH - soil, RIM_FLOOR), // along the search, as the original
		ground = blend_ground(tyre, wear, surface_a, surface_b, hit.blend),
	}
}
