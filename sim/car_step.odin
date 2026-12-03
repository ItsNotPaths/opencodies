package sim

import "core:math"
import "core:math/linalg"

// A triangle of the stage's ground, corners in metres, and the material it is made of.
Ground_Triangle :: struct {
	corners:  [3][3]f32,
	material: u8, // into Level.materials
}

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
	recovery:          Recovery_State,
	progress:          f32, // along the route spline, as nearest_progress counts it
}

// the tyre's air as the original started it, before the setup's pressure
TYRE_AIR_TEMPERATURE :: 333.15 // K
TYRE_AIR_VOLUME :: 0.0015708 // m3
TYRE_START_TEMPERATURE :: 293.15 // K, tread, carcass and rim
IDLE_SPEED :: 900 * math.PI / 30 // rad/s, the engine at the start
// m the wheel's ground search reaches above and below the hub, along the strut
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) the original's search, read not ported
GROUND_SEARCH_REACH :: 1.0

// A sound car standing at a place, engine idling, in the start hold.
rest_car :: proc(car: Car, position: [3]f32, orientation: quaternion128) -> (state: Car_State) {
	state.body = {position = position, orientation = orientation}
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
	state.engine_health = {cylinders = {{spark = true}, {spark = true}, {spark = true}, {spark = true}}, oil_pump = 1, coolant_flows = true}
	rest_engine_health(car.engine, &state.engine)
	state.recovery = rest_recovery()
	return
}

// One step of the car in the order read from the original: the controls through the start hold, the steering
// and the control unit; the engine; the drivetrain against the tyres' hold of the last step; each wheel on the
// ground; then the air and the body. The wheels' forces reach the body in the same step.
// (hole car-hull :tags (physics vehicle) :sev missing-system :needs (car-step level-load)) the body has no hull yet: a car on its roof falls through the ground
step_car :: proc(car: Car, tyre: Tyre, level: Level, assists: Assists, state: ^Car_State, controls: Controls, step: f32) {
	// the respawn's wait runs every step; a car waiting frozen does not move
	if placement, placed := update_respawn(&state.recovery, step).?; placed && len(level.route_spline) >= 2 {
		position, orientation := place_car(level.route_spline, state.progress, nil, placement.tilted)
		state.body = {position = position, orientation = orientation}
	}
	if _, frozen := state.recovery.phase.(Respawning); frozen do return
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
			damage_sensitivity = 1,
		}
		output := update_wheel(wheel, tyre, &wheel_state, pose, wheel_contact(level, tyre, body^, pose, wheel_state), input, step)
		force += linalg.quaternion_mul_vector3(to_world, output.force)
		torque += linalg.quaternion_mul_vector3(to_world, output.moment)
		state.drags[corner] = {sense * output.spin_torque, output.hold_torque}
		if output.touching do touching += 1
	}

	drag_force, drag_torque := air_drag(car.drag_area, body^)
	force += drag_force
	torque += drag_torque + gyroscopic_torque(car.body, body^)
	linear, angular := accelerations(car.body, body^, force, torque)
	accelerate(body, linear, angular, step)
	hold_still(body)
	move(body, step)
	measure_accelerations(body, step)
	update_recovery_timers(&state.recovery, touching, nil, step)
	if len(level.route_spline) >= 2 do state.progress = nearest_progress(level.route_spline, body.position, state.progress)
}

@(private = "file")
bar_travel_of :: proc(car: Car, state: ^Car_State, corner: Corner) -> f32 {
	return bar_travel(car.wheels[corner].suspension, state.wheels[corner], state.corners[corner])
}

// The ground under a wheel: a line through the hub along the strut, against the level's triangles; car frame.
@(private = "file")
wheel_contact :: proc(level: Level, tyre: Tyre, body: Body_State, pose: Wheel_Pose, wheel: Wheel_State) -> Maybe(Wheel_Contact) {
	hub := body.position + linalg.quaternion_mul_vector3(body.orientation, pose.hub)
	down := linalg.quaternion_mul_vector3(body.orientation, pose.strut_axis)
	hit, found := ground_hit(level, hub - down * GROUND_SEARCH_REACH, down, 2 * GROUND_SEARCH_REACH)
	if !found do return nil
	material := level.materials[hit.material]
	point := hub - down * GROUND_SEARCH_REACH + down * hit.distance
	_, soil := soil_height(material, material, 0, point.xy)
	to_car := conj(body.orientation)
	wear := wheel.tyre.wear[tread_zone(wheel.angle)]
	return Wheel_Contact {
		normal = linalg.quaternion_mul_vector3(to_car, hit.normal),
		velocity = linalg.quaternion_mul_vector3(to_car, point_velocity(body, point)),
		hub_height = linalg.dot(hub - point, hit.normal) - soil,
		ground = blend_ground(tyre, wear, material, material, 0),
	}
}

Ground_Hit :: struct {
	distance: f32, // m along the search
	normal:   [3]f32, // unit, facing the search's start
	material: u8,
}

// The nearest triangle a line from start along direction meets within length; both faces count.
ground_hit :: proc(level: Level, start, direction: [3]f32, length: f32) -> (nearest: Ground_Hit, found: bool) {
	nearest.distance = length
	for triangle in level.ground {
		a, b, c := triangle.corners[0], triangle.corners[1], triangle.corners[2]
		edge_one, edge_two := b - a, c - a
		across := linalg.cross(direction, edge_two)
		determinant := linalg.dot(edge_one, across)
		if abs(determinant) < 1e-9 do continue
		offset := start - a
		u := linalg.dot(offset, across) / determinant
		if u < 0 || u > 1 do continue
		turned := linalg.cross(offset, edge_one)
		v := linalg.dot(direction, turned) / determinant
		if v < 0 || u + v > 1 do continue
		distance := linalg.dot(edge_two, turned) / determinant
		if distance < 0 || distance >= nearest.distance do continue
		normal := linalg.normalize(linalg.cross(edge_one, edge_two))
		if linalg.dot(normal, direction) > 0 do normal = -normal
		nearest = {distance, normal, triangle.material}
		found = true
	}
	return
}
