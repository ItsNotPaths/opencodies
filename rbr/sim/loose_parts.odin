package sim

import "core:math"
import "core:math/linalg"

// (hole loose-parts :tags (physics vehicle) :sev unchecked :needs (rigid-body collision)) doors, bonnet and exhaust swinging on their hinges, bumpers and wing wobbling on their mounts, ported, run each step after the body; they push nothing back on the car; a part torn off waits on loose-part-bodies; the contacts a part takes while on the car, and the impulse that tears a door off, are not traced; ledger: ledger/loose_parts.txt

Hinged_Part :: enum {
	Door_Left,
	Door_Right,
	Bonnet,
	Exhaust,
}

Mounted_Part :: enum {
	Front_Bumper,
	Rear_Bumper,
	Wing,
}

// Free inside a window, a spring past it; pushed past its give it drags the window along, like a worn latch.
Hinge_Stop :: struct {
	centre:     f32, // rad, where the window starts
	half_width: f32, // rad
	stiffness:  f32, // N m/rad
	damping:    f32, // N m s/rad
	give:       f32, // rad past the window before it drags
}

// Car frame, from the centre of gravity, at angle 0.
Hinge :: struct {
	axis:        [3]f32, // unit
	point:       [3]f32, // m
	lever:       [3]f32, // m from the hinge to the part's centre
	rest:        quaternion128, // the part's orientation
	face_normal: [3]f32, // the side the air pushes on
	face_area:   f32, // m2
	least:       f32, // rad
	most:        f32, // rad
	start:       f32, // rad
	restitution: f32, // share of its speed the part bounces back off a limit with
	inertia:     f32, // kg m2 about the axis
	mass:        f32, // kg
	stop:        Maybe(Hinge_Stop),
	starts_free: bool, // the exhaust swings from the start
}

Hinge_Phase :: enum {
	Latched,
	Swinging,
	Torn_Off,
}

Hinge_State :: struct {
	phase:       Hinge_Phase,
	angle:       f32, // rad
	speed:       f32, // rad/s
	stop_centre: f32, // rad, where the stop's window has been dragged to
}

HINGE_FRICTION :: 0.3 // N m, while it swings; the original had none at rest
HINGE_TOP_SPEED :: 10.0 // rad/s
AIR_STILL :: 0.001 // m/s, slower is no wind

// The original started a free part at its most angle where it meant to start it at its start angle.
rest_hinge :: proc(hinge: Hinge) -> Hinge_State {
	stop_centre: f32
	if stop, has := hinge.stop.?; has do stop_centre = stop.centre
	return {phase = .Swinging if hinge.starts_free else .Latched, angle = hinge.start, stop_centre = stop_centre}
}

// A swinging part feels the car's acceleration at its hinge, gravity, the car's turning and the air.
step_hinge :: proc(hinge: Hinge, state: ^Hinge_State, car: Body_State, step: f32) {
	if state.phase != .Swinging do return
	to_car := linalg.quaternion_inverse(car.orientation)
	turn := linalg.quaternion_angle_axis_f32(state.angle, hinge.axis)
	lever := linalg.quaternion_mul_vector3(turn, hinge.lever)

	// the original took the car's acceleration at its centre, not at the hinge
	hinge_point := car.position + linalg.quaternion_mul_vector3(car.orientation, hinge.point)
	felt := linalg.quaternion_mul_vector3(to_car, point_acceleration(car, hinge_point) - [3]f32{0, 0, -GRAVITY})
	torque := -hinge.mass * linalg.dot(hinge.axis, linalg.cross(lever, felt))

	speed := linalg.length(car.velocity)
	if speed > AIR_STILL {
		wind := linalg.quaternion_mul_vector3(to_car, -car.velocity / speed)
		normal := linalg.quaternion_mul_vector3(turn, hinge.face_normal)
		push := wind * (0.5 * AIR_DENSITY * speed * speed * abs(linalg.dot(normal, wind)) * hinge.face_area)
		torque += linalg.dot(hinge.axis, linalg.cross(lever, push))
	}
	if stop, has := hinge.stop.?; has do torque += stop_torque(stop, &state.stop_centre, state.angle, state.speed)
	torque -= HINGE_FRICTION * math.sign(state.speed)

	car_turning := linalg.dot(hinge.axis, linalg.quaternion_mul_vector3(to_car, car.smoothed_angular_acceleration))
	swing := clamp(state.speed + (torque / hinge.inertia - car_turning) * step, -HINGE_TOP_SPEED, HINGE_TOP_SPEED)
	// a torque can stop the part in one step but not swing it back
	if state.speed != 0 && math.sign(swing) != math.sign(state.speed) do swing = 0
	angle := state.angle + swing * step
	if angle > hinge.most {
		angle = hinge.most
		if swing > 0 do swing *= -hinge.restitution
	}
	if angle < hinge.least {
		angle = hinge.least
		if swing < 0 do swing *= -hinge.restitution
	}
	state.angle, state.speed = angle, swing
}

stop_torque :: proc(stop: Hinge_Stop, centre: ^f32, angle, speed: f32) -> f32 {
	over: f32
	if angle > centre^ + stop.half_width {
		over = min(angle - (centre^ + stop.half_width), stop.give)
		centre^ = max(centre^, angle - stop.half_width - stop.give)
	} else if angle < centre^ - stop.half_width {
		over = max(angle - (centre^ - stop.half_width), -stop.give)
		centre^ = min(centre^, angle + stop.half_width + stop.give)
	}
	if over == 0 do return 0
	return -over * stop.stiffness - speed * stop.damping
}

// The part's centre and orientation in the car frame, for drawing it.
hinge_pose :: proc(hinge: Hinge, state: Hinge_State) -> (position: [3]f32, orientation: quaternion128) {
	turn := linalg.quaternion_angle_axis_f32(state.angle, hinge.axis)
	return hinge.point + linalg.quaternion_mul_vector3(turn, hinge.lever), turn * hinge.rest
}

Mount_Phase :: enum {
	Fixed,
	Loose,
	Gone,
}

Mount_State :: struct {
	phase:    Mount_Phase,
	offset:   [3]f32, // m from the mount point, car frame
	velocity: [3]f32, // m/s, car frame
}

MOUNT_STIFFNESS :: 1000.0 // per s2
MOUNT_DAMPING :: 10.0 // per s
MOUNT_LOW :: [3]f32{-0.02, -0.02, -0.03} // m the part can sag from its mount
MOUNT_HIGH :: [3]f32{0.02, 0.005, 0.01} // m

// A loose part on its mount point (car frame, from the centre of gravity) wobbles with the car.
step_mount :: proc(point: [3]f32, state: ^Mount_State, car: Body_State, step: f32) {
	if state.phase != .Loose do return
	world_point := car.position + linalg.quaternion_mul_vector3(car.orientation, point)
	felt := linalg.quaternion_mul_vector3(linalg.quaternion_inverse(car.orientation), [3]f32{0, 0, -GRAVITY} - point_acceleration(car, world_point))
	state.velocity += (felt - MOUNT_STIFFNESS * state.offset - MOUNT_DAMPING * state.velocity) * step
	state.offset += state.velocity * step
	held := linalg.clamp(state.offset, MOUNT_LOW, MOUNT_HIGH)
	// the original kept the speed into the stop
	for axis in 0 ..< 3 do if held[axis] != state.offset[axis] do state.velocity[axis] = 0
	state.offset = held
}
