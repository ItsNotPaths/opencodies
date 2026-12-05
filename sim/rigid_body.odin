package sim

import "core:math/linalg"

// (hole rigid-body :tags (physics base) :sev unchecked :needs (math)) integration, point motion, impulses, ported; not yet checked against the original; ledger: ledger/rigid_body.txt

GRAVITY :: 9.81 // m/s2

Body_Pose :: struct {
	position:    [3]f32,
	orientation: quaternion128, // body to world
}

pose_of :: proc(state: Body_State) -> Body_Pose {
	return {state.position, state.orientation}
}

place :: proc(pose: Body_Pose, point: [3]f32) -> [3]f32 {
	return pose.position + linalg.quaternion_mul_vector3(pose.orientation, point)
}

unplace :: proc(pose: Body_Pose, point: [3]f32) -> [3]f32 {
	return linalg.quaternion_mul_vector3(conj(pose.orientation), point - pose.position)
}

// What a body is, fixed for a run.
Body :: struct {
	inverse_mass:    f32, // 1/kg
	inverse_inertia: matrix[3, 3]f32, // body frame, 1/(kg m2)
}

// Where a body is and how it moves. Velocities are in the world frame.
Body_State :: struct {
	position:                      [3]f32,
	orientation:                   quaternion128, // body to world
	velocity:                      [3]f32,
	angular_velocity:              [3]f32,
	last_velocity:                 [3]f32, // at the end of the last step, so the next sees collisions too
	last_angular_velocity:         [3]f32,
	smoothed_acceleration:         [3]f32, // felt by the driver and the wheel
	smoothed_angular_acceleration: [3]f32,
}

// An impulse turns the body by only this share of what a rigid body would. Nothing in physics asks for it.
// Real cars are not rigid: tyres, bushings and the shell flex and soak up the turning part of a hit, and a hit
// spreads over a patch instead of a point, so a point impulse overstates the lever. As design it keeps kerbs,
// rocks and walls from spinning or flipping the car out of all proportion, keeps crashes readable, and calms
// the jitter of stacked contacts. The original had it as a bare 0.6.
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
IMPULSE_TURN_SHARE :: 0.6

// a car moving slower than this (m/s) and spinning slower than this (rad/s) is held still. The original
// compared the squared speeds with 1e-5, about 3.2 mm/s.
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
REST_SPEED :: 0.003

// world frame inverse inertia applied to a world vector
turn_response :: proc(body: Body, state: Body_State, torque: [3]f32) -> [3]f32 {
	local := linalg.quaternion_mul_vector3(conj(state.orientation), torque)
	return linalg.quaternion_mul_vector3(state.orientation, body.inverse_inertia * local)
}

// total force and torque, world frame, to accelerations
accelerations :: proc(body: Body, state: Body_State, force, torque: [3]f32) -> (linear, angular: [3]f32) {
	return force * body.inverse_mass, turn_response(body, state, torque)
}

// semi-implicit Euler: velocities first, then the pose from the new velocities
accelerate :: proc(state: ^Body_State, linear, angular: [3]f32, step: f32) {
	state.velocity += linear * step
	state.angular_velocity += angular * step
}

// the car's rest rule, between accelerate and move. Spin is only cut when the car has stopped moving as well.
hold_still :: proc(state: ^Body_State) {
	if linalg.dot(state.velocity, state.velocity) >= REST_SPEED * REST_SPEED do return
	state.velocity = 0
	if linalg.dot(state.angular_velocity, state.angular_velocity) < REST_SPEED * REST_SPEED do state.angular_velocity = 0
}

// first order turn, renormalised every step
move :: proc(state: ^Body_State, step: f32) {
	state.position += state.velocity * step
	half := state.angular_velocity * (step / 2)
	turn := quaternion(real = 1, imag = half.x, jmag = half.y, kmag = half.z)
	state.orientation = linalg.normalize(turn * state.orientation)
}

// after move: what the step changed the velocities by, smoothed, then remembered for the next step
measure_accelerations :: proc(state: ^Body_State, step: f32) {
	linear := (state.velocity - state.last_velocity) / step
	angular := (state.angular_velocity - state.last_angular_velocity) / step
	state.smoothed_acceleration = 0.2 * state.smoothed_acceleration + 0.8 * linear
	state.smoothed_angular_acceleration = 0.2 * state.smoothed_angular_acceleration + 0.8 * angular
	state.last_velocity = state.velocity
	state.last_angular_velocity = state.angular_velocity
}

// -w x (I w): the torque that keeps the angular momentum of a body with unequal inertias as it spins; world
// frame. The original added it for the car alone.
gyroscopic_torque :: proc(body: Body, state: Body_State) -> [3]f32 {
	local := linalg.quaternion_mul_vector3(conj(state.orientation), state.angular_velocity)
	momentum := linalg.inverse(body.inverse_inertia) * local
	return linalg.quaternion_mul_vector3(state.orientation, linalg.cross(momentum, local))
}

point_velocity :: proc(state: Body_State, point: [3]f32) -> [3]f32 {
	return state.velocity + linalg.cross(state.angular_velocity, point - state.position)
}

// the original left out the centripetal part: it took (w x w) x r, always zero, where w x (w x r) belongs
point_acceleration :: proc(state: Body_State, point: [3]f32) -> [3]f32 {
	arm := point - state.position
	spin := state.angular_velocity
	centripetal := linalg.cross(spin, linalg.cross(spin, arm))
	return state.smoothed_acceleration + linalg.cross(state.smoothed_angular_acceleration, arm) + centripetal
}

apply_impulse :: proc(body: Body, state: ^Body_State, impulse, point: [3]f32) {
	state.velocity += impulse * body.inverse_mass
	turn := turn_response(body, state^, linalg.cross(point - state.position, impulse))
	state.angular_velocity += IMPULSE_TURN_SHARE * turn
}

// how much the point's speed along normal changes per unit impulse along normal
inverse_mass_at :: proc(body: Body, state: Body_State, point, normal: [3]f32) -> f32 {
	return coupled_inverse_mass(body, state, point, normal, normal)
}

// how much the point's speed along direction changes per unit impulse along pushed
coupled_inverse_mass :: proc(body: Body, state: Body_State, point, direction, pushed: [3]f32) -> f32 {
	arm := point - state.position
	turn := turn_response(body, state, linalg.cross(arm, pushed))
	linear := body.inverse_mass * linalg.dot(direction, pushed)
	angular := IMPULSE_TURN_SHARE * linalg.dot(linalg.cross(arm, direction), turn)
	return linear + angular
}
