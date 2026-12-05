package sim

import "core:math"
import "core:math/linalg"

// (hole wheel :tags (physics chassis) :sev unchecked :needs (rigid-body collision spring-damper tyre)) geometry, travel, forces to the car, anti-roll bar, ground blend and bumps ported, not yet checked against the original; the corner's own load damage waits in corner-load-damage; ledger: ledger/wheel.txt

// One corner's suspension: a lower wishbone hinged on the body, a strut from its outer joint up to the top
// mount, and a steering rod from the hub carrier to the rack. Body points are in the car frame (x to the side,
// y along the car, z up). Carrier points are in the carrier's own frame, from the wishbone's outer joint, where
// the top mount sits at (strut_offset, 0, strut length).
Suspension :: struct {
	joint_mount:         [3]f32, // the wishbone's hinge
	joint_axis:          [3]f32, // unit, the hinge line
	wishbone_length:     f32, // m
	wishbone_side:       f32, // -1 or 1: which way the wishbone swings out from its hinge
	top_mount:           [3]f32,
	top_mount_up:        [3]f32, // unit, the way a hard landing pushes the top mount
	top_mount_side:      [3]f32, // unit, the way a side hit pushes it
	top_mount_up_give:   f32, // m at full damage
	top_mount_side_give: f32,
	strut_offset:        f32, // m, the outer joint to the side of the strut's line
	strut_length:        f32, // m, top mount to outer joint at no travel, without the spring platform
	axle_inclination:    f32, // rad, the axle out of the strut's plane: camber
	bent_camber:         f32, // rad of extra camber at full bend
	hub_point:           [3]f32, // carrier
	rod_mount:           [3]f32, // carrier, the steering rod's end
	rack_mount:          [3]f32, // the rod's other end with the rack centred
	rack_axis:           [3]f32, // the way that end moves per unit of rack travel
	rod_length:          f32, // m
	rod_side:            f32, // -1 or 1: which way the carrier turns to meet the rod
	steered:             bool,
	inverse_mass:        f32, // 1/kg: the wheel, hub and brake that move with the travel
}

// What damage has done to one corner, 0 none to 1 full.
Corner_Damage :: struct {
	top_mount_up:   f32,
	top_mount_side: f32,
	rod:            f32, // the steering rod bent shorter
	bend:           f32, // -1 to 1, a bent hub: more camber, and an axle that wobbles as the wheel turns
}

// m the steering rod loses at full damage
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
ROD_BEND :: 0.015

// how far a fully bent hub's axle tips, as a share of its length
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
BEND_WOBBLE :: 0.07

// Where the suspension holds the wheel, in the car frame.
Wheel_Pose :: struct {
	joint:      [3]f32, // the wishbone's outer joint, the strut's foot
	carrier:    matrix[3, 3]f32, // carrier frame to car frame
	hub:        [3]f32,
	axle:       [3]f32, // unit, the spin axis
	strut_axis: [3]f32, // unit, down the strut: the way the travel grows
}

wheel_pose :: proc(suspension: Suspension, damage: Corner_Damage, platform_height, hub_offset, travel, rack, wheel_angle: f32) -> (pose: Wheel_Pose) {
	top := suspension.top_mount
	top += suspension.top_mount_up * (suspension.top_mount_up_give * damage.top_mount_up)
	top += suspension.top_mount_side * (suspension.top_mount_side_give * damage.top_mount_side)

	// the wishbone swings about its hinge until its outer joint is a strut's length from the top mount
	hinge := suspension.joint_axis
	height := travel + suspension.strut_length + platform_height
	strut := math.sqrt(height * height + suspension.strut_offset * suspension.strut_offset)
	off_plane := linalg.dot(hinge, suspension.joint_mount - top)
	toward_top := top + hinge * off_plane - suspension.joint_mount
	reach := linalg.length(toward_top)
	toward_top /= reach
	cosine, sine := triangle_angle(suspension.wishbone_length, reach, strut * strut - off_plane * off_plane, suspension.wishbone_side)
	pose.joint = suspension.joint_mount + suspension.wishbone_length * (cosine * toward_top + sine * linalg.cross(hinge, toward_top))
	up := (top - pose.joint) / strut

	// the carrier turns about the strut until its steering rod meets the rack
	along := [3]f32{suspension.strut_offset, 0, height} / strut
	rod_height := linalg.dot(suspension.rod_mount, along)
	rod_out := suspension.rod_mount - along * rod_height
	rod_reach := linalg.length(rod_out)
	rack_end := suspension.rack_mount
	if suspension.steered do rack_end += suspension.rack_axis * rack
	to_rack := rack_end - (pose.joint + up * rod_height)
	rack_height := linalg.dot(up, to_rack)
	to_rack -= up * rack_height
	rack_reach := linalg.length(to_rack)
	to_rack /= rack_reach
	rod := suspension.rod_length - ROD_BEND * damage.rod
	cosine, sine = triangle_angle(rack_reach, rod_reach, rod * rod - rack_height * rack_height, suspension.rod_side)
	toward_rod := cosine * to_rack + sine * linalg.cross(up, to_rack)
	pose.carrier = basis(up, toward_rod) * linalg.transpose(basis(along, rod_out / rod_reach))

	// camber, and a bent hub's axle sweeping a cone as the wheel turns
	camber := suspension.axle_inclination + damage.bend * suspension.bent_camber
	wobble := clamp(2 * damage.bend, -1, 1) * BEND_WOBBLE
	axle := [3]f32{math.cos(camber), 0, math.sin(camber)}
	axle += [3]f32{-math.sin(camber), 0, math.cos(camber)} * (wobble * math.cos(wheel_angle))
	axle.y = -wobble * math.sin(wheel_angle)
	pose.axle = pose.carrier * linalg.normalize(axle)
	pose.hub = pose.joint + pose.carrier * suspension.hub_point - pose.axle * hub_offset
	pose.strut_axis = -up
	return
}

// The angle at the corner between sides a and b of a triangle, from the square of the side across; turned to
// the given side, and flat when the sides cannot close.
@(private = "file")
triangle_angle :: proc(a, b, across_squared, side: f32) -> (cosine, sine: f32) {
	cosine = (a * a + b * b - across_squared) / (2 * a * b)
	if cosine >= 1 do return 1, 0
	if cosine <= -1 do return -1, 0
	return cosine, math.sqrt(1 - cosine * cosine) * side
}

// the rotation with columns side, axis x side and axis
@(private = "file")
basis :: proc(axis, side: [3]f32) -> matrix[3, 3]f32 {
	third := linalg.cross(axis, side)
	return {
		side.x, third.x, axis.x,
		side.y, third.y, axis.y,
		side.z, third.z, axis.z,
	}
}

// The tyre is the stage's, the same on all four, so the wheel takes it each step.
Wheel :: struct {
	suspension:    Suspension,
	spring_damper: Spring_Damper,
	tyre_pressure: f32, // Pa, the setup's, at the tyre's starting temperature
}

Corner :: enum {
	Front_Left,
	Front_Right,
	Rear_Left,
	Rear_Right,
}

Wheel_State :: struct {
	travel:       f32, // m, the spring's extension
	travel_speed: f32, // m/s, positive extending
	angle:        f32, // rad, the wheel's turn, within one turn
	damper_wear:  Damper_Wear,
	tyre:         Tyre_State,
}

// Where the wheel meets the ground this step, from the contact search, in the car frame.
Wheel_Contact :: struct {
	normal:     [3]f32,
	velocity:   [3]f32, // m/s, of the contact point against the ground
	hub_height: f32, // m from the hub to the soil's top along the search
	ground:     Ground,
}

// What the car hands each wheel this step.
Wheel_Input :: struct {
	spin:               f32, // rad/s, from the drivetrain
	drive_torque:       f32, // N m spinning the wheel up this step, from the drivetrain
	car_spin:           [3]f32, // rad/s, the car's angular velocity, car frame
	anti_roll:          f32, // N along the strut, from anti_roll_forces
	damage_sensitivity: f32, // the damage setting's scale on damper wear
}

// What the wheel hands the car, in the car frame about its origin.
Wheel_Output :: struct {
	force:       [3]f32, // N
	moment:      [3]f32, // N m
	spin_torque: f32, // N m, the tyre's on the wheel's spin, for the drivetrain
	hold_torque: f32, // N m the standing tyre resists the spin with, for the drivetrain's brakes
	thrown_soil: f32, // m2/s, the tyre's
	touching:    bool,
}

// a hard stop just past each rubber, measured from the platform as the rubbers are. The original measured it
// from the travel alone, so the stop sat 1.5 to 4 cm into the bump rubber depending on the platform height.
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
BUMP_STOP_PAST :: 0.05
DROOP_STOP_PAST :: 0.02

// kg m2, for the spinning wheel's gyroscopic push only; the drivetrain's wheel inertia also counts the
// driveline the wheel turns
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
WHEEL_SPIN_INERTIA :: 0.14

// The share of the torque spinning the wheel up that the car takes back about the axle. A rigid car would take it
// all through the halfshafts and calipers. Less of it softens power-on squat, brake dive and torque steer, which
// suits a game; nothing else of the drive reacts on the car. The original had it as a bare -0.7 times the spin's
// acceleration, which only equals the torque because it spun every wheel at 1 kg m2.
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
DRIVE_REACTION_SHARE :: 0.7

// One step of a wheel in the original's order, after the car has placed it and searched for the ground: the
// tyre, the travel with the springs, damper and anti-roll bar, then the forces to the car and the wheel's turn.
update_wheel :: proc(wheel: Wheel, tyre: Tyre, state: ^Wheel_State, pose: Wheel_Pose, contact: Maybe(Wheel_Contact), input: Wheel_Input, step: f32) -> (output: Wheel_Output) {
	tyre_force, tyre_torque: [3]f32
	if touch, has := contact.?; has {
		touching := Tyre_Touch {
			normal      = touch.normal,
			axle        = pose.axle,
			velocity    = touch.velocity,
			spin        = input.spin,
			hub_height  = touch.hub_height,
			wheel_angle = state.angle,
		}
		if result, pressed := update_tyre(tyre, &state.tyre, touch.ground, touching, step); pressed {
			frame, _ := contact_frame(touch.normal, pose.axle)
			tyre_force = from_contact_frame(frame, result.force)
			tyre_torque = from_contact_frame(frame, result.torque)
			output.spin_torque = result.spin_torque
			output.hold_torque = result.hold_torque
			output.thrown_soil = result.thrown_soil
			output.touching = true
		}
	} else {
		lift_tyre(&state.tyre)
	}

	// the wheel moves along the strut under the tyre, the springs and the bar, damped implicitly
	suspension := suspension_force(wheel.spring_damper, state.damper_wear, state.travel, state.travel_speed)
	wear_damper(&state.damper_wear, suspension.bump_load, input.damage_sensitivity)
	// (hole corner-load-damage :tags (physics chassis) :sev missing-system :needs (wheel damage)) nothing bends a corner by its own loads: in the original a hard strut load pushed the top mount up (squared past a limit), a torque on the hub bent it, a side load on the rim past 28 kN shortened the steering rod (fully at 60 kN), each scaled by the setting's corner sensitivity; which loads these are is partly guessed, and the out of round tables that lower the rim floor have no writer found
	inverse_mass := wheel.suspension.inverse_mass
	push := input.anti_roll + suspension.force + linalg.dot(tyre_force, pose.strut_axis)
	speed := (push * inverse_mass * step + state.travel_speed) / (suspension.damping * inverse_mass * step + 1)
	speed = clamp(speed, -100, 100)
	acceleration := (speed - state.travel_speed) / step
	platform := wheel.spring_damper.platform_height
	lowest := wheel.spring_damper.inner_bump_rubber - BUMP_STOP_PAST - platform
	highest := wheel.spring_damper.outer_bump_rubber + DROOP_STOP_PAST - platform
	state.travel = clamp(state.travel + speed * step, lowest, highest)
	state.travel_speed = speed

	// the car takes the tyre's force at the hub, less what moved the wheel along the strut
	output.force = tyre_force - acceleration / inverse_mass * pose.strut_axis
	turning := input.spin * pose.axle + input.car_spin
	momentum := WHEEL_SPIN_INERTIA * input.spin * pose.axle
	output.moment = linalg.cross(pose.hub, output.force) + tyre_torque
	output.moment -= DRIVE_REACTION_SHARE * input.drive_torque * pose.axle + linalg.cross(turning, momentum)

	// the original added 20 pi to any angle under 20 pi, so the angle flipped by 20 pi every step
	state.angle = math.mod(state.angle + input.spin * step, math.TAU)
	return
}

@(private = "file")
from_contact_frame :: proc(frame: Tyre_Frame, components: [3]f32) -> [3]f32 {
	return frame.lateral * components.x + frame.forward * components.y + frame.normal * components.z
}

// The travel an anti-roll bar sees: a top mount pushed up by damage shortens it.
bar_travel :: proc(suspension: Suspension, state: Wheel_State, damage: Corner_Damage) -> f32 {
	return state.travel - damage.top_mount_up * suspension.top_mount_up_give
}

// An anti-roll bar is a spring on the travel difference between its two wheels, pushing them toward level. The
// car works it out once per step, before its wheels, from both wheels' travel now. The original took each
// wheel's travel as stored after that wheel's own update, so a wheel could meet the other side's travel from
// the step before.
anti_roll_forces :: proc(stiffness: f32, travels: [2]f32) -> [2]f32 {
	force := -(travels[0] - travels[1]) * stiffness
	return {force, -force}
}

// The ground under the tyre: two surfaces blended, 0 all of a to 1 all of b. Each surface's frictions first take
// the tyre's grip on that kind of surface; the weights are not renormalised, as in the original.
blend_ground :: proc(tyre: Tyre, tread_wear: f32, a, b: Material, blend: f32) -> Ground {
	grip_a := (1 - blend) * surface_grip(tyre, a.kind, a.water, tread_wear)
	grip_b := blend * surface_grip(tyre, b.kind, b.water, tread_wear)
	return {
		static_friction = grip_a * a.static_friction + grip_b * b.static_friction,
		kinetic_friction = grip_a * a.kinetic_friction + grip_b * b.kinetic_friction,
		soil_static_friction = grip_a * a.soil_static_friction + grip_b * b.soil_static_friction,
		soil_kinetic_friction = grip_a * a.soil_kinetic_friction + grip_b * b.soil_kinetic_friction,
		sink_factor = math.lerp(a.sink_factor, b.sink_factor, blend),
		soil_thickness = math.lerp(a.soil_thickness, b.soil_thickness, blend),
		soil_density = math.lerp(a.soil_density, b.soil_density, blend),
		water = math.lerp(a.water, b.water, blend),
		rolling_resistance = math.lerp(a.rolling_resistance, b.rolling_resistance, blend),
	}
}

// Where the hard ground and the soil's top sit above a hit polygon at a horizontal position, two surfaces
// blended as in blend_ground. The original weighted the bumps the other way round from everything else.
soil_height :: proc(a, b: Material, blend: f32, position: [2]f32) -> (hard, soil: f32) {
	if bumps, has := a.bumps.?; has do hard += (1 - blend) * bump_height(bumps, position)
	if bumps, has := b.bumps.?; has do hard += blend * bump_height(bumps, position)
	hard += math.lerp(a.ground_offset, b.ground_offset, blend)
	soil = hard + math.lerp(a.soil_thickness, b.soil_thickness, blend)
	return
}
