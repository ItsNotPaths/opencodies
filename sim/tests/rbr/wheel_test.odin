package tests

import "core:math"
import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

// a front left strut from the shipped data
FRONT_LEFT :: sim.Suspension {
	joint_mount         = {0.38, -2.55, 0.05},
	joint_axis          = {0, -1, 0},
	wishbone_length     = 0.33,
	wishbone_side       = -1,
	top_mount           = {0.54, -2.505, 0.70},
	top_mount_up        = {0, 0, 1},
	top_mount_side      = {-1, 0, 0},
	top_mount_up_give   = 0.05,
	top_mount_side_give = 0.05,
	strut_offset        = -0.09,
	strut_length        = 0.425,
	axle_inclination    = -0.08,
	bent_camber         = 0.1,
	hub_point           = {0.075, 0, 0.11},
	rod_mount           = {0, 0.12, 0.04},
	rack_mount          = {0.37, -2.427, 0.08},
	rack_axis           = {1, 0, 0},
	rod_length          = 0.3358,
	rod_side            = -1,
	steered             = true,
	inverse_mass        = 0.04,
}

GRAVEL_SPRINGS :: sim.Spring_Damper {
	spring_length         = 0.31,
	spring_stiffness      = 50000,
	helper_minimum_length = 0.03,
	helper_length         = 0.07,
	helper_stiffness      = 15000,
	platform_height       = 0.01,
	inner_bump_rubber     = 0.17,
	outer_bump_rubber     = 0.41,
	bump_rubber_stiffness = 300000,
	droop_stiffness       = 600000,
	rubber_damping        = 20000,
	bump_damping          = 5000,
	rebound_damping       = 7000,
}

REST_TRAVEL :: 0.25

pose_at :: proc(travel, rack: f32, damage := sim.Corner_Damage{}, angle: f32 = 0) -> sim.Wheel_Pose {
	return sim.wheel_pose(FRONT_LEFT, damage, GRAVEL_SPRINGS.platform_height, 0, travel, rack, angle)
}

// every link keeps its length: the wishbone about its hinge, the strut to the top mount, the rod to the rack
holds_its_links :: proc(test: ^testing.T, pose: sim.Wheel_Pose, travel, rack: f32) {
	arm := pose.joint - FRONT_LEFT.joint_mount
	testing.expect_value(test, math.round(linalg.length(arm) * 1e4), 3300)
	testing.expect(test, abs(linalg.dot(arm, FRONT_LEFT.joint_axis)) < 1e-4, "the wishbone left its hinge plane")
	height := travel + FRONT_LEFT.strut_length + GRAVEL_SPRINGS.platform_height
	strut := math.sqrt(height * height + FRONT_LEFT.strut_offset * FRONT_LEFT.strut_offset)
	testing.expect(test, abs(linalg.length(FRONT_LEFT.top_mount - pose.joint) - strut) < 1e-4, "the strut changed length")
	rod_mount := pose.joint + pose.carrier * FRONT_LEFT.rod_mount
	rack_end := FRONT_LEFT.rack_mount + FRONT_LEFT.rack_axis * rack
	testing.expect(test, abs(linalg.length(rack_end - rod_mount) - FRONT_LEFT.rod_length) < 1e-4, "the steering rod changed length")
	testing.expect(test, abs(linalg.length(pose.axle) - 1) < 1e-5, "the axle is not unit")
}

// at rest and centred the wheel stands outboard under its top mount, near straight ahead
@(test)
strut_stands_the_wheel_up :: proc(test: ^testing.T) {
	pose := pose_at(REST_TRAVEL, 0)
	holds_its_links(test, pose, REST_TRAVEL, 0)
	testing.expect(test, pose.joint.x > FRONT_LEFT.joint_mount.x, "the wishbone swung inboard")
	testing.expect(test, pose.hub.x > FRONT_LEFT.top_mount.x && pose.hub.z < FRONT_LEFT.top_mount.z, "the hub is not outboard and below")
	testing.expect(test, abs(pose.axle.y) < 0.02, "the wheel is steered at the centre")
	// the strut's lean turns the set inclination into a few degrees of negative camber, more in bump
	testing.expect(test, pose.axle.z > 0.02 && pose.axle.z < 0.08, "no negative camber at rest")
	testing.expect(test, pose_at(0.17, 0).axle.z > pose.axle.z, "no camber gain in bump")
	testing.expect(test, pose.strut_axis.z < -0.9, "the strut axis does not point down")
}

// across the travel and the rack every link holds; more travel lowers the hub, the rack turns the wheel both ways
@(test)
links_hold_through_travel_and_steering :: proc(test: ^testing.T) {
	last_height: f32 = 1e9
	for travel: f32 = 0.16; travel <= 0.40; travel += 0.02 {
		for rack: f32 = -0.03; rack <= 0.031; rack += 0.01 do holds_its_links(test, pose_at(travel, rack), travel, rack)
		height := pose_at(travel, 0).hub.z
		testing.expect(test, height < last_height, "more travel did not lower the hub")
		last_height = height
	}
	left := pose_at(REST_TRAVEL, -0.02).axle.y
	right := pose_at(REST_TRAVEL, 0.02).axle.y
	testing.expect(test, left * right < 0 && abs(left) > 0.05 && abs(right) > 0.05, "the rack does not steer both ways")

	fixed := FRONT_LEFT
	fixed.steered = false
	testing.expect_value(test, sim.wheel_pose(fixed, {}, 0.01, 0, REST_TRAVEL, 0.02, 0), sim.wheel_pose(fixed, {}, 0.01, 0, REST_TRAVEL, 0, 0))
}

// a bent hub's axle sweeps a cone as the wheel turns; a straight one does not move with the turn
@(test)
bent_hub_wobbles :: proc(test: ^testing.T) {
	testing.expect_value(test, pose_at(REST_TRAVEL, 0, {}, 0).axle, pose_at(REST_TRAVEL, 0, {}, 2).axle)
	bent := sim.Corner_Damage{bend = 0.5}
	quarter := pose_at(REST_TRAVEL, 0, bent, math.PI / 2).axle
	three_quarter := pose_at(REST_TRAVEL, 0, bent, 3 * math.PI / 2).axle
	testing.expect(test, abs(quarter.y - three_quarter.y) > 0.1, "the bent axle does not toe in and out")
	testing.expect(test, abs(linalg.length(quarter) - 1) < 1e-5, "the bent axle is not unit")
}

@(test)
anti_roll_bar_levels_the_axle :: proc(test: ^testing.T) {
	testing.expect_value(test, sim.anti_roll_forces(20000, {0.25, 0.25}), [2]f32{0, 0})
	testing.expect_value(test, sim.anti_roll_forces(20000, {0.5, 0.25}), [2]f32{-5000, 5000})
}

lifted :: proc() -> (sim.Wheel, sim.Wheel_State) {
	return {suspension = FRONT_LEFT, spring_damper = GRAVEL_SPRINGS}, {travel = REST_TRAVEL}
}

// a hard stop sits just past each rubber, measured from the platform as the rubbers are: 2 cm past the droop
// stop, 5 cm into the bump rubber
@(test)
travel_stops_past_the_rubbers :: proc(test: ^testing.T) {
	wheel, state := lifted()
	state.travel_speed = 100
	sim.update_wheel(wheel, TARMAC, &state, pose_at(state.travel, 0), nil, {damage_sensitivity = 1}, 0.01)
	testing.expect_value(test, math.round((state.travel + 0.01) * 1000), 430)
	state.travel_speed = -100
	sim.update_wheel(wheel, TARMAC, &state, pose_at(state.travel, 0), nil, {damage_sensitivity = 1}, 0.01)
	testing.expect_value(test, math.round((state.travel + 0.01) * 1000), 120)
}

// the car feels the spinning wheel: its drive torque back about the axle, and a gyroscopic twist when it turns
@(test)
car_feels_the_spinning_wheel :: proc(test: ^testing.T) {
	moment :: proc(input: sim.Wheel_Input) -> [3]f32 {
		wheel, state := lifted()
		return sim.update_wheel(wheel, TARMAC, &state, pose_at(REST_TRAVEL, 0), nil, input, 0.0025).moment
	}
	pose := pose_at(REST_TRAVEL, 0)
	still := moment({spin = 50})
	driven := moment({spin = 50, drive_torque = 1000})
	testing.expect(test, linalg.length(driven - still + 700 * pose.axle) < 1e-2, "the drive reaction is not 0.7 of the torque")

	yaw := [3]f32{0, 0, 1}
	turning := moment({spin = 50, car_spin = yaw})
	expected := -0.14 * 50 * linalg.cross(yaw, pose.axle)
	testing.expect(test, linalg.length(turning - still - expected) < 1e-3, "no gyroscopic twist")
	testing.expect_value(test, moment({car_spin = yaw}), moment({}))
}

@(test)
wheel_turn_stays_within_a_turn :: proc(test: ^testing.T) {
	wheel, state := lifted()
	for _ in 0 ..< 1000 do sim.update_wheel(wheel, TARMAC, &state, pose_at(state.travel, 0), nil, {spin = -90}, 0.0025)
	testing.expect(test, abs(state.angle) < math.TAU, "the angle left the turn")
	testing.expect(test, abs(math.cos(state.angle) - math.cos(f32(-225))) < 1e-2 && abs(math.sin(state.angle) - math.sin(f32(-225))) < 1e-2, "the angle lost its place")
}

GRAVEL :: sim.Material {
	kind                  = .Gravel,
	ground_offset         = -0.01,
	static_friction       = 1,
	kinetic_friction      = 0.9,
	soil_thickness        = 0.01,
	bumps                 = sim.Bumps{amplitude = 0.004, wavelength = 0.35},
	rolling_resistance    = 0.02,
}

TARMAC_ROAD :: sim.Material {
	kind               = .Tarmac,
	static_friction    = 1.2,
	kinetic_friction   = 1.1,
	rolling_resistance = 0.01,
}

// at either end of the blend the ground is that surface alone, bumps included
@(test)
ground_blend_ends_are_one_surface :: proc(test: ^testing.T) {
	tyre := TARMAC
	tyre.surface_grip = {.Rough = 1, .Gravel = 0.8, .Tarmac = 1.1, .Snow = 0.5, .Dirt = 0.9, .Grass = 0.7}
	tyre.worn_grip = {.Rough = 1, .Gravel = 1, .Tarmac = 1, .Snow = 1, .Dirt = 1, .Grass = 1}
	all_gravel := sim.blend_ground(tyre, 0, GRAVEL, TARMAC_ROAD, 0)
	testing.expect_value(test, all_gravel.static_friction, 0.8)
	testing.expect_value(test, all_gravel.rolling_resistance, 0.02)
	testing.expect(test, abs(sim.blend_ground(tyre, 0, GRAVEL, TARMAC_ROAD, 1).static_friction - 1.32) < 1e-6, "the far end is not tarmac")

	spot := [2]f32{0.3, 1.7}
	hard, soil := sim.soil_height(GRAVEL, TARMAC_ROAD, 0, spot)
	testing.expect_value(test, hard, sim.bump_height({amplitude = 0.004, wavelength = 0.35}, spot) - 0.01)
	testing.expect_value(test, soil, hard + 0.01)
	hard, soil = sim.soil_height(GRAVEL, TARMAC_ROAD, 1, spot)
	testing.expect_value(test, hard, 0)
	testing.expect_value(test, soil, 0)
}
