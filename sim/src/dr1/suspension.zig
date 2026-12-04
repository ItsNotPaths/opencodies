// SuspensionSystem (T = car+0x610): the per-wheel ground, tyre and assist work of the substeps
const std = @import("std");
const body_model = @import("body.zig");
const math = @import("math.zig");
const aero = @import("aero.zig");
const drivetrain_model = @import("drivetrain.zig");
const engine_model = @import("engine.zig");
const tyre_model = @import("tyre.zig");
const Tyre = tyre_model.Tyre;
const V4 = body_model.V4;

// the driver aids as the car and its setup hold them
pub const Assists = extern struct {
    brake: f32, // car+0x6dd8 m_brake
    handbrake: f32, // car+0x6670 m_controls[10] [likely]
    anti_lock_control: f32, // car+0x50 m_abs_control: 0 off .. 1 on
    anti_lock_level: [2]f32, // setup+0x634 m_abs_level_on, +0x638 _off
    anti_lock_strength: [2]f32, // setup+0x63c m_abs_strength_on, +0x640 _off

    fn blend(assists: Assists, on_off: [2]f32) f32 {
        return (on_off[0] - on_off[1]) * assists.anti_lock_control + on_off[1];
    }
};

// SuspensionSystemWheelData+0x190
pub const Abs = extern struct {
    activated: bool = false, // m_absActivatedThisUpdate: set here, cleared by the caller
    active: bool = false, // m_absCurrentlyActive
};

// 0xf346c0 SuspensionSystem::updateAbs: ABS holds a forward-rolling braked wheel whose force passes the cap
// (speed-proportional tyre model) or whose slip ratio passes the peak slip, scaled by the ABS level
pub fn updateAbs(abs: *Abs, assists: Assists, rotating_forwards: bool, speed_proportional: bool, forward_force: f32, abs_cap: f32, tyre: Tyre, load_multiple: f32, handbrake_wheel: bool, braking_torque: f32) void {
    abs.active = false;
    if (!rotating_forwards or !(assists.brake > 0.1)) return;
    if (assists.handbrake > 0 and handbrake_wheel) return;
    const over = if (speed_proportional) forward_force > abs_cap else over: {
        const excess = if (tyre.has_record) tyre.peakSlipRatio(load_multiple) - 1 else -0.9;
        break :over tyre.slip.ratio > assists.blend(assists.anti_lock_level) * excess + 1;
    };
    if (!over) return;
    abs.active = true;
    if (braking_torque != 0) abs.activated = true;
}

// SurfaceSimulation (W+0x3b4 current): how a loose surface takes the tyre
pub const Surface = extern struct {
    coefficient_high: f32, // drag coefficient past the peak slip ratio
    coefficient_mid: f32,
    coefficient_low: f32, // braking past the peak
    coefficient_longitudinal: f32,
    maximum_depth: f32, // m the tyre sinks
    maximum_force_per_normal: f32,
    resists_torque_factor: f32,
    density: f32,
    depth_by_weight: f32,
    velocity_limit: f32,
    tyre_code: u32,
};

// the wheel side of the loose surface force
pub const Sinking = extern struct {
    side_velocity: f32, // SuspensionSystemWheelData+0x184
    forward_velocity: f32, // +0x188
    on_ground: bool, // +0xa0
    radius: f32, // Wheel+0x140
    width: f32, // Wheel+0x150
};

pub const SurfaceForce = extern struct { forward: f32 = 0, side: f32 = 0 };

// 0xf30f90 gravelV1: the sunk tyre ploughs the surface. Sideways the drag goes with the circle segment
// under the surface, forwards with depth x width; both capped by the ground impulse
pub fn gravel(simulation: Surface, sinking: Sinking, tyre: Tyre, ground_impulse: f32) SurfaceForce {
    const forward_speed = math.maxss(simulation.velocity_limit, sinking.forward_velocity);
    const radius = sinking.radius;
    const depth: f32 = if (sinking.on_ground) simulation.maximum_depth else 0;
    const height = radius - depth;
    const chord = @sqrt(radius * radius - height * height); // half chord at the surface
    const segment = radius * (math.asin(chord / radius) * radius) - chord * height;
    const coeff = coefficient(simulation, tyre);
    const side = @abs(sinking.side_velocity) * (simulation.density * 0.5 * sinking.side_velocity) * coeff * segment;
    const forward = simulation.coefficient_longitudinal * (0.5 * simulation.density * forward_speed * @abs(forward_speed)) * (depth * sinking.width);
    const limit = ground_impulse * simulation.maximum_force_per_normal;
    return .{ .forward = clampTo(forward, limit), .side = clampTo(side, limit) };
}

// the drag coefficient by how far the slip ratio is past the peak: high when driving, low when braking
fn coefficient(simulation: Surface, tyre: Tyre) f32 {
    const longitudinal = tyre.set.longitudinal;
    const peak: f32 = if (tyre.has_record) (longitudinal.peak_x4 - longitudinal.peak_x1) + longitudinal.peak_x1 else 0.1;
    var slip = tyre.slip.ratio;
    if (slip > 1) {
        if (!tyre.has_record) return (simulation.coefficient_high - simulation.coefficient_mid) * 1 + simulation.coefficient_mid;
        slip = 1;
    } else {
        slip = if (slip > -1) slip else -1;
        if (!(slip > 0)) return (simulation.coefficient_low - simulation.coefficient_mid) * unit((slip + peak) / (peak - 1)) + simulation.coefficient_mid;
    }
    return (simulation.coefficient_high - simulation.coefficient_mid) * unit((slip - peak) / (1 - peak)) + simulation.coefficient_mid;
}

fn unit(value: f32) f32 {
    return if (value > 1) 1 else math.maxss(value, 0);
}

fn clampTo(value: f32, limit: f32) f32 {
    return if (value > limit) limit else math.maxss(value, -limit);
}

// SuspensionSystemWheelData (T+0x10 + 0x1c0 i): the fields the tyre impulses read and write
pub const WheelData = extern struct {
    position: [4]f32, // +0x0 m_wheelWorldPos: the hub
    rest_position: [4]f32, // +0x10 m_wheelWorldRestPos
    spring_axis_world: [4]f32, // +0x20
    ground_normal: [4]f32, // +0x30 m_surfaceNormalCapped
    spring_axis: [4]f32, // +0x40 body frame
    height: f32, // +0x50: hub travel along the spring axis
    collision_force: [2]f32, // +0x58 side, forward
    height_if_on_ground: f32, // +0x60: where the ground puts the hub
    height_if_on_ground_next: f32, // +0x64: the same at the pose a step ahead, -1000 for none
    car_velocity: f32, // +0x68: body speed along the axis at the wheel
    bump_offset: [2]f32, // +0x78 backup, +0x7c: the road bumps' height
    external_grip: f32, // +0x98 m_externalGripMultiplier
    wheel_velocity: f32, // +0x6c: hub speed along the axis
    wheel_peak_velocity: f32, // +0x70
    ground_velocity: f32, // +0x74
    maximum_depth: f32, // +0x80
    base_tyre_spring: f32, // +0x84 tyreSpringConstant: before a puncture
    base_tyre_damping: f32, // +0x88
    tyre_spring: f32, // +0x8c activeTyreSpringConstant
    tyre_damping: f32, // +0x90 activeTyreSpringDamping
    active_maximum_depth: f32, // +0x94 activeMaximumDepth: deepest the tyre may sink
    in_air_factor: f32, // +0x9c m_wheelInAirFactor: 0 on the ground .. 1 in the air
    force_response: [12]f32, // +0xd0: axis, side, forward speed change at wheels 0..3 per unit axis impulse here
    side_response: [12]f32, // +0x100 sideForceResponse: the same per unit side impulse
    forward_response: [12]f32, // +0x130 forwardForceResponse
    side_impulse_sum: f32, // +0x160 accumulatedSideImpulseOnCar
    forward_impulse_sum: f32, // +0x164
    side_impulse: f32, // +0x168 sideImpulseOnCar
    forward_impulse: f32, // +0x16c
    torque: [2]f32, // +0x170 traction, rolling resistance
    perceived_inertia: f32, // +0x178
    impulse_on_car: f32, // +0x1a4 accumulatedImpulseOnCar
    road_impulse_on_tyre: f32, // +0x1a8 accumulatedRoadImpulseOnTyre
    rebound_rate: f32, // +0x1ac m_reboundRate: damper rate past the zone, over the slow rate
    bump_rate: f32, // +0x1b0 m_bumpRate
    side_axis: [4]f32, // +0xb0 m_wheelWorldSideAxis
    forward_axis: [4]f32, // +0xc0 m_wheelWorldForwardAxis
    on_ground: bool, // +0xa0
    tangent_peak_slip: f32, // +0x17c
    peak_slip_ratio: f32, // +0x180
    side_velocity: f32, // +0x184
    forward_velocity: f32, // +0x188
    anti_lock: Abs, // +0x190
    traction_control_activated: bool, // +0x192 m_atcActivatedThisUpdate
    traction_control_active: bool, // +0x193 m_atcCurrentlyActive
    stability_control_active: bool, // +0x194 m_espCurrentlyActive
    rotation_rate: f32, // +0x198 m_rotationRate
    force_request: [2]f32, // +0x19c m_forceRequestedFactorX, Z: summed request x dt
    height_before_noise: f32, // +0x54: heightIfOnGround without the bumps, clamped to the travel
};

// DynamicSuspensionParams: camber by suspension travel
pub const DynamicCamber = extern struct {
    compression_limit: f32,
    compression_offset: f32,
    compression_linearity: f32,
    extension_limit: f32,
    extension_offset: f32,
    extension_linearity: f32,
    ride_height: f32,

    // CarType::DynamicSuspensionParams::evaluate
    pub fn at(camber: DynamicCamber, height: f32) f32 {
        const offset = height + camber.ride_height;
        if (offset > 0) return camber.compression_offset * math.pow(below1(@abs(offset / (camber.ride_height + camber.compression_limit))), camber.compression_linearity);
        return camber.extension_offset * math.pow(below1(@abs(offset / (camber.ride_height + camber.extension_limit))), camber.extension_linearity);
    }
};

// the Wheel (W = car+0x7100 + 0x440 i) fields the tyre impulses read and write
pub const Wheel = extern struct {
    rest_position: [4]f32, // +0x10
    direction: [2]f32, // +0x20 m_directionZ, m_directionX: the wheel's heading in the body
    height_velocity: f32, // +0x4c
    peak_height_velocity: f32, // +0x50
    minimum_height: f32, // +0x94
    maximum_height: f32, // +0x98
    bump_stop_height: f32, // +0x9c
    spring_top_height: f32, // +0xa4
    slow_bump: f32, // +0xa8 N s/m
    fast_bump: f32, // +0xac
    fast_rebound: f32, // +0xb0
    slow_rebound: f32, // +0xb4
    bump_zone: f32, // +0xbc m_dampingZoneDivision, m/s
    rebound_zone: f32, // +0xc0
    anti_roll: f32, // +0xc4 m_antirollStrength
    inertia: f32, // +0x16c
    maximum_brake_torque: f32, // +0x178
    drive_proportion: f32, // +0x17c m_driveProportion
    applied_brake_torque: f32, // +0x3ac
    stability_control_brake_torque: f32, // +0x3b0 m_appliedBrakeTorqueESP
    grip_coefficient: f32, // +0x164 m_gripCoEfficient
    has_material: bool, // +0x100 m_contactMaterial not null
    metal: bool, // its tag is MET*
    skidding: [3]f32, // +0xd8 lateral, longitudinal (the game's X and Z), amount
    rotation_rate: f32, // +0x174
    generated_force: [3]f32, // +0x384 longitudinal, lateral, vertical
    upward_force: [2]f32, // +0x1ac on the suspension, on the tyre: summed
    patch_offset: [2]f32, // +0x70 m_patchOffsetX, Z: the carcass deflection of the low-speed model
    patch_offset_clamp_rate: [2]f32, // +0x78
    height: f32, // +0x80
    display_height_offset: f32, // +0x90
    grip_for_computer_driver: [2]f32, // +0xc8 longitudinal, lateral
    contact: bool, // +0xf0 m_contactSurface not null
    ground_effect: f32, // contact surface +0x34
    surface_normal: [4]f32, // +0x130
    radius: f32, // +0x140
    width: f32, // +0x150
    camber: f32, // +0x15c
    handbrake: bool, // +0x160 m_isHandbrakeWheel
    punctured: bool, // +0x190
    tyre: Tyre, // +0x1c0
    surface_force: [4]f32, // +0x390 longitudinal, lateral, vertical, patch velocity
    load_multiple: f32, // +0x3a0
    peak_load_multiple: f32, // +0x3a4
    surface_camber: f32, // +0x3a8
    surface: Surface, // +0x3b4 m_currentSurfaceSpec
    surface_target: Surface, // +0x3e0: the surface under the wheel, blended toward
    surface_rate: Surface, // +0x40c: blend speed per unit rate
    set_target: tyre_model.GraphSet, // +0x24c: the tyre graphs for that surface
    set_rate: tyre_model.GraphSet, // +0x2c0
    contact_surface: u16, // +0xf0 m_contactSurface as a ground material index, ground.none: in the air
    contacted: [3]u16, // +0x108 m_contactMaterialArray: beside the wheel, under it, the other side
    contacted_count: u32, // +0x120
    outermost_contacted: u32, // +0x124: 2 left, 0 right
    maximum_radius: f32, // +0x14c m_maxRadius
    critical_cosine: f32, // +0x154 m_criticalCosAlfa: past it the tyre's side touches
    radius_modifier: f32, // +0x1b8
    patch_point: [4]f32, // +0x60 m_patchPoint: where the low-speed carcass holds the ground, world
    temperature: [3]f32, // +0x198 tread: inner, middle, outer (by the camber side)
    wear: f32, // +0x1a4 m_tyreWear 0..1
    dirt: f32, // +0x1a8 m_tyreDirtLevel 0..1
    time_in_air: f32, // +0xec
    grip_available: f32, // +0x8c m_surfaceGripAvailable
    burst_grip: f32, // +0x168 m_gripModifierAfterTyreBurst
    has_geometry: bool, // +0xf8 m_contactGeometry not null
    brake_temperature: f32, // +0x1b4 K
    render_direction: [2]f32, // +0x28 m_renderDirectionZ, X: follows direction at a limited rate
    previous_render_direction: [2]f32, // +0x30
    last_direction: f32, // +0x48 m_lastDirection: direction X after the steering
    toe_in: f32, // +0x158
    visual_damage_angle: f32, // +0x1bc: turns the heading by twice it
    tyre_radius: f32, // +0x144
    smoothed_skidding: [2]f32, // +0xd0 X, Z
    smoothed_amount: f32, // +0xe4 m_smoothedSkidding
    visual_skid: f32, // +0xe8
    rotation_angle: [3]f32, // +0x180 now, +0x184 interpolated, +0x188 previous
    cosine_up: f32, // +0x18c m_cosAngleSurfaceNormalAtWheelAndCarUp
    damper_bump_multiple: f32, // +0xb8 m_edamperBumpMultiple
};

pub const Car = extern struct {
    mass: f32, // car+0x6590
    speed: f32, // car+0x8264
    up: [4]f32, // car+0x65e0
    body: body_model.Body, // car+0x17c0
    assists: Assists,
    camber: [2]DynamicCamber, // setup+0x39c front, +0x3f0 rear [likely]
    start_velocity: [4]f32, // car+0xf40, the body at the frame start
};

// SuspensionSystem fields
pub const System = extern struct {
    computer_driver_centre_of_mass_offset: f32, // T+0x0
    wheel_count: u32, // T+0x720 m_numberOfWheels
    ground_velocity_table: [4][4]f32, // T+0x7d0: ground axis speed change at wheel j per unit impulse at wheel i
    anti_lock_timer: f32, // T+0x810 m_timeToNextAbsUpdate
    anti_lock_period: f32, // T+0x814
    minimum_speed_for_normal_model: f32, // T+0x834: below it the low-speed tyre model
    braking_torque: [4]f32, // T+0x820 m_appliedBrakingTorque
    external_acceleration: [4]f32, // T+0x7a0
    external_angular_acceleration: [4]f32, // T+0x7b0
    car_acceleration: [4]f32, // T+0x7c0: external acceleration along each spring axis
    expectation_valid: bool, // T+0x710 m_expectation_is_valid: last frame left an expected end frame
    gear_ratio: f32, // T+0x818
    traction_control_filter: f32, // T+0x81c: traction control's engine torque scale, 1 off
    throttle_filter: f32, // T+0x84c m_stabilityThrottleFilter
    brake_filter: f32, // T+0x850 m_stabilityBrakeFilter
    engine_torque: f32, // T+0x854
    gear_delay: f32, // T+0x77c m_delayForGearSwitch
    wheels_on_ground: u32, // T+0x838
    ground_geometries: u32, // T+0x778 m_numGroundGeometries: not 0, no track query
};

// CarBodyState: the body at the frame start (car+0xe80) and as expected at its end (car+0xf60)
pub const Frame = extern struct {
    rows: [4][4]f32,
    velocity: [4]f32, // +0xc0
    angular_velocity: [4]f32, // +0xd0
};

pub const Impulses = extern struct {
    longitudinal: [4]f32,
    lateral: [4]f32,
    ground_effect: [4]f32, // longitudinal, from loose surfaces
};

// 0xf61090 SuspensionSystem::computeTyreImpulses for one substep. ground_impulse: the tyre's vertical
// impulse this substep, in and out (the loose-surface lift is added)
pub fn tyreImpulses(system: *System, car: Car, data: *[4]WheelData, wheels: *[4]Wheel, dt: f32, ground_impulse: *[4]f32, grip: [4]f32) Impulses {
    const quarter = 9.81 * car.mass * 0.5 * 0.5; // carHalfWeight, a quarter of the weight
    const timer = system.anti_lock_timer;
    system.anti_lock_timer = if (0 >= timer) system.anti_lock_period else timer - dt;
    const update_abs = 0 >= timer;
    const low_speed = system.minimum_speed_for_normal_model > car.speed;
    const crawling = 1 > car.speed;
    for (data) |*wheel_data| wheel_data.stability_control_active = false;
    const expected = quarter * dt;
    var result: Impulses = undefined;

    for (data, wheels, 0..) |*wheel_data, *wheel, wheel_index| {
        const tyre = &wheel.tyre;
        const rotation_rate = if (!(@abs(wheel_data.rotation_rate) < 1e-6)) wheel_data.rotation_rate else 0;
        const roll = rotation_rate * wheel.radius;
        const abs_roll = @abs(roll);
        const forward = body_model.dot4(body_model.pointVelocity(car.body, wheel_data.position), wheel_data.forward_axis);
        const upright = !(car.up[2] < 0.7);

        var request_lateral: f32 = 0; // lateral and longitudinal force request
        var request_longitudinal: f32 = 0;
        var blend: [2]f32 = .{ 1.1, 1 };
        if (low_speed) {
            const roll_floor = if (abs_roll < 1) 1 else abs_roll;
            const peak_scale = @abs(wheel_data.peak_slip_ratio * roll_floor);
            wheel.load_multiple = 1;
            tyre.patch_forward = roll;
            tyre.wheel_forward = forward;
            tyre.patch_side = wheel_data.side_velocity;
            if (upright) {
                request_lateral = wheel_data.side_velocity / (roll_floor * wheel_data.tangent_peak_slip);
                request_longitudinal = wheel_data.forward_velocity / peak_scale;
            }
            wheel.peak_load_multiple = if (1 < wheel.peak_load_multiple) wheel.peak_load_multiple else 1;
            blend = .{ 10, 9 };
        } else {
            const load = ground_impulse[wheel_index] / expected;
            const clamped: f32 = if (load > 4) 4 else if (!(load > 0)) 0 else load;
            wheel.load_multiple = clamped;
            wheel.peak_load_multiple = math.maxss(wheel.peak_load_multiple, clamped);
            const camber = cambers(car, wheel, wheel_data.*);
            tyre.setSlipRatio(forward, roll, wheel_data.side_velocity);
            tyre.setSlipAngle(forward, wheel_data.side_velocity);
            tyre.slip.direction = tyre_model.slipDirection(forward, roll, wheel_data.side_velocity);
            tyre.forces = if (tyre.set.longitudinal.preshape_1 > 0)
                tyre_model.ellipse(tyre.set, tyre.surface, tyre.slip, load, camber)
            else
                tyre_model.similarity(tyre.set, tyre.surface, tyre.slip, tyre.legacy, load, camber);
            tyre.setSkidding(forward, roll, load);
            tyre.patch_forward = roll;
            tyre.patch_side = wheel_data.side_velocity;
            tyre.wheel_forward = forward;
            if (upright) {
                request_lateral = tyre.forces.lateral;
                request_longitudinal = tyre.forces.longitudinal;
            }
        }

        const factors = patchFactors(wheel, wheel_data.*, dt);
        if (blend[0] > math.maxss(blend[1], abs_roll) and crawling) {
            const mix = unit2((blend[0] - math.maxss(blend[1], abs_roll)) / (blend[0] - blend[1]));
            const pull_lateral = factors[0] * soft(factors[0]) + 0.5 * wheel.patch_offset_clamp_rate[0];
            const pull_longitudinal = soft(factors[1]) * factors[1] - 0.5 * wheel.patch_offset_clamp_rate[1];
            request_lateral = request_lateral + (pull_lateral - request_lateral) * mix;
            request_longitudinal = request_longitudinal + (-pull_longitudinal - request_longitudinal) * mix;
        }

        const lateral_squared = request_lateral * request_lateral;
        const across = @sqrt(nonNegative(1 - lateral_squared));
        const strength = car.assists.blend(car.assists.anti_lock_strength);
        const atc_cap = math.maxss(strength, across);
        const abs_cap = math.maxss(across, strength);
        const rotating_forwards = !(rotation_rate < 0);
        var abs_held = false;
        if (update_abs) {
            updateAbs(&wheel_data.anti_lock, car.assists, rotating_forwards, low_speed, request_longitudinal, abs_cap, tyre.*, wheel.load_multiple, wheel.handbrake, system.braking_torque[wheel_index]);
            abs_held = wheel_data.anti_lock.active;
        }
        wheel_data.traction_control_active = (abs_held or rotating_forwards) and -atc_cap > request_longitudinal;
        if (wheel_data.traction_control_active) wheel_data.traction_control_activated = true;
        wheel_data.force_request[0] = dt * request_lateral + wheel_data.force_request[0];
        wheel_data.force_request[1] = dt * request_longitudinal + wheel_data.force_request[1];
        if (low_speed) {
            const norm_squared = lateral_squared + request_longitudinal * request_longitudinal;
            if (norm_squared > 1) {
                const inverse = 1 / @sqrt(norm_squared);
                request_lateral = request_lateral * inverse;
                request_longitudinal = request_longitudinal * inverse;
            }
        }

        var lateral: f32 = 0;
        var longitudinal: f32 = 0;
        if (wheel.contact) {
            const loose = gravel(wheel.surface, .{ .side_velocity = wheel_data.side_velocity, .forward_velocity = wheel_data.forward_velocity, .on_ground = wheel_data.on_ground, .radius = wheel.radius, .width = wheel.width }, tyre.*, ground_impulse[wheel_index]);
            const normal_dot = body_model.dot4(wheel.surface_normal, car.up);
            const flat: f32, const tilt: f32 = if (normal_dot > 1) .{ 1, 0 } else if (normal_dot > 0) .{ normal_dot, maxGround(1 - normal_dot * normal_dot) } else .{ 0, 1 };
            lateral = flat * loose.side;
            longitudinal = loose.forward;
            const vertical = @sqrt(tilt) * @abs(loose.side) + 0;
            wheel.surface_force = .{ longitudinal, lateral, vertical, wheel_data.forward_velocity };
            ground_impulse[wheel_index] = vertical / quarter + ground_impulse[wheel_index];
        }
        const grip_impulse = expected * grip[wheel_index];
        result.lateral[wheel_index] = -request_lateral * (wheel.grip_for_computer_driver[1] * grip_impulse) - lateral;
        result.longitudinal[wheel_index] = wheel.grip_for_computer_driver[0] * grip_impulse * -request_longitudinal - longitudinal;
        const ground_factor: f32 = if (!wheel.contact or 0 > wheel.ground_effect) -0.0 else -wheel.ground_effect;
        result.ground_effect[wheel_index] = ground_factor * longitudinal;
    }
    return result;
}

// the camber the tyre sees: static + dynamic (by travel) + the surface's tilt across the wheel
fn cambers(car: Car, wheel: *Wheel, wheel_data: WheelData) f32 {
    const params = if (wheel.rest_position[1] < 0) car.camber[0] else car.camber[1]; // a front wheel
    const dynamic = params.at(wheel.height + wheel.display_height_offset);
    const side: f32 = if (0 < wheel.rest_position[0]) -1 else 1;
    var camber = wheel.camber + side * dynamic;
    if (!wheel.contact) {
        wheel.tyre.effective_camber = 0;
        return camber;
    }
    const normal: V4 = wheel.surface_normal;
    const tangent = body_model.cross(normal, wheel_data.forward_axis);
    const tangent_squared = tangent * tangent;
    const tangent_unit = body_model.normalize4(tangent, (tangent_squared[2] + tangent_squared[3]) + (tangent_squared[0] + tangent_squared[1]));
    const side_axis: V4 = wheel_data.side_axis;
    const side_squared = side_axis * side_axis;
    const side_unit = body_model.normalize4(side_axis, (side_squared[0] + side_squared[1]) + (side_squared[2] + side_squared[3]));
    const cos = body_model.dot4(tangent_unit, side_unit);
    const tilt = body_model.dot4(normal, side_unit);
    const surface = math.acos(if (cos > 1) 1 else math.maxss(cos, -1)) * math.sign(tilt);
    camber = camber + surface;
    wheel.surface_camber = surface;
    wheel.tyre.effective_camber = camber;
    return camber;
}

// the low-speed carcass: the patch offset follows the ground and springs the request factors back
fn patchFactors(wheel: *Wheel, wheel_data: WheelData, dt: f32) [2]f32 {
    const forward_offset = wheel.patch_offset[1] - wheel_data.forward_velocity * dt;
    const side_offset = wheel.patch_offset[0] - dt * wheel_data.side_velocity;
    const factor_forward: f32, wheel.patch_offset[1] = if (forward_offset > 0.005) .{ 1, 0.005 } else if (!(forward_offset > -0.005)) .{ -1, -0.005 } else .{ forward_offset / 0.005, forward_offset };
    const factor_side: f32, wheel.patch_offset[0] = if (side_offset > 0.005) .{ -1, 0.005 } else if (!(side_offset > -0.005)) .{ 1, -0.005 } else .{ -side_offset / 0.005, side_offset };
    return .{ unit1(4 * wheel_data.side_velocity + factor_side), unit1(factor_forward - 4 * wheel_data.forward_velocity) };
}

// 1 from 0.25 up, the factor itself below
fn soft(factor: f32) f32 {
    return if (0 <= @abs(factor) - 0.25) 1 else @abs(factor);
}

fn unit1(value: f32) f32 {
    return if (value > 1) 1 else math.maxss(value, -1);
}

fn unit2(value: f32) f32 {
    return if (value > 1) 1 else if (0 < value) value else 0;
}

fn below1(value: f32) f32 {
    return if (value < 1) value else 1;
}

fn nonNegative(value: f32) f32 {
    return if (!(value < 0)) value else 0;
}

fn maxGround(value: f32) f32 {
    return if (0 > value) 0 else value;
}

// 0xf34820 SuspensionSystem::computeGroundImpulse: the tyre's vertical impulse per wheel. The tyre is a
// spring and damper on its depth below the ground, capped at 7.5 g; past its maximum depth the hub is
// pushed out and the ground pushed down. Wheels run in order: later ones see what earlier ones changed.
pub fn groundImpulses(system: System, mass: f32, data: *[4]WheelData, wheels: [4]Wheel, dt: f32) [4]f32 {
    const max_impulse = 9.81 * mass * dt * 7.5;
    var result: [4]f32 = undefined;
    for (data, wheels, 0..) |*wheel_data, wheel, wheel_index| {
        result[wheel_index] = 0;
        const start = wheel_data.height;
        const ground = wheel_data.height_if_on_ground - wheel_data.car_velocity * dt + wheel_data.ground_velocity * dt;
        wheel_data.height_if_on_ground = ground;
        wheel_data.height = if (start > wheel.bump_stop_height) wheel.bump_stop_height else math.maxss(start, wheel.minimum_height);
        if (0 > (wheel_data.height - start) * wheel_data.wheel_velocity) stopWheel(system, data, wheel, wheel_index);
        const depth = ground - wheel_data.height;
        if (depth < 0 or std.math.isNan(depth)) continue;

        wheel_data.on_ground = true;
        const closing = (wheel_data.ground_velocity - wheel_data.car_velocity) - wheel_data.wheel_velocity;
        const spring = math.minss(max_impulse, math.maxss(0, wheel_data.tyre_damping * closing * dt + wheel_data.tyre_spring * depth * dt));
        result[wheel_index] = spring + result[wheel_index];
        const per_impulse = hubResponse(wheel);
        wheel_data.wheel_velocity = spring * per_impulse + wheel_data.wheel_velocity;
        if (depth > wheel_data.active_maximum_depth) {
            wheel_data.height = wheel_data.height_if_on_ground - wheel_data.active_maximum_depth;
            if (closing > 0) {
                const so_far = result[wheel_index];
                var need = closing / (system.ground_velocity_table[wheel_index][wheel_index] + per_impulse);
                if (need + so_far > max_impulse) need = max_impulse - so_far;
                if (need > 0) {
                    result[wheel_index] = so_far + need;
                    wheel_data.wheel_velocity = wheel_data.wheel_velocity + per_impulse * need;
                    for (data, system.ground_velocity_table[wheel_index]) |*other, entry| other.ground_velocity = other.ground_velocity - entry * need;
                }
            }
        }
        wheel_data.road_impulse_on_tyre = result[wheel_index] + wheel_data.road_impulse_on_tyre;
    }
    return result;
}

// hub speed change per unit impulse: the mass of a solid disk with the wheel's inertia, 2 I / r^2
fn hubResponse(wheel: Wheel) f32 {
    return 1 / ((wheel.inertia + wheel.inertia) / (wheel.radius * wheel.radius));
}

// SuspensionSystem::forceWheelVelocityToZero: the travel clamp stopped the hub; the impulse that stops it
// moves the body at every wheel (the first wheel_count of them)
fn stopWheel(system: System, data: *[4]WheelData, wheel: Wheel, wheel_index: usize) void {
    const wheel_data = &data[wheel_index];
    const impulse = wheel_data.wheel_velocity / (wheel_data.force_response[wheel_index] + hubResponse(wheel));
    wheel_data.impulse_on_car = wheel_data.impulse_on_car + impulse;
    for (data[0..@min(system.wheel_count, 4)], wheel_data.force_response[0..@min(system.wheel_count, 4)]) |*other, response| {
        const velocity_change = response * impulse;
        other.car_velocity = other.car_velocity + velocity_change;
        other.wheel_velocity = other.wheel_velocity - velocity_change;
    }
    wheel_data.wheel_velocity = 0;
}

// the spring and bump stop setup of one axle (setup+0x2f0.., front first in Springs.axles)
pub const Axle = extern struct {
    maximum_spring_length: f32,
    maximum_spring_load: f32,
    mid_spring_length: f32, // the spring is two straight lines, through the mid and the max point
    mid_spring_load: f32,
    damper_length: f32,
    bump_stop_maximum_compression: f32,
    bump_stop_maximum_rate: f32,
    bump_stop_mid_compression: f32,
    bump_stop_mid_rate: f32,
};

pub const Damage = extern struct { spring: f32, anti_roll: f32, damper: f32 }; // car+0x11f0c + 0x20 i, scales

pub const Springs = extern struct {
    axles: [2]Axle, // front, rear
    load_scale: f32, // setup+0x5a0 m_downgradedMassScalar: scales both spring loads
    damage: [4]Damage,
};

// 0xf34fe0 SuspensionSystem::calculateLoadImpulses: spring, bump stop, damper and anti-roll impulse of
// each wheel, upwards on the car; nothing when the system has no wheels
pub fn loadImpulses(system: System, springs: Springs, data: [4]WheelData, wheels: [4]Wheel, dt: f32, result: *[4]f32) void {
    const rear_mean = (data[0].height + data[1].height) * 0.5;
    const front_mean = (data[2].height + data[3].height) * 0.5;
    for (0..@min(system.wheel_count, 4)) |wheel_index| {
        const wheel_data = data[wheel_index];
        const wheel = wheels[wheel_index];
        const damage = springs.damage[wheel_index];
        const axle = if (wheel_index <= 1) springs.axles[1] else springs.axles[0];
        const power = math.log(axle.bump_stop_maximum_rate / axle.bump_stop_mid_rate) / math.log(axle.bump_stop_maximum_compression / axle.bump_stop_mid_compression);
        const scale = axle.bump_stop_maximum_rate / math.pow(axle.bump_stop_maximum_compression, power);
        const from_top = math.maxss(0, wheel.spring_top_height - wheel_data.height);
        const to_bump_stop = math.minss(wheel.bump_stop_height - wheel_data.height, from_top);
        const compressed = math.minss(axle.maximum_spring_length, axle.damper_length) - from_top;
        const spring = damage.spring * springLoad(axle, springs.load_scale, compressed);
        const stop = if (axle.bump_stop_maximum_compression > to_bump_stop) scale * math.pow(axle.bump_stop_maximum_compression - to_bump_stop, power) else 0;
        const bump = if (!(wheel_data.wheel_velocity <= 0)) stop else 0;
        const anti_roll = (wheel_data.height - (if (wheel_index <= 1) rear_mean else front_mean)) * wheel.anti_roll * damage.anti_roll;
        result[wheel_index] = (((damping(wheel_data, wheel, damage.damper) + spring) + anti_roll) + bump) * dt;
    }
}

// CarType::calculate{Front,Rear}SpringLoadForCompression: bilinear through the mid and the max point
fn springLoad(axle: Axle, load_scale: f32, compressed: f32) f32 {
    const mid = axle.mid_spring_load * load_scale;
    const maximum = axle.maximum_spring_load * load_scale;
    if (0 > compressed) return 0;
    if (axle.mid_spring_length > compressed) return compressed * mid / axle.mid_spring_length;
    if (axle.maximum_spring_length > compressed) return (maximum - mid) * ((compressed - axle.mid_spring_length) / (axle.maximum_spring_length - axle.mid_spring_length)) + mid;
    return maximum;
}

// slow rate inside the zone, the rate ratio past it, bump and rebound apart
fn damping(wheel_data: WheelData, wheel: Wheel, scale: f32) f32 {
    const velocity = wheel_data.wheel_velocity;
    if (velocity > 0) {
        const rate = scale * wheel.slow_bump;
        if (!(velocity > wheel.bump_zone)) return velocity * rate;
        return (velocity * wheel_data.bump_rate + wheel.bump_zone * (1 - wheel_data.bump_rate)) * rate;
    }
    const rate = scale * wheel.slow_rebound;
    if (!(-velocity > wheel.rebound_zone)) return velocity * rate;
    return (velocity * wheel_data.rebound_rate - wheel.rebound_zone * (1 - wheel_data.rebound_rate)) * rate;
}

// 0xf33760 SuspensionSystem::calculateWheelPosition: the wheel's axes and hub in the world
pub fn wheelPosition(system: System, body: body_model.RigidBody, wheel_data: *WheelData, wheel: Wheel) void {
    const axis = body_model.transform(body.rows, wheel_data.spring_axis);
    wheel_data.spring_axis_world = axis;
    wheel_data.side_axis = body_model.transform(body.rows, .{ wheel.direction[0], wheel.direction[1], 0, 0 });
    wheel_data.forward_axis = body_model.transform(body.rows, .{ wheel.direction[1], -wheel.direction[0], 0, 0 });
    const rest = body_model.transform(body.rows, .{ wheel.rest_position[0], wheel.rest_position[1], (wheel.rest_position[2] - wheel.radius) - system.computer_driver_centre_of_mass_offset, 1 });
    wheel_data.rest_position = rest;
    wheel_data.position = rest + @as(V4, @splat(wheel_data.height)) * axis;
}

// 0xf4fab0 SuspensionSystem::createForceResponseTables: the speed change at every hub per unit impulse
// along each hub's axes, by a test impulse of 1e-4 m; also the body speeds at the hubs now
pub fn forceResponseTables(system: *System, body: body_model.RigidBody, data: *[4]WheelData, wheels: [4]Wheel) void {
    const count = @min(system.wheel_count, 4);
    const at: V4 = body.rows[3];
    var base: [4]V4 = undefined;
    for (data[0..count], wheels[0..count], base[0..count]) |*wheel_data, wheel, *velocity| {
        velocity.* = body_model.cross(body.angular_velocity, @as(V4, wheel_data.position) - at) + @as(V4, body.velocity);
        wheel_data.car_velocity = body_model.dot4(wheel_data.spring_axis_world, velocity.*);
        wheel_data.side_velocity = body_model.dot4(wheel_data.side_axis, velocity.*);
        wheel_data.forward_velocity = body_model.dot4(wheel_data.forward_axis, velocity.*) - wheel.radius * wheel_data.rotation_rate;
    }
    const epsilon = body.mass * 0.0001;
    for (0..3) |axis_index| {
        for (0..count) |source_index| {
            const source = &data[source_index];
            const direction: V4 = switch (axis_index) {
                0 => source.spring_axis_world,
                1 => source.side_axis,
                else => source.forward_axis,
            };
            const impulse = direction * @as(V4, @splat(epsilon));
            const angular_velocity = body_model.angularChange(body, impulse, @as(V4, source.position) - at) + @as(V4, body.angular_velocity);
            const velocity = @as(V4, @splat(body.inverse_mass)) * impulse + @as(V4, body.velocity);
            const row = switch (axis_index) {
                0 => &source.force_response,
                1 => &source.side_response,
                else => &source.forward_response,
            };
            for (data[0..count], wheels[0..count], base[0..count], 0..) |other, wheel, base_velocity, target_index| {
                const point_velocity = body_model.cross(angular_velocity, @as(V4, other.position) - at) + velocity;
                row[target_index] = (body_model.dot4(other.spring_axis_world, point_velocity) - other.car_velocity) / epsilon;
                row[4 + target_index] = (body_model.dot4(other.side_axis, point_velocity) - other.side_velocity) / epsilon;
                row[8 + target_index] = ((body_model.dot4(other.forward_axis, point_velocity) - wheel.radius * other.rotation_rate) - other.forward_velocity) / epsilon;
                if (axis_index == 0) {
                    const velocity_change = (point_velocity - base_velocity) * @as(V4, @splat(1 / epsilon));
                    const axis: V4 = other.spring_axis_world;
                    const across = velocity_change - axis * @as(V4, @splat(body_model.dot4(axis, velocity_change)));
                    system.ground_velocity_table[source_index][target_index] = body_model.dot4(across, source.ground_normal) / body_model.dot4(axis, source.ground_normal);
                }
            }
        }
    }
}

// 0xf54bd0 SuspensionSystem::copyStateBackToCar: the substeps' summed wheel impulses as forces on the body
// (the tyre force at the roll centre height for anti-dive and anti-squat), then the body step and the
// external accelerations. roll_centre: AdvancedRollCentre front (setup+0x11c) and rear (+0x128)
pub fn copyStateBack(system: System, body: *body_model.RigidBody, data: *[4]WheelData, wheels: *[4]Wheel, roll_centre: [2][3]f32, dt: f32) void {
    const inverse = 1 / dt;
    const up_axis: V4 = body.rows[2];
    const body_position: V4 = body.rows[3];
    for (data[0..@min(system.wheel_count, 4)], wheels[0..@min(system.wheel_count, 4)], 0..) |*wheel_data, *wheel, wheel_index| {
        const side = wheel_data.side_impulse_sum * inverse;
        const forward = wheel_data.forward_impulse_sum * inverse;
        wheel.generated_force[1] = side;
        wheel.generated_force[0] = forward;
        const force = @as(V4, @splat(side)) * @as(V4, wheel_data.side_axis) + @as(V4, @splat(forward)) * @as(V4, wheel_data.forward_axis);
        const centre = if (wheel_index > 1) roll_centre[0] else roll_centre[1];
        const row_right: V4 = body.rows[0];
        const row_up: V4 = body.rows[2];
        const row_forward = -@as(V4, body.rows[1]);
        const at: V4 = wheel_data.position;
        const centre_height = -(centre[2] * wheel.height + centre[1]);
        const force_forward = body_model.dot4(force, row_forward);
        const force_side = body_model.dot4(force, row_right);
        const scale = body_model.dot4(body_position - at, up_axis) * centre[0];
        const lever = centre_height / wheel.rest_position[0];
        body_model.applyForce(body, row_forward * @as(V4, @splat(force_forward)), (row_up * @as(V4, @splat(scale)) + at) - @as(V4, body.rows[3]));
        body_model.applyForce(body, (row_right + @as(V4, @splat(lever)) * row_up) * @as(V4, @splat(force_side)), at - @as(V4, body.rows[3]));
        const impulse = wheel_data.impulse_on_car;
        wheel_data.wheel_velocity = wheel_data.wheel_velocity - force_side * lever * dt / ((wheel.inertia + wheel.inertia) / (wheel.radius * wheel.radius));
        body_model.applyForce(body, @as(V4, @splat(impulse)) * @as(V4, wheel_data.spring_axis_world) * @as(V4, @splat(inverse)), at - @as(V4, body.rows[3]));
        wheel.generated_force[2] = impulse / dt;
        wheel.height = wheel_data.height;
        wheel.height_velocity = wheel_data.wheel_velocity;
        wheel.peak_height_velocity = wheel_data.wheel_peak_velocity;
        wheel.rotation_rate = wheel_data.rotation_rate;
        const sunk = wheel_data.height_if_on_ground - wheel_data.maximum_depth;
        const shown = if (!(sunk > wheel_data.height)) wheel_data.height else if (sunk > wheel.maximum_height) wheel.maximum_height else math.maxss(sunk, wheel.minimum_height);
        wheel.display_height_offset = shown - wheel_data.height;
        const road = wheel_data.road_impulse_on_tyre * inverse;
        wheel.upward_force[0] = impulse * inverse + wheel.upward_force[0];
        wheel.upward_force[1] = wheel.upward_force[1] + road;
        wheel_data.impulse_on_car = 0;
        wheel_data.road_impulse_on_tyre = 0;
        wheel_data.side_impulse_sum = 0;
        wheel_data.forward_impulse_sum = 0;
        wheel_data.side_impulse = 0;
        wheel_data.forward_impulse = 0;
        const axis: V4 = wheel_data.spring_axis_world;
        const normal: V4 = wheel_data.ground_normal;
        const along = body_model.dot4(axis, normal);
        body_model.applyForce(body, @as(V4, @splat(road / along)) * (normal - @as(V4, @splat(along)) * axis), at - @as(V4, body.rows[3]));
    }
    body_model.integrate(body, dt);
    const acceleration = @as(V4, system.external_acceleration) * @as(V4, @splat(dt));
    body.velocity = acceleration + @as(V4, body.velocity);
    body.angular_velocity = @as(V4, system.external_angular_acceleration) * @as(V4, @splat(dt)) + @as(V4, body.angular_velocity);
    body.rows[3] = @as(V4, @splat(0.5 * dt)) * acceleration + @as(V4, body.rows[3]);
}

fn hubVelocity(body: body_model.RigidBody, at: V4) V4 {
    return body_model.cross(body.angular_velocity, at - @as(V4, body.rows[3])) + @as(V4, body.velocity);
}

// 0xf5a7e0 SuspensionSystem::subSetupForFrame: the external accelerations since the frame start, which the body
// is set back to, and the ground heights a step ahead by ground.heightChecks (doHeightChecks) on the body
// integrated with the forces summed so far
pub fn subSetup(system: *System, body: *body_model.RigidBody, start: Frame, data: *[4]WheelData, wheels: *[4]Wheel, dt: f32, ground: anytype) void {
    const count = @min(system.wheel_count, 4);
    for (data[0..count], wheels[0..count]) |*wheel_data, wheel| wheelPosition(system.*, body.*, wheel_data, wheel);
    for (data[0..count]) |*wheel_data| wheel_data.car_velocity = body_model.dot4(hubVelocity(body.*, wheel_data.position), wheel_data.spring_axis_world);
    const inverse = 1 / dt;
    const velocity_change = @as(V4, body.velocity) - @as(V4, start.velocity);
    const angular_change = @as(V4, body.angular_velocity) - @as(V4, start.angular_velocity);
    body.velocity = start.velocity;
    body.angular_velocity = start.angular_velocity;
    system.external_acceleration = velocity_change * @as(V4, @splat(inverse));
    system.external_angular_acceleration = @as(V4, @splat(inverse)) * angular_change;
    for (data[0..count], 0..) |wheel_data, wheel_index| system.car_acceleration[wheel_index] = (wheel_data.car_velocity - body_model.dot4(hubVelocity(body.*, wheel_data.position), wheel_data.spring_axis_world)) * inverse;

    const saved = body.*;
    body_model.integrate(body, dt);
    for (data[0..count], wheels[0..count]) |*wheel_data, wheel| wheelPosition(system.*, body.*, wheel_data, wheel);
    ground.heightChecks(system, body.*, data, wheels, dt);
    var predicted: [4]f32 = undefined;
    for (data[0..count], 0..) |wheel_data, wheel_index| predicted[wheel_index] = wheel_data.height_if_on_ground;
    body.* = saved;
    for (data[0..count], wheels[0..count]) |*wheel_data, wheel| wheelPosition(system.*, body.*, wheel_data, wheel);
    forceResponseTables(system, body.*, data, wheels.*);
    for (data[0..count], predicted[0..count]) |*wheel_data, new| {
        const old = wheel_data.height_if_on_ground_next;
        wheel_data.height_if_on_ground = old;
        wheel_data.height_if_on_ground_next = new;
        wheel_data.ground_velocity = if (new == -1000 or old == -1000) 0 else ((new - old) + wheel_data.car_velocity * dt) / dt;
    }
}

// 0xf5c590 SuspensionSystem::setupForFrame: the tyre springs for punctures and bursts, the wheels moved by how far
// the body ended from where last frame expected it, the sums cleared; then subSetupForFrame.
// tyre_burst: car+0x11fd0
pub fn setupForFrame(system: *System, body: *body_model.RigidBody, start: Frame, end: Frame, tyre_burst: [4]bool, data: *[4]WheelData, wheels: *[4]Wheel, dt: f32, ground: anytype) void {
    const count = @min(system.wheel_count, 4);
    for (data[0..count], wheels[0..count], tyre_burst[0..count], system.braking_torque[0..count]) |*wheel_data, *wheel, burst, torque| {
        wheel_data.tyre_spring = wheel_data.base_tyre_spring;
        wheel_data.tyre_damping = wheel_data.base_tyre_damping;
        wheel_data.active_maximum_depth = wheel_data.maximum_depth;
        if (wheel.punctured) {
            wheel_data.tyre_spring = wheel_data.base_tyre_spring * 0.02;
            wheel_data.tyre_damping = wheel_data.base_tyre_damping * 0.1;
        }
        if (burst) wheel_data.active_maximum_depth = 0;
        wheel_data.in_air_factor = unit(if (wheel.contact) wheel_data.in_air_factor - dt else (dt + dt) + wheel_data.in_air_factor);
        wheel_data.force_request = .{ 0, 0 };
        wheel_data.traction_control_activated = wheel_data.traction_control_active;
        wheel_data.anti_lock.activated = torque != 0 and wheel_data.anti_lock.active;
        wheel_data.perceived_inertia = wheel.inertia;
        wheel.peak_load_multiple = 0;
    }
    if (system.expectation_valid) {
        const actual = body_model.Body{ .angular_velocity = start.angular_velocity, .velocity = start.velocity, .centre_of_mass = body.rows[3] };
        const expected = body_model.Body{ .angular_velocity = end.angular_velocity, .velocity = end.velocity, .centre_of_mass = end.rows[3] };
        for (data[0..count], wheels[0..count]) |*wheel_data, *wheel| {
            const actual_axis = body_model.transform(body.rows, wheel_data.spring_axis);
            const expected_axis = body_model.transform(end.rows, wheel_data.spring_axis);
            const position: V4 = .{ wheel.rest_position[0], wheel.rest_position[1], wheel.rest_position[2], 1 };
            const expected_position = body_model.transform(end.rows, position);
            const actual_position = body_model.transform(body.rows, position);
            const movement = body_model.dot4(actual_position - expected_position, actual_axis);
            const increase = body_model.dot4(actual_axis, body_model.pointVelocity(actual, actual_position)) - body_model.dot4(expected_axis, body_model.pointVelocity(expected, expected_position));
            wheel.height_velocity = wheel.height_velocity - increase;
            wheel.height = wheel.height - movement;
            wheel_data.height = wheel.height;
            if (wheel_data.height_if_on_ground_next != -1000) wheel_data.height_if_on_ground_next = wheel_data.height_if_on_ground_next - movement;
        }
    }
    for (data[0..count], wheels[0..count]) |*wheel_data, *wheel| {
        wheel.upward_force = .{ 0, 0 };
        wheel.generated_force = .{ 0, 0, 0 };
        wheel_data.impulse_on_car = 0;
        wheel_data.side_impulse_sum = 0;
        wheel_data.forward_impulse_sum = 0;
        wheel_data.side_impulse = 0;
        wheel_data.forward_impulse = 0;
        wheel_data.torque = .{ 0, 0 };
        wheel_data.collision_force = .{ 0, 0 };
        wheel_data.road_impulse_on_tyre = 0;
        wheel_data.on_ground = false;
        wheel_data.height = wheel.height;
        wheel_data.wheel_velocity = wheel.height_velocity;
        wheel_data.wheel_peak_velocity = wheel.height_velocity;
    }
    subSetup(system, body, start, data, wheels, dt, ground);
}

// the car fields traction control reads
pub const Traction = extern struct {
    automatic_gearbox: bool, // car+0x70bc DriveTrain.m_autoGearboxEnabled: the standard clutch rates, else the sequential ones
    upshift_cut: [2]f32, // ClutchRates.m_timeOffThrottleGearUp: setup+0x248, +0x264
    upshift_ramp: [2]f32, // m_timeOnThrottleATCTime: +0x24c, +0x268
    since_upshift: f32, // car+0x5a4 m_timeSinceLastGearUp
    manual_clutch: f32, // car+0x6668 m_controls[MANUAL_CLUTCH]
    final_clutch: f32, // car+0x667c m_controls[FINAL_CLUTCH]
    strength: [2]f32, // car+0x6cec m_atc_strength_on, off
    control: f32, // car+0x54 m_atc_control
};

const mph20: f32 = @bitCast(@as(u32, 0x410f0d85)); // neMPHToMPS(20)
const collision_limit = 10; // .data 0x32ec420, a tweak

// 0xf63310 SuspensionSystem::subUpdate: one substep of the wheels; the load, ground and tyre impulses, each through
// the force response tables, and the drivetrain. side: the drivetrain's view of the car, its wheel fields synced here
pub fn subUpdate(system: *System, car: Car, springs: Springs, traction: Traction, data: *[4]WheelData, wheels: *[4]Wheel, drivetrain: *drivetrain_model.Drivetrain, side: *drivetrain_model.CarSide, dt: f32, grip: [4]f32, engine_torque: f32) void {
    const count = @min(system.wheel_count, 4);
    const rate = @sqrt(body_model.dot4(car.start_velocity, car.start_velocity)) * dt * 5 / mph20;
    for (wheels[0..count]) |*wheel| surfaceTransition(wheel, rate);
    const torque = tractionLimit(system, car, traction, wheels.*, dt, engine_torque);

    const gravity: V4 = .{ 0, 0, -9.81, 0 };
    for (data[0..count], system.car_acceleration[0..count]) |*wheel_data, acceleration| {
        const velocity_change = acceleration * dt;
        wheel_data.car_velocity = wheel_data.car_velocity + velocity_change;
        wheel_data.wheel_velocity = body_model.dot4(wheel_data.spring_axis_world, gravity) * dt + (wheel_data.wheel_velocity - velocity_change);
    }
    var load: [4]f32 = undefined;
    loadImpulses(system.*, springs, data.*, wheels.*, dt, &load);
    for (data[0..count]) |*wheel_data| wheel_data.height = dt * wheel_data.wheel_velocity + wheel_data.height;
    for (0..count) |wheel_index| {
        data[wheel_index].impulse_on_car = data[wheel_index].impulse_on_car + load[wheel_index];
        for (0..count) |other_index| {
            const change = data[wheel_index].force_response[other_index] * load[wheel_index];
            data[other_index].car_velocity = data[other_index].car_velocity + change;
            data[other_index].wheel_velocity = data[other_index].wheel_velocity - change;
        }
        const wheel = wheels[wheel_index];
        data[wheel_index].wheel_velocity = data[wheel_index].wheel_velocity - load[wheel_index] / ((wheel.inertia + wheel.inertia) / (wheel.radius * wheel.radius));
    }
    var ground = groundImpulses(system.*, car.mass, data, wheels.*, dt);
    var impulses = tyreImpulses(system, car, data, wheels, dt, &ground, grip);

    for (data[0..count], wheels[0..count], 0..) |*wheel_data, wheel, wheel_index| {
        const collision_side = if (wheel_data.side_velocity * wheel_data.collision_force[0] < collision_limit) wheel_data.collision_force[0] else 0;
        const collision_forward = if ((wheel.radius * wheel_data.rotation_rate + wheel_data.forward_velocity) * wheel_data.collision_force[1] < collision_limit) wheel_data.collision_force[1] else 0;
        const response = wheel_data.side_response[4 + wheel_index];
        if (@abs(response) > 1e-6) {
            const stop_impulse = -wheel_data.side_velocity / response; // the impulse that stops the sliding
            impulses.lateral[wheel_index] = if (0 > stop_impulse) math.maxss(stop_impulse, impulses.lateral[wheel_index]) else math.minss(stop_impulse, impulses.lateral[wheel_index]);
        }
        wheel_data.side_impulse = impulses.lateral[wheel_index] + collision_side;
        wheel_data.forward_impulse = impulses.longitudinal[wheel_index] + collision_forward;
        wheel_data.side_impulse_sum = wheel_data.side_impulse_sum + wheel_data.side_impulse;
        wheel_data.forward_impulse_sum = wheel_data.forward_impulse_sum + wheel_data.forward_impulse;
    }
    const limit = car.mass * 9.81;
    for (data[0..count], wheels[0..count], 0..) |*wheel_data, wheel, wheel_index| {
        wheel_data.torque[0] = -(impulses.longitudinal[wheel_index] + impulses.ground_effect[wheel_index]) * wheel.radius / dt;
        const ground_load = ground[wheel_index] / dt;
        const limited = if (ground_load > limit) limit else math.maxss(ground_load, 0);
        const roll = if (wheel.tyre.has_record) wheel.tyre.rolling_resistance else 0;
        wheel_data.torque[1] = limited * roll * wheel.radius * math.sign(-wheel_data.rotation_rate);
    }

    toSide(system.*, data.*, wheels.*, car, side);
    drivetrain_model.integrate(drivetrain, side, torque, dt);
    drivetrain_model.copyBack(drivetrain, side);
    for (data, wheels, 0..) |*wheel_data, *wheel, wheel_index| {
        wheel_data.rotation_rate = side.rotation_rate[wheel_index];
        wheel_data.forward_velocity = side.forward_velocity[wheel_index];
        wheel.applied_brake_torque = side.applied_brake_torque[wheel_index];
    }
    if (drivetrain.has_wobbled) {
        drivetrain.has_wobbled = false;
        side.since_revolution_cut = 0;
    }

    for (0..count) |wheel_index| {
        const side_impulse = data[wheel_index].side_impulse;
        const forward_impulse = data[wheel_index].forward_impulse;
        const load_impulse = load[wheel_index];
        for (0..count) |other_index| {
            const source = &data[wheel_index];
            const change = source.side_response[other_index] * side_impulse + source.forward_response[other_index] * forward_impulse;
            data[other_index].car_velocity = data[other_index].car_velocity + change;
            data[other_index].wheel_velocity = data[other_index].wheel_velocity - change;
            data[other_index].side_velocity = data[other_index].side_velocity + ((source.side_response[4 + other_index] * side_impulse + source.force_response[4 + other_index] * load_impulse) + source.forward_response[4 + other_index] * forward_impulse);
            data[other_index].forward_velocity = data[other_index].forward_velocity + ((source.side_response[8 + other_index] * side_impulse + source.force_response[8 + other_index] * load_impulse) + source.forward_response[8 + other_index] * forward_impulse);
        }
    }
    for (data) |*wheel_data| wheel_data.wheel_peak_velocity = math.maxss(wheel_data.wheel_peak_velocity, wheel_data.wheel_velocity); // all four, whatever n
}

// the drivetrain's copy of the wheels
fn toSide(system: System, data: [4]WheelData, wheels: [4]Wheel, car: Car, side: *drivetrain_model.CarSide) void {
    for (data, wheels, 0..) |wheel_data, wheel, wheel_index| {
        side.traction_torque[wheel_index] = wheel_data.torque[0];
        side.rolling_torque[wheel_index] = wheel_data.torque[1];
        side.rotation_rate[wheel_index] = wheel_data.rotation_rate;
        side.forward_velocity[wheel_index] = wheel_data.forward_velocity;
        side.anti_lock_active[wheel_index] = wheel_data.anti_lock.active;
        side.position[wheel_index] = wheel_data.position;
        side.forward_axis[wheel_index] = wheel_data.forward_axis;
        side.radius[wheel_index] = wheel.radius;
        side.maximum_brake_torque[wheel_index] = wheel.maximum_brake_torque;
    }
    side.braking_torque = system.braking_torque;
    side.gear_ratio = system.gear_ratio;
    side.body = car.body;
}

// 0xf56110 Wheel::updateSurfaceTransition: the tyre graphs and the surface move toward the surface under the wheel;
// off the ground they jump there
fn surfaceTransition(wheel: *Wheel, rate: f32) void {
    if (!wheel.contact) {
        wheel.tyre.set = wheel.set_target;
        return;
    }
    approach(29, @ptrCast(&wheel.tyre.set), @ptrCast(&wheel.set_target), @ptrCast(&wheel.set_rate), rate);
    approach(10, @ptrCast(&wheel.surface), @ptrCast(&wheel.surface_target), @ptrCast(&wheel.surface_rate), rate); // the floats, not the tyre code
}

fn approach(comptime count: usize, current: *[count]f32, target: *const [count]f32, rates: *const [count]f32, rate: f32) void {
    for (current, target, rates) |*current_entry, target_entry, rate_entry| {
        const step = @abs(rate_entry * rate);
        current_entry.* = if (target_entry > current_entry.*) math.minss(current_entry.* + step, target_entry) else math.maxss(current_entry.* - step, target_entry);
    }
}

// the engine torque after traction control: cut while the clutch bites after an upshift, and as the driven
// wheels pass their peak slip
fn tractionLimit(system: *System, car: Car, traction: Traction, wheels: [4]Wheel, dt: f32, engine_torque: f32) f32 {
    const clutch_set: usize = if (traction.automatic_gearbox) 0 else 1;
    const ramp = traction.upshift_ramp[clutch_set];
    const cut = traction.upshift_cut[clutch_set];
    var shift: f32 = 0;
    if (ramp > 0 and cut + ramp > traction.since_upshift) {
        const fraction = (traction.since_upshift - cut) / ramp;
        shift = if (fraction > 1) 0 else if (fraction > 0) 1 - fraction else 1;
    }
    const speed = unit(car.speed / 6);
    const strength = math.maxss((traction.strength[0] - traction.strength[1]) * traction.control + traction.strength[1], unit(1 - traction.manual_clutch) * shift);
    const ratio = system.gear_ratio;
    if (!(engine_torque > 0) or ratio == 0) {
        system.traction_control_filter = 1;
        return engine_torque * system.throttle_filter;
    }
    const quarter = 0.25 * car.mass * 9.81;
    const count = @min(system.wheel_count, 4);
    var peak_torque: f32 = ratio * 0;
    var max_slip: f32 = 0;
    if (count != 0) {
        var sum: f32 = undefined;
        var slip: f32 = undefined;
        for (wheels[0..count], 0..) |wheel, wheel_index| {
            const peak = wheel.tyre.set.lateral.peak_y1 * quarter * wheel.radius;
            if (wheel_index == 0) {
                sum = if (wheel.drive_proportion > 0) peak + 0 else 0;
            } else if (wheel.drive_proportion > 0) sum = sum + peak;
            const peak_x1 = wheel.tyre.set.longitudinal.peak_x1;
            const peak_slip = (wheel.tyre.set.longitudinal.peak_x4 - peak_x1) + peak_x1;
            const slip_ratio = if (wheel.tyre.has_record) (peak_slip + wheel.tyre.slip.ratio) / (peak_slip - 1) else (0.1 + wheel.tyre.slip.ratio) / -0.9;
            slip = if (wheel_index == 0) unit(slip_ratio) else math.maxss(slip, unit(slip_ratio));
        }
        peak_torque = ratio * sum;
        max_slip = slip;
    }
    const clutch = -0.95 * traction.final_clutch + 0.95;
    const threshold = (unit(1 - clutch) - 1) * speed + 1;
    const step = dt * 50;
    var level = unit(if (max_slip > threshold) system.traction_control_filter - step else step + system.traction_control_filter);
    const torque_ratio = (clutch * (@abs(peak_torque) - engine_torque) + engine_torque) / engine_torque;
    level = math.minss(level, torque_ratio + speed * (1 - torque_ratio));
    system.traction_control_filter = level;
    return math.minss(system.throttle_filter, strength * (level - 1) + 1) * engine_torque;
}

// the driver's controls and the car fields update reads
pub const Controls = extern struct {
    brake: f32, // car+0x6dd8
    handbrake: f32, // car+0x6670
    steering: f32, // car+0x6ddc
    clutch: f32, // car+0x667c m_controls[FINAL_CLUTCH]
    handbrake_strength: f32, // setup+0x46c m_handbrake_strength_multiple
    stability: f32, // car+0x6dc4 m_stabilityControl
    stability_control_strength: [2]f32, // car+0x6d0c m_esp_strength_on, off
    brake_scale: [4]f32, // damage, car+0x11f24 + 0x20 i
    altitude: f32, // car+0x1074, the mid frame height
    sea_level_raw: u64,
};

// DriveTrain (car+0x7028) gear state, and the setup's clutch times
pub const Gearbox = extern struct {
    ratios: [11]f32, // +0x34
    previous: i32, // +0x8c
    gear: i32, // +0x90
    automatic_clutch: bool, // +0x95
    seamless: bool, // +0x99 m_seamlessShift: the ratio blends between gears
    since_change: f32, // +0xa0
    shift_time: [2]f32, // +0xc4 auto gearbox, +0xc8 manual
    clutch_delay: [2]f32, // ClutchRates.m_autoClutchGearDelay: standard setup+0x244, sequential +0x260
};

// everything update reaches outside the suspension
pub const Vehicle = extern struct {
    body: *body_model.RigidBody,
    car: Car,
    springs: Springs,
    traction: Traction,
    controls: Controls,
    gearbox: Gearbox,
    start: Frame, // car+0xe80
    end: Frame, // car+0xf60
    tyre_burst: [4]bool, // car+0x11fd0
    roll_centre: [2][3]f32, // setup+0x11c front, +0x128 rear
    drivetrain: *drivetrain_model.Drivetrain,
    side: *drivetrain_model.CarSide,
    engine: *engine_model.Engine,
    motion: engine_model.Motion,
};

// 0xf651e0 SuspensionSystem::update: a frame of the wheels, the engine and the drivetrain in substeps of about 1 ms
pub fn update(system: *System, vehicle: Vehicle, data: *[4]WheelData, wheels: *[4]Wheel, dt: f32, ground: anytype) void {
    const count = math.truncate(dt / 0.001);
    const steps: u32 = if (count <= 0) 1 else @intCast(count);
    const step_count: f32 = @floatFromInt(steps);
    const substep = dt / step_count;
    setupForFrame(system, vehicle.body, vehicle.start, vehicle.end, vehicle.tyre_burst, data, wheels, dt, ground);
    const wheel_count = @min(system.wheel_count, 4);
    for (data[0..wheel_count], wheels[0..wheel_count]) |*wheel_data, wheel| {
        wheel_data.rebound_rate = (0 * wheel.slow_rebound + wheel.fast_rebound) / wheel.slow_rebound;
        wheel_data.bump_rate = wheel.fast_bump / wheel.slow_bump;
    }
    const grip = gripMultiples(vehicle, data.*, wheels.*);
    const controls = vehicle.controls;
    const handbrake_strength = if (controls.handbrake_strength > 4) 4 else math.maxss(controls.handbrake_strength, 0);
    const handbrake = unit(controls.handbrake);
    for (wheels, controls.brake_scale, &system.braking_torque) |wheel, scale, *braking| {
        var pedal = unit(controls.brake);
        if (wheel.handbrake) pedal = math.maxss(pedal, handbrake_strength * handbrake);
        braking.* = pedal * wheel.maximum_brake_torque * scale;
    }

    const engine = vehicle.engine;
    const previous_rate = math.minss(engine.rate, 1.1 * engine.revolution_limit);
    const density = aero.airDensity(controls.altitude, controls.sea_level_raw);
    const torque = engine_model.update(engine, vehicle.motion, dt, if (system.gear_ratio == 0) 1 else controls.clutch, density);
    system.engine_torque = torque;
    const closed = engine_model.power(engine.*, vehicle.motion, 0, controls.clutch) / math.maxss(20, @abs(engine.rate));
    shiftGear(system, vehicle.gearbox, vehicle.traction.automatic_gearbox, dt);

    for (wheels) |*wheel| wheel.stability_control_brake_torque = 0;
    system.throttle_filter = 1;
    const esp = (controls.stability_control_strength[0] - controls.stability_control_strength[1]) * controls.stability + controls.stability_control_strength[1];
    if (esp > 0 and 0.01 > controls.handbrake) {
        const torque_closed = (engine.starter.maximum_torque - closed) * engine.starter.weight + closed;
        stabilityAssist(system, vehicle, data.*, wheels, torque, torque_closed, substep, esp);
    }

    vehicle.side.engine_rate_sum = engine.rate; // car+0x6ff4 is both
    vehicle.side.since_revolution_cut = engine.since_revolution_cut; // and engine+0x184
    for (0..steps) |_| subUpdate(system, vehicle.car, vehicle.springs, vehicle.traction, data, wheels, vehicle.drivetrain, vehicle.side, substep, grip, torque);
    engine.since_revolution_cut = vehicle.side.since_revolution_cut;
    engine.rate = vehicle.side.engine_rate_sum / step_count;
    vehicle.side.engine_rate_sum = engine.rate;
    const inertia_torque = (math.minss(engine.rate, 1.1 * engine.revolution_limit) - previous_rate) * engine.inertia / dt;
    engine.load = if (controls.clutch == 1) 0 else unit(@abs(torque - inertia_torque) / engine.maximum_torque);
    engine.applied_torque = inertia_torque;
    engine.current_torque = torque;

    var on_ground: u32 = 0;
    for (data[0..wheel_count], wheels[0..wheel_count]) |*wheel_data, *wheel| {
        wheel_data.force_request = .{ wheel_data.force_request[0] / dt, wheel_data.force_request[1] / dt };
        const longitudinal, const lateral = wheel.tyre.skid;
        wheel.skidding = .{ lateral, longitudinal, math.minss(@sqrt(lateral * lateral + longitudinal * longitudinal), 1) };
        if (wheel.contact) on_ground += 1;
    }
    system.wheels_on_ground = on_ground;
    copyStateBack(system.*, vehicle.body, data, wheels, vehicle.roll_centre, dt);
    system.expectation_valid = true;
    for (data) |*wheel_data| wheel_data.bump_offset[0] = wheel_data.bump_offset[1];
}

// the gear ratio the wheels see: blended through a seamless shift, and switched once the auto clutch's delay is out
fn shiftGear(system: *System, gearbox: Gearbox, auto_gearbox: bool, dt: f32) void {
    const shift_time = if (auto_gearbox) gearbox.shift_time[0] else gearbox.shift_time[1];
    const to_ratio = gearbox.ratios[@intCast(gearbox.gear)];
    var ratio = to_ratio;
    if (shift_time > 0 and gearbox.seamless) {
        const from_ratio = gearbox.ratios[@intCast(gearbox.previous)];
        ratio = (to_ratio - from_ratio) * unit(gearbox.since_change / shift_time) + from_ratio;
    }
    if (ratio == system.gear_ratio) {
        system.gear_delay = 0;
        return;
    }
    var delay = system.gear_delay;
    if (0 >= delay) delay = if (!gearbox.automatic_clutch) 0 else if (auto_gearbox) gearbox.clutch_delay[0] else gearbox.clutch_delay[1];
    delay = delay - dt;
    system.gear_delay = delay;
    if (0 >= delay or gearbox.seamless and shift_time >= gearbox.since_change) system.gear_ratio = ratio;
}

// 0xf37160 SuspensionSystem::computeWheelGripMultiple: the grip coefficient, less on slopes and banked ground;
// below walking pace only while driving off
fn gripMultiples(vehicle: Vehicle, data: [4]WheelData, wheels: [4]Wheel) [4]f32 {
    const controls = vehicle.controls;
    const apply = vehicle.car.speed > 0.5 or vehicle.engine.throttle > 0.1 and 0.01 > controls.handbrake and 0.1 > controls.brake;
    var result: [4]f32 = undefined;
    for (data, wheels, &result) |wheel_data, wheel, *grip_entry| {
        if (!wheel.contact) {
            grip_entry.* = 0;
        } else if (!apply) {
            grip_entry.* = 1;
        } else {
            var grip = wheel.grip_coefficient;
            if (wheel.has_material and (!wheel.metal or 5 > vehicle.car.speed)) {
                const slope = wheel.surface_normal[2] - 0.8192;
                if (0 > slope) grip = grip * math.maxss(0.2, slope * 5 + 1);
            }
            const grip_total = wheel_data.external_grip * grip;
            const cos = body_model.dot4(vehicle.car.up, wheel.surface_normal);
            grip_entry.* = if (0.96 > cos) cos * cos * grip_total else grip_total;
        }
    }
    return result;
}

// the stability assist's choice of the 16 dry runs: brakes as they are or off, throttle as it is or closed,
// one wheel braked fully
const Run = struct {
    closed_throttle: bool,
    brakes_off: bool,
    wheel: usize,

    fn of(index: usize) Run {
        return .{ .closed_throttle = index >= 8, .brakes_off = index & 4 != 0, .wheel = index & 3 }; // the table at 0x27330a0
    }
};

// the stability assist (in update): dry runs of the drivetrain for each choice, scored by the yaw the tyres
// would give; the best one's brake and throttle cut, scaled by how far front and rear slip apart
fn stabilityAssist(system: *System, vehicle: Vehicle, data: [4]WheelData, wheels: *[4]Wheel, torque: f32, torque_closed: f32, substep: f32, esp: f32) void {
    var hub: [4]f32 = undefined;
    for (data, &hub) |wheel_data, *entry| entry.* = body_model.dot4(body_model.pointVelocity(vehicle.car.body, wheel_data.position), wheel_data.forward_axis);
    const saved = system.braking_torque;
    const steer = vehicle.controls.steering;
    const front_left_angle = wheels[2].tyre.slip.angle;
    const front_right_angle = wheels[3].tyre.slip.angle;
    const front = yawError(((if (steer * front_left_angle < 0) front_left_angle else 0) + (if (steer * front_right_angle < 0) front_right_angle else 0)) * 0.5, wheels[2].tyre);
    const rear = yawError((wheels[1].tyre.slip.angle + wheels[0].tyre.slip.angle) * 0.5, wheels[0].tyre);
    const yaw_difference = @abs(front) - @abs(rear);
    const minimise = if (yaw_difference > 0) front > 0 else 0 > yaw_difference and 0 > rear;
    const severity = unit((@abs(yaw_difference) - 5) / 15);

    const drivetrain = vehicle.drivetrain;
    toSide(system.*, data, wheels.*, vehicle.car, vehicle.side);
    var best: f32 = 0;
    var pick: Run = undefined;
    for (0..16) |run_index| {
        const run = Run.of(run_index);
        system.braking_torque = if (run.brakes_off) .{ 0, 0, 0, 0 } else saved;
        system.braking_torque[run.wheel] = math.maxss(system.braking_torque[run.wheel], wheels[run.wheel].maximum_brake_torque);
        vehicle.side.braking_torque = system.braking_torque;
        const keep = drivetrain.*;
        drivetrain_model.integrate(drivetrain, vehicle.side, if (run.closed_throttle) torque_closed else torque, substep);
        var score: f32 = 0;
        for (data, wheels.*, hub, 0..) |wheel_data, wheel, hub_speed, wheel_index| {
            const roll = drivetrain.wheels[(wheel_index + 2) % 4].state.angular_velocity * wheel.radius; // drivetrain order FL FR RL RR
            const slip = hub_speed - roll;
            const lateral = wheel_data.side_velocity;
            const speed_squared = lateral * lateral + slip * slip;
            var cosine: f32 = 1;
            var sine: f32 = 0;
            if (speed_squared > 0.001) {
                const inverse = 1 / @sqrt(speed_squared);
                cosine = slip * inverse;
                sine = inverse * lateral;
            }
            const along = cosine * wheel.direction[0] + wheel.direction[1] * sine;
            const across = wheel.direction[1] * -cosine + sine * wheel.direction[0];
            score = score + (along * wheel.rest_position[0] - across * wheel.rest_position[2]) * estimateForce(hub_speed, roll, lateral);
        }
        if ((if (minimise) best > score else score > best) or run_index == 0) {
            pick = run;
            best = score;
        }
        const random = drivetrain.random; // the components' backup leaves these
        const wobbled = drivetrain.has_wobbled;
        drivetrain.* = keep;
        drivetrain.random = random;
        drivetrain.has_wobbled = wobbled;
    }

    const assist = esp * severity;
    const brake: f32 = if (pick.brakes_off) unit(1 - assist) else 1;
    system.brake_filter = brake;
    for (&system.braking_torque, saved, wheels) |*braking_entry, entry, *wheel| {
        braking_entry.* = brake * entry;
        wheel.stability_control_brake_torque = 0;
    }
    system.throttle_filter = if (pick.closed_throttle) unit(1 - (assist + assist)) else 1;
    const current = system.braking_torque[pick.wheel];
    const next = assist * (wheels[pick.wheel].maximum_brake_torque - current) + current;
    wheels[pick.wheel].stability_control_brake_torque = next - current;
    system.braking_torque[pick.wheel] = next;
}

// degrees of slip angle past the tyre's lateral peak, signed
fn yawError(angle: f32, tyre: Tyre) f32 {
    const peak_start = tyre.set.lateral.peak_x1;
    const peak = if (tyre.has_record) (peak_start - peak_start) + peak_start else 0.1;
    const excess = @abs(angle) - peak;
    return math.sign(angle) * (if (0 > excess) 0 else excess * 180 / std.math.pi);
}

// 0xf34da0 estimateForce: a rough tyre force, 0 .. sqrt 2, from the slip ratio and angle of hub speed,
// tread speed and lateral speed
fn estimateForce(hub_speed: f32, tread_speed: f32, lateral: f32) f32 {
    const limit = ((@abs(lateral) + math.maxss(@abs(hub_speed), @abs(tread_speed))) - 0.05) / 3.95;
    const high: f32 = if (limit > 1) 1 else if (limit > 0) limit else 0;
    const low: f32 = if (limit > 1) -1 else if (limit > 0) -limit else -0.0;
    const ratio_raw = (hub_speed - tread_speed) / (if (0.05 < @abs(hub_speed)) @abs(hub_speed) else 0.05);
    const ratio = if (ratio_raw > high) high else math.maxss(ratio_raw, low);
    var angle_term: f32 = 0;
    if (lateral * lateral + hub_speed * hub_speed > 0.01) {
        var angle = math.atan2(lateral, hub_speed);
        if (-std.math.pi / 2.0 > angle) angle = -std.math.pi - angle else if (angle > std.math.pi / 2.0) angle = std.math.pi - angle;
        const angle_ratio = @abs(angle) / 0.31415927;
        angle_term = if (angle_ratio > 1) 1 else if (angle_ratio > 0) angle_ratio * angle_ratio else 0;
    }
    const slip_magnitude = @abs(ratio) / 0.2;
    return @sqrt(angle_term + (if (slip_magnitude > 1) 1 else if (slip_magnitude > 0) slip_magnitude * slip_magnitude else 0));
}
