// Car::updateAll (0xf6f5e0): one 1/60 s step of a DR1 car. The car's state the step reads and writes, in one place;
// the suspension, engine and drivetrain keep their own structs inside it
const body = @import("body.zig");
const math = @import("math.zig");
const aero_model = @import("aero.zig");
const engine_model = @import("engine.zig");
const drivetrain = @import("drivetrain.zig");
const ground_model = @import("ground.zig");
const suspension = @import("suspension.zig");
const wheel_model = @import("wheel.zig");
const wiper = @import("wiper.zig");
const controls = @import("controls.zig");

const V4 = body.V4;
const dot4 = body.dot4;

fn splat(value: f32) V4 {
    return @splat(value);
}

// ClutchRates (setup+0x238 standard, +0x254 manual sequential)
pub const ClutchRates = extern struct {
    lift: f32, // m_clutchLiftRate, per s
    gear_time: f32, // m_clutchGearTime
    semi_automatic_time: f32,
    clutch_delay: f32, // m_autoClutchGearDelay
    off_throttle_up: f32, // m_timeOffThrottleGearUp
    on_throttle_traction_control: f32, // m_timeOnThrottleATCTime
    on_throttle_down: f32, // m_timeOnThrottleGearDown
};

// setup+0x280..0x294
pub const SteeringRates = extern struct {
    low_rate: f32,
    low_speed: f32,
    high_rate: f32,
    high_speed: f32,
    return_centre: f32, // m_steeringRateReturnToCentreMultiple
    return_desired: f32,
};

// setup+0x480: the auto reverse
pub const Reverse = extern struct {
    reverse_to_first_speed: f32, // fMaxSpeedForReverseToFirstTransition
    first_to_reverse_speed: f32,
    threshold: f32, // brake over throttle
};

// what updateAll reads of the setup (CarType, car+0x66c0)
pub const Setup = extern struct {
    jump: [3]f32, // +0x14c m_jumpAssistFallRate, MultipleCap, RiseRate
    drift_friction_control: bool, // +0x1ec m_driftFrictionMultipleControl
    donut_damping: bool, // +0x469
    momentum_boost: f32, // +0x628 m_lowSpeedEngineMomentumTransferBoost
    engine_layout: u32, // engine+0 m_engineLayout: 2 and 4 turn the body about its forward axis
    clutch: [2]ClutchRates, // standard, manual sequential
    clutch_points: [4]f32, // +0x270 full, none, reverse full, reverse none: x idle
    steering: SteeringRates,
    lock_by_graph: bool, // +0xa0 m_lockReductionUsesGraph
    pad_lock: [25]f32, // +0xa4 m_padLockVsSpeed
    pad_lock_scale: f32, // +0x108 m/s per graph step
    counter_steer: bool, // +0x664 m_counterSteerLockEnabled
    toe: [2]suspension.DynamicCamber, // +0x3b8 front, +0x40c rear
    camber: [2]suspension.DynamicCamber, // +0x39c front, +0x3f0 rear
    roll_centre: [2][3]f32, // +0x11c front, +0x128 rear
    heat: wheel_model.Heat,
    reverse: Reverse,
    handbrake_strength: f32, // +0x46c
};

// the driver aids (car and setup)
pub const Aids = extern struct {
    anti_lock_control: f32, // car+0x50
    anti_lock_level: [2]f32, // setup+0x634
    anti_lock_strength: [2]f32, // setup+0x63c
    traction_control_setting: f32, // car+0x54
    traction_control_strength: [2]f32, // setup+0x62c
    stability_control_strength: [2]f32, // setup+0x64c
};

// CarDamage (car+0x8340) fields
pub const Damage = extern struct {
    steer_wobble: f32, // +0x11ef0 m_randomSteerWobbleScale
    gearbox: f32, // +0x11ef8 m_gearboxEffect: lengthens the shift
    gear_drop: f32, // +0x11af4: past 0.8 the top gear is skipped, past 0.5 upshifts may crunch [likely]
    gearbox_state: i32, // +0x11fac: 8 working
    misalign: [4]f32, // +0x11f20 + 0x20 i
    disconnect_steering: [4]bool, // +0x11f28 + 0x20 i
    brake_scale: [4]f32, // +0x11f24 + 0x20 i
    detached: [4]bool, // +0x11fd4
    burst: [4]bool, // +0x11fd0
    wear: wheel_model.Wear, // +0x11e98
};

// Car m_launch*
pub const Launch = extern struct {
    enabled: bool, // car+0x6dc0
    available: bool, // +0x6dc8: armed
    active: bool, // +0x6dc9
    standing: f32, // +0x6dcc m_launchStandingTimer
    sweet_spot: f32, // +0x6dd0: time the revs were in the window
};

// DriveTrain (car+0x7028)
pub const Transmission = extern struct {
    ratios: [11]f32, // +0x34: 0 neutral, 1..9 forward, 10 reverse
    crossover: [11]f32, // +0x60 m_torqueCrossover
    previous: i32, // +0x8c
    gear: i32, // +0x90
    automatic_gearbox: bool, // +0x94
    automatic_clutch: bool, // +0x95
    automatic_reverse: bool, // +0x96
    manual_override: bool, // +0x97
    manual_upshift: bool, // +0x98
    seamless: bool, // +0x99: the ratio blends through a shift
    since_change: f32, // +0xa0
    damaged_drop: bool, // +0xa4
    top_gear: i32, // +0xa8
    jammed: bool, // +0xac
    dual_clutch: bool, // +0xad
    swing: f32, // +0xc0 m_gearShiftSwing: the auto box's timer toward a shift, +-2
    shift_time: [2]f32, // +0xc4 semi auto, +0xc8 manual
};

// the car's view of SurfaceSpec slowdowns, per wheel; null: none
pub const Slowdowns = [4]?ground_model.Slowdown;

pub const State = extern struct {
    body: body.RigidBody, // car+0x6590
    system: suspension.System, // T = car+0x610
    data: [4]suspension.WheelData,
    wheels: [4]suspension.Wheel, // car+0x7100
    drivetrain: drivetrain.Drivetrain, // *(T+0x840)
    side: drivetrain.CarSide,
    engine: engine_model.Engine, // car+0x6e00; engine.random is the car's generator (car+0x6db4)
    transmission: Transmission,
    wiper: wiper.Wiper, // car+0x5b4
    solver: wheel_model.Solver, // *(car+0x210), CarJob's stack: kept from frame to frame

    start: suspension.Frame, // car+0xe80
    acceleration: [4]f32, // car+0x2a0, smoothed
    speed: f32, // car+0x8264
    recent_speeds: [2][10]f32, // car+0x550, +0x578
    next_speed: i32, // car+0x5a0
    time_steps: [5]f32, // car+0x5ec
    next_time_step: i32, // car+0x600
    internal_clock: f32, // car+0x6db8
    controller_clock: f32, // car+0x6dbc
    render_clock: f32, // car+0x44 [likely]
    stall_timer: f32, // car+0x4c: up below 0.8 idle, 0..2 [likely]
    since_gear_up: f32, // car+0x5a4
    since_gear_down: f32, // car+0x5a8
    anti_stall: f32, // car+0x5ac m_antiStallWeight
    permit_reverse: bool, // car+0x5b0
    drift_angle: f32, // car+0x1d0
    lock: [2]f32, // car+0x1d4 min, +0x1d8 max steering
    controls: [14]u32, // car+0x6648 m_controls, see controls.Control
    gear_request: i32, // car+0x6684 m_n32NewGearRequest, 11 none
    best_gear: i32, // car+0x6688 m_bestGearFromAutoBox
    steering_lock: f32, // car+0x66a0
    wheel_turn: f32, // car+0x66a4 m_steeringWheelTurn
    pad_minimum_lock: f32, // car+0x66a8
    pad_assists: bool, // car+0x66ac m_enablePadAssistances
    lowest_speed_maximum_lock: f32, // car+0x66b0
    steering_sensitivity: f32, // car+0x66b4
    steering_linearity: f32, // car+0x66b8
    launch: Launch,
    automatic_handbrake: bool, // car+0x6dd4
    automatic_handbrake_enabled: bool, // car+0x6dd5
    horn: u8, // car+0x6dd6
    stability: f32, // car+0x6dc4 m_stabilityControl
    brake: f32, // car+0x6dd8 m_brake
    steering: f32, // car+0x6ddc m_steering: the steering angle
    wheel_count: u32, // car+0x6de0
    jump_inertia: f32, // car+0x8240 m_jumpAssistTyreInertia
    air_factor: f32, // car+0x8274 m_airFactorForVisualPitchAndRoll
    normal_inertia: [3]f32, // car+0x8278
    momentum_rate: f32, // engine+0x1b8: the rate the reaction torque last saw
    automatic_gear: extern struct { throttle: f32, timer: f32 }, // car+0xd13f0: the throttle last frame, time since it last lifted
    wheel_transform: [4][4]f32, // car+0x510 m_localWheelTransform, visual
    gear_crunch: u32, // car+0
    gear_clunk: u32, // car+4
    landed: u32, // car+8

    // read only in the step
    end: suspension.Frame, // car+0xf60, left by the last frame
    world_body: body.Body, // car+0x17c0: the physics engine's body
    setup: Setup,
    aids: Aids,
    damage: Damage,
    springs: suspension.Springs,
    aerodynamics: aero_model.Aero, // the setup part; updateAll fills the rest
    ackerman: extern struct { wheels: [2]u32, track: f32, wheelbase: f32 }, // car+0x8290: the steered wheels, outer when turning right first
    recorder: controls.Recorder,
    wall_material: u16, // car+0x82b0 m_wallRidingContactMaterial (the physics world sets it), ground_model.none: none
    locked_axles: u32, // car+0x82a8 nLockedAxlesFlag: 1 rear, 2 front
    settings: u32, // car+0xe70 SimulationSettings flags, see wheel_model.settings_*
    wheel_geometry: [4]bool, // car+0x17d0: the wheel has a physics geometry, for the visual transform
    render_offsets: [4][4]f32, // car+0x60
    fuel_level: f32, // car+0x8228
    tyre_wear_rate: f32, // car+0x8238
    optimum_launch_revolutions: f32, // car+0x826c
    visual_turn_rate: f32, // car+0x8234 fVisualTurnRateMultiple
    altitude: f32, // car+0x1074, the mid frame height
    sea_level_raw: u64, // Engine::s_seaLevel
    automatic_recover: bool, // car+0x6638: Car::updateAutoRecovery, not ported
};

const soft_edge_blend: f32 = 0; // .bss 0x338f3bc
const wall_blend: f32 = 0.95; // .data 0x32ec590
const surface_blend: f32 = 0.95; // .data 0x32ec58c

// 0xf6f5e0 Car::updateAll. Not ported: Car::updateAutoRecovery (needs the physics world's ray casts; skipped),
// updateAutoSpoiler and updateVisualOffsetMatrix (visual, nothing in the step reads them)
pub fn updateAll(state: *State, dt: f32, ground: ground_model.Ground) void {
    const velocity: V4 = state.body.velocity;
    state.acceleration = (splat(1 / dt) * (velocity - @as(V4, state.start.velocity)) + @as(V4, state.acceleration)) * splat(0.5);
    state.start = .{ .rows = state.body.rows, .velocity = state.body.velocity, .angular_velocity = state.body.angular_velocity };
    state.speed = @sqrt(dot4(velocity, velocity));
    state.time_steps[@intCast(state.next_time_step)] = dt;
    state.internal_clock = state.internal_clock + dt;
    state.next_time_step = @rem(state.next_time_step + 1, 5);
    state.controller_clock = state.controller_clock + dt;
    state.since_gear_up = state.since_gear_up + dt;
    state.since_gear_down = state.since_gear_down + dt;
    state.transmission.since_change = state.transmission.since_change + dt;
    state.render_clock = state.render_clock + dt;
    controls.update(state, dt);

    driftAngle(state);
    if (state.setup.drift_friction_control) driftFriction(state);
    if (state.setup.donut_damping) donutDamping(state, dt);
    jumpAssist(state, dt);
    state.body.force = V4{ 0, 0, -9.81 * state.body.mass, 0 } + @as(V4, state.body.force);
    aero_model.update(aeroOf(state.*), &state.body);
    wiper.update(&state.wiper, &state.engine.random, dt, state.speed);
    reactionTorque(state);

    const count = state.wheel_count;
    wheel_model.precalculate(&state.solver, state.wheels[0..count], state.body.rows);
    for (&state.wheels, 0..) |*wheel, wheel_index| wheel_model.patchPoints(wheel, state.solver, wheel_index, state.body.rows[3], dt);
    var params: Slowdowns = undefined;
    for (state.wheels[0..count], params[0..count]) |wheel, *slowdown| slowdown.* = material(ground, wheel.contacted[wheel.outermost_contacted], 2);
    slowDown(state, dt, soft_edge_blend, params);
    if (state.wall_material != ground_model.none) {
        const slowdown = ground.materials[state.wall_material].slowdown[2];
        if (slowdown.factor != 0) slowDown(state, dt, wall_blend, .{ slowdown, slowdown, slowdown, slowdown });
        state.wall_material = ground_model.none;
    }
    suspensionAndIntegration(state, dt, ground);
    stallTimer(state, dt);
    for (state.wheels[0..count], params[0..count]) |wheel, *slowdown| slowdown.* = if (wheel.contact) material(ground, wheel.contact_surface, 0) else null;
    slowDown(state, dt, surface_blend, params);
    surfaceEffects(state, dt, ground);
    if (count != 0) {
        smoothSkidding(state.wheels[0..count], dt);
        for (state.wheels[0..count]) |*wheel| turnWheel(wheel, dt);
    }
    lockedAxles(state);
    wheel_model.brakeTemperatures(state.wheels[0..count], state.body.inverse_mass, state.speed, state.brake, dt);
    for (state.wheels[0..count]) |*wheel| wheel.visual_skid = 0;

    state.speed = @sqrt(dot4(state.body.velocity, state.body.velocity));
    const speed_index: usize = @intCast(state.next_speed);
    state.recent_speeds[0][speed_index] = state.speed;
    state.recent_speeds[1][speed_index] = state.speed;
    state.next_speed = @rem(state.next_speed + 1, 10);
    for (state.wheels[0..count]) |*wheel| wheel.cosine_up = if (wheel.contact) cosUp(wheel.surface_normal, state.body.rows) else 1;
    for (state.wheels[0..count]) |*wheel| wheel.damper_bump_multiple = 1;
    syncSide(state);
}

// One frame of the car as Car::updateAllCars (0xf75f70) runs it, with the physics world stubbed: no contacts, and the
// world body ends each frame where the car is. CarJob::doJob (0xf75e60) runs pre_update, updateAll and post_update.
// Not ported: the bump stop contacts (updateAllCars adds a world contact for a wheel past W+0x9c), small objects,
// the recorder, the damage model and the visual parts of pre_update, post_update and updateBodyState.
pub fn frame(state: *State, dt: f32, ground: ground_model.Ground) void {
    preUpdate(state);
    if (dt > 0) updateAll(state, dt, ground);
    postUpdate(state);
    endFrame(state);
}

const at_rest: f32 = @bitCast(@as(u32, 0x29e12e13)); // 1e-13, .rodata 0x2736234

// 0xef6ec0 Car::pre_update: the velocities back from the world body; a speed below 1e-13 on every axis is 0
pub fn preUpdate(state: *State) void {
    state.body.velocity = state.world_body.velocity;
    state.body.angular_velocity = state.world_body.angular_velocity;
    if (resting(state.body.velocity)) state.body.velocity = .{ 0, 0, 0, 0 };
    if (resting(state.body.angular_velocity)) state.body.angular_velocity = .{ 0, 0, 0, state.body.angular_velocity[3] };
}

fn resting(velocity: [4]f32) bool {
    return at_rest > @abs(velocity[0]) and at_rest > @abs(velocity[1]) and at_rest > @abs(velocity[2]);
}

// 0xf2c880 Car::post_update: the velocities to the world body, angular w cleared
pub fn postUpdate(state: *State) void {
    state.body.angular_velocity[3] = 0;
    state.world_body.velocity = state.body.velocity;
    state.world_body.angular_velocity = state.body.angular_velocity;
}

// the rest of updateAllCars for the car: the pose made orthonormal, then Car::updateBodyState (0xeeabf0) keeps the
// end frame (setupForFrame expects the next frame to start there) and the render frame. Stubs: the render frame is
// interpolated at 1 (the renderer's value, .data 0x32ec0d0), so its height (the altitude) and wheel angles are the
// newest; the world body moves with the car, and CarSide.body is a view of it.
pub fn endFrame(state: *State) void {
    state.body.rows = body.orthonormal(state.body.rows);
    state.end = .{ .rows = state.body.rows, .velocity = state.body.velocity, .angular_velocity = state.body.angular_velocity };
    state.altitude = state.end.rows[3][2];
    state.aerodynamics.altitude = state.altitude;
    for (state.wheels[0..state.wheel_count]) |*wheel| renderAngle(wheel);
    state.world_body.centre_of_mass = state.body.rows[3];
    state.side.body = state.world_body;
}

// a wheel's render angle from the last one to the newest, the short way round, then on in the direction it spins
fn renderAngle(wheel: *suspension.Wheel) void {
    const turn: f32 = 6.2831855;
    const last = wheel.rotation_angle[2];
    var difference = @rem(wheel.rotation_angle[0] - last, turn); // fmodf
    if (3.1415927 < difference) difference -= turn;
    var target = difference + last;
    if (wheel.rotation_rate <= 0) {
        while (last < target) target -= turn;
    } else {
        while (target < last) target += turn;
    }
    wheel.rotation_angle[1] = (target - last) * 1 + last; // interpolated at 1
}

// the drivetrain's CarSide is a view of fields the car owns (the same memory in the game): copied over by hand
pub fn syncSide(state: *State) void {
    const side = &state.side;
    for (state.data, state.wheels, 0..) |data, wheel, wheel_index| {
        side.traction_torque[wheel_index], side.rolling_torque[wheel_index] = data.torque;
        side.rotation_rate[wheel_index] = data.rotation_rate;
        side.forward_velocity[wheel_index] = data.forward_velocity;
        side.anti_lock_active[wheel_index] = data.anti_lock.active;
        side.position[wheel_index] = data.position;
        side.forward_axis[wheel_index] = data.forward_axis;
        side.radius[wheel_index] = wheel.radius;
        side.maximum_brake_torque[wheel_index] = wheel.maximum_brake_torque;
        side.applied_brake_torque[wheel_index] = wheel.applied_brake_torque;
    }
    side.braking_torque = state.system.braking_torque;
    side.gear_ratio = state.system.gear_ratio;
    side.handbrake = controls.get(state, .handbrake);
    side.clutch_pedal = controls.get(state, .final_clutch);
    side.automatic_clutch = state.transmission.automatic_clutch;
    side.engine_rate_sum = state.engine.rate;
    side.since_revolution_cut = state.engine.since_revolution_cut;
}

fn material(ground: ground_model.Ground, material_index: u16, slowdown_index: usize) ?ground_model.Slowdown {
    return if (material_index == ground_model.none) null else ground.materials[material_index].slowdown[slowdown_index];
}

// the body slip angle: velocity against the forward axis, over 1 m/s
fn driftAngle(state: *State) void {
    const velocity: V4 = .{ state.body.velocity[0], state.body.velocity[1], state.body.velocity[2], 0 };
    const squared_speed = (velocity[0] * velocity[0] + velocity[2] * velocity[2]) + velocity[1] * velocity[1]; // the game's x, y, z
    if (!(squared_speed > 1)) {
        state.drift_angle = 0;
        return;
    }
    var direction = body.normalize4(velocity, squared_speed);
    direction[3] = 0;
    const forward = -@as(V4, state.body.rows[1]);
    state.drift_angle = math.atan2(dot4(state.body.rows[0], direction), dot4(forward, direction));
}

// with the drift friction control: the engine braking follows the brake while the free wheels outrun the driven
fn driftFriction(state: *State) void {
    state.engine.drift_friction[1] = 1;
    const gear = state.transmission.gear;
    if (gear == 10 or gear == 0 or state.wheel_count == 0) return;
    var driven: f32 = 0;
    var free: f32 = 0;
    var driven_count: i32 = 0;
    var free_count: i32 = 0;
    for (state.wheels[0..state.wheel_count]) |wheel| {
        const rim_speed = wheel.rotation_rate * wheel.radius;
        if (wheel.drive_proportion > 0) {
            driven = driven + rim_speed;
            driven_count += 1;
        } else {
            free = free + rim_speed;
            free_count += 1;
        }
    }
    if (free_count > 0 and driven_count > 0 and free / @as(f32, @floatFromInt(free_count)) - 0.2 > driven / @as(f32, @floatFromInt(driven_count))) state.engine.drift_friction[1] = state.brake;
}

// m_donutDamping: below 12 m/s a fast yaw is damped
fn donutDamping(state: *State, dt: f32) void {
    const speed_ramp = (12 - state.speed) * 0.25;
    if (!(speed_ramp > 0)) return;
    const speed_limited = if (speed_ramp > 1) 1 else speed_ramp;
    const yaw_ramp = (@abs(state.body.angular_velocity[2]) - 3) / 3;
    const yaw_limited = if (yaw_ramp > 1) 1 else math.maxss(yaw_ramp, 0);
    const damping = speed_limited * (yaw_limited * dt);
    state.body.angular_velocity = @as(V4, state.body.angular_velocity) * splat(1 - (damping + damping));
}

// the jump assist's tyre inertia: rises in the air above 8 m/s, falls back to 1 on the ground
fn jumpAssist(state: *State, dt: f32) void {
    const grounded = state.system.wheels_on_ground != 0;
    const next_air_factor = if (grounded) state.air_factor - dt else state.air_factor + dt;
    state.air_factor = if (next_air_factor > 2) 2 else if (0 < next_air_factor) next_air_factor else 0;
    const fall, const limit, const rise = state.setup.jump;
    if (grounded or 8 > state.speed) {
        const inertia = state.jump_inertia - fall * dt;
        state.jump_inertia = if (inertia < 1) 1 else inertia;
    } else {
        const inertia = rise * dt + state.jump_inertia;
        state.jump_inertia = if (inertia > limit) limit else inertia;
    }
}

// the crank's change of speed turns the body the other way, more at low speed; only with every wheel on a geometry
fn reactionTorque(state: *State) void {
    for (state.wheels[0..state.wheel_count]) |wheel| if (!wheel.has_geometry) return;
    const previous = state.momentum_rate;
    state.momentum_rate = state.engine.rate;
    const change = (state.engine.rate - previous) * state.engine.inertia;
    const about_forward = state.setup.engine_layout == 2 or state.setup.engine_layout == 4;
    const axis: V4 = if (about_forward) -@as(V4, state.body.rows[1]) else state.body.rows[0];
    const speed_fraction = state.speed / 25;
    const falloff: f32 = if (speed_fraction > 1) 0 else if (speed_fraction > 0) 1 - speed_fraction else 1;
    const boost = state.setup.momentum_boost * falloff + 1;
    const wheel = change / state.body.inertia[if (about_forward) 1 else 0];
    state.body.angular_velocity = splat(wheel) * (axis * splat(boost)) + @as(V4, state.body.angular_velocity);
}

fn aeroOf(state: State) aero_model.Aero {
    var aero = state.aerodynamics;
    aero.wheels = state.wheel_count;
    aero.wheels_on_ground = state.system.wheels_on_ground;
    aero.speed = state.speed;
    for (state.wheels, 0..) |wheel, wheel_index| {
        aero.rolling[wheel_index] = if (wheel.tyre.has_record) wheel.tyre.rolling_resistance else 0;
        aero.load[wheel_index] = wheel.load_multiple;
        aero.contact[wheel_index] = wheel.contact;
    }
    return aero;
}

// 0xf52150 Car::updateSlowDown: a soft surface drags each wheel's hub by the slowdown factor (from its minimum
// speed, in full at its full speed), blended toward the mean over the wheels, and brakes the wheel's spin
pub fn slowDown(state: *State, dt: f32, blend: f32, params: Slowdowns) void {
    const count = state.wheel_count;
    if (count == 0) return;
    var factors: [4]f32 = undefined;
    var sum: f32 = 0;
    for (params[0..count], factors[0..count]) |slowdown_entry, *factor| {
        factor.* = if (slowdown_entry) |slowdown| unit((state.speed - slowdown.minimum_speed) / (slowdown.full_speed - slowdown.minimum_speed)) * slowdown.factor else 0;
        sum = sum + factor.*;
    }
    const share = blend * (sum / @as(f32, @floatFromInt(count)));
    for (factors[0..count]) |*factor| factor.* = factor.* * (1 - blend) + share;
    for (factors[0..count], state.wheels[0..count], 0..) |factor, *wheel, wheel_index| {
        if (!(factor > 0)) continue;
        const offset: V4 = state.solver.relative_position[wheel_index];
        const velocity = body.cross(state.body.angular_velocity, offset) + @as(V4, state.body.velocity);
        const squared_speed = dot4(velocity, velocity);
        if (!(squared_speed > 0.01)) continue;
        body.applyForce(&state.body, velocity / splat(@sqrt(squared_speed)) * splat(-factor * state.body.mass), offset);
        const new_rotation_rate = wheel.rotation_rate - factor * dt / wheel.radius;
        wheel.rotation_rate = if (0 <= wheel.rotation_rate * new_rotation_rate) new_rotation_rate else 0;
        state.data[wheel_index].rotation_rate = wheel.rotation_rate;
    }
}

fn unit(value: f32) f32 {
    return if (value > 1) 1 else if (0 < value) value else 0;
}

// 0xf664e0 Car::updateSuspensionAndIntegration: the grip each wheel's tyre state leaves, SuspensionSystem::update,
// then the wheels' wear, dirt and temperatures
pub fn suspensionAndIntegration(state: *State, dt: f32, ground: ground_model.Ground) void {
    const count = state.wheel_count;
    var heights: [4]f32 = undefined;
    for (state.wheels[0..count], state.data[0..count], heights[0..count], state.damage.burst[0..count]) |wheel, *data, *height, burst| {
        height.* = wheel.height;
        data.external_grip = wheel_model.externalGrip(wheel, state.damage.wear, state.settings, burst);
    }
    state.normal_inertia = state.body.inertia;
    syncSide(state);
    var ground_with_car = ground;
    ground_with_car.car.speed = state.speed;
    ground_with_car.car.detached = state.damage.detached;
    suspension.update(&state.system, vehicle(state), &state.data, &state.wheels, dt, ground_with_car);

    for (state.wheels[0..count], state.data[0..count]) |*wheel, data| {
        wheel.grip_available = if (wheel.contact) wheel.upward_force[0] * wheel.grip_coefficient * wheel.grip_for_computer_driver[0] * data.external_grip else 0;
    }
    for (state.wheels[0..count], state.data[0..count], heights[0..count], state.render_offsets[0..count], state.wheel_geometry[0..count], &state.wheel_transform) |wheel, data, saved_height, render_offset, has_geometry, *transform| {
        if (!has_geometry) continue;
        transform.* = splat(math.maxss(saved_height, wheel.height)) * @as(V4, data.spring_axis) + (@as(V4, render_offset) + @as(V4, wheel.rest_position));
        transform[3] = 1;
    }
    const rate = if (state.settings & wheel_model.settings_wear != 0) state.tyre_wear_rate else 0;
    var landed = false;
    for (state.wheels[0..count], state.damage.detached[0..count]) |*wheel, detached| {
        if (detached) continue;
        const contact: ?wheel_model.Contact = if (wheel.contact) .{ .wear_multiple = ground.materials[wheel.contact_surface].wear_multiple, .dirt_buildup = ground.materials[wheel.contact_surface].dirt_buildup } else null;
        if (wheel_model.suspensionNew(wheel, contact, state.damage.wear, state.speed, state.setup.heat, state.body.rows, dt, rate)) landed = true;
    }
    if (landed) state.landed = 1;
}

// everything SuspensionSystem::update reads outside the suspension
fn vehicle(state: *State) suspension.Vehicle {
    const transmission = state.transmission;
    const clutch = state.setup.clutch;
    return .{
        .body = &state.body,
        .car = .{
            .mass = state.body.mass,
            .speed = state.speed,
            .up = state.body.rows[2],
            .body = state.world_body,
            .assists = .{ .brake = state.brake, .handbrake = controls.get(state, .handbrake), .anti_lock_control = state.aids.anti_lock_control, .anti_lock_level = state.aids.anti_lock_level, .anti_lock_strength = state.aids.anti_lock_strength },
            .camber = state.setup.camber,
            .start_velocity = state.start.velocity,
        },
        .springs = state.springs,
        .traction = .{
            .automatic_gearbox = transmission.automatic_gearbox,
            .upshift_cut = .{ clutch[0].off_throttle_up, clutch[1].off_throttle_up },
            .upshift_ramp = .{ clutch[0].on_throttle_traction_control, clutch[1].on_throttle_traction_control },
            .since_upshift = state.since_gear_up,
            .manual_clutch = controls.get(state, .manual_clutch),
            .final_clutch = controls.get(state, .final_clutch),
            .strength = state.aids.traction_control_strength,
            .control = state.aids.traction_control_setting,
        },
        .controls = .{
            .brake = state.brake,
            .handbrake = controls.get(state, .handbrake),
            .steering = state.steering,
            .clutch = controls.get(state, .final_clutch),
            .handbrake_strength = state.setup.handbrake_strength,
            .stability = state.stability,
            .stability_control_strength = state.aids.stability_control_strength,
            .brake_scale = state.damage.brake_scale,
            .altitude = state.altitude,
            .sea_level_raw = state.sea_level_raw,
        },
        .gearbox = .{
            .ratios = transmission.ratios,
            .previous = transmission.previous,
            .gear = transmission.gear,
            .automatic_clutch = transmission.automatic_clutch,
            .seamless = transmission.seamless,
            .since_change = transmission.since_change,
            .shift_time = transmission.shift_time,
            .clutch_delay = .{ clutch[0].clutch_delay, clutch[1].clutch_delay },
        },
        .start = state.start,
        .end = state.end,
        .tyre_burst = state.damage.burst,
        .roll_centre = state.setup.roll_centre,
        .drivetrain = &state.drivetrain,
        .side = &state.side,
        .engine = &state.engine,
        .motion = .{ .up = state.body.rows[2], .forward = -@as(V4, state.body.rows[1]), .velocity = state.start.velocity, .gear = transmission.gear },
    };
}

// car+0x4c: counts up while the engine runs below 0.8 idle, down otherwise
fn stallTimer(state: *State, dt: f32) void {
    const engine = state.engine;
    const timer = (if (0.8 * engine.idle > math.minss(engine.rate, 1.1 * engine.revolution_limit)) dt else -dt) + state.stall_timer;
    state.stall_timer = if (timer > 2) 2 else math.maxss(timer, 0);
}

// 0xefa360 Car::updateSurfaceEffects: a rough surface kicks the body's spin at random above 8 m/s
pub fn surfaceEffects(state: *State, dt: f32, ground: ground_model.Ground) void {
    const count = state.wheel_count;
    if (count == 0) return;
    var rough: f32 = 0;
    for (state.wheels[0..count]) |wheel| {
        if (wheel.contact) rough = rough + ground.materials[wheel.contact_surface].roughness;
    }
    if (!(rough > 0) or !(state.speed > 8)) return;
    const roughness_factor = rough / @as(f32, @floatFromInt(count)) * ((state.speed - 8) / 12);
    const chance = math.truncate((dt * 6 + dt * 6) * roughness_factor * 256);
    if (chance <= @as(i32, @intCast(engine_model.random(&state.engine.random) & 0xff))) return;
    for (0..3) |axis| {
        const random_byte: f32 = @floatFromInt(engine_model.random(&state.engine.random) & 0xff);
        state.body.angular_velocity[axis] = (random_byte - 128) * 0.0078125 * 0.05 * roughness_factor + state.body.angular_velocity[axis];
    }
}

// the smoothed skidding (sound and marks) toward the skidding
fn smoothSkidding(wheels: []suspension.Wheel, dt: f32) void {
    const rate = 10 * dt;
    const blend = if (rate < 1) rate else 1;
    const keep: f32 = if (1 > rate) 1 - rate else 0;
    for (wheels) |*wheel| {
        wheel.smoothed_amount = wheel.smoothed_amount * keep + wheel.skidding[2] * blend;
        wheel.smoothed_skidding[0] = wheel.smoothed_skidding[0] * keep + wheel.skidding[0] * blend;
        wheel.smoothed_skidding[1] = wheel.smoothed_skidding[1] * keep + wheel.skidding[1] * blend;
    }
}

// the wheel's rotation angle, wrapped to +-4 pi
fn turnWheel(wheel: *suspension.Wheel, dt: f32) void {
    const start = wheel.rotation_angle[0];
    wheel.rotation_angle = .{ start, start, start };
    var angle = wheel.rotation_rate * dt + start;
    if (angle > 12.566371) {
        angle = angle - 25.132742;
    } else if (-12.566371 > angle) {
        angle = angle + 25.132742;
    }
    wheel.rotation_angle[0] = angle;
}

// on a rigid axle the two wheels lean with their height difference
fn lockedAxles(state: *State) void {
    for ([2]usize{ 0, 2 }, [2]u32{ 1, 2 }) |wheel_index, bit| {
        if (state.locked_axles & bit == 0) continue;
        const first, const second = .{ &state.wheels[wheel_index], &state.wheels[wheel_index + 1] };
        const lean = math.atan((first.height - second.height) / (first.rest_position[0] - second.rest_position[0]));
        second.camber = lean;
        first.camber = -lean;
    }
}

// W+0x18c: the ground normal's lean toward the car's up, within the up-forward plane
fn cosUp(normal: [4]f32, rows: [4][4]f32) f32 {
    const up: V4 = rows[2];
    const forward = -@as(V4, rows[1]);
    const along_up = dot4(up, normal);
    const projection = splat(along_up) * up + splat(dot4(normal, forward)) * forward;
    const cosine = along_up / @sqrt(dot4(projection, projection));
    return if (cosine > 1) 1 else math.maxss(cosine, 0);
}
