const std = @import("std");
const body = @import("../shared/body.zig");
const bumps = @import("../shared/bumps.zig");
const vec = @import("../shared/vec.zig");
const aero = @import("aero.zig");
const coupling = @import("../shared/coupling.zig");
const drivetrain = @import("drivetrain.zig");
const engine = @import("engine.zig");
const integrate = @import("integrate.zig");
const ground = @import("../shared/ground.zig");
const slowdown = @import("slowdown.zig");
const steering = @import("steering.zig");
const material_model = @import("../material.zig");
const suspension = @import("suspension.zig");
const tyre = @import("tyre.zig");
const Input = @import("../sim.zig").Input;

const car_model = @import("car.zig");
const Car = @import("../car.zig").Car;
const CarWheel = @import("../car.zig").Wheel;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;

const even = [1]f32{1}; // substeps of one length

pub const Wheel = struct {
    travel: f32 = 0, // m, hub along the suspension axis
    travel_rate: f32 = 0,
    spin: f32 = 0, // rad/s
    mean_spin: f32 = 0, // over the last step
    carcass: [2]f32 = .{ 0, 0 }, // m, lateral and longitudinal deflection
    anchor_rate: [2]f32 = .{ 0, 0 }, // m/s the anchor slipped at
    anchor: V3 = splat(0), // world point the carcass hangs on, see rest()
    ground: f32 = ground.none, // contact height predicted for the end of the last step
    ground_reached: f32 = ground.none, // where the substeps took it
    normal: V3 = .{ 0, 0, 1 }, // of the last contact query
    softness: f32 = 1, // 1/hardness of the last surface hit
    air: f32 = 0, // timer, +2/s in the air, -1/s on the ground, 0..1
    steer: f32 = 0, // sin of the wheel angle
    anti_lock: bool = false,
    contact: bool = false, // ray hit and the tyre touched in the last step
    ray_offset: V3 = splat(0), // car+0x2410, body frame: wheel damage moves the contact ray (0x7ed6a0)
    lift: f32 = 0, // W+0x78, the drawn wheel above travel, tyre.visualLift
    contact_offset: f32 = 0, // W+0x16c, tyre.contactOffset
};

pub const Engine = extern struct {
    rate: f32 = 0, // rad/s
    mean: f32 = 0, // over the last step
    reacted: f32 = 0, // mean seen by the reaction torque
};

pub const State = struct {
    body: body.State,
    wheels: [4]Wheel = @splat(Wheel{}),
    engine: Engine = .{},
    jitter: u32 = 0,
    time: f32 = 0, // s, drives the road bumps
    air_yaw: f32 = 1, // tyre yaw inertia multiple, grows in the air
    shift: drivetrain.Shift = .{},
};

pub const Sum = extern struct {
    full: f32 = 0,
    weighted: f32 = 0, // each substep impulse times the share of the step left after it

    pub fn add(sum: *Sum, impulse: f32, fraction: f32) void {
        sum.full += impulse;
        sum.weighted += impulse * fraction;
    }
};

pub const Direction = enum { axis, lateral, longitudinal };

pub const Response = coupling.Response;

pub const WheelStep = struct { // one wheel block of T = car+0x690
    point: V3, // contact point
    axis: V3, // suspension axis
    lateral: V3,
    longitudinal: V3, // rolling direction
    response: [3]Response, // per unit impulse along axis, lat, lon at this wheel
    bottoming: [4]f32,
    travel: f32,
    travel_rate: f32,
    axis_speed: f32, // body speed along the axis at the wheel
    axis_acceleration: f32, // of the force code, spread over the step
    ground: f32,
    ground_rate: f32,
    lateral_speed: f32,
    longitudinal_slip: f32, // rolling speed minus r * spin
    spin: f32,
    carcass: [2]f32,
    anchor_rate: [2]f32,
    normal: V3, // ground
    softness: f32, // scales the slip angle at the peak
    drag: material_model.Drag,
    slowdown: material_model.Slowdown,
    spin_sum: f32,
    rebound_ratio: f32,
    friction: f32,
    brake: f32, // spin change per substep
    anti_lock: bool,
    touched: bool,
    suspension: Sum,
    tyre_normal: Sum,
    tyre_lateral: Sum,
    tyre_longitudinal: Sum,
    visual_bump: f32, // the part of the bumps that moves only the drawn wheel

    pub fn rows(wheel_step: WheelStep, direction: Direction) Response {
        return wheel_step.response[@backingInt(direction)];
    }

    pub fn turn(wheel_step: *WheelStep, spin_change: f32, radius: f32) void {
        wheel_step.spin += spin_change;
        wheel_step.longitudinal_slip -= radius * spin_change;
    }
};

pub const Step = struct {
    wheels: [4]WheelStep,
    acceleration: V3, // (v - v0)/dt of the force code
    angular_acceleration: V3,
    tyre_inertia: V3,
    engine_torque: f32,
    ratio: f32,
    clutch_cap: f32,
    clutch: f32,
    differential_throttle: f32,
    engine_rate: f32,
    engine_sum: f32,
    handbrake: bool,
};

// anchors under the contact patches, as after a reset
pub fn rest(car: Car, state: *State) void {
    for (&state.wheels, car.wheels) |*wheel, fitted| wheel.anchor = tyre.patchPoint(fitted, wheel.travel, state.body);
}

// 0x8007b0
pub fn step(car: Car, state: *State, input: Input, surface: ground.Ground, dt: f32) void {
    const speed = vec.length(state.body.velocity); // car+0x2404
    state.time += dt;
    state.air_yaw = tyre.airYaw(car, state.air_yaw, airborne(state.wheels), speed, dt);
    steering.update(car, &state.wheels, input.steer, speed, dt);
    var moved = state.body;
    aero.apply(car, &moved, state.wheels, dt);
    engine.react(car, &moved, &state.engine, state.wheels);
    anchor(car, state, dt);
    const count = @max(1, @as(usize, @intFromFloat(dt * 999.99994)));
    const share = 1 / @as(f32, @floatFromInt(count));
    const substep_length = share * dt;
    var step_state = setup(car, state, moved, input, surface, speed, substep_length, dt);
    var fraction: f32 = 1;
    const lengths = car.substep_jitter orelse &even;
    for (0..count) |_| {
        state.jitter = (state.jitter + 1) % @as(u32, @intCast(lengths.len));
        substep(car, &step_state, lengths[state.jitter] * substep_length, fraction);
        fraction -= share;
    }
    finish(car, state, step_state, share, speed, dt);
}

// 0x928b30, the wheel draw update: once per frame, after the steps of the frame
pub fn drawWheels(car: Car, state: *State) void {
    for (&state.wheels, car.wheels) |*wheel, fitted| wheel.contact_offset = tyre.contactOffset(fitted, @min(wheel.lift + wheel.travel, 0.1)); // car+0x2560
}

pub fn anchor(car: Car, state: *State, dt: f32) void {
    for (&state.wheels, car.wheels) |*wheel, fitted| tyre.anchor(fitted, wheel, state.body, dt);
}

fn airborne(wheels: [4]Wheel) bool {
    for (wheels) |wheel| if (wheel.contact) return false;
    return true;
}

// 0x7fd240 up to the substeps; s.body is the state before the force code, moved after it
pub fn setup(car: Car, state: *State, moved: body.State, input: Input, surface: ground.Ground, speed: f32, substep_length: f32, dt: f32) Step {
    const now = state.body;
    const predicted = body.advance(now, dt);
    var step_state: Step = .{
        .wheels = undefined,
        .acceleration = (moved.velocity - now.velocity) * splat(1 / dt),
        .angular_acceleration = (moved.angular_velocity - now.angular_velocity) * splat(1 / dt),
        .tyre_inertia = tyre.inertia(car, speed, state.air_yaw),
        .engine_torque = engine.torque(car, state.engine.mean, input.throttle, input.gear == 1 and dot(-now.axes[1], now.velocity) < 0), // backing up: -axes[1] is forward
        .ratio = drivetrain.shift(car, &state.shift, input.gear, dt),
        .clutch_cap = drivetrain.clutchCap(car, input.gear, input.clutch),
        .clutch = input.clutch,
        .differential_throttle = drivetrain.diffThrottle(car, input.throttle),
        .engine_rate = state.engine.rate,
        .engine_sum = 0,
        .handbrake = input.handbrake,
    };
    for (&step_state.wheels, &state.wheels, car.wheels, 0..) |*wheel_step, *wheel_state, fitted, wheel_index| {
        const geometry = suspension.geometry(now, fitted, wheel_state.steer);
        const point = suspension.contactPoint(geometry, wheel_state.travel);
        const axis_speed = dot(body.pointVelocity(moved, point), geometry.axis);
        const camber = tyre.camberGrip(fitted, now.axes, wheel_state.normal, wheel_state.contact);
        const handbrake = input.handbrake and fitted.handbrake;
        wheel_state.air = std.math.clamp(if (wheel_state.contact) wheel_state.air - dt else wheel_state.air + 2 * dt, 0, 1);
        const next = suspension.geometry(predicted, fitted, wheel_state.steer);
        const probe: ground.Probe = .{ .mount = next.mount, .axes = predicted.axes, .axis = next.axis, .air = wheel_state.air, .last = wheel_state.ground_reached, .ray_offset = wheel_state.ray_offset, .contact_offset = wheel_state.contact_offset };
        const ahead = ground.query(car_model.groundWheel(car, wheel_index), car.bumps.?, surface, wheel_index, probe, state.time, speed);
        if (ahead.material) |material| {
            if (material.hardness) |hardness| wheel_state.softness = 1 / hardness;
        }
        wheel_step.* = std.mem.zeroInit(WheelStep, .{
            .point = point,
            .axis = geometry.axis,
            .lateral = geometry.lateral,
            .longitudinal = geometry.longitudinal,
            .travel = wheel_state.travel,
            .travel_rate = wheel_state.travel_rate,
            .axis_acceleration = (axis_speed - dot(body.pointVelocity(now, point), geometry.axis)) * (1 / dt),
            .ground = wheel_state.ground,
            .spin = wheel_state.spin,
            .carcass = wheel_state.carcass,
            .anchor_rate = wheel_state.anchor_rate,
            .normal = ahead.normal,
            .softness = wheel_state.softness,
            .drag = (if (ahead.material) |material| material.side_drag else null) orelse material_model.Drag{},
            .slowdown = if (ahead.material) |material| material.slowdown else material_model.Slowdown{},
            .rebound_ratio = suspension.reboundRatio(car, fitted, wheel_state.contact, axis_speed, wheel_state.travel_rate),
            .friction = if (ahead.material) |material| gripCoefficient(car, fitted, material.*, camber, ahead.normal, handbrake, speed) else 0,
            .brake = ((if (handbrake) car_model.handbrakeTorque(car) else 0) + fitted.maximum_brake_torque * input.brake) * substep_length / fitted.inertia,
            .anti_lock = wheel_state.anti_lock,
            .visual_bump = if (ahead.material) |material| (1 - material.bumps.by_time.contact_share) * bumps.height(car.bumps.?, material.bumps.by_time, wheel_index, state.time, speed) else 0,
        });
        wheel_state.ground = ahead.height;
        wheel_state.normal = ahead.normal;
    }
    couple(car, now, &step_state.wheels);
    for (&step_state.wheels, state.wheels) |*wheel_step, wheel_state| {
        const tracked = wheel_step.ground != ground.none and wheel_state.ground != ground.none;
        wheel_step.ground_rate = if (tracked) ((wheel_state.ground - wheel_step.ground) + wheel_step.axis_speed * dt) * (1 / dt) else 0;
    }
    return step_state;
}

// the coupling rows into the wheel blocks
pub fn couple(car: Car, state: body.State, wheel_steps: *[4]WheelStep) void {
    var frames: [4]coupling.Frame = undefined;
    for (&frames, wheel_steps, car.wheels) |*frame, wheel_step, fitted| frame.* = .{ .point = wheel_step.point, .axis = wheel_step.axis, .lateral = wheel_step.lateral, .longitudinal = wheel_step.longitudinal, .normal = wheel_step.normal, .rolling = fitted.radius * wheel_step.spin };
    for (wheel_steps, coupling.rows(car.rigid(), state, frames)) |*wheel_step, row| {
        wheel_step.axis_speed = row.axis_speed;
        wheel_step.lateral_speed = row.lateral_speed;
        wheel_step.longitudinal_slip = row.longitudinal_slip;
        wheel_step.response = row.response;
        wheel_step.bottoming = row.bottoming;
    }
}

fn gripCoefficient(car: Car, fitted: CarWheel, material: material_model.Material, camber: f32, normal: V3, handbrake: bool, speed: f32) f32 {
    const held = if (handbrake) 1 - (car.handbrake_grip_loss orelse 0) else 1;
    return fitted.grip.? * (material.grip orelse 1) * held * ground.slopeGrip(material, normal, speed) * camber;
}

// 0x7e64a0
pub fn substep(car: Car, step_state: *Step, substep_length: f32, fraction: f32) void {
    drivetrain.clutch(car, step_state, substep_length);
    drivetrain.differentials(car, step_state, substep_length);
    drivetrain.brakes(car, step_state);
    const impulses = suspension.substep(car, &step_state.wheels, substep_length, fraction);
    tyre.substep(car, &step_state.wheels, impulses, step_state.handbrake, substep_length, fraction);
    step_state.engine_sum += step_state.engine_rate;
}

// after the substeps, then 0x7f56d0 and 0x7ebe30
pub fn finish(car: Car, state: *State, step_state: Step, share: f32, speed: f32, dt: f32) void {
    var arms: [4]V3 = undefined; // 0x7d5480, from the pose and travel before the step
    var surfaces: [4]material_model.Slowdown = undefined;
    for (&arms, &surfaces, state.wheels, step_state.wheels, car.wheels) |*arm, *surface, wheel_state, wheel_step, fitted| {
        arm.* = tyre.patchArm(fitted, wheel_state.travel, state.body.axes);
        surface.* = wheel_step.slowdown;
    }
    state.engine.rate = step_state.engine_rate;
    state.engine.mean = share * step_state.engine_sum;
    var contacts: [4]integrate.Contact = undefined;
    for (step_state.wheels, &state.wheels, &contacts, car.wheels) |wheel_step, *wheel_state, *wheel_contact, fitted| {
        wheel_state.travel = wheel_step.travel;
        wheel_state.travel_rate = wheel_step.travel_rate;
        wheel_state.spin = wheel_step.spin;
        wheel_state.mean_spin = share * wheel_step.spin_sum;
        wheel_state.carcass = wheel_step.carcass;
        wheel_state.ground_reached = wheel_step.ground;
        wheel_state.anti_lock = wheel_step.anti_lock;
        wheel_state.contact = wheel_step.touched and wheel_state.ground != ground.none; // 0x7f56d0
        wheel_state.lift = tyre.visualLift(fitted, wheel_step.travel, wheel_step.ground, wheel_step.visual_bump);
        wheel_contact.* = contact(wheel_step);
    }
    state.body = integrate.step(car.rigid(), state.body, .{
        .acceleration = step_state.acceleration,
        .angular_acceleration = step_state.angular_acceleration,
        .tyre_inertia = step_state.tyre_inertia,
        .contacts = &contacts,
    }, dt);
    slowdown.apply(car, state, surfaces, arms, speed, dt);
}

fn contact(wheel_step: WheelStep) integrate.Contact {
    return .{
        .point = wheel_step.point,
        .suspension = directed(wheel_step.axis, wheel_step.suspension),
        .lateral = directed(wheel_step.lateral, wheel_step.tyre_lateral),
        .longitudinal = directed(wheel_step.longitudinal, wheel_step.tyre_longitudinal),
        .across = .{ .full = across(wheel_step.tyre_normal.full, wheel_step.axis, wheel_step.normal), .weighted = across(wheel_step.tyre_normal.weighted, wheel_step.axis, wheel_step.normal) },
    };
}

fn directed(dir: V3, sum: Sum) integrate.Impulse {
    return .{ .full = splat(sum.full) * dir, .weighted = splat(sum.weighted) * dir };
}

// 0x7e7bd0: the part of a ground normal impulse across the suspension axis
fn across(impulse: f32, axis: V3, normal: V3) V3 {
    const along = dot(normal, axis);
    return (normal - axis * splat(along)) * splat(impulse / along);
}
