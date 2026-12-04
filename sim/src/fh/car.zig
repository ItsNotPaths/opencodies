// The vehicle step: n equal substeps of semi-implicit Euler over the body, the wheel travels and spins, the
// steering, the engine and the clutch. FH2 CCarDynamics::Update 0x82e35338, IntegrateEuler 0x82e352a0,
// CalcForceTorque 0x82e341d0, CalcFrictionForceTorque 0x82e31bf8, StateStep 0x82e26360.
// Unsupported: frozen as ported, not part of the world (ws.md, workstream W).
const std = @import("std");
const vec = @import("../shared/vec.zig");
const body_model = @import("../shared/body.zig");
const ground_model = @import("../shared/ground.zig");
const Material = @import("../material.zig").Material;
const CurveGrip = @import("../material.zig").CurveGrip;
const Axles = @import("../car.zig").Axles;
const FreeGrip = @import("../car.zig").FreeGrip;
const tyre = @import("tyre.zig");
const suspension = @import("suspension.zig");
const drivetrain = @import("drivetrain.zig");
const aero = @import("aero.zig");
const steering = @import("steering.zig");
const gearbox = @import("gearbox.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;
const gravity = suspension.g;

pub const rate = 359; // Hz, PhysicsSettings.ini CarPhysicsUpdateHz

// game-wide constants from PhysicsSettings.ini
const gravity_scale = 1.0; // CarGravityScale
const airborne_gravity_scale = 1.15;
const off_ground_gravity_scale = 1.05; // per wheel off the ground
const brake_input = [2][4]f32{ .{ 0, 0.001, 0.9, 1 }, .{ 0, 0.12, 0.7, 0.81 } }; // BrakeInputScale
const rev_cut_time = 0.04; // s without throttle past the rev limit

pub const Wheel = struct {
    suspension: suspension.Wheel,
    lateral: tyre.Table,
    longitudinal: tyre.Table,
    lateral_grip: f32 = 1,
    longitudinal_grip: f32 = 1,
    free_grip: ?FreeGrip = null,
    inertia: f32,
    brake: f32, // brake pressure at full pedal: 1 stops the car at 1 g on four wheels
    handbrake: f32, // added pressure at full handbrake
    steered: bool,
};

pub const Layout = enum { rear, front, all };

pub const Params = struct {
    mass: f32,
    inertia: V3, // body frame diagonal
    wheels: [4]Wheel, // RL RR FL FR
    bars: [2]suspension.Bar, // rear, front
    rear_slide: ?tyre.RearSlide = null,
    engine: drivetrain.Engine,
    revolution_limit: f32,
    gearbox: gearbox.Params,
    clutch_torque: f32,
    line: drivetrain.Line,
    layout: Layout,
    differentials: [3]drivetrain.Diff, // rear, front, centre (all-wheel drive only)
    final_drive: f32,
    aerodynamics: Axles,
    steering: steering.Params,
};

pub const WheelState = struct {
    travel: suspension.Travel,
    spin: f32 = 0, // rad/s
    angle: f32 = 0,
    material: ?*const Material = null,
    load: f32 = 0,
    pressure: f32 = 0, // brake
    out: ?tyre.Out = null,
};

pub const State = struct {
    body: body_model.State,
    momentum: V3,
    steer: steering.State = .{},
    engine: f32, // rad/s
    box: gearbox.State = .{},
    revolution_cut: f32 = 0, // s of throttle cut left
    wheels: [4]WheelState,
};

pub const Input = struct {
    throttle: f32 = 0,
    brake: f32 = 0,
    handbrake: f32 = 0,
    steer: f32 = 0, // + turns toward body +x
    gear: ?usize = null, // a request: 0 neutral, 1.., 10 reverse
    clutch: f32 = 0, // the pedal, 0 up .. 1 down; only the clutch pedal box reads it
};

pub fn rest(params: Params, pose: body_model.State) State {
    var state: State = .{ .body = pose, .momentum = splat(0), .engine = params.engine.idle, .wheels = undefined };
    for (&state.wheels, params.wheels) |*wheel, fitted| wheel.* = .{ .travel = .{ .z = fitted.suspension.hub[2], .velocity = 0 } };
    state.body.velocity = splat(0);
    state.body.angular_velocity = splat(0);
    return state;
}

// one frame of dt seconds
pub fn step(params: Params, state: *State, input: Input, ground: ground_model.Ground, dt: f32) void {
    const frame = std.math.clamp(dt, -0.1, 0.1);
    const substep_count: u32 = @max(1, @as(u32, @intFromFloat(@ceil(@abs(frame) * rate))));
    const substep_length = frame / @as(f32, @floatFromInt(substep_count));
    keepOnGround(params, state, ground);
    var slip_ok = true;
    for (state.wheels) |wheel| if (wheel.out) |result| {
        slip_ok = slip_ok and @abs(result.norm_slip_ratio) <= 1.1;
    };
    var applied = input;
    const body = state.body;
    applied.throttle = gearbox.update(params.gearbox, &state.box, .{
        .request = input.gear,
        .throttle = input.throttle,
        .pedal = input.clutch,
        .engine = state.engine,
        .shaft = shaftSpeed(params, state.*),
        .forward_speed = dot(body.velocity, -body.axes[1]),
        .slip_ok = slip_ok,
    }, @abs(frame));
    if (state.box.phase == .stalled) state.engine = @max(state.engine, params.gearbox.stall);
    for (0..substep_count) |_| substep(params, state, applied, ground, substep_length);
}

const Deriv = struct {
    force: V3,
    torque: V3,
    engine_acceleration: f32,
    engine_torque: f32,
    steer_velocity: f32,
    wheel_acceleration: [4]f32, // along up
    spin_acceleration: [4]f32,
};

fn substep(params: Params, state: *State, input: Input, ground: ground_model.Ground, substep_length: f32) void {
    var applied = input;
    if (state.engine > params.revolution_limit) state.revolution_cut = rev_cut_time;
    if (state.revolution_cut > 0) {
        applied.throttle = 0;
        state.revolution_cut -= substep_length;
    }
    const derived = derivative(params, state, applied, substep_length);
    integrate(params, state, derived, substep_length);
    for (&state.wheels, params.wheels) |*wheel, fitted| suspension.clampTravel(state.body, fitted.suspension, &wheel.travel);
    const shaft = shaftSpeed(params, state.*);
    if (state.box.locked) state.engine = params.gearbox.gears[state.box.gear] * shaft;
    keepOnGround(params, state, ground);
    gearbox.lock(params.gearbox, &state.box, clutchCapacity(params, state.*, derived.engine_torque), derived.engine_torque, state.engine, shaft);
}

// after something else moved the body (the hull against the world): its momentum from its new spin
pub fn syncMomentum(params: Params, state: *State) void {
    state.momentum = vec.toWorld(state.body.axes, vec.toBody(state.body.axes, state.body.angular_velocity) * params.inertia);
}

fn integrate(params: Params, state: *State, derived: Deriv, substep_length: f32) void {
    const body = &state.body;
    body.velocity += derived.force * splat(substep_length / params.mass);
    state.momentum += derived.torque * splat(substep_length);
    body.angular_velocity = vec.toWorld(body.axes, vec.toBody(body.axes, state.momentum) / params.inertia);
    const spin_squared = dot(body.angular_velocity, body.angular_velocity);
    if (spin_squared > 36) {
        body.angular_velocity *= splat(6 / @sqrt(spin_squared));
        state.momentum = vec.toWorld(body.axes, vec.toBody(body.axes, body.angular_velocity) * params.inertia);
    }
    body.* = body_model.advance(body.*, substep_length);
    state.steer.angle = std.math.clamp(state.steer.angle + derived.steer_velocity * substep_length, -params.steering.maximum, params.steering.maximum);
    state.engine += derived.engine_acceleration * substep_length;
    for (&state.wheels, params.wheels, 0..) |*wheel, fitted, wheel_index| {
        const travel = &wheel.travel;
        travel.velocity += derived.wheel_acceleration[wheel_index] * substep_length;
        const mount_point = suspension.worldPoint(body.*, suspension.mount(fitted.suspension, travel.*));
        travel.z += (travel.velocity - dot(body_model.pointVelocity(body.*, mount_point), body.axes[2])) * substep_length;
        // a hard-braked wheel below pi rad/s stops
        if (@abs(wheel.spin) <= std.math.pi and wheel.pressure >= 0.6) wheel.spin = 0 else wheel.spin += derived.spin_acceleration[wheel_index] * substep_length;
        wheel.angle = wrapPi(wheel.angle + wheel.spin * substep_length);
        travel.tyre = @max(travel.tyre - 5 * substep_length, 0);
    }
}

fn keepOnGround(params: Params, state: *State, ground: ground_model.Ground) void {
    for (&state.wheels, params.wheels, 0..) |*wheel, fitted, wheel_index| {
        const found = probe(state.body, fitted.suspension, ground, wheel_index);
        wheel.material = if (found) |hit| hit.material else null;
        suspension.keepOnGround(state.body, fitted.suspension, &wheel.travel, if (found) |hit| hit.ground else null);
    }
}

const Found = struct { ground: suspension.Ground, material: *const Material };

// a ray down the body up axis through the hub, from above full compression to a little below full droop
fn probe(body: body_model.State, wheel: suspension.Wheel, ground: ground_model.Ground, wheel_index: usize) ?Found {
    const top = wheel.maximum_compress + wheel.radius;
    const bottom = wheel.maximum_stretch - wheel.radius - 0.05;
    const from = suspension.worldPoint(body, .{ wheel.hub[0], wheel.hub[1], top });
    const to = suspension.worldPoint(body, .{ wheel.hub[0], wheel.hub[1], bottom });
    const hit = ground.cast(wheel_index, from, to) orelse return null;
    if (dot(hit.normal, body.axes[2]) < 0) return null;
    return .{ .ground = .{ .height = top + hit.fraction * (bottom - top), .normal = hit.normal }, .material = hit.material };
}

fn derivative(params: Params, state: *State, input: Input, substep_length: f32) Deriv {
    const body = state.body;
    var derived: Deriv = .{ .force = splat(0), .torque = splat(0), .engine_acceleration = 0, .engine_torque = 0, .steer_velocity = 0, .wheel_acceleration = @splat(0), .spin_acceleration = @splat(0) };

    var on_ground: f32 = 0;
    for (state.wheels) |wheel| on_ground += @floatFromInt(@intFromBool(wheel.travel.contact));
    const airborne: f32 = if (on_ground == 0) airborne_gravity_scale - 1 else 0;
    const scale = gravity_scale + (off_ground_gravity_scale - 1) * (4 - on_ground) + airborne;
    derived.force[2] -= scale * gravity * params.mass;

    const air = aero.forces(params.aerodynamics, body, .{ axleForward(params, 0), axleForward(params, 1) });
    derived.force += air.force;
    derived.torque += air.torque;

    for (&state.wheels) |*wheel| {
        wheel.travel.sway_spring = 0;
        wheel.travel.sway_damping = 0;
    }
    for (0..2) |axle| {
        var pair: [2]suspension.Travel = .{ state.wheels[axle * 2].travel, state.wheels[axle * 2 + 1].travel };
        suspension.swayBar(body, params.bars[axle], .{ params.wheels[axle * 2].suspension, params.wheels[axle * 2 + 1].suspension }, &pair);
        state.wheels[axle * 2].travel = pair[0];
        state.wheels[axle * 2 + 1].travel = pair[1];
    }

    var longitudinal_forces: [4]f32 = @splat(0);
    for (&state.wheels, params.wheels, 0..) |*wheel, fitted, wheel_index| {
        const normal_force = suspension.normalForce(body, fitted.suspension, wheel.travel);
        wheel.load = normal_force.load;
        derived.force += normal_force.force;
        derived.torque += normal_force.torque;
        derived.wheel_acceleration[wheel_index] = normal_force.acceleration;
        const tyre_force = friction(params, state, fitted, wheel, wheel_index, input);
        derived.force += tyre_force.force;
        derived.torque += tyre_force.torque;
        longitudinal_forces[wheel_index] = if (wheel.out) |result| result.longitudinal else 0;
    }
    lowSpeedHold(params, state.*, input, substep_length, &derived);

    derived.steer_velocity = steerRate(params, state, input, substep_length);
    drive(params, state, input, longitudinal_forces, &derived);
    return derived;
}

fn axleForward(params: Params, axle: usize) f32 {
    return (-params.wheels[axle * 2].suspension.hub[1] + -params.wheels[axle * 2 + 1].suspension.hub[1]) * 0.5;
}

fn steerRate(params: Params, state: *State, input: Input, substep_length: f32) f32 {
    const body = state.body;
    var slip: f32 = 0;
    var load: f32 = 0;
    for (state.wheels[2..4]) |wheel| if (wheel.out) |result| {
        slip += result.norm_slip_angle * wheel.load;
        load += wheel.load;
    };
    const norm_slip_angles = [2]f32{ if (state.wheels[2].out) |result| result.norm_slip_angle else 0, if (state.wheels[3].out) |result| result.norm_slip_angle else 0 };
    // the game's rule, mirrored: its x points to the car's right, the sim's to its left
    const opposed = if (state.steer.angle < 0) norm_slip_angles[0] > 0 else norm_slip_angles[1] < 0;
    const speed = @sqrt(dot(body.velocity, body.velocity));
    return steering.rate(params.steering, &state.steer, input.steer, dot(body.velocity, -body.axes[1]), speed, slip / @max(load, 1e-7), opposed, substep_length);
}

const Push = struct { force: V3, torque: V3 };

// the tyre force on the ground plane at the contact
fn friction(params: Params, state: *State, fitted: Wheel, wheel: *WheelState, wheel_index: usize, input: Input) Push {
    const body = state.body;
    const travel = wheel.travel;
    if (!travel.contact) {
        wheel.out = null;
        return .{ .force = splat(0), .torque = splat(0) };
    }
    const suspension_wheel = fitted.suspension;
    const up = body.axes[2];
    const centre = suspension.worldPoint(body, suspension.mount(suspension_wheel, travel));
    const contact_point = centre - up * splat(suspension_wheel.radius);
    const normal = travel.normal;
    const yaw = if (fitted.steered) steering.ackermann(state.steer.angle, axleForward(params, 1) - axleForward(params, 0), suspension_wheel.hub[0]) else 0;
    const heading = vec.toWorld(body.axes, .{ @sin(yaw), -@cos(yaw), 0 });
    const forward = vec.normalize(heading - normal * splat(dot(heading, normal)));
    const right = cross(normal, forward);
    const velocity = body_model.pointVelocity(body, contact_point);
    const velocity_longitudinal = dot(velocity, forward);
    const velocity_lateral = dot(velocity, right);
    const velocity_slip = velocity_longitudinal - wheel.spin * suspension_wheel.radius;

    const material_grip = curveGrip(wheel.material);
    const surface: tyre.Surface = .{ .friction = material_grip.friction, .off_road = material_grip.off_road, .peak_slip_angle = material_grip.peak_slip_angle, .rear_grip = material_grip.rear, .minimum_arcade = material_grip.minimum_arcade, .handbrake_grip = material_grip.handbrake };
    const grip = material_grip.friction;
    // GetTorqueFreeLat/LongFricScale*: driving when the tread runs ahead of the ground
    var free_lateral: f32 = 1;
    var free_longitudinal: f32 = 1;
    if (fitted.free_grip) |free_grip| {
        free_lateral = free_grip.lateral;
        const speed = @sqrt(dot(body.velocity, body.velocity));
        const speed_fraction = std.math.clamp((speed - free_grip.driving_speeds[0]) / (free_grip.driving_speeds[1] - free_grip.driving_speeds[0]), 0, 1);
        free_longitudinal = if (wheel.spin * velocity_slip < 0) (free_grip.driving[1] - free_grip.driving[0]) * speed_fraction + free_grip.driving[0] else free_grip.braking;
    }
    const scales: tyre.Grip = .{ .longitudinal = grip * fitted.longitudinal_grip * free_longitudinal, .lateral = grip * fitted.lateral_grip * free_lateral };
    const kind: tyre.Wheel = .{ .rear = wheel_index < 2, .handbrake = fitted.handbrake > 0, .rear_slide = params.rear_slide };
    const result = tyre.friction(fitted.lateral, fitted.longitudinal, kind, surface, scales, wheel.load, velocity_longitudinal, velocity_lateral, velocity_slip, state.steer.angle, input.handbrake, @sqrt(dot(body.velocity, body.velocity)));
    wheel.out = result;
    const tyre_force = forward * splat(result.longitudinal) + right * splat(result.lateral);
    const turning = forward * splat(result.longitudinal / free_longitudinal) + right * splat(result.lateral / free_lateral); // [likely]
    return .{ .force = tyre_force, .torque = cross(contact_point - body.position, turning) };
}

// [likely, force simplified] below 2 m/s on four wheels with the throttle off, the tyres hold the car where
// their grip allows: sideways always, along the car on the brake or handbrake. The force acts at the centre of mass.
fn lowSpeedHold(params: Params, state: State, input: Input, substep_length: f32, derived: *Deriv) void {
    const body = state.body;
    if (dot(body.velocity, body.velocity) > 4 or dot(body.angular_velocity, body.angular_velocity) > 0.09 or body.axes[2][2] < 0.7 or input.throttle > 0) return;
    var load: f32 = 0;
    var grip: f32 = 0;
    for (state.wheels) |wheel| {
        if (!wheel.travel.contact or @abs(wheel.spin) > 2) return;
        load += wheel.load;
        grip += wheel.load * curveGrip(wheel.material).friction;
    }
    if (load <= 0) return;
    const friction_coefficient = grip / load;
    for ([2]V3{ body.axes[0], -body.axes[1] }, 0..) |axis, axis_index| { // side, forward
        if (axis_index == 1 and !(input.brake > 0.787 or input.handbrake > 0.1)) continue;
        const need = -(dot(body.velocity, axis) * params.mass / substep_length + dot(derived.force, axis));
        if (@abs(need / params.mass) / gravity < friction_coefficient) derived.force += axis * splat(need);
    }
}

// no surface effect: the tyre's own curves (peak_slip_angle does nothing at off_road 0)
const plain: CurveGrip = .{ .friction = 1, .off_road = 0, .peak_slip_angle = 0, .rear = 1, .handbrake = 1, .minimum_arcade = 0 };

fn curveGrip(material: ?*const Material) CurveGrip {
    const known = material orelse return plain;
    return known.curve_grip orelse plain;
}

fn clutchCapacity(params: Params, state: State, engine_torque: f32) f32 {
    if (state.box.gear == gearbox.neutral) return 0;
    return gearbox.engagement(params.gearbox, state.box) * @max(@abs(engine_torque) + 4, params.clutch_torque);
}

fn drive(params: Params, state: *State, input: Input, longitudinal_forces: [4]f32, derived: *Deriv) void {
    var torque: [4]f32 = undefined;
    var spin: [4]f32 = undefined;
    var inertia: [4]f32 = undefined;
    var radius: [4]f32 = undefined;
    for (params.wheels, &state.wheels, 0..) |fitted, *wheel, wheel_index| {
        wheel.pressure = lerp4(brake_input, input.brake) * fitted.brake + fitted.handbrake * input.handbrake;
        radius[wheel_index] = fitted.suspension.radius;
        torque[wheel_index] = drivetrain.brake(params.mass, radius[wheel_index], wheel.pressure, wheel.spin) - radius[wheel_index] * longitudinal_forces[wheel_index];
        spin[wheel_index] = wheel.spin;
        inertia[wheel_index] = fitted.inertia;
    }
    const ratio = params.gearbox.gears[state.box.gear];
    const engine_torque = drivetrain.engineTorque(params.engine, state.engine, input.throttle);
    const slip = state.engine - ratio * shaftSpeed(params, state.*);
    const drive_input: drivetrain.Drive = .{
        .ratio = ratio,
        .locked = state.box.locked,
        .engine = engine_torque,
        .clutch = if (ratio == 0) 0 else drivetrain.clutch(engine_torque, params.clutch_torque, gearbox.engagement(params.gearbox, state.box), slip),
        .engine_inertia = params.engine.inertia,
    };
    const order = wheelOrder(params.layout);
    const solved = switch (params.layout) {
        .all => drivetrain.allWheel(params.differentials[1], params.differentials[0], params.differentials[2], params.final_drive, params.line, drive_input, pick(torque, order), pick(spin, order), pick(inertia, order), pick(radius, order)),
        .rear => drivetrain.twoWheel(params.differentials[0], params.line, drive_input, pick(torque, order), pick(spin, order), pick(inertia, order)),
        .front => drivetrain.twoWheel(params.differentials[1], params.line, drive_input, pick(torque, order), pick(spin, order), pick(inertia, order)),
    };
    for (order, solved.spin_acceleration) |wheel_index, acceleration| derived.spin_acceleration[wheel_index] = acceleration;
    derived.engine_acceleration = solved.engine_acceleration;
    derived.engine_torque = engine_torque;
}

// the solves want the driven or front pair first
fn wheelOrder(layout: Layout) [4]usize {
    return if (layout == .rear) .{ 0, 1, 2, 3 } else .{ 2, 3, 0, 1 };
}

fn pick(values: [4]f32, order: [4]usize) [4]f32 {
    return .{ values[order[0]], values[order[1]], values[order[2]], values[order[3]] };
}

// the gearbox output speed from the driven wheels
pub fn shaftSpeed(params: Params, state: State) f32 {
    const wheels = state.wheels;
    return switch (params.layout) {
        .rear => (wheels[0].spin + wheels[1].spin) * 0.5 * params.final_drive,
        .front => (wheels[2].spin + wheels[3].spin) * 0.5 * params.final_drive,
        .all => ((wheels[0].spin + wheels[1].spin) * params.differentials[0].ratio * 0.5 + (wheels[2].spin + wheels[3].spin) * params.differentials[1].ratio * 0.5) * 0.5,
    };
}

fn lerp4(curve: [2][4]f32, position: f32) f32 {
    if (position <= curve[0][0]) return curve[1][0];
    for (1..4) |point_index| if (position < curve[0][point_index]) {
        const fraction = (position - curve[0][point_index - 1]) / (curve[0][point_index] - curve[0][point_index - 1]);
        return (curve[1][point_index] - curve[1][point_index - 1]) * fraction + curve[1][point_index - 1];
    };
    return curve[1][3];
}

fn wrapPi(angle: f32) f32 {
    return angle - 2 * std.math.pi * @round(angle / (2 * std.math.pi));
}
