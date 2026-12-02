const std = @import("std");
const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const force = @import("force.zig");

const Car = @import("../car.zig").Car;
const Wheel = @import("../car.zig").Wheel;
const WheelStep = force.WheelStep;
const V3 = vec.V3;
const splat = vec.splat;

const hub_mass: f32 = 30; // 0xe7683c

pub const Geometry = struct { mount: V3, axis: V3, lateral: V3, longitudinal: V3 };

// 0x7e61f0; the mount is the bottom of the wheel at travel 0
pub fn geometry(state: body.State, fitted: Wheel, steer: f32) Geometry {
    const cosine = @sqrt(1 - steer * steer);
    const axes = state.axes;
    const local = fitted.rest_position - V3{ 0, fitted.radius, 0 };
    return .{
        .mount = (state.position + axes[1] * splat(local[1])) + (axes[2] * splat(local[2]) + axes[0] * splat(local[0])),
        .axis = vec.toWorld(axes, fitted.spring_axis),
        .lateral = vec.toWorld(axes, .{ cosine, 0, -steer }),
        .longitudinal = vec.toWorld(axes, .{ steer, 0, cosine }),
    };
}

pub fn contactPoint(wheel_geometry: Geometry, travel: f32) V3 {
    return wheel_geometry.mount + wheel_geometry.axis * splat(travel);
}

// 0x7fc7d0: fast/slow rebound past the zone, softened by edamp while the body lifts off a drooping wheel
pub fn reboundRatio(car: Car, fitted: Wheel, grounded: bool, axis_speed: f32, travel_rate: f32) f32 {
    const factor = if (grounded and axis_speed > 0.25 and travel_rate <= -fitted.rebound_zone.?) 1 - (car.rebound_relief orelse 0) else 1;
    return ((1 - factor) * fitted.slow_rebound + fitted.fast_rebound.? * factor) / fitted.slow_rebound;
}

pub const Impulses = struct { suspension: [4]f32, tyre: [4]f32 };

// 0x7e64a0 D-H: external acceleration, spring, damper, anti-roll, travel limits, tyre contact
pub fn substep(car: Car, wheel_steps: *[4]WheelStep, substep_length: f32, fraction: f32) Impulses {
    const axle_mean = [2]f32{ (wheel_steps[0].travel + wheel_steps[1].travel) * 0.5, (wheel_steps[2].travel + wheel_steps[3].travel) * 0.5 };
    var result: Impulses = undefined;
    for (wheel_steps, car.wheels, 0..) |*wheel_step, fitted, wheel_index| {
        wheel_step.axis_speed += wheel_step.axis_acceleration * substep_length;
        wheel_step.travel_rate = wheel_step.travel_rate - wheel_step.axis_acceleration * substep_length - 9.81 * wheel_step.axis[1] * substep_length;
        result.suspension[wheel_index] = strutForce(fitted, wheel_step.*, axle_mean[wheel_index / 2]) * substep_length;
    }
    for (wheel_steps) |*wheel_step| wheel_step.travel += substep_length * wheel_step.travel_rate;
    for (result.suspension, 0..) |impulse, wheel_index| {
        wheel_steps[wheel_index].suspension.add(impulse, fraction);
        push(wheel_steps, wheel_index, impulse);
        wheel_steps[wheel_index].travel_rate -= impulse / hub_mass;
    }
    for (0..wheel_steps.len) |wheel_index| result.tyre[wheel_index] = tyreContact(car, wheel_steps, wheel_index, substep_length, fraction);
    return result;
}

pub fn strutForce(fitted: Wheel, wheel_step: WheelStep, axle_mean: f32) f32 {
    const rate = wheel_step.travel_rate;
    const post_zone = fitted.fast_bump.? / fitted.slow_bump;
    const damper = if (rate <= 0)
        fitted.slow_rebound * (if (fitted.rebound_zone.? < -rate) wheel_step.rebound_ratio - (fitted.rebound_zone.? / rate) * (1 - wheel_step.rebound_ratio) else 1)
    else
        fitted.slow_bump * (if (fitted.bump_zone.? < rate) (fitted.bump_zone.? / rate) * (1 - post_zone) + post_zone else 1);
    const linear = fitted.spring.linear;
    const spring = @max(0, linear.rate * (wheel_step.travel - linear.preload));
    return (wheel_step.travel - axle_mean) * fitted.anti_roll + (damper * rate + spring);
}

// impulse j along the axis of wheel i, seen by the body at every wheel
fn push(wheel_steps: *[4]WheelStep, wheel_index: usize, impulse: f32) void {
    for (wheel_steps, wheel_steps[wheel_index].rows(.axis).axis) |*wheel_step, response| {
        wheel_step.axis_speed += impulse * response;
        wheel_step.travel_rate -= impulse * response;
    }
}

fn tyreContact(car: Car, wheel_steps: *[4]WheelStep, wheel_index: usize, substep_length: f32, fraction: f32) f32 {
    const fitted = car.wheels[wheel_index];
    const wheel_step = &wheel_steps[wheel_index];
    wheel_step.ground = (wheel_step.ground - wheel_step.axis_speed * substep_length) + wheel_step.ground_rate * substep_length;
    limitTravel(wheel_steps, wheel_index, fitted.bump_stop_height, 1, fraction);
    limitTravel(wheel_steps, wheel_index, fitted.minimum_height, -1, fraction);
    const penetration = wheel_step.ground - wheel_step.travel;
    if (penetration < 0) return 0;
    wheel_step.touched = true;
    const inverse_mass = 1 / hub_mass;
    const impulse_limit = car.mass * 9.81 * substep_length * 7.5; // 0xefe53c
    const closing = (wheel_step.ground_rate - wheel_step.axis_speed) - wheel_step.travel_rate;
    var impulse = std.math.clamp((fitted.tyre_damping.? * closing + fitted.tyre_spring.? * penetration) * substep_length, 0, impulse_limit);
    wheel_step.travel_rate += inverse_mass * impulse;
    if (fitted.tyre_depth.? < penetration) {
        wheel_step.travel = wheel_step.ground - fitted.tyre_depth.?;
        var rigid = if (closing > 0) closing / (inverse_mass + wheel_step.bottoming[wheel_index]) else 0;
        if (impulse_limit < impulse + rigid) rigid = impulse_limit - impulse;
        if (rigid > 0) {
            wheel_step.travel_rate += rigid * inverse_mass;
            for (wheel_steps, wheel_step.bottoming) |*other, response| other.ground_rate -= response * rigid;
            impulse += rigid;
            wheel_step.tyre_normal.add(rigid, fraction); // counted twice in the full sum, like D3
        }
    }
    wheel_step.tyre_normal.full += impulse;
    return impulse;
}

// bump stop: clamp the travel and stop the hub with a rigid impulse
fn limitTravel(wheel_steps: *[4]WheelStep, wheel_index: usize, limit: f32, side: f32, fraction: f32) void {
    const wheel_step = &wheel_steps[wheel_index];
    if ((wheel_step.travel - limit) * side <= 0) return;
    wheel_step.travel = limit;
    if (wheel_step.travel_rate * side <= 0) return;
    const impulse = wheel_step.travel_rate / (1 / hub_mass + wheel_step.rows(.axis).axis[wheel_index]);
    wheel_step.suspension.add(impulse, fraction);
    push(wheel_steps, wheel_index, impulse);
    wheel_step.travel_rate = 0;
}
