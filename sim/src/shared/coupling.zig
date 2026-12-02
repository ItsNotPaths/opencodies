const std = @import("std");
const body_model = @import("body.zig");
const vec = @import("vec.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;

pub const Response = extern struct { axis: [4]f32, lateral: [4]f32, longitudinal: [4]f32 }; // speed change at each wheel

pub const Frame = struct { point: V3, axis: V3, lateral: V3, longitudinal: V3, normal: V3, rolling: f32 }; // rolling: radius * spin

pub const Rows = struct {
    axis_speed: f32, // body speed along the axis at the wheel
    lateral_speed: f32,
    longitudinal_slip: f32, // rolling speed minus r * spin
    response: [3]Response, // per unit impulse along axis, lat, lon at this wheel
    bottoming: [4]f32,
};

// 0x7f4150: wheel speeds at s and their change per unit impulse; an f32 finite difference with I_s, like D3
pub fn rows(body: body_model.Body, state: body_model.State, wheels: [4]Frame) [4]Rows {
    var out: [4]Rows = undefined;
    var base: [4]V3 = undefined;
    for (wheels, &out, &base) |wheel, *result, *velocity| {
        velocity.* = body_model.pointVelocity(state, wheel.point);
        result.axis_speed = dot(velocity.*, wheel.axis);
        result.lateral_speed = dot(velocity.*, wheel.lateral);
        result.longitudinal_slip = dot(velocity.*, wheel.longitudinal) - wheel.rolling;
    }
    const difference = body.mass * 1e-4; // 0xf30680
    for (wheels, &out) |source, *result| {
        for (&result.response, [3]V3{ source.axis, source.lateral, source.longitudinal }, 0..) |*response, direction, direction_index| {
            var probe = state;
            body_model.applyImpulse(&probe, body, splat(difference) * direction, source.point - state.position);
            for (wheels, out, base, 0..) |wheel, baseline, base_velocity, wheel_index| {
                const velocity = body_model.pointVelocity(probe, wheel.point);
                response.axis[wheel_index] = (dot(velocity, wheel.axis) - baseline.axis_speed) * (1 / difference);
                response.lateral[wheel_index] = (dot(velocity, wheel.lateral) - baseline.lateral_speed) * (1 / difference);
                response.longitudinal[wheel_index] = ((dot(velocity, wheel.longitudinal) - wheel.rolling) - baseline.longitudinal_slip) * (1 / difference);
                if (direction_index == 0) result.bottoming[wheel_index] = bottoming((velocity - base_velocity) * splat(1 / difference), wheel.axis, source.normal);
            }
        }
    }
    return out;
}

// speed change across the axis of wheel j, measured along the ground normal at the source wheel;
// the division is rcpps (exact under the emulator) and one Newton step, the plain quotient if that is NaN
fn bottoming(velocity_change: V3, axis: V3, normal: V3) f32 {
    const across = velocity_change - axis * splat(dot(velocity_change, axis));
    const denominator = dot(axis, normal);
    const reciprocal = 1 / denominator;
    const quotient = dot(across, normal) * reciprocal;
    const refined = (1 - reciprocal * denominator) * quotient + quotient;
    return if (std.math.isNan(refined)) quotient else refined;
}
