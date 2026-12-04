const std = @import("std");
const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const d3math = @import("../shared/d3math.zig");
const car_model = @import("car.zig");
const force = @import("force.zig");
const Impulses = @import("suspension.zig").Impulses;
const Drag = @import("../material.zig").Drag;

const Car = @import("../car.zig").Car;
const Wheel = @import("../car.zig").Wheel;
const TyreYaw = @import("../car.zig").TyreYaw;
const WheelStep = force.WheelStep;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const clamp = std.math.clamp;

const deflection_max: f32 = 0.02; // m, 0xe798dc

// 0x7d2330: yaw inertia for the tyre impulses grows with speed; the high-speed terms never fire
pub fn inertia(car: Car, speed: f32, air_yaw: f32) V3 {
    const yaw = car.tyre_yaw orelse TyreYaw{ .mid_scale = 1, .speeds = .{ 0, 1 } }; // no growth
    const low_speed, const middle_speed = yaw.speeds;
    const fraction = clamp((speed - low_speed) / (middle_speed - low_speed), 0, 1);
    var scaled = car.inertia;
    scaled[2] = ((((yaw.mid_scale - 1) * fraction + 1) - 1) * fraction + 1) * scaled[2] * air_yaw; // x, y scales and the second curve: not in the dataset (1)
    return scaled;
}

// 0x7d9520 jump assist
pub fn airYaw(car: Car, multiple: f32, airborne: bool, speed: f32, dt: f32) f32 {
    const rise, const fall = car.jump_rates.?;
    if (airborne and speed >= 8) return @min(rise * dt + multiple, car.jump_cap.?);
    return @max(multiple - fall * dt, 1);
}

// 0x7ffea0 camber term: body roll leans the outer wheels into the ground
pub fn camberGrip(fitted: Wheel, axes: [3]V3, normal: V3, grounded: bool) f32 {
    if (!grounded) return 1;
    const circle = fitted.tyre.circle;
    const lean = if (fitted.rest_position[0] >= 0) -circle.camber else circle.camber;
    const sin_, const cos_ = d3math.sinCos(lean);
    const up = axes[0] * splat(-sin_) + axes[2] * splat(cos_); // body up rolled about forward
    const camber_cos = d3math.cos(circle.camber);
    const fraction = clamp((clamp(dot(up, normal), 0, 1) - camber_cos) / (1 - camber_cos), 0, 1);
    return 1 + (circle.camber_grip - 1) * fraction;
}

// 0x7f56d0 W+0x78: the drawn wheel rises out of the ground where the tyre sinks past its depth
pub fn visualLift(fitted: Wheel, travel: f32, ground: f32, bump: f32) f32 {
    const height = (bump + ground) - fitted.tyre_depth.?;
    return if (height > travel) clamp(height, fitted.minimum_height, fitted.maximum_height) - travel else 0;
}

// 0x928b30: how far the lowest tyre edge under the visual camber sits below a round tyre (W+0x16c,
// < 0 when lower), from the drawn travel; the next contact queries lift the ground by it
pub fn contactOffset(fitted: Wheel, travel: f32) f32 {
    const visual = fitted.visual_camber orelse return 0; // a round tyre
    const lean = (fitted.tyre.circle.camber + visual.angle) - visual.gain[if (travel < 0) 0 else 1] * travel;
    const sine, const cosine = d3math.sinCos(if (fitted.rest_position[0] > 0) -lean else lean);
    const axle = V3{ cosine, 0, sine }; // body frame; the game also steers it, which moves the last bit at most
    const down = V3{ 0, 0, -1 };
    const along = dot(axle, down);
    const under = vec.normalize(down - splat(along) * axle); // hub to the round contact
    const edge = splat(visual.rim[if (along > 0) 1 else 0]) * axle + splat(fitted.radius) * under;
    return clamp(fitted.radius - dot(edge, down), -1, 1);
}

// 0x7d9980: the carcass hangs on a ground anchor that rolls with the wheel; past 2 cm the anchor slips
pub fn anchor(fitted: Wheel, wheel: *force.Wheel, state: body.State, dt: f32) void {
    const longitudinal, const lateral = directions(state.axes, wheel.steer);
    wheel.anchor = splat(wheel.mean_spin) * longitudinal * splat(fitted.radius) * splat(dt) + wheel.anchor;
    const patch = patchPoint(fitted, wheel.travel, state);
    const offset = wheel.anchor - patch;
    const free = [2]f32{ dot(lateral, offset), dot(longitudinal, offset) };
    const held = [2]f32{ clamp(free[0], -deflection_max, deflection_max), clamp(free[1], -deflection_max, deflection_max) };
    const slip = [2]f32{ held[0] - free[0], held[1] - free[1] };
    wheel.carcass = held;
    wheel.anchor_rate = if (dt > 0) .{ (1 / dt) * slip[0], (1 / dt) * slip[1] } else .{ 0, 0 };
    if (slip[0] * slip[0] + slip[1] * slip[1] > 0) wheel.anchor = splat(held[1]) * longitudinal + splat(held[0]) * lateral + patch;
}

// 0x7d5480: bottom of the wheel straight below the hub, travel along body z
pub fn patchPoint(fitted: Wheel, travel: f32, state: body.State) V3 {
    return patchArm(fitted, travel, state.axes) + state.position;
}

pub fn patchArm(fitted: Wheel, travel: f32, axes: [3]V3) V3 {
    const height = (travel + fitted.rest_position[2]) - fitted.radius;
    return vec.toWorld(axes, .{ fitted.rest_position[0], fitted.rest_position[1], height });
}

fn directions(axes: [3]V3, steer: f32) [2]V3 {
    const cosine = @sqrt(1 - steer * steer);
    const forward = -axes[1];
    return .{ axes[0] * splat(steer) + forward * splat(cosine), axes[0] * splat(cosine) + forward * splat(-steer) };
}

// 0x7e64a0 I-J: slip, friction circle, tyre impulses back through the coupling rows
pub fn substep(car: Car, wheel_steps: *[4]WheelStep, impulses: Impulses, handbrake: bool, substep_length: f32, fraction: f32) void {
    var tyre_impulses: [4][2]f32 = undefined;
    for (wheel_steps, car.wheels, impulses.tyre, &tyre_impulses) |*wheel_step, fitted, load, *pair| pair.* = impulse(car, fitted, wheel_step, load, handbrake and fitted.handbrake, substep_length);
    for (tyre_impulses, 0..) |pair, wheel_index| apply(car, wheel_steps, wheel_index, impulses.suspension[wheel_index], pair[0], pair[1], fraction);
}

fn impulse(car: Car, fitted: Wheel, wheel_step: *WheelStep, normal: f32, handbrake: bool, substep_length: f32) [2]f32 {
    wheel_step.carcass[0] = clamp(wheel_step.carcass[0] - wheel_step.lateral_speed * substep_length, -deflection_max, deflection_max);
    wheel_step.carcass[1] = clamp(wheel_step.carcass[1] - wheel_step.longitudinal_slip * substep_length, -deflection_max, deflection_max);
    const reference_speed = @max(@abs(fitted.radius * wheel_step.spin), 1);
    const rated = car_model.staticLoad(car) * substep_length;
    const load = gripWeight(car, normal / rated) * rated;
    var slip_longitudinal = wheel_step.longitudinal_slip / @abs(fitted.peak_slip_ratio.? * reference_speed);
    var slip_lateral = wheel_step.lateral_speed / (fitted.tangent_peak_slip.? * wheel_step.softness * reference_speed);
    if (reference_speed < 10) { // carcass slip
        const fraction = clamp((10 - reference_speed) * 0.5, 0, 1);
        slip_lateral += ((wheel_step.anchor_rate[0] * 0.5 + clamp(wheel_step.carcass[0] * -50 + wheel_step.lateral_speed, -1, 1)) - slip_lateral) * fraction;
        slip_longitudinal += (-(clamp(wheel_step.carcass[1] * 50 - wheel_step.longitudinal_slip, -1, 1) - wheel_step.anchor_rate[1] * 0.5) - slip_longitudinal) * fraction;
    }
    const perpendicular = if (slip_lateral * slip_lateral <= 1) @sqrt(1 - slip_lateral * slip_lateral) else 0;
    wheel_step.anti_lock = slip_longitudinal > @max(perpendicular, car.anti_lock_slip orelse std.math.inf(f32)) and wheel_step.spin > 0 and !handbrake;
    wheel_step.spin_sum += wheel_step.spin;
    const magnitude_squared = slip_longitudinal * slip_longitudinal + slip_lateral * slip_lateral;
    if (magnitude_squared > 1) { // friction circle; skidding_grip_drop 0
        const scale = 1 / @sqrt(magnitude_squared);
        slip_lateral *= scale;
        slip_longitudinal *= scale;
    }
    return .{ -(slip_lateral * load * wheel_step.friction) - drag(wheel_step.drag, wheel_step.lateral_speed) * load, -(slip_longitudinal * load * wheel_step.friction) };
}

// lss: a sideways drag that saturates at lss_speed; NaN counts as full
fn drag(side_drag: Drag, lat_speed: f32) f32 {
    const ratio = lat_speed / side_drag.speed;
    return side_drag.coefficient * (if (ratio <= 1) @max(ratio, -1) else 1);
}

// §4.6, load factor of the normal impulse over the static one
pub fn gripWeight(car: Car, static_ratio: f32) f32 {
    const gains = car.tyre_grip_by_load orelse [3]f32{ 0, 0, 0 }; // 1 at any load
    if (static_ratio <= 0) return 0;
    if (static_ratio < 2) return (static_ratio - 1) * gains[0] + 1;
    if (static_ratio < 4) return (static_ratio - 2) * gains[1] + (gains[0] + 1);
    return ((static_ratio - 4) * gains[2] + gains[1] * 2) + (gains[0] + 1);
}

fn apply(car: Car, wheel_steps: *[4]WheelStep, source_index: usize, suspension: f32, lateral: f32, longitudinal: f32, fraction: f32) void {
    const source = &wheel_steps[source_index];
    source.tyre_lateral.add(lateral, fraction);
    source.tyre_longitudinal.add(longitudinal, fraction);
    const from_axis, const from_lateral, const from_longitudinal = source.response;
    for (wheel_steps, 0..) |*wheel_step, wheel_index| {
        const along = from_longitudinal.axis[wheel_index] * longitudinal + from_lateral.axis[wheel_index] * lateral;
        wheel_step.axis_speed += along;
        wheel_step.travel_rate -= along;
        wheel_step.lateral_speed += from_axis.lateral[wheel_index] * suspension + from_lateral.lateral[wheel_index] * lateral + from_longitudinal.lateral[wheel_index] * longitudinal;
        wheel_step.longitudinal_slip += from_axis.longitudinal[wheel_index] * suspension + from_lateral.longitudinal[wheel_index] * lateral + from_longitudinal.longitudinal[wheel_index] * longitudinal;
    }
    const fitted = car.wheels[source_index];
    source.turn(-1 / fitted.inertia * (fitted.radius * longitudinal), fitted.radius);
}
