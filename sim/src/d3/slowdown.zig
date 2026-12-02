const std = @import("std");
const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const Car = @import("../car.zig").Car;
const force = @import("force.zig");
const Slowdown = @import("../material.zig").Slowdown;

const V3 = vec.V3;
const splat = vec.splat;

// 0x7ebe30, after the body update: soft surfaces brake each touching wheel, mostly by the mean of all four
pub fn apply(car: Car, state: *force.State, surfaces: [4]Slowdown, arms: [4]V3, speed: f32, dt: f32) void {
    var rates: [4]f32 = undefined;
    var sum: f32 = 0;
    for (&rates, surfaces, state.wheels) |*rate_value, surface, wheel| {
        rate_value.* = if (wheel.contact) surface.amount * std.math.clamp((speed - surface.from_speed) / (surface.full_speed - surface.from_speed), 0, 1) else 0;
        sum += rate_value.*;
    }
    const shared = sum / 4 * 0.95;
    for (rates, arms, &state.wheels, car.wheels) |rate, arm, *wheel, fitted| {
        const rate_value = rate * 0x1.9999ap-5 + shared; // 0xefe76c, not quite 0.05
        if (!(rate_value > 0)) continue;
        const patch_velocity = vec.cross(state.body.angular_velocity, arm) + state.body.velocity;
        const impulse = vec.normalize(patch_velocity) * splat(-(car.mass * rate_value * dt));
        if (wheel.mean_spin > 0) wheel.mean_spin = @max(wheel.mean_spin - rate_value * dt / fitted.radius, 0);
        body.applyImpulse(&state.body, car.rigid(), impulse, arm);
    }
}
