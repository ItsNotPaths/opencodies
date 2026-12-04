const std = @import("std");
const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const force = @import("force.zig");
const ground = @import("../shared/ground.zig");

const Car = @import("../car.zig").Car;
const splat = vec.splat;

// 0x7e1fd0, N m at the crank; rate is the mean of the last step
pub fn torque(car: Car, rate: f32, throttle: f32, rolling_back: bool) f32 {
    const engine = car.engine;
    const curve = engine.curve.power;
    const gated_throttle = if (rate > engine.revolution_limit or rate < 0.9 * engine.idle) 0 else throttle;
    const drive_power = if (rolling_back) std.mem.max(f32, curve.table) else power(car, rate); // E[0x3e]: peak power
    const drive = drive_power / curve.divisor;
    const result = ((1 - gated_throttle) * (friction(car, rate) * (engine.inertia * 5)) + gated_throttle * drive) / @max(@abs(rate), 20);
    const starting = rate < engine.idle and throttle > 0.5; // 0x7ef5a0 auto start
    return if (starting) @max(result, engine.inertia * starter_torque * starter_kick) else result;
}

const starter_torque: f32 = 333.33; // per kg m^2 of crank inertia
const starter_kick: f32 = 1; // E+0xa4, rerolled from the car LCG below 0.31 idle: not ported

fn friction(car: Car, rate: f32) f32 {
    const per_rate: f32 = 1.0 / 30.0;
    const factor = car.engine.curve.power.friction;
    if (rate <= 0) return @abs(rate) * per_rate * factor;
    const off_idle = @max((@abs(rate - car.engine.idle) - 1) * per_rate, 0);
    return -factor * @min(off_idle, @abs(rate) * per_rate);
}

fn power(car: Car, rate: f32) f32 {
    const curve = car.engine.curve.power;
    const position = rate / curve.step;
    const last: f32 = @floatFromInt(curve.table.len - 1);
    if (!(position >= 0 and position <= last)) return 0;
    const index: usize = @intFromFloat(@min(position, last - 1));
    if (curve.table[index] == 0) return 0; // no lerp up from a zero entry
    return (curve.table[index + 1] - curve.table[index]) * (position - @as(f32, @floatFromInt(index))) + curve.table[index];
}

// 0x7d8c40: the crank's speed change turns the body about its forward axis (inline engine)
pub fn react(car: Car, state: *body.State, engine_state: *force.Engine, wheels: [4]force.Wheel) void {
    for (wheels) |wheel| if (wheel.ground == ground.none) return;
    const change = (engine_state.mean - engine_state.reacted) * car.engine.inertia / car.inertia[1];
    engine_state.reacted = engine_state.mean;
    const forward = -state.axes[1];
    state.angular_velocity += forward * splat(change);
}
