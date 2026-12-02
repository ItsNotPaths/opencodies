// Pad steering: a speed-sensitive lock, rate limits, a slow creep past the lock at full input, and Ackermann.
// FH2 CalcSteerDerivativeDataWithControllerFilters 0x82e323a0, CalcSteerDerivativeDataAccelAngVel
// 0x82e1d728, CalcWheelSteerAnglesAckerman 0x82e1d838. Surface lock caps and the AI blend are not ported.
const std = @import("std");
const SpeedSteering = @import("../car.zig").SpeedSteering;

pub const curve_speed = 67.056; // m/s of the last lock sample
pub const samples = 32;

pub const Params = struct {
    maximum: f32, // rad
    lock: [samples]f32, // rad by speed over 0..curve_speed
    rates: ?SpeedSteering, // null: the wheels follow the input at once
};

pub const State = struct {
    angle: f32 = 0,
    rate: f32 = 0, // rad/s
    peak_offset: f32 = 0, // rad past the lock while it finds the tyres' peak
};

// Catmull-Rom through the lock samples
pub fn lockAt(params: Params, speed: f32) f32 {
    const sample_position = std.math.clamp(speed, 0, curve_speed) * ((samples - 1.0) / curve_speed);
    const sample_index: usize = @min(@as(usize, @intFromFloat(sample_position)), samples - 2);
    const fraction = sample_position - @as(f32, @floatFromInt(sample_index));
    const sample_first = params.lock[sample_index];
    const sample_second = params.lock[sample_index + 1];
    const sample_before = if (sample_index == 0) 2 * sample_first - sample_second else params.lock[sample_index - 1];
    const sample_after = if (sample_index + 2 < samples) params.lock[sample_index + 2] else 2 * sample_second - sample_first;
    return 0.5 * ((2 * sample_first) + (-sample_before + sample_second) * fraction + (2 * sample_before - 5 * sample_first + 4 * sample_second - sample_after) * fraction * fraction + (-sample_before + 3 * sample_first - 3 * sample_second + sample_after) * fraction * fraction * fraction);
}

// the angle rate toward goal: it ramps up at ramp, stops at the goal
fn toward(state: *State, goal: f32, max_rate: f32, ramp: f32, substep: f32) f32 {
    const difference = goal - state.angle;
    if (std.math.sign(state.rate) != std.math.sign(difference)) state.rate = 0;
    state.rate = std.math.clamp(state.rate + std.math.sign(difference) * ramp * substep, -max_rate, max_rate);
    if (@abs(difference) < @abs(state.rate) * substep) state.rate = difference / substep;
    return state.rate;
}

// front_slip: the front tyres' normalized slip angle, load-weighted; opposed: a front tyre slips against the turn
pub fn rate(params: Params, state: *State, input: f32, forward_speed: f32, speed: f32, front_slip: f32, opposed: bool, substep: f32) f32 {
    const rates = params.rates orelse {
        state.rate = (std.math.clamp(input, -1, 1) * params.maximum - state.angle) / substep;
        return state.rate;
    };
    if (forward_speed < 2 or opposed or input * state.angle < 0 or (state.angle == 0 and input == 0)) {
        const goal = params.maximum * input;
        const away = @abs(goal) > @abs(state.angle);
        const max_rate = if (away) rates.turn_rate else rates.return_rate;
        state.peak_offset = 0;
        return toward(state, goal, max_rate, max_rate / rates.rate_ramp, substep);
    }
    const limit = std.math.clamp(lockAt(params, speed), @min(rates.minimum_lock, params.maximum), @max(rates.minimum_lock, params.maximum));
    const target = input * limit;
    const clamped_speed = std.math.clamp(speed, rates.slow_speed, rates.fast_speed);
    const ratio = lockAt(params, clamped_speed) / lockAt(params, rates.slow_speed);
    const speed_fraction = if (rates.fast_speed > rates.slow_speed) (clamped_speed - rates.slow_speed) / (rates.fast_speed - rates.slow_speed) else 0;
    var max_rate = ratio * rates.turn_rate * ((rates.fast_rate_scale - 1) * speed_fraction + 1);
    const full = @abs(input) >= 0.976;
    if (full and !(@abs(state.angle) < limit - max_rate * substep or @abs(front_slip) >= 1.05)) {
        max_rate = @min(max_rate, rates.find_peak_rate);
        state.peak_offset += std.math.sign(target) * max_rate * substep;
    } else if (!full) state.peak_offset = 0;
    var goal = std.math.clamp(target + state.peak_offset, -params.maximum, params.maximum);
    if (full and @abs(goal) < @abs(state.angle) and goal * state.angle > 0) goal = state.angle;
    if (@abs(front_slip) >= 1.2 and state.angle * front_slip > 0) {
        const slip_limit = @max(@abs(state.angle), rates.minimum_lock);
        goal = std.math.clamp(goal, -slip_limit, slip_limit);
    }
    return toward(state, goal, max_rate, max_rate / rates.rate_ramp, substep);
}

// the angle of a steered wheel at body x on a car of this wheelbase
pub fn ackermann(angle: f32, wheelbase: f32, offset: f32) f32 {
    if (@abs(angle) <= 1e-4) return angle;
    return std.math.atan(wheelbase / (wheelbase / @tan(angle) - offset));
}
