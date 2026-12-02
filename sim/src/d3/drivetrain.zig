const std = @import("std");
const force = @import("force.zig");

const Car = @import("../car.zig").Car;
const Diff = @import("../car.zig").RateDiff;
const Step = force.Step;

pub const reverse: i32 = 10;

pub fn ratio(car: Car, gear: i32) f32 {
    const gearbox = car.gearbox;
    if (gear == reverse or gear >= 1 and gear <= gearbox.top_gear) return gearbox.ratios[@intCast(gear)];
    return gearbox.ratios[0];
}

pub const Shift = extern struct { ratio: f32 = 0, timer: f32 = 0 }; // T+0x88c, T+0x78c

// 0x7fd240: the ratio follows the gear once the shift delay has run out
pub fn shift(car: Car, shift_state: *Shift, gear: i32, dt: f32) f32 {
    const target = ratio(car, gear);
    if (shift_state.ratio == target) {
        shift_state.timer = 0;
        return shift_state.ratio;
    }
    if (!(shift_state.timer > 0)) shift_state.timer = car.gearbox.shift_delay orelse 0;
    shift_state.timer -= dt;
    if (!(shift_state.timer > 0)) shift_state.ratio = target;
    return shift_state.ratio;
}

// N m at the crank, 0 in neutral; pedal 1 is fully disengaged
pub fn clutchCap(car: Car, gear: i32, pedal: f32) f32 {
    if (gear == 0) return 0;
    return car.gearbox.clutch_torque * (1 - pedal) / @abs(ratio(car, gear));
}

pub fn diffThrottle(car: Car, throttle: f32) f32 {
    return (1 - throttle) * car.differentials.rate.off_throttle + throttle;
}

// 0x7e64a0 A: the clutch pulls the mean wheel spin toward the crank with 1.5x the matching impulse
pub fn clutch(car: Car, step_state: *Step, substep_length: f32) void {
    step_state.engine_rate += step_state.engine_torque * substep_length / car.engine.inertia;
    if (step_state.ratio == 0) return;
    var spin: f32 = 0;
    const order = car.clutch_order orelse [4]usize{ 0, 1, 2, 3 };
    for (order) |wheel_index| spin += step_state.wheels[wheel_index].spin;
    var split: f32 = 0;
    var gain_total: f32 = 0;
    var gains: [4]f32 = undefined;
    for (car.wheels, &gains) |fitted, *gain| {
        split += fitted.drive_proportion;
        gain.* = fitted.drive_proportion * substep_length / fitted.inertia;
        gain_total += gain.*;
    }
    const share = 1 / @as(f32, order.len);
    const spin_difference = share * spin - step_state.engine_rate * step_state.ratio;
    const engine_gain = step_state.ratio * split * substep_length / car.engine.inertia;
    const impulse = @min(@abs(spin_difference) * 1.5 / (@abs(share * gain_total) + @abs(engine_gain)), step_state.clutch_cap);
    const signed = if (spin_difference >= 0) -impulse else impulse;
    for (&step_state.wheels, car.wheels, gains) |*wheel, fitted, gain| wheel.turn(gain * signed, fitted.radius);
    step_state.engine_rate -= signed * engine_gain;
}

// 0x7e64a0 B: rear, front and centre limited-slip diffs; each wheel divides by its inertia the way D3 compiled it
pub fn differentials(car: Car, step_state: *Step, substep_length: f32) void {
    const lock = if (step_state.ratio != 0) @abs(step_state.engine_torque) * 0.5 * 0.01 * (1 - step_state.clutch) / @abs(step_state.ratio) else 0;
    const wheels = &step_state.wheels;
    const fitted = car.wheels;
    const rates = car.differentials.rate;
    const rear = limitedSlip(rates.rear, wheels[1].spin - wheels[0].spin, substep_length, step_state.differential_throttle, lock);
    wheels[0].turn(rear * (1 / fitted[0].inertia), fitted[0].radius);
    wheels[1].turn(-1 / fitted[1].inertia * rear, fitted[1].radius);
    const front = limitedSlip(rates.front, wheels[3].spin - wheels[2].spin, substep_length, step_state.differential_throttle, lock);
    wheels[2].turn(front / fitted[2].inertia, fitted[2].radius);
    wheels[3].turn(-1 / fitted[3].inertia * front, fitted[3].radius);
    const centre = limitedSlip(rates.centre, wheels[3].spin + wheels[2].spin - (wheels[1].spin + wheels[0].spin), substep_length, step_state.differential_throttle, lock);
    wheels[0].turn(centre * (1 / fitted[0].inertia), fitted[0].radius);
    wheels[1].turn(centre / fitted[1].inertia, fitted[1].radius);
    wheels[2].turn(-1 / fitted[2].inertia * centre, fitted[2].radius);
    wheels[3].turn(-1 / fitted[3].inertia * centre, fitted[3].radius);
}

fn limitedSlip(diff: Diff, rate: f32, substep_length: f32, throttle: f32, lock: f32) f32 {
    const sign: f32 = if (rate > 0) 1 else -1;
    const engagement = std.math.clamp((sign * rate - diff.no_effect) / (diff.full_effect - diff.no_effect), 0, 1);
    return diff.maximum_torque * sign * substep_length * throttle * lock * engagement;
}

// 0x7e64a0 C: brakes pull spin toward 0 and stop there; skipped while ABS releases
pub fn brakes(car: Car, step_state: *Step) void {
    for (&step_state.wheels, car.wheels) |*wheel, fitted| {
        if (wheel.anti_lock) continue;
        const toward: f32 = if (wheel.spin > 0) -1 else 1;
        wheel.turn(toward * wheel.brake, fitted.radius);
        if (wheel.spin * toward > 0) wheel.turn(-wheel.spin, fitted.radius); // crossed 0
    }
}
