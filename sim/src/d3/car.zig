// D3 step helpers on a Car
const std = @import("std");
const ground = @import("../shared/ground.zig");
const Car = @import("../car.zig").Car;

pub fn staticLoad(car: Car) f32 {
    return (1 - (car.front_weight orelse 0.5)) * (car.mass * 9.81 * 0.5); // rear wheel, used for all four
}

pub fn handbrakeTorque(car: Car) f32 {
    const front, const rear = .{ car.wheels[2].maximum_brake_torque, car.wheels[0].maximum_brake_torque };
    return rear / (front + rear) * car.handbrake_strength * (front + rear);
}

// along the body's forward axis, -y
pub fn pressureForward(car: Car, pressure: f32) f32 {
    return pressure * -car.wheels[2].rest_position[1] + (1 - pressure) * -car.wheels[0].rest_position[1];
}

pub fn groundWheel(car: Car, index: usize) ground.Wheel {
    const fitted = car.wheels[index];
    return .{ .x = fitted.rest_position[0], .ray_top = fitted.maximum_height, .travel_minimum = fitted.minimum_height };
}

// piecewise linear over x = 0, 1, 2, ..; clamped at both ends
pub fn sample(table: []const f32, position: f32) f32 {
    const last: f32 = @floatFromInt(table.len - 1);
    const clamped = std.math.clamp(position, 0, last);
    const index: usize = @intFromFloat(@min(clamped, last - 1));
    return (table[index + 1] - table[index]) * (clamped - @as(f32, @floatFromInt(index))) + table[index]; // no fused multiply-add, like D3
}
