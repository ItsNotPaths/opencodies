// glibc's float libm as the emulator runs it: in f64, rounded once to f32
const std = @import("std");

// SSE maxss: first unless second is larger; NaN in either gives b
pub fn maxss(first: f32, second: f32) f32 {
    return if (first > second) first else second;
}

// 1, -1 or 0 (also for NaN), as the game's mask code builds it
pub fn sign(value: f32) f32 {
    return if (value > 0) 1 else if (value < 0) -1 else 0;
}

pub fn pow(base: f32, exponent: f32) f32 {
    return @floatCast(std.math.pow(f64, base, exponent));
}

pub fn log(value: f32) f32 {
    return @floatCast(@log(@as(f64, value)));
}

pub fn atan(value: f32) f32 {
    return @floatCast(std.math.atan(@as(f64, value)));
}

pub fn atan2(opposite: f32, adjacent: f32) f32 {
    return @floatCast(std.math.atan2(@as(f64, opposite), @as(f64, adjacent)));
}

pub fn cos(value: f32) f32 {
    return @floatCast(@cos(@as(f64, value)));
}

pub fn sin(value: f32) f32 {
    return @floatCast(@sin(@as(f64, value)));
}

pub fn tan(value: f32) f32 {
    return @floatCast(@tan(@as(f64, value)));
}

pub fn asin(value: f32) f32 {
    return @floatCast(std.math.asin(@as(f64, value)));
}

pub fn acos(value: f32) f32 {
    return @floatCast(std.math.acos(@as(f64, value)));
}

// SSE minss: first unless second is smaller; NaN in either gives b
pub fn minss(first: f32, second: f32) f32 {
    return if (first < second) first else second;
}

pub fn exp(value: f32) f32 {
    return @floatCast(@exp(@as(f64, value)));
}

// cvttss2si: NaN and out of range give 0x80000000
pub fn truncate(value: f32) i32 {
    return if (value > -0x1p31 and value < 0x1p31) @intFromFloat(value) else std.math.minInt(i32);
}
