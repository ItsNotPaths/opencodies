const std = @import("std");
const ByTime = @FieldType(@import("../material.zig").Bumps, "by_time");

pub const Gain = struct { surface_factor: f32, amplification: f32 }; // car+0x16e8, car+0x16ec

// 0x7f4740: road noise for wheel i, time based on every material; the "ls" layer is 0 (no ls_amp anywhere)
pub fn height(gain: Gain, by_time: ByTime, wheel: usize, time: f32, speed: f32) f32 {
    const sample: f32 = @floatFromInt(noise(time / by_time.wavelength, @floatFromInt(wheel)));
    const fade = @min(speed * 0.1, 1);
    const share = gain.surface_factor * by_time.car_share + (1 - by_time.car_share);
    return sample * (by_time.magnitude * fade) * (1.0 / 128.0) * share * gain.amplification;
}

// 2D value noise on a wrapping 256 x 256 lattice, bilinear with 8-bit weights: -128..127
fn noise(first: f32, second: f32) i32 {
    const first_fixed = truncate(first * 256);
    const second_fixed = truncate(second * 256);
    const row = (first_fixed & 0xffff) >> 8;
    const column = (second_fixed & 0xffff) >> 8;
    const first_fraction = first_fixed & 0xff;
    const second_fraction = second_fixed & 0xff;
    const row_low = row * 256;
    const row_high = ((row + 1) & 0xff) * 256;
    const column_high = (column + 1) & 0xff;
    const low_blend = (lattice(column + row_high) * first_fraction + lattice(column + row_low) * (256 - first_fraction)) >> 8;
    const high_blend = (lattice(column_high + row_high) * first_fraction + lattice(column_high + row_low) * (256 - first_fraction)) >> 8;
    return ((low_blend * (256 - second_fraction) + high_blend * second_fraction) >> 8) - 128;
}

// cvttss2si: out of range or NaN gives the "integer indefinite" 0x80000000 (a material without a wavelength)
fn truncate(value: f32) i32 {
    return if (value > -0x1p31 and value < 0x1p31) @intFromFloat(value) else std.math.minInt(i32);
}

fn lattice(index: i32) i32 {
    const scaled = @sqrt(@as(f32, @floatFromInt(index)) + 2.158833) * 987345.625;
    return @as(i32, @intFromFloat(scaled)) & 0xff;
}
