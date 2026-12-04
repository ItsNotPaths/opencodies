const d3math = @import("d3math.zig");

pub const V3 = @Vector(3, f32); // Z up: x left, y back, z up, right handed (Blender's frame)

// a vector from the games' frame (x left, y up, z forward): a quarter turn about x
pub fn fromYUp(vector: V3) V3 {
    return .{ vector[0], -vector[2], vector[1] };
}

// 0x4818b0: rows of the right-handed rotation about a unit axis, applied as toWorld(m, v)
pub fn rotation(axis: V3, angle: f32) [3]V3 {
    const sine, const cosine = d3math.sinCos(angle);
    const axis_sine = axis * splat(sine);
    const skew = [3]V3{ .{ cosine, axis_sine[2], -axis_sine[1] }, .{ -axis_sine[2], cosine, axis_sine[0] }, .{ axis_sine[1], -axis_sine[0], cosine } };
    var matrix: [3]V3 = undefined;
    inline for (&matrix, skew, 0..) |*row, skew_row, index| row.* = skew_row + splat(axis[index]) * axis * splat(1 - cosine);
    return matrix;
}

pub fn toBody(axes: [3]V3, vector: V3) V3 {
    return .{ dot(axes[0], vector), dot(axes[1], vector), dot(axes[2], vector) };
}

pub fn toWorld(axes: [3]V3, vector: V3) V3 {
    return axes[2] * splat(vector[2]) + (axes[1] * splat(vector[1]) + axes[0] * splat(vector[0])); // sum order of 0x7e9e00 (its y, z, x)
}

pub fn splat(value: f32) V3 {
    return @splat(value);
}

pub fn dot(left: V3, right: V3) f32 {
    return left[0] * right[0] + left[2] * right[2] + left[1] * right[1]; // SSE sum order of D3 (its x, y, z)
}

// D3's SSE normalize: a horizontal sum in every lane, so its y (our z) sums in another order; then rsqrtps and one
// Newton step (the emulator's rsqrtps is exact, real hardware has 12 bits)
pub fn normalize(vector: V3) V3 {
    const squared = vector * vector;
    const across = invSqrt((squared[0] + squared[2]) + squared[1]);
    return .{ across * vector[0], across * vector[1], invSqrt(squared[0] + (squared[2] + squared[1])) * vector[2] };
}

// D3's SSE length: s = rsqrt(x)·x refined by one Newton step; 0 stays 0
pub fn length(vector: V3) f32 {
    const squared = dot(vector, vector);
    if (squared == 0) return 0;
    const reciprocal = 1 / @sqrt(squared);
    const scaled = reciprocal * squared;
    return (1 - scaled * reciprocal) * (scaled * 0.5) + scaled;
}

fn invSqrt(value: f32) f32 {
    const reciprocal = 1 / @sqrt(value);
    return (1 - reciprocal * value * reciprocal) * (reciprocal * 0.5) + reciprocal;
}

pub fn cross(left: V3, right: V3) V3 {
    return .{ left[1] * right[2] - left[2] * right[1], left[2] * right[0] - left[0] * right[2], left[0] * right[1] - left[1] * right[0] };
}
