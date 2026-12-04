// How hard a body contact may push (dirt-rally.md §15): the impulse per metre of depth from the damage lattice
// (DamageFems) near the contact, divided by the impact speed scale
const std = @import("std");

const big = std.math.floatMax(f32); // gPhysicsInfinity: no limit

// DamageFems::m_points (DamageFems+0x2580, 64 bytes each): a lattice point and the box it may move in.
// max[3] is its strength; 0: the point does not count
pub const Point = extern struct { position: [4]f32, velocity: [4]f32, minimum: [4]f32, maximum: [4]f32 };

// 0xf132b0 DamageFemsGetDamageScaleAtVelocity: the table (Hull.impact_softness) at the speed in mph, linear between
// its 10 mph steps; the game's table has 16 entries and holds its last value from 150 mph
pub fn speedScale(table: []const f32, speed: f32) f32 {
    const last = table.len - 1;
    const end: f32 = @floatFromInt(10 * last);
    const mph = speed * 2.232;
    if (0 > mph) return table[0];
    if (mph >= end) return table[last];
    const step = @floor(mph * 0.1);
    const top: f32 = @floatFromInt(last - 1);
    const index: usize = if (step >= top) last - 1 else if (step >= 0) @intFromFloat(step) else 0; // NaN: cvttss2si's INT_MIN, then 0
    const fraction = (mph - @as(f32, @floatFromInt(10 * index))) * 0.1;
    const weights: [2]f32 = if (fraction > 1) .{ 0, 1 } else if (fraction > 0) .{ 1 - fraction, fraction } else .{ 1, 0 };
    return table[index + 1] * weights[1] + table[index] * weights[0];
}

// all: the impulse per metre from the strength of the points within one cube size, nearer ones weigh more.
// directional: the same, but a point whose box the push (reach along direction) leaves weighs less; null: not set
pub const Absorbed = struct { all: f32, directional: ?f32 };

// 0xf12f00 ImpulseAbsorbedPerMeterDirectional: position and direction in the lattice frame, mass the body's (PhysicsRigidBody+0x478)
pub fn absorbed(mass: f32, points: []const Point, cube: f32, position: [4]f32, direction: [4]f32, reach: f32) Absorbed {
    const range = cube * cube;
    var nearest = big;
    var nearest_point: ?usize = null;
    var near: f32 = 0; // the sums of the weights and of the weighted strengths
    var near_strength: f32 = 0;
    var kept: f32 = 0;
    var kept_strength: f32 = 0;
    for (points, 0..) |point, point_index| {
        const strength = point.maximum[3];
        if (strength == 0) continue;
        const offset = [3]f32{ point.position[0] - position[0], point.position[1] - position[1], point.position[2] - position[2] };
        const distance_squared = offset[2] * offset[2] + (offset[0] * offset[0] + offset[1] * offset[1]); // the game's y, x, z
        if (nearest > distance_squared) {
            nearest = distance_squared;
            nearest_point = point_index;
        }
        if (!(range > distance_squared)) continue;
        var out: f32 = 0; // how much of the push leaves the point's box
        for ([3]usize{ 0, 2, 1 }) |axis| { // the game's x, y, z
            const reach_point = point.position[axis] + reach * direction[axis];
            const leaves = if (direction[axis] > 0) reach_point - point.maximum[axis] >= 0 else 0 > reach_point - point.minimum[axis];
            if (leaves) out += @abs(direction[axis]);
        }
        const weight = range - distance_squared;
        near += weight;
        near_strength += weight * strength;
        const kept_weight = weight + distance_squared * out * 10;
        kept += kept_weight;
        const keep = 1 - out;
        const kept_fraction: f32 = if (keep > 1) 1 else if (keep > 0) keep else 0;
        kept_strength += kept_weight * (strength * kept_fraction);
    }
    const strength = if (near > 0) near_strength / near else if (nearest_point) |nearest_index| points[nearest_index].maximum[3] else return .{ .all = big, .directional = null };
    if (!(strength > 0)) return .{ .all = big, .directional = null };
    const all = 15 * mass / strength;
    if (kept > 0) {
        const kept_mean = kept_strength / kept;
        if (strength > kept_mean) return .{ .all = all, .directional = if (kept_mean > 0) mass * 15 / kept_mean else big };
    }
    return .{ .all = all, .directional = all };
}
