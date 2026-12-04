const std = @import("std");
const vec = @import("vec.zig");
const bumps = @import("bumps.zig");
const Mesh = @import("mesh.zig").Mesh;

const material_model = @import("../material.zig");
const Material = material_model.Material;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const clamp = std.math.clamp;

pub const none: f32 = -1000; // 0xefe768, no hit

pub const Plane = struct { normal: V3 = .{ 0, 0, 1 }, offset: f32 = 0 }; // dot(normal, x) = offset; normal 0: a hole
pub const flat: [4]Plane = @splat(Plane{});

pub const Ground = union(enum) {
    planes: Planes,
    track: *const Mesh,

    pub fn cast(ground: Ground, wheel: usize, from: V3, to: V3) ?Hit {
        return switch (ground) {
            .planes => |planes| castPlane(planes.each[wheel], planes.material, from, to),
            .track => |track| track.raycast(from, to),
        };
    }
};

// one plane per wheel, all of one material: for tests and the tools
pub const Planes = struct { each: [4]Plane = flat, material: *const Material = &plain };

// no effects at all: no bumps, no slowdown, every optional field null
pub const plain: Material = .{ .name = material_model.named("gen", "PLAN".*), .depth = 0, .bumps = material_model.smooth(.by_time), .slowdown = .{} };

pub const Hit = @import("mesh.zig").Hit;

pub const Probe = struct { // wheel i in the predicted pose
    mount: V3,
    axes: [3]V3,
    axis: V3, // suspension axis
    air: f32, // timer
    last: f32, // the contact height the substeps reached
    ray_offset: V3 = splat(0),
    contact_offset: f32 = 0, // W+0x16c
};

pub const Contact = struct { height: f32, normal: V3, material: ?*const Material };

pub const Wheel = struct { x: f32, ray_top: f32, travel_minimum: f32 }; // body frame x (to the left), the travel window the ray spans

// 0x7f4740 for wheel i: a ray along body up through the wheel travel, then the contact height chain
pub fn query(fitted: Wheel, gain: bumps.Gain, ground: Ground, wheel_index: usize, probe: Probe, time: f32, speed: f32) Contact {
    const up = probe.axes[2];
    const top = fitted.ray_top + 0.25;
    const bottom = fitted.travel_minimum - 0.25;
    const side: f32 = if (fitted.x <= 0) 1 else -1;
    const lean = splat(side * clamp(probe.air * 1.4 - 0.2, 0, 1)); // a wheel long in the air feels outward
    const offset = probe.ray_offset;
    const base = (probe.axes[2] * splat(offset[2]) + probe.axes[1] * splat(offset[1]) + probe.axes[0] * splat(offset[0])) + probe.mount;
    const from = splat(top) * up + base + probe.axes[0] * splat(0.3) * lean;
    const to = splat(bottom) * up + base - probe.axes[0] * splat(0.05) * lean;
    const miss: Contact = .{ .height = none, .normal = bend(up, probe.axis), .material = null };
    const hit = ground.cast(wheel_index, from, to) orelse return miss;
    const facing = dot(hit.normal, probe.axis);
    if (!(facing > 0.25881904)) return miss; // steeper than 75 deg
    const material = hit.material;
    const reached = hit.fraction * (bottom - top) + top - material.depth - probe.contact_offset; // out-of-round term: 0
    const by_time = material.bumps.by_time;
    const bumped = by_time.contact_share * bumps.height(gain, by_time, wheel_index, time, speed) + reached;
    return .{ .height = slope(bumped, facing, clamp(probe.last, fitted.travel_minimum, fitted.ray_top)), .normal = hit.normal, .material = material };
}

fn castPlane(plane: Plane, material: *const Material, from: V3, to: V3) ?Hit {
    const toward = dot(plane.normal, to - from);
    if (!(toward < 0)) return null;
    const fraction = (plane.offset - dot(plane.normal, from)) / toward;
    return if (fraction >= 0 and fraction <= 1) .{ .fraction = fraction, .normal = plane.normal, .material = material } else null;
}

// past 20 deg off the axis a rising contact climbs slower
fn slope(height: f32, facing: f32, last: f32) f32 {
    const factor = if (facing < 0.9397) (facing * 1.0641694) * (facing * 1.0641694) else 1;
    return if (factor < 1 and height - last > 0) (height - last) * factor + last else height;
}

// Tw+0x40 without a hit: the body up, bent toward the axis while it is more than 80 deg off
fn bend(normal: V3, axis: V3) V3 {
    var result = normal;
    while (dot(result, axis) < 0.173) result = vec.normalize(splat(0.05) * axis + result);
    return result;
}

// 0x7fd240: below 35 deg the tyre loses grip, down to 0.2; on metal only below 5 m/s
pub fn slopeGrip(material: Material, normal: V3, speed: f32) f32 {
    const incline = normal[2] - 0.8192;
    if (incline >= 0 or (material.metal() and speed >= 5)) return 1;
    return @max(5 * incline + 1, 0.2);
}
