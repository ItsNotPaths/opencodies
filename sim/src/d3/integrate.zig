const std = @import("std");
const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const Body = body.Body;
const State = body.State;
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;

pub const Impulse = struct {
    full: V3,
    weighted: V3, // each substep impulse times the fraction of the step left after it
};

pub const Contact = struct { // one wheel's impulses, applied in this order
    point: V3, // world
    suspension: Impulse, // along the axis, body inertia
    lateral: Impulse, // tyre inertia
    longitudinal: Impulse, // tyre inertia
    across: Impulse, // the tyre's normal impulse across the axis, body inertia
};

pub const Forces = struct {
    accel: V3, // (v - v0)/dt of the force code, 0x7fc7d0
    ang_accel: V3,
    tyre_inertia: V3, // speed-scaled body inertia, 0x7d2330
    contacts: []const Contact,
};

const ImpulseSum = std.meta.FieldEnum(Impulse);

// 0x7f56d0: the pose from the weighted sums, the velocity from the full sums
pub fn step(b: Body, s: State, f: Forces, dt: f32) State {
    const moved = body.advance(withImpulses(b, s, f, .weighted), dt);
    var out = withImpulses(b, s, f, .full);
    out.pos = moved.pos + splat(dt) * f.accel * splat(dt * 0.5);
    out.axes = moved.axes;
    out.vel += splat(dt) * f.accel;
    out.angvel += splat(dt) * f.ang_accel; // no rotation term for alpha
    return out;
}

fn withImpulses(b: Body, s: State, f: Forces, comptime sum: ImpulseSum) State {
    const tyre: Body = .{ .mass = b.mass, .inertia = f.tyre_inertia };
    var out = s;
    for (f.contacts) |c| {
        const arm = c.point - s.pos;
        body.applyImpulse(&out, b, @field(c.suspension, @tagName(sum)), arm);
        body.applyImpulse(&out, tyre, @field(c.lateral, @tagName(sum)), arm);
        body.applyImpulse(&out, tyre, @field(c.longitudinal, @tagName(sum)), arm);
        body.applyImpulse(&out, b, @field(c.across, @tagName(sum)), arm);
    }
    return out;
}
