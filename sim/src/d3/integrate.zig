const std = @import("std");
const body_model = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const Body = body_model.Body;
const State = body_model.State;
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
    acceleration: V3, // (v - v0)/dt of the force code, 0x7fc7d0
    angular_acceleration: V3,
    tyre_inertia: V3, // speed-scaled body inertia, 0x7d2330
    contacts: []const Contact,
};

const ImpulseSum = std.meta.FieldEnum(Impulse);

// 0x7f56d0: the pose from the weighted sums, the velocity from the full sums
pub fn step(body: Body, state: State, forces: Forces, dt: f32) State {
    const moved = body_model.advance(withImpulses(body, state, forces, .weighted), dt);
    var result = withImpulses(body, state, forces, .full);
    result.position = moved.position + splat(dt) * forces.acceleration * splat(dt * 0.5);
    result.axes = moved.axes;
    result.velocity += splat(dt) * forces.acceleration;
    result.angular_velocity += splat(dt) * forces.angular_acceleration; // no rotation term for alpha
    return result;
}

fn withImpulses(body: Body, state: State, forces: Forces, comptime sum: ImpulseSum) State {
    const tyre: Body = .{ .mass = body.mass, .inertia = forces.tyre_inertia };
    var result = state;
    for (forces.contacts) |contact| {
        const arm = contact.point - state.position;
        body_model.applyImpulse(&result, body, @field(contact.suspension, @tagName(sum)), arm);
        body_model.applyImpulse(&result, tyre, @field(contact.lateral, @tagName(sum)), arm);
        body_model.applyImpulse(&result, tyre, @field(contact.longitudinal, @tagName(sum)), arm);
        body_model.applyImpulse(&result, body, @field(contact.across, @tagName(sum)), arm);
    }
    return result;
}
