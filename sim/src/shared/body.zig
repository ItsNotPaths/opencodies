const vec = @import("vec.zig");
const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;
const toBody = vec.toBody;
const toWorld = vec.toWorld;

pub const Body = struct {
    mass: f32,
    inertia: V3, // body frame diagonal, kg m^2
};

pub const State = struct {
    position: V3,
    axes: [3]V3, // body axes in world (D3 matrix rows): right, up, forward
    velocity: V3,
    angular_velocity: V3, // world frame
};

// 0x7e9e00 and caller
pub fn applyImpulse(state: *State, body: Body, impulse: V3, arm: V3) void {
    state.velocity += splat(1 / body.mass) * impulse;
    state.angular_velocity += toWorld(state.axes, toBody(state.axes, cross(arm, impulse)) / body.inertia);
}

// 0x7d76b0
pub fn advance(state: State, substep: f32) State {
    var out = state;
    out.position += splat(substep) * state.velocity;
    const spin_squared = dot(state.angular_velocity, state.angular_velocity);
    if (spin_squared > 1e-34) {
        const rate = @sqrt(spin_squared);
        const turn = vec.rotation(state.angular_velocity * splat(1 / rate), rate * substep);
        for (&out.axes) |*axis| axis.* = toWorld(turn, axis.*);
    }
    return out;
}

pub fn pointVelocity(state: State, point: V3) V3 {
    return state.velocity + cross(state.angular_velocity, point - state.position);
}
