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
    pos: V3,
    axes: [3]V3, // body axes in world (D3 matrix rows): right, up, forward
    vel: V3,
    angvel: V3, // world frame
};

// 0x7e9e00 and caller
pub fn applyImpulse(state: *State, body: Body, impulse: V3, arm: V3) void {
    state.vel += splat(1 / body.mass) * impulse;
    state.angvel += toWorld(state.axes, toBody(state.axes, cross(arm, impulse)) / body.inertia);
}

// 0x7d76b0
pub fn advance(state: State, substep: f32) State {
    var out = state;
    out.pos += splat(substep) * state.vel;
    const spin_squared = dot(state.angvel, state.angvel);
    if (spin_squared > 1e-34) {
        const rate = @sqrt(spin_squared);
        const turn = vec.rotation(state.angvel * splat(1 / rate), rate * substep);
        for (&out.axes) |*axis| axis.* = toWorld(turn, axis.*);
    }
    return out;
}

pub fn pointVelocity(state: State, point: V3) V3 {
    return state.vel + cross(state.angvel, point - state.pos);
}
