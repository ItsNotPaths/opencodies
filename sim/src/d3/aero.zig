const body = @import("../shared/body.zig");
const vec = @import("../shared/vec.zig");
const car_model = @import("car.zig");
const Car = @import("../car.zig").Car;
const Wheel = @import("force.zig").Wheel;

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;

// 0x7ec260: gravity, drag, rolling resistance, downforce; each line sees the one before
pub fn apply(car: Car, state: *body.State, wheels: [4]Wheel, dt: f32) void {
    const left, const forward, const up = .{ state.axes[0], -state.axes[1], state.axes[2] };
    var velocity = state.velocity;
    velocity[2] += -9.81 * dt;
    velocity = drag(velocity, left, car.drag.?[0], car.mass, dt);
    velocity = drag(velocity, up, car.drag.?[1], car.mass, dt);
    const forward_speed = dot(velocity, forward);
    const air = @abs(forward_speed) * car.drag.?[2] * forward_speed;
    const roll = rolling(car, wheels) * (car.mass * 3);
    velocity += forward * splat(-((if (forward_speed > 0) air + roll else air - roll) * dt / car.mass));
    state.velocity = velocity;
    downforce(car, state, wheels, dt);
}

fn drag(velocity: V3, axis: V3, coefficient: f32, mass: f32, dt: f32) V3 {
    const axis_speed = dot(velocity, axis);
    return velocity + axis * splat(-(@abs(axis_speed) * coefficient * dt * axis_speed / mass));
}

fn rolling(car: Car, wheels: [4]Wheel) f32 {
    var sum: f32 = 0;
    for (wheels, car.wheels) |wheel, fitted| {
        if (wheel.contact) sum += fitted.tyre.circle.rolling / wheels.len;
    }
    return sum;
}

// at the pressure point on the body's forward axis; directionality 0
fn downforce(car: Car, state: *body.State, wheels: [4]Wheel, dt: f32) void {
    const forward_axis, const up = .{ -state.axes[1], state.axes[2] };
    const velocity = state.velocity;
    const speed = vec.length(velocity);
    const forward = dot(if (speed > 1e-4) velocity * splat(1 / speed) else velocity, forward_axis) * speed;
    if (forward <= 0) return;
    const impulse = up * splat(-(car.aerodynamics.point.downforce * forward * forward) * dt);
    body.applyImpulse(state, car.rigid(), impulse, forward_axis * splat(car_model.pressureForward(car, pressurePoint(car, wheels, velocity))));
}

fn pressurePoint(car: Car, wheels: [4]Wheel, velocity: V3) f32 {
    const point = car.aerodynamics.point;
    const falling, const rising = point.pressure_point_air;
    for (wheels) |wheel| if (!wheel.contact) return if (velocity[2] > 0) rising else falling;
    return point.pressure_point;
}
