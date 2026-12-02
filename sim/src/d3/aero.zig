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
    const axes = state.axes;
    var velocity = state.velocity;
    velocity[1] += -9.81 * dt;
    velocity = drag(velocity, axes[0], car.drag.?[0], car.mass, dt);
    velocity = drag(velocity, axes[1], car.drag.?[1], car.mass, dt);
    const forward_speed = dot(velocity, axes[2]);
    const air = @abs(forward_speed) * car.drag.?[2] * forward_speed;
    const roll = rolling(car, wheels) * (car.mass * 3);
    velocity += axes[2] * splat(-((if (forward_speed > 0) air + roll else air - roll) * dt / car.mass));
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

// at the pressure point on the body z axis; directionality 0
fn downforce(car: Car, state: *body.State, wheels: [4]Wheel, dt: f32) void {
    const velocity = state.velocity;
    const speed = vec.length(velocity);
    const forward = dot(if (speed > 1e-4) velocity * splat(1 / speed) else velocity, state.axes[2]) * speed;
    if (forward <= 0) return;
    const impulse = state.axes[1] * splat(-(car.aerodynamics.point.downforce * forward * forward) * dt);
    body.applyImpulse(state, car.rigid(), impulse, state.axes[2] * splat(car_model.pressureZ(car, pressurePoint(car, wheels, velocity))));
}

fn pressurePoint(car: Car, wheels: [4]Wheel, velocity: V3) f32 {
    const point = car.aerodynamics.point;
    const falling, const rising = point.pressure_point_air;
    for (wheels) |wheel| if (!wheel.contact) return if (velocity[1] > 0) rising else falling;
    return point.pressure_point;
}
