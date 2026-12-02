// One vertical degree of freedom per wheel: spring, dampers with force caps, bump stop, anti-roll bars,
// and the wheel kept on the ground. FH2 CalcWheelNormalForceTorque 0x82e29a90, AddSwayBarForceToWheels
// 0x82e29e90, KeepSingleTireOnCurrentSurface 0x82e28550, ClampSuspensionTravel 0x82e1e368.
const std = @import("std");
const vec = @import("../shared/vec.zig");
const body_model = @import("../shared/body.zig");

const V3 = vec.V3;
const splat = vec.splat;
const dot = vec.dot;
const cross = vec.cross;

pub const g = 9.80665;

pub const Wheel = struct {
    hub: V3, // body frame at ride height; the travel replaces y
    radius: f32,
    spring: f32, // N/m
    free_travel: f32, // m, travel where the spring force is 0
    bump: f32, // N s/m
    rebound: f32,
    bump_cap: f32, // N
    rebound_cap: f32,
    bump_stop: f32, // N/m past max_compress
    bump_stop_damping: f32,
    maximum_stretch: f32, // m, travel limits
    maximum_compress: f32,
    tyre_maximum_compress: f32, // m the tyre gives before the travel moves
    unsprung: f32, // kg
};

// the state of one wheel that the suspension reads and writes
pub const Travel = struct {
    y: f32, // body frame height of the hub: larger is more compressed
    velocity: f32, // world velocity of the wheel along the body up axis
    tyre: f32 = 0, // tyre compression, m
    distance_under: f32 = 0, // m past max_compress
    contact: bool = false,
    pseudo: bool = false, // within 2 cm above the ground: counts as contact, gives no wheel force
    normal: V3 = .{ 0, 1, 0 },
    sway_spring: f32 = 0,
    sway_damping: f32 = 0,
};

pub fn mount(wheel: Wheel, travel: Travel) V3 {
    return .{ wheel.hub[0], travel.y, wheel.hub[2] };
}

pub fn worldPoint(body: body_model.State, point: V3) V3 {
    return vec.toWorld(body.axes, point) + body.position;
}

// the hub's travel speed: the wheel's world speed along up minus the body's at the mount
pub fn relativeVel(body: body_model.State, wheel: Wheel, travel: Travel) f32 {
    const point = worldPoint(body, mount(wheel, travel));
    return travel.velocity - dot(body_model.pointVelocity(body, point), body.axes[1]);
}

fn damper(wheel: Wheel, velocity: f32) f32 {
    return (if (velocity < 0) wheel.rebound else wheel.bump) * velocity;
}

fn cap(wheel: Wheel, contact_force: f32) f32 {
    return std.math.clamp(contact_force, -wheel.rebound_cap, wheel.bump_cap);
}

pub const Normal = struct {
    load: f32, // N on the tyre
    force: V3, // on the body at the contact
    torque: V3,
    acceleration: f32, // wheel acceleration along up
};

pub fn normalForce(body: body_model.State, wheel: Wheel, travel: Travel) Normal {
    const up = body.axes[1];
    const spring = (travel.y - wheel.free_travel) * wheel.spring;
    const suspension = cap(wheel, damper(wheel, relativeVel(body, wheel, travel)));
    var result: Normal = .{ .load = 0, .force = splat(0), .torque = splat(0), .acceleration = 0 };
    var along: f32 = 0;
    if (travel.contact) {
        const centre = worldPoint(body, mount(wheel, travel));
        const ride = worldPoint(body, wheel.hub);
        const closing = -dot(body_model.pointVelocity(body, ride), travel.normal);
        var damping = damper(wheel, closing) + travel.sway_damping;
        var sum = spring + travel.sway_spring;
        if (travel.distance_under > 1e-4) {
            sum += wheel.bump_stop * travel.distance_under;
            damping += @max(closing, 0) * wheel.bump_stop_damping;
        }
        const contact_force = @max(cap(wheel, damping) + sum, 0);
        result.load = contact_force;
        result.force = travel.normal * splat(contact_force);
        result.torque = cross(centre - up * splat(wheel.radius) - body.position, result.force);
        if (!travel.pseudo) along = dot(result.force, up);
    }
    result.acceleration = (along - (suspension + travel.sway_spring + spring)) / wheel.unsprung - up[1] * g;
    return result;
}

pub const Bar = struct { stiffness: f32, damping: f32 }; // N/m, N s/m between the two wheels of an axle

// pair: left, right
pub fn swayBar(body: body_model.State, bar: Bar, wheels: [2]Wheel, travels: *[2]Travel) void {
    var velocities: [2]f32 = .{ 0, 0 };
    for (0..2) |wheel_index| if (travels[wheel_index].contact) {
        velocities[wheel_index] = dot(body_model.pointVelocity(body, worldPoint(body, wheels[wheel_index].hub)), body.axes[1]);
    };
    const spring = bar.stiffness * (travels[0].y - travels[1].y);
    const damping = -(bar.damping * (velocities[0] - velocities[1]));
    travels[0].sway_spring += spring;
    travels[1].sway_spring -= spring;
    travels[0].sway_damping += damping;
    travels[1].sway_damping -= damping;
}

// travel limits: the hub stops, and its speed into the stop goes
pub fn clampTravel(body: body_model.State, wheel: Wheel, travel: *Travel) void {
    if (travel.y < wheel.maximum_stretch + 1e-4) {
        travel.y = @max(travel.y, wheel.maximum_stretch);
        travel.velocity -= @min(relativeVel(body, wheel, travel.*), 0);
    } else if (travel.y > wheel.maximum_compress - 1e-4) {
        travel.y = @min(travel.y, wheel.maximum_compress);
        travel.velocity -= @max(relativeVel(body, wheel, travel.*), 0);
    }
}

// the ground below the hub along the body down axis
pub const Ground = struct { height: f32, normal: V3 }; // height: body frame y

// the tyre may not go into the ground: first the tyre compresses, then the travel moves, then the bump stop
pub fn keepOnGround(body: body_model.State, wheel: Wheel, travel: *Travel, ground: ?Ground) void {
    travel.distance_under = 0;
    travel.pseudo = false;
    const ground_below = ground orelse {
        travel.contact = false;
        return;
    };
    const under = ground_below.height + wheel.radius - travel.tyre - travel.y; // > 0: the tyre is in the ground
    if (under < -0.02) {
        travel.contact = false;
        return;
    }
    travel.contact = true;
    travel.pseudo = under < -0.005;
    travel.normal = ground_below.normal;
    if (under > 0) travel.tyre += under;
    if (travel.tyre > wheel.tyre_maximum_compress) {
        travel.y += travel.tyre - wheel.tyre_maximum_compress;
        travel.tyre = wheel.tyre_maximum_compress;
        if (travel.y > wheel.maximum_compress) {
            travel.distance_under = travel.y - wheel.maximum_compress;
            travel.y = wheel.maximum_compress;
        }
        // the wheel may run into the ground at 0.5 m/s at most
        const into = dot(wheelVelocity(body, wheel, travel.*), ground_below.normal);
        if (into < -0.5) travel.velocity -= (into + 0.5) / @max(dot(ground_below.normal, body.axes[1]), 0.3);
    }
}

pub fn wheelVelocity(body: body_model.State, wheel: Wheel, travel: Travel) V3 {
    return body_model.pointVelocity(body, worldPoint(body, mount(wheel, travel))) + body.axes[1] * splat(relativeVel(body, wheel, travel));
}
