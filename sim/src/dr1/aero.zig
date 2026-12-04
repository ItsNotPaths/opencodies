// Car::updateAerodynamics: drag on three body axes, rolling resistance and downforce, as forces on the body
const body_model = @import("body.zig");
const math = @import("math.zig");

const V4 = body_model.V4;

// setup+0x14.. and the car fields the aero reads
pub const Aero = extern struct {
    side_drag: f32, // setup+0x14
    vertical_drag: f32, // +0x18
    forward_drag: f32, // +0x1c fAirResistanceZ
    reverse_drag: f32, // +0x20 fAirResistanceNegativeZ
    centre_x: f32, // +0x24 where the side drag acts, 0 rear axle .. 1 front axle
    centre_y: f32, // +0x28 the vertical drag
    downforce_central: [2]f32, // +0x34, +0x38: forward, reverse (the Pikes Peak model)
    downforce: [3][2]f32, // body, front, rear; forward +0x3c +0x44 +0x4c, reverse +0x40 +0x48 +0x50
    wing_drag: [4]f32, // body forward +0x54, body reverse +0x58, front +0x60, rear +0x68: the forward drag blend by wing damage
    pressure_centre: f32, // +0x48c fCentreOfDownforcePressure
    pressure_centre_air: f32, // +0x490
    legacy_rolling: bool, // +0x148 m_useLegacyRollingResistance
    legacy_downforce: bool, // +0x149 m_useLegacyDownforce
    pikes_peak: bool, // +0x14a: the new downforce scales with speed squared

    drag_scale: f32, // car+0x6644 fAirResistanceZMultiplier
    wing_effect: [2]f32, // car+0x11efc front, +0x11f00 rear: damage
    wheels: u32, // car+0x6de0 m_wheelsNum
    wheels_on_ground: u32, // T+0x838
    legacy_downforce_central: f32, // car+0x8230
    legacy_centre: [2]f32, // car+0x8244: on the ground, in the air
    speed: f32, // car+0x8264
    axle_forward: [2]f32, // front (wheel 2) and rear (wheel 0): restPosition.z, forward (-y)
    altitude: f32, // car+0x1074, the mid frame height
    sea_level_raw: u64, // Engine::s_seaLevel at 0x338a8b0
    rolling: [4]f32, // per wheel: the tyre record's rolling resistance (0 without one)
    load: [4]f32, // Wheel+0x3a0
    contact: [4]bool, // Wheel+0xf0 not null
};

fn splat(value: f32) V4 {
    return @splat(value);
}

// a body point forward along the body: its terms in the game's row order (left, up, forward, position), summed in an
// order per call site, as the game's matrix products
fn at(body: body_model.RigidBody, forward: f32) [4]V4 {
    return .{ splat(0) * @as(V4, body.rows[0]), splat(0) * @as(V4, body.rows[2]), splat(forward) * -@as(V4, body.rows[1]), splat(1) * @as(V4, body.rows[3]) };
}

// the air density relative to sea level, as the aero and the engine read it; sea_level_raw: Engine::s_seaLevel,
// obfuscated
pub fn airDensity(altitude: f32, sea_level_raw: u64) f32 {
    const sea: f32 = @as(f32, @floatFromInt(@as(i64, @bitCast(sea_level_raw *% 0x887e527813a1713d)))) * 0.001;
    const height = altitude - sea;
    return math.exp((if (0 > height) @as(f32, -0.0) else -height) / 7000);
}

// 0xf53490
pub fn update(aero: Aero, body: *body_model.RigidBody) void {
    const density = airDensity(aero.altitude, aero.sea_level_raw);
    const velocity: V4 = body.velocity;
    const side_row: V4 = body.rows[0];
    const up_row: V4 = body.rows[2];
    const forward_row = -@as(V4, body.rows[1]);
    const position: V4 = body.rows[3];
    const side = body_model.dot4(side_row, velocity);
    const up = body_model.dot4(up_row, velocity);
    const forward = body_model.dot4(forward_row, velocity);
    const side_force = aero.side_drag * density * side * @abs(side);
    const vertical_force = aero.vertical_drag * density * up * @abs(up);
    const reverse = 0 > forward;
    var drag = if (reverse) aero.reverse_drag else aero.forward_drag;
    if (!aero.legacy_downforce) {
        const body_drag = if (reverse) aero.wing_drag[1] else aero.wing_drag[0];
        const front = aero.wing_drag[2];
        const rear = aero.wing_drag[3];
        drag = drag * (((aero.wing_effect[0] * front + body_drag) + aero.wing_effect[1] * rear) / ((body_drag + front) + rear));
    }
    const forward_force = @abs(forward) * (drag * density * forward) * aero.drag_scale;
    var rolling_force = rolling(aero, body.mass);
    if (!(forward >= 0)) rolling_force = -rolling_force;
    const total_force = rolling_force + forward_force;

    const front_axle, const rear_axle = aero.axle_forward;
    const wheelbase = front_axle - rear_axle;
    const side_point = at(body.*, aero.centre_x * wheelbase + rear_axle);
    const vertical_point = at(body.*, aero.centre_y * wheelbase + rear_axle);
    body_model.applyForce(body, splat(side_force) * (splat(0) - side_row), ((side_point[3] + side_point[1]) + (side_point[0] + side_point[2])) - position);
    body_model.applyForce(body, (splat(0) - up_row) * splat(vertical_force), ((vertical_point[2] + vertical_point[0]) + (vertical_point[3] + vertical_point[1])) - position);
    body.force = (splat(0) - forward_row) * splat(total_force) + @as(V4, body.force);

    if (!(aero.speed > 1)) return;
    const forward_ratio = forward / aero.speed;
    if (!aero.legacy_downforce) {
        const coefficients = if (0 > forward_ratio) [3]f32{ aero.downforce[0][1], aero.downforce[1][1], aero.downforce[2][1] } else [3]f32{ aero.downforce[0][0], aero.downforce[1][0], aero.downforce[2][0] };
        const front_point = at(body.*, front_axle);
        const centre_point = at(body.*, wheelbase * aero.pressure_centre + rear_axle);
        const rear_point = at(body.*, rear_axle);
        var direction = up_row;
        if (aero.pikes_peak) {
            const central = if (0 > forward_ratio) aero.downforce_central[1] else aero.downforce_central[0];
            direction = splat(forward * (-central * forward)) * up_row;
        }
        body_model.applyForce(body, splat(aero.wing_effect[0]) * (splat(coefficients[1]) * direction), ((front_point[2] + front_point[0]) + (front_point[1] + front_point[3])) - position);
        body_model.applyForce(body, splat(coefficients[0]) * direction, ((centre_point[0] + centre_point[2]) + (centre_point[3] + centre_point[1])) - position);
        body_model.applyForce(body, direction * splat(coefficients[2]) * splat(aero.wing_effect[1]), ((rear_point[1] + rear_point[3]) + (rear_point[2] + rear_point[0])) - position);
        return;
    }
    if (!(forward_ratio > 0)) return;
    const along_speed = forward_ratio * aero.speed;
    const centre = if (aero.wheels > aero.wheels_on_ground) (if (0 < up) aero.pressure_centre_air else aero.legacy_centre[1]) else aero.legacy_centre[0];
    const point = at(body.*, wheelbase * centre + rear_axle);
    const force_scale = along_speed * (-density * aero.legacy_downforce_central * along_speed);
    body_model.applyForce(body, up_row * splat(force_scale), ((point[2] + point[0]) + (point[3] + point[1])) - position);
}

// the mean rolling resistance of the wheels by load (0 wheels: 0/0), or the legacy 0.07 per touching wheel
fn rolling(aero: Aero, mass: f32) f32 {
    const wheel_count = aero.wheels;
    if (aero.legacy_rolling) {
        var sum: f32 = 0;
        for (0..@min(wheel_count, 4)) |wheel_index| {
            if (aero.contact[wheel_index]) sum = sum + 0.07 / @as(f32, @floatFromInt(wheel_count));
        }
        return sum * (3 * mass);
    }
    var mean: f32 = undefined;
    if (wheel_count == 0) {
        const zero: f32 = 0;
        mean = zero / zero;
    } else {
        var sum: f32 = undefined;
        for (0..@min(wheel_count, 4)) |wheel_index| {
            const wheel_load = aero.load[wheel_index];
            const weight: f32 = if (wheel_load > 1) 1 else if (0 < wheel_load) wheel_load else 0;
            const term = weight * aero.rolling[wheel_index];
            sum = if (wheel_index == 0) term + 0 else sum + term;
        }
        mean = sum / @as(f32, @floatFromInt(wheel_count));
    }
    return 9.81 * mass * mean;
}
