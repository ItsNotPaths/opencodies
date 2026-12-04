// Wheel (W = car+0x7100 + 0x440 i) updates of Car::updateAll outside the suspension substeps: the low-speed
// patch point, tyre wear, dirt and temperature, and the grip those leave
const body = @import("body.zig");
const math = @import("math.zig");
const suspension = @import("suspension.zig");

const V4 = body.V4;
const dot4 = body.dot4;
const Wheel = suspension.Wheel;

fn splat(value: f32) V4 {
    return @splat(value);
}

// CarSolverEnvironment (car+0x210 -> CarJob's stack): the wheel axes and hub offsets for this frame
pub const Solver = extern struct {
    forward: [4][4]f32,
    right: [4][4]f32,
    relative_position: [4][4]f32, // the hub from the body position, world axes
};

// 0xee39b0 Car::updatePreCalculateValues: the first wheels.len entries
pub fn precalculate(solver: *Solver, wheels: []const Wheel, rows: [4][4]f32) void {
    const left_row: V4 = rows[0];
    const forward_row = -@as(V4, rows[1]);
    for (wheels, 0..) |wheel, wheel_index| {
        const rest = wheel.rest_position;
        solver.relative_position[wheel_index] = body.transform(rows, .{ rest[0], rest[1], (rest[2] + wheel.height) - wheel.radius, 0 });
        const direction_forward, const direction_x = wheel.direction;
        solver.forward[wheel_index] = splat(direction_x) * left_row + splat(direction_forward) * forward_row;
        solver.right[wheel_index] = forward_row * splat(-direction_x) + left_row * splat(direction_forward);
    }
}

// 0xf3c030 Wheel::updatePatchPoints: the patch point rolls with the wheel and is held within 5 mm of the hub's
// ground point; the offset becomes the carcass deflection, the pull back its clamp rate. wheel_index: m_index
pub fn patchPoints(wheel: *Wheel, solver: Solver, wheel_index: usize, position: V4, dt: f32) void {
    const forward: V4 = solver.forward[wheel_index];
    const right: V4 = solver.right[wheel_index];
    wheel.patch_point = ((splat(wheel.rotation_rate) * forward) * splat(wheel.radius)) * splat(dt) + @as(V4, wheel.patch_point);
    const centre = @as(V4, solver.relative_position[wheel_index]) + position;
    const offset = @as(V4, wheel.patch_point) - centre;
    var along = dot4(forward, offset);
    var across = dot4(right, offset);
    const distance_squared = along * along + across * across;
    var pull: [2]f32 = .{ 0, 0 };
    if (distance_squared > 2.5e-5) {
        const scale = 0.005 / @sqrt(distance_squared);
        pull = .{ (scale - 1) * across, (scale - 1) * along };
        along = along * scale;
        across = across * scale;
        wheel.patch_point = (forward * splat(wheel.patch_offset[1]) + right * splat(wheel.patch_offset[0])) + centre;
    }
    wheel.patch_offset = .{ across, along };
    wheel.patch_offset_clamp_rate = if (dt > 0) .{ pull[0] / dt, pull[1] / dt } else .{ 0, 0 };
}

// setup+0x4b0.. the tread temperature model
pub const Heat = extern struct {
    patch_shape: [2]f32, // front, rear: how the heat favours the middle
    spread_rate: f32, // between the zones
    road_rate: f32, // toward the ambient
    work_rate: f32, // per unit force
    roll_rate: f32, // per unit rolling
    ambient: f32, // setup+0x230
};

// 0xf3b8a0 Wheel::updateTemperature: heat from the tyre force and rolling, split over three zones by the camber
// against the ground, then each zone toward the ambient and its neighbour. rows: the car body
pub fn temperature(wheel: *Wheel, heat_model: Heat, rows: [4][4]f32, dt: f32) void {
    const roll = @abs(wheel.rotation_rate) * wheel.upward_force[1] * heat_model.roll_rate;
    const longitudinal, const lateral = .{ wheel.generated_force[0], wheel.generated_force[1] };
    const force = @sqrt(lateral * lateral + longitudinal * longitudinal);
    const limit = wheel.upward_force[1] * 8;
    const work = if (force > limit) limit else if (0 < force) force else 0;
    const heat = work * heat_model.work_rate + roll;
    const shape = if (0 > wheel.rest_position[1]) heat_model.patch_shape[0] else heat_model.patch_shape[1]; // a front wheel
    const side: f32 = if (0 > wheel.rest_position[0]) -1 else 1;
    const sine, const cosine = .{ math.sin(wheel.camber), math.cos(wheel.camber) };
    const axle = (splat(side) * @as(V4, rows[2])) * splat(sine) + splat(cosine) * @as(V4, rows[0]);
    const tilt = side * dot4(axle, wheel.surface_normal);
    const inner = (0.5 * shape + 1) - tilt;
    const outer = (0.5 * shape + 1) + tilt;
    const zones = wheel.temperature;
    const inner_heated = zones[0] + inner * heat * dt;
    const inner_cooled = (heat_model.ambient - inner_heated) * heat_model.road_rate * dt + inner_heated;
    const inner_final = (zones[1] - inner_cooled) * heat_model.spread_rate * dt + inner_cooled;
    const middle_heated = zones[1] + (1 - shape) * heat * dt;
    const middle_cooled = (heat_model.ambient - middle_heated) * heat_model.road_rate * dt + middle_heated;
    const outer_cooled = (heat_model.ambient - (zones[2] + heat * outer * dt)) * heat_model.road_rate * dt + (zones[2] + heat * outer * dt);
    const middle_mixed = (inner_final - middle_cooled) * heat_model.spread_rate * dt + middle_cooled;
    const middle_final = (zones[2] - middle_mixed) * heat_model.spread_rate * dt + middle_mixed;
    wheel.temperature = .{ inner_final, middle_final, (middle_final - outer_cooled) * heat_model.spread_rate * dt + outer_cooled };
}

// WearAndTearTemplate (car+0x11e98)
pub const Wear = extern struct {
    horizontal_force: f32, // rate per unit long + lat force
    load: f32, // per unit vertical force
    skid: f32, // per unit skidding
    wheel_spin: f32, // m_rateBlatentWheelSpin
    wheel_spin_speed: f32, // the tread past the car speed by this spins
    grip_loss: f32,
    minimum_wear: f32, // m_minimumWearToFeelEffect
    full_wear: f32,
};

// the contact surface's part in the wear (SurfaceSpec +0xb4, +0xb8)
pub const Contact = struct { wear_multiple: f32, dirt_buildup: bool };

// 0xf3bc20 Wheel::updateSuspensionNew: off the ground only the air time; on it the tyre picks up or sheds dirt,
// wears (wear_rate 0: not at all) and heats. True when the wheel lands after more than half a second in the air
pub fn suspensionNew(wheel: *Wheel, contact: ?Contact, wear: Wear, speed: f32, heat_model: Heat, rows: [4][4]f32, dt: f32, wear_rate: f32) bool {
    const surface = contact orelse {
        wheel.time_in_air = dt + wheel.time_in_air;
        return false;
    };
    const landed = wheel.time_in_air > 0.5;
    wheel.time_in_air = 0;
    const spin = @abs(wheel.rotation_rate);
    if (!surface.dirt_buildup) {
        const ratio = spin / 24;
        const rate: f32 = if (ratio > 1) 0.25 else if (ratio > 0) 0.25 * ratio else 0;
        const dirt = wheel.dirt - rate * dt;
        wheel.dirt = if (0 < dirt) dirt else 0;
    } else {
        const ratio = spin / 12;
        const rate: f32 = if (ratio > 1) 2 else if (ratio > 0) ratio + ratio else 0;
        const dirt = rate * dt + wheel.dirt;
        wheel.dirt = if (dirt < 1) dirt else 1;
    }
    if (wear_rate != 0) {
        var sum: f32 = 0;
        if (speed >= 1) {
            const horizontal = wear.horizontal_force * @abs(@abs(wheel.generated_force[0]) + @abs(wheel.generated_force[1]));
            sum = if (horizontal > 1) 1 else if (0 < horizontal) horizontal else 0;
            const vertical = @abs(wheel.generated_force[2]) * wear.load;
            sum = sum + (if (vertical > 1) 1 else if (vertical > 0) vertical else 0);
        }
        const skid_input = wear.skid * wheel.skidding[2];
        const skid: f32 = if (skid_input > 1) 1 else if (0 < skid_input) skid_input else 0;
        sum = (sum + skid) / 3;
        if (wheel.rotation_rate * wheel.radius > speed + wear.wheel_spin_speed) sum = sum + wear.wheel_spin / wear_rate;
        const worn = wear_rate * sum * surface.wear_multiple * dt + wheel.wear;
        wheel.wear = if (worn > 1) 1 else math.maxss(worn, 0);
    }
    temperature(wheel, heat_model, rows, dt);
    return landed;
}

// SimulationSettings (car+0xe70) flags
pub const settings_temperature: u32 = 4;
pub const settings_dirt: u32 = 8;
pub const settings_wear: u32 = 2;
const best_temperature: f32 = 383.15; // .data 0x32ec474, a tweak

// in Car::updateSuspensionAndIntegration: the external grip multiple (Tw+0x98) left by wear, and by temperature,
// dirt and a burst tyre when the settings say so
pub fn externalGrip(wheel: Wheel, wear: Wear, settings: u32, burst: bool) f32 {
    const wear_ratio = (wheel.wear - wear.minimum_wear) / (wear.full_wear - wear.minimum_wear);
    const felt = if (wear_ratio > 1) 1 else math.maxss(wear_ratio, 0);
    var grip = 1 - wheel.wear * wear.grip_loss * felt;
    if (settings & settings_temperature != 0) {
        const deviation = @abs(((wheel.temperature[0] + wheel.temperature[1]) + wheel.temperature[2]) * 0.3333 - best_temperature) / 80;
        grip = grip * (if (deviation > 1) 0.65 else if (deviation > 0) 1 - deviation * 0.35 else 1);
    }
    if (settings & settings_dirt != 0) grip = grip * (1 - 0.5 * wheel.dirt);
    if (burst) grip = grip * (1 - wheel.burst_grip);
    return grip;
}

// 0xefca00 Car::updateBrakeTemperatures: a braked disc on a turning wheel heats toward 923.15 K by its share of the
// car's weight, from 2 m/s on in full from 4 m/s; else it cools toward 293.15 K
pub fn brakeTemperatures(wheels: []Wheel, inverse_mass: f32, speed: f32, brake: f32, dt: f32) void {
    const share_scale = 0.6795786 * inverse_mass;
    const speed_input = (speed - 2) * 0.5;
    const by_speed: f32 = if (!(speed_input > 0)) 0 else if (speed_input > 1) 1 else speed_input;
    for (wheels) |*wheel| {
        const share = share_scale * wheel.upward_force[0];
        const heat = (if (share > 1) 1 else if (0 < share) share else 0) * brake * by_speed;
        const previous = wheel.brake_temperature;
        wheel.brake_temperature = if (heat > 0 and @abs(wheel.rotation_rate) > 1e-6)
            923.15 - (1 - heat * dt * 0.7) * ((923.15 - previous) / 630) * 630
        else
            (1 - 0.333 * dt) * ((previous - 293.15) / 630) * 630 + 293.15;
    }
}
