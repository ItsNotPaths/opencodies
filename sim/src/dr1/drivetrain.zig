// the drivetrain (DriveTrainIntegrator, *(T+0x840)): a fixed tree of components that pull the state of what
// is below them and push torque down. engine -> clutch -> gearbox -> centre diff -> front diff -> brakes FL FR
// -> wheels, and centre diff -> rear clutch -> rear diff -> brakes RL RR -> wheels
const body = @import("body.zig");
const math = @import("math.zig");

// drivetrain::State: what a branch looks like from above
pub const State = extern struct { torque: f32 = 0, angular_velocity: f32 = 0, inertia: f32 = 1, ignore: bool = false }; // ignore: takes no torque

pub const Clutch = extern struct {
    friction: f32, // m_friction: torque at full load
    load: f32, // engagement 0..1
    damage_scale: f32,
    power_dissipated: f32,
    applied: f32, // m_appliedClutchTorque
};

pub const Gear = extern struct { ratio: f32, angular_velocity_at_input: f32 };

pub const Brake = extern struct { maximum_torque: f32, damage_torque: f32, applied: f32 };

pub const Wheel = extern struct {
    road_torque: f32,
    driving_torque: f32,
    state: State,
};

// one half of a compound diff: a LimitedSlipClutch, or a ViscousBrake in a viscous diff
pub const Part = extern struct {
    maximum_torque: f32, // LimitedSlipClutch; ViscousBrake: viscosity
    target_velocity: f32,
    applied: f32,
    factor: f32, // ViscousBrake only
    plus: f32, // ViscousBrake +0x24: in.torque + applied
};

pub const Kind = enum(u32) { open, limited_slip, viscous, crown, one_way_front, one_way_rear, disconnected };

pub const Diff = extern struct {
    kind: Kind,
    bias: f32, // the (inner) OpenDifferential m_torqueBias: the share of torque to output 0
    driving_bias: f32, // LSD torque bias ratios
    braking_bias: f32,
    preload: f32,
    override: f32, // LSD/crown clutchOverride: 0 while the handbrake opens it
    viscosity: f32, // viscous
    clutch_torque: f32, // crown
    clutch_bias: f32,
    parts: [2]Part,
};

pub const Drivetrain = extern struct {
    engine: State, // m_state
    engine_inertia: f32,
    revolution_limit: f32,
    has_wobbled: bool,
    random: Mt19937,
    clutch: Clutch,
    gearbox: Gear,
    rear_clutch: Gear,
    centre: Diff,
    front: Diff,
    rear: Diff,
    brakes: [4]Brake, // FL FR RL RR
    wheels: [4]Wheel, // FL FR RL RR
};

pub const Mt19937 = extern struct { words: [624]u32, index: u32 };

// where a component's output goes
const Out = union(enum) { gearbox, centre, rear_clutch, axle: *Diff, part: struct { differential: *Diff, index: u1 }, brake: u2, wheel: u2 };

const Tree = struct {
    drivetrain: *Drivetrain,
    substep: f32,

    fn outputs(tree: Tree, diff: *const Diff) [2]Out {
        if (diff == &tree.drivetrain.centre) return .{ .{ .axle = &tree.drivetrain.front }, .rear_clutch };
        return if (diff == &tree.drivetrain.front) .{ .{ .brake = 0 }, .{ .brake = 1 } } else .{ .{ .brake = 2 }, .{ .brake = 3 } };
    }

    fn pull(tree: Tree, output: Out) State {
        return switch (output) {
            .wheel => |index| .{ .torque = tree.drivetrain.wheels[index].road_torque, .angular_velocity = tree.drivetrain.wheels[index].state.angular_velocity, .inertia = tree.drivetrain.wheels[index].state.inertia, .ignore = false },
            .brake => |index| brakePull(tree, index),
            .gearbox => gearPull(tree, tree.drivetrain.gearbox, .centre),
            .rear_clutch => gearPull(tree, tree.drivetrain.rear_clutch, .{ .axle = &tree.drivetrain.rear }),
            .centre => diffPull(tree, &tree.drivetrain.centre),
            .axle => |diff| diffPull(tree, diff),
            .part => |part| tree.pull(tree.outputs(part.differential)[part.index]),
        };
    }

    fn push(tree: Tree, output: Out, input: State) State {
        return switch (output) {
            .wheel => |index| pushed: {
                const wheel = &tree.drivetrain.wheels[index];
                wheel.driving_torque = input.torque;
                break :pushed .{ .torque = input.torque + wheel.road_torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore };
            },
            .brake => |index| brakePush(tree, index, input),
            .gearbox => gearPush(tree, &tree.drivetrain.gearbox, .centre, input),
            .rear_clutch => gearPush(tree, &tree.drivetrain.rear_clutch, .{ .axle = &tree.drivetrain.rear }, input),
            .centre => diffPush(tree, &tree.drivetrain.centre, input),
            .axle => |diff| diffPush(tree, diff, input),
            .part => |part| partPush(tree, part.differential, part.index, input),
        };
    }
};

// drivetrain::Brake: stops the wheel within max + damage torque; the pull counts the road torque twice
fn brakePull(tree: Tree, brake_index: u2) State {
    const brake = tree.drivetrain.brakes[brake_index];
    const wheel_state = tree.pull(.{ .wheel = brake_index });
    const stop = ((-wheel_state.inertia * wheel_state.angular_velocity) / tree.substep - wheel_state.torque) - wheel_state.torque;
    const applied = clampSym(stop, brake.maximum_torque + brake.damage_torque);
    return .{ .torque = wheel_state.torque + applied, .angular_velocity = wheel_state.angular_velocity, .inertia = wheel_state.inertia, .ignore = wheel_state.ignore };
}

fn brakePush(tree: Tree, brake_index: u2, input: State) State {
    const brake = &tree.drivetrain.brakes[brake_index];
    const wheel_state = tree.pull(.{ .wheel = brake_index });
    const applied = clampSym((-wheel_state.inertia * wheel_state.angular_velocity) / tree.substep - wheel_state.torque, brake.maximum_torque + brake.damage_torque);
    brake.applied = applied;
    return tree.push(.{ .wheel = brake_index }, .{ .torque = applied + input.torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore });
}

// the value limited to +-limit the way the clutches clamp: NaN limit or value gives the limit
fn clampSym(value: f32, limit: f32) f32 {
    if (value > 0) return math.minss(value, limit);
    return math.maxss(value, limit * (if (value < 0) @as(f32, -1) else 0));
}

fn gearPull(tree: Tree, gear: Gear, output: Out) State {
    const below = tree.pull(output);
    if (gear.ratio == 0) return .{ .ignore = true };
    return .{ .torque = below.torque / gear.ratio, .angular_velocity = below.angular_velocity * gear.ratio, .inertia = below.inertia / (gear.ratio * gear.ratio), .ignore = below.ignore };
}

fn gearPush(tree: Tree, gear: *Gear, output: Out, input: State) State {
    gear.angular_velocity_at_input = input.angular_velocity;
    const ratio = gear.ratio;
    if (ratio == 0) {
        _ = tree.push(output, .{});
        return .{ .ignore = true };
    }
    const pushed = tree.push(output, .{ .torque = input.torque * ratio, .angular_velocity = input.angular_velocity / ratio, .inertia = ratio * ratio * input.inertia, .ignore = input.ignore });
    const back: State = .{ .torque = pushed.torque / gear.ratio, .angular_velocity = pushed.angular_velocity * gear.ratio, .inertia = pushed.inertia / (gear.ratio * gear.ratio), .ignore = pushed.ignore };
    gear.angular_velocity_at_input = tree.pull(output).angular_velocity * gear.ratio;
    return back;
}

// OpenDifferential::combine
fn combine(first: State, second: State) State {
    if (first.ignore) return if (second.ignore) .{ .ignore = true } else second;
    if (second.ignore) return first;
    return .{ .torque = second.torque + first.torque, .angular_velocity = (first.angular_velocity + second.angular_velocity) * 0.5, .inertia = second.inertia + first.inertia, .ignore = false };
}

fn diffPull(tree: Tree, diff: *Diff) State {
    const outputs = tree.outputs(diff);
    return switch (diff.kind) {
        .disconnected => .{},
        .one_way_front => tree.pull(outputs[0]),
        .one_way_rear => tree.pull(outputs[1]),
        else => combine(tree.pull(outputs[0]), tree.pull(outputs[1])),
    };
}

// the inner OpenDifferential: splits by the torque bias, into the parts of a compound diff or the outputs
fn openPush(tree: Tree, diff: *Diff, children: [2]Out, input: State) State {
    const bias = diff.bias;
    const first = tree.push(children[0], .{ .torque = bias * input.torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia * bias, .ignore = input.ignore });
    const remainder = 1 - bias;
    const second = tree.push(children[1], .{ .torque = remainder * input.torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia * remainder, .ignore = input.ignore });
    return combine(first, second);
}

fn parts(diff: *Diff) [2]Out {
    return .{ .{ .part = .{ .differential = diff, .index = 0 } }, .{ .part = .{ .differential = diff, .index = 1 } } };
}

// the speed the joined branch reaches this substep, 0 if it would pass zero
fn reach(state: State, in_torque: f32, substep: f32) f32 {
    const speed = (state.torque + in_torque) * substep / state.inertia + state.angular_velocity;
    return if (!(state.angular_velocity * speed < 0)) speed else 0;
}

fn diffPush(tree: Tree, diff: *Diff, input: State) State {
    const outputs = tree.outputs(diff);
    switch (diff.kind) {
        .open => return openPush(tree, diff, outputs, input),
        .disconnected => {
            var first = tree.pull(outputs[0]);
            var second = tree.pull(outputs[1]);
            first.torque = 0;
            second.torque = 0;
            _ = tree.push(outputs[0], first);
            _ = tree.push(outputs[1], second);
            return .{};
        },
        .one_way_front, .one_way_rear => {
            var first = tree.pull(outputs[0]);
            var second = tree.pull(outputs[1]);
            const front = diff.kind == .one_way_front;
            first.torque = if (front) input.torque else 0;
            second.torque = if (front) 0 else input.torque;
            if (front) {
                _ = tree.push(outputs[1], second);
                return tree.push(outputs[0], first);
            }
            _ = tree.push(outputs[0], first);
            return tree.push(outputs[1], second);
        },
        .limited_slip => {
            const first_state = tree.pull(outputs[0]);
            const second_state = tree.pull(outputs[1]);
            if (first_state.ignore or second_state.ignore) {
                diff.parts[0].maximum_torque = 0;
                diff.parts[1].maximum_torque = 0;
            } else {
                const slip_torque = input.torque - (first_state.torque + second_state.torque);
                const locking = biasToLocking(if (slip_torque > 0) diff.driving_bias else diff.braking_bias);
                const limit = diff.override * (@abs(diff.preload) + @abs(slip_torque * locking));
                const joined = combine(first_state, second_state);
                diff.parts[0].maximum_torque = limit * 0.5;
                diff.parts[1].maximum_torque = limit * 0.5;
                const speed = reach(joined, input.torque, tree.substep);
                diff.parts[0].target_velocity = speed;
                diff.parts[1].target_velocity = speed;
            }
            return openPush(tree, diff, parts(diff), input);
        },
        .viscous => {
            const first_state = tree.pull(outputs[0]);
            const second_state = tree.pull(outputs[1]);
            const speed = reach(combine(first_state, second_state), input.torque, tree.substep);
            for (&diff.parts) |*part| {
                part.target_velocity = speed;
                part.factor = if (first_state.ignore or second_state.ignore) 0 else 1;
            }
            return openPush(tree, diff, parts(diff), input);
        },
        .crown => {
            const first_state = tree.pull(outputs[0]);
            const second_state = tree.pull(outputs[1]);
            const second: f32, const clutch_rest: f32 = if (diff.clutch_bias > 1) .{ 1, 0 } else if (diff.clutch_bias > 0) .{ diff.clutch_bias, 1 - diff.clutch_bias } else .{ 0, 1 };
            diff.clutch_bias = second;
            diff.clutch_torque = if (!(diff.clutch_torque < 0)) diff.clutch_torque else 0;
            const clutch_limit = diff.clutch_torque * diff.override;
            diff.parts[0].maximum_torque = second * clutch_limit;
            diff.parts[1].maximum_torque = clutch_limit * clutch_rest;
            if (first_state.ignore or second_state.ignore) {
                diff.parts[0].maximum_torque = 0;
                diff.parts[1].maximum_torque = 0;
            } else {
                const speed = reach(combine(first_state, second_state), input.torque, tree.substep);
                diff.parts[0].target_velocity = speed;
                diff.parts[1].target_velocity = speed;
            }
            return openPush(tree, diff, parts(diff), input);
        },
    }
}

// LimitedSlipDifferential::biasToLocking: a torque bias ratio as a locking factor
fn biasToLocking(bias: f32) f32 {
    const magnitude = @abs(bias);
    return if (1 > magnitude) (1 - magnitude) / (magnitude + 1) else (magnitude - 1) / (magnitude + 1);
}

// LimitedSlipClutch or ViscousBrake between the inner diff and an output
fn partPush(tree: Tree, diff: *Diff, part_index: u1, input: State) State {
    const part = &diff.parts[part_index];
    const output = tree.outputs(diff)[part_index];
    const below = tree.pull(output);
    const speed = reach(below, input.torque, tree.substep);
    var applied: f32 = undefined;
    if (diff.kind == .viscous) {
        const speed_error = speed - part.target_velocity;
        const stop = (-below.inertia * speed_error) / tree.substep;
        const viscous_torque = -speed_error * part.maximum_torque * part.factor;
        applied = if (viscous_torque > 0 and viscous_torque > stop) stop else if (stop > viscous_torque and 0 > viscous_torque) stop else viscous_torque;
        part.applied = applied;
        part.plus = input.torque + applied;
        return tree.push(output, .{ .torque = input.torque + applied, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore });
    }
    applied = clampSym(below.inertia * (part.target_velocity - speed) / tree.substep, part.maximum_torque);
    part.applied = applied;
    return tree.push(output, .{ .torque = applied + input.torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore });
}

// drivetrain::Clutch::pushState: the exact torque that equalises both sides this substep, within the load
fn clutchPush(tree: Tree, input: State) State {
    const clutch = &tree.drivetrain.clutch;
    const below = tree.pull(.gearbox);
    const input_term = input.torque * below.inertia;
    const both = input.inertia * below.inertia;
    const below_term = below.torque * input.inertia;
    var torque = ((input.angular_velocity - below.angular_velocity) * both / tree.substep + (input_term - below_term)) / (below.inertia + input.inertia);
    torque = clampSym(torque, clutch.load * clutch.friction * clutch.damage_scale);
    const result = tree.push(.gearbox, .{ .torque = torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore });
    if (result.ignore) {
        clutch.power_dissipated = 0;
        clutch.applied = 0;
        return input;
    }
    clutch.power_dissipated = @abs((input.angular_velocity - below.angular_velocity) * clutch.load);
    clutch.applied = torque;
    return .{ .torque = input.torque - torque, .angular_velocity = input.angular_velocity, .inertia = input.inertia, .ignore = input.ignore };
}

// NeRandom::next, MT19937 with the old Knuth seeding
fn next(generator: *Mt19937) u32 {
    if (generator.index > 623) {
        if (generator.index == 625) {
            generator.words[0] = 4357;
            for (1..624) |word_index| generator.words[word_index] = generator.words[word_index - 1] *% 69069;
        }
        for (0..624) |word_index| {
            const word = (generator.words[word_index] & 0x80000000) | (generator.words[(word_index + 1) % 624] & 0x7fffffff);
            generator.words[word_index] = generator.words[(word_index + 397) % 624] ^ (word >> 1) ^ (if (word & 1 != 0) @as(u32, 0x9908b0df) else 0);
        }
        generator.index = 0;
    }
    var word = generator.words[generator.index];
    generator.index += 1;
    word ^= word >> 11;
    word ^= (word << 7) & 0x9d2c5680;
    word ^= (word << 15) & 0xefc60000;
    word ^= word >> 18;
    return word;
}

// what integrate reads from and writes to the car
pub const CarSide = extern struct {
    traction_torque: [4]f32, // wheel data +0x170, car wheel order RL RR FL FR
    rolling_torque: [4]f32, // +0x174
    rotation_rate: [4]f32, // +0x198
    forward_velocity: [4]f32, // +0x188
    anti_lock_active: [4]bool, // +0x191
    position: [4][4]f32, // +0x0
    forward_axis: [4][4]f32, // +0xc0
    radius: [4]f32, // Wheel+0x140
    maximum_brake_torque: [4]f32, // Wheel+0x178
    applied_brake_torque: [4]f32, // Wheel+0x3ac, out
    braking_torque: [4]f32, // T+0x820
    rotational_resistance: [4]f32, // damage, car+0x11f18 + 0x20 i
    gear_ratio: f32, // T+0x818
    handbrake: f32, // car+0x6670
    clutch_pedal: f32, // car+0x667c
    clutch_on_handbrake: bool, // T+0x848 m_clutchOnHandbrakeOverride
    handbrake_uses_rear_clutch: bool, // setup+0x470
    automatic_clutch: bool, // DriveTrain+0x95
    clutch_effect: f32, // damage, car+0x11f04
    centre_index: u32, // the setup's centre diff type
    engine_rate: f32, // car+0x6ff0, out
    engine_rate_sum: f32, // car+0x6ff4, out
    transmission_torque: f32, // car+0x70dc, out
    body: body.Body, // the physics body, for the hub speeds
    since_revolution_cut: f32, // engine+0x184: subUpdate clears it after a wobble
};

const car_wheel = [4]usize{ 2, 3, 0, 1 }; // FL FR RL RR -> the car's wheel index

// the centre's input speed as its pullState gives it (Car::getTransmissionSpeed without the wheel radius)
pub fn centreAngvel(drivetrain: *Drivetrain) f32 {
    const tree: Tree = .{ .drivetrain = drivetrain, .substep = 0.001 };
    return tree.pull(.centre).angular_velocity;
}

// 0xee20e0 DriveTrainIntegrator::integrate for one substep; the car side only gives its inputs (the stability
// assist's dry run). copyBack then writes the result to the car
pub fn integrate(drivetrain: *Drivetrain, car: *CarSide, engine_torque: f32, substep: f32) void {
    const tree: Tree = .{ .drivetrain = drivetrain, .substep = substep };
    for (&drivetrain.wheels, car_wheel) |*wheel, car_index| {
        wheel.driving_torque = 0;
        wheel.road_torque = car.traction_torque[car_index] + car.rolling_torque[car_index];
        wheel.state.torque = 0;
        wheel.state.angular_velocity = car.rotation_rate[car_index];
    }
    for (&drivetrain.brakes, car_wheel) |*brake, car_index| {
        brake.damage_torque = @abs(car.rotational_resistance[car_index] * car.maximum_brake_torque[car_index]);
        const applied = if (car.anti_lock_active[car_index]) 0 else car.braking_torque[car_index];
        brake.maximum_torque = math.maxss(brake.damage_torque, @abs(applied));
        car.applied_brake_torque[car_index] = applied;
    }
    drivetrain.gearbox.ratio = if (car.gear_ratio == 0) 0 else 1 / car.gear_ratio;
    handbrake(drivetrain, car.*);

    const engine_rate = math.minss(car.engine_rate, drivetrain.revolution_limit);
    drivetrain.engine.angular_velocity = engine_rate;
    const start = drivetrain.revolution_limit * 0;
    const fraction = (engine_rate - start) / (drivetrain.revolution_limit - start);
    const strength = @abs(engine_torque) * (if (fraction > 1) 1 else math.maxss(fraction, 0));
    const wobble = @as(f32, @floatFromInt(next(&drivetrain.random))) * 0x1p-32 * 0 * strength; // getFloat(0, 0)
    if (wobble > 0) drivetrain.has_wobbled = true;
    drivetrain.engine.torque = engine_torque - wobble;
    const result = clutchPush(tree, drivetrain.engine);
    drivetrain.engine.ignore = result.ignore;
    drivetrain.engine.torque = result.torque;
    drivetrain.engine.inertia = result.inertia;
    drivetrain.engine.angular_velocity = step(result.torque, result.angular_velocity, result.inertia, substep);
    for (&drivetrain.wheels) |*wheel| {
        wheel.state.torque = wheel.driving_torque + wheel.road_torque;
        wheel.state.angular_velocity = step(wheel.state.torque, wheel.state.angular_velocity, wheel.state.inertia, substep);
    }
}

// the tail of 0xee20e0: the engine and wheel speeds and the transmission torque into the car side
pub fn copyBack(drivetrain: *const Drivetrain, car: *CarSide) void {
    const rate = math.minss(drivetrain.engine.angular_velocity, drivetrain.revolution_limit);
    car.engine_rate = if (0 > rate) 0 else rate;
    car.engine_rate_sum = (if (0 > rate) 0 else math.maxss(0, rate)) + car.engine_rate_sum;
    car.transmission_torque = drivetrain.gearbox.ratio * drivetrain.clutch.applied;
    for (drivetrain.wheels, car_wheel) |wheel, car_index| car.rotation_rate[car_index] = wheel.state.angular_velocity;
    const old = car.forward_velocity;
    for (car_wheel) |car_index| {
        const forward = body.dot4(body.pointVelocity(car.body, car.position[car_index]), car.forward_axis[car_index]);
        const tyre_speed = forward - car.radius[car_index] * car.rotation_rate[car_index];
        car.forward_velocity[car_index] = if (0 <= old[car_index] * tyre_speed) tyre_speed else 0;
    }
}

// the speed after a substep under torque, 0 instead of passing through zero
fn step(torque: f32, speed: f32, inertia: f32, substep: f32) f32 {
    const next_speed = torque * substep / inertia + speed;
    return if (speed * next_speed < 0) 0 else next_speed;
}

// the handbrake opens the centre diff or the rear clutch, depending on the setup and the centre diff type
fn handbrake(drivetrain: *Drivetrain, car: CarSide) void {
    const pedal = 1 - car.clutch_pedal;
    var load = pedal;
    var opens_centre = false; // esi
    var opens_rear = false; // r13
    var plain = false; // paths P and OVR: the clutch takes the pedal, damage only above 1
    if (!(car.handbrake > 0)) {
        plain = true;
    } else if (car.clutch_on_handbrake) {
        load = if (car.automatic_clutch) 0 else pedal;
        plain = true;
    } else switch (car.centre_index) {
        2, 3, 6 => {
            opens_centre = !car.handbrake_uses_rear_clutch;
            opens_rear = car.handbrake_uses_rear_clutch;
        },
        1 => if (car.handbrake_uses_rear_clutch) {
            opens_rear = true;
        } else {
            load = if (car.automatic_clutch) 0 else pedal;
            plain = true;
        },
        5 => {
            load = if (car.automatic_clutch) 0 else pedal;
            plain = true;
        },
        else => {},
    }
    const effect = car.clutch_effect;
    drivetrain.clutch.load = load;
    if (effect > 1 and (plain or opens_rear and car.centre_index == 1)) {
        drivetrain.clutch.damage_scale = 1;
        onHandbrake(&drivetrain.centre, false);
        drivetrain.rear_clutch.ratio = if (plain) 1 else 0;
        return;
    }
    drivetrain.clutch.damage_scale = if (effect > 1) 1 else math.maxss(effect, 0);
    onHandbrake(&drivetrain.centre, opens_centre);
    drivetrain.rear_clutch.ratio = if (opens_rear) 0 else 1;
}

fn onHandbrake(diff: *Diff, on: bool) void {
    switch (diff.kind) {
        .limited_slip, .crown => diff.override = if (on) 0 else 1,
        .viscous => for (&diff.parts) |*part| {
            part.maximum_torque = if (on) 0 else @abs(diff.viscosity);
        },
        else => {},
    }
}
