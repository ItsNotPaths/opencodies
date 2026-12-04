// the engine (E = car+0x6e00): torque curve, friction, starter, damage cutouts, turbo, fuel
const std = @import("std");
const body = @import("body.zig");
const math = @import("math.zig");

pub const Turbo = extern struct {
    inlet_pressure: f32, // T+0x0
    inlet_waste: f32,
    outlet_pressure: f32,
    outlet_waste: f32,
    rotation_rate: f32, // shaft
    pressure_to_engine: f32, // +0x14: scales the engine power
    pressure_ratio: f32,
    damage_scale: f32, // +0x1c
    enabled: bool, // +0x20 Properties
    capacity: f32, // +0x24 engine capacity
    inlet_volume: f32, // +0x34
    inlet_torque: f32,
    inlet_pressure_cap: f32,
    outlet_volume: f32,
    outlet_torque: f32,
    outlet_pressure_cap: f32,
    inertia: f32, // +0x4c
    inlet_rate: f32, // +0x5c
    square_factor: f32,
    outlet_input_rate: f32, // +0x64
    revolutions_for_boost: f32, // +0x28 m_engineRPMForBoost
    spool_revolutions_for_boost: f32, // +0x2c
    spool_revolutions_maximum: f32, // +0x30
    maximum_boost: f32, // +0x50 m_maxBoostBar
    peak: f32, // +0x54 m_peakEngine
};

pub const Starter = extern struct {
    maximum_torque: f32, // E+0x19c
    on: bool, // +0x1a0
    strength: f32, // +0x1a4 current strength multiple, rolled while cranking slowly
    weight: f32, // +0x1a8: how much of the torque the starter sets, 0..1
    time_scale: f32, // +0x1ac
};

pub const Fuel = extern struct { tank: bool, capacity: f32, full_tank_weight: f32, current: f32 }; // *(E+0x210)

pub const Engine = extern struct {
    // Engine::Properties, kept in E+4[(n key) & 63]; n in brackets
    inertia: f32, // [0] fEngineMOI
    idle: f32, // [1] rad/s
    starter_strength: f32, // [2]
    friction: f32, // [3]
    friction_drive: f32, // [4] the part the clutch takes away
    torque: [32]f32, // [5..36] N m, every rev_step rad/s
    revolution_limit: f32, // [37] rad/s
    restrictor: f32, // [38] restricted inlet air flow
    revolution_step: f32, // setup+0x4c8 m_powerRevsGraphScale (car+0x6b88)

    throttle: f32, // E+0x178
    damaged_cutoff: f32, // +0x17c: time left of a damage cutout
    since_revolution_cut: f32, // +0x184
    cutout_frequency: f32, // +0x188
    power_scale: f32,
    exhaust_damage: f32, // +0x190
    drivetrain_friction_scale: f32,
    starter: Starter,
    drift_friction: [2]f32, // +0x1b0 m_driftModifiedFrictionMultiple, 2
    wobble: [2]f32, // +0x1bc visual: value, rate
    delayed_rate: f32, // +0x1c4
    exhaust_wobble: [2]f32, // +0x1c8
    over_revolution: f32, // +0x1d0
    maximum_power: f32, // +0x1e8: in first gear rolling backwards
    rate: f32, // +0x1f4 m_rotationRateSmoothed: set before each update, cleared by it
    previous_rate: f32, // +0x1f8
    difficulty: f32, // +0x200 m_difficultyPowerMultiple
    random: u32, // *(E+0x208): the car's generator
    fuel: Fuel,
    upside_down: f32, // +0x218 seconds
    horse_power: f32, // +0x224
    load: f32, // +0x198 m_load: 0..1
    maximum_torque: f32, // +0x1e0
    applied_torque: f32, // +0x21c: the torque into the crank's inertia
    current_torque: f32, // +0x220
    turbo: Turbo, // +0x110
};

// what the engine reads of the car
pub const Motion = extern struct {
    up: [4]f32, // car+0x65e0
    forward: [4]f32, // car+0x65f0
    velocity: [4]f32, // car+0xf40, the body velocity at the start of the step
    gear: i32, // car+0x70b8 DriveTrain m_gear; 1 = first
};

// 0xf1ad00 Engine::update: returns the torque on the crank
pub fn update(engine: *Engine, car: Motion, dt: f32, clutch: f32, external_pressure: f32) f32 {
    const velocity: body.V4 = car.velocity;
    if (0 > car.up[2] and body.dot4(velocity, car.up) > -0.5) engine.upside_down = dt + engine.upside_down else engine.upside_down = 0;
    engine.since_revolution_cut = engine.since_revolution_cut + dt;
    updateDamage(engine, dt);
    updateStarter(engine, dt);

    const rate = engine.rate;
    const starter_weight = engine.starter.weight;
    var throttle: f32 = if (!(0 < engine.damaged_cutoff)) engine.throttle else 0;
    if (0.8 * engine.idle > rate) {
        throttle = if (0 > starter_weight) 0 else below1(starter_weight);
    } else {
        throttle = below1(if (throttle > starter_weight) throttle else starter_weight);
    }
    updateTurbo(&engine.turbo, dt, rate, throttle, external_pressure, engine.restrictor);

    const stall = engine.inertia * -rate / dt;
    var curve_torque = power(engine.*, car, throttle, clutch) / math.maxss(20, @abs(rate));
    curve_torque = curve_torque + (engine.starter.maximum_torque - curve_torque) * engine.starter.weight;
    const torque = math.maxss(curve_torque, stall);
    const out_power = torque * rate;

    if (engine.fuel.tank) {
        const rev_load = rate * 0.5 / engine.revolution_limit + 0.5;
        const burn_rate: f32 = if (0.3 > engine.since_revolution_cut) 1.5 else 0.8 * engine.throttle + 0.2;
        const fuel = engine.fuel.current - burn_rate * rev_load * dt;
        engine.fuel.current = if (0 < fuel) fuel else 0;
    }
    const blend_input = 3 * dt;
    engine.delayed_rate = (if (blend_input > 1) 1 else math.maxss(blend_input, 0)) * (rate - engine.delayed_rate) + engine.delayed_rate;
    if (0.99 * engine.idle > rate) {
        engine.wobble = .{ 0, 0 };
        engine.exhaust_wobble = .{ 0, 0 };
    } else {
        wobble(&engine.random, &engine.wobble, dt, 15);
        if (0.99 * engine.idle > engine.rate) engine.exhaust_wobble = .{ 0, 0 } else wobble(&engine.random, &engine.exhaust_wobble, dt, 25);
    }
    engine.horse_power = out_power / 745.7;
    engine.rate = 0;
    engine.previous_rate = rate;
    return torque;
}

// 0xf1b500 Engine::computePower: the curve power and the friction at the smoothed rate, before the divide by it
pub fn power(engine: Engine, car: Motion, throttle: f32, clutch: f32) f32 {
    const rate = engine.rate;
    var curve_power = if (car.gear == 1 and 0 > body.dot4(car.velocity, car.forward)) engine.maximum_power else powerAt(engine, rate);
    curve_power = curve_power * engine.power_scale;
    curve_power = curve_power * engine.difficulty;
    if (engine.fuel.tank) curve_power = curve_power / ((engine.fuel.full_tank_weight * engine.fuel.current) / engine.fuel.capacity + 1);
    curve_power = curve_power * engine.turbo.pressure_to_engine;
    const inertia_ratio = engine.inertia / 0.2;
    const clutch_released = 1 - clutch;
    var drive = (engine.friction_drive + engine.friction) * engine.drivetrain_friction_scale * 3000 * engine.drift_friction[0];
    drive = engine.drift_friction[1] * drive;
    var rate_factor = @abs(rate) / 30;
    if (rate > 0) {
        const excess = (@abs(rate - engine.idle) - 1) / 30;
        rate_factor = -math.minss(@abs(rate) / 30, if (!(excess < 0)) excess else 0);
    }
    return frictionAt(engine, rate, clutch) * (1 - throttle) + curve_power + rate_factor * (drive * inertia_ratio) * clutch_released;
}

// 0xf178a0 Engine::computeFrictionAtRate: the engine braking at a rate, the clutch taking the drive part away
pub fn frictionAt(engine: Engine, rate: f32, clutch: f32) f32 {
    if (!(rate > 0)) return 0;
    const engaged = ((1 - clutch) * engine.friction_drive + engine.friction) * 3000 * engine.drift_friction[0] * engine.drift_friction[1];
    const idle_excess = math.maxss(0, (@abs(rate - engine.idle) - 1) / 30);
    const rate_scaled = rate / 30;
    const factor = if (rate > engine.idle) -math.minss(rate_scaled, idle_excess) else if (0.8 * engine.idle > rate) (engine.idle - engine.revolution_limit) / 30 else math.minss(rate_scaled, idle_excess);
    return engaged * (engine.inertia / 0.2) * factor;
}

fn below1(value: f32) f32 {
    return if (value < 1) value else 1;
}

// 0xf17160 Engine::getPowerAtRotationRate: the torque curve (stretched by exhaust damage) times the rate
pub fn powerAt(engine: Engine, rate: f32) f32 {
    const position = (0.25 * engine.exhaust_damage + 1) * rate / engine.revolution_step;
    if (position > 31 or 0 > position) return 0;
    const whole = math.truncate(position);
    const index: usize = @intCast(std.math.clamp(whole, 0, 30));
    const lower = engine.torque[index];
    return rate * ((position - @as(f32, @floatFromInt(whole))) * (engine.torque[index + 1] - lower) + lower);
}

// 0xf1aa80 Engine::updateDamage: random cutouts at the damage frequency, the overrev indicator
fn updateDamage(engine: *Engine, dt: f32) void {
    if (engine.damaged_cutoff > 0) engine.damaged_cutoff = engine.damaged_cutoff - dt;
    if (engine.cutout_frequency > 0) {
        const chance = engine.cutout_frequency * (dt * 2.2) * 1024;
        if (chance > @as(f32, @floatFromInt(random(&engine.random) & 0x3ff))) {
            const cutout_time = @as(f32, @floatFromInt(random(&engine.random) & 0xff)) * 0.06 / 255 + 0.02;
            if (cutout_time > engine.damaged_cutoff) engine.damaged_cutoff = cutout_time;
        }
    }
    const overrev_ratio = math.minss(engine.rate, engine.revolution_limit * 1.1) / (1.05 * engine.revolution_limit);
    engine.over_revolution = if (1 <= overrev_ratio) overrev_ratio else 0;
}

// 0xf1abd0 Engine::updateStarterMotor: the weight ramps toward 1 while cranking below 1.25 idle
fn updateStarter(engine: *Engine, dt: f32) void {
    const starter = &engine.starter;
    starter.maximum_torque = engine.inertia * engine.idle / starter.time_scale * starter.strength * engine.starter_strength;
    var target: f32 = 0;
    if (starter.on and engine.idle * 1.25 > engine.rate) {
        target = 1;
        if (engine.idle * 1.25 * 0.25 > engine.rate) starter.strength = @as(f32, @floatFromInt(random(&engine.random) & 0xff)) * 1.2 / 255 + 0.4;
    }
    const weight = starter.weight;
    if (target > weight) {
        starter.weight = math.minss(target, weight + dt * 3);
    } else if (weight > target) {
        starter.weight = math.maxss(target, weight - dt * 1.5);
    }
}

// PhysicsFastRandomNumbersGenerator::getInteger
pub fn random(state: *u32) u32 {
    const next = state.* *% 0x41c64e6d +% 0x40584c0f;
    state.* = next;
    return next +% @as(u32, @truncate((@as(u64, next) * 0x80008001) >> 47));
}

const wobble_limit: f32 = 0x1.eb852p-9; // 0x27361f0: 0x3b75c290, a hair over f32(0.00375)

// 0xedcea0 Engine::updateVisualWobble: a damped random walk within +-0.00375. Visual only, but it draws
// from the car's generator
fn wobble(state: *u32, pair: *[2]f32, dt: f32, rate_scale: f32) void {
    var rate = (1 - 4 * dt) * pair[1];
    const draw: i32 = @intCast(random(state) & 0x1ff);
    rate = rate - pair[0] * dt * 60 * 0.15;
    if (!(draw > math.truncate(rate_scale * dt * 512))) rate = rate + (@as(f32, @floatFromInt(random(state) & 0xff)) - 127.5) * 0.15 / 127.5;
    pair[1] = rate;
    const position = rate * dt + pair[0];
    if (position > wobble_limit) {
        pair.* = .{ wobble_limit, -(@abs(rate) * 0.8) };
    } else if (-wobble_limit > position) {
        pair.* = .{ -wobble_limit, @abs(rate) * 0.8 };
    } else {
        pair[0] = position;
    }
}

// 0xedd3e0 Engine::Turbo::estimateAirPressureAtEngineRate: the boost the turbo settles at for an engine rate
pub fn estimatePressure(turbo: Turbo, rate: f32, external: f32, restricted: f32) f32 {
    const pi = std.math.pi;
    const boost_rate = turbo.revolutions_for_boost * pi / 30;
    const spool_max = turbo.spool_revolutions_maximum * pi / 30;
    const spool = pi * turbo.spool_revolutions_for_boost / 30;
    const spool_cap = math.minss(spool_max, turbo.peak * turbo.spool_revolutions_for_boost / turbo.revolutions_for_boost);
    const at_boost = math.minss(turbo.spool_revolutions_maximum * boost_rate / turbo.spool_revolutions_for_boost, turbo.peak);
    const keep = turbo.outlet_volume / (at_boost * 0.001 * turbo.capacity + turbo.outlet_volume);
    const flow = spool_cap * 0.001 * boost_rate * turbo.capacity / (turbo.outlet_volume * spool);
    const ratio = (1 - keep) * (turbo.maximum_boost + 1) / (flow * keep);
    const curve_factor = (1 - ratio) / (ratio * spool * spool - spool_cap * spool_cap);
    const shaft_rate = math.maxss(turbo.spool_revolutions_for_boost * rate / turbo.revolutions_for_boost, 0);
    const exhaust = shaft_rate * (boost_rate * turbo.capacity / ((1 + spool * curve_factor * spool) * spool));
    const sqr = (curve_factor * shaft_rate * shaft_rate + external) / external;
    const drawn = (if (exhaust > restricted) restricted else math.maxss(exhaust, -restricted)) * 0.001;
    const pressure = external * drawn * sqr / (turbo.capacity * (rate * 0.001));
    return math.minss(turbo.inlet_pressure_cap, if (pressure > turbo.outlet_pressure_cap) turbo.outlet_pressure_cap else math.maxss(pressure, 0));
}

// 0xf19c00 Engine::Turbo::updateTurbo: inlet and outlet pressure and the shaft, in 1 ms steps
fn updateTurbo(turbo: *Turbo, dt: f32, rate: f32, throttle: f32, external: f32, restricted: f32) void {
    if (!turbo.enabled) {
        const flow = rate * turbo.capacity * external;
        const restriction = restricted / (if (1e-6 < flow) flow else 1e-6);
        turbo.pressure_to_engine = (if (restriction > 1) 1 else math.maxss(restriction, 0)) * (external * throttle);
        return;
    }
    const filtered = throttle * 0.995 + 0.005;
    const steps = dt / 0.001;
    if (!(steps > 0)) {
        turbo.pressure_to_engine = turbo.outlet_pressure * throttle;
        return;
    }
    const flow = turbo.capacity * (rate * 0.001);
    const inflow = turbo.pressure_to_engine * flow / turbo.inlet_volume;
    const outlet_keep = turbo.outlet_volume / (flow * filtered + turbo.outlet_volume);
    const floor = 0.005 * external;
    const cap = (0.8 * external - turbo.inlet_pressure_cap) * turbo.damage_scale + turbo.inlet_pressure_cap;
    const low = cap - 0.1;
    const span = (cap + 0) - low;
    var inlet = turbo.inlet_pressure;
    var outlet = turbo.outlet_pressure;
    var shaft = turbo.rotation_rate;
    var ratio: f32 = undefined;
    var waste: f32 = undefined;
    var outlet_waste: f32 = undefined;
    var step_index: i32 = 0;
    while (true) {
        inlet = (inlet + inflow) * (turbo.inlet_volume / (shaft * 0.001 * turbo.inlet_rate + turbo.inlet_volume));
        inlet = math.maxss(floor, inlet);
        ratio = (turbo.square_factor * shaft * shaft + external) / external;
        const exhaust = math.minss(turbo.outlet_input_rate * shaft, restricted);
        outlet = (outlet + exhaust * 0.001 * external * ratio / turbo.outlet_volume) * outlet_keep;
        outlet = math.maxss(floor, outlet);
        var open = (outlet - low) / span;
        open = if (open > 1) 1 else if (0 < open) open else 0;
        var zero_torque = (outlet - external) * turbo.outlet_torque / turbo.inlet_torque + external;
        zero_torque = math.minss(zero_torque * 0.98, inlet);
        zero_torque = if (0 < zero_torque) zero_torque else 0;
        const next = open * (zero_torque - inlet) + inlet;
        waste = inlet - next;
        const torque = ((next - external) * turbo.inlet_torque + 0) - (outlet - external) * turbo.outlet_torque;
        if (outlet > turbo.outlet_pressure_cap) {
            outlet_waste = outlet - turbo.outlet_pressure_cap;
            outlet = turbo.outlet_pressure_cap;
        } else outlet_waste = 0;
        shaft = shaft + torque * 0.001 / turbo.inertia;
        shaft = if (0 < shaft) shaft else 0;
        inlet = next;
        step_index += 1;
        if (!(steps > @as(f32, @floatFromInt(step_index)))) break;
    }
    turbo.pressure_ratio = ratio;
    turbo.outlet_pressure = outlet;
    turbo.inlet_waste = waste;
    turbo.inlet_pressure = inlet;
    turbo.outlet_waste = outlet_waste;
    turbo.rotation_rate = shaft;
    turbo.pressure_to_engine = outlet * throttle;
}
